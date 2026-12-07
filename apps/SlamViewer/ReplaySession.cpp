#include "ReplaySession.h"
#include "ReplayCameraConfig.h"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/core/persistence.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <stdexcept>

namespace slam_viewer {
namespace {
using Clock = std::chrono::steady_clock;

cv::Mat readMask(const std::filesystem::path& file, cv::Size size)
{
    if (!std::filesystem::is_regular_file(file)) return {};
    const auto image = cv::imread(file.string(), cv::IMREAD_UNCHANGED);
    if (image.size() != size || (image.type() != CV_8UC1 && image.type() != CV_16UC3)) return {};
    cv::Mat mask(size, CV_8UC1);
    for (int y = 0; y < image.rows; ++y) {
        auto* out = mask.ptr<unsigned char>(y);
        for (int x = 0; x < image.cols; ++x) {
            const int v = image.type() == CV_8UC1 ? image.at<unsigned char>(y, x)
                : image.at<cv::Vec<unsigned short, 3>>(y, x)[0];
            out[x] = (v == 1 || v == 255) ? 1 : (v == 2 || v == 127) ? 2 : 0;
        }
    }
    return cv::countNonZero(mask) ? mask : cv::Mat{};
}

class NumberedFrameSource final : public ScanFrameSource {
public:
    explicit NumberedFrameSource(const ReplayOptions& options)
        : directory_(options.directory), calibration_(options.calibration), next_(options.first), last_(options.last)
    {}

    cv::Mat cameraQ() override
    {
        auto path = calibration_;
        if (path.empty()) {
            const char* names[] = {"calibParams.json", "calibParams.yml", "calibParams.yaml"};
            for (const char* name : names) {
                if (std::filesystem::is_regular_file(directory_ / name)) {
                    path = directory_ / name;
                    break;
                }
                if (std::filesystem::is_regular_file(directory_.parent_path() / name)) {
                    path = directory_.parent_path() / name;
                    break;
                }
            }
            if (path.empty()) path = directory_.parent_path() / "calibParams.json";
        }
        cv::Mat q;
        auto ext = path.extension().string();
        std::transform(ext.begin(), ext.end(), ext.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        if (ext == ".json") {
            std::ifstream calibFile(path);
            if (calibFile.is_open()) {
                const auto j = nlohmann::json::parse(calibFile);
                if (j.contains("Q") && j["Q"].is_array()) {
                    const auto& qArr = j["Q"];
                    if (qArr.size() == 4 && qArr[0].is_array()) {
                        q = cv::Mat(4, 4, CV_64F);
                        for (int r = 0; r < 4; ++r)
                            for (int c = 0; c < 4; ++c) q.at<double>(r, c) = qArr[r][c].get<double>();
                    } else if (qArr.size() == 16 && qArr[0].is_number()) {
                        q = cv::Mat(4, 4, CV_64F);
                        for (int idx = 0; idx < 16; ++idx) q.at<double>(idx / 4, idx % 4) = qArr[idx].get<double>();
                    }
                }
            }
        } else {
            cv::FileStorage file(path.string(), cv::FileStorage::READ);
            if (file.isOpened()) file["Q"] >> q;
        }
        if (q.rows != 4 || q.cols != 4) {
            throw std::runtime_error("Cannot read a 4x4 Q matrix from " + path.string());
        }
        return q;
    }

    std::optional<ScanFrame> next(const std::atomic_bool& cancel) override
    {
        while (!cancel && next_ <= last_) {
            const int id = next_++;
            const auto folder = directory_ / std::to_string(id);
            if (!std::filesystem::is_regular_file(folder / "0.exr")) continue;
            ScanFrame frame;
            frame.id = id;
            frame.xyz = cv::imread((folder / "0.exr").string(), cv::IMREAD_UNCHANGED);
            if (frame.xyz.empty()) continue;
            if (std::filesystem::is_regular_file(folder / "1.exr")) {
                frame.normals = cv::imread((folder / "1.exr").string(), cv::IMREAD_UNCHANGED);
                if (frame.normals.type() != CV_32FC3 || frame.normals.size() != frame.xyz.size()) {
                    throw std::runtime_error("Malformed normals: " + folder.string());
                }
            }
            frame.bgr = cv::imread((folder / "2.png").string(), cv::IMREAD_UNCHANGED);
            frame.mask = readMask(folder / "3.png", frame.xyz.size());
            return frame;
        }
        return std::nullopt;
    }

private:
    std::filesystem::path directory_, calibration_;
    int next_, last_;
};

std::string readConfig(const ReplayOptions& options, const cv::Mat& cameraQ)
{
    std::ifstream file(options.config);
    if (!file) throw std::runtime_error("Cannot open the SLAM configuration: " + options.config.string());
    auto config = nlohmann::json::parse(file);
    slam_replay::applyCameraQ(config, cameraQ);
    // This host has a point scene, not a mesh consumer. The DLL's own
    // tracking reference and configured optimization mode are left intact.
    auto& tracking = config["trackingV3"];
    tracking["slamInterfaceRealtimeMesh"]["enabled"] = false;
    auto& optimization = tracking["globalOptimization"];
    if (options.useDemoConfig) optimization["mode"] = "onlineAutoWithBatchEnd";
    optimization["visualization"]["enableOptimizationEvents"] = true;
    optimization["batchEnd"]["enableFinalTsdfRefusion"] = false;
    return config.dump();
}
} // namespace

ReplaySession::ReplaySession(ReplayOptions options, std::unique_ptr<ScanFrameSource> source)
    : delayMs_(options.delayMs), worker_([this, options = std::move(options), source = std::move(source)]() mutable {
        run(options, std::move(source));
    })
{
}

ReplaySession::~ReplaySession()
{
    {
        std::lock_guard<std::mutex> lock(mutex_);
        exit_ = true;
        cancelRead_ = true;
        wake_.notify_all();
    }
    worker_.join();
}

void ReplaySession::togglePause()
{
    const std::lock_guard<std::mutex> lock(mutex_);
    status_.paused = !status_.paused;
    step_ = false;
    wake_.notify_all();
}

void ReplaySession::step()
{
    const std::lock_guard<std::mutex> lock(mutex_);
    status_.paused = true;
    step_ = true;
    wake_.notify_all();
}

void ReplaySession::setDelay(int ms)
{
    const std::lock_guard<std::mutex> lock(mutex_);
    delayMs_ = ms;
    wake_.notify_all();
}

void ReplaySession::finishInput()
{
    const std::lock_guard<std::mutex> lock(mutex_);
    finish_ = true;
    cancelRead_ = true;
    wake_.notify_all();
}

ReplayStatus ReplaySession::status() const
{
    const std::lock_guard<std::mutex> lock(mutex_);
    return status_;
}

void ReplaySession::post(SceneEvent event)
{
    const std::lock_guard<std::mutex> lock(mutex_);
    if (!exit_) events_.push_back(std::move(event));
}

std::deque<SceneEvent> ReplaySession::takeEvents()
{
    std::deque<SceneEvent> batch;
    const std::lock_guard<std::mutex> lock(mutex_);
    batch.swap(events_);
    return batch;
}

void ReplaySession::run(const ReplayOptions& options, std::unique_ptr<ScanFrameSource> source)
{
    try {
        const bool numbered = !source;
        if (numbered) source = std::make_unique<NumberedFrameSource>(options);

        bool tracked = false; // TrackingV3 InputFrameMat calls the status callback synchronously.
        SlamInterface slam;
        if (!slam.Init(readConfig(options, source->cameraQ())) ||
            !slam.SetFramePointCloudCallback([this](const auto& frame) { post(frame); }) ||
            !slam.SetOptimizationVisualCallback([this](const auto& optimization) { post(optimization); })) {
            throw std::runtime_error("Use a valid Tracking V3 JSON configuration for point cloud replay.");
        }
        slam.SetTrackingStatusCallback([&](bool ok) { tracked = ok; });
        if (!slam.Start()) throw std::runtime_error("SLAM failed to start.");
        {
            const std::lock_guard<std::mutex> lock(mutex_);
            status_.stage = ReplayStatus::Stage::Running;
        }
        std::vector<double> inputMs;
        Clock::time_point firstReturn{}, lastReturn{};
        int lastId = -1;
        while (!numbered || lastId != options.last) {
            {
                std::unique_lock<std::mutex> lock(mutex_);
                wake_.wait(lock, [&] { return exit_ || finish_ || !status_.paused || step_; });
                if (exit_) return;
                if (finish_) break;
                step_ = false;
            }
            const auto captureStarted = Clock::now();
            auto frame = source->next(cancelRead_);
            if (cancelRead_ || !frame) break;
            const int id = frame->id;
            if (id <= lastId || frame->xyz.empty() || frame->xyz.type() != CV_32FC3 ||
                frame->bgr.type() != CV_8UC3 || frame->bgr.size() != frame->xyz.size() ||
                (!frame->normals.empty() && (frame->normals.type() != CV_32FC3 || frame->normals.size() != frame->xyz.size())) ||
                (!frame->mask.empty() && (frame->mask.type() != CV_8UC1 || frame->mask.size() != frame->xyz.size()))) {
                throw std::runtime_error("Invalid or out-of-order capture: " + std::to_string(id));
            }
            lastId = id;
            const auto started = Clock::now();
            tracked = false;
            if (!slam.InputFrameMat(frame->xyz, frame->bgr, frame->normals, frame->mask, id)) {
                throw std::runtime_error("Frame submission failed: " + std::to_string(id));
            }
            lastReturn = Clock::now();
            if (inputMs.empty()) firstReturn = lastReturn;
            inputMs.push_back(std::chrono::duration<double, std::milli>(lastReturn - started).count());
            std::unique_lock<std::mutex> lock(mutex_);
            const double seconds = std::chrono::duration<double>(lastReturn - firstReturn).count();
            status_.returnHz = seconds > 0 ? static_cast<double>(status_.submitted) / seconds : 0.0;
            ++status_.submitted;
            status_.accepted += tracked ? 1 : 0;
            status_.source = id;
            status_.tracking = tracked;
            if ((!numbered || id != options.last) && !status_.paused) {
                // Simulated live paces acquisitions, while directory replay
                // waits after SDK return. Neither bursts to catch up.
                const auto base = options.source == InputSource::SimulatedLive ? captureStarted : lastReturn;
                while (!(exit_ || finish_ || status_.paused) && Clock::now() < base + std::chrono::milliseconds(delayMs_)) {
                    wake_.wait_until(lock, base + std::chrono::milliseconds(delayMs_));
                }
            }
            if (exit_) return;
        }
        {
            const std::lock_guard<std::mutex> lock(mutex_);
            if (exit_) return;
            std::sort(inputMs.begin(), inputMs.end());
            if (!inputMs.empty()) {
                status_.inputP99Ms = inputMs[static_cast<std::size_t>(std::ceil(inputMs.size() * 0.99)) - 1U];
            }
            status_.stage = ReplayStatus::Stage::Finalizing;
        }
        if (!slam.Finish(180000) || !slam.Stop()) throw std::runtime_error("SLAM could not finish this replay.");
        const std::lock_guard<std::mutex> lock(mutex_);
        status_.stage = ReplayStatus::Stage::Done;
    } catch (const std::exception& e) {
        const std::lock_guard<std::mutex> lock(mutex_);
        status_.stage = ReplayStatus::Stage::Error;
        status_.message = e.what();
    }
}
} // namespace slam_viewer
