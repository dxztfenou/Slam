#include "TrackingV3PacedReplay.h"

#include "Log.h"

#include <opencv2/imgcodecs.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <filesystem>
#include <fstream>
#include <functional>
#include <mutex>
#include <thread>
#include <utility>
#include <vector>

namespace {

using Clock = std::chrono::steady_clock;
using Time = Clock::time_point;
constexpr std::size_t kIngressCapacity = 3U;

double milliseconds(Time from, Time to)
{
    return std::chrono::duration<double, std::milli>(to - from).count();
}

struct FrameTiming {
    int sourceId = -1;
    Time readStart{};
    Time ready{};
    Time deadline{};
    Time offered{};
    Time enqueued{};
    Time submitted{};
    Time returned{};
    std::size_t queueDepth = 0;
    bool queueFull = false;
    bool inputOk = false;
    bool accepted = false;
};

struct PreparedFrame {
    cv::Mat xyz, rgb, normals, mask;
    FrameTiming timing;
};

cv::Mat readSemanticMask(const std::filesystem::path& path, cv::Size size)
{
    if (!std::filesystem::exists(path)) {
        return {};
    }
    const cv::Mat input = cv::imread(path.string(), cv::IMREAD_UNCHANGED);
    if (input.size() != size || (input.type() != CV_8UC1 && input.type() != CV_16UC3)) {
        return {};
    }
    cv::Mat mask(size, CV_8UC1);
    bool any = false;
    for (int row = 0; row < input.rows; ++row) {
        auto* dst = mask.ptr<unsigned char>(row);
        for (int col = 0; col < input.cols; ++col) {
            const int v = input.type() == CV_8UC1
                ? input.ptr<unsigned char>(row)[col]
                : input.ptr<cv::Vec<unsigned short, 3>>(row)[col][0];
            dst[col] = (v == 1 || v == 255) ? 1 : ((v == 2 || v == 127) ? 2 : 0);
            any = any || dst[col] != 0;
        }
    }
    return any ? mask : cv::Mat{};
}

PreparedFrame readFrame(const std::filesystem::path& path, int id)
{
    PreparedFrame frame;
    frame.timing.sourceId = id;
    frame.timing.readStart = Clock::now();
    const auto folder = path / std::to_string(id);
    frame.xyz = cv::imread((folder / "0.exr").string(), cv::IMREAD_UNCHANGED);
    frame.normals = cv::imread((folder / "1.exr").string(), cv::IMREAD_UNCHANGED);
    frame.rgb = cv::imread((folder / "2.png").string(), cv::IMREAD_UNCHANGED);
    frame.mask = readSemanticMask(folder / "3.png", frame.xyz.size());
    frame.timing.ready = Clock::now();
    return frame;
}

class ReplayIngress {
public:
    bool enqueue(PreparedFrame frame)
    {
        std::unique_lock<std::mutex> lock(mutex_);
        frame.timing.queueFull = queue_.size() == kIngressCapacity;
        wake_.wait(lock, [&] { return closed_ || queue_.size() < kIngressCapacity; });
        if (closed_) return false;
        frame.timing.enqueued = Clock::now();
        frame.timing.queueDepth = queue_.size() + 1U;
        queue_.push_back(std::move(frame));
        wake_.notify_all();
        return true;
    }

    bool take(PreparedFrame& frame)
    {
        std::unique_lock<std::mutex> lock(mutex_);
        wake_.wait(lock, [&] { return closed_ || !queue_.empty(); });
        if (queue_.empty()) return false;
        frame = std::move(queue_.front());
        queue_.pop_front();
        wake_.notify_all();
        return true;
    }

    void close()
    {
        std::lock_guard<std::mutex> lock(mutex_);
        closed_ = true;
        wake_.notify_all();
    }

private:
    std::mutex mutex_;
    std::condition_variable wake_;
    std::deque<PreparedFrame> queue_;
    bool closed_ = false;
};

void offerFrames(ReplayIngress& ingress, const std::filesystem::path& path,
                 int first, int last, int periodMs)
{
    try {
        Time deadline{};
        for (int id = first; id <= last; ++id) {
            auto frame = readFrame(path, id);
            if (frame.xyz.empty() || frame.rgb.empty() || frame.normals.empty()) {
                LogError("TRACKING_V3_PACED_FRAME_READ_ERROR frameId={}", id);
                break;
            }
            deadline = id == first ? Clock::now() : deadline + std::chrono::milliseconds(periodMs);
            frame.timing.deadline = deadline;
            std::this_thread::sleep_until(deadline);
            frame.timing.offered = Clock::now();
            if (!ingress.enqueue(std::move(frame))) break;
        }
    } catch (const std::exception& error) {
        LogError("TRACKING_V3_PACED_READ_ERROR {}", error.what());
    }
    ingress.close();
}

bool recordTiming(const std::vector<FrameTiming>& rows, int periodMs)
{
    if (rows.empty()) return false;
    std::ofstream csv("TrackingV3PacedFrames.csv");
    csv << "sourceId,readStartMs,inputReadyMs,deadlineMs,offeredMs,enqueuedMs,submitMs,returnedMs,queueDepth,queueFull,inputOk,accepted\n";
    const Time start = rows.front().deadline;
    std::size_t full = 0, peak = 0, accepted = 0;
    double oldestMs = 0.0, maxDeadlineMissMs = 0.0;
    for (const auto& row : rows) {
        csv << row.sourceId << ',' << milliseconds(start, row.readStart) << ','
            << milliseconds(start, row.ready) << ',' << milliseconds(start, row.deadline) << ','
            << milliseconds(start, row.offered) << ',' << milliseconds(start, row.enqueued) << ','
            << milliseconds(start, row.submitted) << ',' << milliseconds(start, row.returned) << ','
            << row.queueDepth << ',' << row.queueFull << ',' << row.inputOk << ',' << row.accepted << '\n';
        full += row.queueFull ? 1U : 0U;
        accepted += row.accepted ? 1U : 0U;
        peak = std::max(peak, row.queueDepth);
        oldestMs = std::max(oldestMs, milliseconds(row.enqueued, row.submitted));
        maxDeadlineMissMs = std::max(maxDeadlineMissMs, milliseconds(row.deadline, row.offered));
    }
    const auto hz = [&](Time begin, Time end) {
        const double elapsed = milliseconds(begin, end);
        return elapsed > 0.0 ? 1000.0 * (rows.size() - 1) / elapsed : 0.0;
    };
    LogInfo("TRACKING_V3_PACED_SUMMARY periodMs={} submitted={} accepted={} offerHz={:.3f} enqueueHz={:.3f} returnHz={:.3f} queueFull={} queuePeak={} maxQueueAgeMs={:.2f} maxOfferLatenessMs={:.2f}",
        periodMs, rows.size(), accepted, hz(rows.front().offered, rows.back().offered),
        hz(rows.front().enqueued, rows.back().enqueued), hz(rows.front().returned, rows.back().returned),
        full, peak, oldestMs, maxDeadlineMissMs);
    return static_cast<bool>(csv);
}

mastercontrol::MeshData joinChunks(const mastercontrol::ScanChunkMesh& chunks)
{
    mastercontrol::MeshData combined;
    auto& [vertices, colors, normals, faces] = combined;
    for (const auto& entry : chunks) {
        const auto& [v, c, n, f] = entry.second;
        const int offset = static_cast<int>(vertices.size());
        vertices.insert(vertices.end(), v.begin(), v.end());
        colors.insert(colors.end(), c.begin(), c.end());
        normals.insert(normals.end(), n.begin(), n.end());
        for (const auto& face : f) {
            faces.push_back(face.array() + offset);
        }
    }
    return combined;
}

} // namespace

int RunTrackingV3PacedReplay(const std::string& path, int first, int last,
                            const std::string& jsonConfig, cv::Mat& cameraQ,
                            int periodMs, int finishTimeoutMs,
                            mastercontrol::MeshData* finalMesh,
                            mastercontrol::MeshData* accumulatedChunks,
                            mastercontrol::MeshData* resyncChunks,
                            int slowCallbackMs, int pauseOnLastFrameMs)
{
    if (first < 0 || last < first || periodMs <= 0) return 2;
    bool accepted = false;
    bool sawFullSync = false;
    std::atomic<int> latestSubmitted{first - 1};
    mastercontrol::ScanChunkMesh chunks;
    SlamInterface slam;
    if (!slam.Init(jsonConfig)) return 3;
    slam.SetCameraMatrix(cameraQ);
    slam.SetTrackingStatusCallback([&](bool ok) { accepted = ok; });
    slam.SetOptimizationVisualCallback([&](const mastercontrol::OptimizationVisualEvent& event) {
        LogInfo("TRACKING_V3_PACED_OPTIMIZATION_VISUAL reason={} epoch={} version={} cursor={} "
                "latestSubmittedSource={} edges={} updatedFrames={} preMm={:.3f} postMm={:.3f} solveMs={:.3f}",
            event.triggerReason, event.sessionEpoch, event.newGlobalVersion,
            event.snapshotCommitOrdinal, latestSubmitted.load(), event.loopEdges.size(),
            event.frameUpdates.size(), event.preMaxSurfaceErrMm,
            event.postMaxSurfaceErrMm, event.solverTimeMs);
    });
    slam.SetChunkColorMeshCallback([&](auto& updates, auto&, int frameId) {
        if (slowCallbackMs > 0 && frameId >= 0) {
            std::this_thread::sleep_for(std::chrono::milliseconds(slowCallbackMs));
        }
        if (frameId == mastercontrol::kMcChunkFullSyncFrameId) {
            if (resyncChunks) *resyncChunks = joinChunks(updates);
            sawFullSync = true;
        } else if (accumulatedChunks) {
            for (auto& entry : updates) {
                if (std::get<0>(entry.second).empty()) chunks.erase(entry.first);
                else chunks.insert_or_assign(entry.first, std::move(entry.second));
            }
        }
    });
    if (!slam.Start()) return 4;

    std::vector<FrameTiming> timings;
    timings.reserve(static_cast<std::size_t>(last - first) + 1U);
    ReplayIngress ingress;
    std::thread producer(offerFrames, std::ref(ingress), std::filesystem::path(path),
                         first, last, periodMs);
    PreparedFrame frame;
    std::thread pauseRequest;
    bool pauseOk = true;
    try {
        while (ingress.take(frame)) {
            accepted = false;
            latestSubmitted.store(frame.timing.sourceId);
            frame.timing.submitted = Clock::now();
            if (frame.timing.sourceId == last && pauseOnLastFrameMs > 0) {
                pauseRequest = std::thread([&, due = frame.timing.submitted] {
                    std::this_thread::sleep_until(due + std::chrono::milliseconds(pauseOnLastFrameMs));
                    const auto begin = Clock::now();
                    LogInfo("TRACKING_V3_PACED_PAUSE_REQUEST sourceId={}", last);
                    pauseOk = slam.Pause();
                    LogInfo("TRACKING_V3_PACED_PAUSE_RETURN sourceId={} ok={} ms={:.3f}",
                        last, pauseOk, milliseconds(begin, Clock::now()));
                });
            }
            frame.timing.inputOk = slam.InputFrameMat(frame.xyz, frame.rgb, frame.normals,
                                                      frame.mask, frame.timing.sourceId);
            frame.timing.returned = Clock::now();
            frame.timing.accepted = accepted;
            timings.push_back(frame.timing);
        }
    } catch (...) {
        ingress.close();
        producer.join();
        if (pauseRequest.joinable()) pauseRequest.join();
        throw;
    }
    producer.join();
    if (pauseRequest.joinable()) pauseRequest.join();

    const bool logOk = recordTiming(timings, periodMs);
    const bool complete = timings.size() == static_cast<std::size_t>(last - first) + 1U &&
        std::all_of(timings.begin(), timings.end(), [](const auto& t) { return t.inputOk; });
    const bool finished = slam.Finish(finishTimeoutMs);
    const bool meshOk = finalMesh == nullptr || (finished && slam.GetFusionData(*finalMesh, true, true));
    if (finished && accumulatedChunks) {
        *accumulatedChunks = joinChunks(chunks);
        if (!chunks.empty() && resyncChunks) {
            (void)slam.EmitFullChunkColorMeshSnapshot();
            LogInfo("TRACKING_V3_PACED_CHUNK_EXPORT accumulatedBlocks={} fullSync={}", chunks.size(), sawFullSync);
        }
    }
    const bool stopped = slam.Stop();
    return complete && logOk && finished && meshOk && stopped && pauseOk ? 0 : 5;
}
