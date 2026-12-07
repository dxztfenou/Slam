#pragma once

#include "SlamInterface.h"

#include <atomic>
#include <condition_variable>
#include <deque>
#include <filesystem>
#include <memory>
#include <mutex>
#include <optional>
#include <thread>
#include <variant>

namespace slam_viewer {

enum class InputSource { Directory, SimulatedLive };

struct ReplayOptions {
    std::filesystem::path directory;
    std::filesystem::path config;
    std::filesystem::path calibration;
    int first = 45;
    int last = 710;
    int delayMs = 40;
    InputSource source = InputSource::Directory;
    bool useDemoConfig = true;
};

struct ScanFrame {
    int id = -1;
    cv::Mat xyz, bgr, normals, mask;
};

// A source runs on the session worker, with owned Mats and increasing source
// IDs. A device SDK can supply these frames from its own capture callback.
class ScanFrameSource {
public:
    virtual ~ScanFrameSource() = default;
    virtual cv::Mat cameraQ() = 0;
    // No frame means end of stream. Blocking sources must honor cancellation.
    virtual std::optional<ScanFrame> next(const std::atomic_bool& cancel) = 0;
};

using SceneEvent = std::variant<mastercontrol::FramePointCloudEvent, mastercontrol::OptimizationVisualEvent>;

struct ReplayStatus {
    enum class Stage { Loading, Running, Finalizing, Done, Error };
    Stage stage = Stage::Loading;
    int source = -1;
    int submitted = 0;
    int accepted = 0;
    double returnHz = 0.0;
    double inputP99Ms = 0.0;
    bool tracking = false;
    bool paused = false;
    std::string message;
};

// The consumer takes ownership of a batch at a time. No decoding, drawing or
// playback control runs on the DLL publisher.
class ReplaySession final {
public:
    explicit ReplaySession(ReplayOptions options, std::unique_ptr<ScanFrameSource> source = {});
    ~ReplaySession();
    void togglePause();
    void step();
    void setDelay(int ms);
    void finishInput();
    std::deque<SceneEvent> takeEvents();
    ReplayStatus status() const;

private:
    void run(const ReplayOptions& options, std::unique_ptr<ScanFrameSource> source);
    void post(SceneEvent event);

    mutable std::mutex mutex_;
    std::condition_variable wake_;
    std::deque<SceneEvent> events_;
    ReplayStatus status_;
    bool exit_ = false;
    bool finish_ = false;
    std::atomic_bool cancelRead_ = false;
    bool step_ = false;
    int delayMs_;
    std::thread worker_;
};

} // namespace slam_viewer
