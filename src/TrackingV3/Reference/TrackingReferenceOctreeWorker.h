#pragma once

#include "TrackingV3/Map/SurfaceMap.h"

#include <chrono>
#include <condition_variable>
#include <deque>
#include <mutex>
#include <optional>
#include <thread>

namespace aidite::slam::tracking_v3 {

class LegacyOctreeTsdfBackend;

// The runtime serializes callers. The worker is the only octree user while a
// job is in flight; synchronous CPU reference reads and final export first drain.
class TrackingReferenceOctreeWorker final {
public:
    explicit TrackingReferenceOctreeWorker(SurfaceMap& map);
    ~TrackingReferenceOctreeWorker();

    // False means the request borrows data that cannot be moved to this thread.
    bool enqueue(const SurfaceMapIntegrationRequest& request, uint64_t ordinal);
    TrackingStatusCode drain(int timeoutMs);
    int integratedFrames() const;
    int skippedInputFrames() const;
    void log(double residentUpdateSeconds) const;
    bool enableRealtimeChunks(int interval, int minIntegratedFrames);
    void setMeshCallback(SurfaceMeshCallback callback);
    void flushRealtimeChunks(int frameId, const Eigen::Matrix4f& pose);
    SurfaceMeshChunks fullRealtimeChunks();
    TrackingStatusCode drainMeshCallbacks(int timeoutMs);

private:
    using Clock = std::chrono::steady_clock;
    struct Job {
        SurfaceMapIntegrationRequest request;
        FrameHandle frame;
        std::optional<SurfaceFrame> guide;
        uint64_t ordinal = 0;
        Clock::time_point enqueued{};
    };

    void run();
    void publishMeshes();
    void collectRealtimeChunks(int frameId, const Eigen::Matrix4f& pose);

    SurfaceMap& map_;
    mutable std::mutex mutex_;
    std::condition_variable wake_;
    std::deque<Job> queue_;
    bool busy_ = false;
    bool closing_ = false;
    std::size_t enqueued_ = 0;
    int integrated_ = 0;
    int skippedNoValid_ = 0;
    int skippedNoConsistent_ = 0;
    int failed_ = 0;
    std::size_t peak_ = 0;
    std::size_t full_ = 0;
    uint64_t lastApplied_ = 0;
    uint64_t lastConsumed_ = 0;
    double maxQueueAgeMs_ = 0.0;
    double waitSec_ = 0.0;
    double guideCopySec_ = 0.0;
    double integrationSec_ = 0.0;
    TrackingStatusCode failure_ = TrackingStatusCode::Ok;
    LegacyOctreeTsdfBackend* realtimeMap_ = nullptr;
    int meshInterval_ = 1;
    int minMeshFrames_ = 1;
    SurfaceMeshCallback meshCallback_;
    SurfaceMeshChunks pendingChunks_;
    Eigen::Matrix4f pendingMeshPose_ = Eigen::Matrix4f::Identity();
    int pendingMeshFrame_ = -1;
    std::size_t meshBatches_ = 0;
    std::size_t meshMerged_ = 0;
    std::size_t meshPendingPeak_ = 0;
    double meshExtractSec_ = 0.0;
    double meshCallbackSec_ = 0.0;
    bool meshPublishing_ = false;
    bool meshClosing_ = false;
    TrackingStatusCode meshFailure_ = TrackingStatusCode::Ok;
    std::thread worker_;
    std::thread meshPublisher_;
};

} // namespace aidite::slam::tracking_v3
