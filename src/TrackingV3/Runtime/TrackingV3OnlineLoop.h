#pragma once

#include "Interface/SlamInterface.h"

#include <memory>

namespace aidite::slam::tracking_v3 {

struct AcceptedFrameRecord;
struct BatchEndLoopClosureOptions;
struct BatchEndLoopClosureResult;
struct OnlineLoopOptions;
class BasicTrackingPipeline;

// Keeps asynchronous global publication out of the native tracking map.
class TrackingV3OnlineLoop final {
public:
    TrackingV3OnlineLoop(const OnlineLoopOptions& options,
                         BatchEndLoopClosureOptions batchOptions);
    ~TrackingV3OnlineLoop();

    void setFrameCallback(mastercontrol::FramePointCloudCallbackPtr callback);
    void setOptimizationCallback(mastercontrol::OptimizationVisualCallbackPtr callback);
    void copyCallbacksTo(TrackingV3OnlineLoop& target) const;
    void setModeEnabled(bool enabled);
    void resume();
    bool suspend(int timeoutMs = -1);
    void cancel();
    bool wantsFrames() const;
    void notifyTrackingOutcome(bool accepted, bool previouslyTracking);
    void enqueue(AcceptedFrameRecord record);
    void publishFinal(BatchEndLoopClosureResult result, const Eigen::Matrix4f& cursorLocal);
    bool drainFinal(int timeoutMs = -1);
    void refreshTrackingAnchors(BasicTrackingPipeline& pipeline) const;
    void copyLastOnlinePoses(const std::vector<AcceptedFrameRecord>& records,
                             BatchEndLoopClosureResult& result) const;

private:
    struct State;
    std::shared_ptr<State> state_;
};

} // namespace aidite::slam::tracking_v3
