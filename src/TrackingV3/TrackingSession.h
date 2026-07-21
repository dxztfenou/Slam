#pragma once

#include "TrackingV3/Commit/AcceptedFrameCommitCoordinator.h"
#include "TrackingV3/Commit/AcceptedFrameStore.h"
#include "TrackingV3/FrameIngressStage.h"
#include "TrackingV3/Pipeline/TrackingPipeline.h"

#include <cstddef>
#include <memory>

namespace aidite::slam::tracking_v3 {

class TrackingSession {
public:
    TrackingStatusCode installPipeline(std::unique_ptr<TrackingPipeline> pipeline);
    TrackingResult<SurfaceFrame> processIngress(const FrameIngressInput& input);
    TrackingResult<TrackingPipelineResult> processFrame(const FrameIngressInput& input,
                                                        const ComputeContext& context);
    TrackingResult<TrackingPipelineResult> processFrame(const SurfaceFrame& frame,
                                                        const ComputeContext& context);
    TrackingResult<AcceptedFrameRecord> replayDegradedAcceptedFrame();

    TrackingStatusCode openInput() noexcept;
    TrackingStatusCode pauseInput() noexcept;
    TrackingStatusCode finishInput(int timeoutMs) noexcept;
    TrackingStatusCode cancelInput() noexcept;

    bool acceptsInput() const noexcept;
    int lastFinishTimeoutMs() const noexcept;
    std::size_t drainCount() const noexcept;
    std::size_t flushCount() const noexcept;
    std::size_t cancelCount() const noexcept;

    std::size_t processedFrameCount() const noexcept;
    int lastFrameId() const noexcept;
    bool hasPipeline() const noexcept;
    AcceptedFrameStore& acceptedFrames() noexcept;
    const AcceptedFrameStore& acceptedFrames() const noexcept;
    AcceptedFrameCommitCoordinator& acceptedFrameCommitCoordinator() noexcept;

private:
    FrameIngressStage ingress_;
    std::unique_ptr<TrackingPipeline> pipeline_;
    std::size_t processedFrameCount_ = 0;
    int lastFrameId_ = -1;
    bool acceptsInput_ = false;
    int lastFinishTimeoutMs_ = 0;
    std::size_t drainCount_ = 0;
    std::size_t flushCount_ = 0;
    std::size_t cancelCount_ = 0;
    AcceptedFrameStore acceptedFrames_{};
    AcceptedFrameCommitCoordinator acceptedFrameCommitCoordinator_{acceptedFrames_};
};

} // namespace aidite::slam::tracking_v3
