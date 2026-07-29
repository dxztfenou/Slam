#pragma once

#include "TrackingV3/Lifecycle/ScanLifecycleStateMachine.h"
#include "TrackingV3/Metrics/StreamingTrackingMetricsSink.h"
#include "TrackingV3/Metrics/TrackingMetricsSink.h"
#include "TrackingV3/Optimization/OptimizationScheduler.h"
#include "TrackingV3/Publish/ResultPublisher.h"
#include "TrackingV3/Publish/StreamingResultPublisher.h"
#include "TrackingV3/Source/FrameSourceDiagnostics.h"
#include "TrackingV3/TrackingSession.h"

#include <cstddef>
#include <memory>

namespace aidite::slam::tracking_v3 {

struct TrackingFacadeSummary {
    ScanLifecycleState lifecycleState = ScanLifecycleState::Idle;
    OptimizationMode optimizationMode = OptimizationMode::Mode00;
    std::size_t processedFrameCount = 0;
    int lastFrameId = -1;
    std::size_t historySize = 0;
    bool acceptingInput = false;
    int lastFinishTimeoutMs = 0;
    std::size_t drainCount = 0;
    std::size_t flushCount = 0;
    std::size_t cancelCount = 0;
    std::size_t schedulerEventCount = 0;
    std::size_t trackingRiskEventCount = 0;
    std::size_t frameAcceptedEventCount = 0;
    std::size_t stopEventCount = 0;
    std::size_t frameSummaryCount = 0;
    std::size_t frameSourceSummaryCount = 0;
    std::size_t publishCount = 0;
};

class TrackingFacade {
public:
    TrackingStatusCode init();
    TrackingStatusCode start();
    TrackingStatusCode pause();
    TrackingStatusCode finish(int timeoutMs);
    TrackingStatusCode stop();
    TrackingStatusCode installPipeline(std::unique_ptr<TrackingPipeline> pipeline);
    TrackingStatusCode installSessionServices(
        TrackingMetricsSink& metricsSink,
        ResultPublisher& resultPublisher,
        OptimizationScheduler& optimizationScheduler,
        StreamingTrackingMetricsSink* streamingMetricsSink = nullptr,
        StreamingResultPublisher* streamingResultPublisher = nullptr);
    TrackingResult<TrackingPipelineResult> processFrame(const FrameIngressInput& input,
                                                        const ComputeContext& context);
    TrackingResult<TrackingPipelineResult> processFrame(const SurfaceFrame& frame,
                                                        const ComputeContext& context);
    TrackingStatusCode replayDegradedAcceptedFrame();

    TrackingStatusCode setOptimizationMode(OptimizationMode mode);
    TrackingStatusCode requestOptimization(OptimizationRequestKind kind,
                                           bool fullResync = false);
    TrackingStatusCode publishFrameSourceSummary(const FrameSourceDiagnostics& diagnostics);
    OptimizationMode optimizationMode() const noexcept;
    ScanLifecycleState lifecycleState() const noexcept;
    bool canAcceptFrameInput() const noexcept;
    TrackingFacadeSummary snapshotSummary() const noexcept;

    const ScanLifecycleStateMachine& lifecycle() const noexcept;
    const OptimizationScheduler* scheduler() const noexcept;
    AcceptedFrameStore& acceptedFrames() noexcept;
    const AcceptedFrameStore& acceptedFrames() const noexcept;
    AcceptedFrameCommitCoordinator& acceptedFrameCommitCoordinator() noexcept;
    const TrackingSession& session() const noexcept;
    const StreamingTrackingMetricsSink* streamingMetricsSink() const noexcept;
    const StreamingResultPublisher* streamingResultPublisher() const noexcept;

private:
    ScanLifecycleStateMachine lifecycle_;
    TrackingSession session_;
    TrackingMetricsSink* metricsSink_ = nullptr;
    ResultPublisher* resultPublisher_ = nullptr;
    OptimizationScheduler* optimizationScheduler_ = nullptr;
    StreamingTrackingMetricsSink* streamingMetricsSink_ = nullptr;
    StreamingResultPublisher* streamingResultPublisher_ = nullptr;
};

} // namespace aidite::slam::tracking_v3
