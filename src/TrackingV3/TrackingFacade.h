#pragma once

#include "TrackingV3/Lifecycle/ScanLifecycleStateMachine.h"
#include "TrackingV3/Optimization/OptimizationScheduler.h"
#include "TrackingV3/Pipeline/DefaultTrackingPipelineComponents.h"
#include "TrackingV3/Source/FrameSourceDiagnostics.h"
#include "TrackingV3/TrackingSession.h"

#include <cstddef>

namespace aidite::slam::tracking_v3 {

struct TrackingFacadeSummary {
    ScanLifecycleState lifecycleState = ScanLifecycleState::Idle;
    OptimizationMode optimizationMode = OptimizationMode::Mode00;
    std::size_t processedFrameCount = 0;
    int lastFrameId = -1;
    std::size_t historySize = 0;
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
    TrackingResult<TrackingPipelineResult> processFrame(const FrameIngressInput& input,
                                                        TrackingPipeline& pipeline,
                                                        const ComputeContext& context);
    TrackingResult<TrackingPipelineResult> processFrame(const FrameIngressInput& input,
                                                        const ComputeContext& context);
    TrackingResult<TrackingPipelineResult> processFrame(const SurfaceFrame& frame,
                                                        TrackingPipeline& pipeline,
                                                        const ComputeContext& context);
    TrackingResult<TrackingPipelineResult> processFrame(const SurfaceFrame& frame,
                                                        const ComputeContext& context);

    TrackingStatusCode setOptimizationMode(OptimizationMode mode);
    TrackingStatusCode publishFrameSourceSummary(const FrameSourceDiagnostics& diagnostics);
    OptimizationMode optimizationMode() const noexcept;
    ScanLifecycleState lifecycleState() const noexcept;
    TrackingFacadeSummary snapshotSummary() const noexcept;

    const ScanLifecycleStateMachine& lifecycle() const noexcept;
    const OptimizationScheduler& scheduler() const noexcept;
    const TrackingSession& session() const noexcept;
    DefaultTrackingPipelineComponents& defaultComponents() noexcept;
    const DefaultTrackingPipelineComponents& defaultComponents() const noexcept;

private:
    ScanLifecycleStateMachine lifecycle_;
    TrackingSession session_;
    DefaultTrackingPipelineComponents defaultComponents_;
};

} // namespace aidite::slam::tracking_v3
