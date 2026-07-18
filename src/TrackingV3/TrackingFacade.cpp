#include "TrackingV3/TrackingFacade.h"

namespace aidite::slam::tracking_v3 {

namespace {

std::size_t countEvents(const OptimizationScheduler& scheduler, OptimizationEventType type) noexcept
{
    std::size_t count = 0;
    for (const auto& event : scheduler.events()) {
        if (event.type == type) {
            ++count;
        }
    }
    return count;
}

} // namespace

TrackingStatusCode TrackingFacade::init()
{
    return lifecycle_.init();
}

TrackingStatusCode TrackingFacade::start()
{
    return lifecycle_.start();
}

TrackingStatusCode TrackingFacade::pause()
{
    return lifecycle_.pause();
}

TrackingStatusCode TrackingFacade::finish(int timeoutMs)
{
    const TrackingStatusCode status = lifecycle_.finish(timeoutMs);
    if (status == TrackingStatusCode::Ok) {
        defaultComponents_.scheduler().notifyFinishRequested();
    }
    return status;
}

TrackingStatusCode TrackingFacade::stop()
{
    const TrackingStatusCode status = lifecycle_.stop();
    if (status == TrackingStatusCode::Ok) {
        defaultComponents_.scheduler().notifyStopRequested();
    }
    return status;
}

TrackingStatusCode TrackingFacade::installPipeline(std::unique_ptr<TrackingPipeline> pipeline)
{
    return session_.installPipeline(std::move(pipeline));
}

TrackingResult<TrackingPipelineResult> TrackingFacade::processFrame(const FrameIngressInput& input,
                                                                    const ComputeContext& context)
{
    if (lifecycle_.state() != ScanLifecycleState::Running) {
        TrackingPipelineResult result;
        result.frameId = input.frameId;
        result.status = TrackingStatusCode::InvalidInput;
        result.completed = false;
        result.decision.frameId = input.frameId;
        result.decision.type = TrackingDecisionType::Dropped;
        result.decision.reason = TrackingRiskReason::LegacyFailure;

        auto failure = TrackingResult<TrackingPipelineResult>::failure(TrackingStatusCode::InvalidInput,
                                                                       "TrackingFacade",
                                                                       "frame processing requires Running state");
        failure.value = result;
        return failure;
    }
    auto result = session_.processFrame(input, context);
    if (!result && session_.acceptedFrames().summary().degradedCount != 0U) {
        (void)lifecycle_.degrade();
    }
    return result;
}

TrackingResult<TrackingPipelineResult> TrackingFacade::processFrame(const SurfaceFrame& frame,
                                                                    const ComputeContext& context)
{
    if (lifecycle_.state() != ScanLifecycleState::Running) {
        TrackingPipelineResult result;
        result.frameId = frame.frameId();
        result.status = TrackingStatusCode::InvalidInput;
        result.completed = false;
        result.decision.frameId = frame.frameId();
        result.decision.type = TrackingDecisionType::Dropped;
        result.decision.reason = TrackingRiskReason::LegacyFailure;

        auto failure = TrackingResult<TrackingPipelineResult>::failure(TrackingStatusCode::InvalidInput,
                                                                       "TrackingFacade",
                                                                       "frame processing requires Running state");
        failure.value = result;
        return failure;
    }
    auto result = session_.processFrame(frame, context);
    if (!result && session_.acceptedFrames().summary().degradedCount != 0U) {
        (void)lifecycle_.degrade();
    }
    return result;
}

TrackingStatusCode TrackingFacade::replayDegradedAcceptedFrame()
{
    if (lifecycle_.state() != ScanLifecycleState::Degraded) {
        return TrackingStatusCode::InvalidInput;
    }

    const auto replayed = session_.replayDegradedAcceptedFrame();
    if (!replayed || replayed.value.state != AcceptedFrameRecordState::Committed) {
        return replayed.code;
    }
    return lifecycle_.replay();
}

TrackingStatusCode TrackingFacade::setOptimizationMode(OptimizationMode mode)
{
    return defaultComponents_.scheduler().setOptimizationMode(mode);
}

TrackingStatusCode TrackingFacade::publishFrameSourceSummary(const FrameSourceDiagnostics& diagnostics)
{
    TrackingFrameSourceSummary sourceSummary;
    sourceSummary.diagnostics = diagnostics;
    return defaultComponents_.metricsSink().publishFrameSourceSummary(sourceSummary);
}

OptimizationMode TrackingFacade::optimizationMode() const noexcept
{
    return defaultComponents_.scheduler().mode();
}

TrackingFacadeSummary TrackingFacade::snapshotSummary() const noexcept
{
    TrackingFacadeSummary summary;
    summary.lifecycleState = lifecycle_.state();
    summary.optimizationMode = optimizationMode();
    summary.processedFrameCount = session_.processedFrameCount();
    summary.lastFrameId = session_.lastFrameId();
    summary.historySize = session_.acceptedFrames().summary().committedCount;
    summary.schedulerEventCount = defaultComponents_.scheduler().eventCount();
    summary.trackingRiskEventCount =
        countEvents(defaultComponents_.scheduler(), OptimizationEventType::TrackingRisk);
    summary.frameAcceptedEventCount =
        countEvents(defaultComponents_.scheduler(), OptimizationEventType::FrameAccepted);
    summary.stopEventCount = countEvents(defaultComponents_.scheduler(), OptimizationEventType::StopRequested);
    summary.frameSummaryCount = defaultComponents_.metricsSink().frameSummaryCount();
    summary.frameSourceSummaryCount = defaultComponents_.metricsSink().frameSourceSummaryCount();
    summary.publishCount = defaultComponents_.publisher().publishCount();
    return summary;
}

ScanLifecycleState TrackingFacade::lifecycleState() const noexcept
{
    return lifecycle_.state();
}

const ScanLifecycleStateMachine& TrackingFacade::lifecycle() const noexcept
{
    return lifecycle_;
}

const OptimizationScheduler& TrackingFacade::scheduler() const noexcept
{
    return defaultComponents_.scheduler();
}

AcceptedFrameStore& TrackingFacade::acceptedFrames() noexcept
{
    return session_.acceptedFrames();
}

const AcceptedFrameStore& TrackingFacade::acceptedFrames() const noexcept
{
    return session_.acceptedFrames();
}

AcceptedFrameCommitCoordinator& TrackingFacade::acceptedFrameCommitCoordinator() noexcept
{
    return session_.acceptedFrameCommitCoordinator();
}

const TrackingSession& TrackingFacade::session() const noexcept
{
    return session_;
}

DefaultTrackingPipelineComponents& TrackingFacade::defaultComponents() noexcept
{
    return defaultComponents_;
}

const DefaultTrackingPipelineComponents& TrackingFacade::defaultComponents() const noexcept
{
    return defaultComponents_;
}

} // namespace aidite::slam::tracking_v3
