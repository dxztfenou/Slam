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
    const TrackingStatusCode status = lifecycle_.start();
    if (status == TrackingStatusCode::Ok) {
        return session_.openInput();
    }
    return status;
}

TrackingStatusCode TrackingFacade::pause()
{
    const TrackingStatusCode status = lifecycle_.pause();
    if (status == TrackingStatusCode::Ok) {
        return session_.pauseInput();
    }
    return status;
}

TrackingStatusCode TrackingFacade::finish(int timeoutMs)
{
    const TrackingStatusCode status = lifecycle_.finish(timeoutMs);
    if (status != TrackingStatusCode::Ok) {
        return status;
    }
    const TrackingStatusCode finishInputStatus = session_.finishInput(timeoutMs);
    if (finishInputStatus != TrackingStatusCode::Ok) {
        return finishInputStatus;
    }
    if (status == TrackingStatusCode::Ok && optimizationScheduler_ != nullptr) {
        optimizationScheduler_->notifyFinishRequested();
    }
    return status;
}

TrackingStatusCode TrackingFacade::stop()
{
    const TrackingStatusCode status = lifecycle_.stop();
    if (status != TrackingStatusCode::Ok) {
        return status;
    }
    const TrackingStatusCode cancelInputStatus = session_.cancelInput();
    if (cancelInputStatus != TrackingStatusCode::Ok) {
        return cancelInputStatus;
    }
    if (optimizationScheduler_ != nullptr) {
        optimizationScheduler_->notifyStopRequested();
    }
    return status;
}

TrackingStatusCode TrackingFacade::installPipeline(std::unique_ptr<TrackingPipeline> pipeline)
{
    return session_.installPipeline(std::move(pipeline));
}

TrackingStatusCode TrackingFacade::installSessionServices(
    TrackingMetricsSink& metricsSink,
    ResultPublisher& resultPublisher,
    OptimizationScheduler& optimizationScheduler,
    StreamingTrackingMetricsSink* streamingMetricsSink,
    StreamingResultPublisher* streamingResultPublisher)
{
    metricsSink_ = &metricsSink;
    resultPublisher_ = &resultPublisher;
    optimizationScheduler_ = &optimizationScheduler;
    streamingMetricsSink_ = streamingMetricsSink;
    streamingResultPublisher_ = streamingResultPublisher;
    return TrackingStatusCode::Ok;
}

TrackingResult<TrackingPipelineResult> TrackingFacade::processFrame(const FrameIngressInput& input,
                                                                    const ComputeContext& context)
{
    if (!canAcceptFrameInput()) {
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
    if (!canAcceptFrameInput()) {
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
    if (optimizationScheduler_ == nullptr) {
        return TrackingStatusCode::InvalidInput;
    }
    return optimizationScheduler_->setOptimizationMode(mode);
}

TrackingStatusCode TrackingFacade::publishFrameSourceSummary(const FrameSourceDiagnostics& diagnostics)
{
    if (metricsSink_ == nullptr) {
        return TrackingStatusCode::InvalidInput;
    }
    TrackingFrameSourceSummary sourceSummary;
    sourceSummary.diagnostics = diagnostics;
    return metricsSink_->publishFrameSourceSummary(sourceSummary);
}

OptimizationMode TrackingFacade::optimizationMode() const noexcept
{
    return optimizationScheduler_ != nullptr ? optimizationScheduler_->mode()
                                             : OptimizationMode::Mode00;
}

TrackingFacadeSummary TrackingFacade::snapshotSummary() const noexcept
{
    TrackingFacadeSummary summary;
    summary.lifecycleState = lifecycle_.state();
    summary.optimizationMode = optimizationMode();
    summary.processedFrameCount = session_.processedFrameCount();
    summary.lastFrameId = session_.lastFrameId();
    summary.historySize = session_.acceptedFrames().summary().committedCount;
    summary.acceptingInput = session_.acceptsInput();
    summary.lastFinishTimeoutMs = session_.lastFinishTimeoutMs();
    summary.drainCount = session_.drainCount();
    summary.flushCount = session_.flushCount();
    summary.cancelCount = session_.cancelCount();
    if (optimizationScheduler_ != nullptr) {
        summary.schedulerEventCount = optimizationScheduler_->eventCount();
        summary.trackingRiskEventCount =
            countEvents(*optimizationScheduler_, OptimizationEventType::TrackingRisk);
        summary.frameAcceptedEventCount =
            countEvents(*optimizationScheduler_, OptimizationEventType::FrameAccepted);
        summary.stopEventCount =
            countEvents(*optimizationScheduler_, OptimizationEventType::StopRequested);
    }
    if (streamingMetricsSink_ != nullptr) {
        summary.frameSummaryCount = streamingMetricsSink_->frameSummaryCount();
        summary.frameSourceSummaryCount =
            streamingMetricsSink_->frameSourceSummaryCount();
    }
    if (streamingResultPublisher_ != nullptr) {
        summary.publishCount = streamingResultPublisher_->publishCount();
    }
    return summary;
}

ScanLifecycleState TrackingFacade::lifecycleState() const noexcept
{
    return lifecycle_.state();
}

bool TrackingFacade::canAcceptFrameInput() const noexcept
{
    return lifecycle_.state() == ScanLifecycleState::Running &&
        session_.acceptsInput();
}

const ScanLifecycleStateMachine& TrackingFacade::lifecycle() const noexcept
{
    return lifecycle_;
}

const OptimizationScheduler* TrackingFacade::scheduler() const noexcept
{
    return optimizationScheduler_;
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

const StreamingTrackingMetricsSink*
TrackingFacade::streamingMetricsSink() const noexcept
{
    return streamingMetricsSink_;
}

const StreamingResultPublisher*
TrackingFacade::streamingResultPublisher() const noexcept
{
    return streamingResultPublisher_;
}

} // namespace aidite::slam::tracking_v3
