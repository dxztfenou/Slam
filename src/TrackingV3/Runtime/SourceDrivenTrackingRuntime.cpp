#include "TrackingV3/Runtime/SourceDrivenTrackingRuntime.h"

namespace aidite::slam::tracking_v3 {

namespace {

constexpr const char* kRuntimeModule = "SourceDrivenTrackingRuntime";

bool isFatalFrameResult(const TrackingResult<TrackingPipelineResult>& result,
                        int sourceFrameId) noexcept
{
    if (result.code != TrackingStatusCode::InvalidInput) {
        return false;
    }
    if (result.value.frameId != sourceFrameId) {
        return true;
    }
    return result.value.decision.type == TrackingDecisionType::Accepted;
}

} // namespace

TrackingResult<SourceDrivenTrackingRuntimeSummary> SourceDrivenTrackingRuntime::run(
    TrackingFacade& facade,
    SurfaceFrameSource& source,
    const ComputeContext& context) const
{
    return runInternal(facade, source, context);
}

TrackingResult<SourceDrivenTrackingRuntimeSummary> SourceDrivenTrackingRuntime::runInternal(
    TrackingFacade& facade,
    SurfaceFrameSource& source,
    const ComputeContext& context) const
{
    SourceDrivenTrackingRuntimeSummary summary;
    summary.facadeSummary = facade.snapshotSummary();

    summary.initStatus = facade.init();
    if (summary.initStatus != TrackingStatusCode::Ok) {
        (void)publishSourceSummary(facade, summary.sourceDiagnostics);
        return TrackingResult<SourceDrivenTrackingRuntimeSummary>::failure(
            summary.initStatus,
            kRuntimeModule,
            "failed to initialize TrackingFacade");
    }

    summary.startStatus = facade.start();
    if (summary.startStatus != TrackingStatusCode::Ok) {
        (void)publishSourceSummary(facade, summary.sourceDiagnostics);
        return TrackingResult<SourceDrivenTrackingRuntimeSummary>::failure(
            summary.startStatus,
            kRuntimeModule,
            "failed to start TrackingFacade");
    }

    TrackingResult<TrackingPipelineResult> frameResult =
        TrackingResult<TrackingPipelineResult>::failure(TrackingStatusCode::NotImplemented,
                                                        kRuntimeModule,
                                                        "no frames processed");
    bool processedAnyFrame = false;

    for (;;) {
        auto sourceFrame = source.nextFrame();
        if (!sourceFrame) {
            summary.sourceDiagnostics.recordFailure();
            summary.frameId = sourceFrame.value.frameId;
            summary.frameStatus = sourceFrame.code;
            summary.frameCompleted = false;
            summary.stopStatus = facade.stop();
            (void)publishSourceSummary(facade, summary.sourceDiagnostics);
            summary = snapshotSummary(facade, summary);

            return TrackingResult<SourceDrivenTrackingRuntimeSummary>::failure(
                sourceFrame.code,
                kRuntimeModule,
                sourceFrame.error.reason,
                sourceFrame.error.legacyCode);
        }

        if (!sourceFrame.value.frame.has_value()) {
            summary.sourceDiagnostics.recordExhausted();
            break;
        }

        summary.sourceDiagnostics.recordFrame(sourceFrame.value.frame->source().kind);
        processedAnyFrame = true;
        summary.frameId = sourceFrame.value.frameId;

        frameResult = facade.processFrame(*sourceFrame.value.frame, context);
        if (isFatalFrameResult(frameResult, summary.frameId)) {
            summary.frameStatus = frameResult.code;
            summary.frameCompleted = false;
            summary.sourceDiagnostics.recordFailure();
            summary.stopStatus = facade.stop();
            (void)publishSourceSummary(facade, summary.sourceDiagnostics);
            summary = snapshotSummary(facade, summary);

            return TrackingResult<SourceDrivenTrackingRuntimeSummary>::failure(
                frameResult.code,
                kRuntimeModule,
                frameResult.error.reason,
                frameResult.error.legacyCode);
        }

        summary.frameStatus = frameResult.value.status;
        summary.frameCompleted = frameResult.value.completed;
        summary.lastPipelineResult = frameResult.value;
    }

    if (!processedAnyFrame) {
        summary.frameStatus = TrackingStatusCode::InvalidInput;
        summary.frameCompleted = false;
        summary.stopStatus = facade.stop();
        (void)publishSourceSummary(facade, summary.sourceDiagnostics);
        summary = snapshotSummary(facade, summary);

        return TrackingResult<SourceDrivenTrackingRuntimeSummary>::failure(
            TrackingStatusCode::InvalidInput,
            kRuntimeModule,
            "source-driven runtime requires at least one frame");
    }

    summary.stopStatus = facade.stop();
    (void)publishSourceSummary(facade, summary.sourceDiagnostics);
    summary = snapshotSummary(facade, summary);

    if (summary.stopStatus != TrackingStatusCode::Ok) {
        return TrackingResult<SourceDrivenTrackingRuntimeSummary>::failure(
            summary.stopStatus,
            kRuntimeModule,
            "failed to stop TrackingFacade after source-driven run");
    }

    return TrackingResult<SourceDrivenTrackingRuntimeSummary>::success(summary);
}

TrackingStatusCode SourceDrivenTrackingRuntime::publishSourceSummary(
    TrackingFacade& facade,
    const FrameSourceDiagnostics& diagnostics) const
{
    return facade.publishFrameSourceSummary(diagnostics);
}

SourceDrivenTrackingRuntimeSummary SourceDrivenTrackingRuntime::snapshotSummary(
    TrackingFacade& facade,
    const SourceDrivenTrackingRuntimeSummary& partial) const noexcept
{
    SourceDrivenTrackingRuntimeSummary summary = partial;
    summary.facadeSummary = facade.snapshotSummary();
    return summary;
}

} // namespace aidite::slam::tracking_v3
