#include "TrackingV3/Runtime/SourceDrivenTrackingRuntime.h"

namespace aidite::slam::tracking_v3 {

namespace {

constexpr const char* kRuntimeModule = "SourceDrivenTrackingRuntime";

} // namespace

TrackingResult<SourceDrivenTrackingRuntimeSummary> SourceDrivenTrackingRuntime::run(
    TrackingFacade& facade,
    SurfaceFrameSource& source,
    const ComputeContext& context) const
{
    return runInternal(facade, source, nullptr, context);
}

TrackingResult<SourceDrivenTrackingRuntimeSummary> SourceDrivenTrackingRuntime::run(
    TrackingFacade& facade,
    SurfaceFrameSource& source,
    TrackingPipeline& pipeline,
    const ComputeContext& context) const
{
    return runInternal(facade, source, &pipeline, context);
}

TrackingResult<SourceDrivenTrackingRuntimeSummary> SourceDrivenTrackingRuntime::runInternal(
    TrackingFacade& facade,
    SurfaceFrameSource& source,
    TrackingPipeline* pipeline,
    const ComputeContext& context) const
{
    SourceDrivenTrackingRuntimeSummary summary;
    summary.facadeSummary = facade.snapshotSummary();

    summary.initStatus = facade.init();
    if (summary.initStatus != TrackingStatusCode::Ok) {
        (void)publishSourceSummary(facade, summary.sourceDiagnostics);
        auto failure = TrackingResult<SourceDrivenTrackingRuntimeSummary>::failure(
            summary.initStatus,
            kRuntimeModule,
            "failed to initialize TrackingFacade");
        failure.value = snapshotSummary(facade, summary);
        return failure;
    }

    summary.startStatus = facade.start();
    if (summary.startStatus != TrackingStatusCode::Ok) {
        (void)publishSourceSummary(facade, summary.sourceDiagnostics);
        auto failure = TrackingResult<SourceDrivenTrackingRuntimeSummary>::failure(
            summary.startStatus,
            kRuntimeModule,
            "failed to start TrackingFacade");
        failure.value = snapshotSummary(facade, summary);
        return failure;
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

            auto failure = TrackingResult<SourceDrivenTrackingRuntimeSummary>::failure(
                sourceFrame.code,
                kRuntimeModule,
                sourceFrame.error.reason,
                sourceFrame.error.legacyCode);
            failure.value = summary;
            return failure;
        }

        if (!sourceFrame.value.frame.has_value()) {
            summary.sourceDiagnostics.recordExhausted();
            break;
        }

        summary.sourceDiagnostics.recordFrame(sourceFrame.value.frame->source().kind);
        processedAnyFrame = true;
        summary.frameId = sourceFrame.value.frameId;

        frameResult = pipeline != nullptr
            ? facade.processFrame(*sourceFrame.value.frame, *pipeline, context)
            : facade.processFrame(*sourceFrame.value.frame, context);
        summary.frameStatus = frameResult.value.status;
        summary.frameCompleted = frameResult.value.completed;
        summary.lastPipelineResult = frameResult.value;

        if (frameResult.code == TrackingStatusCode::InvalidInput) {
            summary.sourceDiagnostics.recordFailure();
            summary.stopStatus = facade.stop();
            (void)publishSourceSummary(facade, summary.sourceDiagnostics);
            summary = snapshotSummary(facade, summary);

            auto failure = TrackingResult<SourceDrivenTrackingRuntimeSummary>::failure(
                frameResult.code,
                kRuntimeModule,
                frameResult.error.reason,
                frameResult.error.legacyCode);
            failure.value = summary;
            return failure;
        }
    }

    if (!processedAnyFrame) {
        summary.frameStatus = TrackingStatusCode::InvalidInput;
        summary.frameCompleted = false;
        summary.stopStatus = facade.stop();
        (void)publishSourceSummary(facade, summary.sourceDiagnostics);
        summary = snapshotSummary(facade, summary);

        auto failure = TrackingResult<SourceDrivenTrackingRuntimeSummary>::failure(
            TrackingStatusCode::InvalidInput,
            kRuntimeModule,
            "source-driven runtime requires at least one frame");
        failure.value = summary;
        return failure;
    }

    summary.stopStatus = facade.stop();
    (void)publishSourceSummary(facade, summary.sourceDiagnostics);
    summary = snapshotSummary(facade, summary);

    if (summary.stopStatus != TrackingStatusCode::Ok) {
        auto failure = TrackingResult<SourceDrivenTrackingRuntimeSummary>::failure(
            summary.stopStatus,
            kRuntimeModule,
            "failed to stop TrackingFacade after source-driven run");
        failure.value = summary;
        return failure;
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
