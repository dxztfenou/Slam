#include "TrackingV3/Runner/TrackingV3ContractRunner.h"

#include "TrackingV3/Source/SyntheticSurfaceFrameSource.h"

namespace aidite::slam::tracking_v3 {

namespace {

TrackingV3ContractRunSummary toContractRunSummary(const SourceDrivenTrackingRuntimeSummary& runtimeSummary) noexcept
{
    TrackingV3ContractRunSummary summary;
    summary.initStatus = runtimeSummary.initStatus;
    summary.startStatus = runtimeSummary.startStatus;
    summary.frameStatus = runtimeSummary.frameStatus;
    summary.stopStatus = runtimeSummary.stopStatus;
    summary.frameCompleted = runtimeSummary.frameCompleted;
    summary.frameId = runtimeSummary.frameId;
    summary.sourceDiagnostics = runtimeSummary.sourceDiagnostics;

    const auto& facadeSummary = runtimeSummary.facadeSummary;
    summary.optimizationMode = facadeSummary.optimizationMode;
    summary.processedFrameCount = facadeSummary.processedFrameCount;
    summary.lastFrameId = facadeSummary.lastFrameId;
    summary.historySize = facadeSummary.historySize;
    summary.schedulerEventCount = facadeSummary.schedulerEventCount;
    summary.trackingRiskEventCount = facadeSummary.trackingRiskEventCount;
    summary.frameAcceptedEventCount = facadeSummary.frameAcceptedEventCount;
    summary.stopEventCount = facadeSummary.stopEventCount;
    summary.frameSummaryCount = facadeSummary.frameSummaryCount;
    summary.frameSourceSummaryCount = facadeSummary.frameSourceSummaryCount;
    summary.publishCount = facadeSummary.publishCount;
    return summary;
}

} // namespace

TrackingV3ContractRunner::TrackingV3ContractRunner(OptimizationMode mode)
{
    facade_.setOptimizationMode(mode);
}

TrackingResult<TrackingV3ContractRunSummary> TrackingV3ContractRunner::runSequence(
    const std::vector<TrackingV3ContractFrameSpec>& frames,
    const ComputeContext& context)
{
    std::vector<SyntheticSurfaceFrameSpec> syntheticFrames;
    syntheticFrames.reserve(frames.size());
    for (const auto& frame : frames) {
        syntheticFrames.push_back({frame.frameId, frame.timestampNs, frame.width, frame.height});
    }

    SyntheticSurfaceFrameSource source(std::move(syntheticFrames));
    return run(source, context);
}

TrackingResult<TrackingV3ContractRunSummary> TrackingV3ContractRunner::run(SurfaceFrameSource& source,
                                                                           const ComputeContext& context)
{
    SourceDrivenTrackingRuntime runtime;
    auto runtimeResult = runtime.run(facade_, source, context);
    const TrackingV3ContractRunSummary summary = toContractRunSummary(runtimeResult.value);

    if (!runtimeResult) {
        auto failure = TrackingResult<TrackingV3ContractRunSummary>::failure(
            runtimeResult.code,
            runtimeResult.error.module,
            runtimeResult.error.reason,
            runtimeResult.error.legacyCode);
        failure.value = summary;
        return failure;
    }

    return TrackingResult<TrackingV3ContractRunSummary>::success(summary);
}

TrackingFacade& TrackingV3ContractRunner::facade() noexcept
{
    return facade_;
}

const TrackingFacade& TrackingV3ContractRunner::facade() const noexcept
{
    return facade_;
}

} // namespace aidite::slam::tracking_v3
