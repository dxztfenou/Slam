#pragma once

#include "TrackingV3/Source/FrameSourceDiagnostics.h"
#include "TrackingV3/Source/SurfaceFrameSource.h"
#include "TrackingV3/Pipeline/TrackingPipeline.h"
#include "TrackingV3/TrackingFacade.h"
#include "TrackingV3/TrackingResult.h"

namespace aidite::slam::tracking_v3 {

struct SourceDrivenTrackingRuntimeSummary {
    TrackingStatusCode initStatus = TrackingStatusCode::NotImplemented;
    TrackingStatusCode startStatus = TrackingStatusCode::NotImplemented;
    TrackingStatusCode frameStatus = TrackingStatusCode::NotImplemented;
    TrackingStatusCode stopStatus = TrackingStatusCode::NotImplemented;
    bool frameCompleted = false;
    int frameId = -1;
    TrackingPipelineResult lastPipelineResult{};
    FrameSourceDiagnostics sourceDiagnostics{};
    TrackingFacadeSummary facadeSummary{};
};

class SourceDrivenTrackingRuntime final {
public:
    TrackingResult<SourceDrivenTrackingRuntimeSummary> run(TrackingFacade& facade,
                                                           SurfaceFrameSource& source,
                                                           const ComputeContext& context) const;
    TrackingResult<SourceDrivenTrackingRuntimeSummary> run(TrackingFacade& facade,
                                                           SurfaceFrameSource& source,
                                                           TrackingPipeline& pipeline,
                                                           const ComputeContext& context) const;

private:
    TrackingResult<SourceDrivenTrackingRuntimeSummary> runInternal(TrackingFacade& facade,
                                                                   SurfaceFrameSource& source,
                                                                   TrackingPipeline* pipeline,
                                                                   const ComputeContext& context) const;
    TrackingStatusCode publishSourceSummary(TrackingFacade& facade,
                                            const FrameSourceDiagnostics& diagnostics) const;
    SourceDrivenTrackingRuntimeSummary snapshotSummary(TrackingFacade& facade,
                                                       const SourceDrivenTrackingRuntimeSummary& partial) const noexcept;
};

} // namespace aidite::slam::tracking_v3
