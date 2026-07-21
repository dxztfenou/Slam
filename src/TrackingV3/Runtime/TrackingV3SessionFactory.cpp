#include "TrackingV3/Runtime/TrackingV3SessionFactory.h"

#include <memory>
#include <utility>

namespace aidite::slam::tracking_v3 {

TrackingResult<TrackingV3SessionFactoryResult>
TrackingV3SessionFactory::createAndInstall(TrackingFacade& facade,
                                           TrackingV3SessionFactoryInput input)
{
    auto pipeline = std::make_unique<BasicTrackingPipeline>(
        input.preprocess, input.qualityEvaluator, input.referenceProvider,
        input.coarseAligner, input.motionPrior, input.poseInitializer,
        input.fineAligner, input.poseValidator, input.relocAdapter,
        input.stateCommit, input.metricsSink, input.resultPublisher,
        input.optimizationScheduler, input.surfaceMap, input.pipelineOptions,
        input.trackingMapService, input.recoverySurfaceMap,
        &facade.acceptedFrameCommitCoordinator());
    BasicTrackingPipeline* const observer = pipeline.get();
    const TrackingStatusCode serviceStatus = facade.installSessionServices(
        input.metricsSink,
        input.resultPublisher,
        input.optimizationScheduler,
        input.streamingMetricsSink,
        input.streamingResultPublisher);
    if (serviceStatus != TrackingStatusCode::Ok) {
        return TrackingResult<TrackingV3SessionFactoryResult>::failure(
            serviceStatus, "TrackingV3SessionFactory",
            "failed to install session graph services");
    }
    const TrackingStatusCode status = facade.installPipeline(std::move(pipeline));
    if (status != TrackingStatusCode::Ok) {
        return TrackingResult<TrackingV3SessionFactoryResult>::failure(
            status, "TrackingV3SessionFactory",
            "failed to install the session-owned tracking pipeline");
    }

    return TrackingResult<TrackingV3SessionFactoryResult>::success({observer});
}

} // namespace aidite::slam::tracking_v3
