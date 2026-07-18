#include "TrackingV3AcceptedFrameStoreContract.h"
#include "TrackingV3BackendResourceContract.h"
#include "TrackingV3CoarseValidationContract.h"
#include "TrackingV3ConcretePipelineContract.h"
#include "TrackingV3CoreContract.h"
#include "TrackingV3FrameIngressContract.h"
#include "TrackingV3FusionCadenceContract.h"
#include "TrackingV3HistoryCommitContract.h"
#include "TrackingV3LegacyTsdfContract.h"
#include "TrackingV3LifecycleConfigContract.h"
#include "TrackingV3MetricsContract.h"
#include "TrackingV3RejectingComponentContract.h"
#include "TrackingV3PipelineBehaviorContract.h"
#include "TrackingV3PipelineRetryContract.h"
#include "TrackingV3PoseAlignContract.h"
#include "TrackingV3ProjectionContract.h"
#include "TrackingV3PublishContract.h"
#include "TrackingV3RecoveryPipelineContract.h"
#include "TrackingV3ReferenceStrategyContract.h"
#include "TrackingV3RelocPipelineContract.h"
#include "TrackingV3ResidentMapContract.h"
#include "TrackingV3RuntimeRunnerContract.h"
#include "TrackingV3SurfaceAdapterContract.h"
#include "TrackingV3SurfaceMapContract.h"
#include "TrackingV3WorkflowContract.h"

int main()
{
    aidite::slam::tracking_v3::tests::runTrackingV3CoreContract();
    aidite::slam::tracking_v3::tests::runTrackingV3LifecycleConfigContract();
    aidite::slam::tracking_v3::tests::runTrackingV3WorkflowStateContract();
    aidite::slam::tracking_v3::tests::runTrackingV3WorkflowExecutionContract();
    aidite::slam::tracking_v3::tests::runTrackingV3FrameIngressContract();
    aidite::slam::tracking_v3::tests::runTrackingV3CoarseValidationContract();
    aidite::slam::tracking_v3::tests::runTrackingV3MetricsSinkContract();
    aidite::slam::tracking_v3::tests::runTrackingV3RejectingComponentContract();
    aidite::slam::tracking_v3::tests::runTrackingV3PipelineBehaviorContract();
    aidite::slam::tracking_v3::tests::runTrackingV3PipelineRetryContract();
    aidite::slam::tracking_v3::tests::runTrackingV3RecoveryPipelineContract();
    aidite::slam::tracking_v3::tests::runTrackingV3RelocPipelineContract();
    aidite::slam::tracking_v3::tests::runTrackingV3RuntimeRunnerContract();
    aidite::slam::tracking_v3::tests::runTrackingV3BackendResourceContract();
    aidite::slam::tracking_v3::tests::runTrackingV3HistoryCommitContract();
    aidite::slam::tracking_v3::tests::runTrackingV3PublishContract();
    aidite::slam::tracking_v3::tests::runTrackingV3AcceptedFrameStoreContract();
    aidite::slam::tracking_v3::tests::runTrackingV3SurfaceAdapterContract();
    aidite::slam::tracking_v3::tests::runTrackingV3SurfaceMapContract();
    aidite::slam::tracking_v3::tests::runTrackingV3ResidentMapContract();
    aidite::slam::tracking_v3::tests::runTrackingV3FusionCadenceContract();
    aidite::slam::tracking_v3::tests::runTrackingV3ReferenceStrategyContract();
    aidite::slam::tracking_v3::tests::runTrackingV3PoseAlignContract();
    aidite::slam::tracking_v3::tests::runTrackingV3ConcretePipelineContract();
    aidite::slam::tracking_v3::tests::runTrackingV3ProjectionContract();
    aidite::slam::tracking_v3::tests::runTrackingV3LegacyTsdfContract();
    return 0;
}
