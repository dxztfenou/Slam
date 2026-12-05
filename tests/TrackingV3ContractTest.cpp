#include "Log.h"
#include "TrackingV3AcceptedFrameStoreContract.h"
#include "TrackingV3BackendResourceContract.h"
#include "TrackingV3CoarseValidationContract.h"
#include "TrackingV3ConcretePipelineContract.h"
#include "TrackingV3CoreContract.h"
#include "TrackingV3FrameIngressContract.h"
#include "TrackingV3FusionCadenceContract.h"
#include "TrackingV3GraphOptimizationContract.h"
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

#include <cstring>

#include <memory>
#include <spdlog/sinks/null_sink.h>

namespace {

namespace contracts = aidite::slam::tracking_v3::tests;

void runLifecycleGroup()
{
    contracts::runTrackingV3LifecycleConfigContract();
    contracts::runTrackingV3WorkflowStateContract();
    contracts::runTrackingV3WorkflowExecutionContract();
    contracts::runTrackingV3RuntimeRunnerContract();
}

void runFrameStorageGroup()
{
    contracts::runTrackingV3FrameIngressContract();
    contracts::runTrackingV3GraphOptimizationContract();
    contracts::runTrackingV3HistoryCommitContract();
    contracts::runTrackingV3AcceptedFrameStoreContract();
    contracts::runTrackingV3SurfaceAdapterContract();
}

void runCommitProjectionGroup()
{
    contracts::runTrackingV3HistoryCommitContract();
    contracts::runTrackingV3AcceptedFrameStoreContract();
    contracts::runTrackingV3FusionCadenceContract();
    contracts::runTrackingV3ConcretePipelineContract();
    contracts::runTrackingV3ProjectionContract();
}

void runBackendGroup()
{
    contracts::runTrackingV3BackendResourceContract();
    contracts::runTrackingV3SurfaceMapContract();
    contracts::runTrackingV3ResidentMapContract();
    contracts::runTrackingV3FusionCadenceContract();
    contracts::runTrackingV3ReferenceStrategyContract();
    contracts::runTrackingV3LegacyTsdfContract();
}

void runAllContracts()
{
    contracts::runTrackingV3CoreContract();
    contracts::runTrackingV3LifecycleConfigContract();
    contracts::runTrackingV3WorkflowStateContract();
    contracts::runTrackingV3WorkflowExecutionContract();
    contracts::runTrackingV3FrameIngressContract();
    contracts::runTrackingV3GraphOptimizationContract();
    contracts::runTrackingV3CoarseValidationContract();
    contracts::runTrackingV3MetricsSinkContract();
    contracts::runTrackingV3RejectingComponentContract();
    contracts::runTrackingV3PipelineBehaviorContract();
    contracts::runTrackingV3PipelineRetryContract();
    contracts::runTrackingV3RecoveryPipelineContract();
    contracts::runTrackingV3RelocPipelineContract();
    contracts::runTrackingV3RuntimeRunnerContract();
    contracts::runTrackingV3BackendResourceContract();
    contracts::runTrackingV3HistoryCommitContract();
    contracts::runTrackingV3PublishContract();
    contracts::runTrackingV3AcceptedFrameStoreContract();
    contracts::runTrackingV3SurfaceAdapterContract();
    contracts::runTrackingV3SurfaceMapContract();
    contracts::runTrackingV3ResidentMapContract();
    contracts::runTrackingV3FusionCadenceContract();
    contracts::runTrackingV3ReferenceStrategyContract();
    contracts::runTrackingV3PoseAlignContract();
    contracts::runTrackingV3ConcretePipelineContract();
    contracts::runTrackingV3ProjectionContract();
    contracts::runTrackingV3LegacyTsdfContract();
}

bool runContractGroup(const char* group)
{
    if (std::strcmp(group, "lifecycle") == 0) {
        runLifecycleGroup();
        return true;
    }
    if (std::strcmp(group, "frame-storage") == 0) {
        runFrameStorageGroup();
        return true;
    }
    if (std::strcmp(group, "commit-projection") == 0) {
        runCommitProjectionGroup();
        return true;
    }
    if (std::strcmp(group, "backend") == 0) {
        runBackendGroup();
        return true;
    }
    if (std::strcmp(group, "graph-optimization") == 0) {
        contracts::runTrackingV3GraphOptimizationContract();
        return true;
    }
    if (std::strcmp(group, "all") == 0) {
        runAllContracts();
        return true;
    }
    return false;
}

} // namespace

int main(int argc, char* argv[])
{
    aftercure::Log::SetLog(std::make_unique<spdlog::logger>(
        "tracking-v3-contract", std::make_shared<spdlog::sinks::null_sink_mt>()));
    if (argc == 1) {
        runAllContracts();
        return 0;
    }

    if (argc == 3 && std::strcmp(argv[1], "--group") == 0 &&
        runContractGroup(argv[2])) {
        return 0;
    }

    return 2;
}
