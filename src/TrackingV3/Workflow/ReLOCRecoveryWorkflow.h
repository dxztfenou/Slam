#pragma once

#include "TrackingV3/Align/AlignmentTypes.h"
#include "TrackingV3/Commit/AcceptedFrameStore.h"
#include "TrackingV3/Pipeline/TrackingPipelineTypes.h"
#include "TrackingV3/Quality/FrameQualityTypes.h"
#include "TrackingV3/Recovery/ReLOCAdapter.h"
#include "TrackingV3/Workflow/TrackingModeStateMachine.h"

#include <cstddef>

namespace aidite::slam::tracking_v3 {

struct BasicTrackingPipelineRuntimeSummary;

struct ReLOCRecoveryWorkflowOptions {
    bool triggerRelocOnSustainedLegacyIcpFailure = false;
    std::size_t legacyIcpFailureRelocMinValidPoints = 10000;
    int legacyIcpFailureRelocThreshold = 2;
    bool boundFeatureRelocToLostRecoveryEpisode = true;
    bool dropAcceptedPoseOnRelocFailure = false;
};

struct ReLOCRecoveryWorkflowContext {
    int frameId = -1;
    const SurfaceFrame* frame = nullptr;
    SurfaceMap* recoverySurfaceMap = nullptr;
    const FrameQuality& frameQuality;
    ReLOCRecoveryWorkflowOptions options{};
    TrackingAcceptedState accepted{};
    TrackingModeStateMachine& modeState;
    TrackingPipelineResult& pipelineResult;
    TrackingStatusCode& firstFailure;
    BasicTrackingPipelineRuntimeSummary& runtimeSummary;
    const AcceptedFrameRecord* lastCommittedAcceptedRecord = nullptr;
    AlignmentRequest& alignmentRequest;
    AlignmentResult& alignmentResult;
};

struct ReLOCRecoveryWorkflowOutcome {
    bool attempted = false;
    bool accepted = false;
    bool legacyIcpRelocEligible = false;
    bool sustainedLegacyIcpFailureReloc = false;
    int legacyIcpFailureCount = 0;
    int featureRelocAttemptAllowedCount = 0;
    int featureRelocAttemptSkippedCount = 0;
    int featureRelocAttemptDeferredCount = 0;
    double relocSeconds = 0.0;
    ReLOCResult summary{};
};

// Owns feature-ReLOC trigger gating, request construction, adapter timing, and
// accepted result merge. The adapter implementation remains frozen behind
// ReLOCAdapter.
class ReLOCRecoveryWorkflow final {
public:
    explicit ReLOCRecoveryWorkflow(ReLOCAdapter& relocAdapter);

    ReLOCRecoveryWorkflowOutcome execute(
        const ReLOCRecoveryWorkflowContext& context);

private:
    ReLOCAdapter& relocAdapter_;
};

} // namespace aidite::slam::tracking_v3
