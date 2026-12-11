#pragma once

#include "TrackingV3/Align/FineAligner.h"
#include "TrackingV3/Coarse/CoarseAligner.h"
#include "TrackingV3/Init/PoseInitializer.h"
#include "TrackingV3/Pipeline/TrackingPipelineTypes.h"
#include "TrackingV3/Quality/FrameQualityTypes.h"
#include "TrackingV3/Reference/ReferenceProvider.h"
#include "TrackingV3/Validate/PoseValidator.h"
#include "TrackingV3/Workflow/AttemptTypes.h"
#include "TrackingV3/Workflow/TrackingModeStateMachine.h"

#include <cstddef>
#include <optional>
#include <vector>

namespace aidite::slam::tracking_v3 {

struct BasicTrackingPipelineOptions;
struct BasicTrackingPipelineRuntimeSummary;

using AlignmentCandidateChooser =
    std::optional<std::size_t> (*)(
        const std::vector<AlignmentResult>&) noexcept;

// Per-attempt inputs owned by the workflow. The executor does not retain scan
// state; last accepted facts are passed in as a committed-store snapshot view.
struct AttemptExecutionContext {
    int frameId = -1;
    const SurfaceFrame* frame = nullptr;
    const MotionPriorCandidateSet& priorCandidates;
    AlignmentCandidateChooser chooseAlignmentCandidate = nullptr;
    TrackingAcceptedState accepted{};
    bool pendingRecoveryActive = false;
    int primaryCoarseArbiterBypassAcceptCount = 0;
    const FrameQuality& frameQuality;
    int parentAttemptKind = 0;
    bool blocking = false;
    bool allowLegacyIcpReferenceRescue = false;
    bool diagnoseLegacyIcpReferenceAlignment = false;
    bool allowAlternatePriorHypothesis = true;
    bool lostRecoveryLightweightReacquisitionActive = false;
    bool sustainedLostRecoveryNeedsDenseLegacyIcp = false;
    const BasicTrackingPipelineOptions& options;
    BasicTrackingPipelineRuntimeSummary& runtimeSummary;
    TrackingPipelineResult& pipelineResult;
    TrackingStatusCode& firstFailure;
    const KinematicPrediction* kinematic = nullptr;
    const MatureSurfaceQuery* matureSurface = nullptr;
};

// Materializes initializer, fine-alignment, and validation stages for one
// planned candidate. Reference acquisition, coarse policy, and candidate
// ordering remain workflow responsibilities outside this adapter executor.
class AttemptExecutor final {
public:
    AttemptExecutor(ReferenceProvider& referenceProvider,
                    CoarseAligner& coarseAligner,
                    PoseInitializer& poseInitializer,
                    FineAligner& fineAligner,
                    PoseValidator& poseValidator);

    TrackingResult<ReferenceResult> buildReference(
        ReferenceRequest request,
        bool blocking,
        BasicTrackingPipelineRuntimeSummary& runtimeSummary,
        TrackingPipelineResult& pipelineResult,
        TrackingStatusCode& firstFailure);

    TrackingPoseAttempt execute(TrackingPoseAttempt attempt,
                                 const AttemptExecutionContext& context);

    std::optional<TrackingPoseAttempt> executeAlternatePriorHypothesis(
        const TrackingPoseAttempt& selectedAttempt,
        const AttemptExecutionContext& context);

    void recordSelectedAttemptTelemetry(
        const TrackingPoseAttempt& selectedAttempt,
        const AttemptExecutionContext& context) const;

    TrackingPoseAttempt executeWithInitializer(
        TrackingPoseAttempt attempt,
        TrackingResult<PoseInitializerResult> initializerResult,
        int concreteAttemptKind,
        const AttemptExecutionContext& context);

private:
    ReferenceProvider& referenceProvider_;
    CoarseAligner& coarseAligner_;
    PoseInitializer& poseInitializer_;
    FineAligner& fineAligner_;
    PoseValidator& poseValidator_;
};

} // namespace aidite::slam::tracking_v3
