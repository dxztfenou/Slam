#pragma once

#include "TrackingV3/Align/FineAligner.h"
#include "TrackingV3/Coarse/CoarseAligner.h"
#include "TrackingV3/Init/PoseInitializer.h"
#include "TrackingV3/Reference/ReferenceProvider.h"
#include "TrackingV3/Validate/PoseValidator.h"

#include <vector>

namespace aidite::slam::tracking_v3 {

namespace attempt_kind {
inline constexpr int kPrimaryReference = 0;
inline constexpr int kTsdfRetry = 1;
inline constexpr int kParticlePriorRetry = 2;
inline constexpr int kLegacyIcpReferenceRescue = 3;
inline constexpr int kAcceptedCoarseValidation = 4;
inline constexpr int kProvisionalRecoveryConfirmation = 5;
inline constexpr int kPriorHypothesisOffset = 10;
} // namespace attempt_kind

// Materialized execution result for one planned pose attempt. It carries
// evidence only; policy selection belongs to CandidateSelector.
struct TrackingPoseAttempt {
    int attemptKind = 0;
    TrackingResult<ReferenceResult> referenceResult{};
    TrackingResult<CoarseAlignmentResult> coarseResult{};
    TrackingResult<PoseInitializerResult> initializerResult{};
    AlignmentRequest alignmentRequest{};
    std::vector<AlignmentResult> alignmentCandidates{};
    TrackingResult<AlignmentResult> alignmentResult{};
    TrackingResult<TrackingDecision> validationResult{};
    bool validationReachedRecoverableDecision = false;
    bool primaryCoarseArbiterBypassed = false;
    MotionPriorSource primaryCoarseArbiterComparablePriorSource =
        MotionPriorSource::None;
    double primaryCoarseArbiterPriorStepMm = 0.0;
    double primaryCoarseArbiterPriorStepRad = 0.0;
    double primaryCoarseArbiterReferenceCoverage = 0.0;
    bool primaryCoarseArbiterReferenceLowObservable = false;
    bool nativePrimaryInitializerBypassed = false;
    bool nativePrimaryInitializerRejectedLargeUpdate = false;
};

} // namespace aidite::slam::tracking_v3
