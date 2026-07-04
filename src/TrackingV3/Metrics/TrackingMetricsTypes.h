#pragma once

#include "TrackingV3/Coarse/CoarseAlignmentTypes.h"
#include "TrackingV3/Quality/FrameQualityTypes.h"
#include "TrackingV3/Recovery/ReLOCTypes.h"
#include "TrackingV3/Reference/ReferenceTypes.h"
#include "TrackingV3/Source/FrameSourceDiagnostics.h"
#include "TrackingV3/TrackingStatusCode.h"
#include "TrackingV3/TrackingTypes.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>

namespace aidite::slam::tracking_v3 {

enum class TrackingMetricsLogLevel : uint8_t {
    Info,
    Warn,
    Error,
    Debug,
    Trace,
};

enum class TrackingMetricsEvent : uint8_t {
    SessionStarted,
    SessionStopped,
    FrameAccepted,
    FrameRejected,
    ReLOCResult,
    OptimizationSchedulerEvent,
    BackendSelected,
    StageDiagnostic,
    FrameSourceSummary,
};

enum class TrackingMetricsModule : uint8_t {
    Unknown,
    FrameIngress,
    ReferenceProvider,
    MotionPrior,
    FineAligner,
    PoseValidator,
    ReLOCAdapter,
    StateCommitStage,
    SurfaceMap,
    OptimizationScheduler,
    ComputeBackend,
    TrackingSession,
};

struct TrackingFrameSummary {
    TrackingMetricsLogLevel logLevel = TrackingMetricsLogLevel::Info;
    TrackingMetricsEvent event = TrackingMetricsEvent::FrameAccepted;
    int frameId = -1;
    TrackingStatusCode status = TrackingStatusCode::Ok;
    MotionPriorSource priorSource = MotionPriorSource::None;
    ReferenceSource referenceSource = ReferenceSource::None;
    double residual = 0.0;
    double overlap = 0.0;
    int correspondenceCount = 0;
    double poseUpdateTranslationMm = 0.0;
    double poseUpdateRotationRad = 0.0;
    double alignmentConfidence = 0.0;
    bool alignmentStable = false;
    bool alignmentLargeUpdateRecoveryUsed = false;
    bool legacyProjectiveUsed = false;
    bool legacyIcpUsed = false;
    bool legacyParticleReferenceUsed = false;
    bool pclGicpUsed = false;
    bool pclGicpRecoveryUsed = false;
    int pclGicpDecision = 0;
    bool legacyIcpRelocEligible = false;
    int legacyIcpFailureCount = 0;
    bool legacyIcpRelocTriggered = false;
    bool relocAttempted = false;
    bool relocAccepted = false;
    ReLOCFailureStage relocFailureStage = ReLOCFailureStage::None;
    int relocCandidateCount = 0;
    double relocSelectedDelta = 0.0;
    int relocMapMeshVertexCount = 0;
    int relocMapMeshFaceCount = 0;
    int relocFrameMeshVertexCount = 0;
    int relocFrameMeshFaceCount = 0;
    int relocReferenceValidCount = 0;
    double relocReferenceOverlap = 0.0;
    double relocCoarseResidual = 0.0;
    int relocCoarseCorrespondenceCount = 0;
    bool relocCoarsePoseValid = false;
    double relocFineResidual = 0.0;
    double relocFineOverlap = 0.0;
    int relocFineCorrespondenceCount = 0;
    bool relocFineCandidateValid = false;
    int relocFineRetVal = 0;
    bool coarseAttempted = false;
    bool coarseUsed = false;
    CoarseAlignmentSource coarseSource = CoarseAlignmentSource::None;
    double coarseResidual = 0.0;
    int coarseCorrespondenceCount = 0;
    ReferenceSource coarseReferenceSource = ReferenceSource::None;
    int coarseReferenceFrameId = -1;
    double coarseInitialToRefinedMm = 0.0;
    double coarseInitialToRefinedRad = 0.0;
    int referenceValidCount = 0;
    int referenceSourceValidCount = 0;
    double referenceOverlap = 0.0;
    bool referenceSupportsLargeUpdateRecovery = false;
    bool selectedFromGuideFrame = false;
    ReferenceSource referenceRequestedSource = ReferenceSource::None;
    ReferenceSelectionKind referenceSelectionKind =
        ReferenceSelectionKind::Unknown;
    bool referenceProvenanceAdoptionDisabled = false;
    bool referenceProvenanceRiskRejected = false;
    bool referenceProvenanceQualityRejected = false;
    int referenceProvenanceContributingFrames = 0;
    int referenceProvenanceGroundedFrames = 0;
    int referenceProvenanceProvisionalFrames = 0;
    std::size_t referenceProvenancePointCount = 0;
    TrackingRiskReason decisionReason = TrackingRiskReason::None;
    TrackingDecisionType preRelocDecisionType = TrackingDecisionType::Dropped;
    TrackingRiskReason preRelocDecisionReason = TrackingRiskReason::None;
    TrackingStatusCode frameQualityStatus = TrackingStatusCode::NotImplemented;
    FrameQualityReason frameQualityReason = FrameQualityReason::NotEvaluated;
    std::size_t frameValidPointCount = 0;
    std::size_t frameTotalPointCount = 0;
    double frameValidRatio = 0.0;
    bool lastAcceptedPoseValid = false;
    int lastAcceptedFrameId = -1;
    int acceptedFrameOrdinalBeforeFrame = 0;
    MotionPriorSource lastAcceptedPriorSource = MotionPriorSource::None;
    ReferenceSource lastAcceptedReferenceSource = ReferenceSource::None;
    bool statePromotionSuppressed = false;
    int finalAttemptKind = 0;
    bool primaryCoarseArbiterBypassed = false;
    MotionPriorSource primaryCoarseArbiterComparablePriorSource =
        MotionPriorSource::None;
    double primaryCoarseArbiterPriorStepMm = 0.0;
    double primaryCoarseArbiterPriorStepRad = 0.0;
    double primaryCoarseArbiterReferenceCoverage = 0.0;
    bool primaryCoarseArbiterReferenceLowObservable = false;
    bool nativePrimaryInitializerBypassed = false;
    bool nativePrimaryInitializerRejectedLargeUpdate = false;
    TrackingDecisionType primaryAttemptDecisionType = TrackingDecisionType::Dropped;
    TrackingRiskReason primaryAttemptDecisionReason = TrackingRiskReason::None;
    bool tsdfRetryAttempted = false;
    bool tsdfRetryAccepted = false;
    TrackingDecisionType tsdfRetryDecisionType = TrackingDecisionType::Dropped;
    TrackingRiskReason tsdfRetryDecisionReason = TrackingRiskReason::None;
    bool particlePriorRetryAttempted = false;
    TrackingStatusCode particlePriorRetryStatus = TrackingStatusCode::NotImplemented;
    int particlePriorRetryLegacyCode = 0;
    std::string particlePriorRetryFailureReason;
    bool particlePriorRetryPriorAvailable = false;
    bool particlePriorRetryReferenceAvailable = false;
    bool particlePriorRetryAccepted = false;
    MotionPriorSource particlePriorRetryPriorSource = MotionPriorSource::None;
    ReferenceSource particlePriorRetryReferenceSource = ReferenceSource::None;
    TrackingDecisionType particlePriorRetryDecisionType = TrackingDecisionType::Dropped;
    TrackingRiskReason particlePriorRetryDecisionReason = TrackingRiskReason::None;
    double particlePriorRetryResidual = 0.0;
    double particlePriorRetryOverlap = 0.0;
    int particlePriorRetryCorrespondenceCount = 0;
};

struct TrackingFrameSourceSummary {
    TrackingMetricsLogLevel logLevel = TrackingMetricsLogLevel::Info;
    TrackingMetricsEvent event = TrackingMetricsEvent::FrameSourceSummary;
    FrameSourceDiagnostics diagnostics{};

    std::array<FrameSourceDiagnosticValue, 8> values() const noexcept
    {
        return frameSourceDiagnosticValues(diagnostics);
    }
};

struct TrackingStageLogRecord {
    TrackingMetricsModule module = TrackingMetricsModule::Unknown;
    TrackingMetricsEvent event = TrackingMetricsEvent::StageDiagnostic;
    TrackingMetricsLogLevel level = TrackingMetricsLogLevel::Debug;
    int frameId = -1;
    TrackingStatusCode status = TrackingStatusCode::Ok;
    TrackingRiskReason reason = TrackingRiskReason::None;
    double elapsedMs = 0.0;
    std::string detail;
};

} // namespace aidite::slam::tracking_v3
