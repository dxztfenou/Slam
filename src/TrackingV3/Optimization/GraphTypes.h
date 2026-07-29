#pragma once

#include "TrackingV3/Map/SurfaceMapTypes.h"
#include "TrackingV3/Surface/SurfaceFrame.h"
#include "TrackingV3/TrackingTypes.h"

#include <Eigen/Core>

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

namespace aidite::slam::tracking_v3 {

struct AcceptedFrameRecord;

enum class PredecessorContinuity : uint8_t {
    Unknown,
    Continuous,
    RecoveryGap,
};

enum class GraphNodeAdmissionReason : uint8_t {
    None,
    FirstNode,
    RecoveryFrame,
    PeriodicGap,
};

struct GraphNodeAdmissionPolicy {
    uint64_t maxCommitOrdinalGap = 16;
};

struct GraphEpoch {
    uint64_t sessionEpoch = 1;
    uint64_t generation = 0;
    bool needsResync = false;
};

struct GraphMapIntegrationFact {
    SurfaceMapIntegrationMode integrationMode = SurfaceMapIntegrationMode::Full;
    SurfaceMapIntegrationAttribution attribution =
        SurfaceMapIntegrationAttribution::Generic;
    std::size_t frameValidPointCount = 0;
    std::size_t frameTotalPointCount = 0;
    double frameValidRatio = 0.0;
    MotionPriorSource priorSource = MotionPriorSource::None;
    ReferenceSource referenceSource = ReferenceSource::None;
    double alignmentResidual = 0.0;
    double alignmentOverlap = 0.0;
    int alignmentCorrespondenceCount = 0;
    int alignmentIterationCount = 0;
    double alignmentConfidence = 0.0;
    double poseUpdateTranslationMm = 0.0;
    double poseUpdateRotationRad = 0.0;
    bool alignmentLargeUpdateRecovery = false;
    bool alignmentStable = false;
    bool selectedFromGuideFrame = false;
    Eigen::Matrix4f orderedReferencePose = Eigen::Matrix4f::Identity();
    bool orderedReferencePoseValid = false;
    ReferenceNativeViewKind orderedReferenceNativeViewKind =
        ReferenceNativeViewKind::None;
    bool bootstrapFrame = false;
};

struct GraphFrameSnapshot {
    GraphEpoch epoch{};
    uint64_t commitOrdinal = 0;
    int frameId = -1;
    int64_t timestampNs = 0;
    SurfaceFrame retainedFrame{};
    bool retainedFrameHasOwnedStorage = false;
    Eigen::Matrix4f trackingPose = Eigen::Matrix4f::Identity();
    bool trackingPoseValid = false;
    TrackingDecisionType decisionType = TrackingDecisionType::Dropped;
    TrackingRiskReason decisionReason = TrackingRiskReason::None;
    double residual = 0.0;
    double overlap = 0.0;
    int correspondenceCount = 0;
    uint64_t recoveryEpisodeId = 0;
    PredecessorContinuity predecessorContinuity =
        PredecessorContinuity::Unknown;
    bool sourceIndexValid = false;
    int sourceIndex = -1;
    GraphNodeAdmissionReason nodeAdmission =
        GraphNodeAdmissionReason::None;
    GraphMapIntegrationFact mapIntegration{};
};

struct GraphNodeRef {
    uint64_t commitOrdinal = 0;
    int frameId = -1;
};

struct SequentialEdgeFact {
    GraphNodeRef from{};
    GraphNodeRef to{};
    Eigen::Matrix4f relativePose = Eigen::Matrix4f::Identity();
    bool relativePoseValid = false;
    double residual = 0.0;
    double overlap = 0.0;
    int correspondenceCount = 0;
};

struct RecoveryEdgeFact {
    GraphNodeRef from{};
    GraphNodeRef to{};
    uint64_t recoveryEpisodeId = 0;
    bool pendingAttribution = true;
    Eigen::Matrix4f relativePose = Eigen::Matrix4f::Identity();
    bool relativePoseValid = false;
};

enum class SurfaceRevisitEdgeStatus : uint8_t {
    Provisional,
    Accepted,
    Promoted,
    Rejected,
};

enum class SurfaceRevisitRejectReason : uint8_t {
    None,
    SameNode,
    AdjacentOrSequential,
    MissingPose,
    MissingOwnedStorage,
    SurfaceUnavailable,
    InsufficientPoints,
    MissingNormals,
    LowCorrespondence,
    LowObservability,
    GeometryMismatch,
};

struct SurfaceRevisitEdgeFact {
    GraphNodeRef from{};
    GraphNodeRef to{};
    uint64_t surfaceAnchorId = 0;
    Eigen::Matrix4f relativePose = Eigen::Matrix4f::Identity();
    bool relativePoseValid = false;
    double overlap = 0.0;
    double residual = 0.0;
    int correspondenceCount = 0;
    SurfaceRevisitEdgeStatus status =
        SurfaceRevisitEdgeStatus::Provisional;
    SurfaceRevisitRejectReason rejectReason =
        SurfaceRevisitRejectReason::None;
    double centroidDistanceMm = 0.0;
    bool centroidGateRejected = false;
    bool centroidPrealigned = false;
    std::size_t currentSampleCount = 0;
    std::size_t anchorSampleCount = 0;
    double normalCoverage = 0.0;
    double observabilityScore = 0.0;
    int observableDof = 0;
    bool observabilityDegenerate = true;
    Eigen::Matrix<double, 6, 6> informationMatrix =
        Eigen::Matrix<double, 6, 6>::Zero();
    bool recoveryContext = false;
};

struct RecoveryObservation {
    uint64_t recoveryEpisodeId = 0;
    GraphNodeRef recovery{};
    std::optional<GraphNodeRef> lastAcceptedBeforeRecovery{};
    uint64_t lostStartCommitOrdinal = 0;
};

enum class RecoveryPromotionState : uint8_t {
    PendingAttribution,
    Attributed,
    PromotedSurfaceRevisit,
    Rejected,
};

enum class RecoveryPromotionRejectReason : uint8_t {
    None,
    MissingObservation,
    VerifierRejected,
    InsufficientConsistentObservations,
};

struct AttributedRecoveryEdge {
    RecoveryObservation observation{};
    RecoveryEdgeFact edge{};
    SurfaceRevisitEdgeFact verification{};
};

struct RecoveryPromotionDecision {
    RecoveryPromotionState state =
        RecoveryPromotionState::PendingAttribution;
    RecoveryPromotionRejectReason rejectReason =
        RecoveryPromotionRejectReason::None;
    uint64_t recoveryEpisodeId = 0;
    GraphNodeRef recovery{};
    GraphNodeRef anchor{};
    uint64_t surfaceAnchorId = 0;
    std::size_t consistentObservationCount = 0;
    SurfaceRevisitRejectReason verifierRejectReason =
        SurfaceRevisitRejectReason::None;
    SurfaceRevisitEdgeFact promotedFact{};
};

enum class PoseGraphEdgeKind : uint8_t {
    Sequential,
    SurfaceRevisit,
};

struct OptimizedPosePatch {
    GraphNodeRef node{};
    Eigen::Matrix4f trackingPose = Eigen::Matrix4f::Identity();
    Eigen::Matrix4f globalPose = Eigen::Matrix4f::Identity();
    bool poseValid = false;
    bool changed = false;
};

struct PoseGraphEdgeDiagnostic {
    PoseGraphEdgeKind kind = PoseGraphEdgeKind::Sequential;
    GraphNodeRef from{};
    GraphNodeRef to{};
    bool usedInGraph = false;
    bool recoveryContext = false;
    SurfaceRevisitEdgeStatus revisitStatus =
        SurfaceRevisitEdgeStatus::Provisional;
    double residual = 0.0;
    double overlap = 0.0;
    int correspondenceCount = 0;
    double poseMismatchMm = 0.0;
    double robustWeight = 0.0;
    bool switchedOut = false;
};

struct OptimizedPoseOverlay {
    GraphEpoch baseEpoch{};
    uint64_t globalVersion = 0;
    bool ready = false;
    std::vector<OptimizedPosePatch> poses{};
    std::vector<PoseGraphEdgeDiagnostic> edgeDiagnostics{};
};

GraphFrameSnapshot makeGraphFrameSnapshot(
    const AcceptedFrameRecord& record,
    const GraphFrameSnapshot* predecessor,
    GraphNodeAdmissionPolicy policy = {});

std::optional<SequentialEdgeFact> makeSequentialEdgeFact(
    const GraphFrameSnapshot& predecessor,
    const GraphFrameSnapshot& current);

std::optional<RecoveryObservation> makeRecoveryObservation(
    const GraphFrameSnapshot& current,
    const GraphFrameSnapshot* predecessor) noexcept;

RecoveryEdgeFact makePendingRecoveryEdgeFact(
    const RecoveryObservation& observation) noexcept;

RecoveryEdgeFact makeAttributedRecoveryEdgeFact(
    const RecoveryObservation& observation,
    GraphNodeRef anchor,
    const Eigen::Matrix4f& relativePose,
    bool relativePoseValid) noexcept;

} // namespace aidite::slam::tracking_v3
