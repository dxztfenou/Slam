#include "TrackingV3/Optimization/GraphTypes.h"

#include "TrackingV3/Commit/AcceptedFrameStore.h"

#include <Eigen/LU>

namespace aidite::slam::tracking_v3 {
namespace {

bool hasOwnedStorage(const SurfaceFrame& frame) noexcept
{
    return frame.handle() && frame.handle()->payloadOwner() &&
           !frame.handle()->storage().empty();
}

GraphMapIntegrationFact makeIntegrationFact(
    const SurfaceMapIntegrationRequest& request)
{
    GraphMapIntegrationFact fact;
    fact.integrationMode = request.integrationMode;
    fact.attribution = request.attribution;
    fact.frameValidPointCount = request.frameValidPointCount;
    fact.frameTotalPointCount = request.frameTotalPointCount;
    fact.frameValidRatio = request.frameValidRatio;
    fact.priorSource = request.priorSource;
    fact.referenceSource = request.referenceSource;
    fact.alignmentResidual = request.alignmentResidual;
    fact.alignmentOverlap = request.alignmentOverlap;
    fact.alignmentCorrespondenceCount =
        request.alignmentCorrespondenceCount;
    fact.alignmentIterationCount = request.alignmentIterationCount;
    fact.alignmentConfidence = request.alignmentConfidence;
    fact.poseUpdateTranslationMm = request.poseUpdateTranslationMm;
    fact.poseUpdateRotationRad = request.poseUpdateRotationRad;
    fact.alignmentLargeUpdateRecovery =
        request.alignmentLargeUpdateRecovery;
    fact.alignmentStable = request.alignmentStable;
    fact.selectedFromGuideFrame = request.selectedFromGuideFrame;
    fact.orderedReferencePose = request.orderedReferencePose;
    fact.orderedReferencePoseValid = request.orderedReferencePoseValid;
    fact.orderedReferenceNativeViewKind =
        request.orderedReferenceNativeViewKind;
    fact.bootstrapFrame = request.bootstrapFrame;
    return fact;
}

PredecessorContinuity classifyContinuity(
    const AcceptedFrameRecord& record,
    const GraphFrameSnapshot* predecessor) noexcept
{
    if (predecessor == nullptr) {
        return PredecessorContinuity::Unknown;
    }
    if (record.recoveryEpisodeId != 0U) {
        return PredecessorContinuity::RecoveryGap;
    }
    return PredecessorContinuity::Continuous;
}

GraphNodeAdmissionReason classifyNodeAdmission(
    const AcceptedFrameRecord& record,
    const GraphFrameSnapshot* predecessor,
    const GraphNodeAdmissionPolicy& policy) noexcept
{
    if (predecessor == nullptr) {
        return GraphNodeAdmissionReason::FirstNode;
    }
    if (record.recoveryEpisodeId != 0U) {
        return GraphNodeAdmissionReason::RecoveryFrame;
    }
    if (policy.maxCommitOrdinalGap != 0U &&
        record.commitOrdinal >=
            predecessor->commitOrdinal + policy.maxCommitOrdinalGap) {
        return GraphNodeAdmissionReason::PeriodicGap;
    }
    return GraphNodeAdmissionReason::None;
}

GraphNodeRef nodeRef(const GraphFrameSnapshot& snapshot) noexcept
{
    GraphNodeRef ref;
    ref.commitOrdinal = snapshot.commitOrdinal;
    ref.frameId = snapshot.frameId;
    return ref;
}

} // namespace

GraphFrameSnapshot makeGraphFrameSnapshot(
    const AcceptedFrameRecord& record,
    const GraphFrameSnapshot* predecessor,
    GraphNodeAdmissionPolicy policy)
{
    GraphFrameSnapshot snapshot;
    snapshot.commitOrdinal = record.commitOrdinal;
    snapshot.frameId = record.frameId;
    snapshot.timestampNs = record.frame.timestampNs();
    snapshot.retainedFrame = record.frame;
    snapshot.retainedFrameHasOwnedStorage = hasOwnedStorage(record.frame);
    snapshot.trackingPose = record.pose;
    snapshot.trackingPoseValid = record.decision.poseValid;
    snapshot.decisionType = record.decision.type;
    snapshot.decisionReason = record.decision.reason;
    snapshot.residual = record.metrics.residual;
    snapshot.overlap = record.metrics.overlap;
    snapshot.correspondenceCount = record.metrics.correspondenceCount;
    snapshot.recoveryEpisodeId = record.recoveryEpisodeId;
    snapshot.predecessorContinuity = classifyContinuity(record, predecessor);
    snapshot.nodeAdmission = classifyNodeAdmission(record, predecessor, policy);
    snapshot.mapIntegration = makeIntegrationFact(record.mapRequest);
    return snapshot;
}

std::optional<SequentialEdgeFact> makeSequentialEdgeFact(
    const GraphFrameSnapshot& predecessor,
    const GraphFrameSnapshot& current)
{
    if (current.predecessorContinuity !=
            PredecessorContinuity::Continuous ||
        !predecessor.trackingPoseValid ||
        !current.trackingPoseValid) {
        return std::nullopt;
    }

    SequentialEdgeFact fact;
    fact.from = nodeRef(predecessor);
    fact.to = nodeRef(current);
    fact.relativePose = predecessor.trackingPose.inverse() *
                        current.trackingPose;
    fact.relativePoseValid = true;
    fact.residual = current.residual;
    fact.overlap = current.overlap;
    fact.correspondenceCount = current.correspondenceCount;
    return fact;
}

std::optional<RecoveryObservation> makeRecoveryObservation(
    const GraphFrameSnapshot& current,
    const GraphFrameSnapshot* predecessor) noexcept
{
    if (current.recoveryEpisodeId == 0U) {
        return std::nullopt;
    }

    RecoveryObservation observation;
    observation.recoveryEpisodeId = current.recoveryEpisodeId;
    observation.recovery = nodeRef(current);
    if (predecessor != nullptr) {
        observation.lastAcceptedBeforeRecovery = nodeRef(*predecessor);
        observation.lostStartCommitOrdinal = predecessor->commitOrdinal;
    }
    return observation;
}

RecoveryEdgeFact makePendingRecoveryEdgeFact(
    const RecoveryObservation& observation) noexcept
{
    RecoveryEdgeFact fact;
    fact.from = observation.recovery;
    fact.recoveryEpisodeId = observation.recoveryEpisodeId;
    fact.pendingAttribution = true;
    return fact;
}

RecoveryEdgeFact makeAttributedRecoveryEdgeFact(
    const RecoveryObservation& observation,
    GraphNodeRef anchor,
    const Eigen::Matrix4f& relativePose,
    bool relativePoseValid) noexcept
{
    RecoveryEdgeFact fact;
    fact.from = observation.recovery;
    fact.to = anchor;
    fact.recoveryEpisodeId = observation.recoveryEpisodeId;
    fact.pendingAttribution = false;
    fact.relativePose = relativePose;
    fact.relativePoseValid = relativePoseValid;
    return fact;
}

} // namespace aidite::slam::tracking_v3
