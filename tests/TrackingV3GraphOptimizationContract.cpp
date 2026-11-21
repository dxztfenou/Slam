#include "TrackingV3GraphOptimizationContract.h"

#include "TrackingV3/Commit/AcceptedFrameStore.h"
#include "TrackingV3/Optimization/GraphTypes.h"
#include "TrackingV3/Optimization/LoopClosureTypes.h"
#include "TrackingV3/Optimization/OptimizationScheduler.h"
#include "TrackingV3/Surface/SurfaceTensor.h"

#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>
#include <cmath>
#include <cstdint>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

namespace aidite::slam::tracking_v3::tests {
namespace {

SurfaceFrame makeCapturedSinglePointFrame(int frameId,
                                          float x,
                                          bool withNormals = true)
{
    auto payload = std::make_shared<std::vector<float>>(
        std::initializer_list<float>{x, 0.0F, 1.0F, 0.0F, 0.0F, 1.0F});

    SurfaceFrameDescriptor descriptor;
    descriptor.frameId = frameId;
    descriptor.timestampNs = static_cast<int64_t>(frameId) * 1000000;
    descriptor.extent.width = 1;
    descriptor.extent.height = 1;
    descriptor.residency = FrameResidency::HostOnly;

    SurfaceFrame frame(descriptor, payload);
    assert(frame.storage().setTensor(SurfaceTensor::external(
               SurfaceAttributeKey::Positions,
               SurfaceScalarType::Float32,
               SurfaceTensorShape::image(1, 1, 3),
               payload->data(),
               FrameResidency::HostOnly)) == TrackingStatusCode::Ok);
    if (withNormals) {
        assert(frame.storage().setTensor(SurfaceTensor::external(
                   SurfaceAttributeKey::Normals,
                   SurfaceScalarType::Float32,
                   SurfaceTensorShape::image(1, 1, 3),
                   payload->data() + 3U,
                   FrameResidency::HostOnly)) == TrackingStatusCode::Ok);
    }
    assert(frame.captureStorage(payload) == TrackingStatusCode::Ok);
    return frame;
}

SurfaceFrame makeCapturedTriangleFrame(int frameId, bool withNormals = true)
{
    auto payload = std::make_shared<std::vector<float>>(
        std::initializer_list<float>{0.0F, 0.0F, 0.0F,
                                     1.0F, 0.0F, 0.0F,
                                     0.0F, 1.0F, 0.0F,
                                     0.0F, 0.0F, 1.0F,
                                     0.0F, 0.0F, 1.0F,
                                     0.0F, 0.0F, 1.0F});

    SurfaceFrameDescriptor descriptor;
    descriptor.frameId = frameId;
    descriptor.timestampNs = static_cast<int64_t>(frameId) * 1000000;
    descriptor.extent.width = 3;
    descriptor.extent.height = 1;
    descriptor.residency = FrameResidency::HostOnly;

    SurfaceFrame frame(descriptor, payload);
    assert(frame.storage().setTensor(SurfaceTensor::external(
               SurfaceAttributeKey::Positions,
               SurfaceScalarType::Float32,
               SurfaceTensorShape::image(1, 3, 3),
               payload->data(),
               FrameResidency::HostOnly)) == TrackingStatusCode::Ok);
    if (withNormals) {
        assert(frame.storage().setTensor(SurfaceTensor::external(
                   SurfaceAttributeKey::Normals,
                   SurfaceScalarType::Float32,
                   SurfaceTensorShape::image(1, 3, 3),
                   payload->data() + 9U,
                   FrameResidency::HostOnly)) == TrackingStatusCode::Ok);
    }
    assert(frame.captureStorage(payload) == TrackingStatusCode::Ok);
    return frame;
}

TrackingDecision makeAcceptedDecision(int frameId, const Eigen::Matrix4f& pose)
{
    TrackingDecision decision;
    decision.type = TrackingDecisionType::Accepted;
    decision.frameId = frameId;
    decision.pose = pose;
    decision.poseValid = true;
    return decision;
}

TrackingMetrics makeMetrics(int frameId)
{
    TrackingMetrics metrics;
    metrics.frameId = frameId;
    metrics.residual = 0.02;
    metrics.overlap = 0.8;
    metrics.correspondenceCount = 1234;
    metrics.priorSource = MotionPriorSource::ConstantVelocity;
    metrics.referenceSource = ReferenceSource::TsdfRaycast;
    return metrics;
}

AcceptedFrameRecord makeRecord(uint64_t ordinal,
                               int frameId,
                               float tx,
                               uint64_t recoveryEpisodeId = 0U,
                               bool withNormals = true,
                               float yawRad = 0.0F)
{
    Eigen::Matrix4f pose = Eigen::Matrix4f::Identity();
    pose(0, 0) = std::cos(yawRad);
    pose(0, 1) = -std::sin(yawRad);
    pose(1, 0) = std::sin(yawRad);
    pose(1, 1) = std::cos(yawRad);
    pose(0, 3) = tx;

    AcceptedFrameRecord record;
    record.commitOrdinal = ordinal;
    record.frameId = frameId;
    record.frame = makeCapturedSinglePointFrame(frameId, tx, withNormals);
    record.pose = pose;
    record.decision = makeAcceptedDecision(frameId, pose);
    record.metrics = makeMetrics(frameId);
    record.recoveryEpisodeId = recoveryEpisodeId;
    record.state = AcceptedFrameRecordState::Committed;
    record.mapRequest.frame = &record.frame;
    record.mapRequest.orderedReferenceFrame = &record.frame;
    record.mapRequest.orderedReferenceNativeView = &record;
    record.mapRequest.orderedReferenceNativeViewKind =
        ReferenceNativeViewKind::LegacyPointImage;
    record.mapRequest.frameValidPointCount = 1;
    record.mapRequest.frameTotalPointCount = 1;
    record.mapRequest.frameValidRatio = 1.0;
    record.mapRequest.alignmentResidual = record.metrics.residual;
    record.mapRequest.alignmentOverlap = record.metrics.overlap;
    record.mapRequest.alignmentCorrespondenceCount =
        record.metrics.correspondenceCount;
    return record;
}

AcceptedFrameRecord makeTriangleRecord(uint64_t ordinal, int frameId, float tx)
{
    Eigen::Matrix4f pose = Eigen::Matrix4f::Identity();
    pose(0, 3) = tx;

    AcceptedFrameRecord record;
    record.commitOrdinal = ordinal;
    record.frameId = frameId;
    record.frame = makeCapturedTriangleFrame(frameId);
    record.pose = pose;
    record.decision = makeAcceptedDecision(frameId, pose);
    record.metrics = makeMetrics(frameId);
    record.state = AcceptedFrameRecordState::Committed;
    record.mapRequest.frame = &record.frame;
    record.mapRequest.orderedReferenceFrame = &record.frame;
    record.mapRequest.orderedReferenceNativeView = &record;
    record.mapRequest.orderedReferenceNativeViewKind =
        ReferenceNativeViewKind::LegacyPointImage;
    record.mapRequest.frameValidPointCount = 3;
    record.mapRequest.frameTotalPointCount = 3;
    record.mapRequest.frameValidRatio = 1.0;
    record.mapRequest.alignmentResidual = record.metrics.residual;
    record.mapRequest.alignmentOverlap = record.metrics.overlap;
    record.mapRequest.alignmentCorrespondenceCount =
        record.metrics.correspondenceCount;
    return record;
}

LoopCueCandidate makeCandidate(const GraphFrameSnapshot& current,
                               const GraphFrameSnapshot& anchor)
{
    LoopCueCandidate candidate;
    candidate.current = graphNodeRef(current);
    candidate.anchor = graphNodeRef(anchor);
    candidate.commitOrdinalGap =
        commitOrdinalGap(current.commitOrdinal, anchor.commitOrdinal);
    candidate.recoveryContext = current.recoveryEpisodeId != 0U ||
                                current.predecessorContinuity ==
                                    PredecessorContinuity::RecoveryGap;
    return candidate;
}

} // namespace

void runTrackingV3GraphOptimizationContract()
{
    const AcceptedFrameRecord first = makeRecord(1U, 101, 0.0F);
    const GraphFrameSnapshot firstSnapshot =
        makeGraphFrameSnapshot(first, nullptr);
    assert(firstSnapshot.commitOrdinal == 1U);
    assert(firstSnapshot.frameId == 101);
    assert(firstSnapshot.retainedFrame.handle());
    assert(firstSnapshot.retainedFrameHasOwnedStorage);
    assert(firstSnapshot.predecessorContinuity ==
           PredecessorContinuity::Unknown);
    assert(firstSnapshot.nodeAdmission ==
           GraphNodeAdmissionReason::FirstNode);
    assert(firstSnapshot.mapIntegration.frameValidPointCount == 1U);
    assert(firstSnapshot.mapIntegration.orderedReferenceNativeViewKind ==
           ReferenceNativeViewKind::LegacyPointImage);

    const AcceptedFrameRecord second = makeRecord(2U, 102, 5.0F);
    const GraphFrameSnapshot secondSnapshot =
        makeGraphFrameSnapshot(second, &firstSnapshot);
    assert(secondSnapshot.predecessorContinuity ==
           PredecessorContinuity::Continuous);
    const auto sequential = makeSequentialEdgeFact(firstSnapshot, secondSnapshot);
    assert(sequential.has_value());
    assert(sequential->from.commitOrdinal == 1U);
    assert(sequential->to.commitOrdinal == 2U);
    assert(sequential->relativePoseValid);
    assert(sequential->relativePose(0, 3) == 5.0F);

    const AcceptedFrameRecord recovery = makeRecord(3U, 103, 9.0F, 88U);
    const GraphFrameSnapshot recoverySnapshot =
        makeGraphFrameSnapshot(recovery, &secondSnapshot);
    assert(recoverySnapshot.predecessorContinuity ==
           PredecessorContinuity::RecoveryGap);
    assert(recoverySnapshot.nodeAdmission ==
           GraphNodeAdmissionReason::RecoveryFrame);
    assert(!makeSequentialEdgeFact(secondSnapshot, recoverySnapshot).has_value());

    OptimizationScheduler emptyScheduler;
    const auto emptyPoll = emptyScheduler.pollRequest();
    assert(emptyPoll);
    assert(!emptyPoll.value.has_value());

    OptimizationScheduler continuousScheduler;
    assert(continuousScheduler.setOptimizationMode(OptimizationMode::Mode10) ==
           TrackingStatusCode::Ok);
    assert(continuousScheduler.notifyFrameAccepted(
               first, first.decision, first.metrics) == TrackingStatusCode::Ok);
    assert(continuousScheduler.snapshots().size() == 1U);
    assert(continuousScheduler.currentEpoch().generation == 1U);
    auto continuousRequest = continuousScheduler.pollRequest();
    assert(continuousRequest);
    assert(continuousRequest.value.has_value());
    assert(continuousRequest.value->kind ==
           OptimizationRequestKind::Continuous);
    assert(continuousRequest.value->state ==
           OptimizationRequestState::Queued);
    assert(continuousScheduler.pollRequest().value == std::nullopt);

    OptimizationScheduler admissionScheduler;
    for (uint64_t ordinal = 1U; ordinal <= 17U; ++ordinal) {
        const AcceptedFrameRecord record =
            makeRecord(ordinal,
                       static_cast<int>(100U + ordinal),
                       static_cast<float>(ordinal));
        assert(admissionScheduler.notifyFrameAccepted(
                   record, record.decision, record.metrics) ==
               TrackingStatusCode::Ok);
    }
    assert(admissionScheduler.snapshots().front().nodeAdmission ==
           GraphNodeAdmissionReason::FirstNode);
    assert(admissionScheduler.snapshots()[15U].nodeAdmission ==
           GraphNodeAdmissionReason::None);
    assert(admissionScheduler.snapshots()[16U].nodeAdmission ==
           GraphNodeAdmissionReason::PeriodicGap);

    OptimizationScheduler overflowScheduler(2U, 2U);
    assert(overflowScheduler.notifyFrameAccepted(
               first, first.decision, first.metrics) == TrackingStatusCode::Ok);
    assert(overflowScheduler.notifyFrameAccepted(
               second, second.decision, second.metrics) == TrackingStatusCode::Ok);
    assert(overflowScheduler.notifyFrameAccepted(
               recovery, recovery.decision, recovery.metrics) == TrackingStatusCode::Ok);
    assert(overflowScheduler.snapshots().size() == 2U);
    assert(overflowScheduler.currentEpoch().needsResync);
    assert(overflowScheduler.backlogOverflowCount() == 1U);
    assert(overflowScheduler.sequentialEdges().size() == 1U);
    assert(overflowScheduler.requestOptimization(
               OptimizationRequestKind::BatchEnd) == TrackingStatusCode::Ok);
    const auto overflowOptimization =
        overflowScheduler.runNextOptimizationCycle();
    assert(overflowOptimization);
    assert(overflowOptimization.value.has_value());
    assert(overflowOptimization.value->status ==
           TrackingStatusCode::InvalidInput);
    assert(overflowOptimization.value->backend ==
           OptimizationBackendKind::ShadowLocal);
    assert(overflowOptimization.value->fallbackUsed);
    assert(overflowOptimization.value->fallbackReason ==
           OptimizationFallbackReason::ExternalBackendUnavailable);
    assert(overflowOptimization.value->graphAdmissibility ==
           OptimizationGraphAdmissibility::NeedsResync);
    assert(!overflowOptimization.value->externalSolverInputReady);
    assert(!overflowScheduler.lastOptimizedPoseOverlay().has_value());
    assert(overflowScheduler.lastRequestState() ==
           OptimizationRequestState::Rejected);

    OptimizationScheduler emptyGraphScheduler;
    assert(emptyGraphScheduler.requestOptimization(
               OptimizationRequestKind::BatchEnd) == TrackingStatusCode::Ok);
    const auto emptyGraphOptimization =
        emptyGraphScheduler.runNextOptimizationCycle();
    assert(emptyGraphOptimization);
    assert(emptyGraphOptimization.value.has_value());
    assert(emptyGraphOptimization.value->status ==
           TrackingStatusCode::InvalidInput);
    assert(emptyGraphOptimization.value->graphAdmissibility ==
           OptimizationGraphAdmissibility::EmptyGraph);
    assert(!emptyGraphOptimization.value->externalSolverInputReady);
    assert(!emptyGraphScheduler.lastOptimizedPoseOverlay().has_value());

    OptimizationScheduler requestScheduler(8U, 2U);
    assert(requestScheduler.notifyFrameAccepted(
               first, first.decision, first.metrics) == TrackingStatusCode::Ok);
    assert(requestScheduler.requestOptimization(
               OptimizationRequestKind::BatchEnd,
               requestScheduler.currentEpoch().generation + 1U,
               false) == TrackingStatusCode::InvalidInput);
    assert(requestScheduler.lastRequestState() ==
           OptimizationRequestState::Stale);
    assert(requestScheduler.requestOptimization(
               OptimizationRequestKind::BatchEnd) == TrackingStatusCode::Ok);
    assert(requestScheduler.requestOptimization(
               OptimizationRequestKind::BatchEnd) == TrackingStatusCode::Ok);
    assert(requestScheduler.requestQueueSize() == 1U);
    assert(requestScheduler.notifyFrameAccepted(
               second, second.decision, second.metrics) == TrackingStatusCode::Ok);
    assert(requestScheduler.requestOptimization(
               OptimizationRequestKind::BatchEnd,
               2U,
               false) == TrackingStatusCode::Ok);
    assert(requestScheduler.requestQueueSize() == 2U);
    assert(requestScheduler.requestOptimization(
               OptimizationRequestKind::Continuous) == TrackingStatusCode::ComputeFailed);
    assert(requestScheduler.lastRequestState() ==
           OptimizationRequestState::Rejected);
    assert(requestScheduler.notifyStopRequested() == TrackingStatusCode::Ok);
    assert(requestScheduler.requestQueueSize() == 0U);
    assert(requestScheduler.lastRequestState() ==
           OptimizationRequestState::Cancelled);

    const AcceptedFrameRecord third = makeRecord(3U, 103, 20.0F);
    const GraphFrameSnapshot thirdSnapshot =
        makeGraphFrameSnapshot(third, &secondSnapshot);
    const AcceptedFrameRecord revisit = makeRecord(4U, 104, 0.0F);
    const GraphFrameSnapshot revisitSnapshot =
        makeGraphFrameSnapshot(revisit, &thirdSnapshot);

    LoopCueDetector detector;
    const std::vector<GraphFrameSnapshot> history{
        firstSnapshot, secondSnapshot, thirdSnapshot};
    const std::vector<LoopCueCandidate> candidates =
        detector.detect(history, revisitSnapshot);
    assert(candidates.size() == 1U);
    assert(candidates.front().anchor.commitOrdinal == 1U);
    assert(detector.classifyCandidate(secondSnapshot, firstSnapshot) ==
           SurfaceRevisitRejectReason::AdjacentOrSequential);

    std::vector<GraphFrameSnapshot> distributedHistory;
    const GraphFrameSnapshot* distributedPredecessor = nullptr;
    for (uint64_t ordinal = 1U; ordinal <= 129U; ordinal += 16U) {
        const AcceptedFrameRecord record =
            makeRecord(ordinal,
                       static_cast<int>(200U + ordinal),
                       static_cast<float>(ordinal));
        distributedHistory.push_back(
            makeGraphFrameSnapshot(record, distributedPredecessor));
        distributedPredecessor = &distributedHistory.back();
    }
    const AcceptedFrameRecord distributedCurrentRecord =
        makeRecord(145U, 345, 145.0F);
    const GraphFrameSnapshot distributedCurrent =
        makeGraphFrameSnapshot(distributedCurrentRecord,
                               &distributedHistory.back());
    const LoopCueDetector distributedDetector(
        LoopCueDetectorOptions{3U, 4U});
    const std::vector<LoopCueCandidate> distributedCandidates =
        distributedDetector.detect(distributedHistory, distributedCurrent);
    assert(distributedCandidates.size() == 4U);
    assert(distributedCandidates[0U].anchor.commitOrdinal == 129U);
    assert(distributedCandidates[1U].anchor.commitOrdinal == 97U);
    assert(distributedCandidates[2U].anchor.commitOrdinal == 49U);
    assert(distributedCandidates[3U].anchor.commitOrdinal == 1U);

    SurfaceRevisitVerifier verifier;
    const SurfaceRevisitVerification accepted =
        verifier.verify(revisitSnapshot, firstSnapshot,
                        makeCandidate(revisitSnapshot, firstSnapshot));
    assert(accepted.accepted);
    assert(accepted.fact.status == SurfaceRevisitEdgeStatus::Accepted);
    assert(accepted.fact.from.commitOrdinal == 4U);
    assert(accepted.fact.to.commitOrdinal == 1U);
    assert(accepted.fact.relativePoseValid);
    assert(accepted.fact.rejectReason == SurfaceRevisitRejectReason::None);
    assert(accepted.fact.currentSampleCount == 1U);
    assert(accepted.fact.anchorSampleCount == 1U);
    assert(accepted.fact.correspondenceCount == 1);
    assert(accepted.fact.overlap == 1.0);
    assert(accepted.fact.normalCoverage == 1.0);
    assert(accepted.fact.observableDof >= 1);
    assert(accepted.fact.observabilityScore > 0.0);
    assert(accepted.fact.informationMatrix.maxCoeff() > 0.0);

    const SurfaceRevisitVerification adjacentReject =
        verifier.verify(secondSnapshot, firstSnapshot,
                        makeCandidate(secondSnapshot, firstSnapshot));
    assert(!adjacentReject.accepted);
    assert(adjacentReject.fact.status == SurfaceRevisitEdgeStatus::Rejected);
    assert(adjacentReject.fact.rejectReason ==
           SurfaceRevisitRejectReason::AdjacentOrSequential);

    GraphFrameSnapshot missingStorage = revisitSnapshot;
    missingStorage.retainedFrame = SurfaceFrame{};
    missingStorage.retainedFrameHasOwnedStorage = false;
    const SurfaceRevisitVerification missingStorageReject =
        verifier.verify(missingStorage, firstSnapshot,
                        makeCandidate(missingStorage, firstSnapshot));
    assert(!missingStorageReject.accepted);
    assert(missingStorageReject.fact.rejectReason ==
           SurfaceRevisitRejectReason::MissingOwnedStorage);

    const AcceptedFrameRecord missingNormalsRecord =
        makeRecord(7U, 107, 0.0F, 0U, false);
    const GraphFrameSnapshot missingNormalsSnapshot =
        makeGraphFrameSnapshot(missingNormalsRecord, &revisitSnapshot);
    const SurfaceRevisitVerification missingNormalsReject =
        verifier.verify(missingNormalsSnapshot, firstSnapshot,
                        makeCandidate(missingNormalsSnapshot, firstSnapshot));
    assert(!missingNormalsReject.accepted);
    assert(missingNormalsReject.fact.rejectReason ==
           SurfaceRevisitRejectReason::MissingNormals);

    const AcceptedFrameRecord farRevisit = makeRecord(6U, 106, 20.0F);
    const GraphFrameSnapshot farRevisitSnapshot =
        makeGraphFrameSnapshot(farRevisit, &revisitSnapshot);
    const SurfaceRevisitVerification geometryReject =
        verifier.verify(farRevisitSnapshot, firstSnapshot,
                        makeCandidate(farRevisitSnapshot, firstSnapshot));
    assert(!geometryReject.accepted);
    assert(geometryReject.fact.rejectReason ==
           SurfaceRevisitRejectReason::GeometryMismatch);
    assert(geometryReject.fact.centroidDistanceMm > 1.0);
    assert(geometryReject.fact.centroidGateRejected);
    assert(!geometryReject.fact.centroidPrealigned);

    const AcceptedFrameRecord triangleAnchor =
        makeTriangleRecord(10U, 110, 0.0F);
    const GraphFrameSnapshot triangleAnchorSnapshot =
        makeGraphFrameSnapshot(triangleAnchor, &farRevisitSnapshot);
    const AcceptedFrameRecord triangleRevisit =
        makeTriangleRecord(14U, 114, 20.0F);
    const GraphFrameSnapshot triangleRevisitSnapshot =
        makeGraphFrameSnapshot(triangleRevisit, &triangleAnchorSnapshot);
    const SurfaceRevisitVerification centroidSeeded =
        verifier.verify(triangleRevisitSnapshot,
                        triangleAnchorSnapshot,
                        makeCandidate(triangleRevisitSnapshot,
                                      triangleAnchorSnapshot));
    assert(centroidSeeded.accepted);
    assert(centroidSeeded.fact.centroidDistanceMm > 1.0);
    assert(!centroidSeeded.fact.centroidGateRejected);
    assert(centroidSeeded.fact.centroidPrealigned);

    SurfaceRevisitEdgeFact postIcpGeometryReject = geometryReject.fact;
    postIcpGeometryReject.centroidGateRejected = false;
    postIcpGeometryReject.centroidDistanceMm = 0.5;
    postIcpGeometryReject.residual = 2.0;

    const std::vector<SurfaceRevisitEdgeFact> diagnosticFacts{
        accepted.fact,
        centroidSeeded.fact,
        missingNormalsReject.fact,
        geometryReject.fact,
        postIcpGeometryReject};
    const SurfaceRevisitEdgeDiagnosticsSummary diagnosticSummary =
        summarizeSurfaceRevisitEdges(diagnosticFacts);
    assert(diagnosticSummary.total == 5U);
    assert(diagnosticSummary.accepted == 2U);
    assert(diagnosticSummary.rejected == 3U);
    assert(diagnosticSummary.rejectReasonCounts[static_cast<std::size_t>(
               SurfaceRevisitRejectReason::MissingNormals)] == 1U);
    assert(diagnosticSummary.rejectReasonCounts[static_cast<std::size_t>(
               SurfaceRevisitRejectReason::GeometryMismatch)] == 2U);
    assert(diagnosticSummary.geometryMismatchRejected == 2U);
    assert(diagnosticSummary.centroidGateRejected == 1U);
    assert(diagnosticSummary.centroidPrealigned == 1U);
    assert(diagnosticSummary.hasCentroidGateReject);
    assert(diagnosticSummary.maxCentroidGateDistanceMm ==
           geometryReject.fact.centroidDistanceMm);
    assert(diagnosticSummary.hasGeometryMismatch);
    assert(diagnosticSummary.maxGeometryMismatchFrom.commitOrdinal ==
           postIcpGeometryReject.from.commitOrdinal);
    assert(diagnosticSummary.maxGeometryMismatchTo.commitOrdinal ==
           postIcpGeometryReject.to.commitOrdinal);

    const AcceptedFrameRecord recoveryRevisit = makeRecord(5U, 105, 0.0F, 77U);
    const GraphFrameSnapshot recoveryRevisitSnapshot =
        makeGraphFrameSnapshot(recoveryRevisit, &revisitSnapshot);
    const SurfaceRevisitVerification recoveryVerification =
        verifier.verify(recoveryRevisitSnapshot, firstSnapshot,
                        makeCandidate(recoveryRevisitSnapshot, firstSnapshot));
    assert(recoveryVerification.accepted);
    assert(recoveryVerification.fact.recoveryContext);

    const auto recoveryObservation =
        makeRecoveryObservation(recoveryRevisitSnapshot, &revisitSnapshot);
    assert(recoveryObservation.has_value());
    assert(recoveryObservation->recoveryEpisodeId == 77U);
    assert(recoveryObservation->recovery.commitOrdinal == 5U);
    assert(recoveryObservation->lastAcceptedBeforeRecovery.has_value());
    assert(recoveryObservation->lastAcceptedBeforeRecovery->commitOrdinal == 4U);
    const RecoveryEdgeFact pendingRecoveryEdge =
        makePendingRecoveryEdgeFact(*recoveryObservation);
    assert(pendingRecoveryEdge.pendingAttribution);
    assert(pendingRecoveryEdge.from.commitOrdinal == 5U);
    assert(pendingRecoveryEdge.to.commitOrdinal == 0U);
    const RecoveryEdgeFact attributedRecoveryEdge =
        makeAttributedRecoveryEdgeFact(*recoveryObservation,
                                       graphNodeRef(firstSnapshot),
                                       recoveryVerification.fact.relativePose,
                                       recoveryVerification.fact.relativePoseValid);
    assert(!attributedRecoveryEdge.pendingAttribution);
    assert(attributedRecoveryEdge.to.commitOrdinal == 1U);
    assert(attributedRecoveryEdge.to.commitOrdinal !=
           attributedRecoveryEdge.recoveryEpisodeId);

    OptimizationScheduler revisitScheduler;
    assert(revisitScheduler.notifyFrameAccepted(
               first, first.decision, first.metrics) == TrackingStatusCode::Ok);
    assert(revisitScheduler.notifyFrameAccepted(
               second, second.decision, second.metrics) == TrackingStatusCode::Ok);
    assert(revisitScheduler.notifyFrameAccepted(
               third, third.decision, third.metrics) == TrackingStatusCode::Ok);
    assert(revisitScheduler.notifyFrameAccepted(
               revisit, revisit.decision, revisit.metrics) == TrackingStatusCode::Ok);
    assert(revisitScheduler.surfaceRevisitEdges().size() == 1U);
    assert(revisitScheduler.surfaceRevisitEdges().front().status ==
           SurfaceRevisitEdgeStatus::Accepted);

    OptimizationScheduler deferredScheduler(4U);
    deferredScheduler.setDeferRoutineRevisits(true);
    assert(deferredScheduler.setOptimizationMode(OptimizationMode::Mode01) ==
           TrackingStatusCode::Ok);
    for (const auto* record : {&first, &second, &third, &revisit}) {
        assert(deferredScheduler.notifyFrameAccepted(*record, record->decision,
                                                     record->metrics) ==
               TrackingStatusCode::Ok);
    }
    assert(deferredScheduler.currentEpoch().generation == 4U);
    assert(deferredScheduler.eventCount() == 4U);
    assert(deferredScheduler.sequentialEdges().size() ==
           revisitScheduler.sequentialEdges().size());
    assert(deferredScheduler.pendingRoutineRevisits() == 3U);
    assert(deferredScheduler.surfaceRevisitEdges().empty());
    assert(deferredScheduler.timing().liveCandidates == 0U);
    assert(deferredScheduler.notifyFinishRequested() == TrackingStatusCode::Ok);
    const auto deferredOptimization = deferredScheduler.runNextOptimizationCycle();
    assert(deferredOptimization && deferredOptimization.value.has_value());
    assert(deferredScheduler.pendingRoutineRevisits() == 0U);
    assert(deferredScheduler.timing().deferredCandidates == 1U);
    const auto& eagerFact = revisitScheduler.surfaceRevisitEdges().front();
    const auto& deferredFacts = deferredScheduler.surfaceRevisitEdges();
    assert(deferredFacts.size() == 1U);
    assert(deferredFacts.front().status == eagerFact.status);
    assert(deferredFacts.front().from.commitOrdinal == eagerFact.from.commitOrdinal);
    assert(deferredFacts.front().to.commitOrdinal == eagerFact.to.commitOrdinal);
    assert(deferredFacts.front().relativePose.isApprox(eagerFact.relativePose));
    deferredScheduler.materializeDeferredRoutineRevisits();
    assert(deferredFacts.size() == 1U);

    OptimizationScheduler rejectedRevisitScheduler;
    assert(rejectedRevisitScheduler.notifyFrameAccepted(
               first, first.decision, first.metrics) == TrackingStatusCode::Ok);
    assert(rejectedRevisitScheduler.notifyFrameAccepted(
               second, second.decision, second.metrics) == TrackingStatusCode::Ok);
    assert(rejectedRevisitScheduler.notifyFrameAccepted(
               third, third.decision, third.metrics) == TrackingStatusCode::Ok);
    assert(rejectedRevisitScheduler.notifyFrameAccepted(
               farRevisit,
               farRevisit.decision,
               farRevisit.metrics) == TrackingStatusCode::Ok);
    assert(rejectedRevisitScheduler.surfaceRevisitEdges().size() == 1U);
    assert(rejectedRevisitScheduler.surfaceRevisitEdges().front().status ==
           SurfaceRevisitEdgeStatus::Rejected);
    assert(rejectedRevisitScheduler.surfaceRevisitEdges().front().rejectReason ==
           SurfaceRevisitRejectReason::GeometryMismatch);
    assert(rejectedRevisitScheduler.requestOptimization(
               OptimizationRequestKind::BatchEnd) == TrackingStatusCode::Ok);
    const auto rejectedOptimization =
        rejectedRevisitScheduler.runNextOptimizationCycle();
    assert(rejectedOptimization);
    assert(rejectedOptimization.value.has_value());
    assert(rejectedOptimization.value->status == TrackingStatusCode::Ok);
    assert(rejectedOptimization.value->backend ==
           OptimizationBackendKind::ShadowLocal);
    assert(rejectedOptimization.value->fallbackUsed);
    assert(rejectedOptimization.value->fallbackReason ==
           OptimizationFallbackReason::ExternalBackendUnavailable);
    assert(rejectedOptimization.value->graphAdmissibility ==
           OptimizationGraphAdmissibility::NoUsableSurfaceRevisitEdges);
    assert(!rejectedOptimization.value->externalSolverInputReady);
    assert(!rejectedOptimization.value->se3BackendValidationPassed);
    assert(!rejectedOptimization.value->refusionReady);
    assert(rejectedOptimization.value->refusionGate ==
           OptimizationRefusionGate::NoUsableSurfaceRevisitEdges);
    assert(rejectedOptimization.value->surfaceRevisitEdgeCount == 0U);
    assert(rejectedOptimization.value->rejectedSurfaceRevisitEdgeCount == 1U);
    assert(rejectedRevisitScheduler.lastOptimizedPoseOverlay().has_value());
    bool sawRejectedOverlayEdge = false;
    for (const PoseGraphEdgeDiagnostic& diagnostic :
         rejectedRevisitScheduler.lastOptimizedPoseOverlay()
             ->edgeDiagnostics) {
        sawRejectedOverlayEdge =
            sawRejectedOverlayEdge ||
            (diagnostic.kind == PoseGraphEdgeKind::SurfaceRevisit &&
             !diagnostic.usedInGraph &&
             diagnostic.revisitStatus == SurfaceRevisitEdgeStatus::Rejected);
    }
    assert(sawRejectedOverlayEdge);

    OptimizationScheduler shadowSolveScheduler;
    const AcceptedFrameRecord shadowAnchor = makeRecord(1U, 301, 0.0F);
    assert(shadowSolveScheduler.publishSnapshot(
               makeGraphFrameSnapshot(shadowAnchor, nullptr)) ==
           TrackingStatusCode::Ok);
    const AcceptedFrameRecord shadowDrift =
        makeRecord(2U, 302, 4.0F, 0U, true, 0.02F);
    assert(shadowSolveScheduler.publishSnapshot(
               makeGraphFrameSnapshot(shadowDrift,
                                      &shadowSolveScheduler.snapshots().back())) ==
           TrackingStatusCode::Ok);
    const AcceptedFrameRecord shadowTail =
        makeRecord(3U, 303, 5.0F, 0U, true, 0.02F);
    assert(shadowSolveScheduler.publishSnapshot(
               makeGraphFrameSnapshot(shadowTail,
                                      &shadowSolveScheduler.snapshots().back())) ==
           TrackingStatusCode::Ok);
    SurfaceRevisitEdgeFact correctionEdge;
    correctionEdge.from = GraphNodeRef{2U, 302};
    correctionEdge.to = GraphNodeRef{1U, 301};
    correctionEdge.relativePose = Eigen::Matrix4f::Identity();
    correctionEdge.relativePoseValid = true;
    correctionEdge.status = SurfaceRevisitEdgeStatus::Accepted;
    correctionEdge.residual = 0.1;
    correctionEdge.overlap = 0.9;
    correctionEdge.correspondenceCount = 10;
    assert(shadowSolveScheduler.publishSurfaceRevisitEdgeFact(
               correctionEdge) == TrackingStatusCode::Ok);
    assert(shadowSolveScheduler.requestOptimization(
               OptimizationRequestKind::BatchEnd) == TrackingStatusCode::Ok);
    const auto shadowSolve = shadowSolveScheduler.runNextOptimizationCycle();
    assert(shadowSolve);
    assert(shadowSolve.value.has_value());
    assert(shadowSolve.value->status == TrackingStatusCode::Ok);
    assert(shadowSolve.value->backend ==
           OptimizationBackendKind::InternalPoseGraph);
    assert(!shadowSolve.value->fallbackUsed);
    assert(shadowSolve.value->fallbackReason ==
           OptimizationFallbackReason::None);
    assert(shadowSolve.value->graphAdmissibility ==
           OptimizationGraphAdmissibility::Ready);
    assert(shadowSolve.value->externalSolverInputReady);
    assert(shadowSolve.value->se3BackendValidationPassed);
    assert(shadowSolve.value->refusionReady);
    assert(shadowSolve.value->refusionGate ==
           OptimizationRefusionGate::Ready);
    assert(shadowSolve.value->poseDeltaMaxMm > 0.0);
    assert(shadowSolve.value->poseRotationDeltaAverageRad >= 0.0);
    assert(shadowSolve.value->poseRotationDeltaMaxRad > 0.0);
    assert(shadowSolve.value->poseRotationDeltaMaxRad <= 0.065001);
    assert(shadowSolve.value->poseRotationDeltaMaxRad >=
           shadowSolve.value->poseRotationDeltaAverageRad);
    assert(shadowSolve.value->surfaceRevisitEdgeCount == 1U);
    assert(shadowSolve.value->changedPoseCount == 2U);
    assert(shadowSolveScheduler.lastOptimizedPoseOverlay().has_value());
    const OptimizedPoseOverlay& shadowOverlay =
        *shadowSolveScheduler.lastOptimizedPoseOverlay();
    bool sawChangedDriftPose = false;
    bool sawChangedTailPose = false;
    bool sawCorrectionDiagnostic = false;
    for (const OptimizedPosePatch& patch : shadowOverlay.poses) {
        if (patch.node.commitOrdinal == 2U && patch.changed) {
            assert(!patch.globalPose.isApprox(patch.trackingPose));
        }
        sawChangedDriftPose =
            sawChangedDriftPose ||
            (patch.node.commitOrdinal == 2U &&
             patch.changed &&
             patch.trackingPose(0, 3) == 4.0F &&
             patch.globalPose(0, 3) < patch.trackingPose(0, 3));
        sawChangedTailPose =
            sawChangedTailPose ||
            (patch.node.commitOrdinal == 3U &&
             patch.changed &&
             patch.globalPose(0, 3) < patch.trackingPose(0, 3));
    }
    for (const PoseGraphEdgeDiagnostic& diagnostic :
         shadowOverlay.edgeDiagnostics) {
        sawCorrectionDiagnostic =
            sawCorrectionDiagnostic ||
            (diagnostic.kind == PoseGraphEdgeKind::SurfaceRevisit &&
             diagnostic.usedInGraph &&
             diagnostic.robustWeight > 0.0 &&
             diagnostic.poseMismatchMm > 0.0);
    }
    assert(sawChangedDriftPose);
    assert(sawChangedTailPose);
    assert(sawCorrectionDiagnostic);

    OptimizationScheduler invalidSe3Scheduler;
    const AcceptedFrameRecord invalidAnchor = makeRecord(1U, 321, 0.0F);
    assert(invalidSe3Scheduler.publishSnapshot(
               makeGraphFrameSnapshot(invalidAnchor, nullptr)) ==
           TrackingStatusCode::Ok);
    AcceptedFrameRecord invalidDrift = makeRecord(2U, 322, 4.0F);
    invalidDrift.pose(0, 0) = 2.0F;
    invalidDrift.decision.pose = invalidDrift.pose;
    assert(invalidSe3Scheduler.publishSnapshot(
               makeGraphFrameSnapshot(invalidDrift,
                                      &invalidSe3Scheduler.snapshots().back())) ==
           TrackingStatusCode::Ok);
    const AcceptedFrameRecord invalidTail = makeRecord(3U, 323, 5.0F);
    assert(invalidSe3Scheduler.publishSnapshot(
               makeGraphFrameSnapshot(invalidTail,
                                      &invalidSe3Scheduler.snapshots().back())) ==
           TrackingStatusCode::Ok);
    SurfaceRevisitEdgeFact invalidSe3Edge;
    invalidSe3Edge.from = GraphNodeRef{2U, 322};
    invalidSe3Edge.to = GraphNodeRef{1U, 321};
    invalidSe3Edge.relativePose = Eigen::Matrix4f::Identity();
    invalidSe3Edge.relativePoseValid = true;
    invalidSe3Edge.status = SurfaceRevisitEdgeStatus::Accepted;
    invalidSe3Edge.residual = 0.1;
    invalidSe3Edge.overlap = 0.9;
    invalidSe3Edge.correspondenceCount = 10;
    assert(invalidSe3Scheduler.publishSurfaceRevisitEdgeFact(invalidSe3Edge) ==
           TrackingStatusCode::Ok);
    assert(invalidSe3Scheduler.requestOptimization(
               OptimizationRequestKind::BatchEnd) == TrackingStatusCode::Ok);
    const auto invalidSe3Solve = invalidSe3Scheduler.runNextOptimizationCycle();
    assert(invalidSe3Solve);
    assert(invalidSe3Solve.value.has_value());
    assert(invalidSe3Solve.value->status == TrackingStatusCode::Ok);
    assert(invalidSe3Solve.value->backend ==
           OptimizationBackendKind::InternalPoseGraph);
    assert(invalidSe3Solve.value->externalSolverInputReady);
    assert(!invalidSe3Solve.value->se3BackendValidationPassed);
    assert(!invalidSe3Solve.value->refusionReady);
    assert(invalidSe3Solve.value->refusionGate ==
           OptimizationRefusionGate::Se3BackendNotValidated);
    assert(shadowSolveScheduler.snapshots()[1].trackingPose(0, 3) ==
           4.0F);

    OptimizationScheduler switchedEdgeScheduler;
    const AcceptedFrameRecord switchedAnchor = makeRecord(1U, 401, 0.0F);
    assert(switchedEdgeScheduler.publishSnapshot(
               makeGraphFrameSnapshot(switchedAnchor, nullptr)) ==
           TrackingStatusCode::Ok);
    const AcceptedFrameRecord switchedDrift = makeRecord(2U, 402, 30.0F);
    assert(switchedEdgeScheduler.publishSnapshot(
               makeGraphFrameSnapshot(switchedDrift,
                                      &switchedEdgeScheduler.snapshots().back())) ==
           TrackingStatusCode::Ok);
    SurfaceRevisitEdgeFact badAcceptedEdge = correctionEdge;
    badAcceptedEdge.from = GraphNodeRef{2U, 402};
    badAcceptedEdge.to = GraphNodeRef{1U, 401};
    assert(switchedEdgeScheduler.publishSurfaceRevisitEdgeFact(
               badAcceptedEdge) == TrackingStatusCode::Ok);
    assert(switchedEdgeScheduler.requestOptimization(
               OptimizationRequestKind::BatchEnd) == TrackingStatusCode::Ok);
    const auto switchedSolve =
        switchedEdgeScheduler.runNextOptimizationCycle();
    assert(switchedSolve);
    assert(switchedSolve.value.has_value());
    assert(switchedSolve.value->status == TrackingStatusCode::Ok);
    assert(switchedSolve.value->graphAdmissibility ==
           OptimizationGraphAdmissibility::NoUsableSurfaceRevisitEdges);
    assert(!switchedSolve.value->externalSolverInputReady);
    assert(!switchedSolve.value->refusionReady);
    assert(switchedSolve.value->refusionGate ==
           OptimizationRefusionGate::NoUsableSurfaceRevisitEdges);
    assert(switchedSolve.value->surfaceRevisitEdgeCount == 0U);
    assert(switchedSolve.value->switchedSurfaceRevisitEdgeCount == 1U);
    assert(switchedSolve.value->changedPoseCount == 0U);
    assert(switchedEdgeScheduler.lastOptimizedPoseOverlay().has_value());
    bool sawSwitchedAcceptedEdge = false;
    for (const PoseGraphEdgeDiagnostic& diagnostic :
         switchedEdgeScheduler.lastOptimizedPoseOverlay()->edgeDiagnostics) {
        sawSwitchedAcceptedEdge =
            sawSwitchedAcceptedEdge ||
            (diagnostic.kind == PoseGraphEdgeKind::SurfaceRevisit &&
             diagnostic.revisitStatus == SurfaceRevisitEdgeStatus::Accepted &&
             diagnostic.switchedOut &&
             !diagnostic.usedInGraph &&
             diagnostic.robustWeight == 0.0);
    }
    assert(sawSwitchedAcceptedEdge);

    OptimizationScheduler weakAcceptedEdgeScheduler;
    const AcceptedFrameRecord weakAnchor = makeRecord(1U, 501, 0.0F);
    assert(weakAcceptedEdgeScheduler.publishSnapshot(
               makeGraphFrameSnapshot(weakAnchor, nullptr)) ==
           TrackingStatusCode::Ok);
    const AcceptedFrameRecord weakDrift = makeRecord(2U, 502, 12.0F);
    assert(weakAcceptedEdgeScheduler.publishSnapshot(
               makeGraphFrameSnapshot(weakDrift,
                                      &weakAcceptedEdgeScheduler.snapshots().back())) ==
           TrackingStatusCode::Ok);
    SurfaceRevisitEdgeFact weakAcceptedEdge = correctionEdge;
    weakAcceptedEdge.from = GraphNodeRef{2U, 502};
    weakAcceptedEdge.to = GraphNodeRef{1U, 501};
    assert(weakAcceptedEdgeScheduler.publishSurfaceRevisitEdgeFact(
               weakAcceptedEdge) == TrackingStatusCode::Ok);
    assert(weakAcceptedEdgeScheduler.requestOptimization(
               OptimizationRequestKind::BatchEnd) == TrackingStatusCode::Ok);
    const auto weakAcceptedSolve =
        weakAcceptedEdgeScheduler.runNextOptimizationCycle();
    assert(weakAcceptedSolve);
    assert(weakAcceptedSolve.value.has_value());
    assert(weakAcceptedSolve.value->status == TrackingStatusCode::Ok);
    assert(weakAcceptedSolve.value->graphAdmissibility ==
           OptimizationGraphAdmissibility::NoUsableSurfaceRevisitEdges);
    assert(!weakAcceptedSolve.value->externalSolverInputReady);
    assert(!weakAcceptedSolve.value->refusionReady);
    assert(weakAcceptedSolve.value->refusionGate ==
           OptimizationRefusionGate::NoUsableSurfaceRevisitEdges);
    assert(weakAcceptedSolve.value->surfaceRevisitEdgeCount == 0U);
    assert(weakAcceptedSolve.value->switchedSurfaceRevisitEdgeCount == 1U);
    assert(weakAcceptedSolve.value->changedPoseCount == 0U);
    bool sawQualityGateAcceptedEdge = false;
    for (const PoseGraphEdgeDiagnostic& diagnostic :
         weakAcceptedEdgeScheduler.lastOptimizedPoseOverlay()->edgeDiagnostics) {
        sawQualityGateAcceptedEdge =
            sawQualityGateAcceptedEdge ||
            (diagnostic.kind == PoseGraphEdgeKind::SurfaceRevisit &&
             diagnostic.revisitStatus == SurfaceRevisitEdgeStatus::Accepted &&
             diagnostic.switchedOut &&
             !diagnostic.usedInGraph &&
             diagnostic.robustWeight > 0.0 &&
             diagnostic.robustWeight < 0.5);
    }
    assert(sawQualityGateAcceptedEdge);

    OptimizationScheduler recoveryScheduler;
    assert(recoveryScheduler.notifyFrameAccepted(
               first, first.decision, first.metrics) == TrackingStatusCode::Ok);
    assert(recoveryScheduler.notifyFrameAccepted(
               second, second.decision, second.metrics) == TrackingStatusCode::Ok);
    assert(recoveryScheduler.notifyFrameAccepted(
               third, third.decision, third.metrics) == TrackingStatusCode::Ok);

    const AcceptedFrameRecord recoveryFirst =
        makeRecord(4U, 204, 0.0F, 900U);
    assert(recoveryScheduler.notifyFrameAccepted(
               recoveryFirst,
               recoveryFirst.decision,
               recoveryFirst.metrics) == TrackingStatusCode::Ok);
    assert(recoveryScheduler.recoveryObservations().size() == 1U);
    assert(recoveryScheduler.recoveryEdges().size() == 2U);
    assert(recoveryScheduler.recoveryEdges().front().pendingAttribution);
    assert(!recoveryScheduler.recoveryEdges().back().pendingAttribution);
    assert(recoveryScheduler.recoveryEdges().back().to.commitOrdinal == 1U);
    assert(recoveryScheduler.attributedRecoveryEdges().size() == 1U);
    assert(recoveryScheduler.surfaceRevisitEdges().empty());
    bool sawPendingRecovery = false;
    bool sawAttributedRecovery = false;
    for (const RecoveryPromotionDecision& decision :
         recoveryScheduler.recoveryPromotionDecisions()) {
        sawPendingRecovery =
            sawPendingRecovery ||
            decision.state == RecoveryPromotionState::PendingAttribution;
        sawAttributedRecovery =
            sawAttributedRecovery ||
            decision.state == RecoveryPromotionState::Attributed;
    }
    assert(sawPendingRecovery);
    assert(sawAttributedRecovery);

    const AcceptedFrameRecord recoveryRejected =
        makeRecord(5U, 205, 20.0F, 901U);
    assert(recoveryScheduler.notifyFrameAccepted(
               recoveryRejected,
               recoveryRejected.decision,
               recoveryRejected.metrics) == TrackingStatusCode::Ok);
    bool sawRejectedRecovery = false;
    for (const RecoveryPromotionDecision& decision :
         recoveryScheduler.recoveryPromotionDecisions()) {
        sawRejectedRecovery =
            sawRejectedRecovery ||
            (decision.state == RecoveryPromotionState::Rejected &&
             decision.rejectReason ==
                 RecoveryPromotionRejectReason::VerifierRejected &&
             decision.verifierRejectReason ==
                 SurfaceRevisitRejectReason::GeometryMismatch);
    }
    assert(sawRejectedRecovery);

    const AcceptedFrameRecord recoverySecond =
        makeRecord(6U, 206, 0.0F, 900U);
    assert(recoveryScheduler.notifyFrameAccepted(
               recoverySecond,
               recoverySecond.decision,
               recoverySecond.metrics) == TrackingStatusCode::Ok);
    bool secondRecoveryKeptEpisodeStart = false;
    for (const RecoveryObservation& observation :
         recoveryScheduler.recoveryObservations()) {
        secondRecoveryKeptEpisodeStart =
            secondRecoveryKeptEpisodeStart ||
            (observation.recoveryEpisodeId == 900U &&
             observation.recovery.commitOrdinal == 6U &&
             observation.lastAcceptedBeforeRecovery.has_value() &&
             observation.lastAcceptedBeforeRecovery->commitOrdinal == 3U);
    }
    assert(secondRecoveryKeptEpisodeStart);
    bool sawPromotedRecovery = false;
    for (const RecoveryPromotionDecision& decision :
         recoveryScheduler.recoveryPromotionDecisions()) {
        sawPromotedRecovery =
            sawPromotedRecovery ||
            (decision.state ==
                 RecoveryPromotionState::PromotedSurfaceRevisit &&
             decision.recoveryEpisodeId == 900U &&
             decision.anchor.commitOrdinal == 1U &&
             decision.consistentObservationCount >= 2U);
    }
    assert(sawPromotedRecovery);
    assert(recoveryScheduler.surfaceRevisitEdges().size() == 1U);
    assert(recoveryScheduler.surfaceRevisitEdges().front().status ==
           SurfaceRevisitEdgeStatus::Promoted);
    assert(recoveryScheduler.surfaceRevisitEdges().front().recoveryContext);
    const Eigen::Matrix4f preOptimizationPose =
        recoveryScheduler.snapshots().front().trackingPose;
    assert(recoveryScheduler.requestOptimization(
               OptimizationRequestKind::BatchEnd) == TrackingStatusCode::Ok);
    const auto optimization = recoveryScheduler.runNextOptimizationCycle();
    assert(optimization);
    assert(optimization.value.has_value());
    assert(optimization.value->status == TrackingStatusCode::Ok);
    assert(optimization.value->backend ==
           OptimizationBackendKind::InternalPoseGraph);
    assert(!optimization.value->fallbackUsed);
    assert(optimization.value->fallbackReason ==
           OptimizationFallbackReason::None);
    assert(optimization.value->graphAdmissibility ==
           OptimizationGraphAdmissibility::Ready);
    assert(optimization.value->externalSolverInputReady);
    assert(optimization.value->se3BackendValidationPassed);
    assert(optimization.value->refusionReady);
    assert(optimization.value->refusionGate ==
           OptimizationRefusionGate::Ready);
    assert(optimization.value->poseDeltaAverageMm >= 0.0);
    assert(optimization.value->poseDeltaMaxMm >=
           optimization.value->poseDeltaAverageMm);
    assert(optimization.value->poseRotationDeltaAverageRad >= 0.0);
    assert(optimization.value->poseRotationDeltaMaxRad >=
           optimization.value->poseRotationDeltaAverageRad);
    assert(optimization.value->nodeCount ==
           recoveryScheduler.snapshots().size());
    assert(optimization.value->surfaceRevisitEdgeCount == 1U);
    assert(recoveryScheduler.lastRequestState() ==
           OptimizationRequestState::Ready);
    assert(recoveryScheduler.lastOptimizedPoseOverlay().has_value());
    const OptimizedPoseOverlay& overlay =
        *recoveryScheduler.lastOptimizedPoseOverlay();
    assert(overlay.ready);
    assert(overlay.baseEpoch.generation ==
           optimization.value->baseEpoch.generation);
    assert(overlay.globalVersion == optimization.value->globalVersion);
    assert(overlay.poses.size() == recoveryScheduler.snapshots().size());
    bool sawPromotedOverlayEdge = false;
    for (const PoseGraphEdgeDiagnostic& diagnostic :
         overlay.edgeDiagnostics) {
        sawPromotedOverlayEdge =
            sawPromotedOverlayEdge ||
            (diagnostic.kind == PoseGraphEdgeKind::SurfaceRevisit &&
             diagnostic.usedInGraph &&
             diagnostic.recoveryContext &&
             diagnostic.revisitStatus == SurfaceRevisitEdgeStatus::Promoted);
    }
    assert(sawPromotedOverlayEdge);
    assert(recoveryScheduler.snapshots().front().trackingPose.isApprox(
        preOptimizationPose));

    std::ostringstream candidateCsv;
    writeLoopCueCandidateCsvHeader(candidateCsv);
    writeLoopCueCandidateCsvRow(candidateCsv, candidates.front());
    const std::string candidateCsvText = candidateCsv.str();
    assert(candidateCsvText.find("currentCommitOrdinal") != std::string::npos);
    assert(candidateCsvText.find("MetadataTemporal") != std::string::npos);

    std::ostringstream revisitCsv;
    writeSurfaceRevisitEdgesCsv(revisitCsv,
                                revisitScheduler.surfaceRevisitEdges());
    const std::string revisitCsvText = revisitCsv.str();
    assert(revisitCsvText.find("sourceCommitOrdinal") != std::string::npos);
    assert(revisitCsvText.find("Accepted") != std::string::npos);
    assert(revisitCsvText.find("normalCoverage") != std::string::npos);
    assert(revisitCsvText.find("centroidGateRejected") != std::string::npos);
    assert(revisitCsvText.find("centroidPrealigned") != std::string::npos);
    assert(revisitCsvText.find("information55") != std::string::npos);

    std::ostringstream rejectedCsv;
    writeSurfaceRevisitEdgeCsvHeader(rejectedCsv);
    writeSurfaceRevisitEdgeCsvRow(rejectedCsv, missingNormalsReject.fact);
    const std::string rejectedCsvText = rejectedCsv.str();
    assert(rejectedCsvText.find("Rejected") != std::string::npos);
    assert(rejectedCsvText.find("MissingNormals") != std::string::npos);

    std::ostringstream promotedCsv;
    writeSurfaceRevisitEdgesCsv(promotedCsv,
                                recoveryScheduler.surfaceRevisitEdges());
    assert(promotedCsv.str().find("Promoted") != std::string::npos);
}

} // namespace aidite::slam::tracking_v3::tests
