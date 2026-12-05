#include "TrackingV3/Optimization/OptimizationScheduler.h"

#include "Log.h"
#include "TrackingV3/Commit/AcceptedFrameStore.h"
#include "TrackingV3/Optimization/LoopClosureTypes.h"
#include "TrackingV3/Optimization/FrozenPoseGraph.h"

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace aidite::slam::tracking_v3 {
namespace {

class ScopedSchedulerSeconds {
public:
    explicit ScopedSchedulerSeconds(double& elapsed) noexcept : elapsed_(elapsed) {}
    ~ScopedSchedulerSeconds()
    {
        elapsed_ += std::chrono::duration<double>(
            std::chrono::steady_clock::now() - start_).count();
    }

private:
    double& elapsed_;
    std::chrono::steady_clock::time_point start_ = std::chrono::steady_clock::now();
};

constexpr std::size_t kMinRecoveryPromotionObservations = 2U;
constexpr double kShadowSwitchOutPoseMismatchMm = 20.0;
constexpr double kShadowMinimumRobustWeight = 0.75;
constexpr double kPoseChangedTolerance = 1.0e-4;
constexpr double kPoseGraphSequentialWeight = 1.0;
// ponytail: fixed conservative loop-edge scale; tune/configure after multi-dataset validation.
constexpr double kPoseGraphSurfaceRevisitWeightScale = 0.15;

struct PoseGraphConstraint {
    std::size_t fromIndex = 0U;
    std::size_t toIndex = 0U;
    Eigen::Vector3d delta = Eigen::Vector3d::Zero();
    Eigen::Matrix3d relativeRotation = Eigen::Matrix3d::Identity();
    double translationWeight = 0.0;
    double rotationWeight = 0.0;
};

bool sameNode(GraphNodeRef lhs, GraphNodeRef rhs) noexcept
{
    return lhs.commitOrdinal == rhs.commitOrdinal && lhs.frameId == rhs.frameId;
}

bool isGraphUsableForRequest(const OptimizationRequest& request) noexcept
{
    return !request.fullResync && !request.targetEpoch.needsResync;
}

OptimizationGraphAdmissibility preflightGraphAdmissibility(
    const OptimizationRequest& request,
    const std::vector<GraphFrameSnapshot>& snapshots) noexcept
{
    if (!isGraphUsableForRequest(request)) {
        return OptimizationGraphAdmissibility::NeedsResync;
    }
    if (snapshots.empty()) {
        return OptimizationGraphAdmissibility::EmptyGraph;
    }
    return OptimizationGraphAdmissibility::Unknown;
}

OptimizationGraphAdmissibility finalGraphAdmissibility(
    const OptimizedPoseOverlay& overlay,
    const OptimizationResult& result) noexcept
{
    if (overlay.poses.empty()) {
        return OptimizationGraphAdmissibility::EmptyGraph;
    }
    if (overlay.poses.size() > 1U && result.sequentialEdgeCount == 0U) {
        return OptimizationGraphAdmissibility::MissingSequentialEdges;
    }
    if (result.surfaceRevisitEdgeCount == 0U) {
        return OptimizationGraphAdmissibility::NoUsableSurfaceRevisitEdges;
    }
    return OptimizationGraphAdmissibility::Ready;
}

bool isFinitePose(const Eigen::Matrix4f& pose) noexcept
{
    return pose.allFinite();
}

void updatePeriodicNodeAdmission(
    GraphFrameSnapshot& snapshot,
    const std::vector<GraphFrameSnapshot>& snapshots) noexcept
{
    if (snapshot.nodeAdmission != GraphNodeAdmissionReason::None) {
        return;
    }
    const GraphNodeAdmissionPolicy policy;
    if (policy.maxCommitOrdinalGap == 0U) {
        return;
    }
    for (auto previous = snapshots.rbegin(); previous != snapshots.rend();
         ++previous) {
        if (previous->nodeAdmission == GraphNodeAdmissionReason::None) {
            continue;
        }
        if (snapshot.commitOrdinal >=
            previous->commitOrdinal + policy.maxCommitOrdinalGap) {
            snapshot.nodeAdmission = GraphNodeAdmissionReason::PeriodicGap;
        }
        return;
    }
}

double revisitPoseMismatchMm(const SurfaceRevisitEdgeFact& edge,
                             const Eigen::Matrix4f& fromPose,
                             const Eigen::Matrix4f& toPose) noexcept
{
    if (!edge.relativePoseValid || !isFinitePose(fromPose) ||
        !isFinitePose(toPose) || !isFinitePose(edge.relativePose)) {
        return kShadowSwitchOutPoseMismatchMm;
    }
    const Eigen::Matrix4f predictedToPose = fromPose * edge.relativePose;
    return static_cast<double>(
        (predictedToPose.block<3, 1>(0, 3) -
         toPose.block<3, 1>(0, 3))
            .norm());
}

double robustWeightForPoseMismatch(double mismatchMm) noexcept
{
    if (!std::isfinite(mismatchMm) || mismatchMm >= kShadowSwitchOutPoseMismatchMm) {
        return 0.0;
    }
    return std::max(0.0, 1.0 - mismatchMm / kShadowSwitchOutPoseMismatchMm);
}

double poseTranslationDeltaMm(const Eigen::Matrix4f& before,
                              const Eigen::Matrix4f& after) noexcept
{
    return static_cast<double>((before.block<3, 1>(0, 3) -
                                after.block<3, 1>(0, 3))
                                   .norm());
}

Eigen::Vector3d rotationLogVector(const Eigen::Matrix3d& rotation) noexcept
{
    Eigen::Quaterniond quaternion(rotation);
    if (!quaternion.coeffs().allFinite() || quaternion.norm() <= 0.0) {
        return Eigen::Vector3d::Zero();
    }
    quaternion.normalize();
    Eigen::AngleAxisd angleAxis(quaternion);
    if (!std::isfinite(angleAxis.angle()) || !angleAxis.axis().allFinite()) {
        return Eigen::Vector3d::Zero();
    }
    return angleAxis.axis() * angleAxis.angle();
}

Eigen::Matrix3d rotationExpMap(const Eigen::Vector3d& delta) noexcept
{
    if (!delta.allFinite()) {
        return Eigen::Matrix3d::Identity();
    }
    const double angle = delta.norm();
    if (angle <= 1.0e-12) {
        return Eigen::Matrix3d::Identity();
    }
    return Eigen::AngleAxisd(angle, delta / angle).toRotationMatrix();
}

Eigen::Matrix3d boundRotationCorrection(const Eigen::Matrix3d& trackingRotation,
                                        const Eigen::Matrix3d& solvedRotation) noexcept
{
    const Eigen::Vector3d delta =
        rotationLogVector(trackingRotation.transpose() * solvedRotation);
    const double angle = delta.norm();
    if (angle <= kPoseGraphRotationCorrectionMaxRad) {
        return solvedRotation;
    }
    return trackingRotation *
           rotationExpMap(delta * (kPoseGraphRotationCorrectionMaxRad / angle));
}

double poseRotationDeltaRad(const Eigen::Matrix4f& before,
                            const Eigen::Matrix4f& after) noexcept
{
    const Eigen::Matrix3d beforeRotation =
        before.block<3, 3>(0, 0).cast<double>();
    const Eigen::Matrix3d afterRotation =
        after.block<3, 3>(0, 0).cast<double>();
    return rotationLogVector(beforeRotation.transpose() * afterRotation).norm();
}

bool isSe3Pose(const Eigen::Matrix4f& pose) noexcept
{
    if (!pose.allFinite()) {
        return false;
    }
    const Eigen::Matrix3d rotation = pose.block<3, 3>(0, 0).cast<double>();
    const Eigen::Matrix3d orthogonality =
        rotation.transpose() * rotation;
    if (!orthogonality.isApprox(Eigen::Matrix3d::Identity(), 1.0e-3)) {
        return false;
    }
    if (std::abs(rotation.determinant() - 1.0) > 1.0e-3) {
        return false;
    }
    return std::abs(pose(3, 0)) <= 1.0e-4F &&
           std::abs(pose(3, 1)) <= 1.0e-4F &&
           std::abs(pose(3, 2)) <= 1.0e-4F &&
           std::abs(pose(3, 3) - 1.0F) <= 1.0e-4F;
}

bool validateSe3BackendOverlay(const OptimizedPoseOverlay& overlay) noexcept
{
    if (!overlay.ready || overlay.poses.empty()) {
        return false;
    }
    for (const OptimizedPosePatch& patch : overlay.poses) {
        if (!patch.poseValid || !isSe3Pose(patch.globalPose)) {
            return false;
        }
    }
    return true;
}

std::optional<std::size_t> findPatchIndex(const OptimizedPoseOverlay& overlay,
                                          GraphNodeRef node) noexcept
{
    for (std::size_t index = 0U; index < overlay.poses.size(); ++index) {
        if (sameNode(overlay.poses[index].node, node)) {
            return index;
        }
    }
    return std::nullopt;
}

Eigen::Vector3d poseGraphMeasuredDelta(const Eigen::Matrix4f& fromPose,
                                       const Eigen::Matrix4f& relativePose)
{
    return fromPose.block<3, 3>(0, 0).cast<double>() *
           relativePose.block<3, 1>(0, 3).cast<double>();
}

bool addPoseConstraint(
    const OptimizedPoseOverlay& overlay,
    GraphNodeRef from,
    GraphNodeRef to,
    const Eigen::Matrix4f& relativePose,
    double translationWeight,
    double rotationWeight,
    std::vector<PoseGraphConstraint>& constraints)
{
    if ((translationWeight <= 0.0 && rotationWeight <= 0.0) ||
        !isFinitePose(relativePose)) {
        return false;
    }
    const auto fromIndex = findPatchIndex(overlay, from);
    const auto toIndex = findPatchIndex(overlay, to);
    if (!fromIndex.has_value() || !toIndex.has_value() ||
        fromIndex.value() == toIndex.value()) {
        return false;
    }
    const OptimizedPosePatch& fromPatch = overlay.poses[fromIndex.value()];
    const OptimizedPosePatch& toPatch = overlay.poses[toIndex.value()];
    if (!fromPatch.poseValid || !toPatch.poseValid ||
        !isFinitePose(fromPatch.trackingPose) ||
        !isFinitePose(toPatch.trackingPose)) {
        return false;
    }

    PoseGraphConstraint constraint;
    constraint.fromIndex = fromIndex.value();
    constraint.toIndex = toIndex.value();
    constraint.delta =
        poseGraphMeasuredDelta(fromPatch.trackingPose, relativePose);
    constraint.relativeRotation =
        relativePose.block<3, 3>(0, 0).cast<double>();
    constraint.translationWeight = std::max(0.0, translationWeight);
    constraint.rotationWeight = std::max(0.0, rotationWeight);
    constraints.push_back(std::move(constraint));
    return true;
}

bool solvePoseGraphTranslations(
    OptimizedPoseOverlay& overlay,
    const std::vector<PoseGraphConstraint>& constraints)
{
    if (overlay.poses.size() < 2U || constraints.empty()) {
        return false;
    }

    const std::size_t variableCount = overlay.poses.size() - 1U;
    Eigen::MatrixXd normal =
        Eigen::MatrixXd::Zero(static_cast<Eigen::Index>(variableCount),
                              static_cast<Eigen::Index>(variableCount));
    Eigen::MatrixXd rhs =
        Eigen::MatrixXd::Zero(static_cast<Eigen::Index>(variableCount), 3);

    auto addCoefficient = [](std::size_t poseIndex,
                             double coefficient,
                             Eigen::VectorXd& row) {
        if (poseIndex == 0U) {
            return;
        }
        row(static_cast<Eigen::Index>(poseIndex - 1U)) += coefficient;
    };

    const Eigen::Vector3d anchorTranslation =
        overlay.poses.front().trackingPose.block<3, 1>(0, 3).cast<double>();
    for (const PoseGraphConstraint& constraint : constraints) {
        Eigen::VectorXd row =
            Eigen::VectorXd::Zero(static_cast<Eigen::Index>(variableCount));
        addCoefficient(constraint.fromIndex, -1.0, row);
        addCoefficient(constraint.toIndex, 1.0, row);
        if (row.squaredNorm() <= 0.0) {
            continue;
        }

        Eigen::Vector3d anchorContribution = Eigen::Vector3d::Zero();
        if (constraint.fromIndex == 0U) {
            anchorContribution -= anchorTranslation;
        }
        if (constraint.toIndex == 0U) {
            anchorContribution += anchorTranslation;
        }
        const Eigen::Vector3d edgeRhs =
            constraint.delta - anchorContribution;
        normal.noalias() +=
            constraint.translationWeight * (row * row.transpose());
        rhs.noalias() +=
            constraint.translationWeight * (row * edgeRhs.transpose());
    }

    for (std::size_t poseIndex = 1U; poseIndex < overlay.poses.size();
         ++poseIndex) {
        const Eigen::Index variableIndex =
            static_cast<Eigen::Index>(poseIndex - 1U);
        const Eigen::Vector3d trackingTranslation =
            overlay.poses[poseIndex]
                .trackingPose.block<3, 1>(0, 3)
                .cast<double>();
        normal(variableIndex, variableIndex) += kPoseGraphPriorWeight;
        rhs.row(variableIndex) +=
            kPoseGraphPriorWeight * trackingTranslation.transpose();
    }

    Eigen::LDLT<Eigen::MatrixXd> solver(normal);
    if (solver.info() != Eigen::Success) {
        return false;
    }
    const Eigen::MatrixXd solved = solver.solve(rhs);
    if (solver.info() != Eigen::Success || !solved.allFinite()) {
        return false;
    }

    overlay.poses.front().changed = false;
    for (std::size_t poseIndex = 1U; poseIndex < overlay.poses.size();
         ++poseIndex) {
        OptimizedPosePatch& patch = overlay.poses[poseIndex];
        patch.globalPose.block<3, 1>(0, 3) =
            solved.row(static_cast<Eigen::Index>(poseIndex - 1U))
                .transpose()
                .cast<float>();
        patch.changed = !patch.globalPose.isApprox(
            patch.trackingPose, static_cast<float>(kPoseChangedTolerance));
    }
    return true;
}

bool solvePoseGraphRotations(
    OptimizedPoseOverlay& overlay,
    const std::vector<PoseGraphConstraint>& constraints)
{
    if (overlay.poses.size() < 2U || constraints.empty()) {
        return false;
    }

    const std::size_t variableCount = overlay.poses.size() - 1U;
    for (int iteration = 0; iteration < kPoseGraphRotationIterations;
         ++iteration) {
        Eigen::MatrixXd normal =
            Eigen::MatrixXd::Zero(static_cast<Eigen::Index>(variableCount),
                                  static_cast<Eigen::Index>(variableCount));
        Eigen::MatrixXd rhs =
            Eigen::MatrixXd::Zero(static_cast<Eigen::Index>(variableCount), 3);

        auto addCoefficient = [](std::size_t poseIndex,
                                 double coefficient,
                                 Eigen::VectorXd& row) {
            if (poseIndex == 0U) {
                return;
            }
            row(static_cast<Eigen::Index>(poseIndex - 1U)) += coefficient;
        };

        for (const PoseGraphConstraint& constraint : constraints) {
            Eigen::VectorXd row =
                Eigen::VectorXd::Zero(static_cast<Eigen::Index>(variableCount));
            addCoefficient(constraint.fromIndex, -1.0, row);
            addCoefficient(constraint.toIndex, 1.0, row);
            if (row.squaredNorm() <= 0.0 ||
                constraint.rotationWeight <= 0.0) {
                continue;
            }

            const Eigen::Matrix3d fromRotation =
                overlay.poses[constraint.fromIndex]
                    .globalPose.block<3, 3>(0, 0)
                    .cast<double>();
            const Eigen::Matrix3d toRotation =
                overlay.poses[constraint.toIndex]
                    .globalPose.block<3, 3>(0, 0)
                    .cast<double>();
            const Eigen::Vector3d residual = rotationLogVector(
                constraint.relativeRotation.transpose() *
                fromRotation.transpose() * toRotation);
            normal.noalias() +=
                constraint.rotationWeight * (row * row.transpose());
            rhs.noalias() -=
                constraint.rotationWeight * (row * residual.transpose());
        }

        for (std::size_t poseIndex = 1U; poseIndex < overlay.poses.size();
             ++poseIndex) {
            const Eigen::Index variableIndex =
                static_cast<Eigen::Index>(poseIndex - 1U);
            const Eigen::Matrix3d trackingRotation =
                overlay.poses[poseIndex]
                    .trackingPose.block<3, 3>(0, 0)
                    .cast<double>();
            const Eigen::Matrix3d globalRotation =
                overlay.poses[poseIndex]
                    .globalPose.block<3, 3>(0, 0)
                    .cast<double>();
            const Eigen::Vector3d priorResidual = rotationLogVector(
                trackingRotation.transpose() * globalRotation);
            normal(variableIndex, variableIndex) += kPoseGraphPriorWeight;
            rhs.row(variableIndex) -=
                kPoseGraphPriorWeight * priorResidual.transpose();
        }

        Eigen::LDLT<Eigen::MatrixXd> solver(normal);
        if (solver.info() != Eigen::Success) {
            return false;
        }
        const Eigen::MatrixXd solved = solver.solve(rhs);
        if (solver.info() != Eigen::Success || !solved.allFinite()) {
            return false;
        }

        double maxUpdateRad = 0.0;
        for (std::size_t poseIndex = 1U; poseIndex < overlay.poses.size();
             ++poseIndex) {
            const Eigen::Vector3d delta =
                solved.row(static_cast<Eigen::Index>(poseIndex - 1U))
                    .transpose();
            maxUpdateRad = std::max(maxUpdateRad, delta.norm());
            OptimizedPosePatch& patch = overlay.poses[poseIndex];
            const Eigen::Matrix3d trackingRotation =
                patch.trackingPose.block<3, 3>(0, 0).cast<double>();
            const Eigen::Matrix3d rotation =
                patch.globalPose.block<3, 3>(0, 0).cast<double>() *
                rotationExpMap(delta);
            patch.globalPose.block<3, 3>(0, 0) =
                boundRotationCorrection(trackingRotation, rotation).cast<float>();
        }
        if (maxUpdateRad <= 1.0e-7) {
            break;
        }
    }

    overlay.poses.front().changed = false;
    for (std::size_t poseIndex = 1U; poseIndex < overlay.poses.size();
         ++poseIndex) {
        OptimizedPosePatch& patch = overlay.poses[poseIndex];
        patch.changed = !patch.globalPose.isApprox(
            patch.trackingPose, static_cast<float>(kPoseChangedTolerance));
    }
    return true;
}

void updateOptimizationQuality(const OptimizedPoseOverlay& overlay,
                               OptimizationResult& result) noexcept
{
    double deltaSumMm = 0.0;
    double deltaMaxMm = 0.0;
    double rotationDeltaSumRad = 0.0;
    double rotationDeltaMaxRad = 0.0;
    std::size_t changedCount = 0U;
    for (const OptimizedPosePatch& patch : overlay.poses) {
        if (!patch.changed) {
            continue;
        }
        const double deltaMm =
            poseTranslationDeltaMm(patch.trackingPose, patch.globalPose);
        deltaSumMm += deltaMm;
        deltaMaxMm = std::max(deltaMaxMm, deltaMm);
        const double rotationDeltaRad =
            poseRotationDeltaRad(patch.trackingPose, patch.globalPose);
        rotationDeltaSumRad += rotationDeltaRad;
        rotationDeltaMaxRad = std::max(rotationDeltaMaxRad, rotationDeltaRad);
        ++changedCount;
    }

    result.poseDeltaAverageMm =
        changedCount == 0U ? 0.0 : deltaSumMm / static_cast<double>(changedCount);
    result.poseDeltaMaxMm = deltaMaxMm;
    result.poseRotationDeltaAverageRad =
        changedCount == 0U ? 0.0
                           : rotationDeltaSumRad /
                                 static_cast<double>(changedCount);
    result.poseRotationDeltaMaxRad = rotationDeltaMaxRad;
    result.refusionReady = false;
    result.refusionGate = OptimizationRefusionGate::NotReady;
    result.se3BackendValidationPassed = false;

    if (result.graphAdmissibility ==
        OptimizationGraphAdmissibility::NoUsableSurfaceRevisitEdges) {
        result.refusionGate =
            OptimizationRefusionGate::NoUsableSurfaceRevisitEdges;
        return;
    }
    if (result.backend != OptimizationBackendKind::InternalPoseGraph) {
        return;
    }
    if (result.poseDeltaMaxMm > kPoseGraphRefusionMaxDeltaMm ||
        result.poseRotationDeltaMaxRad > kPoseGraphRefusionMaxRotationDeltaRad) {
        result.refusionGate = OptimizationRefusionGate::ExcessivePoseDelta;
        return;
    }
    result.se3BackendValidationPassed = validateSe3BackendOverlay(overlay);
    if (!result.se3BackendValidationPassed) {
        result.refusionGate = OptimizationRefusionGate::Se3BackendNotValidated;
        return;
    }
    result.refusionGate = OptimizationRefusionGate::Ready;
    result.refusionReady = true;
}

void solveShadowGraph(OptimizedPoseOverlay& overlay,
                      OptimizationResult& result,
                      const std::vector<PoseGraphConstraint>& constraints)
{
    result.backend = OptimizationBackendKind::ShadowLocal;
    result.fallbackUsed = true;
    result.fallbackReason = OptimizationFallbackReason::ExternalBackendUnavailable;
    result.nodeCount = overlay.poses.size();
    result.graphAdmissibility = finalGraphAdmissibility(overlay, result);
    result.externalSolverInputReady =
        result.graphAdmissibility == OptimizationGraphAdmissibility::Ready;
    OptimizedPoseOverlay solvedOverlay = overlay;
    if (result.externalSolverInputReady &&
        solvePoseGraphTranslations(solvedOverlay, constraints) &&
        solvePoseGraphRotations(solvedOverlay, constraints)) {
        overlay = std::move(solvedOverlay);
        result.backend = OptimizationBackendKind::InternalPoseGraph;
        result.fallbackUsed = false;
        result.fallbackReason = OptimizationFallbackReason::None;
    }
    result.changedPoseCount = 0U;
    for (const OptimizedPosePatch& patch : overlay.poses) {
        if (patch.changed) {
            ++result.changedPoseCount;
        }
    }
    updateOptimizationQuality(overlay, result);
}

void countRevisit(const PoseGraphEdgeDiagnostic& diagnostic,
                  OptimizationResult& result) noexcept
{
    if (diagnostic.usedInGraph) {
        ++result.surfaceRevisitEdgeCount;
    } else if (diagnostic.switchedOut) {
        ++result.switchedSurfaceRevisitEdgeCount;
    } else if (diagnostic.revisitStatus == SurfaceRevisitEdgeStatus::Rejected) {
        ++result.rejectedSurfaceRevisitEdgeCount;
    }
}

void capturePoseGraphEdge(FrozenPoseGraph* frozen,
                          const PoseGraphEdgeDiagnostic& diagnostic,
                          const Eigen::Matrix4f& relativePose,
                          bool relativePoseValid,
                          const SurfaceRevisitEdgeFact* revisit,
                          const PoseGraphConstraint* constraint,
                          const char* reason,
                          uint64_t eventOrdinal,
                          bool reviewedOnly = false)
{
    if (!frozen) {
        return;
    }
    if (diagnostic.usedInGraph != (constraint != nullptr)) {
        throw std::runtime_error("Frozen graph diagnostic differs from actual admitted factor");
    }
    FrozenPoseGraphEdge edge;
    edge.diagnostic = diagnostic;
    if (relativePoseValid) {
        edge.measurement = relativePose;
    }
    if (revisit) {
        edge.revisit = *revisit;
    }
    edge.usedAutomatically = !reviewedOnly && constraint != nullptr;
    edge.reviewedOnly = reviewedOnly;
    if (constraint) {
        edge.translationWeight = constraint->translationWeight;
        edge.rotationWeight = constraint->rotationWeight;
    }
    edge.admissionReason = reason;
    edge.firstAvailableEventOrdinal = eventOrdinal;
    frozen->edges.push_back(std::move(edge));
}

struct RevisitAdmission {
    const char* reason;
    bool endpointsAvailable = true;
};

RevisitAdmission admitSurfaceRevisit(const OptimizedPoseOverlay& overlay,
                                     const SurfaceRevisitEdgeFact& edge,
                                     PoseGraphEdgeDiagnostic& diagnostic,
                                     std::vector<PoseGraphConstraint>& constraints)
{
    diagnostic.kind = PoseGraphEdgeKind::SurfaceRevisit;
    diagnostic.from = edge.from;
    diagnostic.to = edge.to;
    diagnostic.recoveryContext = edge.recoveryContext;
    diagnostic.revisitStatus = edge.status;
    diagnostic.residual = edge.residual;
    diagnostic.overlap = edge.overlap;
    diagnostic.correspondenceCount = edge.correspondenceCount;
    const auto fromIndex = findPatchIndex(overlay, edge.from);
    const auto toIndex = findPatchIndex(overlay, edge.to);
    if (!fromIndex || !toIndex) {
        return {"EndpointsOutsideSnapshot", false};
    }
    if (edge.status != SurfaceRevisitEdgeStatus::Accepted &&
        edge.status != SurfaceRevisitEdgeStatus::Promoted) {
        return {edge.status == SurfaceRevisitEdgeStatus::Provisional
            ? "VerifierProvisional" : "VerifierRejected"};
    }
    if (!overlay.poses[*fromIndex].poseValid || !overlay.poses[*toIndex].poseValid ||
        !edge.relativePoseValid) {
        diagnostic.switchedOut = true;
        return {"InvalidPoseOrMeasurement"};
    }
    diagnostic.poseMismatchMm = revisitPoseMismatchMm(
        edge, overlay.poses[*fromIndex].globalPose, overlay.poses[*toIndex].globalPose);
    diagnostic.robustWeight = robustWeightForPoseMismatch(diagnostic.poseMismatchMm);
    diagnostic.switchedOut = diagnostic.robustWeight < kShadowMinimumRobustWeight;
    diagnostic.usedInGraph = !diagnostic.switchedOut;
    if (!diagnostic.usedInGraph) {
        return {"RobustWeightBelowThreshold"};
    }
    const double weight = diagnostic.robustWeight * kPoseGraphSurfaceRevisitWeightScale;
    (void)addPoseConstraint(overlay, edge.from, edge.to, edge.relativePose,
                            weight, weight, constraints);
    return {"Admitted"};
}

bool chooseExistingReviewedEdge(FrozenPoseGraph& graph, int earlierFrameId, int laterFrameId)
{
    graph.reviewedEdgeIndex.reset();
    // Match the existing v3-go-pair strategy: use the first accepted verifier
    // fact directed from the later frame to the earlier anchor. Apply the
    // same weight and switch as for the automatic solve.
    for (std::size_t i = 0; i < graph.edges.size(); ++i) {
        const auto& edge = graph.edges[i];
        if (edge.revisit && edge.measurement && !edge.revisit->recoveryContext &&
            edge.revisit->status == SurfaceRevisitEdgeStatus::Accepted &&
            edge.diagnostic.from.frameId == laterFrameId &&
            edge.diagnostic.to.frameId == earlierFrameId) {
            graph.reviewedEdgeIndex = i;
            return true;
        }
    }
    return false;
}

} // namespace

void selectFrozenReviewedEdge(FrozenPoseGraph& graph, int earlierFrameId, int laterFrameId)
{
    if (!chooseExistingReviewedEdge(graph, earlierFrameId, laterFrameId)) {
        throw std::runtime_error("Reviewed verifier edge (later to earlier) is absent");
    }
}

void selectFrozenReviewedEdge(FrozenPoseGraph& graph, int earlierFrameId, int laterFrameId,
                              const OptimizationScheduler& scheduler)
{
    if (chooseExistingReviewedEdge(graph, earlierFrameId, laterFrameId)) {
        return;
    }
    const auto& snapshots = scheduler.snapshots();
    auto matchingSnapshot = [&](int frameId) {
        const auto node = std::find_if(graph.nodes.begin(), graph.nodes.end(),
            [&](const auto& n) { return n.pose.node.frameId == frameId; });
        return std::find_if(snapshots.begin(), snapshots.end(), [&](const auto& snapshot) {
            return node != graph.nodes.end() &&
                   snapshot.epoch.sessionEpoch == graph.epoch.sessionEpoch &&
                   snapshot.epoch.generation <= graph.epoch.generation &&
                   sameNode(graphNodeRef(snapshot), node->pose.node) &&
                   (snapshot.trackingPose.array() == node->pose.trackingPose.array()).all();
        });
    };
    const auto earlier = matchingSnapshot(earlierFrameId);
    const auto later = matchingSnapshot(laterFrameId);
    if (earlier == snapshots.end() || later == snapshots.end() || earlier >= later) {
        throw std::runtime_error("Reviewed pair is absent from frozen scheduler snapshots");
    }

    LoopCueCandidate candidate;
    candidate.current = graphNodeRef(*later);
    candidate.anchor = graphNodeRef(*earlier);
    candidate.anchorSnapshotIndex = static_cast<std::size_t>(earlier - snapshots.begin());
    candidate.commitOrdinalGap = commitOrdinalGap(later->commitOrdinal, earlier->commitOrdinal);
    const auto verification = SurfaceRevisitVerifier{}.verify(*later, *earlier, candidate);
    if (!verification.accepted || !verification.fact.relativePoseValid) {
        throw std::runtime_error(std::string("Reviewed-only verifier rejected pair: ") +
                                 toString(verification.fact.rejectReason));
    }
    OptimizedPoseOverlay overlay;
    for (const auto& node : graph.nodes) {
        overlay.poses.push_back(node.pose);
    }
    PoseGraphEdgeDiagnostic diagnostic;
    std::vector<PoseGraphConstraint> constraints;
    const auto& fact = verification.fact;
    const auto admission = admitSurfaceRevisit(overlay, fact, diagnostic, constraints);
    capturePoseGraphEdge(&graph, diagnostic, fact.relativePose, fact.relativePoseValid,
                         &fact, constraints.empty() ? nullptr : &constraints.back(),
                         admission.reason, graph.batchEndEventOrdinal, true);
    graph.reviewedEdgeIndex = graph.edges.size() - 1U;
}

FrozenPoseGraphSolution solveFrozenPoseGraph(const FrozenPoseGraph& graph, bool reviewed)
{
    if (graph.nodes.empty() || (reviewed &&
        (!graph.reviewedEdgeIndex || *graph.reviewedEdgeIndex >= graph.edges.size()))) {
        throw std::runtime_error("Frozen pose graph has no nodes or reviewed edge");
    }
    FrozenPoseGraphSolution solution;
    auto& overlay = solution.overlay;
    auto& result = solution.result;
    overlay.baseEpoch = graph.epoch;
    overlay.globalVersion = graph.globalVersion;
    overlay.ready = true;
    result.baseEpoch = graph.epoch;
    result.globalVersion = graph.globalVersion;
    for (const auto& node : graph.nodes) {
        overlay.poses.push_back(node.pose);
        auto& pose = overlay.poses.back();
        pose.globalPose = pose.trackingPose;
        pose.changed = false;
    }
    std::vector<PoseGraphConstraint> constraints;
    for (std::size_t i = 0; i < graph.edges.size(); ++i) {
        const auto& edge = graph.edges[i];
        const auto& diagnostic = edge.diagnostic;
        const bool sequential = diagnostic.kind == PoseGraphEdgeKind::Sequential;
        if ((!reviewed && edge.reviewedOnly) ||
            (reviewed && !sequential && i != *graph.reviewedEdgeIndex) ||
            edge.admissionReason == "EndpointsOutsideSnapshot" ||
            (sequential && !edge.usedAutomatically)) {
            continue;
        }
        if (diagnostic.usedInGraph &&
            (!edge.measurement ||
             !addPoseConstraint(overlay, diagnostic.from, diagnostic.to,
                                *edge.measurement, edge.translationWeight,
                                edge.rotationWeight, constraints))) {
            throw std::runtime_error("Cannot reconstruct an admitted frozen factor");
        }
        overlay.edgeDiagnostics.push_back(diagnostic);
        if (sequential) {
            ++result.sequentialEdgeCount;
        } else {
            countRevisit(diagnostic, result);
        }
    }
    solveShadowGraph(overlay, result, constraints);
    result.status = TrackingStatusCode::Ok;
    return solution;
}

OptimizationScheduler::OptimizationScheduler(std::size_t maxQueuedSnapshots,
                                             std::size_t maxQueuedRequests)
    : maxQueuedSnapshots_(maxQueuedSnapshots)
    , maxQueuedRequests_(maxQueuedRequests)
{
}

OptimizationMode OptimizationScheduler::mode() const noexcept
{
    return mode_;
}

TrackingStatusCode OptimizationScheduler::setOptimizationMode(OptimizationMode mode) noexcept
{
    mode_ = mode;
    return TrackingStatusCode::Ok;
}

void OptimizationScheduler::setDeferRoutineRevisits(bool defer) noexcept
{
    deferRoutineRevisits_ = defer;
}

void OptimizationScheduler::setOnlineLoopOwnsContinuous(bool enabled) noexcept
{
    onlineLoopOwnsContinuous_ = enabled;
}

std::size_t OptimizationScheduler::pendingRoutineRevisits() const noexcept
{
    return deferredRoutineRevisits_.size();
}

const OptimizationSchedulerTiming& OptimizationScheduler::timing() const noexcept
{
    return timing_;
}

void LogOptimizationSchedulerTiming(const OptimizationScheduler& scheduler)
{
    const auto& timing = scheduler.timing();
    LogInfo("TRACKING_V3_SCHEDULER_TIMING pendingRoutine={} liveCandidates={} deferredCandidates={} snapshotSec={:.6f} graphFactsSec={:.6f} liveDetectSec={:.6f} liveVerifySec={:.6f} deferredSec={:.6f} requestSec={:.6f}",
            scheduler.pendingRoutineRevisits(), timing.liveCandidates,
            timing.deferredCandidates, timing.snapshotSeconds,
            timing.graphFactsSeconds, timing.liveDetectSeconds,
            timing.liveVerifySeconds, timing.deferredSeconds, timing.requestSeconds);
}

TrackingStatusCode OptimizationScheduler::notifyFrameAccepted(const TrackingFrameRecord& frame,
                                                              const TrackingDecision&,
                                                              const TrackingMetrics&)
{
    recordEvent(OptimizationEventType::FrameAccepted, frame.frameId, TrackingRiskReason::None);
    if (isContinuousOptimizationEnabled(mode_) && !onlineLoopOwnsContinuous_) {
        return requestOptimization(OptimizationRequestKind::Continuous,
                                   currentEpoch_.generation,
                                   false);
    }
    return TrackingStatusCode::Ok;
}

TrackingStatusCode OptimizationScheduler::notifyFrameAccepted(
    const AcceptedFrameRecord& record,
    const TrackingDecision& decision,
    const TrackingMetrics& metrics)
{
    const GraphFrameSnapshot* predecessor =
        snapshots_.empty() ? nullptr : &snapshots_.back();
    auto snapshot = [&] {
        ScopedSchedulerSeconds timer(timing_.snapshotSeconds);
        return makeGraphFrameSnapshot(record, predecessor);
    }();
    const auto status = publishSnapshot(std::move(snapshot));
    if (isFailure(status)) {
        return status;
    }
    return notifyFrameAccepted(
        TrackingFrameRecord{record.frameId, record.pose, record.decision.poseValid},
        decision,
        metrics);
}

TrackingStatusCode OptimizationScheduler::notifyTrackingRisk(const TrackingRiskEvent& event)
{
    recordEvent(OptimizationEventType::TrackingRisk, event.frameId, event.reason);
    return TrackingStatusCode::Ok;
}

TrackingStatusCode OptimizationScheduler::notifyFinishRequested()
{
    recordEvent(OptimizationEventType::FinishRequested, -1, TrackingRiskReason::None);
    if (isBatchEndOptimizationEnabled(mode_)) {
        return requestOptimization(OptimizationRequestKind::BatchEnd,
                                   currentEpoch_.generation,
                                   false);
    }
    return TrackingStatusCode::Ok;
}

TrackingStatusCode OptimizationScheduler::notifyStopRequested()
{
    recordEvent(OptimizationEventType::StopRequested, -1, TrackingRiskReason::None);
    if (!requests_.empty()) {
        requests_.clear();
        lastRequestState_ = OptimizationRequestState::Cancelled;
    }
    return TrackingStatusCode::Ok;
}

TrackingStatusCode OptimizationScheduler::publishSnapshot(
    GraphFrameSnapshot snapshot)
{
    snapshot.epoch.sessionEpoch = currentEpoch_.sessionEpoch;
    snapshot.epoch.generation = currentEpoch_.generation + 1U;
    snapshot.epoch.needsResync = currentEpoch_.needsResync;
    updatePeriodicNodeAdmission(snapshot, snapshots_);

    if (snapshots_.size() >= maxQueuedSnapshots_) {
        currentEpoch_.generation = snapshot.epoch.generation;
        currentEpoch_.needsResync = true;
        ++backlogOverflowCount_;
        return TrackingStatusCode::Ok;
    }

    if (!snapshots_.empty()) {
        const auto recoveryObservation = recordGraphFacts(snapshot);
        if (onlineLoopOwnsContinuous_) {
            // The submap worker verifies its own independent holdouts off-thread.
        } else if (deferRoutineRevisits_ && !isContinuousOptimizationEnabled(mode_) &&
            !LoopCueDetector::isRecoveryRevisit(snapshot)) {
            deferredRoutineRevisits_.push_back(
                {snapshots_.size(), surfaceRevisitEdges_.size()});
        } else {
            verifyLiveRevisits(snapshot, recoveryObservation);
        }
    }

    currentEpoch_.generation = snapshot.epoch.generation;
    snapshot.epoch = currentEpoch_;
    snapshots_.push_back(std::move(snapshot));
    return TrackingStatusCode::Ok;
}

std::optional<RecoveryObservation> OptimizationScheduler::recordGraphFacts(
    const GraphFrameSnapshot& snapshot)
{
    ScopedSchedulerSeconds timer(timing_.graphFactsSeconds);
    auto recoveryObservation = makeRecoveryObservation(snapshot, &snapshots_.back());
    if (recoveryObservation.has_value()) {
        for (auto previous = recoveryObservations_.rbegin();
             previous != recoveryObservations_.rend();
             ++previous) {
            if (previous->recoveryEpisodeId ==
                recoveryObservation->recoveryEpisodeId) {
                recoveryObservation->lastAcceptedBeforeRecovery =
                    previous->lastAcceptedBeforeRecovery;
                recoveryObservation->lostStartCommitOrdinal =
                    previous->lostStartCommitOrdinal;
                break;
            }
        }
    }
    if (recoveryObservation.has_value()) {
        recoveryObservations_.push_back(*recoveryObservation);
        recoveryEdges_.push_back(
            makePendingRecoveryEdgeFact(*recoveryObservation));

        RecoveryPromotionDecision pending;
        pending.state = RecoveryPromotionState::PendingAttribution;
        pending.recoveryEpisodeId =
            recoveryObservation->recoveryEpisodeId;
        pending.recovery = recoveryObservation->recovery;
        recoveryPromotionDecisions_.push_back(pending);
    }

    auto sequential = makeSequentialEdgeFact(snapshots_.back(), snapshot);
    if (sequential.has_value()) {
        sequentialEdges_.push_back(*sequential);
    }
    return recoveryObservation;
}

void OptimizationScheduler::verifyLiveRevisits(
    const GraphFrameSnapshot& snapshot,
    const std::optional<RecoveryObservation>& recoveryObservation)
{
    const LoopCueDetector detector;
    const SurfaceRevisitVerifier verifier;
    const auto candidates = [&] {
        ScopedSchedulerSeconds timer(timing_.liveDetectSeconds);
        return detector.detect(snapshots_, snapshot);
    }();
    timing_.liveCandidates += candidates.size();
    for (const LoopCueCandidate& candidate : candidates) {
        const auto verification = [&] {
            ScopedSchedulerSeconds timer(timing_.liveVerifySeconds);
            return verifier.verify(snapshot,
                                   snapshots_[candidate.anchorSnapshotIndex],
                                   candidate);
        }();
        if (!verification.fact.recoveryContext) {
            surfaceRevisitEdges_.push_back(verification.fact);
            continue;
        }

        RecoveryPromotionDecision decision;
        decision.recoveryEpisodeId = snapshot.recoveryEpisodeId;
        decision.recovery = candidate.current;
        decision.anchor = candidate.anchor;
        decision.surfaceAnchorId = verification.fact.surfaceAnchorId;
        decision.verifierRejectReason = verification.fact.rejectReason;

        if (!recoveryObservation.has_value()) {
            decision.state = RecoveryPromotionState::Rejected;
            decision.rejectReason =
                RecoveryPromotionRejectReason::MissingObservation;
            recoveryPromotionDecisions_.push_back(decision);
            continue;
        }

        if (!verification.accepted) {
            decision.state = RecoveryPromotionState::Rejected;
            decision.rejectReason =
                RecoveryPromotionRejectReason::VerifierRejected;
            recoveryPromotionDecisions_.push_back(decision);
            continue;
        }

        const RecoveryEdgeFact recoveryEdge =
            makeAttributedRecoveryEdgeFact(*recoveryObservation,
                                           candidate.anchor,
                                           verification.fact.relativePose,
                                           verification.fact.relativePoseValid);
        recoveryEdges_.push_back(recoveryEdge);

        AttributedRecoveryEdge attributed;
        attributed.observation = *recoveryObservation;
        attributed.edge = recoveryEdge;
        attributed.verification = verification.fact;
        attributedRecoveryEdges_.push_back(attributed);

        std::size_t consistentCount = 0U;
        for (const AttributedRecoveryEdge& previous :
             attributedRecoveryEdges_) {
            if (previous.edge.recoveryEpisodeId ==
                    recoveryEdge.recoveryEpisodeId &&
                previous.edge.to.commitOrdinal ==
                    recoveryEdge.to.commitOrdinal) {
                ++consistentCount;
            }
        }

        decision.consistentObservationCount = consistentCount;
        if (consistentCount < kMinRecoveryPromotionObservations) {
            decision.state = RecoveryPromotionState::Attributed;
            decision.rejectReason =
                RecoveryPromotionRejectReason::
                    InsufficientConsistentObservations;
            recoveryPromotionDecisions_.push_back(decision);
            continue;
        }

        decision.state = RecoveryPromotionState::PromotedSurfaceRevisit;
        decision.rejectReason = RecoveryPromotionRejectReason::None;
        decision.promotedFact = verification.fact;
        decision.promotedFact.status = SurfaceRevisitEdgeStatus::Promoted;
        surfaceRevisitEdges_.push_back(decision.promotedFact);
        recoveryPromotionDecisions_.push_back(decision);
    }
}

void OptimizationScheduler::materializeDeferredRoutineRevisits()
{
    if (deferredRoutineRevisits_.empty()) {
        return;
    }

    ScopedSchedulerSeconds timer(timing_.deferredSeconds);
    const LoopCueDetector detector;
    const SurfaceRevisitVerifier verifier;
    std::vector<SurfaceRevisitEdgeFact> facts;
    facts.reserve(surfaceRevisitEdges_.size() + deferredRoutineRevisits_.size());
    std::size_t offset = 0U;
    for (const auto& deferred : deferredRoutineRevisits_) {
        // Preserve the original insertion order with synchronous recovery or injected facts.
        while (offset < deferred.factOffset) {
            facts.push_back(surfaceRevisitEdges_[offset++]);
        }
        const auto& snapshot = snapshots_[deferred.snapshotIndex];
        const auto candidates = detector.detect(snapshots_, snapshot, deferred.snapshotIndex);
        timing_.deferredCandidates += candidates.size();
        for (const auto& candidate : candidates) {
            facts.push_back(verifier.verify(
                snapshot, snapshots_[candidate.anchorSnapshotIndex], candidate).fact);
        }
    }
    while (offset < surfaceRevisitEdges_.size()) {
        facts.push_back(surfaceRevisitEdges_[offset++]);
    }
    surfaceRevisitEdges_ = std::move(facts);
    deferredRoutineRevisits_.clear();
}

TrackingStatusCode OptimizationScheduler::publishSurfaceRevisitEdgeFact(
    SurfaceRevisitEdgeFact fact)
{
    surfaceRevisitEdges_.push_back(std::move(fact));
    return TrackingStatusCode::Ok;
}

TrackingStatusCode OptimizationScheduler::requestOptimization(
    OptimizationRequestKind kind,
    uint64_t targetGeneration,
    bool fullResync)
{
    ScopedSchedulerSeconds timer(timing_.requestSeconds);
    if (kind == OptimizationRequestKind::None) {
        lastRequestState_ = OptimizationRequestState::Rejected;
        return TrackingStatusCode::InvalidInput;
    }
    if (targetGeneration > currentEpoch_.generation) {
        lastRequestState_ = OptimizationRequestState::Stale;
        return TrackingStatusCode::InvalidInput;
    }

    OptimizationRequest request;
    request.requestId = nextRequestId_++;
    request.kind = kind;
    request.mode = mode_;
    request.frameId = snapshots_.empty() ? -1 : snapshots_.back().frameId;
    request.targetEpoch = currentEpoch_;
    if (targetGeneration != 0U) {
        request.targetEpoch.generation = targetGeneration;
    }
    request.fullResync = fullResync || currentEpoch_.needsResync;
    request.state = OptimizationRequestState::Queued;
    return enqueueRequest(std::move(request));
}

TrackingResult<OptionalOptimizationRequest> OptimizationScheduler::pollRequest()
{
    if (requests_.empty()) {
        return TrackingResult<OptionalOptimizationRequest>::success(std::nullopt);
    }
    OptimizationRequest request = std::move(requests_.front());
    requests_.pop_front();
    lastRequestState_ = request.state;
    return TrackingResult<OptionalOptimizationRequest>::success(std::move(request));
}

TrackingResult<OptionalOptimizationResult> OptimizationScheduler::runNextOptimizationCycle()
{
    return runNextOptimizationCycle(nullptr);
}

TrackingResult<OptionalOptimizationResult> OptimizationScheduler::runNextOptimizationCycle(
    FrozenPoseGraph* frozen)
{
    if (frozen) {
        *frozen = {};
    }
    auto requestResult = pollRequest();
    if (!requestResult) {
        return TrackingResult<OptionalOptimizationResult>::failure(
            requestResult.code,
            "OptimizationScheduler",
            requestResult.error.reason);
    }
    if (!requestResult.value.has_value()) {
        return TrackingResult<OptionalOptimizationResult>::success(std::nullopt);
    }

    const OptimizationRequest request = *requestResult.value;
    (void)markOptimizationStarted(request);

    OptimizationResult result;
    result.requestId = request.requestId;
    result.kind = request.kind;
    result.mode = request.mode;
    result.frameId = request.frameId;
    result.baseEpoch = request.targetEpoch;

    OptimizedPoseOverlay overlay;
    result.status = buildShadowOverlay(request, overlay, result, frozen);
    if (isOk(result.status)) {
        result.globalVersion = overlay.globalVersion;
        lastOptimizedPoseOverlay_ = std::move(overlay);
    } else {
        lastOptimizedPoseOverlay_.reset();
    }

    (void)markOptimizationFinished(result);
    lastOptimizationResult_ = result;
    return TrackingResult<OptionalOptimizationResult>::success(result);
}

TrackingStatusCode OptimizationScheduler::markOptimizationStarted(const OptimizationRequest& request)
{
    recordEvent(OptimizationEventType::OptimizationStarted, request.frameId, TrackingRiskReason::None);
    lastRequestState_ = OptimizationRequestState::Running;
    return TrackingStatusCode::Ok;
}

TrackingStatusCode OptimizationScheduler::markOptimizationFinished(const OptimizationResult& result)
{
    recordEvent(OptimizationEventType::OptimizationFinished, result.frameId, TrackingRiskReason::None);
    lastRequestState_ = isOk(result.status) ? OptimizationRequestState::Ready
                                            : OptimizationRequestState::Rejected;
    return TrackingStatusCode::Ok;
}

const std::vector<OptimizationEvent>& OptimizationScheduler::events() const noexcept
{
    return events_;
}

const std::vector<GraphFrameSnapshot>& OptimizationScheduler::snapshots() const noexcept
{
    return snapshots_;
}

const std::vector<SequentialEdgeFact>& OptimizationScheduler::sequentialEdges() const noexcept
{
    return sequentialEdges_;
}

const std::vector<RecoveryObservation>&
OptimizationScheduler::recoveryObservations() const noexcept
{
    return recoveryObservations_;
}

const std::vector<RecoveryEdgeFact>&
OptimizationScheduler::recoveryEdges() const noexcept
{
    return recoveryEdges_;
}

const std::vector<AttributedRecoveryEdge>&
OptimizationScheduler::attributedRecoveryEdges() const noexcept
{
    return attributedRecoveryEdges_;
}

const std::vector<RecoveryPromotionDecision>&
OptimizationScheduler::recoveryPromotionDecisions() const noexcept
{
    return recoveryPromotionDecisions_;
}

const std::vector<SurfaceRevisitEdgeFact>&
OptimizationScheduler::surfaceRevisitEdges() const noexcept
{
    return surfaceRevisitEdges_;
}

const std::optional<OptimizedPoseOverlay>&
OptimizationScheduler::lastOptimizedPoseOverlay() const noexcept
{
    return lastOptimizedPoseOverlay_;
}

const std::optional<OptimizationResult>&
OptimizationScheduler::lastOptimizationResult() const noexcept
{
    return lastOptimizationResult_;
}

const GraphEpoch& OptimizationScheduler::currentEpoch() const noexcept
{
    return currentEpoch_;
}

OptimizationRequestState OptimizationScheduler::lastRequestState() const noexcept
{
    return lastRequestState_;
}

std::size_t OptimizationScheduler::eventCount() const noexcept
{
    return events_.size();
}

std::size_t OptimizationScheduler::requestQueueSize() const noexcept
{
    return requests_.size();
}

std::size_t OptimizationScheduler::backlogOverflowCount() const noexcept
{
    return backlogOverflowCount_;
}

void OptimizationScheduler::recordEvent(OptimizationEventType type,
                                        int frameId,
                                        TrackingRiskReason riskReason)
{
    OptimizationEvent event;
    event.type = type;
    event.mode = mode_;
    event.frameId = frameId;
    event.riskReason = riskReason;
    events_.push_back(event);
}

TrackingStatusCode OptimizationScheduler::enqueueRequest(OptimizationRequest request)
{
    for (const OptimizationRequest& queued : requests_) {
        if (queued.kind == request.kind &&
            queued.targetEpoch.sessionEpoch == request.targetEpoch.sessionEpoch &&
            queued.targetEpoch.generation == request.targetEpoch.generation &&
            queued.fullResync == request.fullResync) {
            lastRequestState_ = OptimizationRequestState::Queued;
            return TrackingStatusCode::Ok;
        }
    }
    if (requests_.size() >= maxQueuedRequests_) {
        lastRequestState_ = OptimizationRequestState::Rejected;
        return TrackingStatusCode::ComputeFailed;
    }
    lastRequestState_ = request.state;
    requests_.push_back(std::move(request));
    return TrackingStatusCode::Ok;
}

TrackingStatusCode OptimizationScheduler::buildShadowOverlay(
    const OptimizationRequest& request,
    OptimizedPoseOverlay& overlay,
    OptimizationResult& result,
    FrozenPoseGraph* frozen)
{
    result.backend = OptimizationBackendKind::ShadowLocal;
    result.fallbackUsed = true;
    result.fallbackReason =
        OptimizationFallbackReason::ExternalBackendUnavailable;
    result.graphAdmissibility =
        preflightGraphAdmissibility(request, snapshots_);
    if (result.graphAdmissibility !=
        OptimizationGraphAdmissibility::Unknown) {
        return TrackingStatusCode::InvalidInput;
    }
    materializeDeferredRoutineRevisits();

    overlay.baseEpoch = request.targetEpoch;
    overlay.globalVersion = nextGlobalVersion_++;
    overlay.ready = true;
    if (frozen) {
        frozen->epoch = request.targetEpoch;
        frozen->globalVersion = overlay.globalVersion;
    }

    auto nodeAvailable = [&](GraphNodeRef node) noexcept {
        for (const GraphFrameSnapshot& snapshot : snapshots_) {
            if (snapshot.epoch.sessionEpoch ==
                    request.targetEpoch.sessionEpoch &&
                snapshot.epoch.generation <= request.targetEpoch.generation &&
                sameNode(GraphNodeRef{snapshot.commitOrdinal, snapshot.frameId},
                         node)) {
                return true;
            }
        }
        return false;
    };

    for (const GraphFrameSnapshot& snapshot : snapshots_) {
        if (snapshot.epoch.sessionEpoch != request.targetEpoch.sessionEpoch ||
            snapshot.epoch.generation > request.targetEpoch.generation) {
            continue;
        }
        OptimizedPosePatch patch;
        patch.node = GraphNodeRef{snapshot.commitOrdinal, snapshot.frameId};
        patch.trackingPose = snapshot.trackingPose;
        patch.globalPose = snapshot.trackingPose;
        patch.poseValid = snapshot.trackingPoseValid;
        patch.changed = false;
        if (frozen) {
            FrozenPoseGraphNode node;
            node.pose = patch;
            node.sourceIndex = snapshot.sourceIndexValid ? snapshot.sourceIndex : -1;
            node.firstAvailableEventOrdinal = snapshot.commitOrdinal;
            frozen->batchEndEventOrdinal =
                std::max(frozen->batchEndEventOrdinal, snapshot.commitOrdinal);
            frozen->nodes.push_back(std::move(node));
        }
        overlay.poses.push_back(std::move(patch));
    }
    if (frozen) {
        ++frozen->batchEndEventOrdinal;
    }

    if (overlay.poses.empty()) {
        overlay.ready = false;
        result.graphAdmissibility =
            OptimizationGraphAdmissibility::EmptyGraph;
        return TrackingStatusCode::InvalidInput;
    }

    std::vector<PoseGraphConstraint> constraints;

    for (const SequentialEdgeFact& edge : sequentialEdges_) {
        const bool endpointsAvailable = nodeAvailable(edge.from) && nodeAvailable(edge.to);
        const bool used = edge.relativePoseValid && endpointsAvailable;
        PoseGraphEdgeDiagnostic diagnostic;
        diagnostic.kind = PoseGraphEdgeKind::Sequential;
        diagnostic.from = edge.from;
        diagnostic.to = edge.to;
        diagnostic.usedInGraph = used;
        diagnostic.residual = edge.residual;
        diagnostic.overlap = edge.overlap;
        diagnostic.correspondenceCount = edge.correspondenceCount;
        const auto eventOrdinal = std::max(edge.from.commitOrdinal, edge.to.commitOrdinal);
        if (!used) {
            capturePoseGraphEdge(frozen, diagnostic, edge.relativePose,
                                 edge.relativePoseValid, nullptr, nullptr,
                                 endpointsAvailable ? "NoMeasurement" : "EndpointsOutsideSnapshot",
                                 eventOrdinal);
            continue;
        }
        const bool added = addPoseConstraint(overlay, edge.from, edge.to, edge.relativePose,
                                             kPoseGraphSequentialWeight,
                                             kPoseGraphSequentialWeight, constraints);
        capturePoseGraphEdge(frozen, diagnostic, edge.relativePose, true, nullptr,
                             added ? &constraints.back() : nullptr,
                             "Admitted", eventOrdinal);
        overlay.edgeDiagnostics.push_back(diagnostic);
        ++result.sequentialEdgeCount;
    }

    for (const SurfaceRevisitEdgeFact& edge : surfaceRevisitEdges_) {
        const auto constraintCount = constraints.size();
        PoseGraphEdgeDiagnostic diagnostic;
        const auto admission = admitSurfaceRevisit(overlay, edge, diagnostic, constraints);
        if (frozen) {
            const auto endpointEvent = std::max(edge.from.commitOrdinal, edge.to.commitOrdinal);
            const auto eventOrdinal = deferRoutineRevisits_ && !edge.recoveryContext
                ? std::max(frozen->batchEndEventOrdinal, endpointEvent) : endpointEvent;
            capturePoseGraphEdge(frozen, diagnostic, edge.relativePose, edge.relativePoseValid, &edge,
                                 constraints.size() == constraintCount ? nullptr : &constraints.back(),
                                 admission.reason, eventOrdinal);
        }
        if (!admission.endpointsAvailable) {
            continue;
        }
        overlay.edgeDiagnostics.push_back(diagnostic);
        countRevisit(diagnostic, result);
    }

    solveShadowGraph(overlay, result, constraints);
    return TrackingStatusCode::Ok;
}

} // namespace aidite::slam::tracking_v3
