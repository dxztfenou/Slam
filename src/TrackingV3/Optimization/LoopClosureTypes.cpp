#include "TrackingV3/Optimization/LoopClosureTypes.h"

#include "TrackingV3/Surface/SurfaceStorage.h"
#include "TrackingV3/Surface/SurfaceTensor.h"

#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <Eigen/LU>

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <optional>
#include <ostream>
#include <vector>

namespace aidite::slam::tracking_v3 {
namespace {

using Matrix6d = Eigen::Matrix<double, 6, 6>;
using Vector6d = Eigen::Matrix<double, 6, 1>;

struct PatchSample {
    Eigen::Vector3d point = Eigen::Vector3d::Zero();
    Eigen::Vector3d normal = Eigen::Vector3d::UnitZ();
};

struct SurfacePatch {
    std::vector<PatchSample> samples;
    Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
    double normalCoverage = 0.0;
};

struct PatchExtraction {
    SurfacePatch patch{};
    SurfaceRevisitRejectReason rejectReason =
        SurfaceRevisitRejectReason::None;
};

struct RegistrationMetrics {
    Eigen::Matrix4d deltaWorld = Eigen::Matrix4d::Identity();
    Matrix6d information = Matrix6d::Zero();
    double residual = 0.0;
    double overlap = 0.0;
    int correspondenceCount = 0;
    int observableDof = 0;
    double observabilityScore = 0.0;
};

int64_t pointCount(const SurfaceTensor& tensor) noexcept
{
    if (tensor.rank() == 3) {
        return tensor.dim(0) * tensor.dim(1);
    }
    if (tensor.rank() == 2) {
        return tensor.dim(0);
    }
    return 0;
}

int64_t channelCount(const SurfaceTensor& tensor) noexcept
{
    if (tensor.rank() == 3) {
        return tensor.dim(2);
    }
    if (tensor.rank() == 2) {
        return tensor.dim(1);
    }
    return 0;
}

bool validityAt(const SurfaceTensor* validity, int64_t pointIndex) noexcept
{
    if (validity == nullptr || validity->data() == nullptr) {
        return true;
    }
    const int64_t channels = channelCount(*validity);
    if (channels <= 0 || pointIndex < 0) {
        return true;
    }
    const auto* values = static_cast<const unsigned char*>(validity->data());
    return values[static_cast<std::size_t>(pointIndex) *
                  static_cast<std::size_t>(channels)] != 0U;
}

PatchExtraction extractPatch(const SurfaceFrame& frame,
                             const SurfaceRevisitVerifierOptions& options)
{
    PatchExtraction extraction;
    auto positions = frame.storage().tensor(SurfaceAttributeKey::Positions);
    if (!positions || positions.value == nullptr ||
        positions.value->scalarType() != SurfaceScalarType::Float32 ||
        positions.value->data() == nullptr ||
        pointCount(*positions.value) <= 0 ||
        channelCount(*positions.value) < 3) {
        extraction.rejectReason = SurfaceRevisitRejectReason::SurfaceUnavailable;
        return extraction;
    }

    auto normals = frame.storage().tensor(SurfaceAttributeKey::Normals);
    if (!normals || normals.value == nullptr ||
        normals.value->scalarType() != SurfaceScalarType::Float32 ||
        normals.value->data() == nullptr ||
        pointCount(*normals.value) != pointCount(*positions.value) ||
        channelCount(*normals.value) < 3) {
        extraction.rejectReason = SurfaceRevisitRejectReason::MissingNormals;
        return extraction;
    }

    const SurfaceTensor* validity = nullptr;
    auto validityTensor = frame.storage().tensor(SurfaceAttributeKey::Validity);
    if (validityTensor && validityTensor.value != nullptr &&
        validityTensor.value->scalarType() == SurfaceScalarType::UInt8 &&
        validityTensor.value->data() != nullptr &&
        pointCount(*validityTensor.value) == pointCount(*positions.value)) {
        validity = validityTensor.value;
    }

    const auto* positionValues =
        static_cast<const float*>(positions.value->data());
    const auto* normalValues = static_cast<const float*>(normals.value->data());
    const int64_t count = pointCount(*positions.value);
    const int64_t positionChannels = channelCount(*positions.value);
    const int64_t normalChannels = channelCount(*normals.value);
    std::size_t finitePointCount = 0U;
    std::size_t finiteNormalCount = 0U;
    Eigen::Vector3d centroidSum = Eigen::Vector3d::Zero();

    for (int64_t i = 0; i < count; ++i) {
        if (!validityAt(validity, i)) {
            continue;
        }

        const std::size_t positionBase =
            static_cast<std::size_t>(i) *
            static_cast<std::size_t>(positionChannels);
        const Eigen::Vector3d point(positionValues[positionBase],
                                    positionValues[positionBase + 1U],
                                    positionValues[positionBase + 2U]);
        if (!point.allFinite()) {
            continue;
        }
        ++finitePointCount;
        centroidSum += point;

        const std::size_t normalBase =
            static_cast<std::size_t>(i) *
            static_cast<std::size_t>(normalChannels);
        const Eigen::Vector3d normal(normalValues[normalBase],
                                     normalValues[normalBase + 1U],
                                     normalValues[normalBase + 2U]);
        if (normal.allFinite() && normal.norm() > 1.0e-9) {
            ++finiteNormalCount;
        }
    }

    if (finitePointCount < options.minFinitePointsPerPatch) {
        extraction.rejectReason = SurfaceRevisitRejectReason::InsufficientPoints;
        return extraction;
    }
    if (finiteNormalCount < options.minFinitePointsPerPatch ||
        options.maxPatchSamples == 0U) {
        extraction.rejectReason = SurfaceRevisitRejectReason::MissingNormals;
        return extraction;
    }

    extraction.patch.samples.reserve(
        std::min<std::size_t>(options.maxPatchSamples, finiteNormalCount));
    const std::size_t sampleStride =
        std::max<std::size_t>(
            1U,
            (finiteNormalCount + options.maxPatchSamples - 1U) /
                options.maxPatchSamples);
    std::size_t finiteNormalOrdinal = 0U;
    for (int64_t i = 0; i < count; ++i) {
        if (!validityAt(validity, i)) {
            continue;
        }

        const std::size_t positionBase =
            static_cast<std::size_t>(i) *
            static_cast<std::size_t>(positionChannels);
        const Eigen::Vector3d point(positionValues[positionBase],
                                    positionValues[positionBase + 1U],
                                    positionValues[positionBase + 2U]);
        if (!point.allFinite()) {
            continue;
        }

        const std::size_t normalBase =
            static_cast<std::size_t>(i) *
            static_cast<std::size_t>(normalChannels);
        Eigen::Vector3d normal(normalValues[normalBase],
                               normalValues[normalBase + 1U],
                               normalValues[normalBase + 2U]);
        if (!normal.allFinite() || normal.norm() <= 1.0e-9) {
            continue;
        }
        normal.normalize();
        if (finiteNormalOrdinal % sampleStride == 0U &&
            extraction.patch.samples.size() < options.maxPatchSamples) {
            extraction.patch.samples.push_back(PatchSample{point, normal});
        }
        ++finiteNormalOrdinal;
        if (extraction.patch.samples.size() >= options.maxPatchSamples) {
            break;
        }
    }
    if (extraction.patch.samples.empty()) {
        extraction.rejectReason = SurfaceRevisitRejectReason::MissingNormals;
        return extraction;
    }

    extraction.patch.centroid =
        centroidSum / static_cast<double>(finitePointCount);
    extraction.patch.normalCoverage =
        finitePointCount == 0U
            ? 0.0
            : static_cast<double>(finiteNormalCount) /
                  static_cast<double>(finitePointCount);
    return extraction;
}

Eigen::Vector3d transformPoint(const Eigen::Matrix4d& pose,
                               const Eigen::Vector3d& point) noexcept
{
    const Eigen::Vector4d homogeneous(point.x(), point.y(), point.z(), 1.0);
    const Eigen::Vector4d transformed = pose * homogeneous;
    return transformed.head<3>();
}

Eigen::Vector3d transformNormal(const Eigen::Matrix4d& pose,
                                const Eigen::Vector3d& normal) noexcept
{
    Eigen::Vector3d transformed = pose.block<3, 3>(0, 0) * normal;
    if (transformed.norm() > 1.0e-9) {
        transformed.normalize();
    }
    return transformed;
}

Eigen::Matrix4d smallUpdateTransform(const Vector6d& update)
{
    Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
    const Eigen::Vector3d omega = update.head<3>();
    const double angle = omega.norm();
    if (angle > 1.0e-12) {
        transform.block<3, 3>(0, 0) =
            Eigen::AngleAxisd(angle, omega / angle).toRotationMatrix();
    }
    transform.block<3, 1>(0, 3) = update.tail<3>();
    return transform;
}

void fillObservability(RegistrationMetrics& metrics)
{
    Eigen::SelfAdjointEigenSolver<Matrix6d> solver(metrics.information);
    if (solver.info() != Eigen::Success) {
        metrics.observableDof = 0;
        metrics.observabilityScore = 0.0;
        return;
    }

    const auto eigenvalues = solver.eigenvalues();
    const double maxEigen = std::max(0.0, eigenvalues.maxCoeff());
    const double threshold = std::max(1.0e-9, maxEigen * 1.0e-4);
    int rank = 0;
    for (int i = 0; i < eigenvalues.size(); ++i) {
        if (eigenvalues[i] > threshold) {
            ++rank;
        }
    }
    metrics.observableDof = rank;
    metrics.observabilityScore = static_cast<double>(rank) / 6.0;
}

RegistrationMetrics evaluateRegistration(
    const SurfacePatch& currentPatch,
    const Eigen::Matrix4d& currentPose,
    const SurfacePatch& anchorPatch,
    const Eigen::Matrix4d& anchorPose,
    const Eigen::Matrix4d& initialDeltaWorld,
    const SurfaceRevisitVerifierOptions& options)
{
    std::vector<PatchSample> anchorWorld;
    anchorWorld.reserve(anchorPatch.samples.size());
    for (const PatchSample& sample : anchorPatch.samples) {
        anchorWorld.push_back(PatchSample{
            transformPoint(anchorPose, sample.point),
            transformNormal(anchorPose, sample.normal)});
    }

    RegistrationMetrics metrics;
    metrics.deltaWorld = initialDeltaWorld;
    const double maxDistanceSq =
        options.maxCorrespondenceDistanceMm *
        options.maxCorrespondenceDistanceMm;

    for (int iteration = 0; iteration < options.maxIcpIterations; ++iteration) {
        Matrix6d hessian = Matrix6d::Zero();
        Vector6d gradient = Vector6d::Zero();
        double residualSq = 0.0;
        int correspondences = 0;

        for (const PatchSample& source : currentPatch.samples) {
            const Eigen::Vector3d pointWorld =
                transformPoint(metrics.deltaWorld * currentPose, source.point);

            const PatchSample* nearest = nullptr;
            double nearestDistanceSq = std::numeric_limits<double>::max();
            for (const PatchSample& target : anchorWorld) {
                const double distanceSq =
                    (pointWorld - target.point).squaredNorm();
                if (distanceSq < nearestDistanceSq) {
                    nearestDistanceSq = distanceSq;
                    nearest = &target;
                }
            }
            if (nearest == nullptr || nearestDistanceSq > maxDistanceSq) {
                continue;
            }

            const double residual =
                nearest->normal.dot(pointWorld - nearest->point);
            const double absResidual = std::abs(residual);
            const double weight =
                absResidual <= options.huberLossDeltaMm || absResidual == 0.0
                    ? 1.0
                    : options.huberLossDeltaMm / absResidual;
            Vector6d jacobian;
            jacobian.head<3>() = pointWorld.cross(nearest->normal);
            jacobian.tail<3>() = nearest->normal;
            hessian += weight * (jacobian * jacobian.transpose());
            gradient += -weight * jacobian * residual;
            residualSq += residual * residual;
            ++correspondences;
        }

        metrics.correspondenceCount = correspondences;
        metrics.overlap = currentPatch.samples.empty()
                              ? 0.0
                              : static_cast<double>(correspondences) /
                                    static_cast<double>(
                                        currentPatch.samples.size());
        metrics.residual =
            correspondences == 0
                ? 0.0
                : std::sqrt(residualSq / static_cast<double>(correspondences));
        metrics.information = hessian;
        if (correspondences < static_cast<int>(options.minCorrespondences)) {
            break;
        }

        Matrix6d regularized = hessian;
        regularized.diagonal().array() += 1.0e-6;
        const Vector6d update = regularized.ldlt().solve(gradient);
        if (!update.allFinite() || update.norm() <= 1.0e-9) {
            break;
        }
        metrics.deltaWorld = smallUpdateTransform(update) * metrics.deltaWorld;
    }

    fillObservability(metrics);
    return metrics;
}

SurfaceRevisitVerification makeRejected(const LoopCueCandidate& candidate,
                                        SurfaceRevisitRejectReason reason)
{
    SurfaceRevisitVerification verification;
    verification.fact.from = candidate.current;
    verification.fact.to = candidate.anchor;
    verification.fact.surfaceAnchorId = candidate.anchor.commitOrdinal;
    verification.fact.status = SurfaceRevisitEdgeStatus::Rejected;
    verification.fact.rejectReason = reason;
    verification.fact.recoveryContext = candidate.recoveryContext;
    return verification;
}

} // namespace

uint64_t commitOrdinalGap(uint64_t lhs, uint64_t rhs) noexcept
{
    return lhs >= rhs ? lhs - rhs : rhs - lhs;
}

GraphNodeRef graphNodeRef(const GraphFrameSnapshot& snapshot) noexcept
{
    GraphNodeRef ref;
    ref.commitOrdinal = snapshot.commitOrdinal;
    ref.frameId = snapshot.frameId;
    return ref;
}

LoopCueDetector::LoopCueDetector(LoopCueDetectorOptions options) noexcept
    : options_(options)
{
}

SurfaceRevisitRejectReason LoopCueDetector::classifyCandidate(
    const GraphFrameSnapshot& current,
    const GraphFrameSnapshot& anchor) const noexcept
{
    if (current.commitOrdinal == anchor.commitOrdinal) {
        return SurfaceRevisitRejectReason::SameNode;
    }
    if (commitOrdinalGap(current.commitOrdinal, anchor.commitOrdinal) <
        options_.minCommitOrdinalSeparation) {
        return SurfaceRevisitRejectReason::AdjacentOrSequential;
    }
    if (!current.trackingPoseValid || !anchor.trackingPoseValid) {
        return SurfaceRevisitRejectReason::MissingPose;
    }
    return SurfaceRevisitRejectReason::None;
}

std::vector<LoopCueCandidate> LoopCueDetector::detect(
    const std::vector<GraphFrameSnapshot>& historicalSnapshots,
    const GraphFrameSnapshot& current) const
{
    return detect(historicalSnapshots, current, historicalSnapshots.size());
}

bool LoopCueDetector::isRecoveryRevisit(const GraphFrameSnapshot& current) noexcept
{
    return current.recoveryEpisodeId != 0U ||
           current.predecessorContinuity == PredecessorContinuity::RecoveryGap;
}

std::vector<LoopCueCandidate> LoopCueDetector::detect(
    const std::vector<GraphFrameSnapshot>& historicalSnapshots,
    const GraphFrameSnapshot& current,
    std::size_t historyCount) const
{
    std::vector<LoopCueCandidate> candidates;
    if (options_.maxCandidates == 0U) {
        return candidates;
    }

    std::vector<std::size_t> eligibleAnchorIndices;
    const auto historyEnd = std::min(historyCount, historicalSnapshots.size());
    for (std::size_t offset = 0U; offset < historyEnd; ++offset) {
        const std::size_t index = historyEnd - 1U - offset;
        const GraphFrameSnapshot& anchor = historicalSnapshots[index];
        if (anchor.nodeAdmission == GraphNodeAdmissionReason::None) {
            continue;
        }
        if (anchor.recoveryEpisodeId != 0U) {
            continue;
        }
        if (classifyCandidate(current, anchor) !=
            SurfaceRevisitRejectReason::None) {
            continue;
        }
        eligibleAnchorIndices.push_back(index);
    }

    auto pushCandidate = [&](std::size_t index) {
        const GraphFrameSnapshot& anchor = historicalSnapshots[index];
        LoopCueCandidate candidate;
        candidate.current = graphNodeRef(current);
        candidate.anchor = graphNodeRef(anchor);
        candidate.anchorSnapshotIndex = index;
        candidate.commitOrdinalGap =
            commitOrdinalGap(current.commitOrdinal, anchor.commitOrdinal);
        candidate.recoveryContext = isRecoveryRevisit(current);
        candidates.push_back(candidate);
    };

    if (eligibleAnchorIndices.size() <= options_.maxCandidates) {
        for (std::size_t index : eligibleAnchorIndices) {
            pushCandidate(index);
        }
        return candidates;
    }

    const std::size_t lastEligible = eligibleAnchorIndices.size() - 1U;
    const std::size_t lastSlot = options_.maxCandidates - 1U;
    for (std::size_t slot = 0U; slot < options_.maxCandidates; ++slot) {
        const std::size_t eligibleIndex =
            slot == lastSlot
                ? lastEligible
                : (slot * lastEligible) / lastSlot;
        pushCandidate(eligibleAnchorIndices[eligibleIndex]);
    }

    return candidates;
}

SurfaceRevisitVerifier::SurfaceRevisitVerifier(
    SurfaceRevisitVerifierOptions options) noexcept
    : options_(options)
{
}

SurfaceRevisitVerification SurfaceRevisitVerifier::verify(
    const GraphFrameSnapshot& current,
    const GraphFrameSnapshot& anchor,
    const LoopCueCandidate& candidate) const
{
    if (current.commitOrdinal == anchor.commitOrdinal) {
        return makeRejected(candidate, SurfaceRevisitRejectReason::SameNode);
    }
    if (commitOrdinalGap(current.commitOrdinal, anchor.commitOrdinal) <
        options_.minCommitOrdinalSeparation) {
        return makeRejected(candidate,
                            SurfaceRevisitRejectReason::AdjacentOrSequential);
    }
    if (!current.trackingPoseValid || !anchor.trackingPoseValid) {
        return makeRejected(candidate, SurfaceRevisitRejectReason::MissingPose);
    }
    if (!current.retainedFrameHasOwnedStorage ||
        !anchor.retainedFrameHasOwnedStorage) {
        return makeRejected(candidate,
                            SurfaceRevisitRejectReason::MissingOwnedStorage);
    }

    const PatchExtraction currentPatch =
        extractPatch(current.retainedFrame, options_);
    if (currentPatch.rejectReason != SurfaceRevisitRejectReason::None) {
        return makeRejected(candidate, currentPatch.rejectReason);
    }
    const PatchExtraction anchorPatch =
        extractPatch(anchor.retainedFrame, options_);
    if (anchorPatch.rejectReason != SurfaceRevisitRejectReason::None) {
        return makeRejected(candidate, anchorPatch.rejectReason);
    }

    const Eigen::Matrix4d currentPose = current.trackingPose.cast<double>();
    const Eigen::Matrix4d anchorPose = anchor.trackingPose.cast<double>();
    const Eigen::Vector3d currentWorld =
        transformPoint(currentPose, currentPatch.patch.centroid);
    const Eigen::Vector3d anchorWorld =
        transformPoint(anchorPose, anchorPatch.patch.centroid);
    const double distanceMm = (currentWorld - anchorWorld).norm();
    const bool hasEnoughSamplesForCentroidPrealign =
        currentPatch.patch.samples.size() >= 3U &&
        anchorPatch.patch.samples.size() >= 3U;
    if (distanceMm > options_.maxCentroidDistanceMm &&
        !hasEnoughSamplesForCentroidPrealign) {
        SurfaceRevisitVerification rejected =
            makeRejected(candidate, SurfaceRevisitRejectReason::GeometryMismatch);
        rejected.fact.centroidDistanceMm = distanceMm;
        rejected.fact.centroidGateRejected = true;
        rejected.fact.currentSampleCount = currentPatch.patch.samples.size();
        rejected.fact.anchorSampleCount = anchorPatch.patch.samples.size();
        rejected.fact.normalCoverage =
            std::min(currentPatch.patch.normalCoverage,
                     anchorPatch.patch.normalCoverage);
        rejected.fact.residual = distanceMm;
        return rejected;
    }
    const bool centroidPrealigned =
        distanceMm > options_.maxCentroidDistanceMm &&
        hasEnoughSamplesForCentroidPrealign;
    Eigen::Matrix4d initialDeltaWorld = Eigen::Matrix4d::Identity();
    if (centroidPrealigned) {
        initialDeltaWorld.block<3, 1>(0, 3) = anchorWorld - currentWorld;
    }

    const RegistrationMetrics registration =
        evaluateRegistration(currentPatch.patch,
                             currentPose,
                             anchorPatch.patch,
                             anchorPose,
                             initialDeltaWorld,
                             options_);
    if (registration.correspondenceCount <
        static_cast<int>(options_.minCorrespondences)) {
        SurfaceRevisitVerification rejected =
            makeRejected(candidate, SurfaceRevisitRejectReason::LowCorrespondence);
        rejected.fact.centroidDistanceMm = distanceMm;
        rejected.fact.currentSampleCount = currentPatch.patch.samples.size();
        rejected.fact.anchorSampleCount = anchorPatch.patch.samples.size();
        rejected.fact.overlap = registration.overlap;
        rejected.fact.correspondenceCount = registration.correspondenceCount;
        rejected.fact.centroidPrealigned = centroidPrealigned;
        return rejected;
    }
    if (registration.observableDof < options_.minObservableDof) {
        SurfaceRevisitVerification rejected =
            makeRejected(candidate, SurfaceRevisitRejectReason::LowObservability);
        rejected.fact.centroidDistanceMm = distanceMm;
        rejected.fact.currentSampleCount = currentPatch.patch.samples.size();
        rejected.fact.anchorSampleCount = anchorPatch.patch.samples.size();
        rejected.fact.overlap = registration.overlap;
        rejected.fact.correspondenceCount = registration.correspondenceCount;
        rejected.fact.informationMatrix = registration.information;
        rejected.fact.centroidPrealigned = centroidPrealigned;
        return rejected;
    }
    if (registration.residual > options_.maxPointToPlaneResidualMm) {
        SurfaceRevisitVerification rejected =
            makeRejected(candidate, SurfaceRevisitRejectReason::GeometryMismatch);
        rejected.fact.centroidDistanceMm = distanceMm;
        rejected.fact.currentSampleCount = currentPatch.patch.samples.size();
        rejected.fact.anchorSampleCount = anchorPatch.patch.samples.size();
        rejected.fact.overlap = registration.overlap;
        rejected.fact.residual = registration.residual;
        rejected.fact.correspondenceCount = registration.correspondenceCount;
        rejected.fact.normalCoverage =
            std::min(currentPatch.patch.normalCoverage,
                     anchorPatch.patch.normalCoverage);
        rejected.fact.observableDof = registration.observableDof;
        rejected.fact.observabilityScore = registration.observabilityScore;
        rejected.fact.informationMatrix = registration.information;
        rejected.fact.centroidPrealigned = centroidPrealigned;
        return rejected;
    }

    const Eigen::Matrix4d refinedCurrentPose =
        registration.deltaWorld * currentPose;
    SurfaceRevisitVerification verification;
    verification.accepted = true;
    verification.fact.from = candidate.current;
    verification.fact.to = candidate.anchor;
    verification.fact.surfaceAnchorId = candidate.anchor.commitOrdinal;
    verification.fact.relativePose =
        (refinedCurrentPose.inverse() * anchorPose).cast<float>();
    verification.fact.relativePoseValid = true;
    verification.fact.status = SurfaceRevisitEdgeStatus::Accepted;
    verification.fact.rejectReason = SurfaceRevisitRejectReason::None;
    verification.fact.overlap = registration.overlap;
    verification.fact.residual = registration.residual;
    verification.fact.centroidDistanceMm = distanceMm;
    verification.fact.centroidPrealigned = centroidPrealigned;
    verification.fact.currentSampleCount = currentPatch.patch.samples.size();
    verification.fact.anchorSampleCount = anchorPatch.patch.samples.size();
    verification.fact.normalCoverage =
        std::min(currentPatch.patch.normalCoverage,
                 anchorPatch.patch.normalCoverage);
    verification.fact.observabilityScore = registration.observabilityScore;
    verification.fact.observableDof = registration.observableDof;
    verification.fact.observabilityDegenerate =
        registration.observableDof < 6;
    verification.fact.informationMatrix = registration.information;
    verification.fact.recoveryContext = candidate.recoveryContext;
    verification.fact.correspondenceCount = registration.correspondenceCount;
    return verification;
}

const char* toString(LoopCueProvenance provenance) noexcept
{
    switch (provenance) {
    case LoopCueProvenance::MetadataTemporal:
        return "MetadataTemporal";
    default:
        return "Unknown";
    }
}

const char* toString(SurfaceRevisitEdgeStatus status) noexcept
{
    switch (status) {
    case SurfaceRevisitEdgeStatus::Provisional:
        return "Provisional";
    case SurfaceRevisitEdgeStatus::Accepted:
        return "Accepted";
    case SurfaceRevisitEdgeStatus::Promoted:
        return "Promoted";
    case SurfaceRevisitEdgeStatus::Rejected:
        return "Rejected";
    default:
        return "Unknown";
    }
}

const char* toString(SurfaceRevisitRejectReason reason) noexcept
{
    switch (reason) {
    case SurfaceRevisitRejectReason::None:
        return "None";
    case SurfaceRevisitRejectReason::SameNode:
        return "SameNode";
    case SurfaceRevisitRejectReason::AdjacentOrSequential:
        return "AdjacentOrSequential";
    case SurfaceRevisitRejectReason::MissingPose:
        return "MissingPose";
    case SurfaceRevisitRejectReason::MissingOwnedStorage:
        return "MissingOwnedStorage";
    case SurfaceRevisitRejectReason::SurfaceUnavailable:
        return "SurfaceUnavailable";
    case SurfaceRevisitRejectReason::InsufficientPoints:
        return "InsufficientPoints";
    case SurfaceRevisitRejectReason::MissingNormals:
        return "MissingNormals";
    case SurfaceRevisitRejectReason::LowCorrespondence:
        return "LowCorrespondence";
    case SurfaceRevisitRejectReason::LowObservability:
        return "LowObservability";
    case SurfaceRevisitRejectReason::GeometryMismatch:
        return "GeometryMismatch";
    default:
        return "Unknown";
    }
}

SurfaceRevisitEdgeDiagnosticsSummary summarizeSurfaceRevisitEdges(
    const std::vector<SurfaceRevisitEdgeFact>& facts) noexcept
{
    SurfaceRevisitEdgeDiagnosticsSummary summary;
    summary.total = facts.size();
    for (const SurfaceRevisitEdgeFact& fact : facts) {
        switch (fact.status) {
        case SurfaceRevisitEdgeStatus::Accepted:
            ++summary.accepted;
            break;
        case SurfaceRevisitEdgeStatus::Promoted:
            ++summary.promoted;
            break;
        case SurfaceRevisitEdgeStatus::Rejected:
            ++summary.rejected;
            break;
        case SurfaceRevisitEdgeStatus::Provisional:
            break;
        }

        if (fact.status != SurfaceRevisitEdgeStatus::Rejected) {
            if (fact.centroidPrealigned) {
                ++summary.centroidPrealigned;
            }
            continue;
        }
        if (fact.centroidPrealigned) {
            ++summary.centroidPrealigned;
        }
        const auto reasonIndex =
            static_cast<std::size_t>(fact.rejectReason);
        if (reasonIndex < summary.rejectReasonCounts.size()) {
            ++summary.rejectReasonCounts[reasonIndex];
        }
        if (fact.rejectReason !=
            SurfaceRevisitRejectReason::GeometryMismatch) {
            continue;
        }
        ++summary.geometryMismatchRejected;
        if (fact.centroidGateRejected) {
            ++summary.centroidGateRejected;
            if (!summary.hasCentroidGateReject ||
                fact.centroidDistanceMm >
                    summary.maxCentroidGateDistanceMm) {
                summary.hasCentroidGateReject = true;
                summary.maxCentroidGateDistanceMm =
                    fact.centroidDistanceMm;
                summary.maxCentroidGateFrom = fact.from;
                summary.maxCentroidGateTo = fact.to;
            }
        }
        if (!summary.hasGeometryMismatch) {
            summary.hasGeometryMismatch = true;
            summary.minGeometryMismatchCentroidDistanceMm =
                fact.centroidDistanceMm;
            summary.maxGeometryMismatchCentroidDistanceMm =
                fact.centroidDistanceMm;
            summary.maxGeometryMismatchResidual = fact.residual;
            summary.maxGeometryMismatchFrom = fact.from;
            summary.maxGeometryMismatchTo = fact.to;
            continue;
        }
        summary.minGeometryMismatchCentroidDistanceMm =
            std::min(summary.minGeometryMismatchCentroidDistanceMm,
                     fact.centroidDistanceMm);
        if (fact.centroidDistanceMm >
            summary.maxGeometryMismatchCentroidDistanceMm) {
            summary.maxGeometryMismatchCentroidDistanceMm =
                fact.centroidDistanceMm;
            summary.maxGeometryMismatchFrom = fact.from;
            summary.maxGeometryMismatchTo = fact.to;
        }
        summary.maxGeometryMismatchResidual =
            std::max(summary.maxGeometryMismatchResidual, fact.residual);
    }
    return summary;
}

void writeLoopCueCandidateCsvHeader(std::ostream& output)
{
    output << "currentCommitOrdinal,currentFrameId,anchorCommitOrdinal,"
              "anchorFrameId,anchorSnapshotIndex,commitOrdinalGap,"
              "recoveryContext,provenance\n";
}

void writeLoopCueCandidateCsvRow(std::ostream& output,
                                 const LoopCueCandidate& candidate)
{
    output << candidate.current.commitOrdinal << ','
           << candidate.current.frameId << ','
           << candidate.anchor.commitOrdinal << ','
           << candidate.anchor.frameId << ','
           << candidate.anchorSnapshotIndex << ','
           << candidate.commitOrdinalGap << ','
           << (candidate.recoveryContext ? 1 : 0) << ','
           << toString(candidate.provenance) << '\n';
}

void writeSurfaceRevisitEdgeCsvHeader(std::ostream& output)
{
    output << "sourceCommitOrdinal,sourceFrameId,targetCommitOrdinal,"
              "targetFrameId,surfaceAnchorId,status,rejectReason,"
              "relativePoseValid,overlap,residual,correspondenceCount,"
              "centroidDistanceMm,currentSampleCount,anchorSampleCount,"
              "centroidGateRejected,centroidPrealigned,normalCoverage,"
              "observableDof,observabilityScore,"
              "observabilityDegenerate,recoveryContext";
    for (int row = 0; row < 4; ++row) {
        for (int col = 0; col < 4; ++col) {
            output << ",relativePose" << row << col;
        }
    }
    for (int row = 0; row < 6; ++row) {
        for (int col = 0; col < 6; ++col) {
            output << ",information" << row << col;
        }
    }
    output << '\n';
}

void writeSurfaceRevisitEdgeCsvRow(std::ostream& output,
                                   const SurfaceRevisitEdgeFact& fact)
{
    output << std::fixed << std::setprecision(9);
    output << fact.from.commitOrdinal << ','
           << fact.from.frameId << ','
           << fact.to.commitOrdinal << ','
           << fact.to.frameId << ','
           << fact.surfaceAnchorId << ','
           << toString(fact.status) << ','
           << toString(fact.rejectReason) << ','
           << (fact.relativePoseValid ? 1 : 0) << ','
           << fact.overlap << ','
           << fact.residual << ','
           << fact.correspondenceCount << ','
           << fact.centroidDistanceMm << ','
           << fact.currentSampleCount << ','
           << fact.anchorSampleCount << ','
           << (fact.centroidGateRejected ? 1 : 0) << ','
           << (fact.centroidPrealigned ? 1 : 0) << ','
           << fact.normalCoverage << ','
           << fact.observableDof << ','
           << fact.observabilityScore << ','
           << (fact.observabilityDegenerate ? 1 : 0) << ','
           << (fact.recoveryContext ? 1 : 0);
    for (int row = 0; row < 4; ++row) {
        for (int col = 0; col < 4; ++col) {
            output << ',' << fact.relativePose(row, col);
        }
    }
    for (int row = 0; row < 6; ++row) {
        for (int col = 0; col < 6; ++col) {
            output << ',' << fact.informationMatrix(row, col);
        }
    }
    output << '\n';
}

void writeSurfaceRevisitEdgesCsv(std::ostream& output,
                                 const std::vector<SurfaceRevisitEdgeFact>& facts)
{
    writeSurfaceRevisitEdgeCsvHeader(output);
    for (const SurfaceRevisitEdgeFact& fact : facts) {
        writeSurfaceRevisitEdgeCsvRow(output, fact);
    }
}

} // namespace aidite::slam::tracking_v3
