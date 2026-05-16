#include "TrackingV3/Align/PriorPoseFineAligner.h"

#include "TrackingV3/Map/SurfaceCorrespondenceMap.h"
#include "TrackingV3/Map/SurfacePointSetMap.h"
#include "TrackingV3/Surface/SurfaceFrame.h"
#include "TrackingV3/Surface/SurfaceTensor.h"

#if defined(AIDITE_SLAM_TRACKING_V3_HAS_PCL)
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/registration/gicp.h>
#endif

#include <Eigen/Geometry>
#include <Eigen/LU>
#include <Eigen/SVD>

#include <algorithm>
#include <cmath>
#include <exception>
#include <limits>
#include <vector>

namespace aidite::slam::tracking_v3 {
namespace {

constexpr const char* kModule = "PriorPoseFineAligner";

struct TensorPointLayout {
    std::size_t pointCount = 0;
    int channels = 0;
};

struct IcpCorrespondence {
    Eigen::Vector3f sourceMapPoint = Eigen::Vector3f::Zero();
    Eigen::Vector3f targetMapPoint = Eigen::Vector3f::Zero();
    Eigen::Vector3f targetNormal = Eigen::Vector3f(0.0F, 0.0F, 1.0F);
    bool normalAvailable = false;
    double squaredResidual = 0.0;
    double planeResidual = 0.0;
};

struct IcpRefinement {
    Eigen::Matrix4f pose = Eigen::Matrix4f::Identity();
    double residual = 0.0;
    double overlap = 0.0;
    int correspondenceCount = 0;
    int iterationCount = 0;
    bool converged = false;
    bool evaluatedPointToPlane = false;
    bool usedPointToPlane = false;
    bool usedPointToPointFallback = false;
    bool pclGicpAttempted = false;
    bool usedPclGicp = false;
    bool usedPclGicpFallback = false;
    bool pclGicpFailed = false;
    AlignmentCandidateDecision pclGicpDecision = AlignmentCandidateDecision::None;
    bool internalIcpValid = false;
    double internalIcpResidual = 0.0;
    double internalIcpOverlap = 0.0;
    int internalIcpCorrespondenceCount = 0;
    double internalIcpPoseUpdateTranslationMm = 0.0;
    double internalIcpPoseUpdateRotationRad = 0.0;
    bool pclGicpCandidateValid = false;
    double pclGicpCandidateResidual = 0.0;
    double pclGicpCandidateOverlap = 0.0;
    int pclGicpCandidateCorrespondenceCount = 0;
    double pclGicpCandidatePoseUpdateTranslationMm = 0.0;
    double pclGicpCandidatePoseUpdateRotationRad = 0.0;
    double pclGicpResidualRatio = 0.0;
    double pclGicpExtraPoseUpdateTranslationMm = 0.0;
    double pclGicpExtraPoseUpdateRotationRad = 0.0;
};

struct PoseGeometryEvaluation {
    double residual = 0.0;
    double overlap = 0.0;
    int correspondenceCount = 0;
};

struct PoseUpdateMetrics {
    double translationMm = 0.0;
    double rotationRad = 0.0;
};

bool isFinitePoint(const Eigen::Vector3f& value) noexcept
{
    return std::isfinite(value.x()) && std::isfinite(value.y()) && std::isfinite(value.z());
}

TrackingResult<TensorPointLayout> describePointTensor(const SurfaceTensor& tensor,
                                                      SurfaceScalarType scalarType,
                                                      int minimumChannels)
{
    if (tensor.scalarType() != scalarType || tensor.data() == nullptr) {
        return TrackingResult<TensorPointLayout>::failure(TrackingStatusCode::InvalidInput,
                                                          kModule,
                                                          "surface tensor scalar type is not supported");
    }

    TensorPointLayout layout;
    if (tensor.rank() == 3) {
        layout.pointCount = static_cast<std::size_t>(tensor.dim(0) * tensor.dim(1));
        layout.channels = static_cast<int>(tensor.dim(2));
    } else if (tensor.rank() == 2) {
        layout.pointCount = static_cast<std::size_t>(tensor.dim(0));
        layout.channels = static_cast<int>(tensor.dim(1));
    } else {
        return TrackingResult<TensorPointLayout>::failure(TrackingStatusCode::InvalidInput,
                                                          kModule,
                                                          "surface tensor rank must be packed or image layout");
    }

    if (layout.pointCount == 0 || layout.channels < minimumChannels) {
        return TrackingResult<TensorPointLayout>::failure(TrackingStatusCode::InvalidInput,
                                                          kModule,
                                                          "surface tensor has insufficient point layout");
    }
    return TrackingResult<TensorPointLayout>::success(layout);
}

Eigen::Vector3f readFloat3(const SurfaceTensor& tensor,
                           const TensorPointLayout& layout,
                           std::size_t pointIndex)
{
    const auto* values = static_cast<const float*>(tensor.data());
    const std::size_t base = pointIndex * static_cast<std::size_t>(layout.channels);
    return Eigen::Vector3f(values[base], values[base + 1U], values[base + 2U]);
}

bool validityAt(const SurfaceTensor* validity,
                const TensorPointLayout& validityLayout,
                std::size_t pointIndex)
{
    if (validity == nullptr || validity->data() == nullptr) {
        return true;
    }
    if (validityLayout.pointCount <= pointIndex || validityLayout.channels <= 0) {
        return true;
    }
    const auto* values = static_cast<const unsigned char*>(validity->data());
    return values[pointIndex * static_cast<std::size_t>(validityLayout.channels)] != 0U;
}

int samplingStride(std::size_t pointCount, int maxPoints) noexcept
{
    if (maxPoints <= 0 || pointCount <= static_cast<std::size_t>(maxPoints)) {
        return 1;
    }
    return static_cast<int>(
        std::max<std::size_t>(1U, (pointCount + static_cast<std::size_t>(maxPoints) - 1U) /
                                     static_cast<std::size_t>(maxPoints)));
}

TrackingResult<std::vector<Eigen::Vector3f>> collectFramePoints(const SurfaceFrame& frame,
                                                                int maxSourcePoints)
{
    auto positions = frame.storage().tensor(SurfaceAttributeKey::Positions);
    if (!positions || positions.value == nullptr) {
        return TrackingResult<std::vector<Eigen::Vector3f>>::failure(TrackingStatusCode::InvalidInput,
                                                                     kModule,
                                                                     "surface positions tensor is required for ICP");
    }

    auto positionLayout = describePointTensor(*positions.value, SurfaceScalarType::Float32, 3);
    if (!positionLayout) {
        auto failure = TrackingResult<std::vector<Eigen::Vector3f>>::failure(positionLayout.code,
                                                                             kModule,
                                                                             positionLayout.error.reason);
        return failure;
    }

    const SurfaceTensor* validity = nullptr;
    TensorPointLayout validityLayout;
    auto validityResult = frame.storage().tensor(SurfaceAttributeKey::Validity);
    if (validityResult && validityResult.value != nullptr &&
        validityResult.value->scalarType() == SurfaceScalarType::UInt8) {
        auto layout = describePointTensor(*validityResult.value, SurfaceScalarType::UInt8, 1);
        if (layout && layout.value.pointCount >= positionLayout.value.pointCount) {
            validity = validityResult.value;
            validityLayout = layout.value;
        }
    }

    const int stride = samplingStride(positionLayout.value.pointCount, maxSourcePoints);
    std::vector<Eigen::Vector3f> points;
    points.reserve(std::min<std::size_t>(positionLayout.value.pointCount,
                                         static_cast<std::size_t>(std::max(maxSourcePoints, 1))));
    for (std::size_t pointIndex = 0; pointIndex < positionLayout.value.pointCount;
         pointIndex += static_cast<std::size_t>(stride)) {
        if (!validityAt(validity, validityLayout, pointIndex)) {
            continue;
        }
        const Eigen::Vector3f point = readFloat3(*positions.value, positionLayout.value, pointIndex);
        if (!isFinitePoint(point)) {
            continue;
        }
        points.push_back(point);
    }

    if (points.empty()) {
        return TrackingResult<std::vector<Eigen::Vector3f>>::failure(TrackingStatusCode::InvalidInput,
                                                                     kModule,
                                                                     "surface frame has no valid sampled points");
    }
    return TrackingResult<std::vector<Eigen::Vector3f>>::success(std::move(points));
}

Eigen::Vector3f transformPoint(const Eigen::Matrix4f& pose, const Eigen::Vector3f& point)
{
    const Eigen::Vector4f homogeneous(point.x(), point.y(), point.z(), 1.0F);
    return (pose * homogeneous).head<3>();
}

bool findNearestReferencePoint(const Eigen::Vector3f& point,
                               const std::vector<Eigen::Vector3f>& referencePoints,
                               int referenceStride,
                               double maxSquaredDistance,
                               Eigen::Vector3f& nearestPoint,
                               double& nearestSquaredDistance)
{
    nearestSquaredDistance = std::numeric_limits<double>::max();
    const std::size_t stride = static_cast<std::size_t>(std::max(referenceStride, 1));
    for (std::size_t index = 0; index < referencePoints.size(); index += stride) {
        const Eigen::Vector3f& candidate = referencePoints[index];
        if (!isFinitePoint(candidate)) {
            continue;
        }
        const double squaredDistance = static_cast<double>((point - candidate).squaredNorm());
        if (squaredDistance < nearestSquaredDistance) {
            nearestSquaredDistance = squaredDistance;
            nearestPoint = candidate;
        }
    }
    return nearestSquaredDistance <= maxSquaredDistance;
}

TrackingResult<Eigen::Matrix4f> estimateRigidDelta(
    const std::vector<IcpCorrespondence>& correspondences)
{
    if (correspondences.size() < 3U) {
        return TrackingResult<Eigen::Matrix4f>::failure(TrackingStatusCode::InvalidInput,
                                                        kModule,
                                                        "ICP rigid delta requires at least 3 correspondences");
    }

    Eigen::Vector3d sourceCentroid = Eigen::Vector3d::Zero();
    Eigen::Vector3d targetCentroid = Eigen::Vector3d::Zero();
    for (const auto& correspondence : correspondences) {
        sourceCentroid += correspondence.sourceMapPoint.cast<double>();
        targetCentroid += correspondence.targetMapPoint.cast<double>();
    }
    sourceCentroid /= static_cast<double>(correspondences.size());
    targetCentroid /= static_cast<double>(correspondences.size());

    Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
    for (const auto& correspondence : correspondences) {
        covariance += (correspondence.sourceMapPoint.cast<double>() - sourceCentroid) *
                      (correspondence.targetMapPoint.cast<double>() - targetCentroid).transpose();
    }

    Eigen::JacobiSVD<Eigen::Matrix3d> svd(covariance,
                                          Eigen::ComputeFullU | Eigen::ComputeFullV);
    if (svd.matrixU().cols() != 3 || svd.matrixV().cols() != 3) {
        return TrackingResult<Eigen::Matrix4f>::failure(TrackingStatusCode::ComputeFailed,
                                                        kModule,
                                                        "SVD failed while estimating ICP rigid delta");
    }

    Eigen::Matrix3d rotation = svd.matrixV() * svd.matrixU().transpose();
    if (rotation.determinant() < 0.0) {
        Eigen::Matrix3d fixedV = svd.matrixV();
        fixedV.col(2) *= -1.0;
        rotation = fixedV * svd.matrixU().transpose();
    }

    const Eigen::Vector3d translation = targetCentroid - rotation * sourceCentroid;
    Eigen::Matrix4f delta = Eigen::Matrix4f::Identity();
    delta.block<3, 3>(0, 0) = rotation.cast<float>();
    delta.block<3, 1>(0, 3) = translation.cast<float>();
    return TrackingResult<Eigen::Matrix4f>::success(delta);
}

std::vector<IcpCorrespondence> trimCorrespondences(
    const std::vector<IcpCorrespondence>& correspondences,
    double percentile,
    int minCorrespondences,
    bool usePlaneResidual)
{
    if (correspondences.empty()) {
        return {};
    }

    std::vector<double> residuals;
    residuals.reserve(correspondences.size());
    for (const auto& correspondence : correspondences) {
        residuals.push_back(usePlaneResidual && correspondence.normalAvailable
                                ? std::abs(correspondence.planeResidual)
                                : correspondence.squaredResidual);
    }
    std::sort(residuals.begin(), residuals.end());
    const std::size_t percentileIndex = std::min(
        residuals.size() - 1U,
        static_cast<std::size_t>(
            std::floor(std::clamp(percentile, 0.0, 1.0) *
                       static_cast<double>(residuals.size() - 1U))));
    const double threshold = residuals[percentileIndex];

    std::vector<IcpCorrespondence> trimmed;
    trimmed.reserve(correspondences.size());
    for (const auto& correspondence : correspondences) {
        const double residual = usePlaneResidual && correspondence.normalAvailable
                                    ? std::abs(correspondence.planeResidual)
                                    : correspondence.squaredResidual;
        if (residual <= threshold) {
            trimmed.push_back(correspondence);
        }
    }

    if (trimmed.size() < static_cast<std::size_t>(minCorrespondences)) {
        return correspondences;
    }
    return trimmed;
}

int countPointToPlaneCorrespondences(const std::vector<IcpCorrespondence>& correspondences) noexcept
{
    int count = 0;
    for (const auto& correspondence : correspondences) {
        if (correspondence.normalAvailable) {
            ++count;
        }
    }
    return count;
}

Eigen::Matrix3d rotationFromSmallAngle(const Eigen::Vector3d& rotationVector)
{
    const double angle = rotationVector.norm();
    if (angle <= 1.0e-12) {
        return Eigen::Matrix3d::Identity();
    }
    return Eigen::AngleAxisd(angle, rotationVector / angle).toRotationMatrix();
}

TrackingResult<Eigen::Matrix4f> estimatePointToPlaneDelta(
    const std::vector<IcpCorrespondence>& correspondences,
    int minCorrespondences)
{
    Eigen::Matrix<double, 6, 6> lhs = Eigen::Matrix<double, 6, 6>::Zero();
    Eigen::Matrix<double, 6, 1> rhs = Eigen::Matrix<double, 6, 1>::Zero();
    int normalCount = 0;

    for (const auto& correspondence : correspondences) {
        if (!correspondence.normalAvailable) {
            continue;
        }

        Eigen::Vector3d normal = correspondence.targetNormal.cast<double>();
        const double normalLength = normal.norm();
        if (normalLength <= 1.0e-12) {
            continue;
        }
        normal /= normalLength;

        const Eigen::Vector3d source = correspondence.sourceMapPoint.cast<double>();
        const Eigen::Vector3d target = correspondence.targetMapPoint.cast<double>();
        Eigen::Matrix<double, 6, 1> row;
        row.template segment<3>(0) = source.cross(normal);
        row.template segment<3>(3) = normal;

        const double residual = normal.dot(source - target);
        lhs.noalias() += row * row.transpose();
        rhs.noalias() += row * (-residual);
        ++normalCount;
    }

    if (normalCount < minCorrespondences) {
        return TrackingResult<Eigen::Matrix4f>::failure(
            TrackingStatusCode::InvalidInput,
            kModule,
            "point-to-plane ICP requires enough normal correspondences");
    }

    Eigen::JacobiSVD<Eigen::Matrix<double, 6, 6>> solver(
        lhs,
        Eigen::ComputeFullU | Eigen::ComputeFullV);
    if (solver.matrixU().cols() != 6 || solver.matrixV().cols() != 6) {
        return TrackingResult<Eigen::Matrix4f>::failure(
            TrackingStatusCode::ComputeFailed,
            kModule,
            "point-to-plane ICP normal equations are degenerate");
    }

    int rank = 0;
    const auto singularValues = solver.singularValues();
    const double rankThreshold = 1.0e-9 * std::max(1.0, singularValues.size() > 0
                                                            ? singularValues(0)
                                                            : 0.0);
    for (int index = 0; index < singularValues.size(); ++index) {
        if (singularValues(index) > rankThreshold) {
            ++rank;
        }
    }
    if (rank < 6) {
        return TrackingResult<Eigen::Matrix4f>::failure(
            TrackingStatusCode::ComputeFailed,
            kModule,
            "point-to-plane ICP is under-constrained for this reference patch");
    }

    const Eigen::Matrix<double, 6, 1> update = solver.solve(rhs);
    if (!update.allFinite()) {
        return TrackingResult<Eigen::Matrix4f>::failure(
            TrackingStatusCode::ComputeFailed,
            kModule,
            "point-to-plane ICP solve failed");
    }

    Eigen::Matrix4f delta = Eigen::Matrix4f::Identity();
    delta.block<3, 3>(0, 0) =
        rotationFromSmallAngle(update.template segment<3>(0)).cast<float>();
    delta.block<3, 1>(0, 3) = update.template segment<3>(3).cast<float>();
    return TrackingResult<Eigen::Matrix4f>::success(delta);
}

std::vector<IcpCorrespondence> collectSurfaceCorrespondences(
    const std::vector<Eigen::Vector3f>& sourcePoints,
    const SurfaceCorrespondenceMap& surfaceMap,
    const Eigen::Matrix4f& pose,
    const PriorPoseFineAlignerOptions& options)
{
    std::vector<IcpCorrespondence> correspondences;
    correspondences.reserve(sourcePoints.size());

    for (const auto& sourcePoint : sourcePoints) {
        const Eigen::Vector3f sourceMapPoint = transformPoint(pose, sourcePoint);
        if (!isFinitePoint(sourceMapPoint)) {
            continue;
        }

        SurfaceCorrespondenceQuery query;
        query.mapPoint = sourceMapPoint;
        query.maxDistanceMm = options.maxCorrespondenceDistanceMm;
        const auto match = surfaceMap.queryCorrespondence(query);
        if (!match || !match.value.found) {
            continue;
        }

        IcpCorrespondence correspondence;
        correspondence.sourceMapPoint = sourceMapPoint;
        correspondence.targetMapPoint = match.value.point;
        correspondence.targetNormal = match.value.normal;
        correspondence.normalAvailable = match.value.normalAvailable;
        correspondence.squaredResidual = match.value.squaredDistance;
        if (correspondence.normalAvailable) {
            correspondence.planeResidual = static_cast<double>(
                correspondence.targetNormal.dot(correspondence.sourceMapPoint -
                                                correspondence.targetMapPoint));
        }
        correspondences.push_back(correspondence);
    }

    return correspondences;
}

double rmsResidual(const std::vector<IcpCorrespondence>& correspondences,
                   const Eigen::Matrix4f& delta)
{
    if (correspondences.empty()) {
        return 0.0;
    }

    double squaredSum = 0.0;
    for (const auto& correspondence : correspondences) {
        const Eigen::Vector3f transformed = transformPoint(delta, correspondence.sourceMapPoint);
        squaredSum += static_cast<double>((transformed - correspondence.targetMapPoint).squaredNorm());
    }
    return std::sqrt(squaredSum / static_cast<double>(correspondences.size()));
}

double rotationAngleRad(const Eigen::Matrix3f& rotation)
{
    const double cosAngle = std::clamp((static_cast<double>(rotation.trace()) - 1.0) * 0.5,
                                      -1.0,
                                      1.0);
    return std::acos(cosAngle);
}

Eigen::Matrix4f poseDeltaFromInitial(const Eigen::Matrix4f& refinedPose,
                                     const Eigen::Matrix4f& initialPose)
{
    return refinedPose * initialPose.inverse();
}

PoseUpdateMetrics poseUpdateMetricsFromInitial(const Eigen::Matrix4f& refinedPose,
                                               const Eigen::Matrix4f& initialPose)
{
    const Eigen::Matrix4f update = poseDeltaFromInitial(refinedPose, initialPose);
    PoseUpdateMetrics metrics;
    metrics.translationMm = static_cast<double>(update.block<3, 1>(0, 3).norm());
    metrics.rotationRad = rotationAngleRad(update.block<3, 3>(0, 0));
    return metrics;
}

void recordInternalCandidateMetrics(IcpRefinement& target,
                                    const IcpRefinement& internalRefinement,
                                    const Eigen::Matrix4f& initialPose)
{
    target.internalIcpValid = true;
    target.internalIcpResidual = internalRefinement.residual;
    target.internalIcpOverlap = internalRefinement.overlap;
    target.internalIcpCorrespondenceCount = internalRefinement.correspondenceCount;
    const PoseUpdateMetrics update =
        poseUpdateMetricsFromInitial(internalRefinement.pose, initialPose);
    target.internalIcpPoseUpdateTranslationMm = update.translationMm;
    target.internalIcpPoseUpdateRotationRad = update.rotationRad;
}

void recordPclCandidateMetrics(IcpRefinement& target,
                               const IcpRefinement& pclRefinement,
                               const Eigen::Matrix4f& initialPose)
{
    target.pclGicpCandidateValid = true;
    target.pclGicpCandidateResidual = pclRefinement.residual;
    target.pclGicpCandidateOverlap = pclRefinement.overlap;
    target.pclGicpCandidateCorrespondenceCount = pclRefinement.correspondenceCount;
    const PoseUpdateMetrics update =
        poseUpdateMetricsFromInitial(pclRefinement.pose, initialPose);
    target.pclGicpCandidatePoseUpdateTranslationMm = update.translationMm;
    target.pclGicpCandidatePoseUpdateRotationRad = update.rotationRad;

    if (target.internalIcpValid) {
        target.pclGicpResidualRatio =
            pclRefinement.residual / std::max(target.internalIcpResidual, 1.0e-9);
        target.pclGicpExtraPoseUpdateTranslationMm =
            update.translationMm - target.internalIcpPoseUpdateTranslationMm;
        target.pclGicpExtraPoseUpdateRotationRad =
            update.rotationRad - target.internalIcpPoseUpdateRotationRad;
    }
}

AlignmentCandidateDecision decidePclGicpCandidate(
    const IcpRefinement& internalRefinement,
    const IcpRefinement& pclRefinement,
    const Eigen::Matrix4f& initialPose,
    const PriorPoseFineAlignerOptions& options)
{
    if (!options.adoptPclGicp) {
        return AlignmentCandidateDecision::Disabled;
    }

    const double internalResidual = std::max(internalRefinement.residual, 1.0e-9);
    if (pclRefinement.residual >
        internalResidual * options.pclGicpRequiredResidualRatio) {
        return AlignmentCandidateDecision::ResidualNotImproved;
    }

    const PoseUpdateMetrics internalUpdate =
        poseUpdateMetricsFromInitial(internalRefinement.pose, initialPose);
    const PoseUpdateMetrics pclUpdate =
        poseUpdateMetricsFromInitial(pclRefinement.pose, initialPose);
    if (pclUpdate.translationMm > options.pclGicpMaxPoseUpdateTranslationMm ||
        pclUpdate.rotationRad > options.pclGicpMaxPoseUpdateRotationRad) {
        return AlignmentCandidateDecision::PoseUpdateTooLarge;
    }

    const bool translationGrowth =
        pclUpdate.translationMm >
            internalUpdate.translationMm + options.pclGicpMaxExtraUpdateTranslationMm &&
        pclUpdate.translationMm >
            internalUpdate.translationMm * options.pclGicpMaxUpdateTranslationGrowthRatio;
    const bool rotationGrowth =
        pclUpdate.rotationRad >
            internalUpdate.rotationRad + options.pclGicpMaxExtraUpdateRotationRad &&
        pclUpdate.rotationRad >
            internalUpdate.rotationRad * options.pclGicpMaxUpdateRotationGrowthRatio;
    if (translationGrowth || rotationGrowth) {
        return AlignmentCandidateDecision::PoseUpdateRegressed;
    }

    if (pclRefinement.overlap + 1.0e-9 <
        internalRefinement.overlap * options.pclGicpMinOverlapRatio) {
        return AlignmentCandidateDecision::OverlapRegressed;
    }

    const double minCorrespondenceCount =
        static_cast<double>(internalRefinement.correspondenceCount) *
        options.pclGicpMinCorrespondenceRatio;
    if (static_cast<double>(pclRefinement.correspondenceCount) + 1.0e-9 <
        minCorrespondenceCount) {
        return AlignmentCandidateDecision::CorrespondenceRegressed;
    }

    return AlignmentCandidateDecision::Adopted;
}

AlignmentCandidateDecision decidePclGicpWithoutInternal(
    const IcpRefinement& pclRefinement,
    const Eigen::Matrix4f& initialPose,
    const PriorPoseFineAlignerOptions& options)
{
    if (!options.adoptPclGicp) {
        return AlignmentCandidateDecision::Disabled;
    }

    const PoseUpdateMetrics update =
        poseUpdateMetricsFromInitial(pclRefinement.pose, initialPose);
    if (update.translationMm > options.pclGicpMaxPoseUpdateTranslationMm ||
        update.rotationRad > options.pclGicpMaxPoseUpdateRotationRad) {
        return AlignmentCandidateDecision::PoseUpdateTooLarge;
    }
    return AlignmentCandidateDecision::Adopted;
}

void accumulatePclDecisionSummary(PriorPoseFineAlignerSummary& summary,
                                  AlignmentCandidateDecision decision)
{
    switch (decision) {
    case AlignmentCandidateDecision::Disabled:
        ++summary.pclGicpRejectedDisabledCount;
        break;
    case AlignmentCandidateDecision::ResidualNotImproved:
        ++summary.pclGicpRejectedResidualCount;
        break;
    case AlignmentCandidateDecision::PoseUpdateTooLarge:
        ++summary.pclGicpRejectedPoseUpdateCount;
        break;
    case AlignmentCandidateDecision::PoseUpdateRegressed:
        ++summary.pclGicpRejectedUpdateGrowthCount;
        break;
    case AlignmentCandidateDecision::OverlapRegressed:
        ++summary.pclGicpRejectedOverlapCount;
        break;
    case AlignmentCandidateDecision::CorrespondenceRegressed:
        ++summary.pclGicpRejectedCorrespondenceCount;
        break;
    case AlignmentCandidateDecision::InternalUnavailable:
        ++summary.pclGicpInternalUnavailableCount;
        break;
    default:
        break;
    }
}

void copyCandidateMetricsToResult(AlignmentResult& result,
                                  const IcpRefinement& refinement)
{
    result.pclGicpDecision = refinement.pclGicpDecision;
    result.internalIcpValid = refinement.internalIcpValid;
    result.internalIcpResidual = refinement.internalIcpResidual;
    result.internalIcpOverlap = refinement.internalIcpOverlap;
    result.internalIcpCorrespondenceCount = refinement.internalIcpCorrespondenceCount;
    result.internalIcpPoseUpdateTranslationMm =
        refinement.internalIcpPoseUpdateTranslationMm;
    result.internalIcpPoseUpdateRotationRad =
        refinement.internalIcpPoseUpdateRotationRad;
    result.pclGicpCandidateValid = refinement.pclGicpCandidateValid;
    result.pclGicpCandidateResidual = refinement.pclGicpCandidateResidual;
    result.pclGicpCandidateOverlap = refinement.pclGicpCandidateOverlap;
    result.pclGicpCandidateCorrespondenceCount =
        refinement.pclGicpCandidateCorrespondenceCount;
    result.pclGicpCandidatePoseUpdateTranslationMm =
        refinement.pclGicpCandidatePoseUpdateTranslationMm;
    result.pclGicpCandidatePoseUpdateRotationRad =
        refinement.pclGicpCandidatePoseUpdateRotationRad;
    result.pclGicpResidualRatio = refinement.pclGicpResidualRatio;
    result.pclGicpExtraPoseUpdateTranslationMm =
        refinement.pclGicpExtraPoseUpdateTranslationMm;
    result.pclGicpExtraPoseUpdateRotationRad =
        refinement.pclGicpExtraPoseUpdateRotationRad;
}

TrackingResult<IcpRefinement> refinePoseWithSurfaceMap(
    const std::vector<Eigen::Vector3f>& sourcePoints,
    const SurfaceCorrespondenceMap& surfaceMap,
    const Eigen::Matrix4f& initialPose,
    const PriorPoseFineAlignerOptions& options)
{
    IcpRefinement refinement;
    refinement.pose = initialPose;

    for (int iteration = 0; iteration < std::max(options.maxIterations, 1); ++iteration) {
        const std::vector<IcpCorrespondence> correspondences =
            collectSurfaceCorrespondences(sourcePoints, surfaceMap, refinement.pose, options);

        if (correspondences.size() < static_cast<std::size_t>(options.minCorrespondences)) {
            auto failure = TrackingResult<IcpRefinement>::failure(TrackingStatusCode::ComputeFailed,
                                                                  kModule,
                                                                  "ICP found too few correspondences");
            failure.value = refinement;
            failure.value.correspondenceCount = static_cast<int>(correspondences.size());
            failure.value.overlap = sourcePoints.empty()
                ? 0.0
                : static_cast<double>(correspondences.size()) /
                      static_cast<double>(sourcePoints.size());
            failure.value.iterationCount = iteration;
            return failure;
        }

        const bool canUsePointToPlane =
            options.preferPointToPlane &&
            countPointToPlaneCorrespondences(correspondences) >= options.minCorrespondences;
        std::vector<IcpCorrespondence> trimmed;
        TrackingResult<Eigen::Matrix4f> delta =
            TrackingResult<Eigen::Matrix4f>::failure(TrackingStatusCode::ComputeFailed,
                                                     kModule,
                                                     "ICP delta has not been computed");
        bool usedPointToPlane = false;
        bool usedPointToPointFallback = false;
        bool evaluatedPointToPlane = false;

        if (canUsePointToPlane) {
            trimmed = trimCorrespondences(correspondences,
                                          options.trimResidualPercentile,
                                          options.minCorrespondences,
                                          true);
            auto pointToPlaneDelta = estimatePointToPlaneDelta(trimmed, options.minCorrespondences);
            if (pointToPlaneDelta) {
                evaluatedPointToPlane = true;
                if (options.fallbackToPointToPoint) {
                    auto pointToPointTrimmed = trimCorrespondences(correspondences,
                                                                   options.trimResidualPercentile,
                                                                   options.minCorrespondences,
                                                                   false);
                    auto pointToPointDelta = estimateRigidDelta(pointToPointTrimmed);
                    if (pointToPointDelta) {
                        const double pointToPlaneResidual = rmsResidual(correspondences,
                                                                        pointToPlaneDelta.value);
                        const double pointToPointResidual = rmsResidual(correspondences,
                                                                        pointToPointDelta.value);
                        if (pointToPlaneResidual <=
                            pointToPointResidual * options.pointToPlaneRequiredResidualRatio) {
                            delta = pointToPlaneDelta;
                            usedPointToPlane = true;
                        } else {
                            trimmed = std::move(pointToPointTrimmed);
                            delta = pointToPointDelta;
                            usedPointToPointFallback = true;
                        }
                    } else {
                        delta = pointToPlaneDelta;
                        usedPointToPlane = true;
                    }
                } else {
                    delta = pointToPlaneDelta;
                    usedPointToPlane = true;
                }
            }
        }

        if (!delta && options.fallbackToPointToPoint) {
            trimmed = trimCorrespondences(correspondences,
                                          options.trimResidualPercentile,
                                          options.minCorrespondences,
                                          false);
            delta = estimateRigidDelta(trimmed);
            usedPointToPointFallback = true;
        }

        if (!delta) {
            auto failure = TrackingResult<IcpRefinement>::failure(delta.code,
                                                                  kModule,
                                                                  delta.error.reason);
            failure.value = refinement;
            return failure;
        }

        refinement.pose = delta.value * refinement.pose;
        refinement.residual = rmsResidual(trimmed, delta.value);
        refinement.correspondenceCount = static_cast<int>(trimmed.size());
        refinement.overlap = sourcePoints.empty()
            ? 0.0
            : static_cast<double>(trimmed.size()) / static_cast<double>(sourcePoints.size());
        refinement.iterationCount = iteration + 1;
        refinement.evaluatedPointToPlane =
            refinement.evaluatedPointToPlane || evaluatedPointToPlane;
        refinement.usedPointToPlane = refinement.usedPointToPlane || usedPointToPlane;
        refinement.usedPointToPointFallback =
            refinement.usedPointToPointFallback || usedPointToPointFallback;

        const double translationNorm = static_cast<double>(
            delta.value.block<3, 1>(0, 3).norm());
        const double rotationNorm = rotationAngleRad(delta.value.block<3, 3>(0, 0));
        if (translationNorm <= options.convergenceTranslationMm &&
            rotationNorm <= options.convergenceRotationRad) {
            refinement.converged = true;
            break;
        }
    }

    return TrackingResult<IcpRefinement>::success(refinement);
}

TrackingResult<IcpRefinement> refinePoseWithPclGicp(
    const std::vector<Eigen::Vector3f>& sourcePoints,
    const SurfaceCorrespondenceMap& surfaceMap,
    const Eigen::Matrix4f& initialPose,
    const PriorPoseFineAlignerOptions& options)
{
    IcpRefinement refinement;
    refinement.pose = initialPose;
    refinement.pclGicpAttempted = true;

#if defined(AIDITE_SLAM_TRACKING_V3_HAS_PCL)
    const auto* pointSetMap = dynamic_cast<const SurfacePointSetMap*>(&surfaceMap);
    if (pointSetMap == nullptr) {
        auto failure = TrackingResult<IcpRefinement>::failure(
            TrackingStatusCode::InvalidInput,
            kModule,
            "PCL GICP requires a point-set reference map");
        failure.value = refinement;
        return failure;
    }

    const SurfacePointSetSnapshot reference =
        pointSetMap->pointSetSnapshot(static_cast<std::size_t>(
            std::max(options.pclGicpMaxReferencePoints, 1)));
    if (sourcePoints.size() < static_cast<std::size_t>(options.minCorrespondences) ||
        reference.vertices.size() < static_cast<std::size_t>(options.minCorrespondences)) {
        auto failure = TrackingResult<IcpRefinement>::failure(
            TrackingStatusCode::InvalidInput,
            kModule,
            "PCL GICP requires enough source and reference points");
        failure.value = refinement;
        return failure;
    }

    using PointT = pcl::PointXYZ;
    auto sourceCloud = pcl::make_shared<pcl::PointCloud<PointT>>();
    auto targetCloud = pcl::make_shared<pcl::PointCloud<PointT>>();
    sourceCloud->reserve(sourcePoints.size());
    targetCloud->reserve(reference.vertices.size());

    for (const auto& point : sourcePoints) {
        if (isFinitePoint(point)) {
            sourceCloud->push_back(PointT(point.x(), point.y(), point.z()));
        }
    }
    for (const auto& point : reference.vertices) {
        if (isFinitePoint(point)) {
            targetCloud->push_back(PointT(point.x(), point.y(), point.z()));
        }
    }

    if (sourceCloud->size() < static_cast<std::size_t>(options.minCorrespondences) ||
        targetCloud->size() < static_cast<std::size_t>(options.minCorrespondences)) {
        auto failure = TrackingResult<IcpRefinement>::failure(
            TrackingStatusCode::InvalidInput,
            kModule,
            "PCL GICP point clouds are empty after finite filtering");
        failure.value = refinement;
        return failure;
    }

    pcl::GeneralizedIterativeClosestPoint<PointT, PointT> gicp;
    gicp.setInputSource(sourceCloud);
    gicp.setInputTarget(targetCloud);
    gicp.setMaximumIterations(std::max(options.maxIterations, 1));
    gicp.setMaxCorrespondenceDistance(options.maxCorrespondenceDistanceMm);
    gicp.setTransformationEpsilon(options.convergenceTranslationMm *
                                  options.convergenceTranslationMm);
    gicp.setEuclideanFitnessEpsilon(options.pclGicpFitnessEpsilon);
    gicp.setCorrespondenceRandomness(
        std::max(options.pclGicpCorrespondenceRandomness, 3));

    pcl::PointCloud<PointT> aligned;
    try {
        gicp.align(aligned, initialPose);
    } catch (const std::exception& exception) {
        auto failure = TrackingResult<IcpRefinement>::failure(
            TrackingStatusCode::ComputeFailed,
            kModule,
            exception.what());
        failure.value = refinement;
        return failure;
    }

    if (!gicp.hasConverged()) {
        auto failure = TrackingResult<IcpRefinement>::failure(
            TrackingStatusCode::ComputeFailed,
            kModule,
            "PCL GICP did not converge");
        failure.value = refinement;
        return failure;
    }

    const Eigen::Matrix4f gicpPose = gicp.getFinalTransformation();
    if (!gicpPose.allFinite()) {
        auto failure = TrackingResult<IcpRefinement>::failure(
            TrackingStatusCode::ComputeFailed,
            kModule,
            "PCL GICP returned a non-finite pose");
        failure.value = refinement;
        return failure;
    }

    const std::vector<IcpCorrespondence> correspondences =
        collectSurfaceCorrespondences(sourcePoints, surfaceMap, gicpPose, options);
    if (correspondences.size() < static_cast<std::size_t>(options.minCorrespondences)) {
        auto failure = TrackingResult<IcpRefinement>::failure(
            TrackingStatusCode::ComputeFailed,
            kModule,
            "PCL GICP result has too few validated correspondences");
        failure.value = refinement;
        failure.value.correspondenceCount = static_cast<int>(correspondences.size());
        failure.value.overlap = sourcePoints.empty()
            ? 0.0
            : static_cast<double>(correspondences.size()) /
                  static_cast<double>(sourcePoints.size());
        return failure;
    }

    const auto trimmed = trimCorrespondences(correspondences,
                                             options.trimResidualPercentile,
                                             options.minCorrespondences,
                                             false);
    refinement.pose = gicpPose;
    refinement.residual = rmsResidual(trimmed, Eigen::Matrix4f::Identity());
    refinement.overlap = sourcePoints.empty()
        ? 0.0
        : static_cast<double>(trimmed.size()) / static_cast<double>(sourcePoints.size());
    refinement.correspondenceCount = static_cast<int>(trimmed.size());
    refinement.iterationCount = std::max(options.maxIterations, 1);
    refinement.converged = true;
    refinement.usedPclGicp = true;
    return TrackingResult<IcpRefinement>::success(refinement);
#else
    auto failure = TrackingResult<IcpRefinement>::failure(
        TrackingStatusCode::NotImplemented,
        kModule,
        "PCL GICP is not compiled into this build");
    failure.value = refinement;
    return failure;
#endif
}

TrackingResult<IcpRefinement> refinePoseWithCandidates(
    const std::vector<Eigen::Vector3f>& sourcePoints,
    const SurfaceCorrespondenceMap& surfaceMap,
    const Eigen::Matrix4f& initialPose,
    const PriorPoseFineAlignerOptions& options)
{
    auto internalRefinement = refinePoseWithSurfaceMap(sourcePoints,
                                                       surfaceMap,
                                                       initialPose,
                                                       options);
    if (internalRefinement) {
        recordInternalCandidateMetrics(internalRefinement.value,
                                       internalRefinement.value,
                                       initialPose);
    }
    if (!options.enablePclGicp) {
        return internalRefinement;
    }

    auto pclRefinement = refinePoseWithPclGicp(sourcePoints,
                                               surfaceMap,
                                               initialPose,
                                               options);
    if (!internalRefinement && !pclRefinement) {
        auto failure = TrackingResult<IcpRefinement>::failure(
            internalRefinement.code,
            kModule,
            internalRefinement.error.reason,
            internalRefinement.error.legacyCode);
        failure.value = internalRefinement.value;
        failure.value.pclGicpAttempted = true;
        failure.value.pclGicpFailed = true;
        failure.value.pclGicpDecision = AlignmentCandidateDecision::CandidateFailed;
        return failure;
    }

    if (!internalRefinement && pclRefinement) {
        pclRefinement.value.pclGicpAttempted = true;
        pclRefinement.value.pclGicpDecision =
            decidePclGicpWithoutInternal(pclRefinement.value, initialPose, options);
        recordPclCandidateMetrics(pclRefinement.value,
                                  pclRefinement.value,
                                  initialPose);
        if (pclRefinement.value.pclGicpDecision ==
            AlignmentCandidateDecision::Adopted) {
            pclRefinement.value.usedPclGicp = true;
            pclRefinement.value.pclGicpDecision = AlignmentCandidateDecision::Adopted;
            return pclRefinement;
        }

        auto failure = TrackingResult<IcpRefinement>::failure(
            internalRefinement.code,
            kModule,
            internalRefinement.error.reason,
            internalRefinement.error.legacyCode);
        failure.value = internalRefinement.value;
        failure.value.pclGicpAttempted = true;
        failure.value.usedPclGicpFallback = true;
        failure.value.pclGicpDecision =
            pclRefinement.value.pclGicpDecision == AlignmentCandidateDecision::Disabled
                ? AlignmentCandidateDecision::Disabled
                : AlignmentCandidateDecision::InternalUnavailable;
        recordPclCandidateMetrics(failure.value, pclRefinement.value, initialPose);
        return failure;
    }

    IcpRefinement selected = internalRefinement.value;
    selected.pclGicpAttempted = true;
    if (!pclRefinement) {
        selected.pclGicpFailed = true;
        selected.pclGicpDecision = AlignmentCandidateDecision::CandidateFailed;
        return TrackingResult<IcpRefinement>::success(selected);
    }

    recordPclCandidateMetrics(selected, pclRefinement.value, initialPose);
    selected.pclGicpDecision = decidePclGicpCandidate(internalRefinement.value,
                                                      pclRefinement.value,
                                                      initialPose,
                                                      options);
    if (selected.pclGicpDecision == AlignmentCandidateDecision::Adopted) {
        recordInternalCandidateMetrics(pclRefinement.value,
                                       internalRefinement.value,
                                       initialPose);
        recordPclCandidateMetrics(pclRefinement.value,
                                  pclRefinement.value,
                                  initialPose);
        pclRefinement.value.pclGicpAttempted = true;
        pclRefinement.value.usedPclGicp = true;
        pclRefinement.value.pclGicpDecision = AlignmentCandidateDecision::Adopted;
        return pclRefinement;
    }

    selected.usedPclGicpFallback = true;
    return TrackingResult<IcpRefinement>::success(selected);
}

double confidenceFor(const AlignmentRequest& request, const IcpRefinement& refinement, double maxResidual)
{
    const double residualScore = std::clamp(1.0 - refinement.residual / std::max(maxResidual, 1.0e-6),
                                            0.0,
                                            1.0);
    const double geometryConfidence = std::clamp(refinement.overlap * residualScore, 0.0, 1.0);
    return std::clamp(std::max(request.initialConfidence, geometryConfidence), 0.0, 1.0);
}

double confidenceForGeometry(const AlignmentRequest& request,
                             const PoseGeometryEvaluation& geometry,
                             double maxResidual)
{
    const double residualScore = std::clamp(1.0 - geometry.residual / std::max(maxResidual, 1.0e-6),
                                            0.0,
                                            1.0);
    const double geometryConfidence = std::clamp(geometry.overlap * residualScore, 0.0, 1.0);
    return std::clamp(std::max(request.initialConfidence, geometryConfidence), 0.0, 1.0);
}

bool poseUpdateWithinBounds(const Eigen::Matrix4f& poseUpdate,
                            const PriorPoseFineAlignerOptions& options)
{
    const double translationMm = static_cast<double>(poseUpdate.block<3, 1>(0, 3).norm());
    const double rotationRad = rotationAngleRad(poseUpdate.block<3, 3>(0, 0));
    return translationMm <= options.maxPoseUpdateTranslationMm &&
           rotationRad <= options.maxPoseUpdateRotationRad;
}

PoseGeometryEvaluation evaluatePoseGeometry(const std::vector<Eigen::Vector3f>& sourcePoints,
                                            const SurfaceCorrespondenceMap& surfaceMap,
                                            const Eigen::Matrix4f& pose,
                                            const PriorPoseFineAlignerOptions& options)
{
    PoseGeometryEvaluation evaluation;
    if (sourcePoints.empty()) {
        return evaluation;
    }

    const std::vector<IcpCorrespondence> correspondences =
        collectSurfaceCorrespondences(sourcePoints, surfaceMap, pose, options);
    if (correspondences.empty()) {
        return evaluation;
    }

    const auto trimmed = trimCorrespondences(correspondences,
                                             options.trimResidualPercentile,
                                             options.minCorrespondences,
                                             false);
    evaluation.correspondenceCount = static_cast<int>(trimmed.size());
    evaluation.overlap = static_cast<double>(trimmed.size()) / static_cast<double>(sourcePoints.size());
    evaluation.residual = rmsResidual(trimmed, Eigen::Matrix4f::Identity());
    return evaluation;
}

AlignmentResult makePassThroughResult(const AlignmentRequest& request)
{
    AlignmentResult result;
    result.frameId = request.frameId;
    result.status = TrackingStatusCode::Ok;
    result.pose = request.initialPose;
    result.poseValid = request.initialPoseValid;
    result.residual = request.initialResidual;
    result.overlap = request.initialOverlap;
    result.correspondenceCount = request.initialCorrespondenceCount;
    result.iterationCount = 0;
    result.confidence = request.initialConfidence;
    result.poseUpdateTranslationMm = 0.0;
    result.poseUpdateRotationRad = 0.0;
    result.stable = request.initialPoseValid;
    return result;
}

} // namespace

PriorPoseFineAligner::PriorPoseFineAligner(PriorPoseFineAlignerOptions options)
    : options_(options)
{
}

void PriorPoseFineAligner::recordDiagnostic(const AlignmentRequest& request,
                                            const AlignmentResult& result)
{
    PriorPoseFineAlignerFrameDiagnostic diagnostic;
    diagnostic.frameId = request.frameId;
    diagnostic.status = result.status;
    diagnostic.priorSource = request.priorSource;
    diagnostic.initialPose = request.initialPose;
    diagnostic.initialPoseValid = request.initialPoseValid;
    diagnostic.refinedPose = result.pose;
    diagnostic.refinedPoseValid = result.poseValid;
    diagnostic.residual = result.residual;
    diagnostic.overlap = result.overlap;
    diagnostic.correspondenceCount = result.correspondenceCount;
    diagnostic.iterationCount = result.iterationCount;
    diagnostic.confidence = result.confidence;
    diagnostic.poseUpdateTranslationMm = result.poseUpdateTranslationMm;
    diagnostic.poseUpdateRotationRad = result.poseUpdateRotationRad;
    diagnostic.pointToPlaneUsed = result.pointToPlaneUsed;
    diagnostic.pointToPointFallbackUsed = result.pointToPointFallbackUsed;
    diagnostic.pclGicpAttempted = result.pclGicpAttempted;
    diagnostic.pclGicpUsed = result.pclGicpUsed;
    diagnostic.pclGicpFallbackUsed = result.pclGicpFallbackUsed;
    diagnostic.pclGicpFailed = result.pclGicpFailed;
    diagnostic.pclGicpDecision = result.pclGicpDecision;
    diagnostic.internalIcpValid = result.internalIcpValid;
    diagnostic.internalIcpResidual = result.internalIcpResidual;
    diagnostic.internalIcpOverlap = result.internalIcpOverlap;
    diagnostic.internalIcpCorrespondenceCount = result.internalIcpCorrespondenceCount;
    diagnostic.internalIcpPoseUpdateTranslationMm =
        result.internalIcpPoseUpdateTranslationMm;
    diagnostic.internalIcpPoseUpdateRotationRad =
        result.internalIcpPoseUpdateRotationRad;
    diagnostic.pclGicpCandidateValid = result.pclGicpCandidateValid;
    diagnostic.pclGicpCandidateResidual = result.pclGicpCandidateResidual;
    diagnostic.pclGicpCandidateOverlap = result.pclGicpCandidateOverlap;
    diagnostic.pclGicpCandidateCorrespondenceCount =
        result.pclGicpCandidateCorrespondenceCount;
    diagnostic.pclGicpCandidatePoseUpdateTranslationMm =
        result.pclGicpCandidatePoseUpdateTranslationMm;
    diagnostic.pclGicpCandidatePoseUpdateRotationRad =
        result.pclGicpCandidatePoseUpdateRotationRad;
    diagnostic.pclGicpResidualRatio = result.pclGicpResidualRatio;
    diagnostic.pclGicpExtraPoseUpdateTranslationMm =
        result.pclGicpExtraPoseUpdateTranslationMm;
    diagnostic.pclGicpExtraPoseUpdateRotationRad =
        result.pclGicpExtraPoseUpdateRotationRad;
    frameDiagnostics_.push_back(diagnostic);
}

TrackingResult<AlignmentResult> PriorPoseFineAligner::align(const AlignmentRequest& request)
{
    ++summary_.alignmentCount;
    AlignmentResult result = makePassThroughResult(request);

    if (!request.initialPoseValid) {
        result.status = TrackingStatusCode::InvalidInput;
        ++summary_.failedCount;
        auto failure = TrackingResult<AlignmentResult>::failure(TrackingStatusCode::InvalidInput,
                                                                kModule,
                                                                "initial pose is required for fine alignment");
        failure.value = result;
        recordDiagnostic(request, result);
        return failure;
    }

    const auto* surfaceMap = dynamic_cast<const SurfaceCorrespondenceMap*>(request.reference.surfaceMap);
    if (surfaceMap == nullptr || request.reference.quality.validCount <= 0) {
        ++summary_.bootstrapCount;
        summary_.lastIterationCount = 0;
        summary_.lastCorrespondenceCount = result.correspondenceCount;
        summary_.lastResidual = result.residual;
        summary_.lastOverlap = result.overlap;
        summary_.lastConfidence = result.confidence;
        summary_.lastPoseUpdateTranslationMm = result.poseUpdateTranslationMm;
        summary_.lastPoseUpdateRotationRad = result.poseUpdateRotationRad;
        recordDiagnostic(request, result);
        return TrackingResult<AlignmentResult>::success(result);
    }

    if (request.frame == nullptr) {
        result.status = TrackingStatusCode::InvalidInput;
        ++summary_.failedCount;
        auto failure = TrackingResult<AlignmentResult>::failure(TrackingStatusCode::InvalidInput,
                                                                kModule,
                                                                "current surface frame is required for ICP alignment");
        failure.value = result;
        recordDiagnostic(request, result);
        return failure;
    }

    auto sourcePoints = collectFramePoints(*request.frame, options_.maxSourcePoints);
    if (!sourcePoints) {
        result.status = sourcePoints.code;
        ++summary_.failedCount;
        auto failure = TrackingResult<AlignmentResult>::failure(sourcePoints.code,
                                                                kModule,
                                                                sourcePoints.error.reason);
        failure.value = result;
        recordDiagnostic(request, result);
        return failure;
    }

    const PoseGeometryEvaluation initialGeometry =
        evaluatePoseGeometry(sourcePoints.value, *surfaceMap, request.initialPose, options_);

    auto refinement = refinePoseWithCandidates(sourcePoints.value,
                                               *surfaceMap,
                                               request.initialPose,
                                               options_);
    if (!refinement) {
        result.status = refinement.code;
        result.correspondenceCount = refinement.value.correspondenceCount;
        result.overlap = refinement.value.overlap;
        result.iterationCount = refinement.value.iterationCount;
        result.pointToPlaneUsed = refinement.value.usedPointToPlane;
        result.pointToPointFallbackUsed = refinement.value.usedPointToPointFallback;
        result.pclGicpAttempted = refinement.value.pclGicpAttempted;
        result.pclGicpUsed = refinement.value.usedPclGicp;
        result.pclGicpFallbackUsed = refinement.value.usedPclGicpFallback;
        result.pclGicpFailed = refinement.value.pclGicpFailed;
        copyCandidateMetricsToResult(result, refinement.value);
        result.pclGicpDecision = refinement.value.pclGicpDecision;
        result.internalIcpValid = refinement.value.internalIcpValid;
        result.internalIcpResidual = refinement.value.internalIcpResidual;
        result.internalIcpOverlap = refinement.value.internalIcpOverlap;
        result.internalIcpCorrespondenceCount = refinement.value.internalIcpCorrespondenceCount;
        result.internalIcpPoseUpdateTranslationMm =
            refinement.value.internalIcpPoseUpdateTranslationMm;
        result.internalIcpPoseUpdateRotationRad =
            refinement.value.internalIcpPoseUpdateRotationRad;
        result.pclGicpCandidateValid = refinement.value.pclGicpCandidateValid;
        result.pclGicpCandidateResidual = refinement.value.pclGicpCandidateResidual;
        result.pclGicpCandidateOverlap = refinement.value.pclGicpCandidateOverlap;
        result.pclGicpCandidateCorrespondenceCount =
            refinement.value.pclGicpCandidateCorrespondenceCount;
        result.pclGicpCandidatePoseUpdateTranslationMm =
            refinement.value.pclGicpCandidatePoseUpdateTranslationMm;
        result.pclGicpCandidatePoseUpdateRotationRad =
            refinement.value.pclGicpCandidatePoseUpdateRotationRad;
        result.pclGicpResidualRatio = refinement.value.pclGicpResidualRatio;
        result.pclGicpExtraPoseUpdateTranslationMm =
            refinement.value.pclGicpExtraPoseUpdateTranslationMm;
        result.pclGicpExtraPoseUpdateRotationRad =
            refinement.value.pclGicpExtraPoseUpdateRotationRad;
        ++summary_.failedCount;
        if (refinement.value.pclGicpAttempted) {
            ++summary_.pclGicpCandidateCount;
        }
        if (refinement.value.usedPclGicp) {
            ++summary_.pclGicpCount;
        }
        if (refinement.value.usedPclGicpFallback) {
            ++summary_.pclGicpFallbackCount;
        }
        if (refinement.value.pclGicpFailed) {
            ++summary_.pclGicpFailedCount;
        }
        accumulatePclDecisionSummary(summary_, refinement.value.pclGicpDecision);
        summary_.lastIterationCount = result.iterationCount;
        summary_.lastCorrespondenceCount = result.correspondenceCount;
        summary_.lastResidual = result.residual;
        summary_.lastOverlap = result.overlap;
        summary_.lastConfidence = result.confidence;
        summary_.lastPoseUpdateTranslationMm = result.poseUpdateTranslationMm;
        summary_.lastPoseUpdateRotationRad = result.poseUpdateRotationRad;
        auto failure = TrackingResult<AlignmentResult>::failure(refinement.code,
                                                                kModule,
                                                                refinement.error.reason);
        failure.value = result;
        recordDiagnostic(request, result);
        return failure;
    }

    const Eigen::Matrix4f poseUpdate = poseDeltaFromInitial(refinement.value.pose, request.initialPose);
    const bool largePoseUpdate = !poseUpdateWithinBounds(poseUpdate, options_);
    if (largePoseUpdate) {
        ++summary_.rejectedLargeUpdateCount;
        if (options_.fallbackToInitialPoseOnLargeUpdate &&
            initialGeometry.correspondenceCount >= options_.minCorrespondences) {
            result.status = TrackingStatusCode::Ok;
            result.pose = request.initialPose;
            result.poseValid = true;
            result.residual = initialGeometry.residual;
            result.overlap = initialGeometry.overlap;
            result.correspondenceCount = initialGeometry.correspondenceCount;
            result.iterationCount = 0;
            result.confidence = confidenceForGeometry(request,
                                                      initialGeometry,
                                                      options_.maxCorrespondenceDistanceMm);
            result.poseUpdateTranslationMm = 0.0;
            result.poseUpdateRotationRad = 0.0;
            result.stable = true;
            result.pointToPlaneUsed = refinement.value.usedPointToPlane;
            result.pointToPointFallbackUsed = refinement.value.usedPointToPointFallback;
            result.pclGicpAttempted = refinement.value.pclGicpAttempted;
            result.pclGicpUsed = refinement.value.usedPclGicp;
            result.pclGicpFallbackUsed = refinement.value.usedPclGicpFallback;
            result.pclGicpFailed = refinement.value.pclGicpFailed;
            copyCandidateMetricsToResult(result, refinement.value);

            if (refinement.value.evaluatedPointToPlane) {
                ++summary_.pointToPlaneCandidateCount;
            }
            if (refinement.value.usedPointToPlane) {
                ++summary_.pointToPlaneCount;
            }
            if (refinement.value.usedPointToPointFallback) {
                ++summary_.pointToPointFallbackCount;
            }
            if (refinement.value.pclGicpAttempted) {
                ++summary_.pclGicpCandidateCount;
            }
            if (refinement.value.usedPclGicp) {
                ++summary_.pclGicpCount;
            }
            if (refinement.value.usedPclGicpFallback) {
                ++summary_.pclGicpFallbackCount;
            }
            if (refinement.value.pclGicpFailed) {
                ++summary_.pclGicpFailedCount;
            }
            accumulatePclDecisionSummary(summary_, refinement.value.pclGicpDecision);
            ++summary_.initialPoseFallbackCount;
            ++summary_.refinedCount;
            summary_.lastIterationCount = result.iterationCount;
            summary_.lastCorrespondenceCount = result.correspondenceCount;
            summary_.lastResidual = result.residual;
            summary_.lastOverlap = result.overlap;
            summary_.lastConfidence = result.confidence;
            summary_.lastPoseUpdateTranslationMm = result.poseUpdateTranslationMm;
            summary_.lastPoseUpdateRotationRad = result.poseUpdateRotationRad;
            recordDiagnostic(request, result);
            return TrackingResult<AlignmentResult>::success(result);
        }

        result.status = TrackingStatusCode::ComputeFailed;
        result.pose = request.initialPose;
        result.poseValid = request.initialPoseValid;
        result.residual = initialGeometry.residual;
        result.overlap = initialGeometry.overlap;
        result.correspondenceCount = initialGeometry.correspondenceCount;
        result.iterationCount = 0;
        result.pointToPlaneUsed = refinement.value.usedPointToPlane;
        result.pointToPointFallbackUsed = refinement.value.usedPointToPointFallback;
        result.pclGicpAttempted = refinement.value.pclGicpAttempted;
        result.pclGicpUsed = refinement.value.usedPclGicp;
        result.pclGicpFallbackUsed = refinement.value.usedPclGicpFallback;
        result.pclGicpFailed = refinement.value.pclGicpFailed;
        copyCandidateMetricsToResult(result, refinement.value);
        ++summary_.failedCount;
        if (refinement.value.pclGicpAttempted) {
            ++summary_.pclGicpCandidateCount;
        }
        if (refinement.value.usedPclGicp) {
            ++summary_.pclGicpCount;
        }
        if (refinement.value.usedPclGicpFallback) {
            ++summary_.pclGicpFallbackCount;
        }
        if (refinement.value.pclGicpFailed) {
            ++summary_.pclGicpFailedCount;
        }
        accumulatePclDecisionSummary(summary_, refinement.value.pclGicpDecision);
        summary_.lastIterationCount = result.iterationCount;
        summary_.lastCorrespondenceCount = result.correspondenceCount;
        summary_.lastResidual = result.residual;
        summary_.lastOverlap = result.overlap;
        summary_.lastConfidence = result.confidence;
        summary_.lastPoseUpdateTranslationMm = result.poseUpdateTranslationMm;
        summary_.lastPoseUpdateRotationRad = result.poseUpdateRotationRad;
        auto failure = TrackingResult<AlignmentResult>::failure(
            TrackingStatusCode::ComputeFailed,
            kModule,
            "ICP pose update exceeds frame-to-frame bounds and initial pose lacks geometry support");
        failure.value = result;
        recordDiagnostic(request, result);
        return failure;
    }

    result.status = TrackingStatusCode::Ok;
    result.pose = refinement.value.pose;
    result.poseValid = true;
    result.residual = refinement.value.residual;
    result.overlap = refinement.value.overlap;
    result.correspondenceCount = refinement.value.correspondenceCount;
    result.iterationCount = refinement.value.iterationCount;
    result.confidence = confidenceFor(request,
                                      refinement.value,
                                      options_.maxCorrespondenceDistanceMm);
    result.poseUpdateTranslationMm = static_cast<double>(
        poseUpdate.block<3, 1>(0, 3).norm());
    result.poseUpdateRotationRad = rotationAngleRad(poseUpdate.block<3, 3>(0, 0));
    result.stable = refinement.value.correspondenceCount >= options_.minCorrespondences;
    result.pointToPlaneUsed = refinement.value.usedPointToPlane;
    result.pointToPointFallbackUsed = refinement.value.usedPointToPointFallback;
    result.pclGicpAttempted = refinement.value.pclGicpAttempted;
    result.pclGicpUsed = refinement.value.usedPclGicp;
    result.pclGicpFallbackUsed = refinement.value.usedPclGicpFallback;
    result.pclGicpFailed = refinement.value.pclGicpFailed;
    copyCandidateMetricsToResult(result, refinement.value);

    if (refinement.value.evaluatedPointToPlane) {
        ++summary_.pointToPlaneCandidateCount;
    }
    if (refinement.value.usedPointToPlane) {
        ++summary_.pointToPlaneCount;
    }
    if (refinement.value.usedPointToPointFallback) {
        ++summary_.pointToPointFallbackCount;
    }
    if (refinement.value.pclGicpAttempted) {
        ++summary_.pclGicpCandidateCount;
    }
    if (refinement.value.usedPclGicp) {
        ++summary_.pclGicpCount;
    }
    if (refinement.value.usedPclGicpFallback) {
        ++summary_.pclGicpFallbackCount;
    }
    if (refinement.value.pclGicpFailed) {
        ++summary_.pclGicpFailedCount;
    }
    accumulatePclDecisionSummary(summary_, refinement.value.pclGicpDecision);
    ++summary_.refinedCount;
    summary_.lastIterationCount = result.iterationCount;
    summary_.lastCorrespondenceCount = result.correspondenceCount;
    summary_.lastResidual = result.residual;
    summary_.lastOverlap = result.overlap;
    summary_.lastConfidence = result.confidence;
    summary_.lastPoseUpdateTranslationMm = result.poseUpdateTranslationMm;
    summary_.lastPoseUpdateRotationRad = result.poseUpdateRotationRad;
    recordDiagnostic(request, result);
    return TrackingResult<AlignmentResult>::success(result);
}

const PriorPoseFineAlignerSummary& PriorPoseFineAligner::summary() const noexcept
{
    return summary_;
}

const std::vector<PriorPoseFineAlignerFrameDiagnostic>&
PriorPoseFineAligner::frameDiagnostics() const noexcept
{
    return frameDiagnostics_;
}

void PriorPoseFineAligner::reset() noexcept
{
    summary_ = {};
    frameDiagnostics_.clear();
}

} // namespace aidite::slam::tracking_v3
