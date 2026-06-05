#include "TrackingV3/Align/PriorPoseFineAligner.h"

#include "DataStructures/PointImage.h"
#include "Tracking/IcpBaseOnCam.h"
#include "Tracking/ParticleTrack.h"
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
#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace aidite::slam::tracking_v3 {
namespace {

constexpr const char* kModule = "PriorPoseFineAligner";

struct TensorPointLayout {
    std::size_t pointCount = 0;
    int channels = 0;
};

struct OrderedSurfaceAccess {
    const SurfaceTensor* positions = nullptr;
    const SurfaceTensor* normals = nullptr;
    const SurfaceTensor* validity = nullptr;
    int width = 0;
    int height = 0;
    int positionChannels = 0;
    int normalChannels = 0;
    int validityChannels = 0;
    SurfaceCameraModel camera{};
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
    bool legacyProjectiveAttempted = false;
    bool usedLegacyProjective = false;
    bool usedLegacyProjectiveFallback = false;
    bool legacyProjectiveFailed = false;
    bool legacyProjectiveCandidateValid = false;
    double legacyProjectiveCandidateResidual = 0.0;
    double legacyProjectiveCandidateOverlap = 0.0;
    int legacyProjectiveCandidateCorrespondenceCount = 0;
    double legacyProjectiveCandidateStepFromLastAcceptedTranslationMm = 0.0;
    double legacyProjectiveCandidateStepFromLastAcceptedRotationRad = 0.0;
    int legacyProjectiveFailureCode = 0;
    bool legacyIcpAttempted = false;
    bool usedLegacyIcp = false;
    bool legacyIcpFailed = false;
    bool legacyIcpCandidateValid = false;
    double legacyIcpCandidateResidual = 0.0;
    double legacyIcpCandidateOverlap = 0.0;
    int legacyIcpCandidateCorrespondenceCount = 0;
    int legacyIcpRetVal = 0;
    bool legacyIcpStable = false;
    double legacyIcpPoseUpdateTranslationMm = 0.0;
    double legacyIcpPoseUpdateRotationRad = 0.0;
    bool legacyParticleReferenceAttempted = false;
    bool usedLegacyParticleReference = false;
    bool legacyParticleReferenceFailed = false;
    double legacyParticleReferenceResidual = 0.0;
    double legacyParticleReferencePoseUpdateTranslationMm = 0.0;
    double legacyParticleReferencePoseUpdateRotationRad = 0.0;
    bool pclGicpAttempted = false;
    bool usedPclGicp = false;
    bool usedPclGicpRecovery = false;
    bool usedPclGicpFallback = false;
    bool pclGicpFailed = false;
    AlignmentCandidateDecision pclGicpDecision = AlignmentCandidateDecision::None;
    bool usedLargeUpdateRecovery = false;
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
    double pclGicpRecoveryStepFromLastAcceptedTranslationMm = 0.0;
    double pclGicpRecoveryStepFromLastAcceptedRotationRad = 0.0;
    double competingCandidateStepFromLastAcceptedTranslationMm = 0.0;
    double competingCandidateStepFromLastAcceptedRotationRad = 0.0;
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

TrackingResult<OrderedSurfaceAccess> buildOrderedSurfaceAccess(
    const SurfaceFrame& frame,
    bool requireCamera)
{
    OrderedSurfaceAccess access;
    auto positions = frame.storage().tensor(SurfaceAttributeKey::Positions);
    if (!positions || positions.value == nullptr ||
        positions.value->scalarType() != SurfaceScalarType::Float32 ||
        positions.value->rank() != 3 ||
        positions.value->dim(2) < 3 ||
        positions.value->data() == nullptr) {
        return TrackingResult<OrderedSurfaceAccess>::failure(
            TrackingStatusCode::InvalidInput,
            kModule,
            "ordered Float32 positions are required for projective alignment");
    }
    auto normals = frame.storage().tensor(SurfaceAttributeKey::Normals);
    if (!normals || normals.value == nullptr ||
        normals.value->scalarType() != SurfaceScalarType::Float32 ||
        normals.value->rank() != 3 ||
        normals.value->dim(0) != positions.value->dim(0) ||
        normals.value->dim(1) != positions.value->dim(1) ||
        normals.value->dim(2) < 3 ||
        normals.value->data() == nullptr) {
        return TrackingResult<OrderedSurfaceAccess>::failure(
            TrackingStatusCode::InvalidInput,
            kModule,
            "ordered Float32 normals are required for projective alignment");
    }

    access.positions = positions.value;
    access.normals = normals.value;
    access.height = static_cast<int>(positions.value->dim(0));
    access.width = static_cast<int>(positions.value->dim(1));
    access.positionChannels = static_cast<int>(positions.value->dim(2));
    access.normalChannels = static_cast<int>(normals.value->dim(2));
    access.camera = frame.camera();
    if (access.width <= 0 || access.height <= 0) {
        return TrackingResult<OrderedSurfaceAccess>::failure(
            TrackingStatusCode::InvalidInput,
            kModule,
            "ordered surface extent is empty for projective alignment");
    }
    if (requireCamera && (!access.camera.valid ||
                          std::abs(access.camera.fx) <= 1.0e-9 ||
                          std::abs(access.camera.fy) <= 1.0e-9)) {
        return TrackingResult<OrderedSurfaceAccess>::failure(
            TrackingStatusCode::InvalidInput,
            kModule,
            "valid camera intrinsics are required for projective alignment");
    }

    auto validity = frame.storage().tensor(SurfaceAttributeKey::Validity);
    if (validity && validity.value != nullptr &&
        validity.value->scalarType() == SurfaceScalarType::UInt8 &&
        validity.value->rank() == 3 &&
        validity.value->dim(0) == access.height &&
        validity.value->dim(1) == access.width &&
        validity.value->dim(2) >= 1 &&
        validity.value->data() != nullptr) {
        access.validity = validity.value;
        access.validityChannels = static_cast<int>(validity.value->dim(2));
    }

    return TrackingResult<OrderedSurfaceAccess>::success(access);
}

std::size_t orderedPointIndex(const OrderedSurfaceAccess& access,
                              int x,
                              int y) noexcept
{
    return static_cast<std::size_t>(y) * static_cast<std::size_t>(access.width) +
           static_cast<std::size_t>(x);
}

bool orderedValidityAt(const OrderedSurfaceAccess& access, int x, int y)
{
    if (x < 0 || y < 0 || x >= access.width || y >= access.height) {
        return false;
    }
    if (access.validity == nullptr || access.validity->data() == nullptr ||
        access.validityChannels <= 0) {
        return true;
    }
    const auto* values = static_cast<const unsigned char*>(access.validity->data());
    return values[orderedPointIndex(access, x, y) *
                  static_cast<std::size_t>(access.validityChannels)] != 0U;
}

Eigen::Vector3f orderedPointAt(const OrderedSurfaceAccess& access, int x, int y)
{
    const auto* values = static_cast<const float*>(access.positions->data());
    const std::size_t base =
        orderedPointIndex(access, x, y) *
        static_cast<std::size_t>(access.positionChannels);
    return Eigen::Vector3f(values[base], values[base + 1U], values[base + 2U]);
}

Eigen::Vector3f orderedNormalAt(const OrderedSurfaceAccess& access, int x, int y)
{
    const auto* values = static_cast<const float*>(access.normals->data());
    const std::size_t base =
        orderedPointIndex(access, x, y) *
        static_cast<std::size_t>(access.normalChannels);
    return Eigen::Vector3f(values[base], values[base + 1U], values[base + 2U]);
}

struct LegacyParticlePointImageBuild {
    PointImage pointImage;
    int validPointCount = 0;
};

struct LegacyParticleReferenceInitialization {
    Eigen::Matrix4f pose = Eigen::Matrix4f::Identity();
    bool poseValid = false;
    double residual = 0.0;
    double confidence = 0.0;
    int correspondenceCount = 0;
    double poseUpdateTranslationMm = 0.0;
    double poseUpdateRotationRad = 0.0;
};

CameraInParam cameraForLegacyParticle(const SurfaceFrame& frame)
{
    const SurfaceCameraModel& camera = frame.camera();
    return CameraInParam(camera.fx, camera.fy, camera.cx, camera.cy);
}

TrackingResult<LegacyParticlePointImageBuild> buildLegacyParticlePointImage(
    const SurfaceFrame& frame,
    const PriorPoseFineAlignerOptions& options)
{
    auto access = buildOrderedSurfaceAccess(frame, true);
    if (!access) {
        return TrackingResult<LegacyParticlePointImageBuild>::failure(
            access.code,
            kModule,
            access.error.reason,
            access.error.legacyCode);
    }

    LegacyParticlePointImageBuild output;
    output.pointImage.ini(access.value.width,
                          access.value.height,
                          cameraForLegacyParticle(frame),
                          std::max(options.legacyParticleReferenceSampleX, 1),
                          std::max(options.legacyParticleReferenceSampleY, 1),
                          options.legacyParticleReferenceLeftUpCoor);
    output.pointImage.enable_vFlag();
    output.pointImage.enable_vWeight();
    output.pointImage.enable_vNormal();
    output.pointImage.set_id(frame.frameId());

    for (int y = 0; y < access.value.height; ++y) {
        for (int x = 0; x < access.value.width; ++x) {
            if (!orderedValidityAt(access.value, x, y)) {
                continue;
            }
            const Eigen::Vector3f point = orderedPointAt(access.value, x, y);
            const Eigen::Vector3f normal = orderedNormalAt(access.value, x, y);
            if (!isFinitePoint(point) || !isFinitePoint(normal) ||
                std::abs(point.z()) < 1.0e-6F ||
                std::abs(normal.z()) < 1.0e-6F ||
                normal.squaredNorm() < 1.0e-8F) {
                continue;
            }

            const int pixelIndex = static_cast<int>(
                orderedPointIndex(access.value, x, y));
            output.pointImage.set_vCoord(pixelIndex, point);
            output.pointImage.set_vNrv(pixelIndex, normal);
            output.pointImage.set_vWeight(pixelIndex, 1.0F);
            ++output.validPointCount;
        }
    }

    if (output.validPointCount <= 0) {
        return TrackingResult<LegacyParticlePointImageBuild>::failure(
            TrackingStatusCode::InvalidInput,
            kModule,
            "legacy particle reference frame has no valid points");
    }

    return TrackingResult<LegacyParticlePointImageBuild>::success(
        std::move(output));
}

bool projectToOrderedPixel(const OrderedSurfaceAccess& reference,
                           const Eigen::Vector3f& referencePoint,
                           double& x,
                           double& y)
{
    if (!reference.camera.valid || std::abs(referencePoint.z()) <= 1.0e-6F) {
        return false;
    }
    x = reference.camera.fx * static_cast<double>(referencePoint.x()) /
            static_cast<double>(referencePoint.z()) +
        reference.camera.cx;
    y = reference.camera.fy * static_cast<double>(referencePoint.y()) /
            static_cast<double>(referencePoint.z()) +
        reference.camera.cy;
    return std::isfinite(x) && std::isfinite(y) &&
           x >= 0.0 && y >= 0.0 &&
           x < static_cast<double>(reference.width) &&
           y < static_cast<double>(reference.height);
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

Eigen::Vector3f transformNormal(const Eigen::Matrix4f& pose, const Eigen::Vector3f& normal)
{
    Eigen::Vector3f transformed = pose.block<3, 3>(0, 0) * normal;
    const float norm = transformed.norm();
    if (norm > 1.0e-8F) {
        transformed /= norm;
    }
    return transformed;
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

struct PointToPlaneNormalization {
    Eigen::Vector3d focus = Eigen::Vector3d::Zero();
    double scaleInver = 1.0;
    double scale = 1.0;
    bool valid = false;
};

PointToPlaneNormalization computePointToPlaneNormalization(
    const std::vector<IcpCorrespondence>& correspondences)
{
    PointToPlaneNormalization normalization;
    int count = 0;
    for (const auto& correspondence : correspondences) {
        if (!correspondence.normalAvailable ||
            !isFinitePoint(correspondence.sourceMapPoint) ||
            !isFinitePoint(correspondence.targetMapPoint)) {
            continue;
        }
        normalization.focus += correspondence.targetMapPoint.cast<double>();
        ++count;
    }
    if (count <= 0) {
        return normalization;
    }

    normalization.focus /= static_cast<double>(count);
    double averageRadius = 0.0;
    for (const auto& correspondence : correspondences) {
        if (!correspondence.normalAvailable ||
            !isFinitePoint(correspondence.targetMapPoint)) {
            continue;
        }
        averageRadius +=
            (correspondence.targetMapPoint.cast<double>() -
             normalization.focus).norm();
    }
    averageRadius /= static_cast<double>(count);
    if (!std::isfinite(averageRadius) || averageRadius <= 1.0e-9) {
        return normalization;
    }

    normalization.scaleInver = averageRadius;
    normalization.scale = 1.0 / averageRadius;
    normalization.valid = true;
    return normalization;
}

TrackingResult<Eigen::Matrix4f> estimatePointToPlaneDelta(
    const std::vector<IcpCorrespondence>& correspondences,
    int minCorrespondences)
{
    Eigen::Matrix<double, 6, 6> lhs = Eigen::Matrix<double, 6, 6>::Zero();
    Eigen::Matrix<double, 6, 1> rhs = Eigen::Matrix<double, 6, 1>::Zero();
    int normalCount = 0;
    const PointToPlaneNormalization normalization =
        computePointToPlaneNormalization(correspondences);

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

        Eigen::Vector3d source = correspondence.sourceMapPoint.cast<double>();
        Eigen::Vector3d target = correspondence.targetMapPoint.cast<double>();
        if (normalization.valid) {
            source = (source - normalization.focus) * normalization.scale;
            target = (target - normalization.focus) * normalization.scale;
        }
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
    const Eigen::Matrix3d rotation =
        rotationFromSmallAngle(update.template segment<3>(0));
    Eigen::Vector3d translation = update.template segment<3>(3);
    if (normalization.valid) {
        translation = normalization.scaleInver * translation +
                      normalization.focus - rotation * normalization.focus;
    }
    delta.block<3, 3>(0, 0) = rotation.cast<float>();
    delta.block<3, 1>(0, 3) = translation.cast<float>();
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

double rmsPlaneResidual(const std::vector<IcpCorrespondence>& correspondences,
                        const Eigen::Matrix4f& delta)
{
    double squaredSum = 0.0;
    int residualCount = 0;
    for (const auto& correspondence : correspondences) {
        if (!correspondence.normalAvailable) {
            continue;
        }
        Eigen::Vector3f normal = correspondence.targetNormal;
        const float normalNorm = normal.norm();
        if (normalNorm <= 1.0e-6F || !isFinitePoint(normal)) {
            continue;
        }
        normal /= normalNorm;
        const Eigen::Vector3f transformed =
            transformPoint(delta, correspondence.sourceMapPoint);
        const double residual = static_cast<double>(
            normal.dot(transformed - correspondence.targetMapPoint));
        squaredSum += residual * residual;
        ++residualCount;
    }
    if (residualCount == 0) {
        return rmsResidual(correspondences, delta);
    }
    return std::sqrt(squaredSum / static_cast<double>(residualCount));
}

double rotationAngleRad(const Eigen::Matrix3f& rotation);

void syncLegacyProjectiveCandidateMetrics(IcpRefinement& refinement,
                                          bool candidateValid)
{
    refinement.legacyProjectiveCandidateValid = candidateValid;
    refinement.legacyProjectiveCandidateResidual = refinement.residual;
    refinement.legacyProjectiveCandidateOverlap = refinement.overlap;
    refinement.legacyProjectiveCandidateCorrespondenceCount =
        refinement.correspondenceCount;
}

void copyLegacyProjectiveCandidateMetrics(IcpRefinement& target,
                                          const IcpRefinement& source)
{
    target.legacyProjectiveCandidateValid =
        source.legacyProjectiveCandidateValid;
    target.legacyProjectiveCandidateResidual =
        source.legacyProjectiveCandidateResidual;
    target.legacyProjectiveCandidateOverlap =
        source.legacyProjectiveCandidateOverlap;
    target.legacyProjectiveCandidateCorrespondenceCount =
        source.legacyProjectiveCandidateCorrespondenceCount;
    target.legacyProjectiveCandidateStepFromLastAcceptedTranslationMm =
        source.legacyProjectiveCandidateStepFromLastAcceptedTranslationMm;
    target.legacyProjectiveCandidateStepFromLastAcceptedRotationRad =
        source.legacyProjectiveCandidateStepFromLastAcceptedRotationRad;
    target.legacyProjectiveFailureCode = source.legacyProjectiveFailureCode;
}

struct OrderedProjectiveReferenceContext {
    const SurfaceFrame* frame = nullptr;
    Eigen::Matrix4f pose = Eigen::Matrix4f::Identity();
    bool poseValid = false;
};

OrderedProjectiveReferenceContext selectOrderedProjectiveReference(
    const AlignmentRequest& request)
{
    OrderedProjectiveReferenceContext context;
    if (request.reference.orderedReferenceFrame != nullptr &&
        request.reference.orderedReferencePoseValid) {
        context.frame = request.reference.orderedReferenceFrame;
        context.pose = request.reference.orderedReferencePose;
        context.poseValid = true;
        return context;
    }

    return context;
}

std::vector<IcpCorrespondence> collectOrderedProjectiveCorrespondences(
    const OrderedSurfaceAccess& current,
    const OrderedSurfaceAccess& reference,
    const Eigen::Matrix4f& currentToReference,
    const PriorPoseFineAlignerOptions& options,
    int& sampledCount)
{
    sampledCount = 0;
    std::vector<IcpCorrespondence> correspondences;
    const int stride = std::max(options.legacyProjectiveStridePx, 1);
    const int radius = std::max(options.legacyProjectiveSearchRadiusPx, 0);
    const double maxDistance = std::max(options.legacyProjectiveMaxCorrespondenceDistanceMm,
                                        1.0e-6);
    const double maxSquaredDistance = maxDistance * maxDistance;

    correspondences.reserve(static_cast<std::size_t>(
        (current.width / stride + 1) * (current.height / stride + 1)));

    for (int y = 0; y < current.height; y += stride) {
        for (int x = 0; x < current.width; x += stride) {
            if (!orderedValidityAt(current, x, y)) {
                continue;
            }
            const Eigen::Vector3f sourcePoint = orderedPointAt(current, x, y);
            const Eigen::Vector3f sourceNormal = orderedNormalAt(current, x, y);
            if (!isFinitePoint(sourcePoint) || !isFinitePoint(sourceNormal)) {
                continue;
            }
            ++sampledCount;

            const Eigen::Vector3f sourceInReference =
                transformPoint(currentToReference, sourcePoint);
            const Eigen::Vector3f normalInReference =
                transformNormal(currentToReference, sourceNormal);
            if (!isFinitePoint(sourceInReference) || !isFinitePoint(normalInReference)) {
                continue;
            }

            double projectedX = 0.0;
            double projectedY = 0.0;
            if (!projectToOrderedPixel(reference,
                                       sourceInReference,
                                       projectedX,
                                       projectedY)) {
                continue;
            }

            const int centerX = static_cast<int>(std::lround(projectedX));
            const int centerY = static_cast<int>(std::lround(projectedY));
            bool found = false;
            IcpCorrespondence best;
            double bestScore = std::numeric_limits<double>::max();
            for (int dy = -radius; dy <= radius; ++dy) {
                for (int dx = -radius; dx <= radius; ++dx) {
                    const int refX = centerX + dx;
                    const int refY = centerY + dy;
                    if (!orderedValidityAt(reference, refX, refY)) {
                        continue;
                    }
                    const Eigen::Vector3f targetPoint =
                        orderedPointAt(reference, refX, refY);
                    Eigen::Vector3f targetNormal =
                        orderedNormalAt(reference, refX, refY);
                    if (!isFinitePoint(targetPoint) || !isFinitePoint(targetNormal)) {
                        continue;
                    }
                    const float targetNormalNorm = targetNormal.norm();
                    if (targetNormalNorm <= 1.0e-6F) {
                        continue;
                    }
                    targetNormal /= targetNormalNorm;
                    if (options.legacyProjectiveMinNormalDot > -1.0 &&
                        normalInReference.dot(targetNormal) <
                            static_cast<float>(options.legacyProjectiveMinNormalDot)) {
                        continue;
                    }

                    const Eigen::Vector3f residualVector =
                        sourceInReference - targetPoint;
                    const double squaredDistance =
                        static_cast<double>(residualVector.squaredNorm());
                    if (squaredDistance > maxSquaredDistance) {
                        continue;
                    }
                    const double planeResidual =
                        static_cast<double>(targetNormal.dot(residualVector));
                    const double score = std::abs(planeResidual) +
                                         0.05 * std::sqrt(squaredDistance);
                    if (score >= bestScore) {
                        continue;
                    }

                    IcpCorrespondence candidate;
                    candidate.sourceMapPoint = sourceInReference;
                    candidate.targetMapPoint = targetPoint;
                    candidate.targetNormal = targetNormal;
                    candidate.normalAvailable = true;
                    candidate.squaredResidual = squaredDistance;
                    candidate.planeResidual = planeResidual;
                    best = candidate;
                    bestScore = score;
                    found = true;
                }
            }
            if (found) {
                correspondences.push_back(best);
            }
        }
    }

    return correspondences;
}

TrackingResult<IcpRefinement> refinePoseWithOrderedProjectiveGuide(
    const AlignmentRequest& request,
    const PriorPoseFineAlignerOptions& options)
{
    IcpRefinement refinement;
    refinement.pose = request.initialPose;
    refinement.legacyProjectiveAttempted = true;

    const OrderedProjectiveReferenceContext referenceContext =
        selectOrderedProjectiveReference(request);
    if (!options.enableLegacyProjectiveGuideAlignment ||
        !referenceContext.poseValid ||
        referenceContext.frame == nullptr ||
        request.frame == nullptr) {
        refinement.legacyProjectiveFailed = true;
        refinement.legacyProjectiveFailureCode = 1;
        auto failure = TrackingResult<IcpRefinement>::failure(
            TrackingStatusCode::InvalidInput,
            kModule,
            "ordered projective guide alignment requires current and selected reference frames");
        failure.value = refinement;
        return failure;
    }

    auto currentAccess = buildOrderedSurfaceAccess(*request.frame, true);
    auto referenceAccess = buildOrderedSurfaceAccess(*referenceContext.frame, true);
    if (!currentAccess || !referenceAccess) {
        refinement.legacyProjectiveFailed = true;
        refinement.legacyProjectiveFailureCode = currentAccess ? 3 : 2;
        auto failure = TrackingResult<IcpRefinement>::failure(
            TrackingStatusCode::InvalidInput,
            kModule,
            currentAccess ? referenceAccess.error.reason : currentAccess.error.reason);
        failure.value = refinement;
        return failure;
    }
    if (currentAccess.value.width != referenceAccess.value.width ||
        currentAccess.value.height != referenceAccess.value.height) {
        refinement.legacyProjectiveFailed = true;
        refinement.legacyProjectiveFailureCode = 4;
        auto failure = TrackingResult<IcpRefinement>::failure(
            TrackingStatusCode::InvalidInput,
            kModule,
            "ordered projective guide alignment requires matching image extents");
        failure.value = refinement;
        return failure;
    }

    Eigen::Matrix4f currentToReference =
        referenceContext.pose.inverse() * request.initialPose;

    for (int iteration = 0;
         iteration < std::max(options.maxIterations, 1);
         ++iteration) {
        int sampledCount = 0;
        std::vector<IcpCorrespondence> correspondences =
            collectOrderedProjectiveCorrespondences(currentAccess.value,
                                                   referenceAccess.value,
                                                   currentToReference,
                                                   options,
                                                   sampledCount);
        if (correspondences.size() <
            static_cast<std::size_t>(options.legacyProjectiveMinCorrespondences)) {
            refinement.legacyProjectiveFailed = true;
            refinement.legacyProjectiveFailureCode = 5;
            refinement.correspondenceCount = static_cast<int>(correspondences.size());
            refinement.overlap = sampledCount > 0
                ? static_cast<double>(correspondences.size()) /
                      static_cast<double>(sampledCount)
                : 0.0;
            refinement.iterationCount = iteration;
            syncLegacyProjectiveCandidateMetrics(refinement, false);
            auto failure = TrackingResult<IcpRefinement>::failure(
                TrackingStatusCode::ComputeFailed,
                kModule,
                "ordered projective guide alignment found too few correspondences");
            failure.value = refinement;
            return failure;
        }

        std::vector<IcpCorrespondence> trimmed =
            trimCorrespondences(correspondences,
                                options.trimResidualPercentile,
                                options.legacyProjectiveMinCorrespondences,
                                true);
        refinement.correspondenceCount = static_cast<int>(trimmed.size());
        refinement.overlap = sampledCount > 0
            ? static_cast<double>(trimmed.size()) / static_cast<double>(sampledCount)
            : 0.0;
        refinement.residual = rmsPlaneResidual(trimmed, Eigen::Matrix4f::Identity());
        syncLegacyProjectiveCandidateMetrics(refinement, false);
        auto delta =
            estimatePointToPlaneDelta(trimmed,
                                      options.legacyProjectiveMinCorrespondences);
        bool usedPointToPointFallback = false;
        if (!delta && options.legacyProjectiveFallbackToPointToPoint) {
            trimmed = trimCorrespondences(correspondences,
                                          options.trimResidualPercentile,
                                          options.legacyProjectiveMinCorrespondences,
                                          false);
            delta = estimateRigidDelta(trimmed);
            usedPointToPointFallback = static_cast<bool>(delta);
        }
        if (!delta) {
            refinement.legacyProjectiveFailed = true;
            refinement.legacyProjectiveFailureCode = 6;
            syncLegacyProjectiveCandidateMetrics(refinement, false);
            auto failure = TrackingResult<IcpRefinement>::failure(
                delta.code,
                kModule,
                delta.error.reason);
            failure.value = refinement;
            return failure;
        }

        currentToReference = delta.value * currentToReference;
        refinement.pose = referenceContext.pose * currentToReference;
        refinement.residual = usedPointToPointFallback
            ? rmsResidual(trimmed, delta.value)
            : rmsPlaneResidual(trimmed, delta.value);
        refinement.correspondenceCount = static_cast<int>(trimmed.size());
        refinement.overlap = sampledCount > 0
            ? static_cast<double>(trimmed.size()) / static_cast<double>(sampledCount)
            : 0.0;
        refinement.iterationCount = iteration + 1;
        refinement.evaluatedPointToPlane = true;
        refinement.usedPointToPlane =
            refinement.usedPointToPlane || !usedPointToPointFallback;
        refinement.usedPointToPointFallback =
            refinement.usedPointToPointFallback || usedPointToPointFallback;
        refinement.usedLegacyProjective = true;
        refinement.legacyProjectiveFailureCode = 0;
        refinement.usedLegacyProjectiveFallback =
            refinement.usedLegacyProjectiveFallback || usedPointToPointFallback;
        syncLegacyProjectiveCandidateMetrics(refinement, true);

        const double translationNorm =
            static_cast<double>(delta.value.block<3, 1>(0, 3).norm());
        const double rotationNorm =
            rotationAngleRad(delta.value.block<3, 3>(0, 0));
        if (translationNorm <= options.convergenceTranslationMm &&
            rotationNorm <= options.convergenceRotationRad) {
            refinement.converged = true;
            break;
        }
    }

    if (refinement.correspondenceCount <
            options.legacyProjectiveMinCorrespondences ||
        refinement.overlap < options.legacyProjectiveMinOverlap ||
        refinement.residual > options.legacyProjectiveMaxResidualMm) {
        refinement.legacyProjectiveFailed = true;
        refinement.legacyProjectiveFailureCode = 7;
        syncLegacyProjectiveCandidateMetrics(refinement, false);
        auto failure = TrackingResult<IcpRefinement>::failure(
            TrackingStatusCode::ComputeFailed,
            kModule,
            "ordered projective guide alignment failed quality gates");
        failure.value = refinement;
        return failure;
    }

    return TrackingResult<IcpRefinement>::success(refinement);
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

PoseUpdateMetrics poseStepMetrics(const Eigen::Matrix4f& from,
                                  const Eigen::Matrix4f& to)
{
    PoseUpdateMetrics metrics;
    metrics.translationMm =
        static_cast<double>((to.block<3, 1>(0, 3) - from.block<3, 1>(0, 3)).norm());
    const Eigen::Matrix3f delta =
        to.block<3, 3>(0, 0) * from.block<3, 3>(0, 0).transpose();
    metrics.rotationRad = rotationAngleRad(delta);
    return metrics;
}

bool poseMetricExceedsGate(double value, double maxValue) noexcept
{
    return maxValue > 0.0 && value > maxValue;
}

int lastAcceptedFrameIdFor(const AlignmentRequest& request)
{
    if (request.lastAcceptedFrameId >= 0) {
        return request.lastAcceptedFrameId;
    }
    return request.lastAcceptedFrame != nullptr
        ? request.lastAcceptedFrame->frameId()
        : -1;
}

struct CandidateStepGate {
    bool evaluated = false;
    bool exceeded = false;
    int frameGap = 0;
    PoseUpdateMetrics step{};
};

CandidateStepGate candidateLocalStepGate(
    const AlignmentRequest& request,
    const Eigen::Matrix4f& pose,
    const PriorPoseFineAlignerOptions& options)
{
    CandidateStepGate gate;
    if (!request.lastAcceptedPoseValid) {
        return gate;
    }
    if (options.legacyProjectiveMaxStepFromLastAcceptedTranslationMm <= 0.0 &&
        options.legacyProjectiveMaxStepFromLastAcceptedRotationRad <= 0.0) {
        return gate;
    }

    const int lastAcceptedFrameId = lastAcceptedFrameIdFor(request);
    const int frameGap =
        lastAcceptedFrameId >= 0 ? request.frameId - lastAcceptedFrameId : 1;
    gate.frameGap = frameGap;
    if (frameGap < 0) {
        gate.evaluated = true;
        gate.exceeded = true;
        return gate;
    }
    const double gapScale = static_cast<double>(std::max(frameGap, 1));
    gate.evaluated = true;
    gate.step = poseStepMetrics(request.lastAcceptedPose, pose);
    gate.exceeded =
        poseMetricExceedsGate(
            gate.step.translationMm,
            options.legacyProjectiveMaxStepFromLastAcceptedTranslationMm *
                gapScale) ||
        poseMetricExceedsGate(
            gate.step.rotationRad,
            options.legacyProjectiveMaxStepFromLastAcceptedRotationRad *
                gapScale);
    return gate;
}

bool projectiveStepGateMustReject(
    const CandidateStepGate& gate,
    const PriorPoseFineAlignerOptions& options) noexcept
{
    if (!gate.evaluated || !gate.exceeded) {
        return false;
    }
    if (gate.frameGap < 0) {
        return true;
    }
    return options.legacyProjectiveMaxStepFromLastAcceptedFrameGap > 0 &&
           gate.frameGap >
               options.legacyProjectiveMaxStepFromLastAcceptedFrameGap;
}

PoseUpdateMetrics candidateStepMetrics(const AlignmentRequest& request,
                                       const Eigen::Matrix4f& pose)
{
    if (request.lastAcceptedPoseValid) {
        return poseStepMetrics(request.lastAcceptedPose, pose);
    }
    if (request.initialPoseValid) {
        return poseUpdateMetricsFromInitial(pose, request.initialPose);
    }
    return {};
}

PoseUpdateMetrics candidateStepFromLastAccepted(
    const AlignmentRequest& request,
    const Eigen::Matrix4f& pose)
{
    if (!request.lastAcceptedPoseValid) {
        return {};
    }
    return poseStepMetrics(request.lastAcceptedPose, pose);
}

void annotateLegacyProjectiveCandidateStep(IcpRefinement& refinement,
                                           const AlignmentRequest& request)
{
    const PoseUpdateMetrics step =
        candidateStepFromLastAccepted(request, refinement.pose);
    refinement.legacyProjectiveCandidateStepFromLastAcceptedTranslationMm =
        step.translationMm;
    refinement.legacyProjectiveCandidateStepFromLastAcceptedRotationRad =
        step.rotationRad;
}

void annotateCompetingCandidateStep(IcpRefinement& refinement,
                                    const AlignmentRequest& request)
{
    const PoseUpdateMetrics step =
        candidateStepFromLastAccepted(request, refinement.pose);
    refinement.competingCandidateStepFromLastAcceptedTranslationMm =
        step.translationMm;
    refinement.competingCandidateStepFromLastAcceptedRotationRad =
        step.rotationRad;
}

double alignmentCandidateScore(const IcpRefinement& refinement,
                               const AlignmentRequest& request)
{
    const PoseUpdateMetrics step = candidateStepMetrics(request, refinement.pose);
    return refinement.residual +
           0.05 * step.translationMm +
           2.0 * step.rotationRad;
}

bool projectiveHasClearEvidenceWin(
    const IcpRefinement& projectiveRefinement,
    const IcpRefinement& competing,
    const PriorPoseFineAlignerOptions& options,
    const PoseUpdateMetrics& projectiveStep,
    const PoseUpdateMetrics& competingStep)
{
    const int minProjectiveCorrespondences =
        std::max(options.legacyProjectiveMinCorrespondences, 1);
    const bool projectiveQualityOk =
        projectiveRefinement.residual <=
            options.legacyProjectiveMaxResidualMm &&
        projectiveRefinement.overlap >= options.legacyProjectiveMinOverlap &&
        projectiveRefinement.correspondenceCount >= minProjectiveCorrespondences;
    if (!projectiveQualityOk || competing.correspondenceCount <= 0) {
        return false;
    }

    const bool residualWin =
        projectiveRefinement.residual <= competing.residual * 0.90;
    const bool correspondenceWin =
        projectiveRefinement.correspondenceCount >=
            std::max(minProjectiveCorrespondences,
                     competing.correspondenceCount * 4) &&
        projectiveRefinement.correspondenceCount - competing.correspondenceCount >=
            1000;
    const bool stepComparable =
        projectiveStep.translationMm <= competingStep.translationMm + 1.5 &&
        projectiveStep.rotationRad <= competingStep.rotationRad + 0.035;
    return residualWin && correspondenceWin && stepComparable;
}

bool shouldAdoptLegacyProjectiveCandidate(
    const IcpRefinement& projectiveRefinement,
    const TrackingResult<IcpRefinement>& competingRefinement,
    const AlignmentRequest& request,
    const PriorPoseFineAlignerOptions& options)
{
    if (!projectiveRefinement.usedLegacyProjective) {
        return false;
    }
    const CandidateStepGate projectiveGate =
        candidateLocalStepGate(request, projectiveRefinement.pose, options);
    if (projectiveStepGateMustReject(projectiveGate, options)) {
        return false;
    }
    if (!competingRefinement) {
        return true;
    }

    const IcpRefinement& competing = competingRefinement.value;
    const CandidateStepGate competingGate =
        candidateLocalStepGate(request, competing.pose, options);
    if (projectiveGate.evaluated && competingGate.evaluated) {
        if (!projectiveGate.exceeded && competingGate.exceeded) {
            return true;
        }
    }
    const PoseUpdateMetrics projectiveStep =
        candidateStepMetrics(request, projectiveRefinement.pose);
    const PoseUpdateMetrics competingStep =
        candidateStepMetrics(request, competing.pose);
    if (projectiveHasClearEvidenceWin(projectiveRefinement,
                                      competing,
                                      options,
                                      projectiveStep,
                                      competingStep)) {
        return true;
    }

    const double projectiveScore =
        alignmentCandidateScore(projectiveRefinement, request);
    const double competingScore =
        alignmentCandidateScore(competing, request);
    if (projectiveScore <= competingScore) {
        return true;
    }

    const bool projectiveResidualClearWin =
        projectiveRefinement.residual <= competing.residual * 0.75;
    const bool projectiveStepComparable =
        projectiveStep.translationMm <= competingStep.translationMm + 1.5 &&
        projectiveStep.rotationRad <= competingStep.rotationRad + 0.035;
    return projectiveResidualClearWin && projectiveStepComparable;
}

bool legacyProjectiveNeedsArbitration(
    const IcpRefinement& refinement,
    const AlignmentRequest& request,
    const PriorPoseFineAlignerOptions& options)
{
    if (!refinement.usedLegacyProjective) {
        return false;
    }

    const bool stepGateEnabled =
        request.lastAcceptedPoseValid &&
        options.legacyProjectiveMaxStepFromLastAcceptedFrameGap > 0 &&
        (options.legacyProjectiveMaxStepFromLastAcceptedTranslationMm > 0.0 ||
         options.legacyProjectiveMaxStepFromLastAcceptedRotationRad > 0.0);
    if (stepGateEnabled) {
        const int lastAcceptedFrameId = lastAcceptedFrameIdFor(request);
        const int frameGap =
            lastAcceptedFrameId >= 0 ? request.frameId - lastAcceptedFrameId : 1;
        if (frameGap < 0 ||
            frameGap > options.legacyProjectiveMaxStepFromLastAcceptedFrameGap) {
            return true;
        }

        const double gapScale = static_cast<double>(std::max(frameGap, 1));
        const PoseUpdateMetrics step =
            poseStepMetrics(request.lastAcceptedPose, refinement.pose);
        return poseMetricExceedsGate(
                   step.translationMm,
                   options.legacyProjectiveMaxStepFromLastAcceptedTranslationMm *
                       gapScale) ||
               poseMetricExceedsGate(
                   step.rotationRad,
                   options.legacyProjectiveMaxStepFromLastAcceptedRotationRad *
                       gapScale);
    }

    if (request.initialPoseValid &&
        (options.legacyProjectiveMaxPoseUpdateTranslationMm > 0.0 ||
         options.legacyProjectiveMaxPoseUpdateRotationRad > 0.0)) {
        const PoseUpdateMetrics update =
            poseUpdateMetricsFromInitial(refinement.pose, request.initialPose);
        return poseMetricExceedsGate(
                   update.translationMm,
                   options.legacyProjectiveMaxPoseUpdateTranslationMm) ||
               poseMetricExceedsGate(
                   update.rotationRad,
                   options.legacyProjectiveMaxPoseUpdateRotationRad);
    }

    return false;
}

void markLegacyProjectiveArbitrationRejected(IcpRefinement& refinement)
{
    refinement.legacyProjectiveAttempted = true;
    refinement.legacyProjectiveFailed = true;
    refinement.usedLegacyProjective = false;
    refinement.legacyProjectiveFailureCode = 10;
}

void copyInternalCandidateMetrics(IcpRefinement& target,
                                  const IcpRefinement& source)
{
    target.internalIcpValid = source.internalIcpValid;
    target.internalIcpResidual = source.internalIcpResidual;
    target.internalIcpOverlap = source.internalIcpOverlap;
    target.internalIcpCorrespondenceCount =
        source.internalIcpCorrespondenceCount;
    target.internalIcpPoseUpdateTranslationMm =
        source.internalIcpPoseUpdateTranslationMm;
    target.internalIcpPoseUpdateRotationRad =
        source.internalIcpPoseUpdateRotationRad;
}

void copyPclCandidateMetrics(IcpRefinement& target,
                             const IcpRefinement& source)
{
    target.pclGicpAttempted = source.pclGicpAttempted;
    target.pclGicpFailed = source.pclGicpFailed;
    target.pclGicpDecision = source.pclGicpDecision;
    target.pclGicpCandidateValid = source.pclGicpCandidateValid;
    target.pclGicpCandidateResidual = source.pclGicpCandidateResidual;
    target.pclGicpCandidateOverlap = source.pclGicpCandidateOverlap;
    target.pclGicpCandidateCorrespondenceCount =
        source.pclGicpCandidateCorrespondenceCount;
    target.pclGicpCandidatePoseUpdateTranslationMm =
        source.pclGicpCandidatePoseUpdateTranslationMm;
    target.pclGicpCandidatePoseUpdateRotationRad =
        source.pclGicpCandidatePoseUpdateRotationRad;
    target.pclGicpResidualRatio = source.pclGicpResidualRatio;
    target.pclGicpExtraPoseUpdateTranslationMm =
        source.pclGicpExtraPoseUpdateTranslationMm;
    target.pclGicpExtraPoseUpdateRotationRad =
        source.pclGicpExtraPoseUpdateRotationRad;
    target.pclGicpRecoveryStepFromLastAcceptedTranslationMm =
        source.pclGicpRecoveryStepFromLastAcceptedTranslationMm;
    target.pclGicpRecoveryStepFromLastAcceptedRotationRad =
        source.pclGicpRecoveryStepFromLastAcceptedRotationRad;
}

void copyCompetingCandidateMetrics(IcpRefinement& target,
                                   const TrackingResult<IcpRefinement>& source)
{
    if (!source) {
        return;
    }
    copyInternalCandidateMetrics(target, source.value);
    copyPclCandidateMetrics(target, source.value);
    target.competingCandidateStepFromLastAcceptedTranslationMm =
        source.value.competingCandidateStepFromLastAcceptedTranslationMm;
    target.competingCandidateStepFromLastAcceptedRotationRad =
        source.value.competingCandidateStepFromLastAcceptedRotationRad;
}

RigidMatrix rigidFromEigen(const Eigen::Matrix4f& pose)
{
    RigidMatrix rt;
    rt.set_rotation(pose.block<3, 3>(0, 0).cast<double>());
    rt.set_translation(pose.block<3, 1>(0, 3).cast<double>());
    return rt;
}

std::unique_ptr<IcpBaseOnCam> makeLegacyIcpReferenceAligner(
    const PriorPoseFineAlignerOptions& options)
{
    const int codeNum =
        static_cast<int>(std::max(1U, std::thread::hardware_concurrency() / 2U));
    return std::make_unique<IcpBaseOnCam>(
        std::max(options.legacyIcpIterations, 1),
        std::max(options.legacyIcpFixedIterations, 0),
        options.legacyIcpDistanceMm,
        options.legacyIcpResidualThresholdMm,
        options.legacyIcpRataRay,
        std::string{},
        options.legacyIcpCorrDeleteRatio,
        std::max(codeNum, 1),
        options.legacyIcpResidualThresholdMaxMm,
        options.legacyIcpRataRayMax);
}

std::unique_ptr<ParticleTrack> makeLegacyParticleReferenceTrack(
    const PriorPoseFineAlignerOptions& options)
{
    const int codeNum = options.legacyParticleReferenceCodeNum > 0
        ? options.legacyParticleReferenceCodeNum
        : static_cast<int>(std::max(1U, std::thread::hardware_concurrency()));
    return std::make_unique<ParticleTrack>(
        options.legacyParticleReferenceInterDistanceMm,
        std::max(options.legacyParticleReferenceInterNum, 1),
        std::string{},
        std::max(options.legacyParticleReferencePointSampleCount, 1),
        Eigen::Vector3i(7, 7, 3),
        Eigen::Vector3f(2.0F, 2.0F, 0.1F),
        options.legacyParticleReferenceCorrRatio,
        options.legacyParticleReferenceCorrDeleteRatio,
        codeNum,
        false);
}

TrackingResult<LegacyParticleReferenceInitialization>
estimateLegacyParticleReferenceInitialization(
    const AlignmentRequest& request,
    const OrderedProjectiveReferenceContext& referenceContext,
    const PriorPoseFineAlignerOptions& options,
    ParticleTrack& particleTrack)
{
    LegacyParticleReferenceInitialization initialization;
    if (!options.enableLegacyParticleReferenceInitialization ||
        request.frame == nullptr ||
        referenceContext.frame == nullptr ||
        !referenceContext.poseValid ||
        !request.initialPoseValid) {
        auto failure =
            TrackingResult<LegacyParticleReferenceInitialization>::failure(
                TrackingStatusCode::InvalidInput,
                kModule,
                "legacy particle reference initialization requires current, reference, and initial poses");
        failure.value = initialization;
        return failure;
    }

    auto fixedPointImage = buildLegacyParticlePointImage(*referenceContext.frame,
                                                         options);
    if (!fixedPointImage) {
        auto failure =
            TrackingResult<LegacyParticleReferenceInitialization>::failure(
                fixedPointImage.code,
                kModule,
                fixedPointImage.error.reason,
                fixedPointImage.error.legacyCode);
        failure.value = initialization;
        return failure;
    }
    auto movingPointImage = buildLegacyParticlePointImage(*request.frame,
                                                          options);
    if (!movingPointImage) {
        auto failure =
            TrackingResult<LegacyParticleReferenceInitialization>::failure(
                movingPointImage.code,
                kModule,
                movingPointImage.error.reason,
                movingPointImage.error.legacyCode);
        failure.value = initialization;
        return failure;
    }

    RigidMatrix currentToReferenceRt;
    currentToReferenceRt.set_identity();
    particleTrack.partical_track_teeth(fixedPointImage.value.pointImage,
                                       movingPointImage.value.pointImage,
                                       currentToReferenceRt,
                                       request.frameId);

    const Eigen::Matrix4f currentToReference =
        currentToReferenceRt.matrixf();
    const double residual =
        static_cast<double>(particleTrack.get_the_min_residual());
    if (!std::isfinite(residual) ||
        (residual <= 0.0 &&
         currentToReference.isApprox(Eigen::Matrix4f::Identity(), 1.0e-6F))) {
        auto failure =
            TrackingResult<LegacyParticleReferenceInitialization>::failure(
                TrackingStatusCode::ComputeFailed,
                kModule,
                "legacy particle reference initialization did not produce a valid pose");
        failure.value = initialization;
        return failure;
    }
    if (residual > options.legacyParticleReferenceMaxResidualMm) {
        initialization.residual = residual;
        auto failure =
            TrackingResult<LegacyParticleReferenceInitialization>::failure(
                TrackingStatusCode::ComputeFailed,
                kModule,
                "legacy particle reference initialization residual exceeds gate");
        failure.value = initialization;
        return failure;
    }

    initialization.pose = referenceContext.pose * currentToReference;
    initialization.poseValid = true;
    initialization.residual = residual;
    initialization.correspondenceCount =
        std::min(fixedPointImage.value.validPointCount,
                 movingPointImage.value.validPointCount);
    const PoseUpdateMetrics update =
        poseUpdateMetricsFromInitial(initialization.pose, request.initialPose);
    initialization.poseUpdateTranslationMm = update.translationMm;
    initialization.poseUpdateRotationRad = update.rotationRad;
    if (update.translationMm >
            options.legacyParticleReferenceMaxPoseUpdateTranslationMm ||
        update.rotationRad >
            options.legacyParticleReferenceMaxPoseUpdateRotationRad) {
        auto failure =
            TrackingResult<LegacyParticleReferenceInitialization>::failure(
                TrackingStatusCode::ComputeFailed,
                kModule,
                "legacy particle reference initialization update exceeds gate");
        failure.value = initialization;
        return failure;
    }

    const double residualScore =
        std::clamp(1.0 - residual /
                             std::max(options.legacyParticleReferenceMaxResidualMm,
                                      1.0e-6),
                   0.0,
                   1.0);
    initialization.confidence =
        std::clamp(std::max(request.initialConfidence, residualScore),
                   0.0,
                   1.0);
    return TrackingResult<LegacyParticleReferenceInitialization>::success(
        initialization);
}

TrackingResult<IcpRefinement> refinePoseWithLegacyIcpReference(
    const AlignmentRequest& request,
    const OrderedProjectiveReferenceContext& referenceContext,
    const PriorPoseFineAlignerOptions& options,
    IcpBaseOnCam& legacyIcp)
{
    IcpRefinement refinement;
    refinement.pose = request.initialPose;
    refinement.legacyIcpAttempted = true;

    if (!options.enableLegacyIcpReferenceAlignment ||
        request.frame == nullptr ||
        referenceContext.frame == nullptr ||
        !referenceContext.poseValid ||
        !request.initialPoseValid) {
        refinement.legacyIcpFailed = true;
        auto failure = TrackingResult<IcpRefinement>::failure(
            TrackingStatusCode::InvalidInput,
            kModule,
            "legacy ICP reference alignment requires current, reference, and initial poses");
        failure.value = refinement;
        return failure;
    }

    auto fixedPointImage = buildLegacyParticlePointImage(*referenceContext.frame,
                                                         options);
    if (!fixedPointImage) {
        refinement.legacyIcpFailed = true;
        auto failure = TrackingResult<IcpRefinement>::failure(
            fixedPointImage.code,
            kModule,
            fixedPointImage.error.reason,
            fixedPointImage.error.legacyCode);
        failure.value = refinement;
        return failure;
    }
    auto movingPointImage = buildLegacyParticlePointImage(*request.frame,
                                                          options);
    if (!movingPointImage) {
        refinement.legacyIcpFailed = true;
        auto failure = TrackingResult<IcpRefinement>::failure(
            movingPointImage.code,
            kModule,
            movingPointImage.error.reason,
            movingPointImage.error.legacyCode);
        failure.value = refinement;
        return failure;
    }

    RigidMatrix initialCurrentToReference =
        rigidFromEigen(referenceContext.pose.inverse() * request.initialPose);
    RigidMatrix refinedCurrentToReference;
    refinedCurrentToReference.set_identity();
    const RetVal ret = legacyIcp.realTime_icp_and_check_teeth(
        fixedPointImage.value.pointImage,
        movingPointImage.value.pointImage,
        refinedCurrentToReference,
        initialCurrentToReference,
        request.frameId,
        options.legacyIcpViewBoxMm,
        false,
        options.legacyIcpUseBoxDepth,
        false);

    const Eigen::Vector3f corrPar = legacyIcp.get_corr_par();
    const int corrCount = std::max(0, static_cast<int>(std::lround(corrPar[0])));
    const double residual = static_cast<double>(legacyIcp.get_residual());
    const bool stable = legacyIcp.get_isStable_icp();
    refinement.pose = referenceContext.pose * refinedCurrentToReference.matrixf();
    refinement.residual = std::isfinite(residual) ? residual : 1.0e6;
    refinement.correspondenceCount = corrCount;
    refinement.overlap = movingPointImage.value.validPointCount > 0
        ? static_cast<double>(corrCount) /
              static_cast<double>(movingPointImage.value.validPointCount)
        : 0.0;
    refinement.iterationCount = std::max(options.legacyIcpIterations, 1);
    refinement.evaluatedPointToPlane = true;
    refinement.usedPointToPlane = true;
    refinement.legacyIcpCandidateValid = ret == RetVal_OK && stable;
    refinement.legacyIcpCandidateResidual = refinement.residual;
    refinement.legacyIcpCandidateOverlap = refinement.overlap;
    refinement.legacyIcpCandidateCorrespondenceCount = corrCount;
    refinement.legacyIcpRetVal = static_cast<int>(ret);
    refinement.legacyIcpStable = stable;
    const PoseUpdateMetrics update =
        poseUpdateMetricsFromInitial(refinement.pose, request.initialPose);
    refinement.legacyIcpPoseUpdateTranslationMm = update.translationMm;
    refinement.legacyIcpPoseUpdateRotationRad = update.rotationRad;

    if (ret != RetVal_OK || !stable) {
        refinement.legacyIcpFailed = true;
        auto failure = TrackingResult<IcpRefinement>::failure(
            TrackingStatusCode::ComputeFailed,
            kModule,
            "legacy ICP reference alignment failed legacy quality checks",
            static_cast<int>(ret));
        failure.value = refinement;
        return failure;
    }

    refinement.usedLegacyIcp = true;
    return TrackingResult<IcpRefinement>::success(refinement);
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
    const PriorPoseFineAlignerOptions& options,
    bool adoptionEnabled)
{
    if (!adoptionEnabled) {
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
    const PriorPoseFineAlignerOptions& options,
    bool adoptionEnabled)
{
    if (!adoptionEnabled) {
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

AlignmentCandidateDecision decidePclGicpRecoveryCandidate(
    const IcpRefinement& internalRefinement,
    const IcpRefinement& pclRefinement,
    const AlignmentRequest& request,
    const PriorPoseFineAlignerOptions& options)
{
    if (!options.adoptPclGicpRecovery) {
        return AlignmentCandidateDecision::Disabled;
    }
    if (options.pclGicpRequireGroundedReference &&
        !request.reference.supportsLargeUpdateRecovery) {
        return AlignmentCandidateDecision::UngroundedReference;
    }
    if (!request.lastAcceptedPoseValid) {
        return AlignmentCandidateDecision::InternalUnavailable;
    }

    const double internalResidual = std::max(internalRefinement.residual, 1.0e-9);
    if (pclRefinement.residual > options.pclGicpRecoveryMaxResidualMm ||
        pclRefinement.residual >
            internalResidual * options.pclGicpRecoveryRequiredResidualRatio) {
        return AlignmentCandidateDecision::ResidualNotImproved;
    }
    if (pclRefinement.overlap < options.pclGicpRecoveryMinOverlap) {
        return AlignmentCandidateDecision::OverlapRegressed;
    }
    if (pclRefinement.correspondenceCount < options.pclGicpRecoveryMinCorrespondences) {
        return AlignmentCandidateDecision::CorrespondenceRegressed;
    }

    const PoseUpdateMetrics candidateUpdate =
        poseUpdateMetricsFromInitial(pclRefinement.pose, request.initialPose);
    if (candidateUpdate.translationMm >
            options.pclGicpRecoveryMaxPoseUpdateTranslationMm ||
        candidateUpdate.rotationRad >
            options.pclGicpRecoveryMaxPoseUpdateRotationRad) {
        return AlignmentCandidateDecision::PoseUpdateTooLarge;
    }

    const PoseUpdateMetrics stepFromLastAccepted =
        poseStepMetrics(request.lastAcceptedPose, pclRefinement.pose);
    if (stepFromLastAccepted.translationMm >
            options.pclGicpRecoveryMaxStepFromLastAcceptedTranslationMm ||
        stepFromLastAccepted.rotationRad >
            options.pclGicpRecoveryMaxStepFromLastAcceptedRotationRad) {
        return AlignmentCandidateDecision::PoseUpdateTooLarge;
    }

    return AlignmentCandidateDecision::Adopted;
}

bool poseUpdateExceedsInternalBounds(const PoseUpdateMetrics& update,
                                     const PriorPoseFineAlignerOptions& options)
{
    return update.translationMm > options.maxPoseUpdateTranslationMm ||
           update.rotationRad > options.maxPoseUpdateRotationRad;
}

bool initialPoseWithinLargeUpdateFallbackBounds(
    const AlignmentRequest& request,
    const PriorPoseFineAlignerOptions& options)
{
    if (!request.initialPoseValid || !request.lastAcceptedPoseValid) {
        return true;
    }

    const PoseUpdateMetrics initialStep =
        poseUpdateMetricsFromInitial(request.initialPose, request.lastAcceptedPose);
    return !poseUpdateExceedsInternalBounds(initialStep, options);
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
    case AlignmentCandidateDecision::UngroundedReference:
        ++summary.pclGicpRejectedUngroundedCount;
        break;
    default:
        break;
    }
}

void accumulateLegacyProjectiveSummary(PriorPoseFineAlignerSummary& summary,
                                       const IcpRefinement& refinement)
{
    if (refinement.legacyProjectiveAttempted) {
        ++summary.legacyProjectiveCandidateCount;
    }
    if (refinement.usedLegacyProjective) {
        ++summary.legacyProjectiveCount;
    }
    if (refinement.usedLegacyProjectiveFallback) {
        ++summary.legacyProjectiveFallbackCount;
    }
    if (refinement.legacyProjectiveFailed) {
        ++summary.legacyProjectiveFailedCount;
    }
}

void accumulateLegacyIcpSummary(PriorPoseFineAlignerSummary& summary,
                                const IcpRefinement& refinement)
{
    if (refinement.legacyIcpAttempted) {
        ++summary.legacyIcpCandidateCount;
    }
    if (refinement.usedLegacyIcp) {
        ++summary.legacyIcpCount;
    }
    if (refinement.legacyIcpFailed) {
        ++summary.legacyIcpFailedCount;
    }
}

void accumulateLegacyParticleReferenceSummary(PriorPoseFineAlignerSummary& summary,
                                              const IcpRefinement& refinement)
{
    if (refinement.legacyParticleReferenceAttempted) {
        ++summary.legacyParticleReferenceCandidateCount;
    }
    if (refinement.usedLegacyParticleReference) {
        ++summary.legacyParticleReferenceCount;
    }
    if (refinement.legacyParticleReferenceFailed) {
        ++summary.legacyParticleReferenceFailedCount;
    }
    if (refinement.legacyParticleReferenceAttempted) {
        summary.lastLegacyParticleReferenceResidual =
            refinement.legacyParticleReferenceResidual;
    }
}

void copyCandidateMetricsToResult(AlignmentResult& result,
                                  const IcpRefinement& refinement)
{
    result.legacyProjectiveAttempted = refinement.legacyProjectiveAttempted;
    result.legacyProjectiveUsed = refinement.usedLegacyProjective;
    result.legacyProjectiveFallbackUsed =
        refinement.usedLegacyProjectiveFallback;
    result.legacyProjectiveFailed = refinement.legacyProjectiveFailed;
    result.legacyProjectiveCandidateValid =
        refinement.legacyProjectiveCandidateValid;
    result.legacyProjectiveCandidateResidual =
        refinement.legacyProjectiveCandidateResidual;
    result.legacyProjectiveCandidateOverlap =
        refinement.legacyProjectiveCandidateOverlap;
    result.legacyProjectiveCandidateCorrespondenceCount =
        refinement.legacyProjectiveCandidateCorrespondenceCount;
    result.legacyProjectiveCandidateStepFromLastAcceptedTranslationMm =
        refinement.legacyProjectiveCandidateStepFromLastAcceptedTranslationMm;
    result.legacyProjectiveCandidateStepFromLastAcceptedRotationRad =
        refinement.legacyProjectiveCandidateStepFromLastAcceptedRotationRad;
    result.legacyProjectiveFailureCode =
        refinement.legacyProjectiveFailureCode;
    result.legacyIcpAttempted = refinement.legacyIcpAttempted;
    result.legacyIcpUsed = refinement.usedLegacyIcp;
    result.legacyIcpFailed = refinement.legacyIcpFailed;
    result.legacyIcpCandidateValid = refinement.legacyIcpCandidateValid;
    result.legacyIcpCandidateResidual = refinement.legacyIcpCandidateResidual;
    result.legacyIcpCandidateOverlap = refinement.legacyIcpCandidateOverlap;
    result.legacyIcpCandidateCorrespondenceCount =
        refinement.legacyIcpCandidateCorrespondenceCount;
    result.legacyIcpRetVal = refinement.legacyIcpRetVal;
    result.legacyIcpStable = refinement.legacyIcpStable;
    result.legacyIcpPoseUpdateTranslationMm =
        refinement.legacyIcpPoseUpdateTranslationMm;
    result.legacyIcpPoseUpdateRotationRad =
        refinement.legacyIcpPoseUpdateRotationRad;
    result.legacyParticleReferenceAttempted =
        refinement.legacyParticleReferenceAttempted;
    result.legacyParticleReferenceUsed =
        refinement.usedLegacyParticleReference;
    result.legacyParticleReferenceFailed =
        refinement.legacyParticleReferenceFailed;
    result.legacyParticleReferenceResidual =
        refinement.legacyParticleReferenceResidual;
    result.legacyParticleReferencePoseUpdateTranslationMm =
        refinement.legacyParticleReferencePoseUpdateTranslationMm;
    result.legacyParticleReferencePoseUpdateRotationRad =
        refinement.legacyParticleReferencePoseUpdateRotationRad;
    result.pclGicpDecision = refinement.pclGicpDecision;
    result.pclGicpRecoveryUsed = refinement.usedPclGicpRecovery;
    result.largeUpdateRecoveryUsed = refinement.usedLargeUpdateRecovery;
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
    result.pclGicpRecoveryStepFromLastAcceptedTranslationMm =
        refinement.pclGicpRecoveryStepFromLastAcceptedTranslationMm;
    result.pclGicpRecoveryStepFromLastAcceptedRotationRad =
        refinement.pclGicpRecoveryStepFromLastAcceptedRotationRad;
    result.competingCandidateStepFromLastAcceptedTranslationMm =
        refinement.competingCandidateStepFromLastAcceptedTranslationMm;
    result.competingCandidateStepFromLastAcceptedRotationRad =
        refinement.competingCandidateStepFromLastAcceptedRotationRad;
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
                        const double pointToPlaneResidual =
                            rmsPlaneResidual(correspondences, pointToPlaneDelta.value);
                        const double pointToPointResidual =
                            rmsPlaneResidual(correspondences, pointToPointDelta.value);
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
        refinement.residual = usedPointToPlane
            ? rmsPlaneResidual(trimmed, delta.value)
            : rmsResidual(trimmed, delta.value);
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
    const AlignmentRequest& request,
    const PriorPoseFineAlignerOptions& options,
    bool allowPclGicpOnLargeInternalUpdate)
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
    if (options.pclGicpRequireGroundedReference &&
        !request.reference.supportsLargeUpdateRecovery) {
        internalRefinement.value.pclGicpDecision =
            AlignmentCandidateDecision::UngroundedReference;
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
            decidePclGicpWithoutInternal(pclRefinement.value,
                                         initialPose,
                                         options,
                                         options.adoptPclGicp);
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
    const PoseUpdateMetrics internalUpdate =
        poseUpdateMetricsFromInitial(internalRefinement.value.pose, initialPose);
    const bool internalLargeUpdate =
        poseUpdateExceedsInternalBounds(internalUpdate, options);
    const bool allowLargeUpdateFallback =
        allowPclGicpOnLargeInternalUpdate && internalLargeUpdate;
    selected.pclGicpDecision = decidePclGicpCandidate(
        internalRefinement.value,
        pclRefinement.value,
        initialPose,
        options,
        options.adoptPclGicp || allowLargeUpdateFallback);
    bool usedPclRecovery = false;
    if (selected.pclGicpDecision != AlignmentCandidateDecision::Adopted &&
        internalLargeUpdate) {
        selected.pclGicpDecision = decidePclGicpRecoveryCandidate(
            internalRefinement.value,
            pclRefinement.value,
            request,
            options);
        usedPclRecovery =
            selected.pclGicpDecision == AlignmentCandidateDecision::Adopted;
    }
    if (selected.pclGicpDecision == AlignmentCandidateDecision::Adopted) {
        recordInternalCandidateMetrics(pclRefinement.value,
                                       internalRefinement.value,
                                       initialPose);
        recordPclCandidateMetrics(pclRefinement.value,
                                  pclRefinement.value,
                                  initialPose);
        pclRefinement.value.pclGicpAttempted = true;
        pclRefinement.value.usedPclGicp = true;
        pclRefinement.value.usedPclGicpRecovery = usedPclRecovery;
        pclRefinement.value.usedLargeUpdateRecovery = usedPclRecovery;
        if (usedPclRecovery && request.lastAcceptedPoseValid) {
            const PoseUpdateMetrics recoveryStep =
                poseStepMetrics(request.lastAcceptedPose, pclRefinement.value.pose);
            pclRefinement.value.pclGicpRecoveryStepFromLastAcceptedTranslationMm =
                recoveryStep.translationMm;
            pclRefinement.value.pclGicpRecoveryStepFromLastAcceptedRotationRad =
                recoveryStep.rotationRad;
        }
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

bool groundedLargeUpdateRecoveryAllowed(const AlignmentRequest& request,
                                        const IcpRefinement& refinement,
                                        const PriorPoseFineAlignerOptions& options) noexcept
{
    if (!options.adoptGroundedLargeUpdateRecovery ||
        (!request.reference.supportsLargeUpdateRecovery &&
         !refinement.usedLegacyProjective)) {
        return false;
    }
    if (refinement.residual > options.groundedLargeUpdateMaxResidualMm) {
        return false;
    }
    if (refinement.overlap < options.groundedLargeUpdateMinOverlap) {
        return false;
    }
    if (refinement.correspondenceCount < options.groundedLargeUpdateMinCorrespondences) {
        return false;
    }
    return true;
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

PriorPoseFineAligner::~PriorPoseFineAligner() = default;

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
    diagnostic.legacyProjectiveAttempted = result.legacyProjectiveAttempted;
    diagnostic.legacyProjectiveUsed = result.legacyProjectiveUsed;
    diagnostic.legacyProjectiveFallbackUsed =
        result.legacyProjectiveFallbackUsed;
    diagnostic.legacyProjectiveFailed = result.legacyProjectiveFailed;
    diagnostic.legacyProjectiveCandidateValid =
        result.legacyProjectiveCandidateValid;
    diagnostic.legacyProjectiveCandidateResidual =
        result.legacyProjectiveCandidateResidual;
    diagnostic.legacyProjectiveCandidateOverlap =
        result.legacyProjectiveCandidateOverlap;
    diagnostic.legacyProjectiveCandidateCorrespondenceCount =
        result.legacyProjectiveCandidateCorrespondenceCount;
    diagnostic.legacyProjectiveCandidateStepFromLastAcceptedTranslationMm =
        result.legacyProjectiveCandidateStepFromLastAcceptedTranslationMm;
    diagnostic.legacyProjectiveCandidateStepFromLastAcceptedRotationRad =
        result.legacyProjectiveCandidateStepFromLastAcceptedRotationRad;
    diagnostic.legacyProjectiveFailureCode =
        result.legacyProjectiveFailureCode;
    diagnostic.legacyIcpAttempted = result.legacyIcpAttempted;
    diagnostic.legacyIcpUsed = result.legacyIcpUsed;
    diagnostic.legacyIcpFailed = result.legacyIcpFailed;
    diagnostic.legacyIcpCandidateValid = result.legacyIcpCandidateValid;
    diagnostic.legacyIcpCandidateResidual = result.legacyIcpCandidateResidual;
    diagnostic.legacyIcpCandidateOverlap = result.legacyIcpCandidateOverlap;
    diagnostic.legacyIcpCandidateCorrespondenceCount =
        result.legacyIcpCandidateCorrespondenceCount;
    diagnostic.legacyIcpRetVal = result.legacyIcpRetVal;
    diagnostic.legacyIcpStable = result.legacyIcpStable;
    diagnostic.legacyIcpPoseUpdateTranslationMm =
        result.legacyIcpPoseUpdateTranslationMm;
    diagnostic.legacyIcpPoseUpdateRotationRad =
        result.legacyIcpPoseUpdateRotationRad;
    diagnostic.legacyParticleReferenceAttempted =
        result.legacyParticleReferenceAttempted;
    diagnostic.legacyParticleReferenceUsed =
        result.legacyParticleReferenceUsed;
    diagnostic.legacyParticleReferenceFailed =
        result.legacyParticleReferenceFailed;
    diagnostic.legacyParticleReferenceResidual =
        result.legacyParticleReferenceResidual;
    diagnostic.legacyParticleReferencePoseUpdateTranslationMm =
        result.legacyParticleReferencePoseUpdateTranslationMm;
    diagnostic.legacyParticleReferencePoseUpdateRotationRad =
        result.legacyParticleReferencePoseUpdateRotationRad;
    diagnostic.pclGicpAttempted = result.pclGicpAttempted;
    diagnostic.pclGicpUsed = result.pclGicpUsed;
    diagnostic.pclGicpRecoveryUsed = result.pclGicpRecoveryUsed;
    diagnostic.pclGicpFallbackUsed = result.pclGicpFallbackUsed;
    diagnostic.pclGicpFailed = result.pclGicpFailed;
    diagnostic.pclGicpDecision = result.pclGicpDecision;
    diagnostic.largeUpdateRecoveryUsed = result.largeUpdateRecoveryUsed;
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
    diagnostic.pclGicpRecoveryStepFromLastAcceptedTranslationMm =
        result.pclGicpRecoveryStepFromLastAcceptedTranslationMm;
    diagnostic.pclGicpRecoveryStepFromLastAcceptedRotationRad =
        result.pclGicpRecoveryStepFromLastAcceptedRotationRad;
    diagnostic.competingCandidateStepFromLastAcceptedTranslationMm =
        result.competingCandidateStepFromLastAcceptedTranslationMm;
    diagnostic.competingCandidateStepFromLastAcceptedRotationRad =
        result.competingCandidateStepFromLastAcceptedRotationRad;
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

    AlignmentRequest workingRequest = request;
    auto sourcePoints = collectFramePoints(*workingRequest.frame, options_.maxSourcePoints);
    if (!sourcePoints) {
        result.status = sourcePoints.code;
        ++summary_.failedCount;
        auto failure = TrackingResult<AlignmentResult>::failure(sourcePoints.code,
                                                                kModule,
                                                                sourcePoints.error.reason);
        failure.value = result;
        recordDiagnostic(workingRequest, result);
        return failure;
    }

    const OrderedProjectiveReferenceContext orderedProjectiveReference =
        selectOrderedProjectiveReference(workingRequest);
    const bool weakPriorForReferenceParticle =
        workingRequest.priorSource == MotionPriorSource::ConstantVelocity ||
        workingRequest.priorSource == MotionPriorSource::None;
    bool legacyParticleReferenceAttempted = false;
    bool legacyParticleReferenceUsed = false;
    bool legacyParticleReferenceFailed = false;
    double legacyParticleReferenceResidual = 0.0;
    double legacyParticleReferenceUpdateTranslationMm = 0.0;
    double legacyParticleReferenceUpdateRotationRad = 0.0;
    if (options_.enableLegacyParticleReferenceInitialization &&
        weakPriorForReferenceParticle &&
        orderedProjectiveReference.poseValid &&
        orderedProjectiveReference.frame != nullptr) {
        legacyParticleReferenceAttempted = true;
        if (!legacyParticleReferenceTrack_) {
            legacyParticleReferenceTrack_ =
                makeLegacyParticleReferenceTrack(options_);
        }
        auto particleInitialization =
            estimateLegacyParticleReferenceInitialization(
                workingRequest,
                orderedProjectiveReference,
                options_,
                *legacyParticleReferenceTrack_);
        legacyParticleReferenceResidual =
            particleInitialization.value.residual;
        legacyParticleReferenceUpdateTranslationMm =
            particleInitialization.value.poseUpdateTranslationMm;
        legacyParticleReferenceUpdateRotationRad =
            particleInitialization.value.poseUpdateRotationRad;
        if (particleInitialization) {
            legacyParticleReferenceUsed = true;
            workingRequest.initialPose = particleInitialization.value.pose;
            workingRequest.initialPoseValid = true;
            workingRequest.priorSource = MotionPriorSource::ParticleFallback;
            workingRequest.initialConfidence =
                particleInitialization.value.confidence;
            workingRequest.initialResidual =
                particleInitialization.value.residual;
            workingRequest.initialOverlap = 0.0;
            workingRequest.initialCorrespondenceCount =
                particleInitialization.value.correspondenceCount;
        } else {
            legacyParticleReferenceFailed = true;
        }
    }

    const PoseGeometryEvaluation initialGeometry =
        evaluatePoseGeometry(sourcePoints.value, *surfaceMap, workingRequest.initialPose, options_);

    const bool orderedReferenceCandidateAvailable =
        orderedProjectiveReference.poseValid &&
        orderedProjectiveReference.frame != nullptr;
    const bool projectiveGuideCandidateEnabled =
        options_.enableLegacyProjectiveGuideAlignment &&
        orderedReferenceCandidateAvailable;
    TrackingResult<IcpRefinement> projectiveRefinement =
        TrackingResult<IcpRefinement>::failure(
            TrackingStatusCode::NotImplemented,
            kModule,
            "ordered projective guide alignment was not evaluated");
    if (projectiveGuideCandidateEnabled) {
        projectiveRefinement =
            refinePoseWithOrderedProjectiveGuide(workingRequest, options_);
        annotateLegacyProjectiveCandidateStep(projectiveRefinement.value,
                                              workingRequest);
        projectiveRefinement.value.legacyParticleReferenceAttempted =
            legacyParticleReferenceAttempted;
        projectiveRefinement.value.usedLegacyParticleReference =
            legacyParticleReferenceUsed;
        projectiveRefinement.value.legacyParticleReferenceFailed =
            legacyParticleReferenceFailed;
        projectiveRefinement.value.legacyParticleReferenceResidual =
            legacyParticleReferenceResidual;
        projectiveRefinement.value.legacyParticleReferencePoseUpdateTranslationMm =
            legacyParticleReferenceUpdateTranslationMm;
        projectiveRefinement.value.legacyParticleReferencePoseUpdateRotationRad =
            legacyParticleReferenceUpdateRotationRad;
    }

    TrackingResult<IcpRefinement> legacyIcpRefinement =
        TrackingResult<IcpRefinement>::failure(
            TrackingStatusCode::NotImplemented,
            kModule,
            "legacy ICP reference alignment was not evaluated");
    if (orderedReferenceCandidateAvailable &&
        options_.enableLegacyIcpReferenceAlignment) {
        if (!legacyIcpReferenceAligner_) {
            legacyIcpReferenceAligner_ =
                makeLegacyIcpReferenceAligner(options_);
        }
        legacyIcpRefinement =
            refinePoseWithLegacyIcpReference(workingRequest,
                                             orderedProjectiveReference,
                                             options_,
                                             *legacyIcpReferenceAligner_);
        legacyIcpRefinement.value.legacyParticleReferenceAttempted =
            legacyParticleReferenceAttempted;
        legacyIcpRefinement.value.usedLegacyParticleReference =
            legacyParticleReferenceUsed;
        legacyIcpRefinement.value.legacyParticleReferenceFailed =
            legacyParticleReferenceFailed;
        legacyIcpRefinement.value.legacyParticleReferenceResidual =
            legacyParticleReferenceResidual;
        legacyIcpRefinement.value.legacyParticleReferencePoseUpdateTranslationMm =
            legacyParticleReferenceUpdateTranslationMm;
        legacyIcpRefinement.value.legacyParticleReferencePoseUpdateRotationRad =
            legacyParticleReferenceUpdateRotationRad;
    }

    auto attachLegacyParticleReferenceMetrics =
        [&](TrackingResult<IcpRefinement>& candidate) {
            candidate.value.legacyParticleReferenceAttempted =
                legacyParticleReferenceAttempted;
            candidate.value.usedLegacyParticleReference =
                legacyParticleReferenceUsed;
            candidate.value.legacyParticleReferenceFailed =
                legacyParticleReferenceFailed;
            candidate.value.legacyParticleReferenceResidual =
                legacyParticleReferenceResidual;
            candidate.value.legacyParticleReferencePoseUpdateTranslationMm =
                legacyParticleReferenceUpdateTranslationMm;
            candidate.value.legacyParticleReferencePoseUpdateRotationRad =
                legacyParticleReferenceUpdateRotationRad;
        };

    TrackingResult<IcpRefinement> competingRefinement =
        TrackingResult<IcpRefinement>::failure(
            TrackingStatusCode::NotImplemented,
            kModule,
            "internal ICP/GICP alignment was not evaluated");
    bool competingRefinementEvaluated = false;
    auto evaluateCompetingRefinement =
        [&]() -> TrackingResult<IcpRefinement>& {
            if (!competingRefinementEvaluated) {
                competingRefinement =
                    refinePoseWithCandidates(
                        sourcePoints.value,
                        *surfaceMap,
                        workingRequest.initialPose,
                        workingRequest,
                        options_,
                        options_.adoptPclGicpOnLargeInternalUpdate &&
                            workingRequest.reference.supportsLargeUpdateRecovery &&
                            initialPoseWithinLargeUpdateFallbackBounds(
                                workingRequest,
                                options_));
                annotateCompetingCandidateStep(competingRefinement.value,
                                               workingRequest);
                attachLegacyParticleReferenceMetrics(competingRefinement);
                competingRefinementEvaluated = true;
            }
            return competingRefinement;
        };

    TrackingResult<IcpRefinement> refinement =
        TrackingResult<IcpRefinement>::failure(
            TrackingStatusCode::NotImplemented,
            kModule,
            "fine alignment produced no candidate");
    if (orderedReferenceCandidateAvailable &&
        legacyIcpRefinement &&
        options_.adoptLegacyIcpReferenceAlignment) {
        refinement = legacyIcpRefinement;
    } else {
        const bool projectiveReady =
            projectiveGuideCandidateEnabled &&
            projectiveRefinement &&
            options_.adoptLegacyProjectiveGuideAlignment;
        const bool projectiveNeedsArbitration =
            projectiveReady &&
            legacyProjectiveNeedsArbitration(projectiveRefinement.value,
                                             workingRequest,
                                             options_);
        if (projectiveReady && !projectiveNeedsArbitration) {
            refinement = projectiveRefinement;
        } else {
            TrackingResult<IcpRefinement>& competing =
                evaluateCompetingRefinement();
            if (projectiveReady &&
                shouldAdoptLegacyProjectiveCandidate(projectiveRefinement.value,
                                                     competing,
                                                     workingRequest,
                                                     options_)) {
                refinement = projectiveRefinement;
                copyCompetingCandidateMetrics(refinement.value, competing);
            } else {
                if (projectiveReady) {
                    markLegacyProjectiveArbitrationRejected(
                        projectiveRefinement.value);
                }
                refinement = competing;
            }
        }
    }
    if (!projectiveGuideCandidateEnabled) {
        refinement.value.legacyParticleReferenceAttempted =
            legacyParticleReferenceAttempted;
        refinement.value.usedLegacyParticleReference =
            legacyParticleReferenceUsed;
        refinement.value.legacyParticleReferenceFailed =
            legacyParticleReferenceFailed;
        refinement.value.legacyParticleReferenceResidual =
            legacyParticleReferenceResidual;
        refinement.value.legacyParticleReferencePoseUpdateTranslationMm =
            legacyParticleReferenceUpdateTranslationMm;
        refinement.value.legacyParticleReferencePoseUpdateRotationRad =
            legacyParticleReferenceUpdateRotationRad;
    }
    if (projectiveGuideCandidateEnabled &&
        (!refinement || !refinement.value.usedLegacyProjective)) {
        refinement.value.legacyProjectiveAttempted = true;
        refinement.value.legacyProjectiveFailed =
            !projectiveRefinement ||
            projectiveRefinement.value.legacyProjectiveFailed;
        copyLegacyProjectiveCandidateMetrics(refinement.value,
                                             projectiveRefinement.value);
    }
    if (orderedReferenceCandidateAvailable &&
        options_.enableLegacyIcpReferenceAlignment &&
        (!refinement || !refinement.value.usedLegacyIcp)) {
        refinement.value.legacyIcpAttempted = true;
        refinement.value.legacyIcpFailed = !legacyIcpRefinement;
        refinement.value.legacyIcpCandidateValid =
            legacyIcpRefinement.value.legacyIcpCandidateValid;
        refinement.value.legacyIcpCandidateResidual =
            legacyIcpRefinement.value.legacyIcpCandidateResidual;
        refinement.value.legacyIcpCandidateOverlap =
            legacyIcpRefinement.value.legacyIcpCandidateOverlap;
        refinement.value.legacyIcpCandidateCorrespondenceCount =
            legacyIcpRefinement.value.legacyIcpCandidateCorrespondenceCount;
        refinement.value.legacyIcpRetVal =
            legacyIcpRefinement.value.legacyIcpRetVal;
        refinement.value.legacyIcpStable =
            legacyIcpRefinement.value.legacyIcpStable;
        refinement.value.legacyIcpPoseUpdateTranslationMm =
            legacyIcpRefinement.value.legacyIcpPoseUpdateTranslationMm;
        refinement.value.legacyIcpPoseUpdateRotationRad =
            legacyIcpRefinement.value.legacyIcpPoseUpdateRotationRad;
    }
    if (!refinement) {
        result.status = refinement.code;
        result.correspondenceCount = refinement.value.correspondenceCount;
        result.overlap = refinement.value.overlap;
        result.iterationCount = refinement.value.iterationCount;
        result.pointToPlaneUsed = refinement.value.usedPointToPlane;
        result.pointToPointFallbackUsed = refinement.value.usedPointToPointFallback;
        result.pclGicpAttempted = refinement.value.pclGicpAttempted;
        result.pclGicpUsed = refinement.value.usedPclGicp;
        result.pclGicpRecoveryUsed = refinement.value.usedPclGicpRecovery;
        result.pclGicpFallbackUsed = refinement.value.usedPclGicpFallback;
        result.pclGicpFailed = refinement.value.pclGicpFailed;
        result.largeUpdateRecoveryUsed = refinement.value.usedLargeUpdateRecovery;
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
        accumulateLegacyProjectiveSummary(summary_, refinement.value);
        accumulateLegacyIcpSummary(summary_, refinement.value);
        accumulateLegacyParticleReferenceSummary(summary_, refinement.value);
        if (refinement.value.pclGicpAttempted) {
            ++summary_.pclGicpCandidateCount;
        }
        if (refinement.value.usedPclGicp) {
            ++summary_.pclGicpCount;
        }
        if (refinement.value.usedPclGicpRecovery) {
            ++summary_.pclGicpRecoveryCount;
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
        recordDiagnostic(workingRequest, result);
        return failure;
    }

    const Eigen::Matrix4f poseUpdate =
        poseDeltaFromInitial(refinement.value.pose, workingRequest.initialPose);
    const bool largePoseUpdate = !poseUpdateWithinBounds(poseUpdate, options_);
    const bool groundedLargeUpdateRecovery =
        largePoseUpdate &&
        groundedLargeUpdateRecoveryAllowed(workingRequest, refinement.value, options_);
    const bool pclGicpLargeUpdateRecovery =
        largePoseUpdate && refinement.value.usedPclGicpRecovery;
    if (largePoseUpdate &&
        !groundedLargeUpdateRecovery &&
        !pclGicpLargeUpdateRecovery) {
        ++summary_.rejectedLargeUpdateCount;
        if (options_.fallbackToInitialPoseOnLargeUpdate &&
            initialGeometry.correspondenceCount >= options_.minCorrespondences) {
            result.status = TrackingStatusCode::Ok;
            result.pose = workingRequest.initialPose;
            result.poseValid = true;
            result.residual = initialGeometry.residual;
            result.overlap = initialGeometry.overlap;
            result.correspondenceCount = initialGeometry.correspondenceCount;
            result.iterationCount = 0;
            result.confidence = confidenceForGeometry(workingRequest,
                                                      initialGeometry,
                                                      options_.maxCorrespondenceDistanceMm);
            result.poseUpdateTranslationMm = 0.0;
            result.poseUpdateRotationRad = 0.0;
            result.stable = true;
            result.pointToPlaneUsed = refinement.value.usedPointToPlane;
            result.pointToPointFallbackUsed = refinement.value.usedPointToPointFallback;
            result.pclGicpAttempted = refinement.value.pclGicpAttempted;
            result.pclGicpUsed = refinement.value.usedPclGicp;
            result.pclGicpRecoveryUsed = refinement.value.usedPclGicpRecovery;
            result.pclGicpFallbackUsed = refinement.value.usedPclGicpFallback;
            result.pclGicpFailed = refinement.value.pclGicpFailed;
            result.largeUpdateRecoveryUsed = refinement.value.usedLargeUpdateRecovery;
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
            accumulateLegacyProjectiveSummary(summary_, refinement.value);
            accumulateLegacyIcpSummary(summary_, refinement.value);
            accumulateLegacyParticleReferenceSummary(summary_, refinement.value);
            if (refinement.value.pclGicpAttempted) {
                ++summary_.pclGicpCandidateCount;
            }
            if (refinement.value.usedPclGicp) {
                ++summary_.pclGicpCount;
            }
            if (refinement.value.usedPclGicpRecovery) {
                ++summary_.pclGicpRecoveryCount;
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
            recordDiagnostic(workingRequest, result);
            return TrackingResult<AlignmentResult>::success(result);
        }

        result.status = TrackingStatusCode::Ok;
        result.pose = workingRequest.initialPose;
        result.poseValid = workingRequest.initialPoseValid;
        result.residual = initialGeometry.residual;
        result.overlap = initialGeometry.overlap;
        result.correspondenceCount = initialGeometry.correspondenceCount;
        result.iterationCount = 0;
        result.confidence = confidenceForGeometry(workingRequest,
                                                  initialGeometry,
                                                  options_.maxCorrespondenceDistanceMm);
        result.poseUpdateTranslationMm = static_cast<double>(
            poseUpdate.block<3, 1>(0, 3).norm());
        result.poseUpdateRotationRad =
            rotationAngleRad(poseUpdate.block<3, 3>(0, 0));
        result.stable = true;
        result.pointToPlaneUsed = refinement.value.usedPointToPlane;
        result.pointToPointFallbackUsed = refinement.value.usedPointToPointFallback;
        result.pclGicpAttempted = refinement.value.pclGicpAttempted;
        result.pclGicpUsed = refinement.value.usedPclGicp;
        result.pclGicpRecoveryUsed = refinement.value.usedPclGicpRecovery;
        result.pclGicpFallbackUsed = refinement.value.usedPclGicpFallback;
        result.pclGicpFailed = refinement.value.pclGicpFailed;
        result.largeUpdateRecoveryUsed = refinement.value.usedLargeUpdateRecovery;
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
        accumulateLegacyProjectiveSummary(summary_, refinement.value);
        accumulateLegacyIcpSummary(summary_, refinement.value);
        accumulateLegacyParticleReferenceSummary(summary_, refinement.value);
        if (refinement.value.pclGicpAttempted) {
            ++summary_.pclGicpCandidateCount;
        }
        if (refinement.value.usedPclGicp) {
            ++summary_.pclGicpCount;
        }
        if (refinement.value.usedPclGicpRecovery) {
            ++summary_.pclGicpRecoveryCount;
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
        recordDiagnostic(workingRequest, result);
        return TrackingResult<AlignmentResult>::success(result);
    }
    if (groundedLargeUpdateRecovery) {
        ++summary_.groundedLargeUpdateRecoveryCount;
    }
    if (pclGicpLargeUpdateRecovery) {
        refinement.value.usedLargeUpdateRecovery = true;
    }

    result.status = TrackingStatusCode::Ok;
    result.pose = refinement.value.pose;
    result.poseValid = true;
    result.residual = refinement.value.residual;
    result.overlap = refinement.value.overlap;
    result.correspondenceCount = refinement.value.correspondenceCount;
    result.iterationCount = refinement.value.iterationCount;
    result.confidence = confidenceFor(workingRequest,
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
    result.pclGicpRecoveryUsed = refinement.value.usedPclGicpRecovery;
    result.pclGicpFallbackUsed = refinement.value.usedPclGicpFallback;
    result.pclGicpFailed = refinement.value.pclGicpFailed;
    result.largeUpdateRecoveryUsed =
        groundedLargeUpdateRecovery || refinement.value.usedLargeUpdateRecovery;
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
    accumulateLegacyProjectiveSummary(summary_, refinement.value);
    accumulateLegacyIcpSummary(summary_, refinement.value);
    accumulateLegacyParticleReferenceSummary(summary_, refinement.value);
    if (refinement.value.pclGicpAttempted) {
        ++summary_.pclGicpCandidateCount;
    }
    if (refinement.value.usedPclGicp) {
        ++summary_.pclGicpCount;
    }
    if (refinement.value.usedPclGicpRecovery) {
        ++summary_.pclGicpRecoveryCount;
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
    recordDiagnostic(workingRequest, result);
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
