#include "TrackingV3/Pose/SequentialSurfacePoseProvider.h"

#include "TrackingV3/Pose/LegacyParticlePoseAdapter.h"

#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>

#include <Eigen/LU>
#include <Eigen/SVD>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

namespace aidite::slam::tracking_v3 {
namespace {

constexpr const char* kModule = "SequentialSurfacePoseProvider";

struct ScopedSeconds {
    explicit ScopedSeconds(double& targetSeconds)
        : target(targetSeconds)
        , start(std::chrono::steady_clock::now())
    {
    }

    ~ScopedSeconds()
    {
        target += std::chrono::duration<double>(
                      std::chrono::steady_clock::now() - start)
                      .count();
    }

    double& target;
    std::chrono::steady_clock::time_point start;
};

struct ImageSurfaceAccess {
    const SurfaceTensor* positions = nullptr;
    const SurfaceTensor* colors = nullptr;
    const SurfaceTensor* validity = nullptr;
    int height = 0;
    int width = 0;
    int positionChannels = 0;
    int colorChannels = 0;
    int validityChannels = 0;
    cv::Mat gray{};
    cv::Mat mask{};
};

struct RigidPoseEstimate {
    Eigen::Matrix4f currentToPrevious = Eigen::Matrix4f::Identity();
    double residual = 0.0;
    int trackedCount = 0;
    int inlierCount = 0;
    int candidateCount = 0;
};

bool isFinitePoint(const Eigen::Vector3f& value) noexcept
{
    return std::isfinite(value.x()) && std::isfinite(value.y()) && std::isfinite(value.z());
}

TrackingResult<const SurfaceTensor*> tensorFor(const SurfaceFrame& frame,
                                               SurfaceAttributeKey key,
                                               const char* reason)
{
    auto tensor = frame.storage().tensor(key);
    if (!tensor || tensor.value == nullptr || tensor.value->data() == nullptr) {
        return TrackingResult<const SurfaceTensor*>::failure(TrackingStatusCode::InvalidInput,
                                                             kModule,
                                                             reason);
    }
    return tensor;
}

bool describePointTensor(const SurfaceTensor& tensor,
                         std::size_t& pointCount,
                         int& channels)
{
    if (tensor.rank() == 3) {
        pointCount = static_cast<std::size_t>(tensor.dim(0) * tensor.dim(1));
        channels = static_cast<int>(tensor.dim(2));
        return pointCount > 0 && channels > 0;
    }
    if (tensor.rank() == 2) {
        pointCount = static_cast<std::size_t>(tensor.dim(0));
        channels = static_cast<int>(tensor.dim(1));
        return pointCount > 0 && channels > 0;
    }
    return false;
}

bool validityAt(const SurfaceTensor* validity,
                int validityChannels,
                int width,
                int x,
                int y)
{
    if (validity == nullptr || validity->data() == nullptr || validityChannels <= 0) {
        return true;
    }
    const auto* values = static_cast<const unsigned char*>(validity->data());
    const std::size_t index =
        (static_cast<std::size_t>(y) * static_cast<std::size_t>(width) + static_cast<std::size_t>(x)) *
        static_cast<std::size_t>(validityChannels);
    return values[index] != 0U;
}

Eigen::Vector3f pointAt(const ImageSurfaceAccess& access, int x, int y)
{
    const auto* values = static_cast<const float*>(access.positions->data());
    const std::size_t index =
        (static_cast<std::size_t>(y) * static_cast<std::size_t>(access.width) + static_cast<std::size_t>(x)) *
        static_cast<std::size_t>(access.positionChannels);
    return Eigen::Vector3f(values[index], values[index + 1U], values[index + 2U]);
}

LegacyParticlePoseAdapterOptions legacyParticleOptions(
    const SequentialSurfacePoseProviderOptions& options)
{
    LegacyParticlePoseAdapterOptions adapterOptions;
    adapterOptions.pointSampleCount = options.legacyParticlePointSampleCount;
    adapterOptions.interDistanceMm = options.legacyParticleInterDistanceMm;
    adapterOptions.interNum = options.legacyParticleInterNum;
    adapterOptions.codeNum = options.legacyParticleCodeNum;
    adapterOptions.corrRatio = options.legacyParticleCorrRatio;
    adapterOptions.corrDeleteRatio = options.legacyParticleCorrDeleteRatio;
    adapterOptions.sampleX = options.legacyParticleSampleX;
    adapterOptions.sampleY = options.legacyParticleSampleY;
    adapterOptions.leftUpCoor = options.legacyParticleLeftUpCoor;
    adapterOptions.maxAcceptedStepTranslationMm =
        options.maxAcceptedStepTranslationMm;
    adapterOptions.maxAcceptedStepRotationRad =
        options.maxAcceptedStepRotationRad;
    adapterOptions.forcedRecoveryMaxStepTranslationMm =
        options.forcedParticleRecoveryMaxStepTranslationMm;
    adapterOptions.forcedRecoveryMaxStepRotationRad =
        options.forcedParticleRecoveryMaxStepRotationRad;
    adapterOptions.maxAcceptedResidualMm = options.maxAcceptedResidualMm;
    adapterOptions.minAcceptedConfidence = options.minAcceptedConfidence;
    return adapterOptions;
}

TrackingResult<Eigen::Vector3f> computeCentroid(const SurfaceFrame& frame)
{
    auto positions = tensorFor(frame,
                               SurfaceAttributeKey::Positions,
                               "positions tensor is required for surface pose estimation");
    if (!positions || positions.value->scalarType() != SurfaceScalarType::Float32) {
        return TrackingResult<Eigen::Vector3f>::failure(TrackingStatusCode::InvalidInput,
                                                        kModule,
                                                        "positions tensor must be Float32");
    }

    std::size_t pointCount = 0;
    int positionChannels = 0;
    if (!describePointTensor(*positions.value, pointCount, positionChannels) ||
        positionChannels < 3) {
        return TrackingResult<Eigen::Vector3f>::failure(TrackingStatusCode::InvalidInput,
                                                        kModule,
                                                        "positions tensor has insufficient layout");
    }

    const SurfaceTensor* validity = nullptr;
    int validityChannels = 0;
    std::size_t validityPointCount = 0;
    const auto validityResult = frame.storage().tensor(SurfaceAttributeKey::Validity);
    if (validityResult && validityResult.value != nullptr &&
        validityResult.value->scalarType() == SurfaceScalarType::UInt8 &&
        describePointTensor(*validityResult.value, validityPointCount, validityChannels) &&
        validityPointCount >= pointCount) {
        validity = validityResult.value;
    }

    const auto* points = static_cast<const float*>(positions.value->data());
    const auto* validValues =
        validity != nullptr ? static_cast<const unsigned char*>(validity->data()) : nullptr;

    Eigen::Vector3d sum = Eigen::Vector3d::Zero();
    std::size_t validCount = 0;
    for (std::size_t pointIndex = 0; pointIndex < pointCount; ++pointIndex) {
        if (validValues != nullptr &&
            validValues[pointIndex * static_cast<std::size_t>(validityChannels)] == 0U) {
            continue;
        }

        const std::size_t base = pointIndex * static_cast<std::size_t>(positionChannels);
        const Eigen::Vector3f point(points[base], points[base + 1U], points[base + 2U]);
        if (!isFinitePoint(point)) {
            continue;
        }
        sum += point.cast<double>();
        ++validCount;
    }

    if (validCount == 0) {
        return TrackingResult<Eigen::Vector3f>::failure(TrackingStatusCode::InvalidInput,
                                                        kModule,
                                                        "surface frame has no valid points");
    }
    return TrackingResult<Eigen::Vector3f>::success(
        (sum / static_cast<double>(validCount)).cast<float>());
}

TrackingResult<ImageSurfaceAccess> buildImageAccess(const SurfaceFrame& frame)
{
    ImageSurfaceAccess access;
    auto positions = tensorFor(frame,
                               SurfaceAttributeKey::Positions,
                               "ordered positions tensor is required for LK pose estimation");
    if (!positions || positions.value->scalarType() != SurfaceScalarType::Float32 ||
        positions.value->rank() != 3 || positions.value->dim(2) < 3) {
        return TrackingResult<ImageSurfaceAccess>::failure(TrackingStatusCode::InvalidInput,
                                                           kModule,
                                                           "positions tensor must be ordered Float32 [height,width,3]");
    }

    access.positions = positions.value;
    access.height = static_cast<int>(positions.value->dim(0));
    access.width = static_cast<int>(positions.value->dim(1));
    access.positionChannels = static_cast<int>(positions.value->dim(2));
    if (access.height <= 0 || access.width <= 0) {
        return TrackingResult<ImageSurfaceAccess>::failure(TrackingStatusCode::InvalidInput,
                                                           kModule,
                                                           "ordered positions tensor has empty extent");
    }

    const auto validity = frame.storage().tensor(SurfaceAttributeKey::Validity);
    if (validity && validity.value != nullptr &&
        validity.value->scalarType() == SurfaceScalarType::UInt8 &&
        validity.value->rank() == 3 &&
        validity.value->dim(0) == access.height &&
        validity.value->dim(1) == access.width &&
        validity.value->dim(2) >= 1) {
        access.validity = validity.value;
        access.validityChannels = static_cast<int>(validity.value->dim(2));
    }

    const auto colors = frame.storage().tensor(SurfaceAttributeKey::Colors);
    if (colors && colors.value != nullptr &&
        colors.value->rank() == 3 &&
        colors.value->dim(0) == access.height &&
        colors.value->dim(1) == access.width &&
        colors.value->dim(2) >= 3) {
        access.colors = colors.value;
        access.colorChannels = static_cast<int>(colors.value->dim(2));
    }

    access.gray = cv::Mat(access.height, access.width, CV_8UC1, cv::Scalar(0));
    access.mask = cv::Mat(access.height, access.width, CV_8UC1, cv::Scalar(0));

    const auto* positionValues = static_cast<const float*>(access.positions->data());
    float minZ = std::numeric_limits<float>::max();
    float maxZ = std::numeric_limits<float>::lowest();
    for (int y = 0; y < access.height; ++y) {
        for (int x = 0; x < access.width; ++x) {
            if (!validityAt(access.validity, access.validityChannels, access.width, x, y)) {
                continue;
            }
            const Eigen::Vector3f point = pointAt(access, x, y);
            if (!isFinitePoint(point)) {
                continue;
            }
            minZ = std::min(minZ, point.z());
            maxZ = std::max(maxZ, point.z());
        }
    }
    const float zRange = maxZ - minZ;

    for (int y = 0; y < access.height; ++y) {
        auto* grayRow = access.gray.ptr<unsigned char>(y);
        auto* maskRow = access.mask.ptr<unsigned char>(y);
        for (int x = 0; x < access.width; ++x) {
            if (!validityAt(access.validity, access.validityChannels, access.width, x, y)) {
                continue;
            }
            const Eigen::Vector3f point = pointAt(access, x, y);
            if (!isFinitePoint(point)) {
                continue;
            }

            int depthGray = 127;
            if (zRange > 1.0e-6F) {
                const float normalized = (point.z() - minZ) / zRange;
                depthGray = static_cast<int>(std::round(std::clamp(normalized, 0.0F, 1.0F) * 255.0F));
            }

            int imageGray = depthGray;
            if (access.colors != nullptr && access.colors->data() != nullptr) {
                const std::size_t base =
                    (static_cast<std::size_t>(y) * static_cast<std::size_t>(access.width) +
                     static_cast<std::size_t>(x)) *
                    static_cast<std::size_t>(access.colorChannels);
                if (access.colors->scalarType() == SurfaceScalarType::UInt8) {
                    const auto* rgb = static_cast<const unsigned char*>(access.colors->data());
                    const int colorGray =
                        static_cast<int>(0.299 * rgb[base] + 0.587 * rgb[base + 1U] + 0.114 * rgb[base + 2U]);
                    imageGray = (colorGray + depthGray) / 2;
                } else if (access.colors->scalarType() == SurfaceScalarType::Float32) {
                    const auto* rgb = static_cast<const float*>(access.colors->data());
                    const int colorGray = static_cast<int>(
                        std::round(std::clamp(0.299F * rgb[base] + 0.587F * rgb[base + 1U] +
                                                  0.114F * rgb[base + 2U],
                                              0.0F,
                                              1.0F) *
                                   255.0F));
                    imageGray = (colorGray + depthGray) / 2;
                }
            }

            grayRow[x] = static_cast<unsigned char>(std::clamp(imageGray, 0, 255));
            maskRow[x] = 255U;
        }
    }

    cv::GaussianBlur(access.gray, access.gray, cv::Size(3, 3), 0.0);
    return TrackingResult<ImageSurfaceAccess>::success(std::move(access));
}

TrackingResult<Eigen::Matrix4f> estimateRigidTransform(const std::vector<Eigen::Vector3f>& source,
                                                       const std::vector<Eigen::Vector3f>& target)
{
    if (source.size() != target.size() || source.size() < 3U) {
        return TrackingResult<Eigen::Matrix4f>::failure(TrackingStatusCode::InvalidInput,
                                                        kModule,
                                                        "rigid transform requires at least 3 paired points");
    }

    Eigen::Vector3d sourceCentroid = Eigen::Vector3d::Zero();
    Eigen::Vector3d targetCentroid = Eigen::Vector3d::Zero();
    for (std::size_t i = 0; i < source.size(); ++i) {
        sourceCentroid += source[i].cast<double>();
        targetCentroid += target[i].cast<double>();
    }
    sourceCentroid /= static_cast<double>(source.size());
    targetCentroid /= static_cast<double>(target.size());

    Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
    for (std::size_t i = 0; i < source.size(); ++i) {
        covariance += (source[i].cast<double>() - sourceCentroid) *
                      (target[i].cast<double>() - targetCentroid).transpose();
    }

    Eigen::JacobiSVD<Eigen::Matrix3d> svd(covariance,
                                          Eigen::ComputeFullU | Eigen::ComputeFullV);
    if (svd.matrixU().cols() != 3 || svd.matrixV().cols() != 3) {
        return TrackingResult<Eigen::Matrix4f>::failure(TrackingStatusCode::ComputeFailed,
                                                        kModule,
                                                        "SVD failed while estimating rigid transform");
    }

    Eigen::Matrix3d rotation = svd.matrixV() * svd.matrixU().transpose();
    if (rotation.determinant() < 0.0) {
        Eigen::Matrix3d fixedV = svd.matrixV();
        fixedV.col(2) *= -1.0;
        rotation = fixedV * svd.matrixU().transpose();
    }

    const Eigen::Vector3d translation = targetCentroid - rotation * sourceCentroid;
    Eigen::Matrix4f transform = Eigen::Matrix4f::Identity();
    transform.block<3, 3>(0, 0) = rotation.cast<float>();
    transform.block<3, 1>(0, 3) = translation.cast<float>();
    return TrackingResult<Eigen::Matrix4f>::success(transform);
}

double residualFor(const Eigen::Matrix4f& currentToPrevious,
                   const Eigen::Vector3f& currentPoint,
                   const Eigen::Vector3f& previousPoint)
{
    const Eigen::Vector4f homogeneous(currentPoint.x(), currentPoint.y(), currentPoint.z(), 1.0F);
    return static_cast<double>(((currentToPrevious * homogeneous).head<3>() - previousPoint).norm());
}

double rotationAngleRad(const Eigen::Matrix3f& rotation) noexcept
{
    const double trace = static_cast<double>(rotation.trace());
    const double cosAngle = std::clamp((trace - 1.0) * 0.5, -1.0, 1.0);
    return std::acos(cosAngle);
}

bool isMotionWithinBounds(const Eigen::Matrix4f& currentToPrevious,
                          double maxTranslationMm,
                          double maxRotationRad) noexcept
{
    const double translationMm = static_cast<double>(
        currentToPrevious.block<3, 1>(0, 3).norm());
    const double rotationRad =
        rotationAngleRad(currentToPrevious.block<3, 3>(0, 0));
    return translationMm <= maxTranslationMm && rotationRad <= maxRotationRad;
}

bool posesNearlyEqual(const Eigen::Matrix4f& lhs,
                      const Eigen::Matrix4f& rhs) noexcept
{
    const Eigen::Matrix4f delta = lhs.inverse() * rhs;
    const double translationMm = static_cast<double>(
        delta.block<3, 1>(0, 3).norm());
    const double rotationRad =
        rotationAngleRad(delta.block<3, 3>(0, 0));
    return translationMm < 1.0e-4 && rotationRad < 1.0e-6;
}

std::string motionBoundsFailureReason(const char* prefix,
                                      const Eigen::Matrix4f& currentToPrevious,
                                      double maxTranslationMm,
                                      double maxRotationRad)
{
    const double translationMm = static_cast<double>(
        currentToPrevious.block<3, 1>(0, 3).norm());
    const double rotationRad =
        rotationAngleRad(currentToPrevious.block<3, 3>(0, 0));
    return std::string(prefix) + " translationMm=" +
           std::to_string(translationMm) + " maxTranslationMm=" +
           std::to_string(maxTranslationMm) + " rotationRad=" +
           std::to_string(rotationRad) + " maxRotationRad=" +
           std::to_string(maxRotationRad);
}

TrackingResult<RigidPoseEstimate> robustRigidEstimate(const std::vector<Eigen::Vector3f>& currentPoints,
                                                       const std::vector<Eigen::Vector3f>& previousPoints,
                                                       const SequentialSurfacePoseProviderOptions& options)
{
    RigidPoseEstimate estimate;
    estimate.candidateCount = static_cast<int>(currentPoints.size());
    if (currentPoints.size() != previousPoints.size() ||
        currentPoints.size() < static_cast<std::size_t>(options.minCorrespondences)) {
        return TrackingResult<RigidPoseEstimate>::failure(TrackingStatusCode::InvalidInput,
                                                          kModule,
                                                          "not enough LK 3D correspondences");
    }

    auto initialTransform = estimateRigidTransform(currentPoints, previousPoints);
    if (!initialTransform) {
        auto failure = TrackingResult<RigidPoseEstimate>::failure(initialTransform.code,
                                                                  kModule,
                                                                  initialTransform.error.reason);
        failure.value = estimate;
        return failure;
    }

    std::vector<double> residuals;
    residuals.reserve(currentPoints.size());
    for (std::size_t i = 0; i < currentPoints.size(); ++i) {
        residuals.push_back(residualFor(initialTransform.value, currentPoints[i], previousPoints[i]));
    }

    std::vector<double> sortedResiduals = residuals;
    std::sort(sortedResiduals.begin(), sortedResiduals.end());
    const std::size_t percentileIndex = std::min(
        sortedResiduals.size() - 1U,
        static_cast<std::size_t>(std::floor(options.trimResidualPercentile *
                                            static_cast<double>(sortedResiduals.size() - 1U))));
    const double rawThreshold = sortedResiduals[percentileIndex] * 1.5;
    const double trimThreshold = std::clamp(rawThreshold,
                                           options.minTrimResidualMm,
                                           options.maxTrimResidualMm);

    std::vector<Eigen::Vector3f> trimmedCurrent;
    std::vector<Eigen::Vector3f> trimmedPrevious;
    trimmedCurrent.reserve(currentPoints.size());
    trimmedPrevious.reserve(previousPoints.size());
    for (std::size_t i = 0; i < currentPoints.size(); ++i) {
        if (residuals[i] <= trimThreshold) {
            trimmedCurrent.push_back(currentPoints[i]);
            trimmedPrevious.push_back(previousPoints[i]);
        }
    }

    const bool canUseTrimmed =
        trimmedCurrent.size() >= static_cast<std::size_t>(options.minCorrespondences);
    const auto& finalCurrent = canUseTrimmed ? trimmedCurrent : currentPoints;
    const auto& finalPrevious = canUseTrimmed ? trimmedPrevious : previousPoints;

    auto finalTransform = estimateRigidTransform(finalCurrent, finalPrevious);
    if (!finalTransform) {
        auto failure = TrackingResult<RigidPoseEstimate>::failure(finalTransform.code,
                                                                  kModule,
                                                                  finalTransform.error.reason);
        failure.value = estimate;
        return failure;
    }

    double squaredResidualSum = 0.0;
    int accepted = 0;
    for (std::size_t i = 0; i < finalCurrent.size(); ++i) {
        const double residual = residualFor(finalTransform.value, finalCurrent[i], finalPrevious[i]);
        squaredResidualSum += residual * residual;
        ++accepted;
    }
    estimate.currentToPrevious = finalTransform.value;
    estimate.inlierCount = accepted;
    estimate.residual =
        accepted > 0 ? std::sqrt(squaredResidualSum / static_cast<double>(accepted)) : 0.0;

    if (estimate.residual > options.maxAcceptedResidualMm) {
        auto failure = TrackingResult<RigidPoseEstimate>::failure(TrackingStatusCode::ComputeFailed,
                                                                  kModule,
                                                                  "LK 3D rigid residual is too high");
        failure.value = estimate;
        return failure;
    }

    return TrackingResult<RigidPoseEstimate>::success(estimate);
}

TrackingResult<RigidPoseEstimate> estimateLkRigidMotion(
    const SurfaceFrame& previousFrame,
    const SurfaceFrame& currentFrame,
    const SequentialSurfacePoseProviderOptions& options)
{
    RigidPoseEstimate emptyEstimate;
    auto previousAccess = buildImageAccess(previousFrame);
    auto currentAccess = buildImageAccess(currentFrame);
    if (!previousAccess || !currentAccess) {
        auto failure = TrackingResult<RigidPoseEstimate>::failure(TrackingStatusCode::InvalidInput,
                                                                  kModule,
                                                                  "ordered frames are required for LK pose estimation");
        failure.value = emptyEstimate;
        return failure;
    }
    if (previousAccess.value.width != currentAccess.value.width ||
        previousAccess.value.height != currentAccess.value.height) {
        auto failure = TrackingResult<RigidPoseEstimate>::failure(TrackingStatusCode::InvalidInput,
                                                                  kModule,
                                                                  "LK pose estimation requires matching image extents");
        failure.value = emptyEstimate;
        return failure;
    }

    std::vector<cv::Point2f> previousPoints;
    cv::goodFeaturesToTrack(previousAccess.value.gray,
                            previousPoints,
                            options.maxLkFeatures,
                            options.lkQualityLevel,
                            options.lkMinDistancePx,
                            previousAccess.value.mask);
    if (previousPoints.size() < static_cast<std::size_t>(options.minCorrespondences)) {
        auto failure = TrackingResult<RigidPoseEstimate>::failure(TrackingStatusCode::InvalidInput,
                                                                  kModule,
                                                                  "not enough LK features");
        failure.value = emptyEstimate;
        return failure;
    }

    std::vector<cv::Point2f> currentPoints2d;
    std::vector<unsigned char> forwardStatus;
    std::vector<float> forwardError;
    const cv::Size window(options.lkWindowSizePx, options.lkWindowSizePx);
    cv::calcOpticalFlowPyrLK(previousAccess.value.gray,
                             currentAccess.value.gray,
                             previousPoints,
                             currentPoints2d,
                             forwardStatus,
                             forwardError,
                             window,
                             options.lkMaxLevel);

    std::vector<cv::Point2f> backwardPoints;
    std::vector<unsigned char> backwardStatus;
    std::vector<float> backwardError;
    cv::calcOpticalFlowPyrLK(currentAccess.value.gray,
                             previousAccess.value.gray,
                             currentPoints2d,
                             backwardPoints,
                             backwardStatus,
                             backwardError,
                             window,
                             options.lkMaxLevel);

    std::vector<Eigen::Vector3f> currentPoints3d;
    std::vector<Eigen::Vector3f> previousPoints3d;
    int trackedCount = 0;
    for (std::size_t i = 0; i < previousPoints.size(); ++i) {
        if (i >= forwardStatus.size() || i >= backwardStatus.size() ||
            forwardStatus[i] == 0U || backwardStatus[i] == 0U) {
            continue;
        }
        ++trackedCount;

        const cv::Point2f& previousPoint2d = previousPoints[i];
        const cv::Point2f& currentPoint2d = currentPoints2d[i];
        const cv::Point2f& backwardPoint2d = backwardPoints[i];
        const double fbError = cv::norm(previousPoint2d - backwardPoint2d);
        if (fbError > options.maxForwardBackwardErrorPx) {
            continue;
        }

        const int px = static_cast<int>(std::lround(previousPoint2d.x));
        const int py = static_cast<int>(std::lround(previousPoint2d.y));
        const int cx = static_cast<int>(std::lround(currentPoint2d.x));
        const int cy = static_cast<int>(std::lround(currentPoint2d.y));
        if (px < 0 || py < 0 || cx < 0 || cy < 0 ||
            px >= previousAccess.value.width || cx >= currentAccess.value.width ||
            py >= previousAccess.value.height || cy >= currentAccess.value.height) {
            continue;
        }
        if (!validityAt(previousAccess.value.validity,
                        previousAccess.value.validityChannels,
                        previousAccess.value.width,
                        px,
                        py) ||
            !validityAt(currentAccess.value.validity,
                        currentAccess.value.validityChannels,
                        currentAccess.value.width,
                        cx,
                        cy)) {
            continue;
        }

        const Eigen::Vector3f previousPoint3d = pointAt(previousAccess.value, px, py);
        const Eigen::Vector3f currentPoint3d = pointAt(currentAccess.value, cx, cy);
        if (!isFinitePoint(previousPoint3d) || !isFinitePoint(currentPoint3d)) {
            continue;
        }
        if ((previousPoint3d - currentPoint3d).norm() >
            static_cast<float>(options.maxRawPairDistanceMm)) {
            continue;
        }

        currentPoints3d.push_back(currentPoint3d);
        previousPoints3d.push_back(previousPoint3d);
    }

    auto estimate = robustRigidEstimate(currentPoints3d, previousPoints3d, options);
    estimate.value.trackedCount = trackedCount;
    if (!estimate) {
        return estimate;
    }
    estimate.value.candidateCount = static_cast<int>(currentPoints3d.size());
    estimate.value.inlierCount = estimate.value.inlierCount;
    auto success = TrackingResult<RigidPoseEstimate>::success(estimate.value);
    success.value.trackedCount = trackedCount;
    success.value.candidateCount = static_cast<int>(currentPoints3d.size());
    success.value.inlierCount = estimate.value.inlierCount;
    return success;
}

TrackingResult<RigidPoseEstimate> estimateOrderedRigidMotion(
    const SurfaceFrame& previousFrame,
    const SurfaceFrame& currentFrame,
    const SequentialSurfacePoseProviderOptions& options)
{
    RigidPoseEstimate emptyEstimate;
    auto previousAccess = buildImageAccess(previousFrame);
    auto currentAccess = buildImageAccess(currentFrame);
    if (!previousAccess || !currentAccess ||
        previousAccess.value.width != currentAccess.value.width ||
        previousAccess.value.height != currentAccess.value.height) {
        auto failure = TrackingResult<RigidPoseEstimate>::failure(
            TrackingStatusCode::InvalidInput,
            kModule,
            "ordered 3D fallback requires matching ordered frames");
        failure.value = emptyEstimate;
        return failure;
    }

    const int stride = std::max(options.orderedFallbackStridePx, 1);
    std::vector<Eigen::Vector3f> currentPoints3d;
    std::vector<Eigen::Vector3f> previousPoints3d;
    currentPoints3d.reserve(static_cast<std::size_t>(options.maxOrderedFallbackPairs));
    previousPoints3d.reserve(static_cast<std::size_t>(options.maxOrderedFallbackPairs));

    for (int y = 0; y < previousAccess.value.height; y += stride) {
        for (int x = 0; x < previousAccess.value.width; x += stride) {
            if (static_cast<int>(currentPoints3d.size()) >= options.maxOrderedFallbackPairs) {
                break;
            }
            if (!validityAt(previousAccess.value.validity,
                            previousAccess.value.validityChannels,
                            previousAccess.value.width,
                            x,
                            y) ||
                !validityAt(currentAccess.value.validity,
                            currentAccess.value.validityChannels,
                            currentAccess.value.width,
                            x,
                            y)) {
                continue;
            }

            const Eigen::Vector3f previousPoint = pointAt(previousAccess.value, x, y);
            const Eigen::Vector3f currentPoint = pointAt(currentAccess.value, x, y);
            if (!isFinitePoint(previousPoint) || !isFinitePoint(currentPoint)) {
                continue;
            }
            if ((previousPoint - currentPoint).norm() >
                static_cast<float>(options.maxRawPairDistanceMm)) {
                continue;
            }
            currentPoints3d.push_back(currentPoint);
            previousPoints3d.push_back(previousPoint);
        }
    }

    auto estimate = robustRigidEstimate(currentPoints3d, previousPoints3d, options);
    if (!estimate) {
        return estimate;
    }
    estimate.value.trackedCount = 0;
    estimate.value.candidateCount = static_cast<int>(currentPoints3d.size());
    return estimate;
}

double confidenceFor(const RigidPoseEstimate& estimate,
                     const SequentialSurfacePoseProviderOptions& options)
{
    if (estimate.candidateCount <= 0) {
        return 0.0;
    }
    const double inlierRatio = static_cast<double>(estimate.inlierCount) /
                               static_cast<double>(estimate.candidateCount);
    const double residualScore =
        std::clamp(1.0 - estimate.residual / std::max(options.maxAcceptedResidualMm, 1.0),
                   0.0,
                   1.0);
    return std::clamp(inlierRatio * residualScore, 0.0, 1.0);
}

TrackingResult<std::vector<SurfacePoseResult>> poseVectorFailure(
    const TrackingResult<SurfacePoseResult>& result)
{
    auto failure =
        TrackingResult<std::vector<SurfacePoseResult>>::failure(
            result.code,
            result.error.module,
            result.error.reason,
            result.error.legacyCode);
    failure.value = {};
    return failure;
}

} // namespace

SequentialSurfacePoseProvider::SequentialSurfacePoseProvider(
    SequentialSurfacePoseProviderOptions options)
    : options_(options)
{
}

SequentialSurfacePoseProvider::~SequentialSurfacePoseProvider() = default;

TrackingResult<SurfacePoseResult> SequentialSurfacePoseProvider::estimate(
    const SurfacePoseRequest& request)
{
    return estimatePrimary(request, true);
}

TrackingResult<std::vector<SurfacePoseResult>> SequentialSurfacePoseProvider::estimateCandidates(
    const SurfacePoseRequest& request)
{
    ScopedSeconds estimateTimer(summary_.estimateCandidatesSeconds);
    auto primaryCandidatesResult = estimateCandidatesPrimary(request, true);
    std::vector<SurfacePoseResult> candidates;
    if (primaryCandidatesResult) {
        candidates = std::move(primaryCandidatesResult.value);
    }

    bool trackingOnlySucceeded = false;
    SurfacePoseResult trackingOnlyPose;
    const bool canUseTrackingOnly =
        options_.useTrackingOnlyPriorChain &&
        request.frame != nullptr &&
        !request.forceParticleFallback &&
        hasTrackingOnlyPreviousFrame_ &&
        trackingOnlyPreviousFrame_.has_value();
    if (canUseTrackingOnly) {
        const Eigen::Vector3f* trackingOnlyCentroid =
            hasTrackingOnlyPreviousCentroid_ ? &trackingOnlyPreviousCentroid_
                                             : nullptr;
        auto trackingOnlyResult = estimateFromAnchor(*request.frame,
                                                     trackingOnlyPreviousFrame_->frame,
                                                     trackingOnlyPreviousFrameToMapPose_,
                                                     trackingOnlyCentroid,
                                                     request.useLkCandidate,
                                                     false,
                                                     false,
                                                     false);
        if (trackingOnlyResult) {
            trackingOnlyResult.value.trackingOnlyChain = true;
            trackingOnlyPose = trackingOnlyResult.value;
            trackingOnlySucceeded = true;
            const bool duplicate =
                std::any_of(candidates.begin(),
                            candidates.end(),
                            [&](const SurfacePoseResult& candidate) {
                                return posesNearlyEqual(
                                    candidate.frameToMapPose,
                                    trackingOnlyResult.value.frameToMapPose);
                            });
            if (!duplicate) {
                candidates.push_back(trackingOnlyResult.value);
                ++summary_.trackingOnlyPriorChainFrameCount;
            }
        }
    }

    if (options_.useTrackingOnlyPriorChain) {
        if (trackingOnlySucceeded) {
            advanceTrackingOnlyFrame(*request.frame,
                                     trackingOnlyPose.frameToMapPose);
        } else if (!candidates.empty() && candidates.front().poseValid) {
            advanceTrackingOnlyFrame(*request.frame,
                                     candidates.front().frameToMapPose);
        }
    }

    if (!candidates.empty()) {
        return TrackingResult<std::vector<SurfacePoseResult>>::success(
            std::move(candidates));
    }

    auto failure = TrackingResult<std::vector<SurfacePoseResult>>::failure(
        primaryCandidatesResult.code,
        primaryCandidatesResult.error.module,
        primaryCandidatesResult.error.reason,
        primaryCandidatesResult.error.legacyCode);
    failure.value = {};
    return failure;
}

TrackingResult<SurfacePoseResult> SequentialSurfacePoseProvider::estimatePrimary(
    const SurfacePoseRequest& request,
    bool countProcessed)
{
    ScopedSeconds estimateTimer(summary_.estimatePrimarySeconds);
    if (countProcessed) {
        ++summary_.processedFrameCount;
    }
    if (request.frame == nullptr) {
        recordFailure();
        return TrackingResult<SurfacePoseResult>::failure(TrackingStatusCode::InvalidInput,
                                                          kModule,
                                                          "surface pose request frame is missing");
    }

    if (!hasPreviousFrame_ || !previousFrame_.has_value()) {
        return estimateFirstFrame(*request.frame);
    }

    if (request.forceParticleFallback) {
        if (!options_.useLegacyParticleFallback) {
            auto failure = TrackingResult<SurfacePoseResult>::failure(
                TrackingStatusCode::ComputeFailed,
                kModule,
                "forced legacy particle fallback is disabled");
            failure.value.frameId = request.frame->frameId();
            recordFailure();
            return failure;
        }
        return estimateLegacyParticleFallback(*request.frame,
                                              "forced recovery particle prior",
                                              true);
    }

    return estimateFromPrevious(*request.frame,
                                request.useLkCandidate,
                                request.allowParticleFallback &&
                                    request.allowLargeStepParticleFallback,
                                request.allowParticleFallback &&
                                    request.allowLowConfidenceParticleFallback);
}

TrackingResult<std::vector<SurfacePoseResult>>
SequentialSurfacePoseProvider::estimateCandidatesPrimary(
    const SurfacePoseRequest& request,
    bool countProcessed)
{
    ScopedSeconds estimateTimer(summary_.estimatePrimarySeconds);
    if (countProcessed) {
        ++summary_.processedFrameCount;
    }
    if (request.frame == nullptr) {
        recordFailure();
        auto failure =
            TrackingResult<std::vector<SurfacePoseResult>>::failure(
                TrackingStatusCode::InvalidInput,
                kModule,
                "surface pose request frame is missing");
        failure.value = {};
        return failure;
    }

    if (!hasPreviousFrame_ || !previousFrame_.has_value()) {
        auto firstFrame = estimateFirstFrame(*request.frame);
        if (firstFrame) {
            return TrackingResult<std::vector<SurfacePoseResult>>::success(
                {firstFrame.value});
        }
        auto failure =
            TrackingResult<std::vector<SurfacePoseResult>>::failure(
                firstFrame.code,
                firstFrame.error.module,
                firstFrame.error.reason,
                firstFrame.error.legacyCode);
        failure.value = {};
        return failure;
    }

    if (request.forceParticleFallback) {
        if (!options_.useLegacyParticleFallback) {
            recordFailure();
            auto failure =
                TrackingResult<std::vector<SurfacePoseResult>>::failure(
                    TrackingStatusCode::ComputeFailed,
                    kModule,
                    "forced legacy particle fallback is disabled");
            failure.value = {};
            return failure;
        }
        auto particle = estimateLegacyParticleFallback(
            *request.frame,
            "forced recovery particle prior",
            true);
        if (particle) {
            return TrackingResult<std::vector<SurfacePoseResult>>::success(
                {particle.value});
        }
        auto failure =
            TrackingResult<std::vector<SurfacePoseResult>>::failure(
                particle.code,
                particle.error.module,
                particle.error.reason,
                particle.error.legacyCode);
        failure.value = {};
        return failure;
    }

    return estimateCandidatesFromPrevious(
        *request.frame,
        request.useLkCandidate,
        request.allowParticleFallback && request.allowLargeStepParticleFallback,
        request.allowParticleFallback &&
            request.allowLowConfidenceParticleFallback);
}

const char* SequentialSurfacePoseProvider::modeName() const noexcept
{
    return "sequential-lk-particle-cv-surface-rigid";
}

TrackingStatusCode SequentialSurfacePoseProvider::notifyFrameAccepted(
    const SurfaceFrame& frame,
    const Eigen::Matrix4f& frameToMapPose)
{
    ScopedSeconds timer(summary_.notifyAcceptedSeconds);
    commitAcceptedFrame(frame, frameToMapPose);
    return TrackingStatusCode::Ok;
}

TrackingStatusCode SequentialSurfacePoseProvider::notifyFrameAccepted(
    const RetainedSurfaceFrame& frame,
    const Eigen::Matrix4f& frameToMapPose)
{
    ScopedSeconds timer(summary_.notifyAcceptedSeconds);
    commitAcceptedFrame(frame, frameToMapPose);
    return TrackingStatusCode::Ok;
}

const SequentialSurfacePoseProviderSummary& SequentialSurfacePoseProvider::summary() const noexcept
{
    return summary_;
}

void SequentialSurfacePoseProvider::reset() noexcept
{
    summary_ = {};
    hasPreviousFrame_ = false;
    hasPreviousCentroid_ = false;
    previousFrame_.reset();
    previousFrameToMapPose_ = Eigen::Matrix4f::Identity();
    lastAcceptedFrameToMapPose_ = Eigen::Matrix4f::Identity();
    lastAcceptedCurrentToPrevious_ = Eigen::Matrix4f::Identity();
    hasLastAcceptedRelativeMotion_ = false;
    hasAcceptedFrame_ = false;
    previousCentroid_ = Eigen::Vector3f::Zero();
    hasTrackingOnlyPreviousFrame_ = false;
    hasTrackingOnlyPreviousCentroid_ = false;
    trackingOnlyPreviousFrame_.reset();
    trackingOnlyPreviousFrameToMapPose_ = Eigen::Matrix4f::Identity();
    trackingOnlyPreviousCentroid_ = Eigen::Vector3f::Zero();
    legacyParticleAdapter_.reset();
}

TrackingResult<SurfacePoseResult> SequentialSurfacePoseProvider::estimateFirstFrame(
    const SurfaceFrame& frame)
{
    SurfacePoseResult result;
    result.frameId = frame.frameId();
    result.frameToMapPose = Eigen::Matrix4f::Identity();
    result.poseValid = true;
    result.priorSource = MotionPriorSource::ConstantVelocity;
    result.referenceSource = ReferenceSource::Cached;
    result.confidence = 1.0;
    result.residual = 0.0;
    result.overlap = 1.0;

    ++summary_.identityFrameCount;
    recordEstimateResult(frame, result);
    return TrackingResult<SurfacePoseResult>::success(result);
}

TrackingResult<SurfacePoseResult> SequentialSurfacePoseProvider::estimateFromPrevious(
    const SurfaceFrame& frame,
    bool useLkCandidate,
    bool allowLargeStepParticleFallback,
    bool allowLowConfidenceParticleFallback)
{
    const Eigen::Vector3f* centroid =
        hasPreviousCentroid_ ? &previousCentroid_ : nullptr;
    return estimateFromAnchor(frame,
                              previousFrame_->frame,
                              previousFrameToMapPose_,
                              centroid,
                              useLkCandidate,
                              allowLargeStepParticleFallback,
                              allowLowConfidenceParticleFallback,
                              true);
}

TrackingResult<std::vector<SurfacePoseResult>>
SequentialSurfacePoseProvider::estimateCandidatesFromPrevious(
    const SurfaceFrame& frame,
    bool useLkCandidate,
    bool allowLargeStepParticleFallback,
    bool allowLowConfidenceParticleFallback)
{
    const Eigen::Vector3f* centroid =
        hasPreviousCentroid_ ? &previousCentroid_ : nullptr;
    return estimateCandidatesFromAnchor(frame,
                                        previousFrame_->frame,
                                        previousFrameToMapPose_,
                                        centroid,
                                        useLkCandidate,
                                        allowLargeStepParticleFallback,
                                        allowLowConfidenceParticleFallback,
                                        true);
}

TrackingResult<SurfacePoseResult> SequentialSurfacePoseProvider::estimateFromAnchor(
    const SurfaceFrame& frame,
    const SurfaceFrame& previousFrame,
    const Eigen::Matrix4f& previousFrameToMapPose,
    const Eigen::Vector3f* previousCentroid,
    bool useLkCandidate,
    bool allowLargeStepParticleFallback,
    bool allowLowConfidenceParticleFallback,
    bool recordSummary)
{
    ScopedSeconds anchorTimer(summary_.estimateFromAnchorSeconds);
    TrackingResult<RigidPoseEstimate> lkEstimate =
        TrackingResult<RigidPoseEstimate>::failure(
            TrackingStatusCode::NotImplemented,
            kModule,
            "LK candidate disabled by motion-prior request");
    if (useLkCandidate) {
        ScopedSeconds lkTimer(summary_.lkEstimateSeconds);
        lkEstimate = estimateLkRigidMotion(previousFrame, frame, options_);
    }
    if (useLkCandidate && lkEstimate) {
        const double confidence = confidenceFor(lkEstimate.value, options_);
        if (confidence >= options_.minAcceptedConfidence &&
            isAcceptedRelativeMotion(lkEstimate.value.currentToPrevious)) {
            const double lkStepMm = static_cast<double>(
                lkEstimate.value.currentToPrevious.block<3, 1>(0, 3).norm());
            if (options_.useLegacyParticleFallback &&
                allowLargeStepParticleFallback &&
                options_.largeLkStepParticleFallbackThresholdMm > 0.0 &&
                lkStepMm > options_.largeLkStepParticleFallbackThresholdMm) {
                auto particleFallback = estimateLegacyParticleFallback(
                    frame,
                    previousFrame,
                    previousFrameToMapPose,
                    "LK accepted but exceeded large-step particle arbitration threshold",
                    false,
                    recordSummary);
                if (particleFallback) {
                    return particleFallback;
                }
            }
            SurfacePoseResult result;
            result.frameId = frame.frameId();
            result.frameToMapPose = previousFrameToMapPose * lkEstimate.value.currentToPrevious;
            result.poseValid = true;
            result.priorSource = MotionPriorSource::Lk;
            result.referenceSource = ReferenceSource::Cached;
            result.confidence = confidence;
            result.residual = lkEstimate.value.residual;
            result.overlap = lkEstimate.value.candidateCount > 0
                ? static_cast<double>(lkEstimate.value.inlierCount) /
                      static_cast<double>(lkEstimate.value.candidateCount)
                : 0.0;
            result.correspondenceCount = lkEstimate.value.candidateCount;
            result.lkTrackedCount = lkEstimate.value.trackedCount;
            result.lkInlierCount = lkEstimate.value.inlierCount;

            if (recordSummary) {
                ++summary_.lkAcceptedFrameCount;
                recordEstimateResult(frame, result);
            }
            return TrackingResult<SurfacePoseResult>::success(result);
        }
        if (recordSummary &&
            !isAcceptedRelativeMotion(lkEstimate.value.currentToPrevious)) {
            ++summary_.rejectedMotionFrameCount;
        }
    }

    if (options_.useOrderedRigidFallback) {
        auto orderedFallback = estimateOrderedRigidFallback(frame,
                                                            previousFrame,
                                                            previousFrameToMapPose,
                                                            recordSummary);
        if (orderedFallback) {
            return orderedFallback;
        }
    }

    const char* reason = useLkCandidate
        ? (lkEstimate ? "LK confidence below threshold"
                      : lkEstimate.error.reason.c_str())
        : "LK candidate disabled by motion-prior request";
    if (options_.useLegacyParticleFallback &&
        allowLowConfidenceParticleFallback) {
        auto particleFallback = estimateLegacyParticleFallback(frame,
                                                              previousFrame,
                                                              previousFrameToMapPose,
                                                              reason,
                                                              false,
                                                              recordSummary);
        if (particleFallback) {
            return particleFallback;
        }
    }

    auto constantVelocity = estimateConstantVelocityFallback(frame,
                                                            previousFrameToMapPose,
                                                            reason,
                                                            recordSummary);
    if (constantVelocity) {
        return constantVelocity;
    }

    if (previousCentroid != nullptr) {
        return estimateCentroidFallback(frame,
                                        *previousCentroid,
                                        previousFrameToMapPose,
                                        reason,
                                        recordSummary);
    }
    if (recordSummary) {
        return estimateCentroidFallback(frame, reason);
    }

    auto failure = TrackingResult<SurfacePoseResult>::failure(
        TrackingStatusCode::ComputeFailed,
        kModule,
        "tracking-only prior chain has no previous centroid");
    failure.value.frameId = frame.frameId();
    return failure;
}

TrackingResult<std::vector<SurfacePoseResult>>
SequentialSurfacePoseProvider::estimateCandidatesFromAnchor(
    const SurfaceFrame& frame,
    const SurfaceFrame& previousFrame,
    const Eigen::Matrix4f& previousFrameToMapPose,
    const Eigen::Vector3f* previousCentroid,
    bool useLkCandidate,
    bool allowLargeStepParticleFallback,
    bool allowLowConfidenceParticleFallback,
    bool recordSummary)
{
    ScopedSeconds anchorTimer(summary_.estimateFromAnchorSeconds);
    TrackingResult<RigidPoseEstimate> lkEstimate =
        TrackingResult<RigidPoseEstimate>::failure(
            TrackingStatusCode::NotImplemented,
            kModule,
            "LK candidate disabled by motion-prior request");
    if (useLkCandidate) {
        ScopedSeconds lkTimer(summary_.lkEstimateSeconds);
        lkEstimate = estimateLkRigidMotion(previousFrame, frame, options_);
    }
    if (useLkCandidate && lkEstimate) {
        const double confidence = confidenceFor(lkEstimate.value, options_);
        if (confidence >= options_.minAcceptedConfidence &&
            isAcceptedRelativeMotion(lkEstimate.value.currentToPrevious)) {
            SurfacePoseResult lkResult;
            lkResult.frameId = frame.frameId();
            lkResult.frameToMapPose =
                previousFrameToMapPose * lkEstimate.value.currentToPrevious;
            lkResult.poseValid = true;
            lkResult.priorSource = MotionPriorSource::Lk;
            lkResult.referenceSource = ReferenceSource::Cached;
            lkResult.confidence = confidence;
            lkResult.residual = lkEstimate.value.residual;
            lkResult.overlap = lkEstimate.value.candidateCount > 0
                ? static_cast<double>(lkEstimate.value.inlierCount) /
                      static_cast<double>(lkEstimate.value.candidateCount)
                : 0.0;
            lkResult.correspondenceCount = lkEstimate.value.candidateCount;
            lkResult.lkTrackedCount = lkEstimate.value.trackedCount;
            lkResult.lkInlierCount = lkEstimate.value.inlierCount;

            const double lkStepMm = static_cast<double>(
                lkEstimate.value.currentToPrevious.block<3, 1>(0, 3).norm());
            if (options_.useLegacyParticleFallback &&
                allowLargeStepParticleFallback &&
                options_.largeLkStepParticleFallbackThresholdMm > 0.0 &&
                lkStepMm > options_.largeLkStepParticleFallbackThresholdMm) {
                auto particleFallback = estimateLegacyParticleFallback(
                    frame,
                    previousFrame,
                    previousFrameToMapPose,
                    "LK accepted but exceeded large-step particle arbitration threshold",
                    false,
                    recordSummary);
                if (particleFallback) {
                    std::vector<SurfacePoseResult> candidates;
                    candidates.push_back(particleFallback.value);
                    candidates.push_back(lkResult);
                    return TrackingResult<std::vector<SurfacePoseResult>>::success(
                        std::move(candidates));
                }
            }

            if (recordSummary) {
                ++summary_.lkAcceptedFrameCount;
                recordEstimateResult(frame, lkResult);
            }
            return TrackingResult<std::vector<SurfacePoseResult>>::success(
                {lkResult});
        }
        if (recordSummary &&
            !isAcceptedRelativeMotion(lkEstimate.value.currentToPrevious)) {
            ++summary_.rejectedMotionFrameCount;
        }
    }

    const char* reason = useLkCandidate
        ? (lkEstimate ? "LK confidence below threshold"
                      : lkEstimate.error.reason.c_str())
        : "LK candidate disabled by motion-prior request";

    std::vector<SurfacePoseResult> fallbackCandidates;
    TrackingResult<SurfacePoseResult> fallbackFailure =
        TrackingResult<SurfacePoseResult>::failure(
            TrackingStatusCode::ComputeFailed,
            kModule,
            "no motion-prior fallback candidate succeeded");
    fallbackFailure.value.frameId = frame.frameId();
    const auto recordThisFallback = [&]() noexcept {
        return recordSummary && fallbackCandidates.empty();
    };
    const auto appendFallbackCandidate =
        [&](TrackingResult<SurfacePoseResult> candidate) {
            if (candidate) {
                fallbackCandidates.push_back(std::move(candidate.value));
            } else {
                fallbackFailure = std::move(candidate);
            }
        };

    if (options_.useOrderedRigidFallback) {
        appendFallbackCandidate(estimateOrderedRigidFallback(frame,
                                                             previousFrame,
                                                             previousFrameToMapPose,
                                                             recordThisFallback()));
    }

    if (options_.useLegacyParticleFallback &&
        allowLowConfidenceParticleFallback) {
        appendFallbackCandidate(estimateLegacyParticleFallback(frame,
                                                               previousFrame,
                                                               previousFrameToMapPose,
                                                               reason,
                                                               false,
                                                               recordThisFallback()));
    }

    appendFallbackCandidate(estimateConstantVelocityFallback(frame,
                                                             previousFrameToMapPose,
                                                             reason,
                                                             recordThisFallback()));

    TrackingResult<SurfacePoseResult> centroid =
        TrackingResult<SurfacePoseResult>::failure(
            TrackingStatusCode::ComputeFailed,
            kModule,
            "tracking-only prior chain has no previous centroid");
    centroid.value.frameId = frame.frameId();
    if (previousCentroid != nullptr) {
        centroid = estimateCentroidFallback(frame,
                                            *previousCentroid,
                                            previousFrameToMapPose,
                                            reason,
                                            recordThisFallback());
    } else if (recordSummary && fallbackCandidates.empty()) {
        centroid = estimateCentroidFallback(frame, reason);
    }
    appendFallbackCandidate(std::move(centroid));

    if (!fallbackCandidates.empty()) {
        return TrackingResult<std::vector<SurfacePoseResult>>::success(
            std::move(fallbackCandidates));
    }

    return poseVectorFailure(fallbackFailure);
}

TrackingResult<SurfacePoseResult> SequentialSurfacePoseProvider::estimateOrderedRigidFallback(
    const SurfaceFrame& frame)
{
    return estimateOrderedRigidFallback(frame,
                                        previousFrame_->frame,
                                        previousFrameToMapPose_,
                                        true);
}

TrackingResult<SurfacePoseResult> SequentialSurfacePoseProvider::estimateOrderedRigidFallback(
    const SurfaceFrame& frame,
    const SurfaceFrame& previousFrame,
    const Eigen::Matrix4f& previousFrameToMapPose,
    bool recordSummary)
{
    auto rigidEstimate = estimateOrderedRigidMotion(previousFrame, frame, options_);
    if (!rigidEstimate) {
        auto failure = TrackingResult<SurfacePoseResult>::failure(rigidEstimate.code,
                                                                  kModule,
                                                                  rigidEstimate.error.reason);
        failure.value.frameId = frame.frameId();
        return failure;
    }

    const double confidence = confidenceFor(rigidEstimate.value, options_);
    if (confidence < options_.minAcceptedConfidence) {
        auto failure = TrackingResult<SurfacePoseResult>::failure(
            TrackingStatusCode::ComputeFailed,
            kModule,
            "ordered 3D fallback confidence below threshold");
        failure.value.frameId = frame.frameId();
        return failure;
    }
    if (!isAcceptedRelativeMotion(rigidEstimate.value.currentToPrevious)) {
        if (recordSummary) {
            ++summary_.rejectedMotionFrameCount;
        }
        auto failure = TrackingResult<SurfacePoseResult>::failure(
            TrackingStatusCode::ComputeFailed,
            kModule,
            "ordered 3D fallback motion exceeds frame-to-frame prior bounds");
        failure.value.frameId = frame.frameId();
        return failure;
    }

    SurfacePoseResult result;
    result.frameId = frame.frameId();
    result.frameToMapPose = previousFrameToMapPose * rigidEstimate.value.currentToPrevious;
    result.poseValid = true;
    result.priorSource = MotionPriorSource::SurfaceCorrespondence;
    result.referenceSource = ReferenceSource::Cached;
    result.confidence = confidence;
    result.residual = rigidEstimate.value.residual;
    result.overlap = rigidEstimate.value.candidateCount > 0
        ? static_cast<double>(rigidEstimate.value.inlierCount) /
              static_cast<double>(rigidEstimate.value.candidateCount)
        : 0.0;
    result.correspondenceCount = rigidEstimate.value.candidateCount;
    result.lkTrackedCount = 0;
    result.lkInlierCount = rigidEstimate.value.inlierCount;

    if (recordSummary) {
        ++summary_.orderedRigidFallbackFrameCount;
        recordEstimateResult(frame, result);
    }
    return TrackingResult<SurfacePoseResult>::success(result);
}

TrackingResult<SurfacePoseResult> SequentialSurfacePoseProvider::estimateLegacyParticleFallback(
    const SurfaceFrame& frame,
    const char* reason,
    bool forcedRecovery)
{
    return estimateLegacyParticleFallback(frame,
                                          previousFrame_->frame,
                                          previousFrameToMapPose_,
                                          reason,
                                          forcedRecovery,
                                          true);
}

TrackingResult<SurfacePoseResult> SequentialSurfacePoseProvider::estimateLegacyParticleFallback(
    const SurfaceFrame& frame,
    const SurfaceFrame& previousFrame,
    const Eigen::Matrix4f& previousFrameToMapPose,
    const char* reason,
    bool forcedRecovery,
    bool recordSummary)
{
    ScopedSeconds timer(summary_.legacyParticleFallbackSeconds);
    (void)reason;
    if (!legacyParticleAdapter_) {
        legacyParticleAdapter_ =
            std::make_unique<LegacyParticlePoseAdapter>(
                legacyParticleOptions(options_));
    }

    LegacyParticlePoseRequest particleRequest;
    particleRequest.frameId = frame.frameId();
    particleRequest.currentFrame = &frame;
    particleRequest.previousFrame = &previousFrame;
    particleRequest.previousFrameToMapPose = previousFrameToMapPose;
    particleRequest.forcedRecovery = forcedRecovery;

    auto particleResult = legacyParticleAdapter_->estimate(particleRequest);
    const auto& adapterSummary = legacyParticleAdapter_->summary();
    summary_.legacyParticleAttemptCount = adapterSummary.attemptCount;
    summary_.legacyParticleSuccessCount = adapterSummary.successCount;
    summary_.legacyParticleFailedCount = adapterSummary.failedCount;
    summary_.legacyParticleFixedPointImageSeconds =
        adapterSummary.fixedPointImageSeconds;
    summary_.legacyParticleMovingPointImageSeconds =
        adapterSummary.movingPointImageSeconds;
    summary_.legacyParticleTrackSeconds = adapterSummary.particleTrackSeconds;
    summary_.legacyParticleDataPrepareSeconds =
        adapterSummary.particleDataPrepareSeconds;
    summary_.legacyParticleSeedSeconds = adapterSummary.particleSeedSeconds;
    summary_.legacyParticleRoughSearchSeconds =
        adapterSummary.particleRoughSearchSeconds;
    summary_.legacyParticleRoughSelectSeconds =
        adapterSummary.particleRoughSelectSeconds;
    summary_.legacyParticleResampleGenerateSeconds =
        adapterSummary.particleResampleGenerateSeconds;
    summary_.legacyParticleResampleSearchSeconds =
        adapterSummary.particleResampleSearchSeconds;
    summary_.legacyParticleResampleSelectSeconds =
        adapterSummary.particleResampleSelectSeconds;
    summary_.legacyParticleFineSearchSeconds =
        adapterSummary.particleFineSearchSeconds;
    summary_.legacyParticleFinalSelectSeconds =
        adapterSummary.particleFinalSelectSeconds;
    if (!particleResult) {
        if (recordSummary &&
            particleResult.error.reason.find("exceeds") != std::string::npos) {
            ++summary_.rejectedMotionFrameCount;
        }
        return particleResult;
    }

    if (recordSummary) {
        ++summary_.legacyParticleFallbackFrameCount;
        summary_.lastParticleResidual = particleResult.value.residual;
        recordEstimateResult(frame, particleResult.value);
    }
    return particleResult;
}

TrackingResult<SurfacePoseResult> SequentialSurfacePoseProvider::estimateConstantVelocityFallback(
    const SurfaceFrame& frame,
    const char* reason)
{
    return estimateConstantVelocityFallback(frame,
                                            previousFrameToMapPose_,
                                            reason,
                                            true);
}

TrackingResult<SurfacePoseResult> SequentialSurfacePoseProvider::estimateConstantVelocityFallback(
    const SurfaceFrame& frame,
    const Eigen::Matrix4f& previousFrameToMapPose,
    const char* reason,
    bool recordSummary)
{
    ScopedSeconds timer(summary_.constantVelocityFallbackSeconds);
    (void)reason;
    const Eigen::Matrix4f currentToPrevious = hasLastAcceptedRelativeMotion_
        ? lastAcceptedCurrentToPrevious_
        : Eigen::Matrix4f::Identity();
    if (!isAcceptedRelativeMotion(currentToPrevious)) {
        if (recordSummary) {
            recordFailure();
        }
        auto failure = TrackingResult<SurfacePoseResult>::failure(
            TrackingStatusCode::ComputeFailed,
            kModule,
            "constant velocity fallback motion exceeds frame-to-frame prior bounds");
        failure.value.frameId = frame.frameId();
        return failure;
    }

    SurfacePoseResult result;
    result.frameId = frame.frameId();
    result.frameToMapPose = previousFrameToMapPose * currentToPrevious;
    result.poseValid = true;
    result.priorSource = MotionPriorSource::ConstantVelocity;
    result.referenceSource = ReferenceSource::Cached;
    result.confidence = options_.constantVelocityFallbackConfidence;
    result.residual = static_cast<double>(currentToPrevious.block<3, 1>(0, 3).norm());
    result.overlap = 0.0;
    result.correspondenceCount = 0;

    if (recordSummary) {
        ++summary_.constantVelocityFallbackFrameCount;
        recordEstimateResult(frame, result);
    }
    return TrackingResult<SurfacePoseResult>::success(result);
}

TrackingResult<SurfacePoseResult> SequentialSurfacePoseProvider::estimateCentroidFallback(
    const SurfaceFrame& frame,
    const char* reason)
{
    if (!hasPreviousCentroid_) {
        recordFailure();
        auto failure = TrackingResult<SurfacePoseResult>::failure(
            TrackingStatusCode::ComputeFailed,
            kModule,
            "centroid fallback has no previous centroid");
        failure.value.frameId = frame.frameId();
        return failure;
    }
    return estimateCentroidFallback(frame,
                                    previousCentroid_,
                                    previousFrameToMapPose_,
                                    reason,
                                    true);
}

TrackingResult<SurfacePoseResult> SequentialSurfacePoseProvider::estimateCentroidFallback(
    const SurfaceFrame& frame,
    const Eigen::Vector3f& previousCentroid,
    const Eigen::Matrix4f& previousFrameToMapPose,
    const char* reason,
    bool recordSummary)
{
    ScopedSeconds timer(summary_.centroidFallbackSeconds);
    (void)reason;
    TrackingResult<Eigen::Vector3f> currentCentroid =
        TrackingResult<Eigen::Vector3f>::failure(
            TrackingStatusCode::NotImplemented,
            kModule,
            "centroid fallback not evaluated");
    {
        ScopedSeconds centroidTimer(summary_.centroidComputeSeconds);
        currentCentroid = computeCentroid(frame);
    }
    if (!currentCentroid) {
        if (recordSummary) {
            recordFailure();
        }
        auto failure = TrackingResult<SurfacePoseResult>::failure(
            currentCentroid ? TrackingStatusCode::ComputeFailed : currentCentroid.code,
            kModule,
            currentCentroid ? "centroid fallback has no previous centroid" : currentCentroid.error.reason);
        failure.value.frameId = frame.frameId();
        return failure;
    }

    Eigen::Matrix4f currentToPrevious = Eigen::Matrix4f::Identity();
    currentToPrevious.block<3, 1>(0, 3) = previousCentroid - currentCentroid.value;

    SurfacePoseResult result;
    result.frameId = frame.frameId();
    result.frameToMapPose = previousFrameToMapPose * currentToPrevious;
    result.poseValid = true;
    result.priorSource = MotionPriorSource::SurfaceCentroid;
    result.referenceSource = ReferenceSource::Cached;
    result.confidence = 0.10;
    result.residual = static_cast<double>((previousCentroid - currentCentroid.value).norm());
    result.overlap = 0.0;
    result.correspondenceCount = 1;

    if (recordSummary) {
        ++summary_.centroidFallbackFrameCount;
        recordEstimateResult(frame, result);
    }
    return TrackingResult<SurfacePoseResult>::success(result);
}

bool SequentialSurfacePoseProvider::isAcceptedRelativeMotion(
    const Eigen::Matrix4f& currentToPrevious) const noexcept
{
    return isMotionWithinBounds(currentToPrevious,
                                options_.maxAcceptedStepTranslationMm,
                                options_.maxAcceptedStepRotationRad);
}

void SequentialSurfacePoseProvider::recordEstimateResult(
    const SurfaceFrame& frame,
    const SurfacePoseResult& result)
{
    summary_.lastCorrespondenceCount = result.correspondenceCount;
    summary_.lastLkTrackedCount = result.lkTrackedCount;
    summary_.lastLkInlierCount = result.lkInlierCount;
    summary_.lastResidual = result.residual;
    summary_.lastConfidence = result.confidence;
    summary_.lastPriorSource = result.priorSource;
    if (options_.advanceTransientStateOnEstimate && result.poseValid) {
        advanceTransientFrame(frame, result.frameToMapPose);
    }
}

void SequentialSurfacePoseProvider::advanceTransientFrame(
    const SurfaceFrame& frame,
    const Eigen::Matrix4f& frameToMapPose)
{
    std::optional<RetainedSurfaceFrame> retainedFrame;
    {
        ScopedSeconds timer(summary_.retainFrameSeconds);
        retainedFrame = retainSurfaceFrame(frame);
    }
    if (!retainedFrame.has_value()) {
        previousFrame_.reset();
        hasPreviousFrame_ = false;
        hasPreviousCentroid_ = false;
        return;
    }

    previousFrame_ = std::move(retainedFrame);
    previousFrameToMapPose_ = frameToMapPose;
    const std::optional<Eigen::Vector3f> centroid = computeFrameCentroid(frame);
    hasPreviousCentroid_ = centroid.has_value();
    if (centroid.has_value()) {
        previousCentroid_ = centroid.value();
    }
    hasPreviousFrame_ = true;
}

void SequentialSurfacePoseProvider::advanceTransientFrame(
    RetainedSurfaceFrame frame,
    const Eigen::Matrix4f& frameToMapPose)
{
    const std::optional<Eigen::Vector3f> centroid =
        computeFrameCentroid(frame.frame);
    advanceTransientFrame(std::move(frame), frameToMapPose, centroid);
}

void SequentialSurfacePoseProvider::advanceTransientFrame(
    RetainedSurfaceFrame frame,
    const Eigen::Matrix4f& frameToMapPose,
    const std::optional<Eigen::Vector3f>& centroid)
{
    previousFrame_ = std::move(frame);
    previousFrameToMapPose_ = frameToMapPose;
    hasPreviousCentroid_ = centroid.has_value();
    if (centroid.has_value()) {
        previousCentroid_ = centroid.value();
    }
    hasPreviousFrame_ = true;
}

void SequentialSurfacePoseProvider::advanceTrackingOnlyFrame(
    const SurfaceFrame& frame,
    const Eigen::Matrix4f& frameToMapPose)
{
    std::optional<RetainedSurfaceFrame> retainedFrame;
    {
        ScopedSeconds timer(summary_.retainFrameSeconds);
        retainedFrame = retainSurfaceFrame(frame);
    }
    if (!retainedFrame.has_value()) {
        trackingOnlyPreviousFrame_.reset();
        hasTrackingOnlyPreviousFrame_ = false;
        hasTrackingOnlyPreviousCentroid_ = false;
        return;
    }

    trackingOnlyPreviousFrame_ = std::move(retainedFrame);
    trackingOnlyPreviousFrameToMapPose_ = frameToMapPose;
    const std::optional<Eigen::Vector3f> centroid = computeFrameCentroid(frame);
    hasTrackingOnlyPreviousCentroid_ = centroid.has_value();
    if (centroid.has_value()) {
        trackingOnlyPreviousCentroid_ = centroid.value();
    }
    hasTrackingOnlyPreviousFrame_ = true;
}

void SequentialSurfacePoseProvider::advanceTrackingOnlyFrame(
    const RetainedSurfaceFrame& frame,
    const Eigen::Matrix4f& frameToMapPose)
{
    const std::optional<Eigen::Vector3f> centroid =
        computeFrameCentroid(frame.frame);
    advanceTrackingOnlyFrame(frame, frameToMapPose, centroid);
}

void SequentialSurfacePoseProvider::advanceTrackingOnlyFrame(
    const RetainedSurfaceFrame& frame,
    const Eigen::Matrix4f& frameToMapPose,
    const std::optional<Eigen::Vector3f>& centroid)
{
    trackingOnlyPreviousFrame_ = frame;
    trackingOnlyPreviousFrameToMapPose_ = frameToMapPose;
    hasTrackingOnlyPreviousCentroid_ = centroid.has_value();
    if (centroid.has_value()) {
        trackingOnlyPreviousCentroid_ = centroid.value();
    }
    hasTrackingOnlyPreviousFrame_ = true;
}

void SequentialSurfacePoseProvider::commitAcceptedFrame(
    const SurfaceFrame& frame,
    const Eigen::Matrix4f& frameToMapPose)
{
    if (hasAcceptedFrame_) {
        const Eigen::Matrix4f currentToPrevious =
            lastAcceptedFrameToMapPose_.inverse() * frameToMapPose;
        if (isAcceptedRelativeMotion(currentToPrevious)) {
            lastAcceptedCurrentToPrevious_ = currentToPrevious;
            hasLastAcceptedRelativeMotion_ = true;
        }
    }
    lastAcceptedFrameToMapPose_ = frameToMapPose;
    hasAcceptedFrame_ = true;
    advanceTransientFrame(frame, frameToMapPose);
    if (options_.useTrackingOnlyPriorChain) {
        advanceTrackingOnlyFrame(frame, frameToMapPose);
    }
}

void SequentialSurfacePoseProvider::commitAcceptedFrame(
    const RetainedSurfaceFrame& frame,
    const Eigen::Matrix4f& frameToMapPose)
{
    if (hasAcceptedFrame_) {
        const Eigen::Matrix4f currentToPrevious =
            lastAcceptedFrameToMapPose_.inverse() * frameToMapPose;
        if (isAcceptedRelativeMotion(currentToPrevious)) {
            lastAcceptedCurrentToPrevious_ = currentToPrevious;
            hasLastAcceptedRelativeMotion_ = true;
        }
    }
    lastAcceptedFrameToMapPose_ = frameToMapPose;
    hasAcceptedFrame_ = true;
    const std::optional<Eigen::Vector3f> centroid =
        computeFrameCentroid(frame.frame);
    advanceTransientFrame(frame, frameToMapPose, centroid);
    if (options_.useTrackingOnlyPriorChain) {
        advanceTrackingOnlyFrame(frame, frameToMapPose, centroid);
    }
}

std::optional<Eigen::Vector3f> SequentialSurfacePoseProvider::computeFrameCentroid(
    const SurfaceFrame& frame)
{
    TrackingResult<Eigen::Vector3f> centroid =
        TrackingResult<Eigen::Vector3f>::failure(
            TrackingStatusCode::NotImplemented,
            kModule,
            "centroid not evaluated");
    {
        ScopedSeconds timer(summary_.centroidComputeSeconds);
        centroid = computeCentroid(frame);
    }
    if (!centroid) {
        return std::nullopt;
    }
    return centroid.value;
}

void SequentialSurfacePoseProvider::recordFailure() noexcept
{
    ++summary_.failedFrameCount;
    summary_.lastPriorSource = MotionPriorSource::None;
    summary_.lastConfidence = 0.0;
    summary_.lastResidual = 0.0;
    summary_.lastCorrespondenceCount = 0;
    summary_.lastLkTrackedCount = 0;
    summary_.lastLkInlierCount = 0;
}

} // namespace aidite::slam::tracking_v3
