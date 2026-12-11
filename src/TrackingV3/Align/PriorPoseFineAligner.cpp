#include "TrackingV3/Align/PriorPoseFineAligner.h"
#include "TrackingV3/Align/CudaColoredFineAligner.h"
#include "TrackingV3/Prior/KinematicTrajectoryFilter.h"

#include "TrackingV3/Align/LegacyIcpReferenceAligner.h"
#include "TrackingV3/Map/SurfaceCorrespondenceMap.h"
#include "TrackingV3/Map/SurfacePointSetMap.h"
#include "TrackingV3/Surface/LegacyOrderedSurfaceAccess.h"
#include "TrackingV3/Surface/OrderedSurfaceAccess.h"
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
#include <chrono>
#include <cmath>
#include <cstring>
#include <exception>
#include <limits>
#include <memory>
#include <string>
#include <vector>

namespace aidite::slam::tracking_v3 {
namespace {

constexpr const char* kModule = "PriorPoseFineAligner";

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

struct OrderedProjectiveSample {
    Eigen::Vector3f point = Eigen::Vector3f::Zero();
    Eigen::Vector3f normal = Eigen::Vector3f(0.0F, 0.0F, 1.0F);
};

struct OrderedReferencePixel {
    Eigen::Vector3f point = Eigen::Vector3f::Zero();
    Eigen::Vector3f normal = Eigen::Vector3f(0.0F, 0.0F, 1.0F);
    bool valid = false;
};

} // namespace

struct OrderedReferencePixelCache {
    std::vector<OrderedReferencePixel> pixels;
    std::vector<unsigned char> states;
    int width = 0;
    int height = 0;
    int validCount = 0;
    int evaluatedCount = 0;

    void reset(const OrderedSurfaceAccess& surface)
    {
        width = surface.width;
        height = surface.height;
        const std::size_t pixelCount =
            static_cast<std::size_t>(width) * static_cast<std::size_t>(height);
        if (pixels.size() != pixelCount) {
            pixels.resize(pixelCount);
        }
        if (states.size() != pixelCount) {
            states.resize(pixelCount);
        }
        std::fill(states.begin(), states.end(), 0U);
        validCount = 0;
        evaluatedCount = 0;
    }
};

namespace {

struct OrderedReferencePixelBuffer {
    std::vector<OrderedReferencePixel> pixels;
    int validCount = 0;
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
    bool orderedReferenceIcpAttempted = false;
    bool usedOrderedReferenceIcp = false;
    bool orderedReferenceIcpFailed = false;
    bool orderedReferenceIcpCandidateValid = false;
    double orderedReferenceIcpCandidateResidual = 0.0;
    double orderedReferenceIcpCandidateOverlap = 0.0;
    int orderedReferenceIcpCandidateCorrespondenceCount = 0;
    int orderedReferenceIcpFixedValidCount = 0;
    int orderedReferenceIcpMovingValidCount = 0;
    double orderedReferenceIcpInitialStepTranslationMm = 0.0;
    double orderedReferenceIcpInitialStepRotationRad = 0.0;
    double orderedReferenceIcpPoseUpdateTranslationMm = 0.0;
    double orderedReferenceIcpPoseUpdateRotationRad = 0.0;
    int orderedReferenceIcpFailureCode = 0;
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
    int legacyIcpFixedValidCount = 0;
    int legacyIcpMovingValidCount = 0;
    double legacyIcpInitialStepTranslationMm = 0.0;
    double legacyIcpInitialStepRotationRad = 0.0;
    int legacyIcpRetVal = 0;
    bool legacyIcpStable = false;
    double legacyIcpPoseUpdateTranslationMm = 0.0;
    double legacyIcpPoseUpdateRotationRad = 0.0;
    double legacyIcpFixedPointImageSeconds = 0.0;
    double legacyIcpMovingPointImageSeconds = 0.0;
    double legacyIcpCoreSeconds = 0.0;
    double legacyIcpResultReadSeconds = 0.0;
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

} // namespace

struct LegacyIcpReferenceResultCache {
    struct Key {
        int frameId = -1;
        const SurfaceFrame* currentFrame = nullptr;
        const SurfaceFrame* referenceFrame = nullptr;
        const void* nativeReferenceView = nullptr;
        ReferenceNativeViewKind nativeReferenceViewKind =
            ReferenceNativeViewKind::None;
        bool referencePoseValid = false;
        bool initialPoseValid = false;
        Eigen::Matrix4f referencePose = Eigen::Matrix4f::Identity();
        Eigen::Matrix4f initialPose = Eigen::Matrix4f::Identity();
    };

    bool valid = false;
    Key key{};
    TrackingResult<IcpRefinement> result =
        TrackingResult<IcpRefinement>::failure(
            TrackingStatusCode::NotImplemented,
            kModule,
            "legacy ICP reference alignment cache is empty");

    void clear()
    {
        valid = false;
        key = {};
        result = TrackingResult<IcpRefinement>::failure(
            TrackingStatusCode::NotImplemented,
            kModule,
            "legacy ICP reference alignment cache is empty");
    }
};

namespace {

bool matricesEqualBitwise(const Eigen::Matrix4f& left,
                          const Eigen::Matrix4f& right) noexcept
{
    return std::memcmp(left.data(),
                       right.data(),
                       sizeof(float) * 16U) == 0;
}

bool legacyIcpCacheKeyMatches(
    const LegacyIcpReferenceResultCache::Key& left,
    const LegacyIcpReferenceResultCache::Key& right) noexcept
{
    return left.frameId == right.frameId &&
           left.currentFrame == right.currentFrame &&
           left.referenceFrame == right.referenceFrame &&
           left.nativeReferenceView == right.nativeReferenceView &&
           left.nativeReferenceViewKind == right.nativeReferenceViewKind &&
           left.referencePoseValid == right.referencePoseValid &&
           left.initialPoseValid == right.initialPoseValid &&
           matricesEqualBitwise(left.referencePose, right.referencePose) &&
           matricesEqualBitwise(left.initialPose, right.initialPose);
}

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

int validCandidateSamplingStride(std::size_t candidateCount, int maxSamples) noexcept
{
    if (maxSamples <= 0 ||
        candidateCount <= static_cast<std::size_t>(maxSamples)) {
        return 1;
    }
    return static_cast<int>(
        std::max<std::size_t>(
            1U,
            (candidateCount + static_cast<std::size_t>(maxSamples) - 1U) /
                static_cast<std::size_t>(maxSamples)));
}

std::vector<OrderedProjectiveSample> collectOrderedProjectiveSamples(
    const OrderedSurfaceAccess& current,
    const PriorPoseFineAlignerOptions& options)
{
    const int pixelStride = std::max(options.legacyProjectiveStridePx, 1);
    const std::size_t sampledPixelCapacity =
        static_cast<std::size_t>((current.width + pixelStride - 1) / pixelStride) *
        static_cast<std::size_t>((current.height + pixelStride - 1) / pixelStride);
    std::vector<OrderedProjectiveSample> candidates;
    candidates.reserve(options.maxSourcePoints > 0
                           ? std::min(sampledPixelCapacity,
                                      static_cast<std::size_t>(options.maxSourcePoints) * 2U)
                           : sampledPixelCapacity);
    for (int y = 0; y < current.height; y += pixelStride) {
        for (int x = 0; x < current.width; x += pixelStride) {
            if (!orderedValidityAt(current, x, y)) {
                continue;
            }
            OrderedProjectiveSample sample;
            sample.point = orderedPointAt(current, x, y);
            sample.normal = orderedNormalAt(current, x, y);
            if (!isFinitePoint(sample.point) || !isFinitePoint(sample.normal)) {
                continue;
            }
            candidates.push_back(sample);
        }
    }
    const int candidateStride =
        validCandidateSamplingStride(candidates.size(), options.maxSourcePoints);
    if (candidateStride <= 1) {
        return candidates;
    }

    const std::size_t reserveCount =
        std::min(candidates.size(),
                 static_cast<std::size_t>(options.maxSourcePoints));
    std::vector<OrderedProjectiveSample> samples;
    samples.reserve(reserveCount);
    for (std::size_t candidateIndex = 0; candidateIndex < candidates.size();
         candidateIndex += static_cast<std::size_t>(candidateStride)) {
        samples.push_back(candidates[candidateIndex]);
    }
    return samples;
}

bool readOrderedReferencePixel(const OrderedSurfaceAccess& reference,
                               int x,
                               int y,
                               OrderedReferencePixel& pixel)
{
    pixel = OrderedReferencePixel{};
    if (!orderedValidityAt(reference, x, y)) {
        return false;
    }
    pixel.point = orderedPointAt(reference, x, y);
    pixel.normal = orderedNormalAt(reference, x, y);
    if (!isFinitePoint(pixel.point) || !isFinitePoint(pixel.normal)) {
        return false;
    }
    const float normalNorm = pixel.normal.norm();
    if (normalNorm <= 1.0e-6F) {
        return false;
    }
    pixel.normal /= normalNorm;
    pixel.valid = true;
    return true;
}

OrderedReferencePixelBuffer buildOrderedReferencePixels(
    const OrderedSurfaceAccess& reference)
{
    OrderedReferencePixelBuffer buffer;
    buffer.pixels.resize(
        static_cast<std::size_t>(reference.width) *
        static_cast<std::size_t>(reference.height));

    for (int y = 0; y < reference.height; ++y) {
        for (int x = 0; x < reference.width; ++x) {
            OrderedReferencePixel pixel;
            if (!readOrderedReferencePixel(reference, x, y, pixel)) {
                continue;
            }
            buffer.pixels[orderedPointIndex(reference, x, y)] = pixel;
            ++buffer.validCount;
        }
    }

    return buffer;
}

const OrderedReferencePixel* cachedOrderedReferencePixelAt(
    const OrderedSurfaceAccess& reference,
    OrderedReferencePixelCache& cache,
    int x,
    int y)
{
    if (x < 0 || y < 0 || x >= cache.width || y >= cache.height) {
        return nullptr;
    }
    const std::size_t index =
        static_cast<std::size_t>(y) * static_cast<std::size_t>(cache.width) +
        static_cast<std::size_t>(x);
    if (cache.states[index] == 0U) {
        OrderedReferencePixel pixel;
        if (readOrderedReferencePixel(reference, x, y, pixel)) {
            cache.pixels[index] = pixel;
            cache.states[index] = 2U;
            ++cache.validCount;
        } else {
            cache.states[index] = 1U;
        }
        ++cache.evaluatedCount;
    }
    return cache.states[index] == 2U ? &cache.pixels[index] : nullptr;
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
    const std::size_t percentileIndex = std::min(
        residuals.size() - 1U,
        static_cast<std::size_t>(
            std::floor(std::clamp(percentile, 0.0, 1.0) *
                       static_cast<double>(residuals.size() - 1U))));
    std::nth_element(residuals.begin(),
                     residuals.begin() + static_cast<std::ptrdiff_t>(percentileIndex),
                     residuals.end());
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
    const void* legacyNativeReferenceView = nullptr;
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
    if (request.reference.nativeReferenceViewKind ==
            ReferenceNativeViewKind::LegacyPointImage &&
        request.reference.nativeReferenceView != nullptr &&
        request.reference.orderedReferencePoseValid) {
        context.legacyNativeReferenceView =
            request.reference.nativeReferenceView;
        context.pose = request.reference.orderedReferencePose;
        context.poseValid = true;
        return context;
    }

    return context;
}

std::vector<IcpCorrespondence> collectOrderedProjectiveCorrespondences(
    const std::vector<OrderedProjectiveSample>& samples,
    const OrderedSurfaceAccess& reference,
    const std::vector<OrderedReferencePixel>& referencePixels,
    const Eigen::Matrix4f& currentToReference,
    const PriorPoseFineAlignerOptions& options,
    int& sampledCount)
{
    sampledCount = static_cast<int>(samples.size());
    std::vector<IcpCorrespondence> correspondences;
    const int radius = std::max(options.legacyProjectiveSearchRadiusPx, 0);
    const double maxDistance = std::max(options.legacyProjectiveMaxCorrespondenceDistanceMm,
                                        1.0e-6);
    const double maxSquaredDistance = maxDistance * maxDistance;

    correspondences.reserve(samples.size());

    for (const OrderedProjectiveSample& sample : samples) {
        const Eigen::Vector3f sourceInReference =
            transformPoint(currentToReference, sample.point);
        const Eigen::Vector3f normalInReference =
            transformNormal(currentToReference, sample.normal);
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
                    if (refX < 0 || refY < 0 ||
                        refX >= reference.width || refY >= reference.height) {
                        continue;
                    }
                    const OrderedReferencePixel& target =
                        referencePixels[orderedPointIndex(reference, refX, refY)];
                    if (!target.valid) {
                        continue;
                    }
                    if (options.legacyProjectiveMinNormalDot > -1.0 &&
                        normalInReference.dot(target.normal) <
                            static_cast<float>(options.legacyProjectiveMinNormalDot)) {
                        continue;
                    }

                    const Eigen::Vector3f residualVector =
                        sourceInReference - target.point;
                    const double squaredDistance =
                        static_cast<double>(residualVector.squaredNorm());
                    if (squaredDistance > maxSquaredDistance) {
                        continue;
                    }
                    const double planeResidual =
                        static_cast<double>(target.normal.dot(residualVector));
                    const double score = std::abs(planeResidual) +
                                         0.05 * std::sqrt(squaredDistance);
                    if (score >= bestScore) {
                        continue;
                    }

                    IcpCorrespondence candidate;
                    candidate.sourceMapPoint = sourceInReference;
                    candidate.targetMapPoint = target.point;
                    candidate.targetNormal = target.normal;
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

    return correspondences;
}

bool makeOrderedReferenceCorrespondence(
    const Eigen::Vector3f& sourceInReference,
    const Eigen::Vector3f& normalInReference,
    const Eigen::Vector3f& targetPoint,
    const Eigen::Vector3f& targetNormal,
    double maxSquaredDistance,
    const PriorPoseFineAlignerOptions& options,
    IcpCorrespondence& correspondence)
{
    if (!isFinitePoint(targetPoint) || !isFinitePoint(targetNormal)) {
        return false;
    }
    Eigen::Vector3f normalizedTargetNormal = targetNormal;
    const float targetNormalNorm = normalizedTargetNormal.norm();
    if (targetNormalNorm <= 1.0e-6F) {
        return false;
    }
    normalizedTargetNormal /= targetNormalNorm;

    Eigen::Vector3f normalizedSourceNormal = normalInReference;
    const float sourceNormalNorm = normalizedSourceNormal.norm();
    if (sourceNormalNorm > 1.0e-6F) {
        normalizedSourceNormal /= sourceNormalNorm;
        if (options.legacyProjectiveMinNormalDot > -1.0 &&
            normalizedSourceNormal.dot(normalizedTargetNormal) <
                static_cast<float>(options.legacyProjectiveMinNormalDot)) {
            return false;
        }
    }

    const Eigen::Vector3f residualVector = sourceInReference - targetPoint;
    const double squaredDistance =
        static_cast<double>(residualVector.squaredNorm());
    if (!std::isfinite(squaredDistance) ||
        squaredDistance > maxSquaredDistance) {
        return false;
    }

    correspondence.sourceMapPoint = sourceInReference;
    correspondence.targetMapPoint = targetPoint;
    correspondence.targetNormal = normalizedTargetNormal;
    correspondence.normalAvailable = true;
    correspondence.squaredResidual = squaredDistance;
    correspondence.planeResidual =
        static_cast<double>(normalizedTargetNormal.dot(residualVector));
    return true;
}

bool tryOrderedReferencePixelCorrespondence(
    const OrderedSurfaceAccess& reference,
    OrderedReferencePixelCache& referencePixels,
    int x,
    int y,
    const Eigen::Vector3f& sourceInReference,
    const Eigen::Vector3f& normalInReference,
    double maxSquaredDistance,
    const PriorPoseFineAlignerOptions& options,
    IcpCorrespondence& correspondence)
{
    const OrderedReferencePixel* target =
        cachedOrderedReferencePixelAt(reference, referencePixels, x, y);
    if (target == nullptr || !target->valid) {
        return false;
    }
    return makeOrderedReferenceCorrespondence(sourceInReference,
                                             normalInReference,
                                             target->point,
                                             target->normal,
                                             maxSquaredDistance,
                                             options,
                                             correspondence);
}

bool tryBilinearOrderedReferenceCorrespondence(
    const OrderedSurfaceAccess& reference,
    OrderedReferencePixelCache& referencePixels,
    double projectedX,
    double projectedY,
    const Eigen::Vector3f& sourceInReference,
    const Eigen::Vector3f& normalInReference,
    double maxSquaredDistance,
    const PriorPoseFineAlignerOptions& options,
    IcpCorrespondence& correspondence)
{
    const int x0 = static_cast<int>(std::floor(projectedX));
    const int y0 = static_cast<int>(std::floor(projectedY));
    const int x1 = x0 + 1;
    const int y1 = y0 + 1;
    if (x0 < 0 || y0 < 0 || x1 >= reference.width || y1 >= reference.height) {
        return false;
    }

    const OrderedReferencePixel* p00 =
        cachedOrderedReferencePixelAt(reference, referencePixels, x0, y0);
    const OrderedReferencePixel* p10 =
        cachedOrderedReferencePixelAt(reference, referencePixels, x1, y0);
    const OrderedReferencePixel* p01 =
        cachedOrderedReferencePixelAt(reference, referencePixels, x0, y1);
    const OrderedReferencePixel* p11 =
        cachedOrderedReferencePixelAt(reference, referencePixels, x1, y1);
    if (p00 == nullptr || p10 == nullptr ||
        p01 == nullptr || p11 == nullptr ||
        !p00->valid || !p10->valid || !p01->valid || !p11->valid) {
        return false;
    }

    const float tx = static_cast<float>(projectedX - static_cast<double>(x0));
    const float ty = static_cast<float>(projectedY - static_cast<double>(y0));
    const float w00 = (1.0F - tx) * (1.0F - ty);
    const float w10 = tx * (1.0F - ty);
    const float w01 = (1.0F - tx) * ty;
    const float w11 = tx * ty;

    const Eigen::Vector3f targetPoint =
        w00 * p00->point + w10 * p10->point + w01 * p01->point +
        w11 * p11->point;
    const Eigen::Vector3f targetNormal =
        w00 * p00->normal + w10 * p10->normal + w01 * p01->normal +
        w11 * p11->normal;
    return makeOrderedReferenceCorrespondence(sourceInReference,
                                             normalInReference,
                                             targetPoint,
                                             targetNormal,
                                             maxSquaredDistance,
                                             options,
                                             correspondence);
}

std::vector<IcpCorrespondence> collectOrderedReferenceIcpCorrespondences(
    const std::vector<OrderedProjectiveSample>& samples,
    const OrderedSurfaceAccess& reference,
    OrderedReferencePixelCache& referencePixels,
    const Eigen::Matrix4f& currentToReference,
    const PriorPoseFineAlignerOptions& options,
    int& sampledCount)
{
    sampledCount = static_cast<int>(samples.size());
    std::vector<IcpCorrespondence> correspondences;
    correspondences.reserve(samples.size());

    const double maxDistance = std::max(
        options.legacyProjectiveMaxCorrespondenceDistanceMm, 1.0e-6);
    const double maxSquaredDistance = maxDistance * maxDistance;
    const int radius = std::max(options.legacyProjectiveSearchRadiusPx, 0);

    for (const OrderedProjectiveSample& sample : samples) {
        const Eigen::Vector3f sourceInReference =
            transformPoint(currentToReference, sample.point);
        const Eigen::Vector3f normalInReference =
            transformNormal(currentToReference, sample.normal);
        if (!isFinitePoint(sourceInReference) ||
            !isFinitePoint(normalInReference)) {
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

        IcpCorrespondence correspondence;
        const int directX = static_cast<int>(std::lround(projectedX));
        const int directY = static_cast<int>(std::lround(projectedY));
        if (tryOrderedReferencePixelCorrespondence(reference,
                                                   referencePixels,
                                                   directX,
                                                     directY,
                                                     sourceInReference,
                                                     normalInReference,
                                                     maxSquaredDistance,
                                                     options,
                                                     correspondence) ||
            tryBilinearOrderedReferenceCorrespondence(reference,
                                                     referencePixels,
                                                     projectedX,
                                                       projectedY,
                                                       sourceInReference,
                                                       normalInReference,
                                                       maxSquaredDistance,
                                                       options,
                                                       correspondence)) {
            correspondences.push_back(correspondence);
            continue;
        }

        bool found = false;
        IcpCorrespondence best;
        double bestScore = std::numeric_limits<double>::max();
        for (int dy = -radius; dy <= radius; ++dy) {
            for (int dx = -radius; dx <= radius; ++dx) {
                IcpCorrespondence candidate;
                if (!tryOrderedReferencePixelCorrespondence(reference,
                                                            referencePixels,
                                                             directX + dx,
                                                              directY + dy,
                                                              sourceInReference,
                                                              normalInReference,
                                                              maxSquaredDistance,
                                                              options,
                                                              candidate)) {
                    continue;
                }
                const double score = std::abs(candidate.planeResidual) +
                                     0.05 * std::sqrt(candidate.squaredResidual);
                if (score >= bestScore) {
                    continue;
                }
                best = candidate;
                bestScore = score;
                found = true;
            }
        }
        if (found) {
            correspondences.push_back(best);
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
    if (!options.useLegacyProjectiveGuideAlignment ||
        !referenceContext.poseValid ||
        (referenceContext.frame == nullptr &&
         referenceContext.legacyNativeReferenceView == nullptr) ||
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
    auto referenceAccess = referenceContext.legacyNativeReferenceView != nullptr
        ? buildLegacyPointImageOrderedSurfaceAccess(
              referenceContext.legacyNativeReferenceView,
              true)
        : buildOrderedSurfaceAccess(*referenceContext.frame, true);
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

    const std::vector<OrderedProjectiveSample> currentSamples =
        collectOrderedProjectiveSamples(currentAccess.value, options);
    const OrderedReferencePixelBuffer referencePixelBuffer =
        buildOrderedReferencePixels(referenceAccess.value);
    const std::vector<OrderedReferencePixel>& referencePixels =
        referencePixelBuffer.pixels;
    Eigen::Matrix4f currentToReference =
        referenceContext.pose.inverse() * request.initialPose;

    for (int iteration = 0;
         iteration < std::max(options.maxIterations, 1);
         ++iteration) {
        int sampledCount = 0;
        std::vector<IcpCorrespondence> correspondences =
            collectOrderedProjectiveCorrespondences(currentSamples,
                                                   referenceAccess.value,
                                                   referencePixels,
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

TrackingResult<IcpRefinement> refinePoseWithOrderedReferenceIcp(
    const AlignmentRequest& request,
    const OrderedProjectiveReferenceContext& referenceContext,
    const PriorPoseFineAlignerOptions& options,
    PriorPoseFineAlignerSummary* summary,
    OrderedReferencePixelCache* reusableReferencePixelCache)
{
    IcpRefinement refinement;
    refinement.pose = request.initialPose;
    refinement.orderedReferenceIcpAttempted = true;

    if (!options.useOrderedReferenceIcp ||
        request.frame == nullptr ||
        (referenceContext.frame == nullptr &&
         referenceContext.legacyNativeReferenceView == nullptr) ||
        !referenceContext.poseValid ||
        !request.initialPoseValid) {
        refinement.orderedReferenceIcpFailed = true;
        refinement.orderedReferenceIcpFailureCode = 1;
        auto failure = TrackingResult<IcpRefinement>::failure(
            TrackingStatusCode::InvalidInput,
            kModule,
            "ordered reference ICP requires current, reference, and initial poses");
        failure.value = refinement;
        return failure;
    }

    double ignoredTimingSeconds = 0.0;
    auto timingTarget =
        [&](double PriorPoseFineAlignerSummary::*member) -> double& {
        return summary != nullptr ? summary->*member : ignoredTimingSeconds;
    };

    auto currentAccess =
        [&]() {
            ScopedSeconds prepareTimer(timingTarget(
                &PriorPoseFineAlignerSummary::orderedReferenceIcpPrepareSeconds));
            ScopedSeconds accessTimer(timingTarget(
                &PriorPoseFineAlignerSummary::orderedReferenceIcpAccessSeconds));
            return buildOrderedSurfaceAccess(*request.frame, true);
        }();
    if (!currentAccess) {
        refinement.orderedReferenceIcpFailed = true;
        refinement.orderedReferenceIcpFailureCode = 2;
        auto failure = TrackingResult<IcpRefinement>::failure(
            currentAccess.code,
            kModule,
            currentAccess.error.reason);
        failure.value = refinement;
        return failure;
    }

    auto referenceAccess =
        [&]() {
            ScopedSeconds prepareTimer(timingTarget(
                &PriorPoseFineAlignerSummary::orderedReferenceIcpPrepareSeconds));
            ScopedSeconds accessTimer(timingTarget(
                &PriorPoseFineAlignerSummary::orderedReferenceIcpAccessSeconds));
            return referenceContext.legacyNativeReferenceView != nullptr
                ? buildLegacyPointImageOrderedSurfaceAccess(
                      referenceContext.legacyNativeReferenceView,
                      true)
                : buildOrderedSurfaceAccess(*referenceContext.frame, true);
        }();
    if (!referenceAccess) {
        refinement.orderedReferenceIcpFailed = true;
        refinement.orderedReferenceIcpFailureCode = 3;
        auto failure = TrackingResult<IcpRefinement>::failure(
            referenceAccess.code,
            kModule,
            referenceAccess.error.reason);
        failure.value = refinement;
        return failure;
    }

    if (currentAccess.value.width != referenceAccess.value.width ||
        currentAccess.value.height != referenceAccess.value.height) {
        refinement.orderedReferenceIcpFailed = true;
        refinement.orderedReferenceIcpFailureCode = 4;
        auto failure = TrackingResult<IcpRefinement>::failure(
            TrackingStatusCode::InvalidInput,
            kModule,
            "ordered reference ICP requires matching image extents");
        failure.value = refinement;
        return failure;
    }

    std::vector<OrderedProjectiveSample> currentSamples;
    OrderedReferencePixelCache localReferencePixelCache;
    OrderedReferencePixelCache* referencePixelCache =
        reusableReferencePixelCache != nullptr ? reusableReferencePixelCache
                                               : &localReferencePixelCache;
    {
        ScopedSeconds prepareTimer(timingTarget(
            &PriorPoseFineAlignerSummary::orderedReferenceIcpPrepareSeconds));
        {
            ScopedSeconds sampleTimer(timingTarget(
                &PriorPoseFineAlignerSummary::orderedReferenceIcpSampleSeconds));
            currentSamples =
                collectOrderedProjectiveSamples(currentAccess.value, options);
        }
        {
            ScopedSeconds referencePixelTimer(timingTarget(
                &PriorPoseFineAlignerSummary::orderedReferenceIcpReferencePixelSeconds));
            referencePixelCache->reset(referenceAccess.value);
        }
    }

    refinement.orderedReferenceIcpFixedValidCount =
        referencePixelCache->validCount;
    refinement.orderedReferenceIcpMovingValidCount =
        static_cast<int>(currentSamples.size());

    Eigen::Matrix4f currentToReference =
        referenceContext.pose.inverse() * request.initialPose;
    refinement.orderedReferenceIcpInitialStepTranslationMm =
        static_cast<double>(currentToReference.block<3, 1>(0, 3).norm());
    refinement.orderedReferenceIcpInitialStepRotationRad =
        rotationAngleRad(currentToReference.block<3, 3>(0, 0));

    for (int iteration = 0;
         iteration < std::max(options.maxIterations, 1);
         ++iteration) {
        int sampledCount = 0;
        std::vector<IcpCorrespondence> correspondences;
        {
            ScopedSeconds timer(timingTarget(
                &PriorPoseFineAlignerSummary::orderedReferenceIcpCollectSeconds));
            correspondences =
                collectOrderedReferenceIcpCorrespondences(currentSamples,
                                                         referenceAccess.value,
                                                         *referencePixelCache,
                                                         currentToReference,
                                                         options,
                                                         sampledCount);
        }
        refinement.orderedReferenceIcpFixedValidCount =
            referencePixelCache->validCount;

        if (correspondences.size() <
            static_cast<std::size_t>(options.legacyProjectiveMinCorrespondences)) {
            refinement.orderedReferenceIcpFailed = true;
            refinement.orderedReferenceIcpFailureCode = 5;
            refinement.correspondenceCount =
                static_cast<int>(correspondences.size());
            refinement.overlap = sampledCount > 0
                ? static_cast<double>(correspondences.size()) /
                      static_cast<double>(sampledCount)
                : 0.0;
            refinement.iterationCount = iteration;
            refinement.orderedReferenceIcpCandidateResidual =
                refinement.residual;
            refinement.orderedReferenceIcpCandidateOverlap =
                refinement.overlap;
            refinement.orderedReferenceIcpCandidateCorrespondenceCount =
                refinement.correspondenceCount;
            auto failure = TrackingResult<IcpRefinement>::failure(
                TrackingStatusCode::ComputeFailed,
                kModule,
                "ordered reference ICP found too few correspondences");
            failure.value = refinement;
            return failure;
        }

        std::vector<IcpCorrespondence> trimmed;
        {
            ScopedSeconds timer(timingTarget(
                &PriorPoseFineAlignerSummary::orderedReferenceIcpTrimSeconds));
            trimmed =
                trimCorrespondences(correspondences,
                                    options.trimResidualPercentile,
                                    options.legacyProjectiveMinCorrespondences,
                                    true);
        }
        refinement.correspondenceCount = static_cast<int>(trimmed.size());
        refinement.overlap = sampledCount > 0
            ? static_cast<double>(trimmed.size()) /
                  static_cast<double>(sampledCount)
            : 0.0;
        {
            ScopedSeconds timer(timingTarget(
                &PriorPoseFineAlignerSummary::orderedReferenceIcpResidualSeconds));
            refinement.residual =
                rmsPlaneResidual(trimmed, Eigen::Matrix4f::Identity());
        }

        TrackingResult<Eigen::Matrix4f> delta =
            [&]() {
                ScopedSeconds timer(timingTarget(
                    &PriorPoseFineAlignerSummary::orderedReferenceIcpSolveSeconds));
                return estimatePointToPlaneDelta(
                    trimmed,
                    options.legacyProjectiveMinCorrespondences);
            }();
        bool usedPointToPointFallback = false;
        if (!delta && options.legacyProjectiveFallbackToPointToPoint) {
            {
                ScopedSeconds timer(timingTarget(
                    &PriorPoseFineAlignerSummary::orderedReferenceIcpTrimSeconds));
                trimmed =
                    trimCorrespondences(correspondences,
                                        options.trimResidualPercentile,
                                        options.legacyProjectiveMinCorrespondences,
                                        false);
            }
            delta = [&]() {
                ScopedSeconds timer(timingTarget(
                    &PriorPoseFineAlignerSummary::orderedReferenceIcpSolveSeconds));
                return estimateRigidDelta(trimmed);
            }();
            usedPointToPointFallback = static_cast<bool>(delta);
        }
        if (!delta) {
            refinement.orderedReferenceIcpFailed = true;
            refinement.orderedReferenceIcpFailureCode = 6;
            refinement.orderedReferenceIcpCandidateResidual =
                refinement.residual;
            refinement.orderedReferenceIcpCandidateOverlap =
                refinement.overlap;
            refinement.orderedReferenceIcpCandidateCorrespondenceCount =
                refinement.correspondenceCount;
            auto failure = TrackingResult<IcpRefinement>::failure(
                delta.code,
                kModule,
                delta.error.reason);
            failure.value = refinement;
            return failure;
        }

        currentToReference = delta.value * currentToReference;
        refinement.pose = referenceContext.pose * currentToReference;
        {
            ScopedSeconds timer(timingTarget(
                &PriorPoseFineAlignerSummary::orderedReferenceIcpResidualSeconds));
            refinement.residual = usedPointToPointFallback
                ? rmsResidual(trimmed, delta.value)
                : rmsPlaneResidual(trimmed, delta.value);
        }
        refinement.correspondenceCount = static_cast<int>(trimmed.size());
        refinement.overlap = sampledCount > 0
            ? static_cast<double>(trimmed.size()) /
                  static_cast<double>(sampledCount)
            : 0.0;
        refinement.iterationCount = iteration + 1;
        refinement.evaluatedPointToPlane = true;
        refinement.usedPointToPlane =
            refinement.usedPointToPlane || !usedPointToPointFallback;
        refinement.usedPointToPointFallback =
            refinement.usedPointToPointFallback || usedPointToPointFallback;
        refinement.orderedReferenceIcpCandidateValid = true;
        refinement.orderedReferenceIcpCandidateResidual =
            refinement.residual;
        refinement.orderedReferenceIcpCandidateOverlap =
            refinement.overlap;
        refinement.orderedReferenceIcpCandidateCorrespondenceCount =
            refinement.correspondenceCount;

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
        refinement.orderedReferenceIcpFailed = true;
        refinement.orderedReferenceIcpCandidateValid = false;
        refinement.orderedReferenceIcpFailureCode = 7;
        auto failure = TrackingResult<IcpRefinement>::failure(
            TrackingStatusCode::ComputeFailed,
            kModule,
            "ordered reference ICP failed quality gates");
        failure.value = refinement;
        return failure;
    }

    const Eigen::Matrix4f update = refinement.pose * request.initialPose.inverse();
    refinement.orderedReferenceIcpPoseUpdateTranslationMm =
        static_cast<double>(update.block<3, 1>(0, 3).norm());
    refinement.orderedReferenceIcpPoseUpdateRotationRad =
        rotationAngleRad(update.block<3, 3>(0, 0));
    if (refinement.orderedReferenceIcpPoseUpdateTranslationMm >
            options.maxPoseUpdateTranslationMm ||
        refinement.orderedReferenceIcpPoseUpdateRotationRad >
            options.maxPoseUpdateRotationRad) {
        refinement.orderedReferenceIcpFailed = true;
        refinement.orderedReferenceIcpCandidateValid = false;
        refinement.orderedReferenceIcpFailureCode = 8;
        auto failure = TrackingResult<IcpRefinement>::failure(
            TrackingStatusCode::ComputeFailed,
            kModule,
            "ordered reference ICP failed pose update gate");
        failure.value = refinement;
        return failure;
    }

    refinement.usedOrderedReferenceIcp = true;
    refinement.orderedReferenceIcpFailureCode = 0;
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

bool shouldSelectLegacyProjectiveCandidate(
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

bool legacyIcpNeedsCoarseLocalBasinArbitration(
    const IcpRefinement& refinement,
    const AlignmentRequest& request,
    const PriorPoseFineAlignerOptions& options)
{
    if (!refinement.usedLegacyIcp ||
        !request.initialFromCoarseAlignment ||
        !isMapReferenceCoarseAlignmentSource(request.initialCoarseSource) ||
        request.initialCoarseReferenceSource != ReferenceSource::TsdfRaycast ||
        !request.lastAcceptedPoseValid ||
        options.legacyProjectiveMaxStepFromLastAcceptedRotationRad <= 0.0) {
        return false;
    }

    const int lastAcceptedFrameId = lastAcceptedFrameIdFor(request);
    const int frameGap =
        lastAcceptedFrameId >= 0 ? request.frameId - lastAcceptedFrameId : 1;
    if (frameGap < 0) {
        return true;
    }

    const double maxRotationStep =
        options.legacyProjectiveMaxStepFromLastAcceptedRotationRad *
        static_cast<double>(std::max(frameGap, 1));
    const PoseUpdateMetrics initialStep =
        poseStepMetrics(request.lastAcceptedPose, request.initialPose);
    const PoseUpdateMetrics refinedStep =
        poseStepMetrics(request.lastAcceptedPose, refinement.pose);

    return initialStep.rotationRad <= maxRotationStep &&
           refinedStep.rotationRad > maxRotationStep &&
           refinement.legacyIcpPoseUpdateRotationRad > maxRotationStep;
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

void copyOrderedReferenceIcpCandidateMetrics(IcpRefinement& target,
                                             const IcpRefinement& source)
{
    target.orderedReferenceIcpAttempted =
        source.orderedReferenceIcpAttempted;
    target.usedOrderedReferenceIcp =
        source.usedOrderedReferenceIcp;
    target.orderedReferenceIcpFailed =
        source.orderedReferenceIcpFailed;
    target.orderedReferenceIcpCandidateValid =
        source.orderedReferenceIcpCandidateValid;
    target.orderedReferenceIcpCandidateResidual =
        source.orderedReferenceIcpCandidateResidual;
    target.orderedReferenceIcpCandidateOverlap =
        source.orderedReferenceIcpCandidateOverlap;
    target.orderedReferenceIcpCandidateCorrespondenceCount =
        source.orderedReferenceIcpCandidateCorrespondenceCount;
    target.orderedReferenceIcpFixedValidCount =
        source.orderedReferenceIcpFixedValidCount;
    target.orderedReferenceIcpMovingValidCount =
        source.orderedReferenceIcpMovingValidCount;
    target.orderedReferenceIcpInitialStepTranslationMm =
        source.orderedReferenceIcpInitialStepTranslationMm;
    target.orderedReferenceIcpInitialStepRotationRad =
        source.orderedReferenceIcpInitialStepRotationRad;
    target.orderedReferenceIcpPoseUpdateTranslationMm =
        source.orderedReferenceIcpPoseUpdateTranslationMm;
    target.orderedReferenceIcpPoseUpdateRotationRad =
        source.orderedReferenceIcpPoseUpdateRotationRad;
    target.orderedReferenceIcpFailureCode =
        source.orderedReferenceIcpFailureCode;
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

LegacyIcpReferenceAlignerOptions legacyIcpReferenceOptions(
    const PriorPoseFineAlignerOptions& options)
{
    LegacyIcpReferenceAlignerOptions adapterOptions;
    adapterOptions.iterations = options.legacyIcpIterations;
    adapterOptions.fixedIterations = options.legacyIcpFixedIterations;
    adapterOptions.codeNum = options.legacyIcpCodeNum;
    adapterOptions.distanceMm = options.legacyIcpDistanceMm;
    adapterOptions.residualThresholdMm = options.legacyIcpResidualThresholdMm;
    adapterOptions.residualThresholdMaxMm =
        options.legacyIcpResidualThresholdMaxMm;
    adapterOptions.rataRay = options.legacyIcpRataRay;
    adapterOptions.rataRayMax = options.legacyIcpRataRayMax;
    adapterOptions.corrDeleteRatio = options.legacyIcpCorrDeleteRatio;
    adapterOptions.viewBoxMm = options.legacyIcpViewBoxMm;
    adapterOptions.useBoxDepth = options.legacyIcpUseBoxDepth;
    adapterOptions.leftUpCoor = options.legacyParticleReferenceLeftUpCoor;
    return adapterOptions;
}

TrackingResult<IcpRefinement> refinePoseWithLegacyIcpReference(
    const AlignmentRequest& request,
    const OrderedProjectiveReferenceContext& referenceContext,
    const PriorPoseFineAlignerOptions& options,
    LegacyIcpReferenceAligner& legacyIcp)
{
    IcpRefinement refinement;
    refinement.pose = request.initialPose;
    refinement.legacyIcpAttempted = true;

    const bool nativeReferenceAvailable =
        request.reference.nativeReferenceViewKind ==
            ReferenceNativeViewKind::LegacyPointImage &&
        request.reference.nativeReferenceView != nullptr;
    if (!options.useLegacyIcpReferenceAlignment ||
        request.frame == nullptr ||
        (referenceContext.frame == nullptr && !nativeReferenceAvailable) ||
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

    LegacyIcpReferenceAlignmentRequest adapterRequest;
    adapterRequest.frameId = request.frameId;
    adapterRequest.currentFrame = request.frame;
    adapterRequest.referenceFrame = referenceContext.frame;
    adapterRequest.referencePose = referenceContext.pose;
    adapterRequest.referencePoseValid = referenceContext.poseValid;
    adapterRequest.initialPose = request.initialPose;
    adapterRequest.initialPoseValid = request.initialPoseValid;
    adapterRequest.nativeReferenceView = request.reference.nativeReferenceView;
    adapterRequest.nativeReferenceViewKind =
        request.reference.nativeReferenceViewKind;
    auto aligned = legacyIcp.align(adapterRequest);
    if (!aligned) {
        refinement.legacyIcpFailed = true;
        refinement.pose = aligned.value.pose;
        refinement.residual = aligned.value.residual;
        refinement.correspondenceCount = aligned.value.correspondenceCount;
        refinement.overlap = aligned.value.overlap;
        refinement.iterationCount = aligned.value.iterationCount;
        refinement.evaluatedPointToPlane = true;
        refinement.usedPointToPlane = true;
        refinement.legacyIcpCandidateValid = aligned.value.candidateValid;
        refinement.legacyIcpCandidateResidual = aligned.value.residual;
        refinement.legacyIcpCandidateOverlap = aligned.value.overlap;
        refinement.legacyIcpCandidateCorrespondenceCount =
            aligned.value.correspondenceCount;
        refinement.legacyIcpFixedValidCount = aligned.value.fixedValidCount;
        refinement.legacyIcpMovingValidCount = aligned.value.movingValidCount;
        refinement.legacyIcpInitialStepTranslationMm =
            aligned.value.initialStepTranslationMm;
        refinement.legacyIcpInitialStepRotationRad =
            aligned.value.initialStepRotationRad;
        refinement.legacyIcpRetVal = aligned.value.retVal;
        refinement.legacyIcpStable = aligned.value.stable;
        refinement.legacyIcpPoseUpdateTranslationMm =
            aligned.value.poseUpdateTranslationMm;
        refinement.legacyIcpPoseUpdateRotationRad =
            aligned.value.poseUpdateRotationRad;
        refinement.legacyIcpFixedPointImageSeconds =
            aligned.value.fixedPointImageSeconds;
        refinement.legacyIcpMovingPointImageSeconds =
            aligned.value.movingPointImageSeconds;
        refinement.legacyIcpCoreSeconds = aligned.value.icpCoreSeconds;
        refinement.legacyIcpResultReadSeconds =
            aligned.value.resultReadSeconds;
        auto failure = TrackingResult<IcpRefinement>::failure(
            aligned.code,
            kModule,
            aligned.error.reason,
            aligned.error.legacyCode);
        failure.value = refinement;
        return failure;
    }

    refinement.pose = aligned.value.pose;
    refinement.residual = aligned.value.residual;
    refinement.correspondenceCount = aligned.value.correspondenceCount;
    refinement.overlap = aligned.value.overlap;
    refinement.iterationCount = aligned.value.iterationCount;
    refinement.evaluatedPointToPlane = true;
    refinement.usedPointToPlane = true;
    refinement.legacyIcpCandidateValid = aligned.value.candidateValid;
    refinement.legacyIcpCandidateResidual = refinement.residual;
    refinement.legacyIcpCandidateOverlap = refinement.overlap;
    refinement.legacyIcpCandidateCorrespondenceCount =
        aligned.value.correspondenceCount;
    refinement.legacyIcpFixedValidCount = aligned.value.fixedValidCount;
    refinement.legacyIcpMovingValidCount = aligned.value.movingValidCount;
    refinement.legacyIcpInitialStepTranslationMm =
        aligned.value.initialStepTranslationMm;
    refinement.legacyIcpInitialStepRotationRad =
        aligned.value.initialStepRotationRad;
    refinement.legacyIcpRetVal = aligned.value.retVal;
    refinement.legacyIcpStable = aligned.value.stable;
    refinement.legacyIcpPoseUpdateTranslationMm =
        aligned.value.poseUpdateTranslationMm;
    refinement.legacyIcpPoseUpdateRotationRad =
        aligned.value.poseUpdateRotationRad;
    refinement.legacyIcpFixedPointImageSeconds =
        aligned.value.fixedPointImageSeconds;
    refinement.legacyIcpMovingPointImageSeconds =
        aligned.value.movingPointImageSeconds;
    refinement.legacyIcpCoreSeconds = aligned.value.icpCoreSeconds;
    refinement.legacyIcpResultReadSeconds =
        aligned.value.resultReadSeconds;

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
    bool selectionEnabled)
{
    if (!selectionEnabled) {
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
    bool selectionEnabled)
{
    if (!selectionEnabled) {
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
    if (!options.selectPclGicpRecovery) {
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
    summary.legacyIcpFixedPointImageSeconds +=
        refinement.legacyIcpFixedPointImageSeconds;
    summary.legacyIcpMovingPointImageSeconds +=
        refinement.legacyIcpMovingPointImageSeconds;
    summary.legacyIcpCoreSeconds += refinement.legacyIcpCoreSeconds;
    summary.legacyIcpResultReadSeconds +=
        refinement.legacyIcpResultReadSeconds;
}

void accumulateOrderedReferenceIcpSummary(
    PriorPoseFineAlignerSummary& summary,
    const IcpRefinement& refinement)
{
    if (refinement.orderedReferenceIcpAttempted) {
        ++summary.orderedReferenceIcpCandidateCount;
    }
    if (refinement.usedOrderedReferenceIcp) {
        ++summary.orderedReferenceIcpCount;
    }
    if (refinement.orderedReferenceIcpFailed) {
        ++summary.orderedReferenceIcpFailedCount;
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
    result.orderedReferenceIcpAttempted =
        refinement.orderedReferenceIcpAttempted;
    result.orderedReferenceIcpUsed =
        refinement.usedOrderedReferenceIcp;
    result.orderedReferenceIcpFailed =
        refinement.orderedReferenceIcpFailed;
    result.orderedReferenceIcpCandidateValid =
        refinement.orderedReferenceIcpCandidateValid;
    result.orderedReferenceIcpCandidateResidual =
        refinement.orderedReferenceIcpCandidateResidual;
    result.orderedReferenceIcpCandidateOverlap =
        refinement.orderedReferenceIcpCandidateOverlap;
    result.orderedReferenceIcpCandidateCorrespondenceCount =
        refinement.orderedReferenceIcpCandidateCorrespondenceCount;
    result.orderedReferenceIcpFixedValidCount =
        refinement.orderedReferenceIcpFixedValidCount;
    result.orderedReferenceIcpMovingValidCount =
        refinement.orderedReferenceIcpMovingValidCount;
    result.orderedReferenceIcpInitialStepTranslationMm =
        refinement.orderedReferenceIcpInitialStepTranslationMm;
    result.orderedReferenceIcpInitialStepRotationRad =
        refinement.orderedReferenceIcpInitialStepRotationRad;
    result.orderedReferenceIcpPoseUpdateTranslationMm =
        refinement.orderedReferenceIcpPoseUpdateTranslationMm;
    result.orderedReferenceIcpPoseUpdateRotationRad =
        refinement.orderedReferenceIcpPoseUpdateRotationRad;
    result.orderedReferenceIcpFailureCode =
        refinement.orderedReferenceIcpFailureCode;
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
    result.legacyIcpFixedValidCount = refinement.legacyIcpFixedValidCount;
    result.legacyIcpMovingValidCount = refinement.legacyIcpMovingValidCount;
    result.legacyIcpInitialStepTranslationMm =
        refinement.legacyIcpInitialStepTranslationMm;
    result.legacyIcpInitialStepRotationRad =
        refinement.legacyIcpInitialStepRotationRad;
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
    result.largeUpdateRecoveryUsed =
        result.largeUpdateRecoveryUsed || refinement.usedLargeUpdateRecovery;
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
    const PriorPoseFineAlignerOptions& options,
    bool packedSource)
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

        // Packed observations may have no target normals by design. Use their
        // XYZ correspondences directly rather than requiring the ordered path's
        // opt-in fallback, without changing any alignment or validation gate.
        if (!delta && (options.fallbackToPointToPoint || (packedSource && !canUsePointToPlane))) {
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
    const bool packedSource = request.frame != nullptr &&
        request.frame->source().kind == SurfaceSourceKind::PackedSparse;
    auto internalRefinement = refinePoseWithSurfaceMap(sourcePoints,
                                                       surfaceMap,
                                                       initialPose,
                                                       options,
                                                       packedSource);
    if (internalRefinement) {
        recordInternalCandidateMetrics(internalRefinement.value,
                                       internalRefinement.value,
                                       initialPose);
    }
    if (!options.usePclGicp) {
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
                                         options.selectPclGicp);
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
        options.selectPclGicp || allowLargeUpdateFallback);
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
    if (!options.selectGroundedLargeUpdateRecovery ||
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
    result.candidateSource = AlignmentCandidateSource::InitialPose;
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
    result.initialFromCoarseAlignment = request.initialFromCoarseAlignment;
    result.initialCoarseSource = request.initialCoarseSource;
    result.initialCoarseReferenceSource = request.initialCoarseReferenceSource;
    result.initialCoarseReferenceFrameId = request.initialCoarseReferenceFrameId;
    if (request.initialFromCoarseAlignment) {
        result.initialCoarseResidual = request.initialResidual;
        result.initialCoarseCorrespondenceCount =
            request.initialCorrespondenceCount;
    }
    return result;
}

AlignmentResult makeAlignmentCandidateFromRefinement(
    const AlignmentRequest& request,
    const IcpRefinement& refinement,
    TrackingStatusCode status,
    AlignmentCandidateSource source,
    const PriorPoseFineAlignerOptions& options)
{
    AlignmentResult result = makePassThroughResult(request);
    result.status = status;
    result.candidateSource = source;
    result.selectedCandidate = false;
    result.pose = refinement.pose;
    result.residual = refinement.residual;
    result.overlap = refinement.overlap;
    result.correspondenceCount = refinement.correspondenceCount;
    result.iterationCount = refinement.iterationCount;
    copyCandidateMetricsToResult(result, refinement);
    const bool sourceCandidateUsable = [&]() noexcept {
        switch (source) {
        case AlignmentCandidateSource::OrderedReferenceIcp:
            return refinement.orderedReferenceIcpCandidateValid &&
                   !refinement.orderedReferenceIcpFailed;
        case AlignmentCandidateSource::LegacyProjectiveGuide:
            return refinement.legacyProjectiveCandidateValid &&
                   !refinement.legacyProjectiveFailed;
        case AlignmentCandidateSource::LegacyIcpReference:
            return refinement.legacyIcpCandidateValid &&
                   !refinement.legacyIcpFailed;
        case AlignmentCandidateSource::InternalIcp:
            return refinement.internalIcpValid;
        case AlignmentCandidateSource::PclGicp:
            return refinement.pclGicpCandidateValid &&
                   !refinement.pclGicpFailed;
        case AlignmentCandidateSource::InitialPose:
        case AlignmentCandidateSource::CudaColoredDirectTsdf:
        case AlignmentCandidateSource::CudaColoredPointToPlane:
        case AlignmentCandidateSource::CudaMatureSurfaceAnchor:
        case AlignmentCandidateSource::None:
            return false;
        }
        return false;
    }();
    if (sourceCandidateUsable && refinement.pose.allFinite() &&
        isFailure(result.status)) {
        result.status = TrackingStatusCode::Ok;
    }
    result.poseValid =
        refinement.pose.allFinite() &&
        (!isFailure(result.status) || sourceCandidateUsable);
    result.confidence =
        result.poseValid
            ? confidenceFor(request,
                            refinement,
                            options.maxCorrespondenceDistanceMm)
            : 0.0;
    const Eigen::Matrix4f poseUpdate =
        poseDeltaFromInitial(refinement.pose, request.initialPose);
    result.poseUpdateTranslationMm =
        static_cast<double>(poseUpdate.block<3, 1>(0, 3).norm());
    result.poseUpdateRotationRad =
        rotationAngleRad(poseUpdate.block<3, 3>(0, 0));
    result.stable =
        result.poseValid &&
        refinement.correspondenceCount >= options.minCorrespondences;
    result.pointToPlaneUsed = refinement.usedPointToPlane;
    result.pointToPointFallbackUsed = refinement.usedPointToPointFallback;
    result.pclGicpAttempted = refinement.pclGicpAttempted;
    result.pclGicpUsed = refinement.usedPclGicp;
    result.pclGicpRecoveryUsed = refinement.usedPclGicpRecovery;
    result.pclGicpFallbackUsed = refinement.usedPclGicpFallback;
    result.pclGicpFailed = refinement.pclGicpFailed;
    result.largeUpdateRecoveryUsed = refinement.usedLargeUpdateRecovery;
    return result;
}

AlignmentCandidateSource selectedCandidateSourceFor(
    const AlignmentResult& result) noexcept
{
    if (isCudaColoredCandidate(result.candidateSource) ||
        result.candidateSource == AlignmentCandidateSource::CudaMatureSurfaceAnchor) {
        return result.candidateSource;
    }
    if (result.legacyProjectiveUsed) {
        return AlignmentCandidateSource::LegacyProjectiveGuide;
    }
    if (result.legacyIcpUsed) {
        return AlignmentCandidateSource::LegacyIcpReference;
    }
    if (result.orderedReferenceIcpUsed) {
        return AlignmentCandidateSource::OrderedReferenceIcp;
    }
    if (result.pclGicpUsed || result.pclGicpRecoveryUsed ||
        result.pclGicpFallbackUsed) {
        return AlignmentCandidateSource::PclGicp;
    }
    if (result.internalIcpValid) {
        return AlignmentCandidateSource::InternalIcp;
    }
    if (result.poseValid) {
        return AlignmentCandidateSource::InitialPose;
    }
    return AlignmentCandidateSource::None;
}

bool hasCandidateSource(const std::vector<AlignmentResult>& candidates,
                        AlignmentCandidateSource source) noexcept
{
    return std::any_of(candidates.begin(),
                       candidates.end(),
                       [source](const AlignmentResult& candidate) {
                           return candidate.candidateSource == source;
                       });
}

AlignmentResult makeAlignmentCandidateFact(const AlignmentResult& selected,
                                           AlignmentCandidateSource source,
                                           TrackingStatusCode status)
{
    AlignmentResult candidate;
    candidate.frameId = selected.frameId;
    candidate.status = status;
    candidate.candidateSource = source;
    candidate.selectedCandidate = false;
    candidate.pose = Eigen::Matrix4f::Identity();
    candidate.poseValid = false;
    candidate.initialFromCoarseAlignment = selected.initialFromCoarseAlignment;
    candidate.initialCoarseSource = selected.initialCoarseSource;
    candidate.initialCoarseReferenceSource =
        selected.initialCoarseReferenceSource;
    candidate.initialCoarseReferenceFrameId =
        selected.initialCoarseReferenceFrameId;
    candidate.initialCoarseResidual = selected.initialCoarseResidual;
    candidate.initialCoarseCorrespondenceCount =
        selected.initialCoarseCorrespondenceCount;
    return candidate;
}

void appendOrderedReferenceIcpCandidateFact(
    std::vector<AlignmentResult>& candidates,
    const AlignmentResult& selected)
{
    constexpr AlignmentCandidateSource source =
        AlignmentCandidateSource::OrderedReferenceIcp;
    if (!selected.orderedReferenceIcpAttempted ||
        hasCandidateSource(candidates, source)) {
        return;
    }
    AlignmentResult candidate = makeAlignmentCandidateFact(
        selected,
        source,
        selected.orderedReferenceIcpFailed ? TrackingStatusCode::ComputeFailed
                                           : TrackingStatusCode::Ok);
    candidate.residual = selected.orderedReferenceIcpCandidateResidual;
    candidate.overlap = selected.orderedReferenceIcpCandidateOverlap;
    candidate.correspondenceCount =
        selected.orderedReferenceIcpCandidateCorrespondenceCount;
    candidate.poseUpdateTranslationMm =
        selected.orderedReferenceIcpPoseUpdateTranslationMm;
    candidate.poseUpdateRotationRad =
        selected.orderedReferenceIcpPoseUpdateRotationRad;
    candidate.stable = selected.orderedReferenceIcpCandidateValid;
    candidate.orderedReferenceIcpAttempted = true;
    candidate.orderedReferenceIcpUsed = false;
    candidate.orderedReferenceIcpFailed =
        selected.orderedReferenceIcpFailed;
    candidate.orderedReferenceIcpCandidateValid =
        selected.orderedReferenceIcpCandidateValid;
    candidate.orderedReferenceIcpCandidateResidual =
        selected.orderedReferenceIcpCandidateResidual;
    candidate.orderedReferenceIcpCandidateOverlap =
        selected.orderedReferenceIcpCandidateOverlap;
    candidate.orderedReferenceIcpCandidateCorrespondenceCount =
        selected.orderedReferenceIcpCandidateCorrespondenceCount;
    candidate.orderedReferenceIcpFixedValidCount =
        selected.orderedReferenceIcpFixedValidCount;
    candidate.orderedReferenceIcpMovingValidCount =
        selected.orderedReferenceIcpMovingValidCount;
    candidate.orderedReferenceIcpInitialStepTranslationMm =
        selected.orderedReferenceIcpInitialStepTranslationMm;
    candidate.orderedReferenceIcpInitialStepRotationRad =
        selected.orderedReferenceIcpInitialStepRotationRad;
    candidate.orderedReferenceIcpPoseUpdateTranslationMm =
        selected.orderedReferenceIcpPoseUpdateTranslationMm;
    candidate.orderedReferenceIcpPoseUpdateRotationRad =
        selected.orderedReferenceIcpPoseUpdateRotationRad;
    candidate.orderedReferenceIcpFailureCode =
        selected.orderedReferenceIcpFailureCode;
    candidates.push_back(candidate);
}

void appendLegacyProjectiveCandidateFact(
    std::vector<AlignmentResult>& candidates,
    const AlignmentResult& selected)
{
    constexpr AlignmentCandidateSource source =
        AlignmentCandidateSource::LegacyProjectiveGuide;
    if (!selected.legacyProjectiveAttempted ||
        hasCandidateSource(candidates, source)) {
        return;
    }
    AlignmentResult candidate = makeAlignmentCandidateFact(
        selected,
        source,
        selected.legacyProjectiveFailed ? TrackingStatusCode::ComputeFailed
                                        : TrackingStatusCode::Ok);
    candidate.residual = selected.legacyProjectiveCandidateResidual;
    candidate.overlap = selected.legacyProjectiveCandidateOverlap;
    candidate.correspondenceCount =
        selected.legacyProjectiveCandidateCorrespondenceCount;
    candidate.stable = selected.legacyProjectiveCandidateValid;
    candidate.legacyProjectiveAttempted = true;
    candidate.legacyProjectiveUsed = false;
    candidate.legacyProjectiveFallbackUsed =
        selected.legacyProjectiveFallbackUsed;
    candidate.legacyProjectiveFailed =
        selected.legacyProjectiveFailed;
    candidate.legacyProjectiveCandidateValid =
        selected.legacyProjectiveCandidateValid;
    candidate.legacyProjectiveCandidateResidual =
        selected.legacyProjectiveCandidateResidual;
    candidate.legacyProjectiveCandidateOverlap =
        selected.legacyProjectiveCandidateOverlap;
    candidate.legacyProjectiveCandidateCorrespondenceCount =
        selected.legacyProjectiveCandidateCorrespondenceCount;
    candidate.legacyProjectiveCandidateStepFromLastAcceptedTranslationMm =
        selected.legacyProjectiveCandidateStepFromLastAcceptedTranslationMm;
    candidate.legacyProjectiveCandidateStepFromLastAcceptedRotationRad =
        selected.legacyProjectiveCandidateStepFromLastAcceptedRotationRad;
    candidate.legacyProjectiveFailureCode =
        selected.legacyProjectiveFailureCode;
    candidates.push_back(candidate);
}

void appendLegacyIcpCandidateFact(std::vector<AlignmentResult>& candidates,
                                  const AlignmentResult& selected)
{
    constexpr AlignmentCandidateSource source =
        AlignmentCandidateSource::LegacyIcpReference;
    if (!selected.legacyIcpAttempted || hasCandidateSource(candidates, source)) {
        return;
    }
    AlignmentResult candidate = makeAlignmentCandidateFact(
        selected,
        source,
        selected.legacyIcpFailed ? TrackingStatusCode::ComputeFailed
                                 : TrackingStatusCode::Ok);
    candidate.residual = selected.legacyIcpCandidateResidual;
    candidate.overlap = selected.legacyIcpCandidateOverlap;
    candidate.correspondenceCount =
        selected.legacyIcpCandidateCorrespondenceCount;
    candidate.poseUpdateTranslationMm =
        selected.legacyIcpPoseUpdateTranslationMm;
    candidate.poseUpdateRotationRad =
        selected.legacyIcpPoseUpdateRotationRad;
    candidate.stable = selected.legacyIcpStable;
    candidate.legacyIcpAttempted = true;
    candidate.legacyIcpUsed = false;
    candidate.legacyIcpFailed = selected.legacyIcpFailed;
    candidate.legacyIcpCandidateValid = selected.legacyIcpCandidateValid;
    candidate.legacyIcpCandidateResidual =
        selected.legacyIcpCandidateResidual;
    candidate.legacyIcpCandidateOverlap =
        selected.legacyIcpCandidateOverlap;
    candidate.legacyIcpCandidateCorrespondenceCount =
        selected.legacyIcpCandidateCorrespondenceCount;
    candidate.legacyIcpFixedValidCount =
        selected.legacyIcpFixedValidCount;
    candidate.legacyIcpMovingValidCount =
        selected.legacyIcpMovingValidCount;
    candidate.legacyIcpInitialStepTranslationMm =
        selected.legacyIcpInitialStepTranslationMm;
    candidate.legacyIcpInitialStepRotationRad =
        selected.legacyIcpInitialStepRotationRad;
    candidate.legacyIcpRetVal = selected.legacyIcpRetVal;
    candidate.legacyIcpStable = selected.legacyIcpStable;
    candidate.legacyIcpPoseUpdateTranslationMm =
        selected.legacyIcpPoseUpdateTranslationMm;
    candidate.legacyIcpPoseUpdateRotationRad =
        selected.legacyIcpPoseUpdateRotationRad;
    candidates.push_back(candidate);
}

void appendInternalIcpCandidateFact(std::vector<AlignmentResult>& candidates,
                                    const AlignmentResult& selected)
{
    constexpr AlignmentCandidateSource source =
        AlignmentCandidateSource::InternalIcp;
    if (!selected.internalIcpValid || hasCandidateSource(candidates, source)) {
        return;
    }
    AlignmentResult candidate =
        makeAlignmentCandidateFact(selected, source, TrackingStatusCode::Ok);
    candidate.residual = selected.internalIcpResidual;
    candidate.overlap = selected.internalIcpOverlap;
    candidate.correspondenceCount =
        selected.internalIcpCorrespondenceCount;
    candidate.poseUpdateTranslationMm =
        selected.internalIcpPoseUpdateTranslationMm;
    candidate.poseUpdateRotationRad =
        selected.internalIcpPoseUpdateRotationRad;
    candidate.stable = true;
    candidate.internalIcpValid = true;
    candidate.internalIcpResidual = selected.internalIcpResidual;
    candidate.internalIcpOverlap = selected.internalIcpOverlap;
    candidate.internalIcpCorrespondenceCount =
        selected.internalIcpCorrespondenceCount;
    candidate.internalIcpPoseUpdateTranslationMm =
        selected.internalIcpPoseUpdateTranslationMm;
    candidate.internalIcpPoseUpdateRotationRad =
        selected.internalIcpPoseUpdateRotationRad;
    candidate.competingCandidateStepFromLastAcceptedTranslationMm =
        selected.competingCandidateStepFromLastAcceptedTranslationMm;
    candidate.competingCandidateStepFromLastAcceptedRotationRad =
        selected.competingCandidateStepFromLastAcceptedRotationRad;
    candidates.push_back(candidate);
}

void appendPclGicpCandidateFact(std::vector<AlignmentResult>& candidates,
                                const AlignmentResult& selected)
{
    constexpr AlignmentCandidateSource source = AlignmentCandidateSource::PclGicp;
    if ((!selected.pclGicpAttempted && !selected.pclGicpCandidateValid) ||
        hasCandidateSource(candidates, source)) {
        return;
    }
    AlignmentResult candidate = makeAlignmentCandidateFact(
        selected,
        source,
        selected.pclGicpFailed ? TrackingStatusCode::ComputeFailed
                               : TrackingStatusCode::Ok);
    candidate.residual = selected.pclGicpCandidateResidual;
    candidate.overlap = selected.pclGicpCandidateOverlap;
    candidate.correspondenceCount =
        selected.pclGicpCandidateCorrespondenceCount;
    candidate.poseUpdateTranslationMm =
        selected.pclGicpCandidatePoseUpdateTranslationMm;
    candidate.poseUpdateRotationRad =
        selected.pclGicpCandidatePoseUpdateRotationRad;
    candidate.stable = selected.pclGicpCandidateValid;
    candidate.pclGicpAttempted = selected.pclGicpAttempted;
    candidate.pclGicpUsed = false;
    candidate.pclGicpRecoveryUsed = selected.pclGicpRecoveryUsed;
    candidate.pclGicpFallbackUsed = selected.pclGicpFallbackUsed;
    candidate.pclGicpFailed = selected.pclGicpFailed;
    candidate.pclGicpDecision = selected.pclGicpDecision;
    candidate.pclGicpCandidateValid = selected.pclGicpCandidateValid;
    candidate.pclGicpCandidateResidual =
        selected.pclGicpCandidateResidual;
    candidate.pclGicpCandidateOverlap =
        selected.pclGicpCandidateOverlap;
    candidate.pclGicpCandidateCorrespondenceCount =
        selected.pclGicpCandidateCorrespondenceCount;
    candidate.pclGicpCandidatePoseUpdateTranslationMm =
        selected.pclGicpCandidatePoseUpdateTranslationMm;
    candidate.pclGicpCandidatePoseUpdateRotationRad =
        selected.pclGicpCandidatePoseUpdateRotationRad;
    candidate.pclGicpResidualRatio = selected.pclGicpResidualRatio;
    candidate.pclGicpExtraPoseUpdateTranslationMm =
        selected.pclGicpExtraPoseUpdateTranslationMm;
    candidate.pclGicpExtraPoseUpdateRotationRad =
        selected.pclGicpExtraPoseUpdateRotationRad;
    candidate.pclGicpRecoveryStepFromLastAcceptedTranslationMm =
        selected.pclGicpRecoveryStepFromLastAcceptedTranslationMm;
    candidate.pclGicpRecoveryStepFromLastAcceptedRotationRad =
        selected.pclGicpRecoveryStepFromLastAcceptedRotationRad;
    candidates.push_back(candidate);
}

void appendFineAlignmentCandidateFacts(
    std::vector<AlignmentResult>& candidates,
    const AlignmentResult& selected)
{
    appendOrderedReferenceIcpCandidateFact(candidates, selected);
    appendLegacyIcpCandidateFact(candidates, selected);
    appendLegacyProjectiveCandidateFact(candidates, selected);
    appendInternalIcpCandidateFact(candidates, selected);
    appendPclGicpCandidateFact(candidates, selected);
}

void clearAdapterCandidateSelection(std::vector<AlignmentResult>& candidates) noexcept
{
    for (AlignmentResult& candidate : candidates) {
        candidate.selectedCandidate = false;
    }
}

} // namespace

PriorPoseFineAligner::PriorPoseFineAligner()
    : orderedReferencePixelCache_(std::make_unique<OrderedReferencePixelCache>())
{
}

PriorPoseFineAligner::PriorPoseFineAligner(PriorPoseFineAlignerOptions options)
    : PriorPoseFineAligner(options, nullptr)
{
}

PriorPoseFineAligner::PriorPoseFineAligner(PriorPoseFineAlignerOptions options,
                                         const CudaTsdfSurfaceState* cudaState)
    : options_(options)
    , orderedReferencePixelCache_(std::make_unique<OrderedReferencePixelCache>())
    , cudaColoredAligner_(options.useCudaColoredDirectTsdf
          ? std::make_unique<CudaColoredFineAligner>(cudaState) : nullptr)
{
}

PriorPoseFineAligner::~PriorPoseFineAligner() = default;

TrackingResult<std::vector<AlignmentResult>> PriorPoseFineAligner::alignCandidates(
    const AlignmentRequest& request)
{
    auto selected = align(request);

    std::vector<AlignmentResult> candidates = lastAlignmentCandidates_;
    if (candidates.empty()) {
        AlignmentResult selectedResult = selected.value;
        selectedResult.candidateSource =
            selectedCandidateSourceFor(selectedResult);
        selectedResult.selectedCandidate = false;
        candidates.push_back(selectedResult);
        appendFineAlignmentCandidateFacts(candidates, selectedResult);
    }
    clearAdapterCandidateSelection(candidates);

    if (!selected) {
        auto failure =
            TrackingResult<std::vector<AlignmentResult>>::failure(
                selected.code,
                selected.error.module,
                selected.error.reason,
                selected.error.legacyCode);
        failure.value = std::move(candidates);
        return failure;
    }

    return TrackingResult<std::vector<AlignmentResult>>::success(
        std::move(candidates));
}

void PriorPoseFineAligner::recordDiagnostic(const AlignmentRequest& request,
                                            const AlignmentResult& result)
{
    PriorPoseFineAlignerFrameDiagnostic diagnostic;
    diagnostic.frameId = request.frameId;
    diagnostic.attemptKind = request.attemptKind;
    diagnostic.parentAttemptKind = request.parentAttemptKind;
    diagnostic.alternatePriorHypothesis = request.alternatePriorHypothesis;
    diagnostic.status = result.status;
    diagnostic.priorSource = request.priorSource;
    diagnostic.referenceSource = request.reference.source;
    diagnostic.referenceValidCount = request.reference.quality.validCount;
    diagnostic.referenceSourceValidCount =
        request.reference.quality.sourceValidCount;
    diagnostic.referenceNativeViewKind =
        request.reference.nativeReferenceViewKind;
    diagnostic.referenceNativeViewAvailable =
        request.reference.nativeReferenceView != nullptr;
    diagnostic.referenceOrderedFrameAvailable =
        request.reference.orderedReferenceFrame != nullptr;
    diagnostic.referenceOrderedPoseValid =
        request.reference.orderedReferencePoseValid;
    diagnostic.referenceSupportsLargeUpdateRecovery =
        request.reference.supportsLargeUpdateRecovery;
    diagnostic.referencePointCount = request.reference.provenance.pointCount;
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
    diagnostic.initialFromCoarseAlignment =
        result.initialFromCoarseAlignment;
    diagnostic.initialCoarseSource = result.initialCoarseSource;
    diagnostic.initialCoarseReferenceSource =
        result.initialCoarseReferenceSource;
    diagnostic.initialCoarseReferenceFrameId =
        result.initialCoarseReferenceFrameId;
    diagnostic.initialCoarseResidual = result.initialCoarseResidual;
    diagnostic.initialCoarseCorrespondenceCount =
        result.initialCoarseCorrespondenceCount;
    if (diagnostic.initialFromCoarseAlignment && request.initialPoseValid &&
        request.reference.orderedReferencePoseValid) {
        const Eigen::Matrix4f coarseInitialToFineReference =
            request.reference.orderedReferencePose.inverse() *
            request.initialPose;
        diagnostic.initialCoarseFineReferenceStepValid = true;
        diagnostic.initialCoarseFineReferenceStepTranslationMm =
            static_cast<double>(
                coarseInitialToFineReference.block<3, 1>(0, 3).norm());
        diagnostic.initialCoarseFineReferenceStepRotationRad =
            rotationAngleRad(
                coarseInitialToFineReference.block<3, 3>(0, 0));
    }
    diagnostic.pointToPlaneUsed = result.pointToPlaneUsed;
    diagnostic.pointToPointFallbackUsed = result.pointToPointFallbackUsed;
    diagnostic.orderedReferenceIcpAttempted =
        result.orderedReferenceIcpAttempted;
    diagnostic.orderedReferenceIcpUsed =
        result.orderedReferenceIcpUsed;
    diagnostic.orderedReferenceIcpFailed =
        result.orderedReferenceIcpFailed;
    diagnostic.orderedReferenceIcpCandidateValid =
        result.orderedReferenceIcpCandidateValid;
    diagnostic.orderedReferenceIcpCandidateResidual =
        result.orderedReferenceIcpCandidateResidual;
    diagnostic.orderedReferenceIcpCandidateOverlap =
        result.orderedReferenceIcpCandidateOverlap;
    diagnostic.orderedReferenceIcpCandidateCorrespondenceCount =
        result.orderedReferenceIcpCandidateCorrespondenceCount;
    diagnostic.orderedReferenceIcpFixedValidCount =
        result.orderedReferenceIcpFixedValidCount;
    diagnostic.orderedReferenceIcpMovingValidCount =
        result.orderedReferenceIcpMovingValidCount;
    diagnostic.orderedReferenceIcpInitialStepTranslationMm =
        result.orderedReferenceIcpInitialStepTranslationMm;
    diagnostic.orderedReferenceIcpInitialStepRotationRad =
        result.orderedReferenceIcpInitialStepRotationRad;
    diagnostic.orderedReferenceIcpPoseUpdateTranslationMm =
        result.orderedReferenceIcpPoseUpdateTranslationMm;
    diagnostic.orderedReferenceIcpPoseUpdateRotationRad =
        result.orderedReferenceIcpPoseUpdateRotationRad;
    diagnostic.orderedReferenceIcpFailureCode =
        result.orderedReferenceIcpFailureCode;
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
    diagnostic.legacyIcpFixedValidCount = result.legacyIcpFixedValidCount;
    diagnostic.legacyIcpMovingValidCount = result.legacyIcpMovingValidCount;
    diagnostic.legacyIcpInitialStepTranslationMm =
        result.legacyIcpInitialStepTranslationMm;
    diagnostic.legacyIcpInitialStepRotationRad =
        result.legacyIcpInitialStepRotationRad;
    diagnostic.legacyIcpRetVal = result.legacyIcpRetVal;
    diagnostic.legacyIcpStable = result.legacyIcpStable;
    diagnostic.legacyIcpUsedNativeReference =
        result.legacyIcpAttempted &&
        request.reference.nativeReferenceViewKind ==
            ReferenceNativeViewKind::LegacyPointImage &&
        request.reference.nativeReferenceView != nullptr;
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
    lastAlignmentCandidates_.clear();
    ScopedSeconds totalAlignTimer(summary_.totalAlignSeconds);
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

    if (cudaColoredAligner_ && request.lastAcceptedPoseValid &&
        request.frame->extent().ordered()) {
        result.poseValid = false;
        result.stable = false;
        const bool anchored = request.matureSurface != nullptr &&
            cudaColoredAligner_->refineMatureSurface(*request.matureSurface, options_, result);
        if (!anchored) result.status = cudaColoredAligner_->refine(request, options_, result);
        const auto* prediction = request.kinematic;
        if (!anchored && prediction && prediction->continuous()) {
            const auto validateMotion = [&](AlignmentResult& fit) {
                if (isOk(fit.status) && !prediction->withinMotionEnvelope(fit.pose)) {
                    fit.status = TrackingStatusCode::ComputeFailed;
                    fit.poseValid = fit.stable = false;
                } else if (isOk(fit.status)) {
                    fit.cudaInnovationSquared = prediction->innovationSquared(fit.pose);
                }
            };
            const auto score = [&](const AlignmentResult& fit) {
                return fit.residual + 0.15 * (1.0 - fit.overlap) +
                    0.006 * fit.cudaInnovationSquared;
            };
            validateMotion(result);
            const auto compete = [&](const Eigen::Matrix4f& seed) {
                AlignmentRequest alternative = request;
                alternative.initialPose = seed;
                AlignmentResult fit = makePassThroughResult(alternative);
                fit.poseValid = fit.stable = false;
                fit.status = cudaColoredAligner_->refine(alternative, options_, fit);
                validateMotion(fit);
                if (isOk(fit.status) && (!isOk(result.status) || score(fit) < score(result))) {
                    result = fit;
                }
            };
            if (request.competingCoarseSeed && !request.initialFromCoarseAlignment) {
                compete(request.competingCoarseSeed->pose);
            }
            if ((!isOk(result.status) || prediction->needsCompetingSeed(request.initialPose) ||
                 request.competingCoarseSeed) &&
                (request.initialPose - prediction->pose).cwiseAbs().maxCoeff() > 1.0e-4F) {
                compete(prediction->pose);
            }
            // These decisions still go through the ungrounded pose validator.
            // Avoid starting the legacy particle race for a strong, continuous GPU fit.
            result.cudaKinematicVerified = isOk(result.status) && result.overlap >= 0.42 &&
                result.residual <= 0.16 && result.cudaInnovationSquared <= 16.8;
        }
        recordDiagnostic(request, result);
        if (!isOk(result.status)) {
            ++summary_.failedCount;
            ++summary_.cudaFineFailedCount;
            auto failure = TrackingResult<AlignmentResult>::failure(
                result.status, kModule, "CUDA fine alignment did not establish a supported pose");
            failure.value = result;
            return failure;
        }
        ++summary_.refinedCount;
        if (result.candidateSource == AlignmentCandidateSource::CudaColoredDirectTsdf) {
            ++summary_.cudaDirectCount;
        } else if (result.candidateSource == AlignmentCandidateSource::CudaColoredPointToPlane) {
            ++summary_.cudaPointToPlaneCount;
        }
        summary_.cudaPhotoCount += result.cudaPhotoCount;
        summary_.lastIterationCount = result.iterationCount;
        summary_.lastCorrespondenceCount = result.correspondenceCount;
        summary_.lastResidual = result.residual;
        summary_.lastOverlap = result.overlap;
        summary_.lastConfidence = result.confidence;
        summary_.lastPoseUpdateTranslationMm = result.poseUpdateTranslationMm;
        summary_.lastPoseUpdateRotationRad = result.poseUpdateRotationRad;
        return TrackingResult<AlignmentResult>::success(result);
    }

    const auto* surfaceMap = dynamic_cast<const SurfaceCorrespondenceMap*>(
        request.reference.surfaceMap);
    const bool surfaceMapAvailable =
        surfaceMap != nullptr && request.reference.quality.validCount > 0;
    const bool orderedNativeReferenceAvailable =
        (request.reference.orderedReferenceFrame != nullptr ||
         (request.reference.nativeReferenceViewKind ==
              ReferenceNativeViewKind::LegacyPointImage &&
          request.reference.nativeReferenceView != nullptr)) &&
        request.reference.orderedReferencePoseValid;
    if (!surfaceMapAvailable && !orderedNativeReferenceAvailable) {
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

    AlignmentRequest workingRequest = request;
    std::vector<AlignmentResult> evaluatedAlignmentCandidates;
    auto appendRefinementCandidate =
        [&](const TrackingResult<IcpRefinement>& refinement,
            AlignmentCandidateSource source) {
            if (source == AlignmentCandidateSource::None ||
                hasCandidateSource(evaluatedAlignmentCandidates, source)) {
                return;
            }
            const TrackingStatusCode status =
                refinement ? TrackingStatusCode::Ok : refinement.code;
            evaluatedAlignmentCandidates.push_back(
                makeAlignmentCandidateFromRefinement(workingRequest,
                                                     refinement.value,
                                                     status,
                                                     source,
                                                     options_));
        };
    auto publishAlignmentCandidates =
        [&](AlignmentResult& selectedResult) {
            selectedResult.candidateSource =
                selectedCandidateSourceFor(selectedResult);
            selectedResult.selectedCandidate =
                selectedResult.status == TrackingStatusCode::Ok &&
                selectedResult.poseValid;
            lastAlignmentCandidates_.clear();
            lastAlignmentCandidates_.push_back(selectedResult);
            for (const AlignmentResult& candidate :
                 evaluatedAlignmentCandidates) {
                if (!hasCandidateSource(lastAlignmentCandidates_,
                                        candidate.candidateSource)) {
                    lastAlignmentCandidates_.push_back(candidate);
                }
            }
            appendFineAlignmentCandidateFacts(lastAlignmentCandidates_,
                                              selectedResult);
        };
    TrackingResult<std::vector<Eigen::Vector3f>> sourcePoints;
    {
        ScopedSeconds timer(summary_.collectFramePointsSeconds);
        sourcePoints =
            collectFramePoints(*workingRequest.frame, options_.maxSourcePoints);
    }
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

    OrderedProjectiveReferenceContext orderedProjectiveReference;
    {
        ScopedSeconds timer(summary_.orderedReferenceSelectionSeconds);
        orderedProjectiveReference =
            selectOrderedProjectiveReference(workingRequest);
    }
    bool legacyParticleReferenceAttempted = false;
    bool legacyParticleReferenceUsed = false;
    bool legacyParticleReferenceFailed = false;
    double legacyParticleReferenceResidual = 0.0;
    double legacyParticleReferenceUpdateTranslationMm = 0.0;
    double legacyParticleReferenceUpdateRotationRad = 0.0;

    PoseGeometryEvaluation initialGeometry;
    bool initialGeometryEvaluated = false;
    auto evaluateInitialGeometry =
        [&]() -> const PoseGeometryEvaluation& {
        if (!initialGeometryEvaluated) {
            ScopedSeconds timer(summary_.initialGeometrySeconds);
            if (surfaceMapAvailable) {
                initialGeometry =
                    evaluatePoseGeometry(sourcePoints.value,
                                         *surfaceMap,
                                         workingRequest.initialPose,
                                         options_);
            } else {
                initialGeometry = PoseGeometryEvaluation{};
            }
            initialGeometryEvaluated = true;
        }
        return initialGeometry;
    };

    const bool initialGeometryFastAcceptEligible =
        options_.useInitialGeometryFastAccept &&
        !workingRequest.initialFromCoarseAlignment &&
        !workingRequest.allowLegacyIcpReferenceRescue &&
        workingRequest.priorSource != MotionPriorSource::ParticleFallback &&
        workingRequest.reference.source == ReferenceSource::TsdfRaycast &&
        workingRequest.reference.supportsLargeUpdateRecovery &&
        surfaceMapAvailable;
    if (initialGeometryFastAcceptEligible) {
        ++summary_.initialGeometryFastAcceptCandidateCount;
        const PoseGeometryEvaluation& geometry = evaluateInitialGeometry();
        const bool geometryUsable =
            geometry.correspondenceCount >= options_.minCorrespondences &&
            geometry.residual <= options_.maxCorrespondenceDistanceMm;
        if (geometryUsable) {
            result.status = TrackingStatusCode::Ok;
            result.pose = workingRequest.initialPose;
            result.poseValid = true;
            result.residual = geometry.residual;
            result.overlap = geometry.overlap;
            result.correspondenceCount = geometry.correspondenceCount;
            result.iterationCount = 0;
            result.confidence = confidenceForGeometry(
                workingRequest,
                geometry,
                options_.maxCorrespondenceDistanceMm);
            result.poseUpdateTranslationMm = 0.0;
            result.poseUpdateRotationRad = 0.0;
            result.stable =
                geometry.correspondenceCount >= options_.minCorrespondences;
            ++summary_.initialGeometryFastAcceptCount;
            ++summary_.refinedCount;
            summary_.lastIterationCount = result.iterationCount;
            summary_.lastCorrespondenceCount = result.correspondenceCount;
            summary_.lastResidual = result.residual;
            summary_.lastOverlap = result.overlap;
            summary_.lastConfidence = result.confidence;
            summary_.lastPoseUpdateTranslationMm =
                result.poseUpdateTranslationMm;
            summary_.lastPoseUpdateRotationRad =
                result.poseUpdateRotationRad;
            publishAlignmentCandidates(result);
            recordDiagnostic(workingRequest, result);
            return TrackingResult<AlignmentResult>::success(result);
        }
        ++summary_.initialGeometryFastAcceptRejectedCount;
    }

    const bool coarseInitialGeometryFastAcceptEligible =
        options_.useCoarseInitialGeometryFastAccept &&
        workingRequest.initialFromCoarseAlignment &&
        isMapReferenceCoarseAlignmentSource(workingRequest.initialCoarseSource) &&
        workingRequest.initialCoarseReferenceSource ==
            ReferenceSource::TsdfRaycast &&
        workingRequest.reference.source == ReferenceSource::TsdfRaycast &&
        workingRequest.reference.supportsLargeUpdateRecovery &&
        surfaceMapAvailable;
    if (coarseInitialGeometryFastAcceptEligible) {
        ++summary_.coarseInitialGeometryFastAcceptCandidateCount;
        const PoseGeometryEvaluation& geometry = evaluateInitialGeometry();
        const bool geometryUsable =
            geometry.correspondenceCount >= options_.minCorrespondences &&
            geometry.residual <= options_.maxCorrespondenceDistanceMm;
        if (geometryUsable) {
            result.status = TrackingStatusCode::Ok;
            result.pose = workingRequest.initialPose;
            result.poseValid = true;
            result.residual = geometry.residual;
            result.overlap = geometry.overlap;
            result.correspondenceCount = geometry.correspondenceCount;
            result.iterationCount = 0;
            result.confidence = confidenceForGeometry(
                workingRequest,
                geometry,
                options_.maxCorrespondenceDistanceMm);
            result.poseUpdateTranslationMm = 0.0;
            result.poseUpdateRotationRad = 0.0;
            result.stable =
                geometry.correspondenceCount >= options_.minCorrespondences;
            ++summary_.coarseInitialGeometryFastAcceptCount;
            ++summary_.refinedCount;
            summary_.lastIterationCount = result.iterationCount;
            summary_.lastCorrespondenceCount = result.correspondenceCount;
            summary_.lastResidual = result.residual;
            summary_.lastOverlap = result.overlap;
            summary_.lastConfidence = result.confidence;
            summary_.lastPoseUpdateTranslationMm =
                result.poseUpdateTranslationMm;
            summary_.lastPoseUpdateRotationRad =
                result.poseUpdateRotationRad;
            publishAlignmentCandidates(result);
            recordDiagnostic(workingRequest, result);
            return TrackingResult<AlignmentResult>::success(result);
        }
        ++summary_.coarseInitialGeometryFastAcceptRejectedCount;
    }

    const bool orderedReferenceCandidateAvailable =
        orderedProjectiveReference.poseValid &&
        (orderedProjectiveReference.frame != nullptr ||
         orderedProjectiveReference.legacyNativeReferenceView != nullptr);
    const bool projectiveGuideCandidateEnabled =
        options_.useLegacyProjectiveGuideAlignment &&
        orderedReferenceCandidateAvailable;
    TrackingResult<IcpRefinement> projectiveRefinement =
        TrackingResult<IcpRefinement>::failure(
            TrackingStatusCode::NotImplemented,
            kModule,
            "ordered projective guide alignment was not evaluated");
    bool projectiveRefinementEvaluated = false;
    auto evaluateProjectiveRefinement =
        [&]() -> TrackingResult<IcpRefinement>& {
        if (!projectiveRefinementEvaluated && projectiveGuideCandidateEnabled) {
            {
                ScopedSeconds timer(summary_.legacyProjectiveSeconds);
                projectiveRefinement =
                    refinePoseWithOrderedProjectiveGuide(workingRequest,
                                                         options_);
            }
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
            projectiveRefinementEvaluated = true;
        }
        return projectiveRefinement;
    };

    const bool legacyIcpReferenceEvaluationEnabled =
        orderedReferenceCandidateAvailable &&
        options_.useLegacyIcpReferenceAlignment &&
        !workingRequest.skipLegacyIcpReferenceAlignment &&
        (options_.selectLegacyIcpReferenceAlignment ||
         workingRequest.allowLegacyIcpReferenceRescue ||
         workingRequest.diagnoseLegacyIcpReferenceAlignment);
    TrackingResult<IcpRefinement> orderedReferenceIcpRefinement =
        TrackingResult<IcpRefinement>::failure(
            TrackingStatusCode::NotImplemented,
            kModule,
            "ordered reference ICP was not evaluated");
    const bool orderedReferenceIcpEvaluationEnabled =
        orderedReferenceCandidateAvailable &&
        options_.useOrderedReferenceIcp &&
        !workingRequest.skipOrderedReferenceIcp;
    bool orderedReferenceIcpRefinementEvaluated = false;
    auto evaluateOrderedReferenceIcpRefinement =
        [&]() -> TrackingResult<IcpRefinement>& {
        if (!orderedReferenceIcpRefinementEvaluated &&
            orderedReferenceIcpEvaluationEnabled) {
            {
                ScopedSeconds timer(summary_.orderedReferenceIcpSeconds);
                orderedReferenceIcpRefinement =
                    refinePoseWithOrderedReferenceIcp(workingRequest,
                orderedProjectiveReference,
                options_,
                &summary_,
                orderedReferencePixelCache_.get());
            }
            orderedReferenceIcpRefinement.value.legacyParticleReferenceAttempted =
                legacyParticleReferenceAttempted;
            orderedReferenceIcpRefinement.value.usedLegacyParticleReference =
                legacyParticleReferenceUsed;
            orderedReferenceIcpRefinement.value.legacyParticleReferenceFailed =
                legacyParticleReferenceFailed;
            orderedReferenceIcpRefinement.value.legacyParticleReferenceResidual =
                legacyParticleReferenceResidual;
            orderedReferenceIcpRefinement.value.legacyParticleReferencePoseUpdateTranslationMm =
                legacyParticleReferenceUpdateTranslationMm;
            orderedReferenceIcpRefinement.value.legacyParticleReferencePoseUpdateRotationRad =
                legacyParticleReferenceUpdateRotationRad;
            orderedReferenceIcpRefinementEvaluated = true;
        }
        return orderedReferenceIcpRefinement;
    };

    TrackingResult<IcpRefinement> legacyIcpRefinement =
        TrackingResult<IcpRefinement>::failure(
            TrackingStatusCode::NotImplemented,
            kModule,
            "legacy ICP reference alignment was not evaluated");
    bool legacyIcpRefinementEvaluated = false;
    auto evaluateLegacyIcpRefinement =
        [&]() -> TrackingResult<IcpRefinement>& {
        if (!legacyIcpRefinementEvaluated &&
            legacyIcpReferenceEvaluationEnabled) {
            if (!legacyIcpReferenceAligner_) {
                legacyIcpReferenceAligner_ =
                    std::make_unique<LegacyIcpReferenceAligner>(
                        legacyIcpReferenceOptions(options_));
            }
            {
                ScopedSeconds timer(summary_.legacyIcpSeconds);
                legacyIcpRefinement =
                    refinePoseWithLegacyIcpReference(
                        workingRequest,
                        orderedProjectiveReference,
                        options_,
                        *legacyIcpReferenceAligner_);
            }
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
            legacyIcpRefinementEvaluated = true;
        }
        return legacyIcpRefinement;
    };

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
                if (surfaceMapAvailable) {
                    ScopedSeconds timer(summary_.competingRefinementSeconds);
                    competingRefinement =
                        refinePoseWithCandidates(
                            sourcePoints.value,
                            *surfaceMap,
                            workingRequest.initialPose,
                            workingRequest,
                            options_,
                            options_.selectPclGicpOnLargeInternalUpdate &&
                                workingRequest.reference.supportsLargeUpdateRecovery &&
                                initialPoseWithinLargeUpdateFallbackBounds(
                                    workingRequest,
                                    options_));
                } else {
                    competingRefinement =
                        TrackingResult<IcpRefinement>::failure(
                            TrackingStatusCode::NotImplemented,
                            kModule,
                            "surface-map correspondence refinement was not available");
                }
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
    bool selectedCandidate = false;
    const bool preferOrderedReferenceIcp =
        options_.selectOrderedReferenceIcp &&
        !workingRequest.allowLegacyIcpReferenceRescue;
    if (orderedReferenceIcpEvaluationEnabled &&
        preferOrderedReferenceIcp) {
        TrackingResult<IcpRefinement>& orderedIcp =
            evaluateOrderedReferenceIcpRefinement();
        appendRefinementCandidate(orderedIcp,
                                  AlignmentCandidateSource::OrderedReferenceIcp);
        if (orderedIcp) {
            refinement = orderedIcp;
            selectedCandidate = true;
        }
    }
    if (orderedReferenceIcpEvaluationEnabled &&
        !preferOrderedReferenceIcp &&
        options_.evaluateNonPreferredOrderedReferenceIcp) {
        TrackingResult<IcpRefinement>& orderedIcp =
            evaluateOrderedReferenceIcpRefinement();
        appendRefinementCandidate(orderedIcp,
                                  AlignmentCandidateSource::OrderedReferenceIcp);
    } else if (orderedReferenceIcpEvaluationEnabled &&
               !preferOrderedReferenceIcp) {
        ++summary_.orderedReferenceIcpSkippedNonPreferredCount;
    }
    if (!selectedCandidate &&
        legacyIcpReferenceEvaluationEnabled &&
        options_.selectLegacyIcpReferenceAlignment) {
        TrackingResult<IcpRefinement>& legacyIcp =
            evaluateLegacyIcpRefinement();
        appendRefinementCandidate(legacyIcp,
                                  AlignmentCandidateSource::LegacyIcpReference);
        const bool legacyIcpNeedsArbitration =
            legacyIcp &&
            legacyIcpNeedsCoarseLocalBasinArbitration(legacyIcp.value,
                                                      workingRequest,
                                                      options_);
        if (legacyIcp && !legacyIcpNeedsArbitration) {
            refinement = legacyIcp;
            selectedCandidate = true;
        } else if (!legacyIcp) {
            refinement = legacyIcp;
            selectedCandidate = true;
            (void)evaluateProjectiveRefinement();
        }
    }
    if (!selectedCandidate) {
        TrackingResult<IcpRefinement>& evaluatedProjective =
            evaluateProjectiveRefinement();
        if (projectiveGuideCandidateEnabled) {
            appendRefinementCandidate(
                evaluatedProjective,
                AlignmentCandidateSource::LegacyProjectiveGuide);
        }
        const bool projectiveReady =
            projectiveGuideCandidateEnabled &&
            evaluatedProjective &&
            options_.selectLegacyProjectiveGuideAlignment;
        const bool projectiveNeedsArbitration =
            projectiveReady &&
            legacyProjectiveNeedsArbitration(evaluatedProjective.value,
                                             workingRequest,
                                             options_);
        if (projectiveReady && !projectiveNeedsArbitration) {
            refinement = evaluatedProjective;
        } else {
            TrackingResult<IcpRefinement>& competing =
                evaluateCompetingRefinement();
            appendRefinementCandidate(
                competing,
                competing && competing.value.usedPclGicp
                    ? AlignmentCandidateSource::PclGicp
                    : AlignmentCandidateSource::InternalIcp);
            if (projectiveReady &&
                shouldSelectLegacyProjectiveCandidate(evaluatedProjective.value,
                                                     competing,
                                                     workingRequest,
                                                     options_)) {
                refinement = evaluatedProjective;
                copyCompetingCandidateMetrics(refinement.value, competing);
            } else {
                if (projectiveReady) {
                    markLegacyProjectiveArbitrationRejected(
                        evaluatedProjective.value);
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
        projectiveRefinementEvaluated &&
        (!refinement || !refinement.value.usedLegacyProjective)) {
        refinement.value.legacyProjectiveAttempted = true;
        refinement.value.legacyProjectiveFailed =
            !projectiveRefinement ||
            projectiveRefinement.value.legacyProjectiveFailed;
        copyLegacyProjectiveCandidateMetrics(refinement.value,
                                             projectiveRefinement.value);
    }
    if (orderedReferenceIcpEvaluationEnabled &&
        orderedReferenceIcpRefinementEvaluated &&
        (!refinement || !refinement.value.usedOrderedReferenceIcp)) {
        copyOrderedReferenceIcpCandidateMetrics(
            refinement.value,
            orderedReferenceIcpRefinement.value);
    }
    if (legacyIcpReferenceEvaluationEnabled &&
        legacyIcpRefinementEvaluated &&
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
        refinement.value.legacyIcpFixedValidCount =
            legacyIcpRefinement.value.legacyIcpFixedValidCount;
        refinement.value.legacyIcpMovingValidCount =
            legacyIcpRefinement.value.legacyIcpMovingValidCount;
        refinement.value.legacyIcpInitialStepTranslationMm =
            legacyIcpRefinement.value.legacyIcpInitialStepTranslationMm;
        refinement.value.legacyIcpInitialStepRotationRad =
            legacyIcpRefinement.value.legacyIcpInitialStepRotationRad;
        refinement.value.legacyIcpRetVal =
            legacyIcpRefinement.value.legacyIcpRetVal;
        refinement.value.legacyIcpStable =
            legacyIcpRefinement.value.legacyIcpStable;
        refinement.value.legacyIcpPoseUpdateTranslationMm =
            legacyIcpRefinement.value.legacyIcpPoseUpdateTranslationMm;
        refinement.value.legacyIcpPoseUpdateRotationRad =
            legacyIcpRefinement.value.legacyIcpPoseUpdateRotationRad;
        refinement.value.legacyIcpFixedPointImageSeconds =
            legacyIcpRefinement.value.legacyIcpFixedPointImageSeconds;
        refinement.value.legacyIcpMovingPointImageSeconds =
            legacyIcpRefinement.value.legacyIcpMovingPointImageSeconds;
        refinement.value.legacyIcpCoreSeconds =
            legacyIcpRefinement.value.legacyIcpCoreSeconds;
        refinement.value.legacyIcpResultReadSeconds =
            legacyIcpRefinement.value.legacyIcpResultReadSeconds;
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
        accumulateOrderedReferenceIcpSummary(summary_, refinement.value);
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
        publishAlignmentCandidates(result);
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
        const PoseGeometryEvaluation& largeUpdateInitialGeometry =
            evaluateInitialGeometry();
        if (options_.fallbackToInitialPoseOnLargeUpdate &&
            largeUpdateInitialGeometry.correspondenceCount >=
                options_.minCorrespondences) {
            result.status = TrackingStatusCode::Ok;
            result.pose = workingRequest.initialPose;
            result.poseValid = true;
            result.residual = largeUpdateInitialGeometry.residual;
            result.overlap = largeUpdateInitialGeometry.overlap;
            result.correspondenceCount =
                largeUpdateInitialGeometry.correspondenceCount;
            result.iterationCount = 0;
            result.confidence = confidenceForGeometry(workingRequest,
                                                      largeUpdateInitialGeometry,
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
            accumulateOrderedReferenceIcpSummary(summary_, refinement.value);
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
            publishAlignmentCandidates(result);
            recordDiagnostic(workingRequest, result);
            return TrackingResult<AlignmentResult>::success(result);
        }

        result.status = TrackingStatusCode::Ok;
        result.pose = workingRequest.initialPose;
        result.poseValid = workingRequest.initialPoseValid;
        result.residual = largeUpdateInitialGeometry.residual;
        result.overlap = largeUpdateInitialGeometry.overlap;
        result.correspondenceCount =
            largeUpdateInitialGeometry.correspondenceCount;
        result.iterationCount = 0;
        result.confidence = confidenceForGeometry(workingRequest,
                                                  largeUpdateInitialGeometry,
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
        accumulateOrderedReferenceIcpSummary(summary_, refinement.value);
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
        publishAlignmentCandidates(result);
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
    accumulateOrderedReferenceIcpSummary(summary_, refinement.value);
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
    publishAlignmentCandidates(result);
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
    lastAlignmentCandidates_.clear();
    if (orderedReferencePixelCache_) {
        orderedReferencePixelCache_->pixels.clear();
        orderedReferencePixelCache_->states.clear();
        orderedReferencePixelCache_->width = 0;
        orderedReferencePixelCache_->height = 0;
        orderedReferencePixelCache_->validCount = 0;
        orderedReferencePixelCache_->evaluatedCount = 0;
    }
}

} // namespace aidite::slam::tracking_v3
