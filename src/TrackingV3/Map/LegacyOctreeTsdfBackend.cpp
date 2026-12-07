#include "TrackingV3/Map/LegacyOctreeTsdfBackend.h"

#include "DataStructures/PointImage.h"
#include "DataStructures/RigidMatrix.h"
#include "Fusion/FusionAttach.hpp"
#include "Fusion/Volume.h"
#include "IO/RawDataQueue.h"
#include "Octree/LeafTSDFTeeth.h"
#include "TrackingV3/Backend/CudaOrderedReferenceQuality.h"
#include "TrackingV3/Map/PointCloudSurfaceMap.h"
#include "Utils/RealtimeMarchingCubes.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>
#include <vector>
#include <thread>
#include <tuple>
#include <utility>

#include <tbb/global_control.h>

namespace aidite::slam::tracking_v3 {

namespace legacy_octree_tsdf_backend_detail {

bool isRaycastReferenceCoordinateValid(const Eigen::Vector3f& point) noexcept
{
    return std::isfinite(point.x()) &&
           std::isfinite(point.y()) &&
           std::isfinite(point.z()) &&
           point.norm() > 1.0e-5F;
}

bool isRaycastReferenceParticlePointValid(
    const Eigen::Vector3f& point,
    const Eigen::Vector3f& normal) noexcept
{
    return isRaycastReferenceCoordinateValid(point) &&
           std::isfinite(normal.x()) &&
           std::isfinite(normal.y()) &&
           std::isfinite(normal.z()) &&
           normal.norm() > 1.0e-6F;
}

Eigen::Vector3f normalizedRaycastReferenceNormalOrFallback(
    const Eigen::Vector3f& normal) noexcept
{
    if (std::isfinite(normal.x()) &&
        std::isfinite(normal.y()) &&
        std::isfinite(normal.z())) {
        const float normalNorm = normal.norm();
        if (normalNorm > 1.0e-6F) {
            return normal / normalNorm;
        }
    }
    return Eigen::Vector3f(0.0F, 0.0F, 1.0F);
}

bool legacyProjectGuidPixelIndex(const Eigen::Vector2f& projectedPixel,
                                 int width,
                                 int height,
                                 int& pixelIndex) noexcept
{
    const int u = static_cast<int>(projectedPixel.x());
    const int v = static_cast<int>(projectedPixel.y());
    if (u < 0 || v < 0 || u >= width || v >= height) {
        pixelIndex = -1;
        return false;
    }
    pixelIndex = v * width + u;
    return true;
}

bool legacyProjectGuidSourcePointValid(const Eigen::Vector3f& point) noexcept
{
    return std::isfinite(point.x()) &&
           std::isfinite(point.y()) &&
           std::isfinite(point.z()) &&
           point.z() >= 1.0e-5F;
}

} // namespace legacy_octree_tsdf_backend_detail

namespace {

constexpr const char* kModuleName = "LegacyOctreeTsdfBackend";
constexpr int kRaycastReferenceQualityMaxFrameSamples = 4000;
constexpr double kRaycastReferenceQualityMaxDistanceMm = 3.0;
constexpr bool kUseRaycastGeometryCache = true;

std::uint64_t compactTsdfLeafKey(int x, int y, int z) noexcept
{
    return (static_cast<std::uint64_t>(x) << 42U) |
           (static_cast<std::uint64_t>(y) << 21U) |
           static_cast<std::uint64_t>(z);
}

struct ScopedBackendSeconds {
    explicit ScopedBackendSeconds(double& targetSeconds)
        : target(targetSeconds)
        , start(std::chrono::steady_clock::now())
    {
    }

    ~ScopedBackendSeconds()
    {
        target += std::chrono::duration<double>(
                      std::chrono::steady_clock::now() - start)
                      .count();
    }

    double& target;
    std::chrono::steady_clock::time_point start;
};

double* attributionSeconds(LegacyOctreeTsdfBackendStats& stats,
                           SurfaceMapIntegrationAttribution attribution) noexcept
{
    switch (attribution) {
    case SurfaceMapIntegrationAttribution::TrackingReferenceFusionAligned:
        return &stats.trackingReferenceFusionAlignedIntegrateSeconds;
    case SurfaceMapIntegrationAttribution::TrackingReferenceRoutineCadence:
        return &stats.trackingReferenceRoutineCadenceIntegrateSeconds;
    case SurfaceMapIntegrationAttribution::TrackingReferenceLowOverlap:
        return &stats.trackingReferenceLowOverlapIntegrateSeconds;
    case SurfaceMapIntegrationAttribution::TrackingReferenceBootstrap:
        return &stats.trackingReferenceBootstrapIntegrateSeconds;
    case SurfaceMapIntegrationAttribution::TrackingReferenceOther:
        return &stats.trackingReferenceOtherIntegrateSeconds;
    case SurfaceMapIntegrationAttribution::FinalFusion:
        return &stats.finalFusionIntegrateSeconds;
    case SurfaceMapIntegrationAttribution::Generic:
        return nullptr;
    }

    return nullptr;
}

int* attributionCount(LegacyOctreeTsdfBackendStats& stats,
                      SurfaceMapIntegrationAttribution attribution) noexcept;

struct ScopedBackendAttribution {
    ScopedBackendAttribution(LegacyOctreeTsdfBackendStats& stats,
                             SurfaceMapIntegrationAttribution attribution)
        : targetSeconds(attributionSeconds(stats, attribution))
        , targetCount(attributionCount(stats, attribution))
        , start(std::chrono::steady_clock::now())
    {
    }

    ~ScopedBackendAttribution()
    {
        if (targetSeconds != nullptr) {
            *targetSeconds +=
                std::chrono::duration<double>(
                    std::chrono::steady_clock::now() - start)
                    .count();
        }
        if (targetCount != nullptr) {
            ++(*targetCount);
        }
    }

    double* targetSeconds = nullptr;
    int* targetCount = nullptr;
    std::chrono::steady_clock::time_point start;
};

int* attributionCount(LegacyOctreeTsdfBackendStats& stats,
                      SurfaceMapIntegrationAttribution attribution) noexcept
{
    switch (attribution) {
    case SurfaceMapIntegrationAttribution::TrackingReferenceFusionAligned:
        return &stats.trackingReferenceFusionAlignedIntegrateCount;
    case SurfaceMapIntegrationAttribution::TrackingReferenceRoutineCadence:
        return &stats.trackingReferenceRoutineCadenceIntegrateCount;
    case SurfaceMapIntegrationAttribution::TrackingReferenceLowOverlap:
        return &stats.trackingReferenceLowOverlapIntegrateCount;
    case SurfaceMapIntegrationAttribution::TrackingReferenceBootstrap:
        return &stats.trackingReferenceBootstrapIntegrateCount;
    case SurfaceMapIntegrationAttribution::TrackingReferenceOther:
        return &stats.trackingReferenceOtherIntegrateCount;
    case SurfaceMapIntegrationAttribution::FinalFusion:
        return &stats.finalFusionIntegrateCount;
    case SurfaceMapIntegrationAttribution::Generic:
        return nullptr;
    }

    return nullptr;
}

struct TensorPointLayout {
    std::size_t pointCount = 0;
    int channels = 0;
    int width = 0;
    int height = 0;
    bool ordered = false;
};

struct UInt8TensorReader {
    const unsigned char* values = nullptr;
    std::size_t pointCount = 0;
    int channels = 0;
};

struct Float32TensorReader {
    const float* values = nullptr;
    std::size_t pointCount = 0;
    int channels = 0;
};

struct BuildPointImageResult {
    PointImage pointImage;
    std::size_t acceptedPointCount = 0;
    std::size_t depthRangeRejectedPointCount = 0;
};

struct FrameConsistencyFilterResult {
    bool ready = false;
    std::size_t voteCount = 0;
    std::size_t removedPointCount = 0;
};


struct OwnedOrderedSurfaceFrame {
    std::vector<float> positions{};
    std::vector<float> normals{};
    std::vector<unsigned char> validity{};
    SurfaceFrame frame{};
    int validPointCount = 0;
};

SurfaceCameraModel surfaceCameraFromLegacyFrame(const PointImage& frame) noexcept;


enum class RaycastGuideSource : uint8_t {
    None = 0,
    RaycastReferenceHistory = 1,
    LastAcceptedFrame = 2,
};

struct ProjectedGuideFrameResult {
    int guidePointCount = 0;
    RaycastGuideSource source = RaycastGuideSource::None;
    const PointImage* directGuideFrame = nullptr;
};

struct RaycastGuideBuildDiagnostics {
    int historySamePoseCount = 0;
    int historyProjectedCount = 0;
    int historyProjectionFailureCount = 0;
    int lastAcceptedBuildAttemptCount = 0;
    int lastAcceptedBuildSuccessCount = 0;
    int lastAcceptedProjectedCount = 0;
    int lastAcceptedProjectionFailureCount = 0;
    int forceUnguidedCount = 0;
    int lastSourcePointCount = 0;
    int lastProjectedPointCount = 0;
    std::size_t sourcePointCount = 0;
    std::size_t projectedPointCount = 0;
};

struct RaycastReferenceQualityEstimate {
    int sampledCount = 0;
    int matchedCount = 0;
    double overlap = 0.0;
};

bool isFiniteVector(const Eigen::Vector3f& value) noexcept
{
    return std::isfinite(value.x()) && std::isfinite(value.y()) && std::isfinite(value.z());
}

bool poseAlmostEqual(const Eigen::Matrix4f& lhs,
                     const Eigen::Matrix4f& rhs) noexcept
{
    return lhs.isApprox(rhs, 1.0e-5F);
}

bool hasFiniteDepthRange(const LegacyOctreeTsdfBackendOptions& options) noexcept
{
    return options.useDepthRangeFilter &&
           std::isfinite(options.minDepthMm) &&
           std::isfinite(options.maxDepthMm) &&
           options.maxDepthMm > options.minDepthMm;
}

bool isOutsideDepthRange(const Eigen::Vector3f& point,
                         const LegacyOctreeTsdfBackendOptions& options) noexcept
{
    if (!hasFiniteDepthRange(options)) {
        return false;
    }
    return point.z() < options.minDepthMm || point.z() > options.maxDepthMm;
}

TrackingResult<TensorPointLayout> describeTensor(const SurfaceTensor& tensor,
                                                 SurfaceScalarType scalarType,
                                                 int minimumChannels)
{
    if (tensor.scalarType() != scalarType || tensor.data() == nullptr) {
        return TrackingResult<TensorPointLayout>::failure(TrackingStatusCode::InvalidInput,
                                                          kModuleName,
                                                          "surface tensor type or data pointer is invalid");
    }

    TensorPointLayout layout;
    if (tensor.rank() == 3) {
        layout.height = static_cast<int>(tensor.dim(0));
        layout.width = static_cast<int>(tensor.dim(1));
        layout.channels = static_cast<int>(tensor.dim(2));
        layout.ordered = layout.width > 0 && layout.height > 0;
        layout.pointCount = static_cast<std::size_t>(layout.width) *
                            static_cast<std::size_t>(layout.height);
    } else if (tensor.rank() == 2) {
        layout.pointCount = static_cast<std::size_t>(tensor.dim(0));
        layout.channels = static_cast<int>(tensor.dim(1));
    } else {
        return TrackingResult<TensorPointLayout>::failure(TrackingStatusCode::InvalidInput,
                                                          kModuleName,
                                                          "surface tensor rank must be image or packed layout");
    }

    if (layout.pointCount == 0 || layout.channels < minimumChannels) {
        return TrackingResult<TensorPointLayout>::failure(TrackingStatusCode::InvalidInput,
                                                          kModuleName,
                                                          "surface tensor layout has insufficient channels");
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

UInt8TensorReader makeUInt8TensorReader(const SurfaceTensor* tensor,
                                        int minimumChannels)
{
    UInt8TensorReader reader;
    if (tensor == nullptr || tensor->data() == nullptr ||
        tensor->scalarType() != SurfaceScalarType::UInt8) {
        return reader;
    }
    const auto layout = describeTensor(*tensor,
                                       SurfaceScalarType::UInt8,
                                       minimumChannels);
    if (!layout) {
        return reader;
    }
    reader.values = static_cast<const unsigned char*>(tensor->data());
    reader.pointCount = layout.value.pointCount;
    reader.channels = layout.value.channels;
    return reader;
}

Float32TensorReader makeFloat32TensorReader(const SurfaceTensor* tensor,
                                            int minimumChannels)
{
    Float32TensorReader reader;
    if (tensor == nullptr || tensor->data() == nullptr ||
        tensor->scalarType() != SurfaceScalarType::Float32) {
        return reader;
    }
    const auto layout = describeTensor(*tensor,
                                       SurfaceScalarType::Float32,
                                       minimumChannels);
    if (!layout) {
        return reader;
    }
    reader.values = static_cast<const float*>(tensor->data());
    reader.pointCount = layout.value.pointCount;
    reader.channels = layout.value.channels;
    return reader;
}

bool hasUInt8ReaderValue(const UInt8TensorReader& reader,
                         std::size_t pointIndex) noexcept
{
    return reader.values != nullptr && reader.pointCount > pointIndex &&
           reader.channels > 0;
}

bool hasFloat32ReaderValue(const Float32TensorReader& reader,
                           std::size_t pointIndex) noexcept
{
    return reader.values != nullptr && reader.pointCount > pointIndex &&
           reader.channels >= 3;
}

bool validityAt(const SurfaceTensor* validity,
                const TensorPointLayout& positionLayout,
                std::size_t pointIndex)
{
    if (validity == nullptr || validity->data() == nullptr) {
        return true;
    }
    const auto validityLayout = describeTensor(*validity, SurfaceScalarType::UInt8, 1);
    if (!validityLayout || validityLayout.value.pointCount <= pointIndex) {
        return true;
    }

    const auto* values = static_cast<const unsigned char*>(validity->data());
    return values[pointIndex * static_cast<std::size_t>(validityLayout.value.channels)] != 0U &&
           positionLayout.pointCount > pointIndex;
}

unsigned char labelAt(const SurfaceTensor* labels, std::size_t pointIndex)
{
    if (labels == nullptr || labels->data() == nullptr || labels->scalarType() != SurfaceScalarType::UInt8) {
        return 0U;
    }
    const auto labelLayout = describeTensor(*labels, SurfaceScalarType::UInt8, 1);
    if (!labelLayout || labelLayout.value.pointCount <= pointIndex) {
        return 0U;
    }
    const auto* values = static_cast<const unsigned char*>(labels->data());
    return values[pointIndex * static_cast<std::size_t>(labelLayout.value.channels)];
}

Eigen::Vector3f readColor(const SurfaceTensor* colors, std::size_t pointIndex)
{
    if (colors == nullptr || colors->data() == nullptr) {
        return Eigen::Vector3f(0.8F, 0.8F, 0.8F);
    }
    if (colors->scalarType() == SurfaceScalarType::UInt8) {
        const auto colorLayout = describeTensor(*colors, SurfaceScalarType::UInt8, 3);
        if (!colorLayout || colorLayout.value.pointCount <= pointIndex) {
            return Eigen::Vector3f(0.8F, 0.8F, 0.8F);
        }
        const auto* values = static_cast<const unsigned char*>(colors->data());
        const std::size_t base = pointIndex * static_cast<std::size_t>(colorLayout.value.channels);
        return Eigen::Vector3f(values[base] / 255.0F,
                               values[base + 1U] / 255.0F,
                               values[base + 2U] / 255.0F);
    }
    if (colors->scalarType() == SurfaceScalarType::Float32) {
        const auto colorLayout = describeTensor(*colors, SurfaceScalarType::Float32, 3);
        if (!colorLayout || colorLayout.value.pointCount <= pointIndex) {
            return Eigen::Vector3f(0.8F, 0.8F, 0.8F);
        }
        return readFloat3(*colors, colorLayout.value, pointIndex).cwiseMax(0.0F).cwiseMin(1.0F);
    }
    return Eigen::Vector3f(0.8F, 0.8F, 0.8F);
}

CameraInParam cameraForFrame(const SurfaceFrame& frame,
                             const LegacyOctreeTsdfBackendOptions& options,
                             int width,
                             int height)
{
    CameraInParam camera;
    if (frame.camera().valid) {
        camera.set_param(frame.camera().fx,
                         frame.camera().fy,
                         frame.camera().cx,
                         frame.camera().cy);
        return camera;
    }
    if (options.fallbackCamera.valid) {
        camera.set_param(options.fallbackCamera.fx,
                         options.fallbackCamera.fy,
                         options.fallbackCamera.cx,
                         options.fallbackCamera.cy);
        return camera;
    }
    camera.set_param(1.0, 1.0, static_cast<double>(width) * 0.5, static_cast<double>(height) * 0.5);
    return camera;
}

SurfaceCameraModel surfaceCameraFromLegacyFrame(const PointImage& frame) noexcept
{
    const CameraInParam& camera = frame.get_camPar();
    SurfaceCameraModel model;
    model.fx = camera.get_fx();
    model.fy = camera.get_fy();
    model.cx = camera.get_cx();
    model.cy = camera.get_cy();
    model.valid = std::abs(model.fx) > 1.0e-9 &&
                  std::abs(model.fy) > 1.0e-9 &&
                  std::isfinite(model.cx) &&
                  std::isfinite(model.cy);
    return model;
}

RigidMatrix rigidFromEigen(const Eigen::Matrix4f& pose)
{
    RigidMatrix rt;
    rt.set_rotation(pose.block<3, 3>(0, 0).cast<double>());
    rt.set_translation(pose.block<3, 1>(0, 3).cast<double>());
    return rt;
}

TrackingResult<PointImage> buildPointImage(const SurfaceMapIntegrationRequest& request,
                                           const LegacyOctreeTsdfBackendOptions& options,
                                           BuildPointImageResult& output)
{
    output = BuildPointImageResult{};
    if (request.frame == nullptr) {
        return TrackingResult<PointImage>::failure(
            TrackingStatusCode::InvalidInput,
            kModuleName,
            "legacy TSDF integration requires a SurfaceFrame");
    }

    const auto positions = request.frame->storage().tensor(SurfaceAttributeKey::Positions);
    if (!positions) {
        return TrackingResult<PointImage>::failure(positions.code,
                                                  kModuleName,
                                                  "positions tensor is required for legacy TSDF integration");
    }
    const auto positionLayout = describeTensor(*positions.value, SurfaceScalarType::Float32, 3);
    if (!positionLayout) {
        return TrackingResult<PointImage>::failure(positionLayout.code,
                                                  kModuleName,
                                                  positionLayout.error.reason);
    }
    if (!positionLayout.value.ordered) {
        return TrackingResult<PointImage>::failure(TrackingStatusCode::InvalidInput,
                                                  kModuleName,
                                                  "legacy TSDF backend requires ordered image-layout positions");
    }

    const auto normals = request.frame->storage().tensor(SurfaceAttributeKey::Normals);
    if (!normals) {
        return TrackingResult<PointImage>::failure(normals.code,
                                                  kModuleName,
                                                  "normals tensor is required for legacy TSDF integration");
    }
    const auto normalLayout = describeTensor(*normals.value, SurfaceScalarType::Float32, 3);
    if (!normalLayout || normalLayout.value.pointCount < positionLayout.value.pointCount) {
        return TrackingResult<PointImage>::failure(TrackingStatusCode::InvalidInput,
                                                  kModuleName,
                                                  "normals tensor layout is incompatible with positions");
    }

    const SurfaceTensor* validity = nullptr;
    const auto validityResult = request.frame->storage().tensor(SurfaceAttributeKey::Validity);
    if (validityResult) {
        validity = validityResult.value;
    }

    const SurfaceTensor* colors = nullptr;
    const auto colorResult =
        request.frame->storage().tensor(SurfaceAttributeKey::Colors);
    if (colorResult) {
        colors = colorResult.value;
    }

    const SurfaceTensor* labels = nullptr;
    const auto labelResult = request.frame->storage().tensor(SurfaceAttributeKey::Labels);
    if (labelResult) {
        labels = labelResult.value;
    }

    const int width = positionLayout.value.width;
    const int height = positionLayout.value.height;
    const CameraInParam camera = cameraForFrame(*request.frame, options, width, height);
    const auto* positionValues = static_cast<const float*>(positions.value->data());
    const auto* normalValues = static_cast<const float*>(normals.value->data());
    const UInt8TensorReader validityReader =
        makeUInt8TensorReader(validity, 1);
    const UInt8TensorReader labelReader = makeUInt8TensorReader(labels, 1);
    const UInt8TensorReader colorUInt8Reader =
        colors != nullptr && colors->scalarType() == SurfaceScalarType::UInt8
            ? makeUInt8TensorReader(colors, 3)
            : UInt8TensorReader{};
    const Float32TensorReader colorFloatReader =
        colors != nullptr && colors->scalarType() == SurfaceScalarType::Float32
            ? makeFloat32TensorReader(colors, 3)
            : Float32TensorReader{};

    output.pointImage.ini(width,
                          height,
                          camera,
                          std::max(options.sampleX, 1),
                          std::max(options.sampleY, 1),
                          options.leftUpCoor);
    output.pointImage.setZero();
    output.pointImage.enable_vFlag();
    output.pointImage.enable_vWeight();
    output.pointImage.enable_vNormal();
    output.pointImage.enable_vColor();
    output.pointImage.set_id(request.frame->frameId());

    for (std::size_t pointIndex = 0; pointIndex < positionLayout.value.pointCount; ++pointIndex) {
        if (hasUInt8ReaderValue(validityReader, pointIndex) &&
            validityReader.values[pointIndex *
                                  static_cast<std::size_t>(
                                      validityReader.channels)] == 0U) {
            continue;
        }

        const std::size_t pointBase =
            pointIndex * static_cast<std::size_t>(positionLayout.value.channels);
        const std::size_t normalBase =
            pointIndex * static_cast<std::size_t>(normalLayout.value.channels);
        const Eigen::Vector3f point(positionValues[pointBase],
                                    positionValues[pointBase + 1U],
                                    positionValues[pointBase + 2U]);
        const Eigen::Vector3f normal(normalValues[normalBase],
                                     normalValues[normalBase + 1U],
                                     normalValues[normalBase + 2U]);
        if (!isFiniteVector(point) || !isFiniteVector(normal) ||
            std::abs(point.z()) < 1.0e-6F || std::abs(normal.z()) < 1.0e-6F ||
            normal.squaredNorm() < 1.0e-8F) {
            continue;
        }
        if (isOutsideDepthRange(point, options)) {
            ++output.depthRangeRejectedPointCount;
            continue;
        }

        output.pointImage.set_vCoord(pointIndex, point);
        output.pointImage.set_vNrv(pointIndex, normal);
        Eigen::Vector3f color(0.8F, 0.8F, 0.8F);
        if (hasUInt8ReaderValue(colorUInt8Reader, pointIndex)) {
            const std::size_t colorBase =
                pointIndex *
                static_cast<std::size_t>(colorUInt8Reader.channels);
            color = Eigen::Vector3f(
                colorUInt8Reader.values[colorBase] / 255.0F,
                colorUInt8Reader.values[colorBase + 1U] / 255.0F,
                colorUInt8Reader.values[colorBase + 2U] / 255.0F);
        } else if (hasFloat32ReaderValue(colorFloatReader, pointIndex)) {
            const std::size_t colorBase =
                pointIndex *
                static_cast<std::size_t>(colorFloatReader.channels);
            color = Eigen::Vector3f(
                        colorFloatReader.values[colorBase],
                        colorFloatReader.values[colorBase + 1U],
                        colorFloatReader.values[colorBase + 2U])
                        .cwiseMax(0.0F)
                        .cwiseMin(1.0F);
        }
        output.pointImage.set_vColor(pointIndex, color);
        output.pointImage.set_vWeight(static_cast<int>(pointIndex), 1.0F);
        const unsigned char label =
            hasUInt8ReaderValue(labelReader, pointIndex)
                ? labelReader.values[pointIndex *
                                     static_cast<std::size_t>(
                                         labelReader.channels)]
                : 0U;
        if (label != 0U) {
            output.pointImage.get_vFlag(pointIndex).set_ai_flag(label);
        }
        ++output.acceptedPointCount;
    }

    return TrackingResult<PointImage>::success(std::move(output.pointImage));
}

bool isValidLegacyPoint(const PointImage& frame, int pointId) noexcept
{
    return legacy_octree_tsdf_backend_detail::
        isRaycastReferenceParticlePointValid(frame.get_vCoord(pointId),
                                             frame.get_vNrv(pointId));
}

bool isCoordinateValidLegacyPoint(const PointImage& frame, int pointId) noexcept
{
    return legacy_octree_tsdf_backend_detail::isRaycastReferenceCoordinateValid(
        frame.get_vCoord(pointId));
}

FrameConsistencyFilterResult filterInconsistentDepth(PointImage& currentFrame,
                                                     const RigidMatrix& currentPose,
                                                     RawDataQueue& rawDataQueue,
                                                     bool& queueInitialized,
                                                     Eigen::Vector2i& queueImageSize,
                                                     const LegacyOctreeTsdfBackendOptions& options,
                                                     LegacyOctreeTsdfBackendStats& stats)
{
    FrameConsistencyFilterResult result;
    const int queueSize = std::max(options.consistencyQueueSize, 2);
    const int width = currentFrame.get_image_width();
    const int height = currentFrame.get_image_height();
    if (!options.useFrameConsistencyFilter || width <= 0 || height <= 0) {
        return result;
    }

    if (!queueInitialized ||
        queueImageSize.x() != width ||
        queueImageSize.y() != height ||
        rawDataQueue.containSize != queueSize) {
        rawDataQueue.ini(queueSize, Eigen::Vector2i(width, height));
        queueImageSize = Eigen::Vector2i(width, height);
        queueInitialized = true;
    }

    RawDataQueue::rawData rawData;
    rawData.rawFrame = currentFrame;
    rawData.rawPos = currentPose;
    rawDataQueue.insert_data(rawData);

    if (rawDataQueue.dataIndex < rawDataQueue.containSize) {
        return result;
    }

    result.ready = true;
    int currentFrameId = rawDataQueue.get_head_id();
    if (currentFrameId < 0) {
        currentFrameId += rawDataQueue.containSize;
    }
    if (currentFrameId < 0 || currentFrameId >= rawDataQueue.containSize) {
        return result;
    }

    RawDataQueue::rawData& thisFrame = rawDataQueue.get_one_rawdata(currentFrameId);
    PointImage& thisData = thisFrame.rawFrame;
    const RigidMatrix& thisPose = thisFrame.rawPos;
    const CameraInParam& camera = thisData.get_camPar();
    const Eigen::Vector2f viewOffset(thisData.get_viewRadialX(), thisData.get_viewRadialY());
    const float corrDistance = std::isfinite(options.consistencyCorrDistanceMm) &&
            options.consistencyCorrDistanceMm > 0.0F
        ? options.consistencyCorrDistanceMm
        : 3.0F;
    const float deleteDistance = std::isfinite(options.consistencyDeleteDistanceMm) &&
            options.consistencyDeleteDistanceMm > 0.0F
        ? options.consistencyDeleteDistanceMm
        : 0.3F;

    std::vector<int> referenceFrameIds;
    referenceFrameIds.reserve(static_cast<std::size_t>(rawDataQueue.containSize));
    for (int offset = 1; offset < rawDataQueue.containSize; ++offset) {
        int referenceFrameId = currentFrameId + offset;
        if (referenceFrameId >= rawDataQueue.containSize) {
            referenceFrameId -= rawDataQueue.containSize;
        }
        if (referenceFrameId < 0 || referenceFrameId >= rawDataQueue.containSize) {
            continue;
        }
        const RawDataQueue::rawData& referenceFrame =
            rawDataQueue.get_one_rawdata(referenceFrameId);
        const RigidMatrix& referencePose = referenceFrame.rawPos;
        if (thisPose.get_rotation().block<3, 1>(0, 2).dot(
                referencePose.get_rotation().block<3, 1>(0, 2)) < 0.0) {
            continue;
        }
        referenceFrameIds.push_back(referenceFrameId);
    }

    std::vector<int> votes(static_cast<std::size_t>(currentFrame.get_vn()), 0);

    for (int referenceFrameId : referenceFrameIds) {
        RawDataQueue::rawData& referenceFrame = rawDataQueue.get_one_rawdata(referenceFrameId);
        const PointImage& referenceData = referenceFrame.rawFrame;
        const RigidMatrix& referencePose = referenceFrame.rawPos;
        const RigidMatrix thisToReference = referencePose.inverse() * thisPose;
        for (int pointId = 0; pointId < static_cast<int>(thisData.get_vn()); ++pointId) {
            if (!isValidLegacyPoint(thisData, pointId)) {
                continue;
            }

            const Eigen::Vector3f pointInReference = thisToReference * thisData.get_vCoord(pointId);
            Eigen::Vector2f projectedPixel;
            camera.point_to_image(pointInReference, projectedPixel);
            const int u = static_cast<int>(projectedPixel.x() + 0.5F - viewOffset.x());
            const int v = static_cast<int>(projectedPixel.y() + 0.5F - viewOffset.y());
            if (u < 3 || v < 3 || u >= width - 3 || v >= height - 3) {
                continue;
            }

            const int referencePointId = v * width + u;
            if (!isValidLegacyPoint(referenceData, referencePointId) ||
                referenceData.get_vFlag(referencePointId).Boundary) {
                continue;
            }

            const Eigen::Vector3f delta =
                pointInReference - referenceData.get_vCoord(referencePointId);
            const float normalDistance =
                std::abs(delta.dot(referenceData.get_vNrv(referencePointId)));
            if (normalDistance > corrDistance ||
                normalDistance < deleteDistance ||
                delta.norm() > corrDistance) {
                continue;
            }
            ++votes[static_cast<std::size_t>(pointId)];
            ++result.voteCount;
        }
    }

    for (int pointId = 0; pointId < static_cast<int>(currentFrame.get_vn()); ++pointId) {
        if (votes[static_cast<std::size_t>(pointId)] <= 0 ||
            !isValidLegacyPoint(currentFrame, pointId)) {
            continue;
        }
        currentFrame.get_vCoord(pointId).setZero();
        currentFrame.get_vNrv(pointId).setZero();
        ++result.removedPointCount;
    }

    return result;
}

int projectGuideFrameFromSource(const PointImage& sourceFrame,
                                const Eigen::Matrix4f& sourceFrameToMapPose,
                                const Eigen::Matrix4f& targetFrameToMapPose,
                                const PointImage& currentTemplate,
                                PointImage& guideFrame)
{
    guideFrame = currentTemplate;

    const Eigen::Matrix4f sourceToCurrent =
        targetFrameToMapPose.inverse() * sourceFrameToMapPose;
    const Eigen::Matrix3f sourceNormalToCurrent =
        sourceToCurrent.block<3, 3>(0, 0);
    const CameraInParam& camera = sourceFrame.get_camPar();
    const int width = currentTemplate.get_image_width();
    const int height = currentTemplate.get_image_height();

    for (int pointId = 0; pointId < static_cast<int>(sourceFrame.get_vn()); ++pointId) {
        const Eigen::Vector3f& sourcePoint = sourceFrame.get_vCoord(pointId);
        if (!legacy_octree_tsdf_backend_detail::
                legacyProjectGuidSourcePointValid(sourcePoint)) {
            continue;
        }

        const Eigen::Vector4f sourceHomogeneous(sourcePoint.x(),
                                                sourcePoint.y(),
                                                sourcePoint.z(),
                                                1.0F);
        const Eigen::Vector3f currentPoint =
            (sourceToCurrent * sourceHomogeneous).head<3>();
        if (!isFiniteVector(currentPoint) || currentPoint.z() < 1.0e-5F) {
            continue;
        }

        Eigen::Vector2f projectedPixel;
        camera.point_to_image(currentPoint, projectedPixel);
        int targetPointId = -1;
        if (!legacy_octree_tsdf_backend_detail::legacyProjectGuidPixelIndex(
                projectedPixel,
                width,
                height,
                targetPointId)) {
            continue;
        }

        if (guideFrame.get_vCoord(targetPointId).norm() > 1.0e-5F) {
            continue;
        }

        guideFrame.set_vCoord(targetPointId, currentPoint);
        guideFrame.set_vNrv(
            targetPointId,
            legacy_octree_tsdf_backend_detail::
                normalizedRaycastReferenceNormalOrFallback(
                    sourceNormalToCurrent * sourceFrame.get_vNrv(pointId)));
    }

    return guideFrame.count_vaildNum();
}

ProjectedGuideFrameResult populateProjectedGuideFrame(
    const SurfaceMapReferenceRequest& request,
    const LegacyOctreeTsdfBackendOptions& options,
    const Eigen::Matrix4f& targetFrameToMapPose,
    const PointImage& currentTemplate,
    const PointImage* raycastReferenceHistoryFrame,
    const Eigen::Matrix4f* raycastReferenceHistoryPose,
    int raycastReferenceHistoryGuidePointCount,
    PointImage& guideFrame,
    RaycastGuideBuildDiagnostics* diagnostics = nullptr)
{
    ProjectedGuideFrameResult result;

    if (request.forceUnguidedRaycast) {
        if (diagnostics != nullptr) {
            ++diagnostics->forceUnguidedCount;
        }
        guideFrame = currentTemplate;
        return result;
    }

    if (raycastReferenceHistoryFrame != nullptr &&
        raycastReferenceHistoryPose != nullptr) {
        const int sourcePointCount = raycastReferenceHistoryFrame->get_vn();
        if (diagnostics != nullptr) {
            diagnostics->lastSourcePointCount = sourcePointCount;
            if (sourcePointCount > 0) {
                diagnostics->sourcePointCount +=
                    static_cast<std::size_t>(sourcePointCount);
            }
        }
        if (poseAlmostEqual(*raycastReferenceHistoryPose,
                            targetFrameToMapPose)) {
            if (raycastReferenceHistoryGuidePointCount > 0) {
                result.guidePointCount =
                    raycastReferenceHistoryGuidePointCount;
                result.directGuideFrame = raycastReferenceHistoryFrame;
            } else {
                guideFrame = *raycastReferenceHistoryFrame;
                result.guidePointCount = guideFrame.count_vaildNum();
            }
            if (diagnostics != nullptr) {
                ++diagnostics->historySamePoseCount;
            }
        } else {
            result.guidePointCount =
                projectGuideFrameFromSource(*raycastReferenceHistoryFrame,
                                            *raycastReferenceHistoryPose,
                                            targetFrameToMapPose,
                                            currentTemplate,
                                            guideFrame);
            if (diagnostics != nullptr) {
                if (result.guidePointCount > 0) {
                    ++diagnostics->historyProjectedCount;
                } else {
                    ++diagnostics->historyProjectionFailureCount;
                }
            }
        }
        if (diagnostics != nullptr) {
            diagnostics->lastProjectedPointCount = result.guidePointCount;
            if (result.guidePointCount > 0) {
                diagnostics->projectedPointCount +=
                    static_cast<std::size_t>(result.guidePointCount);
            }
        }
        if (result.guidePointCount > 0) {
            result.source = RaycastGuideSource::RaycastReferenceHistory;
            return result;
        }
    }

    if (request.lastAcceptedFrame != nullptr &&
        request.lastAcceptedPoseValid &&
        request.predictedPoseValid) {
        SurfaceMapIntegrationRequest lastFrameRequest;
        lastFrameRequest.frame = request.lastAcceptedFrame;
        lastFrameRequest.frameToMapPose = request.lastAcceptedPose;
        lastFrameRequest.poseValid = true;
        BuildPointImageResult lastBuild;
        if (diagnostics != nullptr) {
            ++diagnostics->lastAcceptedBuildAttemptCount;
        }
        auto lastPointImage = buildPointImage(lastFrameRequest, options, lastBuild);
        if (lastPointImage) {
            if (diagnostics != nullptr) {
                ++diagnostics->lastAcceptedBuildSuccessCount;
                const int sourcePointCount = lastPointImage.value.get_vn();
                diagnostics->lastSourcePointCount = sourcePointCount;
                if (sourcePointCount > 0) {
                    diagnostics->sourcePointCount +=
                        static_cast<std::size_t>(sourcePointCount);
                }
            }
            result.guidePointCount =
                projectGuideFrameFromSource(lastPointImage.value,
                                            request.lastAcceptedPose,
                                            targetFrameToMapPose,
                                            currentTemplate,
                                            guideFrame);
            if (diagnostics != nullptr) {
                diagnostics->lastProjectedPointCount = result.guidePointCount;
                if (result.guidePointCount > 0) {
                    ++diagnostics->lastAcceptedProjectedCount;
                    diagnostics->projectedPointCount +=
                        static_cast<std::size_t>(result.guidePointCount);
                } else {
                    ++diagnostics->lastAcceptedProjectionFailureCount;
                }
            }
            if (result.guidePointCount > 0) {
                result.source = RaycastGuideSource::LastAcceptedFrame;
                return result;
            }
        }
    }

    guideFrame = currentTemplate;
    return result;
}

PointCloudSurfaceMapSnapshot snapshotFromRaycastFrame(const PointImage& frame,
                                                       int integratedFrameCount)
{
    PointCloudSurfaceMapSnapshot snapshot;
    snapshot.integratedFrameCount = integratedFrameCount;
    snapshot.vertices.reserve(static_cast<std::size_t>(std::max(frame.count_vaildNum(), 0)));
    snapshot.colors.reserve(snapshot.vertices.capacity());
    snapshot.normals.reserve(snapshot.vertices.capacity());

    for (int pointId = 0; pointId < static_cast<int>(frame.get_vn()); ++pointId) {
        if (!isCoordinateValidLegacyPoint(frame, pointId)) {
            continue;
        }

        const Eigen::Vector3f& point = frame.get_vCoord(pointId);
        if (!isFiniteVector(point)) {
            continue;
        }

        snapshot.vertices.push_back(point);
        snapshot.colors.push_back(frame.is_enable_vColor()
                                      ? frame.get_vColor(pointId)
                                      : Eigen::Vector3f(0.8F, 0.8F, 0.8F));

        Eigen::Vector3f normal =
            legacy_octree_tsdf_backend_detail::
                normalizedRaycastReferenceNormalOrFallback(
                    frame.get_vNrv(pointId));
        snapshot.normals.push_back(normal);
    }

    return snapshot;
}

int countRaycastReferenceCoordinates(const PointImage& frame)
{
    int validCount = 0;
    for (int pointId = 0; pointId < static_cast<int>(frame.get_vn()); ++pointId) {
        if (!isCoordinateValidLegacyPoint(frame, pointId)) {
            continue;
        }
        if (!isFiniteVector(frame.get_vCoord(pointId))) {
            continue;
        }
        ++validCount;
    }
    return validCount;
}

RaycastReferenceQualityEstimate estimateOrderedRaycastReferenceQuality(
    const SurfaceMapReferenceRequest& request,
    const PointImage& raycastFrame,
    const LegacyOctreeTsdfBackendOptions& options,
    LegacyOctreeTsdfBackendStats& stats)
{
    RaycastReferenceQualityEstimate quality;
    if (request.frame == nullptr || !request.predictedPoseValid ||
        raycastFrame.get_image_width() <= 0 ||
        raycastFrame.get_image_height() <= 0) {
        return quality;
    }

    const auto positions =
        request.frame->storage().tensor(SurfaceAttributeKey::Positions);
    if (!positions) {
        return quality;
    }
    const auto positionLayout =
        describeTensor(*positions.value, SurfaceScalarType::Float32, 3);
    if (!positionLayout || !positionLayout.value.ordered) {
        return quality;
    }

    const int raycastPointCount =
        raycastFrame.get_image_width() * raycastFrame.get_image_height();
    const std::size_t comparablePointCount =
        std::min<std::size_t>(
            positionLayout.value.pointCount,
            static_cast<std::size_t>(
                std::min<int>(raycastPointCount,
                              static_cast<int>(raycastFrame.get_vn()))));
    if (comparablePointCount == 0U) {
        return quality;
    }

    const SurfaceTensor* validity = nullptr;
    const auto validityResult =
        request.frame->storage().tensor(SurfaceAttributeKey::Validity);
    if (validityResult) {
        validity = validityResult.value;
    }

    const std::size_t stride =
        comparablePointCount <=
                static_cast<std::size_t>(
                    kRaycastReferenceQualityMaxFrameSamples)
            ? 1U
            : (comparablePointCount +
               static_cast<std::size_t>(
                   kRaycastReferenceQualityMaxFrameSamples) -
               1U) /
                  static_cast<std::size_t>(
                      kRaycastReferenceQualityMaxFrameSamples);
    const double maxDistanceSquared =
        kRaycastReferenceQualityMaxDistanceMm *
        kRaycastReferenceQualityMaxDistanceMm;

    if (options.useCudaOrderedReferenceQuality) {
        ++stats.raycastCudaOrderedQualityAttemptCount;

        const auto validityLayout =
            validity != nullptr
                ? describeTensor(*validity, SurfaceScalarType::UInt8, 1)
                : TrackingResult<TensorPointLayout>::failure(TrackingStatusCode::InvalidInput);
        const bool hasValidity = validity != nullptr && validityLayout;
        const std::size_t cudaSampleCount =
            (comparablePointCount + stride - 1U) / stride;
        std::vector<float> sampledSourcePositions(cudaSampleCount * 3U, 0.0F);
        std::vector<float> raycastPositions(cudaSampleCount * 3U, 0.0F);
        std::vector<unsigned char> sampledValidity(
            hasValidity ? cudaSampleCount : 0U,
            1U);
        std::size_t sampleOrdinal = 0U;
        for (std::size_t pointIndex = 0;
             pointIndex < comparablePointCount && sampleOrdinal < cudaSampleCount;
             pointIndex += stride, ++sampleOrdinal) {
            const std::size_t sampleBase = sampleOrdinal * 3U;
            const Eigen::Vector3f sourcePoint =
                readFloat3(*positions.value, positionLayout.value, pointIndex);
            sampledSourcePositions[sampleBase] = sourcePoint.x();
            sampledSourcePositions[sampleBase + 1U] = sourcePoint.y();
            sampledSourcePositions[sampleBase + 2U] = sourcePoint.z();
            if (hasValidity) {
                sampledValidity[sampleOrdinal] =
                    validityAt(validity, positionLayout.value, pointIndex) ? 1U : 0U;
            }
            const int pointId = static_cast<int>(pointIndex);
            if (!isCoordinateValidLegacyPoint(raycastFrame, pointId)) {
                continue;
            }
            const Eigen::Vector3f& point = raycastFrame.get_vCoord(pointId);
            raycastPositions[sampleBase] = point.x();
            raycastPositions[sampleBase + 1U] = point.y();
            raycastPositions[sampleBase + 2U] = point.z();
        }

        CudaOrderedReferenceQualityInput cudaInput;
        cudaInput.sourcePositions = sampledSourcePositions.data();
        cudaInput.sourceChannels = 3;
        cudaInput.raycastPositions = raycastPositions.data();
        cudaInput.raycastChannels = 3;
        cudaInput.comparablePointCount = sampleOrdinal;
        cudaInput.stride = 1;
        cudaInput.packedSamples = true;
        cudaInput.maxDistanceSquared = static_cast<float>(maxDistanceSquared);
        if (hasValidity) {
            cudaInput.sourceValidity = sampledValidity.data();
            cudaInput.validityChannels = 1;
        }
        for (int row = 0; row < 4; ++row) {
            for (int col = 0; col < 4; ++col) {
                cudaInput.predictedPose[row * 4 + col] = request.predictedPose(row, col);
            }
        }

        const CudaOrderedReferenceQualityResult cudaResult =
            estimateOrderedReferenceQualityCuda(cudaInput);
        stats.raycastCudaOrderedQualityKernelSeconds += cudaResult.kernelSeconds;
        stats.raycastCudaOrderedQualityTransferSeconds += cudaResult.transferSeconds;
        if (cudaResult.status == TrackingStatusCode::Ok) {
            ++stats.raycastCudaOrderedQualitySuccessCount;
            quality.sampledCount = cudaResult.sampledCount;
            quality.matchedCount = cudaResult.matchedCount;
            if (quality.sampledCount > 0) {
                quality.overlap =
                    static_cast<double>(quality.matchedCount) /
                    static_cast<double>(quality.sampledCount);
            }
            return quality;
        }

        ++stats.raycastCudaOrderedQualityFallbackCount;
    }

    for (std::size_t pointIndex = 0; pointIndex < comparablePointCount;
         pointIndex += stride) {
        if (!validityAt(validity, positionLayout.value, pointIndex)) {
            continue;
        }
        const Eigen::Vector3f sourcePoint =
            readFloat3(*positions.value, positionLayout.value, pointIndex);
        if (!isFiniteVector(sourcePoint)) {
            continue;
        }
        const int pointId = static_cast<int>(pointIndex);
        if (!isCoordinateValidLegacyPoint(raycastFrame, pointId)) {
            continue;
        }
        const Eigen::Vector4f homogeneous(sourcePoint.x(),
                                          sourcePoint.y(),
                                          sourcePoint.z(),
                                          1.0F);
        const Eigen::Vector3f mapPoint =
            (request.predictedPose * homogeneous).head<3>();
        if (!isFiniteVector(mapPoint)) {
            continue;
        }
        ++quality.sampledCount;
        const Eigen::Vector3f& raycastPoint = raycastFrame.get_vCoord(pointId);
        if (static_cast<double>((mapPoint - raycastPoint).squaredNorm()) <=
            maxDistanceSquared) {
            ++quality.matchedCount;
        }
    }
    if (quality.sampledCount > 0) {
        quality.overlap =
            static_cast<double>(quality.matchedCount) /
            static_cast<double>(quality.sampledCount);
    }
    return quality;
}

int populateOrderedSurfaceFrameFromRaycast(const PointImage& frame,
                                           int frameId,
                                           OwnedOrderedSurfaceFrame& output)
{
    const int width = frame.get_image_width();
    const int height = frame.get_image_height();
    const int pointCount = width * height;
    output = OwnedOrderedSurfaceFrame{};

    if (width <= 0 || height <= 0 || pointCount <= 0) {
        return 0;
    }

    output.positions.assign(static_cast<std::size_t>(pointCount) * 3U, 0.0F);
    output.normals.assign(static_cast<std::size_t>(pointCount) * 3U, 0.0F);
    output.validity.assign(static_cast<std::size_t>(pointCount), 0U);

    const int legacyPointCount = std::min<int>(pointCount, static_cast<int>(frame.get_vn()));
    for (int pointId = 0; pointId < legacyPointCount; ++pointId) {
        if (!isValidLegacyPoint(frame, pointId)) {
            continue;
        }

        const Eigen::Vector3f& point = frame.get_vCoord(pointId);
        const Eigen::Vector3f& normal = frame.get_vNrv(pointId);

        const std::size_t base = static_cast<std::size_t>(pointId) * 3U;
        output.positions[base] = point.x();
        output.positions[base + 1U] = point.y();
        output.positions[base + 2U] = point.z();
        output.normals[base] = normal.x();
        output.normals[base + 1U] = normal.y();
        output.normals[base + 2U] = normal.z();
        output.validity[static_cast<std::size_t>(pointId)] = 1U;
        ++output.validPointCount;
    }

    SurfaceFrameDescriptor descriptor;
    descriptor.frameId = frameId;
    descriptor.extent.width = width;
    descriptor.extent.height = height;
    descriptor.extent.packedCount = pointCount;
    descriptor.camera = surfaceCameraFromLegacyFrame(frame);
    descriptor.residency = FrameResidency::HostOnly;
    descriptor.source.kind = SurfaceSourceKind::LegacyPointImage;
    descriptor.source.ownerToken = &output;

    output.frame = SurfaceFrame(descriptor);
    const auto image3 = SurfaceTensorShape::image(height, width, 3);
    const auto image1 = SurfaceTensorShape::image(height, width, 1);
    (void)output.frame.storage().setTensor(SurfaceTensor::external(
        SurfaceAttributeKey::Positions,
        SurfaceScalarType::Float32,
        image3,
        output.positions.data(),
        FrameResidency::HostOnly));
    (void)output.frame.storage().setTensor(SurfaceTensor::external(
        SurfaceAttributeKey::Normals,
        SurfaceScalarType::Float32,
        image3,
        output.normals.data(),
        FrameResidency::HostOnly));
    (void)output.frame.storage().setTensor(SurfaceTensor::external(
        SurfaceAttributeKey::Validity,
        SurfaceScalarType::UInt8,
        image1,
        output.validity.data(),
        FrameResidency::HostOnly));

    return output.validPointCount;
}

Eigen::Vector2f raycastViewBox(const LegacyOctreeTsdfBackendOptions& options) noexcept
{
    if (hasFiniteDepthRange(options)) {
        return Eigen::Vector2f(options.minDepthMm, options.maxDepthMm);
    }
    return Eigen::Vector2f(0.0F, 200.0F);
}

} // namespace

struct LegacyOctreeTsdfBackend::Impl {
    Impl()
        : volume(std::make_unique<Volume>())
        , fusionAttach(1)
    {
    }

    std::unique_ptr<Volume> volume;
    FusionAttach<LeafTSDFTeeth> fusionAttach;
    RealtimeMarchingCubes<LeafTSDFTeeth> marchingCubes;
    PointCloudSurfaceMap raycastReferenceMap;
    OwnedOrderedSurfaceFrame raycastReferenceFrame;
    PointImage raycastReferenceNativeFrame;
    struct RaycastReferenceGeometryCache {
        bool valid = false;
        bool anchoredOnLastAccepted = false;
        int requestFrameId = -1;
        int lastAcceptedFrameId = -1;
        int integratedFrameCount = -1;
        bool forceUnguidedRaycast = false;
        Eigen::Matrix4f raycastViewPose = Eigen::Matrix4f::Identity();
        PointCloudSurfaceMapSnapshot snapshot{};
        PointImage rawFrame;
        PointImage nativeFrame;
        int validPointCount = 0;
        int templateValidPointCount = 0;
        int nativeValidPointCount = 0;
        int guidePointCount = 0;
        int guideSource = static_cast<int>(RaycastGuideSource::None);
    };
    RaycastReferenceGeometryCache raycastGeometryCache;
    PointImage lastRaycastReferenceGuideFrame;
    Eigen::Matrix4f lastRaycastReferenceGuidePose = Eigen::Matrix4f::Identity();
    bool hasLastRaycastReferenceGuideFrame = false;
    int lastRaycastReferenceGuidePointCount = 0;
    PointImage pendingRaycastReferenceGuideFrame;
    Eigen::Matrix4f pendingRaycastReferenceGuidePose = Eigen::Matrix4f::Identity();
    int pendingRaycastReferenceFrameId = -1;
    bool hasPendingRaycastReferenceGuideFrame = false;
    int pendingRaycastReferenceGuidePointCount = 0;
    tbb::concurrent_vector<MiddleTree::middleTreeNode*> changedMiddleNodes;
    bool captureRealtimeChunkChanges = false;
    std::unordered_set<MiddleTree::middleTreeNode*> dirtyMiddleNodes;
    RawDataQueue rawDataQueue;
    bool rawDataQueueInitialized = false;
    Eigen::Vector2i rawDataQueueImageSize = Eigen::Vector2i::Zero();
    struct DeferredFusionIntegration {
        int frameId = -1;
        PointImage pointImage;
        RigidMatrix frameToMap;
        std::size_t finalPointCount = 0;
        bool consistencyApplied = false;
    };
    std::deque<DeferredFusionIntegration> deferredFusionIntegrations;
};

bool LegacyOctreeTsdfBackend::updateRaycastGuideFromAcceptedReference(
    const SurfaceMapIntegrationRequest& request,
    const PointImage& currentPointImage)
{
    if (impl_ == nullptr) {
        return false;
    }
    const bool hasNativeOrderedReference =
        request.orderedReferenceNativeViewKind ==
            ReferenceNativeViewKind::LegacyPointImage &&
        request.orderedReferenceNativeView != nullptr;
    if (!request.refreshReferenceGuide ||
        (request.orderedReferenceFrame == nullptr && !hasNativeOrderedReference) ||
        !request.orderedReferencePoseValid) {
        return false;
    }

    ++stats_.integrateGuideUpdateAttemptCount;

    const PointImage* referencePointImage = nullptr;
    PointImage rebuiltReferencePointImage;
    enum class GuideReferenceSource {
        None,
        Native,
        Pending,
        Rebuilt,
    };
    GuideReferenceSource guideReferenceSource = GuideReferenceSource::None;
    if (request.orderedReferenceNativeViewKind ==
            ReferenceNativeViewKind::LegacyPointImage &&
        request.orderedReferenceNativeView != nullptr) {
        const auto* nativeReference =
            static_cast<const PointImage*>(request.orderedReferenceNativeView);
        if (nativeReference->get_vn() > 0 &&
            nativeReference->get_image_width() > 0 &&
            nativeReference->get_image_height() > 0) {
            referencePointImage = nativeReference;
            guideReferenceSource = GuideReferenceSource::Native;
        }
    }
    if (referencePointImage == nullptr &&
        impl_->hasPendingRaycastReferenceGuideFrame &&
        request.frame != nullptr &&
        impl_->pendingRaycastReferenceFrameId == request.frame->frameId() &&
        poseAlmostEqual(impl_->pendingRaycastReferenceGuidePose,
                        request.orderedReferencePose)) {
        referencePointImage = &impl_->pendingRaycastReferenceGuideFrame;
        guideReferenceSource = GuideReferenceSource::Pending;
    }
    if (referencePointImage == nullptr) {
        SurfaceMapIntegrationRequest referencePointImageRequest;
        referencePointImageRequest.frame = request.orderedReferenceFrame;
        referencePointImageRequest.frameToMapPose = request.orderedReferencePose;
        referencePointImageRequest.poseValid = true;

        BuildPointImageResult referencePointImageBuild;
        TrackingResult<PointImage> builtReferencePointImage;
        {
            ScopedBackendSeconds totalTimer(stats_.integrateGuideUpdateSeconds);
            ScopedBackendSeconds detailTimer(
                stats_.integrateGuideReferenceBuildSeconds);
            builtReferencePointImage = buildPointImage(referencePointImageRequest,
                                                      options_,
                                                      referencePointImageBuild);
        }
        if (!builtReferencePointImage) {
            ++stats_.integrateGuideReferenceBuildFailureCount;
            return false;
        }
        rebuiltReferencePointImage = std::move(builtReferencePointImage.value);
        referencePointImage = &rebuiltReferencePointImage;
        guideReferenceSource = GuideReferenceSource::Rebuilt;
    }
    switch (guideReferenceSource) {
    case GuideReferenceSource::Native:
        ++stats_.integrateGuideNativeReferenceCount;
        break;
    case GuideReferenceSource::Pending:
        ++stats_.integrateGuidePendingReferenceCount;
        break;
    case GuideReferenceSource::Rebuilt:
        ++stats_.integrateGuideRebuiltReferenceCount;
        break;
    case GuideReferenceSource::None:
        break;
    }
    const int guideSourcePointCount =
        referencePointImage != nullptr ? referencePointImage->get_vn() : 0;
    stats_.integrateGuideLastSourcePointCount = guideSourcePointCount;
    if (guideSourcePointCount > 0) {
        stats_.integrateGuideSourcePointCount +=
            static_cast<std::size_t>(guideSourcePointCount);
    }

    PointImage projectedGuideFrame;
    ++stats_.integrateGuideProjectionAttemptCount;
    const int projectedGuideCount = [&]() {
        ScopedBackendSeconds totalTimer(stats_.integrateGuideUpdateSeconds);
        ScopedBackendSeconds detailTimer(stats_.integrateGuideProjectionSeconds);
        return projectGuideFrameFromSource(*referencePointImage,
                                           request.orderedReferencePose,
                                           request.frameToMapPose,
                                           currentPointImage,
                                           projectedGuideFrame);
    }();
    stats_.integrateGuideLastProjectedPointCount = projectedGuideCount;
    if (projectedGuideCount <= 0) {
        ++stats_.integrateGuideProjectionFailureCount;
        return false;
    }
    ++stats_.integrateGuideProjectionSuccessCount;
    stats_.integrateGuideProjectedPointCount +=
        static_cast<std::size_t>(projectedGuideCount);

        impl_->lastRaycastReferenceGuideFrame = projectedGuideFrame;
        impl_->lastRaycastReferenceGuidePose = request.frameToMapPose;
        impl_->hasLastRaycastReferenceGuideFrame = true;
        impl_->lastRaycastReferenceGuidePointCount = projectedGuideCount;
        impl_->hasPendingRaycastReferenceGuideFrame = false;
        impl_->pendingRaycastReferenceFrameId = -1;
        impl_->pendingRaycastReferenceGuidePointCount = 0;
    ++stats_.integrateGuideUpdateSuccessCount;
    return true;
}

LegacyOctreeTsdfBackend::LegacyOctreeTsdfBackend()
    : impl_(std::make_unique<Impl>())
{
}

LegacyOctreeTsdfBackend::LegacyOctreeTsdfBackend(LegacyOctreeTsdfBackendOptions options)
    : options_(std::move(options))
    , impl_(std::make_unique<Impl>())
{
}

LegacyOctreeTsdfBackend::~LegacyOctreeTsdfBackend() = default;

LegacyOctreeTsdfBackend::LegacyOctreeTsdfBackend(LegacyOctreeTsdfBackend&&) noexcept = default;

LegacyOctreeTsdfBackend& LegacyOctreeTsdfBackend::operator=(LegacyOctreeTsdfBackend&&) noexcept = default;

SurfaceMapBackendKind LegacyOctreeTsdfBackend::backendKind() const noexcept
{
    return SurfaceMapBackendKind::LegacyOctreeTsdf;
}

const char* LegacyOctreeTsdfBackend::name() const noexcept
{
    return kModuleName;
}

TrackingStatusCode LegacyOctreeTsdfBackend::ensureInitialized()
{
    if (stats_.initialized) {
        return TrackingStatusCode::Ok;
    }
    if (!impl_) {
        impl_ = std::make_unique<Impl>();
    }

    const int treeDepth = std::max(options_.treeDepth, 10);
    const float pointDis = std::isfinite(options_.pointDisMm) && options_.pointDisMm > 0.0F
        ? options_.pointDisMm
        : 0.2F;
    int codeNum = options_.codeNum;
    if (codeNum <= 0) {
        codeNum = static_cast<int>(std::max(1U, std::thread::hardware_concurrency()));
    }

    LeafTSDFTeeth::initCubeInfoPool();
    impl_->volume->ini_Volume(treeDepth, pointDis, codeNum);
    if (impl_->volume->_pFusion == nullptr) {
        return TrackingStatusCode::HostMemory;
    }
    impl_->fusionAttach = FusionAttach<LeafTSDFTeeth>(codeNum);
    stats_.initialized = true;
    legacyHandle_ = impl_->volume.get();
    return TrackingStatusCode::Ok;
}

TrackingResult<SurfaceMapUpdateResult> LegacyOctreeTsdfBackend::integrate(
    const SurfaceMapIntegrationRequest& request)
{
    ScopedBackendAttribution attributionTimer(stats_, request.attribution);
    SurfaceMapUpdateResult update;
    update.backendKind = SurfaceMapBackendKind::LegacyOctreeTsdf;
    update.frameId = request.frame != nullptr ? request.frame->frameId() : -1;
    update.status = TrackingStatusCode::InvalidInput;

    if (!request.poseValid) {
        auto failure = TrackingResult<SurfaceMapUpdateResult>::failure(TrackingStatusCode::InvalidInput,
                                                                       name(),
                                                                       "legacy TSDF integration requires a valid pose");
        failure.value = update;
        return failure;
    }

    if (request.integrationMode ==
        SurfaceMapIntegrationMode::ReferenceOnlyProvisional) {
        const TrackingStatusCode initStatus = ensureInitialized();
        const bool hasNativeOrderedReference =
            request.orderedReferenceNativeViewKind ==
                ReferenceNativeViewKind::LegacyPointImage &&
            request.orderedReferenceNativeView != nullptr;
        if (!isFailure(initStatus) &&
            request.refreshReferenceGuide &&
            request.frame != nullptr &&
            (request.orderedReferenceFrame != nullptr ||
             hasNativeOrderedReference) &&
            request.orderedReferencePoseValid &&
            impl_ != nullptr) {
            BuildPointImageResult currentPointImageBuild;
            ++stats_.integrateGuideCurrentBuildAttemptCount;
            auto currentPointImage = [&]() {
                ScopedBackendSeconds timer(stats_.integrateGuideUpdateSeconds);
                return buildPointImage(request, options_, currentPointImageBuild);
            }();

            if (currentPointImage) {
                ++stats_.integrateGuideCurrentBuildSuccessCount;
                (void)updateRaycastGuideFromAcceptedReference(request,
                                                              currentPointImage.value);
            }
        }
        update.status = TrackingStatusCode::Ok;
        update.integrated = false;
        update.integratedPointCount = 0;
        return TrackingResult<SurfaceMapUpdateResult>::success(update);
    }

    const TrackingStatusCode initStatus = ensureInitialized();
    if (isFailure(initStatus)) {
        update.status = initStatus;
        auto failure = TrackingResult<SurfaceMapUpdateResult>::failure(initStatus,
                                                                       name(),
                                                                       "legacy TSDF backend initialization failed");
        failure.value = update;
        return failure;
    }

    BuildPointImageResult pointImageBuild;
    auto pointImage = [&]() {
        ScopedBackendSeconds timer(stats_.integratePointImageBuildSeconds);
        return buildPointImage(request, options_, pointImageBuild);
    }();
    if (!pointImage) {
        update.status = pointImage.code;
        auto failure = TrackingResult<SurfaceMapUpdateResult>::failure(pointImage.code,
                                                                       name(),
                                                                       pointImage.error.reason,
                                                                       pointImage.error.legacyCode);
        failure.value = update;
        return failure;
    }
    stats_.attemptedPointCount += pointImage.value.get_vn();
    stats_.depthRangeRejectedPointCount += pointImageBuild.depthRangeRejectedPointCount;
    if (pointImageBuild.acceptedPointCount == 0U) {
        update.status = TrackingStatusCode::InvalidInput;
        update.inputRejection = SurfaceMapInputRejection::NoValidPoints;
        auto failure = TrackingResult<SurfaceMapUpdateResult>::failure(TrackingStatusCode::InvalidInput,
                                                                       name(),
                                                                       "legacy TSDF integration received no valid points");
        failure.value = update;
        return failure;
    }
    const RigidMatrix frameToMap = rigidFromEigen(request.frameToMapPose);
    FrameConsistencyFilterResult consistencyFilter;
    if (request.skipFrameConsistencyFilter) {
        ++stats_.consistencySkippedFrameCount;
    } else {
        consistencyFilter = [&]() {
            ScopedBackendSeconds timer(stats_.integrateConsistencySeconds);
            return filterInconsistentDepth(pointImage.value,
                                           frameToMap,
                                           impl_->rawDataQueue,
                                           impl_->rawDataQueueInitialized,
                                           impl_->rawDataQueueImageSize,
                                           options_,
                                           stats_);
        }();
        ++stats_.consistencyQueuedFrameCount;
        if (consistencyFilter.ready) {
            ++stats_.consistencyReadyFrameCount;
        }
        stats_.consistencyVoteCount += consistencyFilter.voteCount;
        stats_.consistencyRemovedPointCount += consistencyFilter.removedPointCount;
    }

    const std::size_t finalPointCount =
        static_cast<std::size_t>(std::max(pointImage.value.count_vaildNum(), 0));
    stats_.acceptedInputPointCount += finalPointCount;
    if (finalPointCount == 0U) {
        update.status = TrackingStatusCode::InvalidInput;
        update.inputRejection = SurfaceMapInputRejection::NoConsistentPoints;
        auto failure = TrackingResult<SurfaceMapUpdateResult>::failure(
            TrackingStatusCode::InvalidInput,
            name(),
            "legacy TSDF integration received no valid points after frame consistency filtering");
        failure.value = update;
        return failure;
    }

    if (options_.useSpaceContributionStats) {
        const int spaceContribution = [&]() {
            ScopedBackendSeconds timer(stats_.integrateSpaceContributionSeconds);
            return impl_->volume->_pFusion->get_space_contribution(pointImage.value,
                                                                   frameToMap);
        }();
        ++stats_.spaceContributionCheckedFrameCount;
        stats_.spaceContributionPointCount +=
            static_cast<std::size_t>(std::max(spaceContribution, 0));
        if (stats_.spaceContributionCheckedFrameCount == 1 ||
            spaceContribution < stats_.spaceContributionMinPointCount) {
            stats_.spaceContributionMinPointCount = spaceContribution;
        }
        if (spaceContribution > stats_.spaceContributionMaxPointCount) {
            stats_.spaceContributionMaxPointCount = spaceContribution;
        }
        if (spaceContribution <= std::max(options_.spaceContributionThreshold, 0)) {
            ++stats_.spaceContributionBelowThresholdFrameCount;
        }
    }

    impl_->changedMiddleNodes.clear();
    const bool fused = [&]() {
        ScopedBackendSeconds timer(stats_.integrateFusionSeconds);
        impl_->volume->_pFusion->reset_integration_timing_stats();
        impl_->volume->_pFusion->set_cuda_tsdf_integration_prepass_enabled(
            options_.useCudaTsdfIntegrationPrepass);
        return impl_->volume->_pFusion->fusion_one_frame_speckle_parallel_teeth(
            pointImage.value,
            frameToMap,
            impl_->changedMiddleNodes,
            true,
            nullptr);
    }();
    collectRealtimeChunkChanges();
    const auto& fusionTiming =
        impl_->volume->_pFusion->get_integration_timing_stats();
    stats_.integrateFusionValidPointCollectSeconds +=
        fusionTiming.validPointCollectSeconds;
    stats_.integrateFusionParallelSeconds +=
        fusionTiming.parallelIntegrateSeconds;
    stats_.integrateFusionMeasuredTotalSeconds += fusionTiming.totalSeconds;
    stats_.integrateFusionMeasuredCallCount += fusionTiming.calls;
    stats_.cudaTsdfIntegrationPrepassPackSeconds +=
        fusionTiming.cudaTsdfIntegrationPrepassPackSeconds;
    stats_.cudaTsdfIntegrationPrepassTransferSeconds +=
        fusionTiming.cudaTsdfIntegrationPrepassTransferSeconds;
    stats_.cudaTsdfIntegrationPrepassKernelSeconds +=
        fusionTiming.cudaTsdfIntegrationPrepassKernelSeconds;
    stats_.cudaTsdfIntegrationPrepassAttempts +=
        fusionTiming.cudaTsdfIntegrationPrepassAttempts;
    stats_.cudaTsdfIntegrationPrepassSuccess +=
        fusionTiming.cudaTsdfIntegrationPrepassSuccess;
    stats_.cudaTsdfIntegrationPrepassFallback +=
        fusionTiming.cudaTsdfIntegrationPrepassFallback;
    stats_.cudaTsdfIntegrationPrepassSourcePoints +=
        fusionTiming.cudaTsdfIntegrationPrepassSourcePoints;
    stats_.cudaTsdfIntegrationPrepassCandidates +=
        fusionTiming.cudaTsdfIntegrationPrepassCandidates;
    if (!fused) {
        update.status = TrackingStatusCode::ComputeFailed;
        auto failure = TrackingResult<SurfaceMapUpdateResult>::failure(TrackingStatusCode::ComputeFailed,
                                                                       name(),
                                                                       "legacy FusionTsdf refused the frame");
        failure.value = update;
        return failure;
    }

    const bool updatedRaycastGuideFromAcceptedReference =
        updateRaycastGuideFromAcceptedReference(request,
                                                pointImage.value);

    if (impl_->hasPendingRaycastReferenceGuideFrame &&
        !updatedRaycastGuideFromAcceptedReference &&
        impl_->pendingRaycastReferenceFrameId == update.frameId) {
        impl_->lastRaycastReferenceGuideFrame =
            impl_->pendingRaycastReferenceGuideFrame;
        impl_->lastRaycastReferenceGuidePose =
            impl_->pendingRaycastReferenceGuidePose;
        impl_->lastRaycastReferenceGuidePointCount =
            impl_->pendingRaycastReferenceGuidePointCount;
        impl_->hasLastRaycastReferenceGuideFrame = true;
        impl_->hasPendingRaycastReferenceGuideFrame = false;
        impl_->pendingRaycastReferenceFrameId = -1;
        impl_->pendingRaycastReferenceGuidePointCount = 0;
    }

    ++stats_.integratedFrameCount;
    stats_.validLeafCount = static_cast<std::size_t>(impl_->volume->_pFusion->get_vaild_leaf_num());

    update.status = TrackingStatusCode::Ok;
    update.integrated = true;
    update.integratedPointCount = finalPointCount;
    update.totalPointCount = stats_.validLeafCount;
    return TrackingResult<SurfaceMapUpdateResult>::success(update);
}

TrackingResult<SurfaceMapUpdateResult> LegacyOctreeTsdfBackend::prepareDeferredFusion(
    const SurfaceMapIntegrationRequest& request)
{
    ScopedBackendAttribution attributionTimer(stats_, request.attribution);
    SurfaceMapUpdateResult update;
    update.backendKind = SurfaceMapBackendKind::LegacyOctreeTsdf;
    update.frameId = request.frame != nullptr ? request.frame->frameId() : -1;
    update.status = TrackingStatusCode::InvalidInput;

    if (!request.poseValid) {
        auto failure = TrackingResult<SurfaceMapUpdateResult>::failure(
            TrackingStatusCode::InvalidInput,
            name(),
            "legacy TSDF deferred fusion requires a valid pose");
        failure.value = update;
        return failure;
    }
    if (request.integrationMode != SurfaceMapIntegrationMode::Full) {
        auto failure = TrackingResult<SurfaceMapUpdateResult>::failure(
            TrackingStatusCode::InvalidInput,
            name(),
            "legacy TSDF deferred fusion only supports full integration requests");
        failure.value = update;
        return failure;
    }

    const TrackingStatusCode initStatus = ensureInitialized();
    if (isFailure(initStatus)) {
        update.status = initStatus;
        auto failure = TrackingResult<SurfaceMapUpdateResult>::failure(
            initStatus,
            name(),
            "legacy TSDF backend initialization failed");
        failure.value = update;
        return failure;
    }

    BuildPointImageResult pointImageBuild;
    auto pointImage = [&]() {
        ScopedBackendSeconds timer(stats_.integratePointImageBuildSeconds);
        return buildPointImage(request, options_, pointImageBuild);
    }();
    if (!pointImage) {
        update.status = pointImage.code;
        auto failure = TrackingResult<SurfaceMapUpdateResult>::failure(
            pointImage.code,
            name(),
            pointImage.error.reason,
            pointImage.error.legacyCode);
        failure.value = update;
        return failure;
    }
    stats_.attemptedPointCount += pointImage.value.get_vn();
    stats_.depthRangeRejectedPointCount +=
        pointImageBuild.depthRangeRejectedPointCount;
    if (pointImageBuild.acceptedPointCount == 0U) {
        auto failure = TrackingResult<SurfaceMapUpdateResult>::failure(
            TrackingStatusCode::InvalidInput,
            name(),
            "legacy TSDF deferred fusion received no valid points");
        failure.value = update;
        return failure;
    }

    const RigidMatrix frameToMap = rigidFromEigen(request.frameToMapPose);
    FrameConsistencyFilterResult consistencyFilter;
    if (request.skipFrameConsistencyFilter) {
        ++stats_.consistencySkippedFrameCount;
    } else {
        consistencyFilter = [&]() {
            ScopedBackendSeconds timer(stats_.integrateConsistencySeconds);
            return filterInconsistentDepth(pointImage.value,
                                           frameToMap,
                                           impl_->rawDataQueue,
                                           impl_->rawDataQueueInitialized,
                                           impl_->rawDataQueueImageSize,
                                           options_,
                                           stats_);
        }();
        ++stats_.consistencyQueuedFrameCount;
        if (consistencyFilter.ready) {
            ++stats_.consistencyReadyFrameCount;
        }
        stats_.consistencyVoteCount += consistencyFilter.voteCount;
        stats_.consistencyRemovedPointCount += consistencyFilter.removedPointCount;
    }

    const std::size_t finalPointCount =
        static_cast<std::size_t>(
            std::max(pointImage.value.count_vaildNum(), 0));
    stats_.acceptedInputPointCount += finalPointCount;
    if (finalPointCount == 0U) {
        auto failure = TrackingResult<SurfaceMapUpdateResult>::failure(
            TrackingStatusCode::InvalidInput,
            name(),
            "legacy TSDF deferred fusion received no valid points after frame consistency filtering");
        failure.value = update;
        return failure;
    }

    if (options_.useSpaceContributionStats) {
        const int spaceContribution = [&]() {
            ScopedBackendSeconds timer(stats_.integrateSpaceContributionSeconds);
            return impl_->volume->_pFusion->get_space_contribution(
                pointImage.value,
                frameToMap);
        }();
        ++stats_.spaceContributionCheckedFrameCount;
        stats_.spaceContributionPointCount +=
            static_cast<std::size_t>(std::max(spaceContribution, 0));
        if (stats_.spaceContributionCheckedFrameCount == 1 ||
            spaceContribution < stats_.spaceContributionMinPointCount) {
            stats_.spaceContributionMinPointCount = spaceContribution;
        }
        if (spaceContribution > stats_.spaceContributionMaxPointCount) {
            stats_.spaceContributionMaxPointCount = spaceContribution;
        }
        if (spaceContribution <=
            std::max(options_.spaceContributionThreshold, 0)) {
            ++stats_.spaceContributionBelowThresholdFrameCount;
        }
    }

    const bool updatedRaycastGuideFromAcceptedReference =
        updateRaycastGuideFromAcceptedReference(request,
                                                pointImage.value);

    if (impl_->hasPendingRaycastReferenceGuideFrame &&
        !updatedRaycastGuideFromAcceptedReference &&
        impl_->pendingRaycastReferenceFrameId == update.frameId) {
        impl_->lastRaycastReferenceGuideFrame =
            impl_->pendingRaycastReferenceGuideFrame;
        impl_->lastRaycastReferenceGuidePose =
            impl_->pendingRaycastReferenceGuidePose;
        impl_->lastRaycastReferenceGuidePointCount =
            impl_->pendingRaycastReferenceGuidePointCount;
        impl_->hasLastRaycastReferenceGuideFrame = true;
        impl_->hasPendingRaycastReferenceGuideFrame = false;
        impl_->pendingRaycastReferenceFrameId = -1;
        impl_->pendingRaycastReferenceGuidePointCount = 0;
    }

    Impl::DeferredFusionIntegration pending;
    pending.frameId = update.frameId;
    pending.frameToMap = frameToMap;
    pending.finalPointCount = finalPointCount;
    pending.consistencyApplied = true;
    pending.pointImage = std::move(pointImage.value);
    impl_->deferredFusionIntegrations.push_back(std::move(pending));
    ++stats_.deferredFusionPreparedCount;
    stats_.deferredFusionPendingCount =
        static_cast<int>(impl_->deferredFusionIntegrations.size());

    update.status = TrackingStatusCode::Ok;
    update.integrated = false;
    update.integratedPointCount = finalPointCount;
    update.totalPointCount = stats_.validLeafCount;
    return TrackingResult<SurfaceMapUpdateResult>::success(update);
}

TrackingResult<SurfaceMapUpdateResult> LegacyOctreeTsdfBackend::flushDeferredFusion(
    SurfaceMapIntegrationAttribution attribution)
{
    ScopedBackendAttribution attributionTimer(stats_, attribution);
    SurfaceMapUpdateResult update;
    update.backendKind = SurfaceMapBackendKind::LegacyOctreeTsdf;
    update.status = TrackingStatusCode::InvalidInput;

    const TrackingStatusCode initStatus = ensureInitialized();
    if (isFailure(initStatus)) {
        update.status = initStatus;
        auto failure = TrackingResult<SurfaceMapUpdateResult>::failure(
            initStatus,
            name(),
            "legacy TSDF backend initialization failed");
        failure.value = update;
        return failure;
    }
    if (impl_ == nullptr || impl_->deferredFusionIntegrations.empty()) {
        auto failure = TrackingResult<SurfaceMapUpdateResult>::failure(
            TrackingStatusCode::InvalidInput,
            name(),
            "legacy TSDF deferred fusion queue is empty");
        failure.value = update;
        return failure;
    }

    Impl::DeferredFusionIntegration pending =
        std::move(impl_->deferredFusionIntegrations.front());
    impl_->deferredFusionIntegrations.pop_front();
    stats_.deferredFusionPendingCount =
        static_cast<int>(impl_->deferredFusionIntegrations.size());
    update.frameId = pending.frameId;

    if (!pending.consistencyApplied) {
        auto consistencyFilter = [&]() {
            ScopedBackendSeconds timer(stats_.integrateConsistencySeconds);
            return filterInconsistentDepth(pending.pointImage,
                                           pending.frameToMap,
                                           impl_->rawDataQueue,
                                           impl_->rawDataQueueInitialized,
                                           impl_->rawDataQueueImageSize,
                                           options_,
                                           stats_);
        }();
        ++stats_.consistencyQueuedFrameCount;
        if (consistencyFilter.ready) {
            ++stats_.consistencyReadyFrameCount;
        }
        stats_.consistencyVoteCount += consistencyFilter.voteCount;
        stats_.consistencyRemovedPointCount +=
            consistencyFilter.removedPointCount;

        pending.finalPointCount = static_cast<std::size_t>(
            std::max(pending.pointImage.count_vaildNum(), 0));
        stats_.acceptedInputPointCount += pending.finalPointCount;
        if (pending.finalPointCount == 0U) {
            update.status = TrackingStatusCode::InvalidInput;
            auto failure = TrackingResult<SurfaceMapUpdateResult>::failure(
                TrackingStatusCode::InvalidInput,
                name(),
                "legacy TSDF deferred fusion received no valid points after frame consistency filtering");
            failure.value = update;
            return failure;
        }

        if (options_.useSpaceContributionStats) {
            const int spaceContribution = [&]() {
                ScopedBackendSeconds timer(
                    stats_.integrateSpaceContributionSeconds);
                return impl_->volume->_pFusion->get_space_contribution(
                    pending.pointImage,
                    pending.frameToMap);
            }();
            ++stats_.spaceContributionCheckedFrameCount;
            stats_.spaceContributionPointCount +=
                static_cast<std::size_t>(std::max(spaceContribution, 0));
            if (stats_.spaceContributionCheckedFrameCount == 1 ||
                spaceContribution < stats_.spaceContributionMinPointCount) {
                stats_.spaceContributionMinPointCount = spaceContribution;
            }
            if (spaceContribution > stats_.spaceContributionMaxPointCount) {
                stats_.spaceContributionMaxPointCount = spaceContribution;
            }
            if (spaceContribution <=
                std::max(options_.spaceContributionThreshold, 0)) {
                ++stats_.spaceContributionBelowThresholdFrameCount;
            }
        }
    }

    impl_->changedMiddleNodes.clear();
    const bool fused = [&]() {
        ScopedBackendSeconds timer(stats_.integrateFusionSeconds);
        impl_->volume->_pFusion->reset_integration_timing_stats();
        impl_->volume->_pFusion->set_cuda_tsdf_integration_prepass_enabled(
            options_.useCudaTsdfIntegrationPrepass);
        return impl_->volume->_pFusion->fusion_one_frame_speckle_parallel_teeth(
            pending.pointImage,
            pending.frameToMap,
            impl_->changedMiddleNodes,
            true,
            nullptr);
    }();
    const auto& fusionTiming =
        impl_->volume->_pFusion->get_integration_timing_stats();
    stats_.integrateFusionValidPointCollectSeconds +=
        fusionTiming.validPointCollectSeconds;
    stats_.integrateFusionParallelSeconds +=
        fusionTiming.parallelIntegrateSeconds;
    stats_.integrateFusionMeasuredTotalSeconds += fusionTiming.totalSeconds;
    stats_.integrateFusionMeasuredCallCount += fusionTiming.calls;
    stats_.cudaTsdfIntegrationPrepassPackSeconds +=
        fusionTiming.cudaTsdfIntegrationPrepassPackSeconds;
    stats_.cudaTsdfIntegrationPrepassTransferSeconds +=
        fusionTiming.cudaTsdfIntegrationPrepassTransferSeconds;
    stats_.cudaTsdfIntegrationPrepassKernelSeconds +=
        fusionTiming.cudaTsdfIntegrationPrepassKernelSeconds;
    stats_.cudaTsdfIntegrationPrepassAttempts +=
        fusionTiming.cudaTsdfIntegrationPrepassAttempts;
    stats_.cudaTsdfIntegrationPrepassSuccess +=
        fusionTiming.cudaTsdfIntegrationPrepassSuccess;
    stats_.cudaTsdfIntegrationPrepassFallback +=
        fusionTiming.cudaTsdfIntegrationPrepassFallback;
    stats_.cudaTsdfIntegrationPrepassSourcePoints +=
        fusionTiming.cudaTsdfIntegrationPrepassSourcePoints;
    stats_.cudaTsdfIntegrationPrepassCandidates +=
        fusionTiming.cudaTsdfIntegrationPrepassCandidates;
    if (!fused) {
        update.status = TrackingStatusCode::ComputeFailed;
        auto failure = TrackingResult<SurfaceMapUpdateResult>::failure(
            TrackingStatusCode::ComputeFailed,
            name(),
            "legacy FusionTsdf refused the deferred frame");
        failure.value = update;
        return failure;
    }

    ++stats_.integratedFrameCount;
    ++stats_.deferredFusionFlushedCount;
    stats_.validLeafCount = static_cast<std::size_t>(
        impl_->volume->_pFusion->get_vaild_leaf_num());

    update.status = TrackingStatusCode::Ok;
    update.integrated = true;
    update.integratedPointCount = pending.finalPointCount;
    update.totalPointCount = stats_.validLeafCount;
    return TrackingResult<SurfaceMapUpdateResult>::success(update);
}

bool LegacyOctreeTsdfBackend::hasDeferredFusion() const noexcept
{
    return impl_ != nullptr && !impl_->deferredFusionIntegrations.empty();
}

TrackingResult<SurfaceMapReferenceResult> LegacyOctreeTsdfBackend::buildReference(
    const SurfaceMapReferenceRequest& request)
{
    SurfaceMapReferenceResult reference;
    reference.backendKind = SurfaceMapBackendKind::LegacyOctreeTsdf;
    reference.status = TrackingStatusCode::InvalidInput;
    reference.reference.frameId = request.frameId;
    reference.reference.source = ReferenceSource::TsdfRaycast;
    ++stats_.raycastReferenceRequestCount;
    stats_.raycastReferenceGuidePointCount = 0;
    stats_.raycastReferenceValidPointCount = 0;
    stats_.raycastReferenceTemplateValidPointCount = 0;
    stats_.raycastReferenceNativeValidPointCount = 0;
    stats_.raycastReferenceGuideSource =
        static_cast<int>(RaycastGuideSource::None);
    stats_.raycastReferenceOverlap = 0.0;

    if (request.frame == nullptr || !request.predictedPoseValid) {
        ++stats_.raycastReferenceFailureCount;
        auto failure = TrackingResult<SurfaceMapReferenceResult>::failure(
            TrackingStatusCode::InvalidInput,
            name(),
            "legacy TSDF raycast reference requires frame and predicted pose");
        failure.value = reference;
        return failure;
    }

    const TrackingStatusCode initStatus = ensureInitialized();
    if (isFailure(initStatus)) {
        ++stats_.raycastReferenceFailureCount;
        reference.status = initStatus;
        auto failure = TrackingResult<SurfaceMapReferenceResult>::failure(
            initStatus,
            name(),
            "legacy TSDF backend initialization failed for raycast reference");
        failure.value = reference;
        return failure;
    }

    if (stats_.integratedFrameCount <= 0 ||
        impl_ == nullptr ||
        impl_->volume == nullptr ||
        impl_->volume->_pFusion == nullptr) {
        ++stats_.raycastReferenceFailureCount;
        auto failure = TrackingResult<SurfaceMapReferenceResult>::failure(
            TrackingStatusCode::InvalidInput,
            name(),
            "legacy TSDF raycast reference requires at least one integrated frame");
        failure.value = reference;
        return failure;
    }

    const Eigen::Matrix4f raycastViewPose =
        request.lastAcceptedPoseValid ? request.lastAcceptedPose
                                      : request.predictedPose;
    const bool anchoredOnLastAccepted =
        request.lastAcceptedFrame != nullptr && request.lastAcceptedPoseValid;

    // 当射线模板与视点完全由上一已接受帧决定（如持续 Lost 期间反复以旧位姿查表）时，
    // 只要地图已集成帧数与视点位姿不变，结果与当前新到的 request.frameId 无关，可直接复用几何缓存。
    const auto& cachedGeometry = impl_->raycastGeometryCache;
    const bool cacheHit =
        kUseRaycastGeometryCache &&
        cachedGeometry.valid &&
        cachedGeometry.anchoredOnLastAccepted == anchoredOnLastAccepted &&
        (anchoredOnLastAccepted || cachedGeometry.requestFrameId == request.frameId) &&
        cachedGeometry.lastAcceptedFrameId == request.lastAcceptedFrameId &&
        cachedGeometry.integratedFrameCount == stats_.integratedFrameCount &&
        cachedGeometry.forceUnguidedRaycast == request.forceUnguidedRaycast &&
        poseAlmostEqual(cachedGeometry.raycastViewPose, raycastViewPose);

    PointCloudSurfaceMapSnapshot snapshot;
    PointImage resultFrame;
    PointImage localRaycastFrame;
    if (cacheHit) {
        ++stats_.raycastGeometryCacheHitCount;
        snapshot = cachedGeometry.snapshot;
        resultFrame = cachedGeometry.rawFrame;
        localRaycastFrame = cachedGeometry.nativeFrame;
        stats_.raycastReferenceValidPointCount =
            cachedGeometry.validPointCount;
        stats_.raycastReferenceTemplateValidPointCount =
            cachedGeometry.templateValidPointCount;
        stats_.raycastReferenceNativeValidPointCount =
            cachedGeometry.nativeValidPointCount;
        stats_.raycastReferenceGuidePointCount =
            cachedGeometry.guidePointCount;
        stats_.raycastReferenceGuideSource = cachedGeometry.guideSource;
    } else {
        ++stats_.raycastGeometryCacheMissCount;
        SurfaceMapIntegrationRequest raycastTemplateRequest;
        if (request.lastAcceptedFrame != nullptr &&
            request.lastAcceptedPoseValid) {
            raycastTemplateRequest.frame = request.lastAcceptedFrame;
            raycastTemplateRequest.frameToMapPose = request.lastAcceptedPose;
        } else {
            raycastTemplateRequest.frame = request.frame;
            raycastTemplateRequest.frameToMapPose = request.predictedPose;
        }
        raycastTemplateRequest.poseValid = true;

        BuildPointImageResult raycastTemplateBuild;
        TrackingResult<PointImage> raycastTemplatePointImage =
            TrackingResult<PointImage>::failure(
                TrackingStatusCode::NotImplemented,
                name(),
                "raycast template point image was not evaluated");
        raycastTemplatePointImage = [&]() {
            ScopedBackendSeconds timer(stats_.raycastTemplateBuildSeconds);
            return buildPointImage(raycastTemplateRequest,
                                   options_,
                                   raycastTemplateBuild);
        }();
        if (!raycastTemplatePointImage) {
            ++stats_.raycastReferenceFailureCount;
            reference.status = raycastTemplatePointImage.code;
            auto failure = TrackingResult<SurfaceMapReferenceResult>::failure(
                raycastTemplatePointImage.code,
                name(),
                raycastTemplatePointImage.error.reason,
                raycastTemplatePointImage.error.legacyCode);
            failure.value = reference;
            return failure;
        }
        stats_.raycastReferenceTemplateValidPointCount =
            static_cast<int>(raycastTemplateBuild.acceptedPointCount);

        PointImage guideFrame;
        const PointImage* historyGuideFrame =
            impl_->hasLastRaycastReferenceGuideFrame
                ? &impl_->lastRaycastReferenceGuideFrame
                : nullptr;
        const Eigen::Matrix4f* historyGuidePose =
            impl_->hasLastRaycastReferenceGuideFrame
                ? &impl_->lastRaycastReferenceGuidePose
                : nullptr;
        const int historyGuidePointCount =
            impl_->hasLastRaycastReferenceGuideFrame
                ? impl_->lastRaycastReferenceGuidePointCount
                : 0;
        RaycastGuideBuildDiagnostics guideDiagnostics;
        const ProjectedGuideFrameResult guideProjection = [&]() {
            ScopedBackendSeconds timer(stats_.raycastGuideBuildSeconds);
            return populateProjectedGuideFrame(request,
                                               options_,
                                               raycastViewPose,
                                               raycastTemplatePointImage.value,
                                               historyGuideFrame,
                                               historyGuidePose,
                                               historyGuidePointCount,
                                               guideFrame,
                                               &guideDiagnostics);
        }();
        stats_.raycastGuideHistorySamePoseCount +=
            guideDiagnostics.historySamePoseCount;
        stats_.raycastGuideHistoryProjectedCount +=
            guideDiagnostics.historyProjectedCount;
        stats_.raycastGuideHistoryProjectionFailureCount +=
            guideDiagnostics.historyProjectionFailureCount;
        stats_.raycastGuideLastAcceptedBuildAttemptCount +=
            guideDiagnostics.lastAcceptedBuildAttemptCount;
        stats_.raycastGuideLastAcceptedBuildSuccessCount +=
            guideDiagnostics.lastAcceptedBuildSuccessCount;
        stats_.raycastGuideLastAcceptedProjectedCount +=
            guideDiagnostics.lastAcceptedProjectedCount;
        stats_.raycastGuideLastAcceptedProjectionFailureCount +=
            guideDiagnostics.lastAcceptedProjectionFailureCount;
        stats_.raycastGuideForceUnguidedCount +=
            guideDiagnostics.forceUnguidedCount;
        stats_.raycastGuideLastSourcePointCount =
            guideDiagnostics.lastSourcePointCount;
        stats_.raycastGuideLastProjectedPointCount =
            guideDiagnostics.lastProjectedPointCount;
        stats_.raycastGuideSourcePointCount +=
            guideDiagnostics.sourcePointCount;
        stats_.raycastGuideProjectedPointCount +=
            guideDiagnostics.projectedPointCount;
        stats_.raycastReferenceGuidePointCount =
            guideProjection.guidePointCount;
        stats_.raycastReferenceGuideSource =
            static_cast<int>(guideProjection.source);
        if (guideProjection.source ==
            RaycastGuideSource::RaycastReferenceHistory) {
            ++stats_.raycastReferenceHistoryGuideCount;
        } else if (guideProjection.source ==
                   RaycastGuideSource::LastAcceptedFrame) {
            ++stats_.raycastReferenceLastAcceptedGuideCount;
        } else {
            ++stats_.raycastReferenceNoGuideCount;
        }

        {
            ScopedBackendSeconds timer(stats_.raycastResultFramePrepareSeconds);
            resultFrame = std::move(raycastTemplatePointImage.value);
            resultFrame.setZero();
        }
        const bool useGuide = guideProjection.guidePointCount > 0;
        const PointImage& raycastGuideFrame =
            guideProjection.directGuideFrame != nullptr
                ? *guideProjection.directGuideFrame
                : guideFrame;
        const RigidMatrix viewPose = rigidFromEigen(raycastViewPose);
        const RetVal raycastResult = [&]() {
                ScopedBackendSeconds timer(stats_.raycastCallSeconds);
                return impl_->fusionAttach.raycast_teeth(
                    impl_->volume->_pFusion->get_fusion_tree(),
                    raycastGuideFrame,
                    viewPose,
                    resultFrame,
                    useGuide,
                    raycastViewBox(options_),
                    std::max(options_.raycastNormalRange, 1),
                    std::max(options_.raycastNormalDistanceMm, 1.0e-3F),
                    std::max(options_.raycastGuideDistanceVoxels, 1.0F),
                    false,
                    false);
            }();
        if (raycastResult != RetVal_OK) {
            ++stats_.raycastReferenceFailureCount;
            reference.status = TrackingStatusCode::LegacyModuleFailed;
            auto failure = TrackingResult<SurfaceMapReferenceResult>::failure(
                TrackingStatusCode::LegacyModuleFailed,
                name(),
                "legacy FusionAttach::raycast_teeth failed",
                static_cast<int>(raycastResult));
            failure.value = reference;
            return failure;
        }
        {
            ScopedBackendSeconds timer(stats_.raycastNativeFramePrepareSeconds);
            if constexpr (kUseRaycastGeometryCache) {
                localRaycastFrame = resultFrame;
            } else if (options_.useRaycastReferenceMapQuality) {
                localRaycastFrame = std::move(resultFrame);
            } else {
                localRaycastFrame = resultFrame;
            }
        }
        {
            ScopedBackendSeconds timer(stats_.raycastNativeTransformSeconds);
            std::vector<std::uint8_t> validMask;
            validMask.resize(static_cast<std::size_t>(localRaycastFrame.get_vn()),
                             0U);
            for (int pointId = 0; pointId < localRaycastFrame.get_vn();
                ++pointId) {
                validMask[static_cast<std::size_t>(pointId)] =
                    isCoordinateValidLegacyPoint(localRaycastFrame, pointId) ? 1U
                                                                             : 0U;
            }
            localRaycastFrame.to_ori_coor();
            const Eigen::Vector3f zero = Eigen::Vector3f::Zero();
            for (int pointId = 0; pointId < localRaycastFrame.get_vn();
                 ++pointId) {
                if (validMask[static_cast<std::size_t>(pointId)] != 0U) {
                    continue;
                }
                localRaycastFrame.set_vCoord(pointId, zero);
                localRaycastFrame.set_vNrv(pointId, zero);
                if (localRaycastFrame.is_enable_vWeight()) {
                    localRaycastFrame.set_vWeight(pointId, 0.0F);
                }
            }
        }
        {
            ScopedBackendSeconds timer(stats_.raycastNativeValidCountSeconds);
            stats_.raycastReferenceNativeValidPointCount =
                std::max(localRaycastFrame.count_vaildNum(), 0);
        }
        if (options_.useRaycastReferenceMapQuality) {
            snapshot = [&]() {
                ScopedBackendSeconds timer(stats_.raycastSnapshotSeconds);
                return snapshotFromRaycastFrame(localRaycastFrame,
                                                stats_.integratedFrameCount);
            }();
        }
    }
    stats_.raycastReferenceValidPointCount =
        options_.useRaycastReferenceMapQuality
            ? static_cast<int>(snapshot.vertices.size())
            : (cacheHit ? cachedGeometry.validPointCount
                        : countRaycastReferenceCoordinates(resultFrame));
    if (stats_.raycastReferenceValidPointCount <
        std::max(options_.minRaycastReferenceValidCount, 1)) {
        reference.reference.quality.sourceValidCount =
            stats_.raycastReferenceValidPointCount;
        ++stats_.raycastReferenceFailureCount;
        reference.status = TrackingStatusCode::InvalidInput;
        auto failure = TrackingResult<SurfaceMapReferenceResult>::failure(
            TrackingStatusCode::InvalidInput,
            name(),
            "legacy TSDF raycast reference produced too few valid points");
        failure.value = reference;
        return failure;
    }

    if constexpr (kUseRaycastGeometryCache) {
        if (!cacheHit) {
            ScopedBackendSeconds timer(stats_.raycastGeometryCacheStoreSeconds);
            auto& mutableCache = impl_->raycastGeometryCache;
            mutableCache.valid = true;
            mutableCache.anchoredOnLastAccepted = anchoredOnLastAccepted;
            mutableCache.requestFrameId = request.frameId;
            mutableCache.lastAcceptedFrameId = request.lastAcceptedFrameId;
            mutableCache.integratedFrameCount = stats_.integratedFrameCount;
            mutableCache.forceUnguidedRaycast = request.forceUnguidedRaycast;
            mutableCache.raycastViewPose = raycastViewPose;
            if (options_.useRaycastReferenceMapQuality) {
                mutableCache.snapshot = snapshot;
            } else {
                mutableCache.snapshot = PointCloudSurfaceMapSnapshot{};
            }
            mutableCache.rawFrame = resultFrame;
            mutableCache.nativeFrame = localRaycastFrame;
            mutableCache.validPointCount = stats_.raycastReferenceValidPointCount;
            mutableCache.templateValidPointCount =
                stats_.raycastReferenceTemplateValidPointCount;
            mutableCache.nativeValidPointCount =
                stats_.raycastReferenceNativeValidPointCount;
            mutableCache.guidePointCount = stats_.raycastReferenceGuidePointCount;
            mutableCache.guideSource = stats_.raycastReferenceGuideSource;
        }
    }

    SurfaceMapReferenceRequest pointMapRequest = request;
    pointMapRequest.referenceSource = ReferenceSource::TsdfRaycast;
    TrackingResult<SurfaceMapReferenceResult> raycastReference;
    if (options_.useRaycastReferenceMapQuality) {
        raycastReference = [&]() {
            ScopedBackendSeconds timer(stats_.raycastReferenceMapSeconds);
            impl_->raycastReferenceMap.replaceWithSnapshot(std::move(snapshot));
            impl_->raycastReferenceMap.setSpatialIndexVoxelSizeMm(
                std::max(options_.pointDisMm * 4.0F, 0.5F));
            impl_->raycastReferenceMap.setSpatialIndexMaxPointCount(60000);
            return impl_->raycastReferenceMap.buildReference(pointMapRequest);
        }();
    } else {
        ++stats_.raycastReferenceMapSkippedCount;
        const RaycastReferenceQualityEstimate quality = [&]() {
            ScopedBackendSeconds timer(stats_.raycastOrderedQualitySeconds);
            return estimateOrderedRaycastReferenceQuality(request,
                                                          resultFrame,
                                                          options_,
                                                          stats_);
        }();
        SurfaceMapReferenceResult orderedQualityReference;
        orderedQualityReference.backendKind = SurfaceMapBackendKind::LegacyOctreeTsdf;
        orderedQualityReference.status = TrackingStatusCode::Ok;
        orderedQualityReference.reference.frameId = request.frameId;
        orderedQualityReference.reference.source = ReferenceSource::TsdfRaycast;
        orderedQualityReference.reference.quality.validCount =
            quality.sampledCount > 0
                ? quality.matchedCount
                : stats_.raycastReferenceValidPointCount;
        orderedQualityReference.reference.quality.sourceValidCount =
            stats_.raycastReferenceValidPointCount;
        orderedQualityReference.reference.quality.overlap =
            quality.sampledCount > 0 ? quality.overlap : 1.0;
        raycastReference =
            TrackingResult<SurfaceMapReferenceResult>::success(
                std::move(orderedQualityReference));
    }
    if (!raycastReference) {
        ++stats_.raycastReferenceFailureCount;
        raycastReference.value.backendKind = SurfaceMapBackendKind::LegacyOctreeTsdf;
        return raycastReference;
    }

    ++stats_.raycastReferenceSuccessCount;
    raycastReference.value.reference.quality.sourceValidCount =
        stats_.raycastReferenceValidPointCount;
    stats_.raycastReferenceOverlap =
        raycastReference.value.reference.quality.overlap;
    raycastReference.value.backendKind = SurfaceMapBackendKind::LegacyOctreeTsdf;
    raycastReference.value.reference.source = ReferenceSource::TsdfRaycast;
    reference = raycastReference.value;
    reference.backendKind = SurfaceMapBackendKind::LegacyOctreeTsdf;
    reference.status = TrackingStatusCode::Ok;
    reference.reference.source = ReferenceSource::TsdfRaycast;
    if (options_.useRaycastReferenceMapQuality) {
        reference.reference.referenceView = &impl_->raycastReferenceMap;
        reference.reference.surfaceMap = &impl_->raycastReferenceMap;
    }
    reference.reference.supportsLargeUpdateRecovery = true;

    {
        ScopedBackendSeconds timer(stats_.raycastNativeFramePublishSeconds);
        impl_->raycastReferenceNativeFrame = std::move(localRaycastFrame);
    }
    reference.reference.nativeReferenceView =
        &impl_->raycastReferenceNativeFrame;
    reference.reference.nativeReferenceViewKind =
        ReferenceNativeViewKind::LegacyPointImage;
    {
        ScopedBackendSeconds timer(stats_.raycastGuideFramePublishSeconds);
        impl_->pendingRaycastReferenceGuideFrame =
            impl_->raycastReferenceNativeFrame;
        impl_->pendingRaycastReferenceGuidePose = raycastViewPose;
        impl_->pendingRaycastReferenceFrameId =
            request.frame != nullptr ? request.frame->frameId() : request.frameId;
        impl_->hasPendingRaycastReferenceGuideFrame = true;
        impl_->pendingRaycastReferenceGuidePointCount =
            stats_.raycastReferenceNativeValidPointCount;
    }

    reference.reference.orderedReferenceFrame = nullptr;
    reference.reference.orderedReferencePose = raycastViewPose;
    reference.reference.orderedReferencePoseValid = true;
    return TrackingResult<SurfaceMapReferenceResult>::success(reference);
}

TrackingResult<SurfaceMapMeshResult> LegacyOctreeTsdfBackend::extractMesh()
{
    SurfaceMapMeshResult mesh;
    mesh.backendKind = SurfaceMapBackendKind::LegacyOctreeTsdf;
    mesh.status = TrackingStatusCode::InvalidInput;
    mesh.integratedFrameCount = stats_.integratedFrameCount;

    if (!stats_.initialized || impl_ == nullptr || impl_->volume == nullptr || impl_->volume->_pFusion == nullptr) {
        auto failure = TrackingResult<SurfaceMapMeshResult>::failure(TrackingStatusCode::InvalidInput,
                                                                     name(),
                                                                     "legacy TSDF backend has no initialized volume");
        failure.value = std::move(mesh);
        return failure;
    }

    auto legacyMesh = impl_->marchingCubes.GetShowDataFullOctreeMesh(
        impl_->volume->_pFusion->get_fusion_tree());
    mesh.vertices = std::move(std::get<0>(legacyMesh));
    mesh.colors = std::move(std::get<1>(legacyMesh));
    mesh.normals = std::move(std::get<2>(legacyMesh));
    mesh.faces = std::move(std::get<3>(legacyMesh));
    mesh.status = TrackingStatusCode::Ok;
    stats_.meshVertexCount = mesh.vertices.size();
    stats_.meshFaceCount = mesh.faces.size();

    return TrackingResult<SurfaceMapMeshResult>::success(std::move(mesh));
}

void LegacyOctreeTsdfBackend::enableRealtimeChunkCapture() noexcept
{
    impl_->captureRealtimeChunkChanges = true;
}

void LegacyOctreeTsdfBackend::collectRealtimeChunkChanges()
{
    if (!impl_->captureRealtimeChunkChanges) return;
    for (auto* node : impl_->changedMiddleNodes) {
        if (node == nullptr) continue;
        impl_->dirtyMiddleNodes.insert(node);
        node->reset_update();
    }
}

SurfaceMeshChunks LegacyOctreeTsdfBackend::extractRealtimeChunks(bool fullSnapshot)
{
    if (!impl_ || !impl_->captureRealtimeChunkChanges || !impl_->volume) return {};
    auto& tree = impl_->volume->_pFusion->get_fusion_tree();
    auto& leaves = tree.get_leaf().leaf;
    const int side = 1 << tree.get_leaf_depth();
    const int count = side * side * side;
    auto affected = impl_->dirtyMiddleNodes;
    for (const auto* node : impl_->dirtyMiddleNodes) {
        if (node->index < 0) continue;
        const int end = std::min(node->index + count, static_cast<int>(leaves.size()));
        for (int i = node->index; i < end; ++i) {
            const Eigen::Vector3i coord = leaves.get_LeafNode(i).leafCoor.cast<int>();
            if (coord.minCoeff() < 0) continue;
            const Eigen::Vector3i base = (coord / side) * side;
            // MC samples the corner at +1. A voxel on a lower block
            // boundary can also change a cell anchored in a neighbor.
            for (int mask = 1; mask < 8; ++mask) {
                const Eigen::Vector3i adjacent = base - Eigen::Vector3i(
                    mask & 1, (mask >> 1) & 1, (mask >> 2) & 1);
                MiddleTree::middleTreeNode* neighbor = nullptr;
                if (adjacent.minCoeff() >= 0 &&
                    tree.get_node_and_midtree_without_create_parallel(adjacent, &neighbor) && neighbor) {
                    affected.insert(neighbor);
                }
            }
            break;
        }
    }
    tbb::concurrent_vector<MiddleTree::middleTreeNode*> changed(affected.begin(), affected.end());
    if (!changed.empty()) {
        impl_->marchingCubes.GetShowDataChunkColorMesh(tree, changed, false, true);
    }
    impl_->dirtyMiddleNodes.clear();
    RealtimeMarchingCubes<LeafTSDFTeeth>::MeshForParall assembler(&impl_->marchingCubes);
    return assembler.GetChunkColorMesh(true, fullSnapshot, true);
}

void LegacyOctreeTsdfBackend::setLegacyHandle(void* legacyHandle) noexcept
{
    legacyHandle_ = legacyHandle;
}

void* LegacyOctreeTsdfBackend::legacyHandle() const noexcept
{
    if (legacyHandle_ != nullptr) {
        return legacyHandle_;
    }
    return stats_.initialized && impl_ != nullptr ? impl_->volume.get() : nullptr;
}

const LegacyOctreeTsdfBackendStats& LegacyOctreeTsdfBackend::stats() const noexcept
{
    return stats_;
}

} // namespace aidite::slam::tracking_v3
