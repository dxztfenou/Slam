#include "TrackingV3/Map/LegacyOctreeTsdfBackend.h"

#include "DataStructures/PointImage.h"
#include "DataStructures/RigidMatrix.h"
#include "Fusion/FusionAttach.hpp"
#include "Fusion/Volume.h"
#include "IO/RawDataQueue.h"
#include "Octree/LeafTSDFTeeth.h"
#include "TrackingV3/Map/PointCloudSurfaceMap.h"
#include "Utils/RealtimeMarchingCubes.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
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

struct TensorPointLayout {
    std::size_t pointCount = 0;
    int channels = 0;
    int width = 0;
    int height = 0;
    bool ordered = false;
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

enum class RaycastGuideSource : uint8_t {
    None = 0,
    RaycastReferenceHistory = 1,
    LastAcceptedFrame = 2,
};

struct ProjectedGuideFrameResult {
    int guidePointCount = 0;
    RaycastGuideSource source = RaycastGuideSource::None;
};

struct OwnedOrderedSurfaceFrame {
    std::vector<float> positions{};
    std::vector<float> normals{};
    std::vector<unsigned char> validity{};
    SurfaceFrame frame{};
    int validPointCount = 0;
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
    return options.enableDepthRangeFilter &&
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
    const auto colorResult = request.frame->storage().tensor(SurfaceAttributeKey::Colors);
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

    output.pointImage.ini(width,
                          height,
                          camera,
                          std::max(options.sampleX, 1),
                          std::max(options.sampleY, 1),
                          options.leftUpCoor);
    output.pointImage.enable_vFlag();
    output.pointImage.enable_vWeight();
    output.pointImage.enable_vNormal();
    output.pointImage.enable_vColor();
    output.pointImage.set_id(request.frame->frameId());

    for (std::size_t pointIndex = 0; pointIndex < positionLayout.value.pointCount; ++pointIndex) {
        if (!validityAt(validity, positionLayout.value, pointIndex)) {
            continue;
        }

        const Eigen::Vector3f point = readFloat3(*positions.value, positionLayout.value, pointIndex);
        const Eigen::Vector3f normal = readFloat3(*normals.value, normalLayout.value, pointIndex);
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
        output.pointImage.set_vColor(pointIndex, readColor(colors, pointIndex));
        output.pointImage.set_vWeight(static_cast<int>(pointIndex), 1.0F);
        const unsigned char label = labelAt(labels, pointIndex);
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
                                                     const LegacyOctreeTsdfBackendOptions& options)
{
    FrameConsistencyFilterResult result;
    const int queueSize = std::max(options.consistencyQueueSize, 2);
    const int width = currentFrame.get_image_width();
    const int height = currentFrame.get_image_height();
    if (!options.enableFrameConsistencyFilter || width <= 0 || height <= 0) {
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

    std::vector<int> votes(static_cast<std::size_t>(currentFrame.get_vn()), 0);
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

    for (int offset = 1; offset < rawDataQueue.containSize; ++offset) {
        int referenceFrameId = currentFrameId + offset;
        if (referenceFrameId >= rawDataQueue.containSize) {
            referenceFrameId -= rawDataQueue.containSize;
        }
        if (referenceFrameId < 0 || referenceFrameId >= rawDataQueue.containSize) {
            continue;
        }

        RawDataQueue::rawData& referenceFrame = rawDataQueue.get_one_rawdata(referenceFrameId);
        const PointImage& referenceData = referenceFrame.rawFrame;
        const RigidMatrix& referencePose = referenceFrame.rawPos;
        if (thisPose.get_rotation().block<3, 1>(0, 2).dot(
                referencePose.get_rotation().block<3, 1>(0, 2)) < 0.0) {
            continue;
        }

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
    PointImage& guideFrame)
{
    ProjectedGuideFrameResult result;

    if (raycastReferenceHistoryFrame != nullptr &&
        raycastReferenceHistoryPose != nullptr) {
        if (poseAlmostEqual(*raycastReferenceHistoryPose,
                            targetFrameToMapPose)) {
            guideFrame = *raycastReferenceHistoryFrame;
            result.guidePointCount = guideFrame.count_vaildNum();
        } else {
            result.guidePointCount =
                projectGuideFrameFromSource(*raycastReferenceHistoryFrame,
                                            *raycastReferenceHistoryPose,
                                            targetFrameToMapPose,
                                            currentTemplate,
                                            guideFrame);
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
        auto lastPointImage = buildPointImage(lastFrameRequest, options, lastBuild);
        if (lastPointImage) {
            result.guidePointCount =
                projectGuideFrameFromSource(lastPointImage.value,
                                            request.lastAcceptedPose,
                                            targetFrameToMapPose,
                                            currentTemplate,
                                            guideFrame);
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
    PointImage lastRaycastReferenceGuideFrame;
    Eigen::Matrix4f lastRaycastReferenceGuidePose = Eigen::Matrix4f::Identity();
    bool hasLastRaycastReferenceGuideFrame = false;
    PointImage pendingRaycastReferenceGuideFrame;
    Eigen::Matrix4f pendingRaycastReferenceGuidePose = Eigen::Matrix4f::Identity();
    int pendingRaycastReferenceFrameId = -1;
    bool hasPendingRaycastReferenceGuideFrame = false;
    tbb::concurrent_vector<MiddleTree::middleTreeNode*> changedMiddleNodes;
    RawDataQueue rawDataQueue;
    bool rawDataQueueInitialized = false;
    Eigen::Vector2i rawDataQueueImageSize = Eigen::Vector2i::Zero();
};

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
        if (!isFailure(initStatus) &&
            request.frame != nullptr &&
            request.orderedReferenceFrame != nullptr &&
            request.orderedReferencePoseValid &&
            impl_ != nullptr) {
            BuildPointImageResult currentPointImageBuild;
            auto currentPointImage =
                buildPointImage(request, options_, currentPointImageBuild);

            SurfaceMapIntegrationRequest referencePointImageRequest;
            referencePointImageRequest.frame = request.orderedReferenceFrame;
            referencePointImageRequest.frameToMapPose =
                request.orderedReferencePose;
            referencePointImageRequest.poseValid = true;
            BuildPointImageResult referencePointImageBuild;
            auto referencePointImage =
                buildPointImage(referencePointImageRequest,
                                options_,
                                referencePointImageBuild);

            if (currentPointImage && referencePointImage) {
                PointImage projectedGuideFrame;
                const int projectedGuideCount =
                    projectGuideFrameFromSource(referencePointImage.value,
                                                request.orderedReferencePose,
                                                request.frameToMapPose,
                                                currentPointImage.value,
                                                projectedGuideFrame);
                if (projectedGuideCount > 0) {
                    impl_->lastRaycastReferenceGuideFrame =
                        projectedGuideFrame;
                    impl_->lastRaycastReferenceGuidePose =
                        request.frameToMapPose;
                    impl_->hasLastRaycastReferenceGuideFrame = true;
                    impl_->hasPendingRaycastReferenceGuideFrame = false;
                    impl_->pendingRaycastReferenceFrameId = -1;
                }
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
    auto pointImage = buildPointImage(request, options_, pointImageBuild);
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
        auto failure = TrackingResult<SurfaceMapUpdateResult>::failure(TrackingStatusCode::InvalidInput,
                                                                       name(),
                                                                       "legacy TSDF integration received no valid points");
        failure.value = update;
        return failure;
    }

    const RigidMatrix frameToMap = rigidFromEigen(request.frameToMapPose);
    auto consistencyFilter = filterInconsistentDepth(pointImage.value,
                                                    frameToMap,
                                                    impl_->rawDataQueue,
                                                    impl_->rawDataQueueInitialized,
                                                    impl_->rawDataQueueImageSize,
                                                    options_);
    ++stats_.consistencyQueuedFrameCount;
    if (consistencyFilter.ready) {
        ++stats_.consistencyReadyFrameCount;
    }
    stats_.consistencyVoteCount += consistencyFilter.voteCount;
    stats_.consistencyRemovedPointCount += consistencyFilter.removedPointCount;

    const std::size_t finalPointCount =
        static_cast<std::size_t>(std::max(pointImage.value.count_vaildNum(), 0));
    stats_.acceptedInputPointCount += finalPointCount;
    if (finalPointCount == 0U) {
        update.status = TrackingStatusCode::InvalidInput;
        auto failure = TrackingResult<SurfaceMapUpdateResult>::failure(
            TrackingStatusCode::InvalidInput,
            name(),
            "legacy TSDF integration received no valid points after frame consistency filtering");
        failure.value = update;
        return failure;
    }

    const int spaceContribution =
        impl_->volume->_pFusion->get_space_contribution(pointImage.value, frameToMap);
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

    impl_->changedMiddleNodes.clear();
    const bool fused = impl_->volume->_pFusion->fusion_one_frame_speckle_parallel_teeth(
        pointImage.value,
        frameToMap,
        impl_->changedMiddleNodes,
        true,
        nullptr);
    if (!fused) {
        update.status = TrackingStatusCode::ComputeFailed;
        auto failure = TrackingResult<SurfaceMapUpdateResult>::failure(TrackingStatusCode::ComputeFailed,
                                                                       name(),
                                                                       "legacy FusionTsdf refused the frame");
        failure.value = update;
        return failure;
    }

    bool updatedRaycastGuideFromAcceptedReference = false;
    if (request.orderedReferenceFrame != nullptr &&
        request.orderedReferencePoseValid) {
        SurfaceMapIntegrationRequest referencePointImageRequest;
        referencePointImageRequest.frame = request.orderedReferenceFrame;
        referencePointImageRequest.frameToMapPose = request.orderedReferencePose;
        referencePointImageRequest.poseValid = true;

        BuildPointImageResult referencePointImageBuild;
        auto referencePointImage =
            buildPointImage(referencePointImageRequest,
                            options_,
                            referencePointImageBuild);
        if (referencePointImage) {
            PointImage projectedGuideFrame;
            const int projectedGuideCount =
                projectGuideFrameFromSource(referencePointImage.value,
                                            request.orderedReferencePose,
                                            request.frameToMapPose,
                                            pointImage.value,
                                            projectedGuideFrame);
            if (projectedGuideCount > 0) {
                impl_->lastRaycastReferenceGuideFrame = projectedGuideFrame;
                impl_->lastRaycastReferenceGuidePose = request.frameToMapPose;
                impl_->hasLastRaycastReferenceGuideFrame = true;
                impl_->hasPendingRaycastReferenceGuideFrame = false;
                impl_->pendingRaycastReferenceFrameId = -1;
                updatedRaycastGuideFromAcceptedReference = true;
            }
        }
    }

    if (impl_->hasPendingRaycastReferenceGuideFrame &&
        !updatedRaycastGuideFromAcceptedReference &&
        impl_->pendingRaycastReferenceFrameId == update.frameId) {
        impl_->lastRaycastReferenceGuideFrame =
            impl_->pendingRaycastReferenceGuideFrame;
        impl_->lastRaycastReferenceGuidePose =
            impl_->pendingRaycastReferenceGuidePose;
        impl_->hasLastRaycastReferenceGuideFrame = true;
        impl_->hasPendingRaycastReferenceGuideFrame = false;
        impl_->pendingRaycastReferenceFrameId = -1;
    }

    ++stats_.integratedFrameCount;
    stats_.validLeafCount = static_cast<std::size_t>(impl_->volume->_pFusion->get_vaild_leaf_num());

    update.status = TrackingStatusCode::Ok;
    update.integrated = true;
    update.integratedPointCount = finalPointCount;
    update.totalPointCount = stats_.validLeafCount;
    return TrackingResult<SurfaceMapUpdateResult>::success(update);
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

    SurfaceMapIntegrationRequest raycastTemplateRequest;
    if (request.lastAcceptedFrame != nullptr && request.lastAcceptedPoseValid) {
        raycastTemplateRequest.frame = request.lastAcceptedFrame;
        raycastTemplateRequest.frameToMapPose = request.lastAcceptedPose;
    } else {
        raycastTemplateRequest.frame = request.frame;
        raycastTemplateRequest.frameToMapPose = request.predictedPose;
    }
    raycastTemplateRequest.poseValid = true;

    BuildPointImageResult raycastTemplateBuild;
    auto raycastTemplatePointImage =
        buildPointImage(raycastTemplateRequest, options_, raycastTemplateBuild);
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
    const ProjectedGuideFrameResult guideProjection =
        populateProjectedGuideFrame(request,
                                    options_,
                                    raycastViewPose,
                                    raycastTemplatePointImage.value,
                                    historyGuideFrame,
                                    historyGuidePose,
                                    guideFrame);
    stats_.raycastReferenceGuidePointCount = guideProjection.guidePointCount;
    stats_.raycastReferenceGuideSource =
        static_cast<int>(guideProjection.source);
    if (guideProjection.source == RaycastGuideSource::RaycastReferenceHistory) {
        ++stats_.raycastReferenceHistoryGuideCount;
    } else if (guideProjection.source == RaycastGuideSource::LastAcceptedFrame) {
        ++stats_.raycastReferenceLastAcceptedGuideCount;
    } else {
        ++stats_.raycastReferenceNoGuideCount;
    }

    PointImage resultFrame = raycastTemplatePointImage.value;
    resultFrame.setZero();
    const bool useGuide = guideProjection.guidePointCount > 0;
    const RigidMatrix viewPose = rigidFromEigen(raycastViewPose);
    const RetVal raycastResult = impl_->fusionAttach.raycast_teeth(
        impl_->volume->_pFusion->get_fusion_tree(),
        guideFrame,
        viewPose,
        resultFrame,
        useGuide,
        raycastViewBox(options_),
        std::max(options_.raycastNormalRange, 1),
        std::max(options_.raycastNormalDistanceMm, 1.0e-3F),
        std::max(options_.raycastGuideDistanceVoxels, 1.0F),
        false,
        false);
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

    auto snapshot = snapshotFromRaycastFrame(resultFrame, stats_.integratedFrameCount);
    stats_.raycastReferenceValidPointCount = static_cast<int>(snapshot.vertices.size());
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

    impl_->raycastReferenceMap.replaceWithSnapshot(std::move(snapshot));
    impl_->raycastReferenceMap.setSpatialIndexVoxelSizeMm(std::max(options_.pointDisMm * 4.0F, 0.5F));
    impl_->raycastReferenceMap.setSpatialIndexMaxPointCount(60000);

    SurfaceMapReferenceRequest pointMapRequest = request;
    pointMapRequest.referenceSource = ReferenceSource::TsdfRaycast;
    auto raycastReference = impl_->raycastReferenceMap.buildReference(pointMapRequest);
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
    reference.reference.referenceView = &impl_->raycastReferenceMap;
    reference.reference.surfaceMap = &impl_->raycastReferenceMap;
    reference.reference.supportsLargeUpdateRecovery = true;

    PointImage localRaycastFrame = resultFrame;
    localRaycastFrame.to_ori_coor();
    impl_->raycastReferenceNativeFrame = localRaycastFrame;
    stats_.raycastReferenceNativeValidPointCount =
        std::max(localRaycastFrame.count_vaildNum(), 0);
    reference.reference.nativeReferenceView =
        &impl_->raycastReferenceNativeFrame;
    reference.reference.nativeReferenceViewKind =
        ReferenceNativeViewKind::LegacyPointImage;
    impl_->pendingRaycastReferenceGuideFrame = localRaycastFrame;
    impl_->pendingRaycastReferenceGuidePose = raycastViewPose;
    impl_->pendingRaycastReferenceFrameId =
        request.frame != nullptr ? request.frame->frameId() : request.frameId;
    impl_->hasPendingRaycastReferenceGuideFrame = true;

    (void)populateOrderedSurfaceFrameFromRaycast(localRaycastFrame,
                                                request.frameId,
                                                impl_->raycastReferenceFrame);
    reference.reference.orderedReferenceFrame =
        &impl_->raycastReferenceFrame.frame;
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
