#pragma once

#include "TrackingV3/Reference/ReferenceTypes.h"
#include "TrackingV3/Surface/SurfaceFrame.h"
#include "TrackingV3/TrackingResult.h"

#include <Eigen/Core>

#include <cstdint>
#include <cstddef>
#include <functional>
#include <map>
#include <tuple>
#include <vector>

namespace aidite::slam::tracking_v3 {

enum class SurfaceMapBackendKind : uint8_t {
    None,
    PointCloud,
    LegacyOctreeTsdf,
    Open3DVoxelBlockGrid,
    CudaTsdf,
};

enum class SurfaceMapIntegrationMode : uint8_t {
    Full,
    ReferenceOnlyProvisional,
};

enum class SurfaceMapInputRejection : uint8_t {
    None,
    NoValidPoints,
    NoConsistentPoints,
};

enum class SurfaceMapIntegrationAttribution : uint8_t {
    Generic,
    TrackingReferenceFusionAligned,
    TrackingReferenceRoutineCadence,
    TrackingReferenceLowOverlap,
    TrackingReferenceBootstrap,
    TrackingReferenceOther,
    FinalFusion,
};

struct SurfaceMapIntegrationRequest {
    const SurfaceFrame* frame = nullptr;
    Eigen::Matrix4f frameToMapPose = Eigen::Matrix4f::Identity();
    bool poseValid = false;
    SurfaceMapIntegrationMode integrationMode = SurfaceMapIntegrationMode::Full;
    SurfaceMapIntegrationAttribution attribution =
        SurfaceMapIntegrationAttribution::Generic;
    std::size_t frameValidPointCount = 0;
    std::size_t frameTotalPointCount = 0;
    double frameValidRatio = 0.0;
    MotionPriorSource priorSource = MotionPriorSource::None;
    ReferenceSource referenceSource = ReferenceSource::None;
    double alignmentResidual = 0.0;
    double alignmentOverlap = 0.0;
    int alignmentCorrespondenceCount = 0;
    int alignmentIterationCount = 0;
    double alignmentConfidence = 0.0;
    double poseUpdateTranslationMm = 0.0;
    double poseUpdateRotationRad = 0.0;
    bool alignmentLargeUpdateRecovery = false;
    bool alignmentStable = false;
    bool selectedFromGuideFrame = false;
    bool refreshReferenceGuide = true;
    bool skipFrameConsistencyFilter = false;
    const SurfaceFrame* orderedReferenceFrame = nullptr;
    Eigen::Matrix4f orderedReferencePose = Eigen::Matrix4f::Identity();
    bool orderedReferencePoseValid = false;
    const void* orderedReferenceNativeView = nullptr;
    ReferenceNativeViewKind orderedReferenceNativeViewKind =
        ReferenceNativeViewKind::None;
    bool bootstrapFrame = false;
};

struct SurfaceMapUpdateResult {
    int frameId = -1;
    SurfaceMapBackendKind backendKind = SurfaceMapBackendKind::None;
    TrackingStatusCode status = TrackingStatusCode::NotImplemented;
    bool integrated = false;
    std::size_t integratedPointCount = 0;
    std::size_t totalPointCount = 0;
    SurfaceMapInputRejection inputRejection = SurfaceMapInputRejection::None;
};

inline bool isEmptySurfaceMapInput(const TrackingResult<SurfaceMapUpdateResult>& result) noexcept
{
    return result.code == TrackingStatusCode::InvalidInput &&
        !result.value.integrated &&
        (result.value.inputRejection == SurfaceMapInputRejection::NoValidPoints ||
         result.value.inputRejection == SurfaceMapInputRejection::NoConsistentPoints);
}

struct SurfaceMapReferenceRequest {
    int frameId = -1;
    const SurfaceFrame* frame = nullptr;
    Eigen::Matrix4f predictedPose = Eigen::Matrix4f::Identity();
    bool predictedPoseValid = false;
    MotionPriorSource predictedPoseSource = MotionPriorSource::None;
    double predictedPoseConfidence = 0.0;
    Eigen::Matrix4f lastAcceptedPose = Eigen::Matrix4f::Identity();
    bool lastAcceptedPoseValid = false;
    int lastAcceptedFrameId = -1;
    const SurfaceFrame* lastAcceptedFrame = nullptr;
    ReferenceRequestAnchorSource lastAcceptedAnchorSource =
        ReferenceRequestAnchorSource::Unknown;
    int acceptedStateFrameId = -1;
    int referenceAnchorFrameId = -1;
    int committedAcceptedFrameId = -1;
    bool guideFrameAvailable = false;
    bool forceUnguidedRaycast = false;
    bool allowReferenceRescue = true;
    bool requireNativeLegacyReference = false;
    ReferenceSource referenceSource = ReferenceSource::None;
};

struct SurfaceMapReferenceResult {
    SurfaceMapBackendKind backendKind = SurfaceMapBackendKind::None;
    TrackingStatusCode status = TrackingStatusCode::NotImplemented;
    ReferenceResult reference{};
};

struct SurfaceMapMeshResult {
    SurfaceMapBackendKind backendKind = SurfaceMapBackendKind::None;
    TrackingStatusCode status = TrackingStatusCode::NotImplemented;
    int integratedFrameCount = 0;
    std::vector<Eigen::Vector3f> vertices{};
    std::vector<Eigen::Vector3f> colors{};
    std::vector<Eigen::Vector3f> normals{};
    std::vector<Eigen::Vector3i> faces{};
};

using SurfaceMeshChunk = std::tuple<std::vector<Eigen::Vector3f>,
                                    std::vector<Eigen::Vector3f>,
                                    std::vector<Eigen::Vector3f>,
                                    std::vector<Eigen::Vector3i>>;
using SurfaceMeshChunks = std::map<int, SurfaceMeshChunk>;
using SurfaceMeshCallback = std::function<void(SurfaceMeshChunks&, Eigen::Matrix4f&, int)>;

} // namespace aidite::slam::tracking_v3
