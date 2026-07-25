#pragma once

#include "TrackingV3/TrackingResult.h"
#include "TrackingV3/TrackingStatusCode.h"

#include <Eigen/Core>

#include <cstddef>
#include <memory>

namespace aidite::slam::tracking_v3 {

class SurfaceFrame;

struct CudaTsdfGuidedRaycastReferenceRequest {
    int frameId = -1;
    const SurfaceFrame* guideFrame = nullptr;
    Eigen::Matrix4f raycastViewPose = Eigen::Matrix4f::Identity();
    bool raycastViewPoseValid = false;
    bool forceUnguidedRaycast = false;
};

struct CudaTsdfGuidedRaycastReferenceResult {
    int frameId = -1;
    TrackingStatusCode status = TrackingStatusCode::NotImplemented;
    const SurfaceFrame* orderedReferenceFrame = nullptr;
    Eigen::Matrix4f orderedReferencePose = Eigen::Matrix4f::Identity();
    bool orderedReferencePoseValid = false;
    std::size_t orderedReferencePointCount = 0U;
    std::size_t validReferencePointCount = 0U;
    double overlap = 0.0;
};

struct CudaTsdfSurfaceStateOptions {
    bool useCudaTsdfSurfaceState = false;
    bool useResidentReferenceOutput = false;
    bool allowResidentReferenceAsPrimaryTsdf = false;
    bool useOccupancyFirstHitRaycast = false;
    int requestedDevice = 0;
    float voxelSizeMm = 0.2F;
    float truncationDistanceMm = 1.0F;
    int gridDimX = 0;
    int gridDimY = 0;
    int gridDimZ = 0;
    int minResidentReferenceValidCount = 4096;
    int residentReferenceSubsample = 1;
};

struct CudaTsdfSurfaceStateStats {
    bool compiledWithCuda = false;
    bool available = false;
    bool allocated = false;
    int selectedDevice = -1;
    int resetCount = 0;
    int integrationAttemptCount = 0;
    int integrationSuccessCount = 0;
    int integrationFallbackCount = 0;
    bool originInitialized = false;
    float originX = 0.0F;
    float originY = 0.0F;
    float originZ = 0.0F;
    std::size_t voxelCapacity = 0U;
    std::size_t allocatedBytes = 0U;
    std::size_t residentFrameCapacity = 0U;
    std::size_t residentFrameBytes = 0U;
    std::size_t residentNormalCapacity = 0U;
    std::size_t residentNormalBytes = 0U;
    std::size_t uploadedPointCount = 0U;
    std::size_t uploadedNormalCount = 0U;
    std::size_t integratedPointCount = 0U;
    std::size_t droppedPointCount = 0U;
    std::size_t updatedVoxelCount = 0U;
    std::size_t residentFrameUploadCount = 0U;
    std::size_t residentFrameUploadReuseCount = 0U;
    std::size_t residentFramePointCount = 0U;
    bool referenceOutputSupported = false;
    bool orderedReferenceOutputSupported = false;
    bool raycastReferenceOutputSupported = false;
    bool usedForTrackingReference = false;
    int residentReferenceAttemptCount = 0;
    int residentReferenceSuccessCount = 0;
    int residentReferenceFallbackCount = 0;
    std::size_t residentReferencePointCount = 0U;
    std::size_t residentReferenceValidCount = 0U;
    double residentReferencePackSeconds = 0.0;
    double residentReferenceKernelSeconds = 0.0;
    double residentReferenceTransferSeconds = 0.0;
    double allocateSeconds = 0.0;
    double resetSeconds = 0.0;
    double integrationPackSeconds = 0.0;
    double integrationUploadSeconds = 0.0;
    double integrationKernelSeconds = 0.0;
    TrackingStatusCode status = TrackingStatusCode::DeviceUnavailable;
};

struct CudaTsdfSurfaceStateIntegrationInput {
    const SurfaceFrame* frame = nullptr;
    Eigen::Matrix4f frameToMapPose = Eigen::Matrix4f::Identity();
    bool poseValid = false;
};

struct CudaTsdfSurfaceStateDeviceInput {
    const float* positions = nullptr;
    const float* normals = nullptr;
    const unsigned char* validity = nullptr;
    std::size_t pointCount = 0U;
    std::size_t positionStrideFloats = 3U;
    std::size_t normalStrideFloats = 3U;
    void* tsdf = nullptr;
    void* weight = nullptr;
    int* integrationCounters = nullptr;
    void* residentPositions = nullptr;
    void* residentNormals = nullptr;
    void* residentValidity = nullptr;
    std::size_t residentPositionCapacityBytes = 0U;
    std::size_t residentNormalCapacityBytes = 0U;
    std::size_t residentValidityCapacityBytes = 0U;
    std::size_t voxelCapacity = 0U;
    float voxelSizeMm = 0.2F;
    float truncationDistanceMm = 1.0F;
    int gridDimX = 0;
    int gridDimY = 0;
    int gridDimZ = 0;
    float origin[3] = {0.0F, 0.0F, 0.0F};
    float frameToMap[16] = {
        1.0F, 0.0F, 0.0F, 0.0F,
        0.0F, 1.0F, 0.0F, 0.0F,
        0.0F, 0.0F, 1.0F, 0.0F,
        0.0F, 0.0F, 0.0F, 1.0F,
    };
};

struct CudaTsdfResidentReferenceDeviceInput {
    const float* guidePositions = nullptr;
    const float* guideNormals = nullptr;
    const unsigned char* guideValidity = nullptr;
    std::size_t guidePointCount = 0U;
    std::size_t guidePositionStrideFloats = 3U;
    std::size_t guideNormalStrideFloats = 3U;
    int guideWidth = 0;
    int guideHeight = 0;
    bool useOccupancyFirstHitRaycast = false;
    bool cameraValid = false;
    float fx = 0.0F;
    float fy = 0.0F;
    float cx = 0.0F;
    float cy = 0.0F;
    float minDepthMm = 0.0F;
    float maxDepthMm = 0.0F;
    const float* tsdf = nullptr;
    const float* weight = nullptr;
    std::size_t voxelCapacity = 0U;
    float voxelSizeMm = 0.2F;
    float truncationDistanceMm = 1.0F;
    int gridDimX = 0;
    int gridDimY = 0;
    int gridDimZ = 0;
    int subsample = 1;
    float origin[3] = {0.0F, 0.0F, 0.0F};
    float frameToMap[16] = {
        1.0F, 0.0F, 0.0F, 0.0F,
        0.0F, 1.0F, 0.0F, 0.0F,
        0.0F, 0.0F, 1.0F, 0.0F,
        0.0F, 0.0F, 0.0F, 1.0F,
    };
    float* outputPositions = nullptr;
    float* outputNormals = nullptr;
    unsigned char* outputValidity = nullptr;
    int* counters = nullptr;
    std::size_t outputCapacity = 0U;
};

TrackingStatusCode integrateAcceptedFrameCuda(
    CudaTsdfSurfaceStateDeviceInput& input,
    CudaTsdfSurfaceStateStats& stats) noexcept;

TrackingStatusCode buildResidentReferenceCuda(
    CudaTsdfResidentReferenceDeviceInput& input,
    CudaTsdfSurfaceStateStats& stats) noexcept;

class CudaTsdfSurfaceState final {
public:
    CudaTsdfSurfaceState();
    explicit CudaTsdfSurfaceState(CudaTsdfSurfaceStateOptions options);
    ~CudaTsdfSurfaceState();

    CudaTsdfSurfaceState(const CudaTsdfSurfaceState&) = delete;
    CudaTsdfSurfaceState& operator=(const CudaTsdfSurfaceState&) = delete;
    CudaTsdfSurfaceState(CudaTsdfSurfaceState&& other) noexcept;
    CudaTsdfSurfaceState& operator=(CudaTsdfSurfaceState&& other) noexcept;

    TrackingStatusCode ensureAllocated() noexcept;
    TrackingStatusCode reset() noexcept;
    TrackingStatusCode integrateAcceptedFrame(
        const CudaTsdfSurfaceStateIntegrationInput& input) noexcept;
    bool supportsReferenceOutput() const noexcept;
    bool supportsOrderedReferenceOutput() const noexcept;
    bool supportsRaycastReferenceOutput() const noexcept;
    TrackingResult<CudaTsdfGuidedRaycastReferenceResult> buildGuidedRaycastReference(
        const CudaTsdfGuidedRaycastReferenceRequest& request) noexcept;
    void release() noexcept;

    const CudaTsdfSurfaceStateOptions& options() const noexcept;
    const CudaTsdfSurfaceStateStats& stats() const noexcept;

private:
    struct Impl;

    CudaTsdfSurfaceStateOptions options_{};
    CudaTsdfSurfaceStateStats stats_{};
    std::unique_ptr<Impl> impl_;
};

} // namespace aidite::slam::tracking_v3
