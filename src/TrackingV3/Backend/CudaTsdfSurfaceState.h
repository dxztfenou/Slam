#pragma once

#include "TrackingV3/TrackingResult.h"
#include "TrackingV3/Backend/CudaTsdfKernelApi.h"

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
    bool useColoredDirectReference = false;
};

struct CudaTsdfSurfaceStateIntegrationInput {
    const SurfaceFrame* frame = nullptr;
    Eigen::Matrix4f frameToMapPose = Eigen::Matrix4f::Identity();
    bool poseValid = false;
};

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
    // Borrowed device memory. Tracking queries and fusion run in sequence.
    CudaTsdfVolumeView directVolume() const noexcept;

private:
    struct Impl;

    CudaTsdfSurfaceStateOptions options_{};
    CudaTsdfSurfaceStateStats stats_{};
    std::unique_ptr<Impl> impl_;
};

} // namespace aidite::slam::tracking_v3
