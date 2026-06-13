#pragma once

#include "TrackingV3/Map/SurfaceMap.h"

#include <Eigen/Core>

#include <cstddef>
#include <memory>

namespace aidite::slam::tracking_v3 {

namespace legacy_octree_tsdf_backend_detail {

bool isRaycastReferenceCoordinateValid(const Eigen::Vector3f& point) noexcept;
bool isRaycastReferenceParticlePointValid(
    const Eigen::Vector3f& point,
    const Eigen::Vector3f& normal) noexcept;
Eigen::Vector3f normalizedRaycastReferenceNormalOrFallback(
    const Eigen::Vector3f& normal) noexcept;
bool legacyProjectGuidPixelIndex(const Eigen::Vector2f& projectedPixel,
                                 int width,
                                 int height,
                                 int& pixelIndex) noexcept;

} // namespace legacy_octree_tsdf_backend_detail

struct LegacyOctreeTsdfBackendOptions {
    int treeDepth = 13;
    float pointDisMm = 0.2F;
    int codeNum = 1;
    int sampleX = 1;
    int sampleY = 1;
    SurfaceCameraModel fallbackCamera{};
    Eigen::Vector2f leftUpCoor = Eigen::Vector2f(-0.5F, -0.5F);
    bool enableDepthRangeFilter = false;
    float minDepthMm = 0.0F;
    float maxDepthMm = 0.0F;
    bool enableFrameConsistencyFilter = true;
    int consistencyQueueSize = 9;
    float consistencyCorrDistanceMm = 3.0F;
    float consistencyDeleteDistanceMm = 0.3F;
    int spaceContributionThreshold = 300;
    int raycastNormalRange = 3;
    float raycastNormalDistanceMm = 1.4F;
    float raycastGuideDistanceVoxels = 3.5F;
    int minRaycastReferenceValidCount = 1;
};

struct LegacyOctreeTsdfBackendStats {
    bool initialized = false;
    int integratedFrameCount = 0;
    std::size_t attemptedPointCount = 0;
    std::size_t acceptedInputPointCount = 0;
    std::size_t depthRangeRejectedPointCount = 0;
    int consistencyQueuedFrameCount = 0;
    int consistencyReadyFrameCount = 0;
    std::size_t consistencyVoteCount = 0;
    std::size_t consistencyRemovedPointCount = 0;
    int spaceContributionCheckedFrameCount = 0;
    int spaceContributionBelowThresholdFrameCount = 0;
    int spaceContributionMinPointCount = 0;
    int spaceContributionMaxPointCount = 0;
    std::size_t spaceContributionPointCount = 0;
    std::size_t validLeafCount = 0;
    std::size_t meshVertexCount = 0;
    std::size_t meshFaceCount = 0;
    int raycastReferenceRequestCount = 0;
    int raycastReferenceSuccessCount = 0;
    int raycastReferenceFailureCount = 0;
    int raycastReferenceGuidePointCount = 0;
    int raycastReferenceHistoryGuideCount = 0;
    int raycastReferenceLastAcceptedGuideCount = 0;
    int raycastReferenceNoGuideCount = 0;
    int raycastReferenceValidPointCount = 0;
    int raycastReferenceTemplateValidPointCount = 0;
    int raycastReferenceNativeValidPointCount = 0;
    int raycastReferenceGuideSource = 0;
    double raycastReferenceOverlap = 0.0;
};

class LegacyOctreeTsdfBackend final : public SurfaceMap {
public:
    LegacyOctreeTsdfBackend();
    explicit LegacyOctreeTsdfBackend(LegacyOctreeTsdfBackendOptions options);
    ~LegacyOctreeTsdfBackend() override;

    LegacyOctreeTsdfBackend(const LegacyOctreeTsdfBackend&) = delete;
    LegacyOctreeTsdfBackend& operator=(const LegacyOctreeTsdfBackend&) = delete;
    LegacyOctreeTsdfBackend(LegacyOctreeTsdfBackend&&) noexcept;
    LegacyOctreeTsdfBackend& operator=(LegacyOctreeTsdfBackend&&) noexcept;

    SurfaceMapBackendKind backendKind() const noexcept override;
    const char* name() const noexcept override;
    TrackingResult<SurfaceMapUpdateResult> integrate(const SurfaceMapIntegrationRequest& request) override;
    TrackingResult<SurfaceMapReferenceResult> buildReference(const SurfaceMapReferenceRequest& request) override;
    TrackingResult<SurfaceMapMeshResult> extractMesh() override;

    void setLegacyHandle(void* legacyHandle) noexcept;
    void* legacyHandle() const noexcept;
    const LegacyOctreeTsdfBackendStats& stats() const noexcept;

private:
    struct Impl;
    TrackingStatusCode ensureInitialized();

    void* legacyHandle_ = nullptr;
    LegacyOctreeTsdfBackendOptions options_{};
    LegacyOctreeTsdfBackendStats stats_{};
    std::unique_ptr<Impl> impl_;
};

} // namespace aidite::slam::tracking_v3
