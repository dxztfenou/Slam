#pragma once

#include "TrackingV3/Map/SurfaceMap.h"

#include <Eigen/Core>

#include <cstddef>
#include <memory>

class PointImage;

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
    bool enableRaycastReferenceMapQuality = true;
    bool enableCudaOrderedReferenceQuality = false;
    bool enableCudaTsdfIntegrationPrepass = false;
    bool enableSpaceContributionStats = true;
};

struct LegacyOctreeTsdfBackendStats {
    bool initialized = false;
    int integratedFrameCount = 0;
    int deferredFusionPreparedCount = 0;
    int deferredFusionFlushedCount = 0;
    int deferredFusionPendingCount = 0;
    std::size_t attemptedPointCount = 0;
    std::size_t acceptedInputPointCount = 0;
    std::size_t depthRangeRejectedPointCount = 0;
    int consistencyQueuedFrameCount = 0;
    int consistencyReadyFrameCount = 0;
    int consistencySkippedFrameCount = 0;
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
    int raycastGuideHistorySamePoseCount = 0;
    int raycastGuideHistoryProjectedCount = 0;
    int raycastGuideHistoryProjectionFailureCount = 0;
    int raycastGuideLastAcceptedBuildAttemptCount = 0;
    int raycastGuideLastAcceptedBuildSuccessCount = 0;
    int raycastGuideLastAcceptedProjectedCount = 0;
    int raycastGuideLastAcceptedProjectionFailureCount = 0;
    int raycastGuideForceUnguidedCount = 0;
    int raycastGuideLastSourcePointCount = 0;
    int raycastGuideLastProjectedPointCount = 0;
    std::size_t raycastGuideSourcePointCount = 0;
    std::size_t raycastGuideProjectedPointCount = 0;
    int raycastReferenceValidPointCount = 0;
    int raycastReferenceTemplateValidPointCount = 0;
    int raycastReferenceNativeValidPointCount = 0;
    int raycastReferenceGuideSource = 0;
    double raycastReferenceOverlap = 0.0;
    double integratePointImageBuildSeconds = 0.0;
    double integrateConsistencySeconds = 0.0;
    double integrateCudaConsistencyKernelSeconds = 0.0;
    double integrateCudaConsistencyTransferSeconds = 0.0;
    int integrateCudaConsistencyAttemptCount = 0;
    int integrateCudaConsistencySuccessCount = 0;
    int integrateCudaConsistencyFallbackCount = 0;
    int integrateCudaConsistencyCurrentUploadCount = 0;
    int integrateCudaConsistencyCurrentCacheHitCount = 0;
    int integrateCudaConsistencyReferenceUploadCount = 0;
    int integrateCudaConsistencyReferenceCacheHitCount = 0;
    double integrateSpaceContributionSeconds = 0.0;
    double integrateFusionSeconds = 0.0;
    double integrateFusionValidPointCollectSeconds = 0.0;
    double integrateFusionParallelSeconds = 0.0;
    double integrateFusionMeasuredTotalSeconds = 0.0;
    int integrateFusionMeasuredCallCount = 0;
    double cudaTsdfSnapshotPackSeconds = 0.0;
    double cudaTsdfSnapshotTransferSeconds = 0.0;
    double cudaTsdfSnapshotKernelSeconds = 0.0;
    int cudaTsdfSnapshotAttempts = 0;
    int cudaTsdfSnapshotSuccess = 0;
    int cudaTsdfSnapshotFallback = 0;
    int cudaTsdfSnapshotUploads = 0;
    int cudaTsdfSnapshotCacheHits = 0;
    int cudaTsdfSnapshotLastLeafCount = 0;
    int cudaTsdfSnapshotLastPositiveWeightCount = 0;
    double cudaTsdfRaycastProbePackSeconds = 0.0;
    double cudaTsdfRaycastProbeTransferSeconds = 0.0;
    double cudaTsdfRaycastProbeKernelSeconds = 0.0;
    int cudaTsdfRaycastProbeAttempts = 0;
    int cudaTsdfRaycastProbeSuccess = 0;
    int cudaTsdfRaycastProbeFallback = 0;
    int cudaTsdfRaycastProbeUploads = 0;
    int cudaTsdfRaycastProbeCacheHits = 0;
    int cudaTsdfRaycastProbeGuidePoints = 0;
    int cudaTsdfRaycastProbeSampledGuidePoints = 0;
    int cudaTsdfRaycastProbeLeafHits = 0;
    int cudaTsdfRaycastProbePositiveWeightHits = 0;
    double cudaTsdfGuidedRaycastPackSeconds = 0.0;
    double cudaTsdfGuidedRaycastTransferSeconds = 0.0;
    double cudaTsdfGuidedRaycastKernelSeconds = 0.0;
    int cudaTsdfGuidedRaycastAttempts = 0;
    int cudaTsdfGuidedRaycastSuccess = 0;
    int cudaTsdfGuidedRaycastFallback = 0;
    int cudaTsdfGuidedRaycastUploads = 0;
    int cudaTsdfGuidedRaycastCacheHits = 0;
    int cudaTsdfGuidedRaycastGuidePoints = 0;
    int cudaTsdfGuidedRaycastSampledRays = 0;
    int cudaTsdfGuidedRaycastSurfaceHits = 0;
    int cudaTsdfGuidedRaycastNormalHits = 0;
    double cudaGuideProjectionPackSeconds = 0.0;
    double cudaGuideProjectionTransferSeconds = 0.0;
    double cudaGuideProjectionKernelSeconds = 0.0;
    int cudaGuideProjectionAttempts = 0;
    int cudaGuideProjectionSuccess = 0;
    int cudaGuideProjectionFallback = 0;
    int cudaGuideProjectionSourcePoints = 0;
    int cudaGuideProjectionCandidates = 0;
    int cudaGuideProjectionApplied = 0;
    double cudaTsdfIntegrationPrepassPackSeconds = 0.0;
    double cudaTsdfIntegrationPrepassTransferSeconds = 0.0;
    double cudaTsdfIntegrationPrepassKernelSeconds = 0.0;
    int cudaTsdfIntegrationPrepassAttempts = 0;
    int cudaTsdfIntegrationPrepassSuccess = 0;
    int cudaTsdfIntegrationPrepassFallback = 0;
    int cudaTsdfIntegrationPrepassSourcePoints = 0;
    int cudaTsdfIntegrationPrepassCandidates = 0;
    double integrateGuideUpdateSeconds = 0.0;
    double integrateGuideReferenceBuildSeconds = 0.0;
    double integrateGuideProjectionSeconds = 0.0;
    int integrateGuideUpdateAttemptCount = 0;
    int integrateGuideUpdateSuccessCount = 0;
    int integrateGuideNativeReferenceCount = 0;
    int integrateGuidePendingReferenceCount = 0;
    int integrateGuideRebuiltReferenceCount = 0;
    int integrateGuideReferenceBuildFailureCount = 0;
    int integrateGuideCurrentBuildAttemptCount = 0;
    int integrateGuideCurrentBuildSuccessCount = 0;
    int integrateGuideProjectionAttemptCount = 0;
    int integrateGuideProjectionSuccessCount = 0;
    int integrateGuideProjectionFailureCount = 0;
    int integrateGuideLastSourcePointCount = 0;
    int integrateGuideLastProjectedPointCount = 0;
    std::size_t integrateGuideSourcePointCount = 0;
    std::size_t integrateGuideProjectedPointCount = 0;
    double raycastTemplateBuildSeconds = 0.0;
    double raycastGuideBuildSeconds = 0.0;
    double raycastCallSeconds = 0.0;
    double raycastSnapshotSeconds = 0.0;
    double raycastResultFramePrepareSeconds = 0.0;
    double raycastNativeFramePrepareSeconds = 0.0;
    double raycastNativeTransformSeconds = 0.0;
    double raycastNativeValidCountSeconds = 0.0;
    double raycastGeometryCacheStoreSeconds = 0.0;
    double raycastReferenceMapSeconds = 0.0;
    double raycastOrderedQualitySeconds = 0.0;
    double raycastCudaOrderedQualityKernelSeconds = 0.0;
    double raycastCudaOrderedQualityTransferSeconds = 0.0;
    int raycastCudaOrderedQualityAttemptCount = 0;
    int raycastCudaOrderedQualitySuccessCount = 0;
    int raycastCudaOrderedQualityFallbackCount = 0;
    double raycastOrderedFrameBuildSeconds = 0.0;
    double raycastNativeFramePublishSeconds = 0.0;
    double raycastGuideFramePublishSeconds = 0.0;
    int raycastReferenceMapSkippedCount = 0;
    int raycastGeometryCacheHitCount = 0;
    int raycastGeometryCacheMissCount = 0;
    double trackingReferenceFusionAlignedIntegrateSeconds = 0.0;
    double trackingReferenceRoutineCadenceIntegrateSeconds = 0.0;
    double trackingReferenceLowOverlapIntegrateSeconds = 0.0;
    double trackingReferenceBootstrapIntegrateSeconds = 0.0;
    double trackingReferenceOtherIntegrateSeconds = 0.0;
    double finalFusionIntegrateSeconds = 0.0;
    int trackingReferenceFusionAlignedIntegrateCount = 0;
    int trackingReferenceRoutineCadenceIntegrateCount = 0;
    int trackingReferenceLowOverlapIntegrateCount = 0;
    int trackingReferenceBootstrapIntegrateCount = 0;
    int trackingReferenceOtherIntegrateCount = 0;
    int finalFusionIntegrateCount = 0;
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
    TrackingResult<SurfaceMapUpdateResult> prepareDeferredFusion(const SurfaceMapIntegrationRequest& request);
    TrackingResult<SurfaceMapUpdateResult> flushDeferredFusion(
        SurfaceMapIntegrationAttribution attribution =
            SurfaceMapIntegrationAttribution::Generic);
    bool hasDeferredFusion() const noexcept;

    void setLegacyHandle(void* legacyHandle) noexcept;
    void* legacyHandle() const noexcept;
    const LegacyOctreeTsdfBackendStats& stats() const noexcept;

private:
    struct Impl;
    TrackingStatusCode ensureInitialized();
    bool updateRaycastGuideFromAcceptedReference(
        const SurfaceMapIntegrationRequest& request,
        const PointImage& currentPointImage);

    void* legacyHandle_ = nullptr;
    LegacyOctreeTsdfBackendOptions options_{};
    LegacyOctreeTsdfBackendStats stats_{};
    std::unique_ptr<Impl> impl_;
};

} // namespace aidite::slam::tracking_v3
