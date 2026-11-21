#pragma once

#include "TrackingV3/Map/FusionEligibilityPolicy.h"
#include "TrackingV3/Map/PointCloudSurfaceMap.h"
#include "TrackingV3/Map/SurfaceMap.h"
#include "TrackingV3/Reference/TrackingReferenceDiagnostics.h"
#include "TrackingV3/Reference/TrackingReferenceMapService.h"

#include <memory>
#include <vector>

namespace aidite::slam::tracking_v3 {

class TrackingResidentMapBackend;
class TrackingReferenceOctreeWorker;

struct TrackingReferenceSurfaceMapServiceOptions {
    bool pointMapUpdateFollowsTrackingMap = true;
    bool updatePointMapInHotPath = false;
    bool allowPointMapReferenceFallback = false;
    bool preferResidentCudaReference = false;
    bool allowResidentCudaReferenceAsPrimaryTsdf = false;
    bool updateTrackingMapInHotPath = true;
    bool updateTrackingMapForFinalMesh = false;
    bool asyncTrackingReferenceOctree = false;
    int bootstrapFrameCount = 16;
};

class TrackingReferenceSurfaceMapService final
    : public TrackingReferenceMapService {
public:
    TrackingReferenceSurfaceMapService(PointCloudSurfaceMap& pointMap,
                                       SurfaceMap& trackingMap,
                                       FusionEligibilityOptions eligibilityOptions,
                                       TrackingReferenceSurfaceMapServiceOptions options = {},
                                       TrackingResidentMapBackend* residentMapBackend = nullptr,
                                       SurfaceMap* nativeReferenceMap = nullptr);
    ~TrackingReferenceSurfaceMapService() override;

    TrackingReferenceMapBackendKind backendKind() const noexcept override;
    const char* name() const noexcept override;

    TrackingResult<SurfaceMapUpdateResult> updateAcceptedFrame(
        const TrackingReferenceUpdateRequest& request) override;

    TrackingResult<ReferenceResult> acquireReference(
        const SurfaceMapReferenceRequest& request) override;

    const TrackingReferenceServiceStats& stats() const noexcept override;

    const FusionEligibilitySummary& fusionEligibilitySummary() const noexcept;
    const std::vector<TrackingFusionReferenceFrameDiagnostic>&
    referenceFrameDiagnostics() const noexcept;
    TrackingStatusCode drainTrackingMap(int timeoutMs = -1);
    void logAsyncTrackingMapTiming() const;
    bool enableRealtimeChunks(int interval, int minIntegratedFrames);
    void setMeshCallback(SurfaceMeshCallback callback);
    void flushRealtimeChunks(int frameId, const Eigen::Matrix4f& pose);
    SurfaceMeshChunks fullRealtimeChunks();
    TrackingStatusCode drainMeshCallbacks(int timeoutMs = -1);

private:
    TrackingResult<SurfaceMapUpdateResult> makeSkippedUpdate(
        const SurfaceMapIntegrationRequest& request,
        SurfaceMapBackendKind backendKind) const;
    TrackingResult<ReferenceResult> tryAcquireResidentReference(
        const SurfaceMapReferenceRequest& request);
    PointCloudSurfaceMap& pointMap_;
    SurfaceMap& trackingMap_;
    SurfaceMap* nativeReferenceMap_ = nullptr;
    FusionEligibilityPolicy fusionEligibility_;
    TrackingReferenceSurfaceMapServiceOptions options_{};
    TrackingResidentMapBackend* residentMapBackend_ = nullptr;
    TrackingReferenceServiceStats stats_{};
    std::vector<TrackingFusionReferenceFrameDiagnostic>
        referenceFrameDiagnostics_{};
    int trackingMapIntegratedFrameCount_ = 0;
    int observedAsyncApplied_ = 0;
    int observedAsyncSkipped_ = 0;
    std::unique_ptr<TrackingReferenceOctreeWorker> octreeWorker_;
};

} // namespace aidite::slam::tracking_v3
