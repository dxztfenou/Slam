#pragma once

#include "TrackingV3/Map/SurfaceMapTypes.h"
#include "TrackingV3/Reference/ReferenceTypes.h"
#include "TrackingV3/TrackingResult.h"

namespace aidite::slam::tracking_v3 {

enum class TrackingReferenceMapBackendKind : uint8_t {
    CpuLegacyAdapter,
    CudaResidentTsdf,
};

struct TrackingReferenceUpdateRequest {
    SurfaceMapIntegrationRequest mapRequest{};
    uint64_t commitOrdinal = 0;
    bool poseAccepted = false;
    bool fusionEligible = false;
    bool needsReferenceNow = false;
    bool finalMeshOnly = false;
};

struct TrackingReferenceServiceStats {
    TrackingReferenceMapBackendKind backendKind =
        TrackingReferenceMapBackendKind::CpuLegacyAdapter;
    int updateAcceptedFrameCount = 0;
    int trackingReferenceOnlyUpdateCount = 0;
    int pointMapUpdateAttemptCount = 0;
    int pointMapUpdateSuccessCount = 0;
    int pointMapUpdateSkippedCount = 0;
    int trackingMapUpdateAttemptCount = 0;
    int trackingMapUpdateSuccessCount = 0;
    int trackingMapUpdateSkippedCount = 0;
    int acquireReferenceCount = 0;
    int trackingReferenceAcquireSuccessCount = 0;
    int pointMapFallbackAcquireSuccessCount = 0;
    int bootstrapReferenceAcquireCount = 0;
    int residentReferenceAttemptCount = 0;
    int residentReferenceSuccessCount = 0;
    int residentReferenceFallbackCount = 0;
    int residentReferenceValidCount = 0;
    double residentReferenceSeconds = 0.0;
    double updateAcceptedFrameSeconds = 0.0;
    double residentUpdateSeconds = 0.0;
    double pointMapUpdateSeconds = 0.0;
    double trackingMapUpdateSeconds = 0.0;
    double acquireReferenceSeconds = 0.0;
    double trackingReferenceAcquireSeconds = 0.0;
    double pointMapFallbackAcquireSeconds = 0.0;
};

class TrackingReferenceMapService {
public:
    virtual ~TrackingReferenceMapService() = default;

    virtual TrackingReferenceMapBackendKind backendKind() const noexcept = 0;
    virtual const char* name() const noexcept = 0;

    virtual TrackingResult<SurfaceMapUpdateResult> updateAcceptedFrame(
        const TrackingReferenceUpdateRequest& request) = 0;

    virtual TrackingResult<ReferenceResult> acquireReference(
        const SurfaceMapReferenceRequest& request) = 0;

    virtual const TrackingReferenceServiceStats& stats() const noexcept = 0;
};

} // namespace aidite::slam::tracking_v3
