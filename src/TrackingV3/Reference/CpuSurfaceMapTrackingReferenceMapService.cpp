#include "TrackingV3/Reference/CpuSurfaceMapTrackingReferenceMapService.h"

#include "TrackingV3/Map/TrackingFusionSurfaceMap.h"

#include <chrono>
#include <utility>

namespace aidite::slam::tracking_v3 {

namespace {

class ScopedServiceSeconds {
public:
    explicit ScopedServiceSeconds(double& target) noexcept
        : target_(target)
        , start_(std::chrono::steady_clock::now())
    {
    }

    ~ScopedServiceSeconds()
    {
        target_ +=
            std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                          start_)
                .count();
    }

private:
    double& target_;
    std::chrono::steady_clock::time_point start_;
};

ReferenceResult makeBootstrapReference(const SurfaceMap& surfaceMap,
                                       const SurfaceMapReferenceRequest& request)
{
    ReferenceResult bootstrapReference;
    bootstrapReference.frameId = request.frameId;
    bootstrapReference.source = ReferenceSource::Cached;
    bootstrapReference.referenceView = &surfaceMap;
    bootstrapReference.surfaceMap = &surfaceMap;
    bootstrapReference.quality.validCount = 0;
    bootstrapReference.quality.overlap = 1.0;
    return bootstrapReference;
}

} // namespace

CpuSurfaceMapTrackingReferenceMapService::
    CpuSurfaceMapTrackingReferenceMapService(SurfaceMap& surfaceMap)
    : surfaceMap_(surfaceMap)
{
    stats_.backendKind = TrackingReferenceMapBackendKind::CpuLegacyAdapter;
}

TrackingReferenceMapBackendKind
CpuSurfaceMapTrackingReferenceMapService::backendKind() const noexcept
{
    return TrackingReferenceMapBackendKind::CpuLegacyAdapter;
}

const char* CpuSurfaceMapTrackingReferenceMapService::name() const noexcept
{
    return "CpuSurfaceMapTrackingReferenceMapService";
}

TrackingResult<SurfaceMapUpdateResult>
CpuSurfaceMapTrackingReferenceMapService::updateAcceptedFrame(
    const TrackingReferenceUpdateRequest& request)
{
    ++stats_.updateAcceptedFrameCount;
    ScopedServiceSeconds timer(stats_.updateAcceptedFrameSeconds);
    auto* trackingFusionMap =
        dynamic_cast<TrackingFusionSurfaceMap*>(&surfaceMap_);
    if (trackingFusionMap != nullptr &&
        trackingFusionMap->canUseTrackingReferenceMapForFinalMesh()) {
        ++stats_.trackingReferenceOnlyUpdateCount;
        return trackingFusionMap->updateTrackingReferenceOnly(
            request.mapRequest);
    }
    ++stats_.compatibilitySurfaceMapUpdateCount;
    return surfaceMap_.integrate(request.mapRequest);
}

TrackingResult<ReferenceResult>
CpuSurfaceMapTrackingReferenceMapService::acquireReference(
    const SurfaceMapReferenceRequest& request)
{
    ++stats_.acquireReferenceCount;
    ScopedServiceSeconds timer(stats_.acquireReferenceSeconds);

    auto mapReference = surfaceMap_.buildReference(request);
    if (mapReference) {
        return TrackingResult<ReferenceResult>::success(
            std::move(mapReference.value.reference));
    }

    if (mapReference.code == TrackingStatusCode::InvalidInput) {
        return TrackingResult<ReferenceResult>::success(
            makeBootstrapReference(surfaceMap_, request));
    }

    auto failure = TrackingResult<ReferenceResult>::failure(
        mapReference.code,
        name(),
        mapReference.error.reason,
        mapReference.error.legacyCode);
    failure.value = std::move(mapReference.value.reference);
    return failure;
}

TrackingResult<SurfaceMapMeshResult>
CpuSurfaceMapTrackingReferenceMapService::extractFinalMesh()
{
    ++stats_.extractFinalMeshCount;
    ScopedServiceSeconds timer(stats_.extractFinalMeshSeconds);
    return surfaceMap_.extractMesh();
}

const TrackingReferenceServiceStats&
CpuSurfaceMapTrackingReferenceMapService::stats() const noexcept
{
    return stats_;
}

} // namespace aidite::slam::tracking_v3
