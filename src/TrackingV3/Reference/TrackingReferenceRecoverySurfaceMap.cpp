#include "TrackingV3/Reference/TrackingReferenceRecoverySurfaceMap.h"

#include <utility>

namespace aidite::slam::tracking_v3 {

namespace {

SurfaceMapBackendKind toSurfaceMapBackendKind(
    TrackingReferenceMapBackendKind kind) noexcept
{
    switch (kind) {
    case TrackingReferenceMapBackendKind::CudaResidentTsdf:
        return SurfaceMapBackendKind::CudaTsdf;
    case TrackingReferenceMapBackendKind::CpuLegacyAdapter:
    default:
        return SurfaceMapBackendKind::LegacyOctreeTsdf;
    }
}

} // namespace

TrackingReferenceRecoverySurfaceMap::TrackingReferenceRecoverySurfaceMap(
    TrackingReferenceMapService& service) noexcept
    : service_(service)
{
}

SurfaceMapBackendKind
TrackingReferenceRecoverySurfaceMap::backendKind() const noexcept
{
    return toSurfaceMapBackendKind(service_.backendKind());
}

const char* TrackingReferenceRecoverySurfaceMap::name() const noexcept
{
    return "TrackingReferenceRecoverySurfaceMap";
}

TrackingResult<SurfaceMapUpdateResult>
TrackingReferenceRecoverySurfaceMap::integrate(
    const SurfaceMapIntegrationRequest& request)
{
    TrackingReferenceUpdateRequest updateRequest;
    updateRequest.mapRequest = request;
    updateRequest.poseAccepted = request.poseValid;
    updateRequest.fusionEligible = true;
    updateRequest.needsReferenceNow = true;
    updateRequest.finalMeshOnly = false;
    return service_.updateAcceptedFrame(updateRequest);
}

TrackingResult<SurfaceMapReferenceResult>
TrackingReferenceRecoverySurfaceMap::buildReference(
    const SurfaceMapReferenceRequest& request)
{
    auto reference = service_.acquireReference(request);
    if (!reference) {
        auto failure = TrackingResult<SurfaceMapReferenceResult>::failure(
            reference.code,
            name(),
            reference.error.reason,
            reference.error.legacyCode);
        failure.value.backendKind = backendKind();
        failure.value.status = reference.code;
        failure.value.reference = std::move(reference.value);
        return failure;
    }

    SurfaceMapReferenceResult result;
    result.backendKind = backendKind();
    result.status = TrackingStatusCode::Ok;
    result.reference = std::move(reference.value);
    return TrackingResult<SurfaceMapReferenceResult>::success(
        std::move(result));
}

TrackingResult<SurfaceMapMeshResult>
TrackingReferenceRecoverySurfaceMap::extractMesh()
{
    return service_.extractFinalMesh();
}

} // namespace aidite::slam::tracking_v3
