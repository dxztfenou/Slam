#include "TrackingV3/Reference/TrackingReferenceSurfaceMapService.h"

#include "TrackingV3/Reference/TrackingResidentMapBackend.h"

#include <algorithm>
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

SurfaceMapIntegrationAttribution trackingReferenceAttribution(
    const SurfaceMapIntegrationRequest& request,
    const FusionEligibilityDecision& eligibility,
    int trackingMapIntegratedFrameCount,
    int bootstrapFrameCount) noexcept
{
    if (eligibility.eligible) {
        return SurfaceMapIntegrationAttribution::TrackingReferenceFusionAligned;
    }
    if (eligibility.reason == FusionEligibilityReason::RoutineFusionCadence) {
        return SurfaceMapIntegrationAttribution::TrackingReferenceRoutineCadence;
    }
    if (eligibility.reason == FusionEligibilityReason::LowOverlap &&
        request.referenceSource == ReferenceSource::TsdfRaycast) {
        return SurfaceMapIntegrationAttribution::TrackingReferenceLowOverlap;
    }
    if (trackingMapIntegratedFrameCount < bootstrapFrameCount) {
        return SurfaceMapIntegrationAttribution::TrackingReferenceBootstrap;
    }
    return SurfaceMapIntegrationAttribution::TrackingReferenceOther;
}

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

TrackingReferenceSurfaceMapService::TrackingReferenceSurfaceMapService(
    PointCloudSurfaceMap& pointMap,
    SurfaceMap& trackingMap,
    FusionEligibilityOptions eligibilityOptions,
    TrackingReferenceSurfaceMapServiceOptions options,
    TrackingResidentMapBackend* residentMapBackend,
    SurfaceMap* nativeReferenceMap)
    : pointMap_(pointMap)
    , trackingMap_(trackingMap)
    , nativeReferenceMap_(nativeReferenceMap)
    , fusionEligibility_(eligibilityOptions)
    , options_(options)
    , residentMapBackend_(residentMapBackend)
{
    stats_.backendKind =
        residentMapBackend_ != nullptr && options_.preferResidentCudaReference
            ? residentMapBackend_->backendKind()
            : TrackingReferenceMapBackendKind::CpuLegacyAdapter;
}

TrackingReferenceMapBackendKind
TrackingReferenceSurfaceMapService::backendKind() const noexcept
{
    return stats_.backendKind;
}

const char* TrackingReferenceSurfaceMapService::name() const noexcept
{
    return "TrackingReferenceSurfaceMapService";
}

TrackingResult<SurfaceMapUpdateResult>
TrackingReferenceSurfaceMapService::makeSkippedUpdate(
    const SurfaceMapIntegrationRequest& request,
    SurfaceMapBackendKind backendKind) const
{
    SurfaceMapUpdateResult update;
    update.backendKind = backendKind;
    update.frameId = request.frame != nullptr ? request.frame->frameId() : -1;
    update.status = TrackingStatusCode::Ok;
    update.integrated = false;
    update.integratedPointCount = 0;
    return TrackingResult<SurfaceMapUpdateResult>::success(std::move(update));
}

TrackingResult<SurfaceMapUpdateResult>
TrackingReferenceSurfaceMapService::updateAcceptedFrame(
    const TrackingReferenceUpdateRequest& request)
{
    ++stats_.updateAcceptedFrameCount;
    ++stats_.trackingReferenceOnlyUpdateCount;
    ScopedServiceSeconds timer(stats_.updateAcceptedFrameSeconds);

    const SurfaceMapIntegrationRequest& mapRequest = request.mapRequest;
    if (mapRequest.frame == nullptr || !mapRequest.poseValid) {
        return makeSkippedUpdate(mapRequest, trackingMap_.backendKind());
    }

    const FusionEligibilityDecision eligibility =
        fusionEligibility_.decide(mapRequest);
    const bool gateFusionMapIntegration =
        fusionEligibility_.options().gateFusionMapIntegration;
    const bool bypassGateForInsufficientPoints =
        !eligibility.eligible &&
        fusionEligibility_.options().bypassFusionMapGateForInsufficientPoints &&
        eligibility.reason == FusionEligibilityReason::InsufficientPoints;
    const bool bypassFusionMapGate =
        !eligibility.eligible &&
        (!gateFusionMapIntegration || bypassGateForInsufficientPoints);
    const bool trackingEligible = eligibility.eligible || bypassFusionMapGate;
    if (residentMapBackend_ != nullptr &&
        options_.preferResidentCudaReference &&
        residentMapBackend_->support().acceptedFrameIntegration) {
        auto residentUpdate =
            residentMapBackend_->integrateAcceptedFrame(mapRequest);
        if (!residentUpdate) {
            return residentUpdate;
        }
    }

    const bool shouldUpdatePointMap =
        options_.updatePointMapInHotPath &&
        (!options_.pointMapUpdateFollowsTrackingMap || trackingEligible);
    if (shouldUpdatePointMap) {
        ++stats_.pointMapUpdateAttemptCount;
        auto pointMapUpdate = [&]() {
            ScopedServiceSeconds pointMapTimer(stats_.pointMapUpdateSeconds);
            return pointMap_.integrate(mapRequest);
        }();
        if (!pointMapUpdate) {
            return pointMapUpdate;
        }
        if (pointMapUpdate.value.integrated) {
            ++stats_.pointMapUpdateSuccessCount;
        }
    } else {
        ++stats_.pointMapUpdateSkippedCount;
    }

    if (!trackingEligible) {
        ++stats_.trackingMapUpdateSkippedCount;
        return makeSkippedUpdate(mapRequest, trackingMap_.backendKind());
    }

    const bool residentCudaPrimaryReference =
        residentMapBackend_ != nullptr &&
        options_.preferResidentCudaReference &&
        options_.allowResidentCudaReferenceAsPrimaryTsdf &&
        residentMapBackend_->support().trackingReferenceQuery;
    const bool shouldUpdateTrackingMap =
        options_.updateTrackingMapInHotPath && !residentCudaPrimaryReference;
    if (!shouldUpdateTrackingMap) {
        ++stats_.trackingMapUpdateSkippedCount;
        return makeSkippedUpdate(mapRequest, trackingMap_.backendKind());
    }

    SurfaceMapIntegrationRequest trackingRequest = mapRequest;
    trackingRequest.integrationMode = SurfaceMapIntegrationMode::Full;
    trackingRequest.attribution = trackingReferenceAttribution(
        mapRequest,
        eligibility,
        trackingMapIntegratedFrameCount_,
        std::max(options_.bootstrapFrameCount, 1));
    ++stats_.trackingMapUpdateAttemptCount;
    auto trackingUpdate = [&]() {
        ScopedServiceSeconds trackingTimer(stats_.trackingMapUpdateSeconds);
        return trackingMap_.integrate(trackingRequest);
    }();
    if (!trackingUpdate) {
        return trackingUpdate;
    }
    if (trackingUpdate.value.integrated) {
        ++stats_.trackingMapUpdateSuccessCount;
        ++trackingMapIntegratedFrameCount_;
        fusionEligibility_.recordIntegrated(mapRequest);
    }

    return trackingUpdate;
}

TrackingResult<ReferenceResult>
TrackingReferenceSurfaceMapService::tryAcquireResidentReference(
    const SurfaceMapReferenceRequest& request)
{
    ScopedServiceSeconds timer(stats_.residentReferenceSeconds);

    if (request.requireNativeLegacyReference ||
        residentMapBackend_ == nullptr ||
        !options_.preferResidentCudaReference ||
        !options_.allowResidentCudaReferenceAsPrimaryTsdf ||
        !residentMapBackend_->support().trackingReferenceQuery ||
        request.referenceSource != ReferenceSource::TsdfRaycast) {
        ++stats_.residentReferenceFallbackCount;
        auto failure = TrackingResult<ReferenceResult>::failure(
            TrackingStatusCode::DeviceUnavailable,
            name(),
            "resident CUDA reference is not configured as the primary TSDF reference");
        failure.value.frameId = request.frameId;
        return failure;
    }
    ++stats_.residentReferenceAttemptCount;

    auto residentReference =
        residentMapBackend_->acquireReference(request);
    if (!residentReference) {
        ++stats_.residentReferenceFallbackCount;
        return residentReference;
    }

    ++stats_.residentReferenceSuccessCount;
    stats_.residentReferenceValidCount =
        residentReference.value.quality.validCount;
    return residentReference;
}

TrackingResult<ReferenceResult>
TrackingReferenceSurfaceMapService::acquireReference(
    const SurfaceMapReferenceRequest& request)
{
    ++stats_.acquireReferenceCount;
    ScopedServiceSeconds timer(stats_.acquireReferenceSeconds);

    if (!request.requireNativeLegacyReference &&
        residentMapBackend_ != nullptr &&
        options_.preferResidentCudaReference &&
        options_.allowResidentCudaReferenceAsPrimaryTsdf &&
        residentMapBackend_->support().trackingReferenceQuery &&
        request.referenceSource == ReferenceSource::TsdfRaycast) {
        auto residentReference = tryAcquireResidentReference(request);
        if (residentReference) {
            return residentReference;
        }
    }

    SurfaceMap* referenceMap = &trackingMap_;
    bool usedDedicatedNativeReferenceMap = false;
    if (request.requireNativeLegacyReference && nativeReferenceMap_ != nullptr) {
        referenceMap = nativeReferenceMap_;
        usedDedicatedNativeReferenceMap = true;
    }

    auto trackingReference = [&]() {
        ScopedServiceSeconds trackingReferenceTimer(
            stats_.trackingReferenceAcquireSeconds);
        return referenceMap->buildReference(request);
    }();
    if (!trackingReference && usedDedicatedNativeReferenceMap) {
        trackingReference = [&]() {
            ScopedServiceSeconds trackingReferenceTimer(
                stats_.trackingReferenceAcquireSeconds);
            return trackingMap_.buildReference(request);
        }();
    }
    if (trackingReference) {
        ++stats_.trackingReferenceAcquireSuccessCount;
        return TrackingResult<ReferenceResult>::success(
            std::move(trackingReference.value.reference));
    }

    if (!options_.allowPointMapReferenceFallback) {
        if (trackingReference.code == TrackingStatusCode::InvalidInput) {
            ++stats_.bootstrapReferenceAcquireCount;
            return TrackingResult<ReferenceResult>::success(
                makeBootstrapReference(pointMap_, request));
        }
        auto failure = TrackingResult<ReferenceResult>::failure(
            trackingReference.code,
            name(),
            trackingReference.error.reason,
            trackingReference.error.legacyCode);
        failure.value = std::move(trackingReference.value.reference);
        return failure;
    }

    auto pointMapReference = [&]() {
        ScopedServiceSeconds pointMapFallbackTimer(
            stats_.pointMapFallbackAcquireSeconds);
        return pointMap_.buildReference(request);
    }();
    if (pointMapReference) {
        ++stats_.pointMapFallbackAcquireSuccessCount;
        ReferenceResult fallback = std::move(pointMapReference.value.reference);
        fallback.source = ReferenceSource::ProjectiveMapAssociation;
        fallback.provenance.requestedSource = request.referenceSource;
        fallback.provenance.selectionKind = ReferenceSelectionKind::Fallback;
        return TrackingResult<ReferenceResult>::success(std::move(fallback));
    }

    if (trackingReference.code == TrackingStatusCode::InvalidInput ||
        pointMapReference.code == TrackingStatusCode::InvalidInput) {
        ++stats_.bootstrapReferenceAcquireCount;
        return TrackingResult<ReferenceResult>::success(
            makeBootstrapReference(pointMap_, request));
    }

    auto failure = TrackingResult<ReferenceResult>::failure(
        trackingReference.code,
        name(),
        trackingReference.error.reason,
        trackingReference.error.legacyCode);
    failure.value = std::move(trackingReference.value.reference);
    return failure;
}

const TrackingReferenceServiceStats&
TrackingReferenceSurfaceMapService::stats() const noexcept
{
    return stats_;
}

const FusionEligibilitySummary&
TrackingReferenceSurfaceMapService::fusionEligibilitySummary() const noexcept
{
    return fusionEligibility_.summary();
}

} // namespace aidite::slam::tracking_v3
