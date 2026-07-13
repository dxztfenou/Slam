#include "TrackingV3/Reference/TrackingReferenceSurfaceMapService.h"

#include "TrackingV3/Backend/CudaTsdfSurfaceState.h"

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
    SurfaceMap& finalFusionMap,
    FusionEligibilityOptions eligibilityOptions,
    TrackingReferenceSurfaceMapServiceOptions options,
    CudaTsdfSurfaceState* cudaTsdfSurfaceState,
    SurfaceMap* nativeReferenceMap)
    : pointMap_(pointMap)
    , trackingMap_(trackingMap)
    , finalFusionMap_(finalFusionMap)
    , nativeReferenceMap_(nativeReferenceMap)
    , fusionEligibility_(eligibilityOptions)
    , options_(options)
    , cudaTsdfSurfaceState_(cudaTsdfSurfaceState)
{
    stats_.backendKind =
        cudaTsdfSurfaceState_ != nullptr && options_.preferResidentCudaReference
            ? TrackingReferenceMapBackendKind::CudaResidentTsdf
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

void TrackingReferenceSurfaceMapService::retainFinalMeshJournalFrame(
    const SurfaceMapIntegrationRequest& request,
    const FusionEligibilityDecision& eligibility,
    bool trackingEligible)
{
    if (!options_.retainAcceptedFramesForFinalMesh ||
        !options_.flushAcceptedFrameJournalForFinalMesh ||
        !trackingEligible ||
        request.frame == nullptr ||
        !request.poseValid) {
        return;
    }

    auto retainedFrame = retainSurfaceFrame(*request.frame);
    if (!retainedFrame.has_value()) {
        return;
    }

    FinalMeshJournalEntry entry;
    entry.frame = std::move(retainedFrame.value());
    entry.frameToMapPose = request.frameToMapPose;
    entry.attribution = trackingReferenceAttribution(
        request,
        eligibility,
        static_cast<int>(finalMeshJournal_.size()),
        std::max(options_.bootstrapFrameCount, 1));
    entry.frameValidPointCount = request.frameValidPointCount;
    entry.frameTotalPointCount = request.frameTotalPointCount;
    entry.frameValidRatio = request.frameValidRatio;
    entry.priorSource = request.priorSource;
    entry.referenceSource = request.referenceSource;
    entry.alignmentResidual = request.alignmentResidual;
    entry.alignmentOverlap = request.alignmentOverlap;
    entry.alignmentCorrespondenceCount = request.alignmentCorrespondenceCount;
    entry.alignmentIterationCount = request.alignmentIterationCount;
    entry.alignmentConfidence = request.alignmentConfidence;
    entry.poseUpdateTranslationMm = request.poseUpdateTranslationMm;
    entry.poseUpdateRotationRad = request.poseUpdateRotationRad;
    entry.alignmentLargeUpdateRecovery = request.alignmentLargeUpdateRecovery;
    entry.alignmentStable = request.alignmentStable;
    entry.selectedFromGuideFrame = request.selectedFromGuideFrame;
    entry.skipFrameConsistencyFilter = request.skipFrameConsistencyFilter;
    entry.bootstrapFrame = request.bootstrapFrame;
    finalMeshJournal_.push_back(std::move(entry));
    stats_.finalMeshJournalFrameCount =
        static_cast<int>(finalMeshJournal_.size());
    finalMeshJournalFlushed_ =
        finalMeshJournalFlushedCount_ >= finalMeshJournal_.size();
    nativeReferenceJournalCacheInitialized_ =
        nativeReferenceJournalCacheInitialized_ &&
        nativeReferenceJournalFlushedCount_ <= finalMeshJournal_.size();
}

SurfaceMapIntegrationRequest
TrackingReferenceSurfaceMapService::makeJournalReplayRequest(
    const FinalMeshJournalEntry& entry) const
{
    SurfaceMapIntegrationRequest replayRequest;
    replayRequest.frame = &entry.frame.frame;
    replayRequest.frameToMapPose = entry.frameToMapPose;
    replayRequest.poseValid = true;
    replayRequest.integrationMode = SurfaceMapIntegrationMode::Full;
    replayRequest.attribution = entry.attribution;
    replayRequest.frameValidPointCount = entry.frameValidPointCount;
    replayRequest.frameTotalPointCount = entry.frameTotalPointCount;
    replayRequest.frameValidRatio = entry.frameValidRatio;
    replayRequest.priorSource = entry.priorSource;
    replayRequest.referenceSource = entry.referenceSource;
    replayRequest.alignmentResidual = entry.alignmentResidual;
    replayRequest.alignmentOverlap = entry.alignmentOverlap;
    replayRequest.alignmentCorrespondenceCount =
        entry.alignmentCorrespondenceCount;
    replayRequest.alignmentIterationCount = entry.alignmentIterationCount;
    replayRequest.alignmentConfidence = entry.alignmentConfidence;
    replayRequest.poseUpdateTranslationMm = entry.poseUpdateTranslationMm;
    replayRequest.poseUpdateRotationRad = entry.poseUpdateRotationRad;
    replayRequest.alignmentLargeUpdateRecovery =
        entry.alignmentLargeUpdateRecovery;
    replayRequest.alignmentStable = entry.alignmentStable;
    replayRequest.selectedFromGuideFrame = entry.selectedFromGuideFrame;
    replayRequest.skipFrameConsistencyFilter = entry.skipFrameConsistencyFilter;
    replayRequest.bootstrapFrame = entry.bootstrapFrame;
    return replayRequest;
}

TrackingResult<SurfaceMapUpdateResult>
TrackingReferenceSurfaceMapService::flushFinalMeshJournalToTrackingMap()
{
    if (!options_.flushAcceptedFrameJournalForFinalMesh) {
        ++stats_.finalMeshJournalFlushSkippedCount;
        return makeSkippedUpdate({}, trackingMap_.backendKind());
    }
    if (finalMeshJournalFlushed_ ||
        finalMeshJournalFlushedCount_ >= finalMeshJournal_.size()) {
        ++stats_.finalMeshJournalFlushSkippedCount;
        return makeSkippedUpdate({}, trackingMap_.backendKind());
    }

    ++stats_.finalMeshJournalFlushAttemptCount;
    ScopedServiceSeconds flushTimer(stats_.finalMeshJournalFlushSeconds);
    SurfaceMapUpdateResult lastUpdate;
    lastUpdate.backendKind = trackingMap_.backendKind();
    lastUpdate.status = TrackingStatusCode::Ok;
    for (std::size_t entryIndex = finalMeshJournalFlushedCount_;
         entryIndex < finalMeshJournal_.size();
         ++entryIndex) {
        const FinalMeshJournalEntry& entry = finalMeshJournal_[entryIndex];
        SurfaceMapIntegrationRequest replayRequest =
            makeJournalReplayRequest(entry);

        auto update = trackingMap_.integrate(replayRequest);
        if (!update) {
            return update;
        }
        lastUpdate = std::move(update.value);
    }

    finalMeshJournalFlushedCount_ = finalMeshJournal_.size();
    finalMeshJournalFlushed_ = true;
    ++stats_.finalMeshJournalFlushSuccessCount;
    return TrackingResult<SurfaceMapUpdateResult>::success(std::move(lastUpdate));
}

TrackingResult<SurfaceMapUpdateResult>
TrackingReferenceSurfaceMapService::flushFinalMeshJournalToNativeReferenceMap()
{
    if (nativeReferenceMap_ == nullptr) {
        ++stats_.nativeReferenceJournalReplaySkippedCount;
        return makeSkippedUpdate({}, trackingMap_.backendKind());
    }
    if (!options_.flushAcceptedFrameJournalForFinalMesh ||
        finalMeshJournal_.empty()) {
        ++stats_.nativeReferenceJournalReplaySkippedCount;
        return makeSkippedUpdate({}, nativeReferenceMap_->backendKind());
    }
    if (nativeReferenceJournalCacheInitialized_ &&
        nativeReferenceJournalFlushedCount_ >= finalMeshJournal_.size()) {
        ++stats_.nativeReferenceCacheHitCount;
        ++stats_.nativeReferenceJournalReplaySkippedCount;
        return makeSkippedUpdate({}, nativeReferenceMap_->backendKind());
    }

    const std::size_t journalSize = finalMeshJournal_.size();
    const std::size_t warmFrameCount = static_cast<std::size_t>(
        std::max(options_.nativeReferenceJournalWarmFrameCount, 1));
    const std::size_t replayStart =
        nativeReferenceJournalCacheInitialized_
            ? std::min(nativeReferenceJournalFlushedCount_, journalSize)
            : (journalSize > warmFrameCount ? journalSize - warmFrameCount
                                            : 0U);
    if (replayStart >= journalSize) {
        nativeReferenceJournalCacheInitialized_ = true;
        nativeReferenceJournalFlushedCount_ = journalSize;
        ++stats_.nativeReferenceCacheHitCount;
        ++stats_.nativeReferenceJournalReplaySkippedCount;
        return makeSkippedUpdate({}, nativeReferenceMap_->backendKind());
    }

    ++stats_.nativeReferenceJournalReplayAttemptCount;
    ScopedServiceSeconds replayTimer(
        stats_.nativeReferenceJournalReplaySeconds);
    SurfaceMapUpdateResult lastUpdate;
    lastUpdate.backendKind = nativeReferenceMap_->backendKind();
    lastUpdate.status = TrackingStatusCode::Ok;
    for (std::size_t entryIndex = replayStart;
         entryIndex < journalSize;
         ++entryIndex) {
        SurfaceMapIntegrationRequest replayRequest =
            makeJournalReplayRequest(finalMeshJournal_[entryIndex]);
        auto update = nativeReferenceMap_->integrate(replayRequest);
        if (!update) {
            return update;
        }
        lastUpdate = std::move(update.value);
        ++stats_.nativeReferenceJournalReplayFrameCount;
    }

    nativeReferenceJournalCacheInitialized_ = true;
    nativeReferenceJournalFlushedCount_ = journalSize;
    ++stats_.nativeReferenceJournalReplaySuccessCount;
    return TrackingResult<SurfaceMapUpdateResult>::success(std::move(lastUpdate));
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
    if (request.poseAccepted) {
        retainFinalMeshJournalFrame(mapRequest, eligibility, trackingEligible);
    }

    if (cudaTsdfSurfaceState_ != nullptr &&
        options_.preferResidentCudaReference) {
        CudaTsdfSurfaceStateIntegrationInput cudaInput;
        cudaInput.frame = mapRequest.frame;
        cudaInput.frameToMapPose = mapRequest.frameToMapPose;
        cudaInput.poseValid = mapRequest.poseValid;
        (void)cudaTsdfSurfaceState_->integrateAcceptedFrame(cudaInput);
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
        ++stats_.finalFusionHotPathUpdateSkippedCount;
        return makeSkippedUpdate(mapRequest, trackingMap_.backendKind());
    }

    const bool residentCudaPrimaryReference =
        cudaTsdfSurfaceState_ != nullptr &&
        options_.preferResidentCudaReference &&
        options_.allowResidentCudaReferenceAsPrimaryTsdf;
    const bool shouldUpdateTrackingMap =
        options_.updateTrackingMapInHotPath && !residentCudaPrimaryReference;
    if (!shouldUpdateTrackingMap) {
        ++stats_.trackingMapUpdateSkippedCount;
        ++stats_.finalFusionHotPathUpdateSkippedCount;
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

    if (options_.updateFinalFusionInHotPath && request.fusionEligible) {
        ++stats_.finalFusionHotPathUpdateAttemptCount;
        SurfaceMapIntegrationRequest finalFusionRequest = mapRequest;
        finalFusionRequest.integrationMode = SurfaceMapIntegrationMode::Full;
        finalFusionRequest.attribution =
            SurfaceMapIntegrationAttribution::FinalFusion;
        auto finalFusionUpdate = [&]() {
            ScopedServiceSeconds finalFusionTimer(
                stats_.finalFusionHotPathUpdateSeconds);
            return finalFusionMap_.integrate(finalFusionRequest);
        }();
        if (!finalFusionUpdate) {
            return finalFusionUpdate;
        }
        if (finalFusionUpdate.value.integrated) {
            ++stats_.finalFusionHotPathUpdateSuccessCount;
        }
    } else {
        ++stats_.finalFusionHotPathUpdateSkippedCount;
    }
    return trackingUpdate;
}

TrackingResult<ReferenceResult>
TrackingReferenceSurfaceMapService::tryAcquireResidentCudaReference(
    const SurfaceMapReferenceRequest& request)
{
    ScopedServiceSeconds timer(stats_.residentReferenceSeconds);

    if (request.requireNativeLegacyReference ||
        cudaTsdfSurfaceState_ == nullptr ||
        !options_.preferResidentCudaReference ||
        !options_.allowResidentCudaReferenceAsPrimaryTsdf ||
        request.referenceSource != ReferenceSource::TsdfRaycast) {
        ++stats_.residentReferenceFallbackCount;
        auto failure = TrackingResult<ReferenceResult>::failure(
            TrackingStatusCode::DeviceUnavailable,
            name(),
            "resident CUDA reference is not enabled as the primary TSDF reference");
        failure.value.frameId = request.frameId;
        return failure;
    }
    ++stats_.residentReferenceAttemptCount;

    CudaTsdfGuidedRaycastReferenceRequest cudaRequest;
    cudaRequest.frameId = request.frameId;
    cudaRequest.guideFrame =
        request.lastAcceptedFrame != nullptr ? request.lastAcceptedFrame
                                             : request.frame;
    cudaRequest.raycastViewPose =
        request.lastAcceptedPoseValid ? request.lastAcceptedPose
                                      : request.predictedPose;
    cudaRequest.raycastViewPoseValid =
        request.lastAcceptedPoseValid || request.predictedPoseValid;
    cudaRequest.forceUnguidedRaycast = request.forceUnguidedRaycast;

    auto residentReference =
        cudaTsdfSurfaceState_->buildGuidedRaycastReference(cudaRequest);
    if (!residentReference ||
        residentReference.value.orderedReferenceFrame == nullptr ||
        !residentReference.value.orderedReferencePoseValid) {
        ++stats_.residentReferenceFallbackCount;
        auto failure = TrackingResult<ReferenceResult>::failure(
            residentReference.code,
            name(),
            residentReference.error.reason,
            residentReference.error.legacyCode);
        failure.value.frameId = request.frameId;
        failure.value.source = ReferenceSource::TsdfRaycast;
        return failure;
    }

    ReferenceResult result;
    result.frameId = request.frameId;
    result.source = ReferenceSource::TsdfRaycast;
    result.quality.validCount =
        static_cast<int>(residentReference.value.validReferencePointCount);
    result.quality.sourceValidCount =
        static_cast<int>(residentReference.value.orderedReferencePointCount);
    result.quality.overlap = residentReference.value.overlap;
    result.provenance.requestedSource = request.referenceSource;
    result.provenance.selectionKind = ReferenceSelectionKind::Requested;
    result.provenance.pointCount =
        residentReference.value.orderedReferencePointCount;
    result.orderedReferenceFrame =
        residentReference.value.orderedReferenceFrame;
    result.orderedReferencePose =
        residentReference.value.orderedReferencePose;
    result.orderedReferencePoseValid =
        residentReference.value.orderedReferencePoseValid;
    result.supportsLargeUpdateRecovery = true;
    ++stats_.residentReferenceSuccessCount;
    stats_.residentReferenceValidCount = result.quality.validCount;
    return TrackingResult<ReferenceResult>::success(std::move(result));
}

TrackingResult<ReferenceResult>
TrackingReferenceSurfaceMapService::acquireReference(
    const SurfaceMapReferenceRequest& request)
{
    ++stats_.acquireReferenceCount;
    ScopedServiceSeconds timer(stats_.acquireReferenceSeconds);

    if (!request.requireNativeLegacyReference &&
        cudaTsdfSurfaceState_ != nullptr &&
        options_.preferResidentCudaReference &&
        options_.allowResidentCudaReferenceAsPrimaryTsdf &&
        request.referenceSource == ReferenceSource::TsdfRaycast) {
        auto residentReference = tryAcquireResidentCudaReference(request);
        if (residentReference) {
            return residentReference;
        }
    }

    SurfaceMap* referenceMap = &trackingMap_;
    bool usedDedicatedNativeReferenceMap = false;
    if (request.requireNativeLegacyReference && nativeReferenceMap_ != nullptr) {
        auto flush = flushFinalMeshJournalToNativeReferenceMap();
        if (!flush) {
            auto failure = TrackingResult<ReferenceResult>::failure(
                flush.code,
                name(),
                flush.error.reason,
                flush.error.legacyCode);
            failure.value.frameId = request.frameId;
            failure.value.source = request.referenceSource;
            return failure;
        }
        referenceMap = nativeReferenceMap_;
        usedDedicatedNativeReferenceMap = true;
    } else if (request.requireNativeLegacyReference &&
               finalMeshJournalFlushedCount_ < finalMeshJournal_.size()) {
        auto flush = flushFinalMeshJournalToTrackingMap();
        if (!flush) {
            auto failure = TrackingResult<ReferenceResult>::failure(
                flush.code,
                name(),
                flush.error.reason,
                flush.error.legacyCode);
            failure.value.frameId = request.frameId;
            failure.value.source = request.referenceSource;
            return failure;
        }
    }

    auto trackingReference = [&]() {
        ScopedServiceSeconds trackingReferenceTimer(
            stats_.trackingReferenceAcquireSeconds);
        return referenceMap->buildReference(request);
    }();
    if (!trackingReference && usedDedicatedNativeReferenceMap) {
        if (finalMeshJournalFlushedCount_ < finalMeshJournal_.size()) {
            auto flush = flushFinalMeshJournalToTrackingMap();
            if (!flush) {
                auto failure = TrackingResult<ReferenceResult>::failure(
                    flush.code,
                    name(),
                    flush.error.reason,
                    flush.error.legacyCode);
                failure.value.frameId = request.frameId;
                failure.value.source = request.referenceSource;
                return failure;
            }
        }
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

TrackingResult<SurfaceMapMeshResult>
TrackingReferenceSurfaceMapService::extractFinalMesh()
{
    ++stats_.extractFinalMeshCount;
    ScopedServiceSeconds timer(stats_.extractFinalMeshSeconds);
    if (options_.preferTrackingMapForFinalMesh) {
        if (options_.flushAcceptedFrameJournalForFinalMesh &&
            !finalMeshJournalFlushed_ &&
            !finalMeshJournal_.empty()) {
            auto flushResult = flushFinalMeshJournalToTrackingMap();
            if (!flushResult) {
                return TrackingResult<SurfaceMapMeshResult>::failure(
                    flushResult.code,
                    name(),
                    flushResult.error.reason,
                    flushResult.error.legacyCode);
            }
        }
        ++stats_.extractFinalMeshTrackingMapAttemptCount;
        auto trackingMesh = [&]() {
            ScopedServiceSeconds trackingMeshTimer(
                stats_.extractFinalMeshTrackingMapSeconds);
            return trackingMap_.extractMesh();
        }();
        if (trackingMesh && !trackingMesh.value.vertices.empty()) {
            ++stats_.extractFinalMeshTrackingMapSuccessCount;
            return trackingMesh;
        }
    }
    ++stats_.extractFinalMeshFallbackAttemptCount;
    auto fallbackMesh = [&]() {
        ScopedServiceSeconds fallbackMeshTimer(
            stats_.extractFinalMeshFallbackSeconds);
        return finalFusionMap_.extractMesh();
    }();
    if (fallbackMesh && !fallbackMesh.value.vertices.empty()) {
        ++stats_.extractFinalMeshFallbackSuccessCount;
    }
    return fallbackMesh;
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
