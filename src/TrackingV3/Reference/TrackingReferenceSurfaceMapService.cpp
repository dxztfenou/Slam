#include "TrackingV3/Reference/TrackingReferenceSurfaceMapService.h"

#include "TrackingV3/Commit/AcceptedFrameMapProjections.h"
#include "TrackingV3/Map/LegacyOctreeTsdfBackend.h"
#include "TrackingV3/Reference/TrackingReferenceOctreeWorker.h"
#include "TrackingV3/Reference/TrackingResidentMapBackend.h"
#include "TrackingV3/Surface/SurfaceFrame.h"

#include <algorithm>
#include <chrono>
#include <utility>

namespace aidite::slam::tracking_v3 {
namespace {

bool isPackedObservation(const SurfaceFrame* frame)
{
    return frame != nullptr && frame->source().kind == SurfaceSourceKind::PackedSparse;
}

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

int raycastViewPoseSource(const SurfaceMapReferenceRequest& request) noexcept
{
    if (request.referenceSource != ReferenceSource::TsdfRaycast) {
        return 0;
    }
    if (request.lastAcceptedPoseValid) {
        return 1;
    }
    if (request.predictedPoseValid) {
        return 2;
    }
    return 0;
}

TrackingFusionReferenceFrameDiagnostic
makeReferenceDiagnostic(const SurfaceMapReferenceRequest& request) noexcept
{
    TrackingFusionReferenceFrameDiagnostic diagnostic;
    diagnostic.frameId = request.frameId;
    diagnostic.requestedSource = request.referenceSource;
    diagnostic.predictedPoseValid = request.predictedPoseValid;
    diagnostic.predictedPoseSource = request.predictedPoseSource;
    diagnostic.predictedPoseConfidence = request.predictedPoseConfidence;
    diagnostic.lastAcceptedPoseValid = request.lastAcceptedPoseValid;
    diagnostic.lastAcceptedFrameId = request.lastAcceptedFrameId;
    diagnostic.lastAcceptedAnchorSource = request.lastAcceptedAnchorSource;
    diagnostic.acceptedStateFrameId = request.acceptedStateFrameId;
    diagnostic.referenceAnchorFrameId = request.referenceAnchorFrameId;
    diagnostic.committedAcceptedFrameId = request.committedAcceptedFrameId;
    diagnostic.allowReferenceRescue = request.allowReferenceRescue;
    diagnostic.requireNativeLegacyReference =
        request.requireNativeLegacyReference;
    diagnostic.raycastViewPoseSource = raycastViewPoseSource(request);
    return diagnostic;
}

TrackingFusionReferenceCandidate referenceCandidateForSource(
    ReferenceSource source,
    ReferenceSource requestedSource) noexcept
{
    switch (source != ReferenceSource::None ? source : requestedSource) {
    case ReferenceSource::TsdfRaycast:
        return TrackingFusionReferenceCandidate::TsdfRaycast;
    case ReferenceSource::MeshPatch:
        return TrackingFusionReferenceCandidate::MeshPatch;
    case ReferenceSource::ProjectiveMapAssociation:
        return TrackingFusionReferenceCandidate::PointMap;
    case ReferenceSource::LocalSurfel:
        return TrackingFusionReferenceCandidate::GuideFrame;
    case ReferenceSource::Cached:
    case ReferenceSource::None:
    default:
        return TrackingFusionReferenceCandidate::None;
    }
}

void recordReferenceAttempt(
    TrackingFusionReferenceFrameDiagnostic& diagnostic,
    TrackingFusionReferenceCandidate candidate,
    TrackingStatusCode status,
    const ReferenceResult& reference,
    TrackingFusionReferenceDecision decision) noexcept
{
    switch (candidate) {
    case TrackingFusionReferenceCandidate::TsdfRaycast:
        diagnostic.tsdfRaycastEvaluated = true;
        diagnostic.tsdfRaycastStatus = status;
        diagnostic.tsdfRaycastValidCount = reference.quality.validCount;
        diagnostic.tsdfRaycastSourceValidCount =
            reference.quality.sourceValidCount;
        diagnostic.tsdfRaycastOverlap = reference.quality.overlap;
        diagnostic.tsdfRaycastDecision = decision;
        break;
    case TrackingFusionReferenceCandidate::MeshPatch:
        diagnostic.meshEvaluated = true;
        diagnostic.meshStatus = status;
        diagnostic.meshValidCount = reference.quality.validCount;
        diagnostic.meshOverlap = reference.quality.overlap;
        diagnostic.meshDecision = decision;
        break;
    case TrackingFusionReferenceCandidate::PointMap:
        diagnostic.pointMapEvaluated = true;
        diagnostic.pointMapStatus = status;
        diagnostic.pointMapValidCount = reference.quality.validCount;
        diagnostic.pointMapOverlap = reference.quality.overlap;
        diagnostic.pointMapDecision = decision;
        break;
    case TrackingFusionReferenceCandidate::GuideFrame:
        diagnostic.guideEvaluated = true;
        diagnostic.guideStatus = status;
        diagnostic.guideValidCount = reference.quality.validCount;
        diagnostic.guideOverlap = reference.quality.overlap;
        diagnostic.guideDecision = decision;
        break;
    case TrackingFusionReferenceCandidate::MapProjective:
        diagnostic.mapProjectiveEvaluated = true;
        diagnostic.mapProjectiveStatus = status;
        diagnostic.mapProjectiveValidCount = reference.quality.validCount;
        diagnostic.mapProjectiveOverlap = reference.quality.overlap;
        diagnostic.mapProjectiveDecision = decision;
        break;
    case TrackingFusionReferenceCandidate::None:
    default:
        break;
    }
}

void recordLegacyTsdfBackendStats(
    TrackingFusionReferenceFrameDiagnostic& diagnostic,
    const SurfaceMap& referenceMap) noexcept
{
    const SurfaceMap* statsMap = &referenceMap;
    if (const auto* projection =
            dynamic_cast<const RecoveryMapProjection*>(&referenceMap)) {
        statsMap = &projection->projectedMap();
    }

    const auto* legacyTsdf =
        dynamic_cast<const LegacyOctreeTsdfBackend*>(statsMap);
    if (legacyTsdf == nullptr) {
        return;
    }

    const LegacyOctreeTsdfBackendStats& stats = legacyTsdf->stats();
    diagnostic.tsdfRaycastTemplateValidCount =
        stats.raycastReferenceTemplateValidPointCount;
    diagnostic.tsdfRaycastNativeValidCount =
        stats.raycastReferenceNativeValidPointCount;
    diagnostic.tsdfRaycastGuidePointCount =
        stats.raycastReferenceGuidePointCount;
    diagnostic.tsdfRaycastGuideSource =
        stats.raycastReferenceGuideSource;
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
    if (options_.asyncTrackingReferenceOctree &&
        options_.updateTrackingMapForFinalMesh &&
        options_.allowResidentCudaReferenceAsPrimaryTsdf && residentMapBackend_ != nullptr &&
        residentMapBackend_->support().trackingReferenceQuery) {
        octreeWorker_ = std::make_unique<TrackingReferenceOctreeWorker>(trackingMap_);
    }
}

TrackingReferenceSurfaceMapService::~TrackingReferenceSurfaceMapService() = default;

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
    if (mapRequest.integrationMode ==
        SurfaceMapIntegrationMode::ReferenceOnlyProvisional) {
        ++stats_.trackingMapUpdateSkippedCount;
        return makeSkippedUpdate(mapRequest, trackingMap_.backendKind());
    }

    if (isPackedObservation(mapRequest.frame)) {
        // Packed measurements cannot drive the ordered CPU octree. The resident
        // CUDA volume accepts XYZ rays, while the point map supplies tracking
        // correspondences without fabricating a raycast guide or normals.
        if (residentMapBackend_ != nullptr &&
            options_.preferResidentCudaReference &&
            residentMapBackend_->support().acceptedFrameIntegration) {
            ScopedServiceSeconds residentTimer(stats_.residentUpdateSeconds);
            auto residentUpdate = residentMapBackend_->integrateAcceptedFrame(mapRequest);
            if (!residentUpdate) {
                return residentUpdate;
            }
        }
        ++stats_.trackingMapUpdateSkippedCount;
        ++stats_.pointMapUpdateAttemptCount;
        ScopedServiceSeconds pointMapTimer(stats_.pointMapUpdateSeconds);
        auto pointUpdate = pointMap_.integrate(mapRequest);
        if (pointUpdate && pointUpdate.value.integrated) {
            ++stats_.pointMapUpdateSuccessCount;
        }
        return pointUpdate;
    }

    const FusionEligibilityDecision eligibility =
        fusionEligibility_.decide(mapRequest);
    TrackingResult<SurfaceMapUpdateResult> residentUpdate;
    if (residentMapBackend_ != nullptr &&
        options_.preferResidentCudaReference &&
        residentMapBackend_->support().acceptedFrameIntegration) {
        {
            ScopedServiceSeconds residentTimer(stats_.residentUpdateSeconds);
            residentUpdate = residentMapBackend_->integrateAcceptedFrame(mapRequest);
        }
        if (!residentUpdate) {
            return residentUpdate;
        }
    }

    const bool shouldUpdatePointMap =
        options_.updatePointMapInHotPath;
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

    const bool residentCudaPrimaryReference =
        residentMapBackend_ != nullptr &&
        options_.preferResidentCudaReference &&
        options_.allowResidentCudaReferenceAsPrimaryTsdf &&
        residentMapBackend_->support().trackingReferenceQuery;
    const bool shouldUpdateTrackingMap =
        options_.updateTrackingMapInHotPath &&
        (!residentCudaPrimaryReference ||
         options_.updateTrackingMapForFinalMesh);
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
    if (octreeWorker_ && residentCudaPrimaryReference && residentUpdate.value.integrated &&
        octreeWorker_->enqueue(trackingRequest, request.commitOrdinal)) {
        ++trackingMapIntegratedFrameCount_;
        fusionEligibility_.recordIntegrated(mapRequest);
        // Promotion refers to the tracking reference used for the next frame.
        // The separate CPU octree reports completion at its own boundary.
        return residentUpdate;
    }
    const auto drainStatus = drainTrackingMap();
    if (isFailure(drainStatus)) {
        return TrackingResult<SurfaceMapUpdateResult>::failure(
            drainStatus, name(), "CPU reference octree has an incomplete projection");
    }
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

TrackingStatusCode TrackingReferenceSurfaceMapService::drainTrackingMap(int timeoutMs)
{
    if (!octreeWorker_) return TrackingStatusCode::Ok;
    const auto status = octreeWorker_->drain(timeoutMs);
    const int applied = octreeWorker_->integratedFrames();
    const int skipped = octreeWorker_->skippedInputFrames();
    stats_.trackingMapUpdateSuccessCount += applied - observedAsyncApplied_;
    stats_.trackingMapUpdateSkippedCount += skipped - observedAsyncSkipped_;
    observedAsyncApplied_ = applied;
    observedAsyncSkipped_ = skipped;
    return status;
}

void TrackingReferenceSurfaceMapService::logAsyncTrackingMapTiming() const
{
    if (octreeWorker_) octreeWorker_->log(stats_.residentUpdateSeconds);
}

bool TrackingReferenceSurfaceMapService::enableRealtimeChunks(int interval, int minIntegratedFrames)
{
    return octreeWorker_ && octreeWorker_->enableRealtimeChunks(interval, minIntegratedFrames);
}

void TrackingReferenceSurfaceMapService::setMeshCallback(SurfaceMeshCallback callback)
{
    if (octreeWorker_) octreeWorker_->setMeshCallback(std::move(callback));
}

void TrackingReferenceSurfaceMapService::flushRealtimeChunks(int frameId, const Eigen::Matrix4f& pose)
{
    if (octreeWorker_) octreeWorker_->flushRealtimeChunks(frameId, pose);
}

SurfaceMeshChunks TrackingReferenceSurfaceMapService::fullRealtimeChunks()
{
    return octreeWorker_ ? octreeWorker_->fullRealtimeChunks() : SurfaceMeshChunks{};
}

TrackingStatusCode TrackingReferenceSurfaceMapService::drainMeshCallbacks(int timeoutMs)
{
    return octreeWorker_ ? octreeWorker_->drainMeshCallbacks(timeoutMs) : TrackingStatusCode::Ok;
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
    TrackingFusionReferenceFrameDiagnostic diagnostic =
        makeReferenceDiagnostic(request);
    auto finishWithDiagnostic =
        [&](TrackingResult<ReferenceResult> result,
            TrackingFusionReferenceCandidate selectedCandidate)
            -> TrackingResult<ReferenceResult> {
        diagnostic.selectedCandidate = selectedCandidate;
        diagnostic.selectedStatus = result.code;
        diagnostic.selectedSource = result.value.source;
        diagnostic.selectedNativeReferenceAvailable =
            result.value.nativeReferenceView != nullptr;
        diagnostic.selectedNativeReferenceKind =
            result.value.nativeReferenceViewKind;
        diagnostic.selectedOrderedReferenceFrameAvailable =
            result.value.orderedReferenceFrame != nullptr;
        diagnostic.selectedOrderedReferencePoseValid =
            result.value.orderedReferencePoseValid;
        referenceFrameDiagnostics_.push_back(diagnostic);
        return result;
    };

    if (isPackedObservation(request.frame)) {
        if (request.requireNativeLegacyReference) {
            auto failure = TrackingResult<ReferenceResult>::failure(
                TrackingStatusCode::NotImplemented, name(),
                "packed observations have no ordered native reference");
            failure.value.frameId = request.frameId;
            return finishWithDiagnostic(std::move(failure), TrackingFusionReferenceCandidate::None);
        }
        if (pointMap_.vertexCount() == 0U) {
            ++stats_.bootstrapReferenceAcquireCount;
            return finishWithDiagnostic(
                TrackingResult<ReferenceResult>::success(makeBootstrapReference(pointMap_, request)),
                TrackingFusionReferenceCandidate::None);
        }
        auto packedRequest = request;
        packedRequest.referenceSource = ReferenceSource::ProjectiveMapAssociation;
        auto reference = [&]() {
            ScopedServiceSeconds pointMapTimer(stats_.pointMapFallbackAcquireSeconds);
            return pointMap_.buildReference(packedRequest);
        }();
        auto result = reference
            ? TrackingResult<ReferenceResult>::success(std::move(reference.value.reference))
            : TrackingResult<ReferenceResult>::failure(reference.code, name(), reference.error.reason);
        recordReferenceAttempt(diagnostic, TrackingFusionReferenceCandidate::PointMap,
            result.code, result.value, result ? TrackingFusionReferenceDecision::Adopted
                                             : TrackingFusionReferenceDecision::CandidateFailed);
        return finishWithDiagnostic(std::move(result), TrackingFusionReferenceCandidate::PointMap);
    }

    if (!request.requireNativeLegacyReference &&
        residentMapBackend_ != nullptr &&
        options_.preferResidentCudaReference &&
        options_.allowResidentCudaReferenceAsPrimaryTsdf &&
        residentMapBackend_->support().trackingReferenceQuery &&
        request.referenceSource == ReferenceSource::TsdfRaycast) {
        auto residentReference = tryAcquireResidentReference(request);
        recordReferenceAttempt(
            diagnostic,
            TrackingFusionReferenceCandidate::TsdfRaycast,
            residentReference.code,
            residentReference.value,
            residentReference
                ? TrackingFusionReferenceDecision::Adopted
                : TrackingFusionReferenceDecision::CandidateFailed);
        return finishWithDiagnostic(
            std::move(residentReference),
            TrackingFusionReferenceCandidate::TsdfRaycast);
    }

    SurfaceMap* referenceMap = &trackingMap_;
    bool usedDedicatedNativeReferenceMap = false;
    // 当异步八叉树工作线程（octreeWorker_）激活时，trackingMap_ 已实时跟进全部已融合帧；
    // 复用它只需短暂 drainTrackingMap()，避免触发独立 recoveryMapProjection_ 同步从第 0 帧全量 catchUp 造成数秒卡顿。
    if (request.requireNativeLegacyReference && nativeReferenceMap_ != nullptr &&
        !octreeWorker_) {
        referenceMap = nativeReferenceMap_;
        usedDedicatedNativeReferenceMap = true;
    }
    diagnostic.dedicatedNativeReferenceMapRequested =
        usedDedicatedNativeReferenceMap;

    auto trackingReference = [&]() {
        ScopedServiceSeconds trackingReferenceTimer(
            stats_.trackingReferenceAcquireSeconds);
        if (!usedDedicatedNativeReferenceMap) {
            const auto status = drainTrackingMap();
            if (isFailure(status)) {
                return TrackingResult<SurfaceMapReferenceResult>::failure(
                    status, name(), "CPU reference octree has an incomplete projection");
            }
        }
        return referenceMap->buildReference(request);
    }();
    TrackingFusionReferenceCandidate trackingReferenceCandidate =
        referenceCandidateForSource(
            trackingReference.value.reference.source,
            request.referenceSource);
    recordReferenceAttempt(
        diagnostic,
        trackingReferenceCandidate,
        trackingReference.code,
        trackingReference.value.reference,
        trackingReference
                ? TrackingFusionReferenceDecision::Adopted
                : TrackingFusionReferenceDecision::CandidateFailed);
    if (!octreeWorker_ || usedDedicatedNativeReferenceMap || trackingReference) {
        recordLegacyTsdfBackendStats(diagnostic, *referenceMap);
    }
    if (!trackingReference && usedDedicatedNativeReferenceMap) {
        diagnostic.dedicatedNativeReferenceMapFallbackUsed = true;
        trackingReference = [&]() {
            ScopedServiceSeconds trackingReferenceTimer(
                stats_.trackingReferenceAcquireSeconds);
            const auto status = drainTrackingMap();
            if (isFailure(status)) {
                return TrackingResult<SurfaceMapReferenceResult>::failure(
                    status, name(), "CPU reference octree has an incomplete projection");
            }
            return trackingMap_.buildReference(request);
        }();
        trackingReferenceCandidate = referenceCandidateForSource(
            trackingReference.value.reference.source,
            request.referenceSource);
        recordReferenceAttempt(
            diagnostic,
            trackingReferenceCandidate,
            trackingReference.code,
            trackingReference.value.reference,
            trackingReference
                ? TrackingFusionReferenceDecision::Adopted
                : TrackingFusionReferenceDecision::CandidateFailed);
        if (!octreeWorker_ || trackingReference) {
            recordLegacyTsdfBackendStats(diagnostic, trackingMap_);
        }
    }
    const bool weakTrackingReference =
        trackingReference && options_.allowPointMapReferenceFallback &&
        request.referenceSource == ReferenceSource::TsdfRaycast &&
        trackingReference.value.reference.quality.validCount <= 0 &&
        trackingReference.value.reference.quality.overlap <= 0.0;
    const ReferenceResult& weakReference =
        trackingReference.value.reference;
    const bool weakTrackingReferenceHasNativeReference =
        weakTrackingReference && weakReference.orderedReferencePoseValid &&
        (weakReference.orderedReferenceFrame != nullptr ||
         (weakReference.nativeReferenceViewKind ==
              ReferenceNativeViewKind::LegacyPointImage &&
          weakReference.nativeReferenceView != nullptr));
    if (weakTrackingReference) {
        diagnostic.tsdfRaycastDecision =
            TrackingFusionReferenceDecision::QualityRejected;
    }
    if (trackingReference &&
        (!weakTrackingReference || weakTrackingReferenceHasNativeReference)) {
        ++stats_.trackingReferenceAcquireSuccessCount;
        return finishWithDiagnostic(
            TrackingResult<ReferenceResult>::success(
                std::move(trackingReference.value.reference)),
            trackingReferenceCandidate);
    }

    if (!options_.allowPointMapReferenceFallback) {
        if (trackingReference.code == TrackingStatusCode::InvalidInput) {
            ++stats_.bootstrapReferenceAcquireCount;
            auto bootstrapReference = TrackingResult<ReferenceResult>::success(
                makeBootstrapReference(pointMap_, request));
            return finishWithDiagnostic(
                std::move(bootstrapReference),
                TrackingFusionReferenceCandidate::None);
        }
        auto failure = TrackingResult<ReferenceResult>::failure(
            trackingReference.code,
            name(),
            trackingReference.error.reason,
            trackingReference.error.legacyCode);
        failure.value = std::move(trackingReference.value.reference);
        return finishWithDiagnostic(
            std::move(failure),
            TrackingFusionReferenceCandidate::None);
    }

    auto pointMapReference = [&]() {
        ScopedServiceSeconds pointMapFallbackTimer(
            stats_.pointMapFallbackAcquireSeconds);
        return pointMap_.buildReference(request);
    }();
    recordReferenceAttempt(
        diagnostic,
        TrackingFusionReferenceCandidate::PointMap,
        pointMapReference.code,
        pointMapReference.value.reference,
        pointMapReference
            ? TrackingFusionReferenceDecision::Fallback
            : TrackingFusionReferenceDecision::CandidateFailed);
    if (pointMapReference) {
        ++stats_.pointMapFallbackAcquireSuccessCount;
        ReferenceResult fallback = std::move(pointMapReference.value.reference);
        fallback.source = ReferenceSource::ProjectiveMapAssociation;
        fallback.provenance.requestedSource = request.referenceSource;
        fallback.provenance.selectionKind = ReferenceSelectionKind::Fallback;
        return finishWithDiagnostic(
            TrackingResult<ReferenceResult>::success(std::move(fallback)),
            TrackingFusionReferenceCandidate::PointMap);
    }

    if (trackingReference) {
        ++stats_.trackingReferenceAcquireSuccessCount;
        return finishWithDiagnostic(
            TrackingResult<ReferenceResult>::success(
                std::move(trackingReference.value.reference)),
            trackingReferenceCandidate);
    }

    if (trackingReference.code == TrackingStatusCode::InvalidInput ||
        pointMapReference.code == TrackingStatusCode::InvalidInput) {
        ++stats_.bootstrapReferenceAcquireCount;
        auto bootstrapReference = TrackingResult<ReferenceResult>::success(
            makeBootstrapReference(pointMap_, request));
        return finishWithDiagnostic(
            std::move(bootstrapReference),
            TrackingFusionReferenceCandidate::None);
    }

    auto failure = TrackingResult<ReferenceResult>::failure(
        trackingReference.code,
        name(),
        trackingReference.error.reason,
        trackingReference.error.legacyCode);
    failure.value = std::move(trackingReference.value.reference);
    return finishWithDiagnostic(
        std::move(failure),
        TrackingFusionReferenceCandidate::None);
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

const std::vector<TrackingFusionReferenceFrameDiagnostic>&
TrackingReferenceSurfaceMapService::referenceFrameDiagnostics() const noexcept
{
    return referenceFrameDiagnostics_;
}

} // namespace aidite::slam::tracking_v3
