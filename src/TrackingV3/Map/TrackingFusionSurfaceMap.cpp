#include "TrackingV3/Map/TrackingFusionSurfaceMap.h"

#include "TrackingV3/Map/LegacyOctreeTsdfBackend.h"
#include "TrackingV3/Reference/TrackingResidentMapBackend.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <memory>
#include <utility>
#include <vector>

namespace aidite::slam::tracking_v3 {
namespace {

constexpr int kTrackingReferenceBootstrapFrameCount = 16;

double poseStepTranslationMm(const Eigen::Matrix4f& from,
                             const Eigen::Matrix4f& to) noexcept
{
    return static_cast<double>(
        (to.block<3, 1>(0, 3) - from.block<3, 1>(0, 3)).norm());
}

double poseStepRotationRad(const Eigen::Matrix4f& from,
                           const Eigen::Matrix4f& to) noexcept
{
    const Eigen::Matrix3f delta =
        to.block<3, 3>(0, 0) * from.block<3, 3>(0, 0).transpose();
    const double trace = static_cast<double>(delta.trace());
    const double cosAngle = std::clamp((trace - 1.0) * 0.5, -1.0, 1.0);
    return std::acos(cosAngle);
}

int referenceSupportCount(const ReferenceQuality& quality) noexcept
{
    return quality.sourceValidCount > 0 ? quality.sourceValidCount
                                        : quality.validCount;
}

bool guideFrameFusionRiskBlocksReference(FusionEligibilityReason reason) noexcept
{
    switch (reason) {
    case FusionEligibilityReason::Eligible:
    case FusionEligibilityReason::InsufficientPoints:
    case FusionEligibilityReason::LowValidRatio:
    case FusionEligibilityReason::RoutineFusionCadence:
        return false;
    case FusionEligibilityReason::InvalidInput:
    case FusionEligibilityReason::InitialOnlyAfterBootstrap:
    case FusionEligibilityReason::UnstableAlignment:
    case FusionEligibilityReason::LowOverlap:
    case FusionEligibilityReason::LowCorrespondence:
    case FusionEligibilityReason::HighResidual:
    case FusionEligibilityReason::LargePoseUpdate:
    case FusionEligibilityReason::LargeStepFromLastFusion:
        return true;
    }

    return true;
}

bool skippedFusionShouldRefreshLegacyGuide(FusionEligibilityReason reason) noexcept
{
    return reason != FusionEligibilityReason::RoutineFusionCadence;
}

bool canBootstrapTrackingReferenceFromSkippedFusion(
    FusionEligibilityReason reason) noexcept
{
    return reason == FusionEligibilityReason::LowOverlap;
}

bool matricesNearlyEqual(const Eigen::Matrix4f& lhs,
                         const Eigen::Matrix4f& rhs) noexcept
{
    return (lhs - rhs).cwiseAbs().maxCoeff() < 1.0e-5f;
}

SurfaceMapIntegrationAttribution trackingReferenceAttribution(
    const SurfaceMapIntegrationRequest& request,
    const FusionEligibilityDecision& eligibility,
    bool willIntegrateFusionMap,
    int trackingReferenceIntegratedFrameCount) noexcept
{
    if (willIntegrateFusionMap) {
        return SurfaceMapIntegrationAttribution::TrackingReferenceFusionAligned;
    }
    if (eligibility.reason == FusionEligibilityReason::RoutineFusionCadence) {
        return SurfaceMapIntegrationAttribution::TrackingReferenceRoutineCadence;
    }
    if (eligibility.reason == FusionEligibilityReason::LowOverlap &&
        request.referenceSource == ReferenceSource::TsdfRaycast) {
        return SurfaceMapIntegrationAttribution::TrackingReferenceLowOverlap;
    }
    if (trackingReferenceIntegratedFrameCount <
        kTrackingReferenceBootstrapFrameCount) {
        return SurfaceMapIntegrationAttribution::TrackingReferenceBootstrap;
    }
    return SurfaceMapIntegrationAttribution::TrackingReferenceOther;
}

struct ScopedSeconds {
    explicit ScopedSeconds(double& targetSeconds)
        : target(targetSeconds)
        , start(std::chrono::steady_clock::now())
    {
    }

    ~ScopedSeconds()
    {
        target += std::chrono::duration<double>(
                      std::chrono::steady_clock::now() - start)
                      .count();
    }

    double& target;
    std::chrono::steady_clock::time_point start;
};

PointCloudSurfaceMapSnapshot downsampleSnapshot(PointCloudSurfaceMapSnapshot snapshot,
                                                std::size_t maxPointCount)
{
    if (maxPointCount == 0U ||
        snapshot.vertices.size() <= maxPointCount) {
        return snapshot;
    }

    const std::size_t stride =
        (snapshot.vertices.size() + maxPointCount - 1U) / maxPointCount;
    PointCloudSurfaceMapSnapshot result;
    result.integratedFrameCount = snapshot.integratedFrameCount;
    result.vertices.reserve(maxPointCount);
    result.colors.reserve(std::min(snapshot.colors.size(), maxPointCount));
    result.normals.reserve(std::min(snapshot.normals.size(), maxPointCount));
    for (std::size_t index = 0; index < snapshot.vertices.size(); index += stride) {
        result.vertices.push_back(snapshot.vertices[index]);
        if (index < snapshot.colors.size()) {
            result.colors.push_back(snapshot.colors[index]);
        }
        if (index < snapshot.normals.size()) {
            result.normals.push_back(snapshot.normals[index]);
        }
        if (result.vertices.size() >= maxPointCount) {
            break;
        }
    }
    return result;
}

} // namespace

TrackingFusionSurfaceMap::TrackingFusionSurfaceMap(SurfaceMap& referenceMap,
                                                   SurfaceMap& fusionMap)
    : referenceMap_(referenceMap)
    , fusionMap_(fusionMap)
{
    configureReferencePointMap();
}

TrackingFusionSurfaceMap::TrackingFusionSurfaceMap(
    SurfaceMap& referenceMap,
    SurfaceMap& fusionMap,
    FusionEligibilityOptions fusionEligibilityOptions,
    TrackingFusionReferenceOptions referenceOptions)
    : referenceMap_(referenceMap)
    , fusionMap_(fusionMap)
    , fusionEligibility_(fusionEligibilityOptions)
    , referenceOptions_(referenceOptions)
{
    configureReferencePointMap();
}

TrackingFusionSurfaceMap::TrackingFusionSurfaceMap(
    SurfaceMap& referenceMap,
    SurfaceMap& fusionMap,
    SurfaceMap& trackingReferenceMap,
    FusionEligibilityOptions fusionEligibilityOptions,
    TrackingFusionReferenceOptions referenceOptions)
    : referenceMap_(referenceMap)
    , fusionMap_(fusionMap)
    , trackingReferenceMap_(&trackingReferenceMap)
    , fusionEligibility_(fusionEligibilityOptions)
    , referenceOptions_(referenceOptions)
{
    configureReferencePointMap();
}

TrackingFusionSurfaceMap::~TrackingFusionSurfaceMap()
{
    stopAsyncFusionWorker();
}

SurfaceMapBackendKind TrackingFusionSurfaceMap::backendKind() const noexcept
{
    return fusionMap_.backendKind();
}

const char* TrackingFusionSurfaceMap::name() const noexcept
{
    return "TrackingFusionSurfaceMap";
}

TrackingResult<SurfaceMapUpdateResult> TrackingFusionSurfaceMap::integrate(
    const SurfaceMapIntegrationRequest& request)
{
    ScopedSeconds totalTimer(referenceSummary_.totalIntegrateSeconds);
    if (request.selectedFromGuideFrame) {
        recordGuideFrameAccepted();
    } else {
        resetGuideFrameConsecutiveCount();
    }
    auto residentUpdate = integrateResidentMapBackend(request);
    if (!residentUpdate) {
        return residentUpdate;
    }

    if (request.integrationMode ==
        SurfaceMapIntegrationMode::ReferenceOnlyProvisional) {
        rememberProjectiveReferenceFrame(
            request,
            false,
            provisionalReferenceCanInheritGrounding(request),
            true);
        SurfaceMapUpdateResult update;
        update.backendKind = fusionMap_.backendKind();
        update.frameId = request.frame != nullptr ? request.frame->frameId() : -1;
        update.status = TrackingStatusCode::Ok;
        update.integrated = false;
        update.integratedPointCount = 0;
        return TrackingResult<SurfaceMapUpdateResult>::success(std::move(update));
    }

    const FusionEligibilityDecision eligibility = fusionEligibility_.decide(request);
    const bool gateFusionMapIntegration =
        fusionEligibility_.options().gateFusionMapIntegration;
    const bool bypassGateForInsufficientPoints =
        !eligibility.eligible &&
        fusionEligibility_.options().bypassFusionMapGateForInsufficientPoints &&
        eligibility.reason == FusionEligibilityReason::InsufficientPoints;
    const bool bypassFusionMapGate =
        !eligibility.eligible &&
        (!gateFusionMapIntegration || bypassGateForInsufficientPoints);
    const bool willIntegrateFusionMap = eligibility.eligible ||
                                        bypassFusionMapGate;
    const bool integrateReferenceMap =
        !referenceOptions_.pointMapUpdateFollowsFusionMap ||
        willIntegrateFusionMap;
    TrackingResult<SurfaceMapUpdateResult> referenceUpdate;
    if (integrateReferenceMap) {
        ScopedSeconds timer(referenceSummary_.referenceMapIntegrateSeconds);
        referenceUpdate = referenceMap_.integrate(request);
        if (!referenceUpdate) {
            return referenceUpdate;
        }
    } else {
        ++referenceSummary_.skippedReferenceMapIntegrateCount;
        SurfaceMapUpdateResult skippedReferenceUpdate;
        skippedReferenceUpdate.backendKind = referenceMap_.backendKind();
        skippedReferenceUpdate.frameId =
            request.frame != nullptr ? request.frame->frameId() : -1;
        skippedReferenceUpdate.status = TrackingStatusCode::Ok;
        skippedReferenceUpdate.integrated = false;
        skippedReferenceUpdate.integratedPointCount = 0;
        referenceUpdate =
            TrackingResult<SurfaceMapUpdateResult>::success(
                std::move(skippedReferenceUpdate));
    }

    const bool integrateTrackingReferenceMap =
        dedicatedTrackingReferenceShouldIntegrate(request,
                                                 eligibility,
                                                 willIntegrateFusionMap);
    TrackingResult<SurfaceMapUpdateResult> trackingReferenceUpdate =
        TrackingResult<SurfaceMapUpdateResult>::failure(
            TrackingStatusCode::NotImplemented,
            name(),
            "dedicated tracking-reference map was not evaluated");
    if (hasDedicatedTrackingReferenceMap() && integrateTrackingReferenceMap) {
        SurfaceMapIntegrationRequest trackingReferenceRequest = request;
        trackingReferenceRequest.integrationMode = SurfaceMapIntegrationMode::Full;
        trackingReferenceRequest.attribution = trackingReferenceAttribution(
            request,
            eligibility,
            willIntegrateFusionMap,
            trackingReferenceMapIntegratedFrameCount_);
        const bool routineSupplementalTrackingReferenceUpdate =
            !willIntegrateFusionMap &&
            eligibility.reason == FusionEligibilityReason::RoutineFusionCadence;
        if (referenceOptions_
                .deferRoutineCadenceTrackingReferenceGuideRefresh &&
            routineSupplementalTrackingReferenceUpdate) {
            trackingReferenceRequest.refreshReferenceGuide = false;
            ++referenceSummary_
                  .trackingReferenceMapRoutineGuideRefreshDeferredCount;
        }
        {
            ScopedSeconds totalTimer(referenceSummary_.fusionMapIntegrateSeconds);
            ScopedSeconds detailTimer(
                referenceSummary_.trackingReferenceMapIntegrateSeconds);
            trackingReferenceUpdate =
                trackingReferenceMap_->integrate(trackingReferenceRequest);
        }
        if (trackingReferenceUpdate && trackingReferenceUpdate.value.integrated) {
            ++trackingReferenceMapIntegratedFrameCount_;
            ++referenceSummary_.trackingReferenceMapIntegrateCount;
            if (willIntegrateFusionMap) {
                ++referenceSummary_
                      .trackingReferenceMapFusionAlignedIntegrateCount;
            } else if (eligibility.reason ==
                       FusionEligibilityReason::RoutineFusionCadence) {
                ++referenceSummary_
                      .trackingReferenceMapRoutineCadenceIntegrateCount;
            } else if (eligibility.reason == FusionEligibilityReason::LowOverlap &&
                       request.referenceSource == ReferenceSource::TsdfRaycast) {
                ++referenceSummary_
                      .trackingReferenceMapLowOverlapIntegrateCount;
            } else if (trackingReferenceMapIntegratedFrameCount_ <=
                       kTrackingReferenceBootstrapFrameCount) {
                ++referenceSummary_.trackingReferenceMapBootstrapIntegrateCount;
            } else {
                ++referenceSummary_.trackingReferenceMapOtherIntegrateCount;
            }
            if (!willIntegrateFusionMap) {
                ++referenceSummary_
                      .trackingReferenceMapSupplementalIntegrateCount;
            }
            if (trackingReferenceMapIntegratedFrameCount_ >=
                kTrackingReferenceBootstrapFrameCount) {
                trackingReferenceMapReady_ = true;
            }
        }
    } else if (hasDedicatedTrackingReferenceMap()) {
        ++referenceSummary_.trackingReferenceMapSkippedCount;
    }

    if (!eligibility.eligible) {
        rememberProjectiveReferenceFrame(request,
                                        false,
                                        provisionalReferenceCanInheritGrounding(request),
                                        true);
    }
    if (!eligibility.eligible && !bypassFusionMapGate) {
        if (!hasDedicatedTrackingReferenceMap() &&
            fusionMap_.backendKind() == SurfaceMapBackendKind::LegacyOctreeTsdf) {
            if (skippedFusionShouldRefreshLegacyGuide(eligibility.reason)) {
                ++referenceSummary_.skippedFusionGuideUpdateCount;
                SurfaceMapIntegrationRequest guideUpdateRequest = request;
                guideUpdateRequest.integrationMode =
                    SurfaceMapIntegrationMode::ReferenceOnlyProvisional;
                {
                    ScopedSeconds totalTimer(
                        referenceSummary_.fusionMapIntegrateSeconds);
                    ScopedSeconds detailTimer(
                        referenceSummary_.fusionGuideUpdateSeconds);
                    std::lock_guard<std::mutex> lock(fusionMapMutex_);
                    (void)fusionMap_.integrate(guideUpdateRequest);
                }
            } else {
                ++referenceSummary_.skippedFusionGuideUpdateRoutineCadenceCount;
            }
        }
        SurfaceMapUpdateResult update = referenceUpdate.value;
        update.backendKind = fusionMap_.backendKind();
        update.status = TrackingStatusCode::Ok;
        update.integrated = false;
        update.integratedPointCount = 0;
        return TrackingResult<SurfaceMapUpdateResult>::success(std::move(update));
    }

    if (referenceOptions_.useTrackingReferenceMapForFinalMesh &&
        hasDedicatedTrackingReferenceMap()) {
        if (!trackingReferenceUpdate) {
            SurfaceMapUpdateResult update = referenceUpdate.value;
            update.backendKind = trackingReferenceMap_->backendKind();
            update.status = trackingReferenceUpdate.code;
            auto failure = TrackingResult<SurfaceMapUpdateResult>::failure(
                trackingReferenceUpdate.code,
                name(),
                trackingReferenceUpdate.error.reason,
                trackingReferenceUpdate.error.legacyCode);
            failure.value = std::move(update);
            return failure;
        }
        fusionEligibility_.recordIntegrated(request);
        if (eligibility.eligible) {
            rememberProjectiveReferenceFrame(request, true, true, false);
        }
        meshReferenceDirty_ = true;
        ++fusionIntegrationsSinceMeshRefresh_;
        SurfaceMapUpdateResult update = trackingReferenceUpdate.value;
        update.backendKind = trackingReferenceMap_->backendKind();
        update.status = TrackingStatusCode::Ok;
        return TrackingResult<SurfaceMapUpdateResult>::success(std::move(update));
    }

    SurfaceMapIntegrationRequest fusionUpdateRequest = request;
    fusionUpdateRequest.attribution =
        SurfaceMapIntegrationAttribution::FinalFusion;
    if (bypassGateForInsufficientPoints) {
        fusionUpdateRequest.refreshReferenceGuide = false;
        ++referenceSummary_.integratedGuideUpdateSkippedForInsufficientPointsCount;
    }
    if (fusionUpdateRequest.refreshReferenceGuide &&
        referenceOptions_
            .deferFinalFusionGuideRefreshWhenTrackingReferenceReady &&
        hasDedicatedTrackingReferenceMap() &&
        trackingReferenceMapReady_) {
        fusionUpdateRequest.refreshReferenceGuide = false;
        ++referenceSummary_
              .finalFusionMapGuideRefreshDeferredAfterTrackingReferenceReadyCount;
    }
    if (referenceOptions_
            .skipFinalFusionConsistencyAfterTrackingReferenceReady &&
        hasDedicatedTrackingReferenceMap() &&
        trackingReferenceMapReady_) {
        fusionUpdateRequest.skipFrameConsistencyFilter = true;
        ++referenceSummary_
              .finalFusionMapConsistencySkippedAfterTrackingReferenceReadyCount;
    }
    TrackingResult<SurfaceMapUpdateResult> fusionUpdate;
    const bool queuedFusionMapIntegration = shouldQueueFusionMapIntegration();
    ++referenceSummary_.finalFusionMapAttemptCount;
    if (hasDedicatedTrackingReferenceMap()) {
        ++referenceSummary_.finalFusionMapWithDedicatedTrackingReferenceCount;
        if (trackingReferenceMapReady_) {
            ++referenceSummary_.finalFusionMapAfterTrackingReferenceReadyCount;
        } else {
            ++referenceSummary_.finalFusionMapBeforeTrackingReferenceReadyCount;
        }
    }
    if (fusionUpdateRequest.refreshReferenceGuide) {
        ++referenceSummary_.finalFusionMapWithReferenceGuideRefreshCount;
    }
    if (hasDedicatedTrackingReferenceMap() &&
        integrateTrackingReferenceMap &&
        trackingReferenceUpdate &&
        trackingReferenceUpdate.value.integrated) {
        ++referenceSummary_
              .finalFusionMapWithFusionAlignedTrackingReferenceUpdateCount;
    }
    const bool deferredFinalFusionVolumeIntegration =
        shouldDeferFinalFusionVolumeIntegration(fusionUpdateRequest);
    if (queuedFusionMapIntegration) {
        if (fusionUpdateRequest.refreshReferenceGuide) {
            SurfaceMapIntegrationRequest guideUpdateRequest = fusionUpdateRequest;
            guideUpdateRequest.integrationMode =
                SurfaceMapIntegrationMode::ReferenceOnlyProvisional;
            {
                ScopedSeconds totalTimer(referenceSummary_.fusionMapIntegrateSeconds);
                ScopedSeconds detailTimer(referenceSummary_.fusionGuideUpdateSeconds);
                std::lock_guard<std::mutex> lock(fusionMapMutex_);
                (void)fusionMap_.integrate(guideUpdateRequest);
            }
            fusionUpdateRequest.refreshReferenceGuide = false;
        }
        fusionUpdate =
            enqueueFusionMapIntegration(fusionUpdateRequest, referenceUpdate.value);
    } else if (deferredFinalFusionVolumeIntegration) {
        if (fusionUpdateRequest.refreshReferenceGuide) {
            SurfaceMapIntegrationRequest guideUpdateRequest = fusionUpdateRequest;
            guideUpdateRequest.integrationMode =
                SurfaceMapIntegrationMode::ReferenceOnlyProvisional;
            {
                ScopedSeconds totalTimer(referenceSummary_.fusionMapIntegrateSeconds);
                ScopedSeconds detailTimer(referenceSummary_.fusionGuideUpdateSeconds);
                std::lock_guard<std::mutex> lock(fusionMapMutex_);
                (void)fusionMap_.integrate(guideUpdateRequest);
            }
            fusionUpdateRequest.refreshReferenceGuide = false;
        }
        fusionUpdate = deferFinalFusionVolumeIntegration(fusionUpdateRequest,
                                                        referenceUpdate.value);
    } else {
        {
            ScopedSeconds totalTimer(referenceSummary_.fusionMapIntegrateSeconds);
            ScopedSeconds detailTimer(
                referenceSummary_.finalFusionMapIntegrateSeconds);
            std::lock_guard<std::mutex> lock(fusionMapMutex_);
            fusionUpdate = fusionMap_.integrate(fusionUpdateRequest);
        }
    }
    if (!fusionUpdate) {
        SurfaceMapUpdateResult update = referenceUpdate.value;
        update.backendKind = fusionMap_.backendKind();
        update.status = fusionUpdate.code;
        auto failure = TrackingResult<SurfaceMapUpdateResult>::failure(fusionUpdate.code,
                                                                       name(),
                                                                       fusionUpdate.error.reason,
                                                                       fusionUpdate.error.legacyCode);
        failure.value = std::move(update);
        return failure;
    }

    fusionEligibility_.recordIntegrated(request);
    if (eligibility.eligible) {
        rememberProjectiveReferenceFrame(request, true, true, false);
    }
    meshReferenceDirty_ = true;
    ++fusionIntegrationsSinceMeshRefresh_;
    SurfaceMapUpdateResult update = fusionUpdate.value;
    update.integrated = queuedFusionMapIntegration ||
                        deferredFinalFusionVolumeIntegration ||
                        (fusionUpdate.value.integrated &&
                         (!integrateReferenceMap ||
                          referenceUpdate.value.integrated));
    return TrackingResult<SurfaceMapUpdateResult>::success(std::move(update));
}

TrackingResult<SurfaceMapUpdateResult>
TrackingFusionSurfaceMap::updateTrackingReferenceOnly(
    const SurfaceMapIntegrationRequest& request)
{
    ScopedSeconds totalTimer(referenceSummary_.totalIntegrateSeconds);
    if (request.selectedFromGuideFrame) {
        recordGuideFrameAccepted();
    } else {
        resetGuideFrameConsecutiveCount();
    }
    auto residentUpdate = integrateResidentMapBackend(request);
    if (!residentUpdate) {
        return residentUpdate;
    }

    if (request.integrationMode ==
        SurfaceMapIntegrationMode::ReferenceOnlyProvisional) {
        rememberProjectiveReferenceFrame(
            request,
            false,
            provisionalReferenceCanInheritGrounding(request),
            true);
        SurfaceMapUpdateResult update;
        update.backendKind = referenceMap_.backendKind();
        update.frameId = request.frame != nullptr ? request.frame->frameId() : -1;
        update.status = TrackingStatusCode::Ok;
        update.integrated = false;
        update.integratedPointCount = 0;
        return TrackingResult<SurfaceMapUpdateResult>::success(std::move(update));
    }

    const FusionEligibilityDecision eligibility =
        fusionEligibility_.decide(request);
    const bool gateFusionMapIntegration =
        fusionEligibility_.options().gateFusionMapIntegration;
    const bool bypassGateForInsufficientPoints =
        !eligibility.eligible &&
        fusionEligibility_.options().bypassFusionMapGateForInsufficientPoints &&
        eligibility.reason == FusionEligibilityReason::InsufficientPoints;
    const bool bypassFusionMapGate =
        !eligibility.eligible &&
        (!gateFusionMapIntegration || bypassGateForInsufficientPoints);
    const bool trackingUpdateEligible = eligibility.eligible ||
                                        bypassFusionMapGate;
    const bool integrateReferenceMap =
        !referenceOptions_.pointMapUpdateFollowsFusionMap ||
        trackingUpdateEligible;

    TrackingResult<SurfaceMapUpdateResult> referenceUpdate;
    if (integrateReferenceMap) {
        ScopedSeconds timer(referenceSummary_.referenceMapIntegrateSeconds);
        referenceUpdate = referenceMap_.integrate(request);
        if (!referenceUpdate) {
            return referenceUpdate;
        }
    } else {
        ++referenceSummary_.skippedReferenceMapIntegrateCount;
        SurfaceMapUpdateResult skippedReferenceUpdate;
        skippedReferenceUpdate.backendKind = referenceMap_.backendKind();
        skippedReferenceUpdate.frameId =
            request.frame != nullptr ? request.frame->frameId() : -1;
        skippedReferenceUpdate.status = TrackingStatusCode::Ok;
        skippedReferenceUpdate.integrated = false;
        skippedReferenceUpdate.integratedPointCount = 0;
        referenceUpdate = TrackingResult<SurfaceMapUpdateResult>::success(
            std::move(skippedReferenceUpdate));
    }

    const bool integrateTrackingReferenceMap =
        dedicatedTrackingReferenceShouldIntegrate(request,
                                                 eligibility,
                                                 trackingUpdateEligible);
    TrackingResult<SurfaceMapUpdateResult> trackingReferenceUpdate =
        TrackingResult<SurfaceMapUpdateResult>::failure(
            TrackingStatusCode::NotImplemented,
            name(),
            "dedicated tracking-reference map was not evaluated");
    if (hasDedicatedTrackingReferenceMap() && integrateTrackingReferenceMap) {
        SurfaceMapIntegrationRequest trackingReferenceRequest = request;
        trackingReferenceRequest.integrationMode = SurfaceMapIntegrationMode::Full;
        trackingReferenceRequest.attribution = trackingReferenceAttribution(
            request,
            eligibility,
            trackingUpdateEligible,
            trackingReferenceMapIntegratedFrameCount_);
        const bool routineSupplementalTrackingReferenceUpdate =
            !trackingUpdateEligible &&
            eligibility.reason == FusionEligibilityReason::RoutineFusionCadence;
        if (referenceOptions_
                .deferRoutineCadenceTrackingReferenceGuideRefresh &&
            routineSupplementalTrackingReferenceUpdate) {
            trackingReferenceRequest.refreshReferenceGuide = false;
            ++referenceSummary_
                  .trackingReferenceMapRoutineGuideRefreshDeferredCount;
        }
        {
            ScopedSeconds detailTimer(
                referenceSummary_.trackingReferenceMapIntegrateSeconds);
            trackingReferenceUpdate =
                trackingReferenceMap_->integrate(trackingReferenceRequest);
        }
        if (trackingReferenceUpdate && trackingReferenceUpdate.value.integrated) {
            ++trackingReferenceMapIntegratedFrameCount_;
            ++referenceSummary_.trackingReferenceMapIntegrateCount;
            if (trackingUpdateEligible) {
                ++referenceSummary_
                      .trackingReferenceMapFusionAlignedIntegrateCount;
            } else if (eligibility.reason ==
                       FusionEligibilityReason::RoutineFusionCadence) {
                ++referenceSummary_
                      .trackingReferenceMapRoutineCadenceIntegrateCount;
            } else if (eligibility.reason == FusionEligibilityReason::LowOverlap &&
                       request.referenceSource == ReferenceSource::TsdfRaycast) {
                ++referenceSummary_
                      .trackingReferenceMapLowOverlapIntegrateCount;
            } else if (trackingReferenceMapIntegratedFrameCount_ <=
                       kTrackingReferenceBootstrapFrameCount) {
                ++referenceSummary_.trackingReferenceMapBootstrapIntegrateCount;
            } else {
                ++referenceSummary_.trackingReferenceMapOtherIntegrateCount;
            }
            if (!trackingUpdateEligible) {
                ++referenceSummary_
                      .trackingReferenceMapSupplementalIntegrateCount;
            }
            if (trackingReferenceMapIntegratedFrameCount_ >=
                kTrackingReferenceBootstrapFrameCount) {
                trackingReferenceMapReady_ = true;
            }
        }
    } else if (hasDedicatedTrackingReferenceMap()) {
        ++referenceSummary_.trackingReferenceMapSkippedCount;
    }

    if (!eligibility.eligible) {
        rememberProjectiveReferenceFrame(
            request,
            false,
            provisionalReferenceCanInheritGrounding(request),
            true);
    }
    if (!eligibility.eligible && !bypassFusionMapGate) {
        SurfaceMapUpdateResult update = referenceUpdate.value;
        update.backendKind = hasDedicatedTrackingReferenceMap()
                                 ? trackingReferenceMap_->backendKind()
                                 : referenceMap_.backendKind();
        update.status = TrackingStatusCode::Ok;
        update.integrated = false;
        update.integratedPointCount = 0;
        return TrackingResult<SurfaceMapUpdateResult>::success(std::move(update));
    }

    fusionEligibility_.recordIntegrated(request);
    if (eligibility.eligible) {
        rememberProjectiveReferenceFrame(request, true, true, false);
    }
    meshReferenceDirty_ = true;
    ++fusionIntegrationsSinceMeshRefresh_;

    SurfaceMapUpdateResult update =
        (trackingReferenceUpdate && trackingReferenceUpdate.value.integrated)
            ? trackingReferenceUpdate.value
            : referenceUpdate.value;
    update.backendKind = hasDedicatedTrackingReferenceMap()
                             ? trackingReferenceMap_->backendKind()
                             : referenceMap_.backendKind();
    update.status = TrackingStatusCode::Ok;
    update.integrated =
        (trackingReferenceUpdate && trackingReferenceUpdate.value.integrated) ||
        (referenceUpdate && referenceUpdate.value.integrated);
    return TrackingResult<SurfaceMapUpdateResult>::success(std::move(update));
}

TrackingResult<SurfaceMapReferenceResult> TrackingFusionSurfaceMap::buildReference(
    const SurfaceMapReferenceRequest& request)
{
    ScopedSeconds totalTimer(referenceSummary_.totalBuildReferenceSeconds);
    ++referenceSummary_.requestedCount;
    TrackingFusionReferenceFrameDiagnostic diagnostic;
    diagnostic.frameId = request.frameId;
    diagnostic.requestedSource = request.referenceSource;
    diagnostic.predictedPoseValid = request.predictedPoseValid;
    diagnostic.predictedPoseSource = request.predictedPoseSource;
    diagnostic.predictedPoseConfidence = request.predictedPoseConfidence;
    diagnostic.lastAcceptedPoseValid = request.lastAcceptedPoseValid;
    diagnostic.lastAcceptedFrameId = request.lastAcceptedFrameId;
    diagnostic.allowReferenceRescue = request.allowReferenceRescue;

    auto finishWithDiagnostic =
        [&](TrackingResult<SurfaceMapReferenceResult> result,
            TrackingFusionReferenceCandidate selectedCandidate)
            -> TrackingResult<SurfaceMapReferenceResult> {
        diagnostic.selectedCandidate = selectedCandidate;
        diagnostic.selectedStatus = result.code;
        if (result) {
            diagnostic.selectedSource = result.value.reference.source;
            ReferenceProvenance& provenance =
                result.value.reference.provenance;
            if (provenance.requestedSource == ReferenceSource::None) {
                provenance.requestedSource = request.referenceSource;
            }
            if (provenance.selectionKind == ReferenceSelectionKind::Unknown) {
                provenance.selectionKind =
                    diagnostic.pointMapDecision ==
                            TrackingFusionReferenceDecision::Fallback
                        ? ReferenceSelectionKind::Fallback
                        : ReferenceSelectionKind::Requested;
            }
            if (selectedCandidate ==
                TrackingFusionReferenceCandidate::MapProjective) {
                provenance.contributingFrameCount =
                    diagnostic.mapProjectiveFrameCount;
                provenance.groundedFrameCount =
                    diagnostic.mapProjectiveGroundedFrameCount;
                provenance.provisionalFrameCount =
                    diagnostic.mapProjectiveProvisionalFrameCount;
                provenance.pointCount = diagnostic.mapProjectivePointCount;
            }
            if (diagnostic.mapProjectiveDecision ==
                    TrackingFusionReferenceDecision::RiskRejected ||
                diagnostic.guideDecision ==
                    TrackingFusionReferenceDecision::RiskRejected) {
                provenance.riskRejected = true;
            }
            if (diagnostic.mapProjectiveDecision ==
                    TrackingFusionReferenceDecision::QualityRejected ||
                diagnostic.tsdfRaycastDecision ==
                    TrackingFusionReferenceDecision::QualityRejected ||
                diagnostic.guideDecision ==
                    TrackingFusionReferenceDecision::QualityRejected) {
                provenance.qualityRejected = true;
            }
            result.value.reference.selectedFromGuideFrame =
                selectedCandidate == TrackingFusionReferenceCandidate::GuideFrame;
        }
        referenceFrameDiagnostics_.push_back(diagnostic);
        return result;
    };

    auto finishGroundedReference =
        [&](TrackingResult<SurfaceMapReferenceResult> result,
            TrackingFusionReferenceCandidate selectedCandidate)
            -> TrackingResult<SurfaceMapReferenceResult> {
        if (result) {
            result.value.reference.supportsLargeUpdateRecovery = true;
        }
        return finishWithDiagnostic(std::move(result), selectedCandidate);
    };

    const bool meshRequested = request.referenceSource == ReferenceSource::None ||
                               request.referenceSource == ReferenceSource::MeshPatch ||
                               request.referenceSource == ReferenceSource::ProjectiveMapAssociation;
    TrackingResult<SurfaceMapReferenceResult> pointMapReference =
        TrackingResult<SurfaceMapReferenceResult>::failure(
            TrackingStatusCode::NotImplemented,
            name(),
            "point-map reference was not evaluated");
    bool pointMapEvaluated = false;
    TrackingResult<SurfaceMapReferenceResult> mapProjectiveRescueReference =
        TrackingResult<SurfaceMapReferenceResult>::failure(
            TrackingStatusCode::NotImplemented,
            name(),
            "map-projective rescue reference was not evaluated");
    bool mapProjectiveRescueAvailable = false;
    bool mapProjectiveDiagnosticOnlyPending = false;
    TrackingResult<SurfaceMapReferenceResult> tsdfRaycastRescueReference =
        TrackingResult<SurfaceMapReferenceResult>::failure(
            TrackingStatusCode::NotImplemented,
            name(),
            "TSDF raycast rescue reference was not evaluated");
    bool tsdfRaycastRescueAvailable = false;
    bool tsdfRaycastDiagnosticOnlyPending = false;
    auto recordPendingTsdfRaycastDiagnosticOnly = [&]() {
        if (tsdfRaycastDiagnosticOnlyPending) {
            ++referenceSummary_.tsdfRaycastDiagnosticOnlyCount;
            tsdfRaycastDiagnosticOnlyPending = false;
        }
    };
    auto recordPendingMapProjectiveDiagnosticOnly = [&]() {
        if (mapProjectiveDiagnosticOnlyPending) {
            ++referenceSummary_.mapProjectiveDiagnosticOnlyCount;
            mapProjectiveDiagnosticOnlyPending = false;
        }
    };
    auto getPointMapReference = [&]() -> TrackingResult<SurfaceMapReferenceResult>& {
        if (!pointMapEvaluated) {
            {
                ScopedSeconds timer(referenceSummary_.pointMapReferenceSeconds);
                pointMapReference = referenceMap_.buildReference(request);
            }
            recordPointMapReferenceQuality(pointMapReference);
            diagnostic.pointMapEvaluated = true;
            diagnostic.pointMapStatus = pointMapReference.code;
            diagnostic.pointMapDecision = TrackingFusionReferenceDecision::None;
            if (pointMapReference) {
                diagnostic.pointMapValidCount =
                    pointMapReference.value.reference.quality.validCount;
                diagnostic.pointMapOverlap =
                    pointMapReference.value.reference.quality.overlap;
            }
            pointMapEvaluated = true;
        }
        return pointMapReference;
    };
    auto returnPointMapFallback = [&]() -> TrackingResult<SurfaceMapReferenceResult> {
        recordPendingTsdfRaycastDiagnosticOnly();
        recordPendingMapProjectiveDiagnosticOnly();
        auto fallback = getPointMapReference();
        fallback.value.reference.source = ReferenceSource::ProjectiveMapAssociation;
        ReferenceProvenance& provenance = fallback.value.reference.provenance;
        provenance.requestedSource = request.referenceSource;
        provenance.selectionKind = ReferenceSelectionKind::Fallback;
        diagnostic.pointMapDecision = TrackingFusionReferenceDecision::Fallback;
        return finishWithDiagnostic(std::move(fallback),
                                    TrackingFusionReferenceCandidate::PointMap);
    };
    auto recordLegacyTsdfRaycastStats = [&]() {
        const auto* legacyTsdf =
            dynamic_cast<const LegacyOctreeTsdfBackend*>(&tsdfReferenceMap());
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
    };

    if (meshRequested) {
        {
            ScopedSeconds timer(referenceSummary_.meshRefreshSeconds);
            (void)refreshMeshReferenceIfNeeded();
        }
        if (referenceOptions_.useMeshPatchReferenceCandidate && meshReferenceAvailable_) {
            ++referenceSummary_.meshCandidateCount;
            diagnostic.meshEvaluated = true;
            if (!meshReferenceHasRequiredPose(request)) {
                ++referenceSummary_.meshMissingPoseRejectCount;
                diagnostic.meshDecision = TrackingFusionReferenceDecision::MissingContext;
            } else {
                SurfaceMapReferenceRequest meshRequest = request;
                meshRequest.referenceSource = ReferenceSource::MeshPatch;
                TrackingResult<SurfaceMapReferenceResult> meshReference;
                {
                    ScopedSeconds timer(referenceSummary_.meshReferenceSeconds);
                    meshReference = meshReferenceMap_.buildReference(meshRequest);
                }
                recordMeshReferenceQuality(meshReference);
                diagnostic.meshStatus = meshReference.code;
                if (meshReference) {
                    diagnostic.meshValidCount =
                        meshReference.value.reference.quality.validCount;
                    diagnostic.meshOverlap =
                        meshReference.value.reference.quality.overlap;
                    const bool comparePointMap =
                        referenceOptions_.maxMeshReferenceOverlapDropFromPointMap >= 0.0;
                    if (comparePointMap) {
                        (void)getPointMapReference();
                    }
                    const SurfaceMapReferenceResult* pointMapValue = nullptr;
                    if (comparePointMap) {
                        pointMapValue = pointMapReference ? &pointMapReference.value : nullptr;
                    }
                    const int qualityRejectBefore = referenceSummary_.meshQualityRejectCount;
                    const int pointMapBetterBefore =
                        referenceSummary_.meshPointMapBetterRejectCount;
                    if (meshReferencePassesQualityGate(meshReference.value, pointMapValue)) {
                        if (!referenceOptions_.selectMeshPatchReference) {
                            diagnostic.meshDecision =
                                TrackingFusionReferenceDecision::DiagnosticOnly;
                            ++referenceSummary_.meshDiagnosticOnlyCount;
                        } else {
                            diagnostic.meshDecision =
                                TrackingFusionReferenceDecision::Adopted;
                            ++referenceSummary_.meshReferenceCount;
                            recordPendingTsdfRaycastDiagnosticOnly();
                            return finishGroundedReference(
                                meshReference,
                                TrackingFusionReferenceCandidate::MeshPatch);
                        }
                    } else {
                        diagnostic.meshDecision =
                            referenceSummary_.meshPointMapBetterRejectCount >
                                    pointMapBetterBefore
                                ? TrackingFusionReferenceDecision::PointMapBetter
                                : referenceSummary_.meshQualityRejectCount >
                                          qualityRejectBefore
                                      ? TrackingFusionReferenceDecision::QualityRejected
                                      : TrackingFusionReferenceDecision::CandidateFailed;
                    }
                } else {
                    diagnostic.meshDecision =
                        TrackingFusionReferenceDecision::CandidateFailed;
                }
            }
        }
    }

    const bool explicitTsdfRaycastRequest =
        request.referenceSource == ReferenceSource::TsdfRaycast;
    const bool tsdfRaycastRequested = request.referenceSource == ReferenceSource::None ||
                                      explicitTsdfRaycastRequest ||
                                      request.referenceSource == ReferenceSource::ProjectiveMapAssociation;
    if (tsdfRaycastRequested && referenceOptions_.useTsdfRaycastReferenceCandidate) {
        ++referenceSummary_.tsdfRaycastCandidateCount;
        diagnostic.tsdfRaycastEvaluated = true;
        if (!tsdfRaycastReferenceHasRequiredContext(request)) {
            ++referenceSummary_.tsdfRaycastMissingContextRejectCount;
            diagnostic.tsdfRaycastDecision =
                TrackingFusionReferenceDecision::MissingContext;
        } else {
            SurfaceMapReferenceRequest raycastRequest = request;
            raycastRequest.referenceSource = ReferenceSource::TsdfRaycast;
            TrackingResult<SurfaceMapReferenceResult> raycastReference;
            recordTsdfRaycastBuildRequest(raycastRequest);
            {
                ScopedSeconds timer(
                    referenceSummary_.tsdfRaycastReferenceSeconds);
                raycastReference = tsdfReferenceMap().buildReference(raycastRequest);
            }
            recordLegacyTsdfRaycastStats();
            recordTsdfRaycastReferenceQuality(raycastReference);
            diagnostic.tsdfRaycastStatus = raycastReference.code;
            if (raycastReference) {
                diagnostic.tsdfRaycastValidCount =
                    raycastReference.value.reference.quality.validCount;
                diagnostic.tsdfRaycastSourceValidCount =
                    raycastReference.value.reference.quality.sourceValidCount;
                diagnostic.tsdfRaycastOverlap =
                    raycastReference.value.reference.quality.overlap;
                if (explicitTsdfRaycastRequest) {
                    const int raycastSupportCount = referenceSupportCount(
                        raycastReference.value.reference.quality);
                    if (raycastSupportCount <
                        referenceOptions_.minTsdfRaycastReferenceValidCount) {
                        ++referenceSummary_.tsdfRaycastLowSourceRejectCount;
                        diagnostic.tsdfRaycastDecision =
                            TrackingFusionReferenceDecision::LowSourceSupport;
                        ++referenceSummary_.pointMapFallbackCount;
                        return returnPointMapFallback();
                    }
                    if (raycastReference.value.reference.quality.overlap <
                        referenceOptions_.minTsdfRaycastReferenceOverlap) {
                        ++referenceSummary_.tsdfRaycastQualityRejectCount;
                        diagnostic.tsdfRaycastDecision =
                            TrackingFusionReferenceDecision::QualityRejected;
                        ++referenceSummary_.pointMapFallbackCount;
                        return returnPointMapFallback();
                    } else {
                        diagnostic.tsdfRaycastDecision =
                            TrackingFusionReferenceDecision::Adopted;
                        ++referenceSummary_.tsdfRaycastReferenceCount;
                        return finishGroundedReference(
                            raycastReference,
                            TrackingFusionReferenceCandidate::TsdfRaycast);
                    }
                }
                (void)getPointMapReference();
                const SurfaceMapReferenceResult* pointMapValue =
                    pointMapReference ? &pointMapReference.value : nullptr;
                const int qualityRejectBefore =
                    referenceSummary_.tsdfRaycastQualityRejectCount;
                const int lowSourceRejectBefore =
                    referenceSummary_.tsdfRaycastLowSourceRejectCount;
                const int pointMapBetterBefore =
                    referenceSummary_.tsdfRaycastPointMapBetterRejectCount;
                if (tsdfRaycastReferencePassesQualityGate(raycastReference.value,
                                                          pointMapValue,
                                                          request.allowReferenceRescue)) {
                    if (!referenceOptions_.selectTsdfRaycastReference) {
                        diagnostic.tsdfRaycastDecision =
                            TrackingFusionReferenceDecision::DiagnosticOnly;
                        if (request.allowReferenceRescue &&
                            referenceOptions_.allowTsdfRaycastReferenceRescue) {
                            tsdfRaycastRescueReference = raycastReference;
                            tsdfRaycastRescueReference.value.reference.provenance.requestedSource =
                                request.referenceSource;
                            tsdfRaycastRescueReference.value.reference.provenance.selectionKind =
                                ReferenceSelectionKind::Rescue;
                            tsdfRaycastRescueReference.value.reference.provenance.diagnosticOnly =
                                true;
                            tsdfRaycastRescueAvailable = true;
                            tsdfRaycastDiagnosticOnlyPending = true;
                        } else {
                            ++referenceSummary_.tsdfRaycastDiagnosticOnlyCount;
                        }
                    } else {
                        diagnostic.tsdfRaycastDecision =
                            TrackingFusionReferenceDecision::Adopted;
                        ++referenceSummary_.tsdfRaycastReferenceCount;
                        return finishGroundedReference(
                            raycastReference,
                            TrackingFusionReferenceCandidate::TsdfRaycast);
                    }
                } else {
                    const bool pointMapBetterRejected =
                        referenceSummary_.tsdfRaycastPointMapBetterRejectCount >
                        pointMapBetterBefore;
                    diagnostic.tsdfRaycastDecision =
                        pointMapBetterRejected
                            ? TrackingFusionReferenceDecision::PointMapBetter
                            : referenceSummary_.tsdfRaycastLowSourceRejectCount >
                                      lowSourceRejectBefore
                                  ? TrackingFusionReferenceDecision::LowSourceSupport
                                  : referenceSummary_.tsdfRaycastQualityRejectCount >
                                            qualityRejectBefore
                                        ? TrackingFusionReferenceDecision::QualityRejected
                                        : TrackingFusionReferenceDecision::CandidateFailed;
                    if (pointMapBetterRejected &&
                        request.referenceSource == ReferenceSource::TsdfRaycast &&
                        request.allowReferenceRescue &&
                        referenceOptions_.allowTsdfRaycastReferenceRescue) {
                        tsdfRaycastRescueReference = raycastReference;
                        tsdfRaycastRescueReference.value.reference.provenance.requestedSource =
                            request.referenceSource;
                        tsdfRaycastRescueReference.value.reference.provenance.selectionKind =
                            ReferenceSelectionKind::Rescue;
                        tsdfRaycastRescueReference.value.reference.provenance.diagnosticOnly =
                            !referenceOptions_.selectTsdfRaycastReference;
                        tsdfRaycastRescueAvailable = true;
                    }
                }
            } else {
                diagnostic.tsdfRaycastValidCount =
                    raycastReference.value.reference.quality.validCount;
                diagnostic.tsdfRaycastSourceValidCount =
                    raycastReference.value.reference.quality.sourceValidCount;
                diagnostic.tsdfRaycastOverlap =
                    raycastReference.value.reference.quality.overlap;
                if (raycastReference.code == TrackingStatusCode::InvalidInput) {
                    ++referenceSummary_.tsdfRaycastLowSourceRejectCount;
                    diagnostic.tsdfRaycastDecision =
                        TrackingFusionReferenceDecision::LowSourceSupport;
                } else {
                    diagnostic.tsdfRaycastDecision =
                        TrackingFusionReferenceDecision::CandidateFailed;
                }
            }
        }
    }

    const bool mapProjectiveRequested =
        request.referenceSource == ReferenceSource::None ||
        request.referenceSource == ReferenceSource::Cached ||
        request.referenceSource == ReferenceSource::ProjectiveMapAssociation;
    if (mapProjectiveRequested && referenceOptions_.useMapProjectiveReferenceCandidate) {
        ++referenceSummary_.mapProjectiveCandidateCount;
        diagnostic.mapProjectiveEvaluated = true;
        if (!mapProjectiveReferenceHasRequiredContext(request)) {
            ++referenceSummary_.mapProjectiveMissingContextRejectCount;
            diagnostic.mapProjectiveDecision =
                TrackingFusionReferenceDecision::MissingContext;
        } else if (!mapProjectiveReferencePassesRiskGate(request)) {
            diagnostic.mapProjectiveDecision =
                TrackingFusionReferenceDecision::RiskRejected;
            diagnostic.mapProjectiveStepMm =
                referenceSummary_.lastMapProjectivePredictedStepMm;
            diagnostic.mapProjectiveStepRad =
                referenceSummary_.lastMapProjectivePredictedRotationRad;
            // Risk gate counters are updated by mapProjectiveReferencePassesRiskGate().
        } else {
            TrackingResult<SurfaceMapReferenceResult> mapProjectiveReference;
            {
                ScopedSeconds timer(
                    referenceSummary_.mapProjectiveReferenceSeconds);
                mapProjectiveReference = buildMapProjectiveReference(request);
            }
            recordMapProjectiveReferenceQuality(mapProjectiveReference);
            diagnostic.mapProjectiveStatus = mapProjectiveReference.code;
            diagnostic.mapProjectiveFrameCount =
                referenceSummary_.lastMapProjectiveFrameCount;
            diagnostic.mapProjectiveFusionEligibleFrameCount =
                referenceSummary_.lastMapProjectiveFusionEligibleFrameCount;
            diagnostic.mapProjectiveGroundedFrameCount =
                referenceSummary_.lastMapProjectiveGroundedFrameCount;
            diagnostic.mapProjectiveProvisionalFrameCount =
                referenceSummary_.lastMapProjectiveProvisionalFrameCount;
            diagnostic.mapProjectivePointCount =
                referenceSummary_.lastMapProjectivePointCount;
            diagnostic.mapProjectiveStepMm =
                referenceSummary_.lastMapProjectivePredictedStepMm;
            diagnostic.mapProjectiveStepRad =
                referenceSummary_.lastMapProjectivePredictedRotationRad;
            if (mapProjectiveReference) {
                diagnostic.mapProjectiveValidCount =
                    mapProjectiveReference.value.reference.quality.validCount;
                diagnostic.mapProjectiveOverlap =
                    mapProjectiveReference.value.reference.quality.overlap;
                const bool comparePointMap =
                    referenceOptions_.maxMapProjectiveReferenceOverlapDropFromPointMap >= 0.0;
                if (comparePointMap) {
                    (void)getPointMapReference();
                }
                const SurfaceMapReferenceResult* pointMapValue = nullptr;
                if (comparePointMap) {
                    pointMapValue = pointMapReference ? &pointMapReference.value : nullptr;
                }
                const int qualityRejectBefore =
                    referenceSummary_.mapProjectiveQualityRejectCount;
                const int pointMapBetterBefore =
                    referenceSummary_.mapProjectivePointMapBetterRejectCount;
                if (mapProjectiveReferencePassesQualityGate(mapProjectiveReference.value,
                                                            pointMapValue)) {
                    if (!referenceOptions_.selectMapProjectiveReference) {
                        diagnostic.mapProjectiveDecision =
                            TrackingFusionReferenceDecision::DiagnosticOnly;
                        if (request.allowReferenceRescue &&
                            referenceOptions_.allowMapProjectiveReferenceRescue) {
                            mapProjectiveRescueReference = mapProjectiveReference;
                            ReferenceProvenance& provenance =
                                mapProjectiveRescueReference.value.reference.provenance;
                            provenance.requestedSource = request.referenceSource;
                            provenance.selectionKind = ReferenceSelectionKind::Rescue;
                            provenance.diagnosticOnly = true;
                            provenance.contributingFrameCount =
                                diagnostic.mapProjectiveFrameCount;
                            provenance.groundedFrameCount =
                                diagnostic.mapProjectiveGroundedFrameCount;
                            provenance.provisionalFrameCount =
                                diagnostic.mapProjectiveProvisionalFrameCount;
                            provenance.pointCount =
                                diagnostic.mapProjectivePointCount;
                            mapProjectiveRescueAvailable = true;
                            mapProjectiveDiagnosticOnlyPending = true;
                        } else {
                            ++referenceSummary_.mapProjectiveDiagnosticOnlyCount;
                        }
                    } else {
                        diagnostic.mapProjectiveDecision =
                            TrackingFusionReferenceDecision::Adopted;
                        ++referenceSummary_.mapProjectiveReferenceCount;
                        recordPendingTsdfRaycastDiagnosticOnly();
                        return finishGroundedReference(
                            mapProjectiveReference,
                            TrackingFusionReferenceCandidate::MapProjective);
                    }
                } else {
                    diagnostic.mapProjectiveDecision =
                        referenceSummary_.mapProjectivePointMapBetterRejectCount >
                                pointMapBetterBefore
                            ? TrackingFusionReferenceDecision::PointMapBetter
                            : referenceSummary_.mapProjectiveQualityRejectCount >
                                      qualityRejectBefore
                                  ? TrackingFusionReferenceDecision::QualityRejected
                                  : TrackingFusionReferenceDecision::CandidateFailed;
                }
            } else {
                ++referenceSummary_.mapProjectiveFusionContextRejectCount;
                diagnostic.mapProjectiveDecision =
                    TrackingFusionReferenceDecision::CandidateFailed;
            }
        }
    }

    const bool guideRequested = request.referenceSource == ReferenceSource::None ||
                                request.referenceSource == ReferenceSource::Cached ||
                                request.referenceSource == ReferenceSource::ProjectiveMapAssociation;
    if (guideRequested && referenceOptions_.useGuideFrameReferenceCandidate) {
        ++referenceSummary_.guideFrameCandidateCount;
        diagnostic.guideEvaluated = true;
        if (!guideFrameReferenceHasRequiredContext(request)) {
            ++referenceSummary_.guideFrameMissingContextRejectCount;
            diagnostic.guideDecision =
                TrackingFusionReferenceDecision::MissingContext;
        } else {
            const GuideFrameRiskGateResult guideRisk =
                evaluateGuideFrameReferenceRiskGate(request);
            bool rescueFusionRisk = false;
            if (guideRisk == GuideFrameRiskGateResult::FusionRiskRejected &&
                referenceOptions_.allowGuideFrameFusionRiskRescue) {
                auto& pointMap = getPointMapReference();
                const SurfaceMapReferenceResult* pointMapValue =
                    pointMap ? &pointMap.value : nullptr;
                rescueFusionRisk =
                    guideFrameFusionRiskRescueAllowed(pointMapValue);
            }
            if (guideRisk != GuideFrameRiskGateResult::Accepted &&
                guideRisk != GuideFrameRiskGateResult::StaleRestartRecoveryAccepted &&
                !rescueFusionRisk) {
                diagnostic.guideDecision =
                    TrackingFusionReferenceDecision::RiskRejected;
                diagnostic.guideStepMm =
                    referenceSummary_.lastGuideFramePredictedStepMm;
                diagnostic.guideStepRad =
                    referenceSummary_.lastGuideFramePredictedRotationRad;
                diagnostic.guideConsecutive =
                    referenceSummary_.lastGuideFrameConsecutiveCount;
                if (guideRisk == GuideFrameRiskGateResult::PoseStepRejected) {
                    ++referenceSummary_.guideFramePoseStepRejectCount;
                } else if (guideRisk ==
                           GuideFrameRiskGateResult::FusionRiskRejected) {
                    ++referenceSummary_.guideFrameFusionRiskRejectCount;
                } else if (guideRisk ==
                           GuideFrameRiskGateResult::ConsecutiveRejected) {
                    ++referenceSummary_.guideFrameConsecutiveRejectCount;
                }
            } else {
                const bool guideStaleRestartBypass =
                    guideRisk == GuideFrameRiskGateResult::StaleRestartRecoveryAccepted;
                if (guideStaleRestartBypass) {
                    diagnostic.guideStaleRestartRecovery = true;
                    ++referenceSummary_.guideFrameStaleRestartBypassCount;
                }
                TrackingResult<SurfaceMapReferenceResult> guideReference;
                {
                    ScopedSeconds timer(
                        referenceSummary_.guideFrameReferenceSeconds);
                    guideReference = buildGuideFrameReference(request);
                }
                recordGuideFrameReferenceQuality(guideReference);
                diagnostic.guideStatus = guideReference.code;
                diagnostic.guideStepMm =
                    referenceSummary_.lastGuideFramePredictedStepMm;
                diagnostic.guideStepRad =
                    referenceSummary_.lastGuideFramePredictedRotationRad;
                diagnostic.guideConsecutive =
                    referenceSummary_.lastGuideFrameConsecutiveCount;
                if (guideReference) {
                    diagnostic.guideValidCount =
                        guideReference.value.reference.quality.validCount;
                    diagnostic.guideOverlap =
                        guideReference.value.reference.quality.overlap;
                    const bool comparePointMap =
                        referenceOptions_.maxGuideFrameReferenceOverlapDropFromPointMap >= 0.0;
                    if (comparePointMap) {
                        (void)getPointMapReference();
                    }
                    const SurfaceMapReferenceResult* pointMapValue = nullptr;
                    if (comparePointMap) {
                        pointMapValue =
                            pointMapReference ? &pointMapReference.value : nullptr;
                    }
                    const int qualityRejectBefore =
                        referenceSummary_.guideFrameQualityRejectCount;
                    const int pointMapBetterBefore =
                        referenceSummary_.guideFramePointMapBetterRejectCount;
                    if (guideFrameReferencePassesQualityGate(guideReference.value,
                                                             pointMapValue)) {
                        if (!referenceOptions_.selectGuideFrameReference) {
                            diagnostic.guideDecision =
                                TrackingFusionReferenceDecision::DiagnosticOnly;
                            ++referenceSummary_.guideFrameDiagnosticOnlyCount;
                            ++referenceSummary_.pointMapFallbackCount;
                            return returnPointMapFallback();
                        }
                        diagnostic.guideDecision =
                            TrackingFusionReferenceDecision::Adopted;
                        ++referenceSummary_.guideFrameReferenceCount;
                        if (guideStaleRestartBypass) {
                            ++referenceSummary_.guideFrameStaleRestartRecoveryCount;
                        }
                        recordPendingTsdfRaycastDiagnosticOnly();
                        recordPendingMapProjectiveDiagnosticOnly();
                        return finishGroundedReference(
                            guideReference,
                            TrackingFusionReferenceCandidate::GuideFrame);
                    }
                    diagnostic.guideDecision =
                        referenceSummary_.guideFramePointMapBetterRejectCount >
                                pointMapBetterBefore
                            ? TrackingFusionReferenceDecision::PointMapBetter
                            : referenceSummary_.guideFrameQualityRejectCount >
                                      qualityRejectBefore
                                  ? TrackingFusionReferenceDecision::QualityRejected
                                  : TrackingFusionReferenceDecision::CandidateFailed;
                } else {
                    diagnostic.guideDecision =
                        TrackingFusionReferenceDecision::CandidateFailed;
                }
            }
        }
    }

    if (tsdfRaycastRescueAvailable) {
        diagnostic.tsdfRaycastDecision =
            TrackingFusionReferenceDecision::Adopted;
        tsdfRaycastDiagnosticOnlyPending = false;
        ++referenceSummary_.tsdfRaycastReferenceCount;
        recordPendingMapProjectiveDiagnosticOnly();
        return finishGroundedReference(
            tsdfRaycastRescueReference,
            TrackingFusionReferenceCandidate::TsdfRaycast);
    }

    if (mapProjectiveRescueAvailable) {
        diagnostic.mapProjectiveDecision =
            TrackingFusionReferenceDecision::Adopted;
        ++referenceSummary_.mapProjectiveReferenceCount;
        return finishGroundedReference(
            mapProjectiveRescueReference,
            TrackingFusionReferenceCandidate::MapProjective);
    }

    ++referenceSummary_.pointMapFallbackCount;
    return returnPointMapFallback();
}

TrackingResult<SurfaceMapMeshResult> TrackingFusionSurfaceMap::extractMesh()
{
    if (referenceOptions_.useTrackingReferenceMapForDeferredFinalMesh &&
        referenceOptions_.deferFinalFusionVolumeAfterTrackingReferenceReady &&
        hasDedicatedTrackingReferenceMap() &&
        trackingReferenceMapReady_) {
        const int discardedPending =
            static_cast<int>(deferredFinalFusionVolumeQueue_.size());
        if (discardedPending > 0) {
            referenceSummary_
                .deferredFinalFusionVolumeDiscardedForTrackingReferenceMeshCount +=
                discardedPending;
            deferredFinalFusionVolumeQueue_.clear();
            referenceSummary_.deferredFinalFusionVolumePendingCount = 0;
        }
        return trackingReferenceMap_->extractMesh();
    }

    const TrackingStatusCode deferredFlushStatus =
        flushDeferredFinalFusionVolumeIntegrations();
    if (deferredFlushStatus != TrackingStatusCode::Ok) {
        SurfaceMapMeshResult mesh;
        mesh.backendKind = fusionMap_.backendKind();
        mesh.status = deferredFlushStatus;
        auto failure = TrackingResult<SurfaceMapMeshResult>::failure(
            deferredFlushStatus,
            name(),
            "deferred final-fusion volume integration failed");
        failure.value = std::move(mesh);
        return failure;
    }
    const TrackingStatusCode drainStatus = drainAsyncFusionMapIntegrations();
    if (drainStatus != TrackingStatusCode::Ok) {
        SurfaceMapMeshResult mesh;
        mesh.backendKind = fusionMap_.backendKind();
        mesh.status = drainStatus;
        auto failure = TrackingResult<SurfaceMapMeshResult>::failure(
            drainStatus,
            name(),
            asyncFusionFailureReason_.empty()
                ? "async fusion map integration failed"
                : asyncFusionFailureReason_);
        failure.value = std::move(mesh);
        return failure;
    }
    if (residentMapBackend_ != nullptr &&
        residentMapBackend_->support().outputFusionProjection) {
        return residentMapBackend_->projectOutputSurface();
    }
    if (referenceOptions_.useTrackingReferenceMapForFinalMesh &&
        hasDedicatedTrackingReferenceMap()) {
        return trackingReferenceMap_->extractMesh();
    }
    std::lock_guard<std::mutex> lock(fusionMapMutex_);
    return fusionMap_.extractMesh();
}

SurfaceMap& TrackingFusionSurfaceMap::referenceMap() noexcept
{
    return referenceMap_;
}

const SurfaceMap& TrackingFusionSurfaceMap::referenceMap() const noexcept
{
    return referenceMap_;
}

SurfaceMap& TrackingFusionSurfaceMap::fusionMap() noexcept
{
    return fusionMap_;
}

const SurfaceMap& TrackingFusionSurfaceMap::fusionMap() const noexcept
{
    return fusionMap_;
}

bool TrackingFusionSurfaceMap::hasDedicatedTrackingReferenceMap() const noexcept
{
    return referenceOptions_.useDedicatedTrackingReferenceTsdfMap &&
           trackingReferenceMap_ != nullptr &&
           trackingReferenceMap_ != &fusionMap_;
}

bool TrackingFusionSurfaceMap::canUseTrackingReferenceMapForFinalMesh()
    const noexcept
{
    return hasDedicatedTrackingReferenceMap() &&
           (referenceOptions_.useTrackingReferenceMapForFinalMesh ||
            (referenceOptions_.deferFinalFusionVolumeAfterTrackingReferenceReady &&
             referenceOptions_.useTrackingReferenceMapForDeferredFinalMesh));
}

bool TrackingFusionSurfaceMap::shouldQueueFusionMapIntegration() const noexcept
{
    return referenceOptions_.asyncFusionMapIntegration &&
           hasDedicatedTrackingReferenceMap() &&
           trackingReferenceMapReady_;
}

bool TrackingFusionSurfaceMap::shouldDeferFinalFusionVolumeIntegration(
    const SurfaceMapIntegrationRequest& request) const noexcept
{
    return referenceOptions_.deferFinalFusionVolumeAfterTrackingReferenceReady &&
           !referenceOptions_.asyncFusionMapIntegration &&
           !referenceOptions_.useTrackingReferenceMapForFinalMesh &&
           hasDedicatedTrackingReferenceMap() &&
           trackingReferenceMapReady_ &&
           trackingReferenceMapIntegratedFrameCount_ >
               kTrackingReferenceBootstrapFrameCount &&
           request.frame != nullptr &&
           request.integrationMode == SurfaceMapIntegrationMode::Full &&
           request.poseValid;
}

TrackingResult<SurfaceMapUpdateResult>
TrackingFusionSurfaceMap::enqueueFusionMapIntegration(
    const SurfaceMapIntegrationRequest& request,
    const SurfaceMapUpdateResult& fallbackUpdate)
{
    if (request.frame == nullptr) {
        auto failure = TrackingResult<SurfaceMapUpdateResult>::failure(
            TrackingStatusCode::InvalidInput,
            name(),
            "async fusion map integration requires a frame");
        failure.value = fallbackUpdate;
        return failure;
    }

    PendingFusionMapIntegration pending;
    auto* legacyFusionBackend =
        dynamic_cast<LegacyOctreeTsdfBackend*>(&fusionMap_);
    if (legacyFusionBackend != nullptr) {
        TrackingResult<SurfaceMapUpdateResult> preparedUpdate;
        {
            ScopedSeconds totalTimer(referenceSummary_.fusionMapIntegrateSeconds);
            ScopedSeconds detailTimer(
                referenceSummary_.finalFusionMapIntegrateSeconds);
            std::lock_guard<std::mutex> lock(fusionMapMutex_);
            preparedUpdate = legacyFusionBackend->prepareDeferredFusion(request);
        }
        if (!preparedUpdate) {
            return preparedUpdate;
        }
        pending.flushPreparedLegacyFusion = true;
        pending.request = request;
        pending.request.frame = nullptr;
        pending.request.orderedReferenceFrame = nullptr;
        pending.request.orderedReferencePoseValid = false;
        pending.request.orderedReferenceNativeView = nullptr;
        pending.request.orderedReferenceNativeViewKind =
            ReferenceNativeViewKind::None;
        pending.request.refreshReferenceGuide = false;
    } else {
        auto retainedFrame = retainSurfaceFrame(*request.frame);
        if (!retainedFrame.has_value()) {
            TrackingResult<SurfaceMapUpdateResult> syncUpdate;
            {
                ScopedSeconds totalTimer(referenceSummary_.fusionMapIntegrateSeconds);
                ScopedSeconds detailTimer(
                    referenceSummary_.finalFusionMapIntegrateSeconds);
                std::lock_guard<std::mutex> lock(fusionMapMutex_);
                syncUpdate = fusionMap_.integrate(request);
            }
            return syncUpdate;
        }

        pending.retainedFrame = std::move(retainedFrame.value());
        pending.request = request;
        pending.request.frame = nullptr;
        pending.request.orderedReferenceFrame = nullptr;
        pending.request.orderedReferencePoseValid = false;
        pending.request.orderedReferenceNativeView = nullptr;
        pending.request.orderedReferenceNativeViewKind =
            ReferenceNativeViewKind::None;
        pending.request.refreshReferenceGuide = false;
    }

    {
        ScopedSeconds timer(referenceSummary_.asyncFusionMapEnqueueSeconds);
        std::unique_lock<std::mutex> lock(asyncFusionMutex_);
        if (!asyncFusionWorker_.joinable()) {
            asyncFusionStopRequested_ = false;
            asyncFusionWorker_ =
                std::thread(&TrackingFusionSurfaceMap::asyncFusionWorkerLoop,
                            this);
        }
        const std::size_t maxQueueSize =
            static_cast<std::size_t>(
                std::max(referenceOptions_.maxAsyncFusionMapQueueSize, 1));
        asyncFusionCv_.wait(lock, [&]() {
            return asyncFusionQueue_.size() < maxQueueSize ||
                   asyncFusionFailed_;
        });
        if (asyncFusionFailed_) {
            auto failure = TrackingResult<SurfaceMapUpdateResult>::failure(
                asyncFusionFailureCode_,
                name(),
                asyncFusionFailureReason_.empty()
                    ? "async fusion map integration failed"
                    : asyncFusionFailureReason_);
            failure.value = fallbackUpdate;
            return failure;
        }
        asyncFusionQueue_.push_back(std::move(pending));
        ++referenceSummary_.asyncFusionMapQueuedCount;
    }
    asyncFusionCv_.notify_all();

    SurfaceMapUpdateResult queuedUpdate = fallbackUpdate;
    queuedUpdate.backendKind = fusionMap_.backendKind();
    queuedUpdate.status = TrackingStatusCode::Ok;
    queuedUpdate.integrated = true;
    queuedUpdate.integratedPointCount = request.frameValidPointCount;
    return TrackingResult<SurfaceMapUpdateResult>::success(
        std::move(queuedUpdate));
}

TrackingResult<SurfaceMapUpdateResult>
TrackingFusionSurfaceMap::deferFinalFusionVolumeIntegration(
    const SurfaceMapIntegrationRequest& request,
    const SurfaceMapUpdateResult& fallbackUpdate)
{
    if (request.frame == nullptr) {
        auto failure = TrackingResult<SurfaceMapUpdateResult>::failure(
            TrackingStatusCode::InvalidInput,
            name(),
            "deferred final-fusion volume integration requires a frame");
        failure.value = fallbackUpdate;
        return failure;
    }

    auto retainedFrame = retainSurfaceFrame(*request.frame);
    if (!retainedFrame.has_value()) {
        TrackingResult<SurfaceMapUpdateResult> syncUpdate;
        {
            ScopedSeconds totalTimer(referenceSummary_.fusionMapIntegrateSeconds);
            ScopedSeconds detailTimer(
                referenceSummary_.finalFusionMapIntegrateSeconds);
            std::lock_guard<std::mutex> lock(fusionMapMutex_);
            syncUpdate = fusionMap_.integrate(request);
        }
        return syncUpdate;
    }

    PendingFusionMapIntegration pending;
    pending.retainedFrame = std::move(retainedFrame.value());
    pending.request = request;
    pending.request.frame = nullptr;
    pending.request.orderedReferenceFrame = nullptr;
    pending.request.orderedReferencePoseValid = false;
    pending.request.orderedReferenceNativeView = nullptr;
    pending.request.orderedReferenceNativeViewKind =
        ReferenceNativeViewKind::None;
    pending.request.refreshReferenceGuide = false;
    deferredFinalFusionVolumeQueue_.push_back(std::move(pending));
    ++referenceSummary_.deferredFinalFusionVolumeQueuedCount;
    referenceSummary_.deferredFinalFusionVolumePendingCount =
        static_cast<int>(deferredFinalFusionVolumeQueue_.size());

    SurfaceMapUpdateResult deferredUpdate = fallbackUpdate;
    deferredUpdate.backendKind = fusionMap_.backendKind();
    deferredUpdate.status = TrackingStatusCode::Ok;
    deferredUpdate.integrated = true;
    deferredUpdate.integratedPointCount = request.frameValidPointCount;
    return TrackingResult<SurfaceMapUpdateResult>::success(
        std::move(deferredUpdate));
}

TrackingStatusCode
TrackingFusionSurfaceMap::flushDeferredFinalFusionVolumeIntegrations()
{
    while (!deferredFinalFusionVolumeQueue_.empty()) {
        PendingFusionMapIntegration pending =
            std::move(deferredFinalFusionVolumeQueue_.front());
        deferredFinalFusionVolumeQueue_.pop_front();
        referenceSummary_.deferredFinalFusionVolumePendingCount =
            static_cast<int>(deferredFinalFusionVolumeQueue_.size());

        auto* legacyFusionBackend =
            dynamic_cast<LegacyOctreeTsdfBackend*>(&fusionMap_);
        TrackingResult<SurfaceMapUpdateResult> update;
        {
            ScopedSeconds flushTimer(
                referenceSummary_.deferredFinalFusionVolumeFlushSeconds);
            ScopedSeconds totalTimer(referenceSummary_.fusionMapIntegrateSeconds);
            ScopedSeconds detailTimer(
                referenceSummary_.finalFusionMapIntegrateSeconds);
            std::lock_guard<std::mutex> lock(fusionMapMutex_);
            if (pending.flushPreparedLegacyFusion) {
                if (legacyFusionBackend == nullptr) {
                    update = TrackingResult<SurfaceMapUpdateResult>::failure(
                        TrackingStatusCode::InvalidInput,
                        name(),
                        "deferred legacy fusion backend is unavailable");
                } else {
                    update = legacyFusionBackend->flushDeferredFusion(
                        SurfaceMapIntegrationAttribution::FinalFusion);
                }
            } else {
                pending.request.frame = &pending.retainedFrame.frame;
                update = fusionMap_.integrate(pending.request);
            }
        }
        if (!update || !update.value.integrated) {
            ++referenceSummary_.deferredFinalFusionVolumeFailedCount;
            return update.code;
        }
        ++referenceSummary_.deferredFinalFusionVolumeFlushedCount;
    }
    return TrackingStatusCode::Ok;
}

TrackingStatusCode TrackingFusionSurfaceMap::drainAsyncFusionMapIntegrations()
{
    std::unique_lock<std::mutex> lock(asyncFusionMutex_);
    asyncFusionCv_.wait(lock, [&]() {
        return asyncFusionQueue_.empty() && !asyncFusionWorkerActive_;
    });
    return asyncFusionFailed_ ? asyncFusionFailureCode_ : TrackingStatusCode::Ok;
}

void TrackingFusionSurfaceMap::stopAsyncFusionWorker() noexcept
{
    (void)drainAsyncFusionMapIntegrations();
    {
        std::lock_guard<std::mutex> lock(asyncFusionMutex_);
        asyncFusionStopRequested_ = true;
    }
    asyncFusionCv_.notify_all();
    if (asyncFusionWorker_.joinable()) {
        asyncFusionWorker_.join();
    }
}

void TrackingFusionSurfaceMap::asyncFusionWorkerLoop()
{
    for (;;) {
        PendingFusionMapIntegration pending;
        {
            std::unique_lock<std::mutex> lock(asyncFusionMutex_);
            asyncFusionCv_.wait(lock, [&]() {
                return asyncFusionStopRequested_ ||
                       !asyncFusionQueue_.empty();
            });
            if (asyncFusionQueue_.empty()) {
                if (asyncFusionStopRequested_) {
                    return;
                }
                continue;
            }
            pending = std::move(asyncFusionQueue_.front());
            asyncFusionQueue_.pop_front();
            asyncFusionWorkerActive_ = true;
        }
        asyncFusionCv_.notify_all();

        TrackingResult<SurfaceMapUpdateResult> update;
        if (pending.flushPreparedLegacyFusion) {
            ScopedSeconds detailTimer(
                referenceSummary_.finalFusionMapIntegrateSeconds);
            ScopedSeconds timer(referenceSummary_.asyncFusionMapWorkerSeconds);
            std::lock_guard<std::mutex> lock(fusionMapMutex_);
            auto* legacyFusionBackend =
                dynamic_cast<LegacyOctreeTsdfBackend*>(&fusionMap_);
            if (legacyFusionBackend == nullptr) {
                update = TrackingResult<SurfaceMapUpdateResult>::failure(
                    TrackingStatusCode::InvalidInput,
                    name(),
                    "async legacy deferred fusion backend is unavailable");
            } else {
                update = legacyFusionBackend->flushDeferredFusion(
                    SurfaceMapIntegrationAttribution::FinalFusion);
            }
        } else {
            pending.request.frame = &pending.retainedFrame.frame;
            ScopedSeconds detailTimer(
                referenceSummary_.finalFusionMapIntegrateSeconds);
            ScopedSeconds timer(referenceSummary_.asyncFusionMapWorkerSeconds);
            std::lock_guard<std::mutex> lock(fusionMapMutex_);
            update = fusionMap_.integrate(pending.request);
        }

        {
            std::lock_guard<std::mutex> lock(asyncFusionMutex_);
            if (update && update.value.integrated) {
                ++referenceSummary_.asyncFusionMapIntegratedCount;
            } else {
                ++referenceSummary_.asyncFusionMapFailedCount;
                asyncFusionFailed_ = true;
                asyncFusionFailureCode_ = update.code;
                asyncFusionFailureReason_ = update.error.reason;
            }
            asyncFusionWorkerActive_ = false;
        }
        asyncFusionCv_.notify_all();
    }
}

bool TrackingFusionSurfaceMap::dedicatedTrackingReferenceShouldIntegrate(
    const SurfaceMapIntegrationRequest& request,
    const FusionEligibilityDecision& eligibility,
    bool willIntegrateFusionMap) const noexcept
{
    if (!hasDedicatedTrackingReferenceMap()) {
        return false;
    }
    if (willIntegrateFusionMap) {
        return true;
    }
    if (request.frame == nullptr || !request.poseValid ||
        !request.alignmentStable) {
        return false;
    }
    if (eligibility.reason == FusionEligibilityReason::RoutineFusionCadence) {
        return referenceOptions_.integrateRoutineCadenceTrackingReferenceMap;
    }
    if (eligibility.reason == FusionEligibilityReason::LowOverlap &&
        request.referenceSource == ReferenceSource::TsdfRaycast) {
        return true;
    }
    if (trackingReferenceMapIntegratedFrameCount_ >=
        kTrackingReferenceBootstrapFrameCount) {
        return false;
    }
    return canBootstrapTrackingReferenceFromSkippedFusion(eligibility.reason);
}

SurfaceMap& TrackingFusionSurfaceMap::tsdfReferenceMap() noexcept
{
    if (hasDedicatedTrackingReferenceMap() && trackingReferenceMapReady_) {
        return *trackingReferenceMap_;
    }
    return fusionMap_;
}

const SurfaceMap& TrackingFusionSurfaceMap::tsdfReferenceMap() const noexcept
{
    if (hasDedicatedTrackingReferenceMap() && trackingReferenceMapReady_) {
        return *trackingReferenceMap_;
    }
    return fusionMap_;
}

const FusionEligibilitySummary&
TrackingFusionSurfaceMap::fusionEligibilitySummary() const noexcept
{
    return fusionEligibility_.summary();
}

const FusionEligibilityOptions&
TrackingFusionSurfaceMap::fusionEligibilityOptions() const noexcept
{
    return fusionEligibility_.options();
}

const TrackingFusionReferenceSummary&
TrackingFusionSurfaceMap::referenceSummary() const noexcept
{
    return referenceSummary_;
}

const TrackingFusionReferenceOptions&
TrackingFusionSurfaceMap::referenceOptions() const noexcept
{
    return referenceOptions_;
}

const std::vector<TrackingFusionReferenceFrameDiagnostic>&
TrackingFusionSurfaceMap::referenceFrameDiagnostics() const noexcept
{
    return referenceFrameDiagnostics_;
}

void TrackingFusionSurfaceMap::setResidentMapBackend(
    TrackingResidentMapBackend* backend) noexcept
{
    residentMapBackend_ = backend;
}

void TrackingFusionSurfaceMap::setUseMeshPatchReferenceCandidate(bool useCandidate) noexcept
{
    referenceOptions_.useMeshPatchReferenceCandidate = useCandidate;
}

bool TrackingFusionSurfaceMap::usesMeshPatchReferenceCandidate() const noexcept
{
    return referenceOptions_.useMeshPatchReferenceCandidate;
}

void TrackingFusionSurfaceMap::recordPointMapReferenceQuality(
    const TrackingResult<SurfaceMapReferenceResult>& reference) noexcept
{
    if (!reference) {
        referenceSummary_.lastPointMapReferenceValidCount = 0;
        referenceSummary_.lastPointMapReferenceOverlap = 0.0;
        return;
    }
    referenceSummary_.lastPointMapReferenceValidCount =
        reference.value.reference.quality.validCount;
    referenceSummary_.lastPointMapReferenceOverlap =
        reference.value.reference.quality.overlap;
}

void TrackingFusionSurfaceMap::recordMeshReferenceQuality(
    const TrackingResult<SurfaceMapReferenceResult>& reference) noexcept
{
    if (!reference) {
        referenceSummary_.lastMeshReferenceValidCount = 0;
        referenceSummary_.lastMeshReferenceOverlap = 0.0;
        return;
    }
    referenceSummary_.lastMeshReferenceValidCount =
        reference.value.reference.quality.validCount;
    referenceSummary_.lastMeshReferenceOverlap =
        reference.value.reference.quality.overlap;
}

void TrackingFusionSurfaceMap::recordTsdfRaycastReferenceQuality(
    const TrackingResult<SurfaceMapReferenceResult>& reference) noexcept
{
    const ReferenceQuality& quality = reference.value.reference.quality;
    if (!reference) {
        referenceSummary_.lastTsdfRaycastReferenceValidCount =
            quality.validCount;
        referenceSummary_.lastTsdfRaycastReferenceSourceValidCount =
            quality.sourceValidCount;
        referenceSummary_.lastTsdfRaycastReferenceOverlap = quality.overlap;
        return;
    }
    referenceSummary_.lastTsdfRaycastReferenceValidCount =
        quality.validCount;
    referenceSummary_.lastTsdfRaycastReferenceSourceValidCount =
        quality.sourceValidCount;
    referenceSummary_.lastTsdfRaycastReferenceOverlap =
        quality.overlap;
}

void TrackingFusionSurfaceMap::recordMapProjectiveReferenceQuality(
    const TrackingResult<SurfaceMapReferenceResult>& reference) noexcept
{
    if (!reference) {
        referenceSummary_.lastMapProjectiveReferenceValidCount = 0;
        referenceSummary_.lastMapProjectiveReferenceOverlap = 0.0;
        return;
    }
    referenceSummary_.lastMapProjectiveReferenceValidCount =
        reference.value.reference.quality.validCount;
    referenceSummary_.lastMapProjectiveReferenceOverlap =
        reference.value.reference.quality.overlap;
}

void TrackingFusionSurfaceMap::recordGuideFrameReferenceQuality(
    const TrackingResult<SurfaceMapReferenceResult>& reference) noexcept
{
    if (!reference) {
        referenceSummary_.lastGuideFrameReferenceValidCount = 0;
        referenceSummary_.lastGuideFrameReferenceOverlap = 0.0;
        return;
    }
    referenceSummary_.lastGuideFrameReferenceValidCount =
        reference.value.reference.quality.validCount;
    referenceSummary_.lastGuideFrameReferenceOverlap =
        reference.value.reference.quality.overlap;
}

bool TrackingFusionSurfaceMap::meshReferenceHasRequiredPose(
    const SurfaceMapReferenceRequest& request) noexcept
{
    if (!referenceOptions_.requirePredictedPoseForMeshReference) {
        return true;
    }
    return request.frame != nullptr && request.predictedPoseValid;
}

bool TrackingFusionSurfaceMap::meshReferencePassesQualityGate(
    const SurfaceMapReferenceResult& meshReference,
    const SurfaceMapReferenceResult* pointMapReference) noexcept
{
    const ReferenceQuality& meshQuality = meshReference.reference.quality;
    if (meshQuality.validCount < referenceOptions_.minMeshReferenceValidCount ||
        meshQuality.overlap < referenceOptions_.minMeshReferenceOverlap) {
        ++referenceSummary_.meshQualityRejectCount;
        return false;
    }

    if (pointMapReference != nullptr &&
        pointMapReference->reference.quality.validCount > 0) {
        const ReferenceQuality& pointMapQuality =
            pointMapReference->reference.quality;
        const double pointMapOverlap = pointMapQuality.overlap;
        if (referenceSupportCount(pointMapQuality) >=
                referenceSupportCount(meshQuality) &&
            pointMapOverlap - meshQuality.overlap >
            referenceOptions_.maxMeshReferenceOverlapDropFromPointMap) {
            ++referenceSummary_.meshPointMapBetterRejectCount;
            return false;
        }
    }

    return true;
}

bool TrackingFusionSurfaceMap::tsdfRaycastReferenceHasRequiredContext(
    const SurfaceMapReferenceRequest& request) noexcept
{
    if (!referenceOptions_.requirePredictedPoseForTsdfRaycastReference) {
        return request.frame != nullptr;
    }
    return request.frame != nullptr && request.predictedPoseValid;
}

bool TrackingFusionSurfaceMap::tsdfRaycastReferencePassesQualityGate(
    const SurfaceMapReferenceResult& tsdfRaycastReference,
    const SurfaceMapReferenceResult* pointMapReference,
    bool allowReferenceRescue) noexcept
{
    const ReferenceQuality& raycastQuality = tsdfRaycastReference.reference.quality;
    const int raycastSupportCount =
        raycastQuality.sourceValidCount > 0 ? raycastQuality.sourceValidCount
                                            : raycastQuality.validCount;
    if (raycastSupportCount < referenceOptions_.minTsdfRaycastReferenceValidCount) {
        ++referenceSummary_.tsdfRaycastLowSourceRejectCount;
        return false;
    }
    if (raycastQuality.overlap < referenceOptions_.minTsdfRaycastReferenceOverlap) {
        bool weakPointMapRescue = false;
        if (allowReferenceRescue &&
            referenceOptions_.allowTsdfRaycastReferenceRescue &&
            !referenceOptions_.selectTsdfRaycastReference &&
            pointMapReference != nullptr &&
            pointMapReference->reference.quality.validCount > 0) {
            const ReferenceQuality& pointMapQuality =
                pointMapReference->reference.quality;
            const double maxOverlapDrop = std::max(
                referenceOptions_.maxTsdfRaycastReferenceOverlapDropFromPointMap,
                0.0);
            weakPointMapRescue =
                pointMapQuality.overlap <
                    referenceOptions_.minTsdfRaycastReferenceOverlap &&
                raycastQuality.overlap >=
                    referenceOptions_.minTsdfRaycastWeakPointMapRescueOverlap &&
                pointMapQuality.overlap - raycastQuality.overlap <= maxOverlapDrop;
        }
        if (!weakPointMapRescue) {
            ++referenceSummary_.tsdfRaycastQualityRejectCount;
            return false;
        }
    }

    if (pointMapReference != nullptr &&
        pointMapReference->reference.quality.validCount > 0) {
        const ReferenceQuality& pointMapQuality =
            pointMapReference->reference.quality;
        const double pointMapOverlap = pointMapQuality.overlap;
        const double maxOverlapDrop = std::max(
            referenceOptions_.maxTsdfRaycastReferenceOverlapDropFromPointMap,
            0.0);
        if (pointMapQuality.validCount >= raycastQuality.validCount &&
            pointMapOverlap - raycastQuality.overlap >
            maxOverlapDrop) {
            ++referenceSummary_.tsdfRaycastPointMapBetterRejectCount;
            return false;
        }
    }

    return true;
}

void TrackingFusionSurfaceMap::rememberProjectiveReferenceFrame(
    const SurfaceMapIntegrationRequest& request,
    bool fusionEligible,
    bool groundedReference,
    bool provisionalReference)
{
    if (request.frame == nullptr || !request.poseValid) {
        return;
    }
    if (!referenceOptions_.useMapProjectiveReferenceCandidate) {
        return;
    }
    if (referenceOptions_.maxMapProjectiveStoredFrames <= 0 ||
        referenceOptions_.maxMapProjectivePointsPerFrame == 0U) {
        return;
    }

    PointCloudSurfaceMap singleFrameMap;
    auto update = singleFrameMap.integrate(request);
    if (!update || singleFrameMap.vertexCount() == 0U) {
        return;
    }

    ProjectiveReferenceFrame frame;
    frame.frameId = request.frame->frameId();
    frame.frameToMapPose = request.frameToMapPose;
    frame.fusionEligible = fusionEligible;
    frame.groundedReference = groundedReference;
    frame.provisionalReference = provisionalReference;
    frame.snapshot = downsampleSnapshot(singleFrameMap.snapshot(),
                                        referenceOptions_.maxMapProjectivePointsPerFrame);
    if (frame.snapshot.vertices.empty()) {
        return;
    }

    projectiveReferenceHistory_.push_back(std::move(frame));
    const std::size_t maxStoredFrames = static_cast<std::size_t>(
        std::max(referenceOptions_.maxMapProjectiveStoredFrames, 1));
    while (projectiveReferenceHistory_.size() > maxStoredFrames) {
        projectiveReferenceHistory_.pop_front();
    }
}

std::vector<const TrackingFusionSurfaceMap::ProjectiveReferenceFrame*>
TrackingFusionSurfaceMap::selectMapProjectiveFrames() const
{
    std::vector<const ProjectiveReferenceFrame*> selected;
    const int maxFrames = std::max(referenceOptions_.maxMapProjectiveReferenceFrames, 0);
    if (maxFrames <= 0) {
        return selected;
    }

    selected.reserve(static_cast<std::size_t>(maxFrames));
    const int minFusionEligibleFrames =
        std::max(referenceOptions_.minMapProjectiveFusionEligibleFrames, 0);
    int selectedGroundedFrames = 0;
    for (auto it = projectiveReferenceHistory_.rbegin();
         it != projectiveReferenceHistory_.rend();
         ++it) {
        if (!it->groundedReference && !it->provisionalReference) {
            continue;
        }
        if (selected.size() < static_cast<std::size_t>(maxFrames)) {
            selected.push_back(&(*it));
            if (it->groundedReference) {
                ++selectedGroundedFrames;
            }
            continue;
        }
        if (!it->groundedReference ||
            selectedGroundedFrames >= minFusionEligibleFrames) {
            continue;
        }
        auto replaceIt =
            std::find_if(selected.rbegin(), selected.rend(), [](const auto* frame) {
                return frame != nullptr && !frame->groundedReference;
            });
        if (replaceIt == selected.rend()) {
            continue;
        }
        *replaceIt = &(*it);
        ++selectedGroundedFrames;
    }
    return selected;
}

bool TrackingFusionSurfaceMap::mapProjectiveReferenceHasRequiredContext(
    const SurfaceMapReferenceRequest& request) noexcept
{
    return request.frame != nullptr && request.predictedPoseValid;
}

const TrackingFusionSurfaceMap::ProjectiveReferenceFrame*
TrackingFusionSurfaceMap::latestGroundedProjectiveAnchor() const noexcept
{
    for (auto it = projectiveReferenceHistory_.rbegin();
         it != projectiveReferenceHistory_.rend();
         ++it) {
        if (it->groundedReference) {
            return &(*it);
        }
    }
    return nullptr;
}

bool TrackingFusionSurfaceMap::provisionalReferenceCanInheritGrounding(
    const SurfaceMapIntegrationRequest& request) const noexcept
{
    if (request.frame == nullptr || !request.poseValid) {
        return false;
    }

    const ProjectiveReferenceFrame* anchor = latestGroundedProjectiveAnchor();
    if (anchor == nullptr) {
        return false;
    }

    const double stepMm =
        poseStepTranslationMm(anchor->frameToMapPose, request.frameToMapPose);
    const double stepRad =
        poseStepRotationRad(anchor->frameToMapPose, request.frameToMapPose);
    if (referenceOptions_.maxMapProjectivePredictedStepMm > 0.0 &&
        stepMm > referenceOptions_.maxMapProjectivePredictedStepMm) {
        return false;
    }
    if (referenceOptions_.maxMapProjectivePredictedRotationRad > 0.0 &&
        stepRad > referenceOptions_.maxMapProjectivePredictedRotationRad) {
        return false;
    }

    return true;
}

const TrackingFusionSurfaceMap::ProjectiveReferenceFrame*
TrackingFusionSurfaceMap::latestMapProjectiveRiskAnchor() const noexcept
{
    for (auto it = projectiveReferenceHistory_.rbegin();
         it != projectiveReferenceHistory_.rend();
         ++it) {
        if (it->fusionEligible || it->provisionalReference) {
            return &(*it);
        }
    }
    return nullptr;
}

bool TrackingFusionSurfaceMap::mapProjectiveReferencePassesRiskGate(
    const SurfaceMapReferenceRequest& request) noexcept
{
    const ProjectiveReferenceFrame* historyAnchor =
        latestMapProjectiveRiskAnchor();
    const Eigen::Matrix4f* riskAnchorPose =
        historyAnchor != nullptr ? &historyAnchor->frameToMapPose : nullptr;
    if (riskAnchorPose == nullptr && request.lastAcceptedPoseValid) {
        riskAnchorPose = &request.lastAcceptedPose;
    }
    if (riskAnchorPose == nullptr) {
        referenceSummary_.lastMapProjectivePredictedStepMm = 0.0;
        referenceSummary_.lastMapProjectivePredictedRotationRad = 0.0;
        return true;
    }

    referenceSummary_.lastMapProjectivePredictedStepMm =
        poseStepTranslationMm(*riskAnchorPose, request.predictedPose);
    referenceSummary_.lastMapProjectivePredictedRotationRad =
        poseStepRotationRad(*riskAnchorPose, request.predictedPose);

    if (referenceOptions_.maxMapProjectivePredictedStepMm > 0.0 &&
        referenceSummary_.lastMapProjectivePredictedStepMm >
            referenceOptions_.maxMapProjectivePredictedStepMm) {
        ++referenceSummary_.mapProjectivePoseStepRejectCount;
        return false;
    }

    if (referenceOptions_.maxMapProjectivePredictedRotationRad > 0.0 &&
        referenceSummary_.lastMapProjectivePredictedRotationRad >
            referenceOptions_.maxMapProjectivePredictedRotationRad) {
        ++referenceSummary_.mapProjectivePoseStepRejectCount;
        return false;
    }

    return true;
}

TrackingResult<SurfaceMapReferenceResult>
TrackingFusionSurfaceMap::buildMapProjectiveReference(
    const SurfaceMapReferenceRequest& request)
{
    const auto selectedFrames = selectMapProjectiveFrames();
    int fusionEligibleFrames = 0;
    int groundedFrames = 0;
    int provisionalFrames = 0;
    for (const auto* frame : selectedFrames) {
        if (frame != nullptr && frame->fusionEligible) {
            ++fusionEligibleFrames;
        }
        if (frame != nullptr && frame->groundedReference) {
            ++groundedFrames;
        }
        if (frame != nullptr && frame->provisionalReference) {
            ++provisionalFrames;
        }
    }

    referenceSummary_.lastMapProjectiveFrameCount =
        static_cast<int>(selectedFrames.size());
    referenceSummary_.lastMapProjectiveFusionEligibleFrameCount =
        fusionEligibleFrames;
    referenceSummary_.lastMapProjectiveGroundedFrameCount =
        groundedFrames;
    referenceSummary_.lastMapProjectiveProvisionalFrameCount =
        provisionalFrames;
    referenceSummary_.lastMapProjectivePointCount = 0U;

    if (selectedFrames.size() <
            static_cast<std::size_t>(std::max(referenceOptions_.minMapProjectiveReferenceFrames, 0)) ||
        groundedFrames < referenceOptions_.minMapProjectiveFusionEligibleFrames) {
        return TrackingResult<SurfaceMapReferenceResult>::failure(
            TrackingStatusCode::InvalidInput,
            name(),
            "map-projective reference requires enough grounded frame context");
    }

    PointCloudSurfaceMapSnapshot combined;
    combined.integratedFrameCount = groundedFrames;
    const std::size_t maxPoints =
        std::max<std::size_t>(referenceOptions_.maxMapProjectiveReferencePoints, 1U);
    combined.vertices.reserve(std::min<std::size_t>(maxPoints, 60000U));
    combined.colors.reserve(std::min<std::size_t>(maxPoints, 60000U));
    combined.normals.reserve(std::min<std::size_t>(maxPoints, 60000U));

    for (const auto* frame : selectedFrames) {
        if (frame == nullptr) {
            continue;
        }
        const auto& snapshot = frame->snapshot;
        for (std::size_t index = 0; index < snapshot.vertices.size(); ++index) {
            if (combined.vertices.size() >= maxPoints) {
                break;
            }
            combined.vertices.push_back(snapshot.vertices[index]);
            if (index < snapshot.colors.size()) {
                combined.colors.push_back(snapshot.colors[index]);
            }
            if (index < snapshot.normals.size()) {
                combined.normals.push_back(snapshot.normals[index]);
            }
        }
        if (combined.vertices.size() >= maxPoints) {
            break;
        }
    }

    referenceSummary_.lastMapProjectivePointCount = combined.vertices.size();
    if (combined.vertices.empty()) {
        return TrackingResult<SurfaceMapReferenceResult>::failure(
            TrackingStatusCode::InvalidInput,
            name(),
            "map-projective reference has no usable points");
    }

    mapProjectiveReferenceMap_.replaceWithSnapshot(std::move(combined));
    mapProjectiveReferenceMap_.setSpatialIndexVoxelSizeMm(0.8);
    mapProjectiveReferenceMap_.setSpatialIndexMaxPointCount(
        referenceOptions_.maxMapProjectiveReferencePoints);

    SurfaceMapReferenceRequest mapProjectiveRequest = request;
    mapProjectiveRequest.referenceSource = ReferenceSource::ProjectiveMapAssociation;
    return mapProjectiveReferenceMap_.buildReference(mapProjectiveRequest);
}

bool TrackingFusionSurfaceMap::mapProjectiveReferencePassesQualityGate(
    const SurfaceMapReferenceResult& mapProjectiveReference,
    const SurfaceMapReferenceResult* pointMapReference) noexcept
{
    const ReferenceQuality& mapQuality = mapProjectiveReference.reference.quality;
    if (mapQuality.validCount < referenceOptions_.minMapProjectiveReferenceValidCount ||
        mapQuality.overlap < referenceOptions_.minMapProjectiveReferenceOverlap) {
        ++referenceSummary_.mapProjectiveQualityRejectCount;
        return false;
    }

    if (pointMapReference != nullptr &&
        pointMapReference->reference.quality.validCount > 0) {
        const ReferenceQuality& pointMapQuality =
            pointMapReference->reference.quality;
        const double pointMapOverlap = pointMapQuality.overlap;
        if (referenceSupportCount(pointMapQuality) >=
                referenceSupportCount(mapQuality) &&
            pointMapOverlap - mapQuality.overlap >
            referenceOptions_.maxMapProjectiveReferenceOverlapDropFromPointMap) {
            ++referenceSummary_.mapProjectivePointMapBetterRejectCount;
            return false;
        }
    }

    return true;
}

bool TrackingFusionSurfaceMap::guideFrameReferenceHasRequiredContext(
    const SurfaceMapReferenceRequest& request) noexcept
{
    return request.frame != nullptr &&
           request.predictedPoseValid &&
           request.lastAcceptedFrame != nullptr &&
           request.lastAcceptedPoseValid;
}

TrackingFusionSurfaceMap::GuideFrameRiskGateResult
TrackingFusionSurfaceMap::evaluateGuideFrameReferenceRiskGate(
    const SurfaceMapReferenceRequest& request) noexcept
{
    referenceSummary_.lastGuideFramePredictedStepMm =
        poseStepTranslationMm(request.lastAcceptedPose, request.predictedPose);
    referenceSummary_.lastGuideFramePredictedRotationRad =
        poseStepRotationRad(request.lastAcceptedPose, request.predictedPose);
    referenceSummary_.lastGuideFrameConsecutiveCount =
        consecutiveGuideFrameReferenceCount_;
    const bool staleRestartRecoveryAllowed =
        guideFrameStaleRestartRecoveryAllowed(request);

    const bool predictedStepRejected =
        (referenceOptions_.maxGuideFramePredictedStepMm > 0.0 &&
         referenceSummary_.lastGuideFramePredictedStepMm >
             referenceOptions_.maxGuideFramePredictedStepMm) ||
        (referenceOptions_.maxGuideFramePredictedRotationRad > 0.0 &&
         referenceSummary_.lastGuideFramePredictedRotationRad >
             referenceOptions_.maxGuideFramePredictedRotationRad);
    if (predictedStepRejected) {
        if (staleRestartRecoveryAllowed) {
            return GuideFrameRiskGateResult::StaleRestartRecoveryAccepted;
        }
        return GuideFrameRiskGateResult::PoseStepRejected;
    }

    const auto& eligibilitySummary = fusionEligibility_.summary();
    if (referenceOptions_.requireLastFusionEligibleForGuideFrameReference &&
        eligibilitySummary.evaluatedCount > 0 &&
        guideFrameFusionRiskBlocksReference(eligibilitySummary.lastReason)) {
        return GuideFrameRiskGateResult::FusionRiskRejected;
    }

    if (referenceOptions_.maxConsecutiveGuideFrameReferences > 0 &&
        consecutiveGuideFrameReferenceCount_ >=
            referenceOptions_.maxConsecutiveGuideFrameReferences) {
        if (staleRestartRecoveryAllowed) {
            return GuideFrameRiskGateResult::StaleRestartRecoveryAccepted;
        }
        return GuideFrameRiskGateResult::ConsecutiveRejected;
    }

    return GuideFrameRiskGateResult::Accepted;
}

bool TrackingFusionSurfaceMap::guideFrameStaleRestartRecoveryAllowed(
    const SurfaceMapReferenceRequest& request) const noexcept
{
    if (!referenceOptions_.allowGuideFrameStaleRestartRecovery ||
        !request.lastAcceptedPoseValid ||
        request.lastAcceptedFrameId < 0 ||
        request.frameId < 0) {
        return false;
    }

    const int frameGap = request.frameId - request.lastAcceptedFrameId;
    if (referenceOptions_.minGuideFrameStaleRestartFrameGap > 0 &&
        frameGap < referenceOptions_.minGuideFrameStaleRestartFrameGap) {
        return false;
    }

    if (referenceOptions_.maxGuideFrameStaleRestartStepMm > 0.0 &&
        referenceSummary_.lastGuideFramePredictedStepMm >
            referenceOptions_.maxGuideFrameStaleRestartStepMm) {
        return false;
    }

    if (referenceOptions_.maxGuideFrameStaleRestartRotationRad > 0.0 &&
        referenceSummary_.lastGuideFramePredictedRotationRad >
            referenceOptions_.maxGuideFrameStaleRestartRotationRad) {
        return false;
    }

    return true;
}

bool TrackingFusionSurfaceMap::guideFrameFusionRiskRescueAllowed(
    const SurfaceMapReferenceResult* pointMapReference) const noexcept
{
    if (pointMapReference == nullptr) {
        return true;
    }
    const ReferenceQuality& pointMapQuality = pointMapReference->reference.quality;
    return pointMapQuality.validCount <= 0 ||
           pointMapQuality.overlap <= referenceOptions_.maxPointMapOverlapForGuideFrameFusionRiskRescue;
}

TrackingResult<SurfaceMapReferenceResult>
TrackingFusionSurfaceMap::buildGuideFrameReference(
    const SurfaceMapReferenceRequest& request)
{
    guideFrameReferenceMap_.clear();
    SurfaceMapIntegrationRequest integrationRequest;
    integrationRequest.frame = request.lastAcceptedFrame;
    integrationRequest.frameToMapPose = request.lastAcceptedPose;
    integrationRequest.poseValid = request.lastAcceptedPoseValid;
    auto update = guideFrameReferenceMap_.integrate(integrationRequest);
    if (!update) {
        auto failure = TrackingResult<SurfaceMapReferenceResult>::failure(
            update.code,
            name(),
            update.error.reason,
            update.error.legacyCode);
        return failure;
    }

    guideFrameReferenceMap_.setSpatialIndexVoxelSizeMm(0.8);
    guideFrameReferenceMap_.setSpatialIndexMaxPointCount(60000);
    SurfaceMapReferenceRequest guideRequest = request;
    guideRequest.referenceSource = ReferenceSource::ProjectiveMapAssociation;
    auto guideReference = guideFrameReferenceMap_.buildReference(guideRequest);
    if (guideReference) {
        guideReference.value.reference.orderedReferenceFrame =
            request.lastAcceptedFrame;
        guideReference.value.reference.orderedReferencePose =
            request.lastAcceptedPose;
        guideReference.value.reference.orderedReferencePoseValid =
            request.lastAcceptedPoseValid;
    }
    return guideReference;
}

bool TrackingFusionSurfaceMap::guideFrameReferencePassesQualityGate(
    const SurfaceMapReferenceResult& guideFrameReference,
    const SurfaceMapReferenceResult* pointMapReference) noexcept
{
    const ReferenceQuality& guideQuality = guideFrameReference.reference.quality;
    if (guideQuality.validCount < referenceOptions_.minGuideFrameReferenceValidCount ||
        guideQuality.overlap < referenceOptions_.minGuideFrameReferenceOverlap) {
        ++referenceSummary_.guideFrameQualityRejectCount;
        return false;
    }

    if (pointMapReference != nullptr &&
        pointMapReference->reference.quality.validCount > 0) {
        const ReferenceQuality& pointMapQuality =
            pointMapReference->reference.quality;
        const double pointMapOverlap = pointMapQuality.overlap;
        if (referenceSupportCount(pointMapQuality) >=
                referenceSupportCount(guideQuality) &&
            pointMapOverlap - guideQuality.overlap >
            referenceOptions_.maxGuideFrameReferenceOverlapDropFromPointMap) {
            if (referenceOptions_.allowGuideFramePointMapRescue) {
                ++referenceSummary_.guideFramePointMapRescueCount;
                return true;
            }
            ++referenceSummary_.guideFramePointMapBetterRejectCount;
            return false;
        }
    }

    return true;
}

bool TrackingFusionSurfaceMap::refreshMeshReferenceIfNeeded()
{
    if (!meshReferenceDirty_ || fusionIntegrationsSinceMeshRefresh_ <= 0) {
        ++referenceSummary_.meshRefreshSkippedCount;
        return meshReferenceAvailable_;
    }
    if (meshReferenceAvailable_ &&
        fusionIntegrationsSinceMeshRefresh_ < meshReferenceRefreshInterval_) {
        ++referenceSummary_.meshRefreshSkippedCount;
        return true;
    }

    const TrackingStatusCode deferredFlushStatus =
        flushDeferredFinalFusionVolumeIntegrations();
    if (deferredFlushStatus != TrackingStatusCode::Ok) {
        ++referenceSummary_.meshRefreshFailedCount;
        referenceSummary_.lastMeshStatus = deferredFlushStatus;
        return false;
    }

    TrackingResult<SurfaceMapMeshResult> mesh;
    {
        std::lock_guard<std::mutex> lock(fusionMapMutex_);
        mesh = fusionMap_.extractMesh();
    }
    referenceSummary_.lastMeshStatus = mesh.code;
    if (!mesh) {
        ++referenceSummary_.meshRefreshFailedCount;
        return meshReferenceAvailable_;
    }
    referenceSummary_.lastMeshIntegratedFrameCount = mesh.value.integratedFrameCount;
    referenceSummary_.lastMeshVertexCount = mesh.value.vertices.size();
    referenceSummary_.lastMeshFaceCount = mesh.value.faces.size();
    if (mesh.value.integratedFrameCount < minMeshReferenceIntegratedFrames_ ||
        mesh.value.vertices.size() < minMeshReferenceVertices_) {
        meshReferenceDirty_ = false;
        fusionIntegrationsSinceMeshRefresh_ = 0;
        ++referenceSummary_.meshRefreshSkippedCount;
        return meshReferenceAvailable_;
    }

    PointCloudSurfaceMapSnapshot snapshot;
    snapshot.vertices = std::move(mesh.value.vertices);
    snapshot.colors = std::move(mesh.value.colors);
    snapshot.normals = std::move(mesh.value.normals);
    snapshot.integratedFrameCount = mesh.value.integratedFrameCount;
    meshReferenceMap_.replaceWithSnapshot(std::move(snapshot));
    meshReferenceMap_.setSpatialIndexVoxelSizeMm(0.8);
    meshReferenceMap_.setSpatialIndexMaxPointCount(60000);

    meshReferenceAvailable_ = true;
    meshReferenceDirty_ = false;
    fusionIntegrationsSinceMeshRefresh_ = 0;
    ++referenceSummary_.meshRefreshCount;
    referenceSummary_.lastMeshStatus = TrackingStatusCode::Ok;
    referenceSummary_.lastMeshIntegratedFrameCount = mesh.value.integratedFrameCount;
    referenceSummary_.lastMeshVertexCount = meshReferenceMap_.vertexCount();
    referenceSummary_.lastMeshFaceCount = mesh.value.faces.size();
    return true;
}

void TrackingFusionSurfaceMap::resetGuideFrameConsecutiveCount() noexcept
{
    consecutiveGuideFrameReferenceCount_ = 0;
    referenceSummary_.lastGuideFrameConsecutiveCount =
        consecutiveGuideFrameReferenceCount_;
}

void TrackingFusionSurfaceMap::recordGuideFrameAccepted() noexcept
{
    ++consecutiveGuideFrameReferenceCount_;
    referenceSummary_.lastGuideFrameConsecutiveCount =
        consecutiveGuideFrameReferenceCount_;
}

void TrackingFusionSurfaceMap::configureReferencePointMap() noexcept
{
    auto* pointMap = dynamic_cast<PointCloudSurfaceMap*>(&referenceMap_);
    if (pointMap == nullptr) {
        return;
    }

    pointMap->setRetentionLimits(
        static_cast<std::size_t>(
            std::max(referenceOptions_.maxPointMapRetainedFrames, 0)),
        referenceOptions_.maxPointMapRetainedPoints);
    pointMap->setSpatialIndexVoxelSizeMm(
        referenceOptions_.pointMapSpatialIndexVoxelSizeMm);
    pointMap->setSpatialIndexMaxPointCount(
        referenceOptions_.maxPointMapSpatialIndexPoints);
    pointMap->setSpatialIndexMaxPointsPerVoxel(
        referenceOptions_.maxPointMapSpatialIndexPointsPerVoxel);
}

TrackingResult<SurfaceMapUpdateResult>
TrackingFusionSurfaceMap::integrateResidentMapBackend(
    const SurfaceMapIntegrationRequest& request)
{
    if (residentMapBackend_ == nullptr ||
        !residentMapBackend_->support().acceptedFrameIntegration ||
        request.frame == nullptr ||
        !request.poseValid ||
        request.integrationMode != SurfaceMapIntegrationMode::Full) {
        ++referenceSummary_.residentMapBackendIntegrateSkippedCount;
        SurfaceMapUpdateResult skipped;
        skipped.backendKind = SurfaceMapBackendKind::None;
        skipped.frameId = request.frame != nullptr ? request.frame->frameId() : -1;
        skipped.status = TrackingStatusCode::Ok;
        skipped.integrated = false;
        skipped.integratedPointCount = 0;
        return TrackingResult<SurfaceMapUpdateResult>::success(
            std::move(skipped));
    }
    ++referenceSummary_.residentMapBackendIntegrateAttemptCount;
    auto residentUpdate = residentMapBackend_->integrateAcceptedFrame(request);
    referenceSummary_.lastResidentMapBackendStatus = residentUpdate.code;
    if (!residentUpdate) {
        ++referenceSummary_.residentMapBackendIntegrateFailureCount;
        return residentUpdate;
    }
    if (residentUpdate.value.integrated) {
        ++referenceSummary_.residentMapBackendIntegrateSuccessCount;
    }
    return residentUpdate;
}

void TrackingFusionSurfaceMap::recordTsdfRaycastBuildRequest(
    const SurfaceMapReferenceRequest& request) noexcept
{
    ++referenceSummary_.tsdfRaycastBuildRequestCount;
    referenceSummary_.tsdfRaycastLastRequestFrameId = request.frameId;
    referenceSummary_.tsdfRaycastLastRequestLastAcceptedFrameId =
        request.lastAcceptedFrameId;
    referenceSummary_.tsdfRaycastLastRequestPredictedPoseSource =
        static_cast<int>(request.predictedPoseSource);
    if (request.predictedPoseValid && request.lastAcceptedPoseValid) {
        referenceSummary_.tsdfRaycastLastRequestPredictedStepMm =
            poseStepTranslationMm(request.lastAcceptedPose,
                                  request.predictedPose);
        referenceSummary_.tsdfRaycastLastRequestPredictedRotationRad =
            poseStepRotationRad(request.lastAcceptedPose,
                                request.predictedPose);
    } else {
        referenceSummary_.tsdfRaycastLastRequestPredictedStepMm = 0.0;
        referenceSummary_.tsdfRaycastLastRequestPredictedRotationRad = 0.0;
    }

    TsdfRaycastRequestKey key;
    key.frameId = request.frameId;
    key.lastAcceptedFrameId = request.lastAcceptedFrameId;
    key.predictedPoseValid = request.predictedPoseValid;
    key.predictedPoseSource = request.predictedPoseSource;
    key.lastAcceptedPoseValid = request.lastAcceptedPoseValid;
    key.guideFrameAvailable = request.guideFrameAvailable;
    key.forceUnguidedRaycast = request.forceUnguidedRaycast;
    key.allowReferenceRescue = request.allowReferenceRescue;
    key.predictedPose = request.predictedPose;
    key.lastAcceptedPose = request.lastAcceptedPose;

    if (lastTsdfRaycastRequestKey_.has_value() &&
        lastTsdfRaycastRequestKey_->frameId == key.frameId) {
        ++referenceSummary_.tsdfRaycastRepeatedFrameRequestCount;
        const TsdfRaycastRequestKey& previous =
            *lastTsdfRaycastRequestKey_;
        if (previous.lastAcceptedFrameId == key.lastAcceptedFrameId &&
            previous.predictedPoseValid == key.predictedPoseValid &&
            previous.predictedPoseSource == key.predictedPoseSource &&
            previous.lastAcceptedPoseValid == key.lastAcceptedPoseValid &&
            previous.guideFrameAvailable == key.guideFrameAvailable &&
            previous.forceUnguidedRaycast == key.forceUnguidedRaycast &&
            previous.allowReferenceRescue == key.allowReferenceRescue &&
            matricesNearlyEqual(previous.predictedPose, key.predictedPose) &&
            matricesNearlyEqual(previous.lastAcceptedPose,
                                key.lastAcceptedPose)) {
            ++referenceSummary_.tsdfRaycastEquivalentRepeatRequestCount;
        }
    }

    lastTsdfRaycastRequestKey_ = key;
}

} // namespace aidite::slam::tracking_v3
