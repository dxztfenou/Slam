#include "TrackingV3/Map/TrackingFusionSurfaceMap.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <utility>
#include <vector>

namespace aidite::slam::tracking_v3 {
namespace {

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
    auto referenceUpdate = referenceMap_.integrate(request);
    if (!referenceUpdate) {
        return referenceUpdate;
    }

    const FusionEligibilityDecision eligibility = fusionEligibility_.decide(request);
    if (!eligibility.eligible) {
        rememberProjectiveReferenceFrame(request, false);
        SurfaceMapUpdateResult update = referenceUpdate.value;
        update.backendKind = fusionMap_.backendKind();
        update.status = TrackingStatusCode::Ok;
        update.integrated = false;
        update.integratedPointCount = 0;
        return TrackingResult<SurfaceMapUpdateResult>::success(std::move(update));
    }

    auto fusionUpdate = fusionMap_.integrate(request);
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
    rememberProjectiveReferenceFrame(request, true);
    meshReferenceDirty_ = true;
    ++fusionIntegrationsSinceMeshRefresh_;
    SurfaceMapUpdateResult update = fusionUpdate.value;
    update.integrated = referenceUpdate.value.integrated && fusionUpdate.value.integrated;
    return TrackingResult<SurfaceMapUpdateResult>::success(std::move(update));
}

TrackingResult<SurfaceMapReferenceResult> TrackingFusionSurfaceMap::buildReference(
    const SurfaceMapReferenceRequest& request)
{
    ++referenceSummary_.requestedCount;
    const bool meshRequested = request.referenceSource == ReferenceSource::None ||
                               request.referenceSource == ReferenceSource::MeshPatch ||
                               request.referenceSource == ReferenceSource::ProjectiveMapAssociation;
    TrackingResult<SurfaceMapReferenceResult> pointMapReference =
        TrackingResult<SurfaceMapReferenceResult>::failure(
            TrackingStatusCode::NotImplemented,
            name(),
            "point-map reference was not evaluated");
    bool pointMapEvaluated = false;
    auto getPointMapReference = [&]() -> TrackingResult<SurfaceMapReferenceResult>& {
        if (!pointMapEvaluated) {
            pointMapReference = referenceMap_.buildReference(request);
            recordPointMapReferenceQuality(pointMapReference);
            pointMapEvaluated = true;
        }
        return pointMapReference;
    };

    if (meshRequested) {
        (void)refreshMeshReferenceIfNeeded();
        if (referenceOptions_.meshPatchReferenceEnabled && meshReferenceAvailable_) {
            ++referenceSummary_.meshCandidateCount;
            if (!meshReferenceHasRequiredPose(request)) {
                ++referenceSummary_.meshMissingPoseRejectCount;
                ++referenceSummary_.pointMapFallbackCount;
                resetGuideFrameConsecutiveCount();
                return getPointMapReference();
            }

            SurfaceMapReferenceRequest meshRequest = request;
            meshRequest.referenceSource = ReferenceSource::MeshPatch;
            auto meshReference = meshReferenceMap_.buildReference(meshRequest);
            recordMeshReferenceQuality(meshReference);
            if (meshReference) {
                const bool comparePointMap =
                    referenceOptions_.maxMeshReferenceOverlapDropFromPointMap >= 0.0;
                if (comparePointMap) {
                    (void)getPointMapReference();
                }

                const SurfaceMapReferenceResult* pointMapValue =
                    pointMapReference ? &pointMapReference.value : nullptr;
                if (meshReferencePassesQualityGate(meshReference.value, pointMapValue)) {
                    if (!referenceOptions_.adoptMeshPatchReference) {
                        ++referenceSummary_.meshAdoptionDisabledCount;
                        ++referenceSummary_.pointMapFallbackCount;
                        resetGuideFrameConsecutiveCount();
                        return getPointMapReference();
                    }
                    ++referenceSummary_.meshReferenceCount;
                    resetGuideFrameConsecutiveCount();
                    return meshReference;
                }
            }
        }
    }

    const bool tsdfRaycastRequested = request.referenceSource == ReferenceSource::None ||
                                      request.referenceSource == ReferenceSource::TsdfRaycast ||
                                      request.referenceSource == ReferenceSource::ProjectiveMapAssociation;
    if (tsdfRaycastRequested && referenceOptions_.tsdfRaycastReferenceEnabled) {
        ++referenceSummary_.tsdfRaycastCandidateCount;
        if (!tsdfRaycastReferenceHasRequiredContext(request)) {
            ++referenceSummary_.tsdfRaycastMissingContextRejectCount;
        } else {
            SurfaceMapReferenceRequest raycastRequest = request;
            raycastRequest.referenceSource = ReferenceSource::TsdfRaycast;
            auto raycastReference = fusionMap_.buildReference(raycastRequest);
            recordTsdfRaycastReferenceQuality(raycastReference);
            if (raycastReference) {
                const bool comparePointMap =
                    referenceOptions_.maxTsdfRaycastReferenceOverlapDropFromPointMap >= 0.0;
                if (comparePointMap) {
                    (void)getPointMapReference();
                }
                const SurfaceMapReferenceResult* pointMapValue =
                    pointMapReference ? &pointMapReference.value : nullptr;
                if (tsdfRaycastReferencePassesQualityGate(raycastReference.value,
                                                          pointMapValue)) {
                    if (!referenceOptions_.adoptTsdfRaycastReference) {
                        ++referenceSummary_.tsdfRaycastAdoptionDisabledCount;
                    } else {
                        ++referenceSummary_.tsdfRaycastReferenceCount;
                        resetGuideFrameConsecutiveCount();
                        return raycastReference;
                    }
                }
            }
        }
    }

    const bool guideRequested = request.referenceSource == ReferenceSource::None ||
                                request.referenceSource == ReferenceSource::Cached ||
                                request.referenceSource == ReferenceSource::ProjectiveMapAssociation;
    if (guideRequested && referenceOptions_.guideFrameReferenceEnabled) {
        ++referenceSummary_.guideFrameCandidateCount;
        if (!guideFrameReferenceHasRequiredContext(request)) {
            ++referenceSummary_.guideFrameMissingContextRejectCount;
        } else if (!guideFrameReferencePassesRiskGate(request)) {
            // Risk gate counters are updated by guideFrameReferencePassesRiskGate().
        } else {
            auto guideReference = buildGuideFrameReference(request);
            recordGuideFrameReferenceQuality(guideReference);
            if (guideReference) {
                const bool comparePointMap =
                    referenceOptions_.maxGuideFrameReferenceOverlapDropFromPointMap >= 0.0;
                if (comparePointMap) {
                    (void)getPointMapReference();
                }
                const SurfaceMapReferenceResult* pointMapValue =
                    pointMapReference ? &pointMapReference.value : nullptr;
                if (guideFrameReferencePassesQualityGate(guideReference.value, pointMapValue)) {
                    if (!referenceOptions_.adoptGuideFrameReference) {
                        ++referenceSummary_.guideFrameAdoptionDisabledCount;
                        ++referenceSummary_.pointMapFallbackCount;
                        resetGuideFrameConsecutiveCount();
                        return getPointMapReference();
                    }
                    ++referenceSummary_.guideFrameReferenceCount;
                    recordGuideFrameAccepted();
                    return guideReference;
                }
            }
        }
    }

    const bool mapProjectiveRequested =
        request.referenceSource == ReferenceSource::None ||
        request.referenceSource == ReferenceSource::Cached ||
        request.referenceSource == ReferenceSource::ProjectiveMapAssociation;
    if (mapProjectiveRequested && referenceOptions_.mapProjectiveReferenceEnabled) {
        ++referenceSummary_.mapProjectiveCandidateCount;
        if (!mapProjectiveReferenceHasRequiredContext(request)) {
            ++referenceSummary_.mapProjectiveMissingContextRejectCount;
        } else if (!mapProjectiveReferencePassesRiskGate(request)) {
            // Risk gate counters are updated by mapProjectiveReferencePassesRiskGate().
        } else {
            auto mapProjectiveReference = buildMapProjectiveReference(request);
            recordMapProjectiveReferenceQuality(mapProjectiveReference);
            if (mapProjectiveReference) {
                const bool comparePointMap =
                    referenceOptions_.maxMapProjectiveReferenceOverlapDropFromPointMap >= 0.0;
                if (comparePointMap) {
                    (void)getPointMapReference();
                }
                const SurfaceMapReferenceResult* pointMapValue =
                    pointMapReference ? &pointMapReference.value : nullptr;
                if (mapProjectiveReferencePassesQualityGate(mapProjectiveReference.value,
                                                            pointMapValue)) {
                    if (!referenceOptions_.adoptMapProjectiveReference) {
                        ++referenceSummary_.mapProjectiveAdoptionDisabledCount;
                    } else {
                        ++referenceSummary_.mapProjectiveReferenceCount;
                        resetGuideFrameConsecutiveCount();
                        return mapProjectiveReference;
                    }
                }
            } else {
                ++referenceSummary_.mapProjectiveFusionContextRejectCount;
            }
        }
    }

    ++referenceSummary_.pointMapFallbackCount;
    resetGuideFrameConsecutiveCount();
    return getPointMapReference();
}

TrackingResult<SurfaceMapMeshResult> TrackingFusionSurfaceMap::extractMesh()
{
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

void TrackingFusionSurfaceMap::setMeshPatchReferenceEnabled(bool enabled) noexcept
{
    referenceOptions_.meshPatchReferenceEnabled = enabled;
}

bool TrackingFusionSurfaceMap::meshPatchReferenceEnabled() const noexcept
{
    return referenceOptions_.meshPatchReferenceEnabled;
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
    if (!reference) {
        referenceSummary_.lastTsdfRaycastReferenceValidCount = 0;
        referenceSummary_.lastTsdfRaycastReferenceOverlap = 0.0;
        return;
    }
    referenceSummary_.lastTsdfRaycastReferenceValidCount =
        reference.value.reference.quality.validCount;
    referenceSummary_.lastTsdfRaycastReferenceOverlap =
        reference.value.reference.quality.overlap;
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
        const double pointMapOverlap = pointMapReference->reference.quality.overlap;
        if (pointMapOverlap - meshQuality.overlap >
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
    const SurfaceMapReferenceResult* pointMapReference) noexcept
{
    const ReferenceQuality& raycastQuality = tsdfRaycastReference.reference.quality;
    if (raycastQuality.validCount < referenceOptions_.minTsdfRaycastReferenceValidCount ||
        raycastQuality.overlap < referenceOptions_.minTsdfRaycastReferenceOverlap) {
        ++referenceSummary_.tsdfRaycastQualityRejectCount;
        return false;
    }

    if (pointMapReference != nullptr &&
        pointMapReference->reference.quality.validCount > 0) {
        const double pointMapOverlap = pointMapReference->reference.quality.overlap;
        if (pointMapOverlap - raycastQuality.overlap >
            referenceOptions_.maxTsdfRaycastReferenceOverlapDropFromPointMap) {
            ++referenceSummary_.tsdfRaycastPointMapBetterRejectCount;
            return false;
        }
    }

    return true;
}

void TrackingFusionSurfaceMap::rememberProjectiveReferenceFrame(
    const SurfaceMapIntegrationRequest& request,
    bool fusionEligible)
{
    if (request.frame == nullptr || !request.poseValid) {
        return;
    }
    if (!referenceOptions_.mapProjectiveReferenceEnabled) {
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
    for (auto it = projectiveReferenceHistory_.rbegin();
         it != projectiveReferenceHistory_.rend() &&
         selected.size() < static_cast<std::size_t>(maxFrames);
         ++it) {
        if (!it->fusionEligible) {
            continue;
        }
        selected.push_back(&(*it));
    }
    return selected;
}

bool TrackingFusionSurfaceMap::mapProjectiveReferenceHasRequiredContext(
    const SurfaceMapReferenceRequest& request) noexcept
{
    return request.frame != nullptr && request.predictedPoseValid;
}

bool TrackingFusionSurfaceMap::mapProjectiveReferencePassesRiskGate(
    const SurfaceMapReferenceRequest& request) noexcept
{
    if (!request.lastAcceptedPoseValid) {
        referenceSummary_.lastMapProjectivePredictedStepMm = 0.0;
        referenceSummary_.lastMapProjectivePredictedRotationRad = 0.0;
        return true;
    }

    referenceSummary_.lastMapProjectivePredictedStepMm =
        poseStepTranslationMm(request.lastAcceptedPose, request.predictedPose);
    referenceSummary_.lastMapProjectivePredictedRotationRad =
        poseStepRotationRad(request.lastAcceptedPose, request.predictedPose);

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
    for (const auto* frame : selectedFrames) {
        if (frame != nullptr && frame->fusionEligible) {
            ++fusionEligibleFrames;
        }
    }

    referenceSummary_.lastMapProjectiveFrameCount =
        static_cast<int>(selectedFrames.size());
    referenceSummary_.lastMapProjectiveFusionEligibleFrameCount =
        fusionEligibleFrames;
    referenceSummary_.lastMapProjectivePointCount = 0U;

    if (selectedFrames.size() <
            static_cast<std::size_t>(std::max(referenceOptions_.minMapProjectiveReferenceFrames, 0)) ||
        fusionEligibleFrames < referenceOptions_.minMapProjectiveFusionEligibleFrames) {
        return TrackingResult<SurfaceMapReferenceResult>::failure(
            TrackingStatusCode::InvalidInput,
            name(),
            "map-projective reference requires enough fusion-eligible frame context");
    }

    PointCloudSurfaceMapSnapshot combined;
    combined.integratedFrameCount = fusionEligibleFrames;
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
        const double pointMapOverlap = pointMapReference->reference.quality.overlap;
        if (pointMapOverlap - mapQuality.overlap >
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

bool TrackingFusionSurfaceMap::guideFrameReferencePassesRiskGate(
    const SurfaceMapReferenceRequest& request) noexcept
{
    referenceSummary_.lastGuideFramePredictedStepMm =
        poseStepTranslationMm(request.lastAcceptedPose, request.predictedPose);
    referenceSummary_.lastGuideFramePredictedRotationRad =
        poseStepRotationRad(request.lastAcceptedPose, request.predictedPose);
    referenceSummary_.lastGuideFrameConsecutiveCount =
        consecutiveGuideFrameReferenceCount_;

    if (referenceOptions_.maxGuideFramePredictedStepMm > 0.0 &&
        referenceSummary_.lastGuideFramePredictedStepMm >
            referenceOptions_.maxGuideFramePredictedStepMm) {
        ++referenceSummary_.guideFramePoseStepRejectCount;
        resetGuideFrameConsecutiveCount();
        return false;
    }

    if (referenceOptions_.maxGuideFramePredictedRotationRad > 0.0 &&
        referenceSummary_.lastGuideFramePredictedRotationRad >
            referenceOptions_.maxGuideFramePredictedRotationRad) {
        ++referenceSummary_.guideFramePoseStepRejectCount;
        resetGuideFrameConsecutiveCount();
        return false;
    }

    const auto& eligibilitySummary = fusionEligibility_.summary();
    if (referenceOptions_.requireLastFusionEligibleForGuideFrameReference &&
        eligibilitySummary.evaluatedCount > 0 &&
        eligibilitySummary.lastReason != FusionEligibilityReason::Eligible) {
        ++referenceSummary_.guideFrameFusionRiskRejectCount;
        resetGuideFrameConsecutiveCount();
        return false;
    }

    if (referenceOptions_.maxConsecutiveGuideFrameReferences > 0 &&
        consecutiveGuideFrameReferenceCount_ >=
            referenceOptions_.maxConsecutiveGuideFrameReferences) {
        ++referenceSummary_.guideFrameConsecutiveRejectCount;
        resetGuideFrameConsecutiveCount();
        return false;
    }

    return true;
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
    return guideFrameReferenceMap_.buildReference(guideRequest);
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
        const double pointMapOverlap = pointMapReference->reference.quality.overlap;
        if (pointMapOverlap - guideQuality.overlap >
            referenceOptions_.maxGuideFrameReferenceOverlapDropFromPointMap) {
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

    auto mesh = fusionMap_.extractMesh();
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

} // namespace aidite::slam::tracking_v3
