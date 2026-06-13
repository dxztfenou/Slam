#include "TrackingV3/Map/TrackingFusionSurfaceMap.h"

#include "TrackingV3/Map/LegacyOctreeTsdfBackend.h"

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
    if (request.selectedFromGuideFrame) {
        recordGuideFrameAccepted();
    } else {
        resetGuideFrameConsecutiveCount();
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

    auto referenceUpdate = referenceMap_.integrate(request);
    if (!referenceUpdate) {
        return referenceUpdate;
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
    if (!eligibility.eligible) {
        rememberProjectiveReferenceFrame(request,
                                        false,
                                        provisionalReferenceCanInheritGrounding(request),
                                        true);
    }
    if (!eligibility.eligible && !bypassFusionMapGate) {
        if (fusionMap_.backendKind() == SurfaceMapBackendKind::LegacyOctreeTsdf) {
            SurfaceMapIntegrationRequest guideUpdateRequest = request;
            guideUpdateRequest.integrationMode =
                SurfaceMapIntegrationMode::ReferenceOnlyProvisional;
            (void)fusionMap_.integrate(guideUpdateRequest);
        }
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
    if (eligibility.eligible) {
        rememberProjectiveReferenceFrame(request, true, true, false);
    }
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
    bool mapProjectiveAdoptionDisabledPending = false;
    TrackingResult<SurfaceMapReferenceResult> tsdfRaycastRescueReference =
        TrackingResult<SurfaceMapReferenceResult>::failure(
            TrackingStatusCode::NotImplemented,
            name(),
            "TSDF raycast rescue reference was not evaluated");
    bool tsdfRaycastRescueAvailable = false;
    bool tsdfRaycastAdoptionDisabledPending = false;
    auto recordPendingTsdfRaycastAdoptionDisabled = [&]() {
        if (tsdfRaycastAdoptionDisabledPending) {
            ++referenceSummary_.tsdfRaycastAdoptionDisabledCount;
            tsdfRaycastAdoptionDisabledPending = false;
        }
    };
    auto recordPendingMapProjectiveAdoptionDisabled = [&]() {
        if (mapProjectiveAdoptionDisabledPending) {
            ++referenceSummary_.mapProjectiveAdoptionDisabledCount;
            mapProjectiveAdoptionDisabledPending = false;
        }
    };
    auto getPointMapReference = [&]() -> TrackingResult<SurfaceMapReferenceResult>& {
        if (!pointMapEvaluated) {
            pointMapReference = referenceMap_.buildReference(request);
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
        recordPendingTsdfRaycastAdoptionDisabled();
        recordPendingMapProjectiveAdoptionDisabled();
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
            dynamic_cast<const LegacyOctreeTsdfBackend*>(&fusionMap_);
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
        (void)refreshMeshReferenceIfNeeded();
        if (referenceOptions_.meshPatchReferenceEnabled && meshReferenceAvailable_) {
            ++referenceSummary_.meshCandidateCount;
            diagnostic.meshEvaluated = true;
            if (!meshReferenceHasRequiredPose(request)) {
                ++referenceSummary_.meshMissingPoseRejectCount;
                diagnostic.meshDecision = TrackingFusionReferenceDecision::MissingContext;
            } else {
                SurfaceMapReferenceRequest meshRequest = request;
                meshRequest.referenceSource = ReferenceSource::MeshPatch;
                auto meshReference = meshReferenceMap_.buildReference(meshRequest);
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
                        if (!referenceOptions_.adoptMeshPatchReference) {
                            diagnostic.meshDecision =
                                TrackingFusionReferenceDecision::AdoptionDisabled;
                            ++referenceSummary_.meshAdoptionDisabledCount;
                        } else {
                            diagnostic.meshDecision =
                                TrackingFusionReferenceDecision::Adopted;
                            ++referenceSummary_.meshReferenceCount;
                            recordPendingTsdfRaycastAdoptionDisabled();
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
    if (tsdfRaycastRequested && referenceOptions_.tsdfRaycastReferenceEnabled) {
        ++referenceSummary_.tsdfRaycastCandidateCount;
        diagnostic.tsdfRaycastEvaluated = true;
        if (!tsdfRaycastReferenceHasRequiredContext(request)) {
            ++referenceSummary_.tsdfRaycastMissingContextRejectCount;
            diagnostic.tsdfRaycastDecision =
                TrackingFusionReferenceDecision::MissingContext;
        } else {
            SurfaceMapReferenceRequest raycastRequest = request;
            raycastRequest.referenceSource = ReferenceSource::TsdfRaycast;
            auto raycastReference = fusionMap_.buildReference(raycastRequest);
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
                    if (!referenceOptions_.adoptTsdfRaycastReference) {
                        diagnostic.tsdfRaycastDecision =
                            TrackingFusionReferenceDecision::AdoptionDisabled;
                        if (request.allowReferenceRescue &&
                            referenceOptions_.allowTsdfRaycastReferenceRescue) {
                            tsdfRaycastRescueReference = raycastReference;
                            tsdfRaycastRescueReference.value.reference.provenance.requestedSource =
                                request.referenceSource;
                            tsdfRaycastRescueReference.value.reference.provenance.selectionKind =
                                ReferenceSelectionKind::Rescue;
                            tsdfRaycastRescueReference.value.reference.provenance.adoptionDisabled =
                                true;
                            tsdfRaycastRescueAvailable = true;
                            tsdfRaycastAdoptionDisabledPending = true;
                        } else {
                            ++referenceSummary_.tsdfRaycastAdoptionDisabledCount;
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
                        tsdfRaycastRescueReference.value.reference.provenance.adoptionDisabled =
                            !referenceOptions_.adoptTsdfRaycastReference;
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
    if (mapProjectiveRequested && referenceOptions_.mapProjectiveReferenceEnabled) {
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
            auto mapProjectiveReference = buildMapProjectiveReference(request);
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
                    if (!referenceOptions_.adoptMapProjectiveReference) {
                        diagnostic.mapProjectiveDecision =
                            TrackingFusionReferenceDecision::AdoptionDisabled;
                        if (request.allowReferenceRescue &&
                            referenceOptions_.allowMapProjectiveReferenceRescue) {
                            mapProjectiveRescueReference = mapProjectiveReference;
                            ReferenceProvenance& provenance =
                                mapProjectiveRescueReference.value.reference.provenance;
                            provenance.requestedSource = request.referenceSource;
                            provenance.selectionKind = ReferenceSelectionKind::Rescue;
                            provenance.adoptionDisabled = true;
                            provenance.contributingFrameCount =
                                diagnostic.mapProjectiveFrameCount;
                            provenance.groundedFrameCount =
                                diagnostic.mapProjectiveGroundedFrameCount;
                            provenance.provisionalFrameCount =
                                diagnostic.mapProjectiveProvisionalFrameCount;
                            provenance.pointCount =
                                diagnostic.mapProjectivePointCount;
                            mapProjectiveRescueAvailable = true;
                            mapProjectiveAdoptionDisabledPending = true;
                        } else {
                            ++referenceSummary_.mapProjectiveAdoptionDisabledCount;
                        }
                    } else {
                        diagnostic.mapProjectiveDecision =
                            TrackingFusionReferenceDecision::Adopted;
                        ++referenceSummary_.mapProjectiveReferenceCount;
                        recordPendingTsdfRaycastAdoptionDisabled();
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
    if (guideRequested && referenceOptions_.guideFrameReferenceEnabled) {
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
                auto guideReference = buildGuideFrameReference(request);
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
                        if (!referenceOptions_.adoptGuideFrameReference) {
                            diagnostic.guideDecision =
                                TrackingFusionReferenceDecision::AdoptionDisabled;
                            ++referenceSummary_.guideFrameAdoptionDisabledCount;
                            ++referenceSummary_.pointMapFallbackCount;
                            return returnPointMapFallback();
                        }
                        diagnostic.guideDecision =
                            TrackingFusionReferenceDecision::Adopted;
                        ++referenceSummary_.guideFrameReferenceCount;
                        if (guideStaleRestartBypass) {
                            ++referenceSummary_.guideFrameStaleRestartRecoveryCount;
                        }
                        recordPendingTsdfRaycastAdoptionDisabled();
                        recordPendingMapProjectiveAdoptionDisabled();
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
        tsdfRaycastAdoptionDisabledPending = false;
        ++referenceSummary_.tsdfRaycastReferenceCount;
        recordPendingMapProjectiveAdoptionDisabled();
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

const std::vector<TrackingFusionReferenceFrameDiagnostic>&
TrackingFusionSurfaceMap::referenceFrameDiagnostics() const noexcept
{
    return referenceFrameDiagnostics_;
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
            !referenceOptions_.adoptTsdfRaycastReference &&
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
