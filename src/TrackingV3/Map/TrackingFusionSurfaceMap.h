#pragma once

#include "TrackingV3/Map/FusionEligibilityPolicy.h"
#include "TrackingV3/Map/PointCloudSurfaceMap.h"
#include "TrackingV3/Map/SurfaceMap.h"

#include <deque>
#include <cstdint>
#include <vector>

namespace aidite::slam::tracking_v3 {

struct TrackingFusionReferenceSummary {
    int requestedCount = 0;
    int meshCandidateCount = 0;
    int meshReferenceCount = 0;
    int pointMapFallbackCount = 0;
    int meshAdoptionDisabledCount = 0;
    int meshMissingPoseRejectCount = 0;
    int meshQualityRejectCount = 0;
    int meshPointMapBetterRejectCount = 0;
    int tsdfRaycastCandidateCount = 0;
    int tsdfRaycastReferenceCount = 0;
    int tsdfRaycastAdoptionDisabledCount = 0;
    int tsdfRaycastMissingContextRejectCount = 0;
    int tsdfRaycastLowSourceRejectCount = 0;
    int tsdfRaycastQualityRejectCount = 0;
    int tsdfRaycastPointMapBetterRejectCount = 0;
    int mapProjectiveCandidateCount = 0;
    int mapProjectiveReferenceCount = 0;
    int mapProjectiveAdoptionDisabledCount = 0;
    int mapProjectiveMissingContextRejectCount = 0;
    int mapProjectiveFusionContextRejectCount = 0;
    int mapProjectiveQualityRejectCount = 0;
    int mapProjectivePointMapBetterRejectCount = 0;
    int mapProjectivePoseStepRejectCount = 0;
    int guideFrameCandidateCount = 0;
    int guideFrameReferenceCount = 0;
    int guideFrameAdoptionDisabledCount = 0;
    int guideFrameMissingContextRejectCount = 0;
    int guideFrameQualityRejectCount = 0;
    int guideFramePointMapBetterRejectCount = 0;
    int guideFramePointMapRescueCount = 0;
    int guideFrameStaleRestartBypassCount = 0;
    int guideFrameStaleRestartRecoveryCount = 0;
    int guideFramePoseStepRejectCount = 0;
    int guideFrameFusionRiskRejectCount = 0;
    int guideFrameConsecutiveRejectCount = 0;
    int meshRefreshCount = 0;
    int meshRefreshSkippedCount = 0;
    int meshRefreshFailedCount = 0;
    int lastMeshIntegratedFrameCount = 0;
    std::size_t lastMeshVertexCount = 0;
    std::size_t lastMeshFaceCount = 0;
    TrackingStatusCode lastMeshStatus = TrackingStatusCode::NotImplemented;
    int lastMeshReferenceValidCount = 0;
    double lastMeshReferenceOverlap = 0.0;
    int lastTsdfRaycastReferenceValidCount = 0;
    int lastTsdfRaycastReferenceSourceValidCount = 0;
    double lastTsdfRaycastReferenceOverlap = 0.0;
    int lastMapProjectiveReferenceValidCount = 0;
    double lastMapProjectiveReferenceOverlap = 0.0;
    int lastMapProjectiveFrameCount = 0;
    int lastMapProjectiveFusionEligibleFrameCount = 0;
    int lastMapProjectiveGroundedFrameCount = 0;
    int lastMapProjectiveProvisionalFrameCount = 0;
    std::size_t lastMapProjectivePointCount = 0;
    double lastMapProjectivePredictedStepMm = 0.0;
    double lastMapProjectivePredictedRotationRad = 0.0;
    int lastGuideFrameReferenceValidCount = 0;
    double lastGuideFrameReferenceOverlap = 0.0;
    double lastGuideFramePredictedStepMm = 0.0;
    double lastGuideFramePredictedRotationRad = 0.0;
    int lastGuideFrameConsecutiveCount = 0;
    int lastPointMapReferenceValidCount = 0;
    double lastPointMapReferenceOverlap = 0.0;
};

enum class TrackingFusionReferenceCandidate : uint8_t {
    None = 0,
    PointMap = 1,
    MeshPatch = 2,
    TsdfRaycast = 3,
    GuideFrame = 4,
    MapProjective = 5,
};

enum class TrackingFusionReferenceDecision : uint8_t {
    None = 0,
    NotEvaluated = 1,
    MissingContext = 2,
    CandidateFailed = 3,
    QualityRejected = 4,
    LowSourceSupport = 5,
    PointMapBetter = 6,
    RiskRejected = 7,
    AdoptionDisabled = 8,
    Adopted = 9,
    Fallback = 10,
};

struct TrackingFusionReferenceFrameDiagnostic {
    int frameId = -1;
    ReferenceSource requestedSource = ReferenceSource::None;
    bool predictedPoseValid = false;
    MotionPriorSource predictedPoseSource = MotionPriorSource::None;
    double predictedPoseConfidence = 0.0;
    bool lastAcceptedPoseValid = false;
    int lastAcceptedFrameId = -1;
    bool allowReferenceRescue = true;
    TrackingFusionReferenceCandidate selectedCandidate =
        TrackingFusionReferenceCandidate::None;
    ReferenceSource selectedSource = ReferenceSource::None;
    TrackingStatusCode selectedStatus = TrackingStatusCode::NotImplemented;

    bool pointMapEvaluated = false;
    TrackingStatusCode pointMapStatus = TrackingStatusCode::NotImplemented;
    int pointMapValidCount = 0;
    double pointMapOverlap = 0.0;
    TrackingFusionReferenceDecision pointMapDecision =
        TrackingFusionReferenceDecision::NotEvaluated;

    bool meshEvaluated = false;
    TrackingStatusCode meshStatus = TrackingStatusCode::NotImplemented;
    int meshValidCount = 0;
    double meshOverlap = 0.0;
    TrackingFusionReferenceDecision meshDecision =
        TrackingFusionReferenceDecision::NotEvaluated;

    bool tsdfRaycastEvaluated = false;
    TrackingStatusCode tsdfRaycastStatus = TrackingStatusCode::NotImplemented;
    int tsdfRaycastValidCount = 0;
    int tsdfRaycastSourceValidCount = 0;
    int tsdfRaycastTemplateValidCount = 0;
    int tsdfRaycastNativeValidCount = 0;
    int tsdfRaycastGuidePointCount = 0;
    int tsdfRaycastGuideSource = 0;
    double tsdfRaycastOverlap = 0.0;
    TrackingFusionReferenceDecision tsdfRaycastDecision =
        TrackingFusionReferenceDecision::NotEvaluated;

    bool guideEvaluated = false;
    TrackingStatusCode guideStatus = TrackingStatusCode::NotImplemented;
    int guideValidCount = 0;
    double guideOverlap = 0.0;
    double guideStepMm = 0.0;
    double guideStepRad = 0.0;
    int guideConsecutive = 0;
    bool guideStaleRestartRecovery = false;
    TrackingFusionReferenceDecision guideDecision =
        TrackingFusionReferenceDecision::NotEvaluated;

    bool mapProjectiveEvaluated = false;
    TrackingStatusCode mapProjectiveStatus = TrackingStatusCode::NotImplemented;
    int mapProjectiveValidCount = 0;
    double mapProjectiveOverlap = 0.0;
    int mapProjectiveFrameCount = 0;
    int mapProjectiveFusionEligibleFrameCount = 0;
    int mapProjectiveGroundedFrameCount = 0;
    int mapProjectiveProvisionalFrameCount = 0;
    std::size_t mapProjectivePointCount = 0;
    double mapProjectiveStepMm = 0.0;
    double mapProjectiveStepRad = 0.0;
    TrackingFusionReferenceDecision mapProjectiveDecision =
        TrackingFusionReferenceDecision::NotEvaluated;
};

struct TrackingFusionReferenceOptions {
    bool meshPatchReferenceEnabled = true;
    bool adoptMeshPatchReference = false;
    bool requirePredictedPoseForMeshReference = true;
    int minMeshReferenceValidCount = 48;
    double minMeshReferenceOverlap = 0.90;
    double maxMeshReferenceOverlapDropFromPointMap = 0.0;
    bool tsdfRaycastReferenceEnabled = true;
    bool adoptTsdfRaycastReference = false;
    bool allowTsdfRaycastReferenceRescue = false;
    bool requirePredictedPoseForTsdfRaycastReference = true;
    int minTsdfRaycastReferenceValidCount = 64;
    double minTsdfRaycastReferenceOverlap = 0.45;
    double minTsdfRaycastWeakPointMapRescueOverlap = 0.30;
    double maxTsdfRaycastReferenceOverlapDropFromPointMap = 0.20;
    bool mapProjectiveReferenceEnabled = true;
    bool adoptMapProjectiveReference = false;
    bool allowMapProjectiveReferenceRescue = false;
    int minMapProjectiveReferenceFrames = 2;
    int maxMapProjectiveReferenceFrames = 4;
    int maxMapProjectiveStoredFrames = 8;
    std::size_t maxMapProjectivePointsPerFrame = 12000;
    std::size_t maxMapProjectiveReferencePoints = 60000;
    int minMapProjectiveFusionEligibleFrames = 1;
    int minMapProjectiveReferenceValidCount = 64;
    double minMapProjectiveReferenceOverlap = 0.45;
    double maxMapProjectiveReferenceOverlapDropFromPointMap = 0.20;
    double maxMapProjectivePredictedStepMm = 6.0;
    double maxMapProjectivePredictedRotationRad = 0.25;
    bool guideFrameReferenceEnabled = true;
    bool adoptGuideFrameReference = true;
    int minGuideFrameReferenceValidCount = 48;
    double minGuideFrameReferenceOverlap = 0.45;
    double maxGuideFrameReferenceOverlapDropFromPointMap = 0.25;
    double maxGuideFramePredictedStepMm = 4.0;
    double maxGuideFramePredictedRotationRad = 0.20;
    bool requireLastFusionEligibleForGuideFrameReference = true;
    bool allowGuideFrameFusionRiskRescue = false;
    bool allowGuideFramePointMapRescue = true;
    bool allowGuideFrameStaleRestartRecovery = false;
    double maxPointMapOverlapForGuideFrameFusionRiskRescue = 0.45;
    int maxConsecutiveGuideFrameReferences = 3;
    double maxGuideFrameStaleRestartStepMm = 8.0;
    double maxGuideFrameStaleRestartRotationRad = 0.15;
    int minGuideFrameStaleRestartFrameGap = 8;
};

class TrackingFusionSurfaceMap final : public SurfaceMap {
public:
    TrackingFusionSurfaceMap(SurfaceMap& referenceMap, SurfaceMap& fusionMap);
    TrackingFusionSurfaceMap(SurfaceMap& referenceMap,
                             SurfaceMap& fusionMap,
                             FusionEligibilityOptions fusionEligibilityOptions,
                             TrackingFusionReferenceOptions referenceOptions = {});

    SurfaceMapBackendKind backendKind() const noexcept override;
    const char* name() const noexcept override;
    TrackingResult<SurfaceMapUpdateResult> integrate(const SurfaceMapIntegrationRequest& request) override;
    TrackingResult<SurfaceMapReferenceResult> buildReference(const SurfaceMapReferenceRequest& request) override;
    TrackingResult<SurfaceMapMeshResult> extractMesh() override;

    SurfaceMap& referenceMap() noexcept;
    const SurfaceMap& referenceMap() const noexcept;
    SurfaceMap& fusionMap() noexcept;
    const SurfaceMap& fusionMap() const noexcept;
    const FusionEligibilitySummary& fusionEligibilitySummary() const noexcept;
    const FusionEligibilityOptions& fusionEligibilityOptions() const noexcept;
    const TrackingFusionReferenceSummary& referenceSummary() const noexcept;
    const TrackingFusionReferenceOptions& referenceOptions() const noexcept;
    const std::vector<TrackingFusionReferenceFrameDiagnostic>&
    referenceFrameDiagnostics() const noexcept;
    void setMeshPatchReferenceEnabled(bool enabled) noexcept;
    bool meshPatchReferenceEnabled() const noexcept;

private:
    struct ProjectiveReferenceFrame {
        int frameId = -1;
        PointCloudSurfaceMapSnapshot snapshot{};
        Eigen::Matrix4f frameToMapPose = Eigen::Matrix4f::Identity();
        bool fusionEligible = false;
        bool groundedReference = false;
        bool provisionalReference = false;
    };
    enum class GuideFrameRiskGateResult : uint8_t {
        Accepted = 0,
        PoseStepRejected = 1,
        FusionRiskRejected = 2,
        ConsecutiveRejected = 3,
        StaleRestartRecoveryAccepted = 4,
    };

    bool refreshMeshReferenceIfNeeded();
    void recordPointMapReferenceQuality(const TrackingResult<SurfaceMapReferenceResult>& reference) noexcept;
    void recordMeshReferenceQuality(const TrackingResult<SurfaceMapReferenceResult>& reference) noexcept;
    void recordTsdfRaycastReferenceQuality(
        const TrackingResult<SurfaceMapReferenceResult>& reference) noexcept;
    void recordMapProjectiveReferenceQuality(
        const TrackingResult<SurfaceMapReferenceResult>& reference) noexcept;
    void recordGuideFrameReferenceQuality(const TrackingResult<SurfaceMapReferenceResult>& reference) noexcept;
    bool meshReferenceHasRequiredPose(const SurfaceMapReferenceRequest& request) noexcept;
    bool meshReferencePassesQualityGate(const SurfaceMapReferenceResult& meshReference,
                                        const SurfaceMapReferenceResult* pointMapReference) noexcept;
    bool tsdfRaycastReferenceHasRequiredContext(
        const SurfaceMapReferenceRequest& request) noexcept;
    bool tsdfRaycastReferencePassesQualityGate(
        const SurfaceMapReferenceResult& tsdfRaycastReference,
        const SurfaceMapReferenceResult* pointMapReference,
        bool allowReferenceRescue) noexcept;
    void rememberProjectiveReferenceFrame(const SurfaceMapIntegrationRequest& request,
                                          bool fusionEligible,
                                          bool groundedReference,
                                          bool provisionalReference);
    std::vector<const ProjectiveReferenceFrame*> selectMapProjectiveFrames() const;
    bool mapProjectiveReferenceHasRequiredContext(
        const SurfaceMapReferenceRequest& request) noexcept;
    const ProjectiveReferenceFrame* latestGroundedProjectiveAnchor() const noexcept;
    bool provisionalReferenceCanInheritGrounding(
        const SurfaceMapIntegrationRequest& request) const noexcept;
    const ProjectiveReferenceFrame* latestMapProjectiveRiskAnchor() const noexcept;
    bool mapProjectiveReferencePassesRiskGate(
        const SurfaceMapReferenceRequest& request) noexcept;
    TrackingResult<SurfaceMapReferenceResult> buildMapProjectiveReference(
        const SurfaceMapReferenceRequest& request);
    bool mapProjectiveReferencePassesQualityGate(
        const SurfaceMapReferenceResult& mapProjectiveReference,
        const SurfaceMapReferenceResult* pointMapReference) noexcept;
    bool guideFrameReferenceHasRequiredContext(const SurfaceMapReferenceRequest& request) noexcept;
    GuideFrameRiskGateResult evaluateGuideFrameReferenceRiskGate(
        const SurfaceMapReferenceRequest& request) noexcept;
    bool guideFrameStaleRestartRecoveryAllowed(
        const SurfaceMapReferenceRequest& request) const noexcept;
    bool guideFrameFusionRiskRescueAllowed(
        const SurfaceMapReferenceResult* pointMapReference) const noexcept;
    TrackingResult<SurfaceMapReferenceResult> buildGuideFrameReference(
        const SurfaceMapReferenceRequest& request);
    bool guideFrameReferencePassesQualityGate(
        const SurfaceMapReferenceResult& guideFrameReference,
        const SurfaceMapReferenceResult* pointMapReference) noexcept;
    void resetGuideFrameConsecutiveCount() noexcept;
    void recordGuideFrameAccepted() noexcept;

    SurfaceMap& referenceMap_;
    SurfaceMap& fusionMap_;
    FusionEligibilityPolicy fusionEligibility_;
    TrackingFusionReferenceOptions referenceOptions_{};
    PointCloudSurfaceMap meshReferenceMap_;
    PointCloudSurfaceMap mapProjectiveReferenceMap_;
    PointCloudSurfaceMap guideFrameReferenceMap_;
    std::deque<ProjectiveReferenceFrame> projectiveReferenceHistory_;
    TrackingFusionReferenceSummary referenceSummary_{};
    std::vector<TrackingFusionReferenceFrameDiagnostic> referenceFrameDiagnostics_{};
    bool meshReferenceAvailable_ = false;
    bool meshReferenceDirty_ = false;
    int consecutiveGuideFrameReferenceCount_ = 0;
    int fusionIntegrationsSinceMeshRefresh_ = 0;
    int meshReferenceRefreshInterval_ = 1;
    int minMeshReferenceIntegratedFrames_ = 4;
    std::size_t minMeshReferenceVertices_ = 200;
};

} // namespace aidite::slam::tracking_v3
