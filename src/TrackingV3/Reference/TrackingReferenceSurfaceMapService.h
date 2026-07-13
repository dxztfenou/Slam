#pragma once

#include "TrackingV3/Map/FusionEligibilityPolicy.h"
#include "TrackingV3/Map/PointCloudSurfaceMap.h"
#include "TrackingV3/Map/SurfaceMap.h"
#include "TrackingV3/Reference/TrackingReferenceMapService.h"
#include "TrackingV3/Surface/RetainedSurfaceFrame.h"

#include <vector>

namespace aidite::slam::tracking_v3 {

class CudaTsdfSurfaceState;

struct TrackingReferenceSurfaceMapServiceOptions {
    bool pointMapUpdateFollowsTrackingMap = true;
    bool updatePointMapInHotPath = false;
    bool allowPointMapReferenceFallback = false;
    bool updateFinalFusionInHotPath = false;
    bool preferTrackingMapForFinalMesh = true;
    bool preferResidentCudaReference = false;
    bool allowResidentCudaReferenceAsPrimaryTsdf = false;
    bool updateTrackingMapInHotPath = true;
    bool retainAcceptedFramesForFinalMesh = true;
    bool flushAcceptedFrameJournalForFinalMesh = true;
    int bootstrapFrameCount = 16;
    int nativeReferenceJournalWarmFrameCount = 64;
};

class TrackingReferenceSurfaceMapService final
    : public TrackingReferenceMapService {
public:
    TrackingReferenceSurfaceMapService(PointCloudSurfaceMap& pointMap,
                                       SurfaceMap& trackingMap,
                                       SurfaceMap& finalFusionMap,
                                       FusionEligibilityOptions eligibilityOptions,
                                       TrackingReferenceSurfaceMapServiceOptions options = {},
                                       CudaTsdfSurfaceState* cudaTsdfSurfaceState = nullptr,
                                       SurfaceMap* nativeReferenceMap = nullptr);

    TrackingReferenceMapBackendKind backendKind() const noexcept override;
    const char* name() const noexcept override;

    TrackingResult<SurfaceMapUpdateResult> updateAcceptedFrame(
        const TrackingReferenceUpdateRequest& request) override;

    TrackingResult<ReferenceResult> acquireReference(
        const SurfaceMapReferenceRequest& request) override;

    TrackingResult<SurfaceMapMeshResult> extractFinalMesh() override;

    const TrackingReferenceServiceStats& stats() const noexcept override;

    const FusionEligibilitySummary& fusionEligibilitySummary() const noexcept;

private:
    TrackingResult<SurfaceMapUpdateResult> makeSkippedUpdate(
        const SurfaceMapIntegrationRequest& request,
        SurfaceMapBackendKind backendKind) const;
    TrackingResult<ReferenceResult> tryAcquireResidentCudaReference(
        const SurfaceMapReferenceRequest& request);
    void retainFinalMeshJournalFrame(
        const SurfaceMapIntegrationRequest& request,
        const FusionEligibilityDecision& eligibility,
        bool trackingEligible);

    PointCloudSurfaceMap& pointMap_;
    SurfaceMap& trackingMap_;
    SurfaceMap& finalFusionMap_;
    SurfaceMap* nativeReferenceMap_ = nullptr;
    FusionEligibilityPolicy fusionEligibility_;
    TrackingReferenceSurfaceMapServiceOptions options_{};
    CudaTsdfSurfaceState* cudaTsdfSurfaceState_ = nullptr;
    TrackingReferenceServiceStats stats_{};
    int trackingMapIntegratedFrameCount_ = 0;
    struct FinalMeshJournalEntry {
        RetainedSurfaceFrame frame;
        Eigen::Matrix4f frameToMapPose = Eigen::Matrix4f::Identity();
        SurfaceMapIntegrationAttribution attribution =
            SurfaceMapIntegrationAttribution::FinalFusion;
        std::size_t frameValidPointCount = 0;
        std::size_t frameTotalPointCount = 0;
        double frameValidRatio = 0.0;
        MotionPriorSource priorSource = MotionPriorSource::None;
        ReferenceSource referenceSource = ReferenceSource::None;
        double alignmentResidual = 0.0;
        double alignmentOverlap = 0.0;
        int alignmentCorrespondenceCount = 0;
        int alignmentIterationCount = 0;
        double alignmentConfidence = 0.0;
        double poseUpdateTranslationMm = 0.0;
        double poseUpdateRotationRad = 0.0;
        bool alignmentLargeUpdateRecovery = false;
        bool alignmentStable = false;
        bool selectedFromGuideFrame = false;
        bool skipFrameConsistencyFilter = false;
        bool bootstrapFrame = false;
    };
    SurfaceMapIntegrationRequest makeJournalReplayRequest(
        const FinalMeshJournalEntry& entry) const;
    TrackingResult<SurfaceMapUpdateResult> flushFinalMeshJournalToTrackingMap();
    TrackingResult<SurfaceMapUpdateResult>
    flushFinalMeshJournalToNativeReferenceMap();

    std::vector<FinalMeshJournalEntry> finalMeshJournal_;
    bool finalMeshJournalFlushed_ = false;
    std::size_t finalMeshJournalFlushedCount_ = 0;
    bool nativeReferenceJournalCacheInitialized_ = false;
    std::size_t nativeReferenceJournalFlushedCount_ = 0;
};

} // namespace aidite::slam::tracking_v3
