#pragma once

#include "TrackingV3/Map/SurfaceMapTypes.h"

#include <cstddef>
#include <vector>

namespace aidite::slam::tracking_v3 {

enum class FusionEligibilityReason : uint8_t {
    Eligible,
    InvalidInput,
    InsufficientPoints,
    LowValidRatio,
    InitialOnlyAfterBootstrap,
    UnstableAlignment,
    LowOverlap,
    LowCorrespondence,
    HighResidual,
    LargePoseUpdate,
    LargeStepFromLastFusion,
    RoutineFusionCadence,
};

struct FusionEligibilityOptions {
    std::size_t minValidPointCount = 50000;
    double minValidRatio = 0.001;
    bool requireFineAlignmentAfterBootstrap = true;
    bool requireStableAlignmentAfterBootstrap = true;
    double minOverlap = 0.20;
    int minCorrespondenceCount = 160;
    double maxResidualMm = 1.20;
    double maxPoseUpdateTranslationMm = 8.0;
    double maxPoseUpdateRotationRad = 0.35;
    bool allowLargePoseUpdateRecovery = true;
    double maxLargePoseUpdateRecoveryStepFromLastFusionMm = 32.0;
    double maxStepFromLastFusionMm = 0.0;
    int routineFusionFrameStride = 1;
    bool gateFusionMapIntegration = true;
    bool bypassFusionMapGateForInsufficientPoints = false;
};

struct FusionEligibilityDecision {
    bool eligible = false;
    FusionEligibilityReason reason = FusionEligibilityReason::InvalidInput;
    double stepFromLastFusionMm = 0.0;
};

struct FusionEligibilitySummary {
    int evaluatedCount = 0;
    int eligibleCount = 0;
    int skippedCount = 0;
    int bootstrapAcceptedCount = 0;
    int invalidInputCount = 0;
    int insufficientPointsCount = 0;
    int lowValidRatioCount = 0;
    int initialOnlyAfterBootstrapCount = 0;
    int unstableAlignmentCount = 0;
    int lowOverlapCount = 0;
    int lowCorrespondenceCount = 0;
    int highResidualCount = 0;
    int largePoseUpdateCount = 0;
    int largePoseUpdateRecoveryCount = 0;
    int largeStepFromLastFusionCount = 0;
    int routineFusionCadenceCount = 0;
    int integratedFrameCount = 0;
    int lastFrameId = -1;
    FusionEligibilityReason lastReason = FusionEligibilityReason::InvalidInput;
    double lastStepFromLastFusionMm = 0.0;
    std::vector<int> eligibleFrameIds;
    std::vector<int> skippedFrameIds;
};

class FusionEligibilityPolicy {
public:
    FusionEligibilityPolicy() = default;
    explicit FusionEligibilityPolicy(FusionEligibilityOptions options);

    FusionEligibilityDecision decide(const SurfaceMapIntegrationRequest& request);
    void recordIntegrated(const SurfaceMapIntegrationRequest& request) noexcept;
    const FusionEligibilitySummary& summary() const noexcept;
    const FusionEligibilityOptions& options() const noexcept;
    void reset() noexcept;

private:
    void recordSkipped(FusionEligibilityReason reason,
                       const SurfaceMapIntegrationRequest& request,
                       double stepFromLastFusionMm) noexcept;
    FusionEligibilityDecision accept(const SurfaceMapIntegrationRequest& request,
                                     double stepFromLastFusionMm) noexcept;

    FusionEligibilityOptions options_{};
    FusionEligibilitySummary summary_{};
    Eigen::Matrix4f lastFusionPose_ = Eigen::Matrix4f::Identity();
    bool hasLastFusionPose_ = false;
};

const char* fusionEligibilityReasonName(FusionEligibilityReason reason) noexcept;

} // namespace aidite::slam::tracking_v3
