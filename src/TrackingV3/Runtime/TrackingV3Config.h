#pragma once

#include "TrackingV3/Fcgf/FcgfDescriptorIndex.h"

#include <optional>

#include "TrackingV3/Align/PriorPoseFineAligner.h"
#include "TrackingV3/Backend/CudaTsdfSurfaceState.h"
#include "TrackingV3/Coarse/GpuCoarseAligners.h"
#include "TrackingV3/Map/FusionEligibilityPolicy.h"
#include "TrackingV3/Map/LegacyOctreeTsdfBackend.h"
#include "TrackingV3/Map/TrackingFusionSurfaceMap.h"
#include "TrackingV3/Pipeline/BasicTrackingPipeline.h"
#include "TrackingV3/Pose/SequentialSurfacePoseProvider.h"
#include "TrackingV3/Preprocess/SurfaceFrameIslandFilter.h"
#include "TrackingV3/Prior/LkMotionPriorEstimator.h"
#include "TrackingV3/TrackingTypes.h"
#include "TrackingV3/TrackingResult.h"
#include "TrackingV3/Validate/SurfacePoseValidator.h"
#include "Utils/json.hpp"

#include <cstddef>
#include <cstdint>
#include <string>

namespace aidite::slam::tracking_v3 {

enum class TrackingV3FallbackPolicy {
    Default,
    LegacyTsdfReferenceRescue,
    LegacyGuideFrameReferenceRescue,
    LegacyRaycastParticleReferenceRescue,
};

const char* trackingV3FallbackPolicyName(TrackingV3FallbackPolicy policy) noexcept;

struct OnlineLoopOptions {
    bool enabled = false;
    bool finalizeBatchEnd = false;
    bool enableFinalTsdfRefusion = true;
    bool enableLoopClosureTrigger = true;
    bool enablePostRelocTrigger = true;
    bool enableDriftBudgetTrigger = true;
    bool enableIdleOpportunisticTrigger = true;
    bool enableOptimizationEvents = true;
    std::size_t framesPerSubmap = 8;
    double submapVoxelMm = 0.45;
    int minLoopFrameGap = 40;
    double minLoopSurfaceErrorMm = 0.6;
    std::size_t minNewEdgesToTrigger = 2;
    int coalesceWindowMs = 350;
    int cooldownMs = 1800;
    double emergencySurfaceErrorMm = 3.0;
    double maxPostSurfaceErrorMm = 0.5;
    std::size_t postRelocStableFrames = 8;
    std::size_t driftBudgetFrames = 80;
    double driftBudgetPathMm = 80.0;
    double driftBudgetRotationDeg = 90.0;
    std::size_t idleConsecutiveFrames = 15;
    double idleMaxStepTranslationMm = 0.3;
    double idleMaxStepRotationDeg = 0.5;
};

// Immutable parsed configuration shared by every Tracking V3 host.
class TrackingV3Config final {
public:
    const nlohmann::json& root() const noexcept;
    const nlohmann::json* trackingV3() const noexcept;
    const std::string& sourceJson() const noexcept;
    const std::string& digest() const noexcept;
    const std::string& componentGraphDigest() const noexcept;
    bool usesSlamInterface() const noexcept;
    OptimizationMode optimizationMode() const noexcept;
    const OnlineLoopOptions& onlineLoopOptions() const noexcept { return onlineLoopOptions_; }
    bool deferRoutineRevisits() const noexcept;
    TrackingV3FallbackPolicy fallbackPolicy() const noexcept;
    const FusionEligibilityOptions& fusionEligibilityOptions() const noexcept;
    const TrackingFusionReferenceOptions& referenceOptions() const noexcept;
    const SequentialSurfacePoseProviderOptions& motionPriorOptions() const noexcept;
    const LkMotionPriorEstimatorOptions& diagnosticLkMotionPriorOptions() const noexcept;
    bool usesDiagnosticLkMotionPrior() const noexcept;
    const PriorPoseFineAlignerOptions& fineAlignerOptions() const noexcept;
    const BasicTrackingPipelineOptions& pipelineOptions() const noexcept;
    const SurfacePoseValidatorOptions& poseValidatorOptions() const noexcept;
    const SurfaceFrameIslandFilterOptions& islandFilterOptions() const noexcept;
    const LegacyOctreeTsdfBackendOptions& legacyOctreeOptions() const noexcept;
    const CudaTsdfSurfaceStateOptions& cudaTsdfSurfaceStateOptions() const noexcept;
    const GpuCoarseAlignerOptions& gpuCoarseAlignerOptions() const noexcept { return gpuCoarseAlignerOptions_; }
    const std::optional<FcgfOptions>& fcgfRelocOptions() const noexcept { return fcgfRelocOptions_; }

private:
    friend class TrackingV3ConfigLoader;

    nlohmann::json root_ = nlohmann::json::object();
    std::string sourceJson_;
    std::string digest_;
    std::string componentGraphDigest_;
    bool usesSlamInterface_ = false;
    OptimizationMode optimizationMode_ = OptimizationMode::Mode00;
    OnlineLoopOptions onlineLoopOptions_{};
    bool deferRoutineRevisits_ = true;
    TrackingV3FallbackPolicy fallbackPolicy_ = TrackingV3FallbackPolicy::Default;
    FusionEligibilityOptions fusionEligibilityOptions_{};
    TrackingFusionReferenceOptions referenceOptions_{};
    SequentialSurfacePoseProviderOptions motionPriorOptions_{};
    LkMotionPriorEstimatorOptions diagnosticLkMotionPriorOptions_{};
    bool usesDiagnosticLkMotionPrior_ = false;
    PriorPoseFineAlignerOptions fineAlignerOptions_{};
    BasicTrackingPipelineOptions pipelineOptions_{};
    SurfacePoseValidatorOptions poseValidatorOptions_{};
    SurfaceFrameIslandFilterOptions islandFilterOptions_{};
    LegacyOctreeTsdfBackendOptions legacyOctreeOptions_{};
    CudaTsdfSurfaceStateOptions cudaTsdfSurfaceStateOptions_{};
    GpuCoarseAlignerOptions gpuCoarseAlignerOptions_{};
    std::optional<FcgfOptions> fcgfRelocOptions_;
};

class TrackingV3ConfigLoader final {
public:
    static TrackingResult<TrackingV3Config> load(std::string jsonConfig);
};

} // namespace aidite::slam::tracking_v3
