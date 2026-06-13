#pragma once

#include "TrackingV3/Surface/SurfaceFrame.h"
#include "TrackingV3/TrackingStatusCode.h"
#include "TrackingV3/TrackingTypes.h"

#include <cstdint>
#include <vector>

namespace aidite::slam::tracking_v3 {

enum class TrackingPipelineStage : uint8_t {
    Pipeline,
    Preprocess,
    FrameQuality,
    Reference,
    CoarseAlign,
    MotionPrior,
    PoseInitializer,
    FineAlign,
    PoseValidate,
    ReLOC,
    StateCommit,
    MapUpdate,
    Metrics,
    OptimizationScheduler,
    ResultPublisher,
};

struct TrackingPipelineInput {
    const SurfaceFrame* frame = nullptr;
    ComputeContext context{};
};

struct TrackingPipelineStageStatus {
    TrackingPipelineStage stage = TrackingPipelineStage::Pipeline;
    TrackingStatusCode status = TrackingStatusCode::NotImplemented;
};

struct TrackingPipelineResult {
    int frameId = -1;
    TrackingStatusCode status = TrackingStatusCode::NotImplemented;
    bool completed = false;
    TrackingDecision decision{};
    std::vector<TrackingPipelineStageStatus> stageStatuses{};
};

} // namespace aidite::slam::tracking_v3
