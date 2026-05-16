#pragma once

#include "TrackingV3/TrackingStatusCode.h"
#include "TrackingV3/TrackingTypes.h"

#include <Eigen/Core>

#include <optional>

namespace aidite::slam::tracking_v3 {

struct TrackingFrameRecord {
    int frameId = -1;
    Eigen::Matrix4f pose = Eigen::Matrix4f::Identity();
    bool poseValid = false;
};

struct TrackingRiskEvent {
    int frameId = -1;
    TrackingRiskReason reason = TrackingRiskReason::None;
    int correspondenceCount = 0;
    double overlap = 0.0;
};

enum class OptimizationRequestKind : uint8_t {
    None,
    Continuous,
    BatchEnd,
};

struct OptimizationRequest {
    OptimizationRequestKind kind = OptimizationRequestKind::None;
    OptimizationMode mode = OptimizationMode::Mode00;
    int frameId = -1;
};

struct OptimizationResult {
    OptimizationRequestKind kind = OptimizationRequestKind::None;
    OptimizationMode mode = OptimizationMode::Mode00;
    int frameId = -1;
    TrackingStatusCode status = TrackingStatusCode::NotImplemented;
};

using OptionalOptimizationRequest = std::optional<OptimizationRequest>;

} // namespace aidite::slam::tracking_v3
