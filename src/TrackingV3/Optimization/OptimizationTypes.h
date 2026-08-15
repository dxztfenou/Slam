#pragma once

#include "TrackingV3/Optimization/GraphTypes.h"
#include "TrackingV3/TrackingStatusCode.h"
#include "TrackingV3/TrackingTypes.h"

#include <Eigen/Core>

#include <cstddef>
#include <cstdint>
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

enum class OptimizationRequestState : uint8_t {
    None,
    Queued,
    Running,
    Ready,
    Rejected,
    Stale,
    Cancelled,
};

enum class OptimizationBackendKind : uint8_t {
    None,
    ShadowLocal,
    InternalPoseGraph,
    ExternalPoseGraph,
};

enum class OptimizationFallbackReason : uint8_t {
    None,
    ExternalBackendUnavailable,
};

enum class OptimizationGraphAdmissibility : uint8_t {
    Unknown,
    Ready,
    NeedsResync,
    EmptyGraph,
    MissingSequentialEdges,
    NoUsableSurfaceRevisitEdges,
};

enum class OptimizationRefusionGate : uint8_t {
    Unknown,
    NotReady,
    Ready,
    TranslationOnlyBackend,
    Se3BackendNotValidated,
    ExcessivePoseDelta,
    NoUsableSurfaceRevisitEdges,
};

struct OptimizationRequest {
    uint64_t requestId = 0;
    OptimizationRequestKind kind = OptimizationRequestKind::None;
    OptimizationMode mode = OptimizationMode::Mode00;
    int frameId = -1;
    GraphEpoch targetEpoch{};
    bool fullResync = false;
    OptimizationRequestState state = OptimizationRequestState::None;
};

struct OptimizationResult {
    uint64_t requestId = 0;
    OptimizationRequestKind kind = OptimizationRequestKind::None;
    OptimizationMode mode = OptimizationMode::Mode00;
    int frameId = -1;
    GraphEpoch baseEpoch{};
    uint64_t globalVersion = 0;
    std::size_t nodeCount = 0;
    std::size_t sequentialEdgeCount = 0;
    std::size_t surfaceRevisitEdgeCount = 0;
    std::size_t rejectedSurfaceRevisitEdgeCount = 0;
    std::size_t switchedSurfaceRevisitEdgeCount = 0;
    std::size_t changedPoseCount = 0;
    OptimizationBackendKind backend = OptimizationBackendKind::None;
    bool fallbackUsed = false;
    OptimizationFallbackReason fallbackReason =
        OptimizationFallbackReason::None;
    OptimizationGraphAdmissibility graphAdmissibility =
        OptimizationGraphAdmissibility::Unknown;
    bool externalSolverInputReady = false;
    bool se3BackendValidationPassed = false;
    double poseDeltaAverageMm = 0.0;
    double poseDeltaMaxMm = 0.0;
    double poseRotationDeltaAverageRad = 0.0;
    double poseRotationDeltaMaxRad = 0.0;
    OptimizationRefusionGate refusionGate =
        OptimizationRefusionGate::Unknown;
    bool refusionReady = false;
    TrackingStatusCode status = TrackingStatusCode::NotImplemented;
};

using OptionalOptimizationRequest = std::optional<OptimizationRequest>;
using OptionalOptimizationResult = std::optional<OptimizationResult>;

inline const char* toString(OptimizationBackendKind backend) noexcept
{
    switch (backend) {
    case OptimizationBackendKind::None:
        return "None";
    case OptimizationBackendKind::ShadowLocal:
        return "ShadowLocal";
    case OptimizationBackendKind::InternalPoseGraph:
        return "InternalPoseGraph";
    case OptimizationBackendKind::ExternalPoseGraph:
        return "ExternalPoseGraph";
    default:
        return "Unknown";
    }
}

inline const char* toString(OptimizationFallbackReason reason) noexcept
{
    switch (reason) {
    case OptimizationFallbackReason::None:
        return "None";
    case OptimizationFallbackReason::ExternalBackendUnavailable:
        return "ExternalBackendUnavailable";
    default:
        return "Unknown";
    }
}

inline const char* toString(OptimizationGraphAdmissibility gate) noexcept
{
    switch (gate) {
    case OptimizationGraphAdmissibility::Unknown:
        return "Unknown";
    case OptimizationGraphAdmissibility::Ready:
        return "Ready";
    case OptimizationGraphAdmissibility::NeedsResync:
        return "NeedsResync";
    case OptimizationGraphAdmissibility::EmptyGraph:
        return "EmptyGraph";
    case OptimizationGraphAdmissibility::MissingSequentialEdges:
        return "MissingSequentialEdges";
    case OptimizationGraphAdmissibility::NoUsableSurfaceRevisitEdges:
        return "NoUsableSurfaceRevisitEdges";
    default:
        return "Unknown";
    }
}

inline const char* toString(OptimizationRefusionGate gate) noexcept
{
    switch (gate) {
    case OptimizationRefusionGate::Unknown:
        return "Unknown";
    case OptimizationRefusionGate::NotReady:
        return "NotReady";
    case OptimizationRefusionGate::Ready:
        return "Ready";
    case OptimizationRefusionGate::TranslationOnlyBackend:
        return "TranslationOnlyBackend";
    case OptimizationRefusionGate::Se3BackendNotValidated:
        return "Se3BackendNotValidated";
    case OptimizationRefusionGate::ExcessivePoseDelta:
        return "ExcessivePoseDelta";
    case OptimizationRefusionGate::NoUsableSurfaceRevisitEdges:
        return "NoUsableSurfaceRevisitEdges";
    default:
        return "Unknown";
    }
}

} // namespace aidite::slam::tracking_v3
