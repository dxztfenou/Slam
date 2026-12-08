#pragma once

#include <Eigen/Core>

#include <cstdint>

namespace aidite::slam::tracking_v3 {

enum class FrameResidency : uint8_t {
    HostOnly,
    DeviceAvailable,
    DevicePreferred,
    DeviceRequired,
};

enum class ComputeBackendKind : uint8_t {
    Cpu,
    Cuda,
};

struct ComputeContext {
    FrameResidency requestedResidency = FrameResidency::HostOnly;
    ComputeBackendKind preferredBackend = ComputeBackendKind::Cpu;
    bool allowCpuFallback = true;
};

enum class MotionPriorSource : uint8_t {
    None,
    Lk,
    ConstantVelocity,
    SurfaceCorrespondence,
    SurfaceCentroid,
    ParticleFallback,
    Reloc,
    Kinematic,
};

enum class ReferenceSource : uint8_t {
    None,
    TsdfRaycast,
    Cached,
    LocalSurfel,
    MeshPatch,
    ProjectiveMapAssociation,
};

enum class TrackingDecisionType : uint8_t {
    Accepted,
    NeedsReloc,
    RejectedRecoverable,
    Dropped,
};

enum class TrackingRiskReason : uint8_t {
    None,
    LowOverlap,
    LowCorrespondence,
    HighResidual,
    LargeJump,
    FrameQualityLow,
    AlignmentUnstable,
    ReferenceInsufficient,
    PriorLowConfidence,
    RelocFailed,
    LegacyFailure,
};

struct TrackingDecision {
    TrackingDecisionType type = TrackingDecisionType::Dropped;
    int frameId = -1;
    TrackingRiskReason reason = TrackingRiskReason::None;
    Eigen::Matrix4f pose = Eigen::Matrix4f::Identity();
    bool poseValid = false;
    bool largeUpdateRecoveryUsed = false;
};

enum class OptimizationMode : uint8_t {
    Mode00 = 0,
    Mode01 = 1,
    Mode10 = 2,
    Mode11 = 3,
};

constexpr bool isContinuousOptimizationEnabled(OptimizationMode mode) noexcept
{
    return mode == OptimizationMode::Mode10 || mode == OptimizationMode::Mode11;
}

constexpr bool isBatchEndOptimizationEnabled(OptimizationMode mode) noexcept
{
    return mode == OptimizationMode::Mode01 || mode == OptimizationMode::Mode11;
}

enum class OptimizationEventType : uint8_t {
    FrameAccepted,
    TrackingRisk,
    FinishRequested,
    StopRequested,
    OptimizationStarted,
    OptimizationFinished,
};

struct TrackingMetrics {
    int frameId = -1;
    double residual = 0.0;
    double overlap = 0.0;
    int correspondenceCount = 0;
    MotionPriorSource priorSource = MotionPriorSource::None;
    ReferenceSource referenceSource = ReferenceSource::None;
    TrackingRiskReason riskReason = TrackingRiskReason::None;
};

struct OptimizationEvent {
    OptimizationEventType type = OptimizationEventType::FrameAccepted;
    OptimizationMode mode = OptimizationMode::Mode00;
    int frameId = -1;
    TrackingRiskReason riskReason = TrackingRiskReason::None;
};

} // namespace aidite::slam::tracking_v3
