#pragma once

#include "TrackingV3/Source/FrameSourceDiagnostics.h"
#include "TrackingV3/TrackingStatusCode.h"
#include "TrackingV3/TrackingTypes.h"

#include <array>
#include <cstdint>
#include <string>

namespace aidite::slam::tracking_v3 {

enum class TrackingMetricsLogLevel : uint8_t {
    Info,
    Warn,
    Error,
    Debug,
    Trace,
};

enum class TrackingMetricsEvent : uint8_t {
    SessionStarted,
    SessionStopped,
    FrameAccepted,
    FrameRejected,
    ReLOCResult,
    OptimizationSchedulerEvent,
    BackendSelected,
    StageDiagnostic,
    FrameSourceSummary,
};

enum class TrackingMetricsModule : uint8_t {
    Unknown,
    FrameIngress,
    ReferenceProvider,
    MotionPrior,
    FineAligner,
    PoseValidator,
    ReLOCAdapter,
    StateCommitStage,
    SurfaceMap,
    OptimizationScheduler,
    ComputeBackend,
    TrackingSession,
};

struct TrackingFrameSummary {
    TrackingMetricsLogLevel logLevel = TrackingMetricsLogLevel::Info;
    TrackingMetricsEvent event = TrackingMetricsEvent::FrameAccepted;
    int frameId = -1;
    TrackingStatusCode status = TrackingStatusCode::Ok;
    MotionPriorSource priorSource = MotionPriorSource::None;
    ReferenceSource referenceSource = ReferenceSource::None;
    double residual = 0.0;
    double overlap = 0.0;
    int correspondenceCount = 0;
    TrackingRiskReason decisionReason = TrackingRiskReason::None;
};

struct TrackingFrameSourceSummary {
    TrackingMetricsLogLevel logLevel = TrackingMetricsLogLevel::Info;
    TrackingMetricsEvent event = TrackingMetricsEvent::FrameSourceSummary;
    FrameSourceDiagnostics diagnostics{};

    std::array<FrameSourceDiagnosticValue, 7> values() const noexcept
    {
        return frameSourceDiagnosticValues(diagnostics);
    }
};

struct TrackingStageLogRecord {
    TrackingMetricsModule module = TrackingMetricsModule::Unknown;
    TrackingMetricsEvent event = TrackingMetricsEvent::StageDiagnostic;
    TrackingMetricsLogLevel level = TrackingMetricsLogLevel::Debug;
    int frameId = -1;
    TrackingStatusCode status = TrackingStatusCode::Ok;
    TrackingRiskReason reason = TrackingRiskReason::None;
    double elapsedMs = 0.0;
    std::string detail;
};

} // namespace aidite::slam::tracking_v3
