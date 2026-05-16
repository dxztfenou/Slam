#pragma once

#include "TrackingV3/TrackingStatusCode.h"
#include "TrackingV3/TrackingTypes.h"

#include <cstdint>

namespace aidite::slam::tracking_v3 {

enum class ReLOCLogLevel : uint8_t {
    Info,
    Warn,
    Error,
    Debug,
    Trace,
};

enum class ReLOCLogEvent : uint8_t {
    RecoveryRequested,
    RecoveryAccepted,
    RecoveryRejected,
};

struct ReLOCRequest {
    int frameId = -1;
    TrackingRiskReason triggerReason = TrackingRiskReason::None;
    int candidateLimit = 1;
    ReferenceSource referenceSource = ReferenceSource::None;
    MotionPriorSource priorSource = MotionPriorSource::None;
};

struct ReLOCLogRecord {
    ReLOCLogEvent event = ReLOCLogEvent::RecoveryRejected;
    ReLOCLogLevel level = ReLOCLogLevel::Info;
    int frameId = -1;
    TrackingRiskReason triggerReason = TrackingRiskReason::None;
    int candidateCount = 0;
    double selectedDelta = 0.0;
    TrackingStatusCode status = TrackingStatusCode::NotImplemented;
};

struct ReLOCResult {
    int frameId = -1;
    TrackingStatusCode status = TrackingStatusCode::NotImplemented;
    bool accepted = false;
    int candidateCount = 0;
    double selectedDelta = 0.0;
    ReLOCLogRecord log{};
};

} // namespace aidite::slam::tracking_v3
