#pragma once

#include "TrackingV3/Optimization/OptimizationTypes.h"
#include "TrackingV3/TrackingStatusCode.h"
#include "TrackingV3/TrackingTypes.h"

#include <cstddef>
#include <cstdint>

namespace aidite::slam::tracking_v3 {

enum class StateCommitLogLevel : uint8_t {
    Info,
    Warn,
    Error,
    Debug,
    Trace,
};

enum class StateCommitLogEvent : uint8_t {
    CommitRequested,
    CommitAccepted,
    CommitRejected,
    CommitSkipped,
};

struct StateCommitInput {
    int frameId = -1;
    TrackingDecision decision{};
    TrackingMetrics metrics{};
};

struct StateCommitHistoryEvent {
    int frameId = -1;
    TrackingDecisionType decisionType = TrackingDecisionType::Dropped;
    TrackingRiskReason reason = TrackingRiskReason::None;
    bool historyUpdated = false;
};

struct StateCommitLogRecord {
    StateCommitLogEvent event = StateCommitLogEvent::CommitSkipped;
    StateCommitLogLevel level = StateCommitLogLevel::Info;
    int frameId = -1;
    TrackingDecisionType decisionType = TrackingDecisionType::Dropped;
    TrackingRiskReason reason = TrackingRiskReason::None;
    TrackingStatusCode status = TrackingStatusCode::NotImplemented;
};

struct StateCommitResult {
    int frameId = -1;
    TrackingStatusCode status = TrackingStatusCode::NotImplemented;
    bool committed = false;
    std::size_t historySize = 0;
    TrackingFrameRecord frameRecord{};
    StateCommitHistoryEvent historyEvent{};
    StateCommitLogRecord log{};
};

} // namespace aidite::slam::tracking_v3
