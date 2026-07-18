#pragma once

#include "TrackingV3/TrackingStatusCode.h"

#include <cstddef>
#include <vector>

namespace aidite::slam::tracking_v3 {

enum class ScanLifecycleState {
    Idle,
    Ready,
    Running,
    Paused,
    Degraded,
    Finishing,
    Stopping,
};

enum class ScanLifecycleEvent {
    Init,
    Start,
    Pause,
    Degrade,
    Replay,
    Finish,
    Stop,
};

struct ScanLifecycleTransition {
    ScanLifecycleEvent event = ScanLifecycleEvent::Init;
    ScanLifecycleState from = ScanLifecycleState::Idle;
    ScanLifecycleState to = ScanLifecycleState::Idle;
    TrackingStatusCode status = TrackingStatusCode::Ok;
};

class ScanLifecycleStateMachine {
public:
    ScanLifecycleState state() const noexcept;
    int lastFinishTimeoutMs() const noexcept;

    TrackingStatusCode init();
    TrackingStatusCode start();
    TrackingStatusCode pause();
    TrackingStatusCode degrade();
    TrackingStatusCode replay();
    TrackingStatusCode finish(int timeoutMs);
    TrackingStatusCode stop();

    const std::vector<ScanLifecycleTransition>& transitions() const noexcept;
    std::size_t transitionCount() const noexcept;

private:
    TrackingStatusCode transition(ScanLifecycleEvent event,
                                  ScanLifecycleState nextState,
                                  TrackingStatusCode status);

    ScanLifecycleState state_ = ScanLifecycleState::Idle;
    int lastFinishTimeoutMs_ = 0;
    std::vector<ScanLifecycleTransition> transitions_;
};

} // namespace aidite::slam::tracking_v3
