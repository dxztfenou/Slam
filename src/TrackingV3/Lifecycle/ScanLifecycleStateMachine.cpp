#include "TrackingV3/Lifecycle/ScanLifecycleStateMachine.h"

namespace aidite::slam::tracking_v3 {

ScanLifecycleState ScanLifecycleStateMachine::state() const noexcept
{
    return state_;
}

int ScanLifecycleStateMachine::lastFinishTimeoutMs() const noexcept
{
    return lastFinishTimeoutMs_;
}

TrackingStatusCode ScanLifecycleStateMachine::init()
{
    if (state_ == ScanLifecycleState::Running || state_ == ScanLifecycleState::Paused) {
        return transition(ScanLifecycleEvent::Init, state_, TrackingStatusCode::InvalidInput);
    }

    return transition(ScanLifecycleEvent::Init, ScanLifecycleState::Ready, TrackingStatusCode::Ok);
}

TrackingStatusCode ScanLifecycleStateMachine::start()
{
    switch (state_) {
    case ScanLifecycleState::Ready:
    case ScanLifecycleState::Running:
    case ScanLifecycleState::Paused:
        return transition(ScanLifecycleEvent::Start, ScanLifecycleState::Running, TrackingStatusCode::Ok);
    default:
        return transition(ScanLifecycleEvent::Start, state_, TrackingStatusCode::InvalidInput);
    }
}

TrackingStatusCode ScanLifecycleStateMachine::pause()
{
    switch (state_) {
    case ScanLifecycleState::Running:
    case ScanLifecycleState::Paused:
        return transition(ScanLifecycleEvent::Pause, ScanLifecycleState::Paused, TrackingStatusCode::Ok);
    default:
        return transition(ScanLifecycleEvent::Pause, state_, TrackingStatusCode::InvalidInput);
    }
}

TrackingStatusCode ScanLifecycleStateMachine::degrade()
{
    switch (state_) {
    case ScanLifecycleState::Running:
    case ScanLifecycleState::Paused:
        return transition(ScanLifecycleEvent::Degrade,
                          ScanLifecycleState::Degraded,
                          TrackingStatusCode::Ok);
    default:
        return transition(ScanLifecycleEvent::Degrade,
                          state_,
                          TrackingStatusCode::InvalidInput);
    }
}

TrackingStatusCode ScanLifecycleStateMachine::replay()
{
    if (state_ != ScanLifecycleState::Degraded) {
        return transition(ScanLifecycleEvent::Replay,
                          state_,
                          TrackingStatusCode::InvalidInput);
    }
    return transition(ScanLifecycleEvent::Replay,
                      ScanLifecycleState::Running,
                      TrackingStatusCode::Ok);
}

TrackingStatusCode ScanLifecycleStateMachine::finish(int timeoutMs)
{
    if (state_ != ScanLifecycleState::Running && state_ != ScanLifecycleState::Paused) {
        return transition(ScanLifecycleEvent::Finish, state_, TrackingStatusCode::InvalidInput);
    }

    const ScanLifecycleState returnState = state_;
    lastFinishTimeoutMs_ = timeoutMs;
    transition(ScanLifecycleEvent::Finish, ScanLifecycleState::Finishing, TrackingStatusCode::Ok);
    return transition(ScanLifecycleEvent::Finish, returnState, TrackingStatusCode::Ok);
}

TrackingStatusCode ScanLifecycleStateMachine::stop()
{
    if (state_ == ScanLifecycleState::Idle) {
        return transition(ScanLifecycleEvent::Stop, ScanLifecycleState::Idle, TrackingStatusCode::Ok);
    }

    transition(ScanLifecycleEvent::Stop, ScanLifecycleState::Stopping, TrackingStatusCode::Ok);
    return transition(ScanLifecycleEvent::Stop, ScanLifecycleState::Idle, TrackingStatusCode::Ok);
}

const std::vector<ScanLifecycleTransition>& ScanLifecycleStateMachine::transitions() const noexcept
{
    return transitions_;
}

std::size_t ScanLifecycleStateMachine::transitionCount() const noexcept
{
    return transitions_.size();
}

TrackingStatusCode ScanLifecycleStateMachine::transition(ScanLifecycleEvent event,
                                                         ScanLifecycleState nextState,
                                                         TrackingStatusCode status)
{
    ScanLifecycleTransition record;
    record.event = event;
    record.from = state_;
    record.to = nextState;
    record.status = status;
    transitions_.push_back(record);

    if (status == TrackingStatusCode::Ok) {
        state_ = nextState;
    }

    return status;
}

} // namespace aidite::slam::tracking_v3
