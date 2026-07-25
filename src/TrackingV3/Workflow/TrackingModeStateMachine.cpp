#include "TrackingV3/Workflow/TrackingModeStateMachine.h"

namespace aidite::slam::tracking_v3 {

TrackingModeSnapshot TrackingModeStateMachine::beginFrame(int frameId)
{
    return beginFrame(frameId, state_.accepted);
}

TrackingModeSnapshot TrackingModeStateMachine::beginFrame(
    int frameId,
    const TrackingAcceptedState& accepted)
{
    if (state_.pendingRecovery.has_value() &&
        state_.pendingRecovery->frameId + 1 < frameId) {
        state_.pendingRecovery.reset();
    }

    TrackingModeSnapshot snapshot;
    snapshot.accepted = accepted;
    snapshot.pendingRecoveryWasContiguous =
        state_.pendingRecovery.has_value() &&
        state_.pendingRecovery->poseValid &&
        state_.pendingRecovery->frameId + 1 == frameId;
    snapshot.continuingLostRecovery =
        accepted.poseValid && accepted.frameId >= 0 &&
        accepted.frameId + 1 < frameId;
    snapshot.lostRecoveryAnchorFrameId =
        snapshot.continuingLostRecovery ? accepted.frameId : -1;

    if (snapshot.pendingRecoveryWasContiguous) {
        snapshot.mode = TrackingMode::PendingRecoveryConfirmation;
    } else if (snapshot.continuingLostRecovery) {
        snapshot.mode = TrackingMode::LostRecovery;
    } else if (accepted.poseValid) {
        snapshot.mode = TrackingMode::Continuous;
    }
    return snapshot;
}

std::optional<TrackingWorkflowState>
TrackingModeStateMachine::provisionalRecoveryWorkflow(int frameId) const
{
    if (!state_.pendingRecovery.has_value() ||
        !state_.pendingRecovery->poseValid ||
        state_.pendingRecovery->frameId + 1 != frameId) {
        return std::nullopt;
    }

    TrackingWorkflowState provisional = state_;
    provisional.accepted.pose = state_.pendingRecovery->pose;
    provisional.accepted.poseValid = state_.pendingRecovery->poseValid;
    provisional.accepted.frameId = state_.pendingRecovery->frameId;
    provisional.accepted.priorSource = state_.pendingRecovery->priorSource;
    provisional.accepted.referenceSource = state_.pendingRecovery->referenceSource;
    provisional.accepted.frame = state_.pendingRecovery->frame;
    return provisional;
}

void TrackingModeStateMachine::beginPendingRecovery(
    TrackingPendingRecoveryState pendingRecovery)
{
    state_.pendingRecovery = std::move(pendingRecovery);
    clearFeatureRelocEpisode();
}

std::optional<TrackingAcceptedState>
TrackingModeStateMachine::confirmPendingRecovery()
{
    if (!state_.pendingRecovery.has_value()) {
        return std::nullopt;
    }

    TrackingAcceptedState confirmed;
    confirmed.pose = state_.pendingRecovery->pose;
    confirmed.poseValid = state_.pendingRecovery->poseValid;
    confirmed.frameId = state_.pendingRecovery->frameId;
    confirmed.priorSource = state_.pendingRecovery->priorSource;
    confirmed.referenceSource = state_.pendingRecovery->referenceSource;
    confirmed.frame = state_.pendingRecovery->frame;
    state_.accepted = confirmed;
    state_.pendingRecovery.reset();
    clearFeatureRelocEpisode();
    return confirmed;
}

void TrackingModeStateMachine::abandonPendingRecovery() noexcept
{
    state_.pendingRecovery.reset();
}

void TrackingModeStateMachine::commitAccepted(
    TrackingAcceptedState accepted,
    bool promoteReferenceAnchor)
{
    state_.accepted = std::move(accepted);
    state_.lostRecoveryEscalationAnchorFrameId = -1;
    state_.lostRecoveryEscalationDeferredAnchorFrameCount = 0;
    state_.lostRecoveryLightweightAnchorFrameId = -1;
    state_.lostRecoveryLightweightAnchorAttemptCount = 0;
    state_.featureRelocAttemptAnchorFrameId = -1;
    state_.featureRelocFailureAnchorFrameId = -1;
    state_.featureRelocFailureCount = 0;
    if (promoteReferenceAnchor) {
        state_.referenceAnchor.pose = state_.accepted.pose;
        state_.referenceAnchor.poseValid = state_.accepted.poseValid;
        state_.referenceAnchor.frameId = state_.accepted.frameId;
        state_.referenceAnchor.priorSource = state_.accepted.priorSource;
        state_.referenceAnchor.referenceSource =
            state_.accepted.referenceSource;
        state_.referenceAnchor.frame = state_.accepted.frame;
    }
}

bool TrackingModeStateMachine::beginLostRecoveryEscalation(
    int acceptedAnchorFrameId) noexcept
{
    if (state_.lostRecoveryEscalationAnchorFrameId == acceptedAnchorFrameId) {
        ++state_.lostRecoveryEscalationDeferredAnchorFrameCount;
        return false;
    }
    state_.lostRecoveryEscalationAnchorFrameId = acceptedAnchorFrameId;
    state_.lostRecoveryEscalationDeferredAnchorFrameCount = 0;
    return true;
}

bool TrackingModeStateMachine::lostRecoveryEscalationAlreadyUsed(
    int acceptedAnchorFrameId) const noexcept
{
    return state_.lostRecoveryEscalationAnchorFrameId == acceptedAnchorFrameId;
}

int TrackingModeStateMachine::lostRecoveryEscalationDeferredFrameCount()
    const noexcept
{
    return state_.lostRecoveryEscalationDeferredAnchorFrameCount;
}

LostRecoveryLightweightCadence
TrackingModeStateMachine::updateLostRecoveryLightweightCadence(
    int acceptedAnchorFrameId,
    int minDeferredFrames,
    int stride) noexcept
{
    if (state_.lostRecoveryEscalationAnchorFrameId != acceptedAnchorFrameId ||
        state_.lostRecoveryEscalationDeferredAnchorFrameCount <= 0) {
        return LostRecoveryLightweightCadence::Inactive;
    }

    if (state_.lostRecoveryEscalationDeferredAnchorFrameCount <
        minDeferredFrames) {
        return LostRecoveryLightweightCadence::Allowed;
    }

    if (state_.lostRecoveryLightweightAnchorFrameId !=
        acceptedAnchorFrameId) {
        state_.lostRecoveryLightweightAnchorFrameId = acceptedAnchorFrameId;
        state_.lostRecoveryLightweightAnchorAttemptCount = 0;
    }

    const int safeStride = stride <= 0 ? 1 : stride;
    const bool runCadenceReacquisition =
        state_.lostRecoveryLightweightAnchorAttemptCount % safeStride == 0;
    ++state_.lostRecoveryLightweightAnchorAttemptCount;
    return runCadenceReacquisition ? LostRecoveryLightweightCadence::Allowed
                                   : LostRecoveryLightweightCadence::Skipped;
}

int TrackingModeStateMachine::updateLegacyIcpFailure(
    bool trackingEnabled,
    bool legacyIcpRelocEligible,
    bool legacyIcpFailed,
    bool decisionAccepted) noexcept
{
    if (!trackingEnabled) {
        state_.legacyIcpFailureCount = 0;
    } else if (legacyIcpFailed) {
        ++state_.legacyIcpFailureCount;
    } else if (legacyIcpRelocEligible || decisionAccepted) {
        state_.legacyIcpFailureCount = 0;
    }
    return state_.legacyIcpFailureCount;
}

void TrackingModeStateMachine::recordFeatureRelocFailure(
    int acceptedAnchorFrameId) noexcept
{
    if (state_.featureRelocFailureAnchorFrameId != acceptedAnchorFrameId) {
        state_.featureRelocFailureAnchorFrameId = acceptedAnchorFrameId;
        state_.featureRelocFailureCount = 0;
        state_.featureRelocAttemptAnchorFrameId = -1;
    }
    ++state_.featureRelocFailureCount;
}

bool TrackingModeStateMachine::featureRelocAttemptedFor(
    int acceptedAnchorFrameId) const noexcept
{
    return state_.featureRelocAttemptAnchorFrameId == acceptedAnchorFrameId;
}

void TrackingModeStateMachine::recordFeatureRelocAttempt(
    int acceptedAnchorFrameId) noexcept
{
    state_.featureRelocAttemptAnchorFrameId = acceptedAnchorFrameId;
}

void TrackingModeStateMachine::clearFeatureRelocEpisode() noexcept
{
    state_.featureRelocAttemptAnchorFrameId = -1;
    state_.featureRelocFailureAnchorFrameId = -1;
    state_.featureRelocFailureCount = 0;
}

void TrackingModeStateMachine::recordAttemptResult(
    bool primaryCoarseArbiterBypassed) noexcept
{
    state_.consecutivePrimaryCoarseArbiterBypassAcceptCount =
        primaryCoarseArbiterBypassed
            ? state_.consecutivePrimaryCoarseArbiterBypassAcceptCount + 1
            : 0;
}

void TrackingModeStateMachine::recordRejectedFrame() noexcept
{
    state_.consecutivePrimaryCoarseArbiterBypassAcceptCount = 0;
}

TrackingWorkflowState& TrackingModeStateMachine::state() noexcept
{
    return state_;
}

const TrackingWorkflowState& TrackingModeStateMachine::state() const noexcept
{
    return state_;
}

} // namespace aidite::slam::tracking_v3
