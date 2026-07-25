#pragma once

#include "TrackingV3/Reference/ReferenceTypes.h"
#include "TrackingV3/Surface/SurfaceFrame.h"

#include <Eigen/Core>

#include <optional>

namespace aidite::slam::tracking_v3 {

enum class TrackingMode : uint8_t {
    Bootstrap,
    Continuous,
    PendingRecoveryConfirmation,
    LostRecovery,
};

struct TrackingStateSnapshot {
    Eigen::Matrix4f pose = Eigen::Matrix4f::Identity();
    bool poseValid = false;
    int frameId = -1;
    MotionPriorSource priorSource = MotionPriorSource::None;
    ReferenceSource referenceSource = ReferenceSource::None;
    std::optional<SurfaceFrame> frame{};
};

// Committed accepted truth. This is the only state promoted by commitAccepted.
struct TrackingAcceptedState : TrackingStateSnapshot {};

// Stable reference context. It may intentionally lag committed accepted truth.
struct TrackingReferenceAnchorState : TrackingStateSnapshot {};

struct TrackingPendingRecoveryState {
    Eigen::Matrix4f pose = Eigen::Matrix4f::Identity();
    bool poseValid = false;
    int frameId = -1;
    MotionPriorSource priorSource = MotionPriorSource::None;
    ReferenceSource referenceSource = ReferenceSource::None;
    std::optional<SurfaceFrame> frame{};
};

struct TrackingWorkflowState {
    TrackingAcceptedState accepted{};
    TrackingReferenceAnchorState referenceAnchor{};
    std::optional<TrackingPendingRecoveryState> pendingRecovery{};
    int consecutivePrimaryCoarseArbiterBypassAcceptCount = 0;
    int lostRecoveryEscalationAnchorFrameId = -1;
    int lostRecoveryEscalationDeferredAnchorFrameCount = 0;
    int lostRecoveryLightweightAnchorFrameId = -1;
    int lostRecoveryLightweightAnchorAttemptCount = 0;
    int featureRelocAttemptAnchorFrameId = -1;
    int featureRelocFailureAnchorFrameId = -1;
    int featureRelocFailureCount = 0;
    int legacyIcpFailureCount = 0;
};

struct TrackingModeSnapshot {
    TrackingMode mode = TrackingMode::Bootstrap;
    TrackingAcceptedState accepted{};
    bool pendingRecoveryWasContiguous = false;
    bool continuingLostRecovery = false;
    int lostRecoveryAnchorFrameId = -1;
};

enum class LostRecoveryLightweightCadence {
    Inactive,
    Skipped,
    Allowed,
};

// Owns all scan-workflow state that was previously split across the pipeline's
// fields and local recovery branches. Algorithm stages receive snapshots; only
// this state machine persists accepted/recovery ownership between frames.
class TrackingModeStateMachine final {
public:
    TrackingModeSnapshot beginFrame(int frameId);
    TrackingModeSnapshot beginFrame(
        int frameId,
        const TrackingAcceptedState& accepted);

    std::optional<TrackingWorkflowState> provisionalRecoveryWorkflow(
        int frameId) const;

    void beginPendingRecovery(TrackingPendingRecoveryState pendingRecovery);
    std::optional<TrackingAcceptedState> confirmPendingRecovery();
    void abandonPendingRecovery() noexcept;
    void commitAccepted(TrackingAcceptedState accepted,
                        bool promoteReferenceAnchor);
    bool beginLostRecoveryEscalation(int acceptedAnchorFrameId) noexcept;
    bool lostRecoveryEscalationAlreadyUsed(
        int acceptedAnchorFrameId) const noexcept;
    int lostRecoveryEscalationDeferredFrameCount() const noexcept;
    LostRecoveryLightweightCadence updateLostRecoveryLightweightCadence(
        int acceptedAnchorFrameId,
        int minDeferredFrames,
        int stride) noexcept;
    int updateLegacyIcpFailure(bool trackingEnabled,
                               bool legacyIcpRelocEligible,
                               bool legacyIcpFailed,
                               bool decisionAccepted) noexcept;
    void recordFeatureRelocFailure(int acceptedAnchorFrameId) noexcept;
    bool featureRelocAttemptedFor(int acceptedAnchorFrameId) const noexcept;
    void recordFeatureRelocAttempt(int acceptedAnchorFrameId) noexcept;
    void clearFeatureRelocEpisode() noexcept;
    void recordAttemptResult(bool primaryCoarseArbiterBypassed) noexcept;
    void recordRejectedFrame() noexcept;

    TrackingWorkflowState& state() noexcept;
    const TrackingWorkflowState& state() const noexcept;

private:
    TrackingWorkflowState state_{};
};

} // namespace aidite::slam::tracking_v3
