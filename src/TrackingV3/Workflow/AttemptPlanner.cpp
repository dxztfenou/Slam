#include "TrackingV3/Workflow/AttemptPlanner.h"

namespace aidite::slam::tracking_v3 {

const AttemptSpec& AttemptPlan::operator[](std::size_t index) const noexcept
{
    return attempts[index < size ? index : 0U];
}

AttemptPlan AttemptPlanner::planInitialAttempts(
    const AttemptPlannerInput& input) const noexcept
{
    AttemptPlan plan;
    if (input.mode.mode == TrackingMode::PendingRecoveryConfirmation &&
        input.pendingRecoveryPolicy ==
            PendingRecoveryPolicy::ConfirmBeforePrimary) {
        plan.attempts[plan.size++] = {
            TrackingAttemptKind::PendingRecoveryConfirmation,
            ReferenceSource::TsdfRaycast};
    }

    const bool useTsdfRaycast =
        input.primaryReferencePolicy ==
            PrimaryReferencePolicy::TsdfRaycastWhenAccepted &&
        input.mode.accepted.poseValid;
    plan.attempts[plan.size++] = {
        TrackingAttemptKind::PrimaryReference,
        useTsdfRaycast ? ReferenceSource::TsdfRaycast
                        : ReferenceSource::ProjectiveMapAssociation};
    return plan;
}

RecoveryAttemptKind RecoveryAttemptPlan::operator[](std::size_t index) const noexcept
{
    return attempts[index < size ? index : 0U];
}

RecoveryAttemptPlan AttemptPlanner::planRecoveryAttempts(
    RecoveryRetryOrder retryOrder) const noexcept
{
    RecoveryAttemptPlan plan;
    plan.attempts[plan.size++] = RecoveryAttemptKind::NativeTsdfRetry;
    plan.attempts[plan.size++] = RecoveryAttemptKind::LegacyIcpReferenceRescue;
    if (retryOrder == RecoveryRetryOrder::ParticleBeforeReference) {
        plan.attempts[plan.size++] = RecoveryAttemptKind::ParticlePriorRetry;
        plan.attempts[plan.size++] = RecoveryAttemptKind::TsdfRetry;
    } else {
        plan.attempts[plan.size++] = RecoveryAttemptKind::TsdfRetry;
        plan.attempts[plan.size++] = RecoveryAttemptKind::ParticlePriorRetry;
    }
    return plan;
}

} // namespace aidite::slam::tracking_v3
