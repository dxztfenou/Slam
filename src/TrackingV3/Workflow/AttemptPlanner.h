#pragma once

#include "TrackingV3/Reference/ReferenceTypes.h"
#include "TrackingV3/Workflow/TrackingModeStateMachine.h"

#include <array>
#include <cstddef>
#include <cstdint>

namespace aidite::slam::tracking_v3 {

enum class TrackingAttemptKind : uint8_t {
    PrimaryReference = 0,
    PendingRecoveryConfirmation = 5,
};

enum class PrimaryReferencePolicy : uint8_t {
    ProjectiveMap,
    TsdfRaycastWhenAccepted,
};

enum class PendingRecoveryPolicy : uint8_t {
    PrimaryFirst,
    ConfirmBeforePrimary,
};

enum class RecoveryAttemptKind : uint8_t {
    NativeTsdfRetry,
    LegacyIcpReferenceRescue,
    TsdfRetry,
    ParticlePriorRetry,
};

enum class RecoveryRetryOrder : uint8_t {
    ReferenceBeforeParticle,
    ParticleBeforeReference,
};

struct AttemptSpec {
    TrackingAttemptKind kind = TrackingAttemptKind::PrimaryReference;
    ReferenceSource referenceSource = ReferenceSource::ProjectiveMapAssociation;
};

struct AttemptPlannerInput {
    TrackingModeSnapshot mode{};
    PrimaryReferencePolicy primaryReferencePolicy =
        PrimaryReferencePolicy::ProjectiveMap;
    PendingRecoveryPolicy pendingRecoveryPolicy =
        PendingRecoveryPolicy::PrimaryFirst;
};

struct AttemptPlan {
    static constexpr std::size_t kMaxAttempts = 2;

    std::array<AttemptSpec, kMaxAttempts> attempts{};
    std::size_t size = 0;

    const AttemptSpec& operator[](std::size_t index) const noexcept;
};

struct RecoveryAttemptPlan {
    static constexpr std::size_t kMaxAttempts = 4;

    std::array<RecoveryAttemptKind, kMaxAttempts> attempts{};
    std::size_t size = 0;

    RecoveryAttemptKind operator[](std::size_t index) const noexcept;
};

// Pure mode-to-attempt planning. It defines ordering and reference intent;
// execution and candidate acceptance remain separate responsibilities.
class AttemptPlanner final {
public:
    AttemptPlan planInitialAttempts(const AttemptPlannerInput& input) const noexcept;

    RecoveryAttemptPlan planRecoveryAttempts(
        RecoveryRetryOrder retryOrder) const noexcept;
};

} // namespace aidite::slam::tracking_v3
