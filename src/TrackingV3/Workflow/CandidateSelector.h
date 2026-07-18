#pragma once

#include "TrackingV3/Workflow/AttemptTypes.h"
#include "TrackingV3/Workflow/TrackingModeStateMachine.h"

#include <optional>
#include <vector>

namespace aidite::slam::tracking_v3 {

// Pure candidate arbitration. It consumes execution evidence and the accepted
// snapshot but owns no algorithm adapter, map, or scan lifecycle state.
class CandidateSelector final {
public:
    std::optional<std::size_t> selectAlignmentCandidate(
        const std::vector<AlignmentResult>& candidates) const noexcept;

    bool prefers(const TrackingPoseAttempt& candidate,
                 const TrackingPoseAttempt& current,
                 const TrackingAcceptedState& accepted) const noexcept;
};

} // namespace aidite::slam::tracking_v3
