#pragma once

#include "TrackingV3/Commit/StateCommitTypes.h"
#include "TrackingV3/TrackingResult.h"

namespace aidite::slam::tracking_v3 {

class StateCommitStage {
public:
    virtual ~StateCommitStage() = default;

    virtual TrackingResult<StateCommitResult> commit(const StateCommitInput& input) = 0;
};

} // namespace aidite::slam::tracking_v3
