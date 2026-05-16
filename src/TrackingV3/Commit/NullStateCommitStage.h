#pragma once

#include "TrackingV3/Commit/StateCommitStage.h"

namespace aidite::slam::tracking_v3 {

class NullStateCommitStage final : public StateCommitStage {
public:
    TrackingResult<StateCommitResult> commit(const StateCommitInput& input) override;
};

} // namespace aidite::slam::tracking_v3
