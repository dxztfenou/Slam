#pragma once

#include "TrackingV3/Commit/StateCommitStage.h"
#include "TrackingV3/History/FrameHistory.h"

namespace aidite::slam::tracking_v3 {

class HistoryStateCommitStage final : public StateCommitStage {
public:
    explicit HistoryStateCommitStage(FrameHistory& history);

    TrackingResult<StateCommitResult> commit(const StateCommitInput& input) override;

private:
    FrameHistory& history_;
};

} // namespace aidite::slam::tracking_v3
