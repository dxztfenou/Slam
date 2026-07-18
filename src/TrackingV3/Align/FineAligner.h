#pragma once

#include "TrackingV3/Align/AlignmentTypes.h"
#include "TrackingV3/TrackingResult.h"

#include <vector>

namespace aidite::slam::tracking_v3 {

class FineAligner {
public:
    virtual ~FineAligner() = default;
    virtual TrackingResult<AlignmentResult> align(const AlignmentRequest& request) = 0;
    virtual TrackingResult<std::vector<AlignmentResult>> alignCandidates(
        const AlignmentRequest& request)
    {
        auto result = align(request);
        if (!result) {
            auto failure =
                TrackingResult<std::vector<AlignmentResult>>::failure(
                    result.code,
                    result.error.module,
                    result.error.reason,
                    result.error.legacyCode);
            result.value.selectedCandidate = false;
            failure.value = {result.value};
            return failure;
        }
        result.value.selectedCandidate = false;
        return TrackingResult<std::vector<AlignmentResult>>::success(
            {result.value});
    }
};

} // namespace aidite::slam::tracking_v3
