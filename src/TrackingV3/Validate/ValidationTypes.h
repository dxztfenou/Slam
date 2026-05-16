#pragma once

#include "TrackingV3/Align/AlignmentTypes.h"
#include "TrackingV3/Prior/MotionPriorTypes.h"
#include "TrackingV3/Quality/FrameQualityTypes.h"
#include "TrackingV3/Reference/ReferenceTypes.h"

namespace aidite::slam::tracking_v3 {

struct ValidationInput {
    int frameId = -1;
    AlignmentResult alignment{};
    ReferenceQuality referenceQuality{};
    MotionPriorCandidateSet priorCandidates{};
    FrameQuality frameQuality{};
};

} // namespace aidite::slam::tracking_v3
