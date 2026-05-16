#include "TrackingV3/Init/HighestConfidencePoseInitializer.h"

namespace aidite::slam::tracking_v3 {

TrackingResult<PoseInitializerResult> HighestConfidencePoseInitializer::select(
    const PoseInitializerInput& input)
{
    const MotionPriorCandidate* bestCandidate = nullptr;
    for (const auto& candidate : input.priorCandidates) {
        if (!candidate.usable()) {
            continue;
        }
        if (bestCandidate == nullptr || candidate.confidence > bestCandidate->confidence) {
            bestCandidate = &candidate;
        }
    }

    PoseInitializerResult result;
    result.frameId = input.frameId;
    result.referenceSource = input.reference.source;

    if (bestCandidate == nullptr) {
        result.status = TrackingStatusCode::ComputeFailed;
        auto failure = TrackingResult<PoseInitializerResult>::failure(TrackingStatusCode::ComputeFailed,
                                                                      "HighestConfidencePoseInitializer",
                                                                      "no usable motion prior candidate");
        failure.value = result;
        return failure;
    }

    result.status = TrackingStatusCode::Ok;
    result.pose = bestCandidate->pose;
    result.poseValid = bestCandidate->poseValid;
    result.selectedPriorSource = bestCandidate->source;
    result.confidence = bestCandidate->confidence;
    result.residual = bestCandidate->roughResidual;
    result.overlap = bestCandidate->overlap;
    result.correspondenceCount = bestCandidate->correspondenceCount;
    return TrackingResult<PoseInitializerResult>::success(result);
}

} // namespace aidite::slam::tracking_v3
