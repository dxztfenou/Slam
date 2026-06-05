#include "TrackingV3/Prior/SequentialMotionPriorEstimator.h"

namespace aidite::slam::tracking_v3 {

SequentialMotionPriorEstimator::SequentialMotionPriorEstimator(SurfacePoseProvider& poseProvider)
    : poseProvider_(poseProvider)
{
}

TrackingResult<MotionPriorCandidateSet> SequentialMotionPriorEstimator::estimate(
    const MotionPriorRequest& request)
{
    if (request.frame == nullptr) {
        auto failure = TrackingResult<MotionPriorCandidateSet>::failure(TrackingStatusCode::InvalidInput,
                                                                        "SequentialMotionPriorEstimator",
                                                                        "motion prior request frame is missing");
        failure.value = {};
        return failure;
    }

    SurfacePoseRequest poseRequest;
    poseRequest.frame = request.frame;
    poseRequest.forceParticleFallback = request.forceParticleFallback;
    auto poseResult = poseProvider_.estimate(poseRequest);
    if (!poseResult) {
        auto failure = TrackingResult<MotionPriorCandidateSet>::failure(poseResult.code,
                                                                        "SequentialMotionPriorEstimator",
                                                                        poseResult.error.reason,
                                                                        poseResult.error.legacyCode);
        failure.value = {};
        return failure;
    }

    MotionPriorCandidate candidate;
    candidate.source = poseResult.value.priorSource;
    candidate.pose = poseResult.value.frameToMapPose;
    candidate.poseValid = poseResult.value.poseValid;
    candidate.confidence = poseResult.value.confidence;
    candidate.roughResidual = poseResult.value.residual;
    candidate.overlap = poseResult.value.overlap;
    candidate.correspondenceCount = poseResult.value.correspondenceCount;
    candidate.inlierRatio = poseResult.value.lkTrackedCount > 0
        ? static_cast<double>(poseResult.value.lkInlierCount) /
              static_cast<double>(poseResult.value.lkTrackedCount)
        : poseResult.value.overlap;

    return TrackingResult<MotionPriorCandidateSet>::success({candidate});
}

TrackingStatusCode SequentialMotionPriorEstimator::notifyFrameAccepted(
    const SurfaceFrame& frame,
    const Eigen::Matrix4f& frameToMapPose)
{
    return poseProvider_.notifyFrameAccepted(frame, frameToMapPose);
}

} // namespace aidite::slam::tracking_v3
