#include "TrackingV3/Prior/SequentialMotionPriorEstimator.h"

#include <utility>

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
    poseRequest.enableLkCandidate = request.enableLkCandidate;
    poseRequest.allowParticleFallback = request.allowParticleFallback;
    poseRequest.allowLargeStepParticleFallback =
        request.allowParticleFallback &&
        request.allowLargeStepParticleFallback;
    poseRequest.allowLowConfidenceParticleFallback =
        request.allowParticleFallback &&
        request.allowLowConfidenceParticleFallback;
    poseRequest.forceParticleFallback = request.forceParticleFallback;
    auto poseResults = poseProvider_.estimateCandidates(poseRequest);
    if (!poseResults) {
        auto failure = TrackingResult<MotionPriorCandidateSet>::failure(poseResults.code,
                                                                        "SequentialMotionPriorEstimator",
                                                                        poseResults.error.reason,
                                                                        poseResults.error.legacyCode);
        failure.value = {};
        return failure;
    }

    MotionPriorCandidateSet candidates;
    candidates.reserve(poseResults.value.size());
    for (const auto& poseResult : poseResults.value) {
        MotionPriorCandidate candidate;
        candidate.source = poseResult.priorSource;
        candidate.pose = poseResult.frameToMapPose;
        candidate.poseValid = poseResult.poseValid;
        candidate.confidence = poseResult.confidence;
        candidate.roughResidual = poseResult.residual;
        candidate.overlap = poseResult.overlap;
        candidate.correspondenceCount = poseResult.correspondenceCount;
        candidate.trackingOnlyChain = poseResult.trackingOnlyChain;
        candidate.inlierRatio = poseResult.lkTrackedCount > 0
            ? static_cast<double>(poseResult.lkInlierCount) /
                  static_cast<double>(poseResult.lkTrackedCount)
            : poseResult.overlap;
        candidates.push_back(candidate);
    }

    return TrackingResult<MotionPriorCandidateSet>::success(std::move(candidates));
}

TrackingStatusCode SequentialMotionPriorEstimator::notifyFrameAccepted(
    const SurfaceFrame& frame,
    const Eigen::Matrix4f& frameToMapPose)
{
    return poseProvider_.notifyFrameAccepted(frame, frameToMapPose);
}

TrackingStatusCode SequentialMotionPriorEstimator::notifyFrameAccepted(
    const RetainedSurfaceFrame& frame,
    const Eigen::Matrix4f& frameToMapPose)
{
    return poseProvider_.notifyFrameAccepted(frame, frameToMapPose);
}

} // namespace aidite::slam::tracking_v3
