#include "TrackingV3/Prior/DiagnosticMotionPriorEstimator.h"

namespace aidite::slam::tracking_v3 {

DiagnosticMotionPriorEstimator::DiagnosticMotionPriorEstimator(
    MotionPriorEstimator& primary,
    MotionPriorEstimator& diagnostic)
    : primary_(primary)
    , diagnostic_(diagnostic)
{
}

TrackingResult<MotionPriorCandidateSet> DiagnosticMotionPriorEstimator::estimate(
    const MotionPriorRequest& request)
{
    auto primaryResult = primary_.estimate(request);
    auto diagnosticResult = diagnostic_.estimate(request);

    if (primaryResult) {
        if (diagnosticResult) {
            primaryResult.value.insert(primaryResult.value.end(),
                                       diagnosticResult.value.begin(),
                                       diagnosticResult.value.end());
        }
        return primaryResult;
    }

    if (diagnosticResult) {
        return diagnosticResult;
    }

    return primaryResult;
}

TrackingStatusCode DiagnosticMotionPriorEstimator::notifyFrameAccepted(
    const SurfaceFrame& frame,
    const Eigen::Matrix4f& frameToMapPose)
{
    const TrackingStatusCode primaryStatus =
        primary_.notifyFrameAccepted(frame, frameToMapPose);
    const TrackingStatusCode diagnosticStatus =
        diagnostic_.notifyFrameAccepted(frame, frameToMapPose);
    return isFailure(primaryStatus) ? primaryStatus : diagnosticStatus;
}

TrackingStatusCode DiagnosticMotionPriorEstimator::notifyFrameAccepted(
    const RetainedSurfaceFrame& frame,
    const Eigen::Matrix4f& frameToMapPose)
{
    const TrackingStatusCode primaryStatus =
        primary_.notifyFrameAccepted(frame, frameToMapPose);
    const TrackingStatusCode diagnosticStatus =
        diagnostic_.notifyFrameAccepted(frame, frameToMapPose);
    return isFailure(primaryStatus) ? primaryStatus : diagnosticStatus;
}

} // namespace aidite::slam::tracking_v3
