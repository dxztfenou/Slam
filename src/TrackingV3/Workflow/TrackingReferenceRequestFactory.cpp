#include "TrackingV3/Workflow/TrackingReferenceRequestFactory.h"

namespace aidite::slam::tracking_v3 {
namespace {

const MotionPriorCandidate* bestUsablePriorCandidate(
    const MotionPriorCandidateSet& candidates)
{
    const MotionPriorCandidate* best = nullptr;
    for (const MotionPriorCandidate& candidate : candidates) {
        if (!candidate.usable()) {
            continue;
        }
        if (best == nullptr || candidate.confidence > best->confidence) {
            best = &candidate;
        }
    }
    return best;
}

} // namespace

ReferenceRequest TrackingReferenceRequestFactory::make(
    const TrackingReferenceRequestContext& context,
    const TrackingWorkflowState& workflow,
    ReferenceSource source,
    const MotionPriorCandidateSet& priorCandidates,
    bool allowReferenceRescue,
    bool requireNativeLegacyReference) const
{
    ReferenceRequest request;
    request.frameId = context.frameId;
    request.frame = context.frame;
    request.source = source;

    const bool useLatestAcceptedForRaycast = source == ReferenceSource::TsdfRaycast;
    if (useLatestAcceptedForRaycast) {
        request.lastAcceptedPose = workflow.accepted.pose;
        request.lastAcceptedPoseValid = workflow.accepted.poseValid;
        request.lastAcceptedFrameId = workflow.accepted.frameId;
        request.lastAcceptedFrame = workflow.accepted.frame.has_value()
            ? &workflow.accepted.frame->frame
            : nullptr;
    } else if (context.projectiveReferenceUsesAnchor) {
        request.lastAcceptedPose = workflow.referenceAnchor.pose;
        request.lastAcceptedPoseValid = workflow.referenceAnchor.poseValid;
        request.lastAcceptedFrameId = workflow.referenceAnchor.frameId;
        request.lastAcceptedFrame = workflow.referenceAnchor.frame.has_value()
            ? &workflow.referenceAnchor.frame->frame
            : nullptr;
    } else {
        request.lastAcceptedPose = workflow.referenceAnchor.poseValid
            ? workflow.referenceAnchor.pose
            : workflow.accepted.pose;
        request.lastAcceptedPoseValid =
            workflow.referenceAnchor.poseValid || workflow.accepted.poseValid;
        request.lastAcceptedFrameId = workflow.referenceAnchor.poseValid
            ? workflow.referenceAnchor.frameId
            : workflow.accepted.frameId;
        request.lastAcceptedFrame = workflow.referenceAnchor.frame.has_value()
            ? &workflow.referenceAnchor.frame->frame
            : (workflow.accepted.frame.has_value()
                   ? &workflow.accepted.frame->frame
                   : nullptr);
    }

    request.guideFrameAvailable = request.lastAcceptedPoseValid;
    request.allowReferenceRescue =
        source != ReferenceSource::ProjectiveMapAssociation && allowReferenceRescue;
    request.requireNativeLegacyReference =
        source == ReferenceSource::TsdfRaycast &&
        (context.sustainedLostRecoveryNeedsDenseLegacyIcp ||
         requireNativeLegacyReference);
    if (const MotionPriorCandidate* predicted =
            bestUsablePriorCandidate(priorCandidates)) {
        request.predictedPose = predicted->pose;
        request.predictedPoseValid = predicted->poseValid;
        request.predictedPoseSource = predicted->source;
        request.predictedPoseConfidence = predicted->confidence;
    }
    return request;
}

} // namespace aidite::slam::tracking_v3
