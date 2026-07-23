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

void setLastAcceptedFromRecord(ReferenceRequest& request,
                               const AcceptedFrameRecord& record) noexcept
{
    request.lastAcceptedPose = record.pose;
    request.lastAcceptedPoseValid = record.decision.poseValid;
    request.lastAcceptedFrameId = record.frameId;
    request.lastAcceptedFrame = &record.frame;
}

void setLastAcceptedFromState(ReferenceRequest& request,
                              const TrackingAcceptedState& state) noexcept
{
    request.lastAcceptedPose = state.pose;
    request.lastAcceptedPoseValid = state.poseValid;
    request.lastAcceptedFrameId = state.frameId;
    request.lastAcceptedFrame = state.frame.has_value()
        ? &state.frame.value()
        : nullptr;
}
} // namespace

ReferenceRequest TrackingReferenceRequestFactory::make(
    const TrackingReferenceRequestContext& context,
    ReferenceSource source,
    const MotionPriorCandidateSet& priorCandidates,
    bool allowReferenceRescue,
    bool requireNativeLegacyReference) const
{
    ReferenceRequest request;
    request.frameId = context.frameId;
    request.frame = context.frame;
    request.source = source;

    const AcceptedFrameRecord* const committedAccepted =
        context.lastCommittedAcceptedRecord;
    const bool useLatestAcceptedForRaycast = source == ReferenceSource::TsdfRaycast;
    if (useLatestAcceptedForRaycast && committedAccepted != nullptr) {
        setLastAcceptedFromRecord(request, *committedAccepted);
    } else if (useLatestAcceptedForRaycast) {
        setLastAcceptedFromState(request, context.accepted);
    } else if (context.projectiveReferenceUsesAnchor &&
               context.referenceAnchor != nullptr) {
        setLastAcceptedFromState(request, *context.referenceAnchor);
    } else if (context.referenceAnchor != nullptr &&
               context.referenceAnchor->poseValid) {
        setLastAcceptedFromState(request, *context.referenceAnchor);
    } else if (committedAccepted != nullptr) {
        setLastAcceptedFromRecord(request, *committedAccepted);
    } else {
        setLastAcceptedFromState(request, context.accepted);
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
