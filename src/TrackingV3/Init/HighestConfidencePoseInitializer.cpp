#include "TrackingV3/Init/HighestConfidencePoseInitializer.h"

namespace aidite::slam::tracking_v3 {
namespace {

bool usableCoarseCandidate(const CoarseAlignmentResult& candidate) noexcept
{
    return candidate.source != CoarseAlignmentSource::None &&
           candidate.poseValid &&
           candidate.confidence > 0.0;
}

MotionPriorSource motionPriorSourceForCoarse(
    CoarseAlignmentSource source) noexcept
{
    switch (source) {
    case CoarseAlignmentSource::ReferenceParticle:
    case CoarseAlignmentSource::GpuNdt:
    case CoarseAlignmentSource::GpuFcgf:
    case CoarseAlignmentSource::GpuNdtThenFcgf:
        return MotionPriorSource::ParticleFallback;
    case CoarseAlignmentSource::None:
    default:
        return MotionPriorSource::None;
    }
}

} // namespace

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
    const bool coarseUsable =
        input.coarseCandidateAvailable &&
        usableCoarseCandidate(input.coarseCandidate);
    const bool coarseIsMapReferenceBasin =
        coarseUsable &&
        isMapReferenceCoarseAlignmentSource(input.coarseCandidate.source) &&
        (input.coarseCandidate.referenceSource == ReferenceSource::TsdfRaycast ||
         input.coarseCandidate.referenceSource == ReferenceSource::Cached);

    PoseInitializerResult result;
    result.frameId = input.frameId;
    result.referenceSource = input.reference.source;

    if (bestCandidate == nullptr && !coarseUsable) {
        result.status = TrackingStatusCode::ComputeFailed;
        auto failure = TrackingResult<PoseInitializerResult>::failure(TrackingStatusCode::ComputeFailed,
                                                                      "HighestConfidencePoseInitializer",
                                                                      "no usable motion prior candidate");
        failure.value = result;
        return failure;
    }

    result.status = TrackingStatusCode::Ok;
    if (coarseUsable &&
        (coarseIsMapReferenceBasin ||
        (bestCandidate == nullptr ||
         input.coarseCandidate.confidence > bestCandidate->confidence))) {
        result.pose = input.coarseCandidate.pose;
        result.poseValid = input.coarseCandidate.poseValid;
        result.selectedPriorSource =
            motionPriorSourceForCoarse(input.coarseCandidate.source);
        result.coarseAlignmentUsed = true;
        result.coarseSource = input.coarseCandidate.source;
        result.coarseReferenceSource = input.coarseCandidate.referenceSource;
        result.coarseReferenceFrameId = input.coarseCandidate.referenceFrameId;
        result.confidence = input.coarseCandidate.confidence;
        result.residual = input.coarseCandidate.roughResidual;
        result.overlap = 0.0;
        result.correspondenceCount = input.coarseCandidate.correspondenceCount;
    } else {
        result.pose = bestCandidate->pose;
        result.poseValid = bestCandidate->poseValid;
        result.selectedPriorSource = bestCandidate->source;
        result.confidence = bestCandidate->confidence;
        result.residual = bestCandidate->roughResidual;
        result.overlap = bestCandidate->overlap;
        result.correspondenceCount = bestCandidate->correspondenceCount;
    }
    return TrackingResult<PoseInitializerResult>::success(result);
}

} // namespace aidite::slam::tracking_v3
