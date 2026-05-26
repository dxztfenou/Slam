#include "TrackingV3/Prior/LkMotionPriorEstimator.h"

#include <utility>

namespace aidite::slam::tracking_v3 {
namespace {

constexpr const char* kModule = "LkMotionPriorEstimator";

SequentialSurfacePoseProviderOptions lkOnlyPoseOptions(
    SequentialSurfacePoseProviderOptions options)
{
    options.enableOrderedRigidFallback = false;
    options.enableLegacyParticleFallback = false;
    options.advanceTransientStateOnEstimate = false;
    return options;
}

std::string nonLkReason(MotionPriorSource source)
{
    switch (source) {
    case MotionPriorSource::None:
        return "LK did not produce a prior candidate";
    case MotionPriorSource::Lk:
        return {};
    case MotionPriorSource::ConstantVelocity:
        return "LK unavailable; provider returned constant velocity fallback";
    case MotionPriorSource::SurfaceCorrespondence:
        return "LK unavailable; provider returned ordered surface fallback";
    case MotionPriorSource::SurfaceCentroid:
        return "LK unavailable; provider returned centroid fallback";
    case MotionPriorSource::ParticleFallback:
        return "LK unavailable; provider returned legacy particle fallback";
    case MotionPriorSource::Reloc:
        return "LK unavailable; provider returned ReLOC prior";
    }
    return "LK unavailable; provider returned unknown prior";
}

} // namespace

LkMotionPriorEstimator::LkMotionPriorEstimator(LkMotionPriorEstimatorOptions options)
    : options_(std::move(options))
    , poseProvider_(lkOnlyPoseOptions(options_.poseProviderOptions))
{
}

TrackingResult<MotionPriorCandidateSet> LkMotionPriorEstimator::estimate(
    const MotionPriorRequest& request)
{
    if (request.frame == nullptr) {
        auto failure = TrackingResult<MotionPriorCandidateSet>::failure(
            TrackingStatusCode::InvalidInput,
            kModule,
            "motion prior request frame is missing");
        failure.value = {};
        return failure;
    }

    MotionPriorCandidate candidate;
    candidate.source = MotionPriorSource::Lk;

    LkMotionPriorFrameDiagnostic diagnostic;
    diagnostic.frameId = request.frameId >= 0 ? request.frameId : request.frame->frameId();
    diagnostic.requested = request.enableLkCandidate;
    diagnostic.diagnosticOnly = options_.diagnosticOnly;

    if (!request.enableLkCandidate) {
        diagnostic.failureReason = "LK candidate disabled by request";
        ++summary_.skippedFrameCount;
        recordDiagnostic(diagnostic);
        return TrackingResult<MotionPriorCandidateSet>::success({candidate});
    }

    ++summary_.requestedFrameCount;
    if (!hasAcceptedFrame_) {
        diagnostic.failureReason = "LK requires an accepted previous frame";
    }

    auto poseResult = poseProvider_.estimate({request.frame});
    if (!poseResult) {
        diagnostic.failureReason = poseResult.error.reason;
        ++summary_.failedFrameCount;
        recordDiagnostic(diagnostic);
        return TrackingResult<MotionPriorCandidateSet>::success({candidate});
    }

    diagnostic.providerSource = poseResult.value.priorSource;
    diagnostic.confidence = poseResult.value.confidence;
    diagnostic.actualConfidence = poseResult.value.confidence;
    diagnostic.residual = poseResult.value.residual;
    diagnostic.overlap = poseResult.value.overlap;
    diagnostic.correspondenceCount = poseResult.value.correspondenceCount;
    diagnostic.lkTrackedCount = poseResult.value.lkTrackedCount;
    diagnostic.lkInlierCount = poseResult.value.lkInlierCount;
    diagnostic.inlierRatio = poseResult.value.lkTrackedCount > 0
        ? static_cast<double>(poseResult.value.lkInlierCount) /
              static_cast<double>(poseResult.value.lkTrackedCount)
        : poseResult.value.overlap;

    if (poseResult.value.priorSource != MotionPriorSource::Lk ||
        !poseResult.value.poseValid) {
        if (diagnostic.failureReason.empty()) {
            diagnostic.failureReason = nonLkReason(poseResult.value.priorSource);
        }
        ++summary_.failedFrameCount;
        recordDiagnostic(diagnostic);
        return TrackingResult<MotionPriorCandidateSet>::success({candidate});
    }

    candidate.pose = poseResult.value.frameToMapPose;
    candidate.poseValid = true;
    candidate.confidence = options_.diagnosticOnly ? 0.0 : poseResult.value.confidence;
    candidate.inlierRatio = diagnostic.inlierRatio;
    candidate.roughResidual = poseResult.value.residual;
    candidate.overlap = poseResult.value.overlap;
    candidate.correspondenceCount = poseResult.value.correspondenceCount;
    candidate.reprojectionError = poseResult.value.residual;

    diagnostic.candidateValid = true;
    diagnostic.confidence = candidate.confidence;
    diagnostic.actualConfidence = poseResult.value.confidence;
    diagnostic.usable = candidate.usable();
    if (options_.diagnosticOnly) {
        ++summary_.diagnosticOnlyFrameCount;
    }
    ++summary_.candidateFrameCount;
    if (diagnostic.usable) {
        ++summary_.usableCandidateFrameCount;
    }
    recordDiagnostic(diagnostic);
    return TrackingResult<MotionPriorCandidateSet>::success({candidate});
}

TrackingStatusCode LkMotionPriorEstimator::notifyFrameAccepted(
    const SurfaceFrame& frame,
    const Eigen::Matrix4f& frameToMapPose)
{
    hasAcceptedFrame_ = true;
    return poseProvider_.notifyFrameAccepted(frame, frameToMapPose);
}

const LkMotionPriorSummary& LkMotionPriorEstimator::summary() const noexcept
{
    return summary_;
}

const std::vector<LkMotionPriorFrameDiagnostic>&
LkMotionPriorEstimator::frameDiagnostics() const noexcept
{
    return frameDiagnostics_;
}

void LkMotionPriorEstimator::reset() noexcept
{
    poseProvider_.reset();
    summary_ = {};
    frameDiagnostics_.clear();
    hasAcceptedFrame_ = false;
}

void LkMotionPriorEstimator::recordDiagnostic(
    const LkMotionPriorFrameDiagnostic& diagnostic)
{
    summary_.lastCorrespondenceCount = diagnostic.correspondenceCount;
    summary_.lastLkTrackedCount = diagnostic.lkTrackedCount;
    summary_.lastLkInlierCount = diagnostic.lkInlierCount;
    summary_.lastConfidence = diagnostic.confidence;
    summary_.lastActualConfidence = diagnostic.actualConfidence;
    summary_.lastResidual = diagnostic.residual;
    summary_.lastOverlap = diagnostic.overlap;
    summary_.lastFailureReason = diagnostic.failureReason;
    frameDiagnostics_.push_back(diagnostic);
}

} // namespace aidite::slam::tracking_v3
