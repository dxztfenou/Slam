#include "TrackingV3/Workflow/ReLOCRecoveryWorkflow.h"

#include "Log.h"
#include "TrackingV3/Pipeline/BasicTrackingPipeline.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>

namespace aidite::slam::tracking_v3 {
namespace {

struct ScopedPipelineSeconds {
    explicit ScopedPipelineSeconds(double& targetSeconds)
        : target(targetSeconds)
        , start(std::chrono::steady_clock::now())
    {
    }

    ~ScopedPipelineSeconds()
    {
        target += std::chrono::duration<double>(
                      std::chrono::steady_clock::now() - start)
                      .count();
    }

    double& target;
    std::chrono::steady_clock::time_point start;
};

void appendStageStatus(TrackingPipelineResult& result,
                       TrackingPipelineStage stage,
                       TrackingStatusCode status,
                       TrackingStatusCode& firstFailure,
                       bool blocking)
{
    result.stageStatuses.push_back({stage, status});
    if (blocking && isOk(firstFailure) && isFailure(status)) {
        firstFailure = status;
    }
}

bool shouldTryReloc(const TrackingDecision& decision)
{
    return decision.type == TrackingDecisionType::NeedsReloc ||
           decision.type == TrackingDecisionType::RejectedRecoverable;
}

double relocCandidateScore(const ReLOCCandidate& candidate)
{
    const double overlap = std::max(candidate.overlap, 1.0e-6);
    const double correspondenceScale = std::sqrt(
        static_cast<double>(std::max(candidate.correspondenceCount, 1)));
    return candidate.residual / (overlap * correspondenceScale);
}

const ReLOCCandidate* selectAcceptedRelocCandidate(
    const ReLOCResult& result) noexcept
{
    const ReLOCCandidate* best = nullptr;
    double bestScore = std::numeric_limits<double>::infinity();
    for (const ReLOCCandidate& candidate : result.candidates) {
        if (candidate.source != ReLOCCandidateSource::FineAlignment ||
            !candidate.selectable ||
            !candidate.poseValid ||
            !candidate.candidateValid ||
            isFailure(candidate.status)) {
            continue;
        }
        const double score = relocCandidateScore(candidate);
        if (best == nullptr ||
            score < bestScore ||
            (score == bestScore &&
             candidate.correspondenceCount > best->correspondenceCount)) {
            best = &candidate;
            bestScore = score;
        }
    }
    return best;
}

void applyAcceptedRelocCandidate(ReLOCResult& result,
                                 const ReLOCCandidate& candidate)
{
    result.status = TrackingStatusCode::Ok;
    result.accepted = true;
    result.failureStage = ReLOCFailureStage::Accepted;
    result.pose = candidate.pose;
    result.poseValid = true;
    result.residual = candidate.residual;
    result.overlap = candidate.overlap;
    result.correspondenceCount = candidate.correspondenceCount;
    result.selectedCandidateSource = candidate.source;
    result.fineResidual = candidate.residual;
    result.fineOverlap = candidate.overlap;
    result.fineCorrespondenceCount = candidate.correspondenceCount;
    result.fineCandidateValid = candidate.candidateValid;
    result.fineRetVal = candidate.retVal;
    result.selectedDelta = candidate.selectedDelta;
    result.log.event = ReLOCLogEvent::RecoveryAccepted;
    result.log.level = ReLOCLogLevel::Info;
    result.log.status = TrackingStatusCode::Ok;
    result.log.selectedCandidateSource = candidate.source;
    result.log.selectedDelta = candidate.selectedDelta;
}

ReLOCResult normalizeRelocResultForWorkflow(
    const TrackingResult<ReLOCResult>& adapterResult)
{
    ReLOCResult normalized = adapterResult.value;
    if (normalized.candidates.empty()) {
        if (normalized.accepted) {
            normalized.accepted = false;
            normalized.poseValid = false;
            if (normalized.failureStage == ReLOCFailureStage::Accepted) {
                normalized.failureStage = ReLOCFailureStage::FineAlignment;
            }
            normalized.log.event = ReLOCLogEvent::RecoveryRejected;
            normalized.log.status = adapterResult.code;
        }
        return normalized;
    }

    const ReLOCCandidate* selected =
        selectAcceptedRelocCandidate(normalized);
    if (selected != nullptr) {
        applyAcceptedRelocCandidate(normalized, *selected);
        return normalized;
    }

    normalized.accepted = false;
    normalized.poseValid = false;
    if (normalized.failureStage == ReLOCFailureStage::Accepted) {
        normalized.failureStage = ReLOCFailureStage::FineAlignment;
    }
    normalized.log.event = ReLOCLogEvent::RecoveryRejected;
    normalized.log.status = adapterResult.code;
    return normalized;
}

const char* relocFailureStageName(ReLOCFailureStage stage) noexcept
{
    switch (stage) {
    case ReLOCFailureStage::None:
        return "none";
    case ReLOCFailureStage::Input:
        return "input";
    case ReLOCFailureStage::MapMesh:
        return "mapMesh";
    case ReLOCFailureStage::FrameMesh:
        return "frameMesh";
    case ReLOCFailureStage::FeatureReLOC:
        return "featureReloc";
    case ReLOCFailureStage::RaycastReference:
        return "raycastReference";
    case ReLOCFailureStage::CoarseAlignment:
        return "coarseAlignment";
    case ReLOCFailureStage::FineAlignment:
        return "fineAlignment";
    case ReLOCFailureStage::Accepted:
        return "accepted";
    }
    return "unknown";
}

const char* relocCandidateSourceName(ReLOCCandidateSource source) noexcept
{
    switch (source) {
    case ReLOCCandidateSource::None:
        return "none";
    case ReLOCCandidateSource::FeaturePose:
        return "featurePose";
    case ReLOCCandidateSource::CoarseAlignment:
        return "coarseAlignment";
    case ReLOCCandidateSource::FineAlignment:
        return "fineAlignment";
    }
    return "unknown";
}

} // namespace

ReLOCRecoveryWorkflow::ReLOCRecoveryWorkflow(ReLOCAdapter& relocAdapter)
    : relocAdapter_(relocAdapter)
{
}

ReLOCRecoveryWorkflowOutcome ReLOCRecoveryWorkflow::execute(
    const ReLOCRecoveryWorkflowContext& context)
{
    ReLOCRecoveryWorkflowOutcome outcome;
    const AcceptedFrameRecord* const committedAccepted =
        context.lastCommittedAcceptedRecord;

    const bool legacyIcpRelocEligible =
        context.options.triggerRelocOnSustainedLegacyIcpFailure &&
        context.frameQuality.validPointCount >
            context.options.legacyIcpFailureRelocMinValidPoints &&
        context.alignmentResult.legacyIcpAttempted;
    outcome.legacyIcpRelocEligible = legacyIcpRelocEligible;
    const bool legacyIcpFailedForReloc =
        legacyIcpRelocEligible && context.alignmentResult.legacyIcpFailed &&
        !context.alignmentResult.legacyIcpUsed;
    outcome.legacyIcpFailureCount = context.modeState.updateLegacyIcpFailure(
        context.options.triggerRelocOnSustainedLegacyIcpFailure,
        legacyIcpRelocEligible,
        legacyIcpFailedForReloc,
        context.pipelineResult.decision.type == TrackingDecisionType::Accepted);

    outcome.sustainedLegacyIcpFailureReloc =
        context.options.triggerRelocOnSustainedLegacyIcpFailure &&
        context.pipelineResult.decision.type == TrackingDecisionType::Accepted &&
        outcome.legacyIcpFailureCount >
            std::max(context.options.legacyIcpFailureRelocThreshold, 0);
    const bool acceptedBeforeReloc =
        context.pipelineResult.decision.type == TrackingDecisionType::Accepted;
    const bool relocRequestedByDecision =
        shouldTryReloc(context.pipelineResult.decision);
    const bool featureRelocRequestedByDecision =
        relocRequestedByDecision && !outcome.sustainedLegacyIcpFailureReloc;
    const int featureRelocEpisodeAnchorFrameId = committedAccepted != nullptr
        ? committedAccepted->frameId
        : context.accepted.frameId;
    if (context.options.boundFeatureRelocToLostRecoveryEpisode &&
        featureRelocRequestedByDecision &&
        featureRelocEpisodeAnchorFrameId >= 0) {
        context.modeState.recordFeatureRelocFailure(
            featureRelocEpisodeAnchorFrameId);
    }
    const int featureRelocFailureThreshold =
        std::max(context.options.legacyIcpFailureRelocThreshold, 0);
    const bool featureRelocPassesFrameQualityGate =
        !context.options.boundFeatureRelocToLostRecoveryEpisode ||
        !featureRelocRequestedByDecision ||
        context.frameQuality.validPointCount >
            context.options.legacyIcpFailureRelocMinValidPoints;
    const bool featureRelocPassesSustainedGate =
        !context.options.boundFeatureRelocToLostRecoveryEpisode ||
        !featureRelocRequestedByDecision ||
        (context.modeState.state().featureRelocFailureCount >
             featureRelocFailureThreshold &&
         featureRelocPassesFrameQualityGate);
    if (featureRelocRequestedByDecision &&
        !featureRelocPassesSustainedGate && relocAdapter_.available()) {
        ++outcome.featureRelocAttemptDeferredCount;
        ++context.runtimeSummary.featureRelocAttemptDeferredCount;
    }
    const bool rawShouldAttemptReloc =
        ((relocRequestedByDecision && featureRelocPassesSustainedGate) ||
         outcome.sustainedLegacyIcpFailureReloc) &&
        relocAdapter_.available();
    if (rawShouldAttemptReloc) {
        ++outcome.featureRelocAttemptAllowedCount;
        ++context.runtimeSummary.featureRelocAttemptAllowedCount;
    }

    TrackingRiskReason relocTriggerReason =
        context.pipelineResult.decision.reason;
    if (outcome.sustainedLegacyIcpFailureReloc) {
        relocTriggerReason = TrackingRiskReason::LegacyFailure;
    }

    if (!rawShouldAttemptReloc) {
        return outcome;
    }

    outcome.attempted = true;

    ReLOCRequest relocRequest;
    relocRequest.frameId = context.frameId;
    relocRequest.triggerReason = relocTriggerReason;
    relocRequest.candidateLimit = 1;
    relocRequest.referenceSource = context.alignmentRequest.referenceSource;
    relocRequest.priorSource = context.alignmentRequest.priorSource;
    relocRequest.frame = context.frame;
    relocRequest.surfaceMap = context.recoverySurfaceMap;
    relocRequest.frameQuality = context.frameQuality;
    relocRequest.lastAcceptedFrameId = featureRelocEpisodeAnchorFrameId;
    if (committedAccepted != nullptr) {
        relocRequest.lastAcceptedPose = committedAccepted->pose;
        relocRequest.lastAcceptedPoseValid =
            committedAccepted->decision.poseValid;
    } else {
        relocRequest.lastAcceptedPose = context.accepted.pose;
        relocRequest.lastAcceptedPoseValid = context.accepted.poseValid;
    }
    relocRequest.rejectedPose = context.pipelineResult.decision.poseValid
        ? context.pipelineResult.decision.pose
        : context.alignmentResult.pose;
    relocRequest.rejectedPoseValid =
        context.pipelineResult.decision.poseValid ||
        context.alignmentResult.poseValid;
    relocRequest.triggeredBySustainedLegacyIcpFailure =
        outcome.sustainedLegacyIcpFailureReloc;
    relocRequest.legacyIcpFailureCount = outcome.legacyIcpFailureCount;
    relocRequest.legacyIcpRetVal = context.alignmentResult.legacyIcpRetVal;
    relocRequest.legacyIcpCandidateResidual =
        context.alignmentResult.legacyIcpCandidateResidual;
    relocRequest.legacyIcpCandidateOverlap =
        context.alignmentResult.legacyIcpCandidateOverlap;
    relocRequest.legacyIcpCandidateCorrespondenceCount =
        context.alignmentResult.legacyIcpCandidateCorrespondenceCount;
    relocRequest.legacyIcpFixedValidCount =
        context.alignmentResult.legacyIcpFixedValidCount;
    relocRequest.legacyIcpMovingValidCount =
        context.alignmentResult.legacyIcpMovingValidCount;

    auto relocResult = [&]() {
        ScopedPipelineSeconds timer(outcome.relocSeconds);
        return relocAdapter_.tryRecover(relocRequest);
    }();
    context.runtimeSummary.relocSeconds += outcome.relocSeconds;
    outcome.summary = normalizeRelocResultForWorkflow(relocResult);
    if (aftercure::Log::GetLog() != nullptr) {
        LogInfo(
            "TRACKING_V3_RELOC_WORKFLOW_SUMMARY frameId={} attempted=true adapterAccepted={} accepted={} adapterStatus={} workflowStatus={} stage={} candidates={} selectedSource={} poseValid={} residual={:.6f} overlap={:.3f} corr={} selectedDeltaMm={:.3f} fineCandidateValid={} fineRetVal={} triggeredBySustainedLegacyIcpFailure={} legacyIcpFailureCount={}",
            context.frameId,
            relocResult.value.accepted,
            outcome.summary.accepted,
            static_cast<int>(relocResult.code),
            static_cast<int>(outcome.summary.status),
            relocFailureStageName(outcome.summary.failureStage),
            outcome.summary.candidates.size(),
            relocCandidateSourceName(outcome.summary.selectedCandidateSource),
            outcome.summary.poseValid,
            outcome.summary.residual,
            outcome.summary.overlap,
            outcome.summary.correspondenceCount,
            outcome.summary.selectedDelta,
            outcome.summary.fineCandidateValid,
            outcome.summary.fineRetVal,
            outcome.sustainedLegacyIcpFailureReloc,
            outcome.legacyIcpFailureCount);
    }
    const TrackingStatusCode relocStageStatus =
        outcome.summary.accepted ? TrackingStatusCode::Ok : relocResult.code;
    appendStageStatus(context.pipelineResult,
                      TrackingPipelineStage::ReLOC,
                      relocStageStatus,
                      context.firstFailure,
                      false);

    if (outcome.summary.accepted) {
        outcome.accepted = true;
        context.pipelineResult.decision.type = TrackingDecisionType::Accepted;
        context.pipelineResult.decision.reason = TrackingRiskReason::None;
        if (outcome.summary.nativeAlignment) {
            context.alignmentResult = *outcome.summary.nativeAlignment;
            context.alignmentRequest.referenceSource = ReferenceSource::ProjectiveMapAssociation;
        }
        if (outcome.summary.poseValid) {
            context.pipelineResult.decision.pose = outcome.summary.pose;
            context.pipelineResult.decision.poseValid = true;
            context.alignmentResult.pose = outcome.summary.pose;
            context.alignmentResult.poseValid = true;
            context.alignmentRequest.priorSource = MotionPriorSource::Reloc;
        }
        if (outcome.summary.residual > 0.0) {
            context.alignmentResult.residual = outcome.summary.residual;
        }
        if (outcome.summary.overlap > 0.0) {
            context.alignmentResult.overlap = outcome.summary.overlap;
        }
        if (outcome.summary.correspondenceCount > 0) {
            context.alignmentResult.correspondenceCount =
                outcome.summary.correspondenceCount;
        }
        (void)context.modeState.updateLegacyIcpFailure(
            false, false, false, false);
        return outcome;
    }

    const bool keepAcceptedPoseAfterRelocFailure =
        acceptedBeforeReloc && outcome.sustainedLegacyIcpFailureReloc &&
        !context.options.dropAcceptedPoseOnRelocFailure;
    if (!keepAcceptedPoseAfterRelocFailure) {
        context.pipelineResult.decision.type = TrackingDecisionType::Dropped;
        context.pipelineResult.decision.reason =
            TrackingRiskReason::RelocFailed;
    }
    return outcome;
}

} // namespace aidite::slam::tracking_v3
