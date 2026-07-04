#include "TrackingV3/Map/FusionEligibilityPolicy.h"

#include <algorithm>
#include <cmath>

namespace aidite::slam::tracking_v3 {
namespace {

double poseTranslationStepMm(const Eigen::Matrix4f& from, const Eigen::Matrix4f& to) noexcept
{
    return static_cast<double>((to.block<3, 1>(0, 3) - from.block<3, 1>(0, 3)).norm());
}

bool hasPointCount(const SurfaceMapIntegrationRequest& request) noexcept
{
    return request.frameValidPointCount > 0U || request.frameTotalPointCount > 0U;
}

bool isBootstrapCandidate(const FusionEligibilitySummary& summary,
                          const SurfaceMapIntegrationRequest& request) noexcept
{
    return summary.integratedFrameCount == 0 || request.bootstrapFrame;
}

} // namespace

FusionEligibilityPolicy::FusionEligibilityPolicy(FusionEligibilityOptions options)
    : options_(options)
{
}

FusionEligibilityDecision FusionEligibilityPolicy::decide(
    const SurfaceMapIntegrationRequest& request)
{
    double stepFromLastFusionMm = 0.0;
    if (hasLastFusionPose_ && request.poseValid) {
        stepFromLastFusionMm = poseTranslationStepMm(lastFusionPose_, request.frameToMapPose);
    }

    if (request.frame == nullptr || !request.poseValid) {
        recordSkipped(FusionEligibilityReason::InvalidInput,
                      request,
                      stepFromLastFusionMm);
        return {false, FusionEligibilityReason::InvalidInput, stepFromLastFusionMm};
    }

    if (hasPointCount(request) &&
        request.frameValidPointCount < options_.minValidPointCount) {
        recordSkipped(FusionEligibilityReason::InsufficientPoints,
                      request,
                      stepFromLastFusionMm);
        return {false, FusionEligibilityReason::InsufficientPoints, stepFromLastFusionMm};
    }

    if (request.frameValidRatio > 0.0 && request.frameValidRatio < options_.minValidRatio) {
        recordSkipped(FusionEligibilityReason::LowValidRatio,
                      request,
                      stepFromLastFusionMm);
        return {false, FusionEligibilityReason::LowValidRatio, stepFromLastFusionMm};
    }

    const bool bootstrap = isBootstrapCandidate(summary_, request);
    if (!bootstrap && options_.requireFineAlignmentAfterBootstrap &&
        request.alignmentIterationCount <= 0) {
        recordSkipped(FusionEligibilityReason::InitialOnlyAfterBootstrap,
                      request,
                      stepFromLastFusionMm);
        return {false, FusionEligibilityReason::InitialOnlyAfterBootstrap, stepFromLastFusionMm};
    }

    if (!bootstrap && options_.requireStableAlignmentAfterBootstrap &&
        !request.alignmentStable) {
        recordSkipped(FusionEligibilityReason::UnstableAlignment,
                      request,
                      stepFromLastFusionMm);
        return {false, FusionEligibilityReason::UnstableAlignment, stepFromLastFusionMm};
    }

    if (!bootstrap && request.alignmentOverlap < options_.minOverlap) {
        recordSkipped(FusionEligibilityReason::LowOverlap,
                      request,
                      stepFromLastFusionMm);
        return {false, FusionEligibilityReason::LowOverlap, stepFromLastFusionMm};
    }

    if (!bootstrap &&
        request.alignmentCorrespondenceCount < options_.minCorrespondenceCount) {
        recordSkipped(FusionEligibilityReason::LowCorrespondence,
                      request,
                      stepFromLastFusionMm);
        return {false, FusionEligibilityReason::LowCorrespondence, stepFromLastFusionMm};
    }

    if (!bootstrap && request.alignmentResidual > options_.maxResidualMm) {
        recordSkipped(FusionEligibilityReason::HighResidual,
                      request,
                      stepFromLastFusionMm);
        return {false, FusionEligibilityReason::HighResidual, stepFromLastFusionMm};
    }

    const bool largePoseUpdate =
        !bootstrap &&
        (request.poseUpdateTranslationMm > options_.maxPoseUpdateTranslationMm ||
         request.poseUpdateRotationRad > options_.maxPoseUpdateRotationRad);
    const bool largePoseUpdateRecoveryAllowed =
        largePoseUpdate &&
        request.alignmentLargeUpdateRecovery &&
        options_.allowLargePoseUpdateRecovery &&
        (!hasLastFusionPose_ ||
         options_.maxLargePoseUpdateRecoveryStepFromLastFusionMm <= 0.0 ||
         stepFromLastFusionMm <=
             options_.maxLargePoseUpdateRecoveryStepFromLastFusionMm);
    if (largePoseUpdate && !largePoseUpdateRecoveryAllowed) {
        recordSkipped(FusionEligibilityReason::LargePoseUpdate,
                      request,
                      stepFromLastFusionMm);
        return {false, FusionEligibilityReason::LargePoseUpdate, stepFromLastFusionMm};
    }
    if (largePoseUpdateRecoveryAllowed) {
        ++summary_.largePoseUpdateRecoveryCount;
    }

    if (!bootstrap && options_.maxStepFromLastFusionMm > 0.0 &&
        hasLastFusionPose_ && stepFromLastFusionMm > options_.maxStepFromLastFusionMm) {
        recordSkipped(FusionEligibilityReason::LargeStepFromLastFusion,
                      request,
                      stepFromLastFusionMm);
        return {false, FusionEligibilityReason::LargeStepFromLastFusion, stepFromLastFusionMm};
    }

    const int routineFusionFrameStride =
        std::max(options_.routineFusionFrameStride, 1);
    const int frameId = request.frame != nullptr ? request.frame->frameId() : -1;
    if (!bootstrap && routineFusionFrameStride > 1 &&
        !largePoseUpdateRecoveryAllowed && frameId >= 0 &&
        frameId % routineFusionFrameStride != 0) {
        recordSkipped(FusionEligibilityReason::RoutineFusionCadence,
                      request,
                      stepFromLastFusionMm);
        return {false, FusionEligibilityReason::RoutineFusionCadence, stepFromLastFusionMm};
    }

    return accept(request, stepFromLastFusionMm);
}

void FusionEligibilityPolicy::recordIntegrated(
    const SurfaceMapIntegrationRequest& request) noexcept
{
    if (request.poseValid) {
        lastFusionPose_ = request.frameToMapPose;
        hasLastFusionPose_ = true;
    }
    ++summary_.integratedFrameCount;
}

const FusionEligibilitySummary& FusionEligibilityPolicy::summary() const noexcept
{
    return summary_;
}

const FusionEligibilityOptions& FusionEligibilityPolicy::options() const noexcept
{
    return options_;
}

void FusionEligibilityPolicy::reset() noexcept
{
    summary_ = {};
    lastFusionPose_ = Eigen::Matrix4f::Identity();
    hasLastFusionPose_ = false;
}

void FusionEligibilityPolicy::recordSkipped(FusionEligibilityReason reason,
                                            const SurfaceMapIntegrationRequest& request,
                                            double stepFromLastFusionMm) noexcept
{
    const int frameId = request.frame != nullptr ? request.frame->frameId() : -1;
    ++summary_.evaluatedCount;
    ++summary_.skippedCount;
    summary_.lastFrameId = frameId;
    summary_.lastReason = reason;
    summary_.lastStepFromLastFusionMm = stepFromLastFusionMm;
    if (frameId >= 0) {
        summary_.skippedFrameIds.push_back(frameId);
    }

    switch (reason) {
    case FusionEligibilityReason::InvalidInput:
        ++summary_.invalidInputCount;
        break;
    case FusionEligibilityReason::InsufficientPoints:
        ++summary_.insufficientPointsCount;
        break;
    case FusionEligibilityReason::LowValidRatio:
        ++summary_.lowValidRatioCount;
        break;
    case FusionEligibilityReason::InitialOnlyAfterBootstrap:
        ++summary_.initialOnlyAfterBootstrapCount;
        break;
    case FusionEligibilityReason::UnstableAlignment:
        ++summary_.unstableAlignmentCount;
        break;
    case FusionEligibilityReason::LowOverlap:
        ++summary_.lowOverlapCount;
        break;
    case FusionEligibilityReason::LowCorrespondence:
        ++summary_.lowCorrespondenceCount;
        break;
    case FusionEligibilityReason::HighResidual:
        ++summary_.highResidualCount;
        break;
    case FusionEligibilityReason::LargePoseUpdate:
        ++summary_.largePoseUpdateCount;
        break;
    case FusionEligibilityReason::LargeStepFromLastFusion:
        ++summary_.largeStepFromLastFusionCount;
        break;
    case FusionEligibilityReason::RoutineFusionCadence:
        ++summary_.routineFusionCadenceCount;
        break;
    case FusionEligibilityReason::Eligible:
    default:
        break;
    }
}

FusionEligibilityDecision FusionEligibilityPolicy::accept(
    const SurfaceMapIntegrationRequest& request,
    double stepFromLastFusionMm) noexcept
{
    const int frameId = request.frame != nullptr ? request.frame->frameId() : -1;
    ++summary_.evaluatedCount;
    ++summary_.eligibleCount;
    if (summary_.integratedFrameCount == 0 || request.bootstrapFrame) {
        ++summary_.bootstrapAcceptedCount;
    }
    summary_.lastFrameId = frameId;
    summary_.lastReason = FusionEligibilityReason::Eligible;
    summary_.lastStepFromLastFusionMm = stepFromLastFusionMm;
    if (frameId >= 0) {
        summary_.eligibleFrameIds.push_back(frameId);
    }
    return {true, FusionEligibilityReason::Eligible, stepFromLastFusionMm};
}

const char* fusionEligibilityReasonName(FusionEligibilityReason reason) noexcept
{
    switch (reason) {
    case FusionEligibilityReason::Eligible:
        return "eligible";
    case FusionEligibilityReason::InvalidInput:
        return "invalidInput";
    case FusionEligibilityReason::InsufficientPoints:
        return "insufficientPoints";
    case FusionEligibilityReason::LowValidRatio:
        return "lowValidRatio";
    case FusionEligibilityReason::InitialOnlyAfterBootstrap:
        return "initialOnlyAfterBootstrap";
    case FusionEligibilityReason::UnstableAlignment:
        return "unstableAlignment";
    case FusionEligibilityReason::LowOverlap:
        return "lowOverlap";
    case FusionEligibilityReason::LowCorrespondence:
        return "lowCorrespondence";
    case FusionEligibilityReason::HighResidual:
        return "highResidual";
    case FusionEligibilityReason::LargePoseUpdate:
        return "largePoseUpdate";
    case FusionEligibilityReason::LargeStepFromLastFusion:
        return "largeStepFromLastFusion";
    case FusionEligibilityReason::RoutineFusionCadence:
        return "routineFusionCadence";
    default:
        return "unknown";
    }
}

} // namespace aidite::slam::tracking_v3
