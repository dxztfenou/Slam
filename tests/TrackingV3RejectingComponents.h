#pragma once

#include "TrackingV3/Align/FineAligner.h"
#include "TrackingV3/Coarse/CoarseAligner.h"
#include "TrackingV3/Init/PoseInitializer.h"
#include "TrackingV3/Preprocess/PreprocessStage.h"
#include "TrackingV3/Prior/MotionPriorEstimator.h"
#include "TrackingV3/Quality/FrameQualityEvaluator.h"
#include "TrackingV3/Recovery/ReLOCAdapter.h"
#include "TrackingV3/Reference/ReferenceProvider.h"
#include "TrackingV3/Validate/PoseValidator.h"

namespace aidite::slam::tracking_v3 {

class ContractRejectingPreprocessStage final : public PreprocessStage {
public:
    TrackingResult<PreprocessResult> run(const PreprocessInput& input) override
    {
        PreprocessResult result;
        if (input.frame != nullptr) {
            result.frameId = input.frame->frameId();
            result.residency = input.frame->residency();
        }
        result.qualityRequest.frameId = result.frameId;
        result.qualityRequest.frame = input.frame;
        result.qualityRequest.requireCpuView = input.context.requestedResidency != FrameResidency::DeviceRequired;
        result.qualityRequest.requireDepth = input.requestFrameQuality;

        if (input.frame == nullptr) {
            result.status = TrackingStatusCode::InvalidInput;
            auto failure = TrackingResult<PreprocessResult>::failure(
                TrackingStatusCode::InvalidInput,
                "ContractRejectingPreprocessStage",
                "preprocess input frame is missing");
            failure.value = result;
            return failure;
        }

        result.status = TrackingStatusCode::NotImplemented;
        auto failure = TrackingResult<PreprocessResult>::failure(
            TrackingStatusCode::NotImplemented,
            "ContractRejectingPreprocessStage",
            "preprocess stage is not connected");
        failure.value = result;
        return failure;
    }
};

class ContractRejectingFrameQualityEvaluator final : public FrameQualityEvaluator {
public:
    TrackingResult<FrameQuality> evaluate(const FrameQualityRequest& request) override
    {
        FrameQuality quality;
        quality.frameId = request.frameId;
        quality.status = TrackingStatusCode::NotImplemented;
        quality.reason = FrameQualityReason::NotEvaluated;

        auto failure = TrackingResult<FrameQuality>::failure(
            TrackingStatusCode::NotImplemented,
            "ContractRejectingFrameQualityEvaluator",
            "frame quality evaluator is not connected");
        failure.value = quality;
        return failure;
    }
};

class ContractRejectingReferenceProvider final : public ReferenceProvider {
public:
    TrackingResult<ReferenceResult> buildReference(const ReferenceRequest& request) override
    {
        ReferenceResult result;
        result.frameId = request.frameId;
        result.source = ReferenceSource::None;

        auto failure = TrackingResult<ReferenceResult>::failure(
            TrackingStatusCode::NotImplemented,
            "ContractRejectingReferenceProvider",
            "reference provider is not connected");
        failure.value = result;
        return failure;
    }
};

class ContractRejectingCoarseAligner final : public CoarseAligner {
public:
    TrackingResult<CoarseAlignmentResult> align(const CoarseAlignmentRequest& request) override
    {
        CoarseAlignmentResult result;
        result.frameId = request.frameId;
        result.status = TrackingStatusCode::NotImplemented;

        auto failure = TrackingResult<CoarseAlignmentResult>::failure(
            TrackingStatusCode::NotImplemented,
            "ContractRejectingCoarseAligner",
            "coarse alignment is not implemented");
        failure.value = result;
        return failure;
    }
};

class ContractRejectingMotionPriorEstimator final : public MotionPriorEstimator {
public:
    TrackingResult<MotionPriorCandidateSet> estimate(const MotionPriorRequest&) override
    {
        auto failure = TrackingResult<MotionPriorCandidateSet>::failure(
            TrackingStatusCode::NotImplemented,
            "ContractRejectingMotionPriorEstimator",
            "motion prior estimator is not connected");
        failure.value = {};
        return failure;
    }
};

class ContractRejectingPoseInitializer final : public PoseInitializer {
public:
    TrackingResult<PoseInitializerResult> select(const PoseInitializerInput& input) override
    {
        PoseInitializerResult result;
        result.frameId = input.frameId;
        result.status = TrackingStatusCode::NotImplemented;
        result.poseValid = false;
        result.selectedPriorSource = MotionPriorSource::None;
        result.referenceSource = input.reference.source;

        auto failure = TrackingResult<PoseInitializerResult>::failure(
            TrackingStatusCode::NotImplemented,
            "ContractRejectingPoseInitializer",
            "pose initializer is not connected");
        failure.value = result;
        return failure;
    }
};

class ContractRejectingFineAligner final : public FineAligner {
public:
    TrackingResult<AlignmentResult> align(const AlignmentRequest& request) override
    {
        AlignmentResult result;
        result.frameId = request.frameId;
        result.status = TrackingStatusCode::NotImplemented;

        auto failure = TrackingResult<AlignmentResult>::failure(
            TrackingStatusCode::NotImplemented,
            "ContractRejectingFineAligner",
            "fine aligner is not connected");
        failure.value = result;
        return failure;
    }
};

class ContractRejectingPoseValidator final : public PoseValidator {
public:
    TrackingResult<TrackingDecision> decide(const ValidationInput& input) override
    {
        TrackingDecision decision;
        decision.frameId = input.frameId;
        decision.type = TrackingDecisionType::Dropped;
        decision.reason = TrackingRiskReason::LegacyFailure;

        auto failure = TrackingResult<TrackingDecision>::failure(
            TrackingStatusCode::NotImplemented,
            "ContractRejectingPoseValidator",
            "pose validator is not connected");
        failure.value = decision;
        return failure;
    }
};

class ContractRejectingReLOCAdapter final : public ReLOCAdapter {
public:
    bool available() const noexcept override
    {
        return false;
    }

    TrackingResult<ReLOCResult> tryRecover(const ReLOCRequest& request) override
    {
        ReLOCResult result;
        result.frameId = request.frameId;
        result.status = TrackingStatusCode::NotImplemented;
        result.accepted = false;
        result.candidateCount = 0;
        result.selectedDelta = 0.0;
        result.log.frameId = request.frameId;
        result.log.triggerReason = request.triggerReason;
        result.log.candidateCount = 0;
        result.log.selectedDelta = 0.0;
        result.log.status = TrackingStatusCode::NotImplemented;
        result.log.event = ReLOCLogEvent::RecoveryRejected;
        result.log.level = ReLOCLogLevel::Info;

        auto failure = TrackingResult<ReLOCResult>::failure(
            TrackingStatusCode::NotImplemented,
            "ContractRejectingReLOCAdapter",
            "ReLOC adapter is not connected");
        failure.value = result;
        return failure;
    }
};

} // namespace aidite::slam::tracking_v3
