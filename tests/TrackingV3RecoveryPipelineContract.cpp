#include "TrackingV3RejectingComponents.h"
#include "TrackingV3RecoveryPipelineContract.h"

#include "TrackingV3/Align/FineAligner.h"
#include "TrackingV3/Backend/ComputeBackend.h"
#include "TrackingV3/Commit/HistoryStateCommitStage.h"
#include "TrackingV3/History/InMemoryFrameHistory.h"
#include "TrackingV3/Init/HighestConfidencePoseInitializer.h"
#include "TrackingV3/Init/PoseInitializer.h"
#include "TrackingV3/Metrics/CollectingTrackingMetricsSink.h"
#include "TrackingV3/Optimization/OptimizationScheduler.h"
#include "TrackingV3/Pipeline/BasicTrackingPipeline.h"
#include "TrackingV3/Preprocess/PreprocessStage.h"
#include "TrackingV3/Prior/MotionPriorEstimator.h"
#include "TrackingV3/Publish/CollectingResultPublisher.h"
#include "TrackingV3/Quality/FrameQualityEvaluator.h"
#include "TrackingV3/Reference/ReferenceProvider.h"
#include "TrackingV3/Surface/SurfaceFrame.h"
#include "TrackingV3/Surface/SurfaceTensor.h"
#include "TrackingV3/TrackingResult.h"
#include "TrackingV3/TrackingTypes.h"
#include "TrackingV3/Validate/PoseValidator.h"
#include "TrackingV3/Workflow/RecoveryAttemptWorkflow.h"

#ifdef NDEBUG
#undef NDEBUG
#endif
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <memory>
#include <vector>

using namespace aidite::slam::tracking_v3;

namespace aidite::slam::tracking_v3::tests {
namespace {
struct TestOrderedSurfaceFrame {
    std::vector<float> positions;
    std::vector<float> normals;
    std::vector<unsigned char> colors;
    std::vector<unsigned char> validity;
    SurfaceFrame frame;
};

bool syntheticFeatureAt(int u, int v)
{
    return ((u % 12) <= 3 && (v % 12) <= 3) ||
           ((u % 17) == 4 && (v % 13) <= 4);
}

Eigen::Vector3f syntheticWorldPointAt(int u, int v)
{
    return Eigen::Vector3f(static_cast<float>(u) * 0.45F,
                           static_cast<float>(v) * 0.45F,
                           24.0F + static_cast<float>((u * 3 + v * 5) % 11) * 0.04F);
}

void buildShiftedLkSurfaceFrame(TestOrderedSurfaceFrame& target,
                                int frameId,
                                int width,
                                int height,
                                int imageShiftX,
                                const Eigen::Vector3f& currentToPreviousTranslation)
{
    target.positions.assign(static_cast<std::size_t>(width) *
                                static_cast<std::size_t>(height) * 3U,
                            0.0F);
    target.normals.assign(static_cast<std::size_t>(width) *
                              static_cast<std::size_t>(height) * 3U,
                          0.0F);
    target.colors.assign(static_cast<std::size_t>(width) *
                             static_cast<std::size_t>(height) * 3U,
                         0U);
    target.validity.assign(static_cast<std::size_t>(width) *
                               static_cast<std::size_t>(height),
                           0U);

    for (int v = 0; v < height; ++v) {
        for (int u = 0; u < width; ++u) {
            const int sourceU = u - imageShiftX;
            const bool valid = sourceU >= 0 && sourceU < width;
            const std::size_t pointBase =
                (static_cast<std::size_t>(v) * static_cast<std::size_t>(width) +
                 static_cast<std::size_t>(u)) *
                3U;
            const std::size_t scalarIndex =
                static_cast<std::size_t>(v) * static_cast<std::size_t>(width) +
                static_cast<std::size_t>(u);
            if (!valid) {
                continue;
            }

            const Eigen::Vector3f worldPoint = syntheticWorldPointAt(sourceU, v);
            const Eigen::Vector3f framePoint = worldPoint - currentToPreviousTranslation;
            target.positions[pointBase] = framePoint.x();
            target.positions[pointBase + 1U] = framePoint.y();
            target.positions[pointBase + 2U] = framePoint.z();
            target.normals[pointBase] = 0.0F;
            target.normals[pointBase + 1U] = 0.0F;
            target.normals[pointBase + 2U] = 1.0F;
            target.validity[scalarIndex] = 1U;

            const unsigned char value = syntheticFeatureAt(sourceU, v) ? 245U : 25U;
            target.colors[pointBase] = value;
            target.colors[pointBase + 1U] = value;
            target.colors[pointBase + 2U] = value;
        }
    }

    SurfaceFrameDescriptor descriptor;
    descriptor.frameId = frameId;
    descriptor.extent.width = width;
    descriptor.extent.height = height;
    descriptor.extent.packedCount = width * height;
    descriptor.residency = FrameResidency::HostOnly;
    descriptor.source.kind = SurfaceSourceKind::Synthetic;
    auto payloadOwner =
        std::shared_ptr<const void>(&target, [](const void*) noexcept {});
    target.frame = SurfaceFrame(descriptor, payloadOwner);
    (void)target.frame.storage().setTensor(SurfaceTensor::external(
        SurfaceAttributeKey::Positions,
        SurfaceScalarType::Float32,
        SurfaceTensorShape::image(height, width, 3),
        target.positions.data(),
        FrameResidency::HostOnly));
    (void)target.frame.storage().setTensor(SurfaceTensor::external(
        SurfaceAttributeKey::Normals,
        SurfaceScalarType::Float32,
        SurfaceTensorShape::image(height, width, 3),
        target.normals.data(),
        FrameResidency::HostOnly));
    (void)target.frame.storage().setTensor(SurfaceTensor::external(
        SurfaceAttributeKey::Colors,
        SurfaceScalarType::UInt8,
        SurfaceTensorShape::image(height, width, 3),
        target.colors.data(),
        FrameResidency::HostOnly));
    (void)target.frame.storage().setTensor(SurfaceTensor::external(
        SurfaceAttributeKey::Validity,
        SurfaceScalarType::UInt8,
        SurfaceTensorShape::image(height, width, 1),
        target.validity.data(),
        FrameResidency::HostOnly));
    assert(target.frame.captureStorage(std::move(payloadOwner)) ==
           TrackingStatusCode::Ok);
}

class AcceptingPreprocessStage final : public PreprocessStage {
public:
    TrackingResult<PreprocessResult> run(const PreprocessInput& input) override
    {
        PreprocessResult result;
        if (input.frame == nullptr) {
            return TrackingResult<PreprocessResult>::failure(TrackingStatusCode::InvalidInput,
                                                             "AcceptingPreprocessStage",
                                                             "missing frame");
        }
        result.frameId = input.frame->frameId();
        result.status = TrackingStatusCode::Ok;
        result.residency = input.frame->residency();
        result.qualityRequest.frameId = input.frame->frameId();
        result.qualityRequest.frame = input.frame;
        result.qualityRequest.requireCpuView = true;
        result.qualityRequest.requireDepth = true;
        return TrackingResult<PreprocessResult>::success(result);
    }
};

class AcceptingFrameQualityEvaluator final : public FrameQualityEvaluator {
public:
    TrackingResult<FrameQuality> evaluate(const FrameQualityRequest& request) override
    {
        FrameQuality quality;
        quality.frameId = request.frameId;
        quality.status = TrackingStatusCode::Ok;
        quality.reason = FrameQualityReason::None;
        quality.validPointCount = validPointCount;
        quality.totalPointCount = totalPointCount;
        quality.validRatio = totalPointCount > 0U
            ? static_cast<double>(validPointCount) /
                  static_cast<double>(totalPointCount)
            : 0.0;
        quality.depthCoverage = quality.validRatio;
        return TrackingResult<FrameQuality>::success(quality);
    }

    std::size_t validPointCount = 4096U;
    std::size_t totalPointCount = 4096U;
};

class SourceEchoReferenceProvider final : public ReferenceProvider {
public:
    TrackingResult<ReferenceResult> buildReference(const ReferenceRequest& request) override
    {
        requests.push_back(request);
        capturedLastAcceptedFrameIds.push_back(request.lastAcceptedFrameId);
        ReferenceResult result;
        result.frameId = request.frameId;
        result.source = request.source;
        result.quality.validCount = 128;
        result.quality.overlap = 0.82;
        result.supportsLargeUpdateRecovery =
            request.source == ReferenceSource::TsdfRaycast;
        return TrackingResult<ReferenceResult>::success(result);
    }

    std::vector<ReferenceRequest> requests;
    std::vector<int> capturedLastAcceptedFrameIds;
};

class AcceptingMotionPriorEstimator final : public MotionPriorEstimator {
public:
    TrackingResult<MotionPriorCandidateSet> estimate(const MotionPriorRequest& request) override
    {
        forceParticleRequests.push_back(request.forceParticleFallback);
        MotionPriorCandidate candidate;
        candidate.source = request.forceParticleFallback ? MotionPriorSource::ParticleFallback
                                                         : MotionPriorSource::Lk;
        candidate.pose = Eigen::Matrix4f::Identity();
        candidate.pose(0, 3) = request.forceParticleFallback ? 4.25F : 3.25F;
        candidate.poseValid = true;
        candidate.confidence = 0.9;
        candidate.inlierRatio = 0.8;
        return TrackingResult<MotionPriorCandidateSet>::success({candidate});
    }

    TrackingStatusCode notifyFrameAccepted(const SurfaceFrame& frame,
                                           const Eigen::Matrix4f& frameToMapPose) override
    {
        acceptedFrameIds.push_back(frame.frameId());
        acceptedPoseX.push_back(frameToMapPose(0, 3));
        return TrackingStatusCode::Ok;
    }

    std::vector<bool> forceParticleRequests;
    std::vector<int> acceptedFrameIds;
    std::vector<float> acceptedPoseX;
};

class ConstantVelocityMotionPriorEstimator final : public MotionPriorEstimator {
public:
    TrackingResult<MotionPriorCandidateSet> estimate(const MotionPriorRequest&) override
    {
        MotionPriorCandidate candidate;
        candidate.source = MotionPriorSource::ConstantVelocity;
        candidate.pose = Eigen::Matrix4f::Identity();
        candidate.poseValid = true;
        candidate.confidence = 0.20;
        return TrackingResult<MotionPriorCandidateSet>::success({candidate});
    }

    TrackingStatusCode notifyFrameAccepted(const SurfaceFrame& frame,
                                           const Eigen::Matrix4f& frameToMapPose) override
    {
        (void)frame;
        (void)frameToMapPose;
        ++acceptedNotifications;
        return TrackingStatusCode::Ok;
    }

    int acceptedNotifications = 0;
};

class AcceptingPoseInitializer final : public PoseInitializer {
public:
    TrackingResult<PoseInitializerResult> select(const PoseInitializerInput& input) override
    {
        PoseInitializerResult result;
        result.frameId = input.frameId;
        result.status = TrackingStatusCode::Ok;
        result.pose = input.priorCandidates.empty() ? Eigen::Matrix4f::Identity()
                                                    : input.priorCandidates.front().pose;
        result.poseValid = true;
        result.selectedPriorSource = MotionPriorSource::Lk;
        result.referenceSource = input.reference.source;
        result.confidence = 0.85;
        return TrackingResult<PoseInitializerResult>::success(result);
    }
};

class RecoveryBranchLifecycleFineAligner final : public FineAligner {
public:
    TrackingResult<AlignmentResult> align(const AlignmentRequest& request) override
    {
        requests.push_back(request);
        AlignmentResult result;
        result.frameId = request.frameId;
        result.status = TrackingStatusCode::Ok;
        result.pose = request.initialPose;
        result.poseValid = request.initialPoseValid;
        result.iterationCount = 4;
        result.confidence = 0.85;
        result.stable = true;
        result.legacyIcpAttempted =
            request.referenceSource == ReferenceSource::TsdfRaycast;
        result.legacyIcpUsed = result.legacyIcpAttempted;
        result.legacyIcpCandidateValid = result.legacyIcpAttempted;
        result.legacyIcpStable = result.legacyIcpAttempted;

        if (request.lastAcceptedFrameId == provisionalFrameId) {
            result.pose(0, 3) = request.initialPose(0, 3) + 0.25F;
            result.residual = 0.010;
            result.overlap = 0.90;
            result.correspondenceCount = 8192;
        } else if (request.priorSource == MotionPriorSource::ParticleFallback) {
            result.residual = 0.015;
            result.overlap = 0.82;
            result.correspondenceCount = 4096;
        } else {
            result.pose(0, 3) = request.initialPose(0, 3) + 0.50F;
            result.residual = 0.120;
            result.overlap = 0.60;
            result.correspondenceCount = 512;
        }
        result.legacyIcpCandidateResidual = result.residual;
        result.legacyIcpCandidateOverlap = result.overlap;
        result.legacyIcpCandidateCorrespondenceCount =
            result.correspondenceCount;
        return TrackingResult<AlignmentResult>::success(result);
    }

    int provisionalFrameId = -1;
    std::vector<AlignmentRequest> requests;
};

class ContinuityAwareFineAligner final : public FineAligner {
public:
    TrackingResult<AlignmentResult> align(const AlignmentRequest& request) override
    {
        AlignmentResult result;
        result.frameId = request.frameId;
        result.status = TrackingStatusCode::Ok;
        result.pose = Eigen::Matrix4f::Identity();
        result.poseValid = true;
        result.correspondenceCount = 1000;
        result.iterationCount = 4;
        result.confidence = 0.85;
        result.stable = true;

        if (request.frameId == divergentFrameId &&
            request.referenceSource == ReferenceSource::TsdfRaycast) {
            result.pose(0, 3) = 1.0F;
            result.residual = 0.08;
            result.overlap = 0.80;
        } else if (request.frameId == divergentFrameId) {
            result.pose(0, 3) = 30.0F;
            result.residual = 0.05;
            result.overlap = 0.50;
        } else if (request.frameId == fitDominantFrameId &&
                   request.referenceSource == ReferenceSource::TsdfRaycast) {
            result.pose(0, 3) = 30.0F;
            result.residual = 0.01;
            result.overlap = 0.90;
        } else if (request.frameId == fitDominantFrameId) {
            result.pose(0, 3) = 1.0F;
            result.residual = 0.30;
            result.overlap = 0.50;
        } else {
            result.pose(0, 3) = 0.0F;
            result.residual = 0.01;
            result.overlap = 0.90;
        }
        return TrackingResult<AlignmentResult>::success(result);
    }

    int divergentFrameId = 0;
    int fitDominantFrameId = 0;
};

class ReferenceConsistentCoarseAligner final : public CoarseAligner {
public:
    TrackingResult<CoarseAlignmentResult> align(
        const CoarseAlignmentRequest& request) override
    {
        requests.push_back(request);

        CoarseAlignmentResult result;
        result.frameId = request.frameId;
        result.status = TrackingStatusCode::Ok;
        result.source = CoarseAlignmentSource::ReferenceParticle;
        result.pose = Eigen::Matrix4f::Identity();
        result.poseValid = true;
        result.confidence = 0.95;
        result.roughResidual = 0.01;
        result.correspondenceCount = 4096;
        result.referenceSource = request.reference.source;
        result.referenceFrameId = request.reference.frameId;
        result.fixedValidCount = request.reference.quality.validCount;
        result.movingValidCount = 4096;
        return TrackingResult<CoarseAlignmentResult>::success(result);
    }

    std::vector<CoarseAlignmentRequest> requests;
};

class ReferenceConsistentFineAligner final : public FineAligner {
public:
    TrackingResult<AlignmentResult> align(const AlignmentRequest& request) override
    {
        requests.push_back(request);

        AlignmentResult result;
        result.frameId = request.frameId;
        result.status = TrackingStatusCode::Ok;
        result.pose = request.initialPose;
        result.poseValid = request.initialPoseValid;
        result.iterationCount = 4;
        result.confidence = 0.90;
        result.stable = true;
        result.legacyIcpAttempted = true;

        if (!request.lastAcceptedPoseValid) {
            result.legacyIcpAttempted = false;
            result.residual = 0.01;
            result.overlap = 0.90;
            result.correspondenceCount = 4096;
            return TrackingResult<AlignmentResult>::success(result);
        }

        if (request.reference.source == ReferenceSource::Cached &&
            request.reference.orderedReferenceFrame != nullptr) {
            result.legacyIcpUsed = true;
            result.legacyIcpCandidateValid = true;
            result.legacyIcpStable = true;
            result.residual = 0.01;
            result.overlap = 0.90;
            result.correspondenceCount = 4096;
            result.legacyIcpFixedValidCount =
                request.reference.quality.validCount;
            result.legacyIcpMovingValidCount = 4096;
            return TrackingResult<AlignmentResult>::success(result);
        }

        result.legacyIcpFailed = true;
        result.legacyIcpRetVal = 7;
        result.legacyIcpFixedValidCount = 4745;
        result.residual = 2.0;
        result.overlap = 0.0;
        result.correspondenceCount = 0;
        auto failure = TrackingResult<AlignmentResult>::failure(
            TrackingStatusCode::ComputeFailed,
            "ReferenceConsistentFineAligner",
            "simulated low native fixed reference failure");
        failure.value = result;
        return failure;
    }

    std::vector<AlignmentRequest> requests;
};

class ReferenceConsistentPoseValidator final : public PoseValidator {
public:
    TrackingResult<TrackingDecision> decide(const ValidationInput& input) override
    {
        TrackingDecision decision;
        decision.frameId = input.frameId;
        decision.pose = input.alignment.pose;
        decision.poseValid = input.alignment.poseValid;
        if (!input.lastAcceptedPoseValid && input.alignment.poseValid) {
            decision.type = TrackingDecisionType::Accepted;
            decision.reason = TrackingRiskReason::None;
            return TrackingResult<TrackingDecision>::success(decision);
        }

        if (input.reference.source == ReferenceSource::Cached &&
            input.alignment.legacyIcpUsed) {
            decision.type = TrackingDecisionType::Accepted;
            decision.reason = TrackingRiskReason::None;
            return TrackingResult<TrackingDecision>::success(decision);
        }

        decision.type = TrackingDecisionType::RejectedRecoverable;
        decision.reason = TrackingRiskReason::LegacyFailure;
        auto failure = TrackingResult<TrackingDecision>::failure(
            TrackingStatusCode::ComputeFailed,
            "ReferenceConsistentPoseValidator",
            "reference-consistent cached candidate required");
        failure.value = decision;
        return failure;
    }
};

class AcceptingPoseValidator final : public PoseValidator {
public:
    TrackingResult<TrackingDecision> decide(const ValidationInput& input) override
    {
        TrackingDecision decision;
        decision.frameId = input.frameId;
        decision.type = TrackingDecisionType::Accepted;
        decision.reason = TrackingRiskReason::None;
        decision.pose = input.alignment.pose;
        decision.poseValid = input.alignment.poseValid;
        return TrackingResult<TrackingDecision>::success(decision);
    }
};

class FirstFrameAcceptingThenRecoverableRejectingPoseValidator final
    : public PoseValidator {
public:
    TrackingResult<TrackingDecision> decide(const ValidationInput& input) override
    {
        TrackingDecision decision;
        decision.frameId = input.frameId;
        decision.pose = input.alignment.pose;
        decision.poseValid = input.alignment.poseValid;
        if (!input.lastAcceptedPoseValid) {
            decision.type = TrackingDecisionType::Accepted;
            decision.reason = TrackingRiskReason::None;
            return TrackingResult<TrackingDecision>::success(decision);
        }

        decision.type = TrackingDecisionType::RejectedRecoverable;
        decision.reason = TrackingRiskReason::HighResidual;
        auto failure = TrackingResult<TrackingDecision>::failure(
            TrackingStatusCode::ComputeFailed,
            "FirstFrameAcceptingThenRecoverableRejectingPoseValidator",
            "simulated persistent lost tail");
        failure.value = decision;
        return failure;
    }
};

class RecoveryBranchLifecyclePoseValidator final : public PoseValidator {
public:
    TrackingResult<TrackingDecision> decide(const ValidationInput& input) override
    {
        ++callCount;
        TrackingDecision decision;
        decision.frameId = input.frameId;
        decision.pose = input.alignment.pose;
        decision.poseValid = input.alignment.poseValid;

        const bool particlePrior = std::any_of(
            input.priorCandidates.begin(),
            input.priorCandidates.end(),
            [](const MotionPriorCandidate& candidate) noexcept {
                return candidate.source == MotionPriorSource::ParticleFallback;
            });

        if (!input.lastAcceptedPoseValid) {
            decision.type = TrackingDecisionType::Accepted;
            decision.reason = TrackingRiskReason::None;
            return TrackingResult<TrackingDecision>::success(decision);
        }

        if (input.frameId == provisionalFrameId &&
            input.reference.source == ReferenceSource::TsdfRaycast &&
            particlePrior) {
            decision.type = TrackingDecisionType::Accepted;
            decision.reason = TrackingRiskReason::None;
            return TrackingResult<TrackingDecision>::success(decision);
        }

        if (input.frameId == provisionalFrameId + 1 &&
            input.lastAcceptedFrameId == provisionalFrameId &&
            !rejectProvisionalConfirmation) {
            decision.type = TrackingDecisionType::Accepted;
            decision.reason = TrackingRiskReason::None;
            return TrackingResult<TrackingDecision>::success(decision);
        }

        if (input.frameId == provisionalFrameId + 1 &&
            input.lastAcceptedFrameId != provisionalFrameId) {
            decision.type = TrackingDecisionType::Accepted;
            decision.reason = TrackingRiskReason::None;
            return TrackingResult<TrackingDecision>::success(decision);
        }

        if (input.frameId > provisionalFrameId + 1) {
            decision.type = TrackingDecisionType::Accepted;
            decision.reason = TrackingRiskReason::None;
            return TrackingResult<TrackingDecision>::success(decision);
        }

        decision.type = TrackingDecisionType::RejectedRecoverable;
        decision.reason = TrackingRiskReason::LegacyFailure;
        auto failure = TrackingResult<TrackingDecision>::failure(
            TrackingStatusCode::ComputeFailed,
            "RecoveryBranchLifecyclePoseValidator",
            "recovery branch requires particle retry or next-frame confirmation");
        failure.value = decision;
        return failure;
    }

    int provisionalFrameId = -1;
    bool rejectProvisionalConfirmation = false;
    int callCount = 0;
};

} // namespace

void runTrackingV3RecoveryPipelineContract()
{
    ComputeContext context;
    ContractRejectingCoarseAligner rejectingCoarseAligner;
    ContractRejectingReLOCAdapter acceptingReloc;
    HighestConfidencePoseInitializer raycastParticleRetryInitializer;

    AcceptingPreprocessStage acceptingPreprocess;
    AcceptingFrameQualityEvaluator acceptingQuality;
    AcceptingPoseInitializer acceptingInitializer;
    BasicTrackingPipelineOptions recoveryBranchOptions;
    recoveryBranchOptions.preferTsdfRaycastReference = true;
    recoveryBranchOptions.retryRecoverableWithParticlePrior = true;
    recoveryBranchOptions.retryParticlePriorBeforeReferenceRescue = true;

    TestOrderedSurfaceFrame branchFrame0;
    TestOrderedSurfaceFrame branchFrame1;
    TestOrderedSurfaceFrame branchFrame2;
    TestOrderedSurfaceFrame branchFrame3;
    TestOrderedSurfaceFrame branchFrame4;
    TestOrderedSurfaceFrame branchFrame5;
    TestOrderedSurfaceFrame branchFrame6;
    TestOrderedSurfaceFrame branchFrame7;
    buildShiftedLkSurfaceFrame(branchFrame0,
                               1000,
                               16,
                               16,
                               0,
                               Eigen::Vector3f::Zero());
    buildShiftedLkSurfaceFrame(branchFrame1,
                               1001,
                               16,
                               16,
                               0,
                               Eigen::Vector3f::Zero());
    buildShiftedLkSurfaceFrame(branchFrame2,
                               1002,
                               16,
                               16,
                               0,
                               Eigen::Vector3f::Zero());
    buildShiftedLkSurfaceFrame(branchFrame3,
                               1003,
                               16,
                               16,
                               0,
                               Eigen::Vector3f::Zero());
    buildShiftedLkSurfaceFrame(branchFrame4,
                               1004,
                               16,
                               16,
                               0,
                               Eigen::Vector3f::Zero());
    buildShiftedLkSurfaceFrame(branchFrame5,
                               1005,
                               16,
                               16,
                               0,
                               Eigen::Vector3f::Zero());
    buildShiftedLkSurfaceFrame(branchFrame6,
                               1006,
                               16,
                               16,
                               0,
                               Eigen::Vector3f::Zero());
    buildShiftedLkSurfaceFrame(branchFrame7,
                               1007,
                               16,
                               16,
                               0,
                               Eigen::Vector3f::Zero());

    SourceEchoReferenceProvider promotedBranchReference;
    AcceptingMotionPriorEstimator promotedBranchPrior;
    RecoveryBranchLifecycleFineAligner promotedBranchAligner;
    promotedBranchAligner.provisionalFrameId = branchFrame1.frame.frameId();
    RecoveryBranchLifecyclePoseValidator promotedBranchValidator;
    promotedBranchValidator.provisionalFrameId = branchFrame1.frame.frameId();
    InMemoryFrameHistory promotedBranchHistory;
    HistoryStateCommitStage promotedBranchCommit(promotedBranchHistory);
    CollectingTrackingMetricsSink promotedBranchMetrics;
    CollectingResultPublisher promotedBranchPublisher;
    OptimizationScheduler promotedBranchScheduler;
    BasicTrackingPipeline promotedBranchPipeline(
        acceptingPreprocess,
        acceptingQuality,
        promotedBranchReference,
        rejectingCoarseAligner,
        promotedBranchPrior,
        raycastParticleRetryInitializer,
        promotedBranchAligner,
        promotedBranchValidator,
        acceptingReloc,
        promotedBranchCommit,
        promotedBranchMetrics,
        promotedBranchPublisher,
        promotedBranchScheduler,
        nullptr,
        recoveryBranchOptions);
    TrackingPipelineInput branchInput;
    branchInput.context = context;
    branchInput.frame = &branchFrame0.frame;
    auto promotedBranch0 = promotedBranchPipeline.process(branchInput);
    assert(promotedBranch0);
    assert(promotedBranch0.value.decision.type == TrackingDecisionType::Accepted);
    assert(promotedBranchPrior.acceptedFrameIds.size() == 1);
    assert(promotedBranchPrior.acceptedFrameIds.back() ==
           branchFrame0.frame.frameId());
    branchInput.frame = &branchFrame1.frame;
    auto promotedBranch1 = promotedBranchPipeline.process(branchInput);
    assert(promotedBranch1);
    assert(promotedBranch1.value.decision.type == TrackingDecisionType::Accepted);
    const TrackingFrameSummary& promotedBranchStartSummary =
        promotedBranchMetrics.frameSummaries().back();
    assert(promotedBranchStartSummary.finalAttemptKind == 2);
    assert(promotedBranchStartSummary.statePromotionDeferred);
    assert(!promotedBranchStartSummary.pendingRecoveryActiveAtFrameStart);
    assert(!promotedBranchStartSummary.pendingRecoveryWasContiguous);
    assert(promotedBranchStartSummary.pendingRecoveryFrameId ==
           branchFrame1.frame.frameId());
    assert(promotedBranchStartSummary.currentFrameStartsPendingRecovery);
    assert(!promotedBranchStartSummary.currentFrameConfirmsPendingRecovery);
    assert(!promotedBranchPublisher.records().back().committed);
    assert(promotedBranchPrior.acceptedFrameIds.size() == 1);
    branchInput.frame = &branchFrame2.frame;
    auto promotedBranch2 = promotedBranchPipeline.process(branchInput);
    assert(promotedBranch2);
    assert(promotedBranch2.value.decision.type == TrackingDecisionType::Accepted);
    const TrackingFrameSummary& promotedBranchConfirmSummary =
        promotedBranchMetrics.frameSummaries().back();
    assert(promotedBranchConfirmSummary.finalAttemptKind == 5);
    assert(!promotedBranchConfirmSummary.statePromotionDeferred);
    assert(promotedBranchConfirmSummary.pendingRecoveryActiveAtFrameStart);
    assert(promotedBranchConfirmSummary.pendingRecoveryWasContiguous);
    assert(promotedBranchConfirmSummary.pendingRecoveryFrameId ==
           branchFrame1.frame.frameId());
    assert(!promotedBranchConfirmSummary.currentFrameStartsPendingRecovery);
    assert(promotedBranchConfirmSummary.currentFrameConfirmsPendingRecovery);
    assert(promotedBranchPublisher.records().back().committed);
    assert(promotedBranchPipeline.runtimeSummary()
               .pendingRecoveryConfirmationPrioritizedCount > 0);
    assert(promotedBranchPipeline.runtimeSummary()
               .pendingRecoveryConfirmationShortCircuitCount > 0);
    assert(promotedBranchPipeline.runtimeSummary()
               .pendingRecoveryConfirmationFallbackToPrimaryCount == 0);
    assert(promotedBranchPrior.acceptedFrameIds.size() == 3);
    assert(promotedBranchPrior.acceptedFrameIds[1] ==
           branchFrame1.frame.frameId());
    assert(promotedBranchPrior.acceptedFrameIds[2] ==
           branchFrame2.frame.frameId());
    assert(std::any_of(promotedBranchReference.requests.begin(),
                       promotedBranchReference.requests.end(),
                       [&](const ReferenceRequest& request) {
                           return request.frameId == branchFrame2.frame.frameId() &&
                                  request.lastAcceptedFrameId ==
                                      branchFrame1.frame.frameId();
                       }));
    branchInput.frame = &branchFrame3.frame;
    auto promotedBranch3 = promotedBranchPipeline.process(branchInput);
    assert(promotedBranch3);
    assert(promotedBranch3.value.decision.type == TrackingDecisionType::Accepted);
    assert(std::any_of(promotedBranchReference.requests.begin(),
                       promotedBranchReference.requests.end(),
                       [&](const ReferenceRequest& request) {
                           return request.frameId == branchFrame3.frame.frameId() &&
                                  request.lastAcceptedFrameId ==
                                      branchFrame2.frame.frameId();
                       }));
    assert(promotedBranchHistory.size() == 4);

    SourceEchoReferenceProvider rejectedBranchReference;
    AcceptingMotionPriorEstimator rejectedBranchPrior;
    RecoveryBranchLifecycleFineAligner rejectedBranchAligner;
    rejectedBranchAligner.provisionalFrameId = branchFrame1.frame.frameId();
    RecoveryBranchLifecyclePoseValidator rejectedBranchValidator;
    rejectedBranchValidator.provisionalFrameId = branchFrame1.frame.frameId();
    rejectedBranchValidator.rejectProvisionalConfirmation = true;
    InMemoryFrameHistory rejectedBranchHistory;
    HistoryStateCommitStage rejectedBranchCommit(rejectedBranchHistory);
    CollectingTrackingMetricsSink rejectedBranchMetrics;
    CollectingResultPublisher rejectedBranchPublisher;
    OptimizationScheduler rejectedBranchScheduler;
    BasicTrackingPipeline rejectedBranchPipeline(
        acceptingPreprocess,
        acceptingQuality,
        rejectedBranchReference,
        rejectingCoarseAligner,
        rejectedBranchPrior,
        raycastParticleRetryInitializer,
        rejectedBranchAligner,
        rejectedBranchValidator,
        acceptingReloc,
        rejectedBranchCommit,
        rejectedBranchMetrics,
        rejectedBranchPublisher,
        rejectedBranchScheduler,
        nullptr,
        recoveryBranchOptions);
    branchInput.frame = &branchFrame0.frame;
    auto rejectedBranch0 = rejectedBranchPipeline.process(branchInput);
    assert(rejectedBranch0);
    branchInput.frame = &branchFrame1.frame;
    auto rejectedBranch1 = rejectedBranchPipeline.process(branchInput);
    assert(rejectedBranch1);
    assert(rejectedBranchMetrics.frameSummaries().back().finalAttemptKind == 2);
    assert(rejectedBranchPrior.acceptedFrameIds.size() == 1);
    branchInput.frame = &branchFrame2.frame;
    auto rejectedBranch2 = rejectedBranchPipeline.process(branchInput);
    assert(rejectedBranch2);
    assert(rejectedBranch2.value.decision.type == TrackingDecisionType::Accepted);
    assert(rejectedBranchMetrics.frameSummaries().back().finalAttemptKind == 0);
    assert(rejectedBranchPipeline.runtimeSummary()
               .pendingRecoveryConfirmationPrioritizedCount > 0);
    assert(rejectedBranchPipeline.runtimeSummary()
               .pendingRecoveryConfirmationFallbackToPrimaryCount > 0);
    assert(rejectedBranchPrior.acceptedFrameIds.size() == 2);
    assert(rejectedBranchPrior.acceptedFrameIds.back() ==
           branchFrame2.frame.frameId());
    branchInput.frame = &branchFrame3.frame;
    auto rejectedBranch3 = rejectedBranchPipeline.process(branchInput);
    assert(rejectedBranch3);
    assert(rejectedBranch3.value.decision.type == TrackingDecisionType::Accepted);
    assert(rejectedBranchHistory.size() == 4);
    assert(std::any_of(rejectedBranchReference.requests.begin(),
                       rejectedBranchReference.requests.end(),
                       [&](const ReferenceRequest& request) {
                           return request.frameId == branchFrame3.frame.frameId() &&
                                  request.lastAcceptedFrameId ==
                                       branchFrame2.frame.frameId();
                       }));

    SourceEchoReferenceProvider lostLightweightReference;
    AcceptingMotionPriorEstimator lostLightweightPrior;
    RecoveryBranchLifecycleFineAligner lostLightweightAligner;
    FirstFrameAcceptingThenRecoverableRejectingPoseValidator
        lostLightweightValidator;
    InMemoryFrameHistory lostLightweightHistory;
    HistoryStateCommitStage lostLightweightCommit(lostLightweightHistory);
    CollectingTrackingMetricsSink lostLightweightMetrics;
    CollectingResultPublisher lostLightweightPublisher;
    OptimizationScheduler lostLightweightScheduler;
    BasicTrackingPipelineOptions lostLightweightOptions = recoveryBranchOptions;
    lostLightweightOptions.useLostRecoveryLightweightReacquisition = true;
    lostLightweightOptions.lostRecoveryLightweightReacquisitionStride = 3;
    lostLightweightOptions.lostRecoveryLightweightReacquisitionMinDeferredFrames = 0;
    BasicTrackingPipeline lostLightweightPipeline(
        acceptingPreprocess,
        acceptingQuality,
        lostLightweightReference,
        rejectingCoarseAligner,
        lostLightweightPrior,
        raycastParticleRetryInitializer,
        lostLightweightAligner,
        lostLightweightValidator,
        acceptingReloc,
        lostLightweightCommit,
        lostLightweightMetrics,
        lostLightweightPublisher,
        lostLightweightScheduler,
        nullptr,
        lostLightweightOptions);
    branchInput.frame = &branchFrame0.frame;
    auto lostLightweight0 = lostLightweightPipeline.process(branchInput);
    assert(lostLightweight0);
    assert(lostLightweight0.value.decision.type == TrackingDecisionType::Accepted);
    branchInput.frame = &branchFrame1.frame;
    auto lostLightweight1 = lostLightweightPipeline.process(branchInput);
    assert(lostLightweight1);
    assert(lostLightweight1.value.decision.type ==
           TrackingDecisionType::RejectedRecoverable);
    branchInput.frame = &branchFrame2.frame;
    auto lostLightweight2 = lostLightweightPipeline.process(branchInput);
    assert(lostLightweight2);
    assert(lostLightweight2.value.decision.type ==
           TrackingDecisionType::RejectedRecoverable);
    branchInput.frame = &branchFrame3.frame;
    auto lostLightweight3 = lostLightweightPipeline.process(branchInput);
    assert(lostLightweight3);
    assert(lostLightweight3.value.decision.type ==
           TrackingDecisionType::RejectedRecoverable);
    branchInput.frame = &branchFrame4.frame;
    auto lostLightweight4 = lostLightweightPipeline.process(branchInput);
    assert(lostLightweight4);
    assert(lostLightweight4.value.decision.type ==
           TrackingDecisionType::RejectedRecoverable);
    const auto priorCallsBeforeSkip =
        lostLightweightPrior.forceParticleRequests.size();
    const auto referenceCallsBeforeSkip =
        lostLightweightReference.requests.size();
    const auto fineCallsBeforeSkip = lostLightweightAligner.requests.size();
    branchInput.frame = &branchFrame5.frame;
    auto lostLightweight5 = lostLightweightPipeline.process(branchInput);
    assert(lostLightweight5);
    assert(lostLightweight5.value.decision.type ==
           TrackingDecisionType::RejectedRecoverable);
    assert(lostLightweightPipeline.runtimeSummary()
               .lostRecoveryLightweightSkippedCount == 1);
    assert(lostLightweightPipeline.runtimeSummary()
               .lostRecoveryLightweightReacquisitionAllowedCount == 1);
    assert(lostLightweightPrior.forceParticleRequests.size() ==
           priorCallsBeforeSkip);
    assert(lostLightweightReference.requests.size() ==
           referenceCallsBeforeSkip);
    assert(lostLightweightAligner.requests.size() == fineCallsBeforeSkip);
    assert(lostLightweightMetrics.frameSummaries().back().priorSource ==
           MotionPriorSource::None);
    assert(lostLightweightMetrics.frameSummaries().back().referenceSource ==
           ReferenceSource::None);
    assert(lostLightweightMetrics.frameSummaries().back().decisionReason ==
           TrackingRiskReason::ReferenceInsufficient);
    assert(lostLightweightHistory.size() == 1);
    branchInput.frame = &branchFrame6.frame;
    auto lostLightweight6 = lostLightweightPipeline.process(branchInput);
    assert(lostLightweight6);
    assert(lostLightweight6.value.decision.type ==
           TrackingDecisionType::RejectedRecoverable);
    branchInput.frame = &branchFrame7.frame;
    auto lostLightweight7 = lostLightweightPipeline.process(branchInput);
    assert(lostLightweight7);
    assert(lostLightweight7.value.decision.type ==
           TrackingDecisionType::RejectedRecoverable);
    assert(!lostLightweightAligner.requests.empty());
    assert(std::any_of(lostLightweightAligner.requests.begin(),
                       lostLightweightAligner.requests.end(),
                       [](const AlignmentRequest& request) {
                           return request.skipLegacyIcpReferenceAlignment;
                       }));
    assert(lostLightweightPipeline.runtimeSummary()
               .lostRecoveryLightweightLegacyIcpSkippedCount > 0);
    assert(lostLightweightPipeline.runtimeSummary()
               .lostRecoveryEscalationDeferredCount > 0);
    assert(std::any_of(
        lostLightweightMetrics.frameSummaries().begin(),
        lostLightweightMetrics.frameSummaries().end(),
        [](const TrackingFrameSummary& summary) {
            return summary.recoveryNoWorkReason == static_cast<int>(
                       RecoveryNoWorkReason::LostRecoveryEscalationDeferred);
        }));
    assert(std::any_of(lostLightweightAligner.requests.begin(),
                       lostLightweightAligner.requests.end(),
                       [&](const AlignmentRequest& request) {
                           return request.frameId >=
                                      branchFrame7.frame.frameId() &&
                                  !request.skipLegacyIcpReferenceAlignment;
                       }));

    TestOrderedSurfaceFrame referenceConsistentAcceptedFrame;
    TestOrderedSurfaceFrame referenceConsistentCurrentFrame;
    buildShiftedLkSurfaceFrame(referenceConsistentAcceptedFrame,
                               1200,
                               32,
                               32,
                               0,
                               Eigen::Vector3f::Zero());
    buildShiftedLkSurfaceFrame(referenceConsistentCurrentFrame,
                               1210,
                               32,
                               32,
                               0,
                               Eigen::Vector3f::Zero());
    SourceEchoReferenceProvider referenceConsistentProvider;
    ReferenceConsistentCoarseAligner referenceConsistentCoarse;
    HighestConfidencePoseInitializer referenceConsistentInitializer;
    ReferenceConsistentFineAligner referenceConsistentAligner;
    ReferenceConsistentPoseValidator referenceConsistentValidator;
    AcceptingMotionPriorEstimator referenceConsistentPrior;
    AttemptExecutor referenceConsistentExecutor(referenceConsistentProvider,
                                                referenceConsistentCoarse,
                                                referenceConsistentInitializer,
                                                referenceConsistentAligner,
                                                referenceConsistentValidator);
    AttemptPlanner referenceConsistentPlanner;
    CandidateSelector referenceConsistentSelector;
    TrackingReferenceRequestFactory referenceConsistentFactory;
    RecoveryAttemptWorkflow referenceConsistentWorkflow(
        referenceConsistentPlanner,
        referenceConsistentExecutor,
        referenceConsistentSelector,
        referenceConsistentPrior,
        referenceConsistentFactory);

    TrackingPoseAttempt lowNativeInitialAttempt;
    lowNativeInitialAttempt.referenceResult =
        TrackingResult<ReferenceResult>::success(ReferenceResult{});
    lowNativeInitialAttempt.referenceResult.value.frameId =
        referenceConsistentAcceptedFrame.frame.frameId();
    lowNativeInitialAttempt.referenceResult.value.source =
        ReferenceSource::TsdfRaycast;
    lowNativeInitialAttempt.referenceResult.value.quality.validCount = 4745;
    lowNativeInitialAttempt.referenceResult.value.quality.sourceValidCount =
        169600;
    lowNativeInitialAttempt.referenceResult.value.orderedReferenceFrame =
        &referenceConsistentAcceptedFrame.frame;
    lowNativeInitialAttempt.referenceResult.value.orderedReferencePoseValid =
        true;
    lowNativeInitialAttempt.alignmentResult =
        TrackingResult<AlignmentResult>::failure(
            TrackingStatusCode::ComputeFailed,
            "test",
            "low native fixed reference");
    lowNativeInitialAttempt.alignmentResult.value.legacyIcpAttempted = true;
    lowNativeInitialAttempt.alignmentResult.value.legacyIcpFailed = true;
    lowNativeInitialAttempt.alignmentResult.value.legacyIcpFixedValidCount =
        4745;
    lowNativeInitialAttempt.validationResult =
        TrackingResult<TrackingDecision>::failure(
            TrackingStatusCode::ComputeFailed,
            "test",
            "initial attempt rejected");
    lowNativeInitialAttempt.validationResult.value.type =
        TrackingDecisionType::RejectedRecoverable;
    lowNativeInitialAttempt.validationReachedRecoverableDecision = true;

    TrackingAcceptedState referenceConsistentAccepted;
    referenceConsistentAccepted.frameId =
        referenceConsistentAcceptedFrame.frame.frameId();
    referenceConsistentAccepted.poseValid = true;
    referenceConsistentAccepted.frame =
        referenceConsistentAcceptedFrame.frame;
    TrackingReferenceRequestContext referenceConsistentRequestContext;
    referenceConsistentRequestContext.frameId =
        referenceConsistentCurrentFrame.frame.frameId();
    referenceConsistentRequestContext.frame =
        &referenceConsistentCurrentFrame.frame;
    referenceConsistentRequestContext.accepted = referenceConsistentAccepted;
    MotionPriorCandidateSet referenceConsistentPriors;
    FrameQuality referenceConsistentQuality = acceptingQuality.evaluate({}).value;
    BasicTrackingPipelineOptions referenceConsistentOptions;
    referenceConsistentOptions.retryRecoverableWithLegacyIcpReference = true;
    referenceConsistentOptions.retryRecoverableWithParticlePrior = false;
    referenceConsistentOptions.legacyIcpFailureRelocMinValidPoints = 10000U;
    BasicTrackingPipelineRuntimeSummary referenceConsistentSummary;
    TrackingPipelineResult referenceConsistentPipelineResult;
    TrackingStatusCode referenceConsistentFirstFailure = TrackingStatusCode::Ok;
    RecoveryAttemptWorkflowContext referenceConsistentContext{
        referenceConsistentCurrentFrame.frame.frameId(),
        &referenceConsistentCurrentFrame.frame,
        referenceConsistentPriors,
        referenceConsistentAccepted,
        nullptr,
        false,
        0,
        referenceConsistentQuality,
        referenceConsistentRequestContext,
        false,
        true,
        referenceConsistentOptions,
        referenceConsistentSummary,
        referenceConsistentPipelineResult,
        referenceConsistentFirstFailure};
    const RecoveryAttemptWorkflowOutcome referenceConsistentOutcome =
        referenceConsistentWorkflow.execute(std::move(lowNativeInitialAttempt),
                                            referenceConsistentContext);
    assert(referenceConsistentOutcome.selectedAttempt.validationResult.value.type ==
           TrackingDecisionType::RejectedRecoverable);
    assert(referenceConsistentOutcome.selectedAttempt.referenceResult.value.source ==
           ReferenceSource::TsdfRaycast);
    assert(referenceConsistentOutcome.telemetry
               .acceptedFrameReferenceRescueEligible);
    assert(referenceConsistentCoarse.requests.size() == 1U);
    assert(referenceConsistentCoarse.requests.back().reference.source ==
           ReferenceSource::TsdfRaycast);
    assert(referenceConsistentAligner.requests.size() == 1U);
    assert(referenceConsistentAligner.requests.back().reference.source ==
           ReferenceSource::TsdfRaycast);

    TestOrderedSurfaceFrame deferredRescueFrame0;
    TestOrderedSurfaceFrame deferredRescueFrame1;
    TestOrderedSurfaceFrame deferredRescueFrame2;
    buildShiftedLkSurfaceFrame(deferredRescueFrame0,
                               1300,
                               32,
                               32,
                               0,
                               Eigen::Vector3f::Zero());
    buildShiftedLkSurfaceFrame(deferredRescueFrame1,
                               1302,
                               32,
                               32,
                               0,
                               Eigen::Vector3f::Zero());
    buildShiftedLkSurfaceFrame(deferredRescueFrame2,
                               1303,
                               32,
                               32,
                               0,
                               Eigen::Vector3f::Zero());
    SourceEchoReferenceProvider deferredRescueReference;
    ReferenceConsistentCoarseAligner deferredRescueCoarse;
    HighestConfidencePoseInitializer deferredRescueInitializer;
    ReferenceConsistentFineAligner deferredRescueAligner;
    ReferenceConsistentPoseValidator deferredRescueValidator;
    AcceptingMotionPriorEstimator deferredRescuePrior;
    InMemoryFrameHistory deferredRescueHistory;
    HistoryStateCommitStage deferredRescueCommit(deferredRescueHistory);
    CollectingTrackingMetricsSink deferredRescueMetrics;
    CollectingResultPublisher deferredRescuePublisher;
    OptimizationScheduler deferredRescueScheduler;
    BasicTrackingPipelineOptions deferredRescueOptions;
    deferredRescueOptions.preferTsdfRaycastReference = true;
    deferredRescueOptions.retryRecoverableWithParticlePrior = false;
    deferredRescueOptions.legacyIcpFailureRelocThreshold = 0;
    deferredRescueOptions.legacyIcpFailureRelocMinValidPoints = 10000U;
    BasicTrackingPipeline deferredRescuePipeline(acceptingPreprocess,
                                                 acceptingQuality,
                                                 deferredRescueReference,
                                                 deferredRescueCoarse,
                                                 deferredRescuePrior,
                                                 deferredRescueInitializer,
                                                 deferredRescueAligner,
                                                 deferredRescueValidator,
                                                 acceptingReloc,
                                                 deferredRescueCommit,
                                                 deferredRescueMetrics,
                                                 deferredRescuePublisher,
                                                 deferredRescueScheduler,
                                                 nullptr,
                                                 deferredRescueOptions);
    TrackingPipelineInput deferredRescueInput;
    deferredRescueInput.context = context;
    deferredRescueInput.frame = &deferredRescueFrame0.frame;
    auto deferredRescue0 = deferredRescuePipeline.process(deferredRescueInput);
    assert(deferredRescue0);
    assert(deferredRescue0.value.decision.type ==
           TrackingDecisionType::Accepted);
    deferredRescueInput.frame = &deferredRescueFrame1.frame;
    auto deferredRescue1 = deferredRescuePipeline.process(deferredRescueInput);
    assert(deferredRescue1);
    assert(deferredRescue1.value.decision.type ==
           TrackingDecisionType::RejectedRecoverable);
    assert(deferredRescuePipeline.runtimeSummary()
               .lostRecoveryEscalationAllowedCount == 1);
    deferredRescueInput.frame = &deferredRescueFrame2.frame;
    auto deferredRescue2 = deferredRescuePipeline.process(deferredRescueInput);
    assert(deferredRescue2);
    assert(deferredRescue2.value.decision.type ==
           TrackingDecisionType::RejectedRecoverable);
    const TrackingFrameSummary& deferredRescueSummary =
        deferredRescueMetrics.frameSummaries().back();
    assert(deferredRescueSummary.finalAttemptKind ==
           attempt_kind::kPrimaryReference);
    assert(deferredRescueSummary.referenceSource == ReferenceSource::TsdfRaycast);
    assert(!deferredRescueSummary.recoveryWorkAvailable);
    assert(deferredRescueSummary.recoveryNoWorkReason ==
           static_cast<int>(RecoveryNoWorkReason::LostRecoveryEscalationDeferred));
    assert(deferredRescueSummary.acceptedFrameReferenceRescueEligible);
    assert(deferredRescueSummary
               .acceptedFrameReferenceRescueAcceptedFrameAvailable);
    assert(deferredRescuePipeline.runtimeSummary()
               .lostRecoveryEscalationDeferredCount == 1);
    assert(std::none_of(deferredRescueAligner.requests.begin(),
                        deferredRescueAligner.requests.end(),
                        [](const AlignmentRequest& request) {
                            return request.reference.source ==
                                   ReferenceSource::Cached;
                        }));

    SourceEchoReferenceProvider continuityReference;
    ConstantVelocityMotionPriorEstimator continuityPrior;
    ContinuityAwareFineAligner continuityAligner;
    continuityAligner.divergentFrameId = 906;
    continuityAligner.fitDominantFrameId = 907;
    AcceptingPoseValidator continuityValidator;
    InMemoryFrameHistory continuityHistory;
    HistoryStateCommitStage continuityCommit(continuityHistory);
    CollectingTrackingMetricsSink continuityMetrics;
    CollectingResultPublisher continuityPublisher;
    OptimizationScheduler continuityScheduler;
    BasicTrackingPipelineOptions continuityOptions;
    continuityOptions.retryRecoverableWithTsdfRaycastReference = true;
    continuityOptions.arbitrateAcceptedUngroundedReference = true;
    BasicTrackingPipeline continuityPipeline(acceptingPreprocess,
                                             acceptingQuality,
                                             continuityReference,
                                             rejectingCoarseAligner,
                                             continuityPrior,
                                             acceptingInitializer,
                                             continuityAligner,
                                             continuityValidator,
                                             acceptingReloc,
                                             continuityCommit,
                                             continuityMetrics,
                                             continuityPublisher,
                                             continuityScheduler,
                                             nullptr,
                                             continuityOptions);
    TestOrderedSurfaceFrame continuityFrame0;
    TestOrderedSurfaceFrame continuityFrame1;
    TestOrderedSurfaceFrame continuityFrame2;
    buildShiftedLkSurfaceFrame(continuityFrame0,
                               905,
                               16,
                               16,
                               0,
                               Eigen::Vector3f::Zero());
    buildShiftedLkSurfaceFrame(continuityFrame1,
                               906,
                               16,
                               16,
                               0,
                               Eigen::Vector3f::Zero());
    buildShiftedLkSurfaceFrame(continuityFrame2,
                               907,
                               16,
                               16,
                               0,
                               Eigen::Vector3f::Zero());
    TrackingPipelineInput continuityInput;
    continuityInput.context = context;
    continuityInput.frame = &continuityFrame0.frame;
    auto continuityFirst = continuityPipeline.process(continuityInput);
    assert(continuityFirst);
    assert(continuityHistory.size() == 1);
    continuityInput.frame = &continuityFrame1.frame;
    auto continuitySecond = continuityPipeline.process(continuityInput);
    assert(continuitySecond);
    assert(continuitySecond.value.decision.type == TrackingDecisionType::Accepted);
    assert(std::abs(continuitySecond.value.decision.pose(0, 3) - 1.0F) < 0.001F);
    assert(continuityMetrics.frameSummaries().back().referenceSource ==
           ReferenceSource::TsdfRaycast);
    assert(continuityMetrics.frameSummaries().back().tsdfRetryAttempted);
    assert(continuityMetrics.frameSummaries().back().tsdfRetryAccepted);
    assert(continuityMetrics.frameSummaries().back().finalAttemptKind == 1);
    continuityInput.frame = &continuityFrame2.frame;
    auto continuityThird = continuityPipeline.process(continuityInput);
    assert(continuityThird);
    assert(continuityThird.value.decision.type == TrackingDecisionType::Accepted);
    assert(std::abs(continuityThird.value.decision.pose(0, 3) - 30.0F) < 0.001F);
    assert(continuityMetrics.frameSummaries().back().referenceSource ==
           ReferenceSource::TsdfRaycast);
    assert(continuityMetrics.frameSummaries().back().tsdfRetryAttempted);
    assert(continuityMetrics.frameSummaries().back().tsdfRetryAccepted);
}

} // namespace aidite::slam::tracking_v3::tests
