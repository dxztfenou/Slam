#include "TrackingV3RejectingComponents.h"
#include "TrackingV3PipelineBehaviorContract.h"

#include "TrackingV3/Align/FineAligner.h"
#include "TrackingV3/Backend/ComputeBackend.h"
#include "TrackingV3/Coarse/CoarseAligner.h"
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

#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>
#include <cmath>
#include <cstddef>
#include <memory>
#include <vector>

using namespace aidite::slam::tracking_v3;

namespace aidite::slam::tracking_v3::tests {
namespace {
bool hasStageStatus(const std::vector<TrackingPipelineStageStatus>& statuses,
                    TrackingPipelineStage stage,
                    TrackingStatusCode status)
{
    for (const auto& entry : statuses) {
        if (entry.stage == stage && entry.status == status) {
            return true;
        }
    }
    return false;
}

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

class AcceptingReferenceProvider final : public ReferenceProvider {
public:
    TrackingResult<ReferenceResult> buildReference(const ReferenceRequest& request) override
    {
        requests.push_back(request);
        if (failTsdfRaycast && request.source == ReferenceSource::TsdfRaycast) {
            return TrackingResult<ReferenceResult>::failure(
                TrackingStatusCode::ComputeFailed,
                "AcceptingReferenceProvider",
                "injected TSDF reference failure");
        }
        ReferenceResult result;
        result.frameId = request.frameId;
        result.source = ReferenceSource::TsdfRaycast;
        result.quality.validCount = 128;
        result.quality.overlap = 0.82;
        result.supportsLargeUpdateRecovery = supportsLargeUpdateRecovery;
        return TrackingResult<ReferenceResult>::success(result);
    }

    std::vector<ReferenceRequest> requests;
    bool supportsLargeUpdateRecovery = false;
    bool failTsdfRaycast = false;
};

class OrderedRaycastReferenceProvider final : public ReferenceProvider {
public:
    TrackingResult<ReferenceResult> buildReference(const ReferenceRequest& request) override
    {
        requests.push_back(request);
        ReferenceResult result;
        result.frameId = request.frameId;
        result.source = ReferenceSource::TsdfRaycast;
        result.quality.validCount = validCount;
        result.quality.sourceValidCount = sourceValidCount;
        result.quality.overlap = overlap;
        result.orderedReferenceFrame = orderedFrame;
        result.orderedReferencePose = Eigen::Matrix4f::Identity();
        result.orderedReferencePoseValid = orderedFrame != nullptr;
        return TrackingResult<ReferenceResult>::success(result);
    }

    const SurfaceFrame* orderedFrame = nullptr;
    int validCount = 128;
    int sourceValidCount = 0;
    double overlap = 0.82;
    std::vector<ReferenceRequest> requests;
};

class CapturingAcceptedFrameReferenceProvider final : public ReferenceProvider {
public:
    TrackingResult<ReferenceResult> buildReference(const ReferenceRequest& request) override
    {
        requests.push_back(request);
        capturedLastAcceptedFrameIds.push_back(
            request.lastAcceptedFrame != nullptr
                ? request.lastAcceptedFrame->frameId()
                : -1);
        const float* positionValues = nullptr;
        if (request.lastAcceptedFrame != nullptr) {
            const auto positions =
                request.lastAcceptedFrame->storage().tensor(SurfaceAttributeKey::Positions);
            if (positions && positions.value != nullptr &&
                positions.value->data() != nullptr) {
                positionValues = static_cast<const float*>(positions.value->data());
            }
        }
        capturedLastAcceptedPositionPointers.push_back(positionValues);
        capturedLastAcceptedPositionX.push_back(
            positionValues != nullptr ? positionValues[0] : 0.0F);

        ReferenceResult result;
        result.frameId = request.frameId;
        result.source = ReferenceSource::TsdfRaycast;
        result.quality.validCount = 128;
        result.quality.overlap = 0.82;
        return TrackingResult<ReferenceResult>::success(result);
    }

    std::vector<ReferenceRequest> requests;
    std::vector<int> capturedLastAcceptedFrameIds;
    std::vector<const float*> capturedLastAcceptedPositionPointers;
    std::vector<float> capturedLastAcceptedPositionX;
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

class QualityRejectedFallbackReferenceProvider final : public ReferenceProvider {
public:
    TrackingResult<ReferenceResult> buildReference(const ReferenceRequest& request) override
    {
        requests.push_back(request);
        ReferenceResult result;
        result.frameId = request.frameId;
        result.source = ReferenceSource::ProjectiveMapAssociation;
        result.quality.validCount = 128;
        result.quality.overlap = 0.82;
        result.provenance.requestedSource = request.source;
        result.provenance.selectionKind = ReferenceSelectionKind::Fallback;
        result.provenance.qualityRejected = true;
        return TrackingResult<ReferenceResult>::success(result);
    }

    std::vector<ReferenceRequest> requests;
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

class ParticleAndCvMotionPriorEstimator final : public MotionPriorEstimator {
public:
    TrackingResult<MotionPriorCandidateSet> estimate(
        const MotionPriorRequest& request) override
    {
        forceParticleRequests.push_back(request.forceParticleFallback);
        MotionPriorCandidate particle;
        particle.source = MotionPriorSource::ParticleFallback;
        particle.pose = Eigen::Matrix4f::Identity();
        particle.pose(0, 3) = 4.0F;
        particle.poseValid = true;
        particle.confidence = 0.90;
        particle.roughResidual = 0.04;
        particle.overlap = 0.70;
        particle.correspondenceCount = 2000;

        if (request.forceParticleFallback) {
            return TrackingResult<MotionPriorCandidateSet>::success({particle});
        }

        MotionPriorCandidate constantVelocity;
        constantVelocity.source = MotionPriorSource::ConstantVelocity;
        constantVelocity.pose = Eigen::Matrix4f::Identity();
        constantVelocity.pose(0, 3) = 1.0F;
        constantVelocity.poseValid = true;
        constantVelocity.confidence = 0.80;
        constantVelocity.roughResidual = 0.01;
        constantVelocity.overlap = 0.90;
        constantVelocity.correspondenceCount = 4000;
        return TrackingResult<MotionPriorCandidateSet>::success(
            {particle, constantVelocity});
    }

    std::vector<bool> forceParticleRequests;
};

class TrackingOnlyCandidateMotionPriorEstimator final
    : public MotionPriorEstimator {
public:
    TrackingResult<MotionPriorCandidateSet> estimate(
        const MotionPriorRequest& request) override
    {
        forceParticleRequests.push_back(request.forceParticleFallback);

        MotionPriorCandidate primary;
        primary.source = MotionPriorSource::ConstantVelocity;
        primary.pose = Eigen::Matrix4f::Identity();
        primary.pose(0, 3) = primaryPoseX;
        primary.poseValid = true;
        primary.confidence = 0.90;
        primary.roughResidual = 0.01;
        primary.overlap = 0.90;
        primary.correspondenceCount = 4096;

        if (request.forceParticleFallback || !includeTrackingOnlyCandidate) {
            return TrackingResult<MotionPriorCandidateSet>::success({primary});
        }

        MotionPriorCandidate trackingOnly;
        trackingOnly.source = MotionPriorSource::Lk;
        trackingOnly.pose = Eigen::Matrix4f::Identity();
        trackingOnly.pose(0, 3) = trackingOnlyPoseX;
        trackingOnly.poseValid = true;
        trackingOnly.confidence = 0.80;
        trackingOnly.roughResidual = 0.02;
        trackingOnly.overlap = 0.85;
        trackingOnly.correspondenceCount = 2048;
        trackingOnly.trackingOnlyChain = true;

        return TrackingResult<MotionPriorCandidateSet>::success(
            {primary, trackingOnly});
    }

    std::vector<bool> forceParticleRequests;
    bool includeTrackingOnlyCandidate = true;
    float primaryPoseX = 1.0F;
    float trackingOnlyPoseX = 6.0F;
};

class StaticCoarseAligner final : public CoarseAligner {
public:
    TrackingResult<CoarseAlignmentResult> align(
        const CoarseAlignmentRequest& request) override
    {
        requests.push_back(request);
        if (requireLastAcceptedPose && !request.lastAcceptedPoseValid) {
            CoarseAlignmentResult result;
            result.frameId = request.frameId;
            result.status = TrackingStatusCode::NotImplemented;
            auto failure = TrackingResult<CoarseAlignmentResult>::failure(
                TrackingStatusCode::NotImplemented,
                "StaticCoarseAligner",
                "waiting for accepted tracking context");
            failure.value = result;
            return failure;
        }
        CoarseAlignmentResult result;
        result.frameId = request.frameId;
        result.status = TrackingStatusCode::Ok;
        result.source = CoarseAlignmentSource::ReferenceParticle;
        result.attempted = true;
        result.pose = Eigen::Matrix4f::Identity();
        result.pose(0, 3) = poseX;
        result.poseValid = true;
        result.confidence = confidence;
        result.roughResidual = roughResidual;
        result.correspondenceCount = correspondenceCount;
        result.referenceSource = request.reference.source;
        result.referenceFrameId = request.reference.frameId;
        return TrackingResult<CoarseAlignmentResult>::success(result);
    }

    std::vector<CoarseAlignmentRequest> requests;
    float poseX = 8.5F;
    double confidence = 0.95;
    double roughResidual = 0.02;
    int correspondenceCount = 2048;
    bool requireLastAcceptedPose = false;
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

class AcceptingFineAligner final : public FineAligner {
public:
    TrackingResult<AlignmentResult> align(const AlignmentRequest& request) override
    {
        requests.push_back(request);
        AlignmentResult result;
        result.frameId = request.frameId;
        result.status = TrackingStatusCode::Ok;
        result.pose = request.initialPose;
        result.poseValid = request.initialPoseValid;
        result.residual = 0.12;
        result.overlap = 0.82;
        result.correspondenceCount = 128;
        result.iterationCount = 4;
        result.stable = true;
        return TrackingResult<AlignmentResult>::success(result);
    }

    std::vector<AlignmentRequest> requests;
};

class LocalBasinValidationFineAligner final : public FineAligner {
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
        result.orderedReferenceIcpAttempted =
            request.referenceSource == ReferenceSource::TsdfRaycast;
        result.orderedReferenceIcpUsed = result.orderedReferenceIcpAttempted;
        result.orderedReferenceIcpCandidateValid =
            result.orderedReferenceIcpAttempted;
        result.orderedReferenceIcpCandidateOverlap = 0.75;
        result.orderedReferenceIcpInitialStepTranslationMm = 1.0;
        result.orderedReferenceIcpInitialStepRotationRad = 0.01;

        if (request.initialFromCoarseAlignment) {
            result.residual = 0.01;
            result.overlap = 0.95;
            result.correspondenceCount = 4096;
            result.orderedReferenceIcpCandidateResidual = result.residual;
            result.orderedReferenceIcpCandidateCorrespondenceCount =
                result.correspondenceCount;
            result.poseUpdateTranslationMm = 0.25;
            result.poseUpdateRotationRad = 0.002;
            result.orderedReferenceIcpPoseUpdateTranslationMm =
                result.poseUpdateTranslationMm;
            result.orderedReferenceIcpPoseUpdateRotationRad =
                result.poseUpdateRotationRad;
        } else {
            result.pose(0, 3) = request.initialPose(0, 3) + 0.5F;
            result.residual = 0.08;
            result.overlap = 0.70;
            result.correspondenceCount = 800;
            result.orderedReferenceIcpCandidateResidual = result.residual;
            result.orderedReferenceIcpCandidateCorrespondenceCount =
                result.correspondenceCount;
            result.poseUpdateTranslationMm = 2.0;
            result.poseUpdateRotationRad = 0.02;
            result.orderedReferenceIcpPoseUpdateTranslationMm =
                result.poseUpdateTranslationMm;
            result.orderedReferenceIcpPoseUpdateRotationRad =
                result.poseUpdateRotationRad;
        }
        return TrackingResult<AlignmentResult>::success(result);
    }

    std::vector<AlignmentRequest> requests;
};

class LowObservableLegacyIcpFineAligner final : public FineAligner {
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
        result.orderedReferenceIcpAttempted =
            request.referenceSource == ReferenceSource::TsdfRaycast;
        result.orderedReferenceIcpCandidateValid =
            result.orderedReferenceIcpAttempted;
        result.orderedReferenceIcpCandidateOverlap = 0.84;
        result.legacyIcpAttempted =
            request.referenceSource == ReferenceSource::TsdfRaycast;
        result.legacyIcpUsed = result.legacyIcpAttempted;
        result.legacyIcpCandidateValid = result.legacyIcpAttempted;
        result.legacyIcpStable = result.legacyIcpAttempted;

        if (request.initialFromCoarseAlignment) {
            result.pose(0, 3) = request.initialPose(0, 3);
            result.residual = 0.015;
            result.overlap = 0.70;
            result.correspondenceCount = 8192;
            result.orderedReferenceIcpCandidateResidual = 0.015;
            result.orderedReferenceIcpCandidateCorrespondenceCount = 480;
            result.legacyIcpCandidateResidual = result.residual;
            result.legacyIcpCandidateOverlap = result.overlap;
            result.legacyIcpCandidateCorrespondenceCount =
                result.correspondenceCount;
        } else {
            result.pose(0, 3) = request.initialPose(0, 3) + 1.0F;
            result.residual = 0.045;
            result.overlap = 0.44;
            result.correspondenceCount = 4658;
            result.orderedReferenceIcpCandidateResidual = 0.045;
            result.orderedReferenceIcpCandidateCorrespondenceCount = 190;
            result.legacyIcpCandidateResidual = result.residual;
            result.legacyIcpCandidateOverlap = result.overlap;
            result.legacyIcpCandidateCorrespondenceCount =
                result.correspondenceCount;
        }

        return TrackingResult<AlignmentResult>::success(result);
    }

    std::vector<AlignmentRequest> requests;
};

class LowObservableParticleChallengerFineAligner final : public FineAligner {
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
        result.orderedReferenceIcpAttempted =
            request.referenceSource == ReferenceSource::TsdfRaycast;
        result.orderedReferenceIcpCandidateValid =
            result.orderedReferenceIcpAttempted;
        result.orderedReferenceIcpCandidateOverlap = 0.84;
        result.orderedReferenceIcpCandidateCorrespondenceCount = 190;
        result.legacyIcpAttempted =
            request.referenceSource == ReferenceSource::TsdfRaycast;
        result.legacyIcpUsed = result.legacyIcpAttempted;
        result.legacyIcpCandidateValid = result.legacyIcpAttempted;
        result.legacyIcpStable = result.legacyIcpAttempted;

        if (request.priorSource == MotionPriorSource::ParticleFallback) {
            result.residual = 0.015;
            result.overlap = 0.70;
            result.correspondenceCount = 8192;
        } else {
            result.pose(0, 3) = request.initialPose(0, 3) + 1.0F;
            result.residual = 0.045;
            result.overlap = 0.44;
            result.correspondenceCount = 4658;
        }
        result.legacyIcpCandidateResidual = result.residual;
        result.legacyIcpCandidateOverlap = result.overlap;
        result.legacyIcpCandidateCorrespondenceCount =
            result.correspondenceCount;
        return TrackingResult<AlignmentResult>::success(result);
    }

    std::vector<AlignmentRequest> requests;
};

class LegacyRaycastPriorChoiceFineAligner final : public FineAligner {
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
        if (request.priorSource == MotionPriorSource::ConstantVelocity) {
            result.residual = 0.01;
            result.overlap = 0.90;
            result.correspondenceCount = 4000;
        } else {
            result.residual = 0.05;
            result.overlap = 0.70;
            result.correspondenceCount = 2000;
        }
        return TrackingResult<AlignmentResult>::success(result);
    }

    std::vector<AlignmentRequest> requests;
};

class LegacyRaycastCoarseVsPriorFineAligner final : public FineAligner {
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
        if (request.initialFromCoarseAlignment) {
            result.residual = 0.40;
            result.overlap = 0.40;
            result.correspondenceCount = 128;
        } else {
            result.residual = 0.03;
            result.overlap = 0.90;
            result.correspondenceCount = 4096;
        }
        return TrackingResult<AlignmentResult>::success(result);
    }

    std::vector<AlignmentRequest> requests;
};

class SlightlyWorseCoarseVsPriorFineAligner final : public FineAligner {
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
        if (request.initialFromCoarseAlignment) {
            result.residual = 0.0113;
            result.overlap = 0.082;
            result.correspondenceCount = 7159;
        } else {
            result.residual = 0.0104;
            result.overlap = 0.081;
            result.correspondenceCount = 7094;
        }
        return TrackingResult<AlignmentResult>::success(result);
    }

    std::vector<AlignmentRequest> requests;
};

class ParticleLegacyIcpFailureCvSuccessFineAligner final : public FineAligner {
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
        if (request.referenceSource == ReferenceSource::TsdfRaycast &&
            request.priorSource == MotionPriorSource::ParticleFallback) {
            result.status = TrackingStatusCode::ComputeFailed;
            result.legacyIcpFailed = true;
            result.legacyIcpRetVal = 7;
            result.legacyIcpStable = true;
            auto failure = TrackingResult<AlignmentResult>::failure(
                TrackingStatusCode::ComputeFailed,
                "ParticleLegacyIcpFailureCvSuccessFineAligner",
                "particle legacy ICP failed");
            failure.value = result;
            return failure;
        }
        result.legacyIcpUsed = result.legacyIcpAttempted;
        result.legacyIcpCandidateValid = result.legacyIcpAttempted;
        result.legacyIcpStable = result.legacyIcpAttempted;
        result.residual = 0.01;
        result.overlap = 0.90;
        result.correspondenceCount = 4000;
        return TrackingResult<AlignmentResult>::success(result);
    }

    std::vector<AlignmentRequest> requests;
};

class ArbiterPriorHypothesisMotionPriorEstimator final
    : public MotionPriorEstimator {
public:
    TrackingResult<MotionPriorCandidateSet> estimate(
        const MotionPriorRequest& request) override
    {
        forceParticleRequests.push_back(request.forceParticleFallback);

        MotionPriorCandidate constantVelocity;
        constantVelocity.source = MotionPriorSource::ConstantVelocity;
        constantVelocity.pose = Eigen::Matrix4f::Identity();
        constantVelocity.pose(0, 3) =
            request.frameId <= bootstrapFrameId ? 0.0F : 0.5F;
        constantVelocity.poseValid = true;
        constantVelocity.confidence = 0.90;
        constantVelocity.roughResidual = 0.02;
        constantVelocity.overlap = 0.70;
        constantVelocity.correspondenceCount = 2048;

        if (request.forceParticleFallback) {
            MotionPriorCandidate forcedParticle;
            forcedParticle.source = MotionPriorSource::ParticleFallback;
            forcedParticle.pose = Eigen::Matrix4f::Identity();
            forcedParticle.pose(0, 3) = 4.0F;
            forcedParticle.poseValid = true;
            forcedParticle.confidence = 0.95;
            forcedParticle.roughResidual = 0.01;
            forcedParticle.overlap = 0.90;
            forcedParticle.correspondenceCount = 4096;
            return TrackingResult<MotionPriorCandidateSet>::success(
                {forcedParticle});
        }

        if (request.frameId <= bootstrapFrameId) {
            return TrackingResult<MotionPriorCandidateSet>::success(
                {constantVelocity});
        }

        MotionPriorCandidate particle;
        particle.source = MotionPriorSource::ParticleFallback;
        particle.pose = Eigen::Matrix4f::Identity();
        particle.pose(0, 3) = 4.0F;
        particle.poseValid = true;
        particle.confidence = 0.80;
        particle.roughResidual = 0.01;
        particle.overlap = 0.90;
        particle.correspondenceCount = 4096;
        return TrackingResult<MotionPriorCandidateSet>::success(
            {constantVelocity, particle});
    }

    TrackingStatusCode notifyFrameAccepted(
        const SurfaceFrame& frame,
        const Eigen::Matrix4f& frameToMapPose) override
    {
        acceptedFrameIds.push_back(frame.frameId());
        acceptedPoseX.push_back(frameToMapPose(0, 3));
        return TrackingStatusCode::Ok;
    }

    int bootstrapFrameId = 31;
    std::vector<bool> forceParticleRequests;
    std::vector<int> acceptedFrameIds;
    std::vector<float> acceptedPoseX;
};

class ArbiterPriorHypothesisFineAligner final : public FineAligner {
public:
    TrackingResult<AlignmentResult> align(
        const AlignmentRequest& request) override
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
        result.orderedReferenceIcpAttempted =
            request.referenceSource == ReferenceSource::TsdfRaycast;
        result.orderedReferenceIcpUsed = result.orderedReferenceIcpAttempted;
        result.orderedReferenceIcpCandidateValid =
            result.orderedReferenceIcpAttempted;
        if (request.priorSource == MotionPriorSource::ParticleFallback) {
            result.residual = 0.01;
            result.overlap = 0.90;
            result.correspondenceCount = 4096;
            result.poseUpdateTranslationMm = 0.10;
            result.orderedReferenceIcpCandidateResidual = result.residual;
            result.orderedReferenceIcpCandidateOverlap = result.overlap;
            result.orderedReferenceIcpCandidateCorrespondenceCount =
                result.correspondenceCount;
            return TrackingResult<AlignmentResult>::success(result);
        }

        result.residual = 0.06;
        result.overlap = 0.70;
        result.correspondenceCount = 1024;
        result.poseUpdateTranslationMm = 0.20;
        result.orderedReferenceIcpCandidateResidual = result.residual;
        result.orderedReferenceIcpCandidateOverlap = result.overlap;
        result.orderedReferenceIcpCandidateCorrespondenceCount =
            result.correspondenceCount;
        return TrackingResult<AlignmentResult>::success(result);
    }

    std::vector<AlignmentRequest> requests;
};

class CoarseVsPriorFineAligner final : public FineAligner {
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
        if (request.initialPose(0, 3) > 6.0F) {
            result.residual = 0.40;
            result.overlap = 0.40;
            result.correspondenceCount = 128;
        } else {
            result.residual = 0.03;
            result.overlap = 0.90;
            result.correspondenceCount = 4096;
        }
        return TrackingResult<AlignmentResult>::success(result);
    }

    std::vector<AlignmentRequest> requests;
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

class TrackingOnlyRecoveryPoseValidator final : public PoseValidator {
public:
    TrackingResult<TrackingDecision> decide(const ValidationInput& input) override
    {
        ++callCount;
        TrackingDecision decision;
        decision.frameId = input.frameId;
        decision.pose = input.alignment.pose;
        decision.poseValid = input.alignment.poseValid;
        if (!input.lastAcceptedPoseValid ||
            input.alignment.pose(0, 3) >= acceptPoseX) {
            decision.type = TrackingDecisionType::Accepted;
            decision.reason = TrackingRiskReason::None;
            return TrackingResult<TrackingDecision>::success(decision);
        }

        decision.type = TrackingDecisionType::RejectedRecoverable;
        decision.reason = TrackingRiskReason::HighResidual;
        auto failure = TrackingResult<TrackingDecision>::failure(
            TrackingStatusCode::ComputeFailed,
            "TrackingOnlyRecoveryPoseValidator",
            "primary prior rejected so tracking-only hypothesis can recover");
        failure.value = decision;
        return failure;
    }

    int callCount = 0;
    float acceptPoseX = 5.0F;
};

} // namespace

void runTrackingV3PipelineBehaviorContract()
{
    ComputeContext context;
    ContractRejectingCoarseAligner rejectingCoarseAligner;
    TestOrderedSurfaceFrame pipelineInputFrame;
    buildShiftedLkSurfaceFrame(pipelineInputFrame,
                               31,
                               48,
                               48,
                               0,
                               Eigen::Vector3f::Zero());
    TrackingPipelineInput pipelineInput;
    pipelineInput.frame = &pipelineInputFrame.frame;
    pipelineInput.context = context;

    AcceptingPreprocessStage acceptingPreprocess;
    AcceptingFrameQualityEvaluator acceptingQuality;
    AcceptingReferenceProvider acceptingReference;
    AcceptingMotionPriorEstimator acceptingPrior;
    AcceptingPoseInitializer acceptingInitializer;
    AcceptingFineAligner acceptingAligner;
    AcceptingPoseValidator acceptingValidator;
    ContractRejectingReLOCAdapter acceptingReloc;
    InMemoryFrameHistory acceptingHistory;
    HistoryStateCommitStage acceptingCommit(acceptingHistory);
    CollectingTrackingMetricsSink acceptingMetrics;
    CollectingResultPublisher acceptingPublisher;
    OptimizationScheduler acceptingScheduler;

    BasicTrackingPipeline acceptingPipeline(acceptingPreprocess,
                                            acceptingQuality,
                                            acceptingReference,
                                            rejectingCoarseAligner,
                                            acceptingPrior,
                                            acceptingInitializer,
                                            acceptingAligner,
                                            acceptingValidator,
                                            acceptingReloc,
                                            acceptingCommit,
                                            acceptingMetrics,
                                            acceptingPublisher,
                                            acceptingScheduler);
    auto acceptedPipelineResult = acceptingPipeline.process(pipelineInput);
    assert(acceptedPipelineResult);
    assert(acceptedPipelineResult.code == TrackingStatusCode::Ok);
    assert(acceptedPipelineResult.value.status == TrackingStatusCode::Ok);
    assert(acceptedPipelineResult.value.completed);
    assert(acceptedPipelineResult.value.decision.type == TrackingDecisionType::Accepted);
    assert(hasStageStatus(acceptedPipelineResult.value.stageStatuses,
                          TrackingPipelineStage::StateCommit,
                          TrackingStatusCode::Ok));
    assert(hasStageStatus(acceptedPipelineResult.value.stageStatuses,
                          TrackingPipelineStage::OptimizationScheduler,
                          TrackingStatusCode::Ok));
    assert(hasStageStatus(acceptedPipelineResult.value.stageStatuses,
                          TrackingPipelineStage::Metrics,
                          TrackingStatusCode::Ok));
    assert(hasStageStatus(acceptedPipelineResult.value.stageStatuses,
                          TrackingPipelineStage::ResultPublisher,
                          TrackingStatusCode::Ok));
    assert(acceptingHistory.size() == 1);
    assert(acceptingScheduler.eventCount() == 1);
    assert(acceptingScheduler.events().back().type == OptimizationEventType::FrameAccepted);
    assert(acceptingMetrics.frameSummaryCount() == 1);
    assert(acceptingMetrics.stageLogCount() == acceptedPipelineResult.value.stageStatuses.size());
    assert(acceptingPublisher.publishCount() == 1);
    assert(acceptingReference.requests.size() == 1);
    assert(acceptingReference.requests[0].predictedPoseValid);
    assert(acceptingReference.requests[0].predictedPoseSource == MotionPriorSource::Lk);
    assert(std::abs(acceptingReference.requests[0].predictedPose(0, 3) - 3.25F) < 0.001F);
    assert(!acceptingReference.requests[0].lastAcceptedPoseValid);
    assert(acceptingReference.requests[0].lastAcceptedFrame == nullptr);
    assert(!acceptingReference.requests[0].allowReferenceRescue);

    AcceptingReferenceProvider coarseReference;
    AcceptingMotionPriorEstimator coarsePrior;
    StaticCoarseAligner coarseAligner;
    coarseAligner.confidence = 0.2;
    HighestConfidencePoseInitializer coarseInitializer;
    AcceptingFineAligner coarseFineAligner;
    InMemoryFrameHistory coarseHistory;
    HistoryStateCommitStage coarseCommit(coarseHistory);
    CollectingTrackingMetricsSink coarseMetrics;
    CollectingResultPublisher coarsePublisher;
    OptimizationScheduler coarseScheduler;
    BasicTrackingPipeline coarsePipeline(acceptingPreprocess,
                                         acceptingQuality,
                                         coarseReference,
                                         coarseAligner,
                                         coarsePrior,
                                         coarseInitializer,
                                         coarseFineAligner,
                                         acceptingValidator,
                                         acceptingReloc,
                                         coarseCommit,
                                         coarseMetrics,
                                         coarsePublisher,
                                         coarseScheduler);
    auto coarsePipelineResult = coarsePipeline.process(pipelineInput);
    assert(coarsePipelineResult);
    assert(coarsePipelineResult.value.decision.type == TrackingDecisionType::Accepted);
    assert(hasStageStatus(coarsePipelineResult.value.stageStatuses,
                          TrackingPipelineStage::CoarseAlign,
                          TrackingStatusCode::Ok));
    assert(coarseAligner.requests.size() == 1);
    assert(coarseAligner.requests.front().reference.source ==
           ReferenceSource::TsdfRaycast);
    assert(coarseFineAligner.requests.size() == 1);
    assert(std::abs(coarseFineAligner.requests.front().initialPose(0, 3) -
                    coarseAligner.poseX) < 0.001F);
    assert(coarseMetrics.frameSummaries().front().priorSource ==
           MotionPriorSource::ParticleFallback);

    OrderedRaycastReferenceProvider deferredCoarseReference;
    deferredCoarseReference.orderedFrame = pipelineInput.frame;
    AcceptingMotionPriorEstimator deferredCoarsePrior;
    StaticCoarseAligner deferredCoarseAligner;
    HighestConfidencePoseInitializer deferredCoarseInitializer;
    AcceptingFineAligner deferredCoarseFineAligner;
    InMemoryFrameHistory deferredCoarseHistory;
    HistoryStateCommitStage deferredCoarseCommit(deferredCoarseHistory);
    CollectingTrackingMetricsSink deferredCoarseMetrics;
    CollectingResultPublisher deferredCoarsePublisher;
    OptimizationScheduler deferredCoarseScheduler;
    BasicTrackingPipelineOptions deferredCoarseOptions;
    deferredCoarseOptions.deferPrimaryCoarseAlignment = true;
    BasicTrackingPipeline deferredCoarsePipeline(
        acceptingPreprocess,
        acceptingQuality,
        deferredCoarseReference,
        deferredCoarseAligner,
        deferredCoarsePrior,
        deferredCoarseInitializer,
        deferredCoarseFineAligner,
        acceptingValidator,
        acceptingReloc,
        deferredCoarseCommit,
        deferredCoarseMetrics,
        deferredCoarsePublisher,
        deferredCoarseScheduler,
        nullptr,
        deferredCoarseOptions);
    auto deferredCoarseFirst = deferredCoarsePipeline.process(pipelineInput);
    assert(deferredCoarseFirst);
    assert(deferredCoarseFirst.value.decision.type ==
           TrackingDecisionType::Accepted);
    assert(deferredCoarseAligner.requests.size() == 1);
    deferredCoarseAligner.requests.clear();

    SurfaceFrameDescriptor deferredNextDescriptor;
    deferredNextDescriptor.frameId = pipelineInput.frame->frameId() + 1;
    deferredNextDescriptor.timestampNs = pipelineInput.frame->timestampNs() + 1000000;
    deferredNextDescriptor.extent = pipelineInput.frame->extent();
    deferredNextDescriptor.camera = pipelineInput.frame->camera();
    deferredNextDescriptor.residency = FrameResidency::HostOnly;
    deferredNextDescriptor.source.kind = SurfaceSourceKind::Synthetic;
    SurfaceFrame deferredNextFrame(deferredNextDescriptor);
    TrackingPipelineInput deferredNextInput;
    deferredNextInput.frame = &deferredNextFrame;
    deferredNextInput.context = context;
    deferredCoarseReference.orderedFrame = &deferredNextFrame;
    auto deferredCoarseResult =
        deferredCoarsePipeline.process(deferredNextInput);
    assert(deferredCoarseResult);
    assert(deferredCoarseResult.value.decision.type ==
           TrackingDecisionType::Accepted);
    assert(deferredCoarseAligner.requests.empty());
    assert(deferredCoarseFineAligner.requests.size() == 2);
    assert(!deferredCoarseFineAligner.requests.back()
                .initialFromCoarseAlignment);
    assert(std::abs(deferredCoarseFineAligner.requests.back().initialPose(0, 3) -
                    3.25F) < 0.001F);
    assert(!deferredCoarseMetrics.frameSummaries().back().coarseAttempted);
    assert(!deferredCoarseMetrics.frameSummaries().back().coarseUsed);
    assert(deferredCoarseMetrics.frameSummaries().back().priorSource ==
           MotionPriorSource::Lk);
    assert(deferredCoarsePipeline.runtimeSummary().coarseAlignCount == 1);
    assert(deferredCoarsePipeline.runtimeSummary()
               .acceptedOrderedPrimaryPriorHypothesisSkippedCount == 0);

    OrderedRaycastReferenceProvider localBasinReference;
    localBasinReference.orderedFrame = pipelineInput.frame;
    AcceptingMotionPriorEstimator localBasinPrior;
    StaticCoarseAligner localBasinCoarseAligner;
    HighestConfidencePoseInitializer localBasinInitializer;
    LocalBasinValidationFineAligner localBasinFineAligner;
    InMemoryFrameHistory localBasinHistory;
    HistoryStateCommitStage localBasinCommit(localBasinHistory);
    CollectingTrackingMetricsSink localBasinMetrics;
    CollectingResultPublisher localBasinPublisher;
    OptimizationScheduler localBasinScheduler;
    BasicTrackingPipelineOptions localBasinOptions;
    localBasinOptions.deferPrimaryCoarseAlignment = true;
    localBasinOptions.validateAcceptedLocalBasinWithCoarseAlignment = true;
    BasicTrackingPipeline localBasinPipeline(
        acceptingPreprocess,
        acceptingQuality,
        localBasinReference,
        localBasinCoarseAligner,
        localBasinPrior,
        localBasinInitializer,
        localBasinFineAligner,
        acceptingValidator,
        acceptingReloc,
        localBasinCommit,
        localBasinMetrics,
        localBasinPublisher,
        localBasinScheduler,
        nullptr,
        localBasinOptions);
    auto localBasinFirst = localBasinPipeline.process(pipelineInput);
    assert(localBasinFirst);
    assert(localBasinFirst.value.decision.type == TrackingDecisionType::Accepted);
    assert(localBasinCoarseAligner.requests.size() == 1);
    localBasinCoarseAligner.requests.clear();
    localBasinFineAligner.requests.clear();

    SurfaceFrameDescriptor localBasinNextDescriptor;
    localBasinNextDescriptor.frameId = pipelineInput.frame->frameId() + 1;
    localBasinNextDescriptor.timestampNs =
        pipelineInput.frame->timestampNs() + 1000000;
    localBasinNextDescriptor.extent = pipelineInput.frame->extent();
    localBasinNextDescriptor.camera = pipelineInput.frame->camera();
    localBasinNextDescriptor.residency = FrameResidency::HostOnly;
    localBasinNextDescriptor.source.kind = SurfaceSourceKind::Synthetic;
    SurfaceFrame localBasinNextFrame(localBasinNextDescriptor);
    TrackingPipelineInput localBasinNextInput;
    localBasinNextInput.frame = &localBasinNextFrame;
    localBasinNextInput.context = context;
    localBasinReference.orderedFrame = &localBasinNextFrame;
    auto localBasinSecond =
        localBasinPipeline.process(localBasinNextInput);
    assert(localBasinSecond);
    assert(localBasinSecond.value.decision.type ==
           TrackingDecisionType::Accepted);
    assert(localBasinCoarseAligner.requests.size() == 1);
    assert(localBasinFineAligner.requests.size() == 2);
    assert(!localBasinFineAligner.requests.front().initialFromCoarseAlignment);
    assert(localBasinFineAligner.requests.back().initialFromCoarseAlignment);
    assert(std::abs(localBasinSecond.value.decision.pose(0, 3) -
                    localBasinCoarseAligner.poseX) < 0.001F);
    assert(localBasinMetrics.frameSummaries().back().coarseAttempted);
    assert(localBasinMetrics.frameSummaries().back().coarseUsed);
    assert(localBasinMetrics.frameSummaries().back().finalAttemptKind ==
           4);
    assert(localBasinPipeline.runtimeSummary().coarseAlignCount == 2);

    OrderedRaycastReferenceProvider lowObservableReference;
    lowObservableReference.validCount = 523;
    lowObservableReference.sourceValidCount = 100604;
    lowObservableReference.overlap = 1.0;
    ConstantVelocityMotionPriorEstimator lowObservablePrior;
    StaticCoarseAligner lowObservableCoarseAligner;
    lowObservableCoarseAligner.poseX = 7.25F;
    HighestConfidencePoseInitializer lowObservableInitializer;
    LowObservableLegacyIcpFineAligner lowObservableFineAligner;
    InMemoryFrameHistory lowObservableHistory;
    HistoryStateCommitStage lowObservableCommit(lowObservableHistory);
    CollectingTrackingMetricsSink lowObservableMetrics;
    CollectingResultPublisher lowObservablePublisher;
    OptimizationScheduler lowObservableScheduler;
    BasicTrackingPipelineOptions lowObservableOptions;
    lowObservableOptions.preferTsdfRaycastReference = true;
    lowObservableOptions.deferPrimaryCoarseAlignment = true;
    lowObservableOptions.validateLowObservableLegacyIcpWithCoarseAlignment = true;
    BasicTrackingPipeline lowObservablePipeline(
        acceptingPreprocess,
        acceptingQuality,
        lowObservableReference,
        lowObservableCoarseAligner,
        lowObservablePrior,
        lowObservableInitializer,
        lowObservableFineAligner,
        acceptingValidator,
        acceptingReloc,
        lowObservableCommit,
        lowObservableMetrics,
        lowObservablePublisher,
        lowObservableScheduler,
        nullptr,
        lowObservableOptions);
    lowObservableReference.orderedFrame = pipelineInput.frame;
    auto lowObservableFirst =
        lowObservablePipeline.process(pipelineInput);
    assert(lowObservableFirst);
    assert(lowObservableFirst.value.decision.type ==
           TrackingDecisionType::Accepted);
    assert(lowObservableCoarseAligner.requests.size() == 1);
    lowObservableCoarseAligner.requests.clear();
    lowObservableFineAligner.requests.clear();

    SurfaceFrameDescriptor lowObservableNextDescriptor;
    lowObservableNextDescriptor.frameId = pipelineInput.frame->frameId() + 1;
    lowObservableNextDescriptor.timestampNs =
        pipelineInput.frame->timestampNs() + 1000000;
    lowObservableNextDescriptor.extent = pipelineInput.frame->extent();
    lowObservableNextDescriptor.camera = pipelineInput.frame->camera();
    lowObservableNextDescriptor.residency = FrameResidency::HostOnly;
    lowObservableNextDescriptor.source.kind = SurfaceSourceKind::Synthetic;
    SurfaceFrame lowObservableNextFrame(lowObservableNextDescriptor);
    TrackingPipelineInput lowObservableNextInput;
    lowObservableNextInput.frame = &lowObservableNextFrame;
    lowObservableNextInput.context = context;
    lowObservableReference.orderedFrame = &lowObservableNextFrame;
    auto lowObservableSecond =
        lowObservablePipeline.process(lowObservableNextInput);
    assert(lowObservableSecond);
    assert(lowObservableSecond.value.decision.type ==
           TrackingDecisionType::Accepted);
    assert(lowObservableCoarseAligner.requests.size() == 1);
    assert(lowObservableFineAligner.requests.size() == 2);
    assert(!lowObservableFineAligner.requests.front()
                .initialFromCoarseAlignment);
    assert(lowObservableFineAligner.requests.back()
               .initialFromCoarseAlignment);
    assert(std::abs(lowObservableSecond.value.decision.pose(0, 3) -
                    lowObservableCoarseAligner.poseX) < 0.001F);
    assert(lowObservableMetrics.frameSummaries().back().coarseAttempted);
    assert(lowObservableMetrics.frameSummaries().back().coarseUsed);
    assert(lowObservableMetrics.frameSummaries().back().priorSource ==
           MotionPriorSource::ParticleFallback);
    assert(lowObservableMetrics.frameSummaries().back().finalAttemptKind ==
           4);

    OrderedRaycastReferenceProvider lowObservableParticleReference;
    lowObservableParticleReference.validCount = 567;
    lowObservableParticleReference.sourceValidCount = 24103;
    lowObservableParticleReference.overlap = 1.0;
    AcceptingMotionPriorEstimator lowObservableParticlePrior;
    ContractRejectingCoarseAligner lowObservableParticleCoarseAligner;
    HighestConfidencePoseInitializer lowObservableParticleInitializer;
    LowObservableParticleChallengerFineAligner
        lowObservableParticleFineAligner;
    InMemoryFrameHistory lowObservableParticleHistory;
    HistoryStateCommitStage lowObservableParticleCommit(
        lowObservableParticleHistory);
    CollectingTrackingMetricsSink lowObservableParticleMetrics;
    CollectingResultPublisher lowObservableParticlePublisher;
    OptimizationScheduler lowObservableParticleScheduler;
    BasicTrackingPipelineOptions lowObservableParticleOptions;
    lowObservableParticleOptions.preferTsdfRaycastReference = true;
    lowObservableParticleOptions
        .validateAcceptedLowObservableLegacyIcpWithParticlePrior = true;
    BasicTrackingPipeline lowObservableParticlePipeline(
        acceptingPreprocess,
        acceptingQuality,
        lowObservableParticleReference,
        lowObservableParticleCoarseAligner,
        lowObservableParticlePrior,
        lowObservableParticleInitializer,
        lowObservableParticleFineAligner,
        acceptingValidator,
        acceptingReloc,
        lowObservableParticleCommit,
        lowObservableParticleMetrics,
        lowObservableParticlePublisher,
        lowObservableParticleScheduler,
        nullptr,
        lowObservableParticleOptions);
    lowObservableParticleReference.orderedFrame = pipelineInput.frame;
    auto lowObservableParticleFirst =
        lowObservableParticlePipeline.process(pipelineInput);
    assert(lowObservableParticleFirst);
    assert(lowObservableParticleFirst.value.decision.type ==
           TrackingDecisionType::Accepted);

    SurfaceFrameDescriptor lowObservableParticleNextDescriptor;
    lowObservableParticleNextDescriptor.frameId =
        pipelineInput.frame->frameId() + 1;
    lowObservableParticleNextDescriptor.timestampNs =
        pipelineInput.frame->timestampNs() + 1000000;
    lowObservableParticleNextDescriptor.extent =
        pipelineInput.frame->extent();
    lowObservableParticleNextDescriptor.camera =
        pipelineInput.frame->camera();
    lowObservableParticleNextDescriptor.residency =
        FrameResidency::HostOnly;
    lowObservableParticleNextDescriptor.source.kind =
        SurfaceSourceKind::Synthetic;
    SurfaceFrame lowObservableParticleNextFrame(
        lowObservableParticleNextDescriptor);
    TrackingPipelineInput lowObservableParticleNextInput;
    lowObservableParticleNextInput.frame = &lowObservableParticleNextFrame;
    lowObservableParticleNextInput.context = context;
    lowObservableParticleReference.orderedFrame =
        &lowObservableParticleNextFrame;
    auto lowObservableParticleSecond =
        lowObservableParticlePipeline.process(lowObservableParticleNextInput);
    assert(lowObservableParticleSecond);
    assert(lowObservableParticleSecond.value.decision.type ==
           TrackingDecisionType::Accepted);
    assert(lowObservableParticlePrior.forceParticleRequests.size() == 3);
    assert(!lowObservableParticlePrior.forceParticleRequests[0]);
    assert(!lowObservableParticlePrior.forceParticleRequests[1]);
    assert(lowObservableParticlePrior.forceParticleRequests[2]);
    assert(lowObservableParticleFineAligner.requests.size() == 3);
    assert(lowObservableParticleFineAligner.requests.back().priorSource ==
           MotionPriorSource::ParticleFallback);
    assert(lowObservableParticleMetrics.frameSummaries().back().priorSource ==
           MotionPriorSource::ParticleFallback);
    assert(lowObservableParticleMetrics.frameSummaries().back().finalAttemptKind ==
           2);

    AcceptingReferenceProvider arbitrationReference;
    AcceptingMotionPriorEstimator arbitrationPrior;
    StaticCoarseAligner arbitrationCoarseAligner;
    HighestConfidencePoseInitializer arbitrationInitializer;
    CoarseVsPriorFineAligner arbitrationFineAligner;
    InMemoryFrameHistory arbitrationHistory;
    HistoryStateCommitStage arbitrationCommit(arbitrationHistory);
    CollectingTrackingMetricsSink arbitrationMetrics;
    CollectingResultPublisher arbitrationPublisher;
    OptimizationScheduler arbitrationScheduler;
    BasicTrackingPipeline arbitrationPipeline(acceptingPreprocess,
                                              acceptingQuality,
                                              arbitrationReference,
                                              arbitrationCoarseAligner,
                                              arbitrationPrior,
                                              arbitrationInitializer,
                                              arbitrationFineAligner,
                                              acceptingValidator,
                                              acceptingReloc,
                                              arbitrationCommit,
                                              arbitrationMetrics,
                                              arbitrationPublisher,
                                              arbitrationScheduler);
    auto arbitrationFirst = arbitrationPipeline.process(pipelineInput);
    assert(arbitrationFirst);
    assert(arbitrationFineAligner.requests.size() == 1);
    auto arbitrationSecond = arbitrationPipeline.process(pipelineInput);
    assert(arbitrationSecond);
    assert(arbitrationSecond.value.decision.type == TrackingDecisionType::Accepted);
    assert(arbitrationFineAligner.requests.size() == 2);
    assert(std::abs(arbitrationSecond.value.decision.pose(0, 3) -
                    arbitrationCoarseAligner.poseX) < 0.001F);
    assert(arbitrationMetrics.frameSummaries().back().coarseAttempted);
    assert(arbitrationMetrics.frameSummaries().back().coarseUsed);
    assert(arbitrationMetrics.frameSummaries().back().priorSource ==
           MotionPriorSource::ParticleFallback);
    assert(arbitrationMetrics.frameSummaries().back().finalAttemptKind ==
           0);

    QualityRejectedFallbackReferenceProvider deferredPromotionReference;
    AcceptingMotionPriorEstimator deferredPromotionPrior;
    StaticCoarseAligner deferredPromotionCoarseAligner;
    deferredPromotionCoarseAligner.confidence = 0.95;
    HighestConfidencePoseInitializer deferredPromotionInitializer;
    CoarseVsPriorFineAligner deferredPromotionAligner;
    AcceptingPoseValidator deferredPromotionValidator;
    ContractRejectingReLOCAdapter deferredPromotionReloc;
    InMemoryFrameHistory deferredPromotionHistory;
    HistoryStateCommitStage deferredPromotionCommit(
        deferredPromotionHistory);
    CollectingTrackingMetricsSink deferredPromotionMetrics;
    CollectingResultPublisher deferredPromotionPublisher;
    OptimizationScheduler deferredPromotionScheduler;
    BasicTrackingPipelineOptions deferredPromotionOptions;
    deferredPromotionOptions.preferTsdfRaycastReference = true;
    deferredPromotionOptions.arbitrateAcceptedUngroundedReference = true;
    deferredPromotionOptions.retryRecoverableWithParticlePrior = false;
    BasicTrackingPipeline deferredPromotionPipeline(
        acceptingPreprocess,
        acceptingQuality,
        deferredPromotionReference,
        deferredPromotionCoarseAligner,
        deferredPromotionPrior,
        deferredPromotionInitializer,
        deferredPromotionAligner,
        deferredPromotionValidator,
        deferredPromotionReloc,
        deferredPromotionCommit,
        deferredPromotionMetrics,
        deferredPromotionPublisher,
        deferredPromotionScheduler,
        nullptr,
        deferredPromotionOptions);
    TestOrderedSurfaceFrame deferredPromotionFrame0;
    TestOrderedSurfaceFrame deferredPromotionFrame1;
    buildShiftedLkSurfaceFrame(deferredPromotionFrame0,
                               915,
                               16,
                               16,
                               0,
                               Eigen::Vector3f::Zero());
    buildShiftedLkSurfaceFrame(deferredPromotionFrame1,
                               916,
                               16,
                               16,
                               0,
                               Eigen::Vector3f::Zero());
    TrackingPipelineInput deferredPromotionInput;
    deferredPromotionInput.context = context;
    deferredPromotionInput.frame = &deferredPromotionFrame0.frame;
    auto deferredPromotionFirst =
        deferredPromotionPipeline.process(deferredPromotionInput);
    assert(deferredPromotionFirst);
    assert(deferredPromotionFirst.value.decision.type ==
           TrackingDecisionType::Accepted);
    assert(deferredPromotionHistory.size() == 1);
    deferredPromotionInput.frame = &deferredPromotionFrame1.frame;
    auto deferredPromotionSecond =
        deferredPromotionPipeline.process(deferredPromotionInput);
    assert(deferredPromotionSecond);
    assert(deferredPromotionSecond.value.decision.type ==
           TrackingDecisionType::Accepted);
    assert(deferredPromotionSecond.value.decision.reason ==
           TrackingRiskReason::None);
    assert(deferredPromotionHistory.size() == 2);
    assert(deferredPromotionScheduler.eventCount() == 2);
    assert(deferredPromotionScheduler.events().back().type ==
           OptimizationEventType::FrameAccepted);
    assert(deferredPromotionReference.requests.size() == 2);
    assert(deferredPromotionReference.requests[0].source ==
           ReferenceSource::ProjectiveMapAssociation);
    assert(deferredPromotionReference.requests[1].source ==
           ReferenceSource::TsdfRaycast);
    assert(deferredPromotionMetrics.frameSummaryCount() == 2);
    const TrackingFrameSummary& deferredPromotionSummary =
        deferredPromotionMetrics.frameSummaries().back();
    assert(deferredPromotionSummary.event ==
           TrackingMetricsEvent::FrameAccepted);
    assert(!deferredPromotionSummary.statePromotionDeferred);
    assert(deferredPromotionSummary.coarseUsed);
    assert(deferredPromotionSummary.finalAttemptKind == 0);
    assert(deferredPromotionSummary.preRelocDecisionType ==
           TrackingDecisionType::Accepted);
    assert(deferredPromotionSummary.decisionReason ==
           TrackingRiskReason::None);
    assert(deferredPromotionSummary.referenceRequestedSource ==
           ReferenceSource::TsdfRaycast);
    assert(deferredPromotionSummary.referenceSelectionKind ==
           ReferenceSelectionKind::Fallback);
    assert(deferredPromotionSummary.referenceProvenanceQualityRejected);

    auto acceptedPipelineSecondResult = acceptingPipeline.process(pipelineInput);
    assert(acceptedPipelineSecondResult);
    assert(acceptedPipelineSecondResult.value.completed);
    assert(acceptingHistory.size() == 2);
    assert(acceptingScheduler.eventCount() == 2);
    assert(acceptingReference.requests.size() == 2);
    assert(acceptingReference.requests[1].predictedPoseValid);
    assert(acceptingReference.requests[1].lastAcceptedPoseValid);
    assert(acceptingReference.requests[1].lastAcceptedFrameId == pipelineInput.frame->frameId());
    assert(acceptingReference.requests[1].lastAcceptedFrame != nullptr);
    assert(acceptingReference.requests[1].lastAcceptedFrame->frameId() ==
           pipelineInput.frame->frameId());
    assert(std::abs(acceptingReference.requests[1].lastAcceptedPose(0, 3) - 3.25F) < 0.001F);
    assert(acceptingMetrics.frameSummaryCount() == 2);
    assert(!acceptingMetrics.frameSummaries()[0].lastAcceptedPoseValid);
    assert(acceptingMetrics.frameSummaries()[1].lastAcceptedPoseValid);
    assert(acceptingMetrics.frameSummaries()[1].lastAcceptedFrameId ==
           pipelineInput.frame->frameId());
    assert(acceptingMetrics.frameSummaries()[1].lastAcceptedPriorSource ==
           MotionPriorSource::Lk);
    assert(acceptingMetrics.frameSummaries()[1].lastAcceptedReferenceSource ==
           ReferenceSource::TsdfRaycast);
    assert(acceptingMetrics.frameSummaries()[1].preRelocDecisionType ==
           TrackingDecisionType::Accepted);
    assert(acceptingMetrics.frameSummaries()[1].finalAttemptKind == 0);
    assert(acceptingMetrics.frameSummaries()[1].primaryAttemptDecisionType ==
           TrackingDecisionType::Accepted);
    assert(!acceptingMetrics.frameSummaries()[1].particlePriorRetryAttempted);
    assert(acceptingMetrics.frameSummaries()[1].frameValidPointCount == 4096U);


    SourceEchoReferenceProvider preferTsdfReference;
    AcceptingMotionPriorEstimator preferTsdfPrior;
    AcceptingFineAligner preferTsdfAligner;
    InMemoryFrameHistory preferTsdfHistory;
    HistoryStateCommitStage preferTsdfCommit(preferTsdfHistory);
    CollectingTrackingMetricsSink preferTsdfMetrics;
    CollectingResultPublisher preferTsdfPublisher;
    OptimizationScheduler preferTsdfScheduler;
    BasicTrackingPipelineOptions preferTsdfOptions;
    preferTsdfOptions.preferTsdfRaycastReference = true;
    BasicTrackingPipeline preferTsdfPipeline(acceptingPreprocess,
                                             acceptingQuality,
                                             preferTsdfReference,
                                             rejectingCoarseAligner,
                                             preferTsdfPrior,
                                             acceptingInitializer,
                                             preferTsdfAligner,
                                             acceptingValidator,
                                             acceptingReloc,
                                             preferTsdfCommit,
                                             preferTsdfMetrics,
                                             preferTsdfPublisher,
                                             preferTsdfScheduler,
                                             nullptr,
                                             preferTsdfOptions);
    auto preferTsdfFirstResult = preferTsdfPipeline.process(pipelineInput);
    assert(preferTsdfFirstResult);
    auto preferTsdfSecondResult = preferTsdfPipeline.process(pipelineInput);
    assert(preferTsdfSecondResult);
    assert(preferTsdfReference.requests.size() == 2);
    assert(preferTsdfReference.requests[0].source ==
           ReferenceSource::ProjectiveMapAssociation);
    assert(!preferTsdfReference.requests[0].allowReferenceRescue);
    assert(preferTsdfReference.requests[1].source ==
           ReferenceSource::TsdfRaycast);
    assert(!preferTsdfReference.requests[1].allowReferenceRescue);
    assert(preferTsdfMetrics.frameSummaryCount() == 2);
    assert(preferTsdfMetrics.frameSummaries()[1].referenceSource ==
           ReferenceSource::TsdfRaycast);
    assert(preferTsdfMetrics.frameSummaries()[1].finalAttemptKind == 0);
    assert(preferTsdfAligner.requests.size() == 2);
    assert(preferTsdfPipeline.runtimeSummary()
               .acceptedOrderedPrimaryPriorHypothesisSkippedCount == 0);

    SourceEchoReferenceProvider trackingOnlyPrimaryReference;
    TrackingOnlyCandidateMotionPriorEstimator trackingOnlyPrimaryPrior;
    HighestConfidencePoseInitializer trackingOnlyPrimaryInitializer;
    AcceptingFineAligner trackingOnlyPrimaryAligner;
    InMemoryFrameHistory trackingOnlyPrimaryHistory;
    HistoryStateCommitStage trackingOnlyPrimaryCommit(
        trackingOnlyPrimaryHistory);
    CollectingTrackingMetricsSink trackingOnlyPrimaryMetrics;
    CollectingResultPublisher trackingOnlyPrimaryPublisher;
    OptimizationScheduler trackingOnlyPrimaryScheduler;
    BasicTrackingPipelineOptions trackingOnlyPrimaryOptions;
    trackingOnlyPrimaryOptions.preferTsdfRaycastReference = true;
    BasicTrackingPipeline trackingOnlyPrimaryPipeline(
        acceptingPreprocess,
        acceptingQuality,
        trackingOnlyPrimaryReference,
        rejectingCoarseAligner,
        trackingOnlyPrimaryPrior,
        trackingOnlyPrimaryInitializer,
        trackingOnlyPrimaryAligner,
        acceptingValidator,
        acceptingReloc,
        trackingOnlyPrimaryCommit,
        trackingOnlyPrimaryMetrics,
        trackingOnlyPrimaryPublisher,
        trackingOnlyPrimaryScheduler,
        nullptr,
        trackingOnlyPrimaryOptions);
    auto trackingOnlyPrimaryFirst =
        trackingOnlyPrimaryPipeline.process(pipelineInput);
    assert(trackingOnlyPrimaryFirst);
    auto trackingOnlyPrimarySecond =
        trackingOnlyPrimaryPipeline.process(pipelineInput);
    assert(trackingOnlyPrimarySecond);
    assert(trackingOnlyPrimarySecond.value.decision.type ==
           TrackingDecisionType::Accepted);
    assert(trackingOnlyPrimaryAligner.requests.size() == 2);
    assert(std::abs(trackingOnlyPrimaryAligner.requests[1].initialPose(0, 3) -
                    trackingOnlyPrimaryPrior.primaryPoseX) < 0.001F);
    assert(trackingOnlyPrimaryMetrics.frameSummaries()[1].finalAttemptKind ==
           0);
    assert(trackingOnlyPrimaryPipeline.runtimeSummary()
               .acceptedOrderedPrimaryPriorHypothesisSkippedCount == 0);

    SourceEchoReferenceProvider trackingOnlyRecoveryReference;
    TrackingOnlyCandidateMotionPriorEstimator trackingOnlyRecoveryPrior;
    HighestConfidencePoseInitializer trackingOnlyRecoveryInitializer;
    AcceptingFineAligner trackingOnlyRecoveryAligner;
    TrackingOnlyRecoveryPoseValidator trackingOnlyRecoveryValidator;
    InMemoryFrameHistory trackingOnlyRecoveryHistory;
    HistoryStateCommitStage trackingOnlyRecoveryCommit(
        trackingOnlyRecoveryHistory);
    CollectingTrackingMetricsSink trackingOnlyRecoveryMetrics;
    CollectingResultPublisher trackingOnlyRecoveryPublisher;
    OptimizationScheduler trackingOnlyRecoveryScheduler;
    BasicTrackingPipelineOptions trackingOnlyRecoveryOptions;
    trackingOnlyRecoveryOptions.preferTsdfRaycastReference = true;
    BasicTrackingPipeline trackingOnlyRecoveryPipeline(
        acceptingPreprocess,
        acceptingQuality,
        trackingOnlyRecoveryReference,
        rejectingCoarseAligner,
        trackingOnlyRecoveryPrior,
        trackingOnlyRecoveryInitializer,
        trackingOnlyRecoveryAligner,
        trackingOnlyRecoveryValidator,
        acceptingReloc,
        trackingOnlyRecoveryCommit,
        trackingOnlyRecoveryMetrics,
        trackingOnlyRecoveryPublisher,
        trackingOnlyRecoveryScheduler,
        nullptr,
        trackingOnlyRecoveryOptions);
    auto trackingOnlyRecoveryFirst =
        trackingOnlyRecoveryPipeline.process(pipelineInput);
    assert(trackingOnlyRecoveryFirst);
    auto trackingOnlyRecoverySecond =
        trackingOnlyRecoveryPipeline.process(pipelineInput);
    assert(trackingOnlyRecoverySecond);
    assert(trackingOnlyRecoverySecond.value.decision.type ==
           TrackingDecisionType::Accepted);
    assert(trackingOnlyRecoveryAligner.requests.size() == 3);
    assert(trackingOnlyRecoveryAligner.requests[1].priorSource ==
           MotionPriorSource::ConstantVelocity);
    assert(trackingOnlyRecoveryAligner.requests[2].priorSource ==
           MotionPriorSource::Lk);
    assert(std::abs(trackingOnlyRecoveryAligner.requests[2].initialPose(0, 3) -
                    trackingOnlyRecoveryPrior.trackingOnlyPoseX) < 0.001F);
    assert(std::abs(trackingOnlyRecoverySecond.value.decision.pose(0, 3) -
                    trackingOnlyRecoveryPrior.trackingOnlyPoseX) < 0.001F);
    assert(trackingOnlyRecoveryMetrics.frameSummaries()[1].finalAttemptKind ==
           10);

    SourceEchoReferenceProvider legacyRaycastPriorChoiceReference;
    ParticleAndCvMotionPriorEstimator legacyRaycastPriorChoicePrior;
    HighestConfidencePoseInitializer legacyRaycastPriorChoiceInitializer;
    LegacyRaycastPriorChoiceFineAligner legacyRaycastPriorChoiceAligner;
    InMemoryFrameHistory legacyRaycastPriorChoiceHistory;
    HistoryStateCommitStage legacyRaycastPriorChoiceCommit(
        legacyRaycastPriorChoiceHistory);
    CollectingTrackingMetricsSink legacyRaycastPriorChoiceMetrics;
    CollectingResultPublisher legacyRaycastPriorChoicePublisher;
    OptimizationScheduler legacyRaycastPriorChoiceScheduler;
    BasicTrackingPipelineOptions legacyRaycastPriorChoiceOptions;
    legacyRaycastPriorChoiceOptions.preferTsdfRaycastReference = true;
    BasicTrackingPipeline legacyRaycastPriorChoicePipeline(
        acceptingPreprocess,
        acceptingQuality,
        legacyRaycastPriorChoiceReference,
        rejectingCoarseAligner,
        legacyRaycastPriorChoicePrior,
        legacyRaycastPriorChoiceInitializer,
        legacyRaycastPriorChoiceAligner,
        acceptingValidator,
        acceptingReloc,
        legacyRaycastPriorChoiceCommit,
        legacyRaycastPriorChoiceMetrics,
        legacyRaycastPriorChoicePublisher,
        legacyRaycastPriorChoiceScheduler,
        nullptr,
        legacyRaycastPriorChoiceOptions);
    auto legacyRaycastPriorChoiceFirst =
        legacyRaycastPriorChoicePipeline.process(pipelineInput);
    assert(legacyRaycastPriorChoiceFirst);
    auto legacyRaycastPriorChoiceSecond =
        legacyRaycastPriorChoicePipeline.process(pipelineInput);
    assert(legacyRaycastPriorChoiceSecond);
    assert(legacyRaycastPriorChoiceSecond.value.decision.type ==
           TrackingDecisionType::Accepted);
    assert(legacyRaycastPriorChoiceAligner.requests.size() == 2);
    assert(legacyRaycastPriorChoiceAligner.requests.back().referenceSource ==
           ReferenceSource::TsdfRaycast);
    assert(legacyRaycastPriorChoiceAligner.requests.back().priorSource ==
           MotionPriorSource::ParticleFallback);
    assert(std::abs(legacyRaycastPriorChoiceSecond.value.decision.pose(0, 3) -
                    4.0F) < 0.001F);
    assert(legacyRaycastPriorChoiceMetrics.frameSummaries()[1].priorSource ==
           MotionPriorSource::ParticleFallback);
    assert(legacyRaycastPriorChoiceMetrics.frameSummaries()[1].finalAttemptKind ==
           0);

    SourceEchoReferenceProvider coarseLegacyRaycastPriorReference;
    ParticleAndCvMotionPriorEstimator coarseLegacyRaycastPrior;
    StaticCoarseAligner coarseLegacyRaycastPriorCoarse;
    coarseLegacyRaycastPriorCoarse.poseX = 8.5F;
    coarseLegacyRaycastPriorCoarse.confidence = 0.95;
    HighestConfidencePoseInitializer coarseLegacyRaycastPriorInitializer;
    LegacyRaycastCoarseVsPriorFineAligner coarseLegacyRaycastPriorAligner;
    InMemoryFrameHistory coarseLegacyRaycastPriorHistory;
    HistoryStateCommitStage coarseLegacyRaycastPriorCommit(
        coarseLegacyRaycastPriorHistory);
    CollectingTrackingMetricsSink coarseLegacyRaycastPriorMetrics;
    CollectingResultPublisher coarseLegacyRaycastPriorPublisher;
    OptimizationScheduler coarseLegacyRaycastPriorScheduler;
    BasicTrackingPipelineOptions coarseLegacyRaycastPriorOptions;
    coarseLegacyRaycastPriorOptions.preferTsdfRaycastReference = true;
    BasicTrackingPipeline coarseLegacyRaycastPriorPipeline(
        acceptingPreprocess,
        acceptingQuality,
        coarseLegacyRaycastPriorReference,
        coarseLegacyRaycastPriorCoarse,
        coarseLegacyRaycastPrior,
        coarseLegacyRaycastPriorInitializer,
        coarseLegacyRaycastPriorAligner,
        acceptingValidator,
        acceptingReloc,
        coarseLegacyRaycastPriorCommit,
        coarseLegacyRaycastPriorMetrics,
        coarseLegacyRaycastPriorPublisher,
        coarseLegacyRaycastPriorScheduler,
        nullptr,
        coarseLegacyRaycastPriorOptions);
    auto coarseLegacyRaycastPriorFirst =
        coarseLegacyRaycastPriorPipeline.process(pipelineInput);
    assert(coarseLegacyRaycastPriorFirst);
    auto coarseLegacyRaycastPriorSecond =
        coarseLegacyRaycastPriorPipeline.process(pipelineInput);
    assert(coarseLegacyRaycastPriorSecond);
    assert(coarseLegacyRaycastPriorSecond.value.decision.type ==
           TrackingDecisionType::Accepted);
    assert(coarseLegacyRaycastPriorAligner.requests.size() == 2);
    assert(coarseLegacyRaycastPriorAligner.requests[1].referenceSource ==
           ReferenceSource::TsdfRaycast);
    assert(coarseLegacyRaycastPriorAligner.requests[1].priorSource ==
           MotionPriorSource::ParticleFallback);
    assert(coarseLegacyRaycastPriorAligner.requests[1].initialFromCoarseAlignment);
    assert(std::abs(coarseLegacyRaycastPriorSecond.value.decision.pose(0, 3) -
                    coarseLegacyRaycastPriorCoarse.poseX) < 0.001F);
    assert(coarseLegacyRaycastPriorMetrics.frameSummaries()[1].coarseAttempted);
    assert(coarseLegacyRaycastPriorMetrics.frameSummaries()[1].coarseUsed);
    assert(coarseLegacyRaycastPriorMetrics.frameSummaries()[1].priorSource ==
           MotionPriorSource::ParticleFallback);
    assert(coarseLegacyRaycastPriorMetrics.frameSummaries()[1].finalAttemptKind ==
           0);

    SourceEchoReferenceProvider comparableCoarseReference;
    ParticleAndCvMotionPriorEstimator comparableCoarsePrior;
    StaticCoarseAligner comparableCoarseAligner;
    comparableCoarseAligner.poseX = 8.5F;
    comparableCoarseAligner.confidence = 0.95;
    HighestConfidencePoseInitializer comparableCoarseInitializer;
    LegacyRaycastPriorChoiceFineAligner comparableCoarseFineAligner;
    InMemoryFrameHistory comparableCoarseHistory;
    HistoryStateCommitStage comparableCoarseCommit(comparableCoarseHistory);
    CollectingTrackingMetricsSink comparableCoarseMetrics;
    CollectingResultPublisher comparableCoarsePublisher;
    OptimizationScheduler comparableCoarseScheduler;
    BasicTrackingPipelineOptions comparableCoarseOptions;
    comparableCoarseOptions.preferTsdfRaycastReference = true;
    BasicTrackingPipeline comparableCoarsePipeline(
        acceptingPreprocess,
        acceptingQuality,
        comparableCoarseReference,
        comparableCoarseAligner,
        comparableCoarsePrior,
        comparableCoarseInitializer,
        comparableCoarseFineAligner,
        acceptingValidator,
        acceptingReloc,
        comparableCoarseCommit,
        comparableCoarseMetrics,
        comparableCoarsePublisher,
        comparableCoarseScheduler,
        nullptr,
        comparableCoarseOptions);
    auto comparableCoarseFirst = comparableCoarsePipeline.process(pipelineInput);
    assert(comparableCoarseFirst);
    auto comparableCoarseSecond = comparableCoarsePipeline.process(pipelineInput);
    assert(comparableCoarseSecond);
    assert(comparableCoarseSecond.value.decision.type ==
           TrackingDecisionType::Accepted);
    assert(comparableCoarseFineAligner.requests.size() == 2);
    assert(comparableCoarseFineAligner.requests[1].initialFromCoarseAlignment);
    assert(std::abs(comparableCoarseSecond.value.decision.pose(0, 3) -
                    comparableCoarseAligner.poseX) < 0.001F);
    assert(comparableCoarseMetrics.frameSummaries()[1].coarseUsed);
    assert(comparableCoarseMetrics.frameSummaries()[1].finalAttemptKind == 0);

    SourceEchoReferenceProvider continuityParticleReference;
    ParticleAndCvMotionPriorEstimator continuityParticlePrior;
    StaticCoarseAligner continuityParticleCoarse;
    continuityParticleCoarse.poseX = 8.5F;
    continuityParticleCoarse.confidence = 0.95;
    continuityParticleCoarse.requireLastAcceptedPose = true;
    HighestConfidencePoseInitializer continuityParticleInitializer;
    LegacyRaycastPriorChoiceFineAligner continuityParticleFineAligner;
    InMemoryFrameHistory continuityParticleHistory;
    HistoryStateCommitStage continuityParticleCommit(
        continuityParticleHistory);
    CollectingTrackingMetricsSink continuityParticleMetrics;
    CollectingResultPublisher continuityParticlePublisher;
    OptimizationScheduler continuityParticleScheduler;
    BasicTrackingPipelineOptions continuityParticleOptions;
    continuityParticleOptions.preferTsdfRaycastReference = true;
    BasicTrackingPipeline continuityParticlePipeline(
        acceptingPreprocess,
        acceptingQuality,
        continuityParticleReference,
        continuityParticleCoarse,
        continuityParticlePrior,
        continuityParticleInitializer,
        continuityParticleFineAligner,
        acceptingValidator,
        acceptingReloc,
        continuityParticleCommit,
        continuityParticleMetrics,
        continuityParticlePublisher,
        continuityParticleScheduler,
        nullptr,
        continuityParticleOptions);
    auto continuityParticleFirst =
        continuityParticlePipeline.process(pipelineInput);
    assert(continuityParticleFirst);
    assert(std::abs(continuityParticleFirst.value.decision.pose(0, 3) -
                    4.0F) < 0.001F);
    auto continuityParticleSecond =
        continuityParticlePipeline.process(pipelineInput);
    assert(continuityParticleSecond);
    assert(continuityParticleSecond.value.decision.type ==
           TrackingDecisionType::Accepted);
    assert(continuityParticleFineAligner.requests.size() == 2);
    assert(continuityParticleFineAligner.requests[1].initialFromCoarseAlignment);
    assert(std::abs(continuityParticleSecond.value.decision.pose(0, 3) -
                    continuityParticleCoarse.poseX) < 0.001F);
    assert(continuityParticleMetrics.frameSummaries()[1].coarseAttempted);
    assert(continuityParticleMetrics.frameSummaries()[1].coarseUsed);
    assert(continuityParticleMetrics.frameSummaries()[1].priorSource ==
           MotionPriorSource::ParticleFallback);
    assert(continuityParticleMetrics.frameSummaries()[1].finalAttemptKind ==
           0);

    SourceEchoReferenceProvider weakerCoarseReference;
    ParticleAndCvMotionPriorEstimator weakerCoarsePrior;
    StaticCoarseAligner weakerCoarseAligner;
    weakerCoarseAligner.poseX = 8.5F;
    weakerCoarseAligner.confidence = 0.95;
    HighestConfidencePoseInitializer weakerCoarseInitializer;
    SlightlyWorseCoarseVsPriorFineAligner weakerCoarseFineAligner;
    InMemoryFrameHistory weakerCoarseHistory;
    HistoryStateCommitStage weakerCoarseCommit(weakerCoarseHistory);
    CollectingTrackingMetricsSink weakerCoarseMetrics;
    CollectingResultPublisher weakerCoarsePublisher;
    OptimizationScheduler weakerCoarseScheduler;
    BasicTrackingPipelineOptions weakerCoarseOptions;
    weakerCoarseOptions.preferTsdfRaycastReference = true;
    BasicTrackingPipeline weakerCoarsePipeline(
        acceptingPreprocess,
        acceptingQuality,
        weakerCoarseReference,
        weakerCoarseAligner,
        weakerCoarsePrior,
        weakerCoarseInitializer,
        weakerCoarseFineAligner,
        acceptingValidator,
        acceptingReloc,
        weakerCoarseCommit,
        weakerCoarseMetrics,
        weakerCoarsePublisher,
        weakerCoarseScheduler,
        nullptr,
        weakerCoarseOptions);
    auto weakerCoarseFirst = weakerCoarsePipeline.process(pipelineInput);
    assert(weakerCoarseFirst);
    auto weakerCoarseSecond = weakerCoarsePipeline.process(pipelineInput);
    assert(weakerCoarseSecond);
    assert(weakerCoarseSecond.value.decision.type ==
           TrackingDecisionType::Accepted);
    assert(weakerCoarseFineAligner.requests.size() == 2);
    assert(weakerCoarseFineAligner.requests[1].initialFromCoarseAlignment);
    assert(std::abs(weakerCoarseSecond.value.decision.pose(0, 3) -
                    weakerCoarseAligner.poseX) < 0.001F);
    assert(weakerCoarseMetrics.frameSummaries()[1].coarseAttempted);
    assert(weakerCoarseMetrics.frameSummaries()[1].coarseUsed);
    assert(weakerCoarseMetrics.frameSummaries()[1].finalAttemptKind == 0);

    SourceEchoReferenceProvider weakerCoarseCvReference;
    ConstantVelocityMotionPriorEstimator weakerCoarseCvPrior;
    StaticCoarseAligner weakerCoarseCvAligner;
    weakerCoarseCvAligner.poseX = 8.5F;
    weakerCoarseCvAligner.confidence = 0.95;
    HighestConfidencePoseInitializer weakerCoarseCvInitializer;
    SlightlyWorseCoarseVsPriorFineAligner weakerCoarseCvFineAligner;
    InMemoryFrameHistory weakerCoarseCvHistory;
    HistoryStateCommitStage weakerCoarseCvCommit(weakerCoarseCvHistory);
    CollectingTrackingMetricsSink weakerCoarseCvMetrics;
    CollectingResultPublisher weakerCoarseCvPublisher;
    OptimizationScheduler weakerCoarseCvScheduler;
    BasicTrackingPipelineOptions weakerCoarseCvOptions;
    weakerCoarseCvOptions.preferTsdfRaycastReference = true;
    BasicTrackingPipeline weakerCoarseCvPipeline(
        acceptingPreprocess,
        acceptingQuality,
        weakerCoarseCvReference,
        weakerCoarseCvAligner,
        weakerCoarseCvPrior,
        weakerCoarseCvInitializer,
        weakerCoarseCvFineAligner,
        acceptingValidator,
        acceptingReloc,
        weakerCoarseCvCommit,
        weakerCoarseCvMetrics,
        weakerCoarseCvPublisher,
        weakerCoarseCvScheduler,
        nullptr,
        weakerCoarseCvOptions);
    auto weakerCoarseCvFirst = weakerCoarseCvPipeline.process(pipelineInput);
    assert(weakerCoarseCvFirst);
    auto weakerCoarseCvSecond = weakerCoarseCvPipeline.process(pipelineInput);
    assert(weakerCoarseCvSecond);
    assert(weakerCoarseCvSecond.value.decision.type ==
           TrackingDecisionType::Accepted);
    assert(weakerCoarseCvFineAligner.requests.size() == 2);
    assert(weakerCoarseCvFineAligner.requests[1].initialFromCoarseAlignment);
    assert(std::abs(weakerCoarseCvSecond.value.decision.pose(0, 3) -
                    weakerCoarseCvAligner.poseX) < 0.001F);
    assert(weakerCoarseCvMetrics.frameSummaries()[1].coarseUsed);
    assert(weakerCoarseCvMetrics.frameSummaries()[1].finalAttemptKind == 0);

    OrderedRaycastReferenceProvider arbiterLockedReference;
    arbiterLockedReference.validCount = 2400;
    arbiterLockedReference.sourceValidCount = 48000;
    arbiterLockedReference.overlap = 0.90;
    ArbiterPriorHypothesisMotionPriorEstimator arbiterLockedPrior;
    StaticCoarseAligner arbiterLockedCoarse;
    arbiterLockedCoarse.poseX = 0.0F;
    arbiterLockedCoarse.confidence = 0.95;
    HighestConfidencePoseInitializer arbiterLockedInitializer;
    ArbiterPriorHypothesisFineAligner arbiterLockedFineAligner;
    InMemoryFrameHistory arbiterLockedHistory;
    HistoryStateCommitStage arbiterLockedCommit(arbiterLockedHistory);
    CollectingTrackingMetricsSink arbiterLockedMetrics;
    CollectingResultPublisher arbiterLockedPublisher;
    OptimizationScheduler arbiterLockedScheduler;
    BasicTrackingPipelineOptions arbiterLockedOptions;
    arbiterLockedOptions.preferTsdfRaycastReference = true;
    arbiterLockedOptions.usePrimaryCoarseArbiter = true;
    BasicTrackingPipeline arbiterLockedPipeline(
        acceptingPreprocess,
        acceptingQuality,
        arbiterLockedReference,
        arbiterLockedCoarse,
        arbiterLockedPrior,
        arbiterLockedInitializer,
        arbiterLockedFineAligner,
        acceptingValidator,
        acceptingReloc,
        arbiterLockedCommit,
        arbiterLockedMetrics,
        arbiterLockedPublisher,
        arbiterLockedScheduler,
        nullptr,
        arbiterLockedOptions);
    arbiterLockedReference.orderedFrame = pipelineInput.frame;
    auto arbiterLockedFirst =
        arbiterLockedPipeline.process(pipelineInput);
    assert(arbiterLockedFirst);
    assert(arbiterLockedCoarse.requests.size() == 1);
    arbiterLockedCoarse.requests.clear();
    arbiterLockedFineAligner.requests.clear();

    SurfaceFrameDescriptor arbiterLockedNextDescriptor;
    arbiterLockedNextDescriptor.frameId =
        pipelineInput.frame->frameId() + 1;
    arbiterLockedNextDescriptor.timestampNs =
        pipelineInput.frame->timestampNs() + 1000000;
    arbiterLockedNextDescriptor.extent = pipelineInput.frame->extent();
    arbiterLockedNextDescriptor.camera = pipelineInput.frame->camera();
    arbiterLockedNextDescriptor.residency = FrameResidency::HostOnly;
    arbiterLockedNextDescriptor.source.kind = SurfaceSourceKind::Synthetic;
    SurfaceFrame arbiterLockedNextFrame(arbiterLockedNextDescriptor);
    TrackingPipelineInput arbiterLockedNextInput;
    arbiterLockedNextInput.frame = &arbiterLockedNextFrame;
    arbiterLockedNextInput.context = context;
    arbiterLockedReference.orderedFrame = &arbiterLockedNextFrame;
    auto arbiterLockedSecond =
        arbiterLockedPipeline.process(arbiterLockedNextInput);
    assert(arbiterLockedSecond);
    assert(arbiterLockedSecond.value.decision.type ==
           TrackingDecisionType::Accepted);
    assert(arbiterLockedCoarse.requests.empty());
    assert(arbiterLockedFineAligner.requests.size() == 1);
    assert(arbiterLockedFineAligner.requests.back().priorSource ==
           MotionPriorSource::ConstantVelocity);
    assert(std::abs(arbiterLockedSecond.value.decision.pose(0, 3) -
                    0.5F) < 0.001F);
    assert(arbiterLockedMetrics.frameSummaries()[1]
               .primaryCoarseArbiterBypassed);
    assert(!arbiterLockedMetrics.frameSummaries()[1].coarseAttempted);
    assert(!arbiterLockedMetrics.frameSummaries()[1].coarseUsed);
    assert(arbiterLockedMetrics.frameSummaries()[1].priorSource ==
           MotionPriorSource::ConstantVelocity);
    assert(arbiterLockedMetrics.frameSummaries()[1].finalAttemptKind == 0);
    assert(arbiterLockedPipeline.runtimeSummary()
               .primaryCoarseArbiterPriorHypothesisSkippedCount == 1);

    SourceEchoReferenceProvider particleFailureReference;
    ParticleAndCvMotionPriorEstimator particleFailurePrior;
    HighestConfidencePoseInitializer particleFailureInitializer;
    ParticleLegacyIcpFailureCvSuccessFineAligner particleFailureAligner;
    InMemoryFrameHistory particleFailureHistory;
    HistoryStateCommitStage particleFailureCommit(particleFailureHistory);
    CollectingTrackingMetricsSink particleFailureMetrics;
    CollectingResultPublisher particleFailurePublisher;
    OptimizationScheduler particleFailureScheduler;
    BasicTrackingPipelineOptions particleFailureOptions;
    particleFailureOptions.preferTsdfRaycastReference = true;
    BasicTrackingPipeline particleFailurePipeline(
        acceptingPreprocess,
        acceptingQuality,
        particleFailureReference,
        rejectingCoarseAligner,
        particleFailurePrior,
        particleFailureInitializer,
        particleFailureAligner,
        acceptingValidator,
        acceptingReloc,
        particleFailureCommit,
        particleFailureMetrics,
        particleFailurePublisher,
        particleFailureScheduler,
        nullptr,
        particleFailureOptions);
    auto particleFailureFirst = particleFailurePipeline.process(pipelineInput);
    assert(particleFailureFirst);
    auto particleFailureSecond = particleFailurePipeline.process(pipelineInput);
    assert(!particleFailureSecond ||
           particleFailureSecond.value.decision.type !=
               TrackingDecisionType::Accepted);
    assert(particleFailureAligner.requests.size() == 2);
    assert(particleFailureAligner.requests.back().referenceSource ==
           ReferenceSource::TsdfRaycast);
    assert(particleFailureAligner.requests.back().priorSource ==
           MotionPriorSource::ParticleFallback);
}

} // namespace aidite::slam::tracking_v3::tests
