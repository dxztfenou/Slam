#include "TrackingV3RejectingComponents.h"
#include "TrackingV3RelocPipelineContract.h"

#include "TrackingV3/Align/FineAligner.h"
#include "TrackingV3/Backend/ComputeBackend.h"
#include "TrackingV3/Commit/HistoryStateCommitStage.h"
#include "TrackingV3/History/InMemoryFrameHistory.h"
#include "TrackingV3/Init/PoseInitializer.h"
#include "TrackingV3/Map/PointCloudSurfaceMap.h"
#include "TrackingV3/Metrics/CollectingTrackingMetricsSink.h"
#include "TrackingV3/Optimization/OptimizationScheduler.h"
#include "TrackingV3/Pipeline/BasicTrackingPipeline.h"
#include "TrackingV3/Preprocess/PreprocessStage.h"
#include "TrackingV3/Prior/MotionPriorEstimator.h"
#include "TrackingV3/Publish/CollectingResultPublisher.h"
#include "TrackingV3/Quality/FrameQualityEvaluator.h"
#include "TrackingV3/Recovery/ReLOCAdapter.h"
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
#include <utility>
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

class CountingSurfaceMap final : public SurfaceMap {
public:
    SurfaceMapBackendKind backendKind() const noexcept override
    {
        return backendKindValue;
    }

    const char* name() const noexcept override
    {
        return "CountingSurfaceMap";
    }

    TrackingResult<SurfaceMapUpdateResult> integrate(
        const SurfaceMapIntegrationRequest& request) override
    {
        ++integrateCount;
        if (failIntegration) {
            return TrackingResult<SurfaceMapUpdateResult>::failure(
                TrackingStatusCode::ComputeFailed,
                name(),
                "injected projection integration failure");
        }
        integratedFrameIds.push_back(
            request.frame != nullptr ? request.frame->frameId() : -1);
        integrationModes.push_back(request.integrationMode);
        refreshReferenceGuideFlags.push_back(request.refreshReferenceGuide);
        SurfaceMapUpdateResult result;
        result.backendKind = backendKind();
        result.status = TrackingStatusCode::Ok;
        result.frameId = integratedFrameIds.back();
        result.integrated =
            request.integrationMode !=
            SurfaceMapIntegrationMode::ReferenceOnlyProvisional;
        result.integratedPointCount = request.frameValidPointCount;
        result.totalPointCount = request.frameTotalPointCount;
        return TrackingResult<SurfaceMapUpdateResult>::success(result);
    }

    TrackingResult<SurfaceMapReferenceResult> buildReference(
        const SurfaceMapReferenceRequest& request) override
    {
        ++buildReferenceCount;
        lastReferenceSource = request.referenceSource;
        lastRequireNativeLegacyReference = request.requireNativeLegacyReference;
        SurfaceMapReferenceResult result;
        result.backendKind = backendKind();
        result.status = TrackingStatusCode::Ok;
        result.reference.frameId = request.frameId;
        result.reference.source = request.referenceSource;
        result.reference.quality.validCount = 128;
        result.reference.quality.overlap = 0.82;
        return TrackingResult<SurfaceMapReferenceResult>::success(result);
    }

    TrackingResult<SurfaceMapMeshResult> extractMesh() override
    {
        ++extractMeshCount;
        SurfaceMapMeshResult result;
        result.backendKind = backendKind();
        result.status = TrackingStatusCode::Ok;
        result.integratedFrameCount = integrateCount;
        result.vertices.emplace_back(0.0F, 0.0F, 0.0F);
        result.vertices.emplace_back(1.0F, 0.0F, 0.0F);
        result.vertices.emplace_back(0.0F, 1.0F, 0.0F);
        result.faces.emplace_back(0, 1, 2);
        return TrackingResult<SurfaceMapMeshResult>::success(std::move(result));
    }

    int integrateCount = 0;
    int extractMeshCount = 0;
    int buildReferenceCount = 0;
    ReferenceSource lastReferenceSource = ReferenceSource::None;
    bool lastRequireNativeLegacyReference = false;
    SurfaceMapBackendKind backendKindValue = SurfaceMapBackendKind::PointCloud;
    std::vector<int> integratedFrameIds;
    std::vector<SurfaceMapIntegrationMode> integrationModes;
    std::vector<bool> refreshReferenceGuideFlags;
    bool failIntegration = false;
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
    target.frame = SurfaceFrame(
        descriptor,
        std::shared_ptr<const void>(&target, [](const void*) noexcept {}));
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
    assert(target.frame.captureStorage(
               std::shared_ptr<const void>(&target, [](const void*) noexcept {})) ==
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

class LegacyIcpFailureFineAligner final : public FineAligner {
public:
    TrackingResult<AlignmentResult> align(const AlignmentRequest& request) override
    {
        requests.push_back(request);
        AlignmentResult result;
        result.frameId = request.frameId;
        result.status = TrackingStatusCode::Ok;
        result.pose = request.initialPose;
        result.poseValid = request.initialPoseValid;
        result.residual = 0.10;
        result.overlap = 0.80;
        result.correspondenceCount = 512;
        result.iterationCount = 4;
        result.confidence = 0.85;
        result.stable = true;
        if (request.diagnoseLegacyIcpReferenceAlignment) {
            result.legacyIcpAttempted = true;
            result.legacyIcpFailed = true;
            result.legacyIcpRetVal = 7;
            result.legacyIcpCandidateValid = false;
            result.legacyIcpCandidateResidual = 0.0;
            result.legacyIcpCandidateOverlap = 0.0;
            result.legacyIcpCandidateCorrespondenceCount = 0;
            result.legacyIcpFixedValidCount = 12000;
            result.legacyIcpMovingValidCount = 11800;
        }
        return TrackingResult<AlignmentResult>::success(result);
    }

    std::vector<AlignmentRequest> requests;
};

class PoseReturningReLOCAdapter final : public ReLOCAdapter {
public:
    TrackingResult<ReLOCResult> tryRecover(const ReLOCRequest& request) override
    {
        requests.push_back(request);
        ReLOCResult result;
        result.frameId = request.frameId;
        result.status = TrackingStatusCode::Ok;
        result.accepted = false;
        const Eigen::Matrix4f candidatePose = [] {
            Eigen::Matrix4f pose = Eigen::Matrix4f::Identity();
            pose(0, 3) = 9.0F;
            return pose;
        }();
        result.pose = Eigen::Matrix4f::Identity();
        result.poseValid = false;
        result.residual = 0.02;
        result.overlap = 0.80;
        result.correspondenceCount = 2400;
        result.candidateCount = 1;
        result.selectedCandidateSource = ReLOCCandidateSource::None;
        result.selectedDelta = 4.0;
        result.failureStage = ReLOCFailureStage::FineAlignment;
        result.mapMeshVertexCount = 1000;
        result.mapMeshFaceCount = 500;
        result.frameMeshVertexCount = 320;
        result.frameMeshFaceCount = 240;
        result.frameMeshDiagnostics.inputPointSlotCount = 169600;
        result.frameMeshDiagnostics.inputPositionFingerprint = 101U;
        result.frameMeshDiagnostics.tsdfLeafCount = 4096;
        result.frameMeshDiagnostics.tsdfLeafDataSetFingerprint = 202U;
        result.frameMeshDiagnostics.rawMeshTriangleSetFingerprint = 303U;
        result.frameMeshDiagnostics.canonicalMeshTriangleOrderFingerprint =
            404U;
        result.rawFeature.mapMeshVertexOrderFingerprint = 505U;
        result.rawFeature.mapFeaturePositionOrderHash = 606U;
        result.rawFeature.frameFeatureReferenceFrameOrderHash = 707U;
        result.rawFeature.mapDescriptorValueOrderHash = 808U;
        result.rawFeature.frameDescriptorValueOrderHash = 909U;
        result.referenceValidCount = 640;
        result.referenceOverlap = 0.75;
        result.coarseResidual = 0.05;
        result.coarseCorrespondenceCount = 320;
        result.fineCandidateValid = true;
        result.fineRetVal = 0;
        result.featurePoseFine.attempted = true;
        result.featurePoseFine.candidateValid = true;
        result.featurePoseFine.firstCorrespondenceCount = 777;
        result.featurePoseFine.finalCorrespondenceCount = 666;
        result.featurePoseFine.coreRetVal = 0;
        result.featurePoseFine.postCheckRetVal = 0;
        result.featurePoseFine.retVal = 0;
        result.featurePoseFine.exitCause =
            ReLOCFineIcpExitCause::CandidateFacts;
        result.featurePoseFine.worldPose = Eigen::Matrix4f::Identity();
        result.featurePoseFine.worldPose(0, 3) = 37.0F;
        result.featurePoseFine.worldPoseValid = true;
        ReLOCCandidate fineCandidate;
        fineCandidate.frameId = request.frameId;
        fineCandidate.source = ReLOCCandidateSource::FineAlignment;
        fineCandidate.stage = ReLOCFailureStage::FineAlignment;
        fineCandidate.status = TrackingStatusCode::Ok;
        fineCandidate.pose = candidatePose;
        fineCandidate.poseValid = true;
        fineCandidate.residual = result.residual;
        fineCandidate.overlap = result.overlap;
        fineCandidate.correspondenceCount = result.correspondenceCount;
        fineCandidate.candidateValid = true;
        fineCandidate.retVal = result.fineRetVal;
        fineCandidate.selectedDelta = result.selectedDelta;
        fineCandidate.selectable = true;
        result.candidates.push_back(fineCandidate);
        result.selectedDelta = 0.0;
        result.log.event = ReLOCLogEvent::RecoveryRequested;
        result.log.frameId = request.frameId;
        result.log.triggerReason = request.triggerReason;
        result.log.candidateCount = 1;
        result.log.selectedCandidateSource = ReLOCCandidateSource::None;
        result.log.selectedDelta = 0.0;
        result.log.status = TrackingStatusCode::Ok;
        return TrackingResult<ReLOCResult>::success(result);
    }

    std::vector<ReLOCRequest> requests;
};

class CandidateSurfaceReLOCAdapter final : public ReLOCAdapter {
public:
    TrackingResult<ReLOCResult> tryRecover(const ReLOCRequest& request) override
    {
        requests.push_back(request);

        ReLOCResult result;
        result.frameId = request.frameId;
        result.status = TrackingStatusCode::ComputeFailed;
        result.accepted = false;
        result.candidateCount = 3;
        result.failureStage = ReLOCFailureStage::FineAlignment;
        result.log.event = ReLOCLogEvent::RecoveryRejected;
        result.log.frameId = request.frameId;
        result.log.triggerReason = request.triggerReason;
        result.log.candidateCount = 3;
        result.log.status = TrackingStatusCode::ComputeFailed;

        ReLOCCandidate featurePose;
        featurePose.frameId = request.frameId;
        featurePose.source = ReLOCCandidateSource::FeaturePose;
        featurePose.stage = ReLOCFailureStage::FeatureReLOC;
        featurePose.status = TrackingStatusCode::Ok;
        featurePose.pose = Eigen::Matrix4f::Identity();
        featurePose.pose(0, 3) = 7.0F;
        featurePose.poseValid = true;
        featurePose.candidateValid = true;
        featurePose.selectable = false;
        result.candidates.push_back(featurePose);

        ReLOCCandidate weakFinePose;
        weakFinePose.frameId = request.frameId;
        weakFinePose.source = ReLOCCandidateSource::FineAlignment;
        weakFinePose.stage = ReLOCFailureStage::FineAlignment;
        weakFinePose.status = TrackingStatusCode::Ok;
        weakFinePose.pose = Eigen::Matrix4f::Identity();
        weakFinePose.pose(0, 3) = 10.0F;
        weakFinePose.poseValid = true;
        weakFinePose.residual = 0.050;
        weakFinePose.overlap = 0.50;
        weakFinePose.correspondenceCount = 400;
        weakFinePose.candidateValid = true;
        weakFinePose.retVal = 0;
        weakFinePose.selectedDelta = 3.0;
        weakFinePose.selectable = true;
        result.candidates.push_back(weakFinePose);

        ReLOCCandidate finePose;
        finePose.frameId = request.frameId;
        finePose.source = ReLOCCandidateSource::FineAlignment;
        finePose.stage = ReLOCFailureStage::FineAlignment;
        finePose.status = TrackingStatusCode::Ok;
        finePose.pose = Eigen::Matrix4f::Identity();
        finePose.pose(0, 3) = 12.0F;
        finePose.poseValid = true;
        finePose.residual = 0.018;
        finePose.overlap = 0.82;
        finePose.correspondenceCount = 1800;
        finePose.candidateValid = true;
        finePose.retVal = 0;
        finePose.selectedDelta = 5.0;
        finePose.selectable = true;
        result.candidates.push_back(finePose);

        auto failure = TrackingResult<ReLOCResult>::failure(
            TrackingStatusCode::ComputeFailed,
            "CandidateSurfaceReLOCAdapter",
            "wrapper failure with selectable candidate");
        failure.value = std::move(result);
        return failure;
    }

    std::vector<ReLOCRequest> requests;
};

class AcceptedWithoutCandidatesReLOCAdapter final : public ReLOCAdapter {
public:
    TrackingResult<ReLOCResult> tryRecover(const ReLOCRequest& request) override
    {
        requests.push_back(request);
        ReLOCResult result;
        result.frameId = request.frameId;
        result.status = TrackingStatusCode::Ok;
        result.accepted = true;
        result.pose = Eigen::Matrix4f::Identity();
        result.pose(0, 3) = 15.0F;
        result.poseValid = true;
        result.residual = 0.01;
        result.overlap = 0.90;
        result.correspondenceCount = 2048;
        result.candidateCount = 0;
        result.failureStage = ReLOCFailureStage::Accepted;
        result.log.event = ReLOCLogEvent::RecoveryAccepted;
        result.log.frameId = request.frameId;
        result.log.triggerReason = request.triggerReason;
        result.log.status = TrackingStatusCode::Ok;
        return TrackingResult<ReLOCResult>::success(result);
    }

    std::vector<ReLOCRequest> requests;
};

class StageFailingReLOCAdapter final : public ReLOCAdapter {
public:
    StageFailingReLOCAdapter(TrackingStatusCode statusCode,
                             ReLOCFailureStage failureStage)
        : statusCode_(statusCode)
        , failureStage_(failureStage)
    {
    }

    TrackingResult<ReLOCResult> tryRecover(const ReLOCRequest& request) override
    {
        requests.push_back(request);
        ReLOCResult result;
        result.frameId = request.frameId;
        result.status = statusCode_;
        result.accepted = false;
        result.failureStage = failureStage_;
        result.log.event = ReLOCLogEvent::RecoveryRejected;
        result.log.frameId = request.frameId;
        result.log.triggerReason = request.triggerReason;
        result.log.status = statusCode_;
        auto failure = TrackingResult<ReLOCResult>::failure(
            statusCode_,
            "StageFailingReLOCAdapter",
            "injected ReLOC failure");
        failure.value = result;
        return failure;
    }

    std::vector<ReLOCRequest> requests;

private:
    TrackingStatusCode statusCode_ = TrackingStatusCode::NotImplemented;
    ReLOCFailureStage failureStage_ = ReLOCFailureStage::None;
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

class RecoverableRejectingPoseValidator final : public PoseValidator {
public:
    TrackingResult<TrackingDecision> decide(const ValidationInput& input) override
    {
        TrackingDecision decision;
        decision.frameId = input.frameId;
        decision.type = TrackingDecisionType::RejectedRecoverable;
        decision.reason = TrackingRiskReason::HighResidual;
        decision.pose = input.alignment.pose;
        decision.poseValid = input.alignment.poseValid;
        auto failure = TrackingResult<TrackingDecision>::failure(TrackingStatusCode::ComputeFailed,
                                                                 "RecoverableRejectingPoseValidator",
                                                                 "alignment rejected for high residual");
        failure.value = decision;
        return failure;
    }
};

} // namespace

void runTrackingV3RelocPipelineContract()
{
    const auto makeTranslationPose = [](float x) {
        Eigen::Matrix4f pose = Eigen::Matrix4f::Identity();
        pose(0, 3) = x;
        return pose;
    };
    const Eigen::Matrix4f featureWorldPose = makeTranslationPose(10.0F);
    const Eigen::Matrix4f raycastReferenceWorldPose =
        makeTranslationPose(20.0F);
    const Eigen::Matrix4f particleCurrentToReferencePose =
        makeTranslationPose(3.0F);
    const Eigen::Matrix4f particleWorldPose =
        raycastReferenceWorldPose * particleCurrentToReferencePose;
    const Eigen::Matrix4f fineCurrentToReferencePose =
        makeTranslationPose(4.0F);
    const Eigen::Matrix4f finalWorldPose =
        raycastReferenceWorldPose * fineCurrentToReferencePose;
    assert(std::abs(reLOCPoseDelta(featureWorldPose,
                                   raycastReferenceWorldPose)
                        .translationMm -
                    10.0) <
           0.001);
    assert(std::abs(reLOCPoseDelta(featureWorldPose, particleWorldPose)
                        .translationMm -
                    13.0) <
           0.001);
    assert(std::abs(reLOCPoseDelta(particleWorldPose, finalWorldPose)
                        .translationMm -
                    1.0) <
           0.001);
    assert(reLOCPoseDelta(
               fineCurrentToReferencePose,
               raycastReferenceWorldPose.inverse() * finalWorldPose)
               .translationMm <
           0.001);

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
    SourceEchoReferenceProvider relocPoseReference;
    AcceptingMotionPriorEstimator relocPosePrior;
    AcceptingFineAligner relocPoseAligner;
    RecoverableRejectingPoseValidator relocPoseValidator;
    PoseReturningReLOCAdapter relocPoseAdapter;
    assert(relocPoseAdapter.available());
    CountingSurfaceMap relocPoseSurfaceMap;
    InMemoryFrameHistory relocPoseHistory;
    HistoryStateCommitStage relocPoseCommit(relocPoseHistory);
    CollectingTrackingMetricsSink relocPoseMetrics;
    CollectingResultPublisher relocPosePublisher;
    OptimizationScheduler relocPoseScheduler;
    BasicTrackingPipelineOptions relocPoseOptions;
    relocPoseOptions.boundFeatureRelocToLostRecoveryEpisode = false;
    BasicTrackingPipeline relocPosePipeline(acceptingPreprocess,
                                            acceptingQuality,
                                            relocPoseReference,
                                            rejectingCoarseAligner,
                                            relocPosePrior,
                                            acceptingInitializer,
                                            relocPoseAligner,
                                            relocPoseValidator,
                                            relocPoseAdapter,
                                            relocPoseCommit,
                                            relocPoseMetrics,
                                            relocPosePublisher,
                                            relocPoseScheduler,
                                            &relocPoseSurfaceMap,
                                            relocPoseOptions);
    auto relocPoseResult = relocPosePipeline.process(pipelineInput);
    assert(relocPoseResult);
    assert(relocPoseResult.value.decision.type == TrackingDecisionType::Accepted);
    assert(std::abs(relocPoseResult.value.decision.pose(0, 3) - 9.0F) < 0.001F);
    assert(relocPoseHistory.size() == 1);
    assert(std::abs(relocPoseHistory.records().front().pose(0, 3) - 9.0F) <
           0.001F);
    assert(relocPoseAdapter.requests.size() == 1);
    assert(relocPoseAdapter.requests.front().frame == pipelineInput.frame);
    assert(relocPoseAdapter.requests.front().surfaceMap ==
           &relocPoseSurfaceMap);
    assert(relocPoseAdapter.requests.front().triggerReason ==
           TrackingRiskReason::HighResidual);
    assert(relocPoseAdapter.requests.front().rejectedPoseValid);
    assert(relocPoseMetrics.frameSummaryCount() == 1);
    assert(relocPoseMetrics.frameSummaries().front().preRelocDecisionType ==
           TrackingDecisionType::RejectedRecoverable);
    assert(relocPoseMetrics.frameSummaries().front().priorSource ==
           MotionPriorSource::Reloc);
    assert(std::abs(relocPoseMetrics.frameSummaries().front().residual - 0.02) <
           0.001);
    assert(relocPoseMetrics.frameSummaries().front().correspondenceCount ==
           2400);
    assert(relocPoseMetrics.frameSummaries().front().relocFeaturePoseFine
               .attempted);
    assert(relocPoseMetrics.frameSummaries().front().relocFeaturePoseFine
               .candidateValid);
    assert(relocPoseMetrics.frameSummaries().front().relocFeaturePoseFine
               .firstCorrespondenceCount == 777);
    assert(relocPoseMetrics.frameSummaries().front().relocFeaturePoseFine
               .worldPoseValid);
    assert(std::abs(relocPoseMetrics.frameSummaries()
                        .front()
                        .relocFeaturePoseFine.worldPose(0, 3) -
                    37.0F) < 0.001F);

    SourceEchoReferenceProvider candidateRelocReference;
    AcceptingMotionPriorEstimator candidateRelocPrior;
    AcceptingFineAligner candidateRelocAligner;
    RecoverableRejectingPoseValidator candidateRelocValidator;
    CandidateSurfaceReLOCAdapter candidateRelocAdapter;
    CountingSurfaceMap candidateRelocSurfaceMap;
    InMemoryFrameHistory candidateRelocHistory;
    HistoryStateCommitStage candidateRelocCommit(candidateRelocHistory);
    CollectingTrackingMetricsSink candidateRelocMetrics;
    CollectingResultPublisher candidateRelocPublisher;
    OptimizationScheduler candidateRelocScheduler;
    BasicTrackingPipelineOptions candidateRelocOptions;
    candidateRelocOptions.boundFeatureRelocToLostRecoveryEpisode = false;
    BasicTrackingPipeline candidateRelocPipeline(
        acceptingPreprocess,
        acceptingQuality,
        candidateRelocReference,
        rejectingCoarseAligner,
        candidateRelocPrior,
        acceptingInitializer,
        candidateRelocAligner,
        candidateRelocValidator,
        candidateRelocAdapter,
        candidateRelocCommit,
        candidateRelocMetrics,
        candidateRelocPublisher,
        candidateRelocScheduler,
        &candidateRelocSurfaceMap,
        candidateRelocOptions);
    auto candidateRelocResult = candidateRelocPipeline.process(pipelineInput);
    assert(candidateRelocResult);
    assert(candidateRelocResult.value.decision.type ==
           TrackingDecisionType::Accepted);
    assert(std::abs(candidateRelocResult.value.decision.pose(0, 3) - 12.0F) <
           0.001F);
    assert(candidateRelocHistory.size() == 1);
    assert(std::abs(candidateRelocHistory.records().front().pose(0, 3) -
                    12.0F) < 0.001F);
    assert(candidateRelocAdapter.requests.size() == 1);
    assert(candidateRelocMetrics.frameSummaries().front().relocAccepted);
    assert(candidateRelocMetrics.frameSummaries().front().relocFailureStage ==
           ReLOCFailureStage::Accepted);
    assert(candidateRelocMetrics.frameSummaries().front().relocCandidateCount ==
           3);
    assert(candidateRelocMetrics.frameSummaries()
               .front()
               .relocSelectedCandidateSource ==
           ReLOCCandidateSource::FineAlignment);
    assert(std::abs(candidateRelocMetrics.frameSummaries().front()
                        .relocFineResidual -
                    0.018) < 0.001);
    assert(candidateRelocMetrics.frameSummaries().front()
               .relocFineCorrespondenceCount == 1800);
    assert(candidateRelocMetrics.frameSummaries().front().priorSource ==
           MotionPriorSource::Reloc);

    SourceEchoReferenceProvider noCandidateRelocReference;
    AcceptingMotionPriorEstimator noCandidateRelocPrior;
    AcceptingFineAligner noCandidateRelocAligner;
    RecoverableRejectingPoseValidator noCandidateRelocValidator;
    AcceptedWithoutCandidatesReLOCAdapter noCandidateRelocAdapter;
    CountingSurfaceMap noCandidateRelocSurfaceMap;
    InMemoryFrameHistory noCandidateRelocHistory;
    HistoryStateCommitStage noCandidateRelocCommit(noCandidateRelocHistory);
    CollectingTrackingMetricsSink noCandidateRelocMetrics;
    CollectingResultPublisher noCandidateRelocPublisher;
    OptimizationScheduler noCandidateRelocScheduler;
    BasicTrackingPipelineOptions noCandidateRelocOptions;
    noCandidateRelocOptions.boundFeatureRelocToLostRecoveryEpisode = false;
    BasicTrackingPipeline noCandidateRelocPipeline(
        acceptingPreprocess,
        acceptingQuality,
        noCandidateRelocReference,
        rejectingCoarseAligner,
        noCandidateRelocPrior,
        acceptingInitializer,
        noCandidateRelocAligner,
        noCandidateRelocValidator,
        noCandidateRelocAdapter,
        noCandidateRelocCommit,
        noCandidateRelocMetrics,
        noCandidateRelocPublisher,
        noCandidateRelocScheduler,
        &noCandidateRelocSurfaceMap,
        noCandidateRelocOptions);
    auto noCandidateRelocResult =
        noCandidateRelocPipeline.process(pipelineInput);
    assert(noCandidateRelocResult);
    assert(noCandidateRelocResult.value.decision.type ==
           TrackingDecisionType::Dropped);
    assert(noCandidateRelocResult.value.decision.reason ==
           TrackingRiskReason::RelocFailed);
    assert(noCandidateRelocHistory.size() == 0);
    assert(noCandidateRelocAdapter.requests.size() == 1);
    assert(noCandidateRelocMetrics.frameSummaries().front().relocAttempted);
    assert(!noCandidateRelocMetrics.frameSummaries().front().relocAccepted);
    assert(noCandidateRelocMetrics.frameSummaries().front()
               .relocFailureStage == ReLOCFailureStage::FineAlignment);
    assert(noCandidateRelocMetrics.frameSummaries()
               .front()
               .relocSelectedCandidateSource ==
           ReLOCCandidateSource::None);

    SourceEchoReferenceProvider deferredRelocReference;
    AcceptingMotionPriorEstimator deferredRelocPrior;
    AcceptingFineAligner deferredRelocAligner;
    RecoverableRejectingPoseValidator deferredRelocValidator;
    PoseReturningReLOCAdapter deferredRelocAdapter;
    CountingSurfaceMap deferredRelocSurfaceMap;
    InMemoryFrameHistory deferredRelocHistory;
    HistoryStateCommitStage deferredRelocCommit(deferredRelocHistory);
    CollectingTrackingMetricsSink deferredRelocMetrics;
    CollectingResultPublisher deferredRelocPublisher;
    OptimizationScheduler deferredRelocScheduler;
    BasicTrackingPipeline deferredRelocPipeline(acceptingPreprocess,
                                                acceptingQuality,
                                                deferredRelocReference,
                                                rejectingCoarseAligner,
                                                deferredRelocPrior,
                                                acceptingInitializer,
                                                deferredRelocAligner,
                                                deferredRelocValidator,
                                                deferredRelocAdapter,
                                                deferredRelocCommit,
                                                deferredRelocMetrics,
                                                deferredRelocPublisher,
                                                deferredRelocScheduler,
                                                &deferredRelocSurfaceMap);
    auto deferredRelocResult = deferredRelocPipeline.process(pipelineInput);
    assert(deferredRelocResult);
    assert(deferredRelocResult.value.decision.type ==
           TrackingDecisionType::RejectedRecoverable);
    assert(deferredRelocAdapter.requests.empty());
    assert(deferredRelocPipeline.runtimeSummary()
               .featureRelocAttemptDeferredCount == 1);
    assert(deferredRelocPipeline.runtimeSummary()
               .featureRelocAttemptAllowedCount == 0);

    const auto makeRecoverableRelocDecision = [] {
        TrackingPipelineResult result;
        result.frameId = 211;
        result.status = TrackingStatusCode::Ok;
        result.completed = true;
        result.decision.frameId = 211;
        result.decision.type = TrackingDecisionType::RejectedRecoverable;
        result.decision.reason = TrackingRiskReason::HighResidual;
        result.decision.pose = Eigen::Matrix4f::Identity();
        result.decision.poseValid = true;
        return result;
    };
    const auto makeRelocQuality = [](std::size_t validPointCount) {
        FrameQuality quality;
        quality.frameId = 211;
        quality.status = TrackingStatusCode::Ok;
        quality.reason = FrameQualityReason::None;
        quality.validPointCount = validPointCount;
        quality.totalPointCount = validPointCount;
        quality.validRatio = 1.0;
        quality.depthCoverage = 1.0;
        quality.normalCoverage = 1.0;
        return quality;
    };
    const auto makeRelocAlignmentRequest = [] {
        AlignmentRequest request;
        request.frameId = 211;
        request.referenceSource = ReferenceSource::TsdfRaycast;
        request.priorSource = MotionPriorSource::ParticleFallback;
        return request;
    };
    const auto makeRelocAlignmentResult = [] {
        AlignmentResult result;
        result.frameId = 211;
        result.status = TrackingStatusCode::Ok;
        result.pose = Eigen::Matrix4f::Identity();
        result.poseValid = true;
        return result;
    };

    ReLOCRecoveryWorkflowOptions episodeOptions;
    episodeOptions.boundFeatureRelocToLostRecoveryEpisode = true;
    episodeOptions.legacyIcpFailureRelocThreshold = 2;
    episodeOptions.legacyIcpFailureRelocMinValidPoints = 10000U;
    TrackingAcceptedState episodeAccepted;
    episodeAccepted.frameId = 207;
    episodeAccepted.poseValid = true;

    const auto runEpisodeReloc =
        [&](ReLOCRecoveryWorkflow& workflow,
            TrackingModeStateMachine& modeState,
            const FrameQuality& quality,
            BasicTrackingPipelineRuntimeSummary& runtimeSummary,
            TrackingPipelineResult& pipelineResult,
            AlignmentRequest& alignmentRequest,
            AlignmentResult& alignmentResult) {
            TrackingStatusCode firstFailure = TrackingStatusCode::Ok;
            return workflow.execute({
                211,
                nullptr,
                nullptr,
                quality,
                episodeOptions,
                episodeAccepted,
                modeState,
                pipelineResult,
                firstFailure,
                runtimeSummary,
                nullptr,
                alignmentRequest,
                alignmentResult});
        };

    StageFailingReLOCAdapter meshFailingReloc(
        TrackingStatusCode::InvalidInput,
        ReLOCFailureStage::FrameMesh);
    ReLOCRecoveryWorkflow meshFailureWorkflow(meshFailingReloc);
    TrackingModeStateMachine meshFailureModeState;
    meshFailureModeState.recordFeatureRelocFailure(207);
    meshFailureModeState.recordFeatureRelocFailure(207);
    BasicTrackingPipelineRuntimeSummary meshFailureRuntime;

    const FrameQuality lowRelocQuality = makeRelocQuality(3000U);
    TrackingPipelineResult lowQualityResult = makeRecoverableRelocDecision();
    AlignmentRequest lowQualityRequest = makeRelocAlignmentRequest();
    AlignmentResult lowQualityAlignment = makeRelocAlignmentResult();
    const auto lowQualityOutcome = runEpisodeReloc(meshFailureWorkflow,
                                                   meshFailureModeState,
                                                   lowRelocQuality,
                                                   meshFailureRuntime,
                                                   lowQualityResult,
                                                   lowQualityRequest,
                                                   lowQualityAlignment);
    assert(!lowQualityOutcome.attempted);
    assert(meshFailingReloc.requests.empty());
    assert(!meshFailureModeState.featureRelocAttemptedFor(207));
    assert(meshFailureRuntime.featureRelocAttemptDeferredCount == 1);

    const FrameQuality denseRelocQuality = makeRelocQuality(20000U);
    TrackingPipelineResult firstMeshFailureResult =
        makeRecoverableRelocDecision();
    AlignmentRequest firstMeshFailureRequest = makeRelocAlignmentRequest();
    AlignmentResult firstMeshFailureAlignment = makeRelocAlignmentResult();
    const auto firstMeshFailureOutcome =
        runEpisodeReloc(meshFailureWorkflow,
                        meshFailureModeState,
                        denseRelocQuality,
                        meshFailureRuntime,
                        firstMeshFailureResult,
                        firstMeshFailureRequest,
                        firstMeshFailureAlignment);
    assert(firstMeshFailureOutcome.attempted);
    assert(meshFailingReloc.requests.size() == 1);
    assert(!meshFailureModeState.featureRelocAttemptedFor(207));

    TrackingPipelineResult secondMeshFailureResult =
        makeRecoverableRelocDecision();
    AlignmentRequest secondMeshFailureRequest = makeRelocAlignmentRequest();
    AlignmentResult secondMeshFailureAlignment = makeRelocAlignmentResult();
    const auto secondMeshFailureOutcome =
        runEpisodeReloc(meshFailureWorkflow,
                        meshFailureModeState,
                        denseRelocQuality,
                        meshFailureRuntime,
                        secondMeshFailureResult,
                        secondMeshFailureRequest,
                        secondMeshFailureAlignment);
    assert(secondMeshFailureOutcome.attempted);
    assert(meshFailingReloc.requests.size() == 2);
    assert(!meshFailureModeState.featureRelocAttemptedFor(207));

    StageFailingReLOCAdapter referenceFailingReloc(
        TrackingStatusCode::InvalidInput,
        ReLOCFailureStage::RaycastReference);
    ReLOCRecoveryWorkflow referenceFailureWorkflow(referenceFailingReloc);
    TrackingModeStateMachine referenceFailureModeState;
    referenceFailureModeState.recordFeatureRelocFailure(207);
    referenceFailureModeState.recordFeatureRelocFailure(207);
    BasicTrackingPipelineRuntimeSummary referenceFailureRuntime;

    TrackingPipelineResult firstReferenceFailureResult =
        makeRecoverableRelocDecision();
    AlignmentRequest firstReferenceFailureRequest = makeRelocAlignmentRequest();
    AlignmentResult firstReferenceFailureAlignment = makeRelocAlignmentResult();
    const auto firstReferenceFailureOutcome =
        runEpisodeReloc(referenceFailureWorkflow,
                        referenceFailureModeState,
                        denseRelocQuality,
                        referenceFailureRuntime,
                        firstReferenceFailureResult,
                        firstReferenceFailureRequest,
                        firstReferenceFailureAlignment);
    assert(firstReferenceFailureOutcome.attempted);
    assert(referenceFailingReloc.requests.size() == 1);
    assert(!referenceFailureModeState.featureRelocAttemptedFor(207));

    TrackingPipelineResult secondReferenceFailureResult =
        makeRecoverableRelocDecision();
    AlignmentRequest secondReferenceFailureRequest = makeRelocAlignmentRequest();
    AlignmentResult secondReferenceFailureAlignment = makeRelocAlignmentResult();
    const auto secondReferenceFailureOutcome =
        runEpisodeReloc(referenceFailureWorkflow,
                        referenceFailureModeState,
                        denseRelocQuality,
                        referenceFailureRuntime,
                        secondReferenceFailureResult,
                        secondReferenceFailureRequest,
                        secondReferenceFailureAlignment);
    assert(secondReferenceFailureOutcome.attempted);
    assert(referenceFailingReloc.requests.size() == 2);
    assert(!referenceFailureModeState.featureRelocAttemptedFor(207));

    StageFailingReLOCAdapter fineFailingReloc(
        TrackingStatusCode::ComputeFailed,
        ReLOCFailureStage::FineAlignment);
    ReLOCRecoveryWorkflow fineFailureWorkflow(fineFailingReloc);
    TrackingModeStateMachine fineFailureModeState;
    fineFailureModeState.recordFeatureRelocFailure(207);
    fineFailureModeState.recordFeatureRelocFailure(207);
    BasicTrackingPipelineRuntimeSummary fineFailureRuntime;

    TrackingPipelineResult firstFineFailureResult =
        makeRecoverableRelocDecision();
    AlignmentRequest firstFineFailureRequest = makeRelocAlignmentRequest();
    AlignmentResult firstFineFailureAlignment = makeRelocAlignmentResult();
    const auto firstFineFailureOutcome =
        runEpisodeReloc(fineFailureWorkflow,
                        fineFailureModeState,
                        denseRelocQuality,
                        fineFailureRuntime,
                        firstFineFailureResult,
                        firstFineFailureRequest,
                        firstFineFailureAlignment);
    assert(firstFineFailureOutcome.attempted);
    assert(fineFailingReloc.requests.size() == 1);
    assert(!fineFailureModeState.featureRelocAttemptedFor(207));

    TrackingPipelineResult secondFineFailureResult =
        makeRecoverableRelocDecision();
    AlignmentRequest secondFineFailureRequest = makeRelocAlignmentRequest();
    AlignmentResult secondFineFailureAlignment = makeRelocAlignmentResult();
    const auto secondFineFailureOutcome =
        runEpisodeReloc(fineFailureWorkflow,
                        fineFailureModeState,
                        denseRelocQuality,
                        fineFailureRuntime,
                        secondFineFailureResult,
                        secondFineFailureRequest,
                        secondFineFailureAlignment);
    assert(secondFineFailureOutcome.attempted);
    assert(secondFineFailureOutcome.featureRelocAttemptSkippedCount == 0);
    assert(fineFailingReloc.requests.size() == 2);
    assert(!fineFailureModeState.featureRelocAttemptedFor(207));

    AcceptingFrameQualityEvaluator legacyIcpRelocQuality;
    legacyIcpRelocQuality.validPointCount = 20000U;
    legacyIcpRelocQuality.totalPointCount = 20000U;
    SourceEchoReferenceProvider legacyIcpRelocReference;
    AcceptingMotionPriorEstimator legacyIcpRelocPrior;
    LegacyIcpFailureFineAligner legacyIcpRelocAligner;
    AcceptingPoseValidator legacyIcpRelocValidator;
    PoseReturningReLOCAdapter legacyIcpRelocAdapter;
    InMemoryFrameHistory legacyIcpRelocHistory;
    HistoryStateCommitStage legacyIcpRelocCommit(legacyIcpRelocHistory);
    CollectingTrackingMetricsSink legacyIcpRelocMetrics;
    CollectingResultPublisher legacyIcpRelocPublisher;
    OptimizationScheduler legacyIcpRelocScheduler;
    BasicTrackingPipelineOptions legacyIcpRelocOptions;
    legacyIcpRelocOptions.diagnoseLegacyIcpReferenceForRelocTrigger = true;
    legacyIcpRelocOptions.triggerRelocOnSustainedLegacyIcpFailure = true;
    legacyIcpRelocOptions.legacyIcpFailureRelocThreshold = 1;
    legacyIcpRelocOptions.legacyIcpFailureRelocMinValidPoints = 10000U;
    BasicTrackingPipeline legacyIcpRelocPipeline(acceptingPreprocess,
                                                 legacyIcpRelocQuality,
                                                 legacyIcpRelocReference,
                                                 rejectingCoarseAligner,
                                                 legacyIcpRelocPrior,
                                                 acceptingInitializer,
                                                 legacyIcpRelocAligner,
                                                 legacyIcpRelocValidator,
                                                 legacyIcpRelocAdapter,
                                                 legacyIcpRelocCommit,
                                                 legacyIcpRelocMetrics,
                                                 legacyIcpRelocPublisher,
                                                 legacyIcpRelocScheduler,
                                                 nullptr,
                                                 legacyIcpRelocOptions);
    auto legacyIcpRelocFirst = legacyIcpRelocPipeline.process(pipelineInput);
    assert(legacyIcpRelocFirst);
    assert(legacyIcpRelocFirst.value.decision.type ==
           TrackingDecisionType::Accepted);
    assert(legacyIcpRelocAdapter.requests.empty());
    assert(legacyIcpRelocAligner.requests.size() == 1);
    assert(legacyIcpRelocAligner.requests.front()
               .diagnoseLegacyIcpReferenceAlignment);
    assert(legacyIcpRelocMetrics.frameSummaries().back()
               .legacyIcpRelocEligible);
    assert(legacyIcpRelocMetrics.frameSummaries().back()
               .legacyIcpFailureCount == 1);
    assert(!legacyIcpRelocMetrics.frameSummaries().back()
                .legacyIcpRelocTriggered);
    auto legacyIcpRelocSecond = legacyIcpRelocPipeline.process(pipelineInput);
    assert(legacyIcpRelocSecond);
    assert(legacyIcpRelocSecond.value.decision.type ==
           TrackingDecisionType::Accepted);
    assert(std::abs(legacyIcpRelocSecond.value.decision.pose(0, 3) - 9.0F) <
           0.001F);
    assert(legacyIcpRelocAdapter.requests.size() == 1);
    assert(legacyIcpRelocAdapter.requests.front()
               .triggeredBySustainedLegacyIcpFailure);
    assert(legacyIcpRelocAdapter.requests.front().triggerReason ==
           TrackingRiskReason::LegacyFailure);
    assert(legacyIcpRelocAdapter.requests.front().legacyIcpFailureCount == 2);
    assert(legacyIcpRelocAdapter.requests.front().legacyIcpRetVal == 7);
    assert(legacyIcpRelocAdapter.requests.front().legacyIcpFixedValidCount ==
           12000);
    assert(legacyIcpRelocMetrics.frameSummaries().back()
               .legacyIcpRelocTriggered);
    assert(legacyIcpRelocMetrics.frameSummaries().back().relocAttempted);
    assert(legacyIcpRelocMetrics.frameSummaries().back().relocAccepted);
    assert(legacyIcpRelocMetrics.frameSummaries().back().relocFailureStage ==
           ReLOCFailureStage::Accepted);
    assert(legacyIcpRelocMetrics.frameSummaries().back().relocCandidateCount ==
           1);
    assert(legacyIcpRelocMetrics.frameSummaries().back().relocMapMeshVertexCount ==
           1000);
    assert(legacyIcpRelocMetrics.frameSummaries().back().relocFrameMeshFaceCount ==
           240);
    assert(legacyIcpRelocMetrics.frameSummaries()
               .back()
               .relocFrameMeshDiagnostics.inputPointSlotCount == 169600);
    assert(legacyIcpRelocMetrics.frameSummaries()
               .back()
               .relocFrameMeshDiagnostics.tsdfLeafCount == 4096);
    assert(legacyIcpRelocMetrics.frameSummaries()
               .back()
               .relocFrameMeshDiagnostics.tsdfLeafDataSetFingerprint ==
           202U);
    assert(legacyIcpRelocMetrics.frameSummaries()
               .back()
               .relocFrameMeshDiagnostics
               .canonicalMeshTriangleOrderFingerprint == 404U);
    assert(legacyIcpRelocMetrics.frameSummaries()
               .back()
               .relocRawFeature.mapMeshVertexOrderFingerprint == 505U);
    assert(legacyIcpRelocMetrics.frameSummaries()
               .back()
               .relocRawFeature.mapFeaturePositionOrderHash == 606U);
    assert(legacyIcpRelocMetrics.frameSummaries()
               .back()
               .relocRawFeature.frameFeatureReferenceFrameOrderHash == 707U);
    assert(legacyIcpRelocMetrics.frameSummaries()
               .back()
               .relocRawFeature.mapDescriptorValueOrderHash == 808U);
    assert(legacyIcpRelocMetrics.frameSummaries()
               .back()
               .relocRawFeature.frameDescriptorValueOrderHash == 909U);
    assert(std::abs(legacyIcpRelocMetrics.frameSummaries().back()
                        .relocReferenceOverlap -
                    0.75) < 0.001);
    assert(std::abs(legacyIcpRelocMetrics.frameSummaries().back()
                        .relocCoarseResidual -
                    0.05) < 0.001);
    assert(legacyIcpRelocMetrics.frameSummaries().back().relocFineCandidateValid);
    assert(legacyIcpRelocMetrics.frameSummaries().back().relocFineRetVal == 0);
    assert(legacyIcpRelocMetrics.frameSummaries().back().preRelocDecisionType ==
           TrackingDecisionType::Accepted);
    assert(legacyIcpRelocMetrics.frameSummaries().back().priorSource ==
           MotionPriorSource::Reloc);

    LegacyIcpFailureFineAligner rejectingLegacyIcpRelocAligner;
    ContractRejectingReLOCAdapter rejectingLegacyIcpRelocAdapter;
    InMemoryFrameHistory rejectingLegacyIcpRelocHistory;
    HistoryStateCommitStage rejectingLegacyIcpRelocCommit(rejectingLegacyIcpRelocHistory);
    CollectingTrackingMetricsSink rejectingLegacyIcpRelocMetrics;
    CollectingResultPublisher rejectingLegacyIcpRelocPublisher;
    OptimizationScheduler rejectingLegacyIcpRelocScheduler;
    BasicTrackingPipeline rejectingLegacyIcpRelocPipeline(
        acceptingPreprocess,
        legacyIcpRelocQuality,
        legacyIcpRelocReference,
        rejectingCoarseAligner,
        legacyIcpRelocPrior,
        acceptingInitializer,
        rejectingLegacyIcpRelocAligner,
        legacyIcpRelocValidator,
        rejectingLegacyIcpRelocAdapter,
        rejectingLegacyIcpRelocCommit,
        rejectingLegacyIcpRelocMetrics,
        rejectingLegacyIcpRelocPublisher,
        rejectingLegacyIcpRelocScheduler,
        nullptr,
        legacyIcpRelocOptions);
    auto rejectingLegacyIcpRelocFirst =
        rejectingLegacyIcpRelocPipeline.process(pipelineInput);
    assert(rejectingLegacyIcpRelocFirst);
    auto rejectingLegacyIcpRelocSecond =
        rejectingLegacyIcpRelocPipeline.process(pipelineInput);
    assert(rejectingLegacyIcpRelocSecond);
    assert(rejectingLegacyIcpRelocSecond.value.decision.type ==
           TrackingDecisionType::Accepted);
    assert(std::abs(rejectingLegacyIcpRelocSecond.value.decision.pose(0, 3) -
                    3.25F) < 0.001F);
    assert(rejectingLegacyIcpRelocHistory.size() == 2);
    assert(rejectingLegacyIcpRelocMetrics.frameSummaries().back()
                .legacyIcpRelocTriggered);
    assert(!rejectingLegacyIcpRelocMetrics.frameSummaries().back().relocAttempted);
    assert(!rejectingLegacyIcpRelocMetrics.frameSummaries().back().relocAccepted);
    assert(rejectingLegacyIcpRelocMetrics.frameSummaries().back().decisionReason ==
           TrackingRiskReason::None);

    RecoverableRejectingPoseValidator rejectingValidator;
    ContractRejectingReLOCAdapter rejectingReloc;
    InMemoryFrameHistory rejectingHistory;
    HistoryStateCommitStage rejectingCommit(rejectingHistory);
    CollectingTrackingMetricsSink rejectingMetrics;
    CollectingResultPublisher rejectingPublisher;
    OptimizationScheduler rejectingScheduler;

    BasicTrackingPipeline rejectingPipeline(acceptingPreprocess,
                                            acceptingQuality,
                                            acceptingReference,
                                            rejectingCoarseAligner,
                                            acceptingPrior,
                                            acceptingInitializer,
                                            acceptingAligner,
                                            rejectingValidator,
                                            rejectingReloc,
                                            rejectingCommit,
                                            rejectingMetrics,
                                            rejectingPublisher,
                                            rejectingScheduler);
    auto rejectedRecoverableResult = rejectingPipeline.process(pipelineInput);
    assert(rejectedRecoverableResult);
    assert(rejectedRecoverableResult.code == TrackingStatusCode::Ok);
    assert(rejectedRecoverableResult.value.status == TrackingStatusCode::Ok);
    assert(rejectedRecoverableResult.value.completed);
    assert(rejectedRecoverableResult.value.decision.type ==
           TrackingDecisionType::RejectedRecoverable);
    assert(rejectedRecoverableResult.value.decision.reason ==
           TrackingRiskReason::HighResidual);
    assert(rejectingHistory.size() == 0);
    assert(rejectingScheduler.eventCount() == 1);
    assert(rejectingScheduler.events().back().type == OptimizationEventType::TrackingRisk);
    assert(rejectingMetrics.frameSummaryCount() == 1);
    assert(rejectingMetrics.frameSummaries().front().event ==
            TrackingMetricsEvent::FrameRejected);
    assert(rejectingMetrics.frameSummaries().front().decisionReason ==
           TrackingRiskReason::HighResidual);
    assert(!rejectingMetrics.frameSummaries().front().relocAttempted);
    assert(rejectingMetrics.frameSummaries().front().preRelocDecisionType ==
           TrackingDecisionType::RejectedRecoverable);
    assert(rejectingMetrics.frameSummaries().front().preRelocDecisionReason ==
           TrackingRiskReason::HighResidual);
    assert(rejectingMetrics.frameSummaries().front().finalAttemptKind == 0);
    assert(rejectingMetrics.frameSummaries().front().primaryAttemptDecisionType ==
           TrackingDecisionType::RejectedRecoverable);
    assert(rejectingMetrics.frameSummaries().front().particlePriorRetryAttempted);
    assert(rejectingMetrics.frameSummaries().front().particlePriorRetryPriorAvailable);
    assert(rejectingMetrics.frameSummaries().front().particlePriorRetryReferenceAvailable);
    assert(!rejectingMetrics.frameSummaries().front().particlePriorRetryAccepted);
    assert(rejectingMetrics.frameSummaries().front().particlePriorRetryDecisionType ==
           TrackingDecisionType::RejectedRecoverable);
    assert(rejectingMetrics.frameSummaries().front().particlePriorRetryDecisionReason ==
           TrackingRiskReason::HighResidual);
    assert(rejectingMetrics.frameSummaries().front().frameQualityStatus ==
           TrackingStatusCode::Ok);
    assert(rejectingMetrics.frameSummaries().front().frameQualityReason ==
           FrameQualityReason::None);
    assert(rejectingMetrics.frameSummaries().front().frameValidPointCount == 4096U);
    assert(!rejectingMetrics.frameSummaries().front().lastAcceptedPoseValid);
    assert(rejectingMetrics.frameSummaries().front().lastAcceptedFrameId == -1);
    assert(rejectingPublisher.publishCount() == 1);

}

} // namespace aidite::slam::tracking_v3::tests
