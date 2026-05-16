#include "TrackingV3/Align/NullFineAligner.h"
#include "TrackingV3/Align/PriorPoseFineAligner.h"
#include "TrackingV3/Backend/ComputeBackend.h"
#include "TrackingV3/Backend/CpuBackend.h"
#include "TrackingV3/Backend/CudaBackend.h"
#include "TrackingV3/Backend/NullDeviceFrameCache.h"
#include "TrackingV3/Backend/NullGpuResourceManager.h"
#include "TrackingV3/Commit/HistoryStateCommitStage.h"
#include "TrackingV3/Commit/NullStateCommitStage.h"
#include "TrackingV3/FrameIngressStage.h"
#include "TrackingV3/History/InMemoryFrameHistory.h"
#include "TrackingV3/History/NullFrameHistory.h"
#include "TrackingV3/Init/HighestConfidencePoseInitializer.h"
#include "TrackingV3/Init/NullPoseInitializer.h"
#include "TrackingV3/Lifecycle/ScanLifecycleStateMachine.h"
#include "TrackingV3/Map/LegacyOctreeTsdfBackend.h"
#include "TrackingV3/Map/NullSurfaceMap.h"
#include "TrackingV3/Map/PointCloudSurfaceMap.h"
#include "TrackingV3/Map/TrackingFusionSurfaceMap.h"
#include "TrackingV3/Metrics/NullTrackingMetricsSink.h"
#include "TrackingV3/Pipeline/BasicTrackingPipeline.h"
#include "TrackingV3/Pipeline/DefaultTrackingPipelineComponents.h"
#include "TrackingV3/Pipeline/NullTrackingPipeline.h"
#include "TrackingV3/Pose/SequentialSurfacePoseProvider.h"
#include "TrackingV3/Preprocess/NullPreprocessStage.h"
#include "TrackingV3/Preprocess/PassThroughPreprocessStage.h"
#include "TrackingV3/Preprocess/SurfaceFrameIslandFilter.h"
#include "TrackingV3/Publish/NullResultPublisher.h"
#include "TrackingV3/Quality/StaticFrameQualityEvaluator.h"
#include "TrackingV3/Quality/NullFrameQualityEvaluator.h"
#include "TrackingV3/Optimization/OptimizationScheduler.h"
#include "TrackingV3/Prior/NullMotionPriorEstimator.h"
#include "TrackingV3/Prior/SequentialMotionPriorEstimator.h"
#include "TrackingV3/Recovery/NullReLOCAdapter.h"
#include "TrackingV3/Reference/NullReferenceProvider.h"
#include "TrackingV3/Reference/SurfaceMapReferenceProvider.h"
#include "TrackingV3/RetValAdapter.h"
#include "TrackingV3/Runner/TrackingV3ContractRunner.h"
#include "TrackingV3/Runner/TrackingV3ContractRunnerCli.h"
#include "TrackingV3/Runtime/SourceDrivenTrackingRuntime.h"
#include "TrackingV3/Source/FrameSourceDiagnostics.h"
#include "TrackingV3/Source/ScannerSurfaceFrameSource.h"
#include "TrackingV3/Source/SyntheticSurfaceFrameSource.h"
#include "TrackingV3/Surface/LegacyPointImageSurfaceAdapter.h"
#include "TrackingV3/Surface/LegacyRangeImageSurfaceAdapter.h"
#include "TrackingV3/Surface/ScannerSurfaceFrameAdapter.h"
#include "TrackingV3/Surface/SurfaceFrame.h"
#include "TrackingV3/Surface/SurfaceStorage.h"
#include "TrackingV3/Surface/SurfaceTensor.h"
#include "TrackingV3/Surface/SurfaceView.h"
#include "TrackingV3/TrackingFacade.h"
#include "TrackingV3/TrackingResult.h"
#include "TrackingV3/TrackingSession.h"
#include "TrackingV3/TrackingTypes.h"
#include "TrackingV3/Validate/NullPoseValidator.h"
#include "TrackingV3/Validate/SurfacePoseValidator.h"

#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <sstream>
#include <type_traits>
#include <vector>

using namespace aidite::slam::tracking_v3;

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

class TestMeshFusionBackend final : public SurfaceMap {
public:
    SurfaceMapBackendKind backendKind() const noexcept override
    {
        return SurfaceMapBackendKind::LegacyOctreeTsdf;
    }

    const char* name() const noexcept override
    {
        return "TestMeshFusionBackend";
    }

    TrackingResult<SurfaceMapUpdateResult> integrate(const SurfaceMapIntegrationRequest& request) override
    {
        SurfaceMapUpdateResult result;
        result.backendKind = backendKind();
        result.status = TrackingStatusCode::Ok;
        result.frameId = request.frame != nullptr ? request.frame->frameId() : -1;
        result.integrated = true;
        result.integratedPointCount = 4;
        result.totalPointCount = 4;
        ++integratedFrameCount_;
        return TrackingResult<SurfaceMapUpdateResult>::success(result);
    }

    TrackingResult<SurfaceMapReferenceResult> buildReference(
        const SurfaceMapReferenceRequest& request) override
    {
        SurfaceMapReferenceResult result;
        result.backendKind = backendKind();
        result.status = TrackingStatusCode::NotImplemented;
        result.reference.frameId = request.frameId;
        result.reference.source = ReferenceSource::None;
        auto failure = TrackingResult<SurfaceMapReferenceResult>::failure(
            TrackingStatusCode::NotImplemented,
            name(),
            "test fusion backend does not provide direct references");
        failure.value = result;
        return failure;
    }

    TrackingResult<SurfaceMapMeshResult> extractMesh() override
    {
        SurfaceMapMeshResult result;
        result.backendKind = backendKind();
        result.status = TrackingStatusCode::Ok;
        result.integratedFrameCount = integratedFrameCount_;
        for (int i = 0; i < 220; ++i) {
            const float x = static_cast<float>(i % 22) * 0.25F;
            const float y = static_cast<float>(i / 22) * 0.25F;
            result.vertices.emplace_back(x, y, 0.0F);
            result.colors.emplace_back(0.7F, 0.7F, 0.7F);
            result.normals.emplace_back(0.0F, 0.0F, 1.0F);
        }
        for (int i = 0; i + 2 < 220; i += 3) {
            result.faces.emplace_back(i, i + 1, i + 2);
        }
        return TrackingResult<SurfaceMapMeshResult>::success(std::move(result));
    }

    int integratedFrameCount() const noexcept
    {
        return integratedFrameCount_;
    }

private:
    int integratedFrameCount_ = 0;
};

class CapturingReferenceSurfaceMap final : public SurfaceMap {
public:
    SurfaceMapBackendKind backendKind() const noexcept override
    {
        return SurfaceMapBackendKind::PointCloud;
    }

    const char* name() const noexcept override
    {
        return "CapturingReferenceSurfaceMap";
    }

    TrackingResult<SurfaceMapUpdateResult> integrate(const SurfaceMapIntegrationRequest&) override
    {
        return TrackingResult<SurfaceMapUpdateResult>::failure(
            TrackingStatusCode::NotImplemented,
            name(),
            "capture map does not integrate frames");
    }

    TrackingResult<SurfaceMapReferenceResult> buildReference(
        const SurfaceMapReferenceRequest& request) override
    {
        lastReferenceRequest = request;
        SurfaceMapReferenceResult result;
        result.backendKind = backendKind();
        result.status = TrackingStatusCode::Ok;
        result.reference.frameId = request.frameId;
        result.reference.source = request.referenceSource;
        result.reference.surfaceMap = this;
        result.reference.quality.validCount = 8;
        result.reference.quality.overlap = 1.0;
        return TrackingResult<SurfaceMapReferenceResult>::success(result);
    }

    SurfaceMapReferenceRequest lastReferenceRequest;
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
    target.frame = SurfaceFrame(descriptor);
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
        quality.validRatio = 1.0;
        quality.depthCoverage = 1.0;
        return TrackingResult<FrameQuality>::success(quality);
    }
};

class AcceptingReferenceProvider final : public ReferenceProvider {
public:
    TrackingResult<ReferenceResult> buildReference(const ReferenceRequest& request) override
    {
        requests.push_back(request);
        ReferenceResult result;
        result.frameId = request.frameId;
        result.source = ReferenceSource::TsdfRaycast;
        result.quality.validCount = 128;
        result.quality.overlap = 0.82;
        return TrackingResult<ReferenceResult>::success(result);
    }

    std::vector<ReferenceRequest> requests;
};

class AcceptingMotionPriorEstimator final : public MotionPriorEstimator {
public:
    TrackingResult<MotionPriorCandidateSet> estimate(const MotionPriorRequest&) override
    {
        MotionPriorCandidate candidate;
        candidate.source = MotionPriorSource::Lk;
        candidate.pose = Eigen::Matrix4f::Identity();
        candidate.pose(0, 3) = 3.25F;
        candidate.poseValid = true;
        candidate.confidence = 0.9;
        candidate.inlierRatio = 0.8;
        return TrackingResult<MotionPriorCandidateSet>::success({candidate});
    }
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

} // namespace

int main()
{
    static_assert(std::is_same<std::underlying_type_t<TrackingStatusCode>, int32_t>::value,
                  "TrackingStatusCode must use signed 32-bit codes");
    static_assert(static_cast<int>(TrackingStatusCode::Ok) == 0, "Ok must be zero");
    static_assert(static_cast<int>(TrackingStatusCode::ComputeFailed) == -1, "ComputeFailed must be -1");
    static_assert(static_cast<int>(TrackingStatusCode::InvalidInput) == -2, "InvalidInput must be -2");
    static_assert(static_cast<int>(TrackingStatusCode::HostMemory) == -3, "HostMemory must be -3");
    static_assert(static_cast<int>(TrackingStatusCode::DeviceMemory) == -4, "DeviceMemory must be -4");
    static_assert(static_cast<int>(TrackingStatusCode::DeviceUnavailable) == -5,
                  "DeviceUnavailable must be -5");

    auto okResult = TrackingResult<int>::success(42);
    assert(okResult);
    assert(okResult.code == TrackingStatusCode::Ok);
    assert(okResult.value == 42);

    auto failedResult =
        TrackingResult<int>::failure(TrackingStatusCode::InvalidInput, "contract", "bad input", -2);
    assert(!failedResult);
    assert(failedResult.error.code == TrackingStatusCode::InvalidInput);
    assert(failedResult.error.module == "contract");
    assert(failedResult.error.legacyCode == -2);

    assert(mapRetValToTrackingStatus(RetVal_OK) == TrackingStatusCode::Ok);
    assert(mapRetValToTrackingStatus(RetVal_FINISHED) == TrackingStatusCode::Ok);
    assert(mapRetValToTrackingStatus(RetVal_ILLEGAL_INPUT) == TrackingStatusCode::InvalidInput);
    assert(mapRetValToTrackingStatus(RetVal_NOT_ENOUGH_MEMORY) == TrackingStatusCode::HostMemory);
    assert(mapRetValToTrackingStatus(RetVal_CANCELLED) == TrackingStatusCode::Cancelled);
    assert(mapRetValToTrackingStatus(RetVal_FATAL_ERROR) == TrackingStatusCode::LegacyModuleFailed);

    assert(mapLegacyIntToTrackingStatus(0) == TrackingStatusCode::Ok);
    assert(mapLegacyIntToTrackingStatus(-1) == TrackingStatusCode::ComputeFailed);
    assert(mapLegacyIntToTrackingStatus(-2) == TrackingStatusCode::InvalidInput);
    assert(mapLegacyIntToTrackingStatus(-3) == TrackingStatusCode::HostMemory);
    assert(mapLegacyIntToTrackingStatus(-4) == TrackingStatusCode::DeviceMemory);
    assert(mapLegacyIntToTrackingStatus(-5) == TrackingStatusCode::DeviceUnavailable);
    assert(mapLegacyIntToTrackingStatus(-9) == TrackingStatusCode::LegacyModuleFailed);
    assert(mapLegacyIntToTrackingStatus(-999) == TrackingStatusCode::LegacyModuleFailed);

    FrameSourceDiagnostics diagnostics;
    diagnostics.recordFrame(SurfaceSourceKind::Synthetic);
    diagnostics.recordFrame(SurfaceSourceKind::LegacyPointImage);
    diagnostics.recordExhausted();
    diagnostics.recordFailure();
    assert(diagnostics.frameCount == 2);
    assert(diagnostics.exhaustedCount == 1);
    assert(diagnostics.failureCount == 1);
    assert(diagnostics.syntheticCount == 1);
    assert(diagnostics.legacyPointCount == 1);
    assert(diagnostics.legacyRangeCount == 0);
    assert(diagnostics.countFor(SurfaceSourceKind::Synthetic) == 1);
    assert(diagnostics.countFor(SurfaceSourceKind::LegacyPointImage) == 1);
    const auto diagnosticValues = frameSourceDiagnosticValues(diagnostics);
    assert(diagnosticValues.size() == 7);
    assert(std::string(diagnosticValues[0].name) == "sourceFrames");
    assert(diagnosticValues[0].value == 2);
    assert(std::string(diagnosticValues[1].name) == "sourceExhausted");
    assert(diagnosticValues[1].value == 1);
    assert(std::string(diagnosticValues[2].name) == "sourceFailures");
    assert(diagnosticValues[2].value == 1);
    assert(std::string(diagnosticValues[3].name) == "sourceSynthetic");
    assert(diagnosticValues[3].value == 1);
    assert(std::string(diagnosticValues[4].name) == "sourceLegacyPoint");
    assert(diagnosticValues[4].value == 1);
    assert(std::string(diagnosticValues[5].name) == "sourceLegacyRange");
    assert(diagnosticValues[5].value == 0);
    assert(std::string(diagnosticValues[6].name) == "sourceUnknown");
    assert(diagnosticValues[6].value == 0);

    ComputeContext context;
    assert(context.requestedResidency == FrameResidency::HostOnly);
    assert(context.preferredBackend == ComputeBackendKind::Cpu);
    assert(context.allowCpuFallback);

    assert(isContinuousOptimizationEnabled(OptimizationMode::Mode10));
    assert(!isBatchEndOptimizationEnabled(OptimizationMode::Mode10));
    assert(isContinuousOptimizationEnabled(OptimizationMode::Mode11));
    assert(isBatchEndOptimizationEnabled(OptimizationMode::Mode11));
    assert(!isContinuousOptimizationEnabled(OptimizationMode::Mode01));
    assert(isBatchEndOptimizationEnabled(OptimizationMode::Mode01));

    TrackingMetrics metrics;
    metrics.frameId = 7;
    metrics.priorSource = MotionPriorSource::ParticleFallback;
    metrics.referenceSource = ReferenceSource::TsdfRaycast;
    metrics.riskReason = TrackingRiskReason::LowOverlap;
    assert(metrics.frameId == 7);
    assert(metrics.priorSource == MotionPriorSource::ParticleFallback);
    assert(metrics.referenceSource == ReferenceSource::TsdfRaycast);
    assert(metrics.riskReason == TrackingRiskReason::LowOverlap);

    ReferenceRequest richReferenceRequest;
    richReferenceRequest.frameId = 8;
    richReferenceRequest.predictedPose(0, 3) = 2.5F;
    richReferenceRequest.predictedPoseValid = true;
    richReferenceRequest.predictedPoseSource = MotionPriorSource::Lk;
    richReferenceRequest.predictedPoseConfidence = 0.75;
    richReferenceRequest.lastAcceptedPose(1, 3) = 1.25F;
    richReferenceRequest.lastAcceptedPoseValid = true;
    richReferenceRequest.lastAcceptedFrameId = 7;
    richReferenceRequest.guideFrameAvailable = true;
    richReferenceRequest.source = ReferenceSource::MeshPatch;
    CapturingReferenceSurfaceMap capturingReferenceMap;
    SurfaceMapReferenceProvider forwardingReferenceProvider(capturingReferenceMap);
    auto richReference = forwardingReferenceProvider.buildReference(richReferenceRequest);
    assert(richReference);
    assert(richReference.value.source == ReferenceSource::MeshPatch);
    assert(capturingReferenceMap.lastReferenceRequest.frameId == 8);
    assert(capturingReferenceMap.lastReferenceRequest.predictedPoseValid);
    assert(capturingReferenceMap.lastReferenceRequest.predictedPoseSource == MotionPriorSource::Lk);
    assert(std::abs(capturingReferenceMap.lastReferenceRequest.predictedPose(0, 3) - 2.5F) < 0.001F);
    assert(capturingReferenceMap.lastReferenceRequest.lastAcceptedPoseValid);
    assert(capturingReferenceMap.lastReferenceRequest.lastAcceptedFrameId == 7);
    assert(std::abs(capturingReferenceMap.lastReferenceRequest.lastAcceptedPose(1, 3) - 1.25F) < 0.001F);
    assert(capturingReferenceMap.lastReferenceRequest.guideFrameAvailable);
    assert(capturingReferenceMap.lastReferenceRequest.referenceSource == ReferenceSource::MeshPatch);

    BackendFrameView frame;
    frame.frameId = 9;
    frame.hasCpuView = true;

    CpuBackend cpuBackend;
    assert(cpuBackend.kind() == ComputeBackendKind::Cpu);
    assert(!cpuBackend.isDeviceBackend());
    auto cpuPrepare = cpuBackend.prepareFrame(frame, context);
    assert(cpuPrepare);
    assert(cpuPrepare.value.activeBackend == ComputeBackendKind::Cpu);
    assert(cpuPrepare.value.activeResidency == FrameResidency::HostOnly);
    assert(!cpuPrepare.value.cpuFallbackUsed);
    assert(cpuPrepare.value.log.event == BackendLogEvent::BackendSelected);
    assert(cpuPrepare.value.log.level == BackendLogLevel::Info);

    CudaBackend cudaBackend;
    assert(cudaBackend.kind() == ComputeBackendKind::Cuda);
    assert(cudaBackend.isDeviceBackend());
    auto cudaPrepare = cudaBackend.prepareFrame(frame, {FrameResidency::DevicePreferred, ComputeBackendKind::Cuda, true});
    assert(!cudaPrepare);
    assert(cudaPrepare.code == TrackingStatusCode::DeviceUnavailable);

    auto fallbackPrepare =
        prepareFrameWithCpuFallback(cudaBackend, cpuBackend, frame,
                                    {FrameResidency::DevicePreferred, ComputeBackendKind::Cuda, true});
    assert(fallbackPrepare);
    assert(fallbackPrepare.value.attemptedBackend == ComputeBackendKind::Cuda);
    assert(fallbackPrepare.value.activeBackend == ComputeBackendKind::Cpu);
    assert(fallbackPrepare.value.activeResidency == FrameResidency::HostOnly);
    assert(fallbackPrepare.value.cpuFallbackUsed);
    assert(fallbackPrepare.value.fallbackStatus == TrackingStatusCode::DeviceUnavailable);
    assert(fallbackPrepare.value.log.event == BackendLogEvent::CpuFallback);
    assert(fallbackPrepare.value.log.level == BackendLogLevel::Warn);

    auto noFallbackPrepare =
        prepareFrameWithCpuFallback(cudaBackend, cpuBackend, frame,
                                    {FrameResidency::DeviceRequired, ComputeBackendKind::Cuda, false});
    assert(!noFallbackPrepare);
    assert(noFallbackPrepare.code == TrackingStatusCode::DeviceUnavailable);
    assert(noFallbackPrepare.error.code == TrackingStatusCode::DeviceUnavailable);

    OptimizationScheduler scheduler;
    assert(scheduler.mode() == OptimizationMode::Mode00);
    assert(scheduler.eventCount() == 0);

    TrackingFrameRecord frameRecord;
    frameRecord.frameId = 11;
    frameRecord.poseValid = true;

    TrackingDecision decision;
    decision.type = TrackingDecisionType::Accepted;
    decision.frameId = frameRecord.frameId;
    decision.reason = TrackingRiskReason::None;

    auto acceptedStatus = scheduler.notifyFrameAccepted(frameRecord, decision, metrics);
    assert(acceptedStatus == TrackingStatusCode::Ok);
    assert(scheduler.eventCount() == 1);
    assert(scheduler.events().back().type == OptimizationEventType::FrameAccepted);
    assert(scheduler.events().back().frameId == 11);
    assert(scheduler.events().back().mode == OptimizationMode::Mode00);

    auto setModeStatus = scheduler.setOptimizationMode(OptimizationMode::Mode11);
    assert(setModeStatus == TrackingStatusCode::Ok);
    assert(scheduler.mode() == OptimizationMode::Mode11);

    TrackingRiskEvent risk;
    risk.frameId = 12;
    risk.reason = TrackingRiskReason::LowOverlap;
    auto riskStatus = scheduler.notifyTrackingRisk(risk);
    assert(riskStatus == TrackingStatusCode::Ok);
    assert(scheduler.events().back().type == OptimizationEventType::TrackingRisk);
    assert(scheduler.events().back().mode == OptimizationMode::Mode11);
    assert(scheduler.events().back().riskReason == TrackingRiskReason::LowOverlap);

    assert(scheduler.notifyFinishRequested() == TrackingStatusCode::Ok);
    assert(scheduler.events().back().type == OptimizationEventType::FinishRequested);
    assert(scheduler.events().back().mode == OptimizationMode::Mode11);

    assert(scheduler.notifyStopRequested() == TrackingStatusCode::Ok);
    assert(scheduler.events().back().type == OptimizationEventType::StopRequested);
    assert(scheduler.events().back().mode == OptimizationMode::Mode11);
    assert(scheduler.eventCount() == 4);

    auto request = scheduler.pollRequest();
    assert(request);
    assert(!request.value.has_value());

    ScanLifecycleStateMachine lifecycle;
    assert(lifecycle.state() == ScanLifecycleState::Idle);
    assert(lifecycle.transitionCount() == 0);
    assert(lifecycle.pause() == TrackingStatusCode::InvalidInput);
    assert(lifecycle.state() == ScanLifecycleState::Idle);

    assert(lifecycle.init() == TrackingStatusCode::Ok);
    assert(lifecycle.state() == ScanLifecycleState::Ready);
    assert(lifecycle.start() == TrackingStatusCode::Ok);
    assert(lifecycle.state() == ScanLifecycleState::Running);

    assert(lifecycle.start() == TrackingStatusCode::Ok);
    assert(lifecycle.state() == ScanLifecycleState::Running);

    assert(lifecycle.pause() == TrackingStatusCode::Ok);
    assert(lifecycle.state() == ScanLifecycleState::Paused);
    assert(lifecycle.start() == TrackingStatusCode::Ok);
    assert(lifecycle.state() == ScanLifecycleState::Running);

    assert(lifecycle.finish(5000) == TrackingStatusCode::Ok);
    assert(lifecycle.state() == ScanLifecycleState::Running);
    assert(lifecycle.lastFinishTimeoutMs() == 5000);

    assert(lifecycle.stop() == TrackingStatusCode::Ok);
    assert(lifecycle.state() == ScanLifecycleState::Idle);
    assert(lifecycle.transitions().back().event == ScanLifecycleEvent::Stop);

    TrackingFacade facade;
    assert(facade.lifecycleState() == ScanLifecycleState::Idle);
    assert(facade.optimizationMode() == OptimizationMode::Mode00);

    assert(facade.init() == TrackingStatusCode::Ok);
    assert(facade.lifecycleState() == ScanLifecycleState::Ready);
    assert(facade.start() == TrackingStatusCode::Ok);
    assert(facade.lifecycleState() == ScanLifecycleState::Running);

    assert(facade.setOptimizationMode(OptimizationMode::Mode01) == TrackingStatusCode::Ok);
    assert(facade.optimizationMode() == OptimizationMode::Mode01);
    assert(facade.finish(3000) == TrackingStatusCode::Ok);
    assert(facade.lifecycleState() == ScanLifecycleState::Running);
    assert(facade.scheduler().events().back().type == OptimizationEventType::FinishRequested);
    assert(facade.scheduler().events().back().mode == OptimizationMode::Mode01);
    auto facadeRequest = facade.scheduler().pollRequest();
    assert(facadeRequest);
    assert(!facadeRequest.value.has_value());

    OptimizationRequest manualOptimizationRequest;
    manualOptimizationRequest.kind = OptimizationRequestKind::Continuous;
    manualOptimizationRequest.mode = OptimizationMode::Mode01;
    manualOptimizationRequest.frameId = 41;
    assert(scheduler.markOptimizationStarted(manualOptimizationRequest) == TrackingStatusCode::Ok);
    assert(scheduler.events().back().type == OptimizationEventType::OptimizationStarted);
    assert(scheduler.events().back().frameId == 41);

    OptimizationResult manualOptimizationResult;
    manualOptimizationResult.kind = OptimizationRequestKind::Continuous;
    manualOptimizationResult.mode = OptimizationMode::Mode01;
    manualOptimizationResult.frameId = 41;
    manualOptimizationResult.status = TrackingStatusCode::Ok;
    assert(scheduler.markOptimizationFinished(manualOptimizationResult) == TrackingStatusCode::Ok);
    assert(scheduler.events().back().type == OptimizationEventType::OptimizationFinished);
    assert(scheduler.events().back().frameId == 41);
    auto requestAfterManualEvents = scheduler.pollRequest();
    assert(requestAfterManualEvents);
    assert(!requestAfterManualEvents.value.has_value());

    assert(facade.pause() == TrackingStatusCode::Ok);
    assert(facade.lifecycleState() == ScanLifecycleState::Paused);
    assert(facade.start() == TrackingStatusCode::Ok);
    assert(facade.lifecycleState() == ScanLifecycleState::Running);
    assert(facade.stop() == TrackingStatusCode::Ok);
    assert(facade.lifecycleState() == ScanLifecycleState::Idle);
    assert(facade.scheduler().events().back().type == OptimizationEventType::StopRequested);

    int cpuToken = 0;
    FrameIngressStage ingress;
    int sourceToken = 0;
    FrameIngressInput ingressInput;
    ingressInput.frameId = 31;
    ingressInput.timestampNs = 1234567;
    ingressInput.surfaceSource = &cpuToken;
    ingressInput.sourceKind = SurfaceSourceKind::Synthetic;
    ingressInput.width = 320;
    ingressInput.height = 240;
    ingressInput.sourceOwnerToken = &sourceToken;

    auto ingressResult = ingress.buildSurfaceFrame(ingressInput);
    assert(ingressResult);
    assert(ingressResult.value.frameId() == 31);
    assert(ingressResult.value.timestampNs() == 1234567);
    assert(ingressResult.value.source().sourceFrame == &cpuToken);
    assert(ingressResult.value.source().ownerToken == &sourceToken);
    assert(ingressResult.value.source().kind == SurfaceSourceKind::Synthetic);
    assert(ingressResult.value.extent().width == 320);
    assert(ingressResult.value.extent().height == 240);
    assert(ingressResult.value.residency() == FrameResidency::HostOnly);

    ingressInput.surfaceSource = nullptr;
    auto badIngressResult = ingress.buildSurfaceFrame(ingressInput);
    assert(!badIngressResult);
    assert(badIngressResult.code == TrackingStatusCode::InvalidInput);

    FrameIngressInput surfaceIngressInput;
    surfaceIngressInput.frameId = 32;
    surfaceIngressInput.timestampNs = 2234567;
    surfaceIngressInput.surfaceSource = &cpuToken;
    surfaceIngressInput.sourceKind = SurfaceSourceKind::Synthetic;
    surfaceIngressInput.width = 321;
    surfaceIngressInput.height = 241;
    surfaceIngressInput.sourceOwnerToken = &sourceToken;

    auto surfaceIngressResult = ingress.buildSurfaceFrame(surfaceIngressInput);
    assert(surfaceIngressResult);
    assert(surfaceIngressResult.value.frameId() == 32);
    assert(surfaceIngressResult.value.timestampNs() == 2234567);
    assert(surfaceIngressResult.value.extent().width == 321);
    assert(surfaceIngressResult.value.extent().height == 241);
    assert(surfaceIngressResult.value.residency() == FrameResidency::HostOnly);
    assert(surfaceIngressResult.value.source().kind == SurfaceSourceKind::Synthetic);
    assert(surfaceIngressResult.value.source().sourceFrame == &cpuToken);
    assert(surfaceIngressResult.value.source().ownerToken == &sourceToken);
    assert(surfaceIngressResult.value.storage().empty());

    surfaceIngressInput.surfaceSource = nullptr;
    auto badSurfaceIngressResult = ingress.buildSurfaceFrame(surfaceIngressInput);
    assert(!badSurfaceIngressResult);
    assert(badSurfaceIngressResult.code == TrackingStatusCode::InvalidInput);

    TrackingSession session;
    ingressInput.surfaceSource = &cpuToken;
    auto sessionFrame = session.processIngress(ingressInput);
    assert(sessionFrame);
    assert(sessionFrame.value.frameId() == 31);
    assert(session.processedFrameCount() == 1);
    assert(session.lastFrameId() == 31);

    ingressInput.surfaceSource = nullptr;
    auto badSessionFrame = session.processIngress(ingressInput);
    assert(!badSessionFrame);
    assert(badSessionFrame.code == TrackingStatusCode::InvalidInput);
    assert(session.processedFrameCount() == 1);
    assert(session.lastFrameId() == 31);

    ReferenceRequest referenceRequest;
    referenceRequest.frameId = 31;
    referenceRequest.predictedPoseValid = true;
    referenceRequest.source = ReferenceSource::TsdfRaycast;

    ReferenceQuality referenceQuality;
    assert(!referenceQuality.usable());

    NullReferenceProvider nullReferenceProvider;
    auto referenceResult = nullReferenceProvider.buildReference(referenceRequest);
    assert(!referenceResult);
    assert(referenceResult.code == TrackingStatusCode::NotImplemented);
    assert(referenceResult.error.module == "NullReferenceProvider");

    MotionPriorCandidate priorCandidate;
    priorCandidate.source = MotionPriorSource::Lk;
    priorCandidate.poseValid = true;
    priorCandidate.confidence = 0.75;
    priorCandidate.inlierRatio = 0.5;
    assert(priorCandidate.usable());

    MotionPriorRequest priorRequest;
    priorRequest.frameId = 31;
    priorRequest.allowParticleFallback = true;
    priorRequest.enableLkCandidate = true;

    NullMotionPriorEstimator nullPrior;
    auto priorResult = nullPrior.estimate(priorRequest);
    assert(!priorResult);
    assert(priorResult.code == TrackingStatusCode::NotImplemented);
    assert(priorResult.error.module == "NullMotionPriorEstimator");
    assert(priorResult.value.empty());

    AlignmentRequest alignmentRequest;
    alignmentRequest.frameId = 31;
    alignmentRequest.priorSource = MotionPriorSource::Lk;
    alignmentRequest.referenceSource = ReferenceSource::TsdfRaycast;

    AlignmentResult alignmentResult;
    assert(!alignmentResult.stable);
    assert(alignmentResult.status == TrackingStatusCode::NotImplemented);

    NullFineAligner nullAligner;
    auto alignResult = nullAligner.align(alignmentRequest);
    assert(!alignResult);
    assert(alignResult.code == TrackingStatusCode::NotImplemented);
    assert(alignResult.error.module == "NullFineAligner");

    ValidationInput validationInput;
    validationInput.frameId = 31;
    validationInput.alignment = alignmentResult;
    validationInput.referenceQuality = referenceQuality;
    validationInput.priorCandidates.push_back(priorCandidate);

    NullPoseValidator nullValidator;
    auto validationResult = nullValidator.decide(validationInput);
    assert(!validationResult);
    assert(validationResult.code == TrackingStatusCode::NotImplemented);
    assert(validationResult.error.module == "NullPoseValidator");
    assert(validationResult.value.frameId == 31);
    assert(validationResult.value.type == TrackingDecisionType::Dropped);
    assert(validationResult.value.reason == TrackingRiskReason::LegacyFailure);

    SurfacePoseValidatorOptions validatorOptions;
    validatorOptions.minConfidence = 0.10;
    validatorOptions.minOverlap = 0.20;
    validatorOptions.minCorrespondenceCount = 8;
    validatorOptions.maxResidualMm = 1.0;
    validatorOptions.maxPoseUpdateTranslationMm = 4.0;
    SurfacePoseValidator surfaceValidator(validatorOptions);
    ValidationInput geometryValidation;
    geometryValidation.frameId = 41;
    geometryValidation.alignment.status = TrackingStatusCode::Ok;
    geometryValidation.alignment.poseValid = true;
    geometryValidation.alignment.stable = true;
    geometryValidation.alignment.confidence = 0.85;
    geometryValidation.alignment.overlap = 0.65;
    geometryValidation.alignment.correspondenceCount = 32;
    geometryValidation.alignment.residual = 0.25;
    geometryValidation.alignment.poseUpdateTranslationMm = 0.8;
    geometryValidation.alignment.poseUpdateRotationRad = 0.02;
    geometryValidation.referenceQuality.validCount = 100;
    geometryValidation.referenceQuality.overlap = 0.8;
    geometryValidation.frameQuality.status = TrackingStatusCode::Ok;
    geometryValidation.frameQuality.reason = FrameQualityReason::None;
    geometryValidation.frameQuality.validRatio = 0.5;
    auto acceptedGeometry = surfaceValidator.decide(geometryValidation);
    assert(acceptedGeometry);
    assert(acceptedGeometry.value.type == TrackingDecisionType::Accepted);
    assert(surfaceValidator.summary().acceptedCount == 1);
    geometryValidation.alignment.residual = 3.0;
    auto rejectedResidual = surfaceValidator.decide(geometryValidation);
    assert(!rejectedResidual);
    assert(rejectedResidual.value.reason == TrackingRiskReason::HighResidual);
    assert(surfaceValidator.summary().highResidualCount == 1);
    geometryValidation.alignment.residual = 0.25;
    geometryValidation.alignment.poseUpdateTranslationMm = 9.0;
    auto rejectedJump = surfaceValidator.decide(geometryValidation);
    assert(!rejectedJump);
    assert(rejectedJump.value.reason == TrackingRiskReason::LargeJump);
    assert(surfaceValidator.summary().largeJumpCount == 1);

    ReLOCRequest relocRequest;
    relocRequest.frameId = 31;
    relocRequest.triggerReason = TrackingRiskReason::LowOverlap;
    relocRequest.candidateLimit = 1;
    relocRequest.referenceSource = ReferenceSource::TsdfRaycast;
    relocRequest.priorSource = MotionPriorSource::ParticleFallback;

    ReLOCResult emptyRelocResult;
    assert(!emptyRelocResult.accepted);
    assert(emptyRelocResult.status == TrackingStatusCode::NotImplemented);
    assert(emptyRelocResult.log.event == ReLOCLogEvent::RecoveryRejected);
    assert(emptyRelocResult.log.level == ReLOCLogLevel::Info);

    NullReLOCAdapter nullRelocAdapter;
    auto relocResult = nullRelocAdapter.tryRecover(relocRequest);
    assert(!relocResult);
    assert(relocResult.code == TrackingStatusCode::NotImplemented);
    assert(relocResult.error.module == "NullReLOCAdapter");
    assert(relocResult.value.frameId == 31);
    assert(relocResult.value.status == TrackingStatusCode::NotImplemented);
    assert(relocResult.value.log.frameId == 31);
    assert(relocResult.value.log.event == ReLOCLogEvent::RecoveryRejected);
    assert(relocResult.value.log.triggerReason == TrackingRiskReason::LowOverlap);
    assert(relocResult.value.log.candidateCount == 0);

    StateCommitInput commitInput;
    commitInput.frameId = 31;
    commitInput.decision = decision;
    commitInput.decision.frameId = 31;
    commitInput.decision.pose = Eigen::Matrix4f::Identity();
    commitInput.decision.poseValid = true;
    commitInput.metrics = metrics;

    NullStateCommitStage nullCommitStage;
    auto commitResult = nullCommitStage.commit(commitInput);
    assert(!commitResult);
    assert(commitResult.code == TrackingStatusCode::NotImplemented);
    assert(commitResult.error.module == "NullStateCommitStage");
    assert(commitResult.value.frameId == 31);
    assert(!commitResult.value.committed);
    assert(commitResult.value.frameRecord.frameId == 31);
    assert(!commitResult.value.frameRecord.poseValid);
    assert(commitResult.value.historyEvent.frameId == 31);
    assert(!commitResult.value.historyEvent.historyUpdated);
    assert(commitResult.value.log.frameId == 31);
    assert(commitResult.value.log.event == StateCommitLogEvent::CommitSkipped);
    assert(commitResult.value.log.level == StateCommitLogLevel::Info);
    assert(commitResult.value.log.status == TrackingStatusCode::NotImplemented);

    StateCommitInput droppedCommitInput = commitInput;
    droppedCommitInput.decision.type = TrackingDecisionType::Dropped;
    auto droppedCommitResult = nullCommitStage.commit(droppedCommitInput);
    assert(!droppedCommitResult);
    assert(droppedCommitResult.code == TrackingStatusCode::InvalidInput);
    assert(droppedCommitResult.value.log.event == StateCommitLogEvent::CommitRejected);
    assert(droppedCommitResult.value.log.level == StateCommitLogLevel::Warn);

    TrackingFrameSummary frameSummary;
    frameSummary.frameId = 31;
    frameSummary.status = TrackingStatusCode::Ok;
    frameSummary.priorSource = MotionPriorSource::Lk;
    frameSummary.referenceSource = ReferenceSource::TsdfRaycast;
    frameSummary.residual = 0.12;
    frameSummary.overlap = 0.82;
    frameSummary.correspondenceCount = 128;
    frameSummary.decisionReason = TrackingRiskReason::None;
    assert(frameSummary.logLevel == TrackingMetricsLogLevel::Info);
    assert(frameSummary.event == TrackingMetricsEvent::FrameAccepted);

    TrackingFrameSourceSummary frameSourceSummary;
    frameSourceSummary.diagnostics = diagnostics;
    assert(frameSourceSummary.logLevel == TrackingMetricsLogLevel::Info);
    assert(frameSourceSummary.event == TrackingMetricsEvent::FrameSourceSummary);
    const auto frameSourceSummaryValues = frameSourceSummary.values();
    assert(frameSourceSummaryValues[0].value == 2);
    assert(frameSourceSummaryValues[3].value == 1);
    assert(frameSourceSummaryValues[4].value == 1);

    TrackingStageLogRecord stageLog;
    stageLog.module = TrackingMetricsModule::FineAligner;
    stageLog.event = TrackingMetricsEvent::StageDiagnostic;
    stageLog.level = TrackingMetricsLogLevel::Debug;
    stageLog.frameId = 31;
    stageLog.status = TrackingStatusCode::Ok;
    stageLog.reason = TrackingRiskReason::None;
    stageLog.elapsedMs = 3.5;

    NullTrackingMetricsSink nullMetricsSink;
    assert(nullMetricsSink.publishFrameSummary(frameSummary) == TrackingStatusCode::Ok);
    assert(nullMetricsSink.publishFrameSourceSummary(frameSourceSummary) == TrackingStatusCode::Ok);
    assert(nullMetricsSink.publishStageLog(stageLog) == TrackingStatusCode::Ok);
    assert(nullMetricsSink.frameSummaryCount() == 1);
    assert(nullMetricsSink.frameSourceSummaryCount() == 1);
    assert(nullMetricsSink.hasLastFrameSourceSummary());
    assert(nullMetricsSink.lastFrameSourceSummary().diagnostics.frameCount == 2);
    assert(nullMetricsSink.lastFrameSourceSummary().diagnostics.legacyPointCount == 1);
    assert(nullMetricsSink.stageLogCount() == 1);
    assert(nullMetricsSink.emittedInfoLogCount() == 0);

    TrackingStageLogRecord traceLog = stageLog;
    traceLog.level = TrackingMetricsLogLevel::Trace;
    assert(nullMetricsSink.publishStageLog(traceLog) == TrackingStatusCode::Ok);
    assert(nullMetricsSink.stageLogCount() == 2);
    assert(nullMetricsSink.emittedInfoLogCount() == 0);

    TrackingFacade summaryFacade;
    assert(summaryFacade.publishFrameSourceSummary(diagnostics) == TrackingStatusCode::Ok);
    const auto summaryFacadeSnapshot = summaryFacade.snapshotSummary();
    assert(summaryFacadeSnapshot.lifecycleState == ScanLifecycleState::Idle);
    assert(summaryFacadeSnapshot.frameSourceSummaryCount == 1);
    assert(summaryFacade.defaultComponents().metricsSink().hasLastFrameSourceSummary());
    assert(summaryFacade.defaultComponents().metricsSink().lastFrameSourceSummary().diagnostics.frameCount == 2);

    FrameQualityRequest qualityRequest;
    qualityRequest.frameId = 31;
    qualityRequest.requireCpuView = true;

    NullFrameQualityEvaluator nullQualityEvaluator;
    auto frameQualityResult = nullQualityEvaluator.evaluate(qualityRequest);
    assert(!frameQualityResult);
    assert(frameQualityResult.code == TrackingStatusCode::NotImplemented);
    assert(frameQualityResult.error.module == "NullFrameQualityEvaluator");
    assert(frameQualityResult.value.frameId == 31);
    assert(frameQualityResult.value.status == TrackingStatusCode::NotImplemented);
    assert(frameQualityResult.value.reason == FrameQualityReason::NotEvaluated);
    assert(!frameQualityResult.value.usable());

    PreprocessInput preprocessInput;
    preprocessInput.frame = &ingressResult.value;
    preprocessInput.context = context;
    preprocessInput.requestFrameQuality = true;

    NullPreprocessStage nullPreprocessStage;
    auto preprocessResult = nullPreprocessStage.run(preprocessInput);
    assert(!preprocessResult);
    assert(preprocessResult.code == TrackingStatusCode::NotImplemented);
    assert(preprocessResult.error.module == "NullPreprocessStage");
    assert(preprocessResult.value.frameId == 31);
    assert(preprocessResult.value.status == TrackingStatusCode::NotImplemented);
    assert(preprocessResult.value.residency == FrameResidency::HostOnly);
    assert(preprocessResult.value.qualityRequest.frameId == 31);
    assert(preprocessResult.value.qualityRequest.requireCpuView);
    assert(!preprocessResult.value.hasMaskView);
    assert(!preprocessResult.value.hasDepthView);
    assert(!preprocessResult.value.hasNormalView);

    PreprocessInput missingFramePreprocessInput;
    auto missingFramePreprocessResult = nullPreprocessStage.run(missingFramePreprocessInput);
    assert(!missingFramePreprocessResult);
    assert(missingFramePreprocessResult.code == TrackingStatusCode::InvalidInput);

    ReferenceResult initializerReference;
    initializerReference.frameId = 31;
    initializerReference.source = ReferenceSource::TsdfRaycast;
    initializerReference.quality = referenceQuality;

    FrameQuality initializerFrameQuality;
    initializerFrameQuality.frameId = 31;
    initializerFrameQuality.status = TrackingStatusCode::NotImplemented;
    initializerFrameQuality.reason = FrameQualityReason::NotEvaluated;

    PoseInitializerInput initializerInput;
    initializerInput.frameId = 31;
    initializerInput.reference = initializerReference;
    initializerInput.priorCandidates.push_back(priorCandidate);
    initializerInput.frameQuality = initializerFrameQuality;

    NullPoseInitializer nullPoseInitializer;
    auto initializerResult = nullPoseInitializer.select(initializerInput);
    assert(!initializerResult);
    assert(initializerResult.code == TrackingStatusCode::NotImplemented);
    assert(initializerResult.error.module == "NullPoseInitializer");
    assert(initializerResult.value.frameId == 31);
    assert(initializerResult.value.status == TrackingStatusCode::NotImplemented);
    assert(!initializerResult.value.poseValid);
    assert(initializerResult.value.selectedPriorSource == MotionPriorSource::None);
    assert(initializerResult.value.referenceSource == ReferenceSource::TsdfRaycast);

    TrackingPipelineInput pipelineInput;
    pipelineInput.frame = &ingressResult.value;
    pipelineInput.context = context;

    NullTrackingPipeline nullPipeline;
    auto pipelineResult = nullPipeline.process(pipelineInput);
    assert(!pipelineResult);
    assert(pipelineResult.code == TrackingStatusCode::NotImplemented);
    assert(pipelineResult.error.module == "NullTrackingPipeline");
    assert(pipelineResult.value.frameId == 31);
    assert(pipelineResult.value.status == TrackingStatusCode::NotImplemented);
    assert(!pipelineResult.value.completed);
    assert(pipelineResult.value.decision.type == TrackingDecisionType::Dropped);
    assert(pipelineResult.value.stageStatuses.size() == 1);
    assert(pipelineResult.value.stageStatuses.front().stage == TrackingPipelineStage::Pipeline);
    assert(pipelineResult.value.stageStatuses.front().status == TrackingStatusCode::NotImplemented);

    TrackingPipelineInput missingFramePipelineInput;
    auto missingFramePipelineResult = nullPipeline.process(missingFramePipelineInput);
    assert(!missingFramePipelineResult);
    assert(missingFramePipelineResult.code == TrackingStatusCode::InvalidInput);

    NullPreprocessStage nullPipelinePreprocess;
    NullFrameQualityEvaluator nullPipelineQuality;
    NullReferenceProvider nullPipelineReference;
    NullMotionPriorEstimator nullPipelinePrior;
    NullPoseInitializer nullPipelineInitializer;
    NullFineAligner nullPipelineAligner;
    NullPoseValidator nullPipelineValidator;
    NullReLOCAdapter nullPipelineReloc;
    NullStateCommitStage nullPipelineCommit;
    NullTrackingMetricsSink nullPipelineMetrics;
    NullResultPublisher nullPipelinePublisher;
    OptimizationScheduler nullPipelineScheduler;

    BasicTrackingPipeline basicNullPipeline(nullPipelinePreprocess,
                                            nullPipelineQuality,
                                            nullPipelineReference,
                                            nullPipelinePrior,
                                            nullPipelineInitializer,
                                            nullPipelineAligner,
                                            nullPipelineValidator,
                                            nullPipelineReloc,
                                            nullPipelineCommit,
                                            nullPipelineMetrics,
                                            nullPipelinePublisher,
                                            nullPipelineScheduler);
    auto basicNullResult = basicNullPipeline.process(pipelineInput);
    assert(!basicNullResult);
    assert(basicNullResult.code == TrackingStatusCode::NotImplemented);
    assert(basicNullResult.error.module == "BasicTrackingPipeline");
    assert(basicNullResult.value.frameId == 31);
    assert(!basicNullResult.value.completed);
    assert(basicNullResult.value.decision.type == TrackingDecisionType::Dropped);
    assert(hasStageStatus(basicNullResult.value.stageStatuses,
                          TrackingPipelineStage::Preprocess,
                          TrackingStatusCode::NotImplemented));
    assert(hasStageStatus(basicNullResult.value.stageStatuses,
                          TrackingPipelineStage::FrameQuality,
                          TrackingStatusCode::NotImplemented));
    assert(hasStageStatus(basicNullResult.value.stageStatuses,
                          TrackingPipelineStage::Reference,
                          TrackingStatusCode::NotImplemented));
    assert(hasStageStatus(basicNullResult.value.stageStatuses,
                          TrackingPipelineStage::MotionPrior,
                          TrackingStatusCode::NotImplemented));
    assert(hasStageStatus(basicNullResult.value.stageStatuses,
                          TrackingPipelineStage::PoseInitializer,
                          TrackingStatusCode::NotImplemented));
    assert(hasStageStatus(basicNullResult.value.stageStatuses,
                          TrackingPipelineStage::FineAlign,
                          TrackingStatusCode::NotImplemented));
    assert(hasStageStatus(basicNullResult.value.stageStatuses,
                          TrackingPipelineStage::PoseValidate,
                          TrackingStatusCode::NotImplemented));
    assert(hasStageStatus(basicNullResult.value.stageStatuses,
                          TrackingPipelineStage::OptimizationScheduler,
                          TrackingStatusCode::Ok));
    assert(hasStageStatus(basicNullResult.value.stageStatuses,
                          TrackingPipelineStage::Metrics,
                          TrackingStatusCode::Ok));
    assert(hasStageStatus(basicNullResult.value.stageStatuses,
                          TrackingPipelineStage::ResultPublisher,
                          TrackingStatusCode::Ok));
    assert(nullPipelineScheduler.eventCount() == 1);
    assert(nullPipelineScheduler.events().back().type == OptimizationEventType::TrackingRisk);
    assert(nullPipelineScheduler.events().back().frameId == 31);
    assert(nullPipelineMetrics.frameSummaryCount() == 1);
    assert(nullPipelineMetrics.stageLogCount() == basicNullResult.value.stageStatuses.size());
    assert(nullPipelinePublisher.publishCount() == 1);
    assert(nullPipelinePublisher.emittedCallbackCount() == 0);

    AcceptingPreprocessStage acceptingPreprocess;
    AcceptingFrameQualityEvaluator acceptingQuality;
    AcceptingReferenceProvider acceptingReference;
    AcceptingMotionPriorEstimator acceptingPrior;
    AcceptingPoseInitializer acceptingInitializer;
    AcceptingFineAligner acceptingAligner;
    AcceptingPoseValidator acceptingValidator;
    NullReLOCAdapter acceptingReloc;
    InMemoryFrameHistory acceptingHistory;
    HistoryStateCommitStage acceptingCommit(acceptingHistory);
    NullTrackingMetricsSink acceptingMetrics;
    NullResultPublisher acceptingPublisher;
    OptimizationScheduler acceptingScheduler;

    BasicTrackingPipeline acceptingPipeline(acceptingPreprocess,
                                            acceptingQuality,
                                            acceptingReference,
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

    DefaultTrackingPipelineComponents defaultComponents;
    assert(defaultComponents.history().size() == 0);
    assert(defaultComponents.scheduler().mode() == OptimizationMode::Mode00);
    assert(defaultComponents.scheduler().eventCount() == 0);
    assert(defaultComponents.metricsSink().frameSummaryCount() == 0);
    assert(defaultComponents.publisher().publishCount() == 0);

    auto defaultComponentsResult = defaultComponents.pipeline().process(pipelineInput);
    assert(!defaultComponentsResult);
    assert(defaultComponentsResult.code == TrackingStatusCode::NotImplemented);
    assert(defaultComponentsResult.error.module == "BasicTrackingPipeline");
    assert(defaultComponentsResult.value.frameId == 31);
    assert(!defaultComponentsResult.value.completed);
    assert(hasStageStatus(defaultComponentsResult.value.stageStatuses,
                          TrackingPipelineStage::Preprocess,
                          TrackingStatusCode::NotImplemented));
    assert(hasStageStatus(defaultComponentsResult.value.stageStatuses,
                          TrackingPipelineStage::OptimizationScheduler,
                          TrackingStatusCode::Ok));
    assert(hasStageStatus(defaultComponentsResult.value.stageStatuses,
                          TrackingPipelineStage::Metrics,
                          TrackingStatusCode::Ok));
    assert(hasStageStatus(defaultComponentsResult.value.stageStatuses,
                          TrackingPipelineStage::ResultPublisher,
                          TrackingStatusCode::Ok));
    assert(defaultComponents.history().size() == 0);
    assert(defaultComponents.scheduler().eventCount() == 1);
    assert(defaultComponents.scheduler().events().back().type == OptimizationEventType::TrackingRisk);
    assert(defaultComponents.scheduler().events().back().frameId == 31);
    assert(defaultComponents.metricsSink().frameSummaryCount() == 1);
    assert(defaultComponents.metricsSink().stageLogCount() == defaultComponentsResult.value.stageStatuses.size());
    assert(defaultComponents.publisher().publishCount() == 1);
    assert(defaultComponents.publisher().emittedCallbackCount() == 0);

    DefaultTrackingPipelineComponents modeComponents(OptimizationMode::Mode11);
    assert(modeComponents.scheduler().mode() == OptimizationMode::Mode11);
    auto modeComponentsResult = modeComponents.pipeline().process(pipelineInput);
    assert(!modeComponentsResult);
    assert(modeComponentsResult.code == TrackingStatusCode::NotImplemented);
    assert(modeComponents.scheduler().events().back().mode == OptimizationMode::Mode11);

    TrackingSession pipelineSession;
    ingressInput.surfaceSource = &cpuToken;
    auto sessionPipelineResult = pipelineSession.processFrame(ingressInput, nullPipeline, context);
    assert(!sessionPipelineResult);
    assert(sessionPipelineResult.code == TrackingStatusCode::NotImplemented);
    assert(sessionPipelineResult.value.frameId == 31);
    assert(sessionPipelineResult.value.status == TrackingStatusCode::NotImplemented);
    assert(pipelineSession.processedFrameCount() == 1);
    assert(pipelineSession.lastFrameId() == 31);

    TrackingFacade frameFacade;
    auto idleFacadeInjectedFrameResult = frameFacade.processFrame(ingressInput, nullPipeline, context);
    assert(!idleFacadeInjectedFrameResult);
    assert(idleFacadeInjectedFrameResult.code == TrackingStatusCode::InvalidInput);

    auto idleFacadeDefaultFrameResult = frameFacade.processFrame(ingressInput, context);
    assert(!idleFacadeDefaultFrameResult);
    assert(idleFacadeDefaultFrameResult.code == TrackingStatusCode::InvalidInput);

    assert(frameFacade.init() == TrackingStatusCode::Ok);
    assert(frameFacade.setOptimizationMode(OptimizationMode::Mode11) == TrackingStatusCode::Ok);
    assert(frameFacade.defaultComponents().scheduler().mode() == OptimizationMode::Mode11);
    assert(frameFacade.start() == TrackingStatusCode::Ok);
    auto facadeFrameResult = frameFacade.processFrame(ingressInput, nullPipeline, context);
    assert(!facadeFrameResult);
    assert(facadeFrameResult.code == TrackingStatusCode::NotImplemented);
    assert(facadeFrameResult.value.frameId == 31);
    assert(frameFacade.lifecycleState() == ScanLifecycleState::Running);
    assert(frameFacade.session().processedFrameCount() == 1);
    assert(frameFacade.session().lastFrameId() == 31);

    auto facadeDefaultFrameResult = frameFacade.processFrame(ingressInput, context);
    assert(!facadeDefaultFrameResult);
    assert(facadeDefaultFrameResult.code == TrackingStatusCode::NotImplemented);
    assert(facadeDefaultFrameResult.value.frameId == 31);
    assert(!facadeDefaultFrameResult.value.completed);
    assert(hasStageStatus(facadeDefaultFrameResult.value.stageStatuses,
                          TrackingPipelineStage::Preprocess,
                          TrackingStatusCode::NotImplemented));
    assert(hasStageStatus(facadeDefaultFrameResult.value.stageStatuses,
                          TrackingPipelineStage::OptimizationScheduler,
                          TrackingStatusCode::Ok));
    assert(frameFacade.defaultComponents().history().size() == 0);
    assert(frameFacade.defaultComponents().scheduler().eventCount() == 1);
    assert(frameFacade.defaultComponents().scheduler().events().back().type == OptimizationEventType::TrackingRisk);
    assert(frameFacade.defaultComponents().scheduler().events().back().mode == OptimizationMode::Mode11);
    assert(frameFacade.defaultComponents().metricsSink().frameSummaryCount() == 1);
    assert(frameFacade.defaultComponents().metricsSink().frameSourceSummaryCount() == 0);
    assert(frameFacade.defaultComponents().publisher().publishCount() == 1);
    assert(frameFacade.session().processedFrameCount() == 2);
    assert(frameFacade.session().lastFrameId() == 31);
    const auto frameFacadeSnapshot = frameFacade.snapshotSummary();
    assert(frameFacadeSnapshot.lifecycleState == ScanLifecycleState::Running);
    assert(frameFacadeSnapshot.optimizationMode == OptimizationMode::Mode11);
    assert(frameFacadeSnapshot.processedFrameCount == 2);
    assert(frameFacadeSnapshot.lastFrameId == 31);
    assert(frameFacadeSnapshot.frameSummaryCount == 1);
    assert(frameFacadeSnapshot.frameSourceSummaryCount == 0);

    SyntheticSurfaceFrameSource facadeSurfaceSource({{301, 301000000, 11, 7}});
    auto facadeSourceFrame = facadeSurfaceSource.nextFrame();
    assert(facadeSourceFrame);
    assert(facadeSourceFrame.value.frame.has_value());
    assert(facadeSourceFrame.value.frameId == 301);

    TrackingFacade surfaceFacade;
    assert(surfaceFacade.init() == TrackingStatusCode::Ok);
    assert(surfaceFacade.start() == TrackingStatusCode::Ok);
    auto surfaceFacadeFrameResult = surfaceFacade.processFrame(*facadeSourceFrame.value.frame, context);
    assert(!surfaceFacadeFrameResult);
    assert(surfaceFacadeFrameResult.code == TrackingStatusCode::NotImplemented);
    assert(surfaceFacadeFrameResult.value.frameId == 301);
    assert(surfaceFacade.session().processedFrameCount() == 1);
    assert(surfaceFacade.session().lastFrameId() == 301);
    assert(surfaceFacade.stop() == TrackingStatusCode::Ok);
    const auto surfaceFacadeSnapshot = surfaceFacade.snapshotSummary();
    assert(surfaceFacadeSnapshot.lifecycleState == ScanLifecycleState::Idle);
    assert(surfaceFacadeSnapshot.processedFrameCount == 1);
    assert(surfaceFacadeSnapshot.lastFrameId == 301);
    assert(surfaceFacadeSnapshot.frameSourceSummaryCount == 0);

    TrackingFacade runtimeFacade;
    assert(runtimeFacade.setOptimizationMode(OptimizationMode::Mode10) == TrackingStatusCode::Ok);
    SyntheticSurfaceFrameSource runtimeSource({{401, 401000000, 8, 6},
                                               {402, 402000000, 9, 7}});
    SourceDrivenTrackingRuntime runtime;
    auto runtimeRunResult = runtime.run(runtimeFacade, runtimeSource, context);
    assert(runtimeRunResult);
    assert(runtimeRunResult.value.initStatus == TrackingStatusCode::Ok);
    assert(runtimeRunResult.value.startStatus == TrackingStatusCode::Ok);
    assert(runtimeRunResult.value.frameStatus == TrackingStatusCode::NotImplemented);
    assert(runtimeRunResult.value.stopStatus == TrackingStatusCode::Ok);
    assert(runtimeRunResult.value.frameId == 402);
    assert(runtimeRunResult.value.sourceDiagnostics.frameCount == 2);
    assert(runtimeRunResult.value.sourceDiagnostics.exhaustedCount == 1);
    assert(runtimeRunResult.value.sourceDiagnostics.syntheticCount == 2);
    assert(runtimeRunResult.value.facadeSummary.optimizationMode == OptimizationMode::Mode10);
    assert(runtimeRunResult.value.facadeSummary.processedFrameCount == 2);
    assert(runtimeRunResult.value.facadeSummary.lastFrameId == 402);
    assert(runtimeRunResult.value.facadeSummary.schedulerEventCount == 3);
    assert(runtimeRunResult.value.facadeSummary.trackingRiskEventCount == 2);
    assert(runtimeRunResult.value.facadeSummary.stopEventCount == 1);
    assert(runtimeRunResult.value.facadeSummary.frameSummaryCount == 2);
    assert(runtimeRunResult.value.facadeSummary.frameSourceSummaryCount == 1);
    assert(runtimeRunResult.value.facadeSummary.publishCount == 2);
    assert(runtimeFacade.lifecycleState() == ScanLifecycleState::Idle);

    TrackingV3ContractRunner sequenceRunner(OptimizationMode::Mode01);
    std::vector<TrackingV3ContractFrameSpec> contractSequence;
    contractSequence.push_back({101, 101000000, 8, 6});
    contractSequence.push_back({102, 102000000, 9, 7});
    contractSequence.push_back({103, 103000000, 10, 8});

    auto contractSequenceResult = sequenceRunner.runSequence(contractSequence, context);
    assert(contractSequenceResult);
    assert(contractSequenceResult.value.initStatus == TrackingStatusCode::Ok);
    assert(contractSequenceResult.value.startStatus == TrackingStatusCode::Ok);
    assert(contractSequenceResult.value.frameStatus == TrackingStatusCode::NotImplemented);
    assert(contractSequenceResult.value.stopStatus == TrackingStatusCode::Ok);
    assert(!contractSequenceResult.value.frameCompleted);
    assert(contractSequenceResult.value.frameId == 103);
    assert(contractSequenceResult.value.processedFrameCount == 3);
    assert(contractSequenceResult.value.lastFrameId == 103);
    assert(contractSequenceResult.value.optimizationMode == OptimizationMode::Mode01);
    assert(contractSequenceResult.value.historySize == 0);
    assert(contractSequenceResult.value.sourceDiagnostics.frameCount == 3);
    assert(contractSequenceResult.value.sourceDiagnostics.exhaustedCount == 1);
    assert(contractSequenceResult.value.sourceDiagnostics.failureCount == 0);
    assert(contractSequenceResult.value.sourceDiagnostics.syntheticCount == 3);
    assert(contractSequenceResult.value.sourceDiagnostics.legacyPointCount == 0);
    assert(contractSequenceResult.value.sourceDiagnostics.legacyRangeCount == 0);
    assert(contractSequenceResult.value.sourceDiagnostics.countFor(SurfaceSourceKind::Synthetic) == 3);
    assert(contractSequenceResult.value.schedulerEventCount == 4);
    assert(contractSequenceResult.value.trackingRiskEventCount == 3);
    assert(contractSequenceResult.value.frameAcceptedEventCount == 0);
    assert(contractSequenceResult.value.stopEventCount == 1);
    assert(contractSequenceResult.value.frameSummaryCount == 3);
    assert(contractSequenceResult.value.frameSourceSummaryCount == 1);
    assert(contractSequenceResult.value.publishCount == 3);
    assert(sequenceRunner.facade().lifecycleState() == ScanLifecycleState::Idle);

    TrackingV3ContractRunner emptySequenceRunner;
    std::vector<TrackingV3ContractFrameSpec> emptyContractSequence;
    auto emptyContractSequenceResult = emptySequenceRunner.runSequence(emptyContractSequence, context);
    assert(!emptyContractSequenceResult);
    assert(emptyContractSequenceResult.code == TrackingStatusCode::InvalidInput);
    assert(emptyContractSequenceResult.value.initStatus == TrackingStatusCode::Ok);
    assert(emptyContractSequenceResult.value.startStatus == TrackingStatusCode::Ok);
    assert(emptyContractSequenceResult.value.frameStatus == TrackingStatusCode::InvalidInput);
    assert(emptyContractSequenceResult.value.stopStatus == TrackingStatusCode::Ok);
    assert(emptyContractSequenceResult.value.sourceDiagnostics.frameCount == 0);
    assert(emptyContractSequenceResult.value.sourceDiagnostics.exhaustedCount == 1);
    assert(emptyContractSequenceResult.value.sourceDiagnostics.failureCount == 0);
    assert(emptyContractSequenceResult.value.schedulerEventCount == 1);
    assert(emptyContractSequenceResult.value.stopEventCount == 1);
    assert(emptyContractSequenceResult.value.frameSourceSummaryCount == 1);
    assert(emptySequenceRunner.facade().lifecycleState() == ScanLifecycleState::Idle);

    TrackingV3ContractRunner invalidSequenceRunner;
    std::vector<TrackingV3ContractFrameSpec> invalidContractSequence;
    invalidContractSequence.push_back({201, 201000000, 8, 6});
    invalidContractSequence.push_back({202, 202000000, 0, 6});
    auto invalidContractSequenceResult = invalidSequenceRunner.runSequence(invalidContractSequence, context);
    assert(!invalidContractSequenceResult);
    assert(invalidContractSequenceResult.code == TrackingStatusCode::InvalidInput);
    assert(invalidContractSequenceResult.value.frameId == 202);
    assert(invalidContractSequenceResult.value.processedFrameCount == 1);
    assert(invalidContractSequenceResult.value.sourceDiagnostics.frameCount == 1);
    assert(invalidContractSequenceResult.value.sourceDiagnostics.exhaustedCount == 0);
    assert(invalidContractSequenceResult.value.sourceDiagnostics.failureCount == 1);
    assert(invalidContractSequenceResult.value.sourceDiagnostics.syntheticCount == 1);
    assert(invalidContractSequenceResult.value.schedulerEventCount == 2);
    assert(invalidContractSequenceResult.value.trackingRiskEventCount == 1);
    assert(invalidContractSequenceResult.value.stopEventCount == 1);
    assert(invalidContractSequenceResult.value.frameSourceSummaryCount == 1);
    assert(invalidSequenceRunner.facade().lifecycleState() == ScanLifecycleState::Idle);

    SyntheticSurfaceFrameSource contractSource({{301, 301000000, 8, 6},
                                                {302, 302000000, 9, 7}});
    TrackingV3ContractRunner sourceRunner(OptimizationMode::Mode10);
    auto sourceRunResult = sourceRunner.run(contractSource, context);
    assert(sourceRunResult);
    assert(sourceRunResult.value.frameId == 302);
    assert(sourceRunResult.value.processedFrameCount == 2);
    assert(sourceRunResult.value.lastFrameId == 302);
    assert(sourceRunResult.value.sourceDiagnostics.frameCount == 2);
    assert(sourceRunResult.value.sourceDiagnostics.exhaustedCount == 1);
    assert(sourceRunResult.value.sourceDiagnostics.failureCount == 0);
    assert(sourceRunResult.value.sourceDiagnostics.syntheticCount == 2);
    assert(sourceRunResult.value.sourceDiagnostics.legacyPointCount == 0);
    assert(sourceRunResult.value.sourceDiagnostics.legacyRangeCount == 0);
    assert(sourceRunResult.value.schedulerEventCount == 3);
    assert(sourceRunResult.value.trackingRiskEventCount == 2);
    assert(sourceRunResult.value.stopEventCount == 1);
    assert(sourceRunResult.value.frameSourceSummaryCount == 1);
    assert(sourceRunner.facade().lifecycleState() == ScanLifecycleState::Idle);

    auto exhaustedContractSource = contractSource.nextFrame();
    assert(exhaustedContractSource);
    assert(!exhaustedContractSource.value.frame.has_value());

    const char* contractCliArgs[] = {
        "TrackingV3ContractRunner",
        "--frame-id",
        "86",
        "--timestamp-ns",
        "86000000",
        "--width",
        "18",
        "--height",
        "10",
        "--mode",
        "11",
    };
    std::ostringstream contractCliOut;
    std::ostringstream contractCliErr;
    const int contractCliExit =
        runTrackingV3ContractRunnerCli(static_cast<int>(sizeof(contractCliArgs) / sizeof(contractCliArgs[0])),
                                       contractCliArgs,
                                       contractCliOut,
                                       contractCliErr);
    const std::string contractCliOutput = contractCliOut.str();
    assert(contractCliExit == 0);
    assert(contractCliErr.str().empty());
    assert(contractCliOutput.find("TrackingV3ContractRunner") != std::string::npos);
    assert(contractCliOutput.find("frameId=105") != std::string::npos);
    assert(contractCliOutput.find("mode=11") != std::string::npos);
    assert(contractCliOutput.find("frameStatus=-8") != std::string::npos);
    assert(contractCliOutput.find("processedFrames=20") != std::string::npos);
    assert(contractCliOutput.find("lastFrameId=105") != std::string::npos);
    assert(contractCliOutput.find("sourceFrames=20") != std::string::npos);
    assert(contractCliOutput.find("sourceExhausted=1") != std::string::npos);
    assert(contractCliOutput.find("sourceFailures=0") != std::string::npos);
    assert(contractCliOutput.find("sourceSynthetic=20") != std::string::npos);
    assert(contractCliOutput.find("sourceLegacyPoint=0") != std::string::npos);
    assert(contractCliOutput.find("sourceLegacyRange=0") != std::string::npos);
    assert(contractCliOutput.find("events=21") != std::string::npos);
    assert(contractCliOutput.find("trackingRiskEvents=20") != std::string::npos);
    assert(contractCliOutput.find("stopEvents=1") != std::string::npos);
    assert(contractCliOutput.find("acceptedEvents=0") != std::string::npos);
    assert(contractCliOutput.find("frameSummaries=20") != std::string::npos);
    assert(contractCliOutput.find("sourceSummaries=1") != std::string::npos);
    assert(contractCliOutput.find("publishes=20") != std::string::npos);
    assert(contractCliOutput.find("realData=false") != std::string::npos);
    assert(contractCliOutput.find("legacyAlgorithm=false") != std::string::npos);

    const char* contractSequenceCliArgs[] = {
        "TrackingV3ContractRunner",
        "--frame-id",
        "120",
        "--timestamp-ns",
        "120000000",
        "--width",
        "12",
        "--height",
        "9",
        "--frames",
        "3",
        "--mode",
        "10",
    };
    std::ostringstream contractSequenceCliOut;
    std::ostringstream contractSequenceCliErr;
    const int contractSequenceCliExit = runTrackingV3ContractRunnerCli(
        static_cast<int>(sizeof(contractSequenceCliArgs) / sizeof(contractSequenceCliArgs[0])),
        contractSequenceCliArgs,
        contractSequenceCliOut,
        contractSequenceCliErr);
    const std::string contractSequenceCliOutput = contractSequenceCliOut.str();
    assert(contractSequenceCliExit == 0);
    assert(contractSequenceCliErr.str().empty());
    assert(contractSequenceCliOutput.find("frameId=122") != std::string::npos);
    assert(contractSequenceCliOutput.find("mode=10") != std::string::npos);
    assert(contractSequenceCliOutput.find("processedFrames=3") != std::string::npos);
    assert(contractSequenceCliOutput.find("lastFrameId=122") != std::string::npos);
    assert(contractSequenceCliOutput.find("sourceFrames=3") != std::string::npos);
    assert(contractSequenceCliOutput.find("sourceExhausted=1") != std::string::npos);
    assert(contractSequenceCliOutput.find("sourceSynthetic=3") != std::string::npos);
    assert(contractSequenceCliOutput.find("events=4") != std::string::npos);
    assert(contractSequenceCliOutput.find("trackingRiskEvents=3") != std::string::npos);
    assert(contractSequenceCliOutput.find("stopEvents=1") != std::string::npos);
    assert(contractSequenceCliOutput.find("frameSummaries=3") != std::string::npos);
    assert(contractSequenceCliOutput.find("sourceSummaries=1") != std::string::npos);
    assert(contractSequenceCliOutput.find("publishes=3") != std::string::npos);
    assert(contractSequenceCliOutput.find("realData=false") != std::string::npos);
    assert(contractSequenceCliOutput.find("legacyAlgorithm=false") != std::string::npos);

    GpuResourceRequest gpuResourceRequest;
    gpuResourceRequest.frameId = 31;
    gpuResourceRequest.requestedBytes = 4096;
    gpuResourceRequest.requestedResidency = FrameResidency::DevicePreferred;

    NullGpuResourceManager nullGpuResourceManager;
    auto gpuResourceResult = nullGpuResourceManager.allocate(gpuResourceRequest);
    assert(!gpuResourceResult);
    assert(gpuResourceResult.code == TrackingStatusCode::DeviceUnavailable);
    assert(gpuResourceResult.error.module == "NullGpuResourceManager");
    assert(gpuResourceResult.value.frameId == 31);
    assert(gpuResourceResult.value.status == TrackingStatusCode::DeviceUnavailable);
    assert(gpuResourceResult.value.devicePtr == nullptr);

    DeviceFrameCacheRequest deviceCacheRequest;
    deviceCacheRequest.frame = &ingressResult.value;
    deviceCacheRequest.context = context;

    NullDeviceFrameCache nullDeviceFrameCache;
    auto deviceCacheResult = nullDeviceFrameCache.ensureDeviceFrame(deviceCacheRequest);
    assert(!deviceCacheResult);
    assert(deviceCacheResult.code == TrackingStatusCode::DeviceUnavailable);
    assert(deviceCacheResult.error.module == "NullDeviceFrameCache");
    assert(deviceCacheResult.value.frameId == 31);
    assert(deviceCacheResult.value.status == TrackingStatusCode::DeviceUnavailable);
    assert(deviceCacheResult.value.frame == nullptr);

    NullFrameHistory nullFrameHistory;
    TrackingFrameRecord historyRecord;
    historyRecord.frameId = 31;
    historyRecord.poseValid = true;
    assert(nullFrameHistory.append(historyRecord) == TrackingStatusCode::NotImplemented);
    assert(nullFrameHistory.size() == 0);
    auto lastHistoryFrame = nullFrameHistory.lastFrame();
    assert(!lastHistoryFrame);
    assert(lastHistoryFrame.code == TrackingStatusCode::NotImplemented);
    assert(!lastHistoryFrame.value.has_value());

    InMemoryFrameHistory inMemoryFrameHistory;
    assert(inMemoryFrameHistory.size() == 0);
    assert(inMemoryFrameHistory.append(historyRecord) == TrackingStatusCode::Ok);
    assert(inMemoryFrameHistory.size() == 1);
    auto inMemoryLastFrame = inMemoryFrameHistory.lastFrame();
    assert(inMemoryLastFrame);
    assert(inMemoryLastFrame.value.has_value());
    assert(inMemoryLastFrame.value->frameId == 31);
    assert(inMemoryLastFrame.value->poseValid);

    InMemoryFrameHistory commitFrameHistory;
    HistoryStateCommitStage historyCommitStage(commitFrameHistory);
    auto historyCommitResult = historyCommitStage.commit(commitInput);
    assert(historyCommitResult);
    assert(historyCommitResult.code == TrackingStatusCode::Ok);
    assert(historyCommitResult.value.frameId == 31);
    assert(historyCommitResult.value.committed);
    assert(historyCommitResult.value.frameRecord.frameId == 31);
    assert(historyCommitResult.value.frameRecord.poseValid);
    assert(historyCommitResult.value.historyEvent.historyUpdated);
    assert(historyCommitResult.value.log.event == StateCommitLogEvent::CommitAccepted);
    assert(commitFrameHistory.size() == 1);
    auto committedLastFrame = commitFrameHistory.lastFrame();
    assert(committedLastFrame);
    assert(committedLastFrame.value->frameId == 31);

    TrackingPublishRecord publishRecord;
    publishRecord.frameId = 31;
    publishRecord.status = TrackingStatusCode::Ok;
    publishRecord.decision = commitInput.decision;
    publishRecord.committed = true;

    NullResultPublisher nullResultPublisher;
    assert(nullResultPublisher.publish(publishRecord) == TrackingStatusCode::Ok);
    assert(nullResultPublisher.publishCount() == 1);
    assert(nullResultPublisher.emittedCallbackCount() == 0);

    SurfaceFrameDescriptor surfaceDescriptor;
    surfaceDescriptor.frameId = 88;
    surfaceDescriptor.timestampNs = 88000000;
    surfaceDescriptor.extent.width = 2;
    surfaceDescriptor.extent.height = 1;
    surfaceDescriptor.residency = FrameResidency::HostOnly;

    SurfaceFrame surfaceFrame(surfaceDescriptor);
    assert(surfaceFrame.frameId() == 88);
    assert(surfaceFrame.timestampNs() == 88000000);
    assert(surfaceFrame.extent().width == 2);
    assert(surfaceFrame.extent().height == 1);
    assert(surfaceFrame.residency() == FrameResidency::HostOnly);
    assert(surfaceFrame.storage().empty());

    float surfacePositions[6] = {0.0F, 0.0F, 0.0F, 1.0F, 2.0F, 3.0F};
    auto positionTensor = SurfaceTensor::external(SurfaceAttributeKey::Positions,
                                                  SurfaceScalarType::Float32,
                                                  SurfaceTensorShape::image(1, 2, 3),
                                                  surfacePositions,
                                                  FrameResidency::HostOnly);
    assert(positionTensor.key() == SurfaceAttributeKey::Positions);
    assert(positionTensor.scalarType() == SurfaceScalarType::Float32);
    assert(positionTensor.rank() == 3);
    assert(positionTensor.elementCount() == 6);
    assert(positionTensor.byteSize() == sizeof(surfacePositions));
    assert(positionTensor.data() == surfacePositions);
    assert(surfaceFrame.storage().setTensor(positionTensor) == TrackingStatusCode::Ok);

    unsigned char surfaceValidity[2] = {1U, 0U};
    auto validityTensor = SurfaceTensor::external(SurfaceAttributeKey::Validity,
                                                  SurfaceScalarType::UInt8,
                                                  SurfaceTensorShape::image(1, 2, 1),
                                                  surfaceValidity,
                                                  FrameResidency::HostOnly);
    assert(surfaceFrame.storage().setTensor(validityTensor) == TrackingStatusCode::Ok);
    assert(surfaceFrame.storage().size() == 2);

    SurfaceView cpuSurfaceView = surfaceFrame.view(FrameResidency::HostOnly);
    assert(cpuSurfaceView.frameId() == 88);
    assert(cpuSurfaceView.residency() == FrameResidency::HostOnly);
    assert(cpuSurfaceView.hasAttribute(SurfaceAttributeKey::Positions));
    assert(cpuSurfaceView.hasAttribute(SurfaceAttributeKey::Validity));
    assert(!cpuSurfaceView.hasAttribute(SurfaceAttributeKey::Colors));
    auto viewedPositions = cpuSurfaceView.tensor(SurfaceAttributeKey::Positions);
    assert(viewedPositions);
    assert(viewedPositions.value->data() == surfacePositions);
    auto missingColors = cpuSurfaceView.tensor(SurfaceAttributeKey::Colors);
    assert(!missingColors);
    assert(missingColors.code == TrackingStatusCode::InvalidInput);

    int devicePositionToken = 0;
    SurfaceFrameDescriptor deviceSurfaceDescriptor = surfaceDescriptor;
    deviceSurfaceDescriptor.frameId = 89;
    deviceSurfaceDescriptor.residency = FrameResidency::DevicePreferred;
    SurfaceFrame deviceSurfaceFrame(deviceSurfaceDescriptor);
    auto deviceTensor = SurfaceTensor::external(SurfaceAttributeKey::Positions,
                                                SurfaceScalarType::Float32,
                                                SurfaceTensorShape::packed(2, 3),
                                                &devicePositionToken,
                                                FrameResidency::DeviceAvailable);
    assert(deviceSurfaceFrame.storage().setTensor(deviceTensor) == TrackingStatusCode::Ok);
    assert(deviceSurfaceFrame.residency() == FrameResidency::DeviceAvailable);
    SurfaceView deviceSurfaceView = deviceSurfaceFrame.view(FrameResidency::DevicePreferred);
    assert(deviceSurfaceView.hasAttribute(SurfaceAttributeKey::Positions));
    assert(deviceSurfaceView.tensor(SurfaceAttributeKey::Positions).value->data() == &devicePositionToken);

    SurfaceFrameIslandFilterOptions islandFilterOptions;
    islandFilterOptions.neighborhoodRadius = 1;
    islandFilterOptions.distanceThresholdMm = 0.5F;
    islandFilterOptions.minComponentSize = 4;
    std::vector<float> islandPositions(6U * 6U * 3U, 0.0F);
    std::vector<unsigned char> islandValidity(6U * 6U, 0U);
    auto setIslandPoint = [&](int x, int y, float z) {
        const std::size_t index = static_cast<std::size_t>(y * 6 + x);
        islandPositions[index * 3U] = static_cast<float>(x) * 0.1F;
        islandPositions[index * 3U + 1U] = static_cast<float>(y) * 0.1F;
        islandPositions[index * 3U + 2U] = z;
        islandValidity[index] = 1U;
    };
    for (int y = 0; y < 3; ++y) {
        for (int x = 0; x < 3; ++x) {
            setIslandPoint(x, y, 10.0F);
        }
    }
    setIslandPoint(4, 4, 10.0F);
    setIslandPoint(5, 5, 10.0F);

    SurfaceFrameIslandFilterInput islandFilterInput;
    islandFilterInput.positions = islandPositions.data();
    islandFilterInput.width = 6;
    islandFilterInput.height = 6;
    islandFilterInput.positionChannels = 3;
    islandFilterInput.validity = islandValidity.data();
    islandFilterInput.validityChannels = 1;
    islandFilterInput.options = islandFilterOptions;
    auto islandFilter = filterSurfaceFrameIslands(islandFilterInput);
    assert(islandFilter);
    assert(islandFilter.value.inputValidCount == 11);
    assert(islandFilter.value.outputValidCount == 9);
    assert(islandFilter.value.removedPointCount == 2);
    assert(islandFilter.value.componentCount == 2);
    assert(islandFilter.value.keptComponentCount == 1);
    assert(islandFilter.value.removedComponentCount == 1);

    int legacyPointImageToken = 0;
    LegacySurfaceFrameRequest legacyPointRequest;
    legacyPointRequest.frameId = 90;
    legacyPointRequest.timestampNs = 90000000;
    legacyPointRequest.width = 3;
    legacyPointRequest.height = 4;
    legacyPointRequest.legacyFrame = &legacyPointImageToken;

    LegacyPointImageSurfaceAdapter pointImageAdapter;
    auto adaptedPointSurface = pointImageAdapter.adapt(legacyPointRequest);
    assert(adaptedPointSurface);
    assert(adaptedPointSurface.value.frameId() == 90);
    assert(adaptedPointSurface.value.extent().width == 3);
    assert(adaptedPointSurface.value.extent().height == 4);
    assert(adaptedPointSurface.value.source().kind == SurfaceSourceKind::LegacyPointImage);
    assert(adaptedPointSurface.value.source().legacyFrame == &legacyPointImageToken);
    assert(adaptedPointSurface.value.storage().empty());

    int legacyRangeImageToken = 0;
    LegacySurfaceFrameRequest legacyRangeRequest = legacyPointRequest;
    legacyRangeRequest.frameId = 91;
    legacyRangeRequest.legacyFrame = &legacyRangeImageToken;

    LegacyRangeImageSurfaceAdapter rangeImageAdapter;
    auto adaptedRangeSurface = rangeImageAdapter.adapt(legacyRangeRequest);
    assert(adaptedRangeSurface);
    assert(adaptedRangeSurface.value.frameId() == 91);
    assert(adaptedRangeSurface.value.source().kind == SurfaceSourceKind::LegacyRangeImage);
    assert(adaptedRangeSurface.value.source().legacyFrame == &legacyRangeImageToken);
    assert(adaptedRangeSurface.value.storage().empty());

    ScannerSurfaceFrameAdapter scannerSurfaceAdapter;
    ScannerSurfaceFrameRequest scannerPointRequest;
    scannerPointRequest.frameId = 92;
    scannerPointRequest.timestampNs = 92000000;
    scannerPointRequest.width = 5;
    scannerPointRequest.height = 6;
    scannerPointRequest.sourceKind = SurfaceSourceKind::LegacyPointImage;
    scannerPointRequest.scannerFrame = &legacyPointImageToken;
    scannerPointRequest.ownerToken = &sourceToken;
    auto scannerPointSurface = scannerSurfaceAdapter.adapt(scannerPointRequest);
    assert(scannerPointSurface);
    assert(scannerPointSurface.value.frameId() == 92);
    assert(scannerPointSurface.value.extent().width == 5);
    assert(scannerPointSurface.value.extent().height == 6);
    assert(scannerPointSurface.value.source().kind == SurfaceSourceKind::LegacyPointImage);
    assert(scannerPointSurface.value.source().sourceFrame == &legacyPointImageToken);
    assert(scannerPointSurface.value.source().legacyFrame == &legacyPointImageToken);
    assert(scannerPointSurface.value.source().ownerToken == &sourceToken);

    ScannerSurfaceFrameRequest scannerRangeRequest = scannerPointRequest;
    scannerRangeRequest.frameId = 93;
    scannerRangeRequest.sourceKind = SurfaceSourceKind::LegacyRangeImage;
    scannerRangeRequest.scannerFrame = &legacyRangeImageToken;
    auto scannerRangeSurface = scannerSurfaceAdapter.adapt(scannerRangeRequest);
    assert(scannerRangeSurface);
    assert(scannerRangeSurface.value.frameId() == 93);
    assert(scannerRangeSurface.value.source().kind == SurfaceSourceKind::LegacyRangeImage);
    assert(scannerRangeSurface.value.source().sourceFrame == &legacyRangeImageToken);
    assert(scannerRangeSurface.value.source().legacyFrame == &legacyRangeImageToken);
    assert(scannerRangeSurface.value.source().ownerToken == &sourceToken);

    ScannerSurfaceFrameSource scannerSource({scannerPointRequest, scannerRangeRequest});
    auto scannerSourceFirst = scannerSource.nextFrame();
    assert(scannerSourceFirst);
    assert(scannerSourceFirst.value.frame.has_value());
    assert(scannerSourceFirst.value.frameId == 92);
    assert(scannerSourceFirst.value.frame->source().kind == SurfaceSourceKind::LegacyPointImage);
    assert(scannerSourceFirst.value.frame->source().ownerToken == &sourceToken);
    auto scannerSourceSecond = scannerSource.nextFrame();
    assert(scannerSourceSecond);
    assert(scannerSourceSecond.value.frame.has_value());
    assert(scannerSourceSecond.value.frameId == 93);
    assert(scannerSourceSecond.value.frame->source().kind == SurfaceSourceKind::LegacyRangeImage);
    auto scannerSourceDone = scannerSource.nextFrame();
    assert(scannerSourceDone);
    assert(!scannerSourceDone.value.frame.has_value());

    ScannerSurfaceFrameSource scannerRunSource({scannerPointRequest, scannerRangeRequest});
    TrackingV3ContractRunner scannerSourceRunner(OptimizationMode::Mode11);
    auto scannerSourceRun = scannerSourceRunner.run(scannerRunSource, context);
    assert(scannerSourceRun);
    assert(scannerSourceRun.value.sourceDiagnostics.frameCount == 2);
    assert(scannerSourceRun.value.sourceDiagnostics.exhaustedCount == 1);
    assert(scannerSourceRun.value.sourceDiagnostics.failureCount == 0);
    assert(scannerSourceRun.value.sourceDiagnostics.syntheticCount == 0);
    assert(scannerSourceRun.value.sourceDiagnostics.legacyPointCount == 1);
    assert(scannerSourceRun.value.sourceDiagnostics.legacyRangeCount == 1);
    assert(scannerSourceRun.value.sourceDiagnostics.countFor(SurfaceSourceKind::LegacyPointImage) == 1);
    assert(scannerSourceRun.value.sourceDiagnostics.countFor(SurfaceSourceKind::LegacyRangeImage) == 1);
    assert(scannerSourceRun.value.processedFrameCount == 2);
    assert(scannerSourceRun.value.lastFrameId == 93);
    assert(scannerSourceRun.value.frameSourceSummaryCount == 1);

    scannerRangeRequest.sourceKind = SurfaceSourceKind::Synthetic;
    auto scannerSyntheticSurface = scannerSurfaceAdapter.adapt(scannerRangeRequest);
    assert(!scannerSyntheticSurface);
    assert(scannerSyntheticSurface.code == TrackingStatusCode::InvalidInput);

    ScannerSurfaceFrameSource invalidScannerSource({scannerRangeRequest});
    auto invalidScannerSourceFrame = invalidScannerSource.nextFrame();
    assert(!invalidScannerSourceFrame);
    assert(invalidScannerSourceFrame.code == TrackingStatusCode::InvalidInput);
    assert(invalidScannerSourceFrame.value.frameId == 93);

    ScannerSurfaceFrameSource invalidScannerRunSource({scannerRangeRequest});
    TrackingV3ContractRunner invalidScannerRunner;
    auto invalidScannerRun = invalidScannerRunner.run(invalidScannerRunSource, context);
    assert(!invalidScannerRun);
    assert(invalidScannerRun.code == TrackingStatusCode::InvalidInput);
    assert(invalidScannerRun.value.sourceDiagnostics.frameCount == 0);
    assert(invalidScannerRun.value.sourceDiagnostics.exhaustedCount == 0);
    assert(invalidScannerRun.value.sourceDiagnostics.failureCount == 1);
    assert(invalidScannerRun.value.frameSourceSummaryCount == 1);

    NullSurfaceMap nullSurfaceMap;
    SurfaceMapIntegrationRequest mapIntegrationRequest;
    mapIntegrationRequest.frame = &surfaceFrame;
    mapIntegrationRequest.poseValid = true;
    auto nullMapIntegrate = nullSurfaceMap.integrate(mapIntegrationRequest);
    assert(!nullMapIntegrate);
    assert(nullMapIntegrate.code == TrackingStatusCode::NotImplemented);
    assert(nullMapIntegrate.value.backendKind == SurfaceMapBackendKind::None);
    assert(nullMapIntegrate.value.frameId == 88);

    SurfaceMapReferenceRequest mapReferenceRequest;
    mapReferenceRequest.frameId = 88;
    mapReferenceRequest.referenceSource = ReferenceSource::TsdfRaycast;
    auto nullMapReference = nullSurfaceMap.buildReference(mapReferenceRequest);
    assert(!nullMapReference);
    assert(nullMapReference.code == TrackingStatusCode::NotImplemented);
    assert(nullMapReference.value.backendKind == SurfaceMapBackendKind::None);
    assert(nullMapReference.value.reference.source == ReferenceSource::None);

    PointCloudSurfaceMap pointCloudSurfaceMap;
    assert(pointCloudSurfaceMap.backendKind() == SurfaceMapBackendKind::PointCloud);
    assert(pointCloudSurfaceMap.vertexCount() == 0);
    mapIntegrationRequest.frameToMapPose = Eigen::Matrix4f::Identity();
    mapIntegrationRequest.frameToMapPose(0, 3) = 10.0F;
    auto pointMapIntegrate = pointCloudSurfaceMap.integrate(mapIntegrationRequest);
    assert(pointMapIntegrate);
    assert(pointMapIntegrate.value.backendKind == SurfaceMapBackendKind::PointCloud);
    assert(pointMapIntegrate.value.frameId == 88);
    assert(pointMapIntegrate.value.integrated);
    assert(pointMapIntegrate.value.integratedPointCount == 1);
    assert(pointMapIntegrate.value.totalPointCount == 1);
    assert(pointCloudSurfaceMap.vertexCount() == 1);
    assert(pointCloudSurfaceMap.integratedFrameCount() == 1);
    auto pointMapSnapshot = pointCloudSurfaceMap.snapshot();
    assert(pointMapSnapshot.integratedFrameCount == 1);
    assert(pointMapSnapshot.vertices.size() == 1);
    assert(pointMapSnapshot.colors.size() == 1);
    assert(pointMapSnapshot.normals.size() == 1);
    assert(pointMapSnapshot.vertices.front().isApprox(Eigen::Vector3f(10.0F, 0.0F, 0.0F)));
    SurfaceMapReferenceRequest pointMapReferenceRequest;
    pointMapReferenceRequest.frameId = 88;
    PointCloudSurfaceMapSnapshot replacementSnapshot;
    replacementSnapshot.vertices = {Eigen::Vector3f(2.0F, 3.0F, 4.0F)};
    replacementSnapshot.colors = {Eigen::Vector3f(0.2F, 0.3F, 0.4F)};
    replacementSnapshot.normals = {Eigen::Vector3f(0.0F, 1.0F, 0.0F)};
    replacementSnapshot.integratedFrameCount = 7;
    PointCloudSurfaceMap replacementMap;
    replacementMap.replaceWithSnapshot(std::move(replacementSnapshot));
    assert(replacementMap.vertexCount() == 1);
    assert(replacementMap.integratedFrameCount() == 7);
    auto replacementReference = replacementMap.buildReference(pointMapReferenceRequest);
    assert(replacementReference);
    assert(replacementReference.value.reference.quality.validCount == 1);
    auto pointMapReference = pointCloudSurfaceMap.buildReference(pointMapReferenceRequest);
    assert(pointMapReference);
    assert(pointMapReference.value.backendKind == SurfaceMapBackendKind::PointCloud);
    assert(pointMapReference.value.reference.source == ReferenceSource::ProjectiveMapAssociation);
    assert(pointMapReference.value.reference.quality.validCount == 1);
    SurfaceMapReferenceRequest poseAwareReferenceRequest = pointMapReferenceRequest;
    poseAwareReferenceRequest.frame = &surfaceFrame;
    poseAwareReferenceRequest.predictedPose = Eigen::Matrix4f::Identity();
    poseAwareReferenceRequest.predictedPose(0, 3) = 10.0F;
    poseAwareReferenceRequest.predictedPoseValid = true;
    poseAwareReferenceRequest.predictedPoseSource = MotionPriorSource::Lk;
    auto poseAwareReference = pointCloudSurfaceMap.buildReference(poseAwareReferenceRequest);
    assert(poseAwareReference);
    assert(poseAwareReference.value.reference.quality.validCount == 1);
    assert(poseAwareReference.value.reference.quality.overlap == 1.0);
    poseAwareReferenceRequest.predictedPose(0, 3) = 30.0F;
    auto poseMismatchReference = pointCloudSurfaceMap.buildReference(poseAwareReferenceRequest);
    assert(poseMismatchReference);
    assert(poseMismatchReference.value.reference.quality.validCount == 0);
    assert(poseMismatchReference.value.reference.quality.overlap == 0.0);
    auto nearestPoint = pointCloudSurfaceMap.findNearest(Eigen::Vector3f(10.2F, 0.0F, 0.0F), 0.5);
    assert(nearestPoint.found);
    assert(nearestPoint.point.isApprox(Eigen::Vector3f(10.0F, 0.0F, 0.0F)));
    assert(nearestPoint.candidateCount >= 1U);
    SurfaceCorrespondenceQuery correspondenceQuery;
    correspondenceQuery.mapPoint = Eigen::Vector3f(10.2F, 0.0F, 0.0F);
    correspondenceQuery.maxDistanceMm = 0.5;
    auto correspondence = pointCloudSurfaceMap.queryCorrespondence(correspondenceQuery);
    assert(correspondence);
    assert(correspondence.value.found);
    assert(correspondence.value.normalAvailable);
    assert(correspondence.value.point.isApprox(Eigen::Vector3f(10.0F, 0.0F, 0.0F)));
    const auto pointMapIndexStats = pointCloudSurfaceMap.spatialIndexStats();
    assert(pointMapIndexStats.indexedPointCount == 1U);
    assert(pointMapIndexStats.voxelCount == 1U);
    assert(pointMapIndexStats.nearestQueryCount >= 2U);
    assert(pointMapIndexStats.nearestHitCount >= 2U);

    PointCloudSurfaceMap eligibilityReferenceMap;
    PointCloudSurfaceMap eligibilityFusionMap;
    FusionEligibilityOptions strictEligibilityOptions;
    strictEligibilityOptions.minValidPointCount = 2U;
    TrackingFusionSurfaceMap strictFusionMap(eligibilityReferenceMap,
                                            eligibilityFusionMap,
                                            strictEligibilityOptions);
    SurfaceMapIntegrationRequest strictFusionRequest = mapIntegrationRequest;
    strictFusionRequest.frameValidPointCount = 1U;
    strictFusionRequest.frameTotalPointCount = 1U;
    strictFusionRequest.frameValidRatio = 1.0;
    strictFusionRequest.bootstrapFrame = true;
    strictFusionRequest.alignmentStable = true;
    auto strictFusionUpdate = strictFusionMap.integrate(strictFusionRequest);
    assert(strictFusionUpdate);
    assert(eligibilityReferenceMap.integratedFrameCount() == 1);
    assert(eligibilityFusionMap.integratedFrameCount() == 0);
    assert(strictFusionMap.fusionEligibilitySummary().skippedCount == 1);
    assert(strictFusionMap.fusionEligibilitySummary().insufficientPointsCount == 1);

    PointCloudSurfaceMap gatedReferenceMap;
    PointCloudSurfaceMap gatedFusionBackend;
    FusionEligibilityOptions gatedOptions;
    gatedOptions.minValidPointCount = 1U;
    gatedOptions.minCorrespondenceCount = 2;
    gatedOptions.minOverlap = 0.20;
    gatedOptions.maxResidualMm = 1.0;
    gatedOptions.maxStepFromLastFusionMm = 5.0;
    TrackingFusionSurfaceMap gatedFusionMap(gatedReferenceMap,
                                           gatedFusionBackend,
                                           gatedOptions);
    SurfaceMapIntegrationRequest gatedRequest = mapIntegrationRequest;
    gatedRequest.frameToMapPose = Eigen::Matrix4f::Identity();
    gatedRequest.frameValidPointCount = 1U;
    gatedRequest.frameTotalPointCount = 1U;
    gatedRequest.frameValidRatio = 1.0;
    gatedRequest.bootstrapFrame = true;
    gatedRequest.alignmentStable = true;
    gatedRequest.alignmentOverlap = 0.80;
    gatedRequest.alignmentCorrespondenceCount = 4;
    gatedRequest.alignmentIterationCount = 0;
    gatedRequest.alignmentResidual = 0.1;
    auto firstGatedFusion = gatedFusionMap.integrate(gatedRequest);
    assert(firstGatedFusion);
    assert(gatedFusionBackend.integratedFrameCount() == 1);
    assert(gatedFusionMap.fusionEligibilitySummary().integratedFrameCount == 1);

    gatedRequest.bootstrapFrame = false;
    gatedRequest.frameToMapPose(0, 3) = 1.0F;
    gatedRequest.alignmentIterationCount = 0;
    auto initialOnlyFusion = gatedFusionMap.integrate(gatedRequest);
    assert(initialOnlyFusion);
    assert(gatedReferenceMap.integratedFrameCount() == 2);
    assert(gatedFusionBackend.integratedFrameCount() == 1);
    assert(gatedFusionMap.fusionEligibilitySummary().initialOnlyAfterBootstrapCount == 1);
    assert(gatedFusionMap.fusionEligibilitySummary().lastReason ==
           FusionEligibilityReason::InitialOnlyAfterBootstrap);

    gatedRequest.frameToMapPose(0, 3) = 2.0F;
    gatedRequest.alignmentIterationCount = 3;
    auto refinedFusion = gatedFusionMap.integrate(gatedRequest);
    assert(refinedFusion);
    assert(gatedReferenceMap.integratedFrameCount() == 3);
    assert(gatedFusionBackend.integratedFrameCount() == 2);
    assert(gatedFusionMap.fusionEligibilitySummary().eligibleCount == 2);
    assert(std::string(fusionEligibilityReasonName(FusionEligibilityReason::Eligible)) ==
           "eligible");

    PointCloudSurfaceMap meshReferencePointMap;
    TestMeshFusionBackend meshFusionBackend;
    FusionEligibilityOptions meshReferenceEligibility;
    meshReferenceEligibility.minValidPointCount = 1U;
    meshReferenceEligibility.requireFineAlignmentAfterBootstrap = false;
    meshReferenceEligibility.requireStableAlignmentAfterBootstrap = false;
    meshReferenceEligibility.minOverlap = 0.0;
    meshReferenceEligibility.minCorrespondenceCount = 0;
    TrackingFusionReferenceOptions meshReferenceOptions;
    meshReferenceOptions.adoptMeshPatchReference = true;
    meshReferenceOptions.minMeshReferenceValidCount = 48;
    meshReferenceOptions.minMeshReferenceOverlap = 0.20;
    meshReferenceOptions.tsdfRaycastReferenceEnabled = false;
    TrackingFusionSurfaceMap meshReferenceFusionMap(meshReferencePointMap,
                                                    meshFusionBackend,
                                                    meshReferenceEligibility,
                                                    meshReferenceOptions);
    assert(meshReferenceFusionMap.meshPatchReferenceEnabled());
    SurfaceMapIntegrationRequest meshReferenceRequest = mapIntegrationRequest;
    meshReferenceRequest.frameValidPointCount = 1U;
    meshReferenceRequest.frameTotalPointCount = 1U;
    meshReferenceRequest.frameValidRatio = 1.0;
    meshReferenceRequest.bootstrapFrame = true;
    auto meshReferenceUpdate = meshReferenceFusionMap.integrate(meshReferenceRequest);
    assert(meshReferenceUpdate);
    SurfaceMapReferenceRequest meshPatchRequest;
    meshPatchRequest.frameId = 88;
    auto earlyMeshPatchReference = meshReferenceFusionMap.buildReference(meshPatchRequest);
    assert(earlyMeshPatchReference);
    assert(earlyMeshPatchReference.value.reference.source == ReferenceSource::ProjectiveMapAssociation);
    assert(meshReferenceFusionMap.referenceSummary().meshReferenceCount == 0);
    for (int frameId = 89; frameId <= 92; ++frameId) {
        meshReferenceRequest.frame = &surfaceFrame;
        meshReferenceRequest.frameValidPointCount = 1U;
        meshReferenceRequest.frameTotalPointCount = 1U;
        meshReferenceRequest.frameValidRatio = 1.0;
        meshReferenceRequest.bootstrapFrame = false;
        meshReferenceRequest.frameToMapPose(0, 3) += 0.1F;
        auto moreMeshReferenceUpdate = meshReferenceFusionMap.integrate(meshReferenceRequest);
        assert(moreMeshReferenceUpdate);
    }

    auto missingPoseMeshReference = meshReferenceFusionMap.buildReference(meshPatchRequest);
    assert(missingPoseMeshReference);
    assert(missingPoseMeshReference.value.reference.source == ReferenceSource::ProjectiveMapAssociation);
    assert(meshReferenceFusionMap.referenceSummary().meshMissingPoseRejectCount == 1);

    TestOrderedSurfaceFrame meshQueryFrame;
    buildShiftedLkSurfaceFrame(meshQueryFrame,
                               301,
                               12,
                               6,
                               0,
                               Eigen::Vector3f::Zero());
    meshPatchRequest.frame = &meshQueryFrame.frame;
    meshPatchRequest.predictedPose = Eigen::Matrix4f::Identity();
    meshPatchRequest.predictedPose(2, 3) = -80.0F;
    meshPatchRequest.predictedPoseValid = true;
    auto weakMeshPatchReference = meshReferenceFusionMap.buildReference(meshPatchRequest);
    assert(weakMeshPatchReference);
    assert(weakMeshPatchReference.value.reference.source == ReferenceSource::ProjectiveMapAssociation);
    assert(meshReferenceFusionMap.referenceSummary().meshQualityRejectCount == 1);

    meshPatchRequest.predictedPose(2, 3) = -24.0F;
    auto meshPatchReference = meshReferenceFusionMap.buildReference(meshPatchRequest);
    assert(meshPatchReference);
    assert(meshPatchReference.value.reference.source == ReferenceSource::MeshPatch);
    assert(meshReferenceFusionMap.referenceSummary().meshRefreshCount == 1);
    assert(meshReferenceFusionMap.referenceSummary().meshReferenceCount == 1);
    assert(meshReferenceFusionMap.referenceSummary().meshCandidateCount == 3);
    assert(meshReferenceFusionMap.referenceSummary().pointMapFallbackCount == 3);
    assert(meshReferenceFusionMap.referenceSummary().lastMeshVertexCount >= 200U);
    assert(meshReferenceFusionMap.referenceSummary().lastMeshReferenceValidCount >=
           meshReferenceOptions.minMeshReferenceValidCount);
    assert(meshReferenceFusionMap.referenceSummary().lastMeshReferenceOverlap >=
           meshReferenceOptions.minMeshReferenceOverlap);

    PointCloudSurfaceMap mapProjectivePointMap;
    PointCloudSurfaceMap mapProjectiveFusionMap;
    TrackingFusionReferenceOptions mapProjectiveOptions;
    mapProjectiveOptions.meshPatchReferenceEnabled = false;
    mapProjectiveOptions.tsdfRaycastReferenceEnabled = false;
    mapProjectiveOptions.guideFrameReferenceEnabled = false;
    mapProjectiveOptions.adoptMapProjectiveReference = true;
    mapProjectiveOptions.minMapProjectiveReferenceFrames = 2;
    mapProjectiveOptions.maxMapProjectiveReferenceFrames = 2;
    mapProjectiveOptions.minMapProjectiveFusionEligibleFrames = 2;
    mapProjectiveOptions.minMapProjectiveReferenceValidCount = 1;
    mapProjectiveOptions.minMapProjectiveReferenceOverlap = 1.0;
    mapProjectiveOptions.maxMapProjectiveReferenceOverlapDropFromPointMap = 1.0;
    TrackingFusionSurfaceMap mapProjectiveFusionSurfaceMap(
        mapProjectivePointMap,
        mapProjectiveFusionMap,
        meshReferenceEligibility,
        mapProjectiveOptions);
    SurfaceMapIntegrationRequest mapProjectiveIntegration = mapIntegrationRequest;
    mapProjectiveIntegration.frameToMapPose = Eigen::Matrix4f::Identity();
    mapProjectiveIntegration.frameValidPointCount = 1U;
    mapProjectiveIntegration.frameTotalPointCount = 1U;
    mapProjectiveIntegration.frameValidRatio = 1.0;
    mapProjectiveIntegration.bootstrapFrame = true;
    auto firstMapProjectiveIntegration =
        mapProjectiveFusionSurfaceMap.integrate(mapProjectiveIntegration);
    assert(firstMapProjectiveIntegration);
    mapProjectiveIntegration.bootstrapFrame = false;
    mapProjectiveIntegration.alignmentIterationCount = 2;
    auto secondMapProjectiveIntegration =
        mapProjectiveFusionSurfaceMap.integrate(mapProjectiveIntegration);
    assert(secondMapProjectiveIntegration);
    SurfaceMapReferenceRequest mapProjectiveRequest;
    mapProjectiveRequest.frameId = 303;
    mapProjectiveRequest.frame = &surfaceFrame;
    mapProjectiveRequest.predictedPose = Eigen::Matrix4f::Identity();
    mapProjectiveRequest.predictedPoseValid = true;
    mapProjectiveRequest.lastAcceptedPose = Eigen::Matrix4f::Identity();
    mapProjectiveRequest.lastAcceptedPoseValid = true;
    auto mapProjectiveReference =
        mapProjectiveFusionSurfaceMap.buildReference(mapProjectiveRequest);
    assert(mapProjectiveReference);
    assert(mapProjectiveReference.value.reference.source ==
           ReferenceSource::ProjectiveMapAssociation);
    assert(mapProjectiveFusionSurfaceMap.referenceSummary().mapProjectiveCandidateCount == 1);
    assert(mapProjectiveFusionSurfaceMap.referenceSummary().mapProjectiveReferenceCount == 1);
    assert(mapProjectiveFusionSurfaceMap.referenceSummary().lastMapProjectiveFrameCount == 2);
    assert(mapProjectiveFusionSurfaceMap.referenceSummary().lastMapProjectiveFusionEligibleFrameCount == 2);
    assert(mapProjectiveFusionSurfaceMap.referenceSummary().lastMapProjectivePointCount >= 2U);
    assert(mapProjectiveFusionSurfaceMap.referenceSummary().lastMapProjectiveReferenceValidCount >=
           mapProjectiveOptions.minMapProjectiveReferenceValidCount);

    PointCloudSurfaceMap guideFrameReferencePointMap;
    PointCloudSurfaceMap guideFrameFusionMap;
    TrackingFusionReferenceOptions guideFrameReferenceOptions;
    guideFrameReferenceOptions.meshPatchReferenceEnabled = false;
    guideFrameReferenceOptions.tsdfRaycastReferenceEnabled = false;
    guideFrameReferenceOptions.mapProjectiveReferenceEnabled = false;
    guideFrameReferenceOptions.adoptGuideFrameReference = true;
    guideFrameReferenceOptions.minGuideFrameReferenceValidCount = 8;
    guideFrameReferenceOptions.minGuideFrameReferenceOverlap = 0.50;
    TrackingFusionSurfaceMap guideFrameReferenceFusionMap(
        guideFrameReferencePointMap,
        guideFrameFusionMap,
        meshReferenceEligibility,
        guideFrameReferenceOptions);
    SurfaceMapIntegrationRequest guideFramePointMapSeed;
    guideFramePointMapSeed.frame = &meshQueryFrame.frame;
    guideFramePointMapSeed.frameToMapPose = Eigen::Matrix4f::Identity();
    guideFramePointMapSeed.poseValid = true;
    auto guideFramePointMapSeedResult =
        guideFrameReferencePointMap.integrate(guideFramePointMapSeed);
    assert(guideFramePointMapSeedResult);
    SurfaceMapReferenceRequest guideFrameReferenceRequest;
    guideFrameReferenceRequest.frameId = 302;
    guideFrameReferenceRequest.frame = &meshQueryFrame.frame;
    guideFrameReferenceRequest.predictedPose = Eigen::Matrix4f::Identity();
    guideFrameReferenceRequest.predictedPoseValid = true;
    guideFrameReferenceRequest.lastAcceptedFrame = &meshQueryFrame.frame;
    guideFrameReferenceRequest.lastAcceptedPose = Eigen::Matrix4f::Identity();
    guideFrameReferenceRequest.lastAcceptedPoseValid = true;
    guideFrameReferenceRequest.lastAcceptedFrameId = meshQueryFrame.frame.frameId();
    guideFrameReferenceRequest.guideFrameAvailable = true;
    auto guideFrameReference =
        guideFrameReferenceFusionMap.buildReference(guideFrameReferenceRequest);
    assert(guideFrameReference);
    assert(guideFrameReference.value.reference.source ==
           ReferenceSource::ProjectiveMapAssociation);
    assert(guideFrameReferenceFusionMap.referenceSummary().guideFrameCandidateCount == 1);
    assert(guideFrameReferenceFusionMap.referenceSummary().guideFrameReferenceCount == 1);
    assert(guideFrameReferenceFusionMap.referenceSummary().lastGuideFrameReferenceValidCount >=
           guideFrameReferenceOptions.minGuideFrameReferenceValidCount);
    assert(guideFrameReferenceFusionMap.referenceSummary().lastGuideFrameReferenceOverlap >=
           guideFrameReferenceOptions.minGuideFrameReferenceOverlap);

    guideFrameReferenceRequest.predictedPose(0, 3) = 10.0F;
    auto largeStepGuideFrameReference =
        guideFrameReferenceFusionMap.buildReference(guideFrameReferenceRequest);
    assert(largeStepGuideFrameReference);
    assert(largeStepGuideFrameReference.value.reference.source ==
           ReferenceSource::ProjectiveMapAssociation);
    assert(guideFrameReferenceFusionMap.referenceSummary().guideFrameReferenceCount == 1);
    assert(guideFrameReferenceFusionMap.referenceSummary().guideFramePoseStepRejectCount == 1);
    assert(guideFrameReferenceFusionMap.referenceSummary().lastGuideFramePredictedStepMm >
           guideFrameReferenceOptions.maxGuideFramePredictedStepMm);
    guideFrameReferenceRequest.predictedPose = Eigen::Matrix4f::Identity();

    TrackingFusionReferenceOptions consecutiveGuideOptions = guideFrameReferenceOptions;
    consecutiveGuideOptions.maxConsecutiveGuideFrameReferences = 1;
    PointCloudSurfaceMap consecutiveGuidePointMap;
    PointCloudSurfaceMap consecutiveGuideFusionMap;
    TrackingFusionSurfaceMap consecutiveGuideFusionSurfaceMap(
        consecutiveGuidePointMap,
        consecutiveGuideFusionMap,
        meshReferenceEligibility,
        consecutiveGuideOptions);
    auto consecutiveGuidePointMapSeed =
        consecutiveGuidePointMap.integrate(guideFramePointMapSeed);
    assert(consecutiveGuidePointMapSeed);
    auto firstConsecutiveGuideReference =
        consecutiveGuideFusionSurfaceMap.buildReference(guideFrameReferenceRequest);
    assert(firstConsecutiveGuideReference);
    assert(consecutiveGuideFusionSurfaceMap.referenceSummary().guideFrameReferenceCount == 1);
    auto secondConsecutiveGuideReference =
        consecutiveGuideFusionSurfaceMap.buildReference(guideFrameReferenceRequest);
    assert(secondConsecutiveGuideReference);
    assert(consecutiveGuideFusionSurfaceMap.referenceSummary().guideFrameReferenceCount == 1);
    assert(consecutiveGuideFusionSurfaceMap.referenceSummary().guideFrameConsecutiveRejectCount == 1);

    FusionEligibilityOptions guideRiskEligibility = meshReferenceEligibility;
    guideRiskEligibility.requireFineAlignmentAfterBootstrap = true;
    PointCloudSurfaceMap guideRiskPointMap;
    PointCloudSurfaceMap guideRiskFusionMap;
    TrackingFusionSurfaceMap guideRiskFusionSurfaceMap(guideRiskPointMap,
                                                       guideRiskFusionMap,
                                                       guideRiskEligibility,
                                                       guideFrameReferenceOptions);
    SurfaceMapIntegrationRequest guideRiskIntegration = meshReferenceRequest;
    guideRiskIntegration.frame = &meshQueryFrame.frame;
    guideRiskIntegration.frameValidPointCount = 1U;
    guideRiskIntegration.frameTotalPointCount = 1U;
    guideRiskIntegration.frameValidRatio = 1.0;
    guideRiskIntegration.bootstrapFrame = true;
    guideRiskIntegration.alignmentIterationCount = 0;
    auto guideRiskBootstrap = guideRiskFusionSurfaceMap.integrate(guideRiskIntegration);
    assert(guideRiskBootstrap);
    guideRiskIntegration.bootstrapFrame = false;
    guideRiskIntegration.alignmentIterationCount = 0;
    auto guideRiskSkipped = guideRiskFusionSurfaceMap.integrate(guideRiskIntegration);
    assert(guideRiskSkipped);
    assert(guideRiskFusionSurfaceMap.fusionEligibilitySummary().lastReason ==
           FusionEligibilityReason::InitialOnlyAfterBootstrap);
    auto fusionRiskGuideReference =
        guideRiskFusionSurfaceMap.buildReference(guideFrameReferenceRequest);
    assert(fusionRiskGuideReference);
    assert(guideRiskFusionSurfaceMap.referenceSummary().guideFrameReferenceCount == 0);
    assert(guideRiskFusionSurfaceMap.referenceSummary().guideFrameFusionRiskRejectCount == 1);

    PointCloudSurfaceMap tsdfRaycastPointMap;
    PointCloudSurfaceMap tsdfRaycastFusionMap;
    TrackingFusionReferenceOptions tsdfRaycastOptions;
    tsdfRaycastOptions.meshPatchReferenceEnabled = false;
    tsdfRaycastOptions.guideFrameReferenceEnabled = false;
    tsdfRaycastOptions.mapProjectiveReferenceEnabled = false;
    tsdfRaycastOptions.adoptTsdfRaycastReference = true;
    tsdfRaycastOptions.minTsdfRaycastReferenceValidCount = 1;
    tsdfRaycastOptions.minTsdfRaycastReferenceOverlap = 1.0;
    tsdfRaycastOptions.maxTsdfRaycastReferenceOverlapDropFromPointMap = 1.0;
    TrackingFusionSurfaceMap tsdfRaycastFusionSurfaceMap(
        tsdfRaycastPointMap,
        tsdfRaycastFusionMap,
        meshReferenceEligibility,
        tsdfRaycastOptions);
    SurfaceMapIntegrationRequest tsdfRaycastIntegration = guideFramePointMapSeed;
    auto tsdfRaycastIntegrationResult =
        tsdfRaycastFusionSurfaceMap.integrate(tsdfRaycastIntegration);
    assert(tsdfRaycastIntegrationResult);
    SurfaceMapReferenceRequest tsdfRaycastRequest;
    tsdfRaycastRequest.frameId = 304;
    tsdfRaycastRequest.frame = &meshQueryFrame.frame;
    tsdfRaycastRequest.predictedPose = Eigen::Matrix4f::Identity();
    tsdfRaycastRequest.predictedPoseValid = true;
    auto tsdfRaycastReference =
        tsdfRaycastFusionSurfaceMap.buildReference(tsdfRaycastRequest);
    assert(tsdfRaycastReference);
    assert(tsdfRaycastReference.value.reference.source == ReferenceSource::TsdfRaycast);
    assert(tsdfRaycastFusionSurfaceMap.referenceSummary().tsdfRaycastCandidateCount == 1);
    assert(tsdfRaycastFusionSurfaceMap.referenceSummary().tsdfRaycastReferenceCount == 1);
    assert(tsdfRaycastFusionSurfaceMap.referenceSummary().lastTsdfRaycastReferenceValidCount >= 1);

    TestOrderedSurfaceFrame lkPreviousFrame;
    TestOrderedSurfaceFrame lkCurrentFrame;
    const Eigen::Vector3f currentToPreviousTranslation(2.0F, 0.0F, 0.0F);
    buildShiftedLkSurfaceFrame(lkPreviousFrame,
                               201,
                               48,
                               48,
                               0,
                               Eigen::Vector3f::Zero());
    buildShiftedLkSurfaceFrame(lkCurrentFrame,
                               202,
                               48,
                               48,
                               2,
                               currentToPreviousTranslation);
    SequentialSurfacePoseProviderOptions poseOptions;
    poseOptions.minCorrespondences = 8;
    poseOptions.maxLkFeatures = 300;
    poseOptions.maxForwardBackwardErrorPx = 2.5;
    SequentialSurfacePoseProvider poseProvider(poseOptions);
    auto firstPose = poseProvider.estimate({&lkPreviousFrame.frame});
    assert(firstPose);
    assert(firstPose.value.poseValid);
    assert(firstPose.value.frameToMapPose.isApprox(Eigen::Matrix4f::Identity()));
    auto secondPose = poseProvider.estimate({&lkCurrentFrame.frame});
    assert(secondPose);
    assert(secondPose.value.poseValid);
    assert(secondPose.value.priorSource == MotionPriorSource::Lk);
    assert(secondPose.value.correspondenceCount >= poseOptions.minCorrespondences);
    assert(std::abs(secondPose.value.frameToMapPose(0, 3) -
                    currentToPreviousTranslation.x()) < 0.35F);
    assert(poseProvider.summary().processedFrameCount == 2);
    assert(poseProvider.summary().lkAcceptedFrameCount == 1);
    assert(poseProvider.summary().orderedRigidFallbackFrameCount == 0);
    assert(poseProvider.summary().constantVelocityFallbackFrameCount == 0);
    assert(poseProvider.summary().centroidFallbackFrameCount == 0);

    TestOrderedSurfaceFrame fallbackPreviousFrame;
    TestOrderedSurfaceFrame fallbackCurrentFrame;
    buildShiftedLkSurfaceFrame(fallbackPreviousFrame,
                               211,
                               48,
                               48,
                               0,
                               Eigen::Vector3f::Zero());
    buildShiftedLkSurfaceFrame(fallbackCurrentFrame,
                               212,
                               48,
                               48,
                               0,
                               Eigen::Vector3f(24.0F, 0.0F, 0.0F));
    std::fill(fallbackPreviousFrame.colors.begin(), fallbackPreviousFrame.colors.end(), 25U);
    std::fill(fallbackCurrentFrame.colors.begin(), fallbackCurrentFrame.colors.end(), 25U);
    SequentialSurfacePoseProvider fallbackPoseProvider(poseOptions);
    auto fallbackFirstPose = fallbackPoseProvider.estimate({&fallbackPreviousFrame.frame});
    assert(fallbackFirstPose);
    auto fallbackSecondPose = fallbackPoseProvider.estimate({&fallbackCurrentFrame.frame});
    assert(fallbackSecondPose);
    assert(fallbackSecondPose.value.priorSource == MotionPriorSource::ConstantVelocity);
    assert(std::abs(fallbackSecondPose.value.frameToMapPose(0, 3)) < 0.01F);
    assert(fallbackPoseProvider.summary().orderedRigidFallbackFrameCount == 0);
    assert(fallbackPoseProvider.summary().constantVelocityFallbackFrameCount == 1);

    SequentialSurfacePoseProvider priorPoseProvider(poseOptions);
    SequentialMotionPriorEstimator sequentialPrior(priorPoseProvider);
    MotionPriorRequest sequentialPriorRequest;
    sequentialPriorRequest.frameId = lkPreviousFrame.frame.frameId();
    sequentialPriorRequest.frame = &lkPreviousFrame.frame;
    auto firstPrior = sequentialPrior.estimate(sequentialPriorRequest);
    assert(firstPrior);
    assert(firstPrior.value.size() == 1);
    assert(firstPrior.value.front().source == MotionPriorSource::ConstantVelocity);
    assert(firstPrior.value.front().poseValid);
    sequentialPriorRequest.frameId = lkCurrentFrame.frame.frameId();
    sequentialPriorRequest.frame = &lkCurrentFrame.frame;
    auto secondPrior = sequentialPrior.estimate(sequentialPriorRequest);
    assert(secondPrior);
    assert(secondPrior.value.size() == 1);
    assert(secondPrior.value.front().source == MotionPriorSource::Lk);
    assert(secondPrior.value.front().correspondenceCount >= poseOptions.minCorrespondences);

    PointCloudSurfaceMap icpMap;
    SurfaceMapIntegrationRequest icpMapIntegrate;
    icpMapIntegrate.frame = &lkPreviousFrame.frame;
    icpMapIntegrate.frameToMapPose = Eigen::Matrix4f::Identity();
    icpMapIntegrate.poseValid = true;
    auto icpMapUpdate = icpMap.integrate(icpMapIntegrate);
    assert(icpMapUpdate);
    auto icpPointSet = icpMap.pointSetSnapshot(32);
    assert(!icpPointSet.vertices.empty());
    assert(icpPointSet.vertices.size() <= 32U);
    assert(icpPointSet.vertices.size() == icpPointSet.normals.size());
    SurfaceMapReferenceRequest icpReferenceRequest;
    icpReferenceRequest.frameId = lkCurrentFrame.frame.frameId();
    auto icpReference = icpMap.buildReference(icpReferenceRequest);
    assert(icpReference);
    AlignmentRequest icpAlignmentRequest;
    icpAlignmentRequest.frameId = lkCurrentFrame.frame.frameId();
    icpAlignmentRequest.frame = &lkCurrentFrame.frame;
    icpAlignmentRequest.reference = icpReference.value.reference;
    icpAlignmentRequest.initialPose = Eigen::Matrix4f::Identity();
    icpAlignmentRequest.initialPose(0, 3) = 1.2F;
    icpAlignmentRequest.initialPoseValid = true;
    icpAlignmentRequest.priorSource = MotionPriorSource::Lk;
    icpAlignmentRequest.referenceSource = icpReference.value.reference.source;
    icpAlignmentRequest.initialConfidence = 0.4;
    icpAlignmentRequest.initialResidual = 1.0;
    icpAlignmentRequest.initialOverlap = 0.25;
    icpAlignmentRequest.initialCorrespondenceCount = 12;
    PriorPoseFineAlignerOptions icpOptions;
    icpOptions.minCorrespondences = 8;
    icpOptions.maxSourcePoints = 800;
    icpOptions.maxReferencePoints = 2000;
    icpOptions.maxCorrespondenceDistanceMm = 4.0;
    icpOptions.enablePclGicp = true;
    icpOptions.adoptPclGicp = false;
    PriorPoseFineAligner icpAligner(icpOptions);
    auto icpResult = icpAligner.align(icpAlignmentRequest);
    assert(icpResult);
    assert(icpResult.value.iterationCount > 0);
    assert(icpResult.value.correspondenceCount >= icpOptions.minCorrespondences);
    assert(std::abs(icpResult.value.pose(0, 3) - currentToPreviousTranslation.x()) <
           std::abs(icpAlignmentRequest.initialPose(0, 3) - currentToPreviousTranslation.x()));
    assert(icpResult.value.pointToPlaneUsed || icpResult.value.pointToPointFallbackUsed);
    assert(icpResult.value.internalIcpValid);
    assert(icpResult.value.internalIcpCorrespondenceCount >=
           icpOptions.minCorrespondences);
    assert(icpAligner.summary().refinedCount == 1);
    assert(icpAligner.summary().lastCorrespondenceCount >= icpOptions.minCorrespondences);
    assert(icpAligner.summary().pointToPlaneCount +
               icpAligner.summary().pointToPointFallbackCount >=
           1);
    assert(icpAligner.summary().pclGicpCandidateCount >= 1);
    assert(icpAligner.summary().pclGicpCount +
               icpAligner.summary().pclGicpFallbackCount +
               icpAligner.summary().pclGicpFailedCount >=
           1);
    assert(icpAligner.summary().pclGicpRejectedDisabledCount +
               icpAligner.summary().pclGicpFailedCount >=
           1);

    PriorPoseFineAlignerOptions guardedIcpOptions = icpOptions;
    guardedIcpOptions.maxPoseUpdateTranslationMm = 0.1;
    guardedIcpOptions.maxPoseUpdateRotationRad = 0.05;
    PriorPoseFineAligner guardedIcpAligner(guardedIcpOptions);
    AlignmentRequest guardedIcpRequest = icpAlignmentRequest;
    guardedIcpRequest.initialPose = Eigen::Matrix4f::Identity();
    guardedIcpRequest.initialPoseValid = true;
    guardedIcpRequest.initialPose(0, 3) = 0.0F;
    guardedIcpRequest.initialConfidence = 0.2;
    guardedIcpRequest.initialResidual = 1.5;
    guardedIcpRequest.initialOverlap = 0.20;
    guardedIcpRequest.initialCorrespondenceCount = 8;
    auto guardedIcpResult = guardedIcpAligner.align(guardedIcpRequest);
    assert(guardedIcpResult);
    assert(std::abs(guardedIcpResult.value.pose(0, 3) -
                    guardedIcpRequest.initialPose(0, 3)) < 0.01F);
    assert(guardedIcpAligner.summary().initialPoseFallbackCount == 1);
    assert(guardedIcpAligner.summary().rejectedLargeUpdateCount == 1);

    TestOrderedSurfaceFrame pipelineFrame0;
    TestOrderedSurfaceFrame pipelineFrame1;
    buildShiftedLkSurfaceFrame(pipelineFrame0,
                               301,
                               48,
                               48,
                               0,
                               Eigen::Vector3f::Zero());
    buildShiftedLkSurfaceFrame(pipelineFrame1,
                               302,
                               48,
                               48,
                               2,
                               currentToPreviousTranslation);
    PassThroughPreprocessStage concretePreprocess;
    StaticFrameQualityEvaluator concreteQuality;
    PointCloudSurfaceMap concreteMap;
    SurfaceMapReferenceProvider concreteReference(concreteMap);
    SequentialSurfacePoseProvider concretePoseProvider(poseOptions);
    SequentialMotionPriorEstimator concretePrior(concretePoseProvider);
    HighestConfidencePoseInitializer concreteInitializer;
    PriorPoseFineAligner concreteAligner;
    SurfacePoseValidator concreteValidator;
    NullReLOCAdapter concreteReloc;
    InMemoryFrameHistory concreteHistory;
    HistoryStateCommitStage concreteCommit(concreteHistory);
    NullTrackingMetricsSink concreteMetrics;
    NullResultPublisher concretePublisher;
    OptimizationScheduler concreteScheduler;
    BasicTrackingPipeline concretePipeline(concretePreprocess,
                                           concreteQuality,
                                           concreteReference,
                                           concretePrior,
                                           concreteInitializer,
                                           concreteAligner,
                                           concreteValidator,
                                           concreteReloc,
                                           concreteCommit,
                                           concreteMetrics,
                                           concretePublisher,
                                           concreteScheduler,
                                           &concreteMap);
    TrackingPipelineInput concreteInput;
    concreteInput.frame = &pipelineFrame0.frame;
    concreteInput.context = context;
    auto concreteFirstFrame = concretePipeline.process(concreteInput);
    assert(concreteFirstFrame);
    assert(concreteFirstFrame.value.completed);
    assert(concreteHistory.size() == 1);
    assert(concreteMap.integratedFrameCount() == 1);
    assert(hasStageStatus(concreteFirstFrame.value.stageStatuses,
                          TrackingPipelineStage::MapUpdate,
                          TrackingStatusCode::Ok));
    concreteInput.frame = &pipelineFrame1.frame;
    auto concreteSecondFrame = concretePipeline.process(concreteInput);
    assert(concreteSecondFrame);
    assert(concreteSecondFrame.value.completed);
    assert(concreteHistory.size() == 2);
    assert(concreteMap.integratedFrameCount() == 2);
    assert(concreteScheduler.eventCount() == 2);
    assert(concreteMetrics.frameSummaryCount() == 2);
    assert(concretePublisher.publishCount() == 2);
    assert(concreteSecondFrame.value.decision.poseValid);
    assert(std::abs(concreteSecondFrame.value.decision.pose(0, 3) -
                    currentToPreviousTranslation.x()) < 0.35F);
    assert(concreteAligner.summary().alignmentCount == 2);
    assert(concreteAligner.summary().bootstrapCount == 1);
    assert(concreteAligner.summary().refinedCount == 1);

    LegacyOctreeTsdfBackend legacyOctreeBackend;
    assert(legacyOctreeBackend.backendKind() == SurfaceMapBackendKind::LegacyOctreeTsdf);
    assert(legacyOctreeBackend.legacyHandle() == nullptr);
    int legacyOctreeToken = 0;
    legacyOctreeBackend.setLegacyHandle(&legacyOctreeToken);
    assert(legacyOctreeBackend.legacyHandle() == &legacyOctreeToken);
    auto legacyMapIntegrate = legacyOctreeBackend.integrate(mapIntegrationRequest);
    assert(!legacyMapIntegrate);
    assert(legacyMapIntegrate.code == TrackingStatusCode::InvalidInput);
    assert(legacyMapIntegrate.value.backendKind == SurfaceMapBackendKind::LegacyOctreeTsdf);
    assert(legacyMapIntegrate.value.frameId == 88);

    LegacyOctreeTsdfBackendOptions legacyOptions;
    legacyOptions.treeDepth = 10;
    legacyOptions.pointDisMm = 0.5F;
    legacyOptions.codeNum = 1;
    legacyOptions.enableDepthRangeFilter = true;
    legacyOptions.minDepthMm = 20.0F;
    legacyOptions.maxDepthMm = 30.0F;
    legacyOptions.minRaycastReferenceValidCount = 1;
    LegacyOctreeTsdfBackend legacyFusionBackend(legacyOptions);
    TestOrderedSurfaceFrame legacyFusionFrame;
    buildShiftedLkSurfaceFrame(legacyFusionFrame,
                               303,
                               24,
                               24,
                               0,
                               Eigen::Vector3f::Zero());
    SurfaceMapIntegrationRequest legacyFusionRequest;
    legacyFusionRequest.frame = &legacyFusionFrame.frame;
    legacyFusionRequest.poseValid = true;
    legacyFusionRequest.frameToMapPose = Eigen::Matrix4f::Identity();
    auto legacyFusionIntegrate = legacyFusionBackend.integrate(legacyFusionRequest);
    assert(legacyFusionIntegrate);
    assert(legacyFusionIntegrate.value.backendKind == SurfaceMapBackendKind::LegacyOctreeTsdf);
    assert(legacyFusionIntegrate.value.frameId == 303);
    assert(legacyFusionIntegrate.value.integrated);
    assert(legacyFusionIntegrate.value.integratedPointCount > 0);
    assert(legacyFusionBackend.legacyHandle() != nullptr);
    assert(legacyFusionBackend.stats().integratedFrameCount == 1);
    assert(legacyFusionBackend.stats().spaceContributionCheckedFrameCount == 1);
    assert(legacyFusionBackend.stats().spaceContributionPointCount > 0);
    SurfaceMapReferenceRequest legacyRaycastRequest;
    legacyRaycastRequest.frameId = 304;
    legacyRaycastRequest.frame = &legacyFusionFrame.frame;
    legacyRaycastRequest.predictedPose = Eigen::Matrix4f::Identity();
    legacyRaycastRequest.predictedPoseValid = true;
    legacyRaycastRequest.lastAcceptedFrame = &legacyFusionFrame.frame;
    legacyRaycastRequest.lastAcceptedPose = Eigen::Matrix4f::Identity();
    legacyRaycastRequest.lastAcceptedPoseValid = true;
    auto legacyRaycastReference = legacyFusionBackend.buildReference(legacyRaycastRequest);
    assert(legacyFusionBackend.stats().raycastReferenceRequestCount == 1);
    assert(legacyRaycastReference ||
           legacyFusionBackend.stats().raycastReferenceFailureCount == 1);
    if (legacyRaycastReference) {
        assert(legacyRaycastReference.value.reference.source == ReferenceSource::TsdfRaycast);
        assert(legacyFusionBackend.stats().raycastReferenceSuccessCount == 1);
        assert(legacyFusionBackend.stats().raycastReferenceValidPointCount >= 1);
    }
    auto legacyFusionMesh = legacyFusionBackend.extractMesh();
    assert(legacyFusionMesh);
    assert(legacyFusionMesh.value.backendKind == SurfaceMapBackendKind::LegacyOctreeTsdf);
    assert(legacyFusionMesh.value.integratedFrameCount == 1);

    LegacyOctreeTsdfBackendOptions consistencyOptions;
    consistencyOptions.treeDepth = 10;
    consistencyOptions.pointDisMm = 0.5F;
    consistencyOptions.codeNum = 1;
    consistencyOptions.enableDepthRangeFilter = true;
    consistencyOptions.minDepthMm = 20.0F;
    consistencyOptions.maxDepthMm = 30.0F;
    consistencyOptions.enableFrameConsistencyFilter = true;
    consistencyOptions.consistencyQueueSize = 2;
    consistencyOptions.consistencyDeleteDistanceMm = 0.3F;
    consistencyOptions.consistencyCorrDistanceMm = 3.0F;
    LegacyOctreeTsdfBackend consistencyBackend(consistencyOptions);
    TestOrderedSurfaceFrame consistencyFrame0;
    TestOrderedSurfaceFrame consistencyFrame1;
    buildShiftedLkSurfaceFrame(consistencyFrame0,
                               401,
                               24,
                               24,
                               0,
                               Eigen::Vector3f::Zero());
    buildShiftedLkSurfaceFrame(consistencyFrame1,
                               402,
                               24,
                               24,
                               0,
                               Eigen::Vector3f::Zero());
    const int protrudingU = 12;
    const int protrudingV = 12;
    const std::size_t protrudingBase =
        (static_cast<std::size_t>(protrudingV) * 24U +
         static_cast<std::size_t>(protrudingU)) *
        3U;
    consistencyFrame1.positions[protrudingBase + 2U] += 0.8F;

    SurfaceMapIntegrationRequest consistencyRequest0;
    consistencyRequest0.frame = &consistencyFrame0.frame;
    consistencyRequest0.poseValid = true;
    consistencyRequest0.frameToMapPose = Eigen::Matrix4f::Identity();
    auto consistencyIntegrate0 = consistencyBackend.integrate(consistencyRequest0);
    assert(consistencyIntegrate0);

    SurfaceMapIntegrationRequest consistencyRequest1;
    consistencyRequest1.frame = &consistencyFrame1.frame;
    consistencyRequest1.poseValid = true;
    consistencyRequest1.frameToMapPose = Eigen::Matrix4f::Identity();
    auto consistencyIntegrate1 = consistencyBackend.integrate(consistencyRequest1);
    assert(consistencyIntegrate1);
    assert(consistencyBackend.stats().consistencyQueuedFrameCount == 2);
    assert(consistencyBackend.stats().consistencyReadyFrameCount == 1);
    assert(consistencyBackend.stats().consistencyVoteCount >= 1);
    assert(consistencyBackend.stats().consistencyRemovedPointCount >= 1);
    assert(consistencyIntegrate1.value.integratedPointCount <
           consistencyIntegrate0.value.integratedPointCount);

    return 0;
}
