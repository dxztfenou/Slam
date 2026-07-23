#include "TrackingV3CoreContract.h"

#include "TrackingV3/Backend/ComputeBackend.h"
#include "TrackingV3/Backend/CpuBackend.h"
#include "TrackingV3/Backend/CudaBackend.h"
#include "TrackingV3/Backend/CudaTsdfSurfaceState.h"
#include "TrackingV3/Reference/CudaResidentTrackingMapBackend.h"
#include "TrackingV3/Reference/CpuSurfaceMapTrackingReferenceMapService.h"
#include "TrackingV3/Map/SurfaceMap.h"
#include "TrackingV3/Reference/SurfaceMapReferenceProvider.h"
#include "TrackingV3/RetValAdapter.h"
#include "TrackingV3/Source/FrameSourceDiagnostics.h"
#include "TrackingV3/TrackingResult.h"
#include "TrackingV3/TrackingTypes.h"

#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>
#include <cmath>
#include <cstdint>
#include <string>
#include <type_traits>

namespace aidite::slam::tracking_v3::tests {
namespace {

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

    TrackingResult<SurfaceMapUpdateResult> integrate(
        const SurfaceMapIntegrationRequest&) override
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

class FailingReferenceSurfaceMap final : public SurfaceMap {
public:
    SurfaceMapBackendKind backendKind() const noexcept override
    {
        return SurfaceMapBackendKind::PointCloud;
    }

    const char* name() const noexcept override
    {
        return "FailingReferenceSurfaceMap";
    }

    TrackingResult<SurfaceMapUpdateResult> integrate(
        const SurfaceMapIntegrationRequest&) override
    {
        return TrackingResult<SurfaceMapUpdateResult>::failure(
            TrackingStatusCode::NotImplemented,
            name(),
            "failing reference map does not integrate frames");
    }

    TrackingResult<SurfaceMapReferenceResult> buildReference(
        const SurfaceMapReferenceRequest& request) override
    {
        SurfaceMapReferenceResult result;
        result.backendKind = backendKind();
        result.status = TrackingStatusCode::ComputeFailed;
        result.reference.frameId = request.frameId;
        result.reference.source = ReferenceSource::TsdfRaycast;
        result.reference.quality.validCount = 77;
        auto failure = TrackingResult<SurfaceMapReferenceResult>::failure(
            TrackingStatusCode::ComputeFailed,
            name(),
            "failing reference map cannot build reference");
        failure.value = result;
        return failure;
    }
};

FrameSourceDiagnostics makeCoreContractFrameSourceDiagnostics()
{
    FrameSourceDiagnostics diagnostics;
    diagnostics.recordFrame(SurfaceSourceKind::Synthetic);
    diagnostics.recordFrame(SurfaceSourceKind::SurfaceTensor);
    diagnostics.recordFrame(SurfaceSourceKind::LegacyPointImage);
    diagnostics.recordExhausted();
    diagnostics.recordFailure();
    return diagnostics;
}

} // namespace

void runTrackingV3CoreContract()
{
    static_assert(
        std::is_same<std::underlying_type_t<TrackingStatusCode>, int32_t>::value,
        "TrackingStatusCode must use signed 32-bit codes");
    static_assert(static_cast<int>(TrackingStatusCode::Ok) == 0,
                  "Ok must be zero");
    static_assert(static_cast<int>(TrackingStatusCode::ComputeFailed) == -1,
                  "ComputeFailed must be -1");
    static_assert(static_cast<int>(TrackingStatusCode::InvalidInput) == -2,
                  "InvalidInput must be -2");
    static_assert(static_cast<int>(TrackingStatusCode::HostMemory) == -3,
                  "HostMemory must be -3");
    static_assert(static_cast<int>(TrackingStatusCode::DeviceMemory) == -4,
                  "DeviceMemory must be -4");
    static_assert(static_cast<int>(TrackingStatusCode::DeviceUnavailable) == -5,
                  "DeviceUnavailable must be -5");

    auto okResult = TrackingResult<int>::success(42);
    assert(okResult);
    assert(okResult.code == TrackingStatusCode::Ok);
    assert(okResult.value == 42);

    auto failedResult = TrackingResult<int>::failure(
        TrackingStatusCode::InvalidInput, "contract", "bad input", -2);
    assert(!failedResult);
    assert(failedResult.error.code == TrackingStatusCode::InvalidInput);
    assert(failedResult.error.module == "contract");
    assert(failedResult.error.legacyCode == -2);

    assert(mapRetValToTrackingStatus(RetVal_OK) == TrackingStatusCode::Ok);
    assert(mapRetValToTrackingStatus(RetVal_FINISHED) == TrackingStatusCode::Ok);
    assert(mapRetValToTrackingStatus(RetVal_ILLEGAL_INPUT) ==
           TrackingStatusCode::InvalidInput);
    assert(mapRetValToTrackingStatus(RetVal_NOT_ENOUGH_MEMORY) ==
           TrackingStatusCode::HostMemory);
    assert(mapRetValToTrackingStatus(RetVal_CANCELLED) ==
           TrackingStatusCode::Cancelled);
    assert(mapRetValToTrackingStatus(RetVal_FATAL_ERROR) ==
           TrackingStatusCode::LegacyModuleFailed);

    assert(mapLegacyIntToTrackingStatus(0) == TrackingStatusCode::Ok);
    assert(mapLegacyIntToTrackingStatus(-1) ==
           TrackingStatusCode::ComputeFailed);
    assert(mapLegacyIntToTrackingStatus(-2) ==
           TrackingStatusCode::InvalidInput);
    assert(mapLegacyIntToTrackingStatus(-3) ==
           TrackingStatusCode::HostMemory);
    assert(mapLegacyIntToTrackingStatus(-4) ==
           TrackingStatusCode::DeviceMemory);
    assert(mapLegacyIntToTrackingStatus(-5) ==
           TrackingStatusCode::DeviceUnavailable);
    assert(mapLegacyIntToTrackingStatus(-9) ==
           TrackingStatusCode::LegacyModuleFailed);
    assert(mapLegacyIntToTrackingStatus(-999) ==
           TrackingStatusCode::LegacyModuleFailed);

    const auto diagnostics = makeCoreContractFrameSourceDiagnostics();
    assert(diagnostics.frameCount == 3);
    assert(diagnostics.exhaustedCount == 1);
    assert(diagnostics.failureCount == 1);
    assert(diagnostics.syntheticCount == 1);
    assert(diagnostics.surfaceTensorCount == 1);
    assert(diagnostics.legacyPointCount == 1);
    assert(diagnostics.legacyRangeCount == 0);
    assert(diagnostics.countFor(SurfaceSourceKind::Synthetic) == 1);
    assert(diagnostics.countFor(SurfaceSourceKind::SurfaceTensor) == 1);
    assert(diagnostics.countFor(SurfaceSourceKind::LegacyPointImage) == 1);
    const auto diagnosticValues = frameSourceDiagnosticValues(diagnostics);
    assert(diagnosticValues.size() == 8);
    assert(std::string(diagnosticValues[0].name) == "sourceFrames");
    assert(diagnosticValues[0].value == 3);
    assert(std::string(diagnosticValues[1].name) == "sourceExhausted");
    assert(diagnosticValues[1].value == 1);
    assert(std::string(diagnosticValues[2].name) == "sourceFailures");
    assert(diagnosticValues[2].value == 1);
    assert(std::string(diagnosticValues[3].name) == "sourceSynthetic");
    assert(diagnosticValues[3].value == 1);
    assert(std::string(diagnosticValues[4].name) == "sourceSurfaceTensor");
    assert(diagnosticValues[4].value == 1);
    assert(std::string(diagnosticValues[5].name) == "sourceLegacyPoint");
    assert(diagnosticValues[5].value == 1);
    assert(std::string(diagnosticValues[6].name) == "sourceLegacyRange");
    assert(diagnosticValues[6].value == 0);
    assert(std::string(diagnosticValues[7].name) == "sourceUnknown");
    assert(diagnosticValues[7].value == 0);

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
    richReferenceRequest.forceUnguidedRaycast = true;
    richReferenceRequest.source = ReferenceSource::MeshPatch;
    CapturingReferenceSurfaceMap capturingReferenceMap;
    auto unsupportedMesh = capturingReferenceMap.extractMesh();
    assert(!unsupportedMesh);
    assert(unsupportedMesh.code == TrackingStatusCode::NotImplemented);
    assert(unsupportedMesh.error.module == "CapturingReferenceSurfaceMap");
    assert(unsupportedMesh.error.reason == "surface map backend does not expose mesh extraction");

    SurfaceMapReferenceProvider forwardingReferenceProvider(
        capturingReferenceMap);
    auto richReference =
        forwardingReferenceProvider.buildReference(richReferenceRequest);
    assert(richReference);
    assert(richReference.value.source == ReferenceSource::MeshPatch);
    assert(capturingReferenceMap.lastReferenceRequest.frameId == 8);
    assert(capturingReferenceMap.lastReferenceRequest.predictedPoseValid);
    assert(capturingReferenceMap.lastReferenceRequest.predictedPoseSource ==
           MotionPriorSource::Lk);
    assert(std::abs(capturingReferenceMap.lastReferenceRequest.predictedPose(
                        0, 3) -
                    2.5F) < 0.001F);
    assert(capturingReferenceMap.lastReferenceRequest.lastAcceptedPoseValid);
    assert(capturingReferenceMap.lastReferenceRequest.lastAcceptedFrameId == 7);
    assert(std::abs(capturingReferenceMap.lastReferenceRequest.lastAcceptedPose(
                        1, 3) -
                    1.25F) < 0.001F);
    assert(capturingReferenceMap.lastReferenceRequest.guideFrameAvailable);
    assert(capturingReferenceMap.lastReferenceRequest.forceUnguidedRaycast);
    assert(capturingReferenceMap.lastReferenceRequest.allowReferenceRescue);
    assert(capturingReferenceMap.lastReferenceRequest.referenceSource ==
           ReferenceSource::MeshPatch);

    FailingReferenceSurfaceMap failingReferenceMap;
    CpuSurfaceMapTrackingReferenceMapService failingReferenceService(
        failingReferenceMap);
    SurfaceMapReferenceRequest failingReferenceRequest;
    failingReferenceRequest.frameId = 11;
    auto failedCpuReference =
        failingReferenceService.acquireReference(failingReferenceRequest);
    assert(!failedCpuReference);
    assert(failedCpuReference.code == TrackingStatusCode::ComputeFailed);
    assert(failedCpuReference.error.module ==
           "CpuSurfaceMapTrackingReferenceMapService");
    assert(failedCpuReference.value.frameId == -1);
    assert(failedCpuReference.value.source == ReferenceSource::None);
    assert(failedCpuReference.value.quality.validCount == 0);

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
    auto cudaPrepare = cudaBackend.prepareFrame(
        frame, {FrameResidency::DevicePreferred, ComputeBackendKind::Cuda, true});
    assert(!cudaPrepare);
    assert(cudaPrepare.code == TrackingStatusCode::DeviceUnavailable);
    assert(cudaPrepare.value.attemptedBackend == ComputeBackendKind::Cpu);
    assert(cudaPrepare.value.activeBackend == ComputeBackendKind::Cpu);
    assert(cudaPrepare.value.log.event == BackendLogEvent::None);
    assert(cudaPrepare.value.log.status == TrackingStatusCode::Ok);

    auto fallbackPrepare = prepareFrameWithCpuFallback(
        cudaBackend,
        cpuBackend,
        frame,
        {FrameResidency::DevicePreferred, ComputeBackendKind::Cuda, true});
    assert(fallbackPrepare);
    assert(fallbackPrepare.value.attemptedBackend == ComputeBackendKind::Cuda);
    assert(fallbackPrepare.value.activeBackend == ComputeBackendKind::Cpu);
    assert(fallbackPrepare.value.activeResidency == FrameResidency::HostOnly);
    assert(fallbackPrepare.value.cpuFallbackUsed);
    assert(fallbackPrepare.value.fallbackStatus ==
           TrackingStatusCode::DeviceUnavailable);
    assert(fallbackPrepare.value.log.event == BackendLogEvent::CpuFallback);
    assert(fallbackPrepare.value.log.level == BackendLogLevel::Warn);

    auto noFallbackPrepare = prepareFrameWithCpuFallback(
        cudaBackend,
        cpuBackend,
        frame,
        {FrameResidency::DeviceRequired, ComputeBackendKind::Cuda, false});
    assert(!noFallbackPrepare);
    assert(noFallbackPrepare.code == TrackingStatusCode::DeviceUnavailable);
    assert(noFallbackPrepare.error.code ==
           TrackingStatusCode::DeviceUnavailable);

    SurfaceMapReferenceRequest residentReferenceRequest;
    residentReferenceRequest.frameId = 17;
    residentReferenceRequest.referenceSource = ReferenceSource::TsdfRaycast;
    residentReferenceRequest.predictedPoseValid = true;

    CudaTsdfSurfaceState inactiveCudaTsdfSurfaceState;
    CudaResidentTrackingMapBackend inactiveCudaResidentBackend(
        inactiveCudaTsdfSurfaceState);
    assert(&inactiveCudaResidentBackend.cudaState() ==
           &inactiveCudaTsdfSurfaceState);
    assert(!inactiveCudaResidentBackend.support().acceptedFrameIntegration);
    assert(!inactiveCudaResidentBackend.support().trackingReferenceQuery);
    auto inactiveCudaReference =
        inactiveCudaResidentBackend.acquireReference(residentReferenceRequest);
    assert(!inactiveCudaReference);
    assert(inactiveCudaReference.code ==
           TrackingStatusCode::DeviceUnavailable);
    assert(inactiveCudaReference.value.frameId == 17);
    assert(!inactiveCudaTsdfSurfaceState.stats().usedForTrackingReference);

    CudaTsdfSurfaceStateOptions activeCudaTsdfOptions;
    activeCudaTsdfOptions.useCudaTsdfSurfaceState = true;
    activeCudaTsdfOptions.useResidentReferenceOutput = true;
    CudaResidentTrackingMapBackend ownedCudaResidentBackend(
        activeCudaTsdfOptions);
    assert(ownedCudaResidentBackend.cudaState()
               .options()
               .useCudaTsdfSurfaceState);
    assert(ownedCudaResidentBackend.support().acceptedFrameIntegration);
    CudaTsdfSurfaceState activeCudaTsdfSurfaceState(activeCudaTsdfOptions);
    CudaResidentTrackingMapBackend activeCudaResidentBackend(
        activeCudaTsdfSurfaceState);
    assert(activeCudaResidentBackend.support().acceptedFrameIntegration);
    assert(!activeCudaResidentBackend.support().outputFusionProjection);
    auto unimplementedCudaReference =
        activeCudaResidentBackend.acquireReference(residentReferenceRequest);
    assert(!unimplementedCudaReference);
    assert(unimplementedCudaReference.code ==
           TrackingStatusCode::NotImplemented);
    assert(unimplementedCudaReference.value.frameId == 17);
    auto unimplementedCudaOutput =
        activeCudaResidentBackend.projectOutputSurface();
    assert(!unimplementedCudaOutput);
    assert(unimplementedCudaOutput.code == TrackingStatusCode::NotImplemented);
    assert(unimplementedCudaOutput.value.backendKind ==
           SurfaceMapBackendKind::CudaTsdf);
    assert(!activeCudaTsdfSurfaceState.stats().usedForTrackingReference);
}

} // namespace aidite::slam::tracking_v3::tests
