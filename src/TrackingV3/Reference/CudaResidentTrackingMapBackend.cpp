#include "TrackingV3/Reference/CudaResidentTrackingMapBackend.h"

#include "TrackingV3/Reference/CudaResidentReferenceQuality.h"

#include <utility>

namespace aidite::slam::tracking_v3 {

CudaResidentTrackingMapBackend::CudaResidentTrackingMapBackend(
    CudaTsdfSurfaceStateOptions options)
    : ownedState_(std::move(options))
    , state_(&ownedState_)
{
}

CudaResidentTrackingMapBackend::CudaResidentTrackingMapBackend(
    CudaTsdfSurfaceState& state)
    : state_(&state)
{
}

TrackingReferenceMapBackendKind
CudaResidentTrackingMapBackend::backendKind() const noexcept
{
    return TrackingReferenceMapBackendKind::CudaResidentTsdf;
}

const char* CudaResidentTrackingMapBackend::name() const noexcept
{
    return "CudaResidentTrackingMapBackend";
}

bool CudaResidentTrackingMapBackend::available() const noexcept
{
    return state_->options().useCudaTsdfSurfaceState && state_->stats().available;
}

TrackingResidentMapBackendSupport
CudaResidentTrackingMapBackend::support() const noexcept
{
    TrackingResidentMapBackendSupport result;
    result.backendKind = backendKind();
    result.surfaceBackendKind = SurfaceMapBackendKind::CudaTsdf;
    result.preferredResidency = FrameResidency::DevicePreferred;
    result.cpuFallbackAvailable = false;
    result.acceptedFrameIntegration =
        state_->options().useCudaTsdfSurfaceState;
    result.trackingReferenceQuery =
        state_->supportsRaycastReferenceOutput() &&
        state_->supportsOrderedReferenceOutput();
    result.guideReferenceProjection = result.trackingReferenceQuery;
    result.outputFusionProjection = false;
    return result;
}

CudaTsdfSurfaceState& CudaResidentTrackingMapBackend::cudaState() noexcept
{
    return *state_;
}

const CudaTsdfSurfaceState&
CudaResidentTrackingMapBackend::cudaState() const noexcept
{
    return *state_;
}

TrackingResult<SurfaceMapUpdateResult>
CudaResidentTrackingMapBackend::integrateAcceptedFrame(
    const SurfaceMapIntegrationRequest& request)
{
    SurfaceMapUpdateResult update;
    update.backendKind = SurfaceMapBackendKind::CudaTsdf;
    update.frameId = request.frame != nullptr ? request.frame->frameId() : -1;
    update.totalPointCount = request.frameTotalPointCount;
    if (request.frame == nullptr || !request.poseValid) {
        update.status = TrackingStatusCode::InvalidInput;
        return TrackingResult<SurfaceMapUpdateResult>::failure(
            update.status,
            name(),
            "resident CUDA map integration requires a frame and valid pose");
    }

    CudaTsdfSurfaceStateIntegrationInput input;
    input.frame = request.frame;
    input.frameToMapPose = request.frameToMapPose;
    input.poseValid = request.poseValid;
    const TrackingStatusCode status = state_->integrateAcceptedFrame(input);
    update.status = status;
    update.integrated = isOk(status);
    update.integratedPointCount = state_->stats().integratedPointCount;
    if (!isOk(status)) {
        auto failure = TrackingResult<SurfaceMapUpdateResult>::failure(
            status,
            name(),
            "resident CUDA map integration failed");
        failure.value = std::move(update);
        return failure;
    }
    return TrackingResult<SurfaceMapUpdateResult>::success(std::move(update));
}

TrackingResult<ReferenceResult>
CudaResidentTrackingMapBackend::acquireReference(
    const SurfaceMapReferenceRequest& request)
{
    CudaTsdfGuidedRaycastReferenceRequest cudaRequest;
    cudaRequest.frameId = request.frameId;
    cudaRequest.guideFrame =
        request.lastAcceptedFrame != nullptr ? request.lastAcceptedFrame
                                             : request.frame;
    cudaRequest.raycastViewPose =
        request.lastAcceptedPoseValid ? request.lastAcceptedPose
                                      : request.predictedPose;
    cudaRequest.raycastViewPoseValid =
        request.lastAcceptedPoseValid || request.predictedPoseValid;
    cudaRequest.forceUnguidedRaycast = request.forceUnguidedRaycast;

    auto residentReference =
        state_->buildGuidedRaycastReference(cudaRequest);
    if (!residentReference ||
        residentReference.value.orderedReferenceFrame == nullptr ||
        !residentReference.value.orderedReferencePoseValid) {
        if (state_->options().useColoredDirectReference &&
            request.lastAcceptedFrame && request.lastAcceptedPoseValid &&
            !request.forceUnguidedRaycast) {
            // The coarse seed can use the measured last frame if the map
            // has no renderable view. Fine coverage is measured in CUDA.
            ReferenceResult fallback;
            fallback.frameId = request.frameId;
            fallback.source = ReferenceSource::TsdfRaycast;
            fallback.provenance.requestedSource = request.referenceSource;
            fallback.provenance.selectionKind = ReferenceSelectionKind::Fallback;
            fallback.orderedReferenceFrame = request.lastAcceptedFrame;
            fallback.orderedReferencePose = request.lastAcceptedPose;
            fallback.orderedReferencePoseValid = true;
            return TrackingResult<ReferenceResult>::success(std::move(fallback));
        }
        auto failure = TrackingResult<ReferenceResult>::failure(
            residentReference.code,
            name(),
            residentReference.error.reason,
            residentReference.error.legacyCode);
        failure.value.frameId = request.frameId;
        failure.value.source = ReferenceSource::TsdfRaycast;
        return failure;
    }

    ReferenceResult result;
    result.frameId = request.frameId;
    result.source = ReferenceSource::TsdfRaycast;
    result.quality =
        cuda_resident_reference_detail::makeResidentReferenceQuality(
            request,
            residentReference.value);
    result.provenance.requestedSource = request.referenceSource;
    result.provenance.selectionKind = ReferenceSelectionKind::Requested;
    result.provenance.pointCount =
        residentReference.value.orderedReferencePointCount;
    result.orderedReferenceFrame =
        residentReference.value.orderedReferenceFrame;
    result.orderedReferencePose =
        residentReference.value.orderedReferencePose;
    result.orderedReferencePoseValid =
        residentReference.value.orderedReferencePoseValid;
    result.supportsLargeUpdateRecovery = true;
    return TrackingResult<ReferenceResult>::success(std::move(result));
}

TrackingResult<SurfaceMapMeshResult>
CudaResidentTrackingMapBackend::projectOutputSurface()
{
    SurfaceMapMeshResult mesh;
    mesh.backendKind = SurfaceMapBackendKind::CudaTsdf;
    mesh.status = TrackingStatusCode::NotImplemented;
    auto failure = TrackingResult<SurfaceMapMeshResult>::failure(
        TrackingStatusCode::NotImplemented,
        name(),
        "resident CUDA output surface projection is not implemented");
    failure.value = std::move(mesh);
    return failure;
}

} // namespace aidite::slam::tracking_v3
