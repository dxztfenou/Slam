#include "TrackingV3ResidentMapContract.h"

#include "TrackingV3/Align/PriorPoseFineAligner.h"
#include "TrackingV3/Align/CudaColoredFineAligner.h"
#include "TrackingV3/Backend/CudaTsdfSurfaceState.h"
#include "TrackingV3/Map/TrackingFusionSurfaceMap.h"
#include "TrackingV3/Reference/CudaResidentReferenceQuality.h"
#include "TrackingV3/Reference/MatureSurfaceAnchorIndex.h"
#include "TrackingV3/Reference/TrackingReferenceSurfaceMapService.h"
#include "TrackingV3/Reference/TrackingResidentMapBackend.h"
#include "TrackingV3/Surface/SparseFrameInput.h"
#include "TrackingV3/Surface/SurfaceFrame.h"
#include "TrackingV3/Surface/SurfaceTensor.h"

#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>
#include <cmath>
#include <cstring>
#include <iostream>
#include <vector>

namespace aidite::slam::tracking_v3::tests {
namespace {

SurfaceFrame makeResidentMapContractFrame()
{
    SurfaceFrameDescriptor descriptor;
    descriptor.frameId = 88;
    descriptor.timestampNs = 88000000;
    descriptor.extent.width = 2;
    descriptor.extent.height = 1;
    descriptor.residency = FrameResidency::HostOnly;

    SurfaceFrame frame(descriptor);
    static float positions[6] = {0.0F, 0.0F, 0.0F, 1.0F, 2.0F, 3.0F};
    static unsigned char validity[2] = {1U, 0U};
    assert(frame.storage().setTensor(SurfaceTensor::external(
               SurfaceAttributeKey::Positions,
               SurfaceScalarType::Float32,
               SurfaceTensorShape::image(1, 2, 3),
               positions,
               FrameResidency::HostOnly)) == TrackingStatusCode::Ok);
    assert(frame.storage().setTensor(SurfaceTensor::external(
               SurfaceAttributeKey::Validity,
               SurfaceScalarType::UInt8,
               SurfaceTensorShape::image(1, 2, 1),
               validity,
               FrameResidency::HostOnly)) == TrackingStatusCode::Ok);
    return frame;
}

SurfaceFrame makeCudaResidentQualitySourceFrame()
{
    SurfaceFrameDescriptor descriptor;
    descriptor.frameId = 120;
    descriptor.timestampNs = 120000000;
    descriptor.extent.width = 4;
    descriptor.extent.height = 1;
    descriptor.residency = FrameResidency::HostOnly;

    SurfaceFrame frame(descriptor);
    static float positions[12] = {
        1.0F, 0.0F, 1.0F,
        2.0F, 0.0F, 1.0F,
        3.0F, 0.0F, 1.0F,
        4.0F, 0.0F, 1.0F};
    static unsigned char validity[4] = {1U, 1U, 1U, 1U};
    assert(frame.storage().setTensor(SurfaceTensor::external(
               SurfaceAttributeKey::Positions,
               SurfaceScalarType::Float32,
               SurfaceTensorShape::image(1, 4, 3),
               positions,
               FrameResidency::HostOnly)) == TrackingStatusCode::Ok);
    assert(frame.storage().setTensor(SurfaceTensor::external(
               SurfaceAttributeKey::Validity,
               SurfaceScalarType::UInt8,
               SurfaceTensorShape::image(1, 4, 1),
               validity,
               FrameResidency::HostOnly)) == TrackingStatusCode::Ok);
    return frame;
}

SurfaceFrame makeCudaResidentQualityReferenceFrame()
{
    SurfaceFrameDescriptor descriptor;
    descriptor.frameId = 119;
    descriptor.timestampNs = 119000000;
    descriptor.extent.width = 4;
    descriptor.extent.height = 1;
    descriptor.residency = FrameResidency::HostOnly;

    SurfaceFrame frame(descriptor);
    static float positions[12] = {
        2.0F, 0.0F, 1.0F,
        30.0F, 0.0F, 1.0F,
        4.0F, 0.0F, 1.0F,
        100.0F, 0.0F, 1.0F};
    static unsigned char validity[4] = {1U, 1U, 1U, 0U};
    assert(frame.storage().setTensor(SurfaceTensor::external(
               SurfaceAttributeKey::Positions,
               SurfaceScalarType::Float32,
               SurfaceTensorShape::image(1, 4, 3),
               positions,
               FrameResidency::HostOnly)) == TrackingStatusCode::Ok);
    assert(frame.storage().setTensor(SurfaceTensor::external(
               SurfaceAttributeKey::Validity,
               SurfaceScalarType::UInt8,
               SurfaceTensorShape::image(1, 4, 1),
               validity,
               FrameResidency::HostOnly)) == TrackingStatusCode::Ok);
    return frame;
}

void runCudaResidentReferenceQualityContract()
{
    SurfaceFrame sourceFrame = makeCudaResidentQualitySourceFrame();
    SurfaceFrame referenceFrame = makeCudaResidentQualityReferenceFrame();

    SurfaceMapReferenceRequest request;
    request.frameId = 120;
    request.frame = &sourceFrame;
    request.predictedPose = Eigen::Matrix4f::Identity();
    request.predictedPose(0, 3) = 11.0F;
    request.predictedPoseValid = true;

    CudaTsdfGuidedRaycastReferenceResult residentReference;
    residentReference.frameId = 120;
    residentReference.status = TrackingStatusCode::Ok;
    residentReference.orderedReferenceFrame = &referenceFrame;
    residentReference.orderedReferencePose = Eigen::Matrix4f::Identity();
    residentReference.orderedReferencePose(0, 3) = 10.0F;
    residentReference.orderedReferencePoseValid = true;
    residentReference.orderedReferencePointCount = 40000U;
    residentReference.validReferencePointCount = 12345U;
    residentReference.overlap = 0.98;

    const ReferenceQuality quality =
        cuda_resident_reference_detail::makeResidentReferenceQuality(
            request,
            residentReference);

    assert(quality.sourceValidCount == 12345);
    assert(quality.validCount == 2);
    assert(std::abs(quality.overlap - (2.0 / 3.0)) < 1.0e-9);

    SurfaceMapReferenceRequest invalidComparableRequest = request;
    invalidComparableRequest.predictedPoseValid = false;
    const ReferenceQuality fallbackQuality =
        cuda_resident_reference_detail::makeResidentReferenceQuality(
            invalidComparableRequest,
            residentReference);
    assert(fallbackQuality.sourceValidCount == 12345);
    assert(fallbackQuality.validCount == 12345);
    assert(fallbackQuality.overlap == 1.0);
}

void runCudaTsdfSurfaceStateFailureValueContract()
{
    CudaTsdfSurfaceState state;
    CudaTsdfGuidedRaycastReferenceRequest request;
    request.frameId = 77;

    const auto disabledReference = state.buildGuidedRaycastReference(request);

    assert(!disabledReference);
    assert(disabledReference.code == TrackingStatusCode::DeviceUnavailable);
    assert(disabledReference.error.module == "CudaTsdfSurfaceState");
    assert(disabledReference.value.frameId == -1);
    assert(disabledReference.value.status == TrackingStatusCode::NotImplemented);
    assert(disabledReference.value.orderedReferenceFrame == nullptr);
    assert(!disabledReference.value.orderedReferencePoseValid);
}

void runCudaColoredFineContract()
{
    CudaTsdfSurfaceStateOptions options;
    options.useCudaTsdfSurfaceState = true;
    options.useColoredDirectReference = true;
    options.gridDimX = options.gridDimY = options.gridDimZ = 96;
    CudaTsdfSurfaceState state(options);
    if (state.ensureAllocated() == TrackingStatusCode::DeviceUnavailable) {
        return;
    }
    assert(state.stats().allocated);
    assert(state.stats().allocatedBytes == 96U * 96U * 96U * 12U + kTsdfIntegrationCounters * sizeof(int));

    constexpr int width = 96, height = 88;
    SurfaceFrameDescriptor descriptor;
    descriptor.frameId = 1;
    descriptor.extent.width = width;
    descriptor.extent.height = height;
    descriptor.camera.fx = descriptor.camera.fy = 1000.0;
    descriptor.camera.cx = (width - 1) * 0.5;
    descriptor.camera.cy = (height - 1) * 0.5;
    descriptor.camera.valid = true;
    SurfaceFrame frame(descriptor);
    std::vector<float> positions(width * height * 3);
    std::vector<float> normals(positions.size());
    std::vector<unsigned char> colors(positions.size());
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            const int i = 3 * (y * width + x);
            const float px = static_cast<float>((x - descriptor.camera.cx) / 10.0);
            const float py = static_cast<float>((y - descriptor.camera.cy) / 10.0);
            positions[i] = px;
            positions[i + 1] = py;
            positions[i + 2] = 100.0F;
            normals[i + 2] = -1.0F;
            const auto value = static_cast<unsigned char>(std::lround(135.0 +
                52.0 * std::sin(1.25 * px + 0.29 * py) +
                41.0 * std::cos(1.18 * py - 0.34 * px)));
            colors[i] = colors[i + 1] = colors[i + 2] = value;
        }
    }
    const auto image = SurfaceTensorShape::image(height, width, 3);
    const auto attach = [&](SurfaceAttributeKey key, SurfaceScalarType type, const void* data) {
        assert(frame.storage().setTensor(SurfaceTensor::external(
            key, type, image, data, FrameResidency::HostOnly)) == TrackingStatusCode::Ok);
    };
    attach(SurfaceAttributeKey::Positions, SurfaceScalarType::Float32, positions.data());
    attach(SurfaceAttributeKey::Normals, SurfaceScalarType::Float32, normals.data());
    attach(SurfaceAttributeKey::Colors, SurfaceScalarType::UInt8, colors.data());
    CudaTsdfSurfaceStateIntegrationInput integration;
    integration.frame = &frame;
    integration.poseValid = true;

    PriorPoseFineAlignerOptions fineOptions;
    fineOptions.useCudaColoredDirectTsdf = true;
    PriorPoseFineAligner aligner(fineOptions, &state);
    AlignmentRequest request;
    request.frame = request.lastAcceptedFrame = &frame;
    request.initialPoseValid = request.lastAcceptedPoseValid = true;
    request.initialPose(0, 3) = 0.55F;
    request.initialPose(1, 3) = -0.38F;
    request.initialPose(2, 3) = 0.23F;
    const auto check = [&](AlignmentCandidateSource source) {
        const auto result = aligner.align(request);
        assert(result && result.value.poseValid);
        assert(result.value.candidateSource == source);
        assert(result.value.cudaPhotoCount > 100);
        assert(result.value.residual < 0.06);
        // The planar geometry alone cannot restore the tangential offset.
        const Eigen::Vector4f center(0.0F, 0.0F, 100.0F, 1.0F);
        assert(((result.value.pose * center) - center).norm() < 0.18F);
        return result.value;
    };

    assert(state.integrateAcceptedFrame(integration) == TrackingStatusCode::Ok);
    const auto first = check(AlignmentCandidateSource::CudaColoredDirectTsdf);
    assert(state.reset() == TrackingStatusCode::Ok);
    assert(!state.directVolume().tsdf);
    const auto fallback = check(AlignmentCandidateSource::CudaColoredPointToPlane);
    const auto fallbackRepeat = check(AlignmentCandidateSource::CudaColoredPointToPlane);
    assert(std::memcmp(fallback.pose.data(), fallbackRepeat.pose.data(), 16U * sizeof(float)) == 0);
    assert(state.integrateAcceptedFrame(integration) == TrackingStatusCode::Ok);
    const auto second = check(AlignmentCandidateSource::CudaColoredDirectTsdf);
    assert(std::memcmp(first.pose.data(), second.pose.data(), 16U * sizeof(float)) == 0);
    assert(first.residual == second.residual && first.overlap == second.overlap &&
           first.cudaPhotoCount == second.cudaPhotoCount);

    // The camera can change exposure between an accepted volume and the live query.
    for (auto& intensity : colors) {
        intensity = static_cast<unsigned char>(std::lround(0.82 * intensity + 21.0));
    }
    check(AlignmentCandidateSource::CudaColoredDirectTsdf);

    const auto anchorFit = [&](const AnchorSurfaceSamples& samples, AlignmentResult& result) {
        const MatureSurfaceAnchor target{1, 1, Eigen::Matrix4f::Identity(),
                                         Eigen::Matrix4f::Identity(), samples};
        const MatureSurfaceAnchorIndex::Matches targets{&target};
        const Eigen::Matrix4f seed = Eigen::Matrix4f::Identity();
        const MatureSurfaceQuery query{samples, targets, seed};
        CudaColoredFineAligner gpu(&state);
        return gpu.refineMatureSurface(query, fineOptions, result);
    };
    AlignmentResult unsupported;
    assert(!anchorFit(sampleAnchorSurface(frame), unsupported)); // A plane cannot resolve tangent motion.
    AnchorSurfaceSamples corner;
    for (int plane = 0; plane < 3; ++plane) {
        for (int i = 0; i < 22; ++i) {
            for (int j = 0; j < 22; ++j) {
                Eigen::Vector3f p(0.F, 0.F, 100.F);
                const Eigen::Vector3f n = -Eigen::Vector3f::Unit(plane);
                p[(plane + 1) % 3] += 0.35F + 0.43F * i;
                p[(plane + 2) % 3] += 0.35F + 0.43F * j;
                corner.xyz.insert(corner.xyz.end(), p.data(), p.data() + 3);
                corner.normals.insert(corner.normals.end(), n.data(), n.data() + 3);
                corner.center += p;
            }
        }
    }
    corner.center /= static_cast<float>(corner.size());
    AlignmentResult anchored, repeatAnchor;
    assert(anchorFit(corner, anchored));
    assert(anchorFit(corner, repeatAnchor));
    assert(anchored.matureAnchorRankRatio >= 0.004);
    assert(anchored.residual < 0.06 && anchored.overlap > 0.80);
    assert(std::memcmp(anchored.pose.data(), repeatAnchor.pose.data(), 16U * sizeof(float)) == 0);
}

SurfaceFrame makePackedResidentMapContractFrame()
{
    const SparsePoint points[] = {
        {-1.0F, 0.0F, 100.0F, 10.0F, 20.0F, 1U},
        { 1.0F, 0.5F, 100.0F, 12.0F, 24.0F, 2U},
    };
    SparseFrameInput input{};
    input.points = points;
    input.pointCount = 2U;
    input.sourceId = 78;
    input.burstId = 123U;
    input.calibrationReference = "packed-ray-contract";
    auto built = buildSparseSurfaceFrame(input);
    assert(built);
    assert(!built.value.frame.storage().tensor(SurfaceAttributeKey::Normals));
    return std::move(built.value.frame);
}

void runPackedPositionsOnlyCudaTsdfContract()
{
    const auto frame = makePackedResidentMapContractFrame();
    CudaTsdfSurfaceStateOptions options;
    options.useCudaTsdfSurfaceState = true;
    options.voxelSizeMm = 0.25F;
    options.truncationDistanceMm = 0.5F;
    options.gridDimX = 32;
    options.gridDimY = 32;
    options.gridDimZ = 32;
    CudaTsdfSurfaceState state(options);
    const auto allocated = state.ensureAllocated();
    if (allocated == TrackingStatusCode::DeviceUnavailable) {
        std::cout << "Packed positions-only CUDA TSDF contract: skipped (no CUDA device)\n";
        return;
    }
    assert(allocated == TrackingStatusCode::Ok);
    CudaTsdfSurfaceStateIntegrationInput request;
    request.frame = &frame;
    request.poseValid = true;
    assert(state.integrateAcceptedFrame(request) == TrackingStatusCode::Ok);
    const auto& stats = state.stats();
    assert(stats.integrationSuccessCount == 1);
    assert(stats.uploadedPointCount == 2U && stats.uploadedNormalCount == 0U);
    assert(stats.integratedPointCount == 2U && stats.droppedPointCount == 0U);
    assert(stats.updatedVoxelCount > 0U);
    std::cout << "Packed positions-only CUDA TSDF contract: frames=1 points="
              << stats.integratedPointCount << " normals=" << stats.uploadedNormalCount
              << " voxelUpdates=" << stats.updatedVoxelCount << '\n';
}

class CountingSurfaceMap final : public SurfaceMap {
public:
    SurfaceMapBackendKind backendKind() const noexcept override
    {
        return backendKindValue;
    }

    const char* name() const noexcept override
    {
        return "ResidentMapContractCountingSurfaceMap";
    }

    TrackingResult<SurfaceMapUpdateResult> integrate(
        const SurfaceMapIntegrationRequest& request) override
    {
        ++integrateCount;
        SurfaceMapUpdateResult result;
        result.backendKind = backendKind();
        result.status = TrackingStatusCode::Ok;
        result.frameId = request.frame != nullptr ? request.frame->frameId() : -1;
        result.integrated = request.integrationMode !=
            SurfaceMapIntegrationMode::ReferenceOnlyProvisional;
        result.integratedPointCount = request.frameValidPointCount;
        result.totalPointCount = request.frameTotalPointCount;
        return TrackingResult<SurfaceMapUpdateResult>::success(result);
    }

    TrackingResult<SurfaceMapReferenceResult> buildReference(
        const SurfaceMapReferenceRequest& request) override
    {
        ++referenceCount;
        SurfaceMapReferenceResult result;
        result.backendKind = backendKind();
        result.status = TrackingStatusCode::Ok;
        result.reference.frameId = request.frameId;
        result.reference.source = request.referenceSource;
        result.reference.quality.validCount = 1;
        result.reference.quality.overlap = 1.0;
        return TrackingResult<SurfaceMapReferenceResult>::success(result);
    }

    int integrateCount = 0;
    int referenceCount = 0;
    SurfaceMapBackendKind backendKindValue = SurfaceMapBackendKind::PointCloud;
};

class CapturingResidentMapBackend final : public TrackingResidentMapBackend {
public:
    TrackingReferenceMapBackendKind backendKind() const noexcept override
    {
        return TrackingReferenceMapBackendKind::CudaResidentTsdf;
    }

    const char* name() const noexcept override
    {
        return "CapturingResidentMapBackend";
    }

    bool available() const noexcept override
    {
        return true;
    }

    TrackingResidentMapBackendSupport support() const noexcept override
    {
        TrackingResidentMapBackendSupport result;
        result.backendKind = backendKind();
        result.surfaceBackendKind = SurfaceMapBackendKind::CudaTsdf;
        result.preferredResidency = FrameResidency::DevicePreferred;
        result.cpuFallbackAvailable = true;
        result.acceptedFrameIntegration = supportAcceptedFrameIntegration;
        result.trackingReferenceQuery = supportTrackingReferenceQuery;
        result.guideReferenceProjection = supportTrackingReferenceQuery;
        result.outputFusionProjection = supportOutputFusionProjection;
        return result;
    }

    TrackingResult<SurfaceMapUpdateResult> integrateAcceptedFrame(
        const SurfaceMapIntegrationRequest& request) override
    {
        ++integrateCount;
        lastIntegrationRequest = request;
        integratedFrameIds.push_back(
            request.frame != nullptr ? request.frame->frameId() : -1);
        integrationModes.push_back(request.integrationMode);

        SurfaceMapUpdateResult result;
        result.backendKind = SurfaceMapBackendKind::CudaTsdf;
        result.frameId = integratedFrameIds.back();
        result.totalPointCount = request.frameTotalPointCount;
        result.integratedPointCount = request.frameValidPointCount;
        if (failIntegration) {
            result.status = TrackingStatusCode::ComputeFailed;
            result.integrated = false;
            auto failure = TrackingResult<SurfaceMapUpdateResult>::failure(
                result.status,
                name(),
                "resident map backend integration failure");
            failure.value = result;
            return failure;
        }

        result.status = TrackingStatusCode::Ok;
        result.integrated = true;
        return TrackingResult<SurfaceMapUpdateResult>::success(result);
    }

    TrackingResult<ReferenceResult> acquireReference(
        const SurfaceMapReferenceRequest& request) override
    {
        ++referenceCount;
        lastReferenceRequest = request;
        ReferenceResult result;
        result.frameId = request.frameId;
        result.source = ReferenceSource::TsdfRaycast;
        result.quality.validCount = referenceValidCount;
        result.quality.sourceValidCount = referenceSourceValidCount;
        result.quality.overlap = referenceOverlap;
        result.provenance.requestedSource = request.referenceSource;
        result.provenance.selectionKind = ReferenceSelectionKind::Requested;
        if (!supportTrackingReferenceQuery || failReference) {
            auto failure = TrackingResult<ReferenceResult>::failure(
                supportTrackingReferenceQuery ? TrackingStatusCode::ComputeFailed
                                              : TrackingStatusCode::NotImplemented,
                name(),
                "resident reference query unavailable");
            failure.value = result;
            return failure;
        }
        return TrackingResult<ReferenceResult>::success(result);
    }

    TrackingResult<SurfaceMapMeshResult> projectOutputSurface() override
    {
        if (useDefaultOutputProjection) {
            return TrackingResidentMapBackend::projectOutputSurface();
        }
        ++outputProjectionCount;
        if (!supportOutputFusionProjection || failOutputProjection) {
            SurfaceMapMeshResult mesh;
            mesh.backendKind = SurfaceMapBackendKind::CudaTsdf;
            mesh.status = supportOutputFusionProjection
                ? TrackingStatusCode::ComputeFailed
                : TrackingStatusCode::NotImplemented;
            auto failure = TrackingResult<SurfaceMapMeshResult>::failure(
                mesh.status,
                name(),
                "resident output projection unavailable");
            failure.value = std::move(mesh);
            return failure;
        }
        return TrackingResult<SurfaceMapMeshResult>::success(outputMesh);
    }

    int integrateCount = 0;
    int referenceCount = 0;
    int outputProjectionCount = 0;
    bool supportAcceptedFrameIntegration = true;
    bool supportTrackingReferenceQuery = false;
    bool supportOutputFusionProjection = false;
    bool useDefaultOutputProjection = false;
    bool failIntegration = false;
    bool failReference = false;
    bool failOutputProjection = false;
    int referenceValidCount = 7;
    int referenceSourceValidCount = 9;
    double referenceOverlap = 0.75;
    SurfaceMapMeshResult outputMesh{};
    SurfaceMapIntegrationRequest lastIntegrationRequest;
    SurfaceMapReferenceRequest lastReferenceRequest;
    std::vector<int> integratedFrameIds;
    std::vector<SurfaceMapIntegrationMode> integrationModes;
};

void runPackedTrackingReferenceContract()
{
    const auto frame = makePackedResidentMapContractFrame();
    PointCloudSurfaceMap pointMap;
    CountingSurfaceMap orderedMap;
    CapturingResidentMapBackend resident;
    resident.supportTrackingReferenceQuery = true;
    TrackingReferenceSurfaceMapServiceOptions options;
    options.preferResidentCudaReference = true;
    options.allowResidentCudaReferenceAsPrimaryTsdf = true;
    TrackingReferenceSurfaceMapService service(pointMap, orderedMap, {}, options, &resident);

    SurfaceMapReferenceRequest referenceRequest;
    referenceRequest.frame = &frame;
    referenceRequest.frameId = frame.frameId();
    referenceRequest.referenceSource = ReferenceSource::TsdfRaycast;
    const auto bootstrap = service.acquireReference(referenceRequest);
    assert(bootstrap && bootstrap.value.source == ReferenceSource::Cached);

    TrackingReferenceUpdateRequest updateRequest;
    updateRequest.mapRequest.frame = &frame;
    updateRequest.mapRequest.poseValid = true;
    const auto update = service.updateAcceptedFrame(updateRequest);
    assert(update && update.value.integrated && update.value.integratedPointCount == 2U);
    assert(pointMap.vertexCount() == 2U);
    assert(resident.integrateCount == 1 && orderedMap.integrateCount == 0);

    const auto reference = service.acquireReference(referenceRequest);
    assert(reference && reference.value.surfaceMap == &pointMap);
    assert(reference.value.source == ReferenceSource::ProjectiveMapAssociation);
    assert(!reference.value.orderedReferenceFrame && !reference.value.nativeReferenceView);
    referenceRequest.requireNativeLegacyReference = true;
    assert(service.acquireReference(referenceRequest).code == TrackingStatusCode::NotImplemented);
    assert(resident.referenceCount == 0);
}

} // namespace

void runTrackingV3ResidentMapContract()
{
    runCudaResidentReferenceQualityContract();
    runCudaTsdfSurfaceStateFailureValueContract();
    runCudaColoredFineContract();
    runPackedPositionsOnlyCudaTsdfContract();
    runPackedTrackingReferenceContract();

    SurfaceFrame surfaceFrame = makeResidentMapContractFrame();
    SurfaceMapIntegrationRequest mapIntegrationRequest;
    mapIntegrationRequest.frame = &surfaceFrame;
    mapIntegrationRequest.poseValid = true;
    mapIntegrationRequest.frameToMapPose = Eigen::Matrix4f::Identity();
    mapIntegrationRequest.frameToMapPose(0, 3) = 10.0F;

    FusionEligibilityOptions residentFusionEligibilityOptions;
    residentFusionEligibilityOptions.minValidPointCount = 0;
    residentFusionEligibilityOptions.minValidRatio = 0.0;
    residentFusionEligibilityOptions.requireFineAlignmentAfterBootstrap = false;
    residentFusionEligibilityOptions.requireStableAlignmentAfterBootstrap = false;
    residentFusionEligibilityOptions.minOverlap = 0.0;
    residentFusionEligibilityOptions.minCorrespondenceCount = 0;
    CountingSurfaceMap residentReferenceMap;
    CountingSurfaceMap residentFusionMap;
    residentFusionMap.backendKindValue = SurfaceMapBackendKind::LegacyOctreeTsdf;
    TrackingFusionSurfaceMap residentSurfaceMap(
        residentReferenceMap,
        residentFusionMap,
        residentFusionEligibilityOptions);
    CapturingResidentMapBackend defaultOutputProjectionBackend;
    defaultOutputProjectionBackend.useDefaultOutputProjection = true;
    const auto defaultOutputProjection = defaultOutputProjectionBackend.projectOutputSurface();
    assert(!defaultOutputProjection);
    assert(defaultOutputProjection.code == TrackingStatusCode::NotImplemented);
    assert(defaultOutputProjection.error.module == "CapturingResidentMapBackend");
    assert(defaultOutputProjection.error.reason ==
           "resident map backend does not expose output projection");
    assert(defaultOutputProjectionBackend.outputProjectionCount == 0);
    CapturingResidentMapBackend residentBackend;
    residentSurfaceMap.setResidentMapBackend(&residentBackend);
    SurfaceMapIntegrationRequest residentIntegrationRequest =
        mapIntegrationRequest;
    residentIntegrationRequest.frameValidPointCount = 1;
    residentIntegrationRequest.frameTotalPointCount = 1;
    auto residentIntegration =
        residentSurfaceMap.integrate(residentIntegrationRequest);
    assert(residentIntegration);
    assert(residentBackend.integrateCount == 1);
    assert(residentBackend.integratedFrameIds.back() == 88);
    assert(residentBackend.lastIntegrationRequest.frame == &surfaceFrame);
    assert(residentBackend.integrationModes.back() ==
           SurfaceMapIntegrationMode::Full);
    assert(residentSurfaceMap.referenceSummary()
               .residentMapBackendIntegrateAttemptCount == 1);
    assert(residentSurfaceMap.referenceSummary()
               .residentMapBackendIntegrateSuccessCount == 1);
    assert(residentSurfaceMap.referenceSummary()
               .residentMapBackendIntegrateFailureCount == 0);

    SurfaceMapIntegrationRequest residentProvisionalRequest =
        residentIntegrationRequest;
    residentProvisionalRequest.integrationMode =
        SurfaceMapIntegrationMode::ReferenceOnlyProvisional;
    auto residentProvisionalIntegration =
        residentSurfaceMap.integrate(residentProvisionalRequest);
    assert(residentProvisionalIntegration);
    assert(residentBackend.integrateCount == 1);
    assert(residentSurfaceMap.referenceSummary()
               .residentMapBackendIntegrateSkippedCount == 1);

    CountingSurfaceMap failingResidentReferenceMap;
    CountingSurfaceMap failingResidentFusionMap;
    TrackingFusionSurfaceMap failingResidentSurfaceMap(
        failingResidentReferenceMap,
        failingResidentFusionMap,
        residentFusionEligibilityOptions);
    CapturingResidentMapBackend failingResidentBackend;
    failingResidentBackend.failIntegration = true;
    failingResidentSurfaceMap.setResidentMapBackend(&failingResidentBackend);
    auto failingResidentIntegration =
        failingResidentSurfaceMap.integrate(residentIntegrationRequest);
    assert(!failingResidentIntegration);
    assert(failingResidentIntegration.code == TrackingStatusCode::ComputeFailed);
    assert(failingResidentBackend.integrateCount == 1);
    assert(failingResidentReferenceMap.integrateCount == 0);
    assert(failingResidentFusionMap.integrateCount == 0);
    assert(failingResidentSurfaceMap.referenceSummary()
               .residentMapBackendIntegrateFailureCount == 1);
    assert(failingResidentSurfaceMap.referenceSummary()
               .lastResidentMapBackendStatus ==
           TrackingStatusCode::ComputeFailed);

    CountingSurfaceMap unsupportedResidentReferenceMap;
    CountingSurfaceMap unsupportedResidentFusionMap;
    TrackingFusionSurfaceMap unsupportedResidentSurfaceMap(
        unsupportedResidentReferenceMap,
        unsupportedResidentFusionMap,
        residentFusionEligibilityOptions);
    CapturingResidentMapBackend unsupportedResidentBackend;
    unsupportedResidentBackend.supportAcceptedFrameIntegration = false;
    unsupportedResidentSurfaceMap.setResidentMapBackend(&unsupportedResidentBackend);
    auto unsupportedResidentIntegration =
        unsupportedResidentSurfaceMap.integrate(residentIntegrationRequest);
    assert(unsupportedResidentIntegration);
    assert(unsupportedResidentBackend.integrateCount == 0);
    assert(unsupportedResidentSurfaceMap.referenceSummary()
               .residentMapBackendIntegrateSkippedCount == 1);

    PointCloudSurfaceMap residentServicePointMap;
    CountingSurfaceMap residentServiceTrackingMap;
    CapturingResidentMapBackend residentReferenceBackend;
    residentReferenceBackend.supportTrackingReferenceQuery = true;
    TrackingReferenceSurfaceMapServiceOptions residentServiceOptions;
    residentServiceOptions.preferResidentCudaReference = true;
    residentServiceOptions.allowResidentCudaReferenceAsPrimaryTsdf = true;
    TrackingReferenceSurfaceMapService residentReferenceService(
        residentServicePointMap,
        residentServiceTrackingMap,
        residentFusionEligibilityOptions,
        residentServiceOptions,
        &residentReferenceBackend);
    SurfaceMapReferenceRequest residentReferenceRequest;
    residentReferenceRequest.frameId = 99;
    residentReferenceRequest.referenceSource = ReferenceSource::TsdfRaycast;
    auto residentReference =
        residentReferenceService.acquireReference(residentReferenceRequest);
    assert(residentReference);
    assert(residentReferenceBackend.referenceCount == 1);
    assert(residentReference.value.source == ReferenceSource::TsdfRaycast);
    assert(residentReference.value.quality.validCount ==
           residentReferenceBackend.referenceValidCount);
    assert(residentReferenceService.stats().residentReferenceAttemptCount == 1);
    assert(residentReferenceService.stats().residentReferenceSuccessCount == 1);
    assert(residentReferenceService.referenceFrameDiagnostics().size() == 1);
    const auto& residentReferenceDiagnostic =
        residentReferenceService.referenceFrameDiagnostics().back();
    assert(residentReferenceDiagnostic.frameId == 99);
    assert(residentReferenceDiagnostic.requestedSource ==
           ReferenceSource::TsdfRaycast);
    assert(residentReferenceDiagnostic.selectedCandidate ==
           TrackingFusionReferenceCandidate::TsdfRaycast);
    assert(residentReferenceDiagnostic.selectedSource ==
           ReferenceSource::TsdfRaycast);
    assert(residentReferenceDiagnostic.selectedStatus ==
           TrackingStatusCode::Ok);
    assert(residentReferenceDiagnostic.tsdfRaycastEvaluated);
    assert(residentReferenceDiagnostic.tsdfRaycastStatus ==
           TrackingStatusCode::Ok);
    assert(residentReferenceDiagnostic.tsdfRaycastValidCount ==
           residentReferenceBackend.referenceValidCount);
    assert(residentReferenceDiagnostic.tsdfRaycastSourceValidCount ==
           residentReferenceBackend.referenceSourceValidCount);
    assert(residentReferenceDiagnostic.tsdfRaycastOverlap ==
           residentReferenceBackend.referenceOverlap);

    PointCloudSurfaceMap failingResidentServicePointMap;
    CountingSurfaceMap failingResidentServiceTrackingMap;
    CapturingResidentMapBackend failingResidentReferenceBackend;
    failingResidentReferenceBackend.supportTrackingReferenceQuery = true;
    failingResidentReferenceBackend.failReference = true;
    TrackingReferenceSurfaceMapService failingResidentReferenceService(
        failingResidentServicePointMap,
        failingResidentServiceTrackingMap,
        residentFusionEligibilityOptions,
        residentServiceOptions,
        &failingResidentReferenceBackend);
    auto failingResidentReference =
        failingResidentReferenceService.acquireReference(
            residentReferenceRequest);
    assert(!failingResidentReference);
    assert(failingResidentReference.code == TrackingStatusCode::ComputeFailed);
    assert(failingResidentReferenceBackend.referenceCount == 1);
    assert(failingResidentServiceTrackingMap.referenceCount == 0);
    assert(failingResidentReferenceService.stats()
               .residentReferenceFallbackCount == 1);
    assert(failingResidentReferenceService.referenceFrameDiagnostics().size() == 1);
    assert(failingResidentReferenceService.referenceFrameDiagnostics().back()
               .selectedStatus == TrackingStatusCode::ComputeFailed);

    PointCloudSurfaceMap residentFinalMeshPointMap;
    CountingSurfaceMap residentFinalMeshTrackingMap;
    CapturingResidentMapBackend residentFinalMeshBackend;
    residentFinalMeshBackend.supportTrackingReferenceQuery = true;
    TrackingReferenceSurfaceMapServiceOptions residentFinalMeshOptions =
        residentServiceOptions;
    residentFinalMeshOptions.updateTrackingMapInHotPath = true;
    residentFinalMeshOptions.updateTrackingMapForFinalMesh = true;
    TrackingReferenceSurfaceMapService residentFinalMeshService(
        residentFinalMeshPointMap,
        residentFinalMeshTrackingMap,
        residentFusionEligibilityOptions,
        residentFinalMeshOptions,
        &residentFinalMeshBackend);
    TrackingReferenceUpdateRequest residentFinalMeshUpdate;
    residentFinalMeshUpdate.mapRequest = mapIntegrationRequest;
    residentFinalMeshUpdate.mapRequest.frameValidPointCount = 1;
    residentFinalMeshUpdate.mapRequest.frameTotalPointCount = 1;
    residentFinalMeshUpdate.mapRequest.frameValidRatio = 1.0;
    residentFinalMeshUpdate.mapRequest.alignmentOverlap = 1.0;
    residentFinalMeshUpdate.mapRequest.alignmentStable = true;
    auto residentFinalMeshUpdated =
        residentFinalMeshService.updateAcceptedFrame(residentFinalMeshUpdate);
    assert(residentFinalMeshUpdated);
    assert(residentFinalMeshBackend.integrateCount == 1);
    assert(residentFinalMeshTrackingMap.integrateCount == 1);
    assert(residentFinalMeshService.stats().trackingMapUpdateAttemptCount == 1);
    assert(residentFinalMeshService.stats().trackingMapUpdateSuccessCount == 1);

    PointCloudSurfaceMap provisionalOnlyPointMap;
    CountingSurfaceMap provisionalOnlyTrackingMap;
    TrackingReferenceSurfaceMapServiceOptions provisionalOnlyOptions;
    provisionalOnlyOptions.updatePointMapInHotPath = true;
    TrackingReferenceSurfaceMapService provisionalOnlyService(
        provisionalOnlyPointMap,
        provisionalOnlyTrackingMap,
        residentFusionEligibilityOptions,
        provisionalOnlyOptions);
    TrackingReferenceUpdateRequest provisionalOnlyUpdate;
    provisionalOnlyUpdate.mapRequest = mapIntegrationRequest;
    provisionalOnlyUpdate.mapRequest.integrationMode =
        SurfaceMapIntegrationMode::ReferenceOnlyProvisional;
    provisionalOnlyUpdate.mapRequest.frameValidPointCount = 1;
    provisionalOnlyUpdate.mapRequest.frameTotalPointCount = 1;
    provisionalOnlyUpdate.mapRequest.frameValidRatio = 1.0;
    provisionalOnlyUpdate.mapRequest.alignmentOverlap = 1.0;
    auto provisionalOnlyUpdated =
        provisionalOnlyService.updateAcceptedFrame(provisionalOnlyUpdate);
    assert(provisionalOnlyUpdated);
    assert(!provisionalOnlyUpdated.value.integrated);
    assert(provisionalOnlyTrackingMap.integrateCount == 0);
    assert(provisionalOnlyService.stats().pointMapUpdateAttemptCount == 0);
    assert(provisionalOnlyService.stats().trackingMapUpdateAttemptCount == 0);
    assert(provisionalOnlyService.stats().trackingMapUpdateSkippedCount == 1);

    PointCloudSurfaceMap provisionalReferencePointMap;
    CountingSurfaceMap provisionalReferenceTrackingMap;
    FusionEligibilityOptions provisionalReferenceEligibility =
        residentFusionEligibilityOptions;
    provisionalReferenceEligibility.minOverlap = 0.20;
    TrackingReferenceSurfaceMapService provisionalReferenceService(
        provisionalReferencePointMap,
        provisionalReferenceTrackingMap,
        provisionalReferenceEligibility);
    TrackingReferenceUpdateRequest provisionalBootstrapUpdate;
    provisionalBootstrapUpdate.mapRequest = mapIntegrationRequest;
    provisionalBootstrapUpdate.mapRequest.frameValidPointCount = 1;
    provisionalBootstrapUpdate.mapRequest.frameTotalPointCount = 1;
    provisionalBootstrapUpdate.mapRequest.frameValidRatio = 1.0;
    provisionalBootstrapUpdate.mapRequest.alignmentOverlap = 1.0;
    provisionalBootstrapUpdate.mapRequest.bootstrapFrame = true;
    auto provisionalBootstrapUpdated =
        provisionalReferenceService.updateAcceptedFrame(
            provisionalBootstrapUpdate);
    assert(provisionalBootstrapUpdated);
    assert(provisionalReferenceTrackingMap.integrateCount == 1);

    TrackingReferenceUpdateRequest lowOverlapAcceptedUpdate =
        provisionalBootstrapUpdate;
    lowOverlapAcceptedUpdate.mapRequest.bootstrapFrame = false;
    lowOverlapAcceptedUpdate.mapRequest.alignmentOverlap = 0.01;
    lowOverlapAcceptedUpdate.mapRequest.frameToMapPose(0, 3) = 11.0F;
    auto lowOverlapAcceptedUpdated =
        provisionalReferenceService.updateAcceptedFrame(
            lowOverlapAcceptedUpdate);
    assert(lowOverlapAcceptedUpdated);
    assert(provisionalReferenceTrackingMap.integrateCount == 2);
    assert(provisionalReferenceService.stats().trackingMapUpdateAttemptCount == 2);
    assert(provisionalReferenceService.stats().trackingMapUpdateSkippedCount == 0);
    assert(provisionalReferenceService.fusionEligibilitySummary()
               .lowOverlapCount == 1);

    CountingSurfaceMap residentOutputReferenceMap;
    CountingSurfaceMap residentOutputFusionMap;
    TrackingFusionSurfaceMap residentOutputSurfaceMap(
        residentOutputReferenceMap,
        residentOutputFusionMap,
        residentFusionEligibilityOptions);
    CapturingResidentMapBackend residentOutputBackend;
    residentOutputBackend.supportOutputFusionProjection = true;
    residentOutputBackend.outputMesh.backendKind = SurfaceMapBackendKind::CudaTsdf;
    residentOutputBackend.outputMesh.status = TrackingStatusCode::Ok;
    residentOutputBackend.outputMesh.integratedFrameCount = 3;
    residentOutputSurfaceMap.setResidentMapBackend(&residentOutputBackend);
    auto residentOutputMesh = residentOutputSurfaceMap.extractMesh();
    assert(residentOutputMesh);
    assert(residentOutputBackend.outputProjectionCount == 1);
    assert(residentOutputMesh.value.backendKind == SurfaceMapBackendKind::CudaTsdf);
    assert(residentOutputMesh.value.integratedFrameCount == 3);
}

} // namespace aidite::slam::tracking_v3::tests
