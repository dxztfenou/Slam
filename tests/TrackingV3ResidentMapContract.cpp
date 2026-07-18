#include "TrackingV3ResidentMapContract.h"

#include "TrackingV3/Map/TrackingFusionSurfaceMap.h"
#include "TrackingV3/Reference/TrackingResidentMapBackend.h"
#include "TrackingV3/Surface/SurfaceFrame.h"
#include "TrackingV3/Surface/SurfaceTensor.h"

#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>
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
        ReferenceResult result;
        result.frameId = request.frameId;
        result.source = ReferenceSource::TsdfRaycast;
        auto failure = TrackingResult<ReferenceResult>::failure(
            TrackingStatusCode::NotImplemented,
            name(),
            "test backend only captures resident integration");
        failure.value = result;
        return failure;
    }

    int integrateCount = 0;
    int referenceCount = 0;
    bool failIntegration = false;
    SurfaceMapIntegrationRequest lastIntegrationRequest;
    std::vector<int> integratedFrameIds;
    std::vector<SurfaceMapIntegrationMode> integrationModes;
};

} // namespace

void runTrackingV3ResidentMapContract()
{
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
}

} // namespace aidite::slam::tracking_v3::tests
