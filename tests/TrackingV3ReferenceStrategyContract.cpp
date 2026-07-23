#include "TrackingV3ReferenceStrategyContract.h"

#include "TrackingV3/Map/PointCloudSurfaceMap.h"
#include "TrackingV3/Map/SurfaceMap.h"
#include "TrackingV3/Map/TrackingFusionSurfaceMap.h"
#include "TrackingV3/Surface/SurfaceFrame.h"
#include "TrackingV3/Surface/SurfaceTensor.h"

#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>
#include <cstddef>
#include <memory>
#include <utility>
#include <vector>

namespace aidite::slam::tracking_v3::tests {
namespace {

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


class FixedReferenceSurfaceMap final : public SurfaceMap {
public:
    FixedReferenceSurfaceMap(SurfaceMapBackendKind backendKind,
                             const char* name,
                             ReferenceSource source,
                             ReferenceQuality quality,
                             TrackingStatusCode status = TrackingStatusCode::Ok)
        : backendKind_(backendKind),
          name_(name),
          source_(source),
          status_(status),
          quality_(quality)
    {
    }

    SurfaceMapBackendKind backendKind() const noexcept override
    {
        return backendKind_;
    }

    const char* name() const noexcept override
    {
        return name_;
    }

    TrackingResult<SurfaceMapUpdateResult> integrate(const SurfaceMapIntegrationRequest&) override
    {
        return TrackingResult<SurfaceMapUpdateResult>::failure(
            TrackingStatusCode::NotImplemented,
            name_,
            "fixed reference surface map does not integrate frames");
    }

    TrackingResult<SurfaceMapReferenceResult> buildReference(
        const SurfaceMapReferenceRequest& request) override
    {
        lastReferenceRequest = request;
        SurfaceMapReferenceResult result;
        result.backendKind = backendKind_;
        result.status = status_;
        result.reference.frameId = request.frameId;
        result.reference.source = source_;
        result.reference.quality = quality_;
        result.reference.referenceView = this;
        result.reference.surfaceMap = this;
        return TrackingResult<SurfaceMapReferenceResult>::success(std::move(result));
    }

    SurfaceMapReferenceRequest lastReferenceRequest;

private:
    SurfaceMapBackendKind backendKind_;
    const char* name_;
    ReferenceSource source_;
    TrackingStatusCode status_;
    ReferenceQuality quality_{};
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


SurfaceFrame makeReferenceStrategyBaseFrame()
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

} // namespace

void runTrackingV3ReferenceStrategyContract()
{
    SurfaceFrame surfaceFrame = makeReferenceStrategyBaseFrame();

    SurfaceMapIntegrationRequest mapIntegrationRequest;
    mapIntegrationRequest.frame = &surfaceFrame;
    mapIntegrationRequest.poseValid = true;
    mapIntegrationRequest.frameToMapPose = Eigen::Matrix4f::Identity();
    mapIntegrationRequest.frameToMapPose(0, 3) = 10.0F;

    PointCloudSurfaceMap meshReferencePointMap;
    TestMeshFusionBackend meshFusionBackend;
    FusionEligibilityOptions meshReferenceEligibility;
    meshReferenceEligibility.minValidPointCount = 1U;
    meshReferenceEligibility.requireFineAlignmentAfterBootstrap = false;
    meshReferenceEligibility.requireStableAlignmentAfterBootstrap = false;
    meshReferenceEligibility.minOverlap = 0.0;
    meshReferenceEligibility.minCorrespondenceCount = 0;
    TrackingFusionReferenceOptions meshReferenceOptions;
    meshReferenceOptions.selectMeshPatchReference = true;
    meshReferenceOptions.minMeshReferenceValidCount = 48;
    meshReferenceOptions.minMeshReferenceOverlap = 0.20;
    meshReferenceOptions.useTsdfRaycastReferenceCandidate = false;
    TrackingFusionSurfaceMap meshReferenceFusionMap(meshReferencePointMap,
                                                    meshFusionBackend,
                                                    meshReferenceEligibility,
                                                    meshReferenceOptions);
    assert(meshReferenceFusionMap.usesMeshPatchReferenceCandidate());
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

    PointCloudSurfaceMap meshNonBlockingPointMap;
    TestMeshFusionBackend meshNonBlockingFusionBackend;
    TrackingFusionReferenceOptions meshNonBlockingOptions = meshReferenceOptions;
    meshNonBlockingOptions.selectMeshPatchReference = false;
    meshNonBlockingOptions.useTsdfRaycastReferenceCandidate = false;
    meshNonBlockingOptions.useMapProjectiveReferenceCandidate = false;
    meshNonBlockingOptions.useGuideFrameReferenceCandidate = true;
    meshNonBlockingOptions.selectGuideFrameReference = true;
    meshNonBlockingOptions.minGuideFrameReferenceValidCount = 8;
    meshNonBlockingOptions.minGuideFrameReferenceOverlap = 0.50;
    TrackingFusionSurfaceMap meshNonBlockingSurfaceMap(
        meshNonBlockingPointMap,
        meshNonBlockingFusionBackend,
        meshReferenceEligibility,
        meshNonBlockingOptions);
    SurfaceMapIntegrationRequest meshNonBlockingIntegration = meshReferenceRequest;
    meshNonBlockingIntegration.frame = &surfaceFrame;
    meshNonBlockingIntegration.bootstrapFrame = true;
    for (int frameId = 500; frameId < 504; ++frameId) {
        meshNonBlockingIntegration.frameToMapPose(0, 3) += 0.1F;
        auto update = meshNonBlockingSurfaceMap.integrate(meshNonBlockingIntegration);
        assert(update);
        meshNonBlockingIntegration.bootstrapFrame = false;
    }
    SurfaceMapReferenceRequest meshNonBlockingRequest = meshPatchRequest;
    meshNonBlockingRequest.lastAcceptedFrame = &meshQueryFrame.frame;
    meshNonBlockingRequest.lastAcceptedPose = meshNonBlockingRequest.predictedPose;
    meshNonBlockingRequest.lastAcceptedPoseValid = true;
    meshNonBlockingRequest.guideFrameAvailable = true;
    auto meshNonBlockingReference =
        meshNonBlockingSurfaceMap.buildReference(meshNonBlockingRequest);
    assert(meshNonBlockingReference);
    assert(meshNonBlockingReference.value.reference.source ==
           ReferenceSource::ProjectiveMapAssociation);
    const auto& meshNonBlockingDiagnostic =
        meshNonBlockingSurfaceMap.referenceFrameDiagnostics().back();
    assert(meshNonBlockingDiagnostic.meshDecision ==
           TrackingFusionReferenceDecision::DiagnosticOnly);
    assert(meshNonBlockingDiagnostic.selectedCandidate ==
           TrackingFusionReferenceCandidate::GuideFrame);
    assert(meshNonBlockingSurfaceMap.referenceSummary().meshDiagnosticOnlyCount == 1);
    assert(meshNonBlockingSurfaceMap.referenceSummary().guideFrameReferenceCount == 1);

    PointCloudSurfaceMap mapProjectivePointMap;
    PointCloudSurfaceMap mapProjectiveFusionMap;
    TrackingFusionReferenceOptions mapProjectiveOptions;
    mapProjectiveOptions.useMeshPatchReferenceCandidate = false;
    mapProjectiveOptions.useTsdfRaycastReferenceCandidate = false;
    mapProjectiveOptions.useGuideFrameReferenceCandidate = false;
    mapProjectiveOptions.selectMapProjectiveReference = true;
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

    PointCloudSurfaceMap provisionalMapPointMap;
    PointCloudSurfaceMap provisionalMapFusionMap;
    TrackingFusionReferenceOptions provisionalMapOptions = mapProjectiveOptions;
    provisionalMapOptions.maxMapProjectiveReferenceFrames = 2;
    provisionalMapOptions.maxMapProjectiveStoredFrames = 3;
    provisionalMapOptions.minMapProjectiveFusionEligibleFrames = 1;
    provisionalMapOptions.maxMapProjectivePredictedStepMm = 1.0;
    TrackingFusionSurfaceMap provisionalMapSurfaceMap(
        provisionalMapPointMap,
        provisionalMapFusionMap,
        meshReferenceEligibility,
        provisionalMapOptions);
    SurfaceMapIntegrationRequest provisionalMapIntegration = mapProjectiveIntegration;
    provisionalMapIntegration.bootstrapFrame = true;
    auto provisionalAnchorUpdate =
        provisionalMapSurfaceMap.integrate(provisionalMapIntegration);
    assert(provisionalAnchorUpdate);
    assert(provisionalAnchorUpdate.value.integrated);
    provisionalMapIntegration.bootstrapFrame = false;
    provisionalMapIntegration.integrationMode =
        SurfaceMapIntegrationMode::ReferenceOnlyProvisional;
    provisionalMapIntegration.frameToMapPose(0, 3) = 1.0F;
    auto provisionalTailUpdate0 =
        provisionalMapSurfaceMap.integrate(provisionalMapIntegration);
    assert(provisionalTailUpdate0);
    assert(!provisionalTailUpdate0.value.integrated);
    provisionalMapIntegration.frameToMapPose(0, 3) = 2.0F;
    auto provisionalTailUpdate1 =
        provisionalMapSurfaceMap.integrate(provisionalMapIntegration);
    assert(provisionalTailUpdate1);
    assert(!provisionalTailUpdate1.value.integrated);
    provisionalMapIntegration.frameToMapPose(0, 3) = 3.0F;
    auto provisionalTailUpdate2 =
        provisionalMapSurfaceMap.integrate(provisionalMapIntegration);
    assert(provisionalTailUpdate2);
    assert(!provisionalTailUpdate2.value.integrated);
    assert(provisionalMapPointMap.integratedFrameCount() == 1);
    assert(provisionalMapFusionMap.integratedFrameCount() == 1);
    SurfaceMapReferenceRequest provisionalMapRequest = mapProjectiveRequest;
    provisionalMapRequest.predictedPose(0, 3) = 3.0F;
    auto provisionalMapReference =
        provisionalMapSurfaceMap.buildReference(provisionalMapRequest);
    assert(provisionalMapReference);
    assert(provisionalMapReference.value.reference.source ==
           ReferenceSource::ProjectiveMapAssociation);
    assert(provisionalMapReference.value.reference.supportsLargeUpdateRecovery);
    assert(provisionalMapSurfaceMap.referenceSummary().lastMapProjectiveFrameCount == 2);
    assert(provisionalMapSurfaceMap.referenceSummary()
               .lastMapProjectiveFusionEligibleFrameCount == 0);
    assert(provisionalMapSurfaceMap.referenceSummary()
               .lastMapProjectiveGroundedFrameCount == 2);
    assert(provisionalMapSurfaceMap.referenceSummary()
               .lastMapProjectiveProvisionalFrameCount == 2);
    assert(provisionalMapSurfaceMap.referenceSummary()
               .mapProjectiveReferenceCount == 1);
    const auto& provisionalMapDiagnostic =
        provisionalMapSurfaceMap.referenceFrameDiagnostics().back();
    assert(provisionalMapDiagnostic.selectedCandidate ==
           TrackingFusionReferenceCandidate::MapProjective);
    assert(provisionalMapDiagnostic.mapProjectiveDecision ==
           TrackingFusionReferenceDecision::Adopted);

    PointCloudSurfaceMap unanchoredProvisionalPointMap;
    PointCloudSurfaceMap unanchoredProvisionalFusionMap;
    TrackingFusionSurfaceMap unanchoredProvisionalSurfaceMap(
        unanchoredProvisionalPointMap,
        unanchoredProvisionalFusionMap,
        meshReferenceEligibility,
        provisionalMapOptions);
    SurfaceMapIntegrationRequest unanchoredProvisionalIntegration =
        provisionalMapIntegration;
    unanchoredProvisionalIntegration.frameToMapPose = Eigen::Matrix4f::Identity();
    unanchoredProvisionalIntegration.integrationMode =
        SurfaceMapIntegrationMode::ReferenceOnlyProvisional;
    auto unanchoredTailUpdate0 =
        unanchoredProvisionalSurfaceMap.integrate(unanchoredProvisionalIntegration);
    assert(unanchoredTailUpdate0);
    assert(!unanchoredTailUpdate0.value.integrated);
    unanchoredProvisionalIntegration.frameToMapPose(0, 3) = 1.0F;
    auto unanchoredTailUpdate1 =
        unanchoredProvisionalSurfaceMap.integrate(unanchoredProvisionalIntegration);
    assert(unanchoredTailUpdate1);
    assert(!unanchoredTailUpdate1.value.integrated);
    SurfaceMapReferenceRequest unanchoredProvisionalRequest = mapProjectiveRequest;
    unanchoredProvisionalRequest.predictedPose(0, 3) = 1.0F;
    auto unanchoredProvisionalReference =
        unanchoredProvisionalSurfaceMap.buildReference(unanchoredProvisionalRequest);
    assert(!unanchoredProvisionalReference);
    assert(unanchoredProvisionalSurfaceMap.referenceSummary()
               .lastMapProjectiveFrameCount == 2);
    assert(unanchoredProvisionalSurfaceMap.referenceSummary()
               .lastMapProjectiveGroundedFrameCount == 0);
    assert(unanchoredProvisionalSurfaceMap.referenceSummary()
               .lastMapProjectiveProvisionalFrameCount == 2);
    assert(unanchoredProvisionalSurfaceMap.referenceSummary()
               .mapProjectiveReferenceCount == 0);
    const auto& unanchoredProvisionalDiagnostic =
        unanchoredProvisionalSurfaceMap.referenceFrameDiagnostics().back();
    assert(unanchoredProvisionalDiagnostic.mapProjectiveDecision ==
           TrackingFusionReferenceDecision::CandidateFailed);

    PointCloudSurfaceMap mapBeforeGuidePointMap;
    PointCloudSurfaceMap mapBeforeGuideFusionMap;
    TrackingFusionReferenceOptions mapBeforeGuideOptions = mapProjectiveOptions;
    mapBeforeGuideOptions.useGuideFrameReferenceCandidate = true;
    mapBeforeGuideOptions.selectGuideFrameReference = true;
    mapBeforeGuideOptions.minGuideFrameReferenceValidCount = 1;
    mapBeforeGuideOptions.minGuideFrameReferenceOverlap = 0.50;
    TrackingFusionSurfaceMap mapBeforeGuideFusionSurfaceMap(
        mapBeforeGuidePointMap,
        mapBeforeGuideFusionMap,
        meshReferenceEligibility,
        mapBeforeGuideOptions);
    SurfaceMapIntegrationRequest mapBeforeGuideIntegration = mapProjectiveIntegration;
    mapBeforeGuideIntegration.bootstrapFrame = true;
    auto firstMapBeforeGuideIntegration =
        mapBeforeGuideFusionSurfaceMap.integrate(mapBeforeGuideIntegration);
    assert(firstMapBeforeGuideIntegration);
    mapBeforeGuideIntegration.bootstrapFrame = false;
    auto secondMapBeforeGuideIntegration =
        mapBeforeGuideFusionSurfaceMap.integrate(mapBeforeGuideIntegration);
    assert(secondMapBeforeGuideIntegration);
    SurfaceMapReferenceRequest mapBeforeGuideRequest = mapProjectiveRequest;
    mapBeforeGuideRequest.lastAcceptedFrame = &surfaceFrame;
    mapBeforeGuideRequest.guideFrameAvailable = true;
    auto mapBeforeGuideReference =
        mapBeforeGuideFusionSurfaceMap.buildReference(mapBeforeGuideRequest);
    assert(mapBeforeGuideReference);
    assert(mapBeforeGuideReference.value.reference.source ==
           ReferenceSource::ProjectiveMapAssociation);
    const auto& mapBeforeGuideDiagnostic =
        mapBeforeGuideFusionSurfaceMap.referenceFrameDiagnostics().back();
    assert(mapBeforeGuideDiagnostic.selectedCandidate ==
           TrackingFusionReferenceCandidate::MapProjective);
    assert(mapBeforeGuideDiagnostic.mapProjectiveDecision ==
           TrackingFusionReferenceDecision::Adopted);
    assert(mapBeforeGuideFusionSurfaceMap.referenceSummary().mapProjectiveReferenceCount == 1);
    assert(mapBeforeGuideFusionSurfaceMap.referenceSummary().guideFrameCandidateCount == 0);

    PointCloudSurfaceMap mapRescueGuidePointMap;
    PointCloudSurfaceMap mapRescueGuideFusionMap;
    TrackingFusionReferenceOptions mapRescueGuideOptions = mapProjectiveOptions;
    mapRescueGuideOptions.selectMapProjectiveReference = false;
    mapRescueGuideOptions.allowMapProjectiveReferenceRescue = true;
    mapRescueGuideOptions.useGuideFrameReferenceCandidate = true;
    mapRescueGuideOptions.selectGuideFrameReference = true;
    mapRescueGuideOptions.minGuideFrameReferenceValidCount = 1;
    mapRescueGuideOptions.minGuideFrameReferenceOverlap = 0.50;
    TrackingFusionSurfaceMap mapRescueGuideSurfaceMap(
        mapRescueGuidePointMap,
        mapRescueGuideFusionMap,
        meshReferenceEligibility,
        mapRescueGuideOptions);
    SurfaceMapIntegrationRequest mapRescueGuideIntegration = mapProjectiveIntegration;
    mapRescueGuideIntegration.bootstrapFrame = true;
    auto firstMapRescueGuideIntegration =
        mapRescueGuideSurfaceMap.integrate(mapRescueGuideIntegration);
    assert(firstMapRescueGuideIntegration);
    mapRescueGuideIntegration.bootstrapFrame = false;
    auto secondMapRescueGuideIntegration =
        mapRescueGuideSurfaceMap.integrate(mapRescueGuideIntegration);
    assert(secondMapRescueGuideIntegration);
    SurfaceMapReferenceRequest mapRescueGuideRequest = mapProjectiveRequest;
    mapRescueGuideRequest.lastAcceptedFrame = &surfaceFrame;
    mapRescueGuideRequest.guideFrameAvailable = true;
    auto mapRescueGuideReference =
        mapRescueGuideSurfaceMap.buildReference(mapRescueGuideRequest);
    assert(mapRescueGuideReference);
    assert(mapRescueGuideReference.value.reference.source ==
           ReferenceSource::ProjectiveMapAssociation);
    const auto& mapRescueGuideDiagnostic =
        mapRescueGuideSurfaceMap.referenceFrameDiagnostics().back();
    assert(mapRescueGuideDiagnostic.selectedCandidate ==
           TrackingFusionReferenceCandidate::GuideFrame);
    assert(mapRescueGuideDiagnostic.mapProjectiveDecision ==
           TrackingFusionReferenceDecision::DiagnosticOnly);
    assert(mapRescueGuideSurfaceMap.referenceSummary().guideFrameReferenceCount == 1);
    assert(mapRescueGuideSurfaceMap.referenceSummary().mapProjectiveReferenceCount == 0);
    assert(mapRescueGuideSurfaceMap.referenceSummary()
               .mapProjectiveDiagnosticOnlyCount == 1);

    PointCloudSurfaceMap mapRescueFallbackPointMap;
    PointCloudSurfaceMap mapRescueFallbackFusionMap;
    TrackingFusionReferenceOptions mapRescueFallbackOptions = mapRescueGuideOptions;
    mapRescueFallbackOptions.minGuideFrameReferenceOverlap = 1.01;
    TrackingFusionSurfaceMap mapRescueFallbackSurfaceMap(
        mapRescueFallbackPointMap,
        mapRescueFallbackFusionMap,
        meshReferenceEligibility,
        mapRescueFallbackOptions);
    SurfaceMapIntegrationRequest mapRescueFallbackIntegration = mapProjectiveIntegration;
    mapRescueFallbackIntegration.bootstrapFrame = true;
    auto firstMapRescueFallbackIntegration =
        mapRescueFallbackSurfaceMap.integrate(mapRescueFallbackIntegration);
    assert(firstMapRescueFallbackIntegration);
    mapRescueFallbackIntegration.bootstrapFrame = false;
    auto secondMapRescueFallbackIntegration =
        mapRescueFallbackSurfaceMap.integrate(mapRescueFallbackIntegration);
    assert(secondMapRescueFallbackIntegration);
    auto mapRescueFallbackReference =
        mapRescueFallbackSurfaceMap.buildReference(mapRescueGuideRequest);
    assert(mapRescueFallbackReference);
    assert(mapRescueFallbackReference.value.reference.source ==
           ReferenceSource::ProjectiveMapAssociation);
    const auto& mapRescueFallbackDiagnostic =
        mapRescueFallbackSurfaceMap.referenceFrameDiagnostics().back();
    assert(mapRescueFallbackDiagnostic.selectedCandidate ==
           TrackingFusionReferenceCandidate::MapProjective);
    assert(mapRescueFallbackDiagnostic.mapProjectiveDecision ==
           TrackingFusionReferenceDecision::Adopted);
    assert(mapRescueFallbackSurfaceMap.referenceSummary().mapProjectiveReferenceCount == 1);
    assert(mapRescueFallbackSurfaceMap.referenceSummary().guideFrameReferenceCount == 0);
    assert(mapRescueFallbackSurfaceMap.referenceSummary()
               .mapProjectiveDiagnosticOnlyCount == 0);

    PointCloudSurfaceMap guideFrameReferencePointMap;
    PointCloudSurfaceMap guideFrameFusionMap;
    TrackingFusionReferenceOptions guideFrameReferenceOptions;
    guideFrameReferenceOptions.useMeshPatchReferenceCandidate = false;
    guideFrameReferenceOptions.useTsdfRaycastReferenceCandidate = false;
    guideFrameReferenceOptions.useMapProjectiveReferenceCandidate = false;
    guideFrameReferenceOptions.selectGuideFrameReference = true;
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

    TrackingFusionReferenceOptions staleRestartGuideOptions =
        guideFrameReferenceOptions;
    staleRestartGuideOptions.maxGuideFramePredictedStepMm = 0.5;
    staleRestartGuideOptions.allowGuideFrameStaleRestartRecovery = true;
    staleRestartGuideOptions.maxGuideFrameStaleRestartStepMm = 2.0;
    staleRestartGuideOptions.maxGuideFrameStaleRestartRotationRad = 0.15;
    staleRestartGuideOptions.minGuideFrameStaleRestartFrameGap = 8;
    PointCloudSurfaceMap staleRestartGuidePointMap;
    PointCloudSurfaceMap staleRestartGuideFusionMap;
    TrackingFusionSurfaceMap staleRestartGuideSurfaceMap(
        staleRestartGuidePointMap,
        staleRestartGuideFusionMap,
        meshReferenceEligibility,
        staleRestartGuideOptions);
    auto staleRestartGuidePointMapSeed =
        staleRestartGuidePointMap.integrate(guideFramePointMapSeed);
    assert(staleRestartGuidePointMapSeed);
    SurfaceMapReferenceRequest staleRestartGuideRequest =
        guideFrameReferenceRequest;
    staleRestartGuideRequest.frameId =
        staleRestartGuideRequest.lastAcceptedFrameId + 9;
    staleRestartGuideRequest.predictedPose = Eigen::Matrix4f::Identity();
    staleRestartGuideRequest.predictedPose(0, 3) = 1.0F;
    auto staleRestartGuideReference =
        staleRestartGuideSurfaceMap.buildReference(staleRestartGuideRequest);
    assert(staleRestartGuideReference);
    assert(staleRestartGuideReference.value.reference.selectedFromGuideFrame);
    assert(staleRestartGuideSurfaceMap.referenceSummary()
               .guideFrameStaleRestartBypassCount == 1);
    assert(staleRestartGuideSurfaceMap.referenceSummary()
               .guideFrameStaleRestartRecoveryCount == 1);
    assert(staleRestartGuideSurfaceMap.referenceSummary()
               .guideFramePoseStepRejectCount == 0);
    assert(staleRestartGuideSurfaceMap.referenceFrameDiagnostics()
               .back()
               .guideStaleRestartRecovery);

    TrackingFusionReferenceOptions staleRestartRejectedGuideOptions =
        staleRestartGuideOptions;
    staleRestartRejectedGuideOptions.minGuideFrameReferenceValidCount = 1000000;
    PointCloudSurfaceMap staleRestartRejectedGuidePointMap;
    PointCloudSurfaceMap staleRestartRejectedGuideFusionMap;
    TrackingFusionSurfaceMap staleRestartRejectedGuideSurfaceMap(
        staleRestartRejectedGuidePointMap,
        staleRestartRejectedGuideFusionMap,
        meshReferenceEligibility,
        staleRestartRejectedGuideOptions);
    auto staleRestartRejectedGuidePointMapSeed =
        staleRestartRejectedGuidePointMap.integrate(guideFramePointMapSeed);
    assert(staleRestartRejectedGuidePointMapSeed);
    auto rejectedStaleRestartGuideReference =
        staleRestartRejectedGuideSurfaceMap.buildReference(staleRestartGuideRequest);
    assert(rejectedStaleRestartGuideReference);
    assert(!rejectedStaleRestartGuideReference.value.reference.selectedFromGuideFrame);
    assert(staleRestartRejectedGuideSurfaceMap.referenceSummary()
               .guideFrameStaleRestartBypassCount == 1);
    assert(staleRestartRejectedGuideSurfaceMap.referenceSummary()
               .guideFrameStaleRestartRecoveryCount == 0);

    staleRestartGuideRequest.predictedPose(0, 3) = 3.0F;
    auto excessiveStaleRestartGuideReference =
        staleRestartGuideSurfaceMap.buildReference(staleRestartGuideRequest);
    assert(excessiveStaleRestartGuideReference);
    assert(!excessiveStaleRestartGuideReference.value.reference.selectedFromGuideFrame);
    assert(staleRestartGuideSurfaceMap.referenceSummary()
               .guideFramePoseStepRejectCount == 1);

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
    assert(firstConsecutiveGuideReference.value.reference.selectedFromGuideFrame);
    assert(consecutiveGuideFusionSurfaceMap.referenceSummary().guideFrameReferenceCount == 1);
    assert(consecutiveGuideFusionSurfaceMap.referenceSummary().guideFrameConsecutiveRejectCount == 0);
    auto rejectedGuideAttemptDoesNotConsumeConsecutiveBudget =
        consecutiveGuideFusionSurfaceMap.buildReference(guideFrameReferenceRequest);
    assert(rejectedGuideAttemptDoesNotConsumeConsecutiveBudget);
    assert(rejectedGuideAttemptDoesNotConsumeConsecutiveBudget.value.reference.selectedFromGuideFrame);
    assert(consecutiveGuideFusionSurfaceMap.referenceSummary().guideFrameReferenceCount == 2);
    assert(consecutiveGuideFusionSurfaceMap.referenceSummary().guideFrameConsecutiveRejectCount == 0);

    SurfaceMapIntegrationRequest acceptedGuideFrameIntegration = guideFramePointMapSeed;
    acceptedGuideFrameIntegration.frame = &meshQueryFrame.frame;
    acceptedGuideFrameIntegration.frameToMapPose = Eigen::Matrix4f::Identity();
    acceptedGuideFrameIntegration.poseValid = true;
    acceptedGuideFrameIntegration.selectedFromGuideFrame = true;
    auto acceptedGuideFrameUpdate =
        consecutiveGuideFusionSurfaceMap.integrate(acceptedGuideFrameIntegration);
    assert(acceptedGuideFrameUpdate);
    assert(consecutiveGuideFusionSurfaceMap.referenceSummary().lastGuideFrameConsecutiveCount == 1);
    auto secondConsecutiveGuideReference =
        consecutiveGuideFusionSurfaceMap.buildReference(guideFrameReferenceRequest);
    assert(secondConsecutiveGuideReference);
    assert(!secondConsecutiveGuideReference.value.reference.selectedFromGuideFrame);
    assert(consecutiveGuideFusionSurfaceMap.referenceSummary().guideFrameReferenceCount == 2);
    assert(consecutiveGuideFusionSurfaceMap.referenceSummary().guideFrameConsecutiveRejectCount == 1);

    TrackingFusionReferenceOptions staleConsecutiveGuideOptions =
        consecutiveGuideOptions;
    staleConsecutiveGuideOptions.allowGuideFrameStaleRestartRecovery = true;
    staleConsecutiveGuideOptions.maxGuideFrameStaleRestartStepMm = 2.0;
    staleConsecutiveGuideOptions.maxGuideFrameStaleRestartRotationRad = 0.15;
    staleConsecutiveGuideOptions.minGuideFrameStaleRestartFrameGap = 8;
    PointCloudSurfaceMap staleConsecutiveGuidePointMap;
    PointCloudSurfaceMap staleConsecutiveGuideFusionMap;
    TrackingFusionSurfaceMap staleConsecutiveGuideSurfaceMap(
        staleConsecutiveGuidePointMap,
        staleConsecutiveGuideFusionMap,
        meshReferenceEligibility,
        staleConsecutiveGuideOptions);
    auto staleConsecutiveGuidePointMapSeed =
        staleConsecutiveGuidePointMap.integrate(guideFramePointMapSeed);
    assert(staleConsecutiveGuidePointMapSeed);
    auto staleConsecutiveGuideUpdate =
        staleConsecutiveGuideSurfaceMap.integrate(acceptedGuideFrameIntegration);
    assert(staleConsecutiveGuideUpdate);
    SurfaceMapReferenceRequest staleConsecutiveGuideRequest =
        guideFrameReferenceRequest;
    staleConsecutiveGuideRequest.frameId =
        staleConsecutiveGuideRequest.lastAcceptedFrameId + 9;
    staleConsecutiveGuideRequest.predictedPose = Eigen::Matrix4f::Identity();
    staleConsecutiveGuideRequest.predictedPose(0, 3) = 1.0F;
    auto staleConsecutiveGuideReference =
        staleConsecutiveGuideSurfaceMap.buildReference(staleConsecutiveGuideRequest);
    assert(staleConsecutiveGuideReference);
    assert(staleConsecutiveGuideReference.value.reference.selectedFromGuideFrame);
    assert(staleConsecutiveGuideSurfaceMap.referenceSummary()
               .guideFrameStaleRestartBypassCount == 1);
    assert(staleConsecutiveGuideSurfaceMap.referenceSummary()
               .guideFrameStaleRestartRecoveryCount == 1);
    assert(staleConsecutiveGuideSurfaceMap.referenceSummary()
               .guideFrameConsecutiveRejectCount == 0);
    assert(staleConsecutiveGuideSurfaceMap.referenceFrameDiagnostics()
               .back()
               .guideStaleRestartRecovery);

    FusionEligibilityOptions guideRiskEligibility = meshReferenceEligibility;
    guideRiskEligibility.requireFineAlignmentAfterBootstrap = true;
    TrackingFusionReferenceOptions guideRiskOptions = guideFrameReferenceOptions;
    guideRiskOptions.requireLastFusionEligibleForGuideFrameReference = true;
    guideRiskOptions.allowGuideFrameFusionRiskRescue = false;
    PointCloudSurfaceMap guideRiskPointMap;
    PointCloudSurfaceMap guideRiskFusionMap;
    TrackingFusionSurfaceMap guideRiskFusionSurfaceMap(guideRiskPointMap,
                                                       guideRiskFusionMap,
                                                       guideRiskEligibility,
                                                       guideRiskOptions);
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

    FusionEligibilityOptions densitySkippedGuideEligibility = guideRiskEligibility;
    densitySkippedGuideEligibility.minValidPointCount = 2U;
    PointCloudSurfaceMap densitySkippedGuidePointMap;
    PointCloudSurfaceMap densitySkippedGuideFusionMap;
    TrackingFusionSurfaceMap densitySkippedGuideSurfaceMap(
        densitySkippedGuidePointMap,
        densitySkippedGuideFusionMap,
        densitySkippedGuideEligibility,
        guideRiskOptions);
    SurfaceMapIntegrationRequest densitySkippedGuideIntegration = guideRiskIntegration;
    densitySkippedGuideIntegration.bootstrapFrame = true;
    densitySkippedGuideIntegration.alignmentIterationCount = 0;
    densitySkippedGuideIntegration.frameValidPointCount = 1U;
    densitySkippedGuideIntegration.frameTotalPointCount = 1U;
    auto densitySkippedGuideUpdate =
        densitySkippedGuideSurfaceMap.integrate(densitySkippedGuideIntegration);
    assert(densitySkippedGuideUpdate);
    assert(densitySkippedGuideSurfaceMap.fusionEligibilitySummary().lastReason ==
           FusionEligibilityReason::InsufficientPoints);
    auto densitySkippedGuideReference =
        densitySkippedGuideSurfaceMap.buildReference(guideFrameReferenceRequest);
    assert(densitySkippedGuideReference);
    assert(densitySkippedGuideReference.value.reference.source ==
           ReferenceSource::ProjectiveMapAssociation);
    assert(densitySkippedGuideSurfaceMap.referenceSummary().guideFrameReferenceCount == 1);
    assert(densitySkippedGuideSurfaceMap.referenceSummary().guideFrameFusionRiskRejectCount == 0);

    TrackingFusionReferenceOptions rescueGuideOptions = guideFrameReferenceOptions;
    rescueGuideOptions.requireLastFusionEligibleForGuideFrameReference = true;
    rescueGuideOptions.allowGuideFrameFusionRiskRescue = true;
    rescueGuideOptions.maxPointMapOverlapForGuideFrameFusionRiskRescue = 1.0;
    PointCloudSurfaceMap rescueGuidePointMap;
    PointCloudSurfaceMap rescueGuideFusionMap;
    TrackingFusionSurfaceMap rescueGuideFusionSurfaceMap(rescueGuidePointMap,
                                                         rescueGuideFusionMap,
                                                         guideRiskEligibility,
                                                         rescueGuideOptions);
    guideRiskIntegration.bootstrapFrame = true;
    auto rescueGuideBootstrap = rescueGuideFusionSurfaceMap.integrate(guideRiskIntegration);
    assert(rescueGuideBootstrap);
    auto rescueGuideReference =
        rescueGuideFusionSurfaceMap.buildReference(guideFrameReferenceRequest);
    assert(rescueGuideReference);
    assert(rescueGuideReference.value.reference.source ==
           ReferenceSource::ProjectiveMapAssociation);
    assert(rescueGuideFusionSurfaceMap.referenceSummary().guideFrameReferenceCount == 1);
    assert(rescueGuideFusionSurfaceMap.referenceSummary().guideFrameFusionRiskRejectCount == 0);

    TrackingFusionReferenceOptions relaxedGuideOptions = guideFrameReferenceOptions;
    relaxedGuideOptions.requireLastFusionEligibleForGuideFrameReference = false;
    PointCloudSurfaceMap relaxedGuidePointMap;
    PointCloudSurfaceMap relaxedGuideFusionMap;
    TrackingFusionSurfaceMap relaxedGuideFusionSurfaceMap(relaxedGuidePointMap,
                                                          relaxedGuideFusionMap,
                                                          guideRiskEligibility,
                                                          relaxedGuideOptions);
    auto relaxedGuidePointMapSeed = relaxedGuidePointMap.integrate(guideFramePointMapSeed);
    assert(relaxedGuidePointMapSeed);
    auto relaxedGuideReference =
        relaxedGuideFusionSurfaceMap.buildReference(guideFrameReferenceRequest);
    assert(relaxedGuideReference);
    assert(relaxedGuideReference.value.reference.source ==
           ReferenceSource::ProjectiveMapAssociation);
    assert(relaxedGuideFusionSurfaceMap.referenceSummary().guideFrameReferenceCount == 1);
    assert(relaxedGuideFusionSurfaceMap.referenceSummary().guideFrameFusionRiskRejectCount == 0);

    TestOrderedSurfaceFrame partialGuideCurrentFrame;
    buildShiftedLkSurfaceFrame(partialGuideCurrentFrame,
                               306,
                               12,
                               6,
                               0,
                               Eigen::Vector3f::Zero());
    for (std::size_t pointIndex = 0;
         pointIndex < partialGuideCurrentFrame.validity.size();
         pointIndex += 2U) {
        const std::size_t pointBase = pointIndex * 3U;
        partialGuideCurrentFrame.positions[pointBase + 2U] += 50.0F;
    }
    ReferenceQuality dominatingPointMapQuality;
    dominatingPointMapQuality.validCount = 4000;
    dominatingPointMapQuality.overlap = 1.0;
    FixedReferenceSurfaceMap dominatingGuidePointMap(
        SurfaceMapBackendKind::PointCloud,
        "DominatingGuidePointMap",
        ReferenceSource::ProjectiveMapAssociation,
        dominatingPointMapQuality);
    PointCloudSurfaceMap guidePointMapDominatedFusionMap;
    TrackingFusionReferenceOptions guidePointMapDominatedOptions =
        guideFrameReferenceOptions;
    guidePointMapDominatedOptions.useMeshPatchReferenceCandidate = false;
    guidePointMapDominatedOptions.useTsdfRaycastReferenceCandidate = false;
    guidePointMapDominatedOptions.useMapProjectiveReferenceCandidate = false;
    guidePointMapDominatedOptions.minGuideFrameReferenceValidCount = 1;
    guidePointMapDominatedOptions.minGuideFrameReferenceOverlap = 0.25;
    guidePointMapDominatedOptions.maxGuideFrameReferenceOverlapDropFromPointMap = 0.0;
    guidePointMapDominatedOptions.allowGuideFramePointMapRescue = false;
    TrackingFusionSurfaceMap guidePointMapDominatedSurfaceMap(
        dominatingGuidePointMap,
        guidePointMapDominatedFusionMap,
        meshReferenceEligibility,
        guidePointMapDominatedOptions);
    SurfaceMapReferenceRequest guidePointMapDominatedRequest =
        guideFrameReferenceRequest;
    guidePointMapDominatedRequest.frame = &partialGuideCurrentFrame.frame;
    auto guidePointMapDominatedReference =
        guidePointMapDominatedSurfaceMap.buildReference(
            guidePointMapDominatedRequest);
    assert(guidePointMapDominatedReference);
    const auto& guidePointMapDominatedDiagnostic =
        guidePointMapDominatedSurfaceMap.referenceFrameDiagnostics().back();
    assert(guidePointMapDominatedDiagnostic.guideDecision ==
           TrackingFusionReferenceDecision::PointMapBetter);
    assert(guidePointMapDominatedDiagnostic.selectedCandidate ==
           TrackingFusionReferenceCandidate::PointMap);

    FixedReferenceSurfaceMap rescuedGuidePointMap(
        SurfaceMapBackendKind::PointCloud,
        "RescuedGuidePointMap",
        ReferenceSource::ProjectiveMapAssociation,
        dominatingPointMapQuality);
    PointCloudSurfaceMap guidePointMapRescueFusionMap;
    TrackingFusionReferenceOptions guidePointMapRescueOptions =
        guidePointMapDominatedOptions;
    guidePointMapRescueOptions.allowGuideFramePointMapRescue = true;
    TrackingFusionSurfaceMap guidePointMapRescueSurfaceMap(
        rescuedGuidePointMap,
        guidePointMapRescueFusionMap,
        meshReferenceEligibility,
        guidePointMapRescueOptions);
    auto guidePointMapRescueReference =
        guidePointMapRescueSurfaceMap.buildReference(
            guidePointMapDominatedRequest);
    assert(guidePointMapRescueReference);
    const auto& guidePointMapRescueDiagnostic =
        guidePointMapRescueSurfaceMap.referenceFrameDiagnostics().back();
    assert(guidePointMapRescueDiagnostic.guideDecision ==
           TrackingFusionReferenceDecision::Adopted);
    assert(guidePointMapRescueDiagnostic.selectedCandidate ==
           TrackingFusionReferenceCandidate::GuideFrame);
    assert(guidePointMapRescueSurfaceMap.referenceSummary()
               .guideFramePointMapRescueCount == 1);
    assert(guidePointMapRescueSurfaceMap.referenceSummary()
               .guideFramePointMapBetterRejectCount == 0);

    PointCloudSurfaceMap tsdfRaycastPointMap;
    PointCloudSurfaceMap tsdfRaycastFusionMap;
    TrackingFusionReferenceOptions tsdfRaycastOptions;
    tsdfRaycastOptions.useMeshPatchReferenceCandidate = false;
    tsdfRaycastOptions.useGuideFrameReferenceCandidate = false;
    tsdfRaycastOptions.useMapProjectiveReferenceCandidate = false;
    tsdfRaycastOptions.selectTsdfRaycastReference = true;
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

    ReferenceQuality pointMapQuality;
    pointMapQuality.validCount = 64;
    pointMapQuality.overlap = 0.99;
    ReferenceQuality rawTsdfQuality;
    rawTsdfQuality.validCount = 4;
    rawTsdfQuality.sourceValidCount = 3000;
    rawTsdfQuality.overlap = 0.70;
    FixedReferenceSurfaceMap fixedPointMap(SurfaceMapBackendKind::PointCloud,
                                           "FixedPointMap",
                                           ReferenceSource::ProjectiveMapAssociation,
                                           pointMapQuality);
    FixedReferenceSurfaceMap fixedTsdfMap(SurfaceMapBackendKind::LegacyOctreeTsdf,
                                          "FixedTsdfMap",
                                          ReferenceSource::TsdfRaycast,
                                          rawTsdfQuality);
    TrackingFusionReferenceOptions tsdfRawGateOptions;
    tsdfRawGateOptions.useMeshPatchReferenceCandidate = false;
    tsdfRawGateOptions.useGuideFrameReferenceCandidate = false;
    tsdfRawGateOptions.useMapProjectiveReferenceCandidate = false;
    tsdfRawGateOptions.selectTsdfRaycastReference = false;
    tsdfRawGateOptions.minTsdfRaycastReferenceValidCount = 3000;
    tsdfRawGateOptions.minTsdfRaycastReferenceOverlap = 0.45;
    tsdfRawGateOptions.maxTsdfRaycastReferenceOverlapDropFromPointMap = -1.0;
    TrackingFusionSurfaceMap tsdfRawGateFusionSurfaceMap(
        fixedPointMap,
        fixedTsdfMap,
        meshReferenceEligibility,
        tsdfRawGateOptions);
    SurfaceMapReferenceRequest tsdfRawGateRequest = tsdfRaycastRequest;
    tsdfRawGateRequest.frameId = 305;
    auto tsdfRawGateReference =
        tsdfRawGateFusionSurfaceMap.buildReference(tsdfRawGateRequest);
    assert(tsdfRawGateReference);
    const auto& tsdfRawGateDiagnostic =
        tsdfRawGateFusionSurfaceMap.referenceFrameDiagnostics().back();
    assert(tsdfRawGateDiagnostic.tsdfRaycastValidCount == 4);
    assert(tsdfRawGateDiagnostic.tsdfRaycastSourceValidCount == 3000);
    assert(tsdfRawGateDiagnostic.tsdfRaycastDecision ==
           TrackingFusionReferenceDecision::PointMapBetter);
    assert(tsdfRawGateDiagnostic.selectedCandidate ==
           TrackingFusionReferenceCandidate::PointMap);
    assert(tsdfRawGateFusionSurfaceMap.referenceSummary()
               .tsdfRaycastPointMapBetterRejectCount == 1);
    assert(tsdfRawGateFusionSurfaceMap.referenceSummary()
               .lastTsdfRaycastReferenceValidCount == 4);
    assert(tsdfRawGateFusionSurfaceMap.referenceSummary()
               .lastTsdfRaycastReferenceSourceValidCount == 3000);

    TrackingFusionReferenceOptions tsdfPointMapCompareOptions =
        tsdfRawGateOptions;
    tsdfPointMapCompareOptions.maxTsdfRaycastReferenceOverlapDropFromPointMap =
        0.10;
    TrackingFusionSurfaceMap tsdfPointMapCompareFusionSurfaceMap(
        fixedPointMap,
        fixedTsdfMap,
        meshReferenceEligibility,
        tsdfPointMapCompareOptions);
    auto tsdfPointMapCompareReference =
        tsdfPointMapCompareFusionSurfaceMap.buildReference(tsdfRawGateRequest);
    assert(tsdfPointMapCompareReference);
    const auto& tsdfPointMapCompareDiagnostic =
        tsdfPointMapCompareFusionSurfaceMap.referenceFrameDiagnostics().back();
    assert(tsdfPointMapCompareDiagnostic.tsdfRaycastSourceValidCount == 3000);
    assert(tsdfPointMapCompareDiagnostic.tsdfRaycastDecision ==
           TrackingFusionReferenceDecision::PointMapBetter);
    assert(tsdfPointMapCompareDiagnostic.selectedCandidate ==
           TrackingFusionReferenceCandidate::PointMap);

    TrackingFusionReferenceOptions explicitTsdfPointMapBetterRescueOptions =
        tsdfPointMapCompareOptions;
    explicitTsdfPointMapBetterRescueOptions.allowTsdfRaycastReferenceRescue =
        true;
    TrackingFusionSurfaceMap explicitTsdfPointMapBetterRescueSurfaceMap(
        fixedPointMap,
        fixedTsdfMap,
        meshReferenceEligibility,
        explicitTsdfPointMapBetterRescueOptions);
    SurfaceMapReferenceRequest explicitTsdfPointMapBetterRequest =
        tsdfRawGateRequest;
    explicitTsdfPointMapBetterRequest.referenceSource =
        ReferenceSource::TsdfRaycast;
    explicitTsdfPointMapBetterRequest.allowReferenceRescue = true;
    auto explicitTsdfPointMapBetterReference =
        explicitTsdfPointMapBetterRescueSurfaceMap.buildReference(
            explicitTsdfPointMapBetterRequest);
    assert(explicitTsdfPointMapBetterReference);
    assert(explicitTsdfPointMapBetterReference.value.reference.source ==
           ReferenceSource::TsdfRaycast);
    assert(explicitTsdfPointMapBetterReference.value.reference.provenance.selectionKind ==
           ReferenceSelectionKind::Requested);
    const auto& explicitTsdfPointMapBetterDiagnostic =
        explicitTsdfPointMapBetterRescueSurfaceMap.referenceFrameDiagnostics().back();
    assert(explicitTsdfPointMapBetterDiagnostic.tsdfRaycastDecision ==
           TrackingFusionReferenceDecision::Adopted);
    assert(explicitTsdfPointMapBetterDiagnostic.selectedCandidate ==
           TrackingFusionReferenceCandidate::TsdfRaycast);
    assert(explicitTsdfPointMapBetterRescueSurfaceMap.referenceSummary()
               .tsdfRaycastPointMapBetterRejectCount == 0);
    assert(explicitTsdfPointMapBetterRescueSurfaceMap.referenceSummary()
               .tsdfRaycastReferenceCount == 1);

    ReferenceQuality strongPointMapQuality;
    strongPointMapQuality.validCount = 4000;
    strongPointMapQuality.overlap = 0.99;
    FixedReferenceSurfaceMap fixedStrongPointMap(
        SurfaceMapBackendKind::PointCloud,
        "FixedStrongPointMap",
        ReferenceSource::ProjectiveMapAssociation,
        strongPointMapQuality);
    TrackingFusionSurfaceMap tsdfStrongPointMapCompareFusionSurfaceMap(
        fixedStrongPointMap,
        fixedTsdfMap,
        meshReferenceEligibility,
        tsdfPointMapCompareOptions);
    auto tsdfStrongPointMapCompareReference =
        tsdfStrongPointMapCompareFusionSurfaceMap.buildReference(tsdfRawGateRequest);
    assert(tsdfStrongPointMapCompareReference);
    const auto& tsdfStrongPointMapCompareDiagnostic =
        tsdfStrongPointMapCompareFusionSurfaceMap.referenceFrameDiagnostics().back();
    assert(tsdfStrongPointMapCompareDiagnostic.tsdfRaycastDecision ==
           TrackingFusionReferenceDecision::PointMapBetter);
    assert(tsdfStrongPointMapCompareDiagnostic.selectedCandidate ==
           TrackingFusionReferenceCandidate::PointMap);

    ReferenceQuality lowSourceTsdfQuality = rawTsdfQuality;
    lowSourceTsdfQuality.sourceValidCount = 1000;
    FixedReferenceSurfaceMap fixedLowSourceTsdfMap(
        SurfaceMapBackendKind::LegacyOctreeTsdf,
        "FixedLowSourceTsdfMap",
        ReferenceSource::TsdfRaycast,
        lowSourceTsdfQuality);
    TrackingFusionSurfaceMap tsdfLowSourceFusionSurfaceMap(
        fixedPointMap,
        fixedLowSourceTsdfMap,
        meshReferenceEligibility,
        tsdfRawGateOptions);
    auto tsdfLowSourceReference =
        tsdfLowSourceFusionSurfaceMap.buildReference(tsdfRawGateRequest);
    assert(tsdfLowSourceReference);
    const auto& tsdfLowSourceDiagnostic =
        tsdfLowSourceFusionSurfaceMap.referenceFrameDiagnostics().back();
    assert(tsdfLowSourceDiagnostic.tsdfRaycastDecision ==
           TrackingFusionReferenceDecision::LowSourceSupport);
    assert(tsdfLowSourceDiagnostic.selectedCandidate ==
           TrackingFusionReferenceCandidate::PointMap);
    assert(tsdfLowSourceFusionSurfaceMap.referenceSummary()
               .tsdfRaycastLowSourceRejectCount == 1);

    ReferenceQuality weakPointMapQuality;
    weakPointMapQuality.validCount = 8;
    weakPointMapQuality.overlap = 0.10;
    FixedReferenceSurfaceMap fixedWeakPointMap(
        SurfaceMapBackendKind::PointCloud,
        "FixedWeakPointMap",
        ReferenceSource::ProjectiveMapAssociation,
        weakPointMapQuality);
    TrackingFusionReferenceOptions tsdfExplicitSelectionOptions =
        tsdfRawGateOptions;
    tsdfExplicitSelectionOptions.maxTsdfRaycastReferenceOverlapDropFromPointMap =
        1.0;
    TrackingFusionSurfaceMap tsdfDefaultNoRescueFusionSurfaceMap(
        fixedWeakPointMap,
        fixedTsdfMap,
        meshReferenceEligibility,
        tsdfExplicitSelectionOptions);
    auto tsdfDefaultNoRescueReference =
        tsdfDefaultNoRescueFusionSurfaceMap.buildReference(tsdfRawGateRequest);
    assert(tsdfDefaultNoRescueReference);
    const auto& tsdfDefaultNoRescueDiagnostic =
        tsdfDefaultNoRescueFusionSurfaceMap.referenceFrameDiagnostics().back();
    assert(tsdfDefaultNoRescueDiagnostic.tsdfRaycastDecision ==
           TrackingFusionReferenceDecision::DiagnosticOnly);
    assert(tsdfDefaultNoRescueDiagnostic.selectedCandidate ==
           TrackingFusionReferenceCandidate::PointMap);
    assert(tsdfDefaultNoRescueFusionSurfaceMap.referenceSummary()
               .tsdfRaycastDiagnosticOnlyCount == 1);
    assert(tsdfDefaultNoRescueFusionSurfaceMap.referenceSummary()
               .tsdfRaycastReferenceCount == 0);

    TrackingFusionReferenceOptions tsdfOptInRescueOptions =
        tsdfExplicitSelectionOptions;
    tsdfOptInRescueOptions.allowTsdfRaycastReferenceRescue = true;
    TrackingFusionSurfaceMap tsdfOptInRescueFusionSurfaceMap(
        fixedWeakPointMap,
        fixedTsdfMap,
        meshReferenceEligibility,
        tsdfOptInRescueOptions);
    auto tsdfOptInRescueReference =
        tsdfOptInRescueFusionSurfaceMap.buildReference(tsdfRawGateRequest);
    assert(tsdfOptInRescueReference);
    assert(tsdfOptInRescueReference.value.reference.source ==
           ReferenceSource::TsdfRaycast);
    const auto& tsdfOptInRescueDiagnostic =
        tsdfOptInRescueFusionSurfaceMap.referenceFrameDiagnostics().back();
    assert(tsdfOptInRescueDiagnostic.tsdfRaycastDecision ==
           TrackingFusionReferenceDecision::Adopted);
    assert(tsdfOptInRescueDiagnostic.selectedCandidate ==
           TrackingFusionReferenceCandidate::TsdfRaycast);
    assert(tsdfOptInRescueFusionSurfaceMap.referenceSummary()
               .tsdfRaycastReferenceCount == 1);

    ReferenceQuality weakOverlapTsdfQuality;
    weakOverlapTsdfQuality.validCount = 1207;
    weakOverlapTsdfQuality.sourceValidCount = 4367;
    weakOverlapTsdfQuality.overlap = 0.375;
    ReferenceQuality weakOverlapPointMapQuality;
    weakOverlapPointMapQuality.validCount = 1191;
    weakOverlapPointMapQuality.overlap = 0.370;
    FixedReferenceSurfaceMap fixedWeakOverlapPointMap(
        SurfaceMapBackendKind::PointCloud,
        "FixedWeakOverlapPointMap",
        ReferenceSource::ProjectiveMapAssociation,
        weakOverlapPointMapQuality);
    FixedReferenceSurfaceMap fixedWeakOverlapTsdfMap(
        SurfaceMapBackendKind::LegacyOctreeTsdf,
        "FixedWeakOverlapTsdfMap",
        ReferenceSource::TsdfRaycast,
        weakOverlapTsdfQuality);
    TrackingFusionReferenceOptions weakPointMapTsdfRescueOptions =
        tsdfRawGateOptions;
    weakPointMapTsdfRescueOptions.allowTsdfRaycastReferenceRescue = true;
    weakPointMapTsdfRescueOptions.minTsdfRaycastReferenceOverlap = 0.45;
    weakPointMapTsdfRescueOptions.minTsdfRaycastWeakPointMapRescueOverlap =
        0.30;
    weakPointMapTsdfRescueOptions.maxTsdfRaycastReferenceOverlapDropFromPointMap =
        0.20;
    TrackingFusionSurfaceMap weakPointMapTsdfRescueSurfaceMap(
        fixedWeakOverlapPointMap,
        fixedWeakOverlapTsdfMap,
        meshReferenceEligibility,
        weakPointMapTsdfRescueOptions);
    auto weakPointMapTsdfRescueReference =
        weakPointMapTsdfRescueSurfaceMap.buildReference(tsdfRawGateRequest);
    assert(weakPointMapTsdfRescueReference);
    assert(weakPointMapTsdfRescueReference.value.reference.source ==
           ReferenceSource::TsdfRaycast);
    const auto& weakPointMapTsdfRescueDiagnostic =
        weakPointMapTsdfRescueSurfaceMap.referenceFrameDiagnostics().back();
    assert(weakPointMapTsdfRescueDiagnostic.tsdfRaycastDecision ==
           TrackingFusionReferenceDecision::Adopted);
    assert(weakPointMapTsdfRescueDiagnostic.selectedCandidate ==
           TrackingFusionReferenceCandidate::TsdfRaycast);
    assert(weakPointMapTsdfRescueSurfaceMap.referenceSummary()
               .tsdfRaycastQualityRejectCount == 0);

    ReferenceQuality okPointMapQuality = weakOverlapPointMapQuality;
    okPointMapQuality.overlap = 0.460;
    FixedReferenceSurfaceMap fixedOkPointMap(
        SurfaceMapBackendKind::PointCloud,
        "FixedOkPointMap",
        ReferenceSource::ProjectiveMapAssociation,
        okPointMapQuality);
    TrackingFusionSurfaceMap okPointMapTsdfRescueSurfaceMap(
        fixedOkPointMap,
        fixedWeakOverlapTsdfMap,
        meshReferenceEligibility,
        weakPointMapTsdfRescueOptions);
    auto okPointMapTsdfRescueReference =
        okPointMapTsdfRescueSurfaceMap.buildReference(tsdfRawGateRequest);
    assert(okPointMapTsdfRescueReference);
    const auto& okPointMapTsdfRescueDiagnostic =
        okPointMapTsdfRescueSurfaceMap.referenceFrameDiagnostics().back();
    assert(okPointMapTsdfRescueDiagnostic.tsdfRaycastDecision ==
           TrackingFusionReferenceDecision::QualityRejected);
    assert(okPointMapTsdfRescueDiagnostic.selectedCandidate ==
           TrackingFusionReferenceCandidate::PointMap);

    ReferenceQuality clearlyBetterPointMapQuality = weakOverlapPointMapQuality;
    clearlyBetterPointMapQuality.overlap = 0.700;
    FixedReferenceSurfaceMap fixedClearlyBetterPointMap(
        SurfaceMapBackendKind::PointCloud,
        "FixedClearlyBetterPointMap",
        ReferenceSource::ProjectiveMapAssociation,
        clearlyBetterPointMapQuality);
    TrackingFusionSurfaceMap strongPointMapTsdfRescueSurfaceMap(
        fixedClearlyBetterPointMap,
        fixedWeakOverlapTsdfMap,
        meshReferenceEligibility,
        weakPointMapTsdfRescueOptions);
    auto strongPointMapTsdfRescueReference =
        strongPointMapTsdfRescueSurfaceMap.buildReference(tsdfRawGateRequest);
    assert(strongPointMapTsdfRescueReference);
    const auto& strongPointMapTsdfRescueDiagnostic =
        strongPointMapTsdfRescueSurfaceMap.referenceFrameDiagnostics().back();
    assert(strongPointMapTsdfRescueDiagnostic.tsdfRaycastDecision ==
           TrackingFusionReferenceDecision::QualityRejected);
    assert(strongPointMapTsdfRescueDiagnostic.selectedCandidate ==
           TrackingFusionReferenceCandidate::PointMap);

}

} // namespace aidite::slam::tracking_v3::tests
