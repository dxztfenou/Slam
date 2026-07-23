#include "TrackingV3FusionCadenceContract.h"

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


} // namespace

void runTrackingV3FusionCadenceContract()
{
    SurfaceMapIntegrationRequest mapIntegrationRequest;
    mapIntegrationRequest.poseValid = true;
    mapIntegrationRequest.frameToMapPose = Eigen::Matrix4f::Identity();

    CountingSurfaceMap cadenceReferenceMap;
    CountingSurfaceMap cadenceLegacyFusionMap;
    cadenceLegacyFusionMap.backendKindValue =
        SurfaceMapBackendKind::LegacyOctreeTsdf;
    FusionEligibilityOptions cadenceOptions;
    cadenceOptions.minValidPointCount = 1U;
    cadenceOptions.minOverlap = 0.20;
    cadenceOptions.minCorrespondenceCount = 2;
    cadenceOptions.routineFusionFrameStride = 2;
    TrackingFusionSurfaceMap cadenceFusionMap(cadenceReferenceMap,
                                              cadenceLegacyFusionMap,
                                              cadenceOptions);
    TestOrderedSurfaceFrame cadenceFrame0;
    TestOrderedSurfaceFrame cadenceFrame1;
    TestOrderedSurfaceFrame cadenceFrame2;
    buildShiftedLkSurfaceFrame(cadenceFrame0,
                               200,
                               12,
                               6,
                               0,
                               Eigen::Vector3f::Zero());
    buildShiftedLkSurfaceFrame(cadenceFrame1,
                               201,
                               12,
                               6,
                               0,
                               Eigen::Vector3f::Zero());
    buildShiftedLkSurfaceFrame(cadenceFrame2,
                               202,
                               12,
                               6,
                               0,
                               Eigen::Vector3f::Zero());
    SurfaceMapIntegrationRequest cadenceRequest = mapIntegrationRequest;
    cadenceRequest.frame = &cadenceFrame0.frame;
    cadenceRequest.frameToMapPose = Eigen::Matrix4f::Identity();
    cadenceRequest.poseValid = true;
    cadenceRequest.frameValidPointCount = 100U;
    cadenceRequest.frameTotalPointCount = 100U;
    cadenceRequest.frameValidRatio = 1.0;
    cadenceRequest.bootstrapFrame = true;
    cadenceRequest.alignmentStable = true;
    cadenceRequest.alignmentOverlap = 0.80;
    cadenceRequest.alignmentCorrespondenceCount = 4;
    cadenceRequest.alignmentIterationCount = 3;
    cadenceRequest.alignmentResidual = 0.1;
    auto cadenceBootstrap = cadenceFusionMap.integrate(cadenceRequest);
    assert(cadenceBootstrap);
    assert(cadenceReferenceMap.integrateCount == 1);
    assert(cadenceLegacyFusionMap.integrateCount == 1);
    cadenceRequest.frame = &cadenceFrame1.frame;
    cadenceRequest.bootstrapFrame = false;
    cadenceRequest.frameToMapPose(0, 3) = 0.1F;
    auto cadenceSkipped = cadenceFusionMap.integrate(cadenceRequest);
    assert(cadenceSkipped);
    assert(!cadenceSkipped.value.integrated);
    assert(cadenceReferenceMap.integrateCount == 2);
    assert(cadenceLegacyFusionMap.integrateCount == 1);
    assert(cadenceFusionMap.fusionEligibilitySummary().routineFusionCadenceCount == 1);
    assert(cadenceFusionMap.referenceSummary()
               .skippedFusionGuideUpdateRoutineCadenceCount == 1);
    cadenceRequest.frame = &cadenceFrame2.frame;
    cadenceRequest.frameToMapPose(0, 3) = 0.2F;
    cadenceRequest.alignmentOverlap = 0.01;
    auto lowOverlapSkipped = cadenceFusionMap.integrate(cadenceRequest);
    assert(lowOverlapSkipped);
    assert(!lowOverlapSkipped.value.integrated);
    assert(cadenceReferenceMap.integrateCount == 3);
    assert(cadenceLegacyFusionMap.integrateCount == 2);
    assert(cadenceLegacyFusionMap.integrationModes.back() ==
           SurfaceMapIntegrationMode::ReferenceOnlyProvisional);
    assert(cadenceFusionMap.fusionEligibilitySummary().lowOverlapCount == 1);
    assert(cadenceFusionMap.referenceSummary().skippedFusionGuideUpdateCount == 1);

    CountingSurfaceMap trackingTsdfReferenceMap;
    CountingSurfaceMap trackingTsdfFinalFusionMap;
    CountingSurfaceMap trackingTsdfMap;
    trackingTsdfFinalFusionMap.backendKindValue =
        SurfaceMapBackendKind::LegacyOctreeTsdf;
    trackingTsdfMap.backendKindValue = SurfaceMapBackendKind::LegacyOctreeTsdf;
    TrackingFusionReferenceOptions trackingTsdfOptions;
    trackingTsdfOptions.useDedicatedTrackingReferenceTsdfMap = true;
    trackingTsdfOptions.useMeshPatchReferenceCandidate = false;
    trackingTsdfOptions.useMapProjectiveReferenceCandidate = false;
    trackingTsdfOptions.useGuideFrameReferenceCandidate = false;
    trackingTsdfOptions.useTsdfRaycastReferenceCandidate = true;
    trackingTsdfOptions.selectTsdfRaycastReference = true;
    trackingTsdfOptions.minTsdfRaycastReferenceValidCount = 1;
    trackingTsdfOptions.minTsdfRaycastReferenceOverlap = 0.10;
    TrackingFusionSurfaceMap trackingTsdfSurfaceMap(
        trackingTsdfReferenceMap,
        trackingTsdfFinalFusionMap,
        trackingTsdfMap,
        cadenceOptions,
        trackingTsdfOptions);
    SurfaceMapIntegrationRequest trackingTsdfRequest = cadenceRequest;
    trackingTsdfRequest.frame = &cadenceFrame0.frame;
    trackingTsdfRequest.bootstrapFrame = true;
    trackingTsdfRequest.alignmentOverlap = 0.80;
    auto trackingTsdfBootstrap =
        trackingTsdfSurfaceMap.integrate(trackingTsdfRequest);
    assert(trackingTsdfBootstrap);
    assert(trackingTsdfFinalFusionMap.integrateCount == 1);
    assert(trackingTsdfMap.integrateCount == 1);
    trackingTsdfRequest.frame = &cadenceFrame1.frame;
    trackingTsdfRequest.bootstrapFrame = false;
    trackingTsdfRequest.frameToMapPose(0, 3) = 0.1F;
    auto trackingTsdfSkipped =
        trackingTsdfSurfaceMap.integrate(trackingTsdfRequest);
    assert(trackingTsdfSkipped);
    assert(!trackingTsdfSkipped.value.integrated);
    assert(trackingTsdfFinalFusionMap.integrateCount == 1);
    assert(trackingTsdfMap.integrateCount == 2);
    assert(trackingTsdfSurfaceMap.referenceSummary()
               .trackingReferenceMapSupplementalIntegrateCount == 1);
    assert(trackingTsdfSurfaceMap.referenceSummary()
               .skippedFusionGuideUpdateRoutineCadenceCount == 0);
    SurfaceMapReferenceRequest trackingTsdfReferenceRequest;
    trackingTsdfReferenceRequest.frameId = 211;
    trackingTsdfReferenceRequest.frame = &cadenceFrame2.frame;
    trackingTsdfReferenceRequest.predictedPose = Eigen::Matrix4f::Identity();
    trackingTsdfReferenceRequest.predictedPoseValid = true;
    trackingTsdfReferenceRequest.lastAcceptedPose = Eigen::Matrix4f::Identity();
    trackingTsdfReferenceRequest.lastAcceptedPoseValid = true;
    trackingTsdfReferenceRequest.lastAcceptedFrame = &cadenceFrame1.frame;
    trackingTsdfReferenceRequest.referenceSource = ReferenceSource::TsdfRaycast;
    auto trackingTsdfReferenceBeforeBootstrap =
        trackingTsdfSurfaceMap.buildReference(trackingTsdfReferenceRequest);
    assert(trackingTsdfReferenceBeforeBootstrap);
    assert(trackingTsdfReferenceBeforeBootstrap.value.reference.source ==
           ReferenceSource::TsdfRaycast);
    assert(trackingTsdfMap.buildReferenceCount == 0);
    assert(trackingTsdfFinalFusionMap.buildReferenceCount == 1);
    for (int bootstrapFrame = trackingTsdfMap.integrateCount;
         bootstrapFrame < 16;
         ++bootstrapFrame) {
        trackingTsdfRequest.frameToMapPose(0, 3) += 0.1F;
        auto trackingTsdfBootstrapFill =
            trackingTsdfSurfaceMap.integrate(trackingTsdfRequest);
        assert(trackingTsdfBootstrapFill);
        assert(!trackingTsdfBootstrapFill.value.integrated);
    }
    assert(trackingTsdfFinalFusionMap.integrateCount == 1);
    assert(trackingTsdfMap.integrateCount == 16);
    assert(trackingTsdfSurfaceMap.referenceSummary()
               .trackingReferenceMapSupplementalIntegrateCount == 15);
    trackingTsdfRequest.frameToMapPose(0, 3) += 0.1F;
    auto trackingTsdfCadenceAfterReady =
        trackingTsdfSurfaceMap.integrate(trackingTsdfRequest);
    assert(trackingTsdfCadenceAfterReady);
    assert(!trackingTsdfCadenceAfterReady.value.integrated);
    assert(trackingTsdfFinalFusionMap.integrateCount == 1);
    assert(trackingTsdfMap.integrateCount == 17);
    assert(trackingTsdfSurfaceMap.referenceSummary()
               .trackingReferenceMapSupplementalIntegrateCount == 16);
    trackingTsdfRequest.frame = &cadenceFrame2.frame;
    trackingTsdfRequest.referenceSource = ReferenceSource::TsdfRaycast;
    trackingTsdfRequest.alignmentOverlap = 0.05;
    trackingTsdfRequest.frameToMapPose(0, 3) += 0.1F;
    auto trackingTsdfLowOverlapAfterReady =
        trackingTsdfSurfaceMap.integrate(trackingTsdfRequest);
    assert(trackingTsdfLowOverlapAfterReady);
    assert(!trackingTsdfLowOverlapAfterReady.value.integrated);
    assert(trackingTsdfFinalFusionMap.integrateCount == 1);
    assert(trackingTsdfMap.integrateCount == 18);
    assert(trackingTsdfSurfaceMap.fusionEligibilitySummary()
               .lowOverlapCount == 1);
    assert(trackingTsdfSurfaceMap.referenceSummary()
               .trackingReferenceMapSupplementalIntegrateCount == 17);
    auto trackingTsdfReference =
        trackingTsdfSurfaceMap.buildReference(trackingTsdfReferenceRequest);
    assert(trackingTsdfReference);
    assert(trackingTsdfReference.value.reference.source ==
           ReferenceSource::TsdfRaycast);
    assert(trackingTsdfMap.buildReferenceCount == 1);
    assert(trackingTsdfFinalFusionMap.buildReferenceCount == 1);

    CountingSurfaceMap deferredFinalReferenceMap;
    CountingSurfaceMap deferredFinalFusionMap;
    CountingSurfaceMap deferredTrackingReferenceMap;
    deferredFinalFusionMap.backendKindValue =
        SurfaceMapBackendKind::LegacyOctreeTsdf;
    deferredTrackingReferenceMap.backendKindValue =
        SurfaceMapBackendKind::LegacyOctreeTsdf;
    TrackingFusionReferenceOptions deferredFinalOptions = trackingTsdfOptions;
    deferredFinalOptions.deferFinalFusionVolumeAfterTrackingReferenceReady = true;
    TrackingFusionSurfaceMap deferredFinalSurfaceMap(
        deferredFinalReferenceMap,
        deferredFinalFusionMap,
        deferredTrackingReferenceMap,
        cadenceOptions,
        deferredFinalOptions);
    SurfaceMapIntegrationRequest deferredFinalRequest = trackingTsdfRequest;
    deferredFinalRequest.frame = &cadenceFrame0.frame;
    deferredFinalRequest.frameToMapPose = Eigen::Matrix4f::Identity();
    deferredFinalRequest.bootstrapFrame = true;
    deferredFinalRequest.alignmentOverlap = 0.80;
    auto deferredFinalBootstrap =
        deferredFinalSurfaceMap.integrate(deferredFinalRequest);
    assert(deferredFinalBootstrap);
    assert(deferredFinalFusionMap.integrateCount == 1);
    assert(deferredTrackingReferenceMap.integrateCount == 1);
    deferredFinalRequest.frame = &cadenceFrame1.frame;
    for (int bootstrapFrame = deferredTrackingReferenceMap.integrateCount;
         bootstrapFrame < 16;
         ++bootstrapFrame) {
        deferredFinalRequest.bootstrapFrame = false;
        deferredFinalRequest.frameToMapPose(0, 3) += 0.1F;
        auto deferredBootstrapFill =
            deferredFinalSurfaceMap.integrate(deferredFinalRequest);
        assert(deferredBootstrapFill);
    }
    assert(deferredFinalFusionMap.integrateCount == 1);
    assert(deferredTrackingReferenceMap.integrateCount == 16);
    deferredFinalRequest.frame = &cadenceFrame2.frame;
    deferredFinalRequest.frameToMapPose(0, 3) += 0.1F;
    deferredFinalRequest.alignmentOverlap = 0.80;
    auto deferredFinalQueued =
        deferredFinalSurfaceMap.integrate(deferredFinalRequest);
    assert(deferredFinalQueued);
    assert(deferredFinalQueued.value.integrated);
    assert(deferredFinalFusionMap.integrateCount == 2);
    assert(deferredFinalFusionMap.integrationModes.back() ==
           SurfaceMapIntegrationMode::ReferenceOnlyProvisional);
    assert(deferredTrackingReferenceMap.integrateCount == 17);
    assert(deferredFinalSurfaceMap.referenceSummary()
               .deferredFinalFusionVolumeQueuedCount == 1);
    assert(deferredFinalSurfaceMap.referenceSummary()
               .deferredFinalFusionVolumePendingCount == 1);
    SurfaceMapReferenceRequest deferredFinalReferenceRequest;
    deferredFinalReferenceRequest.frameId = cadenceFrame2.frame.frameId();
    auto deferredFinalReference =
        deferredFinalSurfaceMap.buildReference(deferredFinalReferenceRequest);
    assert(deferredFinalReference);
    assert(deferredFinalFusionMap.integrateCount == 3);
    assert(deferredFinalFusionMap.integrationModes.back() ==
           SurfaceMapIntegrationMode::Full);
    assert(deferredFinalFusionMap.extractMeshCount == 1);
    assert(deferredFinalSurfaceMap.referenceSummary()
               .deferredFinalFusionVolumePendingCount == 0);
    assert(deferredFinalSurfaceMap.referenceSummary()
               .deferredFinalFusionVolumeFlushedCount == 1);
    auto deferredFinalMesh = deferredFinalSurfaceMap.extractMesh();
    assert(deferredFinalMesh);
    assert(deferredFinalFusionMap.integrateCount == 3);
    assert(deferredFinalFusionMap.extractMeshCount == 2);
    assert(deferredFinalSurfaceMap.referenceSummary()
               .deferredFinalFusionVolumeFlushedCount == 1);
    assert(deferredFinalSurfaceMap.referenceSummary()
               .deferredFinalFusionVolumePendingCount == 0);

    CountingSurfaceMap cleanMeshReferenceMap;
    CountingSurfaceMap cleanMeshFinalFusionMap;
    CountingSurfaceMap cleanMeshTrackingReferenceMap;
    cleanMeshFinalFusionMap.backendKindValue =
        SurfaceMapBackendKind::LegacyOctreeTsdf;
    cleanMeshTrackingReferenceMap.backendKindValue =
        SurfaceMapBackendKind::LegacyOctreeTsdf;
    TrackingFusionSurfaceMap cleanMeshSurfaceMap(
        cleanMeshReferenceMap,
        cleanMeshFinalFusionMap,
        cleanMeshTrackingReferenceMap,
        cadenceOptions,
        deferredFinalOptions);
    SurfaceMapIntegrationRequest cleanMeshRequest = deferredFinalRequest;
    cleanMeshRequest.frame = &cadenceFrame0.frame;
    cleanMeshRequest.frameToMapPose = Eigen::Matrix4f::Identity();
    cleanMeshRequest.bootstrapFrame = true;
    auto cleanMeshBootstrap = cleanMeshSurfaceMap.integrate(cleanMeshRequest);
    assert(cleanMeshBootstrap);
    cleanMeshRequest.frame = &cadenceFrame1.frame;
    for (int bootstrapFrame = cleanMeshTrackingReferenceMap.integrateCount;
         bootstrapFrame < 16;
         ++bootstrapFrame) {
        cleanMeshRequest.bootstrapFrame = false;
        cleanMeshRequest.frameToMapPose(0, 3) += 0.1F;
        auto cleanMeshBootstrapFill =
            cleanMeshSurfaceMap.integrate(cleanMeshRequest);
        assert(cleanMeshBootstrapFill);
    }
    cleanMeshRequest.frame = &cadenceFrame2.frame;
    cleanMeshRequest.frameToMapPose(0, 3) += 0.1F;
    auto cleanMeshQueued = cleanMeshSurfaceMap.integrate(cleanMeshRequest);
    assert(cleanMeshQueued);
    assert(cleanMeshSurfaceMap.referenceSummary()
               .deferredFinalFusionVolumePendingCount == 1);
    auto cleanMeshExtract = cleanMeshSurfaceMap.extractMesh();
    assert(cleanMeshExtract);
    assert(cleanMeshFinalFusionMap.integrateCount == 3);
    assert(cleanMeshFinalFusionMap.extractMeshCount == 1);
    assert(cleanMeshSurfaceMap.referenceSummary()
               .deferredFinalFusionVolumePendingCount == 0);
    auto cleanMeshCachedReference =
        cleanMeshSurfaceMap.buildReference(deferredFinalReferenceRequest);
    assert(cleanMeshCachedReference);
    assert(cleanMeshFinalFusionMap.integrateCount == 3);
    assert(cleanMeshFinalFusionMap.extractMeshCount == 2);
    assert(cleanMeshSurfaceMap.referenceSummary()
               .deferredFinalFusionVolumePendingCount == 0);
    cleanMeshRequest.frameToMapPose(0, 3) += 0.1F;
    auto cleanMeshSecondQueued = cleanMeshSurfaceMap.integrate(cleanMeshRequest);
    assert(cleanMeshSecondQueued);
    assert(cleanMeshFinalFusionMap.integrateCount == 4);
    assert(cleanMeshFinalFusionMap.integrationModes.back() ==
           SurfaceMapIntegrationMode::ReferenceOnlyProvisional);
    assert(cleanMeshSurfaceMap.referenceSummary()
               .deferredFinalFusionVolumePendingCount == 1);
    SurfaceMapReferenceRequest cleanMeshTsdfReferenceRequest =
        deferredFinalReferenceRequest;
    cleanMeshTsdfReferenceRequest.referenceSource = ReferenceSource::TsdfRaycast;
    auto cleanMeshReference =
        cleanMeshSurfaceMap.buildReference(cleanMeshTsdfReferenceRequest);
    assert(cleanMeshReference);
    assert(cleanMeshFinalFusionMap.integrateCount == 4);
    assert(cleanMeshFinalFusionMap.extractMeshCount == 2);
    assert(cleanMeshSurfaceMap.referenceSummary()
               .deferredFinalFusionVolumePendingCount == 1);
    cleanMeshFinalFusionMap.failIntegration = true;
    auto cleanMeshFinalExtract = cleanMeshSurfaceMap.extractMesh();
    assert(!cleanMeshFinalExtract);
    assert(cleanMeshFinalExtract.code == TrackingStatusCode::ComputeFailed);
    assert(cleanMeshFinalExtract.error.module == "TrackingFusionSurfaceMap");
    assert(cleanMeshFinalExtract.error.reason ==
           "deferred final-fusion volume integration failed");
    assert(cleanMeshFinalFusionMap.integrateCount == 5);
    assert(cleanMeshFinalFusionMap.extractMeshCount == 2);
    assert(cleanMeshSurfaceMap.referenceSummary()
               .deferredFinalFusionVolumeFailedCount == 1);
    assert(cleanMeshSurfaceMap.referenceSummary()
               .deferredFinalFusionVolumeFlushedCount == 1);
    assert(cleanMeshSurfaceMap.referenceSummary()
                .deferredFinalFusionVolumePendingCount == 0);

    CountingSurfaceMap asyncReferenceMap;
    CountingSurfaceMap asyncFinalFusionMap;
    CountingSurfaceMap asyncTrackingReferenceMap;
    asyncFinalFusionMap.backendKindValue =
        SurfaceMapBackendKind::LegacyOctreeTsdf;
    asyncTrackingReferenceMap.backendKindValue =
        SurfaceMapBackendKind::LegacyOctreeTsdf;
    TrackingFusionReferenceOptions asyncOptions = trackingTsdfOptions;
    asyncOptions.asyncFusionMapIntegration = true;
    TrackingFusionSurfaceMap asyncSurfaceMap(asyncReferenceMap,
                                             asyncFinalFusionMap,
                                             asyncTrackingReferenceMap,
                                             cadenceOptions,
                                             asyncOptions);
    SurfaceMapIntegrationRequest asyncRequest = deferredFinalRequest;
    asyncRequest.frame = &cadenceFrame0.frame;
    asyncRequest.frameToMapPose = Eigen::Matrix4f::Identity();
    asyncRequest.bootstrapFrame = true;
    asyncRequest.alignmentOverlap = 0.80;
    auto asyncBootstrap = asyncSurfaceMap.integrate(asyncRequest);
    assert(asyncBootstrap);
    asyncRequest.frame = &cadenceFrame1.frame;
    for (int bootstrapFrame = asyncTrackingReferenceMap.integrateCount;
         bootstrapFrame < 16;
         ++bootstrapFrame) {
        asyncRequest.bootstrapFrame = false;
        asyncRequest.frameToMapPose(0, 3) += 0.1F;
        auto asyncBootstrapFill = asyncSurfaceMap.integrate(asyncRequest);
        assert(asyncBootstrapFill);
    }
    assert(asyncFinalFusionMap.integrateCount == 1);
    assert(asyncTrackingReferenceMap.integrateCount == 16);
    asyncRequest.frame = &cadenceFrame2.frame;
    asyncRequest.frameToMapPose(0, 3) += 0.1F;
    asyncRequest.alignmentOverlap = 0.80;
    asyncFinalFusionMap.failIntegration = true;
    auto asyncQueued = asyncSurfaceMap.integrate(asyncRequest);
    assert(asyncQueued);
    assert(asyncSurfaceMap.referenceSummary().asyncFusionMapQueuedCount == 1);
    auto asyncFailedMesh = asyncSurfaceMap.extractMesh();
    assert(!asyncFailedMesh);
    assert(asyncFailedMesh.code == TrackingStatusCode::ComputeFailed);
    assert(asyncFailedMesh.error.module == "TrackingFusionSurfaceMap");
    assert(asyncFailedMesh.error.reason == "injected projection integration failure");
    assert(asyncSurfaceMap.referenceSummary().asyncFusionMapFailedCount == 1);
    assert(asyncFinalFusionMap.extractMeshCount == 0);

    CountingSurfaceMap deferredTrackingMeshReferenceMap;
    CountingSurfaceMap deferredTrackingMeshFinalFusionMap;
    CountingSurfaceMap deferredTrackingMeshTrackingReferenceMap;
    deferredTrackingMeshFinalFusionMap.backendKindValue =
        SurfaceMapBackendKind::LegacyOctreeTsdf;
    deferredTrackingMeshTrackingReferenceMap.backendKindValue =
        SurfaceMapBackendKind::LegacyOctreeTsdf;
    TrackingFusionReferenceOptions deferredTrackingMeshOptions =
        deferredFinalOptions;
    deferredTrackingMeshOptions.useTrackingReferenceMapForDeferredFinalMesh =
        true;
    TrackingFusionSurfaceMap deferredTrackingMeshSurfaceMap(
        deferredTrackingMeshReferenceMap,
        deferredTrackingMeshFinalFusionMap,
        deferredTrackingMeshTrackingReferenceMap,
        cadenceOptions,
        deferredTrackingMeshOptions);
    SurfaceMapIntegrationRequest deferredTrackingMeshRequest =
        deferredFinalRequest;
    deferredTrackingMeshRequest.frame = &cadenceFrame0.frame;
    deferredTrackingMeshRequest.frameToMapPose = Eigen::Matrix4f::Identity();
    deferredTrackingMeshRequest.bootstrapFrame = true;
    auto deferredTrackingMeshBootstrap =
        deferredTrackingMeshSurfaceMap.integrate(deferredTrackingMeshRequest);
    assert(deferredTrackingMeshBootstrap);
    deferredTrackingMeshRequest.frame = &cadenceFrame1.frame;
    for (int bootstrapFrame =
             deferredTrackingMeshTrackingReferenceMap.integrateCount;
         bootstrapFrame < 16;
         ++bootstrapFrame) {
        deferredTrackingMeshRequest.bootstrapFrame = false;
        deferredTrackingMeshRequest.frameToMapPose(0, 3) += 0.1F;
        auto deferredTrackingMeshBootstrapFill =
            deferredTrackingMeshSurfaceMap.integrate(
                deferredTrackingMeshRequest);
        assert(deferredTrackingMeshBootstrapFill);
    }
    deferredTrackingMeshRequest.frame = &cadenceFrame2.frame;
    deferredTrackingMeshRequest.frameToMapPose(0, 3) += 0.1F;
    auto deferredTrackingMeshQueued =
        deferredTrackingMeshSurfaceMap.integrate(deferredTrackingMeshRequest);
    assert(deferredTrackingMeshQueued);
    assert(deferredTrackingMeshSurfaceMap.referenceSummary()
               .deferredFinalFusionVolumePendingCount == 1);
    const int finalFusionIntegratesBeforeTrackingMesh =
        deferredTrackingMeshFinalFusionMap.integrateCount;
    auto deferredTrackingMeshExtract =
        deferredTrackingMeshSurfaceMap.extractMesh();
    assert(deferredTrackingMeshExtract);
    assert(deferredTrackingMeshFinalFusionMap.integrateCount ==
           finalFusionIntegratesBeforeTrackingMesh);
    assert(deferredTrackingMeshFinalFusionMap.extractMeshCount == 0);
    assert(deferredTrackingMeshTrackingReferenceMap.extractMeshCount == 1);
    assert(deferredTrackingMeshSurfaceMap.referenceSummary()
               .deferredFinalFusionVolumeFlushedCount == 0);
    assert(deferredTrackingMeshSurfaceMap.referenceSummary()
               .deferredFinalFusionVolumePendingCount == 0);
    assert(deferredTrackingMeshSurfaceMap.referenceSummary()
               .deferredFinalFusionVolumeDiscardedForTrackingReferenceMeshCount ==
           1);

    CountingSurfaceMap lowOverlapTrackingReferenceMap;
    CountingSurfaceMap lowOverlapTrackingFinalFusionMap;
    CountingSurfaceMap lowOverlapTrackingMap;
    lowOverlapTrackingFinalFusionMap.backendKindValue =
        SurfaceMapBackendKind::LegacyOctreeTsdf;
    lowOverlapTrackingMap.backendKindValue =
        SurfaceMapBackendKind::LegacyOctreeTsdf;
    TrackingFusionSurfaceMap lowOverlapTrackingSurfaceMap(
        lowOverlapTrackingReferenceMap,
        lowOverlapTrackingFinalFusionMap,
        lowOverlapTrackingMap,
        cadenceOptions,
        trackingTsdfOptions);
    SurfaceMapIntegrationRequest lowOverlapTrackingRequest =
        trackingTsdfRequest;
    lowOverlapTrackingRequest.frame = &cadenceFrame0.frame;
    lowOverlapTrackingRequest.frameToMapPose = Eigen::Matrix4f::Identity();
    lowOverlapTrackingRequest.bootstrapFrame = true;
    lowOverlapTrackingRequest.alignmentOverlap = 0.80;
    auto lowOverlapTrackingBootstrap =
        lowOverlapTrackingSurfaceMap.integrate(lowOverlapTrackingRequest);
    assert(lowOverlapTrackingBootstrap);
    assert(lowOverlapTrackingFinalFusionMap.integrateCount == 1);
    assert(lowOverlapTrackingMap.integrateCount == 1);
    lowOverlapTrackingRequest.frame = &cadenceFrame2.frame;
    lowOverlapTrackingRequest.bootstrapFrame = false;
    lowOverlapTrackingRequest.frameToMapPose(0, 3) = 0.2F;
    lowOverlapTrackingRequest.alignmentOverlap = 0.05;
    auto lowOverlapTrackingSkipped =
        lowOverlapTrackingSurfaceMap.integrate(lowOverlapTrackingRequest);
    assert(lowOverlapTrackingSkipped);
    assert(!lowOverlapTrackingSkipped.value.integrated);
    assert(lowOverlapTrackingFinalFusionMap.integrateCount == 1);
    assert(lowOverlapTrackingMap.integrateCount == 2);
    assert(lowOverlapTrackingSurfaceMap.fusionEligibilitySummary()
               .lowOverlapCount == 1);
    assert(lowOverlapTrackingSurfaceMap.referenceSummary()
               .trackingReferenceMapSupplementalIntegrateCount == 1);

    CountingSurfaceMap followReferenceMap;
    CountingSurfaceMap followLegacyFusionMap;
    followLegacyFusionMap.backendKindValue =
        SurfaceMapBackendKind::LegacyOctreeTsdf;
    TrackingFusionReferenceOptions followReferenceOptions;
    followReferenceOptions.pointMapUpdateFollowsFusionMap = true;
    TrackingFusionSurfaceMap followFusionMap(followReferenceMap,
                                             followLegacyFusionMap,
                                             cadenceOptions,
                                             followReferenceOptions);
    SurfaceMapIntegrationRequest followRequest = mapIntegrationRequest;
    followRequest.frame = &cadenceFrame0.frame;
    followRequest.frameToMapPose = Eigen::Matrix4f::Identity();
    followRequest.poseValid = true;
    followRequest.frameValidPointCount = 100U;
    followRequest.frameTotalPointCount = 100U;
    followRequest.frameValidRatio = 1.0;
    followRequest.bootstrapFrame = true;
    followRequest.alignmentStable = true;
    followRequest.alignmentOverlap = 0.80;
    followRequest.alignmentCorrespondenceCount = 4;
    followRequest.alignmentIterationCount = 3;
    followRequest.alignmentResidual = 0.1;
    auto followBootstrap = followFusionMap.integrate(followRequest);
    assert(followBootstrap);
    assert(followBootstrap.value.integrated);
    assert(followReferenceMap.integrateCount == 1);
    assert(followLegacyFusionMap.integrateCount == 1);
    assert(followFusionMap.referenceSummary()
               .skippedReferenceMapIntegrateCount == 0);
    followRequest.frame = &cadenceFrame1.frame;
    followRequest.bootstrapFrame = false;
    followRequest.frameToMapPose(0, 3) = 0.1F;
    auto followCadenceSkipped = followFusionMap.integrate(followRequest);
    assert(followCadenceSkipped);
    assert(!followCadenceSkipped.value.integrated);
    assert(followReferenceMap.integrateCount == 1);
    assert(followLegacyFusionMap.integrateCount == 1);
    assert(followFusionMap.referenceSummary()
               .skippedReferenceMapIntegrateCount == 1);
    followRequest.frame = &cadenceFrame2.frame;
    followRequest.frameToMapPose(0, 3) = 0.2F;
    auto followCadenceIntegrated = followFusionMap.integrate(followRequest);
    assert(followCadenceIntegrated);
    assert(followCadenceIntegrated.value.integrated);
    assert(followReferenceMap.integrateCount == 2);
    assert(followLegacyFusionMap.integrateCount == 2);
    assert(followFusionMap.referenceSummary()
               .skippedReferenceMapIntegrateCount == 1);

    CountingSurfaceMap insufficientReferenceMap;
    CountingSurfaceMap insufficientLegacyFusionMap;
    insufficientLegacyFusionMap.backendKindValue =
        SurfaceMapBackendKind::LegacyOctreeTsdf;
    FusionEligibilityOptions insufficientOptions = cadenceOptions;
    insufficientOptions.minValidPointCount = 100U;
    insufficientOptions.bypassFusionMapGateForInsufficientPoints = true;
    TrackingFusionSurfaceMap insufficientFusionMap(
        insufficientReferenceMap,
        insufficientLegacyFusionMap,
        insufficientOptions);
    SurfaceMapIntegrationRequest insufficientRequest = cadenceRequest;
    insufficientRequest.frame = &cadenceFrame0.frame;
    insufficientRequest.bootstrapFrame = true;
    insufficientRequest.frameValidPointCount = 100U;
    insufficientRequest.frameTotalPointCount = 100U;
    insufficientRequest.alignmentOverlap = 0.80;
    auto insufficientBootstrap =
        insufficientFusionMap.integrate(insufficientRequest);
    assert(insufficientBootstrap);
    assert(insufficientLegacyFusionMap.integrateCount == 1);
    assert(insufficientLegacyFusionMap.refreshReferenceGuideFlags.back());
    insufficientRequest.frame = &cadenceFrame2.frame;
    insufficientRequest.bootstrapFrame = false;
    insufficientRequest.frameValidPointCount = 1U;
    insufficientRequest.frameTotalPointCount = 100U;
    insufficientRequest.frameToMapPose(0, 3) = 0.2F;
    auto insufficientBypass =
        insufficientFusionMap.integrate(insufficientRequest);
    assert(insufficientBypass);
    assert(insufficientBypass.value.integrated);
    assert(insufficientReferenceMap.integrateCount == 2);
    assert(insufficientLegacyFusionMap.integrateCount == 2);
    assert(insufficientLegacyFusionMap.integrationModes.back() ==
           SurfaceMapIntegrationMode::Full);
    assert(!insufficientLegacyFusionMap.refreshReferenceGuideFlags.back());
    assert(insufficientFusionMap.fusionEligibilitySummary()
               .insufficientPointsCount == 1);
    assert(insufficientFusionMap.referenceSummary()
               .integratedGuideUpdateSkippedForInsufficientPointsCount == 1);

}

} // namespace aidite::slam::tracking_v3::tests
