#include "TrackingV3ProjectionContract.h"

#include "TrackingV3/Commit/AcceptedFrameMapProjections.h"
#include "TrackingV3/Commit/AcceptedFrameStore.h"
#include "TrackingV3/Map/LegacyOctreeTsdfBackend.h"
#include "TrackingV3/Map/PointCloudSurfaceMap.h"
#include "TrackingV3/Map/SurfaceMap.h"
#include "TrackingV3/Reference/TrackingReferenceOctreeWorker.h"
#include "TrackingV3/Reference/TrackingReferenceSurfaceMapService.h"
#include "TrackingV3/Surface/SurfaceFrame.h"
#include "TrackingV3/Surface/SurfaceTensor.h"

#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>
#include <cmath>
#include <cstddef>
#include <limits>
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
        const int frameId = request.frame != nullptr ? request.frame->frameId() : -1;
        if (failIntegration) {
            return TrackingResult<SurfaceMapUpdateResult>::failure(
                TrackingStatusCode::ComputeFailed,
                name(),
                "injected projection integration failure");
        }
        if (noValidPointsFrameId == frameId) {
            auto failure = TrackingResult<SurfaceMapUpdateResult>::failure(
                TrackingStatusCode::InvalidInput,
                name(),
                "injected empty fusion input");
            failure.value.frameId = frameId;
            failure.value.backendKind = backendKind();
            failure.value.status = failure.code;
            failure.value.inputRejection = SurfaceMapInputRejection::NoValidPoints;
            return failure;
        }
        integratedFrameIds.push_back(frameId);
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
        result.reference.quality.validCount = referenceValidCount;
        result.reference.quality.sourceValidCount = referenceSourceValidCount;
        result.reference.quality.overlap = referenceOverlap;
        if (provideOrderedReference) {
            result.reference.orderedReferenceFrame = request.frame;
            result.reference.orderedReferencePose = Eigen::Matrix4f::Identity();
            result.reference.orderedReferencePoseValid = true;
        }
        if (provideNativeReference) {
            result.reference.nativeReferenceView = this;
            result.reference.nativeReferenceViewKind =
                ReferenceNativeViewKind::LegacyPointImage;
            result.reference.orderedReferencePose = Eigen::Matrix4f::Identity();
            result.reference.orderedReferencePoseValid = true;
        }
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
    int referenceValidCount = 128;
    int referenceSourceValidCount = 128;
    double referenceOverlap = 0.82;
    bool provideOrderedReference = false;
    bool provideNativeReference = false;
    SurfaceMapBackendKind backendKindValue = SurfaceMapBackendKind::PointCloud;
    std::vector<int> integratedFrameIds;
    std::vector<SurfaceMapIntegrationMode> integrationModes;
    std::vector<bool> refreshReferenceGuideFlags;
    bool failIntegration = false;
    int noValidPointsFrameId = -1;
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


SurfaceFrame makeProjectionBaseFrame()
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

void runTrackingV3ProjectionContract()
{
    SurfaceFrame surfaceFrame = makeProjectionBaseFrame();
    SurfaceMapIntegrationRequest mapIntegrationRequest;
    mapIntegrationRequest.frame = &surfaceFrame;
    mapIntegrationRequest.poseValid = true;
    mapIntegrationRequest.frameToMapPose = Eigen::Matrix4f::Identity();
    mapIntegrationRequest.frameToMapPose(0, 3) = 10.0F;

    assert(legacy_octree_tsdf_backend_detail::isRaycastReferenceCoordinateValid(
        Eigen::Vector3f(1.0F, 2.0F, 3.0F)));
    assert(!legacy_octree_tsdf_backend_detail::isRaycastReferenceCoordinateValid(
        Eigen::Vector3f::Zero()));
    assert(!legacy_octree_tsdf_backend_detail::isRaycastReferenceCoordinateValid(
        Eigen::Vector3f(std::numeric_limits<float>::quiet_NaN(), 0.0F, 1.0F)));
    assert(legacy_octree_tsdf_backend_detail::isRaycastReferenceParticlePointValid(
        Eigen::Vector3f(1.0F, 2.0F, 3.0F),
        Eigen::Vector3f(0.0F, 0.0F, 1.0F)));
    assert(!legacy_octree_tsdf_backend_detail::isRaycastReferenceParticlePointValid(
        Eigen::Vector3f(1.0F, 2.0F, 3.0F),
        Eigen::Vector3f::Zero()));
    assert(!legacy_octree_tsdf_backend_detail::isRaycastReferenceParticlePointValid(
        Eigen::Vector3f::Zero(),
        Eigen::Vector3f(0.0F, 0.0F, 1.0F)));
    int legacyGuidePixelIndex = -1;
    assert(legacy_octree_tsdf_backend_detail::legacyProjectGuidPixelIndex(
        Eigen::Vector2f(10.8F, 20.2F),
        100,
        80,
        legacyGuidePixelIndex));
    assert(legacyGuidePixelIndex == 20 * 100 + 10);
    assert(!legacy_octree_tsdf_backend_detail::legacyProjectGuidPixelIndex(
        Eigen::Vector2f(100.0F, 20.0F),
        100,
        80,
        legacyGuidePixelIndex));
    const Eigen::Vector3f normalizedRaycastNormal =
        legacy_octree_tsdf_backend_detail::
            normalizedRaycastReferenceNormalOrFallback(
                Eigen::Vector3f(0.0F, 0.0F, 4.0F));
    assert(std::abs(normalizedRaycastNormal.z() - 1.0F) < 1.0e-6F);
    const Eigen::Vector3f fallbackRaycastNormal =
        legacy_octree_tsdf_backend_detail::
            normalizedRaycastReferenceNormalOrFallback(Eigen::Vector3f::Zero());
    assert(std::abs(fallbackRaycastNormal.x()) < 1.0e-6F);
    assert(std::abs(fallbackRaycastNormal.y()) < 1.0e-6F);
    assert(std::abs(fallbackRaycastNormal.z() - 1.0F) < 1.0e-6F);

    PointCloudSurfaceMap nativeProjectionPointMap;
    CountingSurfaceMap nativeProjectionTrackingMap;
    CountingSurfaceMap nativeProjectionOutputMap;
    CountingSurfaceMap nativeProjectionRecoveryMap;
    nativeProjectionTrackingMap.backendKindValue =
        SurfaceMapBackendKind::LegacyOctreeTsdf;
    nativeProjectionOutputMap.backendKindValue =
        SurfaceMapBackendKind::LegacyOctreeTsdf;
    nativeProjectionRecoveryMap.backendKindValue =
        SurfaceMapBackendKind::LegacyOctreeTsdf;
    AcceptedFrameStore nativeProjectionStore;
    RecoveryMapProjection nativeRecoveryProjection(
        nativeProjectionStore, nativeProjectionRecoveryMap);
    OutputFusionProjection nativeOutputProjection(
        nativeProjectionStore, nativeProjectionOutputMap);
    FusionEligibilityOptions nativeProjectionEligibility;
    nativeProjectionEligibility.minValidPointCount = 1U;
    nativeProjectionEligibility.minValidRatio = 0.0;
    nativeProjectionEligibility.requireFineAlignmentAfterBootstrap = false;
    nativeProjectionEligibility.requireStableAlignmentAfterBootstrap = false;
    nativeProjectionEligibility.minOverlap = 0.0;
    nativeProjectionEligibility.minCorrespondenceCount = 1;
    TrackingReferenceSurfaceMapServiceOptions nativeProjectionOptions;
    nativeProjectionOptions.updatePointMapInHotPath = false;
    nativeProjectionOptions.updateTrackingMapInHotPath = false;
    TrackingReferenceSurfaceMapService nativeProjectionService(
        nativeProjectionPointMap,
        nativeProjectionTrackingMap,
        nativeProjectionEligibility,
        nativeProjectionOptions,
        nullptr,
        &nativeRecoveryProjection);

    PointCloudSurfaceMap weakTsdfFallbackPointMap;
    CountingSurfaceMap weakTsdfTrackingMap;
    weakTsdfTrackingMap.backendKindValue =
        SurfaceMapBackendKind::LegacyOctreeTsdf;
    weakTsdfTrackingMap.referenceValidCount = 0;
    weakTsdfTrackingMap.referenceSourceValidCount = 5273;
    weakTsdfTrackingMap.referenceOverlap = 0.0;
    TrackingReferenceSurfaceMapServiceOptions weakTsdfFallbackOptions;
    weakTsdfFallbackOptions.allowPointMapReferenceFallback = true;
    TrackingReferenceSurfaceMapService weakTsdfFallbackService(
        weakTsdfFallbackPointMap,
        weakTsdfTrackingMap,
        nativeProjectionEligibility,
        weakTsdfFallbackOptions);
    TestOrderedSurfaceFrame weakTsdfFallbackFrame;
    buildShiftedLkSurfaceFrame(weakTsdfFallbackFrame,
                               650,
                               8,
                               8,
                               0,
                               Eigen::Vector3f::Zero());
    SurfaceMapIntegrationRequest weakTsdfSeed;
    weakTsdfSeed.frame = &weakTsdfFallbackFrame.frame;
    weakTsdfSeed.frameToMapPose = Eigen::Matrix4f::Identity();
    weakTsdfSeed.poseValid = true;
    auto weakTsdfSeedUpdate =
        weakTsdfFallbackPointMap.integrate(weakTsdfSeed);
    assert(weakTsdfSeedUpdate);
    SurfaceMapReferenceRequest weakTsdfRequest;
    weakTsdfRequest.frameId = 651;
    weakTsdfRequest.frame = &weakTsdfFallbackFrame.frame;
    weakTsdfRequest.referenceSource = ReferenceSource::TsdfRaycast;
    weakTsdfRequest.predictedPose = Eigen::Matrix4f::Identity();
    weakTsdfRequest.predictedPoseValid = true;
    auto weakTsdfReference =
        weakTsdfFallbackService.acquireReference(weakTsdfRequest);
    assert(weakTsdfReference);
    assert(weakTsdfReference.value.source ==
           ReferenceSource::ProjectiveMapAssociation);
    assert(weakTsdfReference.value.provenance.requestedSource ==
           ReferenceSource::TsdfRaycast);
    assert(weakTsdfReference.value.provenance.selectionKind ==
           ReferenceSelectionKind::Fallback);
    assert(weakTsdfFallbackService.stats()
               .pointMapFallbackAcquireSuccessCount == 1);
    const auto& weakTsdfDiagnostic =
        weakTsdfFallbackService.referenceFrameDiagnostics().back();
    assert(weakTsdfDiagnostic.tsdfRaycastDecision ==
           TrackingFusionReferenceDecision::QualityRejected);
    assert(weakTsdfDiagnostic.pointMapDecision ==
           TrackingFusionReferenceDecision::Fallback);
    assert(weakTsdfDiagnostic.selectedCandidate ==
           TrackingFusionReferenceCandidate::PointMap);

    PointCloudSurfaceMap weakNativeTsdfFallbackPointMap;
    CountingSurfaceMap weakNativeTsdfTrackingMap;
    weakNativeTsdfTrackingMap.backendKindValue =
        SurfaceMapBackendKind::LegacyOctreeTsdf;
    weakNativeTsdfTrackingMap.referenceValidCount = 0;
    weakNativeTsdfTrackingMap.referenceSourceValidCount = 5273;
    weakNativeTsdfTrackingMap.referenceOverlap = 0.0;
    weakNativeTsdfTrackingMap.provideNativeReference = true;
    TrackingReferenceSurfaceMapService weakNativeTsdfFallbackService(
        weakNativeTsdfFallbackPointMap,
        weakNativeTsdfTrackingMap,
        nativeProjectionEligibility,
        weakTsdfFallbackOptions);
    auto weakNativeTsdfReference =
        weakNativeTsdfFallbackService.acquireReference(weakTsdfRequest);
    assert(weakNativeTsdfReference);
    assert(weakNativeTsdfReference.value.source == ReferenceSource::TsdfRaycast);
    assert(weakNativeTsdfReference.value.orderedReferenceFrame == nullptr);
    assert(weakNativeTsdfReference.value.nativeReferenceView ==
           &weakNativeTsdfTrackingMap);
    assert(weakNativeTsdfReference.value.nativeReferenceViewKind ==
           ReferenceNativeViewKind::LegacyPointImage);
    assert(weakNativeTsdfReference.value.orderedReferencePoseValid);
    assert(weakNativeTsdfFallbackService.stats()
               .pointMapFallbackAcquireSuccessCount == 0);
    assert(weakNativeTsdfFallbackService.stats()
               .trackingReferenceAcquireSuccessCount == 1);
    const auto& weakNativeTsdfDiagnostic =
        weakNativeTsdfFallbackService.referenceFrameDiagnostics().back();
    assert(weakNativeTsdfDiagnostic.tsdfRaycastDecision ==
           TrackingFusionReferenceDecision::QualityRejected);
    assert(!weakNativeTsdfDiagnostic.pointMapEvaluated);
    assert(weakNativeTsdfDiagnostic.pointMapDecision ==
           TrackingFusionReferenceDecision::NotEvaluated);
    assert(weakNativeTsdfDiagnostic.selectedCandidate ==
           TrackingFusionReferenceCandidate::TsdfRaycast);

    std::vector<TestOrderedSurfaceFrame> nativeCacheFrames(6);
    const auto commitNativeProjectionFrame = [](
                                                 AcceptedFrameStore& store,
                                                 const SurfaceMapIntegrationRequest& request) {
        assert(request.frame != nullptr);
        assert(request.frame->handle());
        assert(request.frame->handle()->payloadOwner());
        assert(!request.frame->handle()->storage().empty());
        TrackingDecision decision;
        decision.type = TrackingDecisionType::Accepted;
        decision.frameId = request.frame->frameId();
        decision.pose = request.frameToMapPose;
        decision.poseValid = true;
        AcceptedFrameDraft draft;
        draft.frameId = decision.frameId;
        draft.frame = *request.frame;
        draft.pose = decision.pose;
        draft.decision = decision;
        draft.mapRequest = request;
        draft.recoveryEpisodeId =
            static_cast<uint64_t>(decision.frameId - 699);
        const auto prepared = store.prepare(std::move(draft));
        assert(prepared);
        assert(store.markProjectionApplied(
                   prepared.value.commitOrdinal,
                   AcceptedFrameProjection::TrackingMap) == TrackingStatusCode::Ok);
        assert(store.markProjectionApplied(
                   prepared.value.commitOrdinal,
                   AcceptedFrameProjection::MotionHistory) == TrackingStatusCode::Ok);
        assert(store.commit(prepared.value.commitOrdinal));
    };
    for (int i = 0; i < 5; ++i) {
        buildShiftedLkSurfaceFrame(nativeCacheFrames[static_cast<std::size_t>(i)],
                                   700 + i,
                                   8,
                                   8,
                                   0,
                                   Eigen::Vector3f::Zero());
        SurfaceMapIntegrationRequest nativeCacheMapRequest;
        nativeCacheMapRequest.frame =
            &nativeCacheFrames[static_cast<std::size_t>(i)].frame;
        nativeCacheMapRequest.poseValid = true;
        nativeCacheMapRequest.frameToMapPose = Eigen::Matrix4f::Identity();
        nativeCacheMapRequest.frameValidPointCount = 64U;
        nativeCacheMapRequest.frameTotalPointCount = 64U;
        nativeCacheMapRequest.frameValidRatio = 1.0;
        nativeCacheMapRequest.alignmentOverlap = 1.0;
        nativeCacheMapRequest.alignmentCorrespondenceCount = 64;
        nativeCacheMapRequest.alignmentStable = true;
        commitNativeProjectionFrame(nativeProjectionStore, nativeCacheMapRequest);
    }
    assert(nativeProjectionTrackingMap.integrateCount == 0);
    assert(nativeProjectionRecoveryMap.integrateCount == 0);
    assert(nativeProjectionOutputMap.integrateCount == 0);
    SurfaceMapReferenceRequest nativeCacheReferenceRequest;
    nativeCacheReferenceRequest.frameId = 800;
    nativeCacheReferenceRequest.frame = &nativeCacheFrames[4].frame;
    nativeCacheReferenceRequest.referenceSource = ReferenceSource::TsdfRaycast;
    nativeCacheReferenceRequest.requireNativeLegacyReference = true;
    auto nativeCacheReference0 =
        nativeProjectionService.acquireReference(nativeCacheReferenceRequest);
    assert(nativeCacheReference0);
    assert(nativeProjectionRecoveryMap.integrateCount == 5);
    assert(nativeProjectionRecoveryMap.integratedFrameIds.front() == 700);
    assert(nativeProjectionRecoveryMap.integratedFrameIds.back() == 704);
    assert(nativeProjectionRecoveryMap.buildReferenceCount == 1);
    assert(nativeProjectionRecoveryMap.lastRequireNativeLegacyReference);
    assert(nativeProjectionStore.summary().applied.recoveryMapOrdinal == 5U);
    assert(nativeRecoveryProjection.consumedCommitOrdinal() == 5U);
    const auto nativeRecoveryRecord = nativeProjectionStore.record(5U);
    assert(nativeRecoveryRecord && nativeRecoveryRecord.value.has_value());
    assert(nativeRecoveryProjection.stats().lastConsumedRecoveryEpisodeId == 5U);
    assert(nativeRecoveryProjection.stats().lastConsumedPoseFingerprint ==
           nativeRecoveryRecord.value->poseFingerprint);
    assert(nativeRecoveryProjection.stats().lastConsumedSequenceFingerprint ==
           nativeRecoveryRecord.value->sequenceFingerprint);
    assert(nativeRecoveryProjection.stats().lastUpdateStatus ==
           TrackingStatusCode::Ok);
    assert(nativeRecoveryProjection.stats().lastUpdateIntegrated);
    assert(nativeRecoveryProjection.stats().lastUpdateIntegratedPointCount ==
           64U);
    assert(nativeProjectionTrackingMap.integrateCount == 0);
    assert(nativeProjectionOutputMap.integrateCount == 0);
    auto nativeCacheReference1 =
        nativeProjectionService.acquireReference(nativeCacheReferenceRequest);
    assert(nativeCacheReference1);
    assert(nativeProjectionRecoveryMap.integrateCount == 5);
    assert(nativeProjectionRecoveryMap.buildReferenceCount == 2);

    buildShiftedLkSurfaceFrame(nativeCacheFrames[5],
                               705,
                               8,
                               8,
                               0,
                               Eigen::Vector3f::Zero());
    SurfaceMapIntegrationRequest nativeCacheTailRequest;
    nativeCacheTailRequest.frame = &nativeCacheFrames[5].frame;
    nativeCacheTailRequest.poseValid = true;
    nativeCacheTailRequest.frameToMapPose = Eigen::Matrix4f::Identity();
    nativeCacheTailRequest.frameValidPointCount = 64U;
    nativeCacheTailRequest.frameTotalPointCount = 64U;
    nativeCacheTailRequest.frameValidRatio = 1.0;
    nativeCacheTailRequest.alignmentOverlap = 1.0;
    nativeCacheTailRequest.alignmentCorrespondenceCount = 64;
    nativeCacheTailRequest.alignmentStable = true;
    nativeProjectionRecoveryMap.noValidPointsFrameId = 705;
    commitNativeProjectionFrame(nativeProjectionStore, nativeCacheTailRequest);
    auto nativeCacheReference2 =
        nativeProjectionService.acquireReference(nativeCacheReferenceRequest);
    assert(nativeCacheReference2);
    assert(nativeProjectionRecoveryMap.integrateCount == 6);
    assert(nativeProjectionRecoveryMap.integratedFrameIds.back() == 704);
    assert(nativeRecoveryProjection.stats().integrationSkippedInputCount == 1);
    assert(nativeProjectionStore.summary().applied.recoveryMapOrdinal == 6U);
    assert(nativeProjectionTrackingMap.integrateCount == 0);
    assert(nativeProjectionOutputMap.integrateCount == 0);

    nativeProjectionOutputMap.noValidPointsFrameId = 702;
    auto nativeCacheFinalMesh = nativeOutputProjection.extractFinalMesh();
    assert(nativeCacheFinalMesh);
    assert(nativeCacheFinalMesh.value.backendKind ==
           SurfaceMapBackendKind::LegacyOctreeTsdf);
    assert(nativeProjectionOutputMap.integrateCount == 6);
    assert(nativeProjectionOutputMap.integratedFrameIds.size() == 5U);
    assert(nativeProjectionOutputMap.integratedFrameIds[2] == 703);
    assert(nativeProjectionOutputMap.extractMeshCount == 1);
    assert(nativeProjectionStore.summary().applied.outputFusionOrdinal == 6U);
    assert(nativeOutputProjection.consumedCommitOrdinal() == 6U);
    assert(nativeOutputProjection.stats().integrationAttemptCount == 6);
    assert(nativeOutputProjection.stats().integrationSuccessCount == 5);
    assert(nativeOutputProjection.stats().integrationSkippedInputCount == 1);
    const auto nativeOutputRecord = nativeProjectionStore.record(6U);
    assert(nativeOutputRecord && nativeOutputRecord.value.has_value());
    assert(nativeOutputProjection.stats().lastConsumedRecoveryEpisodeId == 6U);
    assert(nativeOutputProjection.stats().lastConsumedPoseFingerprint ==
           nativeOutputRecord.value->poseFingerprint);
    assert(nativeOutputProjection.stats().lastConsumedSequenceFingerprint ==
           nativeOutputRecord.value->sequenceFingerprint);
    assert(nativeOutputProjection.stats().lastUpdateStatus ==
           TrackingStatusCode::Ok);
    assert(nativeOutputProjection.stats().lastUpdateIntegrated);
    assert(nativeOutputProjection.stats().lastUpdateIntegratedPointCount == 64U);

    AcceptedFrameStore skippedOutputStore;
    CountingSurfaceMap skippedOutputMap;
    skippedOutputMap.noValidPointsFrameId = 705;
    OutputFusionProjection skippedOutputProjection(skippedOutputStore,
                                                   skippedOutputMap);
    commitNativeProjectionFrame(skippedOutputStore, nativeCacheTailRequest);
    const auto skippedOutputCatchUp = skippedOutputProjection.catchUp();
    assert(skippedOutputCatchUp);
    const auto skippedOutputRecord = skippedOutputStore.record(1U);
    assert(skippedOutputRecord && skippedOutputRecord.value.has_value());
    assert(skippedOutputProjection.stats().consumedCommitOrdinal == 1U);
    assert(skippedOutputProjection.stats().lastConsumedRecoveryEpisodeId == 6U);
    assert(skippedOutputProjection.stats().lastConsumedPoseFingerprint ==
           skippedOutputRecord.value->poseFingerprint);
    assert(skippedOutputProjection.stats().lastConsumedSequenceFingerprint ==
           skippedOutputRecord.value->sequenceFingerprint);
    assert(skippedOutputProjection.stats().lastUpdateStatus ==
           TrackingStatusCode::InvalidInput);
    assert(!skippedOutputProjection.stats().lastUpdateIntegrated);
    assert(skippedOutputProjection.stats().lastUpdateIntegratedPointCount ==
           0U);

    AcceptedFrameStore failedOutputStore;
    CountingSurfaceMap failedOutputMap;
    failedOutputMap.failIntegration = true;
    OutputFusionProjection failedOutputProjection(failedOutputStore,
                                                  failedOutputMap);
    commitNativeProjectionFrame(failedOutputStore, nativeCacheTailRequest);
    const auto failedOutputCatchUp = failedOutputProjection.catchUp();
    assert(!failedOutputCatchUp);
    assert(failedOutputStore.summary().applied.outputFusionOrdinal == 0U);
    assert(failedOutputProjection.consumedCommitOrdinal() == 0U);
    failedOutputMap.failIntegration = false;
    const auto replayedOutputCatchUp = failedOutputProjection.catchUp();
    assert(replayedOutputCatchUp);
    assert(failedOutputStore.summary().applied.outputFusionOrdinal == 1U);
    assert(failedOutputProjection.consumedCommitOrdinal() == 1U);
    assert(failedOutputMap.integrateCount == 2);

    // The CPU worker sees an empty accepted frame followed by usable input.
    // The usable frame must be integrated; a later real fault must still fail drain.
    CountingSurfaceMap queuedMap;
    queuedMap.noValidPointsFrameId = 705;
    TrackingReferenceOctreeWorker queuedOctree(queuedMap);
    auto queuedUsable = nativeCacheTailRequest;
    queuedUsable.frame = &nativeCacheFrames[4].frame;
    assert(queuedOctree.enqueue(nativeCacheTailRequest, 1U));
    assert(queuedOctree.enqueue(queuedUsable, 2U));
    assert(queuedOctree.drain(1000) == TrackingStatusCode::Ok);
    assert(queuedMap.integratedFrameIds == std::vector<int>{704});
    assert(queuedOctree.integratedFrames() == 1);
    assert(queuedOctree.skippedInputFrames() == 1);
    queuedMap.failIntegration = true;
    assert(queuedOctree.enqueue(queuedUsable, 3U));
    assert(queuedOctree.drain(1000) == TrackingStatusCode::ComputeFailed);
}

} // namespace aidite::slam::tracking_v3::tests
