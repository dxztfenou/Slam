#include "TrackingV3LegacyTsdfContract.h"

#include "DataStructures/PointImage.h"
#include "TrackingV3/Map/LegacyOctreeTsdfBackend.h"
#include "TrackingV3/Map/PointCloudSurfaceMap.h"
#include "TrackingV3/Map/SurfaceMap.h"
#include "TrackingV3/Map/TrackingFusionSurfaceMap.h"
#include "TrackingV3/Surface/SurfaceFrame.h"
#include "TrackingV3/Surface/SurfaceTensor.h"

#ifdef NDEBUG
#undef NDEBUG
#endif
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <tuple>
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


std::tuple<int, Eigen::Vector3f, Eigen::Vector3f> summarizeLegacyNativeReference(
    const ReferenceResult& reference)
{
    assert(reference.nativeReferenceViewKind ==
           ReferenceNativeViewKind::LegacyPointImage);
    assert(reference.nativeReferenceView != nullptr);
    const auto* image =
        static_cast<const PointImage*>(reference.nativeReferenceView);
    int validCount = 0;
    Eigen::Vector3f coordinateSum = Eigen::Vector3f::Zero();
    Eigen::Vector3f normalSum = Eigen::Vector3f::Zero();
    for (int index = 0; index < image->get_vn(); ++index) {
        if (image->get_vCoord(index).norm() <= 1.0e-5F) {
            continue;
        }
        ++validCount;
        coordinateSum += image->get_vCoord(index);
        normalSum += image->get_vNrv(index);
    }
    return std::make_tuple(validCount, coordinateSum, normalSum);
}

void assertLegacyRaycastReferenceEquivalent(
    const TrackingResult<SurfaceMapReferenceResult>& lhs,
    const LegacyOctreeTsdfBackendStats& lhsStats,
    const TrackingResult<SurfaceMapReferenceResult>& rhs,
    const LegacyOctreeTsdfBackendStats& rhsStats)
{
    assert(lhs);
    assert(rhs);
    assert(lhs.code == rhs.code);
    assert(lhs.value.status == rhs.value.status);
    assert(lhs.value.backendKind == rhs.value.backendKind);
    assert(lhs.value.reference.source == rhs.value.reference.source);
    assert(lhs.value.reference.quality.validCount ==
           rhs.value.reference.quality.validCount);
    assert(lhs.value.reference.quality.sourceValidCount ==
           rhs.value.reference.quality.sourceValidCount);
    assert(std::abs(lhs.value.reference.quality.overlap -
                    rhs.value.reference.quality.overlap) < 1.0e-6);
    assert(lhs.value.reference.nativeReferenceViewKind ==
           rhs.value.reference.nativeReferenceViewKind);
    assert(lhs.value.reference.orderedReferencePoseValid ==
           rhs.value.reference.orderedReferencePoseValid);
    assert(lhsStats.raycastReferenceValidPointCount ==
           rhsStats.raycastReferenceValidPointCount);
    assert(lhsStats.raycastReferenceTemplateValidPointCount ==
           rhsStats.raycastReferenceTemplateValidPointCount);
    assert(lhsStats.raycastReferenceNativeValidPointCount ==
           rhsStats.raycastReferenceNativeValidPointCount);
    assert(lhsStats.raycastReferenceGuidePointCount ==
           rhsStats.raycastReferenceGuidePointCount);
    assert(lhsStats.raycastReferenceGuideSource ==
           rhsStats.raycastReferenceGuideSource);
    assert(std::abs(lhsStats.raycastReferenceOverlap -
                    rhsStats.raycastReferenceOverlap) < 1.0e-6);

    const auto lhsNative =
        summarizeLegacyNativeReference(lhs.value.reference);
    const auto rhsNative =
        summarizeLegacyNativeReference(rhs.value.reference);
    assert(std::get<0>(lhsNative) == std::get<0>(rhsNative));
    assert((std::get<1>(lhsNative) - std::get<1>(rhsNative)).norm() <
           1.0e-5F);
    assert((std::get<2>(lhsNative) - std::get<2>(rhsNative)).norm() <
           1.0e-5F);
}

std::uint32_t exactFloatBits(float value) noexcept
{
    std::uint32_t bits = 0;
    static_assert(sizeof(bits) == sizeof(value));
    std::memcpy(&bits, &value, sizeof(bits));
    return bits;
}

void assertMeshExactlyEquivalent(const SurfaceMapMeshResult& lhs,
                                 const SurfaceMapMeshResult& rhs)
{
    assert(lhs.backendKind == rhs.backendKind);
    assert(lhs.status == rhs.status);
    assert(lhs.integratedFrameCount == rhs.integratedFrameCount);
    assert(lhs.vertices.size() == rhs.vertices.size());
    assert(lhs.colors.size() == rhs.colors.size());
    assert(lhs.normals.size() == rhs.normals.size());
    assert(lhs.faces.size() == rhs.faces.size());

    const auto assertFloatVectorExactlyEquivalent = [](const auto& lhsValues,
                                                       const auto& rhsValues) {
        for (std::size_t index = 0; index < lhsValues.size(); ++index) {
            for (int axis = 0; axis < 3; ++axis) {
                assert(exactFloatBits(lhsValues[index][axis]) ==
                       exactFloatBits(rhsValues[index][axis]));
            }
        }
    };
    assertFloatVectorExactlyEquivalent(lhs.vertices, rhs.vertices);
    assertFloatVectorExactlyEquivalent(lhs.colors, rhs.colors);
    assertFloatVectorExactlyEquivalent(lhs.normals, rhs.normals);
    for (std::size_t index = 0; index < lhs.faces.size(); ++index) {
        assert(lhs.faces[index][0] == rhs.faces[index][0]);
        assert(lhs.faces[index][1] == rhs.faces[index][1]);
        assert(lhs.faces[index][2] == rhs.faces[index][2]);
    }
}


SurfaceFrame makeLegacyTsdfBaseFrame()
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

void runTrackingV3LegacyTsdfContract()
{
    SurfaceFrame surfaceFrame = makeLegacyTsdfBaseFrame();
    SurfaceMapIntegrationRequest mapIntegrationRequest;
    mapIntegrationRequest.frame = &surfaceFrame;
    mapIntegrationRequest.poseValid = true;
    mapIntegrationRequest.frameToMapPose = Eigen::Matrix4f::Identity();
    mapIntegrationRequest.frameToMapPose(0, 3) = 10.0F;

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
    assert(std::abs(legacyOptions.raycastGuideDistanceVoxels - 3.5F) <
           1.0e-6F);
    legacyOptions.treeDepth = 10;
    legacyOptions.pointDisMm = 0.5F;
    legacyOptions.codeNum = 1;
    legacyOptions.useDepthRangeFilter = true;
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
    const int legacyFusionFrameValidCount = static_cast<int>(
        std::count(legacyFusionFrame.validity.begin(),
                   legacyFusionFrame.validity.end(),
                   static_cast<unsigned char>(1U)));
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
    TestOrderedSurfaceFrame legacyRaycastFrame;
    buildShiftedLkSurfaceFrame(legacyRaycastFrame,
                               304,
                               24,
                               24,
                               0,
                               Eigen::Vector3f::Zero());
    legacyRaycastRequest.frame = &legacyRaycastFrame.frame;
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
        assert(legacyRaycastReference.value.reference.orderedReferenceFrame == nullptr);
        assert(legacyRaycastReference.value.reference.orderedReferencePoseValid);
        assert(legacyRaycastReference.value.reference.nativeReferenceView != nullptr);
        assert(legacyRaycastReference.value.reference.nativeReferenceViewKind ==
               ReferenceNativeViewKind::LegacyPointImage);
        assert(legacyFusionBackend.stats().raycastReferenceSuccessCount == 1);
        assert(legacyFusionBackend.stats().raycastReferenceValidPointCount >= 1);
        assert(legacyFusionBackend.stats().raycastReferenceTemplateValidPointCount >=
               legacyFusionFrameValidCount);
        assert(legacyFusionBackend.stats().raycastReferenceNativeValidPointCount >= 1);
        assert(legacyRaycastReference.value.reference.quality.sourceValidCount ==
               legacyFusionBackend.stats().raycastReferenceValidPointCount);
        assert(legacyFusionBackend.stats().raycastReferenceLastAcceptedGuideCount == 1);
        assert(legacyFusionBackend.stats().raycastReferenceGuideSource == 2);
        assert(legacyFusionBackend.stats().raycastReferenceGuidePointCount >=
               legacyFusionFrameValidCount);
        const LegacyOctreeTsdfBackendStats baselineRaycastStats =
            legacyFusionBackend.stats();
        LegacyOctreeTsdfBackend equivalentRaycastBackend(legacyOptions);
        auto equivalentRaycastIntegrate =
            equivalentRaycastBackend.integrate(legacyFusionRequest);
        assert(equivalentRaycastIntegrate);
        auto equivalentRaycastReference =
            equivalentRaycastBackend.buildReference(legacyRaycastRequest);
        assertLegacyRaycastReferenceEquivalent(
            legacyRaycastReference,
            baselineRaycastStats,
            equivalentRaycastReference,
            equivalentRaycastBackend.stats());
        const int legacyIntegratedFrameCountBeforeProvisional =
            legacyFusionBackend.stats().integratedFrameCount;
        SurfaceMapIntegrationRequest legacyProvisionalGuideRequest;
        legacyProvisionalGuideRequest.frame = &legacyRaycastFrame.frame;
        legacyProvisionalGuideRequest.poseValid = true;
        legacyProvisionalGuideRequest.frameToMapPose = Eigen::Matrix4f::Identity();
        legacyProvisionalGuideRequest.integrationMode =
            SurfaceMapIntegrationMode::ReferenceOnlyProvisional;
        legacyProvisionalGuideRequest.orderedReferenceFrame =
            legacyRaycastReference.value.reference.orderedReferenceFrame;
        legacyProvisionalGuideRequest.orderedReferencePose =
            legacyRaycastReference.value.reference.orderedReferencePose;
        legacyProvisionalGuideRequest.orderedReferencePoseValid =
            legacyRaycastReference.value.reference.orderedReferencePoseValid;
        auto legacyProvisionalGuideUpdate =
            legacyFusionBackend.integrate(legacyProvisionalGuideRequest);
        assert(legacyProvisionalGuideUpdate);
        assert(!legacyProvisionalGuideUpdate.value.integrated);
        assert(legacyProvisionalGuideUpdate.value.integratedPointCount == 0);
        assert(legacyFusionBackend.stats().integratedFrameCount ==
               legacyIntegratedFrameCountBeforeProvisional);
        SurfaceMapReferenceRequest legacyProvisionalHistoryRaycastRequest =
            legacyRaycastRequest;
        legacyProvisionalHistoryRaycastRequest.frameId = 305;
        legacyProvisionalHistoryRaycastRequest.lastAcceptedFrame = nullptr;
        legacyProvisionalHistoryRaycastRequest.lastAcceptedPoseValid = false;
        legacyProvisionalHistoryRaycastRequest.predictedPose(0, 3) = 0.25F;
        auto legacyProvisionalHistoryRaycastReference =
            legacyFusionBackend.buildReference(
                legacyProvisionalHistoryRaycastRequest);
        assert(legacyProvisionalHistoryRaycastReference);
        assert(legacyFusionBackend.stats().raycastReferenceHistoryGuideCount == 1);

        SurfaceMapIntegrationRequest legacyDeferredFusionRequest;
        legacyDeferredFusionRequest.frame = &legacyRaycastFrame.frame;
        legacyDeferredFusionRequest.poseValid = true;
        legacyDeferredFusionRequest.frameToMapPose = Eigen::Matrix4f::Identity();
        legacyDeferredFusionRequest.attribution =
            SurfaceMapIntegrationAttribution::FinalFusion;
        legacyDeferredFusionRequest.orderedReferenceFrame =
            legacyRaycastReference.value.reference.orderedReferenceFrame;
        legacyDeferredFusionRequest.orderedReferencePose =
            legacyRaycastReference.value.reference.orderedReferencePose;
        legacyDeferredFusionRequest.orderedReferencePoseValid =
            legacyRaycastReference.value.reference.orderedReferencePoseValid;

        const int legacyIntegratedFrameCountBeforeDeferred =
            legacyFusionBackend.stats().integratedFrameCount;
        const int legacyHistoryGuideCountBeforeDeferred =
            legacyFusionBackend.stats().raycastReferenceHistoryGuideCount;
        const int legacyPreparedCountBeforeDeferred =
            legacyFusionBackend.stats().deferredFusionPreparedCount;
        const int legacyFlushedCountBeforeDeferred =
            legacyFusionBackend.stats().deferredFusionFlushedCount;
        auto legacyDeferredPrepare =
            legacyFusionBackend.prepareDeferredFusion(legacyDeferredFusionRequest);
        assert(legacyDeferredPrepare);
        assert(!legacyDeferredPrepare.value.integrated);
        assert(legacyDeferredPrepare.value.integratedPointCount > 0);
        assert(legacyFusionBackend.hasDeferredFusion());
        assert(legacyFusionBackend.stats().integratedFrameCount ==
               legacyIntegratedFrameCountBeforeDeferred);
        assert(legacyFusionBackend.stats().deferredFusionPreparedCount ==
               legacyPreparedCountBeforeDeferred + 1);
        assert(legacyFusionBackend.stats().deferredFusionPendingCount == 1);

        SurfaceMapReferenceRequest legacyDeferredHistoryRaycastRequest =
            legacyRaycastRequest;
        legacyDeferredHistoryRaycastRequest.frameId = 307;
        legacyDeferredHistoryRaycastRequest.lastAcceptedFrame = nullptr;
        legacyDeferredHistoryRaycastRequest.lastAcceptedPoseValid = false;
        legacyDeferredHistoryRaycastRequest.predictedPose(0, 3) = 0.35F;
        auto legacyDeferredHistoryRaycastReference =
            legacyFusionBackend.buildReference(
                legacyDeferredHistoryRaycastRequest);
        assert(legacyDeferredHistoryRaycastReference);
        assert(legacyFusionBackend.stats().raycastReferenceHistoryGuideCount ==
               legacyHistoryGuideCountBeforeDeferred + 1);

        auto legacyDeferredFlush = legacyFusionBackend.flushDeferredFusion();
        assert(legacyDeferredFlush);
        assert(legacyDeferredFlush.value.integrated);
        assert(!legacyFusionBackend.hasDeferredFusion());
        assert(legacyFusionBackend.stats().integratedFrameCount ==
               legacyIntegratedFrameCountBeforeDeferred + 1);
        assert(legacyFusionBackend.stats().deferredFusionFlushedCount ==
               legacyFlushedCountBeforeDeferred + 1);
        assert(legacyFusionBackend.stats().deferredFusionPendingCount == 0);

        SurfaceMapIntegrationRequest legacyRaycastIntegrateRequest;
        legacyRaycastIntegrateRequest.frame = &legacyRaycastFrame.frame;
        legacyRaycastIntegrateRequest.poseValid = true;
        legacyRaycastIntegrateRequest.frameToMapPose = Eigen::Matrix4f::Identity();
        auto legacyRaycastIntegrate =
            legacyFusionBackend.integrate(legacyRaycastIntegrateRequest);
        assert(legacyRaycastIntegrate);
        SurfaceMapReferenceRequest legacyHistoryRaycastRequest = legacyRaycastRequest;
        legacyHistoryRaycastRequest.frameId = 305;
        legacyHistoryRaycastRequest.lastAcceptedFrame = nullptr;
        legacyHistoryRaycastRequest.lastAcceptedPoseValid = false;
        legacyHistoryRaycastRequest.predictedPose(0, 3) = 0.25F;
        auto legacyHistoryRaycastReference =
            legacyFusionBackend.buildReference(legacyHistoryRaycastRequest);
        assert(legacyHistoryRaycastReference);
        assert(legacyFusionBackend.stats().raycastReferenceHistoryGuideCount ==
               legacyHistoryGuideCountBeforeDeferred + 2);
        assert(legacyFusionBackend.stats().raycastReferenceLastAcceptedGuideCount == 1);
        assert(legacyFusionBackend.stats().raycastReferenceGuidePointCount >=
               legacyFusionFrameValidCount);

        const int noGuideCountBeforeForcedUnguided =
            legacyFusionBackend.stats().raycastReferenceNoGuideCount;
        SurfaceMapReferenceRequest legacyForcedUnguidedRaycastRequest =
            legacyHistoryRaycastRequest;
        legacyForcedUnguidedRaycastRequest.frameId = 306;
        legacyForcedUnguidedRaycastRequest.forceUnguidedRaycast = true;
        auto legacyForcedUnguidedRaycastReference =
            legacyFusionBackend.buildReference(
                legacyForcedUnguidedRaycastRequest);
        assert(legacyForcedUnguidedRaycastReference);
        assert(legacyFusionBackend.stats().raycastReferenceNoGuideCount ==
               noGuideCountBeforeForcedUnguided + 1);
        assert(legacyFusionBackend.stats().raycastReferenceGuideSource == 0);
        assert(legacyFusionBackend.stats().raycastReferenceGuidePointCount == 0);

        LegacyOctreeTsdfBackendOptions highGateOptions = legacyOptions;
        highGateOptions.minRaycastReferenceValidCount = 1000000;
        LegacyOctreeTsdfBackend highGateBackend(highGateOptions);
        auto highGateIntegrate = highGateBackend.integrate(legacyFusionRequest);
        assert(highGateIntegrate);
        auto highGateRaycastReference =
            highGateBackend.buildReference(legacyRaycastRequest);
        assert(!highGateRaycastReference);
        assert(highGateRaycastReference.code == TrackingStatusCode::InvalidInput);
        assert(highGateRaycastReference.value.reference.quality.sourceValidCount > 0);

        PointCloudSurfaceMap highGatePointMap;
        auto highGatePointMapIntegrate =
            highGatePointMap.integrate(legacyFusionRequest);
        assert(highGatePointMapIntegrate);
        TrackingFusionReferenceOptions highGateReferenceOptions;
        highGateReferenceOptions.useMeshPatchReferenceCandidate = false;
        highGateReferenceOptions.useGuideFrameReferenceCandidate = false;
        highGateReferenceOptions.useMapProjectiveReferenceCandidate = false;
        highGateReferenceOptions.useTsdfRaycastReferenceCandidate = true;
        highGateReferenceOptions.selectTsdfRaycastReference = false;
        TrackingFusionSurfaceMap highGateFusionSurfaceMap(
            highGatePointMap,
            highGateBackend,
            FusionEligibilityOptions{},
            highGateReferenceOptions);
        auto highGateFusionReference =
            highGateFusionSurfaceMap.buildReference(legacyRaycastRequest);
        assert(highGateFusionReference);
        const auto& highGateDiagnostic =
            highGateFusionSurfaceMap.referenceFrameDiagnostics().back();
        assert(highGateDiagnostic.tsdfRaycastDecision ==
               TrackingFusionReferenceDecision::LowSourceSupport);
        assert(highGateDiagnostic.tsdfRaycastSourceValidCount > 0);
        assert(highGateFusionSurfaceMap.referenceSummary()
                   .lastTsdfRaycastReferenceSourceValidCount ==
               highGateDiagnostic.tsdfRaycastSourceValidCount);
        assert(highGateFusionSurfaceMap.referenceSummary()
                   .tsdfRaycastLowSourceRejectCount == 1);
    }

    ReferenceQuality rescuePointMapQuality;
    rescuePointMapQuality.validCount = 80;
    rescuePointMapQuality.overlap = 0.60;
    ReferenceQuality rescueTsdfQuality;
    rescueTsdfQuality.validCount = 120;
    rescueTsdfQuality.sourceValidCount = 120;
    rescueTsdfQuality.overlap = 0.80;
    FixedReferenceSurfaceMap rescuePointMap(
        SurfaceMapBackendKind::PointCloud,
        "RescuePointMap",
        ReferenceSource::ProjectiveMapAssociation,
        rescuePointMapQuality);
    FixedReferenceSurfaceMap rescueTsdfBackend(
        SurfaceMapBackendKind::LegacyOctreeTsdf,
        "RescueTsdfBackend",
        ReferenceSource::TsdfRaycast,
        rescueTsdfQuality);
    TrackingFusionReferenceOptions rescueOptions;
    rescueOptions.useMeshPatchReferenceCandidate = false;
    rescueOptions.useTsdfRaycastReferenceCandidate = true;
    rescueOptions.selectTsdfRaycastReference = false;
    rescueOptions.allowTsdfRaycastReferenceRescue = true;
    rescueOptions.requirePredictedPoseForTsdfRaycastReference = true;
    rescueOptions.minTsdfRaycastReferenceValidCount = 1;
    rescueOptions.minTsdfRaycastReferenceOverlap = 0.10;
    rescueOptions.useMapProjectiveReferenceCandidate = false;
    rescueOptions.useGuideFrameReferenceCandidate = false;
    TrackingFusionSurfaceMap tsdfRescueMap(rescuePointMap,
                                           rescueTsdfBackend,
                                           FusionEligibilityOptions{},
                                           rescueOptions);
    auto tsdfRescueReference = tsdfRescueMap.buildReference(legacyRaycastRequest);
    assert(tsdfRescueReference);
    assert(tsdfRescueReference.value.reference.source == ReferenceSource::TsdfRaycast);
    assert(tsdfRescueMap.referenceFrameDiagnostics().back().selectedCandidate ==
           TrackingFusionReferenceCandidate::TsdfRaycast);
    assert(tsdfRescueMap.referenceSummary().tsdfRaycastReferenceCount == 1);
    assert(tsdfRescueMap.referenceSummary().tsdfRaycastDiagnosticOnlyCount == 0);

    TrackingFusionReferenceOptions noRescueOptions = rescueOptions;
    noRescueOptions.allowTsdfRaycastReferenceRescue = false;
    TrackingFusionSurfaceMap tsdfNoRescueMap(rescuePointMap,
                                             rescueTsdfBackend,
                                             FusionEligibilityOptions{},
                                             noRescueOptions);
    auto tsdfNoRescueReference = tsdfNoRescueMap.buildReference(legacyRaycastRequest);
    assert(tsdfNoRescueReference);
    assert(tsdfNoRescueReference.value.reference.source ==
           ReferenceSource::ProjectiveMapAssociation);
    assert(tsdfNoRescueMap.referenceFrameDiagnostics().back().selectedCandidate ==
           TrackingFusionReferenceCandidate::PointMap);
    assert(tsdfNoRescueMap.referenceSummary().tsdfRaycastReferenceCount == 0);
    assert(tsdfNoRescueMap.referenceSummary().tsdfRaycastDiagnosticOnlyCount == 1);

    PointCloudSurfaceMap pointMapFallbackSourceMap;
    SurfaceMapIntegrationRequest pointMapFallbackSeed;
    pointMapFallbackSeed.frame = &legacyRaycastFrame.frame;
    pointMapFallbackSeed.frameToMapPose = Eigen::Matrix4f::Identity();
    pointMapFallbackSeed.poseValid = true;
    auto pointMapFallbackSeedUpdate =
        pointMapFallbackSourceMap.integrate(pointMapFallbackSeed);
    assert(pointMapFallbackSeedUpdate);
    TrackingFusionSurfaceMap pointMapFallbackSourceFusionMap(
        pointMapFallbackSourceMap,
        rescueTsdfBackend,
        FusionEligibilityOptions{},
        noRescueOptions);
    SurfaceMapReferenceRequest pointMapFallbackSourceRequest =
        legacyRaycastRequest;
    pointMapFallbackSourceRequest.referenceSource = ReferenceSource::TsdfRaycast;
    auto pointMapFallbackSourceReference =
        pointMapFallbackSourceFusionMap.buildReference(pointMapFallbackSourceRequest);
    assert(pointMapFallbackSourceReference);
    assert(pointMapFallbackSourceReference.value.reference.source ==
           ReferenceSource::TsdfRaycast);
    assert(pointMapFallbackSourceReference.value.reference.provenance.requestedSource ==
           ReferenceSource::TsdfRaycast);
    assert(pointMapFallbackSourceReference.value.reference.provenance.selectionKind ==
           ReferenceSelectionKind::Requested);
    assert(pointMapFallbackSourceFusionMap.referenceFrameDiagnostics().back().selectedCandidate ==
           TrackingFusionReferenceCandidate::TsdfRaycast);

    SurfaceMapIntegrationRequest meshExtractionSeedRequest = legacyFusionRequest;
    meshExtractionSeedRequest.skipFrameConsistencyFilter = true;
    for (int integration = 0; integration < 64; ++integration) {
        auto meshExtractionSeedUpdate =
            legacyFusionBackend.integrate(meshExtractionSeedRequest);
        assert(meshExtractionSeedUpdate);
        assert(meshExtractionSeedUpdate.value.integrated);
    }

    auto legacyFusionMesh = legacyFusionBackend.extractMesh();
    assert(legacyFusionMesh);
    assert(legacyFusionMesh.value.backendKind == SurfaceMapBackendKind::LegacyOctreeTsdf);
    assert(legacyFusionMesh.value.integratedFrameCount ==
           legacyFusionBackend.stats().integratedFrameCount);
    assert(!legacyFusionMesh.value.vertices.empty());
    assert(!legacyFusionMesh.value.faces.empty());
    for (int extraction = 0; extraction < 3; ++extraction) {
        auto repeatedLegacyFusionMesh = legacyFusionBackend.extractMesh();
        assert(repeatedLegacyFusionMesh);
        assertMeshExactlyEquivalent(legacyFusionMesh.value,
                                    repeatedLegacyFusionMesh.value);
    }

    LegacyOctreeTsdfBackendOptions consistencyOptions;
    consistencyOptions.treeDepth = 10;
    consistencyOptions.pointDisMm = 0.5F;
    consistencyOptions.codeNum = 1;
    consistencyOptions.useDepthRangeFilter = true;
    consistencyOptions.minDepthMm = 20.0F;
    consistencyOptions.maxDepthMm = 30.0F;
    consistencyOptions.useFrameConsistencyFilter = true;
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

}

} // namespace aidite::slam::tracking_v3::tests
