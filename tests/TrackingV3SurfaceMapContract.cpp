#include "TrackingV3SurfaceMapContract.h"

#include "TrackingV3/Map/PointCloudSurfaceMap.h"
#include "TrackingV3/Map/SurfaceMap.h"
#include "TrackingV3/Map/TrackingFusionSurfaceMap.h"
#include "TrackingV3/Surface/SurfaceFrame.h"
#include "TrackingV3/Surface/SurfaceTensor.h"

#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>
#include <string>
#include <utility>

namespace aidite::slam::tracking_v3::tests {
namespace {

class ContractRejectingSurfaceMap final : public SurfaceMap {
public:
    SurfaceMapBackendKind backendKind() const noexcept override
    {
        return SurfaceMapBackendKind::None;
    }

    const char* name() const noexcept override
    {
        return "ContractRejectingSurfaceMap";
    }

    TrackingResult<SurfaceMapUpdateResult> integrate(
        const SurfaceMapIntegrationRequest& request) override
    {
        SurfaceMapUpdateResult update;
        update.backendKind = SurfaceMapBackendKind::None;
        update.status = TrackingStatusCode::NotImplemented;
        update.frameId = request.frame != nullptr ? request.frame->frameId() : -1;

        auto failure = TrackingResult<SurfaceMapUpdateResult>::failure(
            TrackingStatusCode::NotImplemented,
            name(),
            "surface-map contract intentionally has no map integration");
        failure.value = update;
        return failure;
    }

    TrackingResult<SurfaceMapReferenceResult> buildReference(
        const SurfaceMapReferenceRequest&) override
    {
        SurfaceMapReferenceResult reference;
        reference.backendKind = SurfaceMapBackendKind::None;
        reference.status = TrackingStatusCode::NotImplemented;
        reference.reference.source = ReferenceSource::None;

        auto failure = TrackingResult<SurfaceMapReferenceResult>::failure(
            TrackingStatusCode::NotImplemented,
            name(),
            "surface-map contract intentionally has no map reference");
        failure.value = reference;
        return failure;
    }
};

} // namespace

void runTrackingV3SurfaceMapContract()
{
    SurfaceFrameDescriptor surfaceDescriptor;
    surfaceDescriptor.frameId = 88;
    surfaceDescriptor.timestampNs = 88000000;
    surfaceDescriptor.extent.width = 2;
    surfaceDescriptor.extent.height = 1;
    surfaceDescriptor.residency = FrameResidency::HostOnly;

    SurfaceFrame surfaceFrame(surfaceDescriptor);
    float surfacePositions[6] = {0.0F, 0.0F, 0.0F, 1.0F, 2.0F, 3.0F};
    assert(surfaceFrame.storage().setTensor(SurfaceTensor::external(
               SurfaceAttributeKey::Positions,
               SurfaceScalarType::Float32,
               SurfaceTensorShape::image(1, 2, 3),
               surfacePositions,
               FrameResidency::HostOnly)) == TrackingStatusCode::Ok);
    unsigned char surfaceValidity[2] = {1U, 0U};
    assert(surfaceFrame.storage().setTensor(SurfaceTensor::external(
               SurfaceAttributeKey::Validity,
               SurfaceScalarType::UInt8,
               SurfaceTensorShape::image(1, 2, 1),
               surfaceValidity,
               FrameResidency::HostOnly)) == TrackingStatusCode::Ok);

    SurfaceMapIntegrationRequest mapIntegrationRequest;
    mapIntegrationRequest.frame = &surfaceFrame;
    mapIntegrationRequest.poseValid = true;
    mapIntegrationRequest.frameToMapPose = Eigen::Matrix4f::Identity();
    mapIntegrationRequest.frameToMapPose(0, 3) = 10.0F;


    ContractRejectingSurfaceMap rejectingSurfaceMap;
    auto rejectingMapIntegrate = rejectingSurfaceMap.integrate(mapIntegrationRequest);
    assert(!rejectingMapIntegrate);
    assert(rejectingMapIntegrate.code == TrackingStatusCode::NotImplemented);
    assert(rejectingMapIntegrate.value.backendKind == SurfaceMapBackendKind::None);
    assert(rejectingMapIntegrate.value.frameId == 88);

    SurfaceMapReferenceRequest mapReferenceRequest;
    mapReferenceRequest.frameId = 88;
    mapReferenceRequest.referenceSource = ReferenceSource::TsdfRaycast;
    auto rejectingMapReference = rejectingSurfaceMap.buildReference(mapReferenceRequest);
    assert(!rejectingMapReference);
    assert(rejectingMapReference.code == TrackingStatusCode::NotImplemented);
    assert(rejectingMapReference.value.backendKind == SurfaceMapBackendKind::None);
    assert(rejectingMapReference.value.reference.source == ReferenceSource::None);
    PointCloudSurfaceMap pointCloudSurfaceMap;
    SurfaceMapIntegrationRequest missingFrameRequest = mapIntegrationRequest;
    missingFrameRequest.frame = nullptr;
    const auto missingFrameUpdate = pointCloudSurfaceMap.integrate(missingFrameRequest);
    assert(!missingFrameUpdate);
    assert(missingFrameUpdate.code == TrackingStatusCode::InvalidInput);
    assert(missingFrameUpdate.error.module == "PointCloudSurfaceMap");
    assert(missingFrameUpdate.error.reason == "surface map integration requires a frame");

    SurfaceMapIntegrationRequest invalidPoseRequest = mapIntegrationRequest;
    invalidPoseRequest.poseValid = false;
    const auto invalidPoseUpdate = pointCloudSurfaceMap.integrate(invalidPoseRequest);
    assert(!invalidPoseUpdate);
    assert(invalidPoseUpdate.code == TrackingStatusCode::InvalidInput);
    assert(invalidPoseUpdate.error.module == "PointCloudSurfaceMap");
    assert(invalidPoseUpdate.error.reason ==
           "surface map integration requires a valid frame-to-map pose");

    SurfaceFrame missingPositionsFrame;
    SurfaceMapIntegrationRequest missingPositionsRequest = mapIntegrationRequest;
    missingPositionsRequest.frame = &missingPositionsFrame;
    const auto missingPositionsUpdate = pointCloudSurfaceMap.integrate(missingPositionsRequest);
    assert(!missingPositionsUpdate);
    assert(missingPositionsUpdate.error.module == "PointCloudSurfaceMap");
    assert(missingPositionsUpdate.error.reason == "surface positions tensor is required");
    assert(pointCloudSurfaceMap.vertexCount() == 0U);
    assert(pointCloudSurfaceMap.integratedFrameCount() == 0);

    auto pointMapIntegrate = pointCloudSurfaceMap.integrate(mapIntegrationRequest);
    assert(pointMapIntegrate);
    assert(pointMapIntegrate.value.integrated);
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

    SurfaceFrame packedFrame;
    float packedPositions[] = {1.0F, 2.0F, 12.0F};
    unsigned char packedColors[] = {255U, 64U, 0U};
    const auto packedShape = SurfaceTensorShape::packed(1, 3);
    assert(packedFrame.storage().setTensor(SurfaceTensor::external(
               SurfaceAttributeKey::Positions, SurfaceScalarType::Float32,
               packedShape, packedPositions, FrameResidency::HostOnly)) == TrackingStatusCode::Ok);
    assert(packedFrame.storage().setTensor(SurfaceTensor::external(
               SurfaceAttributeKey::Colors, SurfaceScalarType::UInt8,
               packedShape, packedColors, FrameResidency::HostOnly)) == TrackingStatusCode::Ok);

    SurfaceMapIntegrationRequest packedRequest = mapIntegrationRequest;
    packedRequest.frame = &packedFrame;
    PointCloudSurfaceMap packedMap;
    const auto packedUpdate = packedMap.integrate(packedRequest);
    assert(packedUpdate && packedUpdate.value.integratedPointCount == 1U);
    const auto packedSnapshot = packedMap.snapshot();
    const Eigen::Vector3f expectedPackedPoint(11.0F, 2.0F, 12.0F);
    assert(packedSnapshot.vertices.size() == 1U);
    assert(packedSnapshot.vertices.front().isApprox(expectedPackedPoint));
    assert(packedSnapshot.colors.size() == 1U);
    assert(packedSnapshot.colors.front().isApprox(Eigen::Vector3f(1.0F, 64.0F / 255.0F, 0.0F)));
    assert(packedSnapshot.normals.size() == 1U && packedSnapshot.normals.front().isZero());
    const auto pointSet = packedMap.pointSetSnapshot(1U);
    assert(pointSet.vertices.size() == 1U);
    assert(pointSet.normals.size() == 1U && pointSet.normals.front().isZero());
    SurfaceCorrespondenceQuery packedQuery;
    packedQuery.mapPoint = expectedPackedPoint;
    packedQuery.maxDistanceMm = 0.5;
    const auto packedMatch = packedMap.queryCorrespondence(packedQuery);
    assert(packedMatch && packedMatch.value.found && !packedMatch.value.normalAvailable);

    PointCloudSurfaceMap boundedPointMap;
    boundedPointMap.setRetentionLimits(2U, 10U);
    SurfaceMapIntegrationRequest boundedRequest = mapIntegrationRequest;
    boundedRequest.frameToMapPose = Eigen::Matrix4f::Identity();
    boundedRequest.frameToMapPose(0, 3) = 10.0F;
    auto boundedFirst = boundedPointMap.integrate(boundedRequest);
    assert(boundedFirst);
    boundedRequest.frameToMapPose(0, 3) = 20.0F;
    auto boundedSecond = boundedPointMap.integrate(boundedRequest);
    assert(boundedSecond);
    boundedRequest.frameToMapPose(0, 3) = 30.0F;
    auto boundedThird = boundedPointMap.integrate(boundedRequest);
    assert(boundedThird);
    assert(boundedPointMap.integratedFrameCount() == 3);
    assert(boundedPointMap.vertexCount() == 2U);
    auto boundedSnapshot = boundedPointMap.snapshot();
    assert(boundedSnapshot.vertices.size() == 2U);
    assert(boundedSnapshot.vertices[0].isApprox(Eigen::Vector3f(20.0F, 0.0F, 0.0F)));
    assert(boundedSnapshot.vertices[1].isApprox(Eigen::Vector3f(30.0F, 0.0F, 0.0F)));
    SurfaceMapReferenceRequest evictedReferenceRequest = pointMapReferenceRequest;
    evictedReferenceRequest.frame = &surfaceFrame;
    evictedReferenceRequest.predictedPose = Eigen::Matrix4f::Identity();
    evictedReferenceRequest.predictedPose(0, 3) = 10.0F;
    evictedReferenceRequest.predictedPoseValid = true;
    auto evictedReference = boundedPointMap.buildReference(evictedReferenceRequest);
    assert(evictedReference);
    assert(evictedReference.value.reference.quality.validCount == 0);
    SurfaceMapReferenceRequest retainedReferenceRequest = evictedReferenceRequest;
    retainedReferenceRequest.predictedPose(0, 3) = 30.0F;
    auto boundedRetainedReference =
        boundedPointMap.buildReference(retainedReferenceRequest);
    assert(boundedRetainedReference);
    assert(boundedRetainedReference.value.reference.quality.validCount == 1);

    PointCloudSurfaceMap defaultWindowReferenceMap;
    PointCloudSurfaceMap defaultWindowFusionMap;
    TrackingFusionSurfaceMap defaultWindowSurfaceMap(
        defaultWindowReferenceMap,
        defaultWindowFusionMap);
    SurfaceMapIntegrationRequest defaultWindowRequest = mapIntegrationRequest;
    defaultWindowRequest.frameToMapPose = Eigen::Matrix4f::Identity();
    defaultWindowRequest.poseValid = true;
    for (int frameOffset = 0; frameOffset < 9; ++frameOffset) {
        defaultWindowRequest.frameToMapPose(0, 3) =
            static_cast<float>(frameOffset * 10);
        auto defaultWindowUpdate =
            defaultWindowSurfaceMap.integrate(defaultWindowRequest);
        assert(defaultWindowUpdate);
    }
    assert(defaultWindowReferenceMap.integratedFrameCount() == 9);
    assert(defaultWindowReferenceMap.vertexCount() == 8U);
    SurfaceMapReferenceRequest defaultWindowEvictedRequest =
        pointMapReferenceRequest;
    defaultWindowEvictedRequest.frame = &surfaceFrame;
    defaultWindowEvictedRequest.predictedPose = Eigen::Matrix4f::Identity();
    defaultWindowEvictedRequest.predictedPoseValid = true;
    auto defaultWindowEvictedReference =
        defaultWindowReferenceMap.buildReference(defaultWindowEvictedRequest);
    assert(defaultWindowEvictedReference);
    assert(defaultWindowEvictedReference.value.reference.quality.validCount == 0);
    SurfaceMapReferenceRequest defaultWindowRetainedRequest =
        defaultWindowEvictedRequest;
    defaultWindowRetainedRequest.predictedPose(0, 3) = 80.0F;
    auto defaultWindowRetainedReference =
        defaultWindowReferenceMap.buildReference(defaultWindowRetainedRequest);
    assert(defaultWindowRetainedReference);
    assert(defaultWindowRetainedReference.value.reference.quality.validCount == 1);

    PointCloudSurfaceMapSnapshot denseSnapshot;
    denseSnapshot.vertices = {
        Eigen::Vector3f(0.00F, 0.0F, 0.0F),
        Eigen::Vector3f(0.10F, 0.0F, 0.0F),
        Eigen::Vector3f(0.20F, 0.0F, 0.0F),
    };
    denseSnapshot.colors = {
        Eigen::Vector3f(0.8F, 0.8F, 0.8F),
        Eigen::Vector3f(0.8F, 0.8F, 0.8F),
        Eigen::Vector3f(0.8F, 0.8F, 0.8F),
    };
    denseSnapshot.normals = {
        Eigen::Vector3f(0.0F, 0.0F, 1.0F),
        Eigen::Vector3f(0.0F, 0.0F, 1.0F),
        Eigen::Vector3f(0.0F, 0.0F, 1.0F),
    };
    denseSnapshot.integratedFrameCount = 1;
    PointCloudSurfaceMap cappedVoxelMap;
    cappedVoxelMap.replaceWithSnapshot(std::move(denseSnapshot));
    cappedVoxelMap.setSpatialIndexVoxelSizeMm(1.0);
    cappedVoxelMap.setSpatialIndexMaxPointCount(10U);
    cappedVoxelMap.setSpatialIndexMaxPointsPerVoxel(1U);
    auto cappedNearest = cappedVoxelMap.findNearest(Eigen::Vector3f(0.15F, 0.0F, 0.0F), 1.0);
    assert(cappedNearest.found);
    assert(cappedNearest.candidateCount == 1U);
    const auto cappedStats = cappedVoxelMap.spatialIndexStats();
    assert(cappedStats.indexedPointCount == 1U);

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
    gatedRequest.frameToMapPose(0, 3) = 3.0F;
    gatedRequest.poseUpdateTranslationMm = 20.0;
    gatedRequest.alignmentLargeUpdateRecovery = true;
    auto recoveredLargeUpdateFusion = gatedFusionMap.integrate(gatedRequest);
    assert(recoveredLargeUpdateFusion);
    assert(gatedFusionBackend.integratedFrameCount() == 3);
    assert(gatedFusionMap.fusionEligibilitySummary().largePoseUpdateRecoveryCount == 1);

}

} // namespace aidite::slam::tracking_v3::tests
