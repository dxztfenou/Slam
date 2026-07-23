#include "TrackingV3SurfaceAdapterContract.h"

#include "TrackingV3/Preprocess/SurfaceFrameIslandFilter.h"
#include "TrackingV3/Surface/LegacyPointImageSurfaceAdapter.h"
#include "TrackingV3/Surface/LegacyPointImageTensorBuilder.h"
#include "TrackingV3/Surface/LegacyRangeImageSurfaceAdapter.h"
#include "TrackingV3/Surface/SurfaceFrame.h"
#include "TrackingV3/Surface/SurfaceTensor.h"
#include "TrackingV3/Surface/SurfaceView.h"

#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace aidite::slam::tracking_v3::tests {

void runTrackingV3SurfaceAdapterContract()
{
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

    SurfaceFrameDescriptor legacyPointImageTensorDescriptor;
    legacyPointImageTensorDescriptor.frameId = 90;
    legacyPointImageTensorDescriptor.extent.width = 2;
    legacyPointImageTensorDescriptor.extent.height = 1;
    legacyPointImageTensorDescriptor.extent.packedCount = 2;
    legacyPointImageTensorDescriptor.camera.fx = 100.0;
    legacyPointImageTensorDescriptor.camera.fy = 100.0;
    legacyPointImageTensorDescriptor.camera.cx = 0.5;
    legacyPointImageTensorDescriptor.camera.cy = 0.0;
    legacyPointImageTensorDescriptor.camera.valid = true;
    legacyPointImageTensorDescriptor.residency = FrameResidency::HostOnly;
    SurfaceFrame legacyPointImageTensorFrame(legacyPointImageTensorDescriptor);
    float legacyPointImagePositions[6] = {
        1.0F, 2.0F, 30.0F,
        4.0F, 5.0F, 40.0F};
    float legacyPointImageNormals[6] = {
        1.0F, 0.0F, 0.0F,
        0.0F, 0.0F, 0.0F};
    unsigned char legacyPointImageColors[6] = {
        11U, 22U, 33U,
        44U, 55U, 66U};
    unsigned char legacyPointImageValidity[2] = {1U, 1U};
    (void)legacyPointImageTensorFrame.storage().setTensor(
        SurfaceTensor::external(SurfaceAttributeKey::Positions,
                                SurfaceScalarType::Float32,
                                SurfaceTensorShape::image(1, 2, 3),
                                legacyPointImagePositions,
                                FrameResidency::HostOnly));
    (void)legacyPointImageTensorFrame.storage().setTensor(
        SurfaceTensor::external(SurfaceAttributeKey::Normals,
                                SurfaceScalarType::Float32,
                                SurfaceTensorShape::image(1, 2, 3),
                                legacyPointImageNormals,
                                FrameResidency::HostOnly));
    (void)legacyPointImageTensorFrame.storage().setTensor(
        SurfaceTensor::external(SurfaceAttributeKey::Colors,
                                SurfaceScalarType::UInt8,
                                SurfaceTensorShape::image(1, 2, 3),
                                legacyPointImageColors,
                                FrameResidency::HostOnly));
    (void)legacyPointImageTensorFrame.storage().setTensor(
        SurfaceTensor::external(SurfaceAttributeKey::Validity,
                                SurfaceScalarType::UInt8,
                                SurfaceTensorShape::image(1, 2, 1),
                                legacyPointImageValidity,
                                FrameResidency::HostOnly));
    LegacyPointImageTensorBuildOptions legacyPointImageTensorOptions;
    auto legacyPointImageTensorBuild =
        buildLegacyPointImageFromSurfaceTensor(legacyPointImageTensorFrame,
                                               legacyPointImageTensorOptions);
    assert(legacyPointImageTensorBuild);
    assert(legacyPointImageTensorBuild.value.validPointCount == 1);
    assert(legacyPointImageTensorBuild.value.pointImage.count_vaildNum() == 1);
    assert(legacyPointImageTensorBuild.value.pointImage.is_enable_vColor());
    assert(legacyPointImageTensorBuild.value.pointImage.get_vCoord(0).z() == 30.0F);
    assert(legacyPointImageTensorBuild.value.pointImage.get_vNrv(0).z() == 0.0F);
    assert(legacyPointImageTensorBuild.value.pointImage.get_vColor(0) ==
           Eigen::Vector3f(11.0F, 22.0F, 33.0F));
    assert(legacyPointImageTensorBuild.value.pointImage.get_vCoord(1).norm() < 1.0e-6F);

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

    SurfaceFrameIslandFilterInput missingIslandPositionsInput = islandFilterInput;
    missingIslandPositionsInput.positions = nullptr;
    auto missingIslandPositions =
        filterSurfaceFrameIslands(missingIslandPositionsInput);
    assert(!missingIslandPositions);
    assert(missingIslandPositions.code == TrackingStatusCode::InvalidInput);
    assert(missingIslandPositions.error.module == "SurfaceFrameIslandFilter");
    assert(missingIslandPositions.value.status == TrackingStatusCode::NotImplemented);
    assert(missingIslandPositions.value.width == 0);
    assert(missingIslandPositions.value.height == 0);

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
    assert(adaptedPointSurface.value.source().legacyPointImageFrame == &legacyPointImageToken);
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
}

} // namespace aidite::slam::tracking_v3::tests
