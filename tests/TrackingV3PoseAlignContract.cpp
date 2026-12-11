#include "TrackingV3PoseAlignContract.h"

#include "DataStructures/PointImage.h"
#include "TrackingV3/Align/PriorPoseFineAligner.h"
#include "TrackingV3/Init/HighestConfidencePoseInitializer.h"
#include "TrackingV3/Map/LegacyOctreeTsdfBackend.h"
#include "TrackingV3/Map/PointCloudSurfaceMap.h"
#include "TrackingV3/Pose/SequentialSurfacePoseProvider.h"
#include "TrackingV3/Prior/DiagnosticMotionPriorEstimator.h"
#include "TrackingV3/Prior/KinematicTrajectoryFilter.h"
#include "TrackingV3/Prior/LkMotionPriorEstimator.h"
#include "TrackingV3/Prior/MotionPriorEstimator.h"
#include "TrackingV3/Prior/SequentialMotionPriorEstimator.h"
#include "TrackingV3/Reference/MatureSurfaceAnchorIndex.h"
#include "TrackingV3/Surface/SurfaceFrame.h"
#include "TrackingV3/Surface/SurfaceTensor.h"

#ifdef NDEBUG
#undef NDEBUG
#endif
#include <algorithm>
#include <Eigen/Geometry>
#include <cassert>
#include <cmath>
#include <cstddef>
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

class ConstantVelocityMotionPriorEstimator final : public MotionPriorEstimator {
public:
    TrackingResult<MotionPriorCandidateSet> estimate(const MotionPriorRequest&) override
    {
        MotionPriorCandidate candidate;
        candidate.source = MotionPriorSource::ConstantVelocity;
        candidate.pose = Eigen::Matrix4f::Identity();
        candidate.poseValid = true;
        candidate.confidence = 0.20;
        return TrackingResult<MotionPriorCandidateSet>::success({candidate});
    }

    TrackingStatusCode notifyFrameAccepted(const SurfaceFrame& frame,
                                           const Eigen::Matrix4f& frameToMapPose) override
    {
        (void)frame;
        (void)frameToMapPose;
        ++acceptedNotifications;
        return TrackingStatusCode::Ok;
    }

    int acceptedNotifications = 0;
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

void buildProjectiveSurfaceFrame(TestOrderedSurfaceFrame& target,
                                 int frameId,
                                 int width,
                                 int height,
                                 const Eigen::Vector3f& currentToReferenceTranslation)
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
                           1U);

    SurfaceCameraModel camera;
    camera.fx = 100.0;
    camera.fy = 100.0;
    camera.cx = static_cast<double>(width - 1) * 0.5;
    camera.cy = static_cast<double>(height - 1) * 0.5;
    camera.valid = true;

    for (int v = 0; v < height; ++v) {
        for (int u = 0; u < width; ++u) {
            const std::size_t pointBase =
                (static_cast<std::size_t>(v) * static_cast<std::size_t>(width) +
                 static_cast<std::size_t>(u)) *
                3U;
            const float z = 52.0F + static_cast<float>((u + 2 * v) % 9) * 0.03F;
            const Eigen::Vector3f referencePoint(
                static_cast<float>((static_cast<double>(u) - camera.cx) *
                                   static_cast<double>(z) / camera.fx),
                static_cast<float>((static_cast<double>(v) - camera.cy) *
                                   static_cast<double>(z) / camera.fy),
                z);
            const Eigen::Vector3f framePoint =
                referencePoint - currentToReferenceTranslation;

            target.positions[pointBase] = framePoint.x();
            target.positions[pointBase + 1U] = framePoint.y();
            target.positions[pointBase + 2U] = framePoint.z();
            target.normals[pointBase] = 0.0F;
            target.normals[pointBase + 1U] = 0.0F;
            target.normals[pointBase + 2U] = 1.0F;
            const unsigned char value = static_cast<unsigned char>(
                40U + static_cast<unsigned int>((u * 3 + v * 5) % 180));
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
    descriptor.camera = camera;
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

void buildCoarseParticleSurfaceFrame(TestOrderedSurfaceFrame& target,
                                     int frameId,
                                     int width,
                                     int height,
                                     const Eigen::Vector3f& currentToReferenceTranslation)
{
    target.positions.assign(static_cast<std::size_t>(width) *
                                static_cast<std::size_t>(height) * 3U,
                            0.0F);
    target.normals.assign(static_cast<std::size_t>(width) *
                              static_cast<std::size_t>(height) * 3U,
                          0.0F);
    target.validity.assign(static_cast<std::size_t>(width) *
                               static_cast<std::size_t>(height),
                           1U);

    SurfaceCameraModel camera;
    camera.fx = 120.0;
    camera.fy = 120.0;
    camera.cx = static_cast<double>(width - 1) * 0.5;
    camera.cy = static_cast<double>(height - 1) * 0.5;
    camera.valid = true;

    for (int v = 0; v < height; ++v) {
        for (int u = 0; u < width; ++u) {
            const float du = static_cast<float>(u) -
                             static_cast<float>(camera.cx);
            const float dv = static_cast<float>(v) -
                             static_cast<float>(camera.cy);
            const float z = 50.0F +
                            0.006F * du * du +
                            0.004F * dv * dv +
                            0.08F * std::sin(0.31F * du) +
                            0.06F * std::cos(0.23F * dv);
            const Eigen::Vector3f referencePoint(
                static_cast<float>(static_cast<double>(du) *
                                   static_cast<double>(z) / camera.fx),
                static_cast<float>(static_cast<double>(dv) *
                                   static_cast<double>(z) / camera.fy),
                z);
            const Eigen::Vector3f normal =
                Eigen::Vector3f(-0.012F * du - 0.0248F * std::cos(0.31F * du),
                                -0.008F * dv + 0.0138F * std::sin(0.23F * dv),
                                1.0F)
                    .normalized();
            const Eigen::Vector3f framePoint =
                referencePoint - currentToReferenceTranslation;
            const std::size_t pointBase =
                (static_cast<std::size_t>(v) * static_cast<std::size_t>(width) +
                 static_cast<std::size_t>(u)) *
                3U;
            target.positions[pointBase] = framePoint.x();
            target.positions[pointBase + 1U] = framePoint.y();
            target.positions[pointBase + 2U] = framePoint.z();
            target.normals[pointBase] = normal.x();
            target.normals[pointBase + 1U] = normal.y();
            target.normals[pointBase + 2U] = normal.z();
        }
    }

    SurfaceFrameDescriptor descriptor;
    descriptor.frameId = frameId;
    descriptor.extent.width = width;
    descriptor.extent.height = height;
    descriptor.extent.packedCount = width * height;
    descriptor.camera = camera;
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
        SurfaceAttributeKey::Validity,
        SurfaceScalarType::UInt8,
        SurfaceTensorShape::image(height, width, 1),
        target.validity.data(),
        FrameResidency::HostOnly));
    assert(target.frame.captureStorage(
               std::shared_ptr<const void>(&target, [](const void*) noexcept {})) ==
           TrackingStatusCode::Ok);
}

void buildStableLegacyIcpSurfaceFrame(
    TestOrderedSurfaceFrame& target,
    int frameId,
    int width,
    int height,
    const Eigen::Vector3f& currentToReferenceTranslation)
{
    target.positions.assign(static_cast<std::size_t>(width) *
                                static_cast<std::size_t>(height) * 3U,
                            0.0F);
    target.normals.assign(static_cast<std::size_t>(width) *
                              static_cast<std::size_t>(height) * 3U,
                          0.0F);
    target.validity.assign(static_cast<std::size_t>(width) *
                               static_cast<std::size_t>(height),
                           1U);

    SurfaceCameraModel camera;
    camera.fx = 180.0;
    camera.fy = 180.0;
    camera.cx = static_cast<double>(width - 1) * 0.5;
    camera.cy = static_cast<double>(height - 1) * 0.5;
    camera.valid = true;

    for (int v = 0; v < height; ++v) {
        for (int u = 0; u < width; ++u) {
            const float du = static_cast<float>(u) -
                             static_cast<float>(camera.cx);
            const float dv = static_cast<float>(v) -
                             static_cast<float>(camera.cy);
            const float wave = 2.6F * std::sin(0.12F * du) *
                               std::cos(0.15F * dv);
            const float z = 72.0F + 0.030F * du * du +
                            0.045F * dv * dv + wave;
            const Eigen::Vector3f referencePoint(
                static_cast<float>(static_cast<double>(du) *
                                   static_cast<double>(z) / camera.fx),
                static_cast<float>(static_cast<double>(dv) *
                                   static_cast<double>(z) / camera.fy),
                z);
            const float dzdu =
                0.060F * du +
                0.312F * std::cos(0.12F * du) * std::cos(0.15F * dv);
            const float dzdv =
                0.090F * dv -
                0.390F * std::sin(0.12F * du) * std::sin(0.15F * dv);
            const Eigen::Vector3f normal =
                Eigen::Vector3f(-dzdu, -dzdv, 1.0F).normalized();
            const Eigen::Vector3f framePoint =
                referencePoint - currentToReferenceTranslation;
            const std::size_t pointBase =
                (static_cast<std::size_t>(v) * static_cast<std::size_t>(width) +
                 static_cast<std::size_t>(u)) *
                3U;
            target.positions[pointBase] = framePoint.x();
            target.positions[pointBase + 1U] = framePoint.y();
            target.positions[pointBase + 2U] = framePoint.z();
            target.normals[pointBase] = normal.x();
            target.normals[pointBase + 1U] = normal.y();
            target.normals[pointBase + 2U] = normal.z();
        }
    }

    SurfaceFrameDescriptor descriptor;
    descriptor.frameId = frameId;
    descriptor.extent.width = width;
    descriptor.extent.height = height;
    descriptor.extent.packedCount = width * height;
    descriptor.camera = camera;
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
        SurfaceAttributeKey::Validity,
        SurfaceScalarType::UInt8,
        SurfaceTensorShape::image(height, width, 1),
        target.validity.data(),
        FrameResidency::HostOnly));
    assert(target.frame.captureStorage(
               std::shared_ptr<const void>(&target, [](const void*) noexcept {})) ==
           TrackingStatusCode::Ok);
}

PointImage makeLegacyPointImageFromTestFrame(
    const TestOrderedSurfaceFrame& source,
    int sampleX = 1,
    int sampleY = 1)
{
    const int width = source.frame.extent().width;
    const int height = source.frame.extent().height;
    const SurfaceCameraModel& camera = source.frame.camera();
    PointImage image;
    image.ini(width,
              height,
              CameraInParam(camera.fx, camera.fy, camera.cx, camera.cy),
              sampleX,
              sampleY,
              Eigen::Vector2f(-0.5F, -0.5F));
    image.enable_vFlag();
    image.enable_vWeight();
    image.enable_vNormal();
    image.set_id(source.frame.frameId());

    for (int pointId = 0; pointId < width * height; ++pointId) {
        if (source.validity[static_cast<std::size_t>(pointId)] == 0U) {
            continue;
        }
        const std::size_t base = static_cast<std::size_t>(pointId) * 3U;
        image.set_vCoord(
            pointId,
            Eigen::Vector3f(source.positions[base],
                            source.positions[base + 1U],
                            source.positions[base + 2U]));
        image.set_vNrv(
            pointId,
            Eigen::Vector3f(source.normals[base],
                            source.normals[base + 1U],
                            source.normals[base + 2U]));
        image.set_vWeight(pointId, 1.0F);
    }

    return image;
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


void checkWorkCenterPredictionAndMatureAnchors()
{
    const Eigen::Vector3f center(0.0F, 0.0F, 120.0F);
    KinematicTrajectoryFilter filter;
    KinematicTrajectoryFilter repeated;
    Eigen::Matrix4f pose = Eigen::Matrix4f::Identity();
    for (int id = 0; id < 8; ++id) {
        // Rotate about the tooth rather than translating the work center with the camera.
        const auto r = Eigen::AngleAxisf(0.04F * id, Eigen::Vector3f::UnitY()).toRotationMatrix();
        pose.topLeftCorner<3, 3>() = r;
        pose.topRightCorner<3, 1>() = center - r * center + Eigen::Vector3f(0.6F * id, 0.F, 0.F);
        filter.observe(id, pose, center, 0.1, 0.8);
        repeated.observe(id, pose, center, 0.1, 0.8);
    }
    const auto prediction = filter.predict(8, center);
    assert(prediction.continuous());
    assert(prediction.pose == repeated.predict(8, center).pose);
    assert(prediction.innovationSquared(prediction.pose) < 1e-8);
    assert(prediction.withinMotionEnvelope(prediction.pose));
    assert((prediction.pose.topRightCorner<3, 1>() - pose.topRightCorner<3, 1>()).norm() > 3.0F);
    auto jump = prediction.pose;
    jump(0, 3) += 10.0F;
    assert(!prediction.withinMotionEnvelope(jump));
    assert(prediction.needsCompetingSeed(jump));
    assert(filter.predict(12, center).pose == pose);
    Eigen::Matrix4f correction = Eigen::Matrix4f::Identity();
    correction.topLeftCorner<3, 3>() = Eigen::AngleAxisf(0.2F, Eigen::Vector3f::UnitX()).toRotationMatrix();
    correction(0, 3) = 5.F;
    filter.applyWorldCorrection(correction);
    assert(filter.predict(8, center).pose.isApprox(correction * prediction.pose, 1e-5F));
    filter.observe(20, jump, center, 0.10, 0.7);
    assert(filter.predict(21, center).pose.isApprox(jump, 1e-5F));

    AnchorSurfaceSamples surface;
    surface.xyz.resize(3 * 140);
    surface.normals.resize(3 * 140);
    surface.center = center;
    surface.normal = -Eigen::Vector3f::UnitZ();
    MatureSurfaceAnchorIndex index;
    const Eigen::Matrix4f identity = Eigen::Matrix4f::Identity();
    auto nearby = identity;
    nearby(0, 3) = 3.0F;
    index.insert(10, 1, nearby, surface);
    index.insert(50, 2, identity, surface);
    assert(index.size() == 2U);
    assert(index.query(69, identity, surface).empty());
    const auto eligible = index.query(70, identity, surface);
    assert(eligible.size() == 1U && eligible.front()->frameId == 10);
    const auto both = index.query(110, identity, surface);
    assert(both.size() == 2U && both.front()->frameId == 50);
    auto moved = identity;
    moved(0, 3) = 20.F;
    index.updatePoses(2, identity, {{1, moved}});
    index.updatePoses(1, identity, {{1, identity}});
    assert(index.query(70, identity, surface).empty());
    const auto corrected = index.query(70, moved, surface);
    assert(corrected.size() == 1U && corrected.front()->frameId == 10);
}

} // namespace

void runTrackingV3PoseAlignContract()
{
    checkWorkCenterPredictionAndMatureAnchors();
    TestOrderedSurfaceFrame lkPreviousFrame;
    TestOrderedSurfaceFrame lkCurrentFrame;
    const Eigen::Vector3f currentToPreviousTranslation(2.0F, 0.0F, 0.0F);
    buildShiftedLkSurfaceFrame(lkPreviousFrame,
                               201,
                               48,
                               48,
                               0,
                               Eigen::Vector3f::Zero());
    buildShiftedLkSurfaceFrame(lkCurrentFrame,
                               202,
                               48,
                               48,
                               2,
                               currentToPreviousTranslation);
    SequentialSurfacePoseProviderOptions poseOptions;
    poseOptions.minCorrespondences = 8;
    poseOptions.maxLkFeatures = 300;
    poseOptions.maxForwardBackwardErrorPx = 2.5;
    SequentialSurfacePoseProvider poseProvider(poseOptions);
    auto firstPose = poseProvider.estimate({&lkPreviousFrame.frame});
    assert(firstPose);
    assert(firstPose.value.poseValid);
    assert(firstPose.value.frameToMapPose.isApprox(Eigen::Matrix4f::Identity()));
    assert(poseProvider.notifyFrameAccepted(lkPreviousFrame.frame,
                                            firstPose.value.frameToMapPose) ==
           TrackingStatusCode::Ok);
    auto secondPose = poseProvider.estimate({&lkCurrentFrame.frame});
    assert(secondPose);
    assert(secondPose.value.poseValid);
    assert(secondPose.value.priorSource == MotionPriorSource::Lk);
    assert(secondPose.value.correspondenceCount >= poseOptions.minCorrespondences);
    assert(std::abs(secondPose.value.frameToMapPose(0, 3) -
                    currentToPreviousTranslation.x()) < 0.35F);
    assert(poseProvider.summary().processedFrameCount == 2);
    assert(poseProvider.summary().lkAcceptedFrameCount == 1);
    assert(poseProvider.summary().orderedRigidFallbackFrameCount == 0);
    assert(poseProvider.summary().constantVelocityFallbackFrameCount == 0);
    assert(poseProvider.summary().centroidFallbackFrameCount == 0);

    TestOrderedSurfaceFrame fallbackPreviousFrame;
    TestOrderedSurfaceFrame fallbackCurrentFrame;
    buildShiftedLkSurfaceFrame(fallbackPreviousFrame,
                               211,
                               48,
                               48,
                               0,
                               Eigen::Vector3f::Zero());
    buildShiftedLkSurfaceFrame(fallbackCurrentFrame,
                               212,
                               48,
                               48,
                               0,
                               Eigen::Vector3f(24.0F, 0.0F, 0.0F));
    std::fill(fallbackPreviousFrame.colors.begin(), fallbackPreviousFrame.colors.end(), 25U);
    std::fill(fallbackCurrentFrame.colors.begin(), fallbackCurrentFrame.colors.end(), 25U);
    SequentialSurfacePoseProvider fallbackPoseProvider(poseOptions);
    auto fallbackFirstPose = fallbackPoseProvider.estimate({&fallbackPreviousFrame.frame});
    assert(fallbackFirstPose);
    assert(fallbackPoseProvider.notifyFrameAccepted(fallbackPreviousFrame.frame,
                                                    fallbackFirstPose.value.frameToMapPose) ==
           TrackingStatusCode::Ok);
    auto fallbackSecondPose = fallbackPoseProvider.estimate({&fallbackCurrentFrame.frame});
    assert(fallbackSecondPose);
    assert(fallbackSecondPose.value.priorSource == MotionPriorSource::ConstantVelocity);
    assert(std::abs(fallbackSecondPose.value.frameToMapPose(0, 3)) < 0.01F);
    assert(fallbackPoseProvider.summary().orderedRigidFallbackFrameCount == 0);
    assert(fallbackPoseProvider.summary().constantVelocityFallbackFrameCount == 1);

    TestOrderedSurfaceFrame particlePreviousFrame;
    TestOrderedSurfaceFrame particleCurrentFrame;
    const Eigen::Vector3f particleCurrentToPrevious(1.6F, 0.25F, 0.0F);
    buildProjectiveSurfaceFrame(particlePreviousFrame,
                                216,
                                32,
                                28,
                                Eigen::Vector3f::Zero());
    buildProjectiveSurfaceFrame(particleCurrentFrame,
                                217,
                                32,
                                28,
                                particleCurrentToPrevious);
    for (int v = 0; v < 28; ++v) {
        for (int u = 0; u < 32; ++u) {
            const std::size_t base =
                (static_cast<std::size_t>(v) * 32U + static_cast<std::size_t>(u)) * 3U;
            const Eigen::Vector3f normal =
                Eigen::Vector3f((static_cast<float>(u) - 15.5F) * -0.018F,
                                (static_cast<float>(v) - 13.5F) * -0.022F,
                                1.0F)
                    .normalized();
            particlePreviousFrame.normals[base] = normal.x();
            particlePreviousFrame.normals[base + 1U] = normal.y();
            particlePreviousFrame.normals[base + 2U] = normal.z();
            particleCurrentFrame.normals[base] = normal.x();
            particleCurrentFrame.normals[base + 1U] = normal.y();
            particleCurrentFrame.normals[base + 2U] = normal.z();
        }
    }
    SequentialSurfacePoseProviderOptions particlePoseOptions = poseOptions;
    particlePoseOptions.useLegacyParticleFallback = true;
    particlePoseOptions.minCorrespondences = 100000;
    particlePoseOptions.legacyParticlePointSampleCount = 600;
    particlePoseOptions.legacyParticleCodeNum = 1;
    particlePoseOptions.maxAcceptedStepTranslationMm = 8.0;
    particlePoseOptions.maxAcceptedStepRotationRad = 0.5;
    SequentialSurfacePoseProvider particlePoseProvider(particlePoseOptions);
    auto particleFirstPose = particlePoseProvider.estimate({&particlePreviousFrame.frame});
    assert(particleFirstPose);
    assert(particlePoseProvider.notifyFrameAccepted(
               particlePreviousFrame.frame,
               particleFirstPose.value.frameToMapPose) == TrackingStatusCode::Ok);
    auto particleSecondPose =
        particlePoseProvider.estimate({&particleCurrentFrame.frame});
    assert(particleSecondPose);
    assert(particleSecondPose.value.priorSource == MotionPriorSource::ParticleFallback);
    assert(particleSecondPose.value.poseValid);
    assert(particlePoseProvider.summary().legacyParticleFallbackFrameCount == 1);
    assert(particlePoseProvider.summary().constantVelocityFallbackFrameCount == 0);
    assert(particleSecondPose.value.correspondenceCount > 0);

    SequentialSurfacePoseProviderOptions arbitratedPoseOptions = particlePoseOptions;
    arbitratedPoseOptions.minCorrespondences = 8;
    arbitratedPoseOptions.largeLkStepParticleFallbackThresholdMm = 0.5;
    SequentialSurfacePoseProvider arbitratedPoseProvider(arbitratedPoseOptions);
    auto arbitratedFirstPose =
        arbitratedPoseProvider.estimate({&particlePreviousFrame.frame});
    assert(arbitratedFirstPose);
    assert(arbitratedPoseProvider.notifyFrameAccepted(
               particlePreviousFrame.frame,
               arbitratedFirstPose.value.frameToMapPose) == TrackingStatusCode::Ok);
    auto arbitratedSecondPose =
        arbitratedPoseProvider.estimate({&particleCurrentFrame.frame});
    assert(arbitratedSecondPose);
    assert(arbitratedSecondPose.value.priorSource ==
           MotionPriorSource::ParticleFallback);
    assert(arbitratedPoseProvider.summary().legacyParticleFallbackFrameCount == 1);
    assert(arbitratedPoseProvider.summary().constantVelocityFallbackFrameCount == 0);

    SequentialSurfacePoseProvider candidatePoseProvider(arbitratedPoseOptions);
    auto candidateFirstPose =
        candidatePoseProvider.estimate({&particlePreviousFrame.frame});
    assert(candidateFirstPose);
    assert(candidatePoseProvider.notifyFrameAccepted(
               particlePreviousFrame.frame,
               candidateFirstPose.value.frameToMapPose) == TrackingStatusCode::Ok);
    auto arbitratedCandidates =
        candidatePoseProvider.estimateCandidates({&particleCurrentFrame.frame});
    assert(arbitratedCandidates);
    bool sawLkCandidate = false;
    bool sawParticleCandidate = false;
    for (const auto& candidate : arbitratedCandidates.value) {
        sawLkCandidate =
            sawLkCandidate || candidate.priorSource == MotionPriorSource::Lk;
        sawParticleCandidate =
            sawParticleCandidate ||
            candidate.priorSource == MotionPriorSource::ParticleFallback;
    }
    assert(sawLkCandidate);
    assert(sawParticleCandidate);
    assert(candidatePoseProvider.summary().legacyParticleFallbackFrameCount == 1);
    assert(candidatePoseProvider.summary().constantVelocityFallbackFrameCount == 0);

    TestOrderedSurfaceFrame transientFrame0;
    TestOrderedSurfaceFrame transientFrame1;
    TestOrderedSurfaceFrame transientFrame2;
    SequentialSurfacePoseProviderOptions transientPoseOptions = poseOptions;
    transientPoseOptions.maxRawPairDistanceMm = 3.0;
    transientPoseOptions.advanceTransientStateOnEstimate = true;
    buildShiftedLkSurfaceFrame(transientFrame0,
                               221,
                               48,
                               48,
                               0,
                               Eigen::Vector3f::Zero());
    buildShiftedLkSurfaceFrame(transientFrame1,
                               222,
                               48,
                               48,
                               2,
                               Eigen::Vector3f(2.0F, 0.0F, 0.0F));
    buildShiftedLkSurfaceFrame(transientFrame2,
                               223,
                               48,
                               48,
                               4,
                               Eigen::Vector3f(4.0F, 0.0F, 0.0F));
    SequentialSurfacePoseProvider transientPoseProvider(transientPoseOptions);
    auto transientFirstPose = transientPoseProvider.estimate({&transientFrame0.frame});
    assert(transientFirstPose);
    assert(transientPoseProvider.notifyFrameAccepted(
               transientFrame0.frame,
               transientFirstPose.value.frameToMapPose) == TrackingStatusCode::Ok);
    auto transientRejectedPose = transientPoseProvider.estimate({&transientFrame1.frame});
    assert(transientRejectedPose);
    assert(transientRejectedPose.value.priorSource == MotionPriorSource::Lk);
    assert(std::abs(transientRejectedPose.value.frameToMapPose(0, 3) - 2.0F) < 0.35F);
    auto transientNextPose = transientPoseProvider.estimate({&transientFrame2.frame});
    assert(transientNextPose);
    assert(transientNextPose.value.priorSource == MotionPriorSource::Lk);
    assert(std::abs(transientNextPose.value.frameToMapPose(0, 3) - 4.0F) < 0.35F);

    SequentialSurfacePoseProviderOptions trackingOnlyPoseOptions = poseOptions;
    trackingOnlyPoseOptions.maxRawPairDistanceMm = 3.0;
    trackingOnlyPoseOptions.maxAcceptedStepTranslationMm = 3.0;
    trackingOnlyPoseOptions.useTrackingOnlyPriorChain = true;
    trackingOnlyPoseOptions.advanceTransientStateOnEstimate = false;
    SequentialSurfacePoseProvider trackingOnlyPoseProvider(trackingOnlyPoseOptions);
    auto trackingOnlyFirst =
        trackingOnlyPoseProvider.estimateCandidates({&transientFrame0.frame});
    assert(trackingOnlyFirst);
    assert(trackingOnlyFirst.value.size() == 1);
    assert(trackingOnlyPoseProvider.notifyFrameAccepted(
               transientFrame0.frame,
               trackingOnlyFirst.value.front().frameToMapPose) ==
           TrackingStatusCode::Ok);
    auto trackingOnlyRejected =
        trackingOnlyPoseProvider.estimateCandidates({&transientFrame1.frame});
    assert(trackingOnlyRejected);
    assert(!trackingOnlyRejected.value.empty());
    assert(std::abs(trackingOnlyRejected.value.front().frameToMapPose(0, 3) -
                    2.0F) < 0.35F);
    auto trackingOnlyNext =
        trackingOnlyPoseProvider.estimateCandidates({&transientFrame2.frame});
    assert(trackingOnlyNext);
    assert(trackingOnlyNext.value.size() >= 2);
    bool sawAcceptedChainCandidate = false;
    bool sawTrackingOnlyCandidate = false;
    for (const auto& candidate : trackingOnlyNext.value) {
        if (!candidate.trackingOnlyChain &&
            std::abs(candidate.frameToMapPose(0, 3)) < 0.35F) {
            sawAcceptedChainCandidate = true;
        }
        if (candidate.trackingOnlyChain &&
            std::abs(candidate.frameToMapPose(0, 3) - 4.0F) < 0.35F) {
            sawTrackingOnlyCandidate = true;
        }
    }
    assert(sawAcceptedChainCandidate);
    assert(sawTrackingOnlyCandidate);
    assert(trackingOnlyPoseProvider.summary().trackingOnlyPriorChainFrameCount >= 1);

    SequentialSurfacePoseProvider priorPoseProvider(poseOptions);
    SequentialMotionPriorEstimator sequentialPrior(priorPoseProvider);
    MotionPriorRequest sequentialPriorRequest;
    sequentialPriorRequest.frameId = lkPreviousFrame.frame.frameId();
    sequentialPriorRequest.frame = &lkPreviousFrame.frame;
    auto firstPrior = sequentialPrior.estimate(sequentialPriorRequest);
    assert(firstPrior);
    assert(firstPrior.value.size() == 1);
    assert(firstPrior.value.front().source == MotionPriorSource::ConstantVelocity);
    assert(firstPrior.value.front().poseValid);
    assert(sequentialPrior.notifyFrameAccepted(lkPreviousFrame.frame,
                                               firstPrior.value.front().pose) ==
           TrackingStatusCode::Ok);
    sequentialPriorRequest.frameId = lkCurrentFrame.frame.frameId();
    sequentialPriorRequest.frame = &lkCurrentFrame.frame;
    auto secondPrior = sequentialPrior.estimate(sequentialPriorRequest);
    assert(secondPrior);
    assert(secondPrior.value.size() == 1);
    assert(secondPrior.value.front().source == MotionPriorSource::Lk);
    assert(secondPrior.value.front().correspondenceCount >= poseOptions.minCorrespondences);

    SequentialSurfacePoseProvider noLkPriorPoseProvider(poseOptions);
    SequentialMotionPriorEstimator noLkSequentialPrior(noLkPriorPoseProvider);
    MotionPriorRequest noLkPriorRequest;
    noLkPriorRequest.frameId = lkPreviousFrame.frame.frameId();
    noLkPriorRequest.frame = &lkPreviousFrame.frame;
    auto noLkFirstPrior = noLkSequentialPrior.estimate(noLkPriorRequest);
    assert(noLkFirstPrior);
    assert(noLkFirstPrior.value.size() == 1);
    assert(noLkSequentialPrior.notifyFrameAccepted(
               lkPreviousFrame.frame,
               noLkFirstPrior.value.front().pose) == TrackingStatusCode::Ok);
    noLkPriorRequest.frameId = lkCurrentFrame.frame.frameId();
    noLkPriorRequest.frame = &lkCurrentFrame.frame;
    noLkPriorRequest.useLkCandidate = false;
    noLkPriorRequest.allowParticleFallback = false;
    auto noLkSecondPrior = noLkSequentialPrior.estimate(noLkPriorRequest);
    assert(noLkSecondPrior);
    assert(noLkSecondPrior.value.size() >= 2);
    bool sawNoLkConstantVelocityPrior = false;
    bool sawNoLkCentroidPrior = false;
    for (const auto& candidate : noLkSecondPrior.value) {
        sawNoLkConstantVelocityPrior =
            sawNoLkConstantVelocityPrior ||
            candidate.source == MotionPriorSource::ConstantVelocity;
        sawNoLkCentroidPrior =
            sawNoLkCentroidPrior ||
            candidate.source == MotionPriorSource::SurfaceCentroid;
    }
    assert(sawNoLkConstantVelocityPrior);
    assert(sawNoLkCentroidPrior);
    assert(noLkPriorPoseProvider.summary().lkAcceptedFrameCount == 0);
    assert(noLkPriorPoseProvider.summary().constantVelocityFallbackFrameCount == 1);

    ConstantVelocityMotionPriorEstimator primaryPrior;
    LkMotionPriorEstimatorOptions diagnosticLkOptions;
    diagnosticLkOptions.poseProviderOptions = poseOptions;
    diagnosticLkOptions.diagnosticOnly = true;
    LkMotionPriorEstimator diagnosticLkPrior(diagnosticLkOptions);
    auto missingFrameLkPrior = diagnosticLkPrior.estimate({});
    assert(!missingFrameLkPrior);
    assert(missingFrameLkPrior.code == TrackingStatusCode::InvalidInput);
    assert(missingFrameLkPrior.error.module == "LkMotionPriorEstimator");
    assert(missingFrameLkPrior.value.empty());
    DiagnosticMotionPriorEstimator diagnosticPrior(primaryPrior,
                                                   diagnosticLkPrior);
    MotionPriorRequest diagnosticPriorRequest;
    diagnosticPriorRequest.frameId = lkPreviousFrame.frame.frameId();
    diagnosticPriorRequest.frame = &lkPreviousFrame.frame;
    auto diagnosticFirstPrior =
        diagnosticPrior.estimate(diagnosticPriorRequest);
    assert(diagnosticFirstPrior);
    assert(diagnosticFirstPrior.value.size() == 2);
    assert(diagnosticFirstPrior.value.back().source == MotionPriorSource::Lk);
    assert(!diagnosticFirstPrior.value.back().usable());
    assert(diagnosticLkPrior.summary().failedFrameCount == 1);
    assert(diagnosticPrior.notifyFrameAccepted(
               lkPreviousFrame.frame,
               Eigen::Matrix4f::Identity()) == TrackingStatusCode::Ok);
    assert(primaryPrior.acceptedNotifications == 1);

    diagnosticPriorRequest.frameId = lkCurrentFrame.frame.frameId();
    diagnosticPriorRequest.frame = &lkCurrentFrame.frame;
    auto diagnosticSecondPrior =
        diagnosticPrior.estimate(diagnosticPriorRequest);
    assert(diagnosticSecondPrior);
    assert(diagnosticSecondPrior.value.size() == 2);
    const MotionPriorCandidate& primaryCandidate =
        diagnosticSecondPrior.value.front();
    const MotionPriorCandidate& lkDiagnosticCandidate =
        diagnosticSecondPrior.value.back();
    assert(primaryCandidate.source == MotionPriorSource::ConstantVelocity);
    assert(primaryCandidate.usable());
    assert(lkDiagnosticCandidate.source == MotionPriorSource::Lk);
    assert(lkDiagnosticCandidate.poseValid);
    assert(lkDiagnosticCandidate.confidence == 0.0);
    assert(!lkDiagnosticCandidate.usable());
    assert(lkDiagnosticCandidate.correspondenceCount >=
           poseOptions.minCorrespondences);
    assert(diagnosticLkPrior.summary().candidateFrameCount == 1);
    assert(diagnosticLkPrior.summary().diagnosticOnlyFrameCount == 1);
    assert(diagnosticLkPrior.summary().usableCandidateFrameCount == 0);
    assert(!diagnosticLkPrior.frameDiagnostics().empty());
    assert(diagnosticLkPrior.frameDiagnostics().back().candidateValid);
    assert(diagnosticLkPrior.frameDiagnostics().back().diagnosticOnly);

    HighestConfidencePoseInitializer diagnosticInitializer;
    PoseInitializerInput diagnosticInitializerInput;
    diagnosticInitializerInput.frameId = lkCurrentFrame.frame.frameId();
    diagnosticInitializerInput.priorCandidates = diagnosticSecondPrior.value;
    diagnosticInitializerInput.reference.source = ReferenceSource::Cached;
    auto diagnosticInitializerResult =
        diagnosticInitializer.select(diagnosticInitializerInput);
    assert(diagnosticInitializerResult);
    assert(diagnosticInitializerResult.value.selectedPriorSource ==
           MotionPriorSource::ConstantVelocity);

    PointCloudSurfaceMap icpMap;
    SurfaceMapIntegrationRequest icpMapIntegrate;
    icpMapIntegrate.frame = &lkPreviousFrame.frame;
    icpMapIntegrate.frameToMapPose = Eigen::Matrix4f::Identity();
    icpMapIntegrate.poseValid = true;
    auto icpMapUpdate = icpMap.integrate(icpMapIntegrate);
    assert(icpMapUpdate);
    auto icpPointSet = icpMap.pointSetSnapshot(32);
    assert(!icpPointSet.vertices.empty());
    assert(icpPointSet.vertices.size() <= 32U);
    assert(icpPointSet.vertices.size() == icpPointSet.normals.size());
    SurfaceMapReferenceRequest icpReferenceRequest;
    icpReferenceRequest.frameId = lkCurrentFrame.frame.frameId();
    auto icpReference = icpMap.buildReference(icpReferenceRequest);
    assert(icpReference);
    AlignmentRequest icpAlignmentRequest;
    icpAlignmentRequest.frameId = lkCurrentFrame.frame.frameId();
    icpAlignmentRequest.frame = &lkCurrentFrame.frame;
    icpAlignmentRequest.reference = icpReference.value.reference;
    icpAlignmentRequest.initialPose = Eigen::Matrix4f::Identity();
    icpAlignmentRequest.initialPose(0, 3) = 1.2F;
    icpAlignmentRequest.initialPoseValid = true;
    icpAlignmentRequest.priorSource = MotionPriorSource::Lk;
    icpAlignmentRequest.referenceSource = icpReference.value.reference.source;
    icpAlignmentRequest.initialConfidence = 0.4;
    icpAlignmentRequest.initialResidual = 1.0;
    icpAlignmentRequest.initialOverlap = 0.25;
    icpAlignmentRequest.initialCorrespondenceCount = 12;
    PriorPoseFineAlignerOptions icpOptions;
    icpOptions.minCorrespondences = 8;
    icpOptions.maxSourcePoints = 800;
    icpOptions.maxReferencePoints = 2000;
    icpOptions.maxCorrespondenceDistanceMm = 4.0;
    icpOptions.fallbackToPointToPoint = true;
    icpOptions.usePclGicp = true;
    icpOptions.selectPclGicp = false;
    PriorPoseFineAligner icpAligner(icpOptions);
    auto icpResult = icpAligner.align(icpAlignmentRequest);
    assert(icpResult);
    assert(icpResult.value.iterationCount > 0);
    assert(icpResult.value.correspondenceCount >= icpOptions.minCorrespondences);
    assert(std::abs(icpResult.value.pose(0, 3) - currentToPreviousTranslation.x()) <
           std::abs(icpAlignmentRequest.initialPose(0, 3) - currentToPreviousTranslation.x()));
    assert(icpResult.value.pointToPlaneUsed || icpResult.value.pointToPointFallbackUsed);
    assert(icpResult.value.internalIcpValid);
    assert(icpResult.value.internalIcpCorrespondenceCount >=
           icpOptions.minCorrespondences);
    assert(icpAligner.summary().refinedCount == 1);
    assert(icpAligner.summary().lastCorrespondenceCount >= icpOptions.minCorrespondences);
    assert(icpAligner.summary().pointToPlaneCount +
               icpAligner.summary().pointToPointFallbackCount >=
           1);
    assert(!icpResult.value.pclGicpAttempted);
    assert(icpResult.value.pclGicpDecision ==
           AlignmentCandidateDecision::UngroundedReference);
    assert(icpAligner.summary().pclGicpCandidateCount == 0);
    assert(icpAligner.summary().pclGicpRejectedUngroundedCount == 1);

    PriorPoseFineAligner groundedIcpAligner(icpOptions);
    AlignmentRequest groundedIcpCandidateRequest = icpAlignmentRequest;
    groundedIcpCandidateRequest.reference.supportsLargeUpdateRecovery = true;
    auto groundedIcpCandidateResult =
        groundedIcpAligner.align(groundedIcpCandidateRequest);
    assert(groundedIcpCandidateResult);
    assert(groundedIcpCandidateResult.value.internalIcpValid);
    assert(groundedIcpAligner.summary().pclGicpCandidateCount >= 1);
    assert(groundedIcpAligner.summary().pclGicpCount +
               groundedIcpAligner.summary().pclGicpFallbackCount +
               groundedIcpAligner.summary().pclGicpFailedCount >=
           1);
    assert(groundedIcpAligner.summary().pclGicpRejectedDisabledCount +
               groundedIcpAligner.summary().pclGicpFailedCount >=
           1);

    PriorPoseFineAlignerOptions guardedIcpOptions = icpOptions;
    guardedIcpOptions.maxPoseUpdateTranslationMm = 0.1;
    guardedIcpOptions.maxPoseUpdateRotationRad = 0.05;
    guardedIcpOptions.selectPclGicpRecovery = false;
    PriorPoseFineAligner guardedIcpAligner(guardedIcpOptions);
    AlignmentRequest guardedIcpRequest = icpAlignmentRequest;
    guardedIcpRequest.initialPose = Eigen::Matrix4f::Identity();
    guardedIcpRequest.initialPoseValid = true;
    guardedIcpRequest.initialPose(0, 3) = 0.0F;
    guardedIcpRequest.initialConfidence = 0.2;
    guardedIcpRequest.initialResidual = 1.5;
    guardedIcpRequest.initialOverlap = 0.20;
    guardedIcpRequest.initialCorrespondenceCount = 8;
    auto guardedIcpResult = guardedIcpAligner.align(guardedIcpRequest);
    assert(guardedIcpResult);
    assert(std::abs(guardedIcpResult.value.pose(0, 3) -
                    guardedIcpRequest.initialPose(0, 3)) < 0.01F);
    assert(guardedIcpResult.value.poseUpdateTranslationMm >
           guardedIcpOptions.maxPoseUpdateTranslationMm);
    assert(guardedIcpAligner.summary().initialPoseFallbackCount == 0);
    assert(guardedIcpAligner.summary().rejectedLargeUpdateCount == 1);

    PriorPoseFineAlignerOptions groundedRecoveryOptions = guardedIcpOptions;
    groundedRecoveryOptions.selectGroundedLargeUpdateRecovery = true;
    groundedRecoveryOptions.groundedLargeUpdateMaxResidualMm = 0.5;
    groundedRecoveryOptions.groundedLargeUpdateMinOverlap = 0.20;
    groundedRecoveryOptions.groundedLargeUpdateMinCorrespondences = 8;
    PriorPoseFineAligner groundedRecoveryAligner(groundedRecoveryOptions);
    AlignmentRequest groundedRecoveryRequest = guardedIcpRequest;
    groundedRecoveryRequest.reference.supportsLargeUpdateRecovery = true;
    groundedRecoveryRequest.lastAcceptedPose = Eigen::Matrix4f::Identity();
    groundedRecoveryRequest.lastAcceptedPoseValid = true;
    auto groundedRecoveryResult = groundedRecoveryAligner.align(groundedRecoveryRequest);
    assert(groundedRecoveryResult);
    assert(std::abs(groundedRecoveryResult.value.pose(0, 3) -
                    groundedRecoveryRequest.initialPose(0, 3)) > 0.1F);
    assert(groundedRecoveryResult.value.largeUpdateRecoveryUsed);
    assert(groundedRecoveryAligner.summary().groundedLargeUpdateRecoveryCount == 1);

    PriorPoseFineAlignerOptions pclRecoveryOptions = guardedIcpOptions;
    pclRecoveryOptions.selectPclGicpRecovery = true;
    pclRecoveryOptions.pclGicpRecoveryMaxResidualMm = 100.0;
    pclRecoveryOptions.pclGicpRecoveryMinOverlap = 0.0;
    pclRecoveryOptions.pclGicpRecoveryMinCorrespondences = 1;
    pclRecoveryOptions.pclGicpRecoveryRequiredResidualRatio = 100.0;
    pclRecoveryOptions.pclGicpRecoveryMaxPoseUpdateTranslationMm = 500.0;
    pclRecoveryOptions.pclGicpRecoveryMaxPoseUpdateRotationRad = 3.2;
    pclRecoveryOptions.pclGicpRecoveryMaxStepFromLastAcceptedTranslationMm = 500.0;
    pclRecoveryOptions.pclGicpRecoveryMaxStepFromLastAcceptedRotationRad = 3.2;
    PriorPoseFineAligner pclRecoveryAligner(pclRecoveryOptions);
    AlignmentRequest pclRecoveryRequest = guardedIcpRequest;
    pclRecoveryRequest.reference.supportsLargeUpdateRecovery = true;
    pclRecoveryRequest.lastAcceptedPose = Eigen::Matrix4f::Identity();
    pclRecoveryRequest.lastAcceptedPoseValid = true;
    auto pclRecoveryResult = pclRecoveryAligner.align(pclRecoveryRequest);
    assert(pclRecoveryResult);
    assert(pclRecoveryResult.value.pclGicpUsed);
    assert(pclRecoveryResult.value.pclGicpRecoveryUsed);
    assert(pclRecoveryResult.value.largeUpdateRecoveryUsed);
    assert(pclRecoveryAligner.summary().pclGicpRecoveryCount == 1);

    TestOrderedSurfaceFrame projectivePreviousFrame;
    TestOrderedSurfaceFrame projectiveCurrentFrame;
    const Eigen::Vector3f projectiveCurrentToPrevious(1.8F, 0.35F, 0.0F);
    buildProjectiveSurfaceFrame(projectivePreviousFrame,
                                321,
                                40,
                                32,
                                Eigen::Vector3f::Zero());
    buildProjectiveSurfaceFrame(projectiveCurrentFrame,
                                322,
                                40,
                                32,
                                projectiveCurrentToPrevious);
    PointCloudSurfaceMap projectiveMap;
    SurfaceMapIntegrationRequest projectiveMapIntegrate;
    projectiveMapIntegrate.frame = &projectivePreviousFrame.frame;
    projectiveMapIntegrate.frameToMapPose = Eigen::Matrix4f::Identity();
    projectiveMapIntegrate.poseValid = true;
    auto projectiveMapUpdate = projectiveMap.integrate(projectiveMapIntegrate);
    assert(projectiveMapUpdate);
    SurfaceMapReferenceRequest projectiveReferenceRequest;
    projectiveReferenceRequest.frameId = projectiveCurrentFrame.frame.frameId();
    auto projectiveReference = projectiveMap.buildReference(projectiveReferenceRequest);
    assert(projectiveReference);
    AlignmentRequest projectiveAlignmentRequest;
    projectiveAlignmentRequest.frameId = projectiveCurrentFrame.frame.frameId();
    projectiveAlignmentRequest.frame = &projectiveCurrentFrame.frame;
    projectiveAlignmentRequest.reference = projectiveReference.value.reference;
    projectiveAlignmentRequest.reference.supportsLargeUpdateRecovery = true;
    projectiveAlignmentRequest.reference.orderedReferenceFrame =
        &projectivePreviousFrame.frame;
    projectiveAlignmentRequest.reference.orderedReferencePose =
        Eigen::Matrix4f::Identity();
    projectiveAlignmentRequest.reference.orderedReferencePoseValid = true;
    projectiveAlignmentRequest.initialPose = Eigen::Matrix4f::Identity();
    projectiveAlignmentRequest.initialPoseValid = true;
    projectiveAlignmentRequest.lastAcceptedPose = Eigen::Matrix4f::Identity();
    projectiveAlignmentRequest.lastAcceptedPoseValid = true;
    projectiveAlignmentRequest.lastAcceptedFrame = &projectivePreviousFrame.frame;
    projectiveAlignmentRequest.priorSource = MotionPriorSource::Lk;
    projectiveAlignmentRequest.referenceSource = projectiveReference.value.reference.source;
    projectiveAlignmentRequest.initialConfidence = 0.2;
    projectiveAlignmentRequest.initialResidual = 1.0;
    projectiveAlignmentRequest.initialOverlap = 0.10;
    projectiveAlignmentRequest.initialCorrespondenceCount = 16;
    PriorPoseFineAlignerOptions projectiveOptions;
    projectiveOptions.useLegacyProjectiveGuideAlignment = true;
    projectiveOptions.selectLegacyProjectiveGuideAlignment = true;
    projectiveOptions.legacyProjectiveFallbackToPointToPoint = true;
    projectiveOptions.legacyProjectiveStridePx = 1;
    projectiveOptions.legacyProjectiveSearchRadiusPx = 6;
    projectiveOptions.legacyProjectiveMinCorrespondences = 200;
    projectiveOptions.legacyProjectiveMaxCorrespondenceDistanceMm = 4.0;
    projectiveOptions.legacyProjectiveMaxResidualMm = 0.4;
    projectiveOptions.legacyProjectiveMinOverlap = 0.25;
    projectiveOptions.legacyProjectiveMaxPoseUpdateTranslationMm = 20.0;
    projectiveOptions.legacyProjectiveMaxPoseUpdateRotationRad = 3.2;
    projectiveOptions.legacyProjectiveMaxStepFromLastAcceptedTranslationMm = 20.0;
    projectiveOptions.legacyProjectiveMaxStepFromLastAcceptedRotationRad = 3.2;
    projectiveOptions.usePclGicp = false;
    PriorPoseFineAligner projectiveAligner(projectiveOptions);
    auto projectiveAlignResult =
        projectiveAligner.align(projectiveAlignmentRequest);
    assert(projectiveAlignResult);
    assert(projectiveAlignResult.value.legacyProjectiveAttempted);
    assert(projectiveAlignResult.value.legacyProjectiveUsed);
    assert(!projectiveAlignResult.value.legacyProjectiveFailed);
    assert(projectiveAlignResult.value.correspondenceCount >=
           projectiveOptions.legacyProjectiveMinCorrespondences);
    assert(projectiveAlignResult.value.residual <
           projectiveOptions.legacyProjectiveMaxResidualMm);
    assert(projectiveAlignResult.value.overlap >=
           projectiveOptions.legacyProjectiveMinOverlap);
    assert(projectiveAlignResult.value.poseUpdateTranslationMm > 0.1);
    assert(projectiveAligner.summary().legacyProjectiveCandidateCount == 1);
    assert(projectiveAligner.summary().legacyProjectiveCount == 1);
    assert(projectiveAligner.frameDiagnostics().back().legacyProjectiveUsed);

    PriorPoseFineAlignerOptions adjacentGatedProjectiveOptions =
        projectiveOptions;
    adjacentGatedProjectiveOptions
        .legacyProjectiveMaxStepFromLastAcceptedTranslationMm = 0.1;
    adjacentGatedProjectiveOptions.legacyProjectiveMaxStepFromLastAcceptedFrameGap =
        1;
    PriorPoseFineAligner adjacentGatedProjectiveAligner(
        adjacentGatedProjectiveOptions);
    auto adjacentGatedProjectiveResult =
        adjacentGatedProjectiveAligner.align(projectiveAlignmentRequest);
    assert(adjacentGatedProjectiveResult);
    assert(adjacentGatedProjectiveResult.value.legacyProjectiveAttempted);
    assert(adjacentGatedProjectiveResult.value.legacyProjectiveUsed);
    assert(!adjacentGatedProjectiveResult.value.legacyProjectiveFailed);
    assert(adjacentGatedProjectiveResult.value.legacyProjectiveFailureCode == 0);
    assert(adjacentGatedProjectiveResult.value
               .legacyProjectiveCandidateStepFromLastAcceptedTranslationMm >
           adjacentGatedProjectiveOptions
               .legacyProjectiveMaxStepFromLastAcceptedTranslationMm);
    assert(adjacentGatedProjectiveAligner.summary()
               .legacyProjectiveCandidateCount == 1);
    assert(adjacentGatedProjectiveAligner.summary().legacyProjectiveCount == 1);

    PriorPoseFineAlignerOptions gatedProjectiveOptions = projectiveOptions;
    gatedProjectiveOptions.legacyProjectiveMaxStepFromLastAcceptedTranslationMm =
        0.1;
    gatedProjectiveOptions.legacyProjectiveMaxStepFromLastAcceptedFrameGap = 1;
    AlignmentRequest gatedProjectiveRequest = projectiveAlignmentRequest;
    gatedProjectiveRequest.lastAcceptedFrameId =
        projectiveCurrentFrame.frame.frameId() - 3;
    PriorPoseFineAligner gatedProjectiveAligner(gatedProjectiveOptions);
    auto gatedProjectiveResult =
        gatedProjectiveAligner.align(gatedProjectiveRequest);
    assert(gatedProjectiveResult.value.legacyProjectiveAttempted);
    assert(!gatedProjectiveResult.value.legacyProjectiveUsed);
    assert(gatedProjectiveResult.value.legacyProjectiveFailed);
    assert(gatedProjectiveResult.value.legacyProjectiveFailureCode == 10);
    assert(gatedProjectiveResult.value.legacyProjectiveCandidateStepFromLastAcceptedTranslationMm >
           gatedProjectiveOptions.legacyProjectiveMaxStepFromLastAcceptedTranslationMm);
    assert(gatedProjectiveAligner.summary().legacyProjectiveCandidateCount == 1);
    assert(gatedProjectiveAligner.summary().legacyProjectiveCount == 0);
    assert(gatedProjectiveAligner.summary().legacyProjectiveFailedCount == 1);

    AlignmentRequest implicitLastAcceptedProjectiveRequest =
        projectiveAlignmentRequest;
    implicitLastAcceptedProjectiveRequest.reference.orderedReferenceFrame = nullptr;
    implicitLastAcceptedProjectiveRequest.reference.orderedReferencePoseValid = false;
    PriorPoseFineAligner implicitLastAcceptedProjectiveAligner(projectiveOptions);
    auto implicitLastAcceptedProjectiveResult =
        implicitLastAcceptedProjectiveAligner.align(
            implicitLastAcceptedProjectiveRequest);
    assert(!implicitLastAcceptedProjectiveResult);
    assert(!implicitLastAcceptedProjectiveResult.value.legacyProjectiveAttempted);
    assert(!implicitLastAcceptedProjectiveResult.value.legacyProjectiveUsed);

    AlignmentRequest selectedOrderedProjectiveRequest = projectiveAlignmentRequest;
    selectedOrderedProjectiveRequest.lastAcceptedFrame = nullptr;
    selectedOrderedProjectiveRequest.lastAcceptedPoseValid = false;
    selectedOrderedProjectiveRequest.reference.orderedReferenceFrame =
        &projectivePreviousFrame.frame;
    selectedOrderedProjectiveRequest.reference.orderedReferencePose =
        Eigen::Matrix4f::Identity();
    selectedOrderedProjectiveRequest.reference.orderedReferencePoseValid = true;
    PriorPoseFineAligner selectedOrderedProjectiveAligner(projectiveOptions);
    auto selectedOrderedProjectiveResult =
        selectedOrderedProjectiveAligner.align(selectedOrderedProjectiveRequest);
    assert(selectedOrderedProjectiveResult);
    assert(selectedOrderedProjectiveResult.value.legacyProjectiveAttempted);
    assert(selectedOrderedProjectiveResult.value.legacyProjectiveUsed);
    assert(!selectedOrderedProjectiveResult.value.legacyProjectiveFailed);

    PriorPoseFineAlignerOptions orderedReferenceIcpOptions = projectiveOptions;
    orderedReferenceIcpOptions.useLegacyProjectiveGuideAlignment = false;
    orderedReferenceIcpOptions.selectLegacyProjectiveGuideAlignment = false;
    orderedReferenceIcpOptions.useOrderedReferenceIcp = true;
    orderedReferenceIcpOptions.selectOrderedReferenceIcp = true;
    orderedReferenceIcpOptions.useLegacyIcpReferenceAlignment = false;
    orderedReferenceIcpOptions.selectLegacyIcpReferenceAlignment = false;
    AlignmentRequest orderedReferenceIcpRequest =
        selectedOrderedProjectiveRequest;
    orderedReferenceIcpRequest.reference.nativeReferenceView = nullptr;
    orderedReferenceIcpRequest.reference.nativeReferenceViewKind =
        ReferenceNativeViewKind::None;
    orderedReferenceIcpRequest.attemptKind = 10;
    orderedReferenceIcpRequest.parentAttemptKind = 0;
    orderedReferenceIcpRequest.alternatePriorHypothesis = true;
    PriorPoseFineAligner orderedReferenceIcpAligner(
        orderedReferenceIcpOptions);
    auto orderedReferenceIcpResult =
        orderedReferenceIcpAligner.align(orderedReferenceIcpRequest);
    assert(orderedReferenceIcpResult);
    assert(orderedReferenceIcpResult.value.orderedReferenceIcpAttempted);
    assert(orderedReferenceIcpResult.value.orderedReferenceIcpUsed);
    assert(!orderedReferenceIcpResult.value.orderedReferenceIcpFailed);
    assert(orderedReferenceIcpResult.value.orderedReferenceIcpCandidateValid);
    assert(!orderedReferenceIcpResult.value.legacyIcpAttempted);
    assert(!orderedReferenceIcpResult.value.legacyProjectiveAttempted);
    assert(orderedReferenceIcpResult.value.correspondenceCount >=
           orderedReferenceIcpOptions.legacyProjectiveMinCorrespondences);
    assert(orderedReferenceIcpAligner.summary()
               .orderedReferenceIcpCandidateCount == 1);
    assert(orderedReferenceIcpAligner.summary().orderedReferenceIcpCount == 1);
    const auto& orderedReferenceIcpDiagnostic =
        orderedReferenceIcpAligner.frameDiagnostics().back();
    assert(orderedReferenceIcpDiagnostic.orderedReferenceIcpUsed);
    assert(orderedReferenceIcpDiagnostic.attemptKind == 10);
    assert(orderedReferenceIcpDiagnostic.parentAttemptKind == 0);
    assert(orderedReferenceIcpDiagnostic.alternatePriorHypothesis);
    PriorPoseFineAligner orderedReferenceIcpCandidateAligner(
        orderedReferenceIcpOptions);
    auto orderedReferenceIcpCandidates =
        orderedReferenceIcpCandidateAligner.alignCandidates(
            orderedReferenceIcpRequest);
    assert(orderedReferenceIcpCandidates);
    assert(!orderedReferenceIcpCandidates.value.empty());
    assert(!orderedReferenceIcpCandidates.value.front().selectedCandidate);
    assert(orderedReferenceIcpCandidates.value.front().candidateSource ==
           AlignmentCandidateSource::OrderedReferenceIcp);
    assert(orderedReferenceIcpCandidates.value.front()
               .orderedReferenceIcpUsed);

    PriorPoseFineAlignerOptions legacyIcpReferenceOptions = projectiveOptions;
    legacyIcpReferenceOptions.useLegacyProjectiveGuideAlignment = false;
    legacyIcpReferenceOptions.selectLegacyProjectiveGuideAlignment = false;
    legacyIcpReferenceOptions.useLegacyIcpReferenceAlignment = true;
    legacyIcpReferenceOptions.selectLegacyIcpReferenceAlignment = true;
    legacyIcpReferenceOptions.legacyIcpIterations = 8;
    legacyIcpReferenceOptions.legacyIcpFixedIterations = 1;
    legacyIcpReferenceOptions.legacyIcpDistanceMm =
        Eigen::Vector2f(5.0F, 5.0F);
    legacyIcpReferenceOptions.legacyIcpResidualThresholdMm = 1000.0F;
    legacyIcpReferenceOptions.legacyIcpResidualThresholdMaxMm = 1000.0F;
    legacyIcpReferenceOptions.legacyIcpRataRay =
        Eigen::Vector2f(0.01F, 0.01F);
    legacyIcpReferenceOptions.legacyIcpRataRayMax = 0.01F;
    legacyIcpReferenceOptions.legacyIcpViewBoxMm =
        Eigen::Vector2f(200.0F, 200.0F);
    legacyIcpReferenceOptions.legacyParticleReferenceSampleX = 1;
    legacyIcpReferenceOptions.legacyParticleReferenceSampleY = 1;
    legacyIcpReferenceOptions.maxPoseUpdateTranslationMm = 20.0;
    legacyIcpReferenceOptions.maxPoseUpdateRotationRad = 1.0;
    PriorPoseFineAligner legacyIcpReferenceAligner(legacyIcpReferenceOptions);
    selectedOrderedProjectiveRequest.allowLegacyIcpReferenceRescue = true;
    auto legacyIcpReferenceResult =
        legacyIcpReferenceAligner.align(selectedOrderedProjectiveRequest);
    assert(!legacyIcpReferenceResult);
    assert(legacyIcpReferenceResult.value.legacyIcpAttempted);
    assert(!legacyIcpReferenceResult.value.legacyProjectiveAttempted);
    assert(!legacyIcpReferenceResult.value.legacyIcpUsed);
    assert(legacyIcpReferenceResult.value.legacyIcpFailed);
    assert(!legacyIcpReferenceResult.value.internalIcpValid);
    assert(legacyIcpReferenceAligner.summary().legacyIcpCandidateCount == 1);
    assert(legacyIcpReferenceAligner.summary().legacyIcpCount == 0);
    assert(legacyIcpReferenceAligner.summary().legacyIcpFailedCount == 1);
    assert(legacyIcpReferenceAligner.frameDiagnostics().back().legacyIcpAttempted);

    TestOrderedSurfaceFrame legacyIcpReferenceFrame;
    TestOrderedSurfaceFrame legacyIcpCurrentFrame;
    const Eigen::Vector3f legacyIcpCurrentToReference(1.25F, -0.50F, 0.05F);
    buildStableLegacyIcpSurfaceFrame(legacyIcpReferenceFrame,
                                     331,
                                     72,
                                     72,
                                     Eigen::Vector3f::Zero());
    buildStableLegacyIcpSurfaceFrame(legacyIcpCurrentFrame,
                                     332,
                                     72,
                                     72,
                                     legacyIcpCurrentToReference);
    PointCloudSurfaceMap legacyIcpSelectionMap;
    SurfaceMapIntegrationRequest legacyIcpSelectionMapIntegrate;
    legacyIcpSelectionMapIntegrate.frame = &legacyIcpReferenceFrame.frame;
    legacyIcpSelectionMapIntegrate.frameToMapPose = Eigen::Matrix4f::Identity();
    legacyIcpSelectionMapIntegrate.poseValid = true;
    auto legacyIcpSelectionMapUpdate =
        legacyIcpSelectionMap.integrate(legacyIcpSelectionMapIntegrate);
    assert(legacyIcpSelectionMapUpdate);
    SurfaceMapReferenceRequest legacyIcpSelectionReferenceRequest;
    legacyIcpSelectionReferenceRequest.frameId =
        legacyIcpCurrentFrame.frame.frameId();
    auto legacyIcpSelectionReference =
        legacyIcpSelectionMap.buildReference(legacyIcpSelectionReferenceRequest);
    assert(legacyIcpSelectionReference);
    AlignmentRequest legacyIcpSelectionRequest;
    legacyIcpSelectionRequest.frameId = legacyIcpCurrentFrame.frame.frameId();
    legacyIcpSelectionRequest.frame = &legacyIcpCurrentFrame.frame;
    legacyIcpSelectionRequest.reference =
        legacyIcpSelectionReference.value.reference;
    legacyIcpSelectionRequest.reference.source = ReferenceSource::TsdfRaycast;
    legacyIcpSelectionRequest.reference.orderedReferenceFrame =
        &legacyIcpReferenceFrame.frame;
    legacyIcpSelectionRequest.reference.orderedReferencePose =
        Eigen::Matrix4f::Identity();
    legacyIcpSelectionRequest.reference.orderedReferencePoseValid = true;
    legacyIcpSelectionRequest.initialPose = Eigen::Matrix4f::Identity();
    legacyIcpSelectionRequest.initialPose(0, 3) =
        legacyIcpCurrentToReference.x();
    legacyIcpSelectionRequest.initialPose(1, 3) =
        legacyIcpCurrentToReference.y();
    legacyIcpSelectionRequest.initialPose(2, 3) =
        legacyIcpCurrentToReference.z() + 0.20F;
    legacyIcpSelectionRequest.initialPoseValid = true;
    legacyIcpSelectionRequest.lastAcceptedPose = Eigen::Matrix4f::Identity();
    legacyIcpSelectionRequest.lastAcceptedPoseValid = true;
    legacyIcpSelectionRequest.priorSource = MotionPriorSource::ParticleFallback;
    legacyIcpSelectionRequest.referenceSource = ReferenceSource::TsdfRaycast;
    legacyIcpSelectionRequest.initialConfidence = 0.5;
    legacyIcpSelectionRequest.initialResidual = 0.05;
    legacyIcpSelectionRequest.initialOverlap = 0.10;
    legacyIcpSelectionRequest.initialCorrespondenceCount = 16;
    legacyIcpSelectionRequest.initialFromCoarseAlignment = true;
    legacyIcpSelectionRequest.initialCoarseSource =
        CoarseAlignmentSource::ReferenceParticle;
    legacyIcpSelectionRequest.initialCoarseReferenceSource =
        ReferenceSource::TsdfRaycast;
    legacyIcpSelectionRequest.initialCoarseReferenceFrameId =
        legacyIcpReferenceFrame.frame.frameId();
    PriorPoseFineAlignerOptions legacyIcpSelectionOptions;
    legacyIcpSelectionOptions.useLegacyProjectiveGuideAlignment = false;
    legacyIcpSelectionOptions.selectLegacyProjectiveGuideAlignment = false;
    legacyIcpSelectionOptions.useLegacyIcpReferenceAlignment = true;
    legacyIcpSelectionOptions.selectLegacyIcpReferenceAlignment = true;
    legacyIcpSelectionOptions.legacyIcpIterations = 1;
    legacyIcpSelectionOptions.legacyIcpFixedIterations = 0;
    legacyIcpSelectionOptions.legacyIcpDistanceMm =
        Eigen::Vector2f(5.0F, 5.0F);
    legacyIcpSelectionOptions.legacyIcpResidualThresholdMm = 1000.0F;
    legacyIcpSelectionOptions.legacyIcpResidualThresholdMaxMm = 1000.0F;
    legacyIcpSelectionOptions.legacyIcpRataRay =
        Eigen::Vector2f(0.01F, 0.01F);
    legacyIcpSelectionOptions.legacyIcpRataRayMax = 0.01F;
    legacyIcpSelectionOptions.legacyIcpViewBoxMm =
        Eigen::Vector2f(200.0F, 200.0F);
    legacyIcpSelectionOptions.legacyIcpUseBoxDepth = false;
    legacyIcpSelectionOptions.legacyParticleReferenceSampleX = 1;
    legacyIcpSelectionOptions.legacyParticleReferenceSampleY = 1;
    legacyIcpSelectionOptions.maxPoseUpdateTranslationMm = 20.0;
    legacyIcpSelectionOptions.maxPoseUpdateRotationRad = 1.0;
    PriorPoseFineAligner legacyIcpSelectionAligner(
        legacyIcpSelectionOptions);
    auto legacyIcpSelectionResult =
        legacyIcpSelectionAligner.align(legacyIcpSelectionRequest);
    assert(legacyIcpSelectionResult);
    assert(legacyIcpSelectionResult.value.legacyIcpAttempted);
    assert(legacyIcpSelectionResult.value.legacyIcpUsed);
    assert(!legacyIcpSelectionResult.value.legacyIcpFailed);
    assert(legacyIcpSelectionResult.value.legacyIcpCandidateValid);
    assert(legacyIcpSelectionResult.value.correspondenceCount ==
           legacyIcpSelectionResult.value.legacyIcpCandidateCorrespondenceCount);
    assert(legacyIcpSelectionResult.value.legacyIcpMovingValidCount ==
           legacyIcpCurrentFrame.frame.extent().width *
               legacyIcpCurrentFrame.frame.extent().height);
    assert(legacyIcpSelectionAligner.summary().legacyIcpCandidateCount == 1);
    assert(legacyIcpSelectionAligner.summary().legacyIcpCount == 1);
    const auto& legacyIcpSelectionDiagnostic =
        legacyIcpSelectionAligner.frameDiagnostics().back();
    assert(legacyIcpSelectionDiagnostic.legacyIcpUsed);
    assert(legacyIcpSelectionDiagnostic.initialCoarseFineReferenceStepValid);
    assert(std::abs(legacyIcpSelectionDiagnostic
                        .initialCoarseFineReferenceStepTranslationMm -
                    legacyIcpSelectionDiagnostic
                        .legacyIcpInitialStepTranslationMm) < 1.0e-5);
    assert(std::abs(legacyIcpSelectionDiagnostic
                        .initialCoarseFineReferenceStepRotationRad -
                    legacyIcpSelectionDiagnostic
                        .legacyIcpInitialStepRotationRad) < 1.0e-5);
    PriorPoseFineAligner legacyIcpCandidateAligner(
        legacyIcpSelectionOptions);
    auto legacyIcpCandidates =
        legacyIcpCandidateAligner.alignCandidates(legacyIcpSelectionRequest);
    assert(legacyIcpCandidates);
    assert(!legacyIcpCandidates.value.empty());
    assert(!legacyIcpCandidates.value.front().selectedCandidate);
    assert(legacyIcpCandidates.value.front().candidateSource ==
           AlignmentCandidateSource::LegacyIcpReference);
    assert(legacyIcpCandidates.value.front().legacyIcpUsed);

    PriorPoseFineAlignerOptions orderedAndLegacyOptions =
        legacyIcpSelectionOptions;
    orderedAndLegacyOptions.useOrderedReferenceIcp = true;
    orderedAndLegacyOptions.selectOrderedReferenceIcp = false;
    orderedAndLegacyOptions.evaluateNonPreferredOrderedReferenceIcp = true;
    PriorPoseFineAligner orderedAndLegacyCandidateAligner(
        orderedAndLegacyOptions);
    auto orderedAndLegacyCandidates =
        orderedAndLegacyCandidateAligner.alignCandidates(
            legacyIcpSelectionRequest);
    assert(orderedAndLegacyCandidates);
    bool sawOrderedReferencePoseCandidate = false;
    bool sawLegacyIcpPoseCandidate = false;
    for (const AlignmentResult& candidate :
         orderedAndLegacyCandidates.value) {
        if (candidate.candidateSource ==
            AlignmentCandidateSource::OrderedReferenceIcp) {
            assert(candidate.status == TrackingStatusCode::Ok);
            assert(candidate.poseValid);
            assert(candidate.orderedReferenceIcpUsed);
            sawOrderedReferencePoseCandidate = true;
        }
        if (candidate.candidateSource ==
            AlignmentCandidateSource::LegacyIcpReference) {
            assert(candidate.status == TrackingStatusCode::Ok);
            assert(candidate.poseValid);
            assert(candidate.legacyIcpUsed);
            sawLegacyIcpPoseCandidate = true;
        }
    }
    assert(sawOrderedReferencePoseCandidate);
    assert(sawLegacyIcpPoseCandidate);
    assert(!orderedAndLegacyCandidates.value.front().selectedCandidate);
    assert(orderedAndLegacyCandidates.value.front().candidateSource ==
           AlignmentCandidateSource::LegacyIcpReference);

    PointImage nativeLegacyIcpReference =
        makeLegacyPointImageFromTestFrame(legacyIcpReferenceFrame);
    SurfaceFrame invalidOrderedNativeReferenceFrame;
    AlignmentRequest nativeLegacyIcpRequest = legacyIcpSelectionRequest;
    nativeLegacyIcpRequest.reference.orderedReferenceFrame =
        &invalidOrderedNativeReferenceFrame;
    nativeLegacyIcpRequest.reference.nativeReferenceView =
        &nativeLegacyIcpReference;
    nativeLegacyIcpRequest.reference.nativeReferenceViewKind =
        ReferenceNativeViewKind::LegacyPointImage;
    PriorPoseFineAligner nativeLegacyIcpAligner(legacyIcpSelectionOptions);
    auto nativeLegacyIcpResult =
        nativeLegacyIcpAligner.align(nativeLegacyIcpRequest);
    assert(nativeLegacyIcpResult);
    assert(nativeLegacyIcpResult.value.legacyIcpAttempted);
    assert(nativeLegacyIcpResult.value.legacyIcpUsed);
    assert(!nativeLegacyIcpResult.value.legacyIcpFailed);
    assert(nativeLegacyIcpResult.value.legacyIcpFixedValidCount ==
           nativeLegacyIcpReference.count_vaildNum());
    assert(nativeLegacyIcpResult.value.legacyIcpMovingValidCount ==
           legacyIcpCurrentFrame.frame.extent().width *
               legacyIcpCurrentFrame.frame.extent().height);

    TestOrderedSurfaceFrame nativeLegacyIcpCurrentTensorFrame;
    buildStableLegacyIcpSurfaceFrame(nativeLegacyIcpCurrentTensorFrame,
                                     333,
                                     72,
                                     72,
                                     legacyIcpCurrentToReference);
    PointImage nativeLegacyIcpMoving =
        makeLegacyPointImageFromTestFrame(nativeLegacyIcpCurrentTensorFrame);
    int sparseTensorMovingValidCount = 0;
    for (std::size_t pointId = 0;
         pointId < nativeLegacyIcpCurrentTensorFrame.validity.size();
         ++pointId) {
        if (pointId % 3U == 0U) {
            nativeLegacyIcpCurrentTensorFrame.validity[pointId] = 0U;
        } else {
            ++sparseTensorMovingValidCount;
        }
    }
    SurfaceFrameDescriptor nativeLegacyIcpMovingDescriptor;
    nativeLegacyIcpMovingDescriptor.frameId = 333;
    nativeLegacyIcpMovingDescriptor.extent =
        nativeLegacyIcpCurrentTensorFrame.frame.extent();
    nativeLegacyIcpMovingDescriptor.camera =
        nativeLegacyIcpCurrentTensorFrame.frame.camera();
    nativeLegacyIcpMovingDescriptor.residency = FrameResidency::HostOnly;
    nativeLegacyIcpMovingDescriptor.source.kind =
        SurfaceSourceKind::LegacyPointImage;
    nativeLegacyIcpMovingDescriptor.source.sourceFrame =
        &nativeLegacyIcpMoving;
    nativeLegacyIcpMovingDescriptor.source.legacyFrame =
        &nativeLegacyIcpMoving;
    nativeLegacyIcpMovingDescriptor.source.legacyPointImageFrame =
        &nativeLegacyIcpMoving;
    nativeLegacyIcpCurrentTensorFrame.frame =
        SurfaceFrame(nativeLegacyIcpMovingDescriptor);
    (void)nativeLegacyIcpCurrentTensorFrame.frame.storage().setTensor(
        SurfaceTensor::external(
            SurfaceAttributeKey::Positions,
            SurfaceScalarType::Float32,
            SurfaceTensorShape::image(
                nativeLegacyIcpMovingDescriptor.extent.height,
                nativeLegacyIcpMovingDescriptor.extent.width,
                3),
            nativeLegacyIcpCurrentTensorFrame.positions.data(),
            FrameResidency::HostOnly));
    (void)nativeLegacyIcpCurrentTensorFrame.frame.storage().setTensor(
        SurfaceTensor::external(
            SurfaceAttributeKey::Normals,
            SurfaceScalarType::Float32,
            SurfaceTensorShape::image(
                nativeLegacyIcpMovingDescriptor.extent.height,
                nativeLegacyIcpMovingDescriptor.extent.width,
                3),
            nativeLegacyIcpCurrentTensorFrame.normals.data(),
            FrameResidency::HostOnly));
    (void)nativeLegacyIcpCurrentTensorFrame.frame.storage().setTensor(
        SurfaceTensor::external(
            SurfaceAttributeKey::Validity,
            SurfaceScalarType::UInt8,
            SurfaceTensorShape::image(
                nativeLegacyIcpMovingDescriptor.extent.height,
                nativeLegacyIcpMovingDescriptor.extent.width,
                1),
            nativeLegacyIcpCurrentTensorFrame.validity.data(),
            FrameResidency::HostOnly));
    assert(nativeLegacyIcpMoving.count_vaildNum() >
           sparseTensorMovingValidCount);
    AlignmentRequest nativeLegacyMovingIcpRequest = nativeLegacyIcpRequest;
    nativeLegacyMovingIcpRequest.frameId =
        nativeLegacyIcpCurrentTensorFrame.frame.frameId();
    nativeLegacyMovingIcpRequest.frame =
        &nativeLegacyIcpCurrentTensorFrame.frame;
    PriorPoseFineAligner nativeLegacyMovingIcpAligner(
        legacyIcpSelectionOptions);
    auto nativeLegacyMovingIcpResult =
        nativeLegacyMovingIcpAligner.align(nativeLegacyMovingIcpRequest);
    assert(nativeLegacyMovingIcpResult);
    assert(nativeLegacyMovingIcpResult.value.legacyIcpAttempted);
    assert(nativeLegacyMovingIcpResult.value.legacyIcpUsed);
    assert(!nativeLegacyMovingIcpResult.value.legacyIcpFailed);
    assert(nativeLegacyMovingIcpResult.value.legacyIcpMovingValidCount ==
           nativeLegacyIcpMoving.count_vaildNum());
    assert(nativeLegacyMovingIcpResult.value.legacyIcpMovingValidCount !=
           sparseTensorMovingValidCount);

    PriorPoseFineAlignerOptions legacyIcpAuthoritativeFailureOptions =
        legacyIcpSelectionOptions;
    SurfaceFrame invalidOrderedReferenceFrame;
    AlignmentRequest legacyIcpAuthoritativeFailureRequest =
        legacyIcpSelectionRequest;
    legacyIcpAuthoritativeFailureRequest.reference.orderedReferenceFrame =
        &invalidOrderedReferenceFrame;
    PriorPoseFineAligner legacyIcpAuthoritativeFailureAligner(
        legacyIcpAuthoritativeFailureOptions);
    auto legacyIcpAuthoritativeFailureResult =
        legacyIcpAuthoritativeFailureAligner.align(
            legacyIcpAuthoritativeFailureRequest);
    assert(!legacyIcpAuthoritativeFailureResult);
    assert(legacyIcpAuthoritativeFailureResult.value.legacyIcpAttempted);
    assert(!legacyIcpAuthoritativeFailureResult.value.legacyIcpUsed);
    assert(legacyIcpAuthoritativeFailureResult.value.legacyIcpFailed);
    assert(!legacyIcpAuthoritativeFailureResult.value.internalIcpValid);
    assert(legacyIcpAuthoritativeFailureAligner.summary()
               .legacyIcpCandidateCount == 1);
    assert(legacyIcpAuthoritativeFailureAligner.summary().legacyIcpCount == 0);
    assert(legacyIcpAuthoritativeFailureAligner.summary()
               .legacyIcpFailedCount == 1);

}

} // namespace aidite::slam::tracking_v3::tests
