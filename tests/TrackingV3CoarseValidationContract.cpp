#include "TrackingV3RejectingComponents.h"
#include "TrackingV3CoarseValidationContract.h"

#include "DataStructures/PointImage.h"
#include "TrackingV3/Coarse/LegacyRaycastParticleCoarseAligner.h"
#include "TrackingV3/Surface/SurfaceFrame.h"
#include "TrackingV3/Surface/SurfaceTensor.h"
#include "TrackingV3/Validate/SurfacePoseValidator.h"

#ifdef NDEBUG
#undef NDEBUG
#endif
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <memory>

namespace aidite::slam::tracking_v3::tests {
namespace {

struct TestOrderedSurfaceFrame {
    std::vector<float> positions;
    std::vector<float> normals;
    std::vector<unsigned char> colors;
    std::vector<unsigned char> validity;
    SurfaceFrame frame;
};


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


} // namespace

void runTrackingV3CoarseValidationContract()
{
    CoarseAlignmentRequest coarseRequest;
    coarseRequest.frameId = 15;
    ContractRejectingCoarseAligner rejectingCoarseAligner;

    LegacyRaycastParticleCoarseAlignerOptions legacyRaycastCoarseOptions;
    legacyRaycastCoarseOptions.pointSampleCount = 600;
    legacyRaycastCoarseOptions.codeNum = 1;
    legacyRaycastCoarseOptions.residualConfidenceScaleMm = 100.0;
    LegacyRaycastParticleCoarseAligner legacyRaycastCoarse(
        legacyRaycastCoarseOptions);
    auto missingReferenceCoarse =
        legacyRaycastCoarse.align(coarseRequest);
    assert(!missingReferenceCoarse);
    assert(missingReferenceCoarse.code == TrackingStatusCode::InvalidInput);
    assert(missingReferenceCoarse.value.frameId == 15);
    assert(!missingReferenceCoarse.value.poseValid);

    TestOrderedSurfaceFrame coarseReferenceFrame;
    TestOrderedSurfaceFrame coarseCurrentFrame;
    const Eigen::Vector3f coarseCurrentToReferenceTranslation(1.5F, -0.75F, 0.05F);
    buildCoarseParticleSurfaceFrame(coarseReferenceFrame,
                                    701,
                                    48,
                                    48,
                                    Eigen::Vector3f::Zero());
    buildCoarseParticleSurfaceFrame(coarseCurrentFrame,
                                    702,
                                    48,
                                    48,
                                    coarseCurrentToReferenceTranslation);
    CoarseAlignmentRequest validCoarseRequest;
    validCoarseRequest.frameId = coarseCurrentFrame.frame.frameId();
    validCoarseRequest.frame = &coarseCurrentFrame.frame;
    validCoarseRequest.reference.frameId = coarseReferenceFrame.frame.frameId();
    validCoarseRequest.reference.source = ReferenceSource::TsdfRaycast;
    validCoarseRequest.reference.orderedReferenceFrame =
        &coarseReferenceFrame.frame;
    validCoarseRequest.reference.orderedReferencePose =
        Eigen::Matrix4f::Identity();
    validCoarseRequest.reference.orderedReferencePoseValid = true;
    validCoarseRequest.predictedPose = Eigen::Matrix4f::Identity();
    validCoarseRequest.predictedPoseValid = true;
    auto validCoarseResult = legacyRaycastCoarse.align(validCoarseRequest);
    assert(validCoarseResult);
    assert(validCoarseResult.value.source ==
           CoarseAlignmentSource::ReferenceParticle);
    assert(validCoarseResult.value.referenceSource ==
           ReferenceSource::TsdfRaycast);
    assert(validCoarseResult.value.referenceFrameId ==
           coarseReferenceFrame.frame.frameId());
    assert(validCoarseResult.value.poseValid);
    assert(validCoarseResult.value.correspondenceCount > 0);
    assert(validCoarseResult.value.roughResidual >= 0.0);
    assert(validCoarseResult.value.fixedPointImageSlotCount == 48 * 48);
    assert(validCoarseResult.value.movingPointImageSlotCount == 48 * 48);
    assert(validCoarseResult.value.fixedParticleValidCount > 0);
    assert(validCoarseResult.value.movingParticleValidCount > 0);
    assert(validCoarseResult.value.fixedPointImageFingerprint != 0U);
    assert(validCoarseResult.value.movingPointImageFingerprint != 0U);
    assert(std::abs(validCoarseResult.value.pose(0, 3) -
                    coarseCurrentToReferenceTranslation.x()) < 3.0F);
    assert(std::abs(validCoarseResult.value.pose(1, 3) -
                    coarseCurrentToReferenceTranslation.y()) < 3.0F);

    CoarseAlignmentRequest cachedCoarseRequest = validCoarseRequest;
    cachedCoarseRequest.reference.source = ReferenceSource::Cached;
    auto cachedCoarseResult = legacyRaycastCoarse.align(cachedCoarseRequest);
    assert(cachedCoarseResult);
    assert(cachedCoarseResult.value.referenceSource == ReferenceSource::Cached);
    assert(cachedCoarseResult.value.poseValid);
    assert(cachedCoarseResult.value.fixedPointImageFingerprint ==
           validCoarseResult.value.fixedPointImageFingerprint);
    assert(cachedCoarseResult.value.movingPointImageFingerprint ==
           validCoarseResult.value.movingPointImageFingerprint);

    LegacyRaycastParticleCoarseAlignerOptions guidedCoarseOptions =
        legacyRaycastCoarseOptions;
    guidedCoarseOptions.usePredictedPoseSearchCenter = true;
    LegacyRaycastParticleCoarseAligner guidedLegacyRaycastCoarse(
        guidedCoarseOptions);
    CoarseAlignmentRequest guidedCoarseRequest = validCoarseRequest;
    guidedCoarseRequest.predictedPose = Eigen::Matrix4f::Identity();
    guidedCoarseRequest.predictedPose.block<3, 1>(0, 3) =
        coarseCurrentToReferenceTranslation;
    guidedCoarseRequest.predictedPoseValid = true;
    guidedCoarseRequest.predictedPoseSource =
        MotionPriorSource::ConstantVelocity;
    auto guidedCoarseResult =
        guidedLegacyRaycastCoarse.align(guidedCoarseRequest);
    assert(guidedCoarseResult);
    assert(guidedCoarseResult.value.poseValid);
    assert(guidedLegacyRaycastCoarse.summary()
               .predictedPoseSearchCenterCount == 1);
    assert(guidedLegacyRaycastCoarse.summary().lastPredictedPoseSource ==
           MotionPriorSource::ConstantVelocity);
    assert(guidedLegacyRaycastCoarse.summary().lastPredictedPoseStepMm >
           0.1);

    LegacyRaycastParticleCoarseAlignerOptions filteredGuidedCoarseOptions =
        guidedCoarseOptions;
    filteredGuidedCoarseOptions
        .allowParticleFallbackPredictedPoseSearchCenter = false;
    LegacyRaycastParticleCoarseAligner filteredGuidedLegacyRaycastCoarse(
        filteredGuidedCoarseOptions);
    CoarseAlignmentRequest particleGuidedCoarseRequest = guidedCoarseRequest;
    particleGuidedCoarseRequest.predictedPoseSource =
        MotionPriorSource::ParticleFallback;
    auto filteredParticleGuidedCoarseResult =
        filteredGuidedLegacyRaycastCoarse.align(particleGuidedCoarseRequest);
    assert(filteredParticleGuidedCoarseResult);
    assert(filteredGuidedLegacyRaycastCoarse.summary()
               .predictedPoseSearchCenterCount == 0);
    assert(filteredGuidedLegacyRaycastCoarse.summary()
               .particleFallbackPredictedPoseSearchCenterSkipCount == 1);

    LegacyRaycastParticleCoarseAlignerOptions nonContiguousFilteredOptions =
        guidedCoarseOptions;
    nonContiguousFilteredOptions
        .allowNonContiguousParticleFallbackPredictedPoseSearchCenter = false;
    LegacyRaycastParticleCoarseAligner nonContiguousFilteredCoarse(
        nonContiguousFilteredOptions);
    CoarseAlignmentRequest nonContiguousParticleRequest =
        particleGuidedCoarseRequest;
    nonContiguousParticleRequest.lastAcceptedFrameId =
        nonContiguousParticleRequest.frameId - 2;
    auto nonContiguousParticleResult =
        nonContiguousFilteredCoarse.align(nonContiguousParticleRequest);
    assert(nonContiguousParticleResult);
    assert(nonContiguousFilteredCoarse.summary()
               .predictedPoseSearchCenterCount == 0);
    assert(nonContiguousFilteredCoarse.summary()
               .nonContiguousParticleFallbackPredictedPoseSearchCenterSkipCount ==
           1);
    CoarseAlignmentRequest contiguousParticleRequest =
        nonContiguousParticleRequest;
    contiguousParticleRequest.lastAcceptedFrameId =
        contiguousParticleRequest.frameId - 1;
    auto contiguousParticleResult =
        nonContiguousFilteredCoarse.align(contiguousParticleRequest);
    assert(contiguousParticleResult);
    assert(nonContiguousFilteredCoarse.summary()
               .predictedPoseSearchCenterCount == 1);

    PointImage nativeCoarseReference =
        makeLegacyPointImageFromTestFrame(coarseReferenceFrame);
    CoarseAlignmentRequest nativeCoarseRequest = validCoarseRequest;
    nativeCoarseRequest.reference.orderedReferenceFrame = nullptr;
    nativeCoarseRequest.reference.nativeReferenceView =
        &nativeCoarseReference;
    nativeCoarseRequest.reference.nativeReferenceViewKind =
        ReferenceNativeViewKind::LegacyPointImage;
    auto nativeCoarseResult = legacyRaycastCoarse.align(nativeCoarseRequest);
    assert(nativeCoarseResult);
    assert(nativeCoarseResult.value.poseValid);
    assert(nativeCoarseResult.value.referenceSource ==
           ReferenceSource::TsdfRaycast);
    assert(nativeCoarseResult.value.correspondenceCount > 0);
    assert(nativeCoarseResult.value.nativeReferenceUsed);
    assert(nativeCoarseResult.value.fixedPointImageFingerprint != 0U);
    assert(nativeCoarseResult.value.movingPointImageFingerprint ==
           validCoarseResult.value.movingPointImageFingerprint);
    assert(std::abs(nativeCoarseResult.value.pose(0, 3) -
                    coarseCurrentToReferenceTranslation.x()) < 3.0F);
    assert(std::abs(nativeCoarseResult.value.pose(1, 3) -
                    coarseCurrentToReferenceTranslation.y()) < 3.0F);

    const uint64_t nativeFixedMetadataFingerprint =
        nativeCoarseResult.value.fixedPointImageMetadataFingerprint;
    const uint64_t nativeFixedPositionFingerprint =
        nativeCoarseResult.value.fixedPointImagePositionFingerprint;
    const uint64_t nativeFixedCombinedFingerprint =
        nativeCoarseResult.value.fixedPointImageFingerprint;
    const uint64_t nativeMovingCombinedFingerprint =
        nativeCoarseResult.value.movingPointImageFingerprint;
    nativeCoarseReference.get_vCoord(48 * 24 + 24).x() += 0.001F;
    auto mutatedNativeCoarseResult =
        legacyRaycastCoarse.align(nativeCoarseRequest);
    assert(mutatedNativeCoarseResult.value.fixedPointImageMetadataFingerprint ==
           nativeFixedMetadataFingerprint);
    assert(mutatedNativeCoarseResult.value.fixedPointImagePositionFingerprint !=
           nativeFixedPositionFingerprint);
    assert(mutatedNativeCoarseResult.value.fixedPointImageFingerprint !=
           nativeFixedCombinedFingerprint);
    assert(mutatedNativeCoarseResult.value.movingPointImageFingerprint ==
           nativeMovingCombinedFingerprint);

    TestOrderedSurfaceFrame nativeMovingCoarseTensorFrame;
    buildCoarseParticleSurfaceFrame(nativeMovingCoarseTensorFrame,
                                    703,
                                    48,
                                    48,
                                    coarseCurrentToReferenceTranslation);
    PointImage nativeCoarseMoving =
        makeLegacyPointImageFromTestFrame(nativeMovingCoarseTensorFrame);
    int sparseTensorCoarseMovingValidCount = 0;
    for (std::size_t pointId = 0;
         pointId < nativeMovingCoarseTensorFrame.validity.size();
         ++pointId) {
        if (pointId % 3U == 0U) {
            nativeMovingCoarseTensorFrame.validity[pointId] = 0U;
        } else {
            ++sparseTensorCoarseMovingValidCount;
        }
    }
    SurfaceFrameDescriptor nativeMovingCoarseDescriptor;
    nativeMovingCoarseDescriptor.frameId =
        nativeMovingCoarseTensorFrame.frame.frameId();
    nativeMovingCoarseDescriptor.extent =
        nativeMovingCoarseTensorFrame.frame.extent();
    nativeMovingCoarseDescriptor.camera =
        nativeMovingCoarseTensorFrame.frame.camera();
    nativeMovingCoarseDescriptor.residency = FrameResidency::HostOnly;
    nativeMovingCoarseDescriptor.source.kind =
        SurfaceSourceKind::LegacyPointImage;
    nativeMovingCoarseDescriptor.source.sourceFrame = &nativeCoarseMoving;
    nativeMovingCoarseDescriptor.source.legacyFrame = &nativeCoarseMoving;
    nativeMovingCoarseDescriptor.source.legacyPointImageFrame =
        &nativeCoarseMoving;
    nativeMovingCoarseTensorFrame.frame =
        SurfaceFrame(nativeMovingCoarseDescriptor);
    (void)nativeMovingCoarseTensorFrame.frame.storage().setTensor(
        SurfaceTensor::external(
            SurfaceAttributeKey::Positions,
            SurfaceScalarType::Float32,
            SurfaceTensorShape::image(
                nativeMovingCoarseDescriptor.extent.height,
                nativeMovingCoarseDescriptor.extent.width,
                3),
            nativeMovingCoarseTensorFrame.positions.data(),
            FrameResidency::HostOnly));
    (void)nativeMovingCoarseTensorFrame.frame.storage().setTensor(
        SurfaceTensor::external(
            SurfaceAttributeKey::Normals,
            SurfaceScalarType::Float32,
            SurfaceTensorShape::image(
                nativeMovingCoarseDescriptor.extent.height,
                nativeMovingCoarseDescriptor.extent.width,
                3),
            nativeMovingCoarseTensorFrame.normals.data(),
            FrameResidency::HostOnly));
    (void)nativeMovingCoarseTensorFrame.frame.storage().setTensor(
        SurfaceTensor::external(
            SurfaceAttributeKey::Validity,
            SurfaceScalarType::UInt8,
            SurfaceTensorShape::image(
                nativeMovingCoarseDescriptor.extent.height,
                nativeMovingCoarseDescriptor.extent.width,
                1),
            nativeMovingCoarseTensorFrame.validity.data(),
            FrameResidency::HostOnly));
    CoarseAlignmentRequest nativeMovingCoarseRequest = nativeCoarseRequest;
    nativeMovingCoarseRequest.frameId =
        nativeMovingCoarseTensorFrame.frame.frameId();
    nativeMovingCoarseRequest.frame = &nativeMovingCoarseTensorFrame.frame;
    assert(nativeCoarseMoving.count_vaildNum() >
           sparseTensorCoarseMovingValidCount);
    auto nativeMovingCoarseResult =
        legacyRaycastCoarse.align(nativeMovingCoarseRequest);
    assert(nativeMovingCoarseResult);
    assert(nativeMovingCoarseResult.value.poseValid);
    assert(nativeMovingCoarseResult.value.correspondenceCount ==
           std::min(nativeCoarseReference.count_vaildNum(),
                    nativeCoarseMoving.count_vaildNum()));
    assert(nativeMovingCoarseResult.value.correspondenceCount !=
           std::min(nativeCoarseReference.count_vaildNum(),
                    sparseTensorCoarseMovingValidCount));
    assert(std::abs(nativeMovingCoarseResult.value.pose(0, 3) -
                    coarseCurrentToReferenceTranslation.x()) < 3.0F);
    assert(std::abs(nativeMovingCoarseResult.value.pose(1, 3) -
                    coarseCurrentToReferenceTranslation.y()) < 3.0F);

    SurfacePoseValidatorOptions validatorOptions;
    validatorOptions.minConfidence = 0.10;
    validatorOptions.minOverlap = 0.20;
    validatorOptions.minCorrespondenceCount = 8;
    validatorOptions.maxResidualMm = 1.0;
    validatorOptions.maxPoseUpdateTranslationMm = 4.0;
    validatorOptions.maxUngroundedReferencePoseUpdateTranslationMm = 2.5;
    validatorOptions.maxUngroundedReferencePoseUpdateRotationRad = 0.20;
    SurfacePoseValidator surfaceValidator(validatorOptions);
    ValidationInput geometryValidation;
    geometryValidation.frameId = 41;
    geometryValidation.alignment.status = TrackingStatusCode::Ok;
    geometryValidation.alignment.poseValid = true;
    geometryValidation.alignment.stable = true;
    geometryValidation.alignment.confidence = 0.85;
    geometryValidation.alignment.overlap = 0.65;
    geometryValidation.alignment.correspondenceCount = 32;
    geometryValidation.alignment.residual = 0.25;
    geometryValidation.alignment.poseUpdateTranslationMm = 0.8;
    geometryValidation.alignment.poseUpdateRotationRad = 0.02;
    geometryValidation.referenceQuality.validCount = 100;
    geometryValidation.referenceQuality.overlap = 0.8;
    geometryValidation.reference.quality = geometryValidation.referenceQuality;
    geometryValidation.frameQuality.status = TrackingStatusCode::Ok;
    geometryValidation.frameQuality.reason = FrameQualityReason::None;
    geometryValidation.frameQuality.validPointCount = 100U;
    geometryValidation.frameQuality.totalPointCount = 200U;
    geometryValidation.frameQuality.validRatio = 0.5;
    auto acceptedGeometry = surfaceValidator.decide(geometryValidation);
    assert(acceptedGeometry);
    assert(acceptedGeometry.value.type == TrackingDecisionType::Accepted);
    assert(!acceptedGeometry.value.largeUpdateRecoveryUsed);
    assert(surfaceValidator.summary().acceptedCount == 1);

    ValidationInput lowOverlapStableLegacyIcp = geometryValidation;
    lowOverlapStableLegacyIcp.alignment.overlap = 0.05;
    lowOverlapStableLegacyIcp.alignment.legacyIcpUsed = true;
    lowOverlapStableLegacyIcp.alignment.legacyIcpCandidateValid = true;
    lowOverlapStableLegacyIcp.alignment.legacyIcpStable = true;
    auto acceptedLowOverlapLegacyIcp =
        surfaceValidator.decide(lowOverlapStableLegacyIcp);
    assert(acceptedLowOverlapLegacyIcp);
    assert(acceptedLowOverlapLegacyIcp.value.type ==
           TrackingDecisionType::Accepted);
    assert(surfaceValidator.summary().legacyIcpTrackingAcceptedCount == 1);

    SurfacePoseValidatorOptions strictLowOverlapOptions = validatorOptions;
    strictLowOverlapOptions.acceptStableLegacyIcpTrackingPose = false;
    SurfacePoseValidator strictLowOverlapValidator(strictLowOverlapOptions);
    auto rejectedLowOverlapLegacyIcp =
        strictLowOverlapValidator.decide(lowOverlapStableLegacyIcp);
    assert(!rejectedLowOverlapLegacyIcp);
    assert(rejectedLowOverlapLegacyIcp.value.reason ==
           TrackingRiskReason::LowOverlap);
    assert(strictLowOverlapValidator.summary().lowOverlapCount == 1);
    assert(strictLowOverlapValidator.summary().legacyIcpTrackingAcceptedCount == 0);

    SurfacePoseValidatorOptions largeStepCorrOptions = validatorOptions;
    largeStepCorrOptions.minLargeStepCorrespondenceCount = 64;
    largeStepCorrOptions.largeStepLowCorrespondenceTranslationMm = 3.0;
    largeStepCorrOptions.largeStepLowCorrespondenceRotationRad = 0.05;
    SurfacePoseValidator largeStepCorrValidator(largeStepCorrOptions);
    ValidationInput largeStepLowCorr = geometryValidation;
    largeStepLowCorr.alignment.pose = Eigen::Matrix4f::Identity();
    largeStepLowCorr.alignment.pose(0, 3) = 3.5F;
    largeStepLowCorr.lastAcceptedPose = Eigen::Matrix4f::Identity();
    largeStepLowCorr.lastAcceptedPoseValid = true;
    largeStepLowCorr.lastAcceptedFrameId = 40;
    largeStepLowCorr.alignment.correspondenceCount = 32;
    auto rejectedLargeStepLowCorr =
        largeStepCorrValidator.decide(largeStepLowCorr);
    assert(!rejectedLargeStepLowCorr);
    assert(rejectedLargeStepLowCorr.value.reason ==
           TrackingRiskReason::LowCorrespondence);
    assert(largeStepCorrValidator.summary().largeStepLowCorrespondenceCount ==
           1);
    largeStepLowCorr.alignment.correspondenceCount = 64;
    auto acceptedLargeStepEnoughCorr =
        largeStepCorrValidator.decide(largeStepLowCorr);
    assert(acceptedLargeStepEnoughCorr);
    assert(acceptedLargeStepEnoughCorr.value.type ==
           TrackingDecisionType::Accepted);
    MotionPriorCandidate particleRecoveryPrior;
    particleRecoveryPrior.source = MotionPriorSource::ParticleFallback;
    particleRecoveryPrior.poseValid = true;
    particleRecoveryPrior.confidence = 0.9;
    SurfacePoseValidator particleLargeTranslationCorrValidator(
        largeStepCorrOptions);
    ValidationInput particleLargeTranslationLowCorr = largeStepLowCorr;
    particleLargeTranslationLowCorr.alignment.correspondenceCount = 32;
    particleLargeTranslationLowCorr.priorCandidates = {particleRecoveryPrior};
    auto rejectedParticleLargeTranslationLowCorr =
        particleLargeTranslationCorrValidator.decide(
            particleLargeTranslationLowCorr);
    assert(!rejectedParticleLargeTranslationLowCorr);
    assert(rejectedParticleLargeTranslationLowCorr.value.reason ==
           TrackingRiskReason::LowCorrespondence);
    assert(particleLargeTranslationCorrValidator.summary()
               .largeStepLowCorrespondenceCount == 1);
    SurfacePoseValidator particleLargeRotationCorrValidator(
        largeStepCorrOptions);
    ValidationInput particleLargeRotationLowCorr = geometryValidation;
    particleLargeRotationLowCorr.alignment.pose = Eigen::Matrix4f::Identity();
    const float largeRotationRad = 0.06F;
    particleLargeRotationLowCorr.alignment.pose(0, 0) =
        std::cos(largeRotationRad);
    particleLargeRotationLowCorr.alignment.pose(0, 1) =
        -std::sin(largeRotationRad);
    particleLargeRotationLowCorr.alignment.pose(1, 0) =
        std::sin(largeRotationRad);
    particleLargeRotationLowCorr.alignment.pose(1, 1) =
        std::cos(largeRotationRad);
    particleLargeRotationLowCorr.lastAcceptedPose = Eigen::Matrix4f::Identity();
    particleLargeRotationLowCorr.lastAcceptedPoseValid = true;
    particleLargeRotationLowCorr.lastAcceptedFrameId = 40;
    particleLargeRotationLowCorr.alignment.correspondenceCount = 32;
    particleLargeRotationLowCorr.priorCandidates = {particleRecoveryPrior};
    auto acceptedParticleLargeRotationLowCorr =
        particleLargeRotationCorrValidator.decide(
            particleLargeRotationLowCorr);
    assert(acceptedParticleLargeRotationLowCorr);
    assert(acceptedParticleLargeRotationLowCorr.value.type ==
           TrackingDecisionType::Accepted);
    assert(particleLargeRotationCorrValidator.summary()
               .largeStepLowCorrespondenceCount == 0);
    SurfacePoseValidatorOptions pointCountValidatorOptions = validatorOptions;
    pointCountValidatorOptions.minFrameValidPointCount = 101U;
    SurfacePoseValidator pointCountValidator(pointCountValidatorOptions);
    auto rejectedLowPointCount = pointCountValidator.decide(geometryValidation);
    assert(!rejectedLowPointCount);
    assert(rejectedLowPointCount.value.reason == TrackingRiskReason::FrameQualityLow);
    assert(pointCountValidator.summary().lowFramePointCount == 1);
    assert(pointCountValidator.summary().lastFrameValidPointCount == 100U);
    geometryValidation.alignment.residual = 3.0;
    auto rejectedResidual = surfaceValidator.decide(geometryValidation);
    assert(!rejectedResidual);
    assert(rejectedResidual.value.reason == TrackingRiskReason::HighResidual);
    assert(surfaceValidator.summary().highResidualCount == 1);
    geometryValidation.alignment.residual = 0.25;
    geometryValidation.alignment.poseUpdateTranslationMm = 9.0;
    auto rejectedJump = surfaceValidator.decide(geometryValidation);
    assert(!rejectedJump);
    assert(rejectedJump.value.reason == TrackingRiskReason::LargeJump);
    assert(surfaceValidator.summary().largeJumpCount == 1);
    geometryValidation.alignment.poseUpdateTranslationMm = 3.0;
    geometryValidation.alignment.poseUpdateRotationRad = 0.02;
    auto rejectedUngroundedReference = surfaceValidator.decide(geometryValidation);
    assert(!rejectedUngroundedReference);
    assert(rejectedUngroundedReference.value.reason ==
           TrackingRiskReason::ReferenceInsufficient);
    assert(surfaceValidator.summary().ungroundedReferenceLargeUpdateCount == 1);
    SurfacePoseValidatorOptions staleAnchorOptions = validatorOptions;
    staleAnchorOptions.maxUngroundedReferencePoseUpdateTranslationMm = 0.0;
    staleAnchorOptions.maxUngroundedReferencePoseUpdateRotationRad = 0.0;
    staleAnchorOptions.maxUngroundedReferenceStepFromLastAcceptedTranslationMm =
        16.0;
    staleAnchorOptions.maxUngroundedReferenceStepFromLastAcceptedRotationRad =
        0.50;
    staleAnchorOptions.minUngroundedReferenceStepFromLastAcceptedFrameGap = 8;
    SurfacePoseValidator staleAnchorValidator(staleAnchorOptions);
    ValidationInput staleAnchorValidation = geometryValidation;
    staleAnchorValidation.frameId = 41;
    staleAnchorValidation.alignment.pose = Eigen::Matrix4f::Identity();
    staleAnchorValidation.alignment.pose(0, 3) = 23.0F;
    staleAnchorValidation.alignment.poseUpdateTranslationMm = 0.8;
    staleAnchorValidation.alignment.poseUpdateRotationRad = 0.02;
    staleAnchorValidation.lastAcceptedPose = Eigen::Matrix4f::Identity();
    staleAnchorValidation.lastAcceptedPoseValid = true;
    staleAnchorValidation.lastAcceptedFrameId = 40;
    staleAnchorValidation.reference.supportsLargeUpdateRecovery = false;
    auto acceptedAdjacentUngroundedReference =
        staleAnchorValidator.decide(staleAnchorValidation);
    assert(acceptedAdjacentUngroundedReference);
    assert(acceptedAdjacentUngroundedReference.value.type ==
           TrackingDecisionType::Accepted);
    staleAnchorValidation.lastAcceptedFrameId = 4;
    auto rejectedStaleUngroundedReference =
        staleAnchorValidator.decide(staleAnchorValidation);
    assert(!rejectedStaleUngroundedReference);
    assert(rejectedStaleUngroundedReference.value.reason ==
           TrackingRiskReason::ReferenceInsufficient);
    assert(staleAnchorValidator.summary().ungroundedReferenceLargeUpdateCount ==
           1);
    assert(staleAnchorValidator.summary().lastUngroundedReferenceFrameGap ==
           37);
    assert(std::abs(staleAnchorValidator.summary()
                        .lastUngroundedReferenceStepFromLastAcceptedTranslationMm -
                    23.0) < 0.01);
    SurfacePoseValidatorOptions defaultStalePriorityOptions = validatorOptions;
    defaultStalePriorityOptions.maxUngroundedReferencePoseUpdateTranslationMm = 0.0;
    defaultStalePriorityOptions.maxUngroundedReferencePoseUpdateRotationRad = 0.0;
    defaultStalePriorityOptions.maxUngroundedReferenceStepFromLastAcceptedTranslationMm =
        8.0;
    defaultStalePriorityOptions.maxUngroundedReferenceStepFromLastAcceptedRotationRad =
        0.50;
    defaultStalePriorityOptions.minUngroundedReferenceStepFromLastAcceptedFrameGap = 8;
    defaultStalePriorityOptions.maxStaleAcceptedPoseStepFromLastAcceptedTranslationMm =
        8.0;
    defaultStalePriorityOptions.maxStaleAcceptedPoseStepFromLastAcceptedRotationRad =
        0.15;
    defaultStalePriorityOptions.minStaleAcceptedPoseStepFromLastAcceptedFrameGap = 8;
    SurfacePoseValidator defaultStalePriorityValidator(defaultStalePriorityOptions);
    ValidationInput defaultStalePriorityValidation = geometryValidation;
    defaultStalePriorityValidation.frameId = 41;
    defaultStalePriorityValidation.alignment.pose = Eigen::Matrix4f::Identity();
    defaultStalePriorityValidation.alignment.pose(0, 3) = 10.0F;
    defaultStalePriorityValidation.alignment.poseUpdateTranslationMm = 0.8;
    defaultStalePriorityValidation.alignment.poseUpdateRotationRad = 0.02;
    defaultStalePriorityValidation.lastAcceptedPose = Eigen::Matrix4f::Identity();
    defaultStalePriorityValidation.lastAcceptedPoseValid = true;
    defaultStalePriorityValidation.lastAcceptedFrameId = 4;
    defaultStalePriorityValidation.reference.supportsLargeUpdateRecovery = false;
    auto rejectedDefaultStaleUngroundedReference =
        defaultStalePriorityValidator.decide(defaultStalePriorityValidation);
    assert(!rejectedDefaultStaleUngroundedReference);
    assert(rejectedDefaultStaleUngroundedReference.value.reason ==
           TrackingRiskReason::ReferenceInsufficient);
    assert(defaultStalePriorityValidator.summary()
               .ungroundedReferenceLargeUpdateCount == 1);
    assert(defaultStalePriorityValidator.summary().staleAcceptedPoseRestartCount == 0);
    staleAnchorValidation.alignment.pose(0, 3) = 8.0F;
    auto acceptedBoundedUngroundedReference =
        staleAnchorValidator.decide(staleAnchorValidation);
    assert(acceptedBoundedUngroundedReference);
    assert(acceptedBoundedUngroundedReference.value.type ==
           TrackingDecisionType::Accepted);
    SurfacePoseValidatorOptions stalePoseOptions = validatorOptions;
    stalePoseOptions.maxStaleAcceptedPoseStepFromLastAcceptedTranslationMm =
        8.0;
    stalePoseOptions.maxStaleAcceptedPoseStepFromLastAcceptedRotationRad = 0.50;
    stalePoseOptions.minStaleAcceptedPoseStepFromLastAcceptedFrameGap = 8;
    SurfacePoseValidator stalePoseValidator(stalePoseOptions);
    ValidationInput stalePoseValidation = geometryValidation;
    stalePoseValidation.frameId = 41;
    stalePoseValidation.alignment.pose = Eigen::Matrix4f::Identity();
    stalePoseValidation.alignment.pose(0, 3) = 10.0F;
    stalePoseValidation.alignment.poseUpdateTranslationMm = 0.8;
    stalePoseValidation.alignment.poseUpdateRotationRad = 0.02;
    stalePoseValidation.lastAcceptedPose = Eigen::Matrix4f::Identity();
    stalePoseValidation.lastAcceptedPoseValid = true;
    stalePoseValidation.lastAcceptedFrameId = 4;
    stalePoseValidation.reference.supportsLargeUpdateRecovery = true;
    auto rejectedStalePoseRestart =
        stalePoseValidator.decide(stalePoseValidation);
    assert(!rejectedStalePoseRestart);
    assert(rejectedStalePoseRestart.value.reason ==
           TrackingRiskReason::LargeJump);
    assert(stalePoseValidator.summary().staleAcceptedPoseRestartCount == 1);
    assert(stalePoseValidator.summary().lastStaleAcceptedPoseFrameGap == 37);
    stalePoseValidation.lastAcceptedFrameId = 40;
    auto acceptedAdjacentPoseRestart =
        stalePoseValidator.decide(stalePoseValidation);
    assert(acceptedAdjacentPoseRestart);
    assert(acceptedAdjacentPoseRestart.value.type ==
           TrackingDecisionType::Accepted);
    geometryValidation.reference.supportsLargeUpdateRecovery = true;
    auto acceptedGroundedReference = surfaceValidator.decide(geometryValidation);
    assert(acceptedGroundedReference);
    assert(acceptedGroundedReference.value.type == TrackingDecisionType::Accepted);
    ValidationInput midRunBootstrap = geometryValidation;
    midRunBootstrap.lastAcceptedPoseValid = true;
    midRunBootstrap.referenceQuality.validCount = 0;
    midRunBootstrap.reference.quality.validCount = 0;
    midRunBootstrap.alignment.iterationCount = 0;
    midRunBootstrap.alignment.correspondenceCount = 0;
    midRunBootstrap.alignment.overlap = 0.5;
    midRunBootstrap.alignment.residual = 0.0;
    midRunBootstrap.alignment.pose = Eigen::Matrix4f::Identity();
    auto rejectedMidRunBootstrap = surfaceValidator.decide(midRunBootstrap);
    assert(!rejectedMidRunBootstrap);
    assert(rejectedMidRunBootstrap.value.reason ==
           TrackingRiskReason::LowCorrespondence);
    geometryValidation.alignment.pose = Eigen::Matrix4f::Identity();
    geometryValidation.alignment.pose(0, 3) = 6.0F;
    geometryValidation.alignment.poseUpdateTranslationMm = 9.0;
    geometryValidation.alignment.poseUpdateRotationRad = 0.02;
    geometryValidation.lastAcceptedPose = Eigen::Matrix4f::Identity();
    geometryValidation.lastAcceptedPoseValid = true;
    auto acceptedGroundedLargeUpdate = surfaceValidator.decide(geometryValidation);
    assert(acceptedGroundedLargeUpdate);
    assert(acceptedGroundedLargeUpdate.value.type == TrackingDecisionType::Accepted);
    assert(acceptedGroundedLargeUpdate.value.largeUpdateRecoveryUsed);
    assert(surfaceValidator.summary().groundedReferenceLargeUpdateCount == 1);
    assert(std::abs(surfaceValidator.summary()
                        .lastGroundedReferencePoseUpdateTranslationMm -
                    6.0) < 0.01);
    geometryValidation.reference.supportsLargeUpdateRecovery = false;
    geometryValidation.alignment.pclGicpRecoveryUsed = true;
    geometryValidation.alignment.pose(0, 3) = 7.0F;
    auto acceptedPclGicpRecovery = surfaceValidator.decide(geometryValidation);
    assert(acceptedPclGicpRecovery);
    assert(acceptedPclGicpRecovery.value.type == TrackingDecisionType::Accepted);
    assert(acceptedPclGicpRecovery.value.largeUpdateRecoveryUsed);
    assert(surfaceValidator.summary().pclGicpRecoveryLargeUpdateCount == 1);
    assert(std::abs(surfaceValidator.summary()
                        .lastPclGicpRecoveryPoseUpdateTranslationMm -
                    7.0) < 0.01);

}

} // namespace aidite::slam::tracking_v3::tests
