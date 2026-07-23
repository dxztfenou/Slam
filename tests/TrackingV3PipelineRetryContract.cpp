#include "TrackingV3RejectingComponents.h"
#include "TrackingV3PipelineRetryContract.h"

#include "DataStructures/PointImage.h"
#include "TrackingV3/Align/FineAligner.h"
#include "TrackingV3/Backend/ComputeBackend.h"
#include "TrackingV3/Commit/HistoryStateCommitStage.h"
#include "TrackingV3/History/InMemoryFrameHistory.h"
#include "TrackingV3/Init/HighestConfidencePoseInitializer.h"
#include "TrackingV3/Init/PoseInitializer.h"
#include "TrackingV3/Map/TrackingFusionSurfaceMap.h"
#include "TrackingV3/Metrics/CollectingTrackingMetricsSink.h"
#include "TrackingV3/Optimization/OptimizationScheduler.h"
#include "TrackingV3/Pipeline/BasicTrackingPipeline.h"
#include "TrackingV3/Preprocess/PreprocessStage.h"
#include "TrackingV3/Prior/MotionPriorEstimator.h"
#include "TrackingV3/Publish/CollectingResultPublisher.h"
#include "TrackingV3/Quality/FrameQualityEvaluator.h"
#include "TrackingV3/Reference/ReferenceProvider.h"
#include "TrackingV3/Surface/SurfaceFrame.h"
#include "TrackingV3/Surface/SurfaceTensor.h"
#include "TrackingV3/TrackingResult.h"
#include "TrackingV3/TrackingTypes.h"
#include "TrackingV3/Validate/PoseValidator.h"

#ifdef NDEBUG
#undef NDEBUG
#endif
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <memory>
#include <vector>

using namespace aidite::slam::tracking_v3;

namespace aidite::slam::tracking_v3::tests {
namespace {
struct TestOrderedSurfaceFrame {
    std::vector<float> positions;
    std::vector<float> normals;
    std::vector<unsigned char> colors;
    std::vector<unsigned char> validity;
    struct Payload {
        std::vector<float> positions;
        std::vector<float> normals;
        std::vector<unsigned char> colors;
        std::vector<unsigned char> validity;
    };
    std::shared_ptr<Payload> payload;
    SurfaceFrame frame;
};

void bindOwnedSurfaceFrame(TestOrderedSurfaceFrame& target,
                           const SurfaceFrameDescriptor& descriptor,
                           int height,
                           int width)
{
    target.payload = std::make_shared<TestOrderedSurfaceFrame::Payload>();
    target.payload->positions = target.positions;
    target.payload->normals = target.normals;
    target.payload->colors = target.colors;
    target.payload->validity = target.validity;
    target.frame = SurfaceFrame(descriptor, target.payload);
    (void)target.frame.storage().setTensor(SurfaceTensor::external(
        SurfaceAttributeKey::Positions,
        SurfaceScalarType::Float32,
        SurfaceTensorShape::image(height, width, 3),
        target.payload->positions.data(),
        FrameResidency::HostOnly));
    (void)target.frame.storage().setTensor(SurfaceTensor::external(
        SurfaceAttributeKey::Normals,
        SurfaceScalarType::Float32,
        SurfaceTensorShape::image(height, width, 3),
        target.payload->normals.data(),
        FrameResidency::HostOnly));
    if (!target.payload->colors.empty()) {
        (void)target.frame.storage().setTensor(SurfaceTensor::external(
            SurfaceAttributeKey::Colors,
            SurfaceScalarType::UInt8,
            SurfaceTensorShape::image(height, width, 3),
            target.payload->colors.data(),
            FrameResidency::HostOnly));
    }
    (void)target.frame.storage().setTensor(SurfaceTensor::external(
        SurfaceAttributeKey::Validity,
        SurfaceScalarType::UInt8,
        SurfaceTensorShape::image(height, width, 1),
        target.payload->validity.data(),
        FrameResidency::HostOnly));
    assert(target.frame.captureStorage(target.payload) == TrackingStatusCode::Ok);
}

class ScriptedIntegrationSurfaceMap final : public SurfaceMap {
public:
    SurfaceMapBackendKind backendKind() const noexcept override
    {
        return SurfaceMapBackendKind::PointCloud;
    }

    const char* name() const noexcept override
    {
        return "ScriptedIntegrationSurfaceMap";
    }

    TrackingResult<SurfaceMapUpdateResult> integrate(
        const SurfaceMapIntegrationRequest& request) override
    {
        const std::size_t index = integratedFrameIds.size();
        integratedFrameIds.push_back(
            request.frame != nullptr ? request.frame->frameId() : -1);
        SurfaceMapUpdateResult result;
        result.backendKind = backendKind();
        result.status = TrackingStatusCode::Ok;
        result.frameId = integratedFrameIds.back();
        result.integrated =
            index >= integrationResults.size() ? true : integrationResults[index];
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
        result.reference.quality.validCount = 128;
        result.reference.quality.overlap = 0.82;
        return TrackingResult<SurfaceMapReferenceResult>::success(result);
    }

    std::vector<bool> integrationResults;
    std::vector<int> integratedFrameIds;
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
    bindOwnedSurfaceFrame(target, descriptor, height, width);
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
    bindOwnedSurfaceFrame(target, descriptor, height, width);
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
    bindOwnedSurfaceFrame(target, descriptor, height, width);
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

class AcceptingPreprocessStage final : public PreprocessStage {
public:
    TrackingResult<PreprocessResult> run(const PreprocessInput& input) override
    {
        PreprocessResult result;
        if (input.frame == nullptr) {
            return TrackingResult<PreprocessResult>::failure(TrackingStatusCode::InvalidInput,
                                                             "AcceptingPreprocessStage",
                                                             "missing frame");
        }
        result.frameId = input.frame->frameId();
        result.status = TrackingStatusCode::Ok;
        result.residency = input.frame->residency();
        result.qualityRequest.frameId = input.frame->frameId();
        result.qualityRequest.frame = input.frame;
        result.qualityRequest.requireCpuView = true;
        result.qualityRequest.requireDepth = true;
        return TrackingResult<PreprocessResult>::success(result);
    }
};

class AcceptingFrameQualityEvaluator final : public FrameQualityEvaluator {
public:
    TrackingResult<FrameQuality> evaluate(const FrameQualityRequest& request) override
    {
        FrameQuality quality;
        quality.frameId = request.frameId;
        quality.status = TrackingStatusCode::Ok;
        quality.reason = FrameQualityReason::None;
        quality.validPointCount = validPointCount;
        quality.totalPointCount = totalPointCount;
        quality.validRatio = totalPointCount > 0U
            ? static_cast<double>(validPointCount) /
                  static_cast<double>(totalPointCount)
            : 0.0;
        quality.depthCoverage = quality.validRatio;
        return TrackingResult<FrameQuality>::success(quality);
    }

    std::size_t validPointCount = 4096U;
    std::size_t totalPointCount = 4096U;
};

class SourceEchoReferenceProvider final : public ReferenceProvider {
public:
    TrackingResult<ReferenceResult> buildReference(const ReferenceRequest& request) override
    {
        requests.push_back(request);
        capturedLastAcceptedFrameIds.push_back(request.lastAcceptedFrameId);
        ReferenceResult result;
        result.frameId = request.frameId;
        result.source = request.source;
        result.quality.validCount = 128;
        result.quality.overlap = 0.82;
        result.supportsLargeUpdateRecovery =
            request.source == ReferenceSource::TsdfRaycast;
        return TrackingResult<ReferenceResult>::success(result);
    }

    std::vector<ReferenceRequest> requests;
    std::vector<int> capturedLastAcceptedFrameIds;
};

class CapturingAcceptedFrameReferenceProvider final : public ReferenceProvider {
public:
    TrackingResult<ReferenceResult> buildReference(const ReferenceRequest& request) override
    {
        requests.push_back(request);
        capturedLastAcceptedFrameIds.push_back(
            request.lastAcceptedFrame != nullptr
                ? request.lastAcceptedFrame->frameId()
                : -1);
        const float* positionValues = nullptr;
        if (request.lastAcceptedFrame != nullptr) {
            const auto positions =
                request.lastAcceptedFrame->storage().tensor(SurfaceAttributeKey::Positions);
            if (positions && positions.value != nullptr &&
                positions.value->data() != nullptr) {
                positionValues = static_cast<const float*>(positions.value->data());
            }
        }
        capturedLastAcceptedPositionPointers.push_back(positionValues);
        capturedLastAcceptedPositionX.push_back(
            positionValues != nullptr ? positionValues[0] : 0.0F);

        ReferenceResult result;
        result.frameId = request.frameId;
        result.source = ReferenceSource::TsdfRaycast;
        result.quality.validCount = 128;
        result.quality.overlap = 0.82;
        return TrackingResult<ReferenceResult>::success(result);
    }

    std::vector<ReferenceRequest> requests;
    std::vector<int> capturedLastAcceptedFrameIds;
    std::vector<const float*> capturedLastAcceptedPositionPointers;
    std::vector<float> capturedLastAcceptedPositionX;
};

class AcceptingMotionPriorEstimator final : public MotionPriorEstimator {
public:
    TrackingResult<MotionPriorCandidateSet> estimate(const MotionPriorRequest& request) override
    {
        forceParticleRequests.push_back(request.forceParticleFallback);
        MotionPriorCandidate candidate;
        candidate.source = request.forceParticleFallback ? MotionPriorSource::ParticleFallback
                                                         : MotionPriorSource::Lk;
        candidate.pose = Eigen::Matrix4f::Identity();
        candidate.pose(0, 3) = request.forceParticleFallback ? 4.25F : 3.25F;
        candidate.poseValid = true;
        candidate.confidence = 0.9;
        candidate.inlierRatio = 0.8;
        return TrackingResult<MotionPriorCandidateSet>::success({candidate});
    }

    TrackingStatusCode notifyFrameAccepted(const SurfaceFrame& frame,
                                           const Eigen::Matrix4f& frameToMapPose) override
    {
        acceptedFrameIds.push_back(frame.frameId());
        acceptedPoseX.push_back(frameToMapPose(0, 3));
        return TrackingStatusCode::Ok;
    }

    std::vector<bool> forceParticleRequests;
    std::vector<int> acceptedFrameIds;
    std::vector<float> acceptedPoseX;
};

class AcceptingPoseInitializer final : public PoseInitializer {
public:
    TrackingResult<PoseInitializerResult> select(const PoseInitializerInput& input) override
    {
        PoseInitializerResult result;
        result.frameId = input.frameId;
        result.status = TrackingStatusCode::Ok;
        result.pose = input.priorCandidates.empty() ? Eigen::Matrix4f::Identity()
                                                    : input.priorCandidates.front().pose;
        result.poseValid = true;
        result.selectedPriorSource = MotionPriorSource::Lk;
        result.referenceSource = input.reference.source;
        result.confidence = 0.85;
        return TrackingResult<PoseInitializerResult>::success(result);
    }
};

class AcceptingFineAligner final : public FineAligner {
public:
    TrackingResult<AlignmentResult> align(const AlignmentRequest& request) override
    {
        requests.push_back(request);
        AlignmentResult result;
        result.frameId = request.frameId;
        result.status = TrackingStatusCode::Ok;
        result.pose = request.initialPose;
        result.poseValid = request.initialPoseValid;
        result.residual = 0.12;
        result.overlap = 0.82;
        result.correspondenceCount = 128;
        result.iterationCount = 4;
        result.stable = true;
        return TrackingResult<AlignmentResult>::success(result);
    }

    std::vector<AlignmentRequest> requests;
};

class NativeLegacyRetryReferenceProvider final : public ReferenceProvider {
public:
    explicit NativeLegacyRetryReferenceProvider(const SurfaceFrame& orderedFrame,
                                                const PointImage& nativeReference)
        : orderedFrame_(&orderedFrame),
          nativeReference_(&nativeReference)
    {
    }

    TrackingResult<ReferenceResult> buildReference(
        const ReferenceRequest& request) override
    {
        requests.push_back(request);

        ReferenceResult result;
        result.frameId = request.frameId;
        result.source = request.source;
        result.quality.overlap =
            request.requireNativeLegacyReference ? 0.82 : 0.50;
        result.supportsLargeUpdateRecovery =
            request.source == ReferenceSource::TsdfRaycast;
        result.provenance.requestedSource = request.source;
        result.provenance.selectionKind = ReferenceSelectionKind::Requested;

        if (request.source == ReferenceSource::TsdfRaycast) {
            result.quality.validCount =
                request.requireNativeLegacyReference ? fullValidCount
                                                     : partialValidCount;
            result.quality.sourceValidCount = fullValidCount;
            result.provenance.pointCount =
                static_cast<std::size_t>(fullValidCount);
            result.orderedReferencePose = Eigen::Matrix4f::Identity();
            result.orderedReferencePoseValid = true;
            if (request.requireNativeLegacyReference) {
                result.nativeReferenceView = nativeReference_;
                result.nativeReferenceViewKind =
                    ReferenceNativeViewKind::LegacyPointImage;
            } else {
                result.orderedReferenceFrame = orderedFrame_;
            }
        } else {
            result.quality.validCount = 128;
            result.quality.sourceValidCount = 128;
        }

        return TrackingResult<ReferenceResult>::success(result);
    }

    const SurfaceFrame* orderedFrame_ = nullptr;
    const PointImage* nativeReference_ = nullptr;
    int partialValidCount = 84061;
    int fullValidCount = 169600;
    std::vector<ReferenceRequest> requests;
};

class NativeLegacyRetryFineAligner final : public FineAligner {
public:
    TrackingResult<AlignmentResult> align(
        const AlignmentRequest& request) override
    {
        requests.push_back(request);

        AlignmentResult result;
        result.frameId = request.frameId;
        result.status = TrackingStatusCode::Ok;
        result.pose = request.initialPose;
        result.poseValid = request.initialPoseValid;
        result.iterationCount = 4;
        result.confidence = 0.85;
        result.stable = true;

        if (request.referenceSource != ReferenceSource::TsdfRaycast) {
            result.residual = 0.01;
            result.overlap = 0.90;
            result.correspondenceCount = 4096;
            return TrackingResult<AlignmentResult>::success(result);
        }

        result.legacyIcpAttempted = true;
        if (request.reference.nativeReferenceViewKind ==
                ReferenceNativeViewKind::LegacyPointImage &&
            request.reference.nativeReferenceView != nullptr) {
            const auto* nativeImage =
                static_cast<const PointImage*>(
                    request.reference.nativeReferenceView);
            result.legacyIcpUsed = true;
            result.legacyIcpCandidateValid = true;
            result.legacyIcpStable = true;
            result.legacyIcpCandidateResidual = 0.01;
            result.legacyIcpCandidateOverlap = 0.80;
            result.legacyIcpCandidateCorrespondenceCount = 9201;
            result.legacyIcpFixedValidCount =
                nativeImage->count_vaildNum();
            result.legacyIcpMovingValidCount = 35412;
            result.residual = 0.01;
            result.overlap = 0.80;
            result.correspondenceCount = 9201;
            return TrackingResult<AlignmentResult>::success(result);
        }

        result.legacyIcpFailed = true;
        result.legacyIcpRetVal = 7;
        result.legacyIcpCandidateValid = false;
        result.legacyIcpCandidateResidual = 0.0;
        result.legacyIcpCandidateOverlap = 0.0;
        result.legacyIcpCandidateCorrespondenceCount = 0;
        result.legacyIcpFixedValidCount = 84061;
        result.legacyIcpMovingValidCount = 26117;
        result.residual = 2.08;
        result.overlap = 0.0;
        result.correspondenceCount = 0;
        auto failure = TrackingResult<AlignmentResult>::failure(
            TrackingStatusCode::ComputeFailed,
            "NativeLegacyRetryFineAligner",
            "non-native legacy ICP failed");
        failure.value = result;
        return failure;
    }

    std::vector<AlignmentRequest> requests;
};

class NativeLegacyRetryPoseValidator final : public PoseValidator {
public:
    TrackingResult<TrackingDecision> decide(
        const ValidationInput& input) override
    {
        TrackingDecision decision;
        decision.frameId = input.frameId;
        decision.pose = input.alignment.pose;
        decision.poseValid = input.alignment.poseValid;
        if (!input.lastAcceptedPoseValid ||
            input.alignment.legacyIcpUsed) {
            decision.type = TrackingDecisionType::Accepted;
            decision.reason = TrackingRiskReason::None;
            return TrackingResult<TrackingDecision>::success(decision);
        }

        decision.type = TrackingDecisionType::RejectedRecoverable;
        decision.reason = TrackingRiskReason::LegacyFailure;
        auto failure = TrackingResult<TrackingDecision>::failure(
            TrackingStatusCode::ComputeFailed,
            "NativeLegacyRetryPoseValidator",
            "legacy ICP needs a native legacy reference view");
        failure.value = decision;
        return failure;
    }
};

class AcceptingPoseValidator final : public PoseValidator {
public:
    TrackingResult<TrackingDecision> decide(const ValidationInput& input) override
    {
        TrackingDecision decision;
        decision.frameId = input.frameId;
        decision.type = TrackingDecisionType::Accepted;
        decision.reason = TrackingRiskReason::None;
        decision.pose = input.alignment.pose;
        decision.poseValid = input.alignment.poseValid;
        return TrackingResult<TrackingDecision>::success(decision);
    }
};

class TsdfOnlyAcceptingPoseValidator final : public PoseValidator {
public:
    TrackingResult<TrackingDecision> decide(const ValidationInput& input) override
    {
        ++callCount;
        TrackingDecision decision;
        decision.frameId = input.frameId;
        decision.pose = input.alignment.pose;
        decision.poseValid = input.alignment.poseValid;
        if (input.reference.source == ReferenceSource::TsdfRaycast) {
            decision.type = TrackingDecisionType::Accepted;
            decision.reason = TrackingRiskReason::None;
            return TrackingResult<TrackingDecision>::success(decision);
        }

        decision.type = TrackingDecisionType::RejectedRecoverable;
        decision.reason = TrackingRiskReason::HighResidual;
        auto failure = TrackingResult<TrackingDecision>::failure(
            TrackingStatusCode::ComputeFailed,
            "TsdfOnlyAcceptingPoseValidator",
            "non-TSDF reference rejected for retry contract");
        failure.value = decision;
        return failure;
    }

    int callCount = 0;
};

class ParticlePriorTsdfAcceptingPoseValidator final : public PoseValidator {
public:
    TrackingResult<TrackingDecision> decide(const ValidationInput& input) override
    {
        ++callCount;
        TrackingDecision decision;
        decision.frameId = input.frameId;
        decision.pose = input.alignment.pose;
        decision.poseValid = input.alignment.poseValid;
        const bool particlePrior = std::any_of(
            input.priorCandidates.begin(),
            input.priorCandidates.end(),
            [](const MotionPriorCandidate& candidate) noexcept {
                return candidate.source == MotionPriorSource::ParticleFallback;
            });
        if (!input.lastAcceptedPoseValid ||
            (input.reference.source == ReferenceSource::TsdfRaycast &&
             particlePrior)) {
            decision.type = TrackingDecisionType::Accepted;
            decision.reason = TrackingRiskReason::None;
            return TrackingResult<TrackingDecision>::success(decision);
        }

        decision.type = TrackingDecisionType::RejectedRecoverable;
        decision.reason = TrackingRiskReason::HighResidual;
        auto failure = TrackingResult<TrackingDecision>::failure(
            TrackingStatusCode::ComputeFailed,
            "ParticlePriorTsdfAcceptingPoseValidator",
            "raycast particle-prior retry required");
        failure.value = decision;
        return failure;
    }

    int callCount = 0;
};

} // namespace

void runTrackingV3PipelineRetryContract()
{
    ComputeContext context;
    ContractRejectingCoarseAligner rejectingCoarseAligner;

    TestOrderedSurfaceFrame pipelineInputFrame;
    buildShiftedLkSurfaceFrame(pipelineInputFrame,
                               31,
                               48,
                               48,
                               0,
                               Eigen::Vector3f::Zero());
    TrackingPipelineInput pipelineInput;
    pipelineInput.frame = &pipelineInputFrame.frame;
    pipelineInput.context = context;

    AcceptingPreprocessStage acceptingPreprocess;
    AcceptingFrameQualityEvaluator acceptingQuality;
    AcceptingMotionPriorEstimator acceptingPrior;
    AcceptingPoseInitializer acceptingInitializer;
    AcceptingPoseValidator acceptingValidator;
    ContractRejectingReLOCAdapter acceptingReloc;
    SourceEchoReferenceProvider anchorTsdfContextReference;
    AcceptingMotionPriorEstimator anchorTsdfContextPrior;
    AcceptingFineAligner anchorTsdfContextAligner;
    InMemoryFrameHistory anchorTsdfContextHistory;
    HistoryStateCommitStage anchorTsdfContextCommit(anchorTsdfContextHistory);
    CollectingTrackingMetricsSink anchorTsdfContextMetrics;
    CollectingResultPublisher anchorTsdfContextPublisher;
    OptimizationScheduler anchorTsdfContextScheduler;
    ScriptedIntegrationSurfaceMap anchorTsdfContextMap;
    anchorTsdfContextMap.integrationResults = {true, false, true};
    BasicTrackingPipelineOptions anchorTsdfContextOptions;
    anchorTsdfContextOptions.preferTsdfRaycastReference = true;
    BasicTrackingPipeline anchorTsdfContextPipeline(
        acceptingPreprocess,
        acceptingQuality,
        anchorTsdfContextReference,
        rejectingCoarseAligner,
        anchorTsdfContextPrior,
        acceptingInitializer,
        anchorTsdfContextAligner,
        acceptingValidator,
        acceptingReloc,
        anchorTsdfContextCommit,
        anchorTsdfContextMetrics,
        anchorTsdfContextPublisher,
        anchorTsdfContextScheduler,
        &anchorTsdfContextMap,
        anchorTsdfContextOptions);
    TestOrderedSurfaceFrame latestTsdfFrame0;
    TestOrderedSurfaceFrame latestTsdfFrame1;
    TestOrderedSurfaceFrame latestTsdfFrame2;
    buildProjectiveSurfaceFrame(latestTsdfFrame0,
                                501,
                                8,
                                6,
                                Eigen::Vector3f::Zero());
    buildProjectiveSurfaceFrame(latestTsdfFrame1,
                                502,
                                8,
                                6,
                                Eigen::Vector3f(0.1F, 0.0F, 0.0F));
    buildProjectiveSurfaceFrame(latestTsdfFrame2,
                                503,
                                8,
                                6,
                                Eigen::Vector3f(0.2F, 0.0F, 0.0F));
    TrackingPipelineInput latestTsdfInput;
    latestTsdfInput.context = context;
    latestTsdfInput.frame = &latestTsdfFrame0.frame;
    auto latestTsdfFirst = anchorTsdfContextPipeline.process(latestTsdfInput);
    assert(latestTsdfFirst);
    latestTsdfInput.frame = &latestTsdfFrame1.frame;
    auto latestTsdfSecond = anchorTsdfContextPipeline.process(latestTsdfInput);
    assert(latestTsdfSecond);
    latestTsdfInput.frame = &latestTsdfFrame2.frame;
    auto latestTsdfThird = anchorTsdfContextPipeline.process(latestTsdfInput);
    assert(latestTsdfThird);
    assert(anchorTsdfContextMap.integratedFrameIds.size() == 3);
    assert(anchorTsdfContextMap.integratedFrameIds[0] == 501);
    assert(anchorTsdfContextMap.integratedFrameIds[1] == 502);
    assert(anchorTsdfContextMap.integratedFrameIds[2] == 503);
    assert(anchorTsdfContextReference.requests.size() == 3);
    assert(anchorTsdfContextReference.requests[0].source ==
           ReferenceSource::ProjectiveMapAssociation);
    assert(anchorTsdfContextReference.requests[1].source ==
           ReferenceSource::TsdfRaycast);
    assert(anchorTsdfContextReference.requests[2].source ==
           ReferenceSource::TsdfRaycast);
    assert(anchorTsdfContextReference.capturedLastAcceptedFrameIds[1] ==
           latestTsdfFrame0.frame.frameId());
    assert(anchorTsdfContextReference.capturedLastAcceptedFrameIds[2] ==
           latestTsdfFrame1.frame.frameId());

    TestOrderedSurfaceFrame retainedFrame0;
    TestOrderedSurfaceFrame retainedFrame1;
    buildProjectiveSurfaceFrame(retainedFrame0,
                                41,
                                8,
                                6,
                                Eigen::Vector3f::Zero());
    buildProjectiveSurfaceFrame(retainedFrame1,
                                42,
                                8,
                                6,
                                Eigen::Vector3f(0.1F, 0.0F, 0.0F));
    const float retainedOriginalX = retainedFrame0.positions.front();
    AcceptingPreprocessStage retainedPreprocess;
    AcceptingFrameQualityEvaluator retainedQuality;
    CapturingAcceptedFrameReferenceProvider retainedReference;
    AcceptingMotionPriorEstimator retainedPrior;
    AcceptingPoseInitializer retainedInitializer;
    AcceptingFineAligner retainedAligner;
    AcceptingPoseValidator retainedValidator;
    ContractRejectingReLOCAdapter retainedReloc;
    InMemoryFrameHistory retainedHistory;
    HistoryStateCommitStage retainedCommit(retainedHistory);
    CollectingTrackingMetricsSink retainedMetrics;
    CollectingResultPublisher retainedPublisher;
    OptimizationScheduler retainedScheduler;
    BasicTrackingPipeline retainedPipeline(retainedPreprocess,
                                           retainedQuality,
                                           retainedReference,
                                           rejectingCoarseAligner,
                                           retainedPrior,
                                           retainedInitializer,
                                           retainedAligner,
                                           retainedValidator,
                                           retainedReloc,
                                           retainedCommit,
                                           retainedMetrics,
                                           retainedPublisher,
                                           retainedScheduler);
    TrackingPipelineInput retainedInput;
    retainedInput.context = context;
    retainedInput.frame = &retainedFrame0.frame;
    auto retainedFirstResult = retainedPipeline.process(retainedInput);
    assert(retainedFirstResult);
    assert(retainedFirstResult.value.decision.type == TrackingDecisionType::Accepted);
    retainedFrame0.positions.front() = retainedOriginalX + 1000.0F;
    retainedInput.frame = &retainedFrame1.frame;
    auto retainedSecondResult = retainedPipeline.process(retainedInput);
    assert(retainedSecondResult);
    assert(retainedSecondResult.value.decision.type == TrackingDecisionType::Accepted);
    assert(retainedReference.requests.size() == 2);
    assert(retainedReference.capturedLastAcceptedFrameIds[0] == -1);
    assert(retainedReference.capturedLastAcceptedFrameIds[1] ==
           retainedFrame0.frame.frameId());
    assert(retainedReference.capturedLastAcceptedPositionPointers[1] != nullptr);
    assert(retainedReference.capturedLastAcceptedPositionPointers[1] !=
           retainedFrame0.positions.data());
    assert(std::abs(retainedReference.capturedLastAcceptedPositionX[1] -
                    retainedOriginalX) < 0.001F);

    SourceEchoReferenceProvider retryReference;
    AcceptingFineAligner retryAligner;
    TsdfOnlyAcceptingPoseValidator retryValidator;
    InMemoryFrameHistory retryHistory;
    HistoryStateCommitStage retryCommit(retryHistory);
    CollectingTrackingMetricsSink retryMetrics;
    CollectingResultPublisher retryPublisher;
    OptimizationScheduler retryScheduler;
    BasicTrackingPipelineOptions retryPipelineOptions;
    retryPipelineOptions.retryRecoverableWithTsdfRaycastReference = true;
    BasicTrackingPipeline retryPipeline(acceptingPreprocess,
                                        acceptingQuality,
                                        retryReference,
                                        rejectingCoarseAligner,
                                        acceptingPrior,
                                        acceptingInitializer,
                                        retryAligner,
                                        retryValidator,
                                        acceptingReloc,
                                        retryCommit,
                                        retryMetrics,
                                        retryPublisher,
                                        retryScheduler,
                                        nullptr,
                                        retryPipelineOptions);
    auto retryPipelineResult = retryPipeline.process(pipelineInput);
    assert(retryPipelineResult);
    assert(retryPipelineResult.value.completed);
    assert(retryPipelineResult.value.decision.type == TrackingDecisionType::Accepted);
    assert(retryHistory.size() == 1);
    assert(retryReference.requests.size() == 2);
    assert(retryReference.requests[0].source ==
           ReferenceSource::ProjectiveMapAssociation);
    assert(!retryReference.requests[0].allowReferenceRescue);
    assert(retryReference.requests[1].source == ReferenceSource::TsdfRaycast);
    assert(!retryReference.requests[1].allowReferenceRescue);
    assert(retryValidator.callCount == 2);
    assert(retryMetrics.frameSummaryCount() == 1);
    assert(retryMetrics.frameSummaries().front().referenceSource ==
           ReferenceSource::TsdfRaycast);
    assert(retryMetrics.frameSummaries().front().finalAttemptKind == 1);
    assert(retryMetrics.frameSummaries().front().primaryAttemptDecisionType ==
           TrackingDecisionType::RejectedRecoverable);
    assert(retryMetrics.frameSummaries().front().tsdfRetryAttempted);
    assert(retryMetrics.frameSummaries().front().tsdfRetryAccepted);
    assert(!retryMetrics.frameSummaries().front().particlePriorRetryAttempted);

    SourceEchoReferenceProvider orderedRetryReference;
    AcceptingMotionPriorEstimator orderedRetryPrior;
    AcceptingFineAligner orderedRetryAligner;
    TsdfOnlyAcceptingPoseValidator orderedRetryValidator;
    InMemoryFrameHistory orderedRetryHistory;
    HistoryStateCommitStage orderedRetryCommit(orderedRetryHistory);
    CollectingTrackingMetricsSink orderedRetryMetrics;
    CollectingResultPublisher orderedRetryPublisher;
    OptimizationScheduler orderedRetryScheduler;
    BasicTrackingPipelineOptions orderedRetryOptions;
    orderedRetryOptions.retryRecoverableWithTsdfRaycastReference = true;
    orderedRetryOptions.retryParticlePriorBeforeReferenceRescue = true;
    BasicTrackingPipeline orderedRetryPipeline(acceptingPreprocess,
                                               acceptingQuality,
                                               orderedRetryReference,
                                               rejectingCoarseAligner,
                                               orderedRetryPrior,
                                               acceptingInitializer,
                                               orderedRetryAligner,
                                               orderedRetryValidator,
                                               acceptingReloc,
                                               orderedRetryCommit,
                                               orderedRetryMetrics,
                                               orderedRetryPublisher,
                                               orderedRetryScheduler,
                                               nullptr,
                                               orderedRetryOptions);
    auto orderedRetryResult = orderedRetryPipeline.process(pipelineInput);
    assert(orderedRetryResult);
    assert(orderedRetryResult.value.decision.type == TrackingDecisionType::Accepted);
    assert(orderedRetryReference.requests.size() == 3);
    assert(orderedRetryReference.requests[0].source ==
           ReferenceSource::ProjectiveMapAssociation);
    assert(!orderedRetryReference.requests[0].allowReferenceRescue);
    assert(orderedRetryReference.requests[1].source ==
           ReferenceSource::ProjectiveMapAssociation);
    assert(!orderedRetryReference.requests[1].allowReferenceRescue);
    assert(orderedRetryReference.requests[2].source == ReferenceSource::TsdfRaycast);
    assert(!orderedRetryReference.requests[2].allowReferenceRescue);
    assert(orderedRetryPrior.forceParticleRequests.size() == 2);
    assert(!orderedRetryPrior.forceParticleRequests[0]);
    assert(orderedRetryPrior.forceParticleRequests[1]);
    assert(orderedRetryMetrics.frameSummaries().front().particlePriorRetryAttempted);
    assert(!orderedRetryMetrics.frameSummaries().front().particlePriorRetryAccepted);
    assert(orderedRetryMetrics.frameSummaries().front().tsdfRetryAttempted);
    assert(orderedRetryMetrics.frameSummaries().front().tsdfRetryAccepted);
    assert(orderedRetryMetrics.frameSummaries().front().finalAttemptKind == 1);

    SourceEchoReferenceProvider raycastParticleRetryReference;
    AcceptingMotionPriorEstimator raycastParticleRetryPrior;
    HighestConfidencePoseInitializer raycastParticleRetryInitializer;
    AcceptingFineAligner raycastParticleRetryAligner;
    ParticlePriorTsdfAcceptingPoseValidator raycastParticleRetryValidator;
    InMemoryFrameHistory raycastParticleRetryHistory;
    HistoryStateCommitStage raycastParticleRetryCommit(
        raycastParticleRetryHistory);
    CollectingTrackingMetricsSink raycastParticleRetryMetrics;
    CollectingResultPublisher raycastParticleRetryPublisher;
    OptimizationScheduler raycastParticleRetryScheduler;
    BasicTrackingPipelineOptions raycastParticleRetryOptions;
    raycastParticleRetryOptions.preferTsdfRaycastReference = true;
    raycastParticleRetryOptions.retryRecoverableWithTsdfRaycastReference = true;
    raycastParticleRetryOptions.retryParticlePriorBeforeReferenceRescue = true;
    BasicTrackingPipeline raycastParticleRetryPipeline(
        acceptingPreprocess,
        acceptingQuality,
        raycastParticleRetryReference,
        rejectingCoarseAligner,
        raycastParticleRetryPrior,
        raycastParticleRetryInitializer,
        raycastParticleRetryAligner,
        raycastParticleRetryValidator,
        acceptingReloc,
        raycastParticleRetryCommit,
        raycastParticleRetryMetrics,
        raycastParticleRetryPublisher,
        raycastParticleRetryScheduler,
        nullptr,
        raycastParticleRetryOptions);
    auto raycastParticleRetryFirst =
        raycastParticleRetryPipeline.process(pipelineInput);
    assert(raycastParticleRetryFirst);
    assert(raycastParticleRetryFirst.value.decision.type ==
           TrackingDecisionType::Accepted);
    auto raycastParticleRetrySecond =
        raycastParticleRetryPipeline.process(pipelineInput);
    assert(raycastParticleRetrySecond);
    assert(raycastParticleRetrySecond.value.decision.type ==
           TrackingDecisionType::Accepted);
    assert(raycastParticleRetryReference.requests.size() == 3);
    assert(raycastParticleRetryReference.requests[0].source ==
           ReferenceSource::ProjectiveMapAssociation);
    assert(!raycastParticleRetryReference.requests[0].allowReferenceRescue);
    assert(raycastParticleRetryReference.requests[1].source ==
           ReferenceSource::TsdfRaycast);
    assert(!raycastParticleRetryReference.requests[1].allowReferenceRescue);
    assert(raycastParticleRetryReference.requests[2].source ==
           ReferenceSource::TsdfRaycast);
    assert(!raycastParticleRetryReference.requests[2].allowReferenceRescue);
    assert(raycastParticleRetryPrior.forceParticleRequests.size() == 3);
    assert(!raycastParticleRetryPrior.forceParticleRequests[0]);
    assert(!raycastParticleRetryPrior.forceParticleRequests[1]);
    assert(raycastParticleRetryPrior.forceParticleRequests[2]);
    assert(raycastParticleRetryMetrics.frameSummaryCount() == 2);
    const TrackingFrameSummary& raycastParticleRetrySummary =
        raycastParticleRetryMetrics.frameSummaries().back();
    assert(raycastParticleRetrySummary.particlePriorRetryAttempted);
    assert(raycastParticleRetrySummary.particlePriorRetryAccepted);
    assert(raycastParticleRetrySummary.particlePriorRetryReferenceSource ==
           ReferenceSource::TsdfRaycast);
    assert(raycastParticleRetrySummary.priorSource ==
           MotionPriorSource::ParticleFallback);
    assert(raycastParticleRetrySummary.referenceSource ==
           ReferenceSource::TsdfRaycast);
    assert(raycastParticleRetrySummary.finalAttemptKind == 2);
    assert(std::any_of(raycastParticleRetryAligner.requests.begin(),
                       raycastParticleRetryAligner.requests.end(),
                       [](const AlignmentRequest& request) {
                           return request.attemptKind == 2 &&
                                  request.skipLegacyIcpReferenceAlignment;
                       }));
    assert(raycastParticleRetryPipeline.runtimeSummary()
               .particlePriorRetryLegacyIcpSkippedCount > 0);

    TestOrderedSurfaceFrame nativeRetryReferenceFrame;
    TestOrderedSurfaceFrame nativeRetryFrame0;
    TestOrderedSurfaceFrame nativeRetryFrame1;
    buildStableLegacyIcpSurfaceFrame(nativeRetryReferenceFrame,
                                     5200,
                                     16,
                                     16,
                                     Eigen::Vector3f::Zero());
    PointImage nativeRetryPointImage =
        makeLegacyPointImageFromTestFrame(nativeRetryReferenceFrame);
    buildProjectiveSurfaceFrame(nativeRetryFrame0,
                                5201,
                                16,
                                16,
                                Eigen::Vector3f::Zero());
    buildProjectiveSurfaceFrame(nativeRetryFrame1,
                                5202,
                                16,
                                16,
                                Eigen::Vector3f(0.2F, 0.0F, 0.0F));
    NativeLegacyRetryReferenceProvider nativeRetryReference(
        nativeRetryReferenceFrame.frame,
        nativeRetryPointImage);
    AcceptingMotionPriorEstimator nativeRetryPrior;
    AcceptingPoseInitializer nativeRetryInitializer;
    NativeLegacyRetryFineAligner nativeRetryAligner;
    NativeLegacyRetryPoseValidator nativeRetryValidator;
    ContractRejectingReLOCAdapter nativeRetryReloc;
    InMemoryFrameHistory nativeRetryHistory;
    HistoryStateCommitStage nativeRetryCommit(nativeRetryHistory);
    CollectingTrackingMetricsSink nativeRetryMetrics;
    CollectingResultPublisher nativeRetryPublisher;
    OptimizationScheduler nativeRetryScheduler;
    BasicTrackingPipelineOptions nativeRetryOptions;
    nativeRetryOptions.preferTsdfRaycastReference = true;
    nativeRetryOptions.retryRecoverableWithTsdfRaycastReference = true;
    nativeRetryOptions.retryRecoverableWithParticlePrior = false;
    BasicTrackingPipeline nativeRetryPipeline(
        acceptingPreprocess,
        acceptingQuality,
        nativeRetryReference,
        rejectingCoarseAligner,
        nativeRetryPrior,
        nativeRetryInitializer,
        nativeRetryAligner,
        nativeRetryValidator,
        nativeRetryReloc,
        nativeRetryCommit,
        nativeRetryMetrics,
        nativeRetryPublisher,
        nativeRetryScheduler,
        nullptr,
        nativeRetryOptions);
    TrackingPipelineInput nativeRetryInput;
    nativeRetryInput.context = context;
    nativeRetryInput.frame = &nativeRetryFrame0.frame;
    auto nativeRetryFirst = nativeRetryPipeline.process(nativeRetryInput);
    assert(nativeRetryFirst);
    assert(nativeRetryFirst.value.decision.type ==
           TrackingDecisionType::Accepted);
    nativeRetryInput.frame = &nativeRetryFrame1.frame;
    auto nativeRetrySecond = nativeRetryPipeline.process(nativeRetryInput);
    assert(nativeRetrySecond);
    assert(nativeRetrySecond.value.decision.type ==
           TrackingDecisionType::Accepted);
    assert(nativeRetryReference.requests.size() == 3);
    assert(nativeRetryReference.requests[0].source ==
           ReferenceSource::ProjectiveMapAssociation);
    assert(nativeRetryReference.requests[1].source ==
           ReferenceSource::TsdfRaycast);
    assert(!nativeRetryReference.requests[1].requireNativeLegacyReference);
    assert(nativeRetryReference.requests[2].source ==
           ReferenceSource::TsdfRaycast);
    assert(nativeRetryReference.requests[2].requireNativeLegacyReference);
    assert(nativeRetryAligner.requests.size() == 3);
    assert(nativeRetryAligner.requests[1].attemptKind == 0);
    assert(nativeRetryAligner.requests[1].reference.nativeReferenceViewKind ==
           ReferenceNativeViewKind::None);
    assert(nativeRetryAligner.requests[2].attemptKind == 1);
    assert(nativeRetryAligner.requests[2].reference.nativeReferenceViewKind ==
           ReferenceNativeViewKind::LegacyPointImage);
    assert(nativeRetryMetrics.frameSummaryCount() == 2);
    const TrackingFrameSummary& nativeRetrySummary =
        nativeRetryMetrics.frameSummaries().back();
    assert(nativeRetrySummary.primaryAttemptDecisionType ==
           TrackingDecisionType::RejectedRecoverable);
    assert(nativeRetrySummary.tsdfRetryAttempted);
    assert(nativeRetrySummary.tsdfRetryAccepted);
    assert(!nativeRetrySummary.particlePriorRetryAttempted);
    assert(nativeRetrySummary.referenceSource == ReferenceSource::TsdfRaycast);
    assert(nativeRetrySummary.finalAttemptKind == 1);
}

} // namespace aidite::slam::tracking_v3::tests
