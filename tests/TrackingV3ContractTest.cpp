#include "TrackingV3/Align/NullFineAligner.h"
#include "TrackingV3/Align/PriorPoseFineAligner.h"
#include "TrackingV3/Backend/ComputeBackend.h"
#include "TrackingV3/Backend/CpuBackend.h"
#include "TrackingV3/Backend/CudaBackend.h"
#include "TrackingV3/Backend/CudaDeviceFrameCache.h"
#include "TrackingV3/Backend/CudaOrderedReferenceQuality.h"
#include "TrackingV3/Backend/CudaRuntimeProbe.h"
#include "TrackingV3/Backend/CudaTsdfSurfaceState.h"
#include "TrackingV3/Coarse/LegacyRaycastParticleCoarseAligner.h"
#include "TrackingV3/Coarse/NullCoarseAligner.h"
#include "DataStructures/PointImage.h"
#include "TrackingV3/Backend/NullDeviceFrameCache.h"
#include "TrackingV3/Backend/NullGpuResourceManager.h"
#include "TrackingV3/Commit/HistoryStateCommitStage.h"
#include "TrackingV3/Commit/NullStateCommitStage.h"
#include "TrackingV3/FrameIngressStage.h"
#include "TrackingV3/History/InMemoryFrameHistory.h"
#include "TrackingV3/History/NullFrameHistory.h"
#include "TrackingV3/Init/HighestConfidencePoseInitializer.h"
#include "TrackingV3/Init/NullPoseInitializer.h"
#include "TrackingV3/Lifecycle/ScanLifecycleStateMachine.h"
#include "TrackingV3/Map/LegacyOctreeTsdfBackend.h"
#include "TrackingV3/Map/NullSurfaceMap.h"
#include "TrackingV3/Map/PointCloudSurfaceMap.h"
#include "TrackingV3/Map/TrackingFusionSurfaceMap.h"
#include "TrackingV3/Metrics/NullTrackingMetricsSink.h"
#include "TrackingV3/Pipeline/BasicTrackingPipeline.h"
#include "TrackingV3/Pipeline/DefaultTrackingPipelineComponents.h"
#include "TrackingV3/Pipeline/NullTrackingPipeline.h"
#include "TrackingV3/Pose/SequentialSurfacePoseProvider.h"
#include "TrackingV3/Preprocess/NullPreprocessStage.h"
#include "TrackingV3/Preprocess/PassThroughPreprocessStage.h"
#include "TrackingV3/Preprocess/SurfaceFrameIslandFilter.h"
#include "TrackingV3/Publish/NullResultPublisher.h"
#include "TrackingV3/Quality/StaticFrameQualityEvaluator.h"
#include "TrackingV3/Quality/NullFrameQualityEvaluator.h"
#include "TrackingV3/Optimization/OptimizationScheduler.h"
#include "TrackingV3/Prior/DiagnosticMotionPriorEstimator.h"
#include "TrackingV3/Prior/LkMotionPriorEstimator.h"
#include "TrackingV3/Prior/NullMotionPriorEstimator.h"
#include "TrackingV3/Prior/SequentialMotionPriorEstimator.h"
#include "TrackingV3/Recovery/NullReLOCAdapter.h"
#include "TrackingV3/Reference/NullReferenceProvider.h"
#include "TrackingV3/Reference/SurfaceMapReferenceProvider.h"
#include "TrackingV3/Reference/TrackingReferenceSurfaceMapService.h"
#include "TrackingV3/RetValAdapter.h"
#include "TrackingV3/Runner/TrackingV3ContractRunner.h"
#include "TrackingV3/Runner/TrackingV3ContractRunnerCli.h"
#include "TrackingV3/Runtime/SourceDrivenTrackingRuntime.h"
#include "TrackingV3/Source/FrameSourceDiagnostics.h"
#include "TrackingV3/Source/ScannerSurfaceFrameSource.h"
#include "TrackingV3/Source/SyntheticSurfaceFrameSource.h"
#include "TrackingV3/Surface/LegacyPointImageSurfaceAdapter.h"
#include "TrackingV3/Surface/LegacyPointImageTensorBuilder.h"
#include "TrackingV3/Surface/LegacyRangeImageSurfaceAdapter.h"
#include "TrackingV3/Surface/ScannerSurfaceFrameAdapter.h"
#include "TrackingV3/Surface/SurfaceFrame.h"
#include "TrackingV3/Surface/SurfaceStorage.h"
#include "TrackingV3/Surface/SurfaceTensor.h"
#include "TrackingV3/Surface/SurfaceView.h"
#include "TrackingV3/TrackingFacade.h"
#include "TrackingV3/TrackingResult.h"
#include "TrackingV3/TrackingSession.h"
#include "TrackingV3/TrackingTypes.h"
#include "TrackingV3/Validate/NullPoseValidator.h"
#include "TrackingV3/Validate/SurfacePoseValidator.h"

#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <tuple>
#include <string>
#include <sstream>
#include <type_traits>
#include <vector>

using namespace aidite::slam::tracking_v3;

namespace {

bool hasStageStatus(const std::vector<TrackingPipelineStageStatus>& statuses,
                    TrackingPipelineStage stage,
                    TrackingStatusCode status)
{
    for (const auto& entry : statuses) {
        if (entry.stage == stage && entry.status == status) {
            return true;
        }
    }
    return false;
}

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

class CapturingReferenceSurfaceMap final : public SurfaceMap {
public:
    SurfaceMapBackendKind backendKind() const noexcept override
    {
        return SurfaceMapBackendKind::PointCloud;
    }

    const char* name() const noexcept override
    {
        return "CapturingReferenceSurfaceMap";
    }

    TrackingResult<SurfaceMapUpdateResult> integrate(const SurfaceMapIntegrationRequest&) override
    {
        return TrackingResult<SurfaceMapUpdateResult>::failure(
            TrackingStatusCode::NotImplemented,
            name(),
            "capture map does not integrate frames");
    }

    TrackingResult<SurfaceMapReferenceResult> buildReference(
        const SurfaceMapReferenceRequest& request) override
    {
        lastReferenceRequest = request;
        SurfaceMapReferenceResult result;
        result.backendKind = backendKind();
        result.status = TrackingStatusCode::Ok;
        result.reference.frameId = request.frameId;
        result.reference.source = request.referenceSource;
        result.reference.surfaceMap = this;
        result.reference.quality.validCount = 8;
        result.reference.quality.overlap = 1.0;
        return TrackingResult<SurfaceMapReferenceResult>::success(result);
    }

    SurfaceMapReferenceRequest lastReferenceRequest;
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
};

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
    target.frame = SurfaceFrame(descriptor);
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
    target.frame = SurfaceFrame(descriptor);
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
    target.frame = SurfaceFrame(descriptor);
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
    target.frame = SurfaceFrame(descriptor);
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

class AcceptingReferenceProvider final : public ReferenceProvider {
public:
    TrackingResult<ReferenceResult> buildReference(const ReferenceRequest& request) override
    {
        requests.push_back(request);
        ReferenceResult result;
        result.frameId = request.frameId;
        result.source = ReferenceSource::TsdfRaycast;
        result.quality.validCount = 128;
        result.quality.overlap = 0.82;
        result.supportsLargeUpdateRecovery = supportsLargeUpdateRecovery;
        return TrackingResult<ReferenceResult>::success(result);
    }

    std::vector<ReferenceRequest> requests;
    bool supportsLargeUpdateRecovery = false;
};

class OrderedRaycastReferenceProvider final : public ReferenceProvider {
public:
    TrackingResult<ReferenceResult> buildReference(const ReferenceRequest& request) override
    {
        requests.push_back(request);
        ReferenceResult result;
        result.frameId = request.frameId;
        result.source = ReferenceSource::TsdfRaycast;
        result.quality.validCount = validCount;
        result.quality.sourceValidCount = sourceValidCount;
        result.quality.overlap = overlap;
        result.orderedReferenceFrame = orderedFrame;
        result.orderedReferencePose = Eigen::Matrix4f::Identity();
        result.orderedReferencePoseValid = orderedFrame != nullptr;
        return TrackingResult<ReferenceResult>::success(result);
    }

    const SurfaceFrame* orderedFrame = nullptr;
    int validCount = 128;
    int sourceValidCount = 0;
    double overlap = 0.82;
    std::vector<ReferenceRequest> requests;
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

class QualityRejectedFallbackReferenceProvider final : public ReferenceProvider {
public:
    TrackingResult<ReferenceResult> buildReference(const ReferenceRequest& request) override
    {
        requests.push_back(request);
        ReferenceResult result;
        result.frameId = request.frameId;
        result.source = ReferenceSource::ProjectiveMapAssociation;
        result.quality.validCount = 128;
        result.quality.overlap = 0.82;
        result.provenance.requestedSource = request.source;
        result.provenance.selectionKind = ReferenceSelectionKind::Fallback;
        result.provenance.qualityRejected = true;
        return TrackingResult<ReferenceResult>::success(result);
    }

    std::vector<ReferenceRequest> requests;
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

class StaticCoarseAligner final : public CoarseAligner {
public:
    TrackingResult<CoarseAlignmentResult> align(
        const CoarseAlignmentRequest& request) override
    {
        requests.push_back(request);
        if (requireLastAcceptedPose && !request.lastAcceptedPoseValid) {
            CoarseAlignmentResult result;
            result.frameId = request.frameId;
            result.status = TrackingStatusCode::NotImplemented;
            auto failure = TrackingResult<CoarseAlignmentResult>::failure(
                TrackingStatusCode::NotImplemented,
                "StaticCoarseAligner",
                "waiting for accepted tracking context");
            failure.value = result;
            return failure;
        }
        CoarseAlignmentResult result;
        result.frameId = request.frameId;
        result.status = TrackingStatusCode::Ok;
        result.source = CoarseAlignmentSource::ReferenceParticle;
        result.attempted = true;
        result.pose = Eigen::Matrix4f::Identity();
        result.pose(0, 3) = poseX;
        result.poseValid = true;
        result.confidence = confidence;
        result.roughResidual = roughResidual;
        result.correspondenceCount = correspondenceCount;
        result.referenceSource = request.reference.source;
        result.referenceFrameId = request.reference.frameId;
        return TrackingResult<CoarseAlignmentResult>::success(result);
    }

    std::vector<CoarseAlignmentRequest> requests;
    float poseX = 8.5F;
    double confidence = 0.95;
    double roughResidual = 0.02;
    int correspondenceCount = 2048;
    bool requireLastAcceptedPose = false;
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

class ParticleAndCvMotionPriorEstimator final : public MotionPriorEstimator {
public:
    TrackingResult<MotionPriorCandidateSet> estimate(
        const MotionPriorRequest& request) override
    {
        forceParticleRequests.push_back(request.forceParticleFallback);
        MotionPriorCandidate particle;
        particle.source = MotionPriorSource::ParticleFallback;
        particle.pose = Eigen::Matrix4f::Identity();
        particle.pose(0, 3) = 4.0F;
        particle.poseValid = true;
        particle.confidence = 0.90;
        particle.roughResidual = 0.04;
        particle.overlap = 0.70;
        particle.correspondenceCount = 2000;

        if (request.forceParticleFallback) {
            return TrackingResult<MotionPriorCandidateSet>::success({particle});
        }

        MotionPriorCandidate constantVelocity;
        constantVelocity.source = MotionPriorSource::ConstantVelocity;
        constantVelocity.pose = Eigen::Matrix4f::Identity();
        constantVelocity.pose(0, 3) = 1.0F;
        constantVelocity.poseValid = true;
        constantVelocity.confidence = 0.80;
        constantVelocity.roughResidual = 0.01;
        constantVelocity.overlap = 0.90;
        constantVelocity.correspondenceCount = 4000;
        return TrackingResult<MotionPriorCandidateSet>::success(
            {particle, constantVelocity});
    }

    std::vector<bool> forceParticleRequests;
};

class ArbiterPriorHypothesisMotionPriorEstimator final
    : public MotionPriorEstimator {
public:
    TrackingResult<MotionPriorCandidateSet> estimate(
        const MotionPriorRequest& request) override
    {
        forceParticleRequests.push_back(request.forceParticleFallback);

        MotionPriorCandidate constantVelocity;
        constantVelocity.source = MotionPriorSource::ConstantVelocity;
        constantVelocity.pose = Eigen::Matrix4f::Identity();
        constantVelocity.pose(0, 3) =
            request.frameId <= bootstrapFrameId ? 0.0F : 0.5F;
        constantVelocity.poseValid = true;
        constantVelocity.confidence = 0.90;
        constantVelocity.roughResidual = 0.02;
        constantVelocity.overlap = 0.70;
        constantVelocity.correspondenceCount = 2048;

        if (request.forceParticleFallback) {
            MotionPriorCandidate forcedParticle;
            forcedParticle.source = MotionPriorSource::ParticleFallback;
            forcedParticle.pose = Eigen::Matrix4f::Identity();
            forcedParticle.pose(0, 3) = 4.0F;
            forcedParticle.poseValid = true;
            forcedParticle.confidence = 0.95;
            forcedParticle.roughResidual = 0.01;
            forcedParticle.overlap = 0.90;
            forcedParticle.correspondenceCount = 4096;
            return TrackingResult<MotionPriorCandidateSet>::success(
                {forcedParticle});
        }

        if (request.frameId <= bootstrapFrameId) {
            return TrackingResult<MotionPriorCandidateSet>::success(
                {constantVelocity});
        }

        MotionPriorCandidate particle;
        particle.source = MotionPriorSource::ParticleFallback;
        particle.pose = Eigen::Matrix4f::Identity();
        particle.pose(0, 3) = 4.0F;
        particle.poseValid = true;
        particle.confidence = 0.80;
        particle.roughResidual = 0.01;
        particle.overlap = 0.90;
        particle.correspondenceCount = 4096;
        return TrackingResult<MotionPriorCandidateSet>::success(
            {constantVelocity, particle});
    }

    TrackingStatusCode notifyFrameAccepted(
        const SurfaceFrame& frame,
        const Eigen::Matrix4f& frameToMapPose) override
    {
        acceptedFrameIds.push_back(frame.frameId());
        acceptedPoseX.push_back(frameToMapPose(0, 3));
        return TrackingStatusCode::Ok;
    }

    int bootstrapFrameId = 31;
    std::vector<bool> forceParticleRequests;
    std::vector<int> acceptedFrameIds;
    std::vector<float> acceptedPoseX;
};

class TrackingOnlyCandidateMotionPriorEstimator final : public MotionPriorEstimator {
public:
    TrackingResult<MotionPriorCandidateSet> estimate(
        const MotionPriorRequest& request) override
    {
        forceParticleRequests.push_back(request.forceParticleFallback);

        MotionPriorCandidate primary;
        primary.source = MotionPriorSource::ConstantVelocity;
        primary.pose = Eigen::Matrix4f::Identity();
        primary.pose(0, 3) = primaryPoseX;
        primary.poseValid = true;
        primary.confidence = 0.90;
        primary.roughResidual = 0.01;
        primary.overlap = 0.90;
        primary.correspondenceCount = 4096;

        if (request.forceParticleFallback || !includeTrackingOnlyCandidate) {
            return TrackingResult<MotionPriorCandidateSet>::success({primary});
        }

        MotionPriorCandidate trackingOnly;
        trackingOnly.source = MotionPriorSource::Lk;
        trackingOnly.pose = Eigen::Matrix4f::Identity();
        trackingOnly.pose(0, 3) = trackingOnlyPoseX;
        trackingOnly.poseValid = true;
        trackingOnly.confidence = 0.80;
        trackingOnly.roughResidual = 0.02;
        trackingOnly.overlap = 0.85;
        trackingOnly.correspondenceCount = 2048;
        trackingOnly.trackingOnlyChain = true;

        return TrackingResult<MotionPriorCandidateSet>::success(
            {primary, trackingOnly});
    }

    std::vector<bool> forceParticleRequests;
    bool includeTrackingOnlyCandidate = true;
    float primaryPoseX = 1.0F;
    float trackingOnlyPoseX = 6.0F;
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

class RecoveryBranchLifecycleFineAligner final : public FineAligner {
public:
    TrackingResult<AlignmentResult> align(const AlignmentRequest& request) override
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
        result.legacyIcpAttempted =
            request.referenceSource == ReferenceSource::TsdfRaycast;
        result.legacyIcpUsed = result.legacyIcpAttempted;
        result.legacyIcpCandidateValid = result.legacyIcpAttempted;
        result.legacyIcpStable = result.legacyIcpAttempted;

        if (request.lastAcceptedFrameId == provisionalFrameId) {
            result.pose(0, 3) = request.initialPose(0, 3) + 0.25F;
            result.residual = 0.010;
            result.overlap = 0.90;
            result.correspondenceCount = 8192;
        } else if (request.priorSource == MotionPriorSource::ParticleFallback) {
            result.residual = 0.015;
            result.overlap = 0.82;
            result.correspondenceCount = 4096;
        } else {
            result.pose(0, 3) = request.initialPose(0, 3) + 0.50F;
            result.residual = 0.120;
            result.overlap = 0.60;
            result.correspondenceCount = 512;
        }
        result.legacyIcpCandidateResidual = result.residual;
        result.legacyIcpCandidateOverlap = result.overlap;
        result.legacyIcpCandidateCorrespondenceCount =
            result.correspondenceCount;
        return TrackingResult<AlignmentResult>::success(result);
    }

    int provisionalFrameId = -1;
    std::vector<AlignmentRequest> requests;
};

class LocalBasinProbeFineAligner final : public FineAligner {
public:
    TrackingResult<AlignmentResult> align(const AlignmentRequest& request) override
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
        result.orderedReferenceIcpAttempted =
            request.referenceSource == ReferenceSource::TsdfRaycast;
        result.orderedReferenceIcpUsed = result.orderedReferenceIcpAttempted;
        result.orderedReferenceIcpCandidateValid =
            result.orderedReferenceIcpAttempted;
        result.orderedReferenceIcpCandidateOverlap = 0.75;
        result.orderedReferenceIcpInitialStepTranslationMm = 1.0;
        result.orderedReferenceIcpInitialStepRotationRad = 0.01;

        if (request.initialFromCoarseAlignment) {
            result.residual = 0.01;
            result.overlap = 0.95;
            result.correspondenceCount = 4096;
            result.orderedReferenceIcpCandidateResidual = result.residual;
            result.orderedReferenceIcpCandidateCorrespondenceCount =
                result.correspondenceCount;
            result.poseUpdateTranslationMm = 0.25;
            result.poseUpdateRotationRad = 0.002;
            result.orderedReferenceIcpPoseUpdateTranslationMm =
                result.poseUpdateTranslationMm;
            result.orderedReferenceIcpPoseUpdateRotationRad =
                result.poseUpdateRotationRad;
        } else {
            result.pose(0, 3) = request.initialPose(0, 3) + 0.5F;
            result.residual = 0.08;
            result.overlap = 0.70;
            result.correspondenceCount = 800;
            result.orderedReferenceIcpCandidateResidual = result.residual;
            result.orderedReferenceIcpCandidateCorrespondenceCount =
                result.correspondenceCount;
            result.poseUpdateTranslationMm = 2.0;
            result.poseUpdateRotationRad = 0.02;
            result.orderedReferenceIcpPoseUpdateTranslationMm =
                result.poseUpdateTranslationMm;
            result.orderedReferenceIcpPoseUpdateRotationRad =
                result.poseUpdateRotationRad;
        }
        return TrackingResult<AlignmentResult>::success(result);
    }

    std::vector<AlignmentRequest> requests;
};

class LowObservableLegacyIcpFineAligner final : public FineAligner {
public:
    TrackingResult<AlignmentResult> align(const AlignmentRequest& request) override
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
        result.orderedReferenceIcpAttempted =
            request.referenceSource == ReferenceSource::TsdfRaycast;
        result.orderedReferenceIcpCandidateValid =
            result.orderedReferenceIcpAttempted;
        result.orderedReferenceIcpCandidateOverlap = 0.84;
        result.legacyIcpAttempted =
            request.referenceSource == ReferenceSource::TsdfRaycast;
        result.legacyIcpUsed = result.legacyIcpAttempted;
        result.legacyIcpCandidateValid = result.legacyIcpAttempted;
        result.legacyIcpStable = result.legacyIcpAttempted;

        if (request.initialFromCoarseAlignment) {
            result.pose(0, 3) = request.initialPose(0, 3);
            result.residual = 0.015;
            result.overlap = 0.70;
            result.correspondenceCount = 8192;
            result.orderedReferenceIcpCandidateResidual = 0.015;
            result.orderedReferenceIcpCandidateCorrespondenceCount = 480;
            result.legacyIcpCandidateResidual = result.residual;
            result.legacyIcpCandidateOverlap = result.overlap;
            result.legacyIcpCandidateCorrespondenceCount =
                result.correspondenceCount;
        } else {
            result.pose(0, 3) = request.initialPose(0, 3) + 1.0F;
            result.residual = 0.045;
            result.overlap = 0.44;
            result.correspondenceCount = 4658;
            result.orderedReferenceIcpCandidateResidual = 0.045;
            result.orderedReferenceIcpCandidateCorrespondenceCount = 190;
            result.legacyIcpCandidateResidual = result.residual;
            result.legacyIcpCandidateOverlap = result.overlap;
            result.legacyIcpCandidateCorrespondenceCount =
                result.correspondenceCount;
        }

        return TrackingResult<AlignmentResult>::success(result);
    }

    std::vector<AlignmentRequest> requests;
};

class LowObservableParticleChallengerFineAligner final : public FineAligner {
public:
    TrackingResult<AlignmentResult> align(const AlignmentRequest& request) override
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
        result.orderedReferenceIcpAttempted =
            request.referenceSource == ReferenceSource::TsdfRaycast;
        result.orderedReferenceIcpCandidateValid =
            result.orderedReferenceIcpAttempted;
        result.orderedReferenceIcpCandidateOverlap = 0.84;
        result.orderedReferenceIcpCandidateCorrespondenceCount = 190;
        result.legacyIcpAttempted =
            request.referenceSource == ReferenceSource::TsdfRaycast;
        result.legacyIcpUsed = result.legacyIcpAttempted;
        result.legacyIcpCandidateValid = result.legacyIcpAttempted;
        result.legacyIcpStable = result.legacyIcpAttempted;

        if (request.priorSource == MotionPriorSource::ParticleFallback) {
            result.residual = 0.015;
            result.overlap = 0.70;
            result.correspondenceCount = 8192;
        } else {
            result.pose(0, 3) = request.initialPose(0, 3) + 1.0F;
            result.residual = 0.045;
            result.overlap = 0.44;
            result.correspondenceCount = 4658;
        }
        result.legacyIcpCandidateResidual = result.residual;
        result.legacyIcpCandidateOverlap = result.overlap;
        result.legacyIcpCandidateCorrespondenceCount =
            result.correspondenceCount;
        return TrackingResult<AlignmentResult>::success(result);
    }

    std::vector<AlignmentRequest> requests;
};

class LegacyRaycastPriorChoiceFineAligner final : public FineAligner {
public:
    TrackingResult<AlignmentResult> align(const AlignmentRequest& request) override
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
        result.legacyIcpAttempted =
            request.referenceSource == ReferenceSource::TsdfRaycast;
        result.legacyIcpUsed = result.legacyIcpAttempted;
        result.legacyIcpCandidateValid = result.legacyIcpAttempted;
        result.legacyIcpStable = result.legacyIcpAttempted;
        if (request.priorSource == MotionPriorSource::ConstantVelocity) {
            result.residual = 0.01;
            result.overlap = 0.90;
            result.correspondenceCount = 4000;
        } else {
            result.residual = 0.05;
            result.overlap = 0.70;
            result.correspondenceCount = 2000;
        }
        return TrackingResult<AlignmentResult>::success(result);
    }

    std::vector<AlignmentRequest> requests;
};

class LegacyRaycastCoarseVsPriorFineAligner final : public FineAligner {
public:
    TrackingResult<AlignmentResult> align(const AlignmentRequest& request) override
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
        result.legacyIcpAttempted =
            request.referenceSource == ReferenceSource::TsdfRaycast;
        result.legacyIcpUsed = result.legacyIcpAttempted;
        result.legacyIcpCandidateValid = result.legacyIcpAttempted;
        result.legacyIcpStable = result.legacyIcpAttempted;
        if (request.initialFromCoarseAlignment) {
            result.residual = 0.40;
            result.overlap = 0.40;
            result.correspondenceCount = 128;
        } else {
            result.residual = 0.03;
            result.overlap = 0.90;
            result.correspondenceCount = 4096;
        }
        return TrackingResult<AlignmentResult>::success(result);
    }

    std::vector<AlignmentRequest> requests;
};

class SlightlyWorseCoarseVsPriorFineAligner final : public FineAligner {
public:
    TrackingResult<AlignmentResult> align(const AlignmentRequest& request) override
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
        result.legacyIcpAttempted =
            request.referenceSource == ReferenceSource::TsdfRaycast;
        result.legacyIcpUsed = result.legacyIcpAttempted;
        result.legacyIcpCandidateValid = result.legacyIcpAttempted;
        result.legacyIcpStable = result.legacyIcpAttempted;
        if (request.initialFromCoarseAlignment) {
            result.residual = 0.0113;
            result.overlap = 0.082;
            result.correspondenceCount = 7159;
        } else {
            result.residual = 0.0104;
            result.overlap = 0.081;
            result.correspondenceCount = 7094;
        }
        return TrackingResult<AlignmentResult>::success(result);
    }

    std::vector<AlignmentRequest> requests;
};

class ParticleLegacyIcpFailureCvSuccessFineAligner final : public FineAligner {
public:
    TrackingResult<AlignmentResult> align(const AlignmentRequest& request) override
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
        result.legacyIcpAttempted =
            request.referenceSource == ReferenceSource::TsdfRaycast;
        if (request.referenceSource == ReferenceSource::TsdfRaycast &&
            request.priorSource == MotionPriorSource::ParticleFallback) {
            result.status = TrackingStatusCode::ComputeFailed;
            result.legacyIcpFailed = true;
            result.legacyIcpRetVal = 7;
            result.legacyIcpStable = true;
            auto failure = TrackingResult<AlignmentResult>::failure(
                TrackingStatusCode::ComputeFailed,
                "ParticleLegacyIcpFailureCvSuccessFineAligner",
                "particle legacy ICP failed");
            failure.value = result;
            return failure;
        }
        result.legacyIcpUsed = result.legacyIcpAttempted;
        result.legacyIcpCandidateValid = result.legacyIcpAttempted;
        result.legacyIcpStable = result.legacyIcpAttempted;
        result.residual = 0.01;
        result.overlap = 0.90;
        result.correspondenceCount = 4000;
        return TrackingResult<AlignmentResult>::success(result);
    }

    std::vector<AlignmentRequest> requests;
};

class LegacyIcpFailureFineAligner final : public FineAligner {
public:
    TrackingResult<AlignmentResult> align(const AlignmentRequest& request) override
    {
        requests.push_back(request);
        AlignmentResult result;
        result.frameId = request.frameId;
        result.status = TrackingStatusCode::Ok;
        result.pose = request.initialPose;
        result.poseValid = request.initialPoseValid;
        result.residual = 0.10;
        result.overlap = 0.80;
        result.correspondenceCount = 512;
        result.iterationCount = 4;
        result.confidence = 0.85;
        result.stable = true;
        if (request.diagnoseLegacyIcpReferenceAlignment) {
            result.legacyIcpAttempted = true;
            result.legacyIcpFailed = true;
            result.legacyIcpRetVal = 7;
            result.legacyIcpCandidateValid = false;
            result.legacyIcpCandidateResidual = 0.0;
            result.legacyIcpCandidateOverlap = 0.0;
            result.legacyIcpCandidateCorrespondenceCount = 0;
            result.legacyIcpFixedValidCount = 12000;
            result.legacyIcpMovingValidCount = 11800;
        }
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

class CoarseVsPriorFineAligner final : public FineAligner {
public:
    TrackingResult<AlignmentResult> align(const AlignmentRequest& request) override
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
        if (request.initialPose(0, 3) > 6.0F) {
            result.residual = 0.40;
            result.overlap = 0.40;
            result.correspondenceCount = 128;
        } else {
            result.residual = 0.03;
            result.overlap = 0.90;
            result.correspondenceCount = 4096;
        }
        return TrackingResult<AlignmentResult>::success(result);
    }

    std::vector<AlignmentRequest> requests;
};

class ArbiterPriorHypothesisFineAligner final : public FineAligner {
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
        result.orderedReferenceIcpAttempted =
            request.referenceSource == ReferenceSource::TsdfRaycast;
        result.orderedReferenceIcpUsed = result.orderedReferenceIcpAttempted;
        result.orderedReferenceIcpCandidateValid =
            result.orderedReferenceIcpAttempted;
        if (request.priorSource == MotionPriorSource::ParticleFallback) {
            result.residual = 0.01;
            result.overlap = 0.90;
            result.correspondenceCount = 4096;
            result.poseUpdateTranslationMm = 0.10;
            result.orderedReferenceIcpCandidateResidual = result.residual;
            result.orderedReferenceIcpCandidateOverlap = result.overlap;
            result.orderedReferenceIcpCandidateCorrespondenceCount =
                result.correspondenceCount;
            return TrackingResult<AlignmentResult>::success(result);
        }

        result.residual = 0.06;
        result.overlap = 0.70;
        result.correspondenceCount = 1024;
        result.poseUpdateTranslationMm = 0.20;
        result.orderedReferenceIcpCandidateResidual = result.residual;
        result.orderedReferenceIcpCandidateOverlap = result.overlap;
        result.orderedReferenceIcpCandidateCorrespondenceCount =
            result.correspondenceCount;
        return TrackingResult<AlignmentResult>::success(result);
    }

    std::vector<AlignmentRequest> requests;
};

class PoseReturningReLOCAdapter final : public ReLOCAdapter {
public:
    TrackingResult<ReLOCResult> tryRecover(const ReLOCRequest& request) override
    {
        requests.push_back(request);
        ReLOCResult result;
        result.frameId = request.frameId;
        result.status = TrackingStatusCode::Ok;
        result.accepted = true;
        result.pose = Eigen::Matrix4f::Identity();
        result.pose(0, 3) = 9.0F;
        result.poseValid = true;
        result.residual = 0.02;
        result.overlap = 0.80;
        result.correspondenceCount = 2400;
        result.candidateCount = 1;
        result.selectedDelta = 4.0;
        result.failureStage = ReLOCFailureStage::Accepted;
        result.mapMeshVertexCount = 1000;
        result.mapMeshFaceCount = 500;
        result.frameMeshVertexCount = 320;
        result.frameMeshFaceCount = 240;
        result.referenceValidCount = 640;
        result.referenceOverlap = 0.75;
        result.coarseResidual = 0.05;
        result.coarseCorrespondenceCount = 320;
        result.fineCandidateValid = true;
        result.fineRetVal = 0;
        result.log.event = ReLOCLogEvent::RecoveryAccepted;
        result.log.frameId = request.frameId;
        result.log.triggerReason = request.triggerReason;
        result.log.candidateCount = 1;
        result.log.selectedDelta = 4.0;
        result.log.status = TrackingStatusCode::Ok;
        return TrackingResult<ReLOCResult>::success(result);
    }

    std::vector<ReLOCRequest> requests;
};

class GroundedLargeUpdateFineAligner final : public FineAligner {
public:
    TrackingResult<AlignmentResult> align(const AlignmentRequest& request) override
    {
        ++callCount_;
        AlignmentResult result;
        result.frameId = request.frameId;
        result.status = TrackingStatusCode::Ok;
        result.pose = Eigen::Matrix4f::Identity();
        result.poseValid = true;
        result.residual = 0.20;
        result.overlap = 0.80;
        result.correspondenceCount = 128;
        result.iterationCount = 4;
        result.confidence = 0.85;
        result.stable = true;
        result.legacyProjectiveUsed = true;
        if (callCount_ > 1) {
            result.pose(0, 3) = 6.0F;
            result.poseUpdateTranslationMm = 9.0;
            result.poseUpdateRotationRad = 0.02;
        }
        return TrackingResult<AlignmentResult>::success(result);
    }

private:
    int callCount_ = 0;
};

class ContinuityAwareFineAligner final : public FineAligner {
public:
    TrackingResult<AlignmentResult> align(const AlignmentRequest& request) override
    {
        AlignmentResult result;
        result.frameId = request.frameId;
        result.status = TrackingStatusCode::Ok;
        result.pose = Eigen::Matrix4f::Identity();
        result.poseValid = true;
        result.correspondenceCount = 1000;
        result.iterationCount = 4;
        result.confidence = 0.85;
        result.stable = true;

        if (request.frameId == divergentFrameId &&
            request.referenceSource == ReferenceSource::TsdfRaycast) {
            result.pose(0, 3) = 1.0F;
            result.residual = 0.08;
            result.overlap = 0.80;
        } else if (request.frameId == divergentFrameId) {
            result.pose(0, 3) = 30.0F;
            result.residual = 0.05;
            result.overlap = 0.50;
        } else if (request.frameId == fitDominantFrameId &&
                   request.referenceSource == ReferenceSource::TsdfRaycast) {
            result.pose(0, 3) = 30.0F;
            result.residual = 0.01;
            result.overlap = 0.90;
        } else if (request.frameId == fitDominantFrameId) {
            result.pose(0, 3) = 1.0F;
            result.residual = 0.30;
            result.overlap = 0.50;
        } else {
            result.pose(0, 3) = 0.0F;
            result.residual = 0.01;
            result.overlap = 0.90;
        }
        return TrackingResult<AlignmentResult>::success(result);
    }

    int divergentFrameId = 0;
    int fitDominantFrameId = 0;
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

class RecoverableRejectingPoseValidator final : public PoseValidator {
public:
    TrackingResult<TrackingDecision> decide(const ValidationInput& input) override
    {
        TrackingDecision decision;
        decision.frameId = input.frameId;
        decision.type = TrackingDecisionType::RejectedRecoverable;
        decision.reason = TrackingRiskReason::HighResidual;
        decision.pose = input.alignment.pose;
        decision.poseValid = input.alignment.poseValid;
        auto failure = TrackingResult<TrackingDecision>::failure(TrackingStatusCode::ComputeFailed,
                                                                 "RecoverableRejectingPoseValidator",
                                                                 "alignment rejected for high residual");
        failure.value = decision;
        return failure;
    }
};

class FirstFrameAcceptingThenRecoverableRejectingPoseValidator final
    : public PoseValidator {
public:
    TrackingResult<TrackingDecision> decide(const ValidationInput& input) override
    {
        TrackingDecision decision;
        decision.frameId = input.frameId;
        decision.pose = input.alignment.pose;
        decision.poseValid = input.alignment.poseValid;
        if (!input.lastAcceptedPoseValid) {
            decision.type = TrackingDecisionType::Accepted;
            decision.reason = TrackingRiskReason::None;
            return TrackingResult<TrackingDecision>::success(decision);
        }

        decision.type = TrackingDecisionType::RejectedRecoverable;
        decision.reason = TrackingRiskReason::HighResidual;
        auto failure = TrackingResult<TrackingDecision>::failure(
            TrackingStatusCode::ComputeFailed,
            "FirstFrameAcceptingThenRecoverableRejectingPoseValidator",
            "simulated persistent lost tail");
        failure.value = decision;
        return failure;
    }
};

class TrackingOnlyRecoveryPoseValidator final : public PoseValidator {
public:
    TrackingResult<TrackingDecision> decide(const ValidationInput& input) override
    {
        ++callCount;
        TrackingDecision decision;
        decision.frameId = input.frameId;
        decision.pose = input.alignment.pose;
        decision.poseValid = input.alignment.poseValid;
        if (!input.lastAcceptedPoseValid ||
            input.alignment.pose(0, 3) >= acceptPoseX) {
            decision.type = TrackingDecisionType::Accepted;
            decision.reason = TrackingRiskReason::None;
            return TrackingResult<TrackingDecision>::success(decision);
        }

        decision.type = TrackingDecisionType::RejectedRecoverable;
        decision.reason = TrackingRiskReason::HighResidual;
        auto failure = TrackingResult<TrackingDecision>::failure(
            TrackingStatusCode::ComputeFailed,
            "TrackingOnlyRecoveryPoseValidator",
            "primary prior rejected so tracking-only hypothesis can recover");
        failure.value = decision;
        return failure;
    }

    int callCount = 0;
    float acceptPoseX = 5.0F;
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

class RecoveryBranchLifecyclePoseValidator final : public PoseValidator {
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

        if (!input.lastAcceptedPoseValid) {
            decision.type = TrackingDecisionType::Accepted;
            decision.reason = TrackingRiskReason::None;
            return TrackingResult<TrackingDecision>::success(decision);
        }

        if (input.frameId == provisionalFrameId &&
            input.reference.source == ReferenceSource::TsdfRaycast &&
            particlePrior) {
            decision.type = TrackingDecisionType::Accepted;
            decision.reason = TrackingRiskReason::None;
            return TrackingResult<TrackingDecision>::success(decision);
        }

        if (input.frameId == provisionalFrameId + 1 &&
            input.lastAcceptedFrameId == provisionalFrameId &&
            !rejectProvisionalConfirmation) {
            decision.type = TrackingDecisionType::Accepted;
            decision.reason = TrackingRiskReason::None;
            return TrackingResult<TrackingDecision>::success(decision);
        }

        if (input.frameId == provisionalFrameId + 1 &&
            input.lastAcceptedFrameId != provisionalFrameId) {
            decision.type = TrackingDecisionType::Accepted;
            decision.reason = TrackingRiskReason::None;
            return TrackingResult<TrackingDecision>::success(decision);
        }

        if (input.frameId > provisionalFrameId + 1) {
            decision.type = TrackingDecisionType::Accepted;
            decision.reason = TrackingRiskReason::None;
            return TrackingResult<TrackingDecision>::success(decision);
        }

        decision.type = TrackingDecisionType::RejectedRecoverable;
        decision.reason = TrackingRiskReason::LegacyFailure;
        auto failure = TrackingResult<TrackingDecision>::failure(
            TrackingStatusCode::ComputeFailed,
            "RecoveryBranchLifecyclePoseValidator",
            "recovery branch requires particle retry or next-frame confirmation");
        failure.value = decision;
        return failure;
    }

    int provisionalFrameId = -1;
    bool rejectProvisionalConfirmation = false;
    int callCount = 0;
};

} // namespace

int main()
{
    static_assert(std::is_same<std::underlying_type_t<TrackingStatusCode>, int32_t>::value,
                  "TrackingStatusCode must use signed 32-bit codes");
    static_assert(static_cast<int>(TrackingStatusCode::Ok) == 0, "Ok must be zero");
    static_assert(static_cast<int>(TrackingStatusCode::ComputeFailed) == -1, "ComputeFailed must be -1");
    static_assert(static_cast<int>(TrackingStatusCode::InvalidInput) == -2, "InvalidInput must be -2");
    static_assert(static_cast<int>(TrackingStatusCode::HostMemory) == -3, "HostMemory must be -3");
    static_assert(static_cast<int>(TrackingStatusCode::DeviceMemory) == -4, "DeviceMemory must be -4");
    static_assert(static_cast<int>(TrackingStatusCode::DeviceUnavailable) == -5,
                  "DeviceUnavailable must be -5");

    auto okResult = TrackingResult<int>::success(42);
    assert(okResult);
    assert(okResult.code == TrackingStatusCode::Ok);
    assert(okResult.value == 42);

    auto failedResult =
        TrackingResult<int>::failure(TrackingStatusCode::InvalidInput, "contract", "bad input", -2);
    assert(!failedResult);
    assert(failedResult.error.code == TrackingStatusCode::InvalidInput);
    assert(failedResult.error.module == "contract");
    assert(failedResult.error.legacyCode == -2);

    assert(mapRetValToTrackingStatus(RetVal_OK) == TrackingStatusCode::Ok);
    assert(mapRetValToTrackingStatus(RetVal_FINISHED) == TrackingStatusCode::Ok);
    assert(mapRetValToTrackingStatus(RetVal_ILLEGAL_INPUT) == TrackingStatusCode::InvalidInput);
    assert(mapRetValToTrackingStatus(RetVal_NOT_ENOUGH_MEMORY) == TrackingStatusCode::HostMemory);
    assert(mapRetValToTrackingStatus(RetVal_CANCELLED) == TrackingStatusCode::Cancelled);
    assert(mapRetValToTrackingStatus(RetVal_FATAL_ERROR) == TrackingStatusCode::LegacyModuleFailed);

    assert(mapLegacyIntToTrackingStatus(0) == TrackingStatusCode::Ok);
    assert(mapLegacyIntToTrackingStatus(-1) == TrackingStatusCode::ComputeFailed);
    assert(mapLegacyIntToTrackingStatus(-2) == TrackingStatusCode::InvalidInput);
    assert(mapLegacyIntToTrackingStatus(-3) == TrackingStatusCode::HostMemory);
    assert(mapLegacyIntToTrackingStatus(-4) == TrackingStatusCode::DeviceMemory);
    assert(mapLegacyIntToTrackingStatus(-5) == TrackingStatusCode::DeviceUnavailable);
    assert(mapLegacyIntToTrackingStatus(-9) == TrackingStatusCode::LegacyModuleFailed);
    assert(mapLegacyIntToTrackingStatus(-999) == TrackingStatusCode::LegacyModuleFailed);

    FrameSourceDiagnostics diagnostics;
    diagnostics.recordFrame(SurfaceSourceKind::Synthetic);
    diagnostics.recordFrame(SurfaceSourceKind::SurfaceTensor);
    diagnostics.recordFrame(SurfaceSourceKind::LegacyPointImage);
    diagnostics.recordExhausted();
    diagnostics.recordFailure();
    assert(diagnostics.frameCount == 3);
    assert(diagnostics.exhaustedCount == 1);
    assert(diagnostics.failureCount == 1);
    assert(diagnostics.syntheticCount == 1);
    assert(diagnostics.surfaceTensorCount == 1);
    assert(diagnostics.legacyPointCount == 1);
    assert(diagnostics.legacyRangeCount == 0);
    assert(diagnostics.countFor(SurfaceSourceKind::Synthetic) == 1);
    assert(diagnostics.countFor(SurfaceSourceKind::SurfaceTensor) == 1);
    assert(diagnostics.countFor(SurfaceSourceKind::LegacyPointImage) == 1);
    const auto diagnosticValues = frameSourceDiagnosticValues(diagnostics);
    assert(diagnosticValues.size() == 8);
    assert(std::string(diagnosticValues[0].name) == "sourceFrames");
    assert(diagnosticValues[0].value == 3);
    assert(std::string(diagnosticValues[1].name) == "sourceExhausted");
    assert(diagnosticValues[1].value == 1);
    assert(std::string(diagnosticValues[2].name) == "sourceFailures");
    assert(diagnosticValues[2].value == 1);
    assert(std::string(diagnosticValues[3].name) == "sourceSynthetic");
    assert(diagnosticValues[3].value == 1);
    assert(std::string(diagnosticValues[4].name) == "sourceSurfaceTensor");
    assert(diagnosticValues[4].value == 1);
    assert(std::string(diagnosticValues[5].name) == "sourceLegacyPoint");
    assert(diagnosticValues[5].value == 1);
    assert(std::string(diagnosticValues[6].name) == "sourceLegacyRange");
    assert(diagnosticValues[6].value == 0);
    assert(std::string(diagnosticValues[7].name) == "sourceUnknown");
    assert(diagnosticValues[7].value == 0);

    ComputeContext context;
    assert(context.requestedResidency == FrameResidency::HostOnly);
    assert(context.preferredBackend == ComputeBackendKind::Cpu);
    assert(context.allowCpuFallback);

    assert(isContinuousOptimizationEnabled(OptimizationMode::Mode10));
    assert(!isBatchEndOptimizationEnabled(OptimizationMode::Mode10));
    assert(isContinuousOptimizationEnabled(OptimizationMode::Mode11));
    assert(isBatchEndOptimizationEnabled(OptimizationMode::Mode11));
    assert(!isContinuousOptimizationEnabled(OptimizationMode::Mode01));
    assert(isBatchEndOptimizationEnabled(OptimizationMode::Mode01));

    TrackingMetrics metrics;
    metrics.frameId = 7;
    metrics.priorSource = MotionPriorSource::ParticleFallback;
    metrics.referenceSource = ReferenceSource::TsdfRaycast;
    metrics.riskReason = TrackingRiskReason::LowOverlap;
    assert(metrics.frameId == 7);
    assert(metrics.priorSource == MotionPriorSource::ParticleFallback);
    assert(metrics.referenceSource == ReferenceSource::TsdfRaycast);
    assert(metrics.riskReason == TrackingRiskReason::LowOverlap);

    ReferenceRequest richReferenceRequest;
    richReferenceRequest.frameId = 8;
    richReferenceRequest.predictedPose(0, 3) = 2.5F;
    richReferenceRequest.predictedPoseValid = true;
    richReferenceRequest.predictedPoseSource = MotionPriorSource::Lk;
    richReferenceRequest.predictedPoseConfidence = 0.75;
    richReferenceRequest.lastAcceptedPose(1, 3) = 1.25F;
    richReferenceRequest.lastAcceptedPoseValid = true;
    richReferenceRequest.lastAcceptedFrameId = 7;
    richReferenceRequest.guideFrameAvailable = true;
    richReferenceRequest.forceUnguidedRaycast = true;
    richReferenceRequest.source = ReferenceSource::MeshPatch;
    CapturingReferenceSurfaceMap capturingReferenceMap;
    SurfaceMapReferenceProvider forwardingReferenceProvider(capturingReferenceMap);
    auto richReference = forwardingReferenceProvider.buildReference(richReferenceRequest);
    assert(richReference);
    assert(richReference.value.source == ReferenceSource::MeshPatch);
    assert(capturingReferenceMap.lastReferenceRequest.frameId == 8);
    assert(capturingReferenceMap.lastReferenceRequest.predictedPoseValid);
    assert(capturingReferenceMap.lastReferenceRequest.predictedPoseSource == MotionPriorSource::Lk);
    assert(std::abs(capturingReferenceMap.lastReferenceRequest.predictedPose(0, 3) - 2.5F) < 0.001F);
    assert(capturingReferenceMap.lastReferenceRequest.lastAcceptedPoseValid);
    assert(capturingReferenceMap.lastReferenceRequest.lastAcceptedFrameId == 7);
    assert(std::abs(capturingReferenceMap.lastReferenceRequest.lastAcceptedPose(1, 3) - 1.25F) < 0.001F);
    assert(capturingReferenceMap.lastReferenceRequest.guideFrameAvailable);
    assert(capturingReferenceMap.lastReferenceRequest.forceUnguidedRaycast);
    assert(capturingReferenceMap.lastReferenceRequest.allowReferenceRescue);
    assert(capturingReferenceMap.lastReferenceRequest.referenceSource == ReferenceSource::MeshPatch);

    BackendFrameView frame;
    frame.frameId = 9;
    frame.hasCpuView = true;

    CpuBackend cpuBackend;
    assert(cpuBackend.kind() == ComputeBackendKind::Cpu);
    assert(!cpuBackend.isDeviceBackend());
    auto cpuPrepare = cpuBackend.prepareFrame(frame, context);
    assert(cpuPrepare);
    assert(cpuPrepare.value.activeBackend == ComputeBackendKind::Cpu);
    assert(cpuPrepare.value.activeResidency == FrameResidency::HostOnly);
    assert(!cpuPrepare.value.cpuFallbackUsed);
    assert(cpuPrepare.value.log.event == BackendLogEvent::BackendSelected);
    assert(cpuPrepare.value.log.level == BackendLogLevel::Info);

    CudaBackend cudaBackend;
    assert(cudaBackend.kind() == ComputeBackendKind::Cuda);
    assert(cudaBackend.isDeviceBackend());
    auto cudaPrepare = cudaBackend.prepareFrame(frame, {FrameResidency::DevicePreferred, ComputeBackendKind::Cuda, true});
    assert(!cudaPrepare);
    assert(cudaPrepare.code == TrackingStatusCode::DeviceUnavailable);

    auto fallbackPrepare =
        prepareFrameWithCpuFallback(cudaBackend, cpuBackend, frame,
                                    {FrameResidency::DevicePreferred, ComputeBackendKind::Cuda, true});
    assert(fallbackPrepare);
    assert(fallbackPrepare.value.attemptedBackend == ComputeBackendKind::Cuda);
    assert(fallbackPrepare.value.activeBackend == ComputeBackendKind::Cpu);
    assert(fallbackPrepare.value.activeResidency == FrameResidency::HostOnly);
    assert(fallbackPrepare.value.cpuFallbackUsed);
    assert(fallbackPrepare.value.fallbackStatus == TrackingStatusCode::DeviceUnavailable);
    assert(fallbackPrepare.value.log.event == BackendLogEvent::CpuFallback);
    assert(fallbackPrepare.value.log.level == BackendLogLevel::Warn);

    auto noFallbackPrepare =
        prepareFrameWithCpuFallback(cudaBackend, cpuBackend, frame,
                                    {FrameResidency::DeviceRequired, ComputeBackendKind::Cuda, false});
    assert(!noFallbackPrepare);
    assert(noFallbackPrepare.code == TrackingStatusCode::DeviceUnavailable);
    assert(noFallbackPrepare.error.code == TrackingStatusCode::DeviceUnavailable);

    CudaTsdfSurfaceState disabledCudaTsdfSurfaceState;
    assert(!disabledCudaTsdfSurfaceState.options().enabled);
    assert(!disabledCudaTsdfSurfaceState.supportsReferenceOutput());
    assert(!disabledCudaTsdfSurfaceState.supportsOrderedReferenceOutput());
    assert(!disabledCudaTsdfSurfaceState.supportsRaycastReferenceOutput());
    CudaTsdfGuidedRaycastReferenceRequest disabledCudaReferenceRequest;
    disabledCudaReferenceRequest.frameId = 17;
    disabledCudaReferenceRequest.raycastViewPoseValid = true;
    auto disabledCudaReference =
        disabledCudaTsdfSurfaceState.buildGuidedRaycastReference(
            disabledCudaReferenceRequest);
    assert(!disabledCudaReference);
    assert(disabledCudaReference.code ==
           TrackingStatusCode::DeviceUnavailable);
    assert(disabledCudaReference.value.frameId == 17);
    assert(disabledCudaReference.value.status ==
           TrackingStatusCode::DeviceUnavailable);
    assert(!disabledCudaTsdfSurfaceState.stats().usedForTrackingReference);

    CudaTsdfSurfaceStateOptions enabledCudaTsdfOptions;
    enabledCudaTsdfOptions.enabled = true;
    CudaTsdfSurfaceState enabledCudaTsdfSurfaceState(enabledCudaTsdfOptions);
    auto unimplementedCudaReference =
        enabledCudaTsdfSurfaceState.buildGuidedRaycastReference(
            disabledCudaReferenceRequest);
    assert(!unimplementedCudaReference);
    assert(unimplementedCudaReference.code ==
           TrackingStatusCode::NotImplemented);
    assert(unimplementedCudaReference.value.frameId == 17);
    assert(unimplementedCudaReference.value.status ==
           TrackingStatusCode::NotImplemented);
    assert(!enabledCudaTsdfSurfaceState.supportsReferenceOutput());
    assert(!enabledCudaTsdfSurfaceState.supportsOrderedReferenceOutput());
    assert(!enabledCudaTsdfSurfaceState.supportsRaycastReferenceOutput());
    assert(!enabledCudaTsdfSurfaceState.stats().usedForTrackingReference);

    OptimizationScheduler scheduler;
    assert(scheduler.mode() == OptimizationMode::Mode00);
    assert(scheduler.eventCount() == 0);

    TrackingFrameRecord frameRecord;
    frameRecord.frameId = 11;
    frameRecord.poseValid = true;

    TrackingDecision decision;
    decision.type = TrackingDecisionType::Accepted;
    decision.frameId = frameRecord.frameId;
    decision.reason = TrackingRiskReason::None;

    auto acceptedStatus = scheduler.notifyFrameAccepted(frameRecord, decision, metrics);
    assert(acceptedStatus == TrackingStatusCode::Ok);
    assert(scheduler.eventCount() == 1);
    assert(scheduler.events().back().type == OptimizationEventType::FrameAccepted);
    assert(scheduler.events().back().frameId == 11);
    assert(scheduler.events().back().mode == OptimizationMode::Mode00);

    auto setModeStatus = scheduler.setOptimizationMode(OptimizationMode::Mode11);
    assert(setModeStatus == TrackingStatusCode::Ok);
    assert(scheduler.mode() == OptimizationMode::Mode11);

    TrackingRiskEvent risk;
    risk.frameId = 12;
    risk.reason = TrackingRiskReason::LowOverlap;
    auto riskStatus = scheduler.notifyTrackingRisk(risk);
    assert(riskStatus == TrackingStatusCode::Ok);
    assert(scheduler.events().back().type == OptimizationEventType::TrackingRisk);
    assert(scheduler.events().back().mode == OptimizationMode::Mode11);
    assert(scheduler.events().back().riskReason == TrackingRiskReason::LowOverlap);

    assert(scheduler.notifyFinishRequested() == TrackingStatusCode::Ok);
    assert(scheduler.events().back().type == OptimizationEventType::FinishRequested);
    assert(scheduler.events().back().mode == OptimizationMode::Mode11);

    assert(scheduler.notifyStopRequested() == TrackingStatusCode::Ok);
    assert(scheduler.events().back().type == OptimizationEventType::StopRequested);
    assert(scheduler.events().back().mode == OptimizationMode::Mode11);
    assert(scheduler.eventCount() == 4);

    auto request = scheduler.pollRequest();
    assert(request);
    assert(!request.value.has_value());

    ScanLifecycleStateMachine lifecycle;
    assert(lifecycle.state() == ScanLifecycleState::Idle);
    assert(lifecycle.transitionCount() == 0);
    assert(lifecycle.pause() == TrackingStatusCode::InvalidInput);
    assert(lifecycle.state() == ScanLifecycleState::Idle);

    assert(lifecycle.init() == TrackingStatusCode::Ok);
    assert(lifecycle.state() == ScanLifecycleState::Ready);
    assert(lifecycle.start() == TrackingStatusCode::Ok);
    assert(lifecycle.state() == ScanLifecycleState::Running);

    assert(lifecycle.start() == TrackingStatusCode::Ok);
    assert(lifecycle.state() == ScanLifecycleState::Running);

    assert(lifecycle.pause() == TrackingStatusCode::Ok);
    assert(lifecycle.state() == ScanLifecycleState::Paused);
    assert(lifecycle.finish(3000) == TrackingStatusCode::Ok);
    assert(lifecycle.state() == ScanLifecycleState::Paused);
    assert(lifecycle.lastFinishTimeoutMs() == 3000);
    assert(lifecycle.start() == TrackingStatusCode::Ok);
    assert(lifecycle.state() == ScanLifecycleState::Running);

    assert(lifecycle.finish(5000) == TrackingStatusCode::Ok);
    assert(lifecycle.state() == ScanLifecycleState::Running);
    assert(lifecycle.lastFinishTimeoutMs() == 5000);

    assert(lifecycle.stop() == TrackingStatusCode::Ok);
    assert(lifecycle.state() == ScanLifecycleState::Idle);
    assert(lifecycle.transitions().back().event == ScanLifecycleEvent::Stop);

    TrackingFacade facade;
    assert(facade.lifecycleState() == ScanLifecycleState::Idle);
    assert(facade.optimizationMode() == OptimizationMode::Mode00);

    assert(facade.init() == TrackingStatusCode::Ok);
    assert(facade.lifecycleState() == ScanLifecycleState::Ready);
    assert(facade.start() == TrackingStatusCode::Ok);
    assert(facade.lifecycleState() == ScanLifecycleState::Running);

    assert(facade.setOptimizationMode(OptimizationMode::Mode01) == TrackingStatusCode::Ok);
    assert(facade.optimizationMode() == OptimizationMode::Mode01);
    assert(facade.finish(3000) == TrackingStatusCode::Ok);
    assert(facade.lifecycleState() == ScanLifecycleState::Running);
    assert(facade.scheduler().events().back().type == OptimizationEventType::FinishRequested);
    assert(facade.scheduler().events().back().mode == OptimizationMode::Mode01);
    auto facadeRequest = facade.scheduler().pollRequest();
    assert(facadeRequest);
    assert(!facadeRequest.value.has_value());

    OptimizationRequest manualOptimizationRequest;
    manualOptimizationRequest.kind = OptimizationRequestKind::Continuous;
    manualOptimizationRequest.mode = OptimizationMode::Mode01;
    manualOptimizationRequest.frameId = 41;
    assert(scheduler.markOptimizationStarted(manualOptimizationRequest) == TrackingStatusCode::Ok);
    assert(scheduler.events().back().type == OptimizationEventType::OptimizationStarted);
    assert(scheduler.events().back().frameId == 41);

    OptimizationResult manualOptimizationResult;
    manualOptimizationResult.kind = OptimizationRequestKind::Continuous;
    manualOptimizationResult.mode = OptimizationMode::Mode01;
    manualOptimizationResult.frameId = 41;
    manualOptimizationResult.status = TrackingStatusCode::Ok;
    assert(scheduler.markOptimizationFinished(manualOptimizationResult) == TrackingStatusCode::Ok);
    assert(scheduler.events().back().type == OptimizationEventType::OptimizationFinished);
    assert(scheduler.events().back().frameId == 41);
    auto requestAfterManualEvents = scheduler.pollRequest();
    assert(requestAfterManualEvents);
    assert(!requestAfterManualEvents.value.has_value());

    assert(facade.pause() == TrackingStatusCode::Ok);
    assert(facade.lifecycleState() == ScanLifecycleState::Paused);
    assert(facade.start() == TrackingStatusCode::Ok);
    assert(facade.lifecycleState() == ScanLifecycleState::Running);
    assert(facade.stop() == TrackingStatusCode::Ok);
    assert(facade.lifecycleState() == ScanLifecycleState::Idle);
    assert(facade.scheduler().events().back().type == OptimizationEventType::StopRequested);

    int cpuToken = 0;
    FrameIngressStage ingress;
    int sourceToken = 0;
    FrameIngressInput ingressInput;
    ingressInput.frameId = 31;
    ingressInput.timestampNs = 1234567;
    ingressInput.surfaceSource = &cpuToken;
    ingressInput.sourceKind = SurfaceSourceKind::Synthetic;
    ingressInput.width = 320;
    ingressInput.height = 240;
    ingressInput.sourceOwnerToken = &sourceToken;

    auto ingressResult = ingress.buildSurfaceFrame(ingressInput);
    assert(ingressResult);
    assert(ingressResult.value.frameId() == 31);
    assert(ingressResult.value.timestampNs() == 1234567);
    assert(ingressResult.value.source().sourceFrame == &cpuToken);
    assert(ingressResult.value.source().ownerToken == &sourceToken);
    assert(ingressResult.value.source().kind == SurfaceSourceKind::Synthetic);
    assert(ingressResult.value.extent().width == 320);
    assert(ingressResult.value.extent().height == 240);
    assert(ingressResult.value.residency() == FrameResidency::HostOnly);

    ingressInput.surfaceSource = nullptr;
    auto badIngressResult = ingress.buildSurfaceFrame(ingressInput);
    assert(!badIngressResult);
    assert(badIngressResult.code == TrackingStatusCode::InvalidInput);

    FrameIngressInput surfaceIngressInput;
    surfaceIngressInput.frameId = 32;
    surfaceIngressInput.timestampNs = 2234567;
    surfaceIngressInput.surfaceSource = &cpuToken;
    surfaceIngressInput.sourceKind = SurfaceSourceKind::Synthetic;
    surfaceIngressInput.width = 321;
    surfaceIngressInput.height = 241;
    surfaceIngressInput.sourceOwnerToken = &sourceToken;

    auto surfaceIngressResult = ingress.buildSurfaceFrame(surfaceIngressInput);
    assert(surfaceIngressResult);
    assert(surfaceIngressResult.value.frameId() == 32);
    assert(surfaceIngressResult.value.timestampNs() == 2234567);
    assert(surfaceIngressResult.value.extent().width == 321);
    assert(surfaceIngressResult.value.extent().height == 241);
    assert(surfaceIngressResult.value.residency() == FrameResidency::HostOnly);
    assert(surfaceIngressResult.value.source().kind == SurfaceSourceKind::Synthetic);
    assert(surfaceIngressResult.value.source().sourceFrame == &cpuToken);
    assert(surfaceIngressResult.value.source().ownerToken == &sourceToken);
    assert(surfaceIngressResult.value.storage().empty());

    surfaceIngressInput.surfaceSource = nullptr;
    auto badSurfaceIngressResult = ingress.buildSurfaceFrame(surfaceIngressInput);
    assert(!badSurfaceIngressResult);
    assert(badSurfaceIngressResult.code == TrackingStatusCode::InvalidInput);

    TrackingSession session;
    ingressInput.surfaceSource = &cpuToken;
    auto sessionFrame = session.processIngress(ingressInput);
    assert(sessionFrame);
    assert(sessionFrame.value.frameId() == 31);
    assert(session.processedFrameCount() == 1);
    assert(session.lastFrameId() == 31);

    ingressInput.surfaceSource = nullptr;
    auto badSessionFrame = session.processIngress(ingressInput);
    assert(!badSessionFrame);
    assert(badSessionFrame.code == TrackingStatusCode::InvalidInput);
    assert(session.processedFrameCount() == 1);
    assert(session.lastFrameId() == 31);

    ReferenceRequest referenceRequest;
    referenceRequest.frameId = 31;
    referenceRequest.predictedPoseValid = true;
    referenceRequest.source = ReferenceSource::TsdfRaycast;

    ReferenceQuality referenceQuality;
    assert(!referenceQuality.usable());

    NullReferenceProvider nullReferenceProvider;
    auto referenceResult = nullReferenceProvider.buildReference(referenceRequest);
    assert(!referenceResult);
    assert(referenceResult.code == TrackingStatusCode::NotImplemented);
    assert(referenceResult.error.module == "NullReferenceProvider");

    MotionPriorCandidate priorCandidate;
    priorCandidate.source = MotionPriorSource::Lk;
    priorCandidate.poseValid = true;
    priorCandidate.confidence = 0.75;
    priorCandidate.inlierRatio = 0.5;
    assert(priorCandidate.usable());

    MotionPriorRequest priorRequest;
    priorRequest.frameId = 31;
    priorRequest.allowParticleFallback = true;
    priorRequest.enableLkCandidate = true;

    NullMotionPriorEstimator nullPrior;
    auto priorResult = nullPrior.estimate(priorRequest);
    assert(!priorResult);
    assert(priorResult.code == TrackingStatusCode::NotImplemented);
    assert(priorResult.error.module == "NullMotionPriorEstimator");
    assert(priorResult.value.empty());

    AlignmentRequest alignmentRequest;
    alignmentRequest.frameId = 31;
    alignmentRequest.priorSource = MotionPriorSource::Lk;
    alignmentRequest.referenceSource = ReferenceSource::TsdfRaycast;

    AlignmentResult alignmentResult;
    assert(!alignmentResult.stable);
    assert(alignmentResult.status == TrackingStatusCode::NotImplemented);

    NullFineAligner nullAligner;
    auto alignResult = nullAligner.align(alignmentRequest);
    assert(!alignResult);
    assert(alignResult.code == TrackingStatusCode::NotImplemented);
    assert(alignResult.error.module == "NullFineAligner");

    CoarseAlignmentRequest coarseRequest;
    coarseRequest.frameId = 15;
    NullCoarseAligner nullCoarseAligner;
    auto coarseResult = nullCoarseAligner.align(coarseRequest);
    assert(!coarseResult);
    assert(coarseResult.code == TrackingStatusCode::NotImplemented);
    assert(coarseResult.value.frameId == 15);
    assert(coarseResult.error.module == "NullCoarseAligner");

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
    assert(std::abs(validCoarseResult.value.pose(0, 3) -
                    coarseCurrentToReferenceTranslation.x()) < 3.0F);
    assert(std::abs(validCoarseResult.value.pose(1, 3) -
                    coarseCurrentToReferenceTranslation.y()) < 3.0F);

    LegacyRaycastParticleCoarseAlignerOptions guidedCoarseOptions =
        legacyRaycastCoarseOptions;
    guidedCoarseOptions.enablePredictedPoseSearchCenter = true;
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
    assert(std::abs(nativeCoarseResult.value.pose(0, 3) -
                    coarseCurrentToReferenceTranslation.x()) < 3.0F);
    assert(std::abs(nativeCoarseResult.value.pose(1, 3) -
                    coarseCurrentToReferenceTranslation.y()) < 3.0F);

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

    ValidationInput validationInput;
    validationInput.frameId = 31;
    validationInput.alignment = alignmentResult;
    validationInput.referenceQuality = referenceQuality;
    validationInput.priorCandidates.push_back(priorCandidate);

    NullPoseValidator nullValidator;
    auto validationResult = nullValidator.decide(validationInput);
    assert(!validationResult);
    assert(validationResult.code == TrackingStatusCode::NotImplemented);
    assert(validationResult.error.module == "NullPoseValidator");
    assert(validationResult.value.frameId == 31);
    assert(validationResult.value.type == TrackingDecisionType::Dropped);
    assert(validationResult.value.reason == TrackingRiskReason::LegacyFailure);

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

    ReLOCRequest relocRequest;
    relocRequest.frameId = 31;
    relocRequest.triggerReason = TrackingRiskReason::LowOverlap;
    relocRequest.candidateLimit = 1;
    relocRequest.referenceSource = ReferenceSource::TsdfRaycast;
    relocRequest.priorSource = MotionPriorSource::ParticleFallback;

    ReLOCResult emptyRelocResult;
    assert(!emptyRelocResult.accepted);
    assert(emptyRelocResult.status == TrackingStatusCode::NotImplemented);
    assert(emptyRelocResult.log.event == ReLOCLogEvent::RecoveryRejected);
    assert(emptyRelocResult.log.level == ReLOCLogLevel::Info);

    NullReLOCAdapter nullRelocAdapter;
    assert(!nullRelocAdapter.available());
    auto relocResult = nullRelocAdapter.tryRecover(relocRequest);
    assert(!relocResult);
    assert(relocResult.code == TrackingStatusCode::NotImplemented);
    assert(relocResult.error.module == "NullReLOCAdapter");
    assert(relocResult.value.frameId == 31);
    assert(relocResult.value.status == TrackingStatusCode::NotImplemented);
    assert(relocResult.value.log.frameId == 31);
    assert(relocResult.value.log.event == ReLOCLogEvent::RecoveryRejected);
    assert(relocResult.value.log.triggerReason == TrackingRiskReason::LowOverlap);
    assert(relocResult.value.log.candidateCount == 0);

    StateCommitInput commitInput;
    commitInput.frameId = 31;
    commitInput.decision = decision;
    commitInput.decision.frameId = 31;
    commitInput.decision.pose = Eigen::Matrix4f::Identity();
    commitInput.decision.poseValid = true;
    commitInput.metrics = metrics;

    NullStateCommitStage nullCommitStage;
    auto commitResult = nullCommitStage.commit(commitInput);
    assert(!commitResult);
    assert(commitResult.code == TrackingStatusCode::NotImplemented);
    assert(commitResult.error.module == "NullStateCommitStage");
    assert(commitResult.value.frameId == 31);
    assert(!commitResult.value.committed);
    assert(commitResult.value.frameRecord.frameId == 31);
    assert(!commitResult.value.frameRecord.poseValid);
    assert(commitResult.value.historyEvent.frameId == 31);
    assert(!commitResult.value.historyEvent.historyUpdated);
    assert(commitResult.value.log.frameId == 31);
    assert(commitResult.value.log.event == StateCommitLogEvent::CommitSkipped);
    assert(commitResult.value.log.level == StateCommitLogLevel::Info);
    assert(commitResult.value.log.status == TrackingStatusCode::NotImplemented);

    StateCommitInput droppedCommitInput = commitInput;
    droppedCommitInput.decision.type = TrackingDecisionType::Dropped;
    auto droppedCommitResult = nullCommitStage.commit(droppedCommitInput);
    assert(!droppedCommitResult);
    assert(droppedCommitResult.code == TrackingStatusCode::InvalidInput);
    assert(droppedCommitResult.value.log.event == StateCommitLogEvent::CommitRejected);
    assert(droppedCommitResult.value.log.level == StateCommitLogLevel::Warn);

    TrackingFrameSummary frameSummary;
    frameSummary.frameId = 31;
    frameSummary.status = TrackingStatusCode::Ok;
    frameSummary.priorSource = MotionPriorSource::Lk;
    frameSummary.referenceSource = ReferenceSource::TsdfRaycast;
    frameSummary.residual = 0.12;
    frameSummary.overlap = 0.82;
    frameSummary.correspondenceCount = 128;
    frameSummary.decisionReason = TrackingRiskReason::None;
    frameSummary.preRelocDecisionType = TrackingDecisionType::Accepted;
    frameSummary.preRelocDecisionReason = TrackingRiskReason::None;
    frameSummary.frameQualityStatus = TrackingStatusCode::Ok;
    frameSummary.frameQualityReason = FrameQualityReason::None;
    frameSummary.frameValidPointCount = 4096U;
    frameSummary.frameTotalPointCount = 4096U;
    frameSummary.frameValidRatio = 1.0;
    frameSummary.lastAcceptedPoseValid = true;
    frameSummary.lastAcceptedFrameId = 30;
    frameSummary.lastAcceptedPriorSource = MotionPriorSource::ConstantVelocity;
    frameSummary.lastAcceptedReferenceSource = ReferenceSource::ProjectiveMapAssociation;
    assert(frameSummary.logLevel == TrackingMetricsLogLevel::Info);
    assert(frameSummary.event == TrackingMetricsEvent::FrameAccepted);

    TrackingFrameSourceSummary frameSourceSummary;
    frameSourceSummary.diagnostics = diagnostics;
    assert(frameSourceSummary.logLevel == TrackingMetricsLogLevel::Info);
    assert(frameSourceSummary.event == TrackingMetricsEvent::FrameSourceSummary);
    const auto frameSourceSummaryValues = frameSourceSummary.values();
    assert(frameSourceSummaryValues[0].value == 3);
    assert(frameSourceSummaryValues[3].value == 1);
    assert(frameSourceSummaryValues[4].value == 1);
    assert(frameSourceSummaryValues[5].value == 1);

    TrackingStageLogRecord stageLog;
    stageLog.module = TrackingMetricsModule::FineAligner;
    stageLog.event = TrackingMetricsEvent::StageDiagnostic;
    stageLog.level = TrackingMetricsLogLevel::Debug;
    stageLog.frameId = 31;
    stageLog.status = TrackingStatusCode::Ok;
    stageLog.reason = TrackingRiskReason::None;
    stageLog.elapsedMs = 3.5;

    NullTrackingMetricsSink nullMetricsSink;
    assert(nullMetricsSink.publishFrameSummary(frameSummary) == TrackingStatusCode::Ok);
    assert(nullMetricsSink.publishFrameSourceSummary(frameSourceSummary) == TrackingStatusCode::Ok);
    assert(nullMetricsSink.publishStageLog(stageLog) == TrackingStatusCode::Ok);
    assert(nullMetricsSink.frameSummaryCount() == 1);
    assert(nullMetricsSink.frameSummaries().size() == 1);
    assert(nullMetricsSink.frameSummaries().front().frameId == 31);
    assert(nullMetricsSink.frameSummaries().front().referenceSource ==
           ReferenceSource::TsdfRaycast);
    assert(nullMetricsSink.frameSummaries().front().preRelocDecisionType ==
           TrackingDecisionType::Accepted);
    assert(nullMetricsSink.frameSummaries().front().frameValidPointCount == 4096U);
    assert(nullMetricsSink.frameSummaries().front().lastAcceptedFrameId == 30);
    assert(nullMetricsSink.frameSourceSummaryCount() == 1);
    assert(nullMetricsSink.hasLastFrameSourceSummary());
    assert(nullMetricsSink.lastFrameSourceSummary().diagnostics.frameCount == 3);
    assert(nullMetricsSink.lastFrameSourceSummary().diagnostics.surfaceTensorCount == 1);
    assert(nullMetricsSink.lastFrameSourceSummary().diagnostics.legacyPointCount == 1);
    assert(nullMetricsSink.stageLogCount() == 1);
    assert(nullMetricsSink.emittedInfoLogCount() == 0);

    TrackingStageLogRecord traceLog = stageLog;
    traceLog.level = TrackingMetricsLogLevel::Trace;
    assert(nullMetricsSink.publishStageLog(traceLog) == TrackingStatusCode::Ok);
    assert(nullMetricsSink.stageLogCount() == 2);
    assert(nullMetricsSink.emittedInfoLogCount() == 0);

    TrackingFacade summaryFacade;
    assert(summaryFacade.publishFrameSourceSummary(diagnostics) == TrackingStatusCode::Ok);
    const auto summaryFacadeSnapshot = summaryFacade.snapshotSummary();
    assert(summaryFacadeSnapshot.lifecycleState == ScanLifecycleState::Idle);
    assert(summaryFacadeSnapshot.frameSourceSummaryCount == 1);
    assert(summaryFacade.defaultComponents().metricsSink().hasLastFrameSourceSummary());
    assert(summaryFacade.defaultComponents().metricsSink().lastFrameSourceSummary().diagnostics.frameCount == 3);
    assert(summaryFacade.defaultComponents().metricsSink().lastFrameSourceSummary().diagnostics.surfaceTensorCount == 1);

    FrameQualityRequest qualityRequest;
    qualityRequest.frameId = 31;
    qualityRequest.requireCpuView = true;

    NullFrameQualityEvaluator nullQualityEvaluator;
    auto frameQualityResult = nullQualityEvaluator.evaluate(qualityRequest);
    assert(!frameQualityResult);
    assert(frameQualityResult.code == TrackingStatusCode::NotImplemented);
    assert(frameQualityResult.error.module == "NullFrameQualityEvaluator");
    assert(frameQualityResult.value.frameId == 31);
    assert(frameQualityResult.value.status == TrackingStatusCode::NotImplemented);
    assert(frameQualityResult.value.reason == FrameQualityReason::NotEvaluated);
    assert(!frameQualityResult.value.usable());

    PreprocessInput preprocessInput;
    preprocessInput.frame = &ingressResult.value;
    preprocessInput.context = context;
    preprocessInput.requestFrameQuality = true;

    NullPreprocessStage nullPreprocessStage;
    auto preprocessResult = nullPreprocessStage.run(preprocessInput);
    assert(!preprocessResult);
    assert(preprocessResult.code == TrackingStatusCode::NotImplemented);
    assert(preprocessResult.error.module == "NullPreprocessStage");
    assert(preprocessResult.value.frameId == 31);
    assert(preprocessResult.value.status == TrackingStatusCode::NotImplemented);
    assert(preprocessResult.value.residency == FrameResidency::HostOnly);
    assert(preprocessResult.value.qualityRequest.frameId == 31);
    assert(preprocessResult.value.qualityRequest.requireCpuView);
    assert(!preprocessResult.value.hasMaskView);
    assert(!preprocessResult.value.hasDepthView);
    assert(!preprocessResult.value.hasNormalView);

    PreprocessInput missingFramePreprocessInput;
    auto missingFramePreprocessResult = nullPreprocessStage.run(missingFramePreprocessInput);
    assert(!missingFramePreprocessResult);
    assert(missingFramePreprocessResult.code == TrackingStatusCode::InvalidInput);

    ReferenceResult initializerReference;
    initializerReference.frameId = 31;
    initializerReference.source = ReferenceSource::TsdfRaycast;
    initializerReference.quality = referenceQuality;

    FrameQuality initializerFrameQuality;
    initializerFrameQuality.frameId = 31;
    initializerFrameQuality.status = TrackingStatusCode::NotImplemented;
    initializerFrameQuality.reason = FrameQualityReason::NotEvaluated;

    PoseInitializerInput initializerInput;
    initializerInput.frameId = 31;
    initializerInput.reference = initializerReference;
    initializerInput.priorCandidates.push_back(priorCandidate);
    initializerInput.frameQuality = initializerFrameQuality;

    NullPoseInitializer nullPoseInitializer;
    auto initializerResult = nullPoseInitializer.select(initializerInput);
    assert(!initializerResult);
    assert(initializerResult.code == TrackingStatusCode::NotImplemented);
    assert(initializerResult.error.module == "NullPoseInitializer");
    assert(initializerResult.value.frameId == 31);
    assert(initializerResult.value.status == TrackingStatusCode::NotImplemented);
    assert(!initializerResult.value.poseValid);
    assert(initializerResult.value.selectedPriorSource == MotionPriorSource::None);
    assert(initializerResult.value.referenceSource == ReferenceSource::TsdfRaycast);

    TrackingPipelineInput pipelineInput;
    pipelineInput.frame = &ingressResult.value;
    pipelineInput.context = context;

    NullTrackingPipeline nullPipeline;
    auto pipelineResult = nullPipeline.process(pipelineInput);
    assert(!pipelineResult);
    assert(pipelineResult.code == TrackingStatusCode::NotImplemented);
    assert(pipelineResult.error.module == "NullTrackingPipeline");
    assert(pipelineResult.value.frameId == 31);
    assert(pipelineResult.value.status == TrackingStatusCode::NotImplemented);
    assert(!pipelineResult.value.completed);
    assert(pipelineResult.value.decision.type == TrackingDecisionType::Dropped);
    assert(pipelineResult.value.stageStatuses.size() == 1);
    assert(pipelineResult.value.stageStatuses.front().stage == TrackingPipelineStage::Pipeline);
    assert(pipelineResult.value.stageStatuses.front().status == TrackingStatusCode::NotImplemented);

    TrackingPipelineInput missingFramePipelineInput;
    auto missingFramePipelineResult = nullPipeline.process(missingFramePipelineInput);
    assert(!missingFramePipelineResult);
    assert(missingFramePipelineResult.code == TrackingStatusCode::InvalidInput);

    NullPreprocessStage nullPipelinePreprocess;
    NullFrameQualityEvaluator nullPipelineQuality;
    NullReferenceProvider nullPipelineReference;
    NullMotionPriorEstimator nullPipelinePrior;
    NullPoseInitializer nullPipelineInitializer;
    NullFineAligner nullPipelineAligner;
    NullPoseValidator nullPipelineValidator;
    NullReLOCAdapter nullPipelineReloc;
    NullStateCommitStage nullPipelineCommit;
    NullTrackingMetricsSink nullPipelineMetrics;
    NullResultPublisher nullPipelinePublisher;
    OptimizationScheduler nullPipelineScheduler;

    BasicTrackingPipeline basicNullPipeline(nullPipelinePreprocess,
                                            nullPipelineQuality,
                                            nullPipelineReference,
                                            nullCoarseAligner,
                                            nullPipelinePrior,
                                            nullPipelineInitializer,
                                            nullPipelineAligner,
                                            nullPipelineValidator,
                                            nullPipelineReloc,
                                            nullPipelineCommit,
                                            nullPipelineMetrics,
                                            nullPipelinePublisher,
                                            nullPipelineScheduler);
    auto basicNullResult = basicNullPipeline.process(pipelineInput);
    assert(!basicNullResult);
    assert(basicNullResult.code == TrackingStatusCode::NotImplemented);
    assert(basicNullResult.error.module == "BasicTrackingPipeline");
    assert(basicNullResult.value.frameId == 31);
    assert(!basicNullResult.value.completed);
    assert(basicNullResult.value.decision.type == TrackingDecisionType::Dropped);
    assert(hasStageStatus(basicNullResult.value.stageStatuses,
                          TrackingPipelineStage::Preprocess,
                          TrackingStatusCode::NotImplemented));
    assert(hasStageStatus(basicNullResult.value.stageStatuses,
                          TrackingPipelineStage::FrameQuality,
                          TrackingStatusCode::NotImplemented));
    assert(hasStageStatus(basicNullResult.value.stageStatuses,
                          TrackingPipelineStage::Reference,
                          TrackingStatusCode::NotImplemented));
    assert(hasStageStatus(basicNullResult.value.stageStatuses,
                          TrackingPipelineStage::MotionPrior,
                          TrackingStatusCode::NotImplemented));
    assert(hasStageStatus(basicNullResult.value.stageStatuses,
                          TrackingPipelineStage::PoseInitializer,
                          TrackingStatusCode::NotImplemented));
    assert(hasStageStatus(basicNullResult.value.stageStatuses,
                          TrackingPipelineStage::FineAlign,
                          TrackingStatusCode::NotImplemented));
    assert(hasStageStatus(basicNullResult.value.stageStatuses,
                          TrackingPipelineStage::PoseValidate,
                          TrackingStatusCode::NotImplemented));
    assert(hasStageStatus(basicNullResult.value.stageStatuses,
                          TrackingPipelineStage::OptimizationScheduler,
                          TrackingStatusCode::Ok));
    assert(hasStageStatus(basicNullResult.value.stageStatuses,
                          TrackingPipelineStage::Metrics,
                          TrackingStatusCode::Ok));
    assert(hasStageStatus(basicNullResult.value.stageStatuses,
                          TrackingPipelineStage::ResultPublisher,
                          TrackingStatusCode::Ok));
    assert(nullPipelineScheduler.eventCount() == 1);
    assert(nullPipelineScheduler.events().back().type == OptimizationEventType::TrackingRisk);
    assert(nullPipelineScheduler.events().back().frameId == 31);
    assert(nullPipelineMetrics.frameSummaryCount() == 1);
    assert(nullPipelineMetrics.stageLogCount() == basicNullResult.value.stageStatuses.size());
    assert(nullPipelinePublisher.publishCount() == 1);
    assert(nullPipelinePublisher.emittedCallbackCount() == 0);

    AcceptingPreprocessStage acceptingPreprocess;
    AcceptingFrameQualityEvaluator acceptingQuality;
    AcceptingReferenceProvider acceptingReference;
    AcceptingMotionPriorEstimator acceptingPrior;
    AcceptingPoseInitializer acceptingInitializer;
    AcceptingFineAligner acceptingAligner;
    AcceptingPoseValidator acceptingValidator;
    NullReLOCAdapter acceptingReloc;
    InMemoryFrameHistory acceptingHistory;
    HistoryStateCommitStage acceptingCommit(acceptingHistory);
    NullTrackingMetricsSink acceptingMetrics;
    NullResultPublisher acceptingPublisher;
    OptimizationScheduler acceptingScheduler;

    BasicTrackingPipeline acceptingPipeline(acceptingPreprocess,
                                            acceptingQuality,
                                            acceptingReference,
                                            nullCoarseAligner,
                                            acceptingPrior,
                                            acceptingInitializer,
                                            acceptingAligner,
                                            acceptingValidator,
                                            acceptingReloc,
                                            acceptingCommit,
                                            acceptingMetrics,
                                            acceptingPublisher,
                                            acceptingScheduler);
    auto acceptedPipelineResult = acceptingPipeline.process(pipelineInput);
    assert(acceptedPipelineResult);
    assert(acceptedPipelineResult.code == TrackingStatusCode::Ok);
    assert(acceptedPipelineResult.value.status == TrackingStatusCode::Ok);
    assert(acceptedPipelineResult.value.completed);
    assert(acceptedPipelineResult.value.decision.type == TrackingDecisionType::Accepted);
    assert(hasStageStatus(acceptedPipelineResult.value.stageStatuses,
                          TrackingPipelineStage::StateCommit,
                          TrackingStatusCode::Ok));
    assert(hasStageStatus(acceptedPipelineResult.value.stageStatuses,
                          TrackingPipelineStage::OptimizationScheduler,
                          TrackingStatusCode::Ok));
    assert(hasStageStatus(acceptedPipelineResult.value.stageStatuses,
                          TrackingPipelineStage::Metrics,
                          TrackingStatusCode::Ok));
    assert(hasStageStatus(acceptedPipelineResult.value.stageStatuses,
                          TrackingPipelineStage::ResultPublisher,
                          TrackingStatusCode::Ok));
    assert(acceptingHistory.size() == 1);
    assert(acceptingScheduler.eventCount() == 1);
    assert(acceptingScheduler.events().back().type == OptimizationEventType::FrameAccepted);
    assert(acceptingMetrics.frameSummaryCount() == 1);
    assert(acceptingMetrics.stageLogCount() == acceptedPipelineResult.value.stageStatuses.size());
    assert(acceptingPublisher.publishCount() == 1);
    assert(acceptingReference.requests.size() == 1);
    assert(acceptingReference.requests[0].predictedPoseValid);
    assert(acceptingReference.requests[0].predictedPoseSource == MotionPriorSource::Lk);
    assert(std::abs(acceptingReference.requests[0].predictedPose(0, 3) - 3.25F) < 0.001F);
    assert(!acceptingReference.requests[0].lastAcceptedPoseValid);
    assert(acceptingReference.requests[0].lastAcceptedFrame == nullptr);
    assert(!acceptingReference.requests[0].allowReferenceRescue);

    AcceptingReferenceProvider coarseReference;
    AcceptingMotionPriorEstimator coarsePrior;
    StaticCoarseAligner coarseAligner;
    coarseAligner.confidence = 0.2;
    HighestConfidencePoseInitializer coarseInitializer;
    AcceptingFineAligner coarseFineAligner;
    InMemoryFrameHistory coarseHistory;
    HistoryStateCommitStage coarseCommit(coarseHistory);
    NullTrackingMetricsSink coarseMetrics;
    NullResultPublisher coarsePublisher;
    OptimizationScheduler coarseScheduler;
    BasicTrackingPipeline coarsePipeline(acceptingPreprocess,
                                         acceptingQuality,
                                         coarseReference,
                                         coarseAligner,
                                         coarsePrior,
                                         coarseInitializer,
                                         coarseFineAligner,
                                         acceptingValidator,
                                         acceptingReloc,
                                         coarseCommit,
                                         coarseMetrics,
                                         coarsePublisher,
                                         coarseScheduler);
    auto coarsePipelineResult = coarsePipeline.process(pipelineInput);
    assert(coarsePipelineResult);
    assert(coarsePipelineResult.value.decision.type == TrackingDecisionType::Accepted);
    assert(hasStageStatus(coarsePipelineResult.value.stageStatuses,
                          TrackingPipelineStage::CoarseAlign,
                          TrackingStatusCode::Ok));
    assert(coarseAligner.requests.size() == 1);
    assert(coarseAligner.requests.front().reference.source ==
           ReferenceSource::TsdfRaycast);
    assert(coarseFineAligner.requests.size() == 1);
    assert(std::abs(coarseFineAligner.requests.front().initialPose(0, 3) -
                    coarseAligner.poseX) < 0.001F);
    assert(coarseMetrics.frameSummaries().front().priorSource ==
           MotionPriorSource::ParticleFallback);

    OrderedRaycastReferenceProvider deferredCoarseReference;
    deferredCoarseReference.orderedFrame = pipelineInput.frame;
    AcceptingMotionPriorEstimator deferredCoarsePrior;
    StaticCoarseAligner deferredCoarseAligner;
    HighestConfidencePoseInitializer deferredCoarseInitializer;
    AcceptingFineAligner deferredCoarseFineAligner;
    InMemoryFrameHistory deferredCoarseHistory;
    HistoryStateCommitStage deferredCoarseCommit(deferredCoarseHistory);
    NullTrackingMetricsSink deferredCoarseMetrics;
    NullResultPublisher deferredCoarsePublisher;
    OptimizationScheduler deferredCoarseScheduler;
    BasicTrackingPipelineOptions deferredCoarseOptions;
    deferredCoarseOptions.deferPrimaryCoarseAlignment = true;
    BasicTrackingPipeline deferredCoarsePipeline(
        acceptingPreprocess,
        acceptingQuality,
        deferredCoarseReference,
        deferredCoarseAligner,
        deferredCoarsePrior,
        deferredCoarseInitializer,
        deferredCoarseFineAligner,
        acceptingValidator,
        acceptingReloc,
        deferredCoarseCommit,
        deferredCoarseMetrics,
        deferredCoarsePublisher,
        deferredCoarseScheduler,
        nullptr,
        deferredCoarseOptions);
    auto deferredCoarseFirst = deferredCoarsePipeline.process(pipelineInput);
    assert(deferredCoarseFirst);
    assert(deferredCoarseFirst.value.decision.type ==
           TrackingDecisionType::Accepted);
    assert(deferredCoarseAligner.requests.size() == 1);
    deferredCoarseAligner.requests.clear();

    SurfaceFrameDescriptor deferredNextDescriptor;
    deferredNextDescriptor.frameId = pipelineInput.frame->frameId() + 1;
    deferredNextDescriptor.timestampNs = pipelineInput.frame->timestampNs() + 1000000;
    deferredNextDescriptor.extent = pipelineInput.frame->extent();
    deferredNextDescriptor.camera = pipelineInput.frame->camera();
    deferredNextDescriptor.residency = FrameResidency::HostOnly;
    deferredNextDescriptor.source.kind = SurfaceSourceKind::Synthetic;
    SurfaceFrame deferredNextFrame(deferredNextDescriptor);
    TrackingPipelineInput deferredNextInput;
    deferredNextInput.frame = &deferredNextFrame;
    deferredNextInput.context = context;
    deferredCoarseReference.orderedFrame = &deferredNextFrame;
    auto deferredCoarseResult =
        deferredCoarsePipeline.process(deferredNextInput);
    assert(deferredCoarseResult);
    assert(deferredCoarseResult.value.decision.type ==
           TrackingDecisionType::Accepted);
    assert(deferredCoarseAligner.requests.empty());
    assert(deferredCoarseFineAligner.requests.size() == 2);
    assert(!deferredCoarseFineAligner.requests.back()
                .initialFromCoarseAlignment);
    assert(std::abs(deferredCoarseFineAligner.requests.back().initialPose(0, 3) -
                    3.25F) < 0.001F);
    assert(!deferredCoarseMetrics.frameSummaries().back().coarseAttempted);
    assert(!deferredCoarseMetrics.frameSummaries().back().coarseUsed);
    assert(deferredCoarseMetrics.frameSummaries().back().priorSource ==
           MotionPriorSource::Lk);
    assert(deferredCoarsePipeline.runtimeSummary().coarseAlignCount == 1);
    assert(deferredCoarsePipeline.runtimeSummary()
               .acceptedOrderedPrimaryPriorHypothesisSuppressedCount == 0);

    OrderedRaycastReferenceProvider localBasinReference;
    localBasinReference.orderedFrame = pipelineInput.frame;
    AcceptingMotionPriorEstimator localBasinPrior;
    StaticCoarseAligner localBasinCoarseAligner;
    HighestConfidencePoseInitializer localBasinInitializer;
    LocalBasinProbeFineAligner localBasinFineAligner;
    InMemoryFrameHistory localBasinHistory;
    HistoryStateCommitStage localBasinCommit(localBasinHistory);
    NullTrackingMetricsSink localBasinMetrics;
    NullResultPublisher localBasinPublisher;
    OptimizationScheduler localBasinScheduler;
    BasicTrackingPipelineOptions localBasinOptions;
    localBasinOptions.deferPrimaryCoarseAlignment = true;
    localBasinOptions.probeAcceptedLocalBasinWithCoarseAlignment = true;
    BasicTrackingPipeline localBasinPipeline(
        acceptingPreprocess,
        acceptingQuality,
        localBasinReference,
        localBasinCoarseAligner,
        localBasinPrior,
        localBasinInitializer,
        localBasinFineAligner,
        acceptingValidator,
        acceptingReloc,
        localBasinCommit,
        localBasinMetrics,
        localBasinPublisher,
        localBasinScheduler,
        nullptr,
        localBasinOptions);
    auto localBasinFirst = localBasinPipeline.process(pipelineInput);
    assert(localBasinFirst);
    assert(localBasinFirst.value.decision.type == TrackingDecisionType::Accepted);
    assert(localBasinCoarseAligner.requests.size() == 1);
    localBasinCoarseAligner.requests.clear();
    localBasinFineAligner.requests.clear();

    SurfaceFrameDescriptor localBasinNextDescriptor;
    localBasinNextDescriptor.frameId = pipelineInput.frame->frameId() + 1;
    localBasinNextDescriptor.timestampNs =
        pipelineInput.frame->timestampNs() + 1000000;
    localBasinNextDescriptor.extent = pipelineInput.frame->extent();
    localBasinNextDescriptor.camera = pipelineInput.frame->camera();
    localBasinNextDescriptor.residency = FrameResidency::HostOnly;
    localBasinNextDescriptor.source.kind = SurfaceSourceKind::Synthetic;
    SurfaceFrame localBasinNextFrame(localBasinNextDescriptor);
    TrackingPipelineInput localBasinNextInput;
    localBasinNextInput.frame = &localBasinNextFrame;
    localBasinNextInput.context = context;
    localBasinReference.orderedFrame = &localBasinNextFrame;
    auto localBasinSecond =
        localBasinPipeline.process(localBasinNextInput);
    assert(localBasinSecond);
    assert(localBasinSecond.value.decision.type ==
           TrackingDecisionType::Accepted);
    assert(localBasinCoarseAligner.requests.size() == 1);
    assert(localBasinFineAligner.requests.size() == 2);
    assert(!localBasinFineAligner.requests.front().initialFromCoarseAlignment);
    assert(localBasinFineAligner.requests.back().initialFromCoarseAlignment);
    assert(std::abs(localBasinSecond.value.decision.pose(0, 3) -
                    localBasinCoarseAligner.poseX) < 0.001F);
    assert(localBasinMetrics.frameSummaries().back().coarseAttempted);
    assert(localBasinMetrics.frameSummaries().back().coarseUsed);
    assert(localBasinMetrics.frameSummaries().back().finalAttemptKind ==
           4);
    assert(localBasinPipeline.runtimeSummary().coarseAlignCount == 2);

    OrderedRaycastReferenceProvider lowObservableReference;
    lowObservableReference.validCount = 523;
    lowObservableReference.sourceValidCount = 100604;
    lowObservableReference.overlap = 1.0;
    ConstantVelocityMotionPriorEstimator lowObservablePrior;
    StaticCoarseAligner lowObservableCoarseAligner;
    lowObservableCoarseAligner.poseX = 7.25F;
    HighestConfidencePoseInitializer lowObservableInitializer;
    LowObservableLegacyIcpFineAligner lowObservableFineAligner;
    InMemoryFrameHistory lowObservableHistory;
    HistoryStateCommitStage lowObservableCommit(lowObservableHistory);
    NullTrackingMetricsSink lowObservableMetrics;
    NullResultPublisher lowObservablePublisher;
    OptimizationScheduler lowObservableScheduler;
    BasicTrackingPipelineOptions lowObservableOptions;
    lowObservableOptions.preferTsdfRaycastReference = true;
    lowObservableOptions.deferPrimaryCoarseAlignment = true;
    lowObservableOptions.probeLowObservableLegacyIcpWithCoarseAlignment = true;
    BasicTrackingPipeline lowObservablePipeline(
        acceptingPreprocess,
        acceptingQuality,
        lowObservableReference,
        lowObservableCoarseAligner,
        lowObservablePrior,
        lowObservableInitializer,
        lowObservableFineAligner,
        acceptingValidator,
        acceptingReloc,
        lowObservableCommit,
        lowObservableMetrics,
        lowObservablePublisher,
        lowObservableScheduler,
        nullptr,
        lowObservableOptions);
    lowObservableReference.orderedFrame = pipelineInput.frame;
    auto lowObservableFirst =
        lowObservablePipeline.process(pipelineInput);
    assert(lowObservableFirst);
    assert(lowObservableFirst.value.decision.type ==
           TrackingDecisionType::Accepted);
    assert(lowObservableCoarseAligner.requests.size() == 1);
    lowObservableCoarseAligner.requests.clear();
    lowObservableFineAligner.requests.clear();

    SurfaceFrameDescriptor lowObservableNextDescriptor;
    lowObservableNextDescriptor.frameId = pipelineInput.frame->frameId() + 1;
    lowObservableNextDescriptor.timestampNs =
        pipelineInput.frame->timestampNs() + 1000000;
    lowObservableNextDescriptor.extent = pipelineInput.frame->extent();
    lowObservableNextDescriptor.camera = pipelineInput.frame->camera();
    lowObservableNextDescriptor.residency = FrameResidency::HostOnly;
    lowObservableNextDescriptor.source.kind = SurfaceSourceKind::Synthetic;
    SurfaceFrame lowObservableNextFrame(lowObservableNextDescriptor);
    TrackingPipelineInput lowObservableNextInput;
    lowObservableNextInput.frame = &lowObservableNextFrame;
    lowObservableNextInput.context = context;
    lowObservableReference.orderedFrame = &lowObservableNextFrame;
    auto lowObservableSecond =
        lowObservablePipeline.process(lowObservableNextInput);
    assert(lowObservableSecond);
    assert(lowObservableSecond.value.decision.type ==
           TrackingDecisionType::Accepted);
    assert(lowObservableCoarseAligner.requests.size() == 1);
    assert(lowObservableFineAligner.requests.size() == 2);
    assert(!lowObservableFineAligner.requests.front()
                .initialFromCoarseAlignment);
    assert(lowObservableFineAligner.requests.back()
               .initialFromCoarseAlignment);
    assert(std::abs(lowObservableSecond.value.decision.pose(0, 3) -
                    lowObservableCoarseAligner.poseX) < 0.001F);
    assert(lowObservableMetrics.frameSummaries().back().coarseAttempted);
    assert(lowObservableMetrics.frameSummaries().back().coarseUsed);
    assert(lowObservableMetrics.frameSummaries().back().priorSource ==
           MotionPriorSource::ParticleFallback);
    assert(lowObservableMetrics.frameSummaries().back().finalAttemptKind ==
           4);

    OrderedRaycastReferenceProvider lowObservableParticleReference;
    lowObservableParticleReference.validCount = 567;
    lowObservableParticleReference.sourceValidCount = 24103;
    lowObservableParticleReference.overlap = 1.0;
    AcceptingMotionPriorEstimator lowObservableParticlePrior;
    NullCoarseAligner lowObservableParticleCoarseAligner;
    HighestConfidencePoseInitializer lowObservableParticleInitializer;
    LowObservableParticleChallengerFineAligner
        lowObservableParticleFineAligner;
    InMemoryFrameHistory lowObservableParticleHistory;
    HistoryStateCommitStage lowObservableParticleCommit(
        lowObservableParticleHistory);
    NullTrackingMetricsSink lowObservableParticleMetrics;
    NullResultPublisher lowObservableParticlePublisher;
    OptimizationScheduler lowObservableParticleScheduler;
    BasicTrackingPipelineOptions lowObservableParticleOptions;
    lowObservableParticleOptions.preferTsdfRaycastReference = true;
    lowObservableParticleOptions
        .confirmAcceptedLowObservableLegacyIcpWithParticlePrior = true;
    BasicTrackingPipeline lowObservableParticlePipeline(
        acceptingPreprocess,
        acceptingQuality,
        lowObservableParticleReference,
        lowObservableParticleCoarseAligner,
        lowObservableParticlePrior,
        lowObservableParticleInitializer,
        lowObservableParticleFineAligner,
        acceptingValidator,
        acceptingReloc,
        lowObservableParticleCommit,
        lowObservableParticleMetrics,
        lowObservableParticlePublisher,
        lowObservableParticleScheduler,
        nullptr,
        lowObservableParticleOptions);
    lowObservableParticleReference.orderedFrame = pipelineInput.frame;
    auto lowObservableParticleFirst =
        lowObservableParticlePipeline.process(pipelineInput);
    assert(lowObservableParticleFirst);
    assert(lowObservableParticleFirst.value.decision.type ==
           TrackingDecisionType::Accepted);

    SurfaceFrameDescriptor lowObservableParticleNextDescriptor;
    lowObservableParticleNextDescriptor.frameId =
        pipelineInput.frame->frameId() + 1;
    lowObservableParticleNextDescriptor.timestampNs =
        pipelineInput.frame->timestampNs() + 1000000;
    lowObservableParticleNextDescriptor.extent =
        pipelineInput.frame->extent();
    lowObservableParticleNextDescriptor.camera =
        pipelineInput.frame->camera();
    lowObservableParticleNextDescriptor.residency =
        FrameResidency::HostOnly;
    lowObservableParticleNextDescriptor.source.kind =
        SurfaceSourceKind::Synthetic;
    SurfaceFrame lowObservableParticleNextFrame(
        lowObservableParticleNextDescriptor);
    TrackingPipelineInput lowObservableParticleNextInput;
    lowObservableParticleNextInput.frame = &lowObservableParticleNextFrame;
    lowObservableParticleNextInput.context = context;
    lowObservableParticleReference.orderedFrame =
        &lowObservableParticleNextFrame;
    auto lowObservableParticleSecond =
        lowObservableParticlePipeline.process(lowObservableParticleNextInput);
    assert(lowObservableParticleSecond);
    assert(lowObservableParticleSecond.value.decision.type ==
           TrackingDecisionType::Accepted);
    assert(lowObservableParticlePrior.forceParticleRequests.size() == 3);
    assert(!lowObservableParticlePrior.forceParticleRequests[0]);
    assert(!lowObservableParticlePrior.forceParticleRequests[1]);
    assert(lowObservableParticlePrior.forceParticleRequests[2]);
    assert(lowObservableParticleFineAligner.requests.size() == 3);
    assert(lowObservableParticleFineAligner.requests.back().priorSource ==
           MotionPriorSource::ParticleFallback);
    assert(lowObservableParticleMetrics.frameSummaries().back().priorSource ==
           MotionPriorSource::ParticleFallback);
    assert(lowObservableParticleMetrics.frameSummaries().back().finalAttemptKind ==
           2);

    AcceptingReferenceProvider arbitrationReference;
    AcceptingMotionPriorEstimator arbitrationPrior;
    StaticCoarseAligner arbitrationCoarseAligner;
    HighestConfidencePoseInitializer arbitrationInitializer;
    CoarseVsPriorFineAligner arbitrationFineAligner;
    InMemoryFrameHistory arbitrationHistory;
    HistoryStateCommitStage arbitrationCommit(arbitrationHistory);
    NullTrackingMetricsSink arbitrationMetrics;
    NullResultPublisher arbitrationPublisher;
    OptimizationScheduler arbitrationScheduler;
    BasicTrackingPipeline arbitrationPipeline(acceptingPreprocess,
                                              acceptingQuality,
                                              arbitrationReference,
                                              arbitrationCoarseAligner,
                                              arbitrationPrior,
                                              arbitrationInitializer,
                                              arbitrationFineAligner,
                                              acceptingValidator,
                                              acceptingReloc,
                                              arbitrationCommit,
                                              arbitrationMetrics,
                                              arbitrationPublisher,
                                              arbitrationScheduler);
    auto arbitrationFirst = arbitrationPipeline.process(pipelineInput);
    assert(arbitrationFirst);
    assert(arbitrationFineAligner.requests.size() == 1);
    auto arbitrationSecond = arbitrationPipeline.process(pipelineInput);
    assert(arbitrationSecond);
    assert(arbitrationSecond.value.decision.type == TrackingDecisionType::Accepted);
    assert(arbitrationFineAligner.requests.size() == 2);
    assert(std::abs(arbitrationSecond.value.decision.pose(0, 3) -
                    arbitrationCoarseAligner.poseX) < 0.001F);
    assert(arbitrationMetrics.frameSummaries().back().coarseAttempted);
    assert(arbitrationMetrics.frameSummaries().back().coarseUsed);
    assert(arbitrationMetrics.frameSummaries().back().priorSource ==
           MotionPriorSource::ParticleFallback);
    assert(arbitrationMetrics.frameSummaries().back().finalAttemptKind ==
           0);

    QualityRejectedFallbackReferenceProvider suppressedPromotionReference;
    AcceptingMotionPriorEstimator suppressedPromotionPrior;
    StaticCoarseAligner suppressedPromotionCoarseAligner;
    suppressedPromotionCoarseAligner.confidence = 0.95;
    HighestConfidencePoseInitializer suppressedPromotionInitializer;
    CoarseVsPriorFineAligner suppressedPromotionAligner;
    AcceptingPoseValidator suppressedPromotionValidator;
    NullReLOCAdapter suppressedPromotionReloc;
    InMemoryFrameHistory suppressedPromotionHistory;
    HistoryStateCommitStage suppressedPromotionCommit(
        suppressedPromotionHistory);
    NullTrackingMetricsSink suppressedPromotionMetrics;
    NullResultPublisher suppressedPromotionPublisher;
    OptimizationScheduler suppressedPromotionScheduler;
    BasicTrackingPipelineOptions suppressedPromotionOptions;
    suppressedPromotionOptions.preferTsdfRaycastReference = true;
    suppressedPromotionOptions.arbitrateAcceptedUngroundedReference = true;
    suppressedPromotionOptions.retryRecoverableWithParticlePrior = false;
    BasicTrackingPipeline suppressedPromotionPipeline(
        acceptingPreprocess,
        acceptingQuality,
        suppressedPromotionReference,
        suppressedPromotionCoarseAligner,
        suppressedPromotionPrior,
        suppressedPromotionInitializer,
        suppressedPromotionAligner,
        suppressedPromotionValidator,
        suppressedPromotionReloc,
        suppressedPromotionCommit,
        suppressedPromotionMetrics,
        suppressedPromotionPublisher,
        suppressedPromotionScheduler,
        nullptr,
        suppressedPromotionOptions);
    TestOrderedSurfaceFrame suppressedPromotionFrame0;
    TestOrderedSurfaceFrame suppressedPromotionFrame1;
    buildShiftedLkSurfaceFrame(suppressedPromotionFrame0,
                               915,
                               16,
                               16,
                               0,
                               Eigen::Vector3f::Zero());
    buildShiftedLkSurfaceFrame(suppressedPromotionFrame1,
                               916,
                               16,
                               16,
                               0,
                               Eigen::Vector3f::Zero());
    TrackingPipelineInput suppressedPromotionInput;
    suppressedPromotionInput.context = context;
    suppressedPromotionInput.frame = &suppressedPromotionFrame0.frame;
    auto suppressedPromotionFirst =
        suppressedPromotionPipeline.process(suppressedPromotionInput);
    assert(suppressedPromotionFirst);
    assert(suppressedPromotionFirst.value.decision.type ==
           TrackingDecisionType::Accepted);
    assert(suppressedPromotionHistory.size() == 1);
    suppressedPromotionInput.frame = &suppressedPromotionFrame1.frame;
    auto suppressedPromotionSecond =
        suppressedPromotionPipeline.process(suppressedPromotionInput);
    assert(suppressedPromotionSecond);
    assert(suppressedPromotionSecond.value.decision.type ==
           TrackingDecisionType::Accepted);
    assert(suppressedPromotionSecond.value.decision.reason ==
           TrackingRiskReason::None);
    assert(suppressedPromotionHistory.size() == 2);
    assert(suppressedPromotionScheduler.eventCount() == 2);
    assert(suppressedPromotionScheduler.events().back().type ==
           OptimizationEventType::FrameAccepted);
    assert(suppressedPromotionReference.requests.size() == 2);
    assert(suppressedPromotionReference.requests[0].source ==
           ReferenceSource::ProjectiveMapAssociation);
    assert(suppressedPromotionReference.requests[1].source ==
           ReferenceSource::TsdfRaycast);
    assert(suppressedPromotionMetrics.frameSummaryCount() == 2);
    const TrackingFrameSummary& suppressedPromotionSummary =
        suppressedPromotionMetrics.frameSummaries().back();
    assert(suppressedPromotionSummary.event ==
           TrackingMetricsEvent::FrameAccepted);
    assert(!suppressedPromotionSummary.statePromotionSuppressed);
    assert(suppressedPromotionSummary.coarseUsed);
    assert(suppressedPromotionSummary.finalAttemptKind == 0);
    assert(suppressedPromotionSummary.preRelocDecisionType ==
           TrackingDecisionType::Accepted);
    assert(suppressedPromotionSummary.decisionReason ==
           TrackingRiskReason::None);
    assert(suppressedPromotionSummary.referenceRequestedSource ==
           ReferenceSource::TsdfRaycast);
    assert(suppressedPromotionSummary.referenceSelectionKind ==
           ReferenceSelectionKind::Fallback);
    assert(suppressedPromotionSummary.referenceProvenanceQualityRejected);

    auto acceptedPipelineSecondResult = acceptingPipeline.process(pipelineInput);
    assert(acceptedPipelineSecondResult);
    assert(acceptedPipelineSecondResult.value.completed);
    assert(acceptingHistory.size() == 2);
    assert(acceptingScheduler.eventCount() == 2);
    assert(acceptingReference.requests.size() == 2);
    assert(acceptingReference.requests[1].predictedPoseValid);
    assert(acceptingReference.requests[1].lastAcceptedPoseValid);
    assert(acceptingReference.requests[1].lastAcceptedFrameId == pipelineInput.frame->frameId());
    assert(acceptingReference.requests[1].lastAcceptedFrame != nullptr);
    assert(acceptingReference.requests[1].lastAcceptedFrame->frameId() ==
           pipelineInput.frame->frameId());
    assert(std::abs(acceptingReference.requests[1].lastAcceptedPose(0, 3) - 3.25F) < 0.001F);
    assert(acceptingMetrics.frameSummaryCount() == 2);
    assert(!acceptingMetrics.frameSummaries()[0].lastAcceptedPoseValid);
    assert(acceptingMetrics.frameSummaries()[1].lastAcceptedPoseValid);
    assert(acceptingMetrics.frameSummaries()[1].lastAcceptedFrameId ==
           pipelineInput.frame->frameId());
    assert(acceptingMetrics.frameSummaries()[1].lastAcceptedPriorSource ==
           MotionPriorSource::Lk);
    assert(acceptingMetrics.frameSummaries()[1].lastAcceptedReferenceSource ==
           ReferenceSource::TsdfRaycast);
    assert(acceptingMetrics.frameSummaries()[1].preRelocDecisionType ==
           TrackingDecisionType::Accepted);
    assert(acceptingMetrics.frameSummaries()[1].finalAttemptKind == 0);
    assert(acceptingMetrics.frameSummaries()[1].primaryAttemptDecisionType ==
           TrackingDecisionType::Accepted);
    assert(!acceptingMetrics.frameSummaries()[1].particlePriorRetryAttempted);
    assert(acceptingMetrics.frameSummaries()[1].frameValidPointCount == 4096U);

    SourceEchoReferenceProvider preferTsdfReference;
    AcceptingMotionPriorEstimator preferTsdfPrior;
    AcceptingFineAligner preferTsdfAligner;
    InMemoryFrameHistory preferTsdfHistory;
    HistoryStateCommitStage preferTsdfCommit(preferTsdfHistory);
    NullTrackingMetricsSink preferTsdfMetrics;
    NullResultPublisher preferTsdfPublisher;
    OptimizationScheduler preferTsdfScheduler;
    BasicTrackingPipelineOptions preferTsdfOptions;
    preferTsdfOptions.preferTsdfRaycastReference = true;
    BasicTrackingPipeline preferTsdfPipeline(acceptingPreprocess,
                                             acceptingQuality,
                                             preferTsdfReference,
                                             nullCoarseAligner,
                                             preferTsdfPrior,
                                             acceptingInitializer,
                                             preferTsdfAligner,
                                             acceptingValidator,
                                             acceptingReloc,
                                             preferTsdfCommit,
                                             preferTsdfMetrics,
                                             preferTsdfPublisher,
                                             preferTsdfScheduler,
                                             nullptr,
                                             preferTsdfOptions);
    auto preferTsdfFirstResult = preferTsdfPipeline.process(pipelineInput);
    assert(preferTsdfFirstResult);
    auto preferTsdfSecondResult = preferTsdfPipeline.process(pipelineInput);
    assert(preferTsdfSecondResult);
    assert(preferTsdfReference.requests.size() == 2);
    assert(preferTsdfReference.requests[0].source ==
           ReferenceSource::ProjectiveMapAssociation);
    assert(!preferTsdfReference.requests[0].allowReferenceRescue);
    assert(preferTsdfReference.requests[1].source ==
           ReferenceSource::TsdfRaycast);
    assert(!preferTsdfReference.requests[1].allowReferenceRescue);
    assert(preferTsdfMetrics.frameSummaryCount() == 2);
    assert(preferTsdfMetrics.frameSummaries()[1].referenceSource ==
           ReferenceSource::TsdfRaycast);
    assert(preferTsdfMetrics.frameSummaries()[1].finalAttemptKind == 0);
    assert(preferTsdfAligner.requests.size() == 2);
    assert(preferTsdfPipeline.runtimeSummary()
               .acceptedOrderedPrimaryPriorHypothesisSuppressedCount == 0);

    SourceEchoReferenceProvider trackingOnlySuppressedReference;
    TrackingOnlyCandidateMotionPriorEstimator trackingOnlySuppressedPrior;
    HighestConfidencePoseInitializer trackingOnlySuppressedInitializer;
    AcceptingFineAligner trackingOnlySuppressedAligner;
    InMemoryFrameHistory trackingOnlySuppressedHistory;
    HistoryStateCommitStage trackingOnlySuppressedCommit(
        trackingOnlySuppressedHistory);
    NullTrackingMetricsSink trackingOnlySuppressedMetrics;
    NullResultPublisher trackingOnlySuppressedPublisher;
    OptimizationScheduler trackingOnlySuppressedScheduler;
    BasicTrackingPipelineOptions trackingOnlySuppressedOptions;
    trackingOnlySuppressedOptions.preferTsdfRaycastReference = true;
    BasicTrackingPipeline trackingOnlySuppressedPipeline(
        acceptingPreprocess,
        acceptingQuality,
        trackingOnlySuppressedReference,
        nullCoarseAligner,
        trackingOnlySuppressedPrior,
        trackingOnlySuppressedInitializer,
        trackingOnlySuppressedAligner,
        acceptingValidator,
        acceptingReloc,
        trackingOnlySuppressedCommit,
        trackingOnlySuppressedMetrics,
        trackingOnlySuppressedPublisher,
        trackingOnlySuppressedScheduler,
        nullptr,
        trackingOnlySuppressedOptions);
    auto trackingOnlySuppressedFirst =
        trackingOnlySuppressedPipeline.process(pipelineInput);
    assert(trackingOnlySuppressedFirst);
    auto trackingOnlySuppressedSecond =
        trackingOnlySuppressedPipeline.process(pipelineInput);
    assert(trackingOnlySuppressedSecond);
    assert(trackingOnlySuppressedSecond.value.decision.type ==
           TrackingDecisionType::Accepted);
    assert(trackingOnlySuppressedAligner.requests.size() == 2);
    assert(std::abs(trackingOnlySuppressedAligner.requests[1].initialPose(0, 3) -
                    trackingOnlySuppressedPrior.primaryPoseX) < 0.001F);
    assert(trackingOnlySuppressedMetrics.frameSummaries()[1].finalAttemptKind ==
           0);
    assert(trackingOnlySuppressedPipeline.runtimeSummary()
               .acceptedOrderedPrimaryPriorHypothesisSuppressedCount == 0);

    SourceEchoReferenceProvider trackingOnlyRecoveryReference;
    TrackingOnlyCandidateMotionPriorEstimator trackingOnlyRecoveryPrior;
    HighestConfidencePoseInitializer trackingOnlyRecoveryInitializer;
    AcceptingFineAligner trackingOnlyRecoveryAligner;
    TrackingOnlyRecoveryPoseValidator trackingOnlyRecoveryValidator;
    InMemoryFrameHistory trackingOnlyRecoveryHistory;
    HistoryStateCommitStage trackingOnlyRecoveryCommit(
        trackingOnlyRecoveryHistory);
    NullTrackingMetricsSink trackingOnlyRecoveryMetrics;
    NullResultPublisher trackingOnlyRecoveryPublisher;
    OptimizationScheduler trackingOnlyRecoveryScheduler;
    BasicTrackingPipelineOptions trackingOnlyRecoveryOptions;
    trackingOnlyRecoveryOptions.preferTsdfRaycastReference = true;
    BasicTrackingPipeline trackingOnlyRecoveryPipeline(
        acceptingPreprocess,
        acceptingQuality,
        trackingOnlyRecoveryReference,
        nullCoarseAligner,
        trackingOnlyRecoveryPrior,
        trackingOnlyRecoveryInitializer,
        trackingOnlyRecoveryAligner,
        trackingOnlyRecoveryValidator,
        acceptingReloc,
        trackingOnlyRecoveryCommit,
        trackingOnlyRecoveryMetrics,
        trackingOnlyRecoveryPublisher,
        trackingOnlyRecoveryScheduler,
        nullptr,
        trackingOnlyRecoveryOptions);
    auto trackingOnlyRecoveryFirst =
        trackingOnlyRecoveryPipeline.process(pipelineInput);
    assert(trackingOnlyRecoveryFirst);
    auto trackingOnlyRecoverySecond =
        trackingOnlyRecoveryPipeline.process(pipelineInput);
    assert(trackingOnlyRecoverySecond);
    assert(trackingOnlyRecoverySecond.value.decision.type ==
           TrackingDecisionType::Accepted);
    assert(trackingOnlyRecoveryAligner.requests.size() == 3);
    assert(trackingOnlyRecoveryAligner.requests[1].priorSource ==
           MotionPriorSource::ConstantVelocity);
    assert(trackingOnlyRecoveryAligner.requests[2].priorSource ==
           MotionPriorSource::Lk);
    assert(std::abs(trackingOnlyRecoveryAligner.requests[2].initialPose(0, 3) -
                    trackingOnlyRecoveryPrior.trackingOnlyPoseX) < 0.001F);
    assert(std::abs(trackingOnlyRecoverySecond.value.decision.pose(0, 3) -
                    trackingOnlyRecoveryPrior.trackingOnlyPoseX) < 0.001F);
    assert(trackingOnlyRecoveryMetrics.frameSummaries()[1].finalAttemptKind ==
           10);

    SourceEchoReferenceProvider legacyRaycastPriorChoiceReference;
    ParticleAndCvMotionPriorEstimator legacyRaycastPriorChoicePrior;
    HighestConfidencePoseInitializer legacyRaycastPriorChoiceInitializer;
    LegacyRaycastPriorChoiceFineAligner legacyRaycastPriorChoiceAligner;
    InMemoryFrameHistory legacyRaycastPriorChoiceHistory;
    HistoryStateCommitStage legacyRaycastPriorChoiceCommit(
        legacyRaycastPriorChoiceHistory);
    NullTrackingMetricsSink legacyRaycastPriorChoiceMetrics;
    NullResultPublisher legacyRaycastPriorChoicePublisher;
    OptimizationScheduler legacyRaycastPriorChoiceScheduler;
    BasicTrackingPipelineOptions legacyRaycastPriorChoiceOptions;
    legacyRaycastPriorChoiceOptions.preferTsdfRaycastReference = true;
    BasicTrackingPipeline legacyRaycastPriorChoicePipeline(
        acceptingPreprocess,
        acceptingQuality,
        legacyRaycastPriorChoiceReference,
        nullCoarseAligner,
        legacyRaycastPriorChoicePrior,
        legacyRaycastPriorChoiceInitializer,
        legacyRaycastPriorChoiceAligner,
        acceptingValidator,
        acceptingReloc,
        legacyRaycastPriorChoiceCommit,
        legacyRaycastPriorChoiceMetrics,
        legacyRaycastPriorChoicePublisher,
        legacyRaycastPriorChoiceScheduler,
        nullptr,
        legacyRaycastPriorChoiceOptions);
    auto legacyRaycastPriorChoiceFirst =
        legacyRaycastPriorChoicePipeline.process(pipelineInput);
    assert(legacyRaycastPriorChoiceFirst);
    auto legacyRaycastPriorChoiceSecond =
        legacyRaycastPriorChoicePipeline.process(pipelineInput);
    assert(legacyRaycastPriorChoiceSecond);
    assert(legacyRaycastPriorChoiceSecond.value.decision.type ==
           TrackingDecisionType::Accepted);
    assert(legacyRaycastPriorChoiceAligner.requests.size() == 2);
    assert(legacyRaycastPriorChoiceAligner.requests.back().referenceSource ==
           ReferenceSource::TsdfRaycast);
    assert(legacyRaycastPriorChoiceAligner.requests.back().priorSource ==
           MotionPriorSource::ParticleFallback);
    assert(std::abs(legacyRaycastPriorChoiceSecond.value.decision.pose(0, 3) -
                    4.0F) < 0.001F);
    assert(legacyRaycastPriorChoiceMetrics.frameSummaries()[1].priorSource ==
           MotionPriorSource::ParticleFallback);
    assert(legacyRaycastPriorChoiceMetrics.frameSummaries()[1].finalAttemptKind ==
           0);

    SourceEchoReferenceProvider coarseLegacyRaycastPriorReference;
    ParticleAndCvMotionPriorEstimator coarseLegacyRaycastPrior;
    StaticCoarseAligner coarseLegacyRaycastPriorCoarse;
    coarseLegacyRaycastPriorCoarse.poseX = 8.5F;
    coarseLegacyRaycastPriorCoarse.confidence = 0.95;
    HighestConfidencePoseInitializer coarseLegacyRaycastPriorInitializer;
    LegacyRaycastCoarseVsPriorFineAligner coarseLegacyRaycastPriorAligner;
    InMemoryFrameHistory coarseLegacyRaycastPriorHistory;
    HistoryStateCommitStage coarseLegacyRaycastPriorCommit(
        coarseLegacyRaycastPriorHistory);
    NullTrackingMetricsSink coarseLegacyRaycastPriorMetrics;
    NullResultPublisher coarseLegacyRaycastPriorPublisher;
    OptimizationScheduler coarseLegacyRaycastPriorScheduler;
    BasicTrackingPipelineOptions coarseLegacyRaycastPriorOptions;
    coarseLegacyRaycastPriorOptions.preferTsdfRaycastReference = true;
    BasicTrackingPipeline coarseLegacyRaycastPriorPipeline(
        acceptingPreprocess,
        acceptingQuality,
        coarseLegacyRaycastPriorReference,
        coarseLegacyRaycastPriorCoarse,
        coarseLegacyRaycastPrior,
        coarseLegacyRaycastPriorInitializer,
        coarseLegacyRaycastPriorAligner,
        acceptingValidator,
        acceptingReloc,
        coarseLegacyRaycastPriorCommit,
        coarseLegacyRaycastPriorMetrics,
        coarseLegacyRaycastPriorPublisher,
        coarseLegacyRaycastPriorScheduler,
        nullptr,
        coarseLegacyRaycastPriorOptions);
    auto coarseLegacyRaycastPriorFirst =
        coarseLegacyRaycastPriorPipeline.process(pipelineInput);
    assert(coarseLegacyRaycastPriorFirst);
    auto coarseLegacyRaycastPriorSecond =
        coarseLegacyRaycastPriorPipeline.process(pipelineInput);
    assert(coarseLegacyRaycastPriorSecond);
    assert(coarseLegacyRaycastPriorSecond.value.decision.type ==
           TrackingDecisionType::Accepted);
    assert(coarseLegacyRaycastPriorAligner.requests.size() == 2);
    assert(coarseLegacyRaycastPriorAligner.requests[1].referenceSource ==
           ReferenceSource::TsdfRaycast);
    assert(coarseLegacyRaycastPriorAligner.requests[1].priorSource ==
           MotionPriorSource::ParticleFallback);
    assert(coarseLegacyRaycastPriorAligner.requests[1].initialFromCoarseAlignment);
    assert(std::abs(coarseLegacyRaycastPriorSecond.value.decision.pose(0, 3) -
                    coarseLegacyRaycastPriorCoarse.poseX) < 0.001F);
    assert(coarseLegacyRaycastPriorMetrics.frameSummaries()[1].coarseAttempted);
    assert(coarseLegacyRaycastPriorMetrics.frameSummaries()[1].coarseUsed);
    assert(coarseLegacyRaycastPriorMetrics.frameSummaries()[1].priorSource ==
           MotionPriorSource::ParticleFallback);
    assert(coarseLegacyRaycastPriorMetrics.frameSummaries()[1].finalAttemptKind ==
           0);

    SourceEchoReferenceProvider comparableCoarseReference;
    ParticleAndCvMotionPriorEstimator comparableCoarsePrior;
    StaticCoarseAligner comparableCoarseAligner;
    comparableCoarseAligner.poseX = 8.5F;
    comparableCoarseAligner.confidence = 0.95;
    HighestConfidencePoseInitializer comparableCoarseInitializer;
    LegacyRaycastPriorChoiceFineAligner comparableCoarseFineAligner;
    InMemoryFrameHistory comparableCoarseHistory;
    HistoryStateCommitStage comparableCoarseCommit(comparableCoarseHistory);
    NullTrackingMetricsSink comparableCoarseMetrics;
    NullResultPublisher comparableCoarsePublisher;
    OptimizationScheduler comparableCoarseScheduler;
    BasicTrackingPipelineOptions comparableCoarseOptions;
    comparableCoarseOptions.preferTsdfRaycastReference = true;
    BasicTrackingPipeline comparableCoarsePipeline(
        acceptingPreprocess,
        acceptingQuality,
        comparableCoarseReference,
        comparableCoarseAligner,
        comparableCoarsePrior,
        comparableCoarseInitializer,
        comparableCoarseFineAligner,
        acceptingValidator,
        acceptingReloc,
        comparableCoarseCommit,
        comparableCoarseMetrics,
        comparableCoarsePublisher,
        comparableCoarseScheduler,
        nullptr,
        comparableCoarseOptions);
    auto comparableCoarseFirst = comparableCoarsePipeline.process(pipelineInput);
    assert(comparableCoarseFirst);
    auto comparableCoarseSecond = comparableCoarsePipeline.process(pipelineInput);
    assert(comparableCoarseSecond);
    assert(comparableCoarseSecond.value.decision.type ==
           TrackingDecisionType::Accepted);
    assert(comparableCoarseFineAligner.requests.size() == 2);
    assert(comparableCoarseFineAligner.requests[1].initialFromCoarseAlignment);
    assert(std::abs(comparableCoarseSecond.value.decision.pose(0, 3) -
                    comparableCoarseAligner.poseX) < 0.001F);
    assert(comparableCoarseMetrics.frameSummaries()[1].coarseUsed);
    assert(comparableCoarseMetrics.frameSummaries()[1].finalAttemptKind == 0);

    SourceEchoReferenceProvider continuityParticleReference;
    ParticleAndCvMotionPriorEstimator continuityParticlePrior;
    StaticCoarseAligner continuityParticleCoarse;
    continuityParticleCoarse.poseX = 8.5F;
    continuityParticleCoarse.confidence = 0.95;
    continuityParticleCoarse.requireLastAcceptedPose = true;
    HighestConfidencePoseInitializer continuityParticleInitializer;
    LegacyRaycastPriorChoiceFineAligner continuityParticleFineAligner;
    InMemoryFrameHistory continuityParticleHistory;
    HistoryStateCommitStage continuityParticleCommit(
        continuityParticleHistory);
    NullTrackingMetricsSink continuityParticleMetrics;
    NullResultPublisher continuityParticlePublisher;
    OptimizationScheduler continuityParticleScheduler;
    BasicTrackingPipelineOptions continuityParticleOptions;
    continuityParticleOptions.preferTsdfRaycastReference = true;
    BasicTrackingPipeline continuityParticlePipeline(
        acceptingPreprocess,
        acceptingQuality,
        continuityParticleReference,
        continuityParticleCoarse,
        continuityParticlePrior,
        continuityParticleInitializer,
        continuityParticleFineAligner,
        acceptingValidator,
        acceptingReloc,
        continuityParticleCommit,
        continuityParticleMetrics,
        continuityParticlePublisher,
        continuityParticleScheduler,
        nullptr,
        continuityParticleOptions);
    auto continuityParticleFirst =
        continuityParticlePipeline.process(pipelineInput);
    assert(continuityParticleFirst);
    assert(std::abs(continuityParticleFirst.value.decision.pose(0, 3) -
                    4.0F) < 0.001F);
    auto continuityParticleSecond =
        continuityParticlePipeline.process(pipelineInput);
    assert(continuityParticleSecond);
    assert(continuityParticleSecond.value.decision.type ==
           TrackingDecisionType::Accepted);
    assert(continuityParticleFineAligner.requests.size() == 2);
    assert(continuityParticleFineAligner.requests[1].initialFromCoarseAlignment);
    assert(std::abs(continuityParticleSecond.value.decision.pose(0, 3) -
                    continuityParticleCoarse.poseX) < 0.001F);
    assert(continuityParticleMetrics.frameSummaries()[1].coarseAttempted);
    assert(continuityParticleMetrics.frameSummaries()[1].coarseUsed);
    assert(continuityParticleMetrics.frameSummaries()[1].priorSource ==
           MotionPriorSource::ParticleFallback);
    assert(continuityParticleMetrics.frameSummaries()[1].finalAttemptKind ==
           0);

    SourceEchoReferenceProvider weakerCoarseReference;
    ParticleAndCvMotionPriorEstimator weakerCoarsePrior;
    StaticCoarseAligner weakerCoarseAligner;
    weakerCoarseAligner.poseX = 8.5F;
    weakerCoarseAligner.confidence = 0.95;
    HighestConfidencePoseInitializer weakerCoarseInitializer;
    SlightlyWorseCoarseVsPriorFineAligner weakerCoarseFineAligner;
    InMemoryFrameHistory weakerCoarseHistory;
    HistoryStateCommitStage weakerCoarseCommit(weakerCoarseHistory);
    NullTrackingMetricsSink weakerCoarseMetrics;
    NullResultPublisher weakerCoarsePublisher;
    OptimizationScheduler weakerCoarseScheduler;
    BasicTrackingPipelineOptions weakerCoarseOptions;
    weakerCoarseOptions.preferTsdfRaycastReference = true;
    BasicTrackingPipeline weakerCoarsePipeline(
        acceptingPreprocess,
        acceptingQuality,
        weakerCoarseReference,
        weakerCoarseAligner,
        weakerCoarsePrior,
        weakerCoarseInitializer,
        weakerCoarseFineAligner,
        acceptingValidator,
        acceptingReloc,
        weakerCoarseCommit,
        weakerCoarseMetrics,
        weakerCoarsePublisher,
        weakerCoarseScheduler,
        nullptr,
        weakerCoarseOptions);
    auto weakerCoarseFirst = weakerCoarsePipeline.process(pipelineInput);
    assert(weakerCoarseFirst);
    auto weakerCoarseSecond = weakerCoarsePipeline.process(pipelineInput);
    assert(weakerCoarseSecond);
    assert(weakerCoarseSecond.value.decision.type ==
           TrackingDecisionType::Accepted);
    assert(weakerCoarseFineAligner.requests.size() == 2);
    assert(weakerCoarseFineAligner.requests[1].initialFromCoarseAlignment);
    assert(std::abs(weakerCoarseSecond.value.decision.pose(0, 3) -
                    weakerCoarseAligner.poseX) < 0.001F);
    assert(weakerCoarseMetrics.frameSummaries()[1].coarseAttempted);
    assert(weakerCoarseMetrics.frameSummaries()[1].coarseUsed);
    assert(weakerCoarseMetrics.frameSummaries()[1].finalAttemptKind == 0);

    SourceEchoReferenceProvider weakerCoarseCvReference;
    ConstantVelocityMotionPriorEstimator weakerCoarseCvPrior;
    StaticCoarseAligner weakerCoarseCvAligner;
    weakerCoarseCvAligner.poseX = 8.5F;
    weakerCoarseCvAligner.confidence = 0.95;
    HighestConfidencePoseInitializer weakerCoarseCvInitializer;
    SlightlyWorseCoarseVsPriorFineAligner weakerCoarseCvFineAligner;
    InMemoryFrameHistory weakerCoarseCvHistory;
    HistoryStateCommitStage weakerCoarseCvCommit(weakerCoarseCvHistory);
    NullTrackingMetricsSink weakerCoarseCvMetrics;
    NullResultPublisher weakerCoarseCvPublisher;
    OptimizationScheduler weakerCoarseCvScheduler;
    BasicTrackingPipelineOptions weakerCoarseCvOptions;
    weakerCoarseCvOptions.preferTsdfRaycastReference = true;
    BasicTrackingPipeline weakerCoarseCvPipeline(
        acceptingPreprocess,
        acceptingQuality,
        weakerCoarseCvReference,
        weakerCoarseCvAligner,
        weakerCoarseCvPrior,
        weakerCoarseCvInitializer,
        weakerCoarseCvFineAligner,
        acceptingValidator,
        acceptingReloc,
        weakerCoarseCvCommit,
        weakerCoarseCvMetrics,
        weakerCoarseCvPublisher,
        weakerCoarseCvScheduler,
        nullptr,
        weakerCoarseCvOptions);
    auto weakerCoarseCvFirst = weakerCoarseCvPipeline.process(pipelineInput);
    assert(weakerCoarseCvFirst);
    auto weakerCoarseCvSecond = weakerCoarseCvPipeline.process(pipelineInput);
    assert(weakerCoarseCvSecond);
    assert(weakerCoarseCvSecond.value.decision.type ==
           TrackingDecisionType::Accepted);
    assert(weakerCoarseCvFineAligner.requests.size() == 2);
    assert(weakerCoarseCvFineAligner.requests[1].initialFromCoarseAlignment);
    assert(std::abs(weakerCoarseCvSecond.value.decision.pose(0, 3) -
                    weakerCoarseCvAligner.poseX) < 0.001F);
    assert(weakerCoarseCvMetrics.frameSummaries()[1].coarseUsed);
    assert(weakerCoarseCvMetrics.frameSummaries()[1].finalAttemptKind == 0);

    OrderedRaycastReferenceProvider arbiterLockedReference;
    arbiterLockedReference.validCount = 2400;
    arbiterLockedReference.sourceValidCount = 48000;
    arbiterLockedReference.overlap = 0.90;
    ArbiterPriorHypothesisMotionPriorEstimator arbiterLockedPrior;
    StaticCoarseAligner arbiterLockedCoarse;
    arbiterLockedCoarse.poseX = 0.0F;
    arbiterLockedCoarse.confidence = 0.95;
    HighestConfidencePoseInitializer arbiterLockedInitializer;
    ArbiterPriorHypothesisFineAligner arbiterLockedFineAligner;
    InMemoryFrameHistory arbiterLockedHistory;
    HistoryStateCommitStage arbiterLockedCommit(arbiterLockedHistory);
    NullTrackingMetricsSink arbiterLockedMetrics;
    NullResultPublisher arbiterLockedPublisher;
    OptimizationScheduler arbiterLockedScheduler;
    BasicTrackingPipelineOptions arbiterLockedOptions;
    arbiterLockedOptions.preferTsdfRaycastReference = true;
    arbiterLockedOptions.enablePrimaryCoarseArbiter = true;
    BasicTrackingPipeline arbiterLockedPipeline(
        acceptingPreprocess,
        acceptingQuality,
        arbiterLockedReference,
        arbiterLockedCoarse,
        arbiterLockedPrior,
        arbiterLockedInitializer,
        arbiterLockedFineAligner,
        acceptingValidator,
        acceptingReloc,
        arbiterLockedCommit,
        arbiterLockedMetrics,
        arbiterLockedPublisher,
        arbiterLockedScheduler,
        nullptr,
        arbiterLockedOptions);
    arbiterLockedReference.orderedFrame = pipelineInput.frame;
    auto arbiterLockedFirst =
        arbiterLockedPipeline.process(pipelineInput);
    assert(arbiterLockedFirst);
    assert(arbiterLockedCoarse.requests.size() == 1);
    arbiterLockedCoarse.requests.clear();
    arbiterLockedFineAligner.requests.clear();

    SurfaceFrameDescriptor arbiterLockedNextDescriptor;
    arbiterLockedNextDescriptor.frameId =
        pipelineInput.frame->frameId() + 1;
    arbiterLockedNextDescriptor.timestampNs =
        pipelineInput.frame->timestampNs() + 1000000;
    arbiterLockedNextDescriptor.extent = pipelineInput.frame->extent();
    arbiterLockedNextDescriptor.camera = pipelineInput.frame->camera();
    arbiterLockedNextDescriptor.residency = FrameResidency::HostOnly;
    arbiterLockedNextDescriptor.source.kind = SurfaceSourceKind::Synthetic;
    SurfaceFrame arbiterLockedNextFrame(arbiterLockedNextDescriptor);
    TrackingPipelineInput arbiterLockedNextInput;
    arbiterLockedNextInput.frame = &arbiterLockedNextFrame;
    arbiterLockedNextInput.context = context;
    arbiterLockedReference.orderedFrame = &arbiterLockedNextFrame;
    auto arbiterLockedSecond =
        arbiterLockedPipeline.process(arbiterLockedNextInput);
    assert(arbiterLockedSecond);
    assert(arbiterLockedSecond.value.decision.type ==
           TrackingDecisionType::Accepted);
    assert(arbiterLockedCoarse.requests.empty());
    assert(arbiterLockedFineAligner.requests.size() == 1);
    assert(arbiterLockedFineAligner.requests.back().priorSource ==
           MotionPriorSource::ConstantVelocity);
    assert(std::abs(arbiterLockedSecond.value.decision.pose(0, 3) -
                    0.5F) < 0.001F);
    assert(arbiterLockedMetrics.frameSummaries()[1]
               .primaryCoarseArbiterBypassed);
    assert(!arbiterLockedMetrics.frameSummaries()[1].coarseAttempted);
    assert(!arbiterLockedMetrics.frameSummaries()[1].coarseUsed);
    assert(arbiterLockedMetrics.frameSummaries()[1].priorSource ==
           MotionPriorSource::ConstantVelocity);
    assert(arbiterLockedMetrics.frameSummaries()[1].finalAttemptKind == 0);
    assert(arbiterLockedPipeline.runtimeSummary()
               .primaryCoarseArbiterPriorHypothesisSuppressedCount == 1);

    SourceEchoReferenceProvider particleFailureReference;
    ParticleAndCvMotionPriorEstimator particleFailurePrior;
    HighestConfidencePoseInitializer particleFailureInitializer;
    ParticleLegacyIcpFailureCvSuccessFineAligner particleFailureAligner;
    InMemoryFrameHistory particleFailureHistory;
    HistoryStateCommitStage particleFailureCommit(particleFailureHistory);
    NullTrackingMetricsSink particleFailureMetrics;
    NullResultPublisher particleFailurePublisher;
    OptimizationScheduler particleFailureScheduler;
    BasicTrackingPipelineOptions particleFailureOptions;
    particleFailureOptions.preferTsdfRaycastReference = true;
    BasicTrackingPipeline particleFailurePipeline(
        acceptingPreprocess,
        acceptingQuality,
        particleFailureReference,
        nullCoarseAligner,
        particleFailurePrior,
        particleFailureInitializer,
        particleFailureAligner,
        acceptingValidator,
        acceptingReloc,
        particleFailureCommit,
        particleFailureMetrics,
        particleFailurePublisher,
        particleFailureScheduler,
        nullptr,
        particleFailureOptions);
    auto particleFailureFirst = particleFailurePipeline.process(pipelineInput);
    assert(particleFailureFirst);
    auto particleFailureSecond = particleFailurePipeline.process(pipelineInput);
    assert(!particleFailureSecond ||
           particleFailureSecond.value.decision.type !=
               TrackingDecisionType::Accepted);
    assert(particleFailureAligner.requests.size() == 2);
    assert(particleFailureAligner.requests.back().referenceSource ==
           ReferenceSource::TsdfRaycast);
    assert(particleFailureAligner.requests.back().priorSource ==
           MotionPriorSource::ParticleFallback);

    SourceEchoReferenceProvider anchorTsdfContextReference;
    AcceptingMotionPriorEstimator anchorTsdfContextPrior;
    AcceptingFineAligner anchorTsdfContextAligner;
    InMemoryFrameHistory anchorTsdfContextHistory;
    HistoryStateCommitStage anchorTsdfContextCommit(anchorTsdfContextHistory);
    NullTrackingMetricsSink anchorTsdfContextMetrics;
    NullResultPublisher anchorTsdfContextPublisher;
    OptimizationScheduler anchorTsdfContextScheduler;
    ScriptedIntegrationSurfaceMap anchorTsdfContextMap;
    anchorTsdfContextMap.integrationResults = {true, false, true};
    BasicTrackingPipelineOptions anchorTsdfContextOptions;
    anchorTsdfContextOptions.preferTsdfRaycastReference = true;
    BasicTrackingPipeline anchorTsdfContextPipeline(
        acceptingPreprocess,
        acceptingQuality,
        anchorTsdfContextReference,
        nullCoarseAligner,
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
    NullReLOCAdapter retainedReloc;
    InMemoryFrameHistory retainedHistory;
    HistoryStateCommitStage retainedCommit(retainedHistory);
    NullTrackingMetricsSink retainedMetrics;
    NullResultPublisher retainedPublisher;
    OptimizationScheduler retainedScheduler;
    BasicTrackingPipeline retainedPipeline(retainedPreprocess,
                                           retainedQuality,
                                           retainedReference,
                                           nullCoarseAligner,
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
    NullTrackingMetricsSink retryMetrics;
    NullResultPublisher retryPublisher;
    OptimizationScheduler retryScheduler;
    BasicTrackingPipelineOptions retryPipelineOptions;
    retryPipelineOptions.retryRecoverableWithTsdfRaycastReference = true;
    BasicTrackingPipeline retryPipeline(acceptingPreprocess,
                                        acceptingQuality,
                                        retryReference,
                                        nullCoarseAligner,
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
    NullTrackingMetricsSink orderedRetryMetrics;
    NullResultPublisher orderedRetryPublisher;
    OptimizationScheduler orderedRetryScheduler;
    BasicTrackingPipelineOptions orderedRetryOptions;
    orderedRetryOptions.retryRecoverableWithTsdfRaycastReference = true;
    orderedRetryOptions.retryParticlePriorBeforeReferenceRescue = true;
    BasicTrackingPipeline orderedRetryPipeline(acceptingPreprocess,
                                               acceptingQuality,
                                               orderedRetryReference,
                                               nullCoarseAligner,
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
    NullTrackingMetricsSink raycastParticleRetryMetrics;
    NullResultPublisher raycastParticleRetryPublisher;
    OptimizationScheduler raycastParticleRetryScheduler;
    BasicTrackingPipelineOptions raycastParticleRetryOptions;
    raycastParticleRetryOptions.preferTsdfRaycastReference = true;
    raycastParticleRetryOptions.retryRecoverableWithTsdfRaycastReference = true;
    raycastParticleRetryOptions.retryParticlePriorBeforeReferenceRescue = true;
    BasicTrackingPipeline raycastParticleRetryPipeline(
        acceptingPreprocess,
        acceptingQuality,
        raycastParticleRetryReference,
        nullCoarseAligner,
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
                                  request.suppressLegacyIcpReferenceAlignment;
                       }));
    assert(raycastParticleRetryPipeline.runtimeSummary()
               .particlePriorRetryLegacyIcpSuppressedCount > 0);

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
    NullReLOCAdapter nativeRetryReloc;
    InMemoryFrameHistory nativeRetryHistory;
    HistoryStateCommitStage nativeRetryCommit(nativeRetryHistory);
    NullTrackingMetricsSink nativeRetryMetrics;
    NullResultPublisher nativeRetryPublisher;
    OptimizationScheduler nativeRetryScheduler;
    BasicTrackingPipelineOptions nativeRetryOptions;
    nativeRetryOptions.preferTsdfRaycastReference = true;
    nativeRetryOptions.retryRecoverableWithTsdfRaycastReference = true;
    nativeRetryOptions.retryRecoverableWithParticlePrior = false;
    BasicTrackingPipeline nativeRetryPipeline(
        acceptingPreprocess,
        acceptingQuality,
        nativeRetryReference,
        nullCoarseAligner,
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
    assert(nativeRetryHistory.size() == 2);

    BasicTrackingPipelineOptions recoveryBranchOptions;
    recoveryBranchOptions.preferTsdfRaycastReference = true;
    recoveryBranchOptions.retryRecoverableWithParticlePrior = true;
    recoveryBranchOptions.retryParticlePriorBeforeReferenceRescue = true;

    TestOrderedSurfaceFrame branchFrame0;
    TestOrderedSurfaceFrame branchFrame1;
    TestOrderedSurfaceFrame branchFrame2;
    TestOrderedSurfaceFrame branchFrame3;
    TestOrderedSurfaceFrame branchFrame4;
    TestOrderedSurfaceFrame branchFrame5;
    TestOrderedSurfaceFrame branchFrame6;
    TestOrderedSurfaceFrame branchFrame7;
    buildShiftedLkSurfaceFrame(branchFrame0,
                               1000,
                               16,
                               16,
                               0,
                               Eigen::Vector3f::Zero());
    buildShiftedLkSurfaceFrame(branchFrame1,
                               1001,
                               16,
                               16,
                               0,
                               Eigen::Vector3f::Zero());
    buildShiftedLkSurfaceFrame(branchFrame2,
                               1002,
                               16,
                               16,
                               0,
                               Eigen::Vector3f::Zero());
    buildShiftedLkSurfaceFrame(branchFrame3,
                               1003,
                               16,
                               16,
                               0,
                               Eigen::Vector3f::Zero());
    buildShiftedLkSurfaceFrame(branchFrame4,
                               1004,
                               16,
                               16,
                               0,
                               Eigen::Vector3f::Zero());
    buildShiftedLkSurfaceFrame(branchFrame5,
                               1005,
                               16,
                               16,
                               0,
                               Eigen::Vector3f::Zero());
    buildShiftedLkSurfaceFrame(branchFrame6,
                               1006,
                               16,
                               16,
                               0,
                               Eigen::Vector3f::Zero());
    buildShiftedLkSurfaceFrame(branchFrame7,
                               1007,
                               16,
                               16,
                               0,
                               Eigen::Vector3f::Zero());

    SourceEchoReferenceProvider promotedBranchReference;
    AcceptingMotionPriorEstimator promotedBranchPrior;
    RecoveryBranchLifecycleFineAligner promotedBranchAligner;
    promotedBranchAligner.provisionalFrameId = branchFrame1.frame.frameId();
    RecoveryBranchLifecyclePoseValidator promotedBranchValidator;
    promotedBranchValidator.provisionalFrameId = branchFrame1.frame.frameId();
    InMemoryFrameHistory promotedBranchHistory;
    HistoryStateCommitStage promotedBranchCommit(promotedBranchHistory);
    NullTrackingMetricsSink promotedBranchMetrics;
    NullResultPublisher promotedBranchPublisher;
    OptimizationScheduler promotedBranchScheduler;
    BasicTrackingPipeline promotedBranchPipeline(
        acceptingPreprocess,
        acceptingQuality,
        promotedBranchReference,
        nullCoarseAligner,
        promotedBranchPrior,
        raycastParticleRetryInitializer,
        promotedBranchAligner,
        promotedBranchValidator,
        acceptingReloc,
        promotedBranchCommit,
        promotedBranchMetrics,
        promotedBranchPublisher,
        promotedBranchScheduler,
        nullptr,
        recoveryBranchOptions);
    TrackingPipelineInput branchInput;
    branchInput.context = context;
    branchInput.frame = &branchFrame0.frame;
    auto promotedBranch0 = promotedBranchPipeline.process(branchInput);
    assert(promotedBranch0);
    assert(promotedBranch0.value.decision.type == TrackingDecisionType::Accepted);
    assert(promotedBranchPrior.acceptedFrameIds.size() == 1);
    assert(promotedBranchPrior.acceptedFrameIds.back() ==
           branchFrame0.frame.frameId());
    branchInput.frame = &branchFrame1.frame;
    auto promotedBranch1 = promotedBranchPipeline.process(branchInput);
    assert(promotedBranch1);
    assert(promotedBranch1.value.decision.type == TrackingDecisionType::Accepted);
    assert(promotedBranchMetrics.frameSummaries().back().finalAttemptKind == 2);
    assert(promotedBranchPrior.acceptedFrameIds.size() == 1);
    branchInput.frame = &branchFrame2.frame;
    auto promotedBranch2 = promotedBranchPipeline.process(branchInput);
    assert(promotedBranch2);
    assert(promotedBranch2.value.decision.type == TrackingDecisionType::Accepted);
    assert(promotedBranchMetrics.frameSummaries().back().finalAttemptKind == 5);
    assert(promotedBranchPipeline.runtimeSummary()
               .pendingRecoveryConfirmationPrioritizedCount > 0);
    assert(promotedBranchPipeline.runtimeSummary()
               .pendingRecoveryConfirmationShortCircuitCount > 0);
    assert(promotedBranchPipeline.runtimeSummary()
               .pendingRecoveryConfirmationFallbackToPrimaryCount == 0);
    assert(promotedBranchPrior.acceptedFrameIds.size() == 3);
    assert(promotedBranchPrior.acceptedFrameIds[1] ==
           branchFrame1.frame.frameId());
    assert(promotedBranchPrior.acceptedFrameIds[2] ==
           branchFrame2.frame.frameId());
    assert(std::any_of(promotedBranchReference.requests.begin(),
                       promotedBranchReference.requests.end(),
                       [&](const ReferenceRequest& request) {
                           return request.frameId == branchFrame2.frame.frameId() &&
                                  request.lastAcceptedFrameId ==
                                      branchFrame1.frame.frameId();
                       }));
    branchInput.frame = &branchFrame3.frame;
    auto promotedBranch3 = promotedBranchPipeline.process(branchInput);
    assert(promotedBranch3);
    assert(promotedBranch3.value.decision.type == TrackingDecisionType::Accepted);
    assert(std::any_of(promotedBranchReference.requests.begin(),
                       promotedBranchReference.requests.end(),
                       [&](const ReferenceRequest& request) {
                           return request.frameId == branchFrame3.frame.frameId() &&
                                  request.lastAcceptedFrameId ==
                                      branchFrame2.frame.frameId();
                       }));
    assert(promotedBranchHistory.size() == 4);

    SourceEchoReferenceProvider rejectedBranchReference;
    AcceptingMotionPriorEstimator rejectedBranchPrior;
    RecoveryBranchLifecycleFineAligner rejectedBranchAligner;
    rejectedBranchAligner.provisionalFrameId = branchFrame1.frame.frameId();
    RecoveryBranchLifecyclePoseValidator rejectedBranchValidator;
    rejectedBranchValidator.provisionalFrameId = branchFrame1.frame.frameId();
    rejectedBranchValidator.rejectProvisionalConfirmation = true;
    InMemoryFrameHistory rejectedBranchHistory;
    HistoryStateCommitStage rejectedBranchCommit(rejectedBranchHistory);
    NullTrackingMetricsSink rejectedBranchMetrics;
    NullResultPublisher rejectedBranchPublisher;
    OptimizationScheduler rejectedBranchScheduler;
    BasicTrackingPipeline rejectedBranchPipeline(
        acceptingPreprocess,
        acceptingQuality,
        rejectedBranchReference,
        nullCoarseAligner,
        rejectedBranchPrior,
        raycastParticleRetryInitializer,
        rejectedBranchAligner,
        rejectedBranchValidator,
        acceptingReloc,
        rejectedBranchCommit,
        rejectedBranchMetrics,
        rejectedBranchPublisher,
        rejectedBranchScheduler,
        nullptr,
        recoveryBranchOptions);
    branchInput.frame = &branchFrame0.frame;
    auto rejectedBranch0 = rejectedBranchPipeline.process(branchInput);
    assert(rejectedBranch0);
    branchInput.frame = &branchFrame1.frame;
    auto rejectedBranch1 = rejectedBranchPipeline.process(branchInput);
    assert(rejectedBranch1);
    assert(rejectedBranchMetrics.frameSummaries().back().finalAttemptKind == 2);
    assert(rejectedBranchPrior.acceptedFrameIds.size() == 1);
    branchInput.frame = &branchFrame2.frame;
    auto rejectedBranch2 = rejectedBranchPipeline.process(branchInput);
    assert(rejectedBranch2);
    assert(rejectedBranch2.value.decision.type == TrackingDecisionType::Accepted);
    assert(rejectedBranchMetrics.frameSummaries().back().finalAttemptKind == 0);
    assert(rejectedBranchPipeline.runtimeSummary()
               .pendingRecoveryConfirmationPrioritizedCount > 0);
    assert(rejectedBranchPipeline.runtimeSummary()
               .pendingRecoveryConfirmationFallbackToPrimaryCount > 0);
    assert(rejectedBranchPrior.acceptedFrameIds.size() == 2);
    assert(rejectedBranchPrior.acceptedFrameIds.back() ==
           branchFrame2.frame.frameId());
    branchInput.frame = &branchFrame3.frame;
    auto rejectedBranch3 = rejectedBranchPipeline.process(branchInput);
    assert(rejectedBranch3);
    assert(rejectedBranch3.value.decision.type == TrackingDecisionType::Accepted);
    assert(rejectedBranchHistory.size() == 4);
    assert(std::any_of(rejectedBranchReference.requests.begin(),
                       rejectedBranchReference.requests.end(),
                       [&](const ReferenceRequest& request) {
                           return request.frameId == branchFrame3.frame.frameId() &&
                                  request.lastAcceptedFrameId ==
                                       branchFrame2.frame.frameId();
                       }));

    SourceEchoReferenceProvider lostLightweightReference;
    AcceptingMotionPriorEstimator lostLightweightPrior;
    RecoveryBranchLifecycleFineAligner lostLightweightAligner;
    FirstFrameAcceptingThenRecoverableRejectingPoseValidator
        lostLightweightValidator;
    InMemoryFrameHistory lostLightweightHistory;
    HistoryStateCommitStage lostLightweightCommit(lostLightweightHistory);
    NullTrackingMetricsSink lostLightweightMetrics;
    NullResultPublisher lostLightweightPublisher;
    OptimizationScheduler lostLightweightScheduler;
    BasicTrackingPipelineOptions lostLightweightOptions = recoveryBranchOptions;
    lostLightweightOptions.enableLostRecoveryLightweightReacquisition = true;
    lostLightweightOptions.lostRecoveryLightweightReacquisitionStride = 3;
    lostLightweightOptions.lostRecoveryLightweightReacquisitionMinSuppressedFrames = 0;
    BasicTrackingPipeline lostLightweightPipeline(
        acceptingPreprocess,
        acceptingQuality,
        lostLightweightReference,
        nullCoarseAligner,
        lostLightweightPrior,
        raycastParticleRetryInitializer,
        lostLightweightAligner,
        lostLightweightValidator,
        acceptingReloc,
        lostLightweightCommit,
        lostLightweightMetrics,
        lostLightweightPublisher,
        lostLightweightScheduler,
        nullptr,
        lostLightweightOptions);
    branchInput.frame = &branchFrame0.frame;
    auto lostLightweight0 = lostLightweightPipeline.process(branchInput);
    assert(lostLightweight0);
    assert(lostLightweight0.value.decision.type == TrackingDecisionType::Accepted);
    branchInput.frame = &branchFrame1.frame;
    auto lostLightweight1 = lostLightweightPipeline.process(branchInput);
    assert(lostLightweight1);
    assert(lostLightweight1.value.decision.type ==
           TrackingDecisionType::RejectedRecoverable);
    branchInput.frame = &branchFrame2.frame;
    auto lostLightweight2 = lostLightweightPipeline.process(branchInput);
    assert(lostLightweight2);
    assert(lostLightweight2.value.decision.type ==
           TrackingDecisionType::RejectedRecoverable);
    branchInput.frame = &branchFrame3.frame;
    auto lostLightweight3 = lostLightweightPipeline.process(branchInput);
    assert(lostLightweight3);
    assert(lostLightweight3.value.decision.type ==
           TrackingDecisionType::RejectedRecoverable);
    branchInput.frame = &branchFrame4.frame;
    auto lostLightweight4 = lostLightweightPipeline.process(branchInput);
    assert(lostLightweight4);
    assert(lostLightweight4.value.decision.type ==
           TrackingDecisionType::RejectedRecoverable);
    const auto priorCallsBeforeSkip =
        lostLightweightPrior.forceParticleRequests.size();
    const auto referenceCallsBeforeSkip =
        lostLightweightReference.requests.size();
    const auto fineCallsBeforeSkip = lostLightweightAligner.requests.size();
    branchInput.frame = &branchFrame5.frame;
    auto lostLightweight5 = lostLightweightPipeline.process(branchInput);
    assert(lostLightweight5);
    assert(lostLightweight5.value.decision.type ==
           TrackingDecisionType::RejectedRecoverable);
    assert(lostLightweightPipeline.runtimeSummary()
               .lostRecoveryLightweightSkippedCount == 1);
    assert(lostLightweightPipeline.runtimeSummary()
               .lostRecoveryLightweightReacquisitionAllowedCount == 1);
    assert(lostLightweightPrior.forceParticleRequests.size() ==
           priorCallsBeforeSkip);
    assert(lostLightweightReference.requests.size() ==
           referenceCallsBeforeSkip);
    assert(lostLightweightAligner.requests.size() == fineCallsBeforeSkip);
    assert(lostLightweightMetrics.frameSummaries().back().priorSource ==
           MotionPriorSource::None);
    assert(lostLightweightMetrics.frameSummaries().back().referenceSource ==
           ReferenceSource::None);
    assert(lostLightweightMetrics.frameSummaries().back().decisionReason ==
           TrackingRiskReason::ReferenceInsufficient);
    assert(lostLightweightHistory.size() == 1);
    branchInput.frame = &branchFrame6.frame;
    auto lostLightweight6 = lostLightweightPipeline.process(branchInput);
    assert(lostLightweight6);
    assert(lostLightweight6.value.decision.type ==
           TrackingDecisionType::RejectedRecoverable);
    branchInput.frame = &branchFrame7.frame;
    auto lostLightweight7 = lostLightweightPipeline.process(branchInput);
    assert(lostLightweight7);
    assert(lostLightweight7.value.decision.type ==
           TrackingDecisionType::RejectedRecoverable);
    assert(!lostLightweightAligner.requests.empty());
    assert(std::any_of(lostLightweightAligner.requests.begin(),
                       lostLightweightAligner.requests.end(),
                       [](const AlignmentRequest& request) {
                           return request.suppressLegacyIcpReferenceAlignment;
                       }));
    assert(lostLightweightPipeline.runtimeSummary()
               .lostRecoveryLightweightLegacyIcpSuppressedCount > 0);
    assert(std::any_of(lostLightweightAligner.requests.begin(),
                       lostLightweightAligner.requests.end(),
                       [&](const AlignmentRequest& request) {
                           return request.frameId >=
                                      branchFrame7.frame.frameId() &&
                                  !request.suppressLegacyIcpReferenceAlignment;
                       }));

    SourceEchoReferenceProvider continuityReference;
    ConstantVelocityMotionPriorEstimator continuityPrior;
    ContinuityAwareFineAligner continuityAligner;
    continuityAligner.divergentFrameId = 906;
    continuityAligner.fitDominantFrameId = 907;
    AcceptingPoseValidator continuityValidator;
    InMemoryFrameHistory continuityHistory;
    HistoryStateCommitStage continuityCommit(continuityHistory);
    NullTrackingMetricsSink continuityMetrics;
    NullResultPublisher continuityPublisher;
    OptimizationScheduler continuityScheduler;
    BasicTrackingPipelineOptions continuityOptions;
    continuityOptions.retryRecoverableWithTsdfRaycastReference = true;
    continuityOptions.arbitrateAcceptedUngroundedReference = true;
    BasicTrackingPipeline continuityPipeline(acceptingPreprocess,
                                             acceptingQuality,
                                             continuityReference,
                                             nullCoarseAligner,
                                             continuityPrior,
                                             acceptingInitializer,
                                             continuityAligner,
                                             continuityValidator,
                                             acceptingReloc,
                                             continuityCommit,
                                             continuityMetrics,
                                             continuityPublisher,
                                             continuityScheduler,
                                             nullptr,
                                             continuityOptions);
    TestOrderedSurfaceFrame continuityFrame0;
    TestOrderedSurfaceFrame continuityFrame1;
    TestOrderedSurfaceFrame continuityFrame2;
    buildShiftedLkSurfaceFrame(continuityFrame0,
                               905,
                               16,
                               16,
                               0,
                               Eigen::Vector3f::Zero());
    buildShiftedLkSurfaceFrame(continuityFrame1,
                               906,
                               16,
                               16,
                               0,
                               Eigen::Vector3f::Zero());
    buildShiftedLkSurfaceFrame(continuityFrame2,
                               907,
                               16,
                               16,
                               0,
                               Eigen::Vector3f::Zero());
    TrackingPipelineInput continuityInput;
    continuityInput.context = context;
    continuityInput.frame = &continuityFrame0.frame;
    auto continuityFirst = continuityPipeline.process(continuityInput);
    assert(continuityFirst);
    assert(continuityHistory.size() == 1);
    continuityInput.frame = &continuityFrame1.frame;
    auto continuitySecond = continuityPipeline.process(continuityInput);
    assert(continuitySecond);
    assert(continuitySecond.value.decision.type == TrackingDecisionType::Accepted);
    assert(std::abs(continuitySecond.value.decision.pose(0, 3) - 1.0F) < 0.001F);
    assert(continuityMetrics.frameSummaries().back().referenceSource ==
           ReferenceSource::TsdfRaycast);
    assert(continuityMetrics.frameSummaries().back().tsdfRetryAttempted);
    assert(continuityMetrics.frameSummaries().back().tsdfRetryAccepted);
    assert(continuityMetrics.frameSummaries().back().finalAttemptKind == 1);
    continuityInput.frame = &continuityFrame2.frame;
    auto continuityThird = continuityPipeline.process(continuityInput);
    assert(continuityThird);
    assert(continuityThird.value.decision.type == TrackingDecisionType::Accepted);
    assert(std::abs(continuityThird.value.decision.pose(0, 3) - 30.0F) < 0.001F);
    assert(continuityMetrics.frameSummaries().back().referenceSource ==
           ReferenceSource::TsdfRaycast);
    assert(continuityMetrics.frameSummaries().back().tsdfRetryAttempted);
    assert(continuityMetrics.frameSummaries().back().tsdfRetryAccepted);

    SourceEchoReferenceProvider relocPoseReference;
    AcceptingMotionPriorEstimator relocPosePrior;
    AcceptingFineAligner relocPoseAligner;
    RecoverableRejectingPoseValidator relocPoseValidator;
    PoseReturningReLOCAdapter relocPoseAdapter;
    assert(relocPoseAdapter.available());
    CountingSurfaceMap relocPoseSurfaceMap;
    InMemoryFrameHistory relocPoseHistory;
    HistoryStateCommitStage relocPoseCommit(relocPoseHistory);
    NullTrackingMetricsSink relocPoseMetrics;
    NullResultPublisher relocPosePublisher;
    OptimizationScheduler relocPoseScheduler;
    BasicTrackingPipelineOptions relocPoseOptions;
    relocPoseOptions.boundFeatureRelocToLostRecoveryEpisode = false;
    BasicTrackingPipeline relocPosePipeline(acceptingPreprocess,
                                            acceptingQuality,
                                            relocPoseReference,
                                            nullCoarseAligner,
                                            relocPosePrior,
                                            acceptingInitializer,
                                            relocPoseAligner,
                                            relocPoseValidator,
                                            relocPoseAdapter,
                                            relocPoseCommit,
                                            relocPoseMetrics,
                                            relocPosePublisher,
                                            relocPoseScheduler,
                                            &relocPoseSurfaceMap,
                                            relocPoseOptions);
    auto relocPoseResult = relocPosePipeline.process(pipelineInput);
    assert(relocPoseResult);
    assert(relocPoseResult.value.decision.type == TrackingDecisionType::Accepted);
    assert(std::abs(relocPoseResult.value.decision.pose(0, 3) - 9.0F) < 0.001F);
    assert(relocPoseHistory.size() == 1);
    assert(std::abs(relocPoseHistory.records().front().pose(0, 3) - 9.0F) <
           0.001F);
    assert(relocPoseAdapter.requests.size() == 1);
    assert(relocPoseAdapter.requests.front().frame == pipelineInput.frame);
    assert(relocPoseAdapter.requests.front().surfaceMap ==
           &relocPoseSurfaceMap);
    assert(relocPoseAdapter.requests.front().triggerReason ==
           TrackingRiskReason::HighResidual);
    assert(relocPoseAdapter.requests.front().rejectedPoseValid);
    assert(relocPoseMetrics.frameSummaryCount() == 1);
    assert(relocPoseMetrics.frameSummaries().front().preRelocDecisionType ==
           TrackingDecisionType::RejectedRecoverable);
    assert(relocPoseMetrics.frameSummaries().front().priorSource ==
           MotionPriorSource::Reloc);
    assert(std::abs(relocPoseMetrics.frameSummaries().front().residual - 0.02) <
           0.001);
    assert(relocPoseMetrics.frameSummaries().front().correspondenceCount ==
           2400);

    SourceEchoReferenceProvider deferredRelocReference;
    AcceptingMotionPriorEstimator deferredRelocPrior;
    AcceptingFineAligner deferredRelocAligner;
    RecoverableRejectingPoseValidator deferredRelocValidator;
    PoseReturningReLOCAdapter deferredRelocAdapter;
    CountingSurfaceMap deferredRelocSurfaceMap;
    InMemoryFrameHistory deferredRelocHistory;
    HistoryStateCommitStage deferredRelocCommit(deferredRelocHistory);
    NullTrackingMetricsSink deferredRelocMetrics;
    NullResultPublisher deferredRelocPublisher;
    OptimizationScheduler deferredRelocScheduler;
    BasicTrackingPipeline deferredRelocPipeline(acceptingPreprocess,
                                                acceptingQuality,
                                                deferredRelocReference,
                                                nullCoarseAligner,
                                                deferredRelocPrior,
                                                acceptingInitializer,
                                                deferredRelocAligner,
                                                deferredRelocValidator,
                                                deferredRelocAdapter,
                                                deferredRelocCommit,
                                                deferredRelocMetrics,
                                                deferredRelocPublisher,
                                                deferredRelocScheduler,
                                                &deferredRelocSurfaceMap);
    auto deferredRelocResult = deferredRelocPipeline.process(pipelineInput);
    assert(deferredRelocResult);
    assert(deferredRelocResult.value.decision.type ==
           TrackingDecisionType::RejectedRecoverable);
    assert(deferredRelocAdapter.requests.empty());
    assert(deferredRelocPipeline.runtimeSummary()
               .featureRelocAttemptDeferredCount == 1);
    assert(deferredRelocPipeline.runtimeSummary()
               .featureRelocAttemptAllowedCount == 0);

    AcceptingFrameQualityEvaluator legacyIcpRelocQuality;
    legacyIcpRelocQuality.validPointCount = 20000U;
    legacyIcpRelocQuality.totalPointCount = 20000U;
    SourceEchoReferenceProvider legacyIcpRelocReference;
    AcceptingMotionPriorEstimator legacyIcpRelocPrior;
    LegacyIcpFailureFineAligner legacyIcpRelocAligner;
    AcceptingPoseValidator legacyIcpRelocValidator;
    PoseReturningReLOCAdapter legacyIcpRelocAdapter;
    InMemoryFrameHistory legacyIcpRelocHistory;
    HistoryStateCommitStage legacyIcpRelocCommit(legacyIcpRelocHistory);
    NullTrackingMetricsSink legacyIcpRelocMetrics;
    NullResultPublisher legacyIcpRelocPublisher;
    OptimizationScheduler legacyIcpRelocScheduler;
    BasicTrackingPipelineOptions legacyIcpRelocOptions;
    legacyIcpRelocOptions.diagnoseLegacyIcpReferenceForRelocTrigger = true;
    legacyIcpRelocOptions.triggerRelocOnSustainedLegacyIcpFailure = true;
    legacyIcpRelocOptions.legacyIcpFailureRelocThreshold = 1;
    legacyIcpRelocOptions.legacyIcpFailureRelocMinValidPoints = 10000U;
    BasicTrackingPipeline legacyIcpRelocPipeline(acceptingPreprocess,
                                                 legacyIcpRelocQuality,
                                                 legacyIcpRelocReference,
                                                 nullCoarseAligner,
                                                 legacyIcpRelocPrior,
                                                 acceptingInitializer,
                                                 legacyIcpRelocAligner,
                                                 legacyIcpRelocValidator,
                                                 legacyIcpRelocAdapter,
                                                 legacyIcpRelocCommit,
                                                 legacyIcpRelocMetrics,
                                                 legacyIcpRelocPublisher,
                                                 legacyIcpRelocScheduler,
                                                 nullptr,
                                                 legacyIcpRelocOptions);
    auto legacyIcpRelocFirst = legacyIcpRelocPipeline.process(pipelineInput);
    assert(legacyIcpRelocFirst);
    assert(legacyIcpRelocFirst.value.decision.type ==
           TrackingDecisionType::Accepted);
    assert(legacyIcpRelocAdapter.requests.empty());
    assert(legacyIcpRelocAligner.requests.size() == 1);
    assert(legacyIcpRelocAligner.requests.front()
               .diagnoseLegacyIcpReferenceAlignment);
    assert(legacyIcpRelocMetrics.frameSummaries().back()
               .legacyIcpRelocEligible);
    assert(legacyIcpRelocMetrics.frameSummaries().back()
               .legacyIcpFailureCount == 1);
    assert(!legacyIcpRelocMetrics.frameSummaries().back()
                .legacyIcpRelocTriggered);
    auto legacyIcpRelocSecond = legacyIcpRelocPipeline.process(pipelineInput);
    assert(legacyIcpRelocSecond);
    assert(legacyIcpRelocSecond.value.decision.type ==
           TrackingDecisionType::Accepted);
    assert(std::abs(legacyIcpRelocSecond.value.decision.pose(0, 3) - 9.0F) <
           0.001F);
    assert(legacyIcpRelocAdapter.requests.size() == 1);
    assert(legacyIcpRelocAdapter.requests.front()
               .triggeredBySustainedLegacyIcpFailure);
    assert(legacyIcpRelocAdapter.requests.front().triggerReason ==
           TrackingRiskReason::LegacyFailure);
    assert(legacyIcpRelocAdapter.requests.front().legacyIcpFailureCount == 2);
    assert(legacyIcpRelocAdapter.requests.front().legacyIcpRetVal == 7);
    assert(legacyIcpRelocAdapter.requests.front().legacyIcpFixedValidCount ==
           12000);
    assert(legacyIcpRelocMetrics.frameSummaries().back()
               .legacyIcpRelocTriggered);
    assert(legacyIcpRelocMetrics.frameSummaries().back().relocAttempted);
    assert(legacyIcpRelocMetrics.frameSummaries().back().relocAccepted);
    assert(legacyIcpRelocMetrics.frameSummaries().back().relocFailureStage ==
           ReLOCFailureStage::Accepted);
    assert(legacyIcpRelocMetrics.frameSummaries().back().relocCandidateCount ==
           1);
    assert(legacyIcpRelocMetrics.frameSummaries().back().relocMapMeshVertexCount ==
           1000);
    assert(legacyIcpRelocMetrics.frameSummaries().back().relocFrameMeshFaceCount ==
           240);
    assert(std::abs(legacyIcpRelocMetrics.frameSummaries().back()
                        .relocReferenceOverlap -
                    0.75) < 0.001);
    assert(std::abs(legacyIcpRelocMetrics.frameSummaries().back()
                        .relocCoarseResidual -
                    0.05) < 0.001);
    assert(legacyIcpRelocMetrics.frameSummaries().back().relocFineCandidateValid);
    assert(legacyIcpRelocMetrics.frameSummaries().back().relocFineRetVal == 0);
    assert(legacyIcpRelocMetrics.frameSummaries().back().preRelocDecisionType ==
           TrackingDecisionType::Accepted);
    assert(legacyIcpRelocMetrics.frameSummaries().back().priorSource ==
           MotionPriorSource::Reloc);

    LegacyIcpFailureFineAligner nullLegacyIcpRelocAligner;
    NullReLOCAdapter nullLegacyIcpRelocAdapter;
    InMemoryFrameHistory nullLegacyIcpRelocHistory;
    HistoryStateCommitStage nullLegacyIcpRelocCommit(nullLegacyIcpRelocHistory);
    NullTrackingMetricsSink nullLegacyIcpRelocMetrics;
    NullResultPublisher nullLegacyIcpRelocPublisher;
    OptimizationScheduler nullLegacyIcpRelocScheduler;
    BasicTrackingPipeline nullLegacyIcpRelocPipeline(
        acceptingPreprocess,
        legacyIcpRelocQuality,
        legacyIcpRelocReference,
        nullCoarseAligner,
        legacyIcpRelocPrior,
        acceptingInitializer,
        nullLegacyIcpRelocAligner,
        legacyIcpRelocValidator,
        nullLegacyIcpRelocAdapter,
        nullLegacyIcpRelocCommit,
        nullLegacyIcpRelocMetrics,
        nullLegacyIcpRelocPublisher,
        nullLegacyIcpRelocScheduler,
        nullptr,
        legacyIcpRelocOptions);
    auto nullLegacyIcpRelocFirst =
        nullLegacyIcpRelocPipeline.process(pipelineInput);
    assert(nullLegacyIcpRelocFirst);
    auto nullLegacyIcpRelocSecond =
        nullLegacyIcpRelocPipeline.process(pipelineInput);
    assert(nullLegacyIcpRelocSecond);
    assert(nullLegacyIcpRelocSecond.value.decision.type ==
           TrackingDecisionType::Accepted);
    assert(std::abs(nullLegacyIcpRelocSecond.value.decision.pose(0, 3) -
                    3.25F) < 0.001F);
    assert(nullLegacyIcpRelocHistory.size() == 2);
    assert(nullLegacyIcpRelocMetrics.frameSummaries().back()
                .legacyIcpRelocTriggered);
    assert(!nullLegacyIcpRelocMetrics.frameSummaries().back().relocAttempted);
    assert(!nullLegacyIcpRelocMetrics.frameSummaries().back().relocAccepted);
    assert(nullLegacyIcpRelocMetrics.frameSummaries().back().decisionReason ==
           TrackingRiskReason::None);

    RecoverableRejectingPoseValidator rejectingValidator;
    NullReLOCAdapter rejectingReloc;
    InMemoryFrameHistory rejectingHistory;
    HistoryStateCommitStage rejectingCommit(rejectingHistory);
    NullTrackingMetricsSink rejectingMetrics;
    NullResultPublisher rejectingPublisher;
    OptimizationScheduler rejectingScheduler;

    BasicTrackingPipeline rejectingPipeline(acceptingPreprocess,
                                            acceptingQuality,
                                            acceptingReference,
                                            nullCoarseAligner,
                                            acceptingPrior,
                                            acceptingInitializer,
                                            acceptingAligner,
                                            rejectingValidator,
                                            rejectingReloc,
                                            rejectingCommit,
                                            rejectingMetrics,
                                            rejectingPublisher,
                                            rejectingScheduler);
    auto rejectedRecoverableResult = rejectingPipeline.process(pipelineInput);
    assert(rejectedRecoverableResult);
    assert(rejectedRecoverableResult.code == TrackingStatusCode::Ok);
    assert(rejectedRecoverableResult.value.status == TrackingStatusCode::Ok);
    assert(rejectedRecoverableResult.value.completed);
    assert(rejectedRecoverableResult.value.decision.type ==
           TrackingDecisionType::RejectedRecoverable);
    assert(rejectedRecoverableResult.value.decision.reason ==
           TrackingRiskReason::HighResidual);
    assert(rejectingHistory.size() == 0);
    assert(rejectingScheduler.eventCount() == 1);
    assert(rejectingScheduler.events().back().type == OptimizationEventType::TrackingRisk);
    assert(rejectingMetrics.frameSummaryCount() == 1);
    assert(rejectingMetrics.frameSummaries().front().event ==
            TrackingMetricsEvent::FrameRejected);
    assert(rejectingMetrics.frameSummaries().front().decisionReason ==
           TrackingRiskReason::HighResidual);
    assert(!rejectingMetrics.frameSummaries().front().relocAttempted);
    assert(rejectingMetrics.frameSummaries().front().preRelocDecisionType ==
           TrackingDecisionType::RejectedRecoverable);
    assert(rejectingMetrics.frameSummaries().front().preRelocDecisionReason ==
           TrackingRiskReason::HighResidual);
    assert(rejectingMetrics.frameSummaries().front().finalAttemptKind == 0);
    assert(rejectingMetrics.frameSummaries().front().primaryAttemptDecisionType ==
           TrackingDecisionType::RejectedRecoverable);
    assert(rejectingMetrics.frameSummaries().front().particlePriorRetryAttempted);
    assert(rejectingMetrics.frameSummaries().front().particlePriorRetryPriorAvailable);
    assert(rejectingMetrics.frameSummaries().front().particlePriorRetryReferenceAvailable);
    assert(!rejectingMetrics.frameSummaries().front().particlePriorRetryAccepted);
    assert(rejectingMetrics.frameSummaries().front().particlePriorRetryDecisionType ==
           TrackingDecisionType::RejectedRecoverable);
    assert(rejectingMetrics.frameSummaries().front().particlePriorRetryDecisionReason ==
           TrackingRiskReason::HighResidual);
    assert(rejectingMetrics.frameSummaries().front().frameQualityStatus ==
           TrackingStatusCode::Ok);
    assert(rejectingMetrics.frameSummaries().front().frameQualityReason ==
           FrameQualityReason::None);
    assert(rejectingMetrics.frameSummaries().front().frameValidPointCount == 4096U);
    assert(!rejectingMetrics.frameSummaries().front().lastAcceptedPoseValid);
    assert(rejectingMetrics.frameSummaries().front().lastAcceptedFrameId == -1);
    assert(rejectingPublisher.publishCount() == 1);

    DefaultTrackingPipelineComponents defaultComponents;
    assert(defaultComponents.history().size() == 0);
    assert(defaultComponents.scheduler().mode() == OptimizationMode::Mode00);
    assert(defaultComponents.scheduler().eventCount() == 0);
    assert(defaultComponents.metricsSink().frameSummaryCount() == 0);
    assert(defaultComponents.publisher().publishCount() == 0);

    auto defaultComponentsResult = defaultComponents.pipeline().process(pipelineInput);
    assert(!defaultComponentsResult);
    assert(defaultComponentsResult.code == TrackingStatusCode::NotImplemented);
    assert(defaultComponentsResult.error.module == "BasicTrackingPipeline");
    assert(defaultComponentsResult.value.frameId == 31);
    assert(!defaultComponentsResult.value.completed);
    assert(hasStageStatus(defaultComponentsResult.value.stageStatuses,
                          TrackingPipelineStage::Preprocess,
                          TrackingStatusCode::NotImplemented));
    assert(hasStageStatus(defaultComponentsResult.value.stageStatuses,
                          TrackingPipelineStage::OptimizationScheduler,
                          TrackingStatusCode::Ok));
    assert(hasStageStatus(defaultComponentsResult.value.stageStatuses,
                          TrackingPipelineStage::Metrics,
                          TrackingStatusCode::Ok));
    assert(hasStageStatus(defaultComponentsResult.value.stageStatuses,
                          TrackingPipelineStage::ResultPublisher,
                          TrackingStatusCode::Ok));
    assert(defaultComponents.history().size() == 0);
    assert(defaultComponents.scheduler().eventCount() == 1);
    assert(defaultComponents.scheduler().events().back().type == OptimizationEventType::TrackingRisk);
    assert(defaultComponents.scheduler().events().back().frameId == 31);
    assert(defaultComponents.metricsSink().frameSummaryCount() == 1);
    assert(defaultComponents.metricsSink().stageLogCount() == defaultComponentsResult.value.stageStatuses.size());
    assert(defaultComponents.publisher().publishCount() == 1);
    assert(defaultComponents.publisher().emittedCallbackCount() == 0);

    DefaultTrackingPipelineComponents modeComponents(OptimizationMode::Mode11);
    assert(modeComponents.scheduler().mode() == OptimizationMode::Mode11);
    auto modeComponentsResult = modeComponents.pipeline().process(pipelineInput);
    assert(!modeComponentsResult);
    assert(modeComponentsResult.code == TrackingStatusCode::NotImplemented);
    assert(modeComponents.scheduler().events().back().mode == OptimizationMode::Mode11);

    TrackingSession pipelineSession;
    ingressInput.surfaceSource = &cpuToken;
    auto sessionPipelineResult = pipelineSession.processFrame(ingressInput, nullPipeline, context);
    assert(!sessionPipelineResult);
    assert(sessionPipelineResult.code == TrackingStatusCode::NotImplemented);
    assert(sessionPipelineResult.value.frameId == 31);
    assert(sessionPipelineResult.value.status == TrackingStatusCode::NotImplemented);
    assert(pipelineSession.processedFrameCount() == 1);
    assert(pipelineSession.lastFrameId() == 31);

    TrackingFacade frameFacade;
    auto idleFacadeInjectedFrameResult = frameFacade.processFrame(ingressInput, nullPipeline, context);
    assert(!idleFacadeInjectedFrameResult);
    assert(idleFacadeInjectedFrameResult.code == TrackingStatusCode::InvalidInput);

    auto idleFacadeDefaultFrameResult = frameFacade.processFrame(ingressInput, context);
    assert(!idleFacadeDefaultFrameResult);
    assert(idleFacadeDefaultFrameResult.code == TrackingStatusCode::InvalidInput);

    assert(frameFacade.init() == TrackingStatusCode::Ok);
    assert(frameFacade.setOptimizationMode(OptimizationMode::Mode11) == TrackingStatusCode::Ok);
    assert(frameFacade.defaultComponents().scheduler().mode() == OptimizationMode::Mode11);
    assert(frameFacade.start() == TrackingStatusCode::Ok);
    auto facadeFrameResult = frameFacade.processFrame(ingressInput, nullPipeline, context);
    assert(!facadeFrameResult);
    assert(facadeFrameResult.code == TrackingStatusCode::NotImplemented);
    assert(facadeFrameResult.value.frameId == 31);
    assert(frameFacade.lifecycleState() == ScanLifecycleState::Running);
    assert(frameFacade.session().processedFrameCount() == 1);
    assert(frameFacade.session().lastFrameId() == 31);

    auto facadeDefaultFrameResult = frameFacade.processFrame(ingressInput, context);
    assert(!facadeDefaultFrameResult);
    assert(facadeDefaultFrameResult.code == TrackingStatusCode::NotImplemented);
    assert(facadeDefaultFrameResult.value.frameId == 31);
    assert(!facadeDefaultFrameResult.value.completed);
    assert(hasStageStatus(facadeDefaultFrameResult.value.stageStatuses,
                          TrackingPipelineStage::Preprocess,
                          TrackingStatusCode::NotImplemented));
    assert(hasStageStatus(facadeDefaultFrameResult.value.stageStatuses,
                          TrackingPipelineStage::OptimizationScheduler,
                          TrackingStatusCode::Ok));
    assert(frameFacade.defaultComponents().history().size() == 0);
    assert(frameFacade.defaultComponents().scheduler().eventCount() == 1);
    assert(frameFacade.defaultComponents().scheduler().events().back().type == OptimizationEventType::TrackingRisk);
    assert(frameFacade.defaultComponents().scheduler().events().back().mode == OptimizationMode::Mode11);
    assert(frameFacade.defaultComponents().metricsSink().frameSummaryCount() == 1);
    assert(frameFacade.defaultComponents().metricsSink().frameSourceSummaryCount() == 0);
    assert(frameFacade.defaultComponents().publisher().publishCount() == 1);
    assert(frameFacade.session().processedFrameCount() == 2);
    assert(frameFacade.session().lastFrameId() == 31);
    const auto frameFacadeSnapshot = frameFacade.snapshotSummary();
    assert(frameFacadeSnapshot.lifecycleState == ScanLifecycleState::Running);
    assert(frameFacadeSnapshot.optimizationMode == OptimizationMode::Mode11);
    assert(frameFacadeSnapshot.processedFrameCount == 2);
    assert(frameFacadeSnapshot.lastFrameId == 31);
    assert(frameFacadeSnapshot.frameSummaryCount == 1);
    assert(frameFacadeSnapshot.frameSourceSummaryCount == 0);

    SyntheticSurfaceFrameSource facadeSurfaceSource({{301, 301000000, 11, 7}});
    auto facadeSourceFrame = facadeSurfaceSource.nextFrame();
    assert(facadeSourceFrame);
    assert(facadeSourceFrame.value.frame.has_value());
    assert(facadeSourceFrame.value.frameId == 301);

    TrackingFacade surfaceFacade;
    assert(surfaceFacade.init() == TrackingStatusCode::Ok);
    assert(surfaceFacade.start() == TrackingStatusCode::Ok);
    auto surfaceFacadeFrameResult = surfaceFacade.processFrame(*facadeSourceFrame.value.frame, context);
    assert(!surfaceFacadeFrameResult);
    assert(surfaceFacadeFrameResult.code == TrackingStatusCode::NotImplemented);
    assert(surfaceFacadeFrameResult.value.frameId == 301);
    assert(surfaceFacade.session().processedFrameCount() == 1);
    assert(surfaceFacade.session().lastFrameId() == 301);
    assert(surfaceFacade.stop() == TrackingStatusCode::Ok);
    const auto surfaceFacadeSnapshot = surfaceFacade.snapshotSummary();
    assert(surfaceFacadeSnapshot.lifecycleState == ScanLifecycleState::Idle);
    assert(surfaceFacadeSnapshot.processedFrameCount == 1);
    assert(surfaceFacadeSnapshot.lastFrameId == 301);
    assert(surfaceFacadeSnapshot.frameSourceSummaryCount == 0);

    TrackingFacade runtimeFacade;
    assert(runtimeFacade.setOptimizationMode(OptimizationMode::Mode10) == TrackingStatusCode::Ok);
    SyntheticSurfaceFrameSource runtimeSource({{401, 401000000, 8, 6},
                                               {402, 402000000, 9, 7}});
    SourceDrivenTrackingRuntime runtime;
    auto runtimeRunResult = runtime.run(runtimeFacade, runtimeSource, context);
    assert(runtimeRunResult);
    assert(runtimeRunResult.value.initStatus == TrackingStatusCode::Ok);
    assert(runtimeRunResult.value.startStatus == TrackingStatusCode::Ok);
    assert(runtimeRunResult.value.frameStatus == TrackingStatusCode::NotImplemented);
    assert(runtimeRunResult.value.stopStatus == TrackingStatusCode::Ok);
    assert(runtimeRunResult.value.frameId == 402);
    assert(runtimeRunResult.value.sourceDiagnostics.frameCount == 2);
    assert(runtimeRunResult.value.sourceDiagnostics.exhaustedCount == 1);
    assert(runtimeRunResult.value.sourceDiagnostics.syntheticCount == 2);
    assert(runtimeRunResult.value.facadeSummary.optimizationMode == OptimizationMode::Mode10);
    assert(runtimeRunResult.value.facadeSummary.processedFrameCount == 2);
    assert(runtimeRunResult.value.facadeSummary.lastFrameId == 402);
    assert(runtimeRunResult.value.facadeSummary.schedulerEventCount == 3);
    assert(runtimeRunResult.value.facadeSummary.trackingRiskEventCount == 2);
    assert(runtimeRunResult.value.facadeSummary.stopEventCount == 1);
    assert(runtimeRunResult.value.facadeSummary.frameSummaryCount == 2);
    assert(runtimeRunResult.value.facadeSummary.frameSourceSummaryCount == 1);
    assert(runtimeRunResult.value.facadeSummary.publishCount == 2);
    assert(runtimeFacade.lifecycleState() == ScanLifecycleState::Idle);

    TrackingV3ContractRunner sequenceRunner(OptimizationMode::Mode01);
    std::vector<TrackingV3ContractFrameSpec> contractSequence;
    contractSequence.push_back({101, 101000000, 8, 6});
    contractSequence.push_back({102, 102000000, 9, 7});
    contractSequence.push_back({103, 103000000, 10, 8});

    auto contractSequenceResult = sequenceRunner.runSequence(contractSequence, context);
    assert(contractSequenceResult);
    assert(contractSequenceResult.value.initStatus == TrackingStatusCode::Ok);
    assert(contractSequenceResult.value.startStatus == TrackingStatusCode::Ok);
    assert(contractSequenceResult.value.frameStatus == TrackingStatusCode::NotImplemented);
    assert(contractSequenceResult.value.stopStatus == TrackingStatusCode::Ok);
    assert(!contractSequenceResult.value.frameCompleted);
    assert(contractSequenceResult.value.frameId == 103);
    assert(contractSequenceResult.value.processedFrameCount == 3);
    assert(contractSequenceResult.value.lastFrameId == 103);
    assert(contractSequenceResult.value.optimizationMode == OptimizationMode::Mode01);
    assert(contractSequenceResult.value.historySize == 0);
    assert(contractSequenceResult.value.sourceDiagnostics.frameCount == 3);
    assert(contractSequenceResult.value.sourceDiagnostics.exhaustedCount == 1);
    assert(contractSequenceResult.value.sourceDiagnostics.failureCount == 0);
    assert(contractSequenceResult.value.sourceDiagnostics.syntheticCount == 3);
    assert(contractSequenceResult.value.sourceDiagnostics.legacyPointCount == 0);
    assert(contractSequenceResult.value.sourceDiagnostics.legacyRangeCount == 0);
    assert(contractSequenceResult.value.sourceDiagnostics.countFor(SurfaceSourceKind::Synthetic) == 3);
    assert(contractSequenceResult.value.schedulerEventCount == 4);
    assert(contractSequenceResult.value.trackingRiskEventCount == 3);
    assert(contractSequenceResult.value.frameAcceptedEventCount == 0);
    assert(contractSequenceResult.value.stopEventCount == 1);
    assert(contractSequenceResult.value.frameSummaryCount == 3);
    assert(contractSequenceResult.value.frameSourceSummaryCount == 1);
    assert(contractSequenceResult.value.publishCount == 3);
    assert(sequenceRunner.facade().lifecycleState() == ScanLifecycleState::Idle);

    TrackingV3ContractRunner emptySequenceRunner;
    std::vector<TrackingV3ContractFrameSpec> emptyContractSequence;
    auto emptyContractSequenceResult = emptySequenceRunner.runSequence(emptyContractSequence, context);
    assert(!emptyContractSequenceResult);
    assert(emptyContractSequenceResult.code == TrackingStatusCode::InvalidInput);
    assert(emptyContractSequenceResult.value.initStatus == TrackingStatusCode::Ok);
    assert(emptyContractSequenceResult.value.startStatus == TrackingStatusCode::Ok);
    assert(emptyContractSequenceResult.value.frameStatus == TrackingStatusCode::InvalidInput);
    assert(emptyContractSequenceResult.value.stopStatus == TrackingStatusCode::Ok);
    assert(emptyContractSequenceResult.value.sourceDiagnostics.frameCount == 0);
    assert(emptyContractSequenceResult.value.sourceDiagnostics.exhaustedCount == 1);
    assert(emptyContractSequenceResult.value.sourceDiagnostics.failureCount == 0);
    assert(emptyContractSequenceResult.value.schedulerEventCount == 1);
    assert(emptyContractSequenceResult.value.stopEventCount == 1);
    assert(emptyContractSequenceResult.value.frameSourceSummaryCount == 1);
    assert(emptySequenceRunner.facade().lifecycleState() == ScanLifecycleState::Idle);

    TrackingV3ContractRunner invalidSequenceRunner;
    std::vector<TrackingV3ContractFrameSpec> invalidContractSequence;
    invalidContractSequence.push_back({201, 201000000, 8, 6});
    invalidContractSequence.push_back({202, 202000000, 0, 6});
    auto invalidContractSequenceResult = invalidSequenceRunner.runSequence(invalidContractSequence, context);
    assert(!invalidContractSequenceResult);
    assert(invalidContractSequenceResult.code == TrackingStatusCode::InvalidInput);
    assert(invalidContractSequenceResult.value.frameId == 202);
    assert(invalidContractSequenceResult.value.processedFrameCount == 1);
    assert(invalidContractSequenceResult.value.sourceDiagnostics.frameCount == 1);
    assert(invalidContractSequenceResult.value.sourceDiagnostics.exhaustedCount == 0);
    assert(invalidContractSequenceResult.value.sourceDiagnostics.failureCount == 1);
    assert(invalidContractSequenceResult.value.sourceDiagnostics.syntheticCount == 1);
    assert(invalidContractSequenceResult.value.schedulerEventCount == 2);
    assert(invalidContractSequenceResult.value.trackingRiskEventCount == 1);
    assert(invalidContractSequenceResult.value.stopEventCount == 1);
    assert(invalidContractSequenceResult.value.frameSourceSummaryCount == 1);
    assert(invalidSequenceRunner.facade().lifecycleState() == ScanLifecycleState::Idle);

    SyntheticSurfaceFrameSource contractSource({{301, 301000000, 8, 6},
                                                {302, 302000000, 9, 7}});
    TrackingV3ContractRunner sourceRunner(OptimizationMode::Mode10);
    auto sourceRunResult = sourceRunner.run(contractSource, context);
    assert(sourceRunResult);
    assert(sourceRunResult.value.frameId == 302);
    assert(sourceRunResult.value.processedFrameCount == 2);
    assert(sourceRunResult.value.lastFrameId == 302);
    assert(sourceRunResult.value.sourceDiagnostics.frameCount == 2);
    assert(sourceRunResult.value.sourceDiagnostics.exhaustedCount == 1);
    assert(sourceRunResult.value.sourceDiagnostics.failureCount == 0);
    assert(sourceRunResult.value.sourceDiagnostics.syntheticCount == 2);
    assert(sourceRunResult.value.sourceDiagnostics.legacyPointCount == 0);
    assert(sourceRunResult.value.sourceDiagnostics.legacyRangeCount == 0);
    assert(sourceRunResult.value.schedulerEventCount == 3);
    assert(sourceRunResult.value.trackingRiskEventCount == 2);
    assert(sourceRunResult.value.stopEventCount == 1);
    assert(sourceRunResult.value.frameSourceSummaryCount == 1);
    assert(sourceRunner.facade().lifecycleState() == ScanLifecycleState::Idle);

    auto exhaustedContractSource = contractSource.nextFrame();
    assert(exhaustedContractSource);
    assert(!exhaustedContractSource.value.frame.has_value());

    const char* contractCliArgs[] = {
        "TrackingV3ContractRunner",
        "--frame-id",
        "86",
        "--timestamp-ns",
        "86000000",
        "--width",
        "18",
        "--height",
        "10",
        "--mode",
        "11",
    };
    std::ostringstream contractCliOut;
    std::ostringstream contractCliErr;
    const int contractCliExit =
        runTrackingV3ContractRunnerCli(static_cast<int>(sizeof(contractCliArgs) / sizeof(contractCliArgs[0])),
                                       contractCliArgs,
                                       contractCliOut,
                                       contractCliErr);
    const std::string contractCliOutput = contractCliOut.str();
    assert(contractCliExit == 0);
    assert(contractCliErr.str().empty());
    assert(contractCliOutput.find("TrackingV3ContractRunner") != std::string::npos);
    assert(contractCliOutput.find("frameId=105") != std::string::npos);
    assert(contractCliOutput.find("mode=11") != std::string::npos);
    assert(contractCliOutput.find("frameStatus=-8") != std::string::npos);
    assert(contractCliOutput.find("processedFrames=20") != std::string::npos);
    assert(contractCliOutput.find("lastFrameId=105") != std::string::npos);
    assert(contractCliOutput.find("sourceFrames=20") != std::string::npos);
    assert(contractCliOutput.find("sourceExhausted=1") != std::string::npos);
    assert(contractCliOutput.find("sourceFailures=0") != std::string::npos);
    assert(contractCliOutput.find("sourceSynthetic=20") != std::string::npos);
    assert(contractCliOutput.find("sourceLegacyPoint=0") != std::string::npos);
    assert(contractCliOutput.find("sourceLegacyRange=0") != std::string::npos);
    assert(contractCliOutput.find("events=21") != std::string::npos);
    assert(contractCliOutput.find("trackingRiskEvents=20") != std::string::npos);
    assert(contractCliOutput.find("stopEvents=1") != std::string::npos);
    assert(contractCliOutput.find("acceptedEvents=0") != std::string::npos);
    assert(contractCliOutput.find("frameSummaries=20") != std::string::npos);
    assert(contractCliOutput.find("sourceSummaries=1") != std::string::npos);
    assert(contractCliOutput.find("publishes=20") != std::string::npos);
    assert(contractCliOutput.find("realData=false") != std::string::npos);
    assert(contractCliOutput.find("legacyAlgorithm=false") != std::string::npos);

    const char* contractSequenceCliArgs[] = {
        "TrackingV3ContractRunner",
        "--frame-id",
        "120",
        "--timestamp-ns",
        "120000000",
        "--width",
        "12",
        "--height",
        "9",
        "--frames",
        "3",
        "--mode",
        "10",
    };
    std::ostringstream contractSequenceCliOut;
    std::ostringstream contractSequenceCliErr;
    const int contractSequenceCliExit = runTrackingV3ContractRunnerCli(
        static_cast<int>(sizeof(contractSequenceCliArgs) / sizeof(contractSequenceCliArgs[0])),
        contractSequenceCliArgs,
        contractSequenceCliOut,
        contractSequenceCliErr);
    const std::string contractSequenceCliOutput = contractSequenceCliOut.str();
    assert(contractSequenceCliExit == 0);
    assert(contractSequenceCliErr.str().empty());
    assert(contractSequenceCliOutput.find("frameId=122") != std::string::npos);
    assert(contractSequenceCliOutput.find("mode=10") != std::string::npos);
    assert(contractSequenceCliOutput.find("processedFrames=3") != std::string::npos);
    assert(contractSequenceCliOutput.find("lastFrameId=122") != std::string::npos);
    assert(contractSequenceCliOutput.find("sourceFrames=3") != std::string::npos);
    assert(contractSequenceCliOutput.find("sourceExhausted=1") != std::string::npos);
    assert(contractSequenceCliOutput.find("sourceSynthetic=3") != std::string::npos);
    assert(contractSequenceCliOutput.find("events=4") != std::string::npos);
    assert(contractSequenceCliOutput.find("trackingRiskEvents=3") != std::string::npos);
    assert(contractSequenceCliOutput.find("stopEvents=1") != std::string::npos);
    assert(contractSequenceCliOutput.find("frameSummaries=3") != std::string::npos);
    assert(contractSequenceCliOutput.find("sourceSummaries=1") != std::string::npos);
    assert(contractSequenceCliOutput.find("publishes=3") != std::string::npos);
    assert(contractSequenceCliOutput.find("realData=false") != std::string::npos);
    assert(contractSequenceCliOutput.find("legacyAlgorithm=false") != std::string::npos);

    GpuResourceRequest gpuResourceRequest;
    gpuResourceRequest.frameId = 31;
    gpuResourceRequest.requestedBytes = 4096;
    gpuResourceRequest.requestedResidency = FrameResidency::DevicePreferred;

    NullGpuResourceManager nullGpuResourceManager;
    auto gpuResourceResult = nullGpuResourceManager.allocate(gpuResourceRequest);
    assert(!gpuResourceResult);
    assert(gpuResourceResult.code == TrackingStatusCode::DeviceUnavailable);
    assert(gpuResourceResult.error.module == "NullGpuResourceManager");
    assert(gpuResourceResult.value.frameId == 31);
    assert(gpuResourceResult.value.status == TrackingStatusCode::DeviceUnavailable);
    assert(gpuResourceResult.value.devicePtr == nullptr);

    DeviceFrameCacheRequest deviceCacheRequest;
    deviceCacheRequest.frame = &ingressResult.value;
    deviceCacheRequest.context = context;

    NullDeviceFrameCache nullDeviceFrameCache;
    auto deviceCacheResult = nullDeviceFrameCache.ensureDeviceFrame(deviceCacheRequest);
    assert(!deviceCacheResult);
    assert(deviceCacheResult.code == TrackingStatusCode::DeviceUnavailable);
    assert(deviceCacheResult.error.module == "NullDeviceFrameCache");
    assert(deviceCacheResult.value.frameId == 31);
    assert(deviceCacheResult.value.status == TrackingStatusCode::DeviceUnavailable);
    assert(deviceCacheResult.value.frame == nullptr);

    auto cudaProbe = probeCudaRuntime();
#ifdef AIDITE_SLAM_TRACKING_V3_ENABLE_CUDA
    assert(cudaProbe.compiledWithCuda);
    assert(cudaProbe.status == TrackingStatusCode::Ok ||
           cudaProbe.status == TrackingStatusCode::DeviceUnavailable);
#else
    assert(!cudaProbe.compiledWithCuda);
    assert(!cudaProbe.available);
    assert(cudaProbe.status == TrackingStatusCode::DeviceUnavailable);
#endif

    CudaDeviceFrameCache cudaDeviceFrameCache;
    DeviceFrameCacheRequest cudaCacheRequest;
    cudaCacheRequest.frame = &coarseCurrentFrame.frame;
    cudaCacheRequest.context = {FrameResidency::DevicePreferred, ComputeBackendKind::Cuda, true};
    auto cudaCacheResult = cudaDeviceFrameCache.ensureDeviceFrame(cudaCacheRequest);
#ifdef AIDITE_SLAM_TRACKING_V3_ENABLE_CUDA
    if (cudaProbe.available) {
        assert(cudaCacheResult);
        assert(cudaCacheResult.value.frameId == coarseCurrentFrame.frame.frameId());
        assert(cudaCacheResult.value.status == TrackingStatusCode::Ok);
        assert(cudaCacheResult.value.frame == &coarseCurrentFrame.frame);
        assert(!cudaCacheResult.value.cacheHit);
        auto cudaCacheHit = cudaDeviceFrameCache.ensureDeviceFrame(cudaCacheRequest);
        assert(cudaCacheHit);
        assert(cudaCacheHit.value.cacheHit);
        assert(cudaDeviceFrameCache.stats().ensureCalls >= 2);
        assert(cudaDeviceFrameCache.stats().uploadCount == 1);
        assert(cudaDeviceFrameCache.stats().cacheHitCount == 1);
        assert(cudaDeviceFrameCache.releaseFrame(coarseCurrentFrame.frame.frameId()) ==
               TrackingStatusCode::Ok);
    } else {
        assert(!cudaCacheResult);
        assert(cudaCacheResult.code == TrackingStatusCode::DeviceUnavailable ||
               cudaCacheResult.code == TrackingStatusCode::DeviceMemory);
    }
#else
    assert(!cudaCacheResult);
    assert(cudaCacheResult.code == TrackingStatusCode::DeviceUnavailable);
    assert(cudaCacheResult.error.module == "CudaDeviceFrameCache");
#endif

    std::vector<float> cudaQualitySource = {
        0.0F, 0.0F, 1.0F,
        1.0F, 0.0F, 1.0F,
        2.0F, 0.0F, 1.0F,
        3.0F, 0.0F, 1.0F,
    };
    std::vector<float> cudaQualityRaycast = {
        0.1F, 0.0F, 1.0F,
        1.1F, 0.0F, 1.0F,
        9.0F, 0.0F, 1.0F,
        3.1F, 0.0F, 1.0F,
    };
    std::vector<unsigned char> cudaQualityValidity = {1U, 1U, 0U, 1U};
    CudaOrderedReferenceQualityInput cudaQualityInput;
    cudaQualityInput.sourcePositions = cudaQualitySource.data();
    cudaQualityInput.sourceValidity = cudaQualityValidity.data();
    cudaQualityInput.sourceChannels = 3;
    cudaQualityInput.validityChannels = 1;
    cudaQualityInput.raycastPositions = cudaQualityRaycast.data();
    cudaQualityInput.raycastChannels = 3;
    cudaQualityInput.comparablePointCount = 4;
    cudaQualityInput.stride = 1;
    cudaQualityInput.maxDistanceSquared = 0.25F;
    auto cudaQuality = estimateOrderedReferenceQualityCuda(cudaQualityInput);
#ifdef AIDITE_SLAM_TRACKING_V3_ENABLE_CUDA
    if (cudaProbe.available) {
        assert(cudaQuality.status == TrackingStatusCode::Ok);
        assert(cudaQuality.sampledCount == 3);
        assert(cudaQuality.matchedCount == 3);
    } else {
        assert(cudaQuality.status == TrackingStatusCode::DeviceUnavailable ||
               cudaQuality.status == TrackingStatusCode::DeviceMemory ||
               cudaQuality.status == TrackingStatusCode::ComputeFailed);
    }
#else
    assert(cudaQuality.status == TrackingStatusCode::DeviceUnavailable);
#endif

    NullFrameHistory nullFrameHistory;
    TrackingFrameRecord historyRecord;
    historyRecord.frameId = 31;
    historyRecord.poseValid = true;
    assert(nullFrameHistory.append(historyRecord) == TrackingStatusCode::NotImplemented);
    assert(nullFrameHistory.size() == 0);
    auto lastHistoryFrame = nullFrameHistory.lastFrame();
    assert(!lastHistoryFrame);
    assert(lastHistoryFrame.code == TrackingStatusCode::NotImplemented);
    assert(!lastHistoryFrame.value.has_value());

    InMemoryFrameHistory inMemoryFrameHistory;
    assert(inMemoryFrameHistory.size() == 0);
    assert(inMemoryFrameHistory.append(historyRecord) == TrackingStatusCode::Ok);
    assert(inMemoryFrameHistory.size() == 1);
    assert(inMemoryFrameHistory.records().size() == 1);
    assert(inMemoryFrameHistory.records().front().frameId == 31);
    auto inMemoryLastFrame = inMemoryFrameHistory.lastFrame();
    assert(inMemoryLastFrame);
    assert(inMemoryLastFrame.value.has_value());
    assert(inMemoryLastFrame.value->frameId == 31);
    assert(inMemoryLastFrame.value->poseValid);

    InMemoryFrameHistory commitFrameHistory;
    HistoryStateCommitStage historyCommitStage(commitFrameHistory);
    auto historyCommitResult = historyCommitStage.commit(commitInput);
    assert(historyCommitResult);
    assert(historyCommitResult.code == TrackingStatusCode::Ok);
    assert(historyCommitResult.value.frameId == 31);
    assert(historyCommitResult.value.committed);
    assert(historyCommitResult.value.frameRecord.frameId == 31);
    assert(historyCommitResult.value.frameRecord.poseValid);
    assert(historyCommitResult.value.historyEvent.historyUpdated);
    assert(historyCommitResult.value.log.event == StateCommitLogEvent::CommitAccepted);
    assert(commitFrameHistory.size() == 1);
    assert(commitFrameHistory.records().size() == 1);
    assert(commitFrameHistory.records().front().frameId == 31);
    auto committedLastFrame = commitFrameHistory.lastFrame();
    assert(committedLastFrame);
    assert(committedLastFrame.value->frameId == 31);

    TrackingPublishRecord publishRecord;
    publishRecord.frameId = 31;
    publishRecord.status = TrackingStatusCode::Ok;
    publishRecord.decision = commitInput.decision;
    publishRecord.committed = true;

    NullResultPublisher nullResultPublisher;
    assert(nullResultPublisher.publish(publishRecord) == TrackingStatusCode::Ok);
    assert(nullResultPublisher.publishCount() == 1);
    assert(nullResultPublisher.emittedCallbackCount() == 0);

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
    SurfaceFrame legacyPointImageTensorFrame(
        legacyPointImageTensorDescriptor);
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
        SurfaceTensor::external(
            SurfaceAttributeKey::Positions,
            SurfaceScalarType::Float32,
            SurfaceTensorShape::image(1, 2, 3),
            legacyPointImagePositions,
            FrameResidency::HostOnly));
    (void)legacyPointImageTensorFrame.storage().setTensor(
        SurfaceTensor::external(
            SurfaceAttributeKey::Normals,
            SurfaceScalarType::Float32,
            SurfaceTensorShape::image(1, 2, 3),
            legacyPointImageNormals,
            FrameResidency::HostOnly));
    (void)legacyPointImageTensorFrame.storage().setTensor(
        SurfaceTensor::external(
            SurfaceAttributeKey::Colors,
            SurfaceScalarType::UInt8,
            SurfaceTensorShape::image(1, 2, 3),
            legacyPointImageColors,
            FrameResidency::HostOnly));
    (void)legacyPointImageTensorFrame.storage().setTensor(
        SurfaceTensor::external(
            SurfaceAttributeKey::Validity,
            SurfaceScalarType::UInt8,
            SurfaceTensorShape::image(1, 2, 1),
            legacyPointImageValidity,
            FrameResidency::HostOnly));
    LegacyPointImageTensorBuildOptions legacyPointImageTensorOptions;
    auto legacyPointImageTensorBuild =
        buildLegacyPointImageFromSurfaceTensor(
            legacyPointImageTensorFrame,
            legacyPointImageTensorOptions);
    assert(legacyPointImageTensorBuild);
    assert(legacyPointImageTensorBuild.value.validPointCount == 1);
    assert(legacyPointImageTensorBuild.value.pointImage.count_vaildNum() == 1);
    assert(legacyPointImageTensorBuild.value.pointImage.is_enable_vColor());
    assert(legacyPointImageTensorBuild.value.pointImage.get_vCoord(0).z() ==
           30.0F);
    assert(legacyPointImageTensorBuild.value.pointImage.get_vNrv(0).z() ==
           0.0F);
    assert(legacyPointImageTensorBuild.value.pointImage.get_vColor(0) ==
           Eigen::Vector3f(11.0F, 22.0F, 33.0F));
    assert(legacyPointImageTensorBuild.value.pointImage.get_vCoord(1).norm() <
           1.0e-6F);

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
    assert(adaptedPointSurface.value.source().legacyPointImageFrame ==
           &legacyPointImageToken);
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

    ScannerSurfaceFrameAdapter scannerSurfaceAdapter;
    ScannerSurfaceFrameRequest scannerPointRequest;
    scannerPointRequest.frameId = 92;
    scannerPointRequest.timestampNs = 92000000;
    scannerPointRequest.width = 5;
    scannerPointRequest.height = 6;
    scannerPointRequest.sourceKind = SurfaceSourceKind::LegacyPointImage;
    scannerPointRequest.scannerFrame = &legacyPointImageToken;
    scannerPointRequest.ownerToken = &sourceToken;
    auto scannerPointSurface = scannerSurfaceAdapter.adapt(scannerPointRequest);
    assert(scannerPointSurface);
    assert(scannerPointSurface.value.frameId() == 92);
    assert(scannerPointSurface.value.extent().width == 5);
    assert(scannerPointSurface.value.extent().height == 6);
    assert(scannerPointSurface.value.source().kind == SurfaceSourceKind::LegacyPointImage);
    assert(scannerPointSurface.value.source().sourceFrame == &legacyPointImageToken);
    assert(scannerPointSurface.value.source().legacyFrame == &legacyPointImageToken);
    assert(scannerPointSurface.value.source().ownerToken == &sourceToken);

    ScannerSurfaceFrameRequest scannerRangeRequest = scannerPointRequest;
    scannerRangeRequest.frameId = 93;
    scannerRangeRequest.sourceKind = SurfaceSourceKind::LegacyRangeImage;
    scannerRangeRequest.scannerFrame = &legacyRangeImageToken;
    auto scannerRangeSurface = scannerSurfaceAdapter.adapt(scannerRangeRequest);
    assert(scannerRangeSurface);
    assert(scannerRangeSurface.value.frameId() == 93);
    assert(scannerRangeSurface.value.source().kind == SurfaceSourceKind::LegacyRangeImage);
    assert(scannerRangeSurface.value.source().sourceFrame == &legacyRangeImageToken);
    assert(scannerRangeSurface.value.source().legacyFrame == &legacyRangeImageToken);
    assert(scannerRangeSurface.value.source().ownerToken == &sourceToken);

    ScannerSurfaceFrameSource scannerSource({scannerPointRequest, scannerRangeRequest});
    auto scannerSourceFirst = scannerSource.nextFrame();
    assert(scannerSourceFirst);
    assert(scannerSourceFirst.value.frame.has_value());
    assert(scannerSourceFirst.value.frameId == 92);
    assert(scannerSourceFirst.value.frame->source().kind == SurfaceSourceKind::LegacyPointImage);
    assert(scannerSourceFirst.value.frame->source().ownerToken == &sourceToken);
    auto scannerSourceSecond = scannerSource.nextFrame();
    assert(scannerSourceSecond);
    assert(scannerSourceSecond.value.frame.has_value());
    assert(scannerSourceSecond.value.frameId == 93);
    assert(scannerSourceSecond.value.frame->source().kind == SurfaceSourceKind::LegacyRangeImage);
    auto scannerSourceDone = scannerSource.nextFrame();
    assert(scannerSourceDone);
    assert(!scannerSourceDone.value.frame.has_value());

    ScannerSurfaceFrameSource scannerRunSource({scannerPointRequest, scannerRangeRequest});
    TrackingV3ContractRunner scannerSourceRunner(OptimizationMode::Mode11);
    auto scannerSourceRun = scannerSourceRunner.run(scannerRunSource, context);
    assert(scannerSourceRun);
    assert(scannerSourceRun.value.sourceDiagnostics.frameCount == 2);
    assert(scannerSourceRun.value.sourceDiagnostics.exhaustedCount == 1);
    assert(scannerSourceRun.value.sourceDiagnostics.failureCount == 0);
    assert(scannerSourceRun.value.sourceDiagnostics.syntheticCount == 0);
    assert(scannerSourceRun.value.sourceDiagnostics.legacyPointCount == 1);
    assert(scannerSourceRun.value.sourceDiagnostics.legacyRangeCount == 1);
    assert(scannerSourceRun.value.sourceDiagnostics.countFor(SurfaceSourceKind::LegacyPointImage) == 1);
    assert(scannerSourceRun.value.sourceDiagnostics.countFor(SurfaceSourceKind::LegacyRangeImage) == 1);
    assert(scannerSourceRun.value.processedFrameCount == 2);
    assert(scannerSourceRun.value.lastFrameId == 93);
    assert(scannerSourceRun.value.frameSourceSummaryCount == 1);

    scannerRangeRequest.sourceKind = SurfaceSourceKind::Synthetic;
    auto scannerSyntheticSurface = scannerSurfaceAdapter.adapt(scannerRangeRequest);
    assert(!scannerSyntheticSurface);
    assert(scannerSyntheticSurface.code == TrackingStatusCode::InvalidInput);

    ScannerSurfaceFrameSource invalidScannerSource({scannerRangeRequest});
    auto invalidScannerSourceFrame = invalidScannerSource.nextFrame();
    assert(!invalidScannerSourceFrame);
    assert(invalidScannerSourceFrame.code == TrackingStatusCode::InvalidInput);
    assert(invalidScannerSourceFrame.value.frameId == 93);

    ScannerSurfaceFrameSource invalidScannerRunSource({scannerRangeRequest});
    TrackingV3ContractRunner invalidScannerRunner;
    auto invalidScannerRun = invalidScannerRunner.run(invalidScannerRunSource, context);
    assert(!invalidScannerRun);
    assert(invalidScannerRun.code == TrackingStatusCode::InvalidInput);
    assert(invalidScannerRun.value.sourceDiagnostics.frameCount == 0);
    assert(invalidScannerRun.value.sourceDiagnostics.exhaustedCount == 0);
    assert(invalidScannerRun.value.sourceDiagnostics.failureCount == 1);
    assert(invalidScannerRun.value.frameSourceSummaryCount == 1);

    NullSurfaceMap nullSurfaceMap;
    SurfaceMapIntegrationRequest mapIntegrationRequest;
    mapIntegrationRequest.frame = &surfaceFrame;
    mapIntegrationRequest.poseValid = true;
    auto nullMapIntegrate = nullSurfaceMap.integrate(mapIntegrationRequest);
    assert(!nullMapIntegrate);
    assert(nullMapIntegrate.code == TrackingStatusCode::NotImplemented);
    assert(nullMapIntegrate.value.backendKind == SurfaceMapBackendKind::None);
    assert(nullMapIntegrate.value.frameId == 88);

    SurfaceMapReferenceRequest mapReferenceRequest;
    mapReferenceRequest.frameId = 88;
    mapReferenceRequest.referenceSource = ReferenceSource::TsdfRaycast;
    auto nullMapReference = nullSurfaceMap.buildReference(mapReferenceRequest);
    assert(!nullMapReference);
    assert(nullMapReference.code == TrackingStatusCode::NotImplemented);
    assert(nullMapReference.value.backendKind == SurfaceMapBackendKind::None);
    assert(nullMapReference.value.reference.source == ReferenceSource::None);

    PointCloudSurfaceMap pointCloudSurfaceMap;
    assert(pointCloudSurfaceMap.backendKind() == SurfaceMapBackendKind::PointCloud);
    assert(pointCloudSurfaceMap.vertexCount() == 0);
    mapIntegrationRequest.frameToMapPose = Eigen::Matrix4f::Identity();
    mapIntegrationRequest.frameToMapPose(0, 3) = 10.0F;
    auto pointMapIntegrate = pointCloudSurfaceMap.integrate(mapIntegrationRequest);
    assert(pointMapIntegrate);
    assert(pointMapIntegrate.value.backendKind == SurfaceMapBackendKind::PointCloud);
    assert(pointMapIntegrate.value.frameId == 88);
    assert(pointMapIntegrate.value.integrated);
    assert(pointMapIntegrate.value.integratedPointCount == 1);
    assert(pointMapIntegrate.value.totalPointCount == 1);
    assert(pointCloudSurfaceMap.vertexCount() == 1);
    assert(pointCloudSurfaceMap.integratedFrameCount() == 1);
    auto pointMapSnapshot = pointCloudSurfaceMap.snapshot();
    assert(pointMapSnapshot.integratedFrameCount == 1);
    assert(pointMapSnapshot.vertices.size() == 1);
    assert(pointMapSnapshot.colors.size() == 1);
    assert(pointMapSnapshot.normals.size() == 1);
    assert(pointMapSnapshot.vertices.front().isApprox(Eigen::Vector3f(10.0F, 0.0F, 0.0F)));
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
               .skippedFusionGuideUpdateSuppressedRoutineCount == 1);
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
    trackingTsdfOptions.meshPatchReferenceEnabled = false;
    trackingTsdfOptions.mapProjectiveReferenceEnabled = false;
    trackingTsdfOptions.guideFrameReferenceEnabled = false;
    trackingTsdfOptions.tsdfRaycastReferenceEnabled = true;
    trackingTsdfOptions.adoptTsdfRaycastReference = true;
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
               .skippedFusionGuideUpdateSuppressedRoutineCount == 0);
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
    auto cleanMeshFinalExtract = cleanMeshSurfaceMap.extractMesh();
    assert(cleanMeshFinalExtract);
    assert(cleanMeshFinalFusionMap.integrateCount == 5);
    assert(cleanMeshFinalFusionMap.extractMeshCount == 3);
    assert(cleanMeshSurfaceMap.referenceSummary()
               .deferredFinalFusionVolumeFlushedCount == 2);
    assert(cleanMeshSurfaceMap.referenceSummary()
                .deferredFinalFusionVolumePendingCount == 0);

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
               .integratedGuideUpdateSuppressedInsufficientPointCount == 1);

    PointCloudSurfaceMap meshReferencePointMap;
    TestMeshFusionBackend meshFusionBackend;
    FusionEligibilityOptions meshReferenceEligibility;
    meshReferenceEligibility.minValidPointCount = 1U;
    meshReferenceEligibility.requireFineAlignmentAfterBootstrap = false;
    meshReferenceEligibility.requireStableAlignmentAfterBootstrap = false;
    meshReferenceEligibility.minOverlap = 0.0;
    meshReferenceEligibility.minCorrespondenceCount = 0;
    TrackingFusionReferenceOptions meshReferenceOptions;
    meshReferenceOptions.adoptMeshPatchReference = true;
    meshReferenceOptions.minMeshReferenceValidCount = 48;
    meshReferenceOptions.minMeshReferenceOverlap = 0.20;
    meshReferenceOptions.tsdfRaycastReferenceEnabled = false;
    TrackingFusionSurfaceMap meshReferenceFusionMap(meshReferencePointMap,
                                                    meshFusionBackend,
                                                    meshReferenceEligibility,
                                                    meshReferenceOptions);
    assert(meshReferenceFusionMap.meshPatchReferenceEnabled());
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
    meshNonBlockingOptions.adoptMeshPatchReference = false;
    meshNonBlockingOptions.tsdfRaycastReferenceEnabled = false;
    meshNonBlockingOptions.mapProjectiveReferenceEnabled = false;
    meshNonBlockingOptions.guideFrameReferenceEnabled = true;
    meshNonBlockingOptions.adoptGuideFrameReference = true;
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
           TrackingFusionReferenceDecision::AdoptionDisabled);
    assert(meshNonBlockingDiagnostic.selectedCandidate ==
           TrackingFusionReferenceCandidate::GuideFrame);
    assert(meshNonBlockingSurfaceMap.referenceSummary().meshAdoptionDisabledCount == 1);
    assert(meshNonBlockingSurfaceMap.referenceSummary().guideFrameReferenceCount == 1);

    PointCloudSurfaceMap mapProjectivePointMap;
    PointCloudSurfaceMap mapProjectiveFusionMap;
    TrackingFusionReferenceOptions mapProjectiveOptions;
    mapProjectiveOptions.meshPatchReferenceEnabled = false;
    mapProjectiveOptions.tsdfRaycastReferenceEnabled = false;
    mapProjectiveOptions.guideFrameReferenceEnabled = false;
    mapProjectiveOptions.adoptMapProjectiveReference = true;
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
    mapBeforeGuideOptions.guideFrameReferenceEnabled = true;
    mapBeforeGuideOptions.adoptGuideFrameReference = true;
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
    mapRescueGuideOptions.adoptMapProjectiveReference = false;
    mapRescueGuideOptions.allowMapProjectiveReferenceRescue = true;
    mapRescueGuideOptions.guideFrameReferenceEnabled = true;
    mapRescueGuideOptions.adoptGuideFrameReference = true;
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
           TrackingFusionReferenceDecision::AdoptionDisabled);
    assert(mapRescueGuideSurfaceMap.referenceSummary().guideFrameReferenceCount == 1);
    assert(mapRescueGuideSurfaceMap.referenceSummary().mapProjectiveReferenceCount == 0);
    assert(mapRescueGuideSurfaceMap.referenceSummary()
               .mapProjectiveAdoptionDisabledCount == 1);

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
               .mapProjectiveAdoptionDisabledCount == 0);

    PointCloudSurfaceMap guideFrameReferencePointMap;
    PointCloudSurfaceMap guideFrameFusionMap;
    TrackingFusionReferenceOptions guideFrameReferenceOptions;
    guideFrameReferenceOptions.meshPatchReferenceEnabled = false;
    guideFrameReferenceOptions.tsdfRaycastReferenceEnabled = false;
    guideFrameReferenceOptions.mapProjectiveReferenceEnabled = false;
    guideFrameReferenceOptions.adoptGuideFrameReference = true;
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
    guidePointMapDominatedOptions.meshPatchReferenceEnabled = false;
    guidePointMapDominatedOptions.tsdfRaycastReferenceEnabled = false;
    guidePointMapDominatedOptions.mapProjectiveReferenceEnabled = false;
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
    tsdfRaycastOptions.meshPatchReferenceEnabled = false;
    tsdfRaycastOptions.guideFrameReferenceEnabled = false;
    tsdfRaycastOptions.mapProjectiveReferenceEnabled = false;
    tsdfRaycastOptions.adoptTsdfRaycastReference = true;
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
    tsdfRawGateOptions.meshPatchReferenceEnabled = false;
    tsdfRawGateOptions.guideFrameReferenceEnabled = false;
    tsdfRawGateOptions.mapProjectiveReferenceEnabled = false;
    tsdfRawGateOptions.adoptTsdfRaycastReference = false;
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
    TrackingFusionReferenceOptions tsdfExplicitAdoptionOptions =
        tsdfRawGateOptions;
    tsdfExplicitAdoptionOptions.maxTsdfRaycastReferenceOverlapDropFromPointMap =
        1.0;
    TrackingFusionSurfaceMap tsdfDefaultNoRescueFusionSurfaceMap(
        fixedWeakPointMap,
        fixedTsdfMap,
        meshReferenceEligibility,
        tsdfExplicitAdoptionOptions);
    auto tsdfDefaultNoRescueReference =
        tsdfDefaultNoRescueFusionSurfaceMap.buildReference(tsdfRawGateRequest);
    assert(tsdfDefaultNoRescueReference);
    const auto& tsdfDefaultNoRescueDiagnostic =
        tsdfDefaultNoRescueFusionSurfaceMap.referenceFrameDiagnostics().back();
    assert(tsdfDefaultNoRescueDiagnostic.tsdfRaycastDecision ==
           TrackingFusionReferenceDecision::AdoptionDisabled);
    assert(tsdfDefaultNoRescueDiagnostic.selectedCandidate ==
           TrackingFusionReferenceCandidate::PointMap);
    assert(tsdfDefaultNoRescueFusionSurfaceMap.referenceSummary()
               .tsdfRaycastAdoptionDisabledCount == 1);
    assert(tsdfDefaultNoRescueFusionSurfaceMap.referenceSummary()
               .tsdfRaycastReferenceCount == 0);

    TrackingFusionReferenceOptions tsdfOptInRescueOptions =
        tsdfExplicitAdoptionOptions;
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
    particlePoseOptions.enableLegacyParticleFallback = true;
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
    trackingOnlyPoseOptions.enableTrackingOnlyPriorChain = true;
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
    noLkPriorRequest.enableLkCandidate = false;
    noLkPriorRequest.allowParticleFallback = false;
    auto noLkSecondPrior = noLkSequentialPrior.estimate(noLkPriorRequest);
    assert(noLkSecondPrior);
    assert(noLkSecondPrior.value.size() == 1);
    assert(noLkSecondPrior.value.front().source ==
           MotionPriorSource::ConstantVelocity);
    assert(noLkPriorPoseProvider.summary().lkAcceptedFrameCount == 0);
    assert(noLkPriorPoseProvider.summary().constantVelocityFallbackFrameCount == 1);

    ConstantVelocityMotionPriorEstimator primaryPrior;
    LkMotionPriorEstimatorOptions diagnosticLkOptions;
    diagnosticLkOptions.poseProviderOptions = poseOptions;
    diagnosticLkOptions.diagnosticOnly = true;
    LkMotionPriorEstimator diagnosticLkPrior(diagnosticLkOptions);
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
    icpOptions.enablePclGicp = true;
    icpOptions.adoptPclGicp = false;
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
    guardedIcpOptions.adoptPclGicpRecovery = false;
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
    groundedRecoveryOptions.adoptGroundedLargeUpdateRecovery = true;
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
    pclRecoveryOptions.adoptPclGicpRecovery = true;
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
    projectiveOptions.enableLegacyProjectiveGuideAlignment = true;
    projectiveOptions.adoptLegacyProjectiveGuideAlignment = true;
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
    projectiveOptions.enablePclGicp = false;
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
    orderedReferenceIcpOptions.enableLegacyProjectiveGuideAlignment = false;
    orderedReferenceIcpOptions.adoptLegacyProjectiveGuideAlignment = false;
    orderedReferenceIcpOptions.enableOrderedReferenceIcp = true;
    orderedReferenceIcpOptions.adoptOrderedReferenceIcp = true;
    orderedReferenceIcpOptions.enableLegacyIcpReferenceAlignment = false;
    orderedReferenceIcpOptions.adoptLegacyIcpReferenceAlignment = false;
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

    PriorPoseFineAlignerOptions legacyIcpReferenceOptions = projectiveOptions;
    legacyIcpReferenceOptions.enableLegacyProjectiveGuideAlignment = false;
    legacyIcpReferenceOptions.adoptLegacyProjectiveGuideAlignment = false;
    legacyIcpReferenceOptions.enableLegacyIcpReferenceAlignment = true;
    legacyIcpReferenceOptions.adoptLegacyIcpReferenceAlignment = true;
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
    PointCloudSurfaceMap legacyIcpAdoptionMap;
    SurfaceMapIntegrationRequest legacyIcpAdoptionMapIntegrate;
    legacyIcpAdoptionMapIntegrate.frame = &legacyIcpReferenceFrame.frame;
    legacyIcpAdoptionMapIntegrate.frameToMapPose = Eigen::Matrix4f::Identity();
    legacyIcpAdoptionMapIntegrate.poseValid = true;
    auto legacyIcpAdoptionMapUpdate =
        legacyIcpAdoptionMap.integrate(legacyIcpAdoptionMapIntegrate);
    assert(legacyIcpAdoptionMapUpdate);
    SurfaceMapReferenceRequest legacyIcpAdoptionReferenceRequest;
    legacyIcpAdoptionReferenceRequest.frameId =
        legacyIcpCurrentFrame.frame.frameId();
    auto legacyIcpAdoptionReference =
        legacyIcpAdoptionMap.buildReference(legacyIcpAdoptionReferenceRequest);
    assert(legacyIcpAdoptionReference);
    AlignmentRequest legacyIcpAdoptionRequest;
    legacyIcpAdoptionRequest.frameId = legacyIcpCurrentFrame.frame.frameId();
    legacyIcpAdoptionRequest.frame = &legacyIcpCurrentFrame.frame;
    legacyIcpAdoptionRequest.reference =
        legacyIcpAdoptionReference.value.reference;
    legacyIcpAdoptionRequest.reference.source = ReferenceSource::TsdfRaycast;
    legacyIcpAdoptionRequest.reference.orderedReferenceFrame =
        &legacyIcpReferenceFrame.frame;
    legacyIcpAdoptionRequest.reference.orderedReferencePose =
        Eigen::Matrix4f::Identity();
    legacyIcpAdoptionRequest.reference.orderedReferencePoseValid = true;
    legacyIcpAdoptionRequest.initialPose = Eigen::Matrix4f::Identity();
    legacyIcpAdoptionRequest.initialPose(0, 3) =
        legacyIcpCurrentToReference.x();
    legacyIcpAdoptionRequest.initialPose(1, 3) =
        legacyIcpCurrentToReference.y();
    legacyIcpAdoptionRequest.initialPose(2, 3) =
        legacyIcpCurrentToReference.z() + 0.20F;
    legacyIcpAdoptionRequest.initialPoseValid = true;
    legacyIcpAdoptionRequest.lastAcceptedPose = Eigen::Matrix4f::Identity();
    legacyIcpAdoptionRequest.lastAcceptedPoseValid = true;
    legacyIcpAdoptionRequest.priorSource = MotionPriorSource::ParticleFallback;
    legacyIcpAdoptionRequest.referenceSource = ReferenceSource::TsdfRaycast;
    legacyIcpAdoptionRequest.initialConfidence = 0.5;
    legacyIcpAdoptionRequest.initialResidual = 0.05;
    legacyIcpAdoptionRequest.initialOverlap = 0.10;
    legacyIcpAdoptionRequest.initialCorrespondenceCount = 16;
    PriorPoseFineAlignerOptions legacyIcpAdoptionOptions;
    legacyIcpAdoptionOptions.enableLegacyProjectiveGuideAlignment = false;
    legacyIcpAdoptionOptions.adoptLegacyProjectiveGuideAlignment = false;
    legacyIcpAdoptionOptions.enableLegacyIcpReferenceAlignment = true;
    legacyIcpAdoptionOptions.adoptLegacyIcpReferenceAlignment = true;
    legacyIcpAdoptionOptions.legacyIcpIterations = 1;
    legacyIcpAdoptionOptions.legacyIcpFixedIterations = 0;
    legacyIcpAdoptionOptions.legacyIcpDistanceMm =
        Eigen::Vector2f(5.0F, 5.0F);
    legacyIcpAdoptionOptions.legacyIcpResidualThresholdMm = 1000.0F;
    legacyIcpAdoptionOptions.legacyIcpResidualThresholdMaxMm = 1000.0F;
    legacyIcpAdoptionOptions.legacyIcpRataRay =
        Eigen::Vector2f(0.01F, 0.01F);
    legacyIcpAdoptionOptions.legacyIcpRataRayMax = 0.01F;
    legacyIcpAdoptionOptions.legacyIcpViewBoxMm =
        Eigen::Vector2f(200.0F, 200.0F);
    legacyIcpAdoptionOptions.legacyIcpUseBoxDepth = false;
    legacyIcpAdoptionOptions.legacyParticleReferenceSampleX = 1;
    legacyIcpAdoptionOptions.legacyParticleReferenceSampleY = 1;
    legacyIcpAdoptionOptions.maxPoseUpdateTranslationMm = 20.0;
    legacyIcpAdoptionOptions.maxPoseUpdateRotationRad = 1.0;
    PriorPoseFineAligner legacyIcpAdoptionAligner(
        legacyIcpAdoptionOptions);
    auto legacyIcpAdoptionResult =
        legacyIcpAdoptionAligner.align(legacyIcpAdoptionRequest);
    assert(legacyIcpAdoptionResult);
    assert(legacyIcpAdoptionResult.value.legacyIcpAttempted);
    assert(legacyIcpAdoptionResult.value.legacyIcpUsed);
    assert(!legacyIcpAdoptionResult.value.legacyIcpFailed);
    assert(legacyIcpAdoptionResult.value.legacyIcpCandidateValid);
    assert(legacyIcpAdoptionResult.value.correspondenceCount ==
           legacyIcpAdoptionResult.value.legacyIcpCandidateCorrespondenceCount);
    assert(legacyIcpAdoptionResult.value.legacyIcpMovingValidCount ==
           legacyIcpCurrentFrame.frame.extent().width *
               legacyIcpCurrentFrame.frame.extent().height);
    assert(legacyIcpAdoptionAligner.summary().legacyIcpCandidateCount == 1);
    assert(legacyIcpAdoptionAligner.summary().legacyIcpCount == 1);
    assert(legacyIcpAdoptionAligner.frameDiagnostics().back().legacyIcpUsed);

    PointImage nativeLegacyIcpReference =
        makeLegacyPointImageFromTestFrame(legacyIcpReferenceFrame);
    SurfaceFrame invalidOrderedNativeReferenceFrame;
    AlignmentRequest nativeLegacyIcpRequest = legacyIcpAdoptionRequest;
    nativeLegacyIcpRequest.reference.orderedReferenceFrame =
        &invalidOrderedNativeReferenceFrame;
    nativeLegacyIcpRequest.reference.nativeReferenceView =
        &nativeLegacyIcpReference;
    nativeLegacyIcpRequest.reference.nativeReferenceViewKind =
        ReferenceNativeViewKind::LegacyPointImage;
    PriorPoseFineAligner nativeLegacyIcpAligner(legacyIcpAdoptionOptions);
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
        legacyIcpAdoptionOptions);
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
        legacyIcpAdoptionOptions;
    SurfaceFrame invalidOrderedReferenceFrame;
    AlignmentRequest legacyIcpAuthoritativeFailureRequest =
        legacyIcpAdoptionRequest;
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

    TestOrderedSurfaceFrame pipelineFrame0;
    TestOrderedSurfaceFrame pipelineFrame1;
    buildShiftedLkSurfaceFrame(pipelineFrame0,
                               301,
                               48,
                               48,
                               0,
                               Eigen::Vector3f::Zero());
    buildShiftedLkSurfaceFrame(pipelineFrame1,
                               302,
                               48,
                               48,
                               2,
                               currentToPreviousTranslation);
    PassThroughPreprocessStage concretePreprocess;
    StaticFrameQualityEvaluator concreteQuality;
    PointCloudSurfaceMap concreteMap;
    SurfaceMapReferenceProvider concreteReference(concreteMap);
    SequentialSurfacePoseProvider concretePoseProvider(poseOptions);
    SequentialMotionPriorEstimator concretePrior(concretePoseProvider);
    HighestConfidencePoseInitializer concreteInitializer;
    PriorPoseFineAlignerOptions concreteAlignerOptions;
    concreteAlignerOptions.fallbackToPointToPoint = true;
    PriorPoseFineAligner concreteAligner(concreteAlignerOptions);
    SurfacePoseValidator concreteValidator;
    NullReLOCAdapter concreteReloc;
    InMemoryFrameHistory concreteHistory;
    HistoryStateCommitStage concreteCommit(concreteHistory);
    NullTrackingMetricsSink concreteMetrics;
    NullResultPublisher concretePublisher;
    OptimizationScheduler concreteScheduler;
    BasicTrackingPipeline concretePipeline(concretePreprocess,
                                           concreteQuality,
                                           concreteReference,
                                           nullCoarseAligner,
                                           concretePrior,
                                           concreteInitializer,
                                           concreteAligner,
                                           concreteValidator,
                                           concreteReloc,
                                           concreteCommit,
                                           concreteMetrics,
                                           concretePublisher,
                                           concreteScheduler,
                                           &concreteMap);
    TrackingPipelineInput concreteInput;
    concreteInput.frame = &pipelineFrame0.frame;
    concreteInput.context = context;
    auto concreteFirstFrame = concretePipeline.process(concreteInput);
    assert(concreteFirstFrame);
    assert(concreteFirstFrame.value.completed);
    assert(concreteHistory.size() == 1);
    assert(concreteMap.integratedFrameCount() == 1);
    assert(hasStageStatus(concreteFirstFrame.value.stageStatuses,
                          TrackingPipelineStage::MapUpdate,
                          TrackingStatusCode::Ok));
    concreteInput.frame = &pipelineFrame1.frame;
    auto concreteSecondFrame = concretePipeline.process(concreteInput);
    assert(concreteSecondFrame);
    assert(concreteSecondFrame.value.completed);
    assert(concreteHistory.size() == 2);
    assert(concreteMap.integratedFrameCount() == 2);
    assert(concreteScheduler.eventCount() == 2);
    assert(concreteMetrics.frameSummaryCount() == 2);
    assert(concretePublisher.publishCount() == 2);
    assert(concreteSecondFrame.value.decision.poseValid);
    assert(std::abs(concreteSecondFrame.value.decision.pose(0, 3) -
                    currentToPreviousTranslation.x()) < 0.35F);
    assert(concreteAligner.summary().alignmentCount == 2);
    assert(concreteAligner.summary().bootstrapCount == 1);
    assert(concreteAligner.summary().refinedCount == 1);

    TestOrderedSurfaceFrame recoveryFrame0;
    TestOrderedSurfaceFrame recoveryFrame1;
    buildShiftedLkSurfaceFrame(recoveryFrame0,
                               303,
                               48,
                               48,
                               0,
                               Eigen::Vector3f::Zero());
    buildShiftedLkSurfaceFrame(recoveryFrame1,
                               304,
                               48,
                               48,
                               0,
                               Eigen::Vector3f::Zero());
    AcceptingReferenceProvider recoveryReference;
    recoveryReference.supportsLargeUpdateRecovery = true;
    AcceptingMotionPriorEstimator recoveryPrior;
    AcceptingPoseInitializer recoveryInitializer;
    GroundedLargeUpdateFineAligner recoveryAligner;
    SurfacePoseValidatorOptions recoveryValidatorOptions;
    recoveryValidatorOptions.minConfidence = 0.10;
    recoveryValidatorOptions.minOverlap = 0.20;
    recoveryValidatorOptions.minCorrespondenceCount = 8;
    recoveryValidatorOptions.maxResidualMm = 1.0;
    recoveryValidatorOptions.maxPoseUpdateTranslationMm = 4.0;
    recoveryValidatorOptions.maxUngroundedReferencePoseUpdateTranslationMm = 2.5;
    recoveryValidatorOptions.maxUngroundedReferencePoseUpdateRotationRad = 0.20;
    recoveryValidatorOptions.maxGroundedReferencePoseUpdateTranslationMm = 16.0;
    recoveryValidatorOptions.maxGroundedReferencePoseUpdateRotationRad = 0.50;
    SurfacePoseValidator recoveryValidator(recoveryValidatorOptions);
    PointCloudSurfaceMap recoveryReferenceMap;
    PointCloudSurfaceMap recoveryFusionBackend;
    FusionEligibilityOptions recoveryFusionOptions;
    recoveryFusionOptions.minValidPointCount = 0U;
    recoveryFusionOptions.minCorrespondenceCount = 8;
    recoveryFusionOptions.minOverlap = 0.20;
    recoveryFusionOptions.maxResidualMm = 1.0;
    recoveryFusionOptions.maxPoseUpdateTranslationMm = 4.0;
    recoveryFusionOptions.maxPoseUpdateRotationRad = 0.20;
    recoveryFusionOptions.allowLargePoseUpdateRecovery = true;
    recoveryFusionOptions.maxLargePoseUpdateRecoveryStepFromLastFusionMm = 16.0;
    TrackingFusionSurfaceMap recoverySurfaceMap(recoveryReferenceMap,
                                                recoveryFusionBackend,
                                                recoveryFusionOptions);
    BasicTrackingPipeline recoveryPipeline(concretePreprocess,
                                           concreteQuality,
                                           recoveryReference,
                                           nullCoarseAligner,
                                           recoveryPrior,
                                           recoveryInitializer,
                                           recoveryAligner,
                                           recoveryValidator,
                                           concreteReloc,
                                           concreteCommit,
                                           concreteMetrics,
                                           concretePublisher,
                                           concreteScheduler,
                                           &recoverySurfaceMap);
    TrackingPipelineInput recoveryInput;
    recoveryInput.context = context;
    recoveryInput.frame = &recoveryFrame0.frame;
    auto recoveryFirstFrame = recoveryPipeline.process(recoveryInput);
    assert(recoveryFirstFrame);
    assert(recoveryFirstFrame.value.decision.type == TrackingDecisionType::Accepted);
    assert(recoverySurfaceMap.fusionEligibilitySummary().eligibleCount == 1);
    assert(recoveryFusionBackend.integratedFrameCount() == 1);
    recoveryInput.frame = &recoveryFrame1.frame;
    auto recoverySecondFrame = recoveryPipeline.process(recoveryInput);
    assert(recoverySecondFrame);
    assert(recoverySecondFrame.value.decision.type == TrackingDecisionType::Accepted);
    assert(recoverySecondFrame.value.decision.largeUpdateRecoveryUsed);
    assert(recoverySurfaceMap.fusionEligibilitySummary().largePoseUpdateRecoveryCount == 1);
    assert(recoverySurfaceMap.fusionEligibilitySummary().skippedCount == 0);
    assert(recoveryFusionBackend.integratedFrameCount() == 2);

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

    PointCloudSurfaceMap nativeCachePointMap;
    CountingSurfaceMap nativeCacheTrackingMap;
    CountingSurfaceMap nativeCacheFinalFusionMap;
    CountingSurfaceMap nativeCacheRecoveryMap;
    nativeCacheTrackingMap.backendKindValue =
        SurfaceMapBackendKind::LegacyOctreeTsdf;
    nativeCacheFinalFusionMap.backendKindValue =
        SurfaceMapBackendKind::LegacyOctreeTsdf;
    nativeCacheRecoveryMap.backendKindValue =
        SurfaceMapBackendKind::LegacyOctreeTsdf;
    FusionEligibilityOptions nativeCacheEligibility;
    nativeCacheEligibility.minValidPointCount = 1U;
    nativeCacheEligibility.minValidRatio = 0.0;
    nativeCacheEligibility.requireFineAlignmentAfterBootstrap = false;
    nativeCacheEligibility.requireStableAlignmentAfterBootstrap = false;
    nativeCacheEligibility.minOverlap = 0.0;
    nativeCacheEligibility.minCorrespondenceCount = 1;
    TrackingReferenceSurfaceMapServiceOptions nativeCacheOptions;
    nativeCacheOptions.updatePointMapInHotPath = false;
    nativeCacheOptions.updateTrackingMapInHotPath = false;
    nativeCacheOptions.preferTrackingMapForFinalMesh = true;
    nativeCacheOptions.retainAcceptedFramesForFinalMesh = true;
    nativeCacheOptions.flushAcceptedFrameJournalForFinalMesh = true;
    nativeCacheOptions.nativeReferenceJournalWarmFrameCount = 2;
    TrackingReferenceSurfaceMapService nativeCacheService(
        nativeCachePointMap,
        nativeCacheTrackingMap,
        nativeCacheFinalFusionMap,
        nativeCacheEligibility,
        nativeCacheOptions,
        nullptr,
        &nativeCacheRecoveryMap);
    std::vector<TestOrderedSurfaceFrame> nativeCacheFrames(6);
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
        TrackingReferenceUpdateRequest nativeCacheUpdate;
        nativeCacheUpdate.mapRequest = nativeCacheMapRequest;
        nativeCacheUpdate.poseAccepted = true;
        nativeCacheUpdate.fusionEligible = true;
        auto update = nativeCacheService.updateAcceptedFrame(nativeCacheUpdate);
        assert(update);
    }
    assert(nativeCacheTrackingMap.integrateCount == 0);
    assert(nativeCacheRecoveryMap.integrateCount == 0);
    SurfaceMapReferenceRequest nativeCacheReferenceRequest;
    nativeCacheReferenceRequest.frameId = 800;
    nativeCacheReferenceRequest.frame = &nativeCacheFrames[4].frame;
    nativeCacheReferenceRequest.referenceSource = ReferenceSource::TsdfRaycast;
    nativeCacheReferenceRequest.requireNativeLegacyReference = true;
    auto nativeCacheReference0 =
        nativeCacheService.acquireReference(nativeCacheReferenceRequest);
    assert(nativeCacheReference0);
    assert(nativeCacheRecoveryMap.integrateCount == 2);
    assert(nativeCacheRecoveryMap.integratedFrameIds[0] == 703);
    assert(nativeCacheRecoveryMap.integratedFrameIds[1] == 704);
    assert(nativeCacheRecoveryMap.buildReferenceCount == 1);
    assert(nativeCacheRecoveryMap.lastRequireNativeLegacyReference);
    assert(nativeCacheTrackingMap.integrateCount == 0);
    auto nativeCacheReference1 =
        nativeCacheService.acquireReference(nativeCacheReferenceRequest);
    assert(nativeCacheReference1);
    assert(nativeCacheRecoveryMap.integrateCount == 2);
    assert(nativeCacheRecoveryMap.buildReferenceCount == 2);
    assert(nativeCacheService.stats().nativeReferenceCacheHitCount == 1);
    assert(nativeCacheService.stats().nativeReferenceJournalReplayAttemptCount ==
           1);
    assert(nativeCacheService.stats().nativeReferenceJournalReplaySuccessCount ==
           1);
    assert(nativeCacheService.stats().nativeReferenceJournalReplayFrameCount ==
           2);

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
    TrackingReferenceUpdateRequest nativeCacheTailUpdate;
    nativeCacheTailUpdate.mapRequest = nativeCacheTailRequest;
    nativeCacheTailUpdate.poseAccepted = true;
    nativeCacheTailUpdate.fusionEligible = true;
    auto tailUpdate = nativeCacheService.updateAcceptedFrame(nativeCacheTailUpdate);
    assert(tailUpdate);
    auto nativeCacheReference2 =
        nativeCacheService.acquireReference(nativeCacheReferenceRequest);
    assert(nativeCacheReference2);
    assert(nativeCacheRecoveryMap.integrateCount == 3);
    assert(nativeCacheRecoveryMap.integratedFrameIds[2] == 705);
    assert(nativeCacheTrackingMap.integrateCount == 0);
    assert(nativeCacheService.stats().nativeReferenceJournalReplayAttemptCount ==
           2);
    assert(nativeCacheService.stats().nativeReferenceJournalReplayFrameCount ==
           3);

    auto nativeCacheFinalMesh = nativeCacheService.extractFinalMesh();
    assert(nativeCacheFinalMesh);
    assert(nativeCacheTrackingMap.integrateCount == 6);
    assert(nativeCacheTrackingMap.extractMeshCount == 1);
    assert(nativeCacheService.stats().finalMeshJournalFlushAttemptCount == 1);
    assert(nativeCacheService.stats().finalMeshJournalFlushSuccessCount == 1);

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
    legacyOptions.enableDepthRangeFilter = true;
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
        highGateReferenceOptions.meshPatchReferenceEnabled = false;
        highGateReferenceOptions.guideFrameReferenceEnabled = false;
        highGateReferenceOptions.mapProjectiveReferenceEnabled = false;
        highGateReferenceOptions.tsdfRaycastReferenceEnabled = true;
        highGateReferenceOptions.adoptTsdfRaycastReference = false;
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
    rescueOptions.meshPatchReferenceEnabled = false;
    rescueOptions.tsdfRaycastReferenceEnabled = true;
    rescueOptions.adoptTsdfRaycastReference = false;
    rescueOptions.allowTsdfRaycastReferenceRescue = true;
    rescueOptions.requirePredictedPoseForTsdfRaycastReference = true;
    rescueOptions.minTsdfRaycastReferenceValidCount = 1;
    rescueOptions.minTsdfRaycastReferenceOverlap = 0.10;
    rescueOptions.mapProjectiveReferenceEnabled = false;
    rescueOptions.guideFrameReferenceEnabled = false;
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
    assert(tsdfRescueMap.referenceSummary().tsdfRaycastAdoptionDisabledCount == 0);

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
    assert(tsdfNoRescueMap.referenceSummary().tsdfRaycastAdoptionDisabledCount == 1);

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

    auto legacyFusionMesh = legacyFusionBackend.extractMesh();
    assert(legacyFusionMesh);
    assert(legacyFusionMesh.value.backendKind == SurfaceMapBackendKind::LegacyOctreeTsdf);
    assert(legacyFusionMesh.value.integratedFrameCount ==
           legacyFusionBackend.stats().integratedFrameCount);

    LegacyOctreeTsdfBackendOptions consistencyOptions;
    consistencyOptions.treeDepth = 10;
    consistencyOptions.pointDisMm = 0.5F;
    consistencyOptions.codeNum = 1;
    consistencyOptions.enableDepthRangeFilter = true;
    consistencyOptions.minDepthMm = 20.0F;
    consistencyOptions.maxDepthMm = 30.0F;
    consistencyOptions.enableFrameConsistencyFilter = true;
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

    return 0;
}
