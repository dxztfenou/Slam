#include "TrackingV3/Runtime/TrackingV3Runtime.h"

#include "CommonParameter.h"
#include "Log.h"
#include "TrackingV3/Fcgf/FcgfJson.h"
#include "TrackingV3/Optimization/BatchEndLoopClosure.h"
#include "TrackingV3/Runtime/TrackingV3SessionFactory.h"
#include "TrackingV3/Surface/SurfaceFrame.h"

#include <Eigen/Geometry>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <optional>
#include <opencv2/core.hpp>
#include <stdexcept>
#include <utility>

namespace {

aidite::slam::tracking_v3::TrackingV3RealtimeMeshOptions
LoadTrackingV3RealtimeMeshOptions(
    const aidite::slam::tracking_v3::TrackingV3Config& config)
{
    aidite::slam::tracking_v3::TrackingV3RealtimeMeshOptions options;
    const auto* trackingV3 = config.trackingV3();
    if (trackingV3 == nullptr) {
        return options;
    }
    if (!trackingV3->contains("slamInterfaceRealtimeMesh") ||
        !(*trackingV3)["slamInterfaceRealtimeMesh"].is_object()) {
        return options;
    }

    const auto& realtimeMesh = (*trackingV3)["slamInterfaceRealtimeMesh"];
    if (realtimeMesh.contains("enabled") &&
        realtimeMesh["enabled"].is_boolean()) {
        options.enabled = realtimeMesh["enabled"].get<bool>();
    }
    if (realtimeMesh.contains("incremental") && realtimeMesh["incremental"].is_boolean()) {
        options.incremental = realtimeMesh["incremental"].get<bool>();
    }
    if (realtimeMesh.contains("intervalAcceptedFrames") &&
        realtimeMesh["intervalAcceptedFrames"].is_number_integer()) {
        options.intervalAcceptedFrames =
            std::max(realtimeMesh["intervalAcceptedFrames"].get<int>(), 1);
    }
    if (realtimeMesh.contains("minIntegratedFrames") &&
        realtimeMesh["minIntegratedFrames"].is_number_integer()) {
        options.minIntegratedFrames =
            std::max(realtimeMesh["minIntegratedFrames"].get<int>(), 1);
    }
    if (realtimeMesh.contains("snapshotChunkId") &&
        realtimeMesh["snapshotChunkId"].is_number_integer()) {
        options.snapshotChunkId = realtimeMesh["snapshotChunkId"].get<int>();
    }
    return options;
}

aidite::slam::tracking_v3::SurfaceCameraModel CameraModelFromCommon(
    const CommonParameter& common)
{
    const CameraInParam& camera = common.get_camPar();
    aidite::slam::tracking_v3::SurfaceCameraModel model;
    model.fx = camera.get_fx();
    model.fy = camera.get_fy();
    model.cx = camera.get_cx();
    model.cy = camera.get_cy();
    model.valid = model.fx > 0.0 && model.fy > 0.0;
    return model;
}

struct TrackingV3FramePayload {
    cv::Mat depth;
    cv::Mat normal;
    cv::Mat color;
    cv::Mat mask;
    std::vector<unsigned char> validity;
    std::vector<unsigned char> colorsRgb;
};

bool IsValidXyz(const cv::Vec3f& xyz)
{
    return std::isfinite(xyz[0]) && std::isfinite(xyz[1]) &&
        std::isfinite(xyz[2]) && xyz[2] > 0.0f;
}

cv::Mat EstimateOrderedNormals(const cv::Mat& xyz,
    const std::vector<unsigned char>& validity, float maxNeighborDistanceMm)
{
    cv::Mat normals = cv::Mat::zeros(xyz.size(), CV_32FC3);
    const float maxDistanceSquared = maxNeighborDistanceMm * maxNeighborDistanceMm;
    for (int v = 0; v < xyz.rows; ++v) {
        auto* normalRow = normals.ptr<cv::Vec3f>(v);
        for (int u = 0; u < xyz.cols; ++u) {
            if (validity[static_cast<std::size_t>(v) * xyz.cols + u] == 0U) {
                continue;
            }
            const cv::Vec3f point = xyz.ptr<cv::Vec3f>(v)[u];
            const auto step = [&](int x, int y) -> cv::Vec3f {
                if (x < 0 || x >= xyz.cols || y < 0 || y >= xyz.rows ||
                    validity[static_cast<std::size_t>(y) * xyz.cols + x] == 0U) {
                    return {};
                }
                const cv::Vec3f delta = xyz.ptr<cv::Vec3f>(y)[x] - point;
                return delta.dot(delta) <= maxDistanceSquared ? delta : cv::Vec3f{};
            };
            const auto dx = step(u + 1, v) - step(u - 1, v);
            const auto dy = step(u, v + 1) - step(u, v - 1);
            auto normal = dx.cross(dy);
            const float lengthSquared = normal.dot(normal);
            if (lengthSquared > 1.0e-12f) {
                // The normal faces the scanner in camera coordinates.
                const float sign = normal.dot(point) > 0.0f ? -1.0f : 1.0f;
                normalRow[u] = normal * (sign / std::sqrt(lengthSquared));
            }
        }
    }
    return normals;
}

bool BuildTrackingV3Frame(std::shared_ptr<TrackingV3FramePayload>& payload,
    aidite::slam::tracking_v3::SurfaceFrame& surfaceFrame,
    cv::Mat& imgDepth,
    cv::Mat& imgColor,
    cv::Mat& imgNorm,
    cv::Mat& imgMask,
    int id,
    const CommonParameter& common,
    const aidite::slam::tracking_v3::SurfaceFrameIslandFilterOptions& islandOptions,
    std::chrono::nanoseconds& islandTime)
{
    using namespace aidite::slam::tracking_v3;

    payload = std::make_shared<TrackingV3FramePayload>();
    auto& frame = *payload;

    const bool hasInputNormals = !imgNorm.empty();
    if (imgDepth.empty() || imgColor.empty()) {
        LogWarn("TRACKING_V3_INTERFACE_FRAME_REJECT frameId={} reason=empty_input", id);
        return false;
    }
    if (imgDepth.type() != CV_32FC3 || (hasInputNormals && imgNorm.type() != CV_32FC3) ||
        imgColor.type() != CV_8UC3) {
        LogWarn("TRACKING_V3_INTERFACE_FRAME_REJECT frameId={} reason=unsupported_mat_type depthType={} normalType={} colorType={}",
            id, imgDepth.type(), imgNorm.type(), imgColor.type());
        return false;
    }
    if ((hasInputNormals && imgDepth.size() != imgNorm.size()) ||
        imgDepth.size() != imgColor.size()) {
        LogWarn("TRACKING_V3_INTERFACE_FRAME_REJECT frameId={} reason=extent_mismatch", id);
        return false;
    }

    frame.depth = imgDepth.clone();
    frame.color = imgColor.clone();
    if (!imgMask.empty() && imgMask.type() == CV_8UC1 &&
        imgMask.rows == imgDepth.rows && imgMask.cols == imgDepth.cols) {
        frame.mask = imgMask.clone();
    }

    const int rows = frame.depth.rows;
    const int cols = frame.depth.cols;
    const std::size_t pixelCount =
        static_cast<std::size_t>(rows) * static_cast<std::size_t>(cols);
    frame.validity.assign(pixelCount, 0);
    frame.colorsRgb.assign(pixelCount * 3U, 0);

    std::size_t rawValidCount = 0;
    for (int v = 0; v < rows; ++v) {
        const auto* depthRow = frame.depth.ptr<cv::Vec3f>(v);
        const auto* colorRow = frame.color.ptr<cv::Vec3b>(v);
        auto* validRow = frame.validity.data() +
            static_cast<std::size_t>(v) * static_cast<std::size_t>(cols);
        auto* rgbRow = frame.colorsRgb.data() +
            static_cast<std::size_t>(v) * static_cast<std::size_t>(cols) * 3U;
        for (int u = 0; u < cols; ++u) {
            validRow[u] = IsValidXyz(depthRow[u]) ? 1U : 0U;
            if (validRow[u] != 0U) {
                ++rawValidCount;
            }
            const cv::Vec3b& bgr = colorRow[u];
            const std::size_t base = static_cast<std::size_t>(u) * 3U;
            rgbRow[base] = bgr[2];
            rgbRow[base + 1U] = bgr[1];
            rgbRow[base + 2U] = bgr[0];
        }
    }

    SurfaceFrameIslandFilterInput islandInput;
    islandInput.positions = reinterpret_cast<const float*>(frame.depth.ptr<cv::Vec3f>(0));
    islandInput.width = cols;
    islandInput.height = rows;
    islandInput.positionChannels = 3;
    islandInput.validity = frame.validity.data();
    islandInput.validityChannels = 1;
    islandInput.options = islandOptions;
    const auto islandStart = std::chrono::steady_clock::now();
    const auto islandResult = filterSurfaceFrameIslands(islandInput);
    islandTime = std::chrono::steady_clock::now() - islandStart;
    if (!islandResult) {
        LogWarn("TRACKING_V3_INTERFACE_FRAME_REJECT frameId={} reason=island_filter_failed code={} detail={}",
            id, static_cast<int>(islandResult.code), islandResult.error.reason);
        return false;
    }
    frame.normal = hasInputNormals ? imgNorm.clone() :
        EstimateOrderedNormals(frame.depth, frame.validity, islandOptions.distanceThresholdMm);

    const SurfaceCameraModel cameraModel = CameraModelFromCommon(common);
    SurfaceFrameDescriptor descriptor;
    descriptor.frameId = id;
    descriptor.timestampNs = static_cast<int64_t>(id) * static_cast<int64_t>(1000000);
    descriptor.extent.width = cols;
    descriptor.extent.height = rows;
    descriptor.extent.packedCount = rows * cols;
    descriptor.camera = cameraModel;
    descriptor.residency = FrameResidency::HostOnly;
    descriptor.source.kind = SurfaceSourceKind::SurfaceTensor;
    descriptor.source.sourceFrame = frame.depth.data;
    descriptor.source.legacyFrame = frame.depth.data;
    descriptor.source.legacyPointImageFrame = nullptr;

    SurfaceStorage storage;
    const auto image3 = SurfaceTensorShape::image(rows, cols, 3);
    const auto image1 = SurfaceTensorShape::image(rows, cols, 1);
    const bool tensorsAttached =
        storage.setTensor(SurfaceTensor::external(
            SurfaceAttributeKey::Positions, SurfaceScalarType::Float32, image3,
            frame.depth.ptr<void>(0), FrameResidency::HostOnly)) == TrackingStatusCode::Ok &&
        storage.setTensor(SurfaceTensor::external(
            SurfaceAttributeKey::Normals, SurfaceScalarType::Float32, image3,
            frame.normal.ptr<void>(0), FrameResidency::HostOnly)) == TrackingStatusCode::Ok &&
        storage.setTensor(SurfaceTensor::external(
            SurfaceAttributeKey::Colors, SurfaceScalarType::UInt8, image3,
            frame.colorsRgb.data(), FrameResidency::HostOnly)) == TrackingStatusCode::Ok &&
        storage.setTensor(SurfaceTensor::external(
            SurfaceAttributeKey::Validity, SurfaceScalarType::UInt8, image1,
            frame.validity.data(), FrameResidency::HostOnly)) == TrackingStatusCode::Ok;
    if (!tensorsAttached) {
        LogWarn("TRACKING_V3_INTERFACE_FRAME_REJECT frameId={} reason=tensor_attach_failed", id);
        return false;
    }
    if (!frame.mask.empty()) {
        (void)storage.setTensor(SurfaceTensor::external(
            SurfaceAttributeKey::Labels, SurfaceScalarType::UInt8, image1,
            frame.mask.ptr<void>(0), FrameResidency::HostOnly));
    }
    auto ownedSurfaceFrame = makeOwnedSurfaceFrame(std::move(descriptor), payload, std::move(storage));
    if (!ownedSurfaceFrame) {
        LogWarn("TRACKING_V3_INTERFACE_FRAME_REJECT frameId={} reason=frame_handle_capture_failed", id);
        return false;
    }

    surfaceFrame = std::move(ownedSurfaceFrame.value);
    LogDebug("TRACKING_V3_INTERFACE_FRAME_BUILT frameId={} rawValid={} filteredValid={} removed={}",
        id, rawValidCount, islandResult.value.outputValidCount,
        islandResult.value.removedPointCount);
    return true;
}

aidite::slam::tracking_v3::SurfaceFrameIslandFilterOptions
MakeIslandFilterOptions(
    const aidite::slam::tracking_v3::TrackingV3Config& config)
{
    return config.islandFilterOptions();
}

bool ShouldEmitTrackingV3RealtimeMeshSnapshot(
    std::size_t acceptedFrameCount,
    const aidite::slam::tracking_v3::TrackingV3RealtimeMeshOptions& options) noexcept
{
    if (!options.enabled || acceptedFrameCount == 0U) {
        return false;
    }
    if (acceptedFrameCount == 1U) {
        return true;
    }
    return acceptedFrameCount %
        static_cast<std::size_t>(options.intervalAcceptedFrames) == 0U;
}

void NormalizeTrackingV3RuntimeMeshVectors(
    aidite::slam::tracking_v3::TrackingV3RuntimeMeshData& mesh)
{
    const auto vertexCount = std::get<0>(mesh).size();
    auto& colors = std::get<1>(mesh);
    auto& normals = std::get<2>(mesh);
    if (colors.size() < vertexCount) {
        colors.resize(vertexCount, Eigen::Vector3f(0.72F, 0.72F, 0.72F));
    }
    if (normals.size() < vertexCount) {
        normals.resize(vertexCount, Eigen::Vector3f(0.0F, 0.0F, 1.0F));
    }
}

aidite::slam::tracking_v3::TrackingV3RuntimeMeshData
BuildTrackingV3RuntimeMeshData(
    aidite::slam::tracking_v3::SurfaceMapMeshResult mesh)
{
    aidite::slam::tracking_v3::TrackingV3RuntimeMeshData out;
    std::get<0>(out) = std::move(mesh.vertices);
    std::get<1>(out) = std::move(mesh.colors);
    std::get<2>(out) = std::move(mesh.normals);
    std::get<3>(out) = std::move(mesh.faces);
    NormalizeTrackingV3RuntimeMeshVectors(out);
    return out;
}

bool HasRuntimeMeshFaces(
    const aidite::slam::tracking_v3::TrackingV3RuntimeMeshData& mesh)
{
    return !std::get<0>(mesh).empty() && !std::get<3>(mesh).empty();
}

} // namespace

namespace aidite::slam::tracking_v3 {

TrackingV3Runtime::TrackingV3Runtime(const CommonParameter& common,
                                     const TrackingV3Config& config)
    : componentGraph(facade, TrackingV3ComponentGraph::makeOptions(common, config))
    , islandFilterOptions(MakeIslandFilterOptions(config))
    , realtimeMeshOptions(LoadTrackingV3RealtimeMeshOptions(config))
    , onlineLoopOptions(config.onlineLoopOptions())
{
    const auto commonConfig = config.root().find("common");
    if (commonConfig != config.root().end() && commonConfig->is_object()) {
        const auto timing = commonConfig->find("pipelineTiming");
        if (timing != commonConfig->end() && timing->is_object()) {
            const auto enabled = timing->find("enable");
            logFrontendFrames = enabled != timing->end() && enabled->is_boolean() && enabled->get<bool>();
        }
    }
    if (const auto* v3 = config.trackingV3()) {
        const auto revisitFcgf = v3->find("revisitFcgf");
        if (revisitFcgf != v3->end() && revisitFcgf->is_object()) {
            try {
                fcgfRevisitOptions = readFcgfOptions(*revisitFcgf);
            } catch (const std::exception& error) {
                LogWarn("TRACKING_V3_REVISIT_FCGF_CONFIG_IGNORED reason={}", error.what());
            }
        }
    }
    if (!fcgfRevisitOptions.has_value()) {
        fcgfRevisitOptions = config.fcgfRelocOptions();
    }
    if (fcgfRevisitOptions) fcgfRevisitOptions->preferHighPriority = false;
    BatchEndLoopClosureOptions onlineBatchOptions;
    onlineBatchOptions.framesPerSubmap = onlineLoopOptions.framesPerSubmap;
    onlineBatchOptions.submapVoxelMm = onlineLoopOptions.submapVoxelMm;
    onlineBatchOptions.fcgfOptions = fcgfRevisitOptions;
    onlineBatchOptions.enableRefusion = false;
    onlineBatchOptions.fastOnlineGeometry = config.fineAlignerOptions().useCudaColoredDirectTsdf;
    onlineLoop = std::make_unique<TrackingV3OnlineLoop>(onlineLoopOptions, std::move(onlineBatchOptions));
    const auto& graphOptions = componentGraph.options();
    const auto& cudaTsdfState = componentGraph.cudaTsdfState();
    const bool cudaRequested = componentGraph.cudaRequested();
    const bool gpuSessionSelected = componentGraph.gpuSessionSelected();
    const bool startupCpuFallback = componentGraph.startupCpuFallback();
    if (!componentGraph.validCudaConfiguration()) {
        throw std::runtime_error(
            "TrackingV3Runtime CUDA session initialization failed");
    }
    if (realtimeMeshOptions.enabled && realtimeMeshOptions.incremental) {
        incrementalRealtimeMesh = componentGraph.trackingReferenceService().enableRealtimeChunks(
            realtimeMeshOptions.intervalAcceptedFrames, realtimeMeshOptions.minIntegratedFrames);
        LogInfo("TRACKING_V3_REALTIME_MESH_MODE incremental={} interval={}",
            incrementalRealtimeMesh, realtimeMeshOptions.intervalAcceptedFrames);
    }
    LogInfo("TRACKING_V3_SESSION_BACKEND requestedGpu={} selectedBackend={} startupStatus={} compiledWithCuda={} available={} allocated={} selectedDevice={} cpuFallbackAtStartup={} fallbackReason={}",
        cudaRequested,
        gpuSessionSelected ? "cuda" : "cpu",
        static_cast<int>(componentGraph.cudaStartupStatus()),
        cudaTsdfState.stats().compiledWithCuda,
        cudaTsdfState.stats().available,
        cudaTsdfState.stats().allocated,
        cudaTsdfState.stats().selectedDevice,
        startupCpuFallback,
        componentGraph.cudaFallbackReason());
    const auto factoryResult = componentGraph.install(
        facade,
        metricsSink,
        resultPublisher,
        optimizationScheduler,
        &metricsSink,
        &resultPublisher);
    if (!factoryResult) {
        throw std::runtime_error(
            "TrackingV3Runtime failed to install tracking pipeline");
    }
    const TrackingStatusCode optimizationModeStatus =
        facade.setOptimizationMode(config.optimizationMode());
    if (optimizationModeStatus != TrackingStatusCode::Ok) {
        throw std::runtime_error(
            "TrackingV3Runtime failed to configure optimization mode");
    }
    optimizationScheduler.setDeferRoutineRevisits(config.deferRoutineRevisits());
    optimizationScheduler.setOnlineLoopOwnsContinuous(onlineLoopOptions.enabled);
    LogInfo("TRACKING_V3_GLOBAL_OPTIMIZATION mode={} deferRoutineRevisits={}",
        static_cast<int>(config.optimizationMode()), config.deferRoutineRevisits());
    pipeline = factoryResult.value.pipeline;
    context = componentGraph.sessionComputeContext();
    const auto& referenceOptions = componentGraph.surfaceMap().referenceOptions();
    LogInfo("TRACKING_V3_INTERFACE_REFERENCE_OPTIONS useTsdfRaycastReferenceCandidate={} allowTsdfRaycastReferenceRescue={} useGuideFrameReferenceCandidate={} allowGuideFramePointMapRescue={} allowGuideFrameStaleRestartRecovery={} useMapProjectiveReferenceCandidate={} allowMapProjectiveReferenceRescue={}",
        referenceOptions.useTsdfRaycastReferenceCandidate,
        referenceOptions.allowTsdfRaycastReferenceRescue,
        referenceOptions.useGuideFrameReferenceCandidate,
        referenceOptions.allowGuideFramePointMapRescue,
        referenceOptions.allowGuideFrameStaleRestartRecovery,
        referenceOptions.useMapProjectiveReferenceCandidate,
        referenceOptions.allowMapProjectiveReferenceRescue);
    LogInfo("TRACKING_V3_INTERFACE_POINT_MAP_OPTIONS retainedFrames={} retainedPoints={} indexPoints={} indexPointsPerVoxel={} voxelSizeMm={:.3f} updateFollowsFusionMap={} dedicatedTrackingReferenceTsdfMap={} trackingReferenceTsdfConsistencyFilter={} integrateRoutineCadenceTrackingReferenceMap={}",
        referenceOptions.maxPointMapRetainedFrames,
        referenceOptions.maxPointMapRetainedPoints,
        referenceOptions.maxPointMapSpatialIndexPoints,
        referenceOptions.maxPointMapSpatialIndexPointsPerVoxel,
        referenceOptions.pointMapSpatialIndexVoxelSizeMm,
        referenceOptions.pointMapUpdateFollowsFusionMap,
        referenceOptions.useDedicatedTrackingReferenceTsdfMap,
        referenceOptions.useTrackingReferenceTsdfConsistencyFilter,
        referenceOptions.integrateRoutineCadenceTrackingReferenceMap);
    LogInfo("TRACKING_V3_INTERFACE_PIPELINE_OPTIONS preferTsdfRaycastReference={} retryRecoverableWithTsdfRaycastReference={} retryRecoverableWithLegacyIcpReference={} retryRecoverableWithParticlePrior={} retryParticlePriorBeforeReferenceRescue={} arbitrateAcceptedUngroundedReference={} diagnoseLegacyIcpReferenceForRelocTrigger={} triggerRelocOnSustainedLegacyIcpFailure={} boundFeatureRelocToLostRecoveryEpisode={} legacyIcpFailureRelocThreshold={} legacyIcpFailureRelocMinValidPoints={} dropAcceptedPoseOnRelocFailure={} deferPrimaryCoarseAlignment={} usePrimaryCoarseArbiter={} useNativePrimaryInitializerArbiter={} nativePrimaryInitializerMaxConsecutiveBypassAccepted={} reuseRetainedFrameForMotionPriorNotify={} useLostRecoveryFastReject={} useLostRecoveryLightweightReacquisition={} lostRecoveryLightweightReacquisitionStride={}",
        pipeline->options().preferTsdfRaycastReference,
        pipeline->options().retryRecoverableWithTsdfRaycastReference,
        pipeline->options().retryRecoverableWithLegacyIcpReference,
        pipeline->options().retryRecoverableWithParticlePrior,
        pipeline->options().retryParticlePriorBeforeReferenceRescue,
        pipeline->options().arbitrateAcceptedUngroundedReference,
        pipeline->options().diagnoseLegacyIcpReferenceForRelocTrigger,
        pipeline->options().triggerRelocOnSustainedLegacyIcpFailure,
        pipeline->options().boundFeatureRelocToLostRecoveryEpisode,
        pipeline->options().legacyIcpFailureRelocThreshold,
        pipeline->options().legacyIcpFailureRelocMinValidPoints,
        pipeline->options().dropAcceptedPoseOnRelocFailure,
        pipeline->options().deferPrimaryCoarseAlignment,
        pipeline->options().usePrimaryCoarseArbiter,
        pipeline->options().useNativePrimaryInitializerArbiter,
        pipeline->options().nativePrimaryInitializerMaxConsecutiveBypassAccepted,
        pipeline->options().reuseRetainedFrameForMotionPriorNotify,
        pipeline->options().useLostRecoveryFastReject,
        pipeline->options().useLostRecoveryLightweightReacquisition,
        pipeline->options().lostRecoveryLightweightReacquisitionStride);
    LogInfo("TRACKING_V3_INTERFACE_COARSE_ALIGNER_OPTIONS source={} pointSampleCount={} interDistanceMm={:.3f} interNum={} codeNum={} corrRatio={:.3f} corrDeleteRatio={:.3f} sampleX={} sampleY={} residualConfidenceScaleMm={:.3f} ndtMaxSource={} fcgfMinCorr={}",
        componentGraph.activeCoarseAlignerModeName(),
        graphOptions.coarseAlignerOptions.pointSampleCount,
        graphOptions.coarseAlignerOptions.interDistanceMm,
        graphOptions.coarseAlignerOptions.interNum,
        graphOptions.coarseAlignerOptions.codeNum,
        graphOptions.coarseAlignerOptions.corrRatio,
        graphOptions.coarseAlignerOptions.corrDeleteRatio,
        graphOptions.coarseAlignerOptions.sampleX,
        graphOptions.coarseAlignerOptions.sampleY,
        graphOptions.coarseAlignerOptions.residualConfidenceScaleMm,
        graphOptions.gpuCoarseAlignerOptions.ndt.maxSourcePoints,
        graphOptions.gpuCoarseAlignerOptions.fcgf.minCorrespondences);
    LogInfo("TRACKING_V3_INTERFACE_FINE_ALIGNER_OPTIONS usePclGicp={} pclGicpRequireGroundedReference={} useLegacyProjectiveGuideAlignment={} legacyProjectiveMaxPoseUpdateMm={:.3f} legacyProjectiveMaxPoseUpdateRad={:.6f} legacyProjectiveMaxStepFromLastAcceptedMm={:.3f} legacyProjectiveMaxStepFromLastAcceptedRad={:.6f} legacyProjectiveMaxStepFromLastAcceptedFrameGap={} useLegacyIcpReferenceAlignment={} maxIterations={} maxSourcePoints={} maxCorrespondenceDistanceMm={:.3f} maxPoseUpdateMm={:.3f} maxPoseUpdateRad={:.6f} legacyParticleReferenceMaxResidualMm={:.3f} legacyParticleReferenceMaxPoseUpdateMm={:.3f} legacyParticleReferenceMaxPoseUpdateRad={:.6f}",
        graphOptions.fineAlignerOptions.usePclGicp,
        graphOptions.fineAlignerOptions.pclGicpRequireGroundedReference,
        graphOptions.fineAlignerOptions.useLegacyProjectiveGuideAlignment,
        graphOptions.fineAlignerOptions.legacyProjectiveMaxPoseUpdateTranslationMm,
        graphOptions.fineAlignerOptions.legacyProjectiveMaxPoseUpdateRotationRad,
        graphOptions.fineAlignerOptions.legacyProjectiveMaxStepFromLastAcceptedTranslationMm,
        graphOptions.fineAlignerOptions.legacyProjectiveMaxStepFromLastAcceptedRotationRad,
        graphOptions.fineAlignerOptions.legacyProjectiveMaxStepFromLastAcceptedFrameGap,
        graphOptions.fineAlignerOptions.useLegacyIcpReferenceAlignment,
        graphOptions.fineAlignerOptions.maxIterations,
        graphOptions.fineAlignerOptions.maxSourcePoints,
        graphOptions.fineAlignerOptions.maxCorrespondenceDistanceMm,
        graphOptions.fineAlignerOptions.maxPoseUpdateTranslationMm,
        graphOptions.fineAlignerOptions.maxPoseUpdateRotationRad,
        graphOptions.fineAlignerOptions.legacyParticleReferenceMaxResidualMm,
        graphOptions.fineAlignerOptions.legacyParticleReferenceMaxPoseUpdateTranslationMm,
        graphOptions.fineAlignerOptions.legacyParticleReferenceMaxPoseUpdateRotationRad);
    LogInfo("TRACKING_V3_INTERFACE_MOTION_PRIOR_OPTIONS useLegacyParticleFallback={} largeLkStepParticleFallbackThresholdMm={:.3f} useTrackingOnlyPriorChain={} maxAcceptedStepTranslationMm={:.3f} maxAcceptedStepRotationRad={:.6f} forcedParticleRecoveryMaxStepTranslationMm={:.3f} forcedParticleRecoveryMaxStepRotationRad={:.6f} minCorrespondences={} legacyParticlePointSampleCount={}",
        graphOptions.poseProviderOptions.useLegacyParticleFallback,
        graphOptions.poseProviderOptions.largeLkStepParticleFallbackThresholdMm,
        graphOptions.poseProviderOptions.useTrackingOnlyPriorChain,
        graphOptions.poseProviderOptions.maxAcceptedStepTranslationMm,
        graphOptions.poseProviderOptions.maxAcceptedStepRotationRad,
        graphOptions.poseProviderOptions.forcedParticleRecoveryMaxStepTranslationMm,
        graphOptions.poseProviderOptions.forcedParticleRecoveryMaxStepRotationRad,
        graphOptions.poseProviderOptions.minCorrespondences,
        graphOptions.poseProviderOptions.legacyParticlePointSampleCount);
    LogInfo("TRACKING_V3_INTERFACE_CONFIG digest={} componentGraphDigest={} diagnosticLkEnabled={}",
        config.digest(),
        config.componentGraphDigest(),
        config.usesDiagnosticLkMotionPrior());
}

bool TrackingV3Runtime::start(const CommonParameter* common)
{
    std::lock_guard<std::mutex> lock(mutex);
    if (common == nullptr) {
        LogError("SLAM_INTERFACE_TRACKING_BACKEND backend=TrackingV3 stage=Start status=failed reason=not_initialized");
        return false;
    }
    if (facade.lifecycleState() == ScanLifecycleState::Idle) {
        const auto initStatus = facade.init();
        if (initStatus != TrackingStatusCode::Ok) {
            LogError("SLAM_INTERFACE_TRACKING_BACKEND backend=TrackingV3 stage=Start status=failed initStatus={}",
                static_cast<int>(initStatus));
            return false;
        }
    }
    const auto startStatus = facade.start();
    if (startStatus != TrackingStatusCode::Ok) {
        LogError("SLAM_INTERFACE_TRACKING_BACKEND backend=TrackingV3 stage=Start status=failed startStatus={}",
            static_cast<int>(startStatus));
        return false;
    }
    componentGraph.resumeRecovery();
    inputPauseRequested.store(false);
    onlineLoop->resume();
    LogInfo("SLAM_INTERFACE_TRACKING_BACKEND backend=TrackingV3 stage=Start status=running processed={} accepted={} rejected={}",
        processedFrameCount, acceptedFrameCount, rejectedFrameCount);
    return true;
}

TrackingStatusCode TrackingV3Runtime::pause()
{
    const auto requested = std::chrono::steady_clock::now();
    inputPauseRequested.store(true);
    componentGraph.cancelRecovery();
    std::unique_lock<std::mutex> lock(mutex);
    const auto status = facade.pause();
    if (status != TrackingStatusCode::Ok) {
        LogWarn("SLAM_INTERFACE_TRACKING_BACKEND backend=TrackingV3 stage=Pause status=failed code={}",
            static_cast<int>(status));
        return status;
    }
    const double freezeMs = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - requested).count();
    LogInfo("SLAM_INTERFACE_TRACKING_BACKEND backend=TrackingV3 stage=Pause status=paused requestToFreezeMs={:.3f}",
        freezeMs);
    (void)onlineLoop->suspend();
    auto& service = componentGraph.trackingReferenceService();
    const auto mapStatus = service.drainTrackingMap();
    if (isFailure(mapStatus)) return mapStatus;
    (void)runBatchEndLoopClosureLocked();
    service.flushRealtimeChunks(lastAcceptedFrameId, lastAcceptedPose);
    lock.unlock();
    if (!onlineLoop->drainFinal()) return TrackingStatusCode::Cancelled;
    return service.drainMeshCallbacks();
}

TrackingV3Runtime::FinishResult TrackingV3Runtime::finish(int timeoutMs)
{
    FinishResult result;
    std::unique_lock<std::mutex> lock(mutex);
    const auto begin = std::chrono::steady_clock::now();
    const auto remaining = [&] {
        if (timeoutMs < 0) return -1;
        const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - begin).count();
        return static_cast<int>(std::max<int64_t>(0, timeoutMs - elapsed));
    };
    auto& service = componentGraph.trackingReferenceService();
    result.status = facade.finish(timeoutMs);
    if (isOk(result.status)) {
        result.status = onlineLoop->suspend(remaining()) ? service.drainTrackingMap(remaining()) :
            TrackingStatusCode::Timeout;
        if (isOk(result.status)) {
            (void)runBatchEndLoopClosureLocked();
            service.flushRealtimeChunks(lastAcceptedFrameId, lastAcceptedPose);
        }
    }
    result.facadeSummary = facade.snapshotSummary();
    result.snapshot = componentGraph.pointMap().snapshot();
    result.processed = processedFrameCount;
    result.accepted = acceptedFrameCount;
    result.rejected = rejectedFrameCount;
    result.mapFrames = componentGraph.pointMap().integratedFrameCount();
    result.mapVertices = componentGraph.pointMap().vertexCount();
    LogOptimizationSchedulerTiming(optimizationScheduler);
    const auto& stages = pipeline->runtimeSummary();
    LogInfo("TRACKING_V3_FRONTEND_TIMING frames={} accepted={} inputAssemblyMs={:.3f} pipelineMs={:.3f} "
            "qualityMs={:.3f} motionPriorMs={:.3f} referenceMs={:.3f} coarseMs={:.3f} initializerMs={:.3f} "
            "fineMs={:.3f} relocMs={:.3f} stateCommitMs={:.3f} mapMs={:.3f} schedulerMs={:.3f}",
        processedFrameCount, acceptedFrameCount, inputAssemblyNs.load(std::memory_order_relaxed) * 1.e-6,
        stages.totalProcessSeconds * 1000.0, stages.frameQualitySeconds * 1000.0,
        stages.motionPriorSeconds * 1000.0, stages.referenceSeconds * 1000.0, stages.coarseSeconds * 1000.0,
        stages.initializerSeconds * 1000.0, stages.fineAlignSeconds * 1000.0, stages.relocSeconds * 1000.0,
        stages.stateCommitSeconds * 1000.0, stages.mapUpdateSeconds * 1000.0, stages.schedulerSeconds * 1000.0);
    const auto& reference = service.stats();
    const auto& cuda = componentGraph.cudaTsdfState().stats();
    const auto& fine = componentGraph.fineAligner().summary();
    LogInfo("TRACKING_V3_CUDA_FINE direct={} pointToPlane={} failed={} photoCorrespondences={} volumeMiB={:.1f}",
        fine.cudaDirectCount, fine.cudaPointToPlaneCount, fine.cudaFineFailedCount,
        fine.cudaPhotoCount, cuda.allocatedBytes / (1024.0 * 1024.0));
    LogInfo("TRACKING_V3_FRONTEND_HOTSPOTS islandMs={:.3f} referenceCalls={} residentCalls={} residentMs={:.3f} "
            "octreeReferenceMs={:.3f} pointReferenceMs={:.3f} raycastPackMs={:.3f} raycastKernelMs={:.3f} "
            "raycastTransferMs={:.3f} pointMapMs={:.3f} trackingMapMs={:.3f} residentUpdateMs={:.3f}",
        inputIslandFilterNs.load(std::memory_order_relaxed) * 1.e-6,
        reference.acquireReferenceCount, reference.residentReferenceAttemptCount, reference.residentReferenceSeconds * 1000.0,
        reference.trackingReferenceAcquireSeconds * 1000.0, reference.pointMapFallbackAcquireSeconds * 1000.0,
        cuda.residentReferencePackSeconds * 1000.0, cuda.residentReferenceKernelSeconds * 1000.0,
        cuda.residentReferenceTransferSeconds * 1000.0, reference.pointMapUpdateSeconds * 1000.0,
        reference.trackingMapUpdateSeconds * 1000.0, reference.residentUpdateSeconds * 1000.0);
    const auto& recoveryProj = componentGraph.recoveryMapProjection();
    const auto& recoveryProjStats = recoveryProj.stats();
    const auto* nativeOctree = dynamic_cast<const aidite::slam::tracking_v3::LegacyOctreeTsdfBackend*>(
        &recoveryProj.projectedMap());
    const auto& trackingOctreeStats = componentGraph.trackingReferenceOctreeMap().stats();
    LogInfo("TRACKING_V3_OCTREE_REFERENCE_DETAIL catchUpMs={:.3f} catchUpIntegrate={}/{} "
            "nativeReq={} nativeCacheHit={} nativeCacheMiss={} nativeTmplMs={:.3f} nativeGuideMs={:.3f} "
            "nativeRaycastCallMs={:.3f} nativeSnapMs={:.3f} nativeRefMapMs={:.3f} nativeOrderedQualMs={:.3f} "
            "trackingReq={} trackingCacheHit={} trackingCacheMiss={} trackingTmplMs={:.3f} "
            "trackingRaycastCallMs={:.3f} trackingRefMapMs={:.3f}",
        recoveryProjStats.catchUpSeconds * 1000.0,
        recoveryProjStats.integrationSuccessCount,
        recoveryProjStats.integrationAttemptCount,
        nativeOctree ? nativeOctree->stats().raycastReferenceRequestCount : 0,
        nativeOctree ? nativeOctree->stats().raycastGeometryCacheHitCount : 0,
        nativeOctree ? nativeOctree->stats().raycastGeometryCacheMissCount : 0,
        nativeOctree ? nativeOctree->stats().raycastTemplateBuildSeconds * 1000.0 : 0.0,
        nativeOctree ? nativeOctree->stats().raycastGuideBuildSeconds * 1000.0 : 0.0,
        nativeOctree ? nativeOctree->stats().raycastCallSeconds * 1000.0 : 0.0,
        nativeOctree ? nativeOctree->stats().raycastSnapshotSeconds * 1000.0 : 0.0,
        nativeOctree ? nativeOctree->stats().raycastReferenceMapSeconds * 1000.0 : 0.0,
        nativeOctree ? nativeOctree->stats().raycastOrderedQualitySeconds * 1000.0 : 0.0,
        trackingOctreeStats.raycastReferenceRequestCount,
        trackingOctreeStats.raycastGeometryCacheHitCount,
        trackingOctreeStats.raycastGeometryCacheMissCount,
        trackingOctreeStats.raycastTemplateBuildSeconds * 1000.0,
        trackingOctreeStats.raycastCallSeconds * 1000.0,
        trackingOctreeStats.raycastReferenceMapSeconds * 1000.0);
    lock.unlock();
    if (isOk(result.status) && !onlineLoop->drainFinal(remaining())) {
        result.status = TrackingStatusCode::Timeout;
    }
    if (isOk(result.status)) result.status = service.drainMeshCallbacks(remaining());
    LogInfo("TRACKING_V3_INTERFACE_SUMMARY stage=Finish status={} processed={} accepted={} rejected={} mapFrames={} mapVertices={} acceptingInput={} drainCount={} flushCount={} cancelCount={} lastFinishTimeoutMs={}",
        static_cast<int>(result.status),
        result.processed,
        result.accepted,
        result.rejected,
        result.mapFrames,
        result.mapVertices,
        result.facadeSummary.acceptingInput,
        result.facadeSummary.drainCount,
        result.facadeSummary.flushCount,
        result.facadeSummary.cancelCount,
        result.facadeSummary.lastFinishTimeoutMs);
    service.logAsyncTrackingMapTiming();
    return result;
}

TrackingV3Runtime::StopResult TrackingV3Runtime::stop()
{
    StopResult result;
    inputPauseRequested.store(true);
    componentGraph.cancelRecovery();
    std::unique_lock<std::mutex> lock(mutex);
    result.status = facade.stop();
    onlineLoop->cancel();
    auto& service = componentGraph.trackingReferenceService();
    service.setMeshCallback({});
    if (isOk(result.status)) {
        result.status = componentGraph.trackingReferenceService().drainTrackingMap();
    }
    result.facadeSummary = facade.snapshotSummary();
    result.processed = processedFrameCount;
    result.accepted = acceptedFrameCount;
    result.rejected = rejectedFrameCount;
    result.mapFrames = componentGraph.pointMap().integratedFrameCount();
    result.mapVertices = componentGraph.pointMap().vertexCount();
    LogOptimizationSchedulerTiming(optimizationScheduler);
    lock.unlock();
    const auto meshStatus = service.drainMeshCallbacks();
    if (isOk(result.status)) result.status = meshStatus;
    LogInfo("TRACKING_V3_INTERFACE_SUMMARY stage=Stop status={} processed={} accepted={} rejected={} mapFrames={} mapVertices={} acceptingInput={} drainCount={} flushCount={} cancelCount={}",
        static_cast<int>(result.status),
        result.processed,
        result.accepted,
        result.rejected,
        result.mapFrames,
        result.mapVertices,
        result.facadeSummary.acceptingInput,
        result.facadeSummary.drainCount,
        result.facadeSummary.flushCount,
        result.facadeSummary.cancelCount);
    service.logAsyncTrackingMapTiming();
    return result;
}

bool TrackingV3Runtime::isPaused()
{
    std::lock_guard<std::mutex> lock(mutex);
    return facade.lifecycleState() == ScanLifecycleState::Paused;
}

void TrackingV3Runtime::setRealtimeMeshCallback(SurfaceMeshCallback callback)
{
    if (incrementalRealtimeMesh) {
        componentGraph.trackingReferenceService().setMeshCallback(std::move(callback));
    }
}

void TrackingV3Runtime::setFramePointCloudCallback(mastercontrol::FramePointCloudCallbackPtr callback)
{
    onlineLoop->setFrameCallback(std::move(callback));
}

void TrackingV3Runtime::setOptimizationVisualCallback(mastercontrol::OptimizationVisualCallbackPtr callback)
{
    onlineLoop->setOptimizationCallback(std::move(callback));
}

void TrackingV3Runtime::copyOnlineLoopCallbacksTo(TrackingV3Runtime& target) const
{
    onlineLoop->copyCallbacksTo(*target.onlineLoop);
}

bool TrackingV3Runtime::snapshotRealtimeChunks(SurfaceMeshChunks& chunks, Eigen::Matrix4f& pose)
{
    auto& service = componentGraph.trackingReferenceService();
    if (isFailure(service.drainMeshCallbacks())) return false;
    std::lock_guard<std::mutex> lock(mutex);
    if (isFailure(service.drainTrackingMap())) return false;
    pose = hasLastAcceptedPose ? lastAcceptedPose : loadedResumePose;
    if (incrementalRealtimeMesh) {
        chunks = service.fullRealtimeChunks();
    } else if (hasLastAcceptedPose) {
        auto mesh = componentGraph.extractFinalMesh(false);
        if (mesh && !mesh.value.faces.empty()) {
            chunks.emplace(realtimeMeshOptions.snapshotChunkId,
                BuildTrackingV3RuntimeMeshData(std::move(mesh.value)));
        }
    }
    // Disk mesh cache is intentionally not used here: resuming a mesh cache
    // does not restore a volume that can supply future chunks.
    return !chunks.empty();
}

TrackingStatusCode TrackingV3Runtime::setOptimizationMode(OptimizationMode mode)
{
    std::lock_guard<std::mutex> lock(mutex);
    const auto status = facade.setOptimizationMode(mode);
    if (isOk(status)) {
        onlineLoop->setModeEnabled(isContinuousOptimizationEnabled(mode));
    }
    return status;
}

TrackingStatusCode TrackingV3Runtime::requestGlobalOptimization()
{
    std::lock_guard<std::mutex> lock(mutex);
    if (facade.lifecycleState() == ScanLifecycleState::Idle) {
        return TrackingStatusCode::InvalidInput;
    }
    return facade.requestOptimization(OptimizationRequestKind::BatchEnd,
                                      facade.scheduler() != nullptr &&
                                          facade.scheduler()
                                              ->currentEpoch()
                                              .needsResync);
}

bool TrackingV3Runtime::runBatchEndLoopClosureLocked()
{
    if (!isBatchEndOptimizationEnabled(optimizationScheduler.mode())) {
        return false;
    }
    const auto committed = facade.acceptedFrames().committedRecords();
    if (committed.empty()) {
        return false;
    }
    const uint64_t latestOrdinal = committed.back().commitOrdinal;
    if (latestOrdinal <= lastBatchEndOptimizedOrdinal) {
        return batchEndRefusedMesh.has_value();
    }
    lastBatchEndOptimizedOrdinal = latestOrdinal;

    BatchEndLoopClosureOptions options;
    options.framesPerSubmap = onlineLoopOptions.framesPerSubmap;
    options.submapVoxelMm = onlineLoopOptions.submapVoxelMm;
    options.fcgfOptions = fcgfRevisitOptions;
    options.refusionOctreeOptions = componentGraph.options().legacyOctreeOptions;
    options.refusionOctreeOptions.useFrameConsistencyFilter =
        componentGraph.options().referenceOptions.useTrackingReferenceTsdfConsistencyFilter;
    options.refusionOctreeOptions.useRaycastReferenceMapQuality = false;
    options.enableRefusion = onlineLoopOptions.enableFinalTsdfRefusion;

    auto result = runBatchEndLoopClosure(committed, options);
    const bool publishFinal = result.optimized;
    if (onlineLoopOptions.enabled && options.enableRefusion && !result.refusionSucceeded && !result.optimized) {
        onlineLoop->copyLastOnlinePoses(committed, result);
        if (!result.optimizedPoses.empty()) {
            LogInfo("TRACKING_V3_BATCH_END_ONLINE_FALLBACK status=refusing_last_published frames={}",
                result.optimizedPoses.size());
            refusionFromCommittedPoses(committed, options.refusionOctreeOptions, result);
        }
    }
    if (result.optimized && !result.optimizedPoses.empty()) {
        if (!onlineLoopOptions.enabled) lastAcceptedPose = result.optimizedPoses.back().second;
        hasLastAcceptedPose = true;
    }
    const bool haveMesh = result.refusionSucceeded && result.refusedMesh &&
        !result.refusedMesh->vertices.empty() && !result.refusedMesh->faces.empty();
    if (haveMesh) {
        batchEndRefusedMesh = std::move(result.refusedMesh);
        if (!result.optimizedPoses.empty()) batchEndResumePose = result.optimizedPoses.back().second;
    }
    if (publishFinal && !result.optimizedPoses.empty()) {
        const auto ordinal = result.optimizedPoses.back().first;
        const auto cursor = std::lower_bound(committed.begin(), committed.end(), ordinal,
            [](const auto& record, uint64_t value) { return record.commitOrdinal < value; });
        if (cursor != committed.end() && cursor->commitOrdinal == ordinal) {
            onlineLoop->publishFinal(std::move(result), cursor->pose);
        }
    }
    return haveMesh;
}

bool TrackingV3Runtime::runBatchEndOptimizationShadow()
{
    std::optional<OptimizationScheduler> shadow;
    {
        const std::lock_guard<std::mutex> lock(mutex);
        const auto mode = optimizationScheduler.mode();
        const bool paused = facade.lifecycleState() == ScanLifecycleState::Paused;
        const auto queued = optimizationScheduler.requestQueueSize();
        if (!paused || mode != OptimizationMode::Mode01 || queued != 0U) {
            LogInfo("TRACKING_V3_BATCH_END_SHADOW status=skipped mode={} paused={} queued={}",
                static_cast<int>(mode), paused, queued);
            return false;
        }
        // Frozen graph snapshots share owned frame handles. Solve independently
        // of the runtime lock and leave the session's graph and projections intact.
        shadow.emplace(optimizationScheduler);
    }

    const auto begin = std::chrono::steady_clock::now();
    const auto epoch = shadow->currentEpoch();
    LogInfo("TRACKING_V3_BATCH_END_SHADOW status=started generation={} snapshots={} deferred={}",
        epoch.generation, shadow->snapshots().size(), shadow->pendingRoutineRevisits());
    const auto request = shadow->requestOptimization(
        OptimizationRequestKind::BatchEnd, epoch.generation, epoch.needsResync);
    if (!isOk(request)) {
        LogWarn("TRACKING_V3_BATCH_END_SHADOW status=requestFailed code={}",
            static_cast<int>(request));
        return false;
    }

    const auto cycle = shadow->runNextOptimizationCycle();
    if (!cycle || !cycle.value) {
        LogWarn("TRACKING_V3_BATCH_END_SHADOW status=noResult code={}",
            static_cast<int>(cycle.code));
        return false;
    }

    const auto& result = *cycle.value;
    const auto& overlay = shadow->lastOptimizedPoseOverlay();
    const PoseGraphEdgeDiagnostic* longestEdge = nullptr;
    int maxFrameGap = 0;
    if (overlay) {
        for (const auto& edge : overlay->edgeDiagnostics) {
            if (edge.kind == PoseGraphEdgeKind::SurfaceRevisit && edge.usedInGraph && !edge.switchedOut) {
                const int gap = std::abs(edge.to.frameId - edge.from.frameId);
                if (gap > maxFrameGap) {
                    maxFrameGap = gap;
                    longestEdge = &edge;
                }
            }
        }
    }
    const double elapsedSeconds = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - begin).count();
    LogInfo("TRACKING_V3_BATCH_END_SHADOW status=finished code={} generation={} version={} "
        "backend={} admissibility={} refusionGate={} nodes={} sequential={} usedRevisits={} "
        "rejectedRevisits={} switchedRevisits={} changedPoses={} maxDeltaMm={:.6f} "
        "maxDeltaRad={:.9f} maxFrameGap={} edgeFrom={} edgeTo={} seconds={:.3f}",
        static_cast<int>(result.status), result.baseEpoch.generation, result.globalVersion,
        toString(result.backend), toString(result.graphAdmissibility), toString(result.refusionGate),
        result.nodeCount, result.sequentialEdgeCount, result.surfaceRevisitEdgeCount,
        result.rejectedSurfaceRevisitEdgeCount, result.switchedSurfaceRevisitEdgeCount,
        result.changedPoseCount, result.poseDeltaMaxMm, result.poseRotationDeltaMaxRad,
        maxFrameGap, longestEdge ? longestEdge->from.frameId : -1,
        longestEdge ? longestEdge->to.frameId : -1, elapsedSeconds);
    LogOptimizationSchedulerTiming(*shadow);
    return isOk(result.status);
}

TrackingV3Runtime::FrameProcessingResult
TrackingV3Runtime::processInterfaceMats(cv::Mat& imgDepth,
                                        cv::Mat& imgColor,
                                        cv::Mat& imgNorm,
                                        cv::Mat& imgMask,
                                        int frameId,
                                        const CommonParameter& common)
{
    FrameProcessingResult result;
    if (!canAcceptFrameInput(frameId)) {
        result.interfaceReturnValue = false;
        return result;
    }

    std::shared_ptr<TrackingV3FramePayload> payload;
    SurfaceFrame surfaceFrame;
    const auto assemblyStart = std::chrono::steady_clock::now();
    std::chrono::nanoseconds islandTime{};
    const bool ready = BuildTrackingV3Frame(payload,
                              surfaceFrame,
                              imgDepth,
                              imgColor,
                              imgNorm,
                              imgMask,
                              frameId,
                              common,
                              islandFilterOptions, islandTime);
    inputIslandFilterNs.fetch_add(islandTime.count(), std::memory_order_relaxed);
    inputAssemblyNs.fetch_add(std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now() - assemblyStart).count(), std::memory_order_relaxed);
    if (!ready) return recordRejectedInputFrame(frameId);
    return processInterfaceFrame(surfaceFrame);
}

bool TrackingV3Runtime::canAcceptFrameInput(int frameId)
{
    if (inputPauseRequested.load()) return false;
    std::lock_guard<std::mutex> lock(mutex);
    if (inputPauseRequested.load() || !facade.canAcceptFrameInput()) {
        LogWarn("TRACKING_V3_INTERFACE_FRAME frameId={} status=rejected reason=input_closed",
            frameId);
        return false;
    }
    return true;
}

TrackingV3Runtime::FrameProcessingResult
TrackingV3Runtime::recordRejectedInputFrame(int frameId)
{
    (void)frameId;
    FrameProcessingResult result;
    std::lock_guard<std::mutex> lock(mutex);
    ++processedFrameCount;
    ++rejectedFrameCount;
    result.invokeTrackingCallback = true;
    return result;
}

TrackingV3Runtime::FrameProcessingResult
TrackingV3Runtime::processInterfaceFrame(const SurfaceFrame& surfaceFrame)
{
    FrameProcessingResult result;
    const int frameId = surfaceFrame.frameId();
    std::lock_guard<std::mutex> lock(mutex);
    if (inputPauseRequested.load() || !facade.canAcceptFrameInput()) {
        LogWarn("TRACKING_V3_INTERFACE_FRAME frameId={} status=rejected reason=input_closed",
            frameId);
        result.interfaceReturnValue = false;
        return result;
    }

    const auto& store = facade.acceptedFrames();
    const auto previousOrdinal = store.summary().committedOrdinal;
    if (onlineLoop && onlineLoopOptions.enabled) {
        if (auto* pipeline = componentGraph.pipeline()) onlineLoop->refreshTrackingAnchors(*pipeline);
    }
    const auto frameResult = facade.processFrame(surfaceFrame, context);
    result.accepted =
        frameResult.value.decision.type == TrackingDecisionType::Accepted &&
        frameResult.value.decision.poseValid;

    if (onlineLoopOptions.enabled) {
        onlineLoop->notifyTrackingOutcome(result.accepted, hasLastAcceptedPose);
    }
    if (store.summary().committedOrdinal != previousOrdinal && onlineLoop->wantsFrames()) {
        // One recovery confirmation can publish two committed frames.
        for (auto ordinal = previousOrdinal + 1; ordinal <= store.summary().committedOrdinal; ++ordinal) {
            auto committed = store.record(ordinal);
            if (committed && committed.value && committed.value->state == AcceptedFrameRecordState::Committed) {
                onlineLoop->enqueue(std::move(*committed.value));
            }
        }
    }

    ++processedFrameCount;
    if (result.accepted) {
        ++acceptedFrameCount;
        batchEndRefusedMesh.reset();
        batchEndResumePose.reset();
        result.realtimePose = frameResult.value.decision.pose;
        if (logFrontendFrames) {
            const auto t = result.realtimePose.topRightCorner<3, 1>();
            const Eigen::Quaternionf q(result.realtimePose.topLeftCorner<3, 3>());
            LogInfo("TRACKING_V3_FRONTEND_POSE frameId={} commitOrdinal={} pose={:.9g},{:.9g},{:.9g},{:.9g},{:.9g},{:.9g},{:.9g}",
                frameId, store.summary().committedOrdinal, t.x(), t.y(), t.z(), q.x(), q.y(), q.z(), q.w());
        }
        lastAcceptedPose = result.realtimePose;
        lastAcceptedFrameId = frameId;
        hasLastAcceptedPose = true;
        if (!incrementalRealtimeMesh && ShouldEmitTrackingV3RealtimeMeshSnapshot(
            acceptedFrameCount, realtimeMeshOptions)) {
            result.realtimeMeshAttempted = true;
            result.realtimeMeshSnapshotChunkId =
                realtimeMeshOptions.snapshotChunkId;
            auto mesh = componentGraph.extractFinalMesh(false);
            result.realtimeMeshStatus = mesh.code;
            if (mesh) {
                result.realtimeMeshIntegratedFrames =
                    mesh.value.integratedFrameCount;
                result.realtimeMeshVertices = mesh.value.vertices.size();
                result.realtimeMeshFaces = mesh.value.faces.size();
                if (mesh.value.integratedFrameCount >=
                    realtimeMeshOptions.minIntegratedFrames) {
                    result.realtimeMesh = std::move(mesh.value);
                    result.hasRealtimeMeshSnapshot = true;
                }
            }
        }
    } else {
        ++rejectedFrameCount;
    }

    result.invokeTrackingCallback = true;
    result.logFrameResult = true;
    result.resultCode = frameResult.code;
    result.pipelineStatus = frameResult.value.status;
    result.completed = frameResult.value.completed;
    result.decisionReason =
        static_cast<int>(frameResult.value.decision.reason);

    if (metricsSink.hasLastDecisionSummary()) {
        const auto& stableSummary = metricsSink.lastDecisionSummary();
        if (stableSummary.frameId == frameId) {
            const auto& trace = metricsSink.lastDiagnosticTrace();
            result.preRelocDecisionType =
                static_cast<int>(trace.recovery.preRelocDecisionType);
            result.preRelocDecisionReason =
                static_cast<int>(trace.recovery.preRelocDecisionReason);
            result.priorSource = static_cast<int>(stableSummary.priorSource);
            result.referenceSource =
                static_cast<int>(stableSummary.referenceSource);
            result.decisionReason =
                static_cast<int>(stableSummary.decisionReason);
            result.alignmentResidual = stableSummary.residual;
            result.alignmentOverlap = stableSummary.overlap;
            result.alignmentCorrespondenceCount =
                stableSummary.correspondenceCount;
            result.poseUpdateTranslationMm =
                trace.alignment.poseUpdateTranslationMm;
            result.poseUpdateRotationRad =
                trace.alignment.poseUpdateRotationRad;
            result.alignmentConfidence =
                trace.alignment.alignmentConfidence;
            result.alignmentStable = trace.alignment.alignmentStable;
            result.alignmentLargeUpdateRecoveryUsed =
                trace.alignment.alignmentLargeUpdateRecoveryUsed;
            result.legacyProjectiveUsed =
                trace.alignment.legacyProjectiveUsed;
            result.legacyIcpUsed = trace.alignment.legacyIcpUsed;
            result.legacyParticleReferenceUsed =
                trace.alignment.legacyParticleReferenceUsed;
            result.pclGicpUsed = trace.alignment.pclGicpUsed;
            result.pclGicpRecoveryUsed =
                trace.alignment.pclGicpRecoveryUsed;
            result.pclGicpDecision = trace.alignment.pclGicpDecision;
            result.legacyIcpRelocEligible =
                trace.recovery.legacyIcpRelocEligible;
            result.legacyIcpFailureCount =
                trace.recovery.legacyIcpFailureCount;
            result.legacyIcpRelocTriggered =
                trace.recovery.legacyIcpRelocTriggered;
            result.relocAttempted = trace.recovery.relocAttempted;
            result.relocAccepted = trace.recovery.relocAccepted;
            result.lostRecoveryEpisodeAnchorFrameId =
                trace.recovery.lostRecoveryEpisodeAnchorFrameId;
            result.contextAcceptedRecoveryEpisodeId =
                trace.recovery.contextAcceptedRecoveryEpisodeId;
            result.contextAcceptedPoseFingerprint =
                trace.recovery.contextAcceptedPoseFingerprint;
            result.contextAcceptedSequenceFingerprint =
                trace.recovery.contextAcceptedSequenceFingerprint;
            result.acceptedRecoveryEpisodeId =
                trace.recovery.acceptedRecoveryEpisodeId;
            result.acceptedPoseFingerprint =
                trace.recovery.acceptedPoseFingerprint;
            result.acceptedSequenceFingerprint =
                trace.recovery.acceptedSequenceFingerprint;
            result.acceptedCommitOrdinal =
                trace.recovery.acceptedCommitOrdinal;
            result.acceptedTrackingMapProjectionOrdinal =
                trace.recovery.acceptedTrackingMapProjectionOrdinal;
            result.acceptedMotionHistoryProjectionOrdinal =
                trace.recovery.acceptedMotionHistoryProjectionOrdinal;
            result.acceptedTrackingMapIntegrated =
                trace.recovery.acceptedTrackingMapIntegrated;
            result.coarseAttempted = trace.coarse.coarseAttempted;
            result.coarseUsed = trace.coarse.coarseUsed;
            result.coarseSource =
                static_cast<int>(trace.coarse.coarseSource);
            result.coarseResidual = trace.coarse.coarseResidual;
            result.coarseCorrespondenceCount =
                trace.coarse.coarseCorrespondenceCount;
            result.coarseReferenceSource =
                static_cast<int>(trace.coarse.coarseReferenceSource);
            result.coarseReferenceFrameId =
                trace.coarse.coarseReferenceFrameId;
            result.coarseInitialToRefinedMm =
                trace.coarse.coarseInitialToRefinedMm;
            result.coarseInitialToRefinedRad =
                trace.coarse.coarseInitialToRefinedRad;
            result.referenceValidCount =
                trace.reference.referenceValidCount;
            result.referenceOverlap = trace.reference.referenceOverlap;
            result.referenceSupportsLargeUpdateRecovery =
                trace.reference.referenceSupportsLargeUpdateRecovery;
            result.selectedFromGuideFrame =
                trace.reference.selectedFromGuideFrame;
            result.frameValidPointCount =
                trace.quality.frameValidPointCount;
            result.frameValidRatio = trace.quality.frameValidRatio;
            result.lastAcceptedFrameId =
                trace.quality.lastAcceptedFrameId;
        }
    }
    result.mapFrames = componentGraph.pointMap().integratedFrameCount();
    result.mapVertices = componentGraph.pointMap().vertexCount();
    return result;
}

PointCloudSurfaceMapSnapshot TrackingV3Runtime::pointCloudSnapshot()
{
    std::lock_guard<std::mutex> lock(mutex);
    return componentGraph.pointMap().snapshot();
}

bool TrackingV3Runtime::getResumePose(Eigen::Matrix4f& pose)
{
    std::lock_guard<std::mutex> lock(mutex);
    pose = Eigen::Matrix4f::Identity();
    if (hasLoadedResumePose) {
        pose = loadedResumePose;
        return true;
    }
    if (hasLastAcceptedPose) {
        pose = batchEndResumePose.value_or(lastAcceptedPose);
        return true;
    }
    return false;
}

bool TrackingV3Runtime::getFusionData(TrackingV3RuntimeMeshData& outData,
                                      bool isMesh)
{
    std::get<0>(outData).clear();
    std::get<1>(outData).clear();
    std::get<2>(outData).clear();
    std::get<3>(outData).clear();

    std::lock_guard<std::mutex> lock(mutex);
    if (isMesh) {
        if (batchEndRefusedMesh &&
            !batchEndRefusedMesh->vertices.empty() &&
            !batchEndRefusedMesh->faces.empty()) {
            SurfaceMapMeshResult copy = *batchEndRefusedMesh;
            const int integratedFrames = copy.integratedFrameCount;
            const std::size_t vertexCount = copy.vertices.size();
            const std::size_t normalCount = copy.normals.size();
            const std::size_t colorCount = copy.colors.size();
            const std::size_t faceCount = copy.faces.size();
            outData = BuildTrackingV3RuntimeMeshData(std::move(copy));
            LogInfo("TRACKING_V3_INTERFACE_OUTPUT kind=mesh source=batchEndLoopRefusion vertices={} normals={} colors={} faces={} integratedFrames={}",
                vertexCount,
                normalCount,
                colorCount,
                faceCount,
                integratedFrames);
            return true;
        }
        if (hasLoadedMeshCache &&
            componentGraph.pointMap().integratedFrameCount() == 0 &&
            HasRuntimeMeshFaces(loadedMeshCache)) {
            outData = loadedMeshCache;
            LogInfo("TRACKING_V3_INTERFACE_OUTPUT kind=loadedMeshCache vertices={} normals={} colors={} faces={}",
                std::get<0>(outData).size(),
                std::get<2>(outData).size(),
                std::get<1>(outData).size(),
                std::get<3>(outData).size());
            return true;
        }
        auto mesh = componentGraph.extractFinalMesh();
        if (mesh && !mesh.value.vertices.empty() && !mesh.value.faces.empty()) {
            const int integratedFrames = mesh.value.integratedFrameCount;
            const std::size_t vertexCount = mesh.value.vertices.size();
            const std::size_t normalCount = mesh.value.normals.size();
            const std::size_t colorCount = mesh.value.colors.size();
            const std::size_t faceCount = mesh.value.faces.size();
            outData = BuildTrackingV3RuntimeMeshData(std::move(mesh.value));
            LogInfo("TRACKING_V3_INTERFACE_OUTPUT kind=mesh vertices={} normals={} colors={} faces={} integratedFrames={}",
                vertexCount,
                normalCount,
                colorCount,
                faceCount,
                integratedFrames);
            return true;
        }
        if (!mesh) {
            LogWarn("TRACKING_V3_INTERFACE_OUTPUT kind=mesh status=unavailable extractStatus={} module={} reason={}",
                static_cast<int>(mesh.code),
                mesh.error.module,
                mesh.error.reason);
        } else {
            const int extractStatus = static_cast<int>(mesh.code);
            const std::size_t vertexCount = mesh.value.vertices.size();
            const std::size_t faceCount = mesh.value.faces.size();
            LogWarn("TRACKING_V3_INTERFACE_OUTPUT kind=mesh status=empty extractStatus={} vertices={} faces={} integratedFrames={}",
                extractStatus,
                vertexCount,
                faceCount,
                mesh.value.integratedFrameCount);
        }
        if (hasLoadedMeshCache && HasRuntimeMeshFaces(loadedMeshCache)) {
            outData = loadedMeshCache;
            LogInfo("TRACKING_V3_INTERFACE_OUTPUT kind=loadedMeshCache vertices={} normals={} colors={} faces={}",
                std::get<0>(outData).size(),
                std::get<2>(outData).size(),
                std::get<1>(outData).size(),
                std::get<3>(outData).size());
            return true;
        }
        return false;
    }

    const auto snapshot = componentGraph.pointMap().snapshot();
    std::get<0>(outData) = snapshot.vertices;
    std::get<1>(outData) = snapshot.colors;
    std::get<2>(outData) = snapshot.normals;
    LogInfo("TRACKING_V3_INTERFACE_OUTPUT kind=pointCloud vertices={} normals={} colors={} faces=0 mapFrames={}",
        std::get<0>(outData).size(),
        std::get<2>(outData).size(),
        std::get<1>(outData).size(),
        snapshot.integratedFrameCount);
    return true;
}

bool TrackingV3Runtime::snapshotMeshCacheForSave(
    TrackingV3RuntimeMeshData& meshData,
    Eigen::Matrix4f& resumePose)
{
    std::get<0>(meshData).clear();
    std::get<1>(meshData).clear();
    std::get<2>(meshData).clear();
    std::get<3>(meshData).clear();
    resumePose = Eigen::Matrix4f::Identity();

    std::lock_guard<std::mutex> lock(mutex);
    if (batchEndRefusedMesh &&
        !batchEndRefusedMesh->vertices.empty() &&
        !batchEndRefusedMesh->faces.empty()) {
        meshData = BuildTrackingV3RuntimeMeshData(*batchEndRefusedMesh);
    } else {
        auto mesh = componentGraph.extractFinalMesh();
        if (mesh && !mesh.value.vertices.empty() && !mesh.value.faces.empty()) {
            meshData = BuildTrackingV3RuntimeMeshData(std::move(mesh.value));
        } else if (hasLoadedMeshCache) {
            meshData = loadedMeshCache;
        }
    }
    if (hasLastAcceptedPose) {
        resumePose = batchEndResumePose.value_or(lastAcceptedPose);
    } else if (hasLoadedResumePose) {
        resumePose = loadedResumePose;
    }
    return HasRuntimeMeshFaces(meshData);
}

void TrackingV3Runtime::restoreLoadedMeshCache(
    TrackingV3RuntimeMeshData meshData,
    const Eigen::Matrix4f& resumePose)
{
    NormalizeTrackingV3RuntimeMeshVectors(meshData);
    std::lock_guard<std::mutex> lock(mutex);
    loadedMeshCache = std::move(meshData);
    loadedResumePose = resumePose;
    hasLoadedMeshCache = true;
    hasLoadedResumePose = true;
}

} // namespace aidite::slam::tracking_v3
