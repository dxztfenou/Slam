#include "TrackingV3/Recovery/LegacyFeatureReLOCAdapter.h"

#include "DataStructures/PointImage.h"
#include "DataStructures/RigidMatrix.h"
#include "Log.h"
#include "ReLoc/ReLOC.h"
#include "ReLoc/ReLOC_utils.h"
#include "TrackingV3/Commit/AcceptedFrameMapProjections.h"
#include "TrackingV3/Map/SurfaceMap.h"
#include "TrackingV3/Reference/ReferenceTypes.h"

#include <vtkObjectBase.h>
#include <vtkPolyData.h>
#include <vtkPolyDataCollection.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <tuple>
#include <utility>
#include <vector>

namespace aidite::slam::tracking_v3 {
namespace {

constexpr const char* kModule = "LegacyFeatureReLOCAdapter";

using MeshTuple =
    std::tuple<std::vector<Eigen::Vector3f>, std::vector<Eigen::Vector3i>>;

struct VtkObjectDeleter {
    void operator()(vtkObjectBase* object) const noexcept
    {
        if (object != nullptr) {
            object->Delete();
        }
    }
};

bool finitePoint(const Eigen::Vector3f& point) noexcept
{
    return std::isfinite(point.x()) &&
           std::isfinite(point.y()) &&
           std::isfinite(point.z()) &&
           point.z() > 1.0e-5F &&
           point.norm() > 1.0e-5F;
}

bool finitePose(const Eigen::Matrix4f& pose) noexcept
{
    for (int r = 0; r < pose.rows(); ++r) {
        for (int c = 0; c < pose.cols(); ++c) {
            if (!std::isfinite(pose(r, c))) {
                return false;
            }
        }
    }
    return true;
}

bool hasLegacyIcpReferenceView(const ReferenceResult& reference) noexcept
{
    return reference.orderedReferenceFrame != nullptr ||
           (reference.nativeReferenceView != nullptr &&
            reference.nativeReferenceViewKind ==
                ReferenceNativeViewKind::LegacyPointImage);
}

const char* relocStageName(ReLOCFailureStage stage) noexcept
{
    switch (stage) {
    case ReLOCFailureStage::None:
        return "none";
    case ReLOCFailureStage::Input:
        return "input";
    case ReLOCFailureStage::MapMesh:
        return "mapMesh";
    case ReLOCFailureStage::FrameMesh:
        return "frameMesh";
    case ReLOCFailureStage::FeatureReLOC:
        return "featureReLOC";
    case ReLOCFailureStage::RaycastReference:
        return "raycastReference";
    case ReLOCFailureStage::CoarseAlignment:
        return "coarseAlignment";
    case ReLOCFailureStage::FineAlignment:
        return "fineAlignment";
    case ReLOCFailureStage::Accepted:
        return "accepted";
    default:
        return "unknown";
    }
}

int meshVertexCount(const MeshTuple& mesh) noexcept
{
    return static_cast<int>(std::get<0>(mesh).size());
}

int meshFaceCount(const MeshTuple& mesh) noexcept
{
    return static_cast<int>(std::get<1>(mesh).size());
}

int nativeReferenceValidCount(const ReferenceResult& reference) noexcept
{
    if (reference.nativeReferenceViewKind !=
            ReferenceNativeViewKind::LegacyPointImage ||
        reference.nativeReferenceView == nullptr) {
        return 0;
    }
    return std::max(
        static_cast<const PointImage*>(reference.nativeReferenceView)
            ->count_vaildNum(),
        0);
}

void captureRecoveryProjectionStats(SurfaceMap* surfaceMap,
                                    ReLOCResult& result) noexcept
{
    const auto* projection =
        dynamic_cast<const AcceptedFrameStoreMapProjection*>(surfaceMap);
    if (projection == nullptr) {
        return;
    }

    const auto& stats = projection->stats();
    result.recoveryProjectionConsumedOrdinal = stats.consumedCommitOrdinal;
    result.recoveryProjectionIntegrationAttemptCount =
        stats.integrationAttemptCount;
    result.recoveryProjectionIntegrationSuccessCount =
        stats.integrationSuccessCount;
    result.recoveryProjectionLastConsumedFrameId = stats.lastConsumedFrameId;
}

ReLOCCandidate makeFeaturePoseCandidate(int frameId,
                                        const Eigen::Matrix4f& pose,
                                        bool poseValid,
                                        int candidateCount)
{
    ReLOCCandidate candidate;
    candidate.frameId = frameId;
    candidate.source = ReLOCCandidateSource::FeaturePose;
    candidate.stage = ReLOCFailureStage::FeatureReLOC;
    candidate.status = poseValid ? TrackingStatusCode::Ok
                                 : TrackingStatusCode::ComputeFailed;
    candidate.pose = pose;
    candidate.poseValid = poseValid;
    candidate.candidateValid = poseValid;
    candidate.correspondenceCount = candidateCount;
    candidate.selectable = false;
    return candidate;
}

ReLOCCandidate makeCoarseCandidate(int frameId,
                                   const CoarseAlignmentResult& coarse,
                                   TrackingStatusCode status)
{
    ReLOCCandidate candidate;
    candidate.frameId = frameId;
    candidate.source = ReLOCCandidateSource::CoarseAlignment;
    candidate.stage = ReLOCFailureStage::CoarseAlignment;
    candidate.status = status;
    candidate.pose = coarse.pose;
    candidate.poseValid = coarse.poseValid;
    candidate.residual = coarse.roughResidual;
    candidate.correspondenceCount = coarse.correspondenceCount;
    candidate.candidateValid = coarse.poseValid;
    candidate.selectable = false;
    return candidate;
}

ReLOCCandidate makeFineCandidate(int frameId,
                                 const LegacyIcpReferenceAlignmentResult& fine,
                                 TrackingStatusCode status,
                                 bool poseValid,
                                 double selectedDelta,
                                 bool selectable)
{
    ReLOCCandidate candidate;
    candidate.frameId = frameId;
    candidate.source = ReLOCCandidateSource::FineAlignment;
    candidate.stage = ReLOCFailureStage::FineAlignment;
    candidate.status = status;
    candidate.pose = fine.pose;
    candidate.poseValid = poseValid;
    candidate.residual = fine.residual;
    candidate.overlap = fine.overlap;
    candidate.correspondenceCount = fine.correspondenceCount;
    candidate.candidateValid = fine.candidateValid;
    candidate.retVal = fine.retVal;
    candidate.selectedDelta = selectedDelta;
    candidate.selectable = selectable;
    return candidate;
}

void addTriangleIfValid(std::vector<Eigen::Vector3i>& faces,
                        const std::vector<Eigen::Vector3f>& vertices,
                        int a,
                        int b,
                        int c)
{
    if (a < 0 || b < 0 || c < 0) {
        return;
    }
    const Eigen::Vector3f edge0 = vertices[static_cast<std::size_t>(b)] -
                                  vertices[static_cast<std::size_t>(a)];
    const Eigen::Vector3f edge1 = vertices[static_cast<std::size_t>(c)] -
                                  vertices[static_cast<std::size_t>(a)];
    if (edge0.cross(edge1).squaredNorm() <= 1.0e-10F) {
        return;
    }
    faces.emplace_back(a, b, c);
}

TrackingResult<MeshTuple> buildFrameMesh(
    const SurfaceFrame& frame,
    const LegacyFeatureReLOCAdapterOptions& options)
{
    auto builtPointImage =
        buildLegacyPointImageFromSurfaceFrame(frame,
                                              options.framePointImageOptions);
    if (!builtPointImage) {
        return TrackingResult<MeshTuple>::failure(
            builtPointImage.code,
            kModule,
            builtPointImage.error.reason,
            builtPointImage.error.legacyCode);
    }

    const PointImage& pointImage = builtPointImage.value.pointImage;
    const int width = pointImage.get_image_width();
    const int height = pointImage.get_image_height();
    const std::size_t expectedCount =
        static_cast<std::size_t>(std::max(width, 0)) *
        static_cast<std::size_t>(std::max(height, 0));
    if (width <= 1 ||
        height <= 1 ||
        pointImage.get_vn() != expectedCount) {
        return TrackingResult<MeshTuple>::failure(
            TrackingStatusCode::InvalidInput,
            kModule,
            "ReLOC current-frame mesh requires an ordered PointImage");
    }

    std::vector<Eigen::Vector3f> vertices;
    vertices.reserve(static_cast<std::size_t>(
        std::max(builtPointImage.value.validPointCount, 0)));
    std::vector<int> vertexIndex(expectedCount, -1);

    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            const int pixelIndex = y * width + x;
            const Eigen::Vector3f& point =
                pointImage.get_vCoord(pixelIndex);
            if (!finitePoint(point)) {
                continue;
            }
            vertexIndex[static_cast<std::size_t>(pixelIndex)] =
                static_cast<int>(vertices.size());
            vertices.emplace_back(point);
        }
    }

    if (static_cast<int>(vertices.size()) < options.minFrameMeshVertices) {
        return TrackingResult<MeshTuple>::failure(
            TrackingStatusCode::InvalidInput,
            kModule,
            "ReLOC current-frame mesh has too few valid vertices");
    }

    std::vector<Eigen::Vector3i> faces;
    faces.reserve(static_cast<std::size_t>((width - 1) * (height - 1) * 2));
    const auto pixelVertex = [&](int x, int y) noexcept {
        return vertexIndex[static_cast<std::size_t>(y * width + x)];
    };
    for (int y = 0; y + 1 < height; ++y) {
        for (int x = 0; x + 1 < width; ++x) {
            const int v00 = pixelVertex(x, y);
            const int v10 = pixelVertex(x + 1, y);
            const int v01 = pixelVertex(x, y + 1);
            const int v11 = pixelVertex(x + 1, y + 1);
            if (v00 < 0 || v10 < 0 || v01 < 0 || v11 < 0) {
                continue;
            }
            addTriangleIfValid(faces, vertices, v00, v10, v11);
            addTriangleIfValid(faces, vertices, v00, v11, v01);
        }
    }

    if (static_cast<int>(faces.size()) < options.minFrameMeshFaces) {
        return TrackingResult<MeshTuple>::failure(
            TrackingStatusCode::InvalidInput,
            kModule,
            "ReLOC current-frame mesh has too few valid faces");
    }

    return TrackingResult<MeshTuple>::success(
        MeshTuple{std::move(vertices), std::move(faces)});
}

TrackingResult<Eigen::Matrix4f> runFeatureReLOC(
    MeshTuple fullMesh,
    MeshTuple frameMesh,
    const LegacyFeatureReLOCAdapterOptions& options,
    int& candidateCount)
{
    candidateCount = 0;
    std::unique_ptr<vtkPolyDataCollection, VtkObjectDeleter> collection(
        vtkPolyDataCollection::New());
    if (!collection) {
        return TrackingResult<Eigen::Matrix4f>::failure(
            TrackingStatusCode::HostMemory,
            kModule,
            "failed to allocate ReLOC VTK mesh collection");
    }

    vtkPolyData* fullPoly = ReLOC::ConvertToVtkPolyData(fullMesh);
    vtkPolyData* framePoly = ReLOC::ConvertToVtkPolyData(frameMesh);
    if (fullPoly == nullptr || framePoly == nullptr) {
        if (fullPoly != nullptr) {
            fullPoly->Delete();
        }
        if (framePoly != nullptr) {
            framePoly->Delete();
        }
        return TrackingResult<Eigen::Matrix4f>::failure(
            TrackingStatusCode::HostMemory,
            kModule,
            "failed to convert ReLOC meshes to VTK poly data");
    }

    collection->AddItem(fullPoly);
    collection->AddItem(framePoly);
    fullPoly->Delete();
    framePoly->Delete();

    vtkPolyDataCollection* rawCollection = collection.get();
    ReLOC::Preprocessing(rawCollection);

    ReLOC::ReLOC reloc;
    reloc.Verbose(options.verbose);
    reloc.GetFLAREParams().radiusInmeshRes_tangent =
        options.flareTangentRadiusInMeshResolution;
    reloc.GetFLAREParams().selector = "FLARE";
    std::vector<vtkTransform*>& transforms = reloc.Align(rawCollection);
    candidateCount = static_cast<int>(transforms.size());
    if (transforms.empty() || transforms.front() == nullptr) {
        return TrackingResult<Eigen::Matrix4f>::failure(
            TrackingStatusCode::ComputeFailed,
            kModule,
            "legacy ReLOC did not produce a valid transform");
    }

    std::vector<RigidMatrix> rigidMatrices;
    ReLOC::ConvertVTKTransformsToRigidMatrices(transforms, rigidMatrices);
    if (rigidMatrices.empty()) {
        return TrackingResult<Eigen::Matrix4f>::failure(
            TrackingStatusCode::ComputeFailed,
            kModule,
            "legacy ReLOC transform conversion produced no pose");
    }

    const Eigen::Matrix4f pose = rigidMatrices.front().matrixf();
    if (!finitePose(pose)) {
        return TrackingResult<Eigen::Matrix4f>::failure(
            TrackingStatusCode::ComputeFailed,
            kModule,
            "legacy ReLOC produced a non-finite pose");
    }
    return TrackingResult<Eigen::Matrix4f>::success(pose);
}

TrackingResult<ReLOCResult> failWithValue(ReLOCResult result,
                                          TrackingStatusCode code,
                                          ReLOCFailureStage stage,
                                          const std::string& reason)
{
    result.status = code;
    result.accepted = false;
    result.failureStage = stage;
    result.log.status = code;
    result.log.event = ReLOCLogEvent::RecoveryRejected;
    LogInfo(
        "TRACKING_V3_RELOC_ADAPTER_SUMMARY frameId={} accepted=false stage={} status={} reason={} mapV={} mapF={} projectionOrdinal={} projectionAttempts={} projectionSuccess={} projectionLastFrame={} frameV={} frameF={} candidates={} selectedDeltaMm={:.3f} refValid={} refSourceValid={} refNativeValid={} refOverlap={:.3f} coarseResidual={:.6f} coarseCorr={} coarsePoseValid={} fineResidual={:.6f} fineOverlap={:.3f} fineCorr={} fineFixedValid={} fineMovingValid={} fineCandidateValid={} fineRetVal={}",
        result.frameId,
        relocStageName(result.failureStage),
        static_cast<int>(code),
        reason,
        result.mapMeshVertexCount,
        result.mapMeshFaceCount,
        result.recoveryProjectionConsumedOrdinal,
        result.recoveryProjectionIntegrationAttemptCount,
        result.recoveryProjectionIntegrationSuccessCount,
        result.recoveryProjectionLastConsumedFrameId,
        result.frameMeshVertexCount,
        result.frameMeshFaceCount,
        result.candidateCount,
        result.selectedDelta,
        result.referenceValidCount,
        result.referenceSourceValidCount,
        result.referenceNativeValidCount,
        result.referenceOverlap,
        result.coarseResidual,
        result.coarseCorrespondenceCount,
        result.coarsePoseValid ? 1 : 0,
        result.fineResidual,
        result.fineOverlap,
        result.fineCorrespondenceCount,
        result.fineFixedValidCount,
        result.fineMovingValidCount,
        result.fineCandidateValid ? 1 : 0,
        result.fineRetVal);
    auto failure =
        TrackingResult<ReLOCResult>::failure(code, kModule, reason);
    failure.value = std::move(result);
    return failure;
}

LegacyIcpReferenceAlignerOptions legacyIcpOptionsFromFine(
    const PriorPoseFineAlignerOptions& fineOptions)
{
    LegacyIcpReferenceAlignerOptions options;
    options.iterations = fineOptions.legacyIcpIterations;
    options.fixedIterations = fineOptions.legacyIcpFixedIterations;
    options.distanceMm = fineOptions.legacyIcpDistanceMm;
    options.residualThresholdMm = fineOptions.legacyIcpResidualThresholdMm;
    options.residualThresholdMaxMm =
        fineOptions.legacyIcpResidualThresholdMaxMm;
    options.rataRay = fineOptions.legacyIcpRataRay;
    options.rataRayMax = fineOptions.legacyIcpRataRayMax;
    options.corrDeleteRatio = fineOptions.legacyIcpCorrDeleteRatio;
    options.viewBoxMm = fineOptions.legacyIcpViewBoxMm;
    options.useBoxDepth = fineOptions.legacyIcpUseBoxDepth;
    options.leftUpCoor = fineOptions.legacyParticleReferenceLeftUpCoor;
    return options;
}

} // namespace

LegacyFeatureReLOCAdapter::LegacyFeatureReLOCAdapter()
    : LegacyFeatureReLOCAdapter(LegacyFeatureReLOCAdapterOptions{})
{
}

LegacyFeatureReLOCAdapter::LegacyFeatureReLOCAdapter(
    LegacyFeatureReLOCAdapterOptions options)
    : options_(std::move(options))
    , coarseAligner_(options_.coarseOptions)
    , legacyIcp_(options_.fineOptions)
{
    options_.framePointImageOptions.sampleX =
        std::max(options_.framePointImageOptions.sampleX, 1);
    options_.framePointImageOptions.sampleY =
        std::max(options_.framePointImageOptions.sampleY, 1);
    options_.framePointImageOptions.requireCamera = true;
    options_.framePointImageOptions.noValidPointsReason =
        "ReLOC current frame has no valid points";
}

LegacyFeatureReLOCAdapter::~LegacyFeatureReLOCAdapter() = default;

bool LegacyFeatureReLOCAdapter::available() const noexcept
{
    return true;
}

TrackingResult<ReLOCResult> LegacyFeatureReLOCAdapter::tryRecover(
    const ReLOCRequest& request)
{
    ReLOCResult result;
    result.frameId = request.frameId;
    result.status = TrackingStatusCode::InvalidInput;
    result.log.event = ReLOCLogEvent::RecoveryRequested;
    result.log.frameId = request.frameId;
    result.log.triggerReason = request.triggerReason;

    if (request.frame == nullptr || request.surfaceMap == nullptr) {
        return failWithValue(
            result,
            TrackingStatusCode::InvalidInput,
            ReLOCFailureStage::Input,
            "legacy feature ReLOC requires a current frame and surface map");
    }

    auto mapMesh = request.surfaceMap->extractMesh();
    captureRecoveryProjectionStats(request.surfaceMap, result);
    if (mapMesh) {
        result.mapMeshVertexCount =
            static_cast<int>(mapMesh.value.vertices.size());
        result.mapMeshFaceCount = static_cast<int>(mapMesh.value.faces.size());
    }
    if (!mapMesh || static_cast<int>(mapMesh.value.vertices.size()) <
                        options_.minMapMeshVertices ||
        mapMesh.value.faces.empty()) {
        return failWithValue(
            result,
            mapMesh ? TrackingStatusCode::InvalidInput : mapMesh.code,
            ReLOCFailureStage::MapMesh,
            mapMesh ? "ReLOC map mesh is too small"
                    : mapMesh.error.reason);
    }

    auto frameMesh = buildFrameMesh(*request.frame, options_);
    if (!frameMesh) {
        return failWithValue(result,
                             frameMesh.code,
                             ReLOCFailureStage::FrameMesh,
                             frameMesh.error.reason);
    }
    result.frameMeshVertexCount = meshVertexCount(frameMesh.value);
    result.frameMeshFaceCount = meshFaceCount(frameMesh.value);

    MeshTuple fullMesh{std::move(mapMesh.value.vertices),
                       std::move(mapMesh.value.faces)};
    int candidateCount = 0;
    auto relocPose =
        runFeatureReLOC(std::move(fullMesh),
                        std::move(frameMesh.value),
                        options_,
                        candidateCount);
    result.candidateCount = candidateCount;
    result.log.candidateCount = candidateCount;
    if (!relocPose) {
        return failWithValue(result,
                             relocPose.code,
                             ReLOCFailureStage::FeatureReLOC,
                             relocPose.error.reason);
    }
    result.candidates.push_back(makeFeaturePoseCandidate(request.frameId,
                                                         relocPose.value,
                                                         true,
                                                         candidateCount));

    SurfaceMapReferenceRequest referenceRequest;
    referenceRequest.frameId = request.frameId;
    referenceRequest.frame = request.frame;
    referenceRequest.predictedPose = relocPose.value;
    referenceRequest.predictedPoseValid = true;
    referenceRequest.predictedPoseSource = MotionPriorSource::Reloc;
    referenceRequest.lastAcceptedPose = relocPose.value;
    referenceRequest.lastAcceptedPoseValid = false;
    referenceRequest.lastAcceptedFrameId = -1;
    referenceRequest.lastAcceptedFrame = nullptr;
    referenceRequest.guideFrameAvailable = false;
    referenceRequest.forceUnguidedRaycast = true;
    referenceRequest.allowReferenceRescue = true;
    referenceRequest.referenceSource = ReferenceSource::TsdfRaycast;

    auto reference = request.surfaceMap->buildReference(referenceRequest);
    captureRecoveryProjectionStats(request.surfaceMap, result);
    if (reference) {
        result.referenceValidCount =
            reference.value.reference.quality.validCount;
        result.referenceSourceValidCount =
            reference.value.reference.quality.sourceValidCount;
        result.referenceNativeValidCount =
            nativeReferenceValidCount(reference.value.reference);
        result.referenceOverlap = reference.value.reference.quality.overlap;
    }
    if (!reference) {
        return failWithValue(
            result,
            reference.code,
            ReLOCFailureStage::RaycastReference,
            reference.error.reason);
    }
    const ReferenceResult& raycastReference = reference.value.reference;
    if (raycastReference.source != ReferenceSource::TsdfRaycast ||
        !hasLegacyIcpReferenceView(raycastReference) ||
        !raycastReference.orderedReferencePoseValid) {
        return failWithValue(result,
                             TrackingStatusCode::InvalidInput,
                             ReLOCFailureStage::RaycastReference,
                             "ReLOC raycast reference is unavailable");
    }

    CoarseAlignmentRequest coarseRequest;
    coarseRequest.frameId = request.frameId;
    coarseRequest.frame = request.frame;
    coarseRequest.reference = reference.value.reference;
    coarseRequest.predictedPose = relocPose.value;
    coarseRequest.predictedPoseValid = true;
    coarseRequest.predictedPoseSource = MotionPriorSource::Reloc;
    coarseRequest.lastAcceptedPose = request.lastAcceptedPose;
    coarseRequest.lastAcceptedPoseValid = request.lastAcceptedPoseValid;
    auto coarse = coarseAligner_.align(coarseRequest);
    result.coarseResidual = coarse.value.roughResidual;
    result.coarseCorrespondenceCount = coarse.value.correspondenceCount;
    result.coarsePoseValid = coarse.value.poseValid;
    result.candidates.push_back(makeCoarseCandidate(
        request.frameId,
        coarse.value,
        coarse ? TrackingStatusCode::Ok : coarse.code));
    if (!coarse || !coarse.value.poseValid) {
        return failWithValue(result,
                             coarse ? TrackingStatusCode::ComputeFailed
                                    : coarse.code,
                             ReLOCFailureStage::CoarseAlignment,
                             coarse ? "ReLOC particle rough alignment failed"
                                    : coarse.error.reason);
    }

    LegacyIcpReferenceAlignmentRequest icpRequest;
    icpRequest.frameId = request.frameId;
    icpRequest.currentFrame = request.frame;
    icpRequest.referenceFrame = reference.value.reference.orderedReferenceFrame;
    icpRequest.referencePose = reference.value.reference.orderedReferencePose;
    icpRequest.referencePoseValid = true;
    icpRequest.initialPose = coarse.value.pose;
    icpRequest.initialPoseValid = true;
    icpRequest.nativeReferenceView =
        reference.value.reference.nativeReferenceView;
    icpRequest.nativeReferenceViewKind =
        reference.value.reference.nativeReferenceViewKind;
    auto refined = legacyIcp_.align(icpRequest);
    result.residual = refined.value.residual;
    result.overlap = refined.value.overlap;
    result.correspondenceCount = refined.value.correspondenceCount;
    result.fineResidual = refined.value.residual;
    result.fineOverlap = refined.value.overlap;
    result.fineCorrespondenceCount = refined.value.correspondenceCount;
    result.fineFixedValidCount = refined.value.fixedValidCount;
    result.fineMovingValidCount = refined.value.movingValidCount;
    result.fineCandidateValid = refined.value.candidateValid;
    result.fineRetVal = refined.value.retVal;
    result.selectedDelta =
        static_cast<double>((refined.value.pose * relocPose.value.inverse())
                                .block<3, 1>(0, 3)
                                .norm());
    result.log.selectedDelta = result.selectedDelta;
    const bool finePoseValid = refined && finitePose(refined.value.pose);
    const bool fineCandidateSelectable =
        refined &&
        finePoseValid &&
        refined.value.candidateValid &&
        refined.value.residual <= options_.maxFineResidualMm;
    result.candidates.push_back(makeFineCandidate(
        request.frameId,
        refined.value,
        refined ? TrackingStatusCode::Ok : refined.code,
        finePoseValid,
        result.selectedDelta,
        fineCandidateSelectable));
    if (!refined || !refined.value.candidateValid ||
        refined.value.residual > options_.maxFineResidualMm) {
        return failWithValue(
            result,
            refined ? TrackingStatusCode::ComputeFailed : refined.code,
            ReLOCFailureStage::FineAlignment,
            refined ? "ReLOC legacy ICP refinement failed quality checks"
                    : refined.error.reason);
    }

    result.selectedDelta = 0.0;
    result.status = TrackingStatusCode::Ok;
    result.accepted = false;
    result.failureStage = ReLOCFailureStage::FineAlignment;
    result.pose = Eigen::Matrix4f::Identity();
    result.poseValid = false;
    result.selectedCandidateSource = ReLOCCandidateSource::None;
    result.log.event = ReLOCLogEvent::RecoveryRequested;
    result.log.level = ReLOCLogLevel::Info;
    result.log.status = TrackingStatusCode::Ok;
    result.log.selectedCandidateSource = ReLOCCandidateSource::None;
    result.log.selectedDelta = 0.0;
    LogInfo(
        "TRACKING_V3_RELOC_ADAPTER_SUMMARY frameId={} accepted=false stage={} status={} reason=candidate_facts mapV={} mapF={} projectionOrdinal={} projectionAttempts={} projectionSuccess={} projectionLastFrame={} frameV={} frameF={} candidates={} selectedDeltaMm={:.3f} refValid={} refSourceValid={} refNativeValid={} refOverlap={:.3f} coarseResidual={:.6f} coarseCorr={} coarsePoseValid={} fineResidual={:.6f} fineOverlap={:.3f} fineCorr={} fineFixedValid={} fineMovingValid={} fineCandidateValid={} fineRetVal={}",
        result.frameId,
        relocStageName(result.failureStage),
        static_cast<int>(result.status),
        result.mapMeshVertexCount,
        result.mapMeshFaceCount,
        result.recoveryProjectionConsumedOrdinal,
        result.recoveryProjectionIntegrationAttemptCount,
        result.recoveryProjectionIntegrationSuccessCount,
        result.recoveryProjectionLastConsumedFrameId,
        result.frameMeshVertexCount,
        result.frameMeshFaceCount,
        result.candidateCount,
        result.selectedDelta,
        result.referenceValidCount,
        result.referenceSourceValidCount,
        result.referenceNativeValidCount,
        result.referenceOverlap,
        result.coarseResidual,
        result.coarseCorrespondenceCount,
        result.coarsePoseValid ? 1 : 0,
        result.fineResidual,
        result.fineOverlap,
        result.fineCorrespondenceCount,
        result.fineFixedValidCount,
        result.fineMovingValidCount,
        result.fineCandidateValid ? 1 : 0,
        result.fineRetVal);
    return TrackingResult<ReLOCResult>::success(result);
}

const LegacyFeatureReLOCAdapterOptions&
LegacyFeatureReLOCAdapter::options() const noexcept
{
    return options_;
}

LegacyFeatureReLOCAdapterOptions makeLegacyFeatureReLOCAdapterOptions(
    const LegacyRaycastParticleCoarseAlignerOptions& coarseOptions,
    const PriorPoseFineAlignerOptions& fineOptions)
{
    LegacyFeatureReLOCAdapterOptions options;
    options.coarseOptions = coarseOptions;
    options.fineOptions = legacyIcpOptionsFromFine(fineOptions);
    options.framePointImageOptions.sampleX =
        std::max(fineOptions.legacyParticleReferenceSampleX, 1);
    options.framePointImageOptions.sampleY =
        std::max(fineOptions.legacyParticleReferenceSampleY, 1);
    options.framePointImageOptions.leftUpCoor =
        fineOptions.legacyParticleReferenceLeftUpCoor;
    options.framePointImageOptions.requireCamera = true;
    options.framePointImageOptions.enableColor = true;
    return options;
}

} // namespace aidite::slam::tracking_v3
