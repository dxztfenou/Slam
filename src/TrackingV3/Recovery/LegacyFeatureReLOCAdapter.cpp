#include "TrackingV3/Recovery/LegacyFeatureReLOCAdapter.h"

#include "DataStructures/PointImage.h"
#include "DataStructures/RigidMatrix.h"
#include "FusionTsdf.hpp"
#include "LeafTSDFTeeth.h"
#include "Log.h"
#include "MiddleTree.h"
#include "RealtimeMarchingCubes.h"
#include "ReLoc/ReLOC.h"
#include "ReLoc/ReLOC_utils.h"
#include "TrackingV3/Commit/AcceptedFrameMapProjections.h"
#include "TrackingV3/Map/LegacyOctreeTsdfBackend.h"
#include "TrackingV3/Map/SurfaceMap.h"
#include "TrackingV3/Reference/ReferenceTypes.h"
#include "TrackingV3/Surface/SurfaceTensor.h"

#include <tbb/concurrent_vector.h>
#include <vtkObjectBase.h>
#include <vtkPolyData.h>
#include <vtkPolyDataCollection.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <future>
#include <memory>
#include <numeric>
#include <string>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>

namespace aidite::slam::tracking_v3 {

namespace {

constexpr uint64_t kFrameMeshFingerprintOffset = 1469598103934665603ULL;

uint64_t appendFingerprint(uint64_t hash, uint64_t value) noexcept
{
    constexpr uint64_t kPrime = 1099511628211ULL;
    for (int byte = 0; byte < 8; ++byte) {
        hash ^= (value >> (byte * 8)) & 0xffULL;
        hash *= kPrime;
    }
    return hash;
}

uint64_t floatBits(float value) noexcept
{
    uint32_t bits = 0U;
    static_assert(sizeof(bits) == sizeof(value));
    std::memcpy(&bits, &value, sizeof(bits));
    return bits;
}

template <typename Key>
uint64_t hashKeySequence(const std::vector<Key>& keys) noexcept
{
    uint64_t hash = kFrameMeshFingerprintOffset;
    hash = appendFingerprint(hash, static_cast<uint64_t>(keys.size()));
    for (const auto& key : keys) {
        for (const auto value : key) {
            hash = appendFingerprint(hash, static_cast<uint64_t>(value));
        }
    }
    return hash;
}

template <typename Key>
uint64_t hashKeySet(std::vector<Key> keys) noexcept
{
    std::sort(keys.begin(), keys.end());
    return hashKeySequence(keys);
}

using FrameMeshTuple =
    std::tuple<std::vector<Eigen::Vector3f>, std::vector<Eigen::Vector3i>>;
using VertexKey = std::array<uint32_t, 3>;
using TriangleKey = std::array<uint32_t, 9>;

VertexKey vertexBits(const Eigen::Vector3f& vertex) noexcept
{
    return {static_cast<uint32_t>(floatBits(vertex.x())),
            static_cast<uint32_t>(floatBits(vertex.y())),
            static_cast<uint32_t>(floatBits(vertex.z()))};
}

TriangleKey triangleBits(const std::array<Eigen::Vector3f, 3>& vertices,
                         bool normalizeStart) noexcept
{
    std::array<VertexKey, 3> keys = {
        vertexBits(vertices[0]), vertexBits(vertices[1]),
        vertexBits(vertices[2])};
    int first = 0;
    if (normalizeStart && keys[1] < keys[first]) {
        first = 1;
    }
    if (normalizeStart && keys[2] < keys[first]) {
        first = 2;
    }

    TriangleKey result{};
    for (int vertex = 0; vertex < 3; ++vertex) {
        const VertexKey& key =
            keys[static_cast<std::size_t>((first + vertex) % 3)];
        for (int component = 0; component < 3; ++component) {
            result[static_cast<std::size_t>(vertex * 3 + component)] =
                key[static_cast<std::size_t>(component)];
        }
    }
    return result;
}

void captureMeshBoundaryFingerprint(const FrameMeshTuple& mesh,
                                    bool canonical,
                                    ReLOCFrameMeshDiagnostics& diagnostics)
{
    const auto& vertices = std::get<0>(mesh);
    const auto& faces = std::get<1>(mesh);
    std::vector<VertexKey> vertexKeys;
    vertexKeys.reserve(vertices.size());
    for (const Eigen::Vector3f& vertex : vertices) {
        vertexKeys.emplace_back(vertexBits(vertex));
    }

    std::vector<TriangleKey> triangleOrder;
    std::vector<TriangleKey> triangleSet;
    triangleOrder.reserve(faces.size());
    triangleSet.reserve(faces.size());
    for (const Eigen::Vector3i& face : faces) {
        if (face.x() < 0 || face.y() < 0 || face.z() < 0 ||
            face.x() >= static_cast<int>(vertices.size()) ||
            face.y() >= static_cast<int>(vertices.size()) ||
            face.z() >= static_cast<int>(vertices.size())) {
            continue;
        }
        const std::array<Eigen::Vector3f, 3> triangle = {
            vertices[static_cast<std::size_t>(face.x())],
            vertices[static_cast<std::size_t>(face.y())],
            vertices[static_cast<std::size_t>(face.z())]};
        triangleOrder.emplace_back(triangleBits(triangle, false));
        triangleSet.emplace_back(triangleBits(triangle, true));
    }

    const uint64_t vertexOrderHash = hashKeySequence(vertexKeys);
    const uint64_t vertexSetHash = hashKeySet(vertexKeys);
    const uint64_t triangleOrderHash = hashKeySequence(triangleOrder);
    const uint64_t triangleSetHash = hashKeySet(triangleSet);
    if (canonical) {
        diagnostics.canonicalMeshVertexCount =
            static_cast<int>(vertices.size());
        diagnostics.canonicalMeshFaceCount = static_cast<int>(faces.size());
        diagnostics.canonicalMeshVertexOrderFingerprint = vertexOrderHash;
        diagnostics.canonicalMeshVertexSetFingerprint = vertexSetHash;
        diagnostics.canonicalMeshTriangleOrderFingerprint = triangleOrderHash;
        diagnostics.canonicalMeshTriangleSetFingerprint = triangleSetHash;
    } else {
        diagnostics.rawMeshVertexCount = static_cast<int>(vertices.size());
        diagnostics.rawMeshFaceCount = static_cast<int>(faces.size());
        diagnostics.rawMeshVertexOrderFingerprint = vertexOrderHash;
        diagnostics.rawMeshVertexSetFingerprint = vertexSetHash;
        diagnostics.rawMeshTriangleOrderFingerprint = triangleOrderHash;
        diagnostics.rawMeshTriangleSetFingerprint = triangleSetHash;
    }
}

void capturePointImageBoundaryFingerprint(
    const PointImage& pointImage,
    ReLOCFrameMeshDiagnostics& diagnostics) noexcept
{
    const int slotCount = static_cast<int>(pointImage.get_vn());
    diagnostics.inputPointSlotCount = slotCount;
    const auto& positions = pointImage.get_vCoords();
    const auto& normals = pointImage.get_vNrvs();
    const auto& weights = pointImage.get_vWeights();
    uint64_t positionHash = kFrameMeshFingerprintOffset;
    uint64_t normalHash = kFrameMeshFingerprintOffset;
    uint64_t weightHash = kFrameMeshFingerprintOffset;
    positionHash = appendFingerprint(positionHash,
                                     static_cast<uint64_t>(slotCount));
    normalHash = appendFingerprint(normalHash,
                                   static_cast<uint64_t>(slotCount));
    weightHash = appendFingerprint(weightHash,
                                   static_cast<uint64_t>(slotCount));

    int validCount = 0;
    for (int index = 0; index < slotCount; ++index) {
        const std::size_t slot = static_cast<std::size_t>(index);
        const Eigen::Vector3f point = slot < positions.size()
            ? positions[slot]
            : Eigen::Vector3f::Zero();
        const Eigen::Vector3f normal = slot < normals.size()
            ? normals[slot]
            : Eigen::Vector3f::Zero();
        const float weight = slot < weights.size() ? weights[slot] : 0.0F;
        positionHash = appendFingerprint(positionHash, floatBits(point.x()));
        positionHash = appendFingerprint(positionHash, floatBits(point.y()));
        positionHash = appendFingerprint(positionHash, floatBits(point.z()));
        normalHash = appendFingerprint(normalHash, floatBits(normal.x()));
        normalHash = appendFingerprint(normalHash, floatBits(normal.y()));
        normalHash = appendFingerprint(normalHash, floatBits(normal.z()));
        weightHash = appendFingerprint(weightHash, floatBits(weight));

        if (std::abs(point.z()) < 1.0e-6F ||
            std::abs(normal.z()) < 1.0e-6F || point.hasNaN() ||
            normal.hasNaN() || weight < 1.0e-6F) {
            continue;
        }
        ++validCount;
    }
    diagnostics.inputValidPointCount = validCount;
    diagnostics.inputPositionFingerprint = positionHash;
    diagnostics.inputNormalFingerprint = normalHash;
    diagnostics.inputWeightFingerprint = weightHash;
}

} // namespace

struct LegacyReLOCFrameMeshBuilder {
    using MeshTuple = FrameMeshTuple;

    explicit LegacyReLOCFrameMeshBuilder(
        const LegacyFeatureReLOCAdapterOptions& options)
        : treeDepth(std::max(options.frameMeshTreeDepth, 10))
        , pointDis(std::isfinite(options.frameMeshPointDisMm) &&
                       options.frameMeshPointDisMm > 0.0F
                  ? options.frameMeshPointDisMm
                  : 0.2F)
        , codeNum(std::max(options.frameMeshCodeNum, 1))
    {
    }

    static void canonicalizeMesh(MeshTuple& mesh)
    {
        using TriangleKey = std::array<std::uint32_t, 9>;
        struct Triangle {
            std::array<Eigen::Vector3f, 3> vertices{};
            TriangleKey key{};
        };

        const auto floatBits = [](float value) noexcept {
            std::uint32_t bits = 0U;
            static_assert(sizeof(bits) == sizeof(value));
            std::memcpy(&bits, &value, sizeof(bits));
            return bits;
        };
        const auto vertexKey = [&](const Eigen::Vector3f& vertex) {
            return std::array<std::uint32_t, 3>{
                floatBits(vertex.x()), floatBits(vertex.y()),
                floatBits(vertex.z())};
        };
        const auto triangleKey = [&](const std::array<Eigen::Vector3f, 3>&
                                         vertices) {
            TriangleKey key{};
            std::size_t offset = 0U;
            for (const Eigen::Vector3f& vertex : vertices) {
                const auto keyPart = vertexKey(vertex);
                key[offset++] = keyPart[0];
                key[offset++] = keyPart[1];
                key[offset++] = keyPart[2];
            }
            return key;
        };
        const auto vertexLess = [&](const Eigen::Vector3f& lhs,
                                    const Eigen::Vector3f& rhs) {
            const auto lhsKey = vertexKey(lhs);
            const auto rhsKey = vertexKey(rhs);
            return std::lexicographical_compare(
                lhsKey.begin(), lhsKey.end(), rhsKey.begin(), rhsKey.end());
        };

        const auto& sourceVertices = std::get<0>(mesh);
        const auto& sourceFaces = std::get<1>(mesh);
        std::vector<Triangle> triangles;
        triangles.reserve(sourceFaces.size());

        for (const Eigen::Vector3i& face : sourceFaces) {
            if (face.x() < 0 || face.y() < 0 || face.z() < 0 ||
                face.x() >= static_cast<int>(sourceVertices.size()) ||
                face.y() >= static_cast<int>(sourceVertices.size()) ||
                face.z() >= static_cast<int>(sourceVertices.size())) {
                continue;
            }

            const std::array<Eigen::Vector3f, 3> sourceTriangle = {
                sourceVertices[static_cast<std::size_t>(face.x())],
                sourceVertices[static_cast<std::size_t>(face.y())],
                sourceVertices[static_cast<std::size_t>(face.z())]};

            int first = 0;
            if (vertexLess(sourceTriangle[1], sourceTriangle[first])) {
                first = 1;
            }
            if (vertexLess(sourceTriangle[2], sourceTriangle[first])) {
                first = 2;
            }

            Triangle triangle;
            triangle.vertices = {
                sourceTriangle[static_cast<std::size_t>(first)],
                sourceTriangle[static_cast<std::size_t>((first + 1) % 3)],
                sourceTriangle[static_cast<std::size_t>((first + 2) % 3)]};
            triangle.key = triangleKey(triangle.vertices);
            triangles.emplace_back(std::move(triangle));
        }

        std::sort(triangles.begin(), triangles.end(),
                  [](const Triangle& lhs, const Triangle& rhs) noexcept {
                      return std::lexicographical_compare(
                          lhs.key.begin(), lhs.key.end(), rhs.key.begin(),
                          rhs.key.end());
                  });

        std::vector<Eigen::Vector3f> vertices;
        std::vector<Eigen::Vector3i> faces;
        vertices.reserve(triangles.size() * 3U);
        faces.reserve(triangles.size());
        for (const Triangle& triangle : triangles) {
            const int base = static_cast<int>(vertices.size());
            vertices.insert(vertices.end(), triangle.vertices.begin(),
                            triangle.vertices.end());
            faces.emplace_back(base, base + 1, base + 2);
        }

        std::get<0>(mesh) = std::move(vertices);
        std::get<1>(mesh) = std::move(faces);
    }

    TrackingResult<MeshTuple> build(
        const PointImage& pointImage,
        const LegacyFeatureReLOCAdapterOptions& options,
        ReLOCFrameMeshDiagnostics& diagnostics)
    {
        if (pointImage.count_vaildNum() < options.minFrameMeshVertices) {
            return TrackingResult<MeshTuple>::failure(
                TrackingStatusCode::InvalidInput,
                "LegacyFeatureReLOCAdapter",
                "legacy one-frame ReLOC mesh has too few input points");
        }
        if (!fusion) {
            LeafTSDFTeeth::initCubeInfoPool();
            fusion = std::make_unique<FusionTsdf<LeafTSDFTeeth>>(
                treeDepth, pointDis, 1.5F, 3, codeNum, 1, 7, 20U, true);
        }

        fusion->reset_leaf();
        RigidMatrix identity;
        identity.set_identity();
        tbb::concurrent_vector<MiddleTree::middleTreeNode*> changedNodes;
        if (!fusion->fusion_one_frame_speckle_parallel_teeth(
                pointImage, identity, changedNodes, 1)) {
            return TrackingResult<MeshTuple>::failure(
                TrackingStatusCode::ComputeFailed,
                "LegacyFeatureReLOCAdapter",
                "legacy one-frame ReLOC mesh fusion failed");
        }

        const auto& tree = fusion->get_fusion_tree();
        diagnostics.treeShiftFingerprint = kFrameMeshFingerprintOffset;
        diagnostics.treeShiftFingerprint = appendFingerprint(
            diagnostics.treeShiftFingerprint,
            floatBits(tree.get_treeShift().x()));
        diagnostics.treeShiftFingerprint = appendFingerprint(
            diagnostics.treeShiftFingerprint,
            floatBits(tree.get_treeShift().y()));
        diagnostics.treeShiftFingerprint = appendFingerprint(
            diagnostics.treeShiftFingerprint,
            floatBits(tree.get_treeShift().z()));
        const auto& leafPool = tree.get_leaf().leaf;
        using LeafKey = std::array<uint64_t, 5>;
        std::vector<std::array<uint64_t, 3>> coordinateKeys;
        std::vector<LeafKey> dataKeys;
        coordinateKeys.reserve(static_cast<std::size_t>(leafPool.size()));
        dataKeys.reserve(static_cast<std::size_t>(leafPool.size()));
        uint64_t coordinateOrderHash = kFrameMeshFingerprintOffset;
        uint64_t dataOrderHash = kFrameMeshFingerprintOffset;
        for (uint64_t leafId = 0; leafId < leafPool.size(); ++leafId) {
            const auto& leafNode = leafPool[leafId];
            if (leafNode.leafCoor.x() < 0 || leafNode.leafCoor.y() < 0 ||
                leafNode.leafCoor.z() < 0) {
                continue;
            }
            const std::array<uint64_t, 3> coordinate = {
                static_cast<uint16_t>(leafNode.leafCoor.x()),
                static_cast<uint16_t>(leafNode.leafCoor.y()),
                static_cast<uint16_t>(leafNode.leafCoor.z())};
            const LeafKey data = {
                coordinate[0], coordinate[1], coordinate[2],
                floatBits(leafNode.leafData.get_tsdf()),
                floatBits(leafNode.leafData.get_weight())};
            coordinateKeys.emplace_back(coordinate);
            dataKeys.emplace_back(data);
            for (const auto value : coordinate) {
                coordinateOrderHash = appendFingerprint(
                    coordinateOrderHash, value);
            }
            for (const auto value : data) {
                dataOrderHash = appendFingerprint(dataOrderHash, value);
            }
        }
        diagnostics.tsdfLeafCount = static_cast<int>(dataKeys.size());
        coordinateOrderHash = appendFingerprint(
            coordinateOrderHash,
            static_cast<uint64_t>(diagnostics.tsdfLeafCount));
        dataOrderHash = appendFingerprint(
            dataOrderHash,
            static_cast<uint64_t>(diagnostics.tsdfLeafCount));
        diagnostics.tsdfLeafCoordinateOrderFingerprint = coordinateOrderHash;
        diagnostics.tsdfLeafCoordinateSetFingerprint =
            hashKeySet(std::move(coordinateKeys));
        diagnostics.tsdfLeafDataOrderFingerprint = dataOrderHash;
        diagnostics.tsdfLeafDataSetFingerprint = hashKeySet(std::move(dataKeys));

        MeshTuple mesh;
        marchingCubes.GetShowDataOctreeMeshData(fusion->get_fusion_tree(),
                                                 mesh);
        captureMeshBoundaryFingerprint(mesh, false, diagnostics);
        canonicalizeMesh(mesh);
        captureMeshBoundaryFingerprint(mesh, true, diagnostics);
        if (static_cast<int>(std::get<0>(mesh).size()) <
                options.minFrameMeshVertices ||
            static_cast<int>(std::get<1>(mesh).size()) <
                options.minFrameMeshFaces) {
            return TrackingResult<MeshTuple>::failure(
                TrackingStatusCode::InvalidInput,
                "LegacyFeatureReLOCAdapter",
                "legacy one-frame ReLOC mesh has too few vertices or faces");
        }
        return TrackingResult<MeshTuple>::success(std::move(mesh));
    }

    int treeDepth = 13;
    float pointDis = 0.2F;
    int codeNum = 1;
    std::unique_ptr<FusionTsdf<LeafTSDFTeeth>> fusion{};
    RealtimeMarchingCubes<LeafTSDFTeeth> marchingCubes{};
};

namespace {

constexpr const char* kModule = "LegacyFeatureReLOCAdapter";
constexpr int kFrameMeshBuildNone = 0;
constexpr int kFrameMeshBuildLegacyOneFrameTsdf = 1;
constexpr int kFrameMeshBuildDirectGrid = 2;

using MeshTuple =
    std::tuple<std::vector<Eigen::Vector3f>, std::vector<Eigen::Vector3i>>;

struct FrameMeshBuild {
    MeshTuple mesh{};
    int mode = kFrameMeshBuildNone;
    bool fallbackUsed = false;
    std::string fallbackReason{};
    ReLOCFrameMeshDiagnostics diagnostics{};
};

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

uint64_t appendTensorShapeFingerprint(uint64_t hash,
                                      const SurfaceTensor& tensor) noexcept
{
    hash = appendFingerprint(hash, static_cast<uint64_t>(tensor.rank()));
    for (int dimension = 0; dimension < tensor.rank(); ++dimension) {
        hash = appendFingerprint(
            hash, static_cast<uint64_t>(tensor.dim(dimension)));
    }
    return hash;
}

void captureRaycastOrderedFrameFingerprint(
    const SurfaceFrame* frame,
    ReLOCRefinementInputDiagnostics& diagnostics) noexcept
{
    if (frame == nullptr) {
        return;
    }
    const auto positions = frame->storage().tensor(SurfaceAttributeKey::Positions);
    const auto normals = frame->storage().tensor(SurfaceAttributeKey::Normals);
    if (!positions || positions.value == nullptr ||
        positions.value->scalarType() != SurfaceScalarType::Float32 ||
        positions.value->rank() != 3 || positions.value->dim(2) < 3 ||
        positions.value->data() == nullptr || !normals ||
        normals.value == nullptr ||
        normals.value->scalarType() != SurfaceScalarType::Float32 ||
        normals.value->rank() != 3 || normals.value->dim(0) != positions.value->dim(0) ||
        normals.value->dim(1) != positions.value->dim(1) ||
        normals.value->dim(2) < 3 || normals.value->data() == nullptr) {
        return;
    }

    constexpr uint64_t kOffset = 1469598103934665603ULL;
    const int64_t height = positions.value->dim(0);
    const int64_t width = positions.value->dim(1);
    const int positionChannels = static_cast<int>(positions.value->dim(2));
    const int normalChannels = static_cast<int>(normals.value->dim(2));
    diagnostics.raycastOrderedPointSlotCount =
        static_cast<int>(height * width);
    diagnostics.raycastOrderedPositionFingerprint =
        appendTensorShapeFingerprint(kOffset, *positions.value);
    diagnostics.raycastOrderedNormalFingerprint =
        appendTensorShapeFingerprint(kOffset, *normals.value);
    diagnostics.raycastOrderedValidityFingerprint = kOffset;

    const auto* positionValues =
        static_cast<const float*>(positions.value->data());
    const auto* normalValues =
        static_cast<const float*>(normals.value->data());
    for (int slot = 0; slot < diagnostics.raycastOrderedPointSlotCount; ++slot) {
        const std::size_t positionBase = static_cast<std::size_t>(slot) *
            static_cast<std::size_t>(positionChannels);
        const std::size_t normalBase = static_cast<std::size_t>(slot) *
            static_cast<std::size_t>(normalChannels);
        for (int channel = 0; channel < 3; ++channel) {
            diagnostics.raycastOrderedPositionFingerprint = appendFingerprint(
                diagnostics.raycastOrderedPositionFingerprint,
                floatBits(positionValues[positionBase +
                                         static_cast<std::size_t>(channel)]));
            diagnostics.raycastOrderedNormalFingerprint = appendFingerprint(
                diagnostics.raycastOrderedNormalFingerprint,
                floatBits(normalValues[normalBase +
                                       static_cast<std::size_t>(channel)]));
        }
    }

    const auto validity = frame->storage().tensor(SurfaceAttributeKey::Validity);
    if (!validity || validity.value == nullptr ||
        validity.value->scalarType() != SurfaceScalarType::UInt8 ||
        validity.value->rank() != 3 || validity.value->dim(0) != height ||
        validity.value->dim(1) != width || validity.value->dim(2) < 1 ||
        validity.value->data() == nullptr) {
        diagnostics.raycastOrderedValidityFingerprint = appendFingerprint(
            diagnostics.raycastOrderedValidityFingerprint, 0U);
        return;
    }

    diagnostics.raycastOrderedValidityFingerprint = appendTensorShapeFingerprint(
        diagnostics.raycastOrderedValidityFingerprint, *validity.value);
    const auto* validityValues =
        static_cast<const unsigned char*>(validity.value->data());
    const int validityChannels = static_cast<int>(validity.value->dim(2));
    for (int slot = 0; slot < diagnostics.raycastOrderedPointSlotCount; ++slot) {
        diagnostics.raycastOrderedValidityFingerprint = appendFingerprint(
            diagnostics.raycastOrderedValidityFingerprint,
            validityValues[static_cast<std::size_t>(slot) *
                           static_cast<std::size_t>(validityChannels)]);
    }
}

void captureCoarseRefinementInputDiagnostics(
    const CoarseAlignmentResult& coarse,
    ReLOCRefinementInputDiagnostics& diagnostics) noexcept
{
    diagnostics.nativeFixedPointImageUsed = coarse.nativeReferenceUsed;
    diagnostics.fixedPointImageSlotCount = coarse.fixedPointImageSlotCount;
    diagnostics.fixedParticleValidCount = coarse.fixedParticleValidCount;
    diagnostics.fixedPointImageMetadataFingerprint =
        coarse.fixedPointImageMetadataFingerprint;
    diagnostics.fixedPointImagePositionFingerprint =
        coarse.fixedPointImagePositionFingerprint;
    diagnostics.fixedPointImageNormalFingerprint =
        coarse.fixedPointImageNormalFingerprint;
    diagnostics.fixedPointImageWeightFingerprint =
        coarse.fixedPointImageWeightFingerprint;
    diagnostics.fixedPointImageFingerprint = coarse.fixedPointImageFingerprint;
    diagnostics.movingPointImageSlotCount = coarse.movingPointImageSlotCount;
    diagnostics.movingParticleValidCount = coarse.movingParticleValidCount;
    diagnostics.movingPointImageMetadataFingerprint =
        coarse.movingPointImageMetadataFingerprint;
    diagnostics.movingPointImagePositionFingerprint =
        coarse.movingPointImagePositionFingerprint;
    diagnostics.movingPointImageNormalFingerprint =
        coarse.movingPointImageNormalFingerprint;
    diagnostics.movingPointImageWeightFingerprint =
        coarse.movingPointImageWeightFingerprint;
    diagnostics.movingPointImageFingerprint = coarse.movingPointImageFingerprint;
}

bool hasLegacyIcpReferenceView(const ReferenceResult& reference) noexcept
{
    return reference.orderedReferenceFrame != nullptr ||
           (reference.nativeReferenceView != nullptr &&
            reference.nativeReferenceViewKind ==
                ReferenceNativeViewKind::LegacyPointImage);
}

void canonicalizeMeshTuple(MeshTuple& mesh)
{
    auto& vertices = std::get<0>(mesh);
    auto& faces = std::get<1>(mesh);
    if (vertices.empty()) {
        return;
    }

    std::vector<int> order(vertices.size());
    std::iota(order.begin(), order.end(), 0);
    std::stable_sort(order.begin(), order.end(), [&](int lhs, int rhs) {
        const Eigen::Vector3f& a = vertices[static_cast<std::size_t>(lhs)];
        const Eigen::Vector3f& b = vertices[static_cast<std::size_t>(rhs)];
        if (a.x() != b.x()) {
            return a.x() < b.x();
        }
        if (a.y() != b.y()) {
            return a.y() < b.y();
        }
        if (a.z() != b.z()) {
            return a.z() < b.z();
        }
        return lhs < rhs;
    });

    std::vector<int> oldToNew(vertices.size(), -1);
    std::vector<Eigen::Vector3f> sortedVertices;
    sortedVertices.reserve(vertices.size());
    for (std::size_t newIndex = 0; newIndex < order.size(); ++newIndex) {
        const int oldIndex = order[newIndex];
        oldToNew[static_cast<std::size_t>(oldIndex)] =
            static_cast<int>(newIndex);
        sortedVertices.push_back(vertices[static_cast<std::size_t>(oldIndex)]);
    }

    for (Eigen::Vector3i& face : faces) {
        for (int axis = 0; axis < 3; ++axis) {
            const int oldIndex = face(axis);
            if (oldIndex >= 0 &&
                static_cast<std::size_t>(oldIndex) < oldToNew.size() &&
                oldToNew[static_cast<std::size_t>(oldIndex)] >= 0) {
                face(axis) = oldToNew[static_cast<std::size_t>(oldIndex)];
            }
        }
    }
    std::stable_sort(faces.begin(), faces.end(),
                     [](const Eigen::Vector3i& lhs,
                        const Eigen::Vector3i& rhs) {
                         if (lhs.x() != rhs.x()) {
                             return lhs.x() < rhs.x();
                         }
                         if (lhs.y() != rhs.y()) {
                             return lhs.y() < rhs.y();
                         }
                         return lhs.z() < rhs.z();
                     });

    vertices = std::move(sortedVertices);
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

const char* frameMeshBuildModeName(int mode) noexcept
{
    switch (mode) {
    case kFrameMeshBuildLegacyOneFrameTsdf:
        return "legacyOneFrameTsdf";
    case kFrameMeshBuildDirectGrid:
        return "directGrid";
    case kFrameMeshBuildNone:
    default:
        return "none";
    }
}

const char* fineIcpExitCauseName(ReLOCFineIcpExitCause cause) noexcept
{
    switch (cause) {
    case ReLOCFineIcpExitCause::NotRun:
        return "notRun";
    case ReLOCFineIcpExitCause::InputInvalid:
        return "inputInvalid";
    case ReLOCFineIcpExitCause::LegacyCoreRejected:
        return "legacyCoreRejected";
    case ReLOCFineIcpExitCause::LegacyQualityCheckRejected:
        return "legacyQualityCheckRejected";
    case ReLOCFineIcpExitCause::LegacyUnstable:
        return "legacyUnstable";
    case ReLOCFineIcpExitCause::AdapterResidualGate:
        return "adapterResidualGate";
    case ReLOCFineIcpExitCause::CandidateFacts:
        return "candidateFacts";
    default:
        return "unknown";
    }
}

ReLOCRawFeatureStage rawFeatureStage(
    ReLOC::RawAlignmentStage stage) noexcept
{
    switch (stage) {
    case ReLOC::RawAlignmentStage::Preparation:
        return ReLOCRawFeatureStage::Preparation;
    case ReLOC::RawAlignmentStage::Descriptor:
        return ReLOCRawFeatureStage::Descriptor;
    case ReLOC::RawAlignmentStage::Matching:
        return ReLOCRawFeatureStage::Matching;
    case ReLOC::RawAlignmentStage::Hough:
        return ReLOCRawFeatureStage::Hough;
    case ReLOC::RawAlignmentStage::Ransac:
        return ReLOCRawFeatureStage::Ransac;
    case ReLOC::RawAlignmentStage::Transform:
        return ReLOCRawFeatureStage::Transform;
    case ReLOC::RawAlignmentStage::NotRun:
    default:
        return ReLOCRawFeatureStage::NotRun;
    }
}

const char* rawFeatureStageName(ReLOCRawFeatureStage stage) noexcept
{
    switch (stage) {
    case ReLOCRawFeatureStage::Preparation:
        return "preparation";
    case ReLOCRawFeatureStage::Descriptor:
        return "descriptor";
    case ReLOCRawFeatureStage::Matching:
        return "matching";
    case ReLOCRawFeatureStage::Hough:
        return "hough";
    case ReLOCRawFeatureStage::Ransac:
        return "ransac";
    case ReLOCRawFeatureStage::Transform:
        return "transform";
    case ReLOCRawFeatureStage::NotRun:
    default:
        return "notRun";
    }
}

void captureRawFeatureDiagnostics(
    const ReLOC::RawRunDiagnostics& source,
    ReLOCRawFeatureDiagnostics& target) noexcept
{
    target.preparationSucceeded = source.preparationSucceeded;
    target.stage = source.preparationSucceeded
        ? ReLOCRawFeatureStage::Descriptor
        : ReLOCRawFeatureStage::Preparation;
    target.transformSlotCount = source.transformSlotCount;
    target.validTransformCount = source.validTransformCount;

    if (!source.views.empty()) {
        const ReLOC::RawViewDiagnostics& map = source.views[0];
        target.mapFeatureCount = map.featureCount;
        target.mapDescriptorCount = map.descriptorCount;
        target.mapDescriptorLength = map.descriptorLength;
        target.mapFeatureOrderHash = map.featureOrderHash;
        target.mapFeatureSetHash = map.featureSetHash;
        target.mapFeaturePositionOrderHash = map.featurePositionOrderHash;
        target.mapFeatureReferenceFrameOrderHash =
            map.featureReferenceFrameOrderHash;
        target.mapFeatureScalarOrderHash = map.featureScalarOrderHash;
        target.mapDescriptorValueOrderHash = map.descriptorValueOrderHash;
    }
    if (source.views.size() > 1U) {
        const ReLOC::RawViewDiagnostics& frame = source.views[1];
        target.frameFeatureCount = frame.featureCount;
        target.frameDescriptorCount = frame.descriptorCount;
        target.frameDescriptorLength = frame.descriptorLength;
        target.frameFeatureOrderHash = frame.featureOrderHash;
        target.frameFeatureSetHash = frame.featureSetHash;
        target.frameFeaturePositionOrderHash = frame.featurePositionOrderHash;
        target.frameFeatureReferenceFrameOrderHash =
            frame.featureReferenceFrameOrderHash;
        target.frameFeatureScalarOrderHash = frame.featureScalarOrderHash;
        target.frameDescriptorValueOrderHash = frame.descriptorValueOrderHash;
    }
    if (source.pairs.empty()) {
        return;
    }

    const ReLOC::RawPairDiagnostics& pair = source.pairs.front();
    target.stage = rawFeatureStage(pair.stage);
    target.rawMatchCount = pair.rawMatchCount;
    target.houghMaximaCount = pair.houghMaximaCount;
    target.houghSupportCount = pair.houghSupportCount;
    target.ransacConsensusCount = pair.ransacConsensusCount;
    target.ransacConsensusRatio = pair.ransacConsensusRatio;
    target.ransacConsensusIndexOrderHash = pair.ransacConsensusIndexOrderHash;
    target.ransacConsensusIndexSetHash = pair.ransacConsensusIndexSetHash;
    target.ransacConsensusMatchOrderHash = pair.ransacConsensusMatchOrderHash;
    target.ransacConsensusMatchSetHash = pair.ransacConsensusMatchSetHash;
    target.ransacConsensusMatchIdentityOrderHash =
        pair.ransacConsensusMatchIdentityOrderHash;
    target.ransacConsensusMatchIdentitySetHash =
        pair.ransacConsensusMatchIdentitySetHash;
    target.ransacConsensusMatchScoreOrderHash =
        pair.ransacConsensusMatchScoreOrderHash;
    target.ransacConsensusTargetPointOrderHash =
        pair.ransacConsensusTargetPointOrderHash;
    target.ransacConsensusReferencePointOrderHash =
        pair.ransacConsensusReferencePointOrderHash;
    target.rawTransformValid = pair.transformValid;
    if (pair.transformValid) {
        for (int row = 0; row < 4; ++row) {
            for (int column = 0; column < 4; ++column) {
                target.rawTransform(row, column) = static_cast<float>(
                    pair.transform[static_cast<std::size_t>(row * 4 + column)]);
            }
        }
    }
}

void logReLOCRawFeatureSummary(const ReLOCResult& result)
{
    if (aftercure::Log::GetLog() == nullptr) {
        return;
    }
    const ReLOCRawFeatureDiagnostics& raw = result.rawFeature;
    const Eigen::Matrix4f& transform = raw.rawTransform;
    LogInfo(
        "TRACKING_V3_RELOC_FEATURE_VALUES frameId={} mapMeshV={} mapMeshF={} mapMeshVertexOrderHash={} mapMeshVertexSetHash={} mapMeshTriangleOrderHash={} mapMeshTriangleSetHash={} mapFeaturePositionHash={} mapFeatureRfHash={} mapFeatureScalarHash={} mapDescriptorLength={} mapDescriptorValueHash={} frameFeaturePositionHash={} frameFeatureRfHash={} frameFeatureScalarHash={} frameDescriptorLength={} frameDescriptorValueHash={}",
        result.frameId,
        raw.mapMeshVertexCount,
        raw.mapMeshFaceCount,
        raw.mapMeshVertexOrderFingerprint,
        raw.mapMeshVertexSetFingerprint,
        raw.mapMeshTriangleOrderFingerprint,
        raw.mapMeshTriangleSetFingerprint,
        raw.mapFeaturePositionOrderHash,
        raw.mapFeatureReferenceFrameOrderHash,
        raw.mapFeatureScalarOrderHash,
        raw.mapDescriptorLength,
        raw.mapDescriptorValueOrderHash,
        raw.frameFeaturePositionOrderHash,
        raw.frameFeatureReferenceFrameOrderHash,
        raw.frameFeatureScalarOrderHash,
        raw.frameDescriptorLength,
        raw.frameDescriptorValueOrderHash);
    LogInfo(
        "TRACKING_V3_RELOC_RAW_SUMMARY frameId={} stage={} prepare={} mapFeatures={} frameFeatures={} mapDescriptors={} frameDescriptors={} mapFeatureOrderHash={} frameFeatureOrderHash={} mapFeatureSetHash={} frameFeatureSetHash={} rawMatches={} houghMaxima={} houghSupport={} ransacConsensus={} ransacRatio={:.6f} consensusIndexOrderHash={} consensusIndexSetHash={} consensusMatchOrderHash={} consensusMatchSetHash={} consensusIdentityOrderHash={} consensusIdentitySetHash={} consensusScoreOrderHash={} consensusTargetPointOrderHash={} consensusReferencePointOrderHash={} transformSlots={} validTransforms={} rawTransformValid={} raycastSlots={} raycastPositionHash={} raycastNormalHash={} raycastValidityHash={} nativeFixed={} fixedSlots={} fixedParticleValid={} fixedMetadataHash={} fixedPositionHash={} fixedNormalHash={} fixedWeightHash={} fixedPointImageHash={} movingSlots={} movingParticleValid={} movingMetadataHash={} movingPositionHash={} movingNormalHash={} movingWeightHash={} movingPointImageHash={} rawM=[{:.6f},{:.6f},{:.6f},{:.6f};{:.6f},{:.6f},{:.6f},{:.6f};{:.6f},{:.6f},{:.6f},{:.6f};{:.6f},{:.6f},{:.6f},{:.6f}]",
        result.frameId,
        rawFeatureStageName(raw.stage),
        raw.preparationSucceeded ? 1 : 0,
        raw.mapFeatureCount,
        raw.frameFeatureCount,
        raw.mapDescriptorCount,
        raw.frameDescriptorCount,
        raw.mapFeatureOrderHash,
        raw.frameFeatureOrderHash,
        raw.mapFeatureSetHash,
        raw.frameFeatureSetHash,
        raw.rawMatchCount,
        raw.houghMaximaCount,
        raw.houghSupportCount,
        raw.ransacConsensusCount,
        raw.ransacConsensusRatio,
        raw.ransacConsensusIndexOrderHash,
        raw.ransacConsensusIndexSetHash,
        raw.ransacConsensusMatchOrderHash,
        raw.ransacConsensusMatchSetHash,
        raw.ransacConsensusMatchIdentityOrderHash,
        raw.ransacConsensusMatchIdentitySetHash,
        raw.ransacConsensusMatchScoreOrderHash,
        raw.ransacConsensusTargetPointOrderHash,
        raw.ransacConsensusReferencePointOrderHash,
        raw.transformSlotCount,
        raw.validTransformCount,
        raw.rawTransformValid ? 1 : 0,
        result.refinementInput.raycastOrderedPointSlotCount,
        result.refinementInput.raycastOrderedPositionFingerprint,
        result.refinementInput.raycastOrderedNormalFingerprint,
        result.refinementInput.raycastOrderedValidityFingerprint,
        result.refinementInput.nativeFixedPointImageUsed ? 1 : 0,
        result.refinementInput.fixedPointImageSlotCount,
        result.refinementInput.fixedParticleValidCount,
        result.refinementInput.fixedPointImageMetadataFingerprint,
        result.refinementInput.fixedPointImagePositionFingerprint,
        result.refinementInput.fixedPointImageNormalFingerprint,
        result.refinementInput.fixedPointImageWeightFingerprint,
        result.refinementInput.fixedPointImageFingerprint,
        result.refinementInput.movingPointImageSlotCount,
        result.refinementInput.movingParticleValidCount,
        result.refinementInput.movingPointImageMetadataFingerprint,
        result.refinementInput.movingPointImagePositionFingerprint,
        result.refinementInput.movingPointImageNormalFingerprint,
        result.refinementInput.movingPointImageWeightFingerprint,
        result.refinementInput.movingPointImageFingerprint,
        transform(0, 0), transform(0, 1), transform(0, 2), transform(0, 3),
        transform(1, 0), transform(1, 1), transform(1, 2), transform(1, 3),
        transform(2, 0), transform(2, 1), transform(2, 2), transform(2, 3),
        transform(3, 0), transform(3, 1), transform(3, 2), transform(3, 3));
}

void logReLOCFrameMeshDiagnostics(const ReLOCResult& result)
{
    if (aftercure::Log::GetLog() == nullptr) {
        return;
    }
    const ReLOCFrameMeshDiagnostics& mesh = result.frameMeshDiagnostics;
    LogInfo(
        "TRACKING_V3_RELOC_FRAME_MESH frameId={} mode={} inputSlots={} inputValid={} inputPositionHash={} inputNormalHash={} inputWeightHash={} treeShiftHash={} tsdfLeafCount={} tsdfLeafCoordinateOrderHash={} tsdfLeafCoordinateSetHash={} tsdfLeafDataOrderHash={} tsdfLeafDataSetHash={} rawVertices={} rawFaces={} rawVertexOrderHash={} rawVertexSetHash={} rawTriangleOrderHash={} rawTriangleSetHash={} canonicalVertices={} canonicalFaces={} canonicalVertexOrderHash={} canonicalVertexSetHash={} canonicalTriangleOrderHash={} canonicalTriangleSetHash={}",
        result.frameId,
        frameMeshBuildModeName(result.frameMeshBuildMode),
        mesh.inputPointSlotCount,
        mesh.inputValidPointCount,
        mesh.inputPositionFingerprint,
        mesh.inputNormalFingerprint,
        mesh.inputWeightFingerprint,
        mesh.treeShiftFingerprint,
        mesh.tsdfLeafCount,
        mesh.tsdfLeafCoordinateOrderFingerprint,
        mesh.tsdfLeafCoordinateSetFingerprint,
        mesh.tsdfLeafDataOrderFingerprint,
        mesh.tsdfLeafDataSetFingerprint,
        mesh.rawMeshVertexCount,
        mesh.rawMeshFaceCount,
        mesh.rawMeshVertexOrderFingerprint,
        mesh.rawMeshVertexSetFingerprint,
        mesh.rawMeshTriangleOrderFingerprint,
        mesh.rawMeshTriangleSetFingerprint,
        mesh.canonicalMeshVertexCount,
        mesh.canonicalMeshFaceCount,
        mesh.canonicalMeshVertexOrderFingerprint,
        mesh.canonicalMeshVertexSetFingerprint,
        mesh.canonicalMeshTriangleOrderFingerprint,
        mesh.canonicalMeshTriangleSetFingerprint);
}

ReLOCFineIcpExitCause classifyFineIcpExit(
    const TrackingResult<LegacyIcpReferenceAlignmentResult>& refined,
    double maxFineResidualMm) noexcept
{
    if (!refined.value.coreInvoked) {
        return ReLOCFineIcpExitCause::InputInvalid;
    }
    if (refined.value.coreRetVal != 0) {
        return ReLOCFineIcpExitCause::LegacyCoreRejected;
    }
    if (refined.value.postCheckRetVal != 0) {
        return ReLOCFineIcpExitCause::LegacyQualityCheckRejected;
    }
    if (!refined.value.stable) {
        return ReLOCFineIcpExitCause::LegacyUnstable;
    }
    if (refined.value.residual > maxFineResidualMm) {
        return ReLOCFineIcpExitCause::AdapterResidualGate;
    }
    return ReLOCFineIcpExitCause::CandidateFacts;
}

ReLOCFineHypothesisDiagnostics captureFineHypothesisDiagnostics(
    const TrackingResult<LegacyIcpReferenceAlignmentResult>& refined,
    double maxFineResidualMm) noexcept
{
    ReLOCFineHypothesisDiagnostics diagnostics;
    diagnostics.attempted = true;
    diagnostics.initialCurrentToReferencePose =
        refined.value.initialCurrentToReferencePose;
    diagnostics.initialCurrentToReferencePoseValid =
        refined.value.initialCurrentToReferencePoseValid;
    diagnostics.refinedCurrentToReferencePose =
        refined.value.refinedCurrentToReferencePose;
    diagnostics.refinedCurrentToReferencePoseValid =
        refined.value.refinedCurrentToReferencePoseValid &&
        refined.value.coreInvoked;
    diagnostics.worldPose = refined.value.pose;
    diagnostics.worldPoseValid = refined.value.coreInvoked &&
        finitePose(refined.value.pose);
    diagnostics.residual = refined.value.residual;
    diagnostics.overlap = refined.value.overlap;
    diagnostics.firstCorrespondenceCount =
        refined.value.firstIterationCorrespondenceCount;
    diagnostics.finalCorrespondenceCount =
        refined.value.finalCorrespondenceCount;
    diagnostics.retVal = refined.value.retVal;
    diagnostics.coreRetVal = refined.value.coreRetVal;
    diagnostics.postCheckRetVal = refined.value.postCheckRetVal;
    diagnostics.candidateValid = refined.value.candidateValid;
    diagnostics.exitCause = classifyFineIcpExit(refined, maxFineResidualMm);
    return diagnostics;
}

void logReLOCPoseChainSummary(const ReLOCResult& result)
{
    const ReLOCPoseChainDiagnostics& chain = result.poseChain;
    const ReLOCFineHypothesisDiagnostics& featurePoseFine =
        result.featurePoseFine;
    LogInfo(
        "TRACKING_V3_RELOC_POSE_CHAIN frameId={} stage={} featureWorldValid={} raycastReferenceWorldValid={} particleCurrentToReferenceValid={} fineInitialCurrentToReferenceValid={} fineResultCurrentToReferenceValid={} finalWorldValid={} featureDeltaFromLastAcceptedMm={:.3f} raycastPoseDeltaFromFeatureMm={:.3f} particleDeltaFromFeatureMm={:.3f} fineDeltaFromParticleMm={:.3f} fineInitialComposeErrMm={:.6f} fineResultComposeErrMm={:.6f} finalWorldComposeErrMm={:.6f} fineFirstCorr={} fineFinalCorr={} fineCoreRet={} finePostCheckRet={} fineExit={} featurePoseFineAttempted={} featurePoseFineCandidateValid={} featurePoseFineFirstCorr={} featurePoseFineFinalCorr={} featurePoseFineCoreRet={} featurePoseFinePostCheckRet={} featurePoseFineRet={} featurePoseFineExit={}",
        result.frameId,
        relocStageName(result.failureStage),
        chain.featureWorldPoseValid ? 1 : 0,
        chain.raycastReferenceWorldPoseValid ? 1 : 0,
        chain.particleCurrentToReferencePoseValid ? 1 : 0,
        chain.fineInitialCurrentToReferencePoseValid ? 1 : 0,
        chain.fineResultCurrentToReferencePoseValid ? 1 : 0,
        chain.finalWorldPoseValid ? 1 : 0,
        chain.featureDeltaFromLastAccepted.translationMm,
        chain.raycastPoseDeltaFromFeature.translationMm,
        chain.particleDeltaFromFeature.translationMm,
        chain.fineDeltaFromParticle.translationMm,
        chain.fineInitialRelativeCompositionError.translationMm,
        chain.fineResultRelativeCompositionError.translationMm,
        chain.finalWorldRecompositionError.translationMm,
        result.fineInitialCorrespondenceCount,
        result.fineFinalCorrespondenceCount,
        result.fineCoreRetVal,
        result.finePostCheckRetVal,
        fineIcpExitCauseName(result.fineExitCause),
        featurePoseFine.attempted ? 1 : 0,
        featurePoseFine.candidateValid ? 1 : 0,
        featurePoseFine.firstCorrespondenceCount,
        featurePoseFine.finalCorrespondenceCount,
        featurePoseFine.coreRetVal,
        featurePoseFine.postCheckRetVal,
        featurePoseFine.retVal,
        fineIcpExitCauseName(featurePoseFine.exitCause));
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

TrackingResult<MeshTuple> buildDirectFrameMesh(
    const PointImage& pointImage,
    const LegacyFeatureReLOCAdapterOptions& options)
{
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
        std::max(pointImage.count_vaildNum(), 0)));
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

TrackingResult<FrameMeshBuild> buildFrameMesh(
    const SurfaceFrame& frame,
    const LegacyFeatureReLOCAdapterOptions& options,
    LegacyReLOCFrameMeshBuilder* legacyBuilder)
{
    auto builtPointImage =
        buildLegacyPointImageFromSurfaceFrame(frame,
                                              options.framePointImageOptions);
    if (!builtPointImage) {
        return TrackingResult<FrameMeshBuild>::failure(
            builtPointImage.code,
            kModule,
            builtPointImage.error.reason,
            builtPointImage.error.legacyCode);
    }

    ReLOCFrameMeshDiagnostics diagnostics;
    capturePointImageBoundaryFingerprint(builtPointImage.value.pointImage,
                                         diagnostics);

    std::string fallbackReason;
    if (options.useLegacyOneFrameTsdfFrameMesh && legacyBuilder != nullptr) {
        auto legacyMesh = legacyBuilder->build(builtPointImage.value.pointImage,
                                               options,
                                               diagnostics);
        if (legacyMesh) {
            FrameMeshBuild build;
            build.mesh = std::move(legacyMesh.value);
            build.mode = kFrameMeshBuildLegacyOneFrameTsdf;
            build.diagnostics = diagnostics;
            return TrackingResult<FrameMeshBuild>::success(std::move(build));
        }
        fallbackReason = legacyMesh.error.reason;
        if (!options.allowDirectFrameMeshFallback) {
            return TrackingResult<FrameMeshBuild>::failure(
                legacyMesh.code,
                kModule,
                legacyMesh.error.reason,
                legacyMesh.error.legacyCode);
        }
    }

    auto directMesh = buildDirectFrameMesh(builtPointImage.value.pointImage,
                                           options);
    if (!directMesh) {
        return TrackingResult<FrameMeshBuild>::failure(
            directMesh.code,
            kModule,
            fallbackReason.empty() ? directMesh.error.reason : fallbackReason,
            directMesh.error.legacyCode);
    }

    FrameMeshBuild build;
    build.mesh = std::move(directMesh.value);
    build.mode = kFrameMeshBuildDirectGrid;
    build.fallbackUsed = !fallbackReason.empty();
    build.fallbackReason = std::move(fallbackReason);
    build.diagnostics = diagnostics;
    captureMeshBoundaryFingerprint(build.mesh, false, build.diagnostics);
    return TrackingResult<FrameMeshBuild>::success(std::move(build));
}

struct FeatureTiming {
    double preparationMs = 0.0;
    double preprocessingMs = 0.0;
    double alignMs = 0.0;
};

using RelocClock = std::chrono::steady_clock;

double relocElapsedMs(RelocClock::time_point begin)
{
    return std::chrono::duration<double, std::milli>(RelocClock::now() - begin).count();
}

struct RecoveryTiming {
    explicit RecoveryTiming(int frameId) : frameId(frameId) {}
    ~RecoveryTiming()
    {
        if (!aftercure::Log::GetLog()) return;
        LogInfo("TRACKING_V3_RELOC_TIMING frameId={} mapMs={:.3f} replayMs={:.3f} frameMeshMs={:.3f} featureWaitMs={:.3f} featurePrepareMs={:.3f} preprocessMs={:.3f} featureAlignMs={:.3f} raycastMs={:.3f} coarseMs={:.3f} fineMs={:.3f} totalMs={:.3f}",
            frameId, mapMs, replayMs, frameMeshMs, featureWaitMs, feature.preparationMs,
            feature.preprocessingMs, feature.alignMs, raycastMs, coarseMs, fineMs, relocElapsedMs(begin));
    }
    int frameId;
    RelocClock::time_point begin = RelocClock::now();
    double mapMs = 0.0, replayMs = 0.0, frameMeshMs = 0.0, featureWaitMs = 0.0;
    double raycastMs = 0.0, coarseMs = 0.0, fineMs = 0.0;
    FeatureTiming feature;
};

TrackingResult<Eigen::Matrix4f> runFeatureReLOC(
    MeshTuple fullMesh,
    MeshTuple frameMesh,
    const LegacyFeatureReLOCAdapterOptions& options,
    int& candidateCount,
    ReLOCRawFeatureDiagnostics& rawDiagnostics,
    ReLOCFrameMeshDiagnostics& frameMeshDiagnostics,
    FeatureTiming& timing)
{
    const auto prepareStart = RelocClock::now();
    candidateCount = 0;
    rawDiagnostics = ReLOCRawFeatureDiagnostics{};
    std::unique_ptr<vtkPolyDataCollection, VtkObjectDeleter> collection(
        vtkPolyDataCollection::New());
    if (!collection) {
        return TrackingResult<Eigen::Matrix4f>::failure(
            TrackingStatusCode::HostMemory,
            kModule,
            "failed to allocate ReLOC VTK mesh collection");
    }

    canonicalizeMeshTuple(fullMesh);
    canonicalizeMeshTuple(frameMesh);
    ReLOCFrameMeshDiagnostics mapMeshDiagnostics;
    captureMeshBoundaryFingerprint(fullMesh, true, mapMeshDiagnostics);
    rawDiagnostics.mapMeshVertexCount =
        mapMeshDiagnostics.canonicalMeshVertexCount;
    rawDiagnostics.mapMeshFaceCount =
        mapMeshDiagnostics.canonicalMeshFaceCount;
    rawDiagnostics.mapMeshVertexOrderFingerprint =
        mapMeshDiagnostics.canonicalMeshVertexOrderFingerprint;
    rawDiagnostics.mapMeshVertexSetFingerprint =
        mapMeshDiagnostics.canonicalMeshVertexSetFingerprint;
    rawDiagnostics.mapMeshTriangleOrderFingerprint =
        mapMeshDiagnostics.canonicalMeshTriangleOrderFingerprint;
    rawDiagnostics.mapMeshTriangleSetFingerprint =
        mapMeshDiagnostics.canonicalMeshTriangleSetFingerprint;
    captureMeshBoundaryFingerprint(frameMesh, true, frameMeshDiagnostics);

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
    timing.preparationMs = relocElapsedMs(prepareStart);
    const auto preprocessStart = RelocClock::now();
    ReLOC::Preprocessing(rawCollection);
    timing.preprocessingMs = relocElapsedMs(preprocessStart);

    ReLOC::ReLOC reloc;
    reloc.Verbose(options.verbose);
    reloc.GetFLAREParams().radiusInmeshRes_tangent =
        options.flareTangentRadiusInMeshResolution;
    reloc.GetFLAREParams().selector = "FLARE";
    const auto alignStart = RelocClock::now();
    std::vector<vtkTransform*>& transforms = reloc.Align(rawCollection);
    timing.alignMs = relocElapsedMs(alignStart);
    captureRawFeatureDiagnostics(
        reloc.GetLastRawRunDiagnostics(), rawDiagnostics);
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
        "TRACKING_V3_RELOC_ADAPTER_SUMMARY frameId={} accepted=false stage={} status={} reason={} mapV={} mapF={} projectionOrdinal={} projectionAttempts={} projectionSuccess={} projectionLastFrame={} frameV={} frameF={} frameMeshMode={} frameMeshFallback={} candidates={} selectedDeltaMm={:.3f} refValid={} refSourceValid={} refNativeValid={} refOverlap={:.3f} coarseResidual={:.6f} coarseCorr={} coarsePoseValid={} fineResidual={:.6f} fineOverlap={:.3f} fineCorr={} fineFixedValid={} fineMovingValid={} fineCandidateValid={} fineRetVal={} fineMovingBoxValid={}",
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
        frameMeshBuildModeName(result.frameMeshBuildMode),
        result.frameMeshFallbackUsed,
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
        result.fineRetVal,
        result.fineMovingBoxDepthValidCount);
    logReLOCRawFeatureSummary(result);
    logReLOCFrameMeshDiagnostics(result);
    logReLOCPoseChainSummary(result);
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

struct LegacyFeatureReLOCJob {
    struct Output {
        TrackingResult<Eigen::Matrix4f> pose;
        int candidateCount = 0;
        ReLOCRawFeatureDiagnostics raw;
        ReLOCFrameMeshDiagnostics frameMeshDiagnostics;
        FeatureTiming timing;
    };
    ~LegacyFeatureReLOCJob()
    {
        if (worker.joinable()) worker.join();
    }
    std::future<Output> result;
    std::thread worker;
};

LegacyFeatureReLOCAdapter::LegacyFeatureReLOCAdapter()
    : LegacyFeatureReLOCAdapter(LegacyFeatureReLOCAdapterOptions{})
{
}

LegacyFeatureReLOCAdapter::LegacyFeatureReLOCAdapter(
    LegacyFeatureReLOCAdapterOptions options)
    : options_(std::move(options))
    , coarseAligner_(options_.coarseOptions)
    , legacyIcp_(options_.fineOptions)
    , featurePoseFineIcp_(options_.fineOptions)
    , frameMeshBuilder_(
          std::make_unique<LegacyReLOCFrameMeshBuilder>(options_))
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

void LegacyFeatureReLOCAdapter::cancel() noexcept
{
    if (options_.pauseCancellable) cancelled_.store(true);
}

void LegacyFeatureReLOCAdapter::resume() noexcept
{
    cancelled_.store(false);
}

bool LegacyFeatureReLOCAdapter::available() const noexcept
{
    return true;
}

TrackingResult<ReLOCResult> LegacyFeatureReLOCAdapter::tryRecover(
    const ReLOCRequest& request)
{
    RecoveryTiming timing(request.frameId);
    ReLOCResult result;
    result.frameId = request.frameId;
    result.status = TrackingStatusCode::InvalidInput;
    result.log.event = ReLOCLogEvent::RecoveryRequested;
    result.log.frameId = request.frameId;
    result.log.triggerReason = request.triggerReason;
    const auto paused = [&] { return cancelled_.load(); };
    const auto rejectPaused = [&](ReLOCFailureStage stage) {
        return failWithValue(result, TrackingStatusCode::Cancelled, stage,
            "recovery input was closed by Pause or Stop");
    };
    if (paused()) return rejectPaused(ReLOCFailureStage::Input);

    if (request.frame == nullptr || request.surfaceMap == nullptr) {
        return failWithValue(
            result,
            TrackingStatusCode::InvalidInput,
            ReLOCFailureStage::Input,
            "legacy feature ReLOC requires a current frame and surface map");
    }

    auto* recoveryProjection = dynamic_cast<RecoveryMapProjection*>(request.surfaceMap);
    const double priorReplaySec = recoveryProjection ? recoveryProjection->stats().catchUpSeconds : 0.0;
    auto stageStart = RelocClock::now();
    auto mapMesh = request.surfaceMap->extractMesh();
    timing.mapMs = relocElapsedMs(stageStart);
    if (recoveryProjection) {
        timing.replayMs = (recoveryProjection->stats().catchUpSeconds - priorReplaySec) * 1000.0;
    }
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
    if (paused()) return rejectPaused(ReLOCFailureStage::MapMesh);

    stageStart = RelocClock::now();
    auto frameMesh =
        buildFrameMesh(*request.frame, options_, frameMeshBuilder_.get());
    timing.frameMeshMs = relocElapsedMs(stageStart);
    if (!frameMesh) {
        return failWithValue(result,
                             frameMesh.code,
                             ReLOCFailureStage::FrameMesh,
                             frameMesh.error.reason);
    }
    result.frameMeshVertexCount = meshVertexCount(frameMesh.value.mesh);
    result.frameMeshFaceCount = meshFaceCount(frameMesh.value.mesh);
    result.frameMeshBuildMode = frameMesh.value.mode;
    result.frameMeshFallbackUsed = frameMesh.value.fallbackUsed ? 1 : 0;
    result.frameMeshDiagnostics = frameMesh.value.diagnostics;
    if (frameMesh.value.fallbackUsed && aftercure::Log::GetLog() != nullptr) {
        LogWarn(
            "TRACKING_V3_RELOC_FRAME_MESH_FALLBACK frameId={} reason={} mode={}",
            request.frameId,
            frameMesh.value.fallbackReason,
            frameMeshBuildModeName(frameMesh.value.mode));
    }

    MeshTuple fullMesh{std::move(mapMesh.value.vertices),
                       std::move(mapMesh.value.faces)};
    int candidateCount = 0;
    stageStart = RelocClock::now();
    if (paused()) return rejectPaused(ReLOCFailureStage::FrameMesh);
    TrackingResult<Eigen::Matrix4f> relocPose;
    if (options_.pauseCancellable) {
        using Job = LegacyFeatureReLOCJob;
        using namespace std::chrono_literals;
        if (featureJob_) {
            if (featureJob_->result.wait_for(0ms) != std::future_status::ready) {
                return failWithValue(result, TrackingStatusCode::Cancelled,
                    ReLOCFailureStage::FeatureReLOC,
                    "previous feature recovery is still releasing its owned inputs");
            }
            featureJob_.reset(); // Result of an earlier request is never adopted.
        }
        std::packaged_task<Job::Output()> task(
            [map = std::move(fullMesh), current = std::move(frameMesh.value.mesh),
             options = options_, diagnostics = result.frameMeshDiagnostics]() mutable {
                Job::Output out;
                out.frameMeshDiagnostics = std::move(diagnostics);
                out.pose = runFeatureReLOC(std::move(map), std::move(current), options,
                    out.candidateCount, out.raw, out.frameMeshDiagnostics, out.timing);
                return out;
            });
        featureJob_ = std::make_unique<Job>();
        featureJob_->result = task.get_future();
        featureJob_->worker = std::thread(std::move(task));
        while (featureJob_->result.wait_for(5ms) != std::future_status::ready) {
            timing.featureWaitMs = relocElapsedMs(stageStart);
            if (paused()) return rejectPaused(ReLOCFailureStage::FeatureReLOC);
            if (options_.featureBudgetMs > 0 && timing.featureWaitMs >= options_.featureBudgetMs) {
                return failWithValue(result, TrackingStatusCode::Timeout,
                    ReLOCFailureStage::FeatureReLOC, "feature recovery exceeded its wait budget");
            }
        }
        if (paused()) return rejectPaused(ReLOCFailureStage::FeatureReLOC);
        try {
            auto out = featureJob_->result.get();
            relocPose = std::move(out.pose);
            candidateCount = out.candidateCount;
            result.rawFeature = std::move(out.raw);
            result.frameMeshDiagnostics = std::move(out.frameMeshDiagnostics);
            timing.feature = out.timing;
        } catch (const std::exception& error) {
            relocPose = TrackingResult<Eigen::Matrix4f>::failure(
                TrackingStatusCode::ComputeFailed, kModule, error.what());
        } catch (...) {
            relocPose = TrackingResult<Eigen::Matrix4f>::failure(
                TrackingStatusCode::ComputeFailed, kModule, "feature recovery worker failed");
        }
        featureJob_.reset();
    } else {
        relocPose = runFeatureReLOC(std::move(fullMesh), std::move(frameMesh.value.mesh),
            options_, candidateCount, result.rawFeature, result.frameMeshDiagnostics, timing.feature);
    }
    timing.featureWaitMs = relocElapsedMs(stageStart);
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
    result.poseChain.featureWorldPose = relocPose.value;
    result.poseChain.featureWorldPoseValid = true;
    if (request.lastAcceptedPoseValid) {
        result.poseChain.featureDeltaFromLastAccepted = reLOCPoseDelta(
            request.lastAcceptedPose,
            relocPose.value);
    }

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

    if (paused()) return rejectPaused(ReLOCFailureStage::FeatureReLOC);
    stageStart = RelocClock::now();
    auto reference = request.surfaceMap->buildReference(referenceRequest);
    timing.raycastMs = relocElapsedMs(stageStart);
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
    result.poseChain.raycastReferenceWorldPose =
        raycastReference.orderedReferencePose;
    result.poseChain.raycastReferenceWorldPoseValid = true;
    result.poseChain.raycastPoseDeltaFromFeature = reLOCPoseDelta(
        relocPose.value,
        raycastReference.orderedReferencePose);
    captureRaycastOrderedFrameFingerprint(
        raycastReference.orderedReferenceFrame,
        result.refinementInput);

    LegacyIcpReferenceAlignmentRequest icpRequest;
    icpRequest.frameId = request.frameId;
    icpRequest.currentFrame = request.frame;
    icpRequest.referenceFrame = reference.value.reference.orderedReferenceFrame;
    icpRequest.referencePose = reference.value.reference.orderedReferencePose;
    icpRequest.referencePoseValid = true;
    icpRequest.initialPose = relocPose.value;
    icpRequest.initialPoseValid = true;
    icpRequest.nativeReferenceView =
        reference.value.reference.nativeReferenceView;
    icpRequest.nativeReferenceViewKind =
        reference.value.reference.nativeReferenceViewKind;
    const auto featurePoseFine = featurePoseFineIcp_.align(icpRequest);
    result.featurePoseFine = captureFineHypothesisDiagnostics(
        featurePoseFine,
        options_.maxFineResidualMm);

    CoarseAlignmentRequest coarseRequest;
    coarseRequest.frameId = request.frameId;
    coarseRequest.frame = request.frame;
    coarseRequest.reference = reference.value.reference;
    coarseRequest.predictedPose = relocPose.value;
    coarseRequest.predictedPoseValid = true;
    coarseRequest.predictedPoseSource = MotionPriorSource::Reloc;
    coarseRequest.lastAcceptedPose = request.lastAcceptedPose;
    coarseRequest.lastAcceptedPoseValid = request.lastAcceptedPoseValid;
    if (paused()) return rejectPaused(ReLOCFailureStage::RaycastReference);
    stageStart = RelocClock::now();
    auto coarse = coarseAligner_.align(coarseRequest);
    timing.coarseMs = relocElapsedMs(stageStart);
    captureCoarseRefinementInputDiagnostics(coarse.value,
                                            result.refinementInput);
    result.coarseResidual = coarse.value.roughResidual;
    result.coarseCorrespondenceCount = coarse.value.correspondenceCount;
    result.coarseCorrespondenceIsSupportProxy = true;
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
    result.poseChain.particleCurrentToReferencePose =
        raycastReference.orderedReferencePose.inverse() * coarse.value.pose;
    result.poseChain.particleCurrentToReferencePoseValid = finitePose(
        result.poseChain.particleCurrentToReferencePose);
    result.poseChain.particleDeltaFromFeature = reLOCPoseDelta(
        relocPose.value,
        coarse.value.pose);

    icpRequest.initialPose = coarse.value.pose;
    if (paused()) return rejectPaused(ReLOCFailureStage::CoarseAlignment);
    stageStart = RelocClock::now();
    auto refined = legacyIcp_.align(icpRequest);
    timing.fineMs = relocElapsedMs(stageStart);
    if (paused()) return rejectPaused(ReLOCFailureStage::FineAlignment);
    result.residual = refined.value.residual;
    result.overlap = refined.value.overlap;
    result.correspondenceCount = refined.value.correspondenceCount;
    result.fineResidual = refined.value.residual;
    result.fineOverlap = refined.value.overlap;
    result.fineCorrespondenceCount = refined.value.correspondenceCount;
    result.fineInitialCorrespondenceCount =
        refined.value.firstIterationCorrespondenceCount;
    result.fineFinalCorrespondenceCount =
        refined.value.finalCorrespondenceCount;
    result.fineFixedValidCount = refined.value.fixedValidCount;
    result.fineMovingValidCount = refined.value.movingValidCount;
    result.fineMovingBoxDepthValidCount =
        refined.value.movingBoxDepthValidCount;
    result.fineCandidateValid = refined.value.candidateValid;
    result.fineRetVal = refined.value.retVal;
    result.fineCoreRetVal = refined.value.coreRetVal;
    result.finePostCheckRetVal = refined.value.postCheckRetVal;
    result.fineExitCause = classifyFineIcpExit(
        refined,
        options_.maxFineResidualMm);
    result.poseChain.fineInitialCurrentToReferencePose =
        refined.value.initialCurrentToReferencePose;
    result.poseChain.fineInitialCurrentToReferencePoseValid =
        refined.value.initialCurrentToReferencePoseValid;
    result.poseChain.fineResultCurrentToReferencePose =
        refined.value.refinedCurrentToReferencePose;
    result.poseChain.fineResultCurrentToReferencePoseValid =
        refined.value.refinedCurrentToReferencePoseValid &&
        refined.value.coreInvoked;
    const bool fineOutputPoseFinite =
        refined.value.coreInvoked && finitePose(refined.value.pose);
    result.poseChain.finalWorldPose = refined.value.pose;
    result.poseChain.finalWorldPoseValid = fineOutputPoseFinite;
    if (result.poseChain.particleCurrentToReferencePoseValid &&
        result.poseChain.fineInitialCurrentToReferencePoseValid) {
        result.poseChain.fineInitialRelativeCompositionError = reLOCPoseDelta(
            result.poseChain.particleCurrentToReferencePose,
            result.poseChain.fineInitialCurrentToReferencePose);
    }
    if (result.poseChain.fineResultCurrentToReferencePoseValid &&
        result.poseChain.finalWorldPoseValid) {
        const Eigen::Matrix4f recomposedWorld =
            raycastReference.orderedReferencePose *
            result.poseChain.fineResultCurrentToReferencePose;
        result.poseChain.fineResultRelativeCompositionError = reLOCPoseDelta(
            result.poseChain.fineResultCurrentToReferencePose,
            raycastReference.orderedReferencePose.inverse() *
                result.poseChain.finalWorldPose);
        result.poseChain.finalWorldRecompositionError = reLOCPoseDelta(
            recomposedWorld,
            result.poseChain.finalWorldPose);
    }
    if (result.poseChain.finalWorldPoseValid) {
        result.poseChain.fineDeltaFromParticle = reLOCPoseDelta(
            coarse.value.pose,
            result.poseChain.finalWorldPose);
    }
    result.selectedDelta =
        static_cast<double>((refined.value.pose * relocPose.value.inverse())
                                .block<3, 1>(0, 3)
                                .norm());
    result.log.selectedDelta = result.selectedDelta;
    const bool finePoseValid = refined && fineOutputPoseFinite;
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
        "TRACKING_V3_RELOC_ADAPTER_SUMMARY frameId={} accepted=false stage={} status={} reason=candidate_facts mapV={} mapF={} projectionOrdinal={} projectionAttempts={} projectionSuccess={} projectionLastFrame={} frameV={} frameF={} frameMeshMode={} frameMeshFallback={} candidates={} selectedDeltaMm={:.3f} refValid={} refSourceValid={} refNativeValid={} refOverlap={:.3f} coarseResidual={:.6f} coarseCorr={} coarsePoseValid={} fineResidual={:.6f} fineOverlap={:.3f} fineCorr={} fineFixedValid={} fineMovingValid={} fineCandidateValid={} fineRetVal={} fineMovingBoxValid={}",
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
        frameMeshBuildModeName(result.frameMeshBuildMode),
        result.frameMeshFallbackUsed,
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
        result.fineRetVal,
        result.fineMovingBoxDepthValidCount);
    logReLOCRawFeatureSummary(result);
    logReLOCFrameMeshDiagnostics(result);
    logReLOCPoseChainSummary(result);
    return TrackingResult<ReLOCResult>::success(result);
}

const LegacyFeatureReLOCAdapterOptions&
LegacyFeatureReLOCAdapter::options() const noexcept
{
    return options_;
}

LegacyFeatureReLOCAdapterOptions makeLegacyFeatureReLOCAdapterOptions(
    const LegacyRaycastParticleCoarseAlignerOptions& coarseOptions,
    const PriorPoseFineAlignerOptions& fineOptions,
    const LegacyOctreeTsdfBackendOptions& octreeOptions)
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
    options.frameMeshTreeDepth = octreeOptions.treeDepth;
    options.frameMeshPointDisMm = octreeOptions.pointDisMm;
    options.frameMeshCodeNum = octreeOptions.codeNum;
    return options;
}

} // namespace aidite::slam::tracking_v3
