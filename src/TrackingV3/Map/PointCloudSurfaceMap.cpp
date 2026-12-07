#include "TrackingV3/Map/PointCloudSurfaceMap.h"

#include <Eigen/Eigenvalues>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

namespace aidite::slam::tracking_v3 {
namespace {

constexpr int kReferenceQualityMaxFrameSamples = 4000;
constexpr double kReferenceQualityMaxDistanceMm = 3.0;

struct TensorPointLayout {
    std::size_t pointCount = 0;
    int channels = 0;
};

struct UInt8TensorReader {
    const unsigned char* values = nullptr;
    std::size_t pointCount = 0;
    int channels = 0;
};

bool isFiniteVector(const Eigen::Vector3f& value) noexcept
{
    return std::isfinite(value.x()) && std::isfinite(value.y()) && std::isfinite(value.z());
}

TrackingResult<TensorPointLayout> describePointTensor(const SurfaceTensor& tensor,
                                                      SurfaceScalarType scalarType,
                                                      int minimumChannels,
                                                      const char* module)
{
    if (tensor.scalarType() != scalarType) {
        return TrackingResult<TensorPointLayout>::failure(TrackingStatusCode::InvalidInput,
                                                          module,
                                                          "surface tensor scalar type is not supported");
    }

    TensorPointLayout layout;
    if (tensor.rank() == 3) {
        layout.pointCount = static_cast<std::size_t>(tensor.dim(0) * tensor.dim(1));
        layout.channels = static_cast<int>(tensor.dim(2));
    } else if (tensor.rank() == 2) {
        layout.pointCount = static_cast<std::size_t>(tensor.dim(0));
        layout.channels = static_cast<int>(tensor.dim(1));
    } else {
        return TrackingResult<TensorPointLayout>::failure(TrackingStatusCode::InvalidInput,
                                                          module,
                                                          "surface tensor rank must be packed or image layout");
    }

    if (layout.pointCount == 0 || layout.channels < minimumChannels) {
        return TrackingResult<TensorPointLayout>::failure(TrackingStatusCode::InvalidInput,
                                                          module,
                                                          "surface tensor has insufficient point layout");
    }
    return TrackingResult<TensorPointLayout>::success(layout);
}

UInt8TensorReader makeUInt8TensorReader(const SurfaceTensor* tensor,
                                        int minimumChannels,
                                        const char* module)
{
    UInt8TensorReader reader;
    if (tensor == nullptr ||
        tensor->scalarType() != SurfaceScalarType::UInt8 ||
        tensor->data() == nullptr) {
        return reader;
    }

    const auto layout = describePointTensor(*tensor,
                                            SurfaceScalarType::UInt8,
                                            minimumChannels,
                                            module);
    if (!layout) {
        return reader;
    }

    reader.values = static_cast<const unsigned char*>(tensor->data());
    reader.pointCount = layout.value.pointCount;
    reader.channels = layout.value.channels;
    return reader;
}

bool validityAt(const UInt8TensorReader& validity,
                const TensorPointLayout& positionLayout,
                std::size_t pointIndex)
{
    if (validity.values == nullptr || validity.pointCount <= pointIndex) {
        return true;
    }

    return validity.values[pointIndex * static_cast<std::size_t>(validity.channels)] != 0U &&
           positionLayout.pointCount > pointIndex;
}

Eigen::Vector3f readFloat3(const SurfaceTensor& tensor,
                           const TensorPointLayout& layout,
                           std::size_t pointIndex)
{
    const auto* values = static_cast<const float*>(tensor.data());
    const std::size_t base = pointIndex * static_cast<std::size_t>(layout.channels);
    return Eigen::Vector3f(values[base], values[base + 1U], values[base + 2U]);
}

Eigen::Vector3f transformPoint(const Eigen::Matrix4f& pose, const Eigen::Vector3f& point)
{
    const Eigen::Vector4f homogeneous(point.x(), point.y(), point.z(), 1.0F);
    return (pose * homogeneous).head<3>();
}

int samplingStride(std::size_t pointCount, int maxPoints) noexcept
{
    if (maxPoints <= 0 || pointCount <= static_cast<std::size_t>(maxPoints)) {
        return 1;
    }
    return static_cast<int>(
        (pointCount + static_cast<std::size_t>(maxPoints) - 1U) /
        static_cast<std::size_t>(maxPoints));
}

Eigen::Vector3f readColor(const SurfaceTensor* colorTensor,
                          const TensorPointLayout& layout,
                          std::size_t pointIndex)
{
    if (colorTensor == nullptr || layout.pointCount <= pointIndex) {
        return Eigen::Vector3f(0.8F, 0.8F, 0.8F);
    }

    if (colorTensor->scalarType() == SurfaceScalarType::UInt8) {
        const auto* values = static_cast<const unsigned char*>(colorTensor->data());
        const std::size_t base = pointIndex * static_cast<std::size_t>(layout.channels);
        return Eigen::Vector3f(values[base] / 255.0F,
                               values[base + 1U] / 255.0F,
                               values[base + 2U] / 255.0F);
    }

    if (colorTensor->scalarType() == SurfaceScalarType::Float32) {
        return readFloat3(*colorTensor, layout, pointIndex).cwiseMax(0.0F).cwiseMin(1.0F);
    }

    return Eigen::Vector3f(0.8F, 0.8F, 0.8F);
}

template <typename T>
void erasePrefix(std::vector<T>& values, std::size_t count)
{
    const std::size_t eraseCount = std::min(count, values.size());
    if (eraseCount == 0U) {
        return;
    }
    values.erase(values.begin(),
                 values.begin() + static_cast<std::ptrdiff_t>(eraseCount));
}

} // namespace

std::size_t PointCloudSurfaceMap::VoxelKeyHash::operator()(const VoxelKey& key) const noexcept
{
    std::uint64_t x = static_cast<std::uint32_t>(key.x);
    std::uint64_t y = static_cast<std::uint32_t>(key.y);
    std::uint64_t z = static_cast<std::uint32_t>(key.z);
    std::uint64_t hash = x * 73856093ULL;
    hash ^= y * 19349663ULL;
    hash ^= z * 83492791ULL;
    return static_cast<std::size_t>(hash);
}

SurfaceMapBackendKind PointCloudSurfaceMap::backendKind() const noexcept
{
    return SurfaceMapBackendKind::PointCloud;
}

const char* PointCloudSurfaceMap::name() const noexcept
{
    return "PointCloudSurfaceMap";
}

TrackingResult<SurfaceMapUpdateResult> PointCloudSurfaceMap::integrate(
    const SurfaceMapIntegrationRequest& request)
{
    SurfaceMapUpdateResult update;
    update.backendKind = SurfaceMapBackendKind::PointCloud;
    update.frameId = request.frame != nullptr ? request.frame->frameId() : -1;
    update.totalPointCount = vertices_.size();

    if (request.frame == nullptr) {
        return TrackingResult<SurfaceMapUpdateResult>::failure(TrackingStatusCode::InvalidInput,
                                                               name(),
                                                               "surface map integration requires a frame");
    }
    if (!request.poseValid) {
        return TrackingResult<SurfaceMapUpdateResult>::failure(
            TrackingStatusCode::InvalidInput,
            name(),
            "surface map integration requires a valid frame-to-map pose");
    }

    const auto positionTensor = request.frame->storage().tensor(SurfaceAttributeKey::Positions);
    if (!positionTensor) {
        return TrackingResult<SurfaceMapUpdateResult>::failure(positionTensor.code,
                                                               name(),
                                                               "surface positions tensor is required");
    }

    const auto positionLayout = describePointTensor(*positionTensor.value,
                                                    SurfaceScalarType::Float32,
                                                    3,
                                                    name());
    if (!positionLayout) {
        return TrackingResult<SurfaceMapUpdateResult>::failure(positionLayout.code,
                                                               name(),
                                                               positionLayout.error.reason);
    }

    const SurfaceTensor* validityTensor = nullptr;
    const auto validityResult = request.frame->storage().tensor(SurfaceAttributeKey::Validity);
    if (validityResult) {
        validityTensor = validityResult.value;
    }
    const UInt8TensorReader validityReader =
        makeUInt8TensorReader(validityTensor, 1, name());

    const SurfaceTensor* normalTensor = nullptr;
    TensorPointLayout normalLayout;
    const auto normalResult = request.frame->storage().tensor(SurfaceAttributeKey::Normals);
    if (normalResult) {
        const auto layout = describePointTensor(*normalResult.value,
                                                SurfaceScalarType::Float32,
                                                3,
                                                name());
        if (layout && layout.value.pointCount >= positionLayout.value.pointCount) {
            normalTensor = normalResult.value;
            normalLayout = layout.value;
        }
    }

    const SurfaceTensor* colorTensor = nullptr;
    TensorPointLayout colorLayout;
    const auto colorResult = request.frame->storage().tensor(SurfaceAttributeKey::Colors);
    if (colorResult && colorResult.value->data() != nullptr) {
        const auto scalarType = colorResult.value->scalarType();
        if (scalarType == SurfaceScalarType::UInt8 || scalarType == SurfaceScalarType::Float32) {
            const auto layout = describePointTensor(*colorResult.value, scalarType, 3, name());
            if (layout) {
                colorTensor = colorResult.value;
                colorLayout = layout.value;
            }
        }
    }

    const Eigen::Matrix3f rotation = request.frameToMapPose.block<3, 3>(0, 0);
    const bool packedPositions = positionTensor.value->rank() == 2;
    // Keep the arrays aligned, but do not turn missing packed normals into
    // point-to-plane measurements. Preserve the ordered input convention.
    const Eigen::Vector3f missingNormal(0.0F, 0.0F, packedPositions ? 0.0F : 1.0F);
    const std::size_t oldSize = vertices_.size();
    vertices_.reserve(oldSize + positionLayout.value.pointCount);
    colors_.reserve(oldSize + positionLayout.value.pointCount);
    normals_.reserve(oldSize + positionLayout.value.pointCount);

    for (std::size_t pointIndex = 0; pointIndex < positionLayout.value.pointCount; ++pointIndex) {
        if (!validityAt(validityReader, positionLayout.value, pointIndex)) {
            continue;
        }

        const Eigen::Vector3f sourcePoint = readFloat3(*positionTensor.value,
                                                       positionLayout.value,
                                                       pointIndex);
        if (!isFiniteVector(sourcePoint)) {
            continue;
        }

        const Eigen::Vector4f homogeneous(sourcePoint.x(), sourcePoint.y(), sourcePoint.z(), 1.0F);
        const Eigen::Vector3f mappedPoint = (request.frameToMapPose * homogeneous).head<3>();
        if (!isFiniteVector(mappedPoint)) {
            continue;
        }

        vertices_.push_back(mappedPoint);
        colors_.push_back(readColor(colorTensor, colorLayout, pointIndex));

        if (normalTensor != nullptr) {
            Eigen::Vector3f mappedNormal = rotation * readFloat3(*normalTensor, normalLayout, pointIndex);
            const float norm = mappedNormal.norm();
            if (norm > 1.0e-6F && isFiniteVector(mappedNormal)) {
                mappedNormal /= norm;
            } else {
                mappedNormal = missingNormal;
            }
            normals_.push_back(mappedNormal);
        } else {
            normals_.push_back(missingNormal);
        }
    }

    const std::size_t inserted = vertices_.size() - oldSize;
    if (inserted > 0U) {
        retainedFrameSpans_.push_back({update.frameId, inserted});
    }
    trimRetainedFrames();
    update.status = TrackingStatusCode::Ok;
    update.integrated = true;
    update.integratedPointCount = inserted;
    update.totalPointCount = vertices_.size();
    ++integratedFrameCount_;
    markSpatialIndexDirty();
    return TrackingResult<SurfaceMapUpdateResult>::success(update);
}

TrackingResult<SurfaceMapReferenceResult> PointCloudSurfaceMap::buildReference(
    const SurfaceMapReferenceRequest& request)
{
    SurfaceMapReferenceResult reference;
    reference.backendKind = SurfaceMapBackendKind::PointCloud;
    reference.reference.frameId = request.frameId;
    reference.reference.source = request.referenceSource == ReferenceSource::None
        ? ReferenceSource::ProjectiveMapAssociation
        : request.referenceSource;
    reference.reference.referenceView = this;
    reference.reference.surfaceMap = this;
    reference.reference.quality.validCount = static_cast<int>(
        std::min<std::size_t>(vertices_.size(), static_cast<std::size_t>(std::numeric_limits<int>::max())));
    reference.reference.quality.overlap = vertices_.empty() ? 0.0 : 1.0;
    reference.status = vertices_.empty() ? TrackingStatusCode::InvalidInput : TrackingStatusCode::Ok;

    if (vertices_.empty()) {
        auto failure = TrackingResult<SurfaceMapReferenceResult>::failure(TrackingStatusCode::InvalidInput,
                                                                          name(),
                                                                          "surface point map has no integrated reference points");
        failure.value = reference;
        return failure;
    }

    if (request.predictedPoseValid && request.frame != nullptr) {
        const auto positionTensor = request.frame->storage().tensor(SurfaceAttributeKey::Positions);
        if (positionTensor) {
            const auto positionLayout = describePointTensor(*positionTensor.value,
                                                            SurfaceScalarType::Float32,
                                                            3,
                                                            name());
            if (positionLayout) {
                const SurfaceTensor* validityTensor = nullptr;
                const auto validityResult = request.frame->storage().tensor(SurfaceAttributeKey::Validity);
                if (validityResult) {
                    validityTensor = validityResult.value;
                }
                const UInt8TensorReader validityReader =
                    makeUInt8TensorReader(validityTensor, 1, name());

                const int stride = samplingStride(positionLayout.value.pointCount,
                                                  kReferenceQualityMaxFrameSamples);
                int sampledCount = 0;
                int matchedCount = 0;
                for (std::size_t pointIndex = 0;
                     pointIndex < positionLayout.value.pointCount;
                     pointIndex += static_cast<std::size_t>(stride)) {
                    if (!validityAt(validityReader, positionLayout.value, pointIndex)) {
                        continue;
                    }

                    const Eigen::Vector3f sourcePoint =
                        readFloat3(*positionTensor.value, positionLayout.value, pointIndex);
                    if (!isFiniteVector(sourcePoint)) {
                        continue;
                    }

                    const Eigen::Vector3f mapPoint = transformPoint(request.predictedPose,
                                                                    sourcePoint);
                    if (!isFiniteVector(mapPoint)) {
                        continue;
                    }

                    ++sampledCount;
                    if (hasNeighborWithin(mapPoint, kReferenceQualityMaxDistanceMm)) {
                        ++matchedCount;
                    }
                }

                if (sampledCount > 0) {
                    reference.reference.quality.validCount = matchedCount;
                    reference.reference.quality.overlap =
                        static_cast<double>(matchedCount) /
                        static_cast<double>(sampledCount);
                }
            }
        }
    }
    return TrackingResult<SurfaceMapReferenceResult>::success(reference);
}

bool PointCloudSurfaceMap::hasNeighborWithin(
    const Eigen::Vector3f& point,
    double maxDistanceMm) const
{
    ++nearestQueryCount_;
    if (!isFiniteVector(point) || vertices_.empty() || maxDistanceMm <= 0.0) {
        return false;
    }

    ensureSpatialIndex();
    if (spatialIndex_.empty()) {
        return false;
    }

    const double voxelSize = std::max(spatialIndexVoxelSizeMm_, 1.0e-6);
    const int radius = static_cast<int>(std::ceil(maxDistanceMm / voxelSize));
    const double maxSquaredDistance = maxDistanceMm * maxDistanceMm;
    const VoxelKey center = voxelKeyFor(point);

    const auto squaredDistanceToVoxel = [&](const VoxelKey& key) noexcept {
        const auto axisDistance = [voxelSize](double value, int voxel) noexcept {
            const double minValue = static_cast<double>(voxel) * voxelSize;
            const double maxValue = minValue + voxelSize;
            if (value < minValue) {
                return minValue - value;
            }
            if (value > maxValue) {
                return value - maxValue;
            }
            return 0.0;
        };

        const double dx = axisDistance(static_cast<double>(point.x()), key.x);
        const double dy = axisDistance(static_cast<double>(point.y()), key.y);
        const double dz = axisDistance(static_cast<double>(point.z()), key.z);
        return dx * dx + dy * dy + dz * dz;
    };

    std::size_t candidateCount = 0U;
    for (int dz = -radius; dz <= radius; ++dz) {
        for (int dy = -radius; dy <= radius; ++dy) {
            for (int dx = -radius; dx <= radius; ++dx) {
                VoxelKey key;
                key.x = center.x + dx;
                key.y = center.y + dy;
                key.z = center.z + dz;
                if (squaredDistanceToVoxel(key) > maxSquaredDistance) {
                    continue;
                }

                const auto bucket = spatialIndex_.find(key);
                if (bucket == spatialIndex_.end()) {
                    continue;
                }

                for (const std::size_t index : bucket->second) {
                    if (index >= vertices_.size()) {
                        continue;
                    }
                    const Eigen::Vector3f& candidate = vertices_[index];
                    if (!isFiniteVector(candidate)) {
                        continue;
                    }
                    ++candidateCount;
                    const double squaredDistance =
                        static_cast<double>((point - candidate).squaredNorm());
                    if (squaredDistance <= maxSquaredDistance) {
                        nearestCandidateCount_ += candidateCount;
                        ++nearestHitCount_;
                        return true;
                    }
                }
            }
        }
    }

    nearestCandidateCount_ += candidateCount;
    return false;
}

TrackingResult<SurfaceCorrespondence> PointCloudSurfaceMap::queryCorrespondence(
    const SurfaceCorrespondenceQuery& query) const
{
    if (!isFiniteVector(query.mapPoint) || query.maxDistanceMm <= 0.0) {
        return TrackingResult<SurfaceCorrespondence>::failure(
            TrackingStatusCode::InvalidInput,
            name(),
            "surface correspondence query requires a finite point and positive search distance");
    }

    SurfaceCorrespondence correspondence;
    const PointCloudNearestResult nearest = findNearest(query.mapPoint, query.maxDistanceMm);
    correspondence.found = nearest.found;
    correspondence.point = nearest.point;
    correspondence.squaredDistance = nearest.squaredDistance;
    correspondence.pointIndex = nearest.pointIndex;
    correspondence.visitedVoxelCount = nearest.visitedVoxelCount;
    correspondence.candidateCount = nearest.candidateCount;

    if (nearest.found && nearest.pointIndex < normals_.size()) {
        Eigen::Vector3f normal = normals_[nearest.pointIndex];
        const float norm = normal.norm();
        if (norm > 1.0e-6F && isFiniteVector(normal)) {
            correspondence.normal = normal / norm;
            correspondence.normalAvailable = true;
        } else {
            // 无源法向目标点：仅在局部三维邻域支持充分时按需估计平面法向并缓存，不污染 normals_
            if (derivedTargetNormals_.size() != vertices_.size()) {
                derivedTargetNormals_.assign(vertices_.size(), Eigen::Vector3f::Zero());
            }
            const Eigen::Vector3f& cached = derivedTargetNormals_[nearest.pointIndex];
            if (isFiniteVector(cached)) {
                const float cachedNorm = cached.norm();
                if (cachedNorm > 1.0e-6F) {
                    correspondence.normal = cached / cachedNorm;
                    correspondence.normalAvailable = true;
                } else {
                    ensureSpatialIndex();
                    constexpr double kPlaneRadiusMm = 0.85;
                    constexpr double kMaxSqDist = kPlaneRadiusMm * kPlaneRadiusMm;
                    constexpr std::size_t kMinSupport = 12U;
                    constexpr std::size_t kMaxSupport = 24U;
                    const double voxelSize = std::max(spatialIndexVoxelSizeMm_, 1.0e-6);
                    const int vRadius = static_cast<int>(std::ceil(kPlaneRadiusMm / voxelSize));
                    const VoxelKey centerKey = voxelKeyFor(nearest.point);
                    std::vector<Eigen::Vector3d> neighbors;
                    neighbors.reserve(kMaxSupport);
                    for (int dz = -vRadius; dz <= vRadius && neighbors.size() < kMaxSupport; ++dz) {
                        for (int dy = -vRadius; dy <= vRadius && neighbors.size() < kMaxSupport; ++dy) {
                            for (int dx = -vRadius; dx <= vRadius && neighbors.size() < kMaxSupport; ++dx) {
                                const auto it = spatialIndex_.find({centerKey.x + dx, centerKey.y + dy, centerKey.z + dz});
                                if (it == spatialIndex_.end()) continue;
                                for (const std::size_t idx : it->second) {
                                    if (idx >= vertices_.size()) continue;
                                    const Eigen::Vector3f& cand = vertices_[idx];
                                    if (!isFiniteVector(cand)) continue;
                                    if (static_cast<double>((cand - nearest.point).squaredNorm()) <= kMaxSqDist) {
                                        neighbors.push_back((cand - nearest.point).cast<double>());
                                        if (neighbors.size() >= kMaxSupport) break;
                                    }
                                }
                            }
                        }
                    }
                    Eigen::Vector3f estimated(std::numeric_limits<float>::quiet_NaN(), 0.0F, 0.0F);
                    if (neighbors.size() >= kMinSupport) {
                        Eigen::Vector3d sum = Eigen::Vector3d::Zero();
                        Eigen::Matrix3d second = Eigen::Matrix3d::Zero();
                        for (const auto& v : neighbors) {
                            sum += v;
                            second.noalias() += v * v.transpose();
                        }
                        const Eigen::Vector3d mean = sum / static_cast<double>(neighbors.size());
                        const Eigen::Matrix3d cov = second / static_cast<double>(neighbors.size()) - mean * mean.transpose();
                        const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigen(cov);
                        if (eigen.info() == Eigen::Success) {
                            const auto& vals = eigen.eigenvalues();
                            if (vals[1] >= 0.025 && vals[1] >= 0.13 * vals[2] && vals[0] <= 0.10 * vals[1]) {
                                const Eigen::Vector3f n = eigen.eigenvectors().col(0).cast<float>().normalized();
                                if (isFiniteVector(n) && n.norm() > 1.0e-6F) {
                                    estimated = n;
                                    correspondence.normal = n;
                                    correspondence.normalAvailable = true;
                                }
                            }
                        }
                    }
                    derivedTargetNormals_[nearest.pointIndex] = estimated;
                }
            }
        }
    }

    return TrackingResult<SurfaceCorrespondence>::success(correspondence);
}

std::size_t PointCloudSurfaceMap::vertexCount() const noexcept
{
    return vertices_.size();
}

int PointCloudSurfaceMap::integratedFrameCount() const noexcept
{
    return integratedFrameCount_;
}

const std::vector<Eigen::Vector3f>& PointCloudSurfaceMap::vertices() const noexcept
{
    return vertices_;
}

const std::vector<Eigen::Vector3f>& PointCloudSurfaceMap::normals() const noexcept
{
    return normals_;
}

PointCloudSurfaceMap::VoxelKey PointCloudSurfaceMap::voxelKeyFor(
    const Eigen::Vector3f& point) const noexcept
{
    const double voxelSize = std::max(spatialIndexVoxelSizeMm_, 1.0e-6);
    VoxelKey key;
    key.x = static_cast<int>(std::floor(static_cast<double>(point.x()) / voxelSize));
    key.y = static_cast<int>(std::floor(static_cast<double>(point.y()) / voxelSize));
    key.z = static_cast<int>(std::floor(static_cast<double>(point.z()) / voxelSize));
    return key;
}

void PointCloudSurfaceMap::markSpatialIndexDirty() noexcept
{
    spatialIndexDirty_ = true;
}

void PointCloudSurfaceMap::trimRetainedFrames()
{
    if (retainedFrameSpans_.empty() ||
        (maxRetainedFrameCount_ == 0U && maxRetainedPointCount_ == 0U)) {
        return;
    }

    std::size_t removePointCount = 0;
    while (maxRetainedFrameCount_ > 0U &&
           retainedFrameSpans_.size() > maxRetainedFrameCount_) {
        removePointCount += retainedFrameSpans_.front().pointCount;
        retainedFrameSpans_.pop_front();
    }

    std::size_t retainedPointCount = vertices_.size() - removePointCount;
    while (maxRetainedPointCount_ > 0U &&
           retainedPointCount > maxRetainedPointCount_ &&
           retainedFrameSpans_.size() > 1U) {
        removePointCount += retainedFrameSpans_.front().pointCount;
        retainedPointCount -= retainedFrameSpans_.front().pointCount;
        retainedFrameSpans_.pop_front();
    }

    if (removePointCount == 0U) {
        return;
    }

    erasePrefix(vertices_, removePointCount);
    erasePrefix(colors_, removePointCount);
    erasePrefix(normals_, removePointCount);
    derivedTargetNormals_.clear();
    markSpatialIndexDirty();
}

void PointCloudSurfaceMap::ensureSpatialIndex() const
{
    if (!spatialIndexDirty_ && spatialIndexSourcePointCount_ == vertices_.size()) {
        return;
    }

    spatialIndex_.clear();
    const std::size_t maxIndexedPoints = std::max<std::size_t>(spatialIndexMaxPointCount_, 1U);
    const std::size_t sourcePointCount = vertices_.size();
    const std::size_t stride = sourcePointCount <= maxIndexedPoints
        ? 1U
        : (sourcePointCount + maxIndexedPoints - 1U) / maxIndexedPoints;
    spatialIndex_.reserve(std::min(sourcePointCount, maxIndexedPoints) / 8U + 1U);
    std::size_t indexedCount = 0;
    for (std::size_t index = 0; index < vertices_.size(); index += stride) {
        const Eigen::Vector3f& point = vertices_[index];
        if (!isFiniteVector(point)) {
            continue;
        }
        auto& bucket = spatialIndex_[voxelKeyFor(point)];
        if (spatialIndexMaxPointsPerVoxel_ > 0U &&
            bucket.size() >= spatialIndexMaxPointsPerVoxel_) {
            continue;
        }
        bucket.push_back(index);
        ++indexedCount;
    }
    spatialIndexSourcePointCount_ = vertices_.size();
    spatialIndexPointCount_ = indexedCount;
    spatialIndexDirty_ = false;
}

PointCloudNearestResult PointCloudSurfaceMap::findNearest(
    const Eigen::Vector3f& point,
    double maxDistanceMm) const
{
    PointCloudNearestResult result;
    ++nearestQueryCount_;

    if (!isFiniteVector(point) || vertices_.empty() || maxDistanceMm <= 0.0) {
        return result;
    }

    ensureSpatialIndex();
    if (spatialIndex_.empty()) {
        return result;
    }

    const double voxelSize = std::max(spatialIndexVoxelSizeMm_, 1.0e-6);
    const int radius = static_cast<int>(std::ceil(maxDistanceMm / voxelSize));
    const double maxSquaredDistance = maxDistanceMm * maxDistanceMm;
    const VoxelKey center = voxelKeyFor(point);

    struct SearchVoxel {
        VoxelKey key;
        double lowerBoundSquared = 0.0;
    };

    const auto squaredDistanceToVoxel = [&](const VoxelKey& key) noexcept {
        const auto axisDistance = [voxelSize](double value, int voxel) noexcept {
            const double minValue = static_cast<double>(voxel) * voxelSize;
            const double maxValue = minValue + voxelSize;
            if (value < minValue) {
                return minValue - value;
            }
            if (value > maxValue) {
                return value - maxValue;
            }
            return 0.0;
        };

        const double dx = axisDistance(static_cast<double>(point.x()), key.x);
        const double dy = axisDistance(static_cast<double>(point.y()), key.y);
        const double dz = axisDistance(static_cast<double>(point.z()), key.z);
        return dx * dx + dy * dy + dz * dz;
    };

    const int sideLength = radius * 2 + 1;
    std::vector<SearchVoxel> searchVoxels;
    searchVoxels.reserve(static_cast<std::size_t>(sideLength) *
                         static_cast<std::size_t>(sideLength) *
                         static_cast<std::size_t>(sideLength));
    for (int dz = -radius; dz <= radius; ++dz) {
        for (int dy = -radius; dy <= radius; ++dy) {
            for (int dx = -radius; dx <= radius; ++dx) {
                VoxelKey key;
                key.x = center.x + dx;
                key.y = center.y + dy;
                key.z = center.z + dz;
                const double lowerBoundSquared = squaredDistanceToVoxel(key);
                if (lowerBoundSquared <= maxSquaredDistance) {
                    searchVoxels.push_back({key, lowerBoundSquared});
                }
            }
        }
    }

    std::sort(searchVoxels.begin(),
              searchVoxels.end(),
              [](const SearchVoxel& lhs, const SearchVoxel& rhs) noexcept {
                  return lhs.lowerBoundSquared < rhs.lowerBoundSquared;
              });

    bool foundCandidate = false;
    result.squaredDistance = maxSquaredDistance;
    for (const auto& searchVoxel : searchVoxels) {
        if (foundCandidate &&
            searchVoxel.lowerBoundSquared > result.squaredDistance) {
            break;
        }

        const auto bucket = spatialIndex_.find(searchVoxel.key);
        if (bucket == spatialIndex_.end()) {
            continue;
        }

        ++result.visitedVoxelCount;
        for (const std::size_t index : bucket->second) {
            if (index >= vertices_.size()) {
                continue;
            }
            const Eigen::Vector3f& candidate = vertices_[index];
            if (!isFiniteVector(candidate)) {
                continue;
            }
            ++result.candidateCount;
            const double squaredDistance =
                static_cast<double>((point - candidate).squaredNorm());
            if (squaredDistance <= maxSquaredDistance &&
                (!foundCandidate || squaredDistance < result.squaredDistance)) {
                foundCandidate = true;
                result.squaredDistance = squaredDistance;
                result.point = candidate;
                result.pointIndex = index;
            }
        }
    }

    nearestCandidateCount_ += result.candidateCount;
    if (foundCandidate) {
        result.found = true;
        ++nearestHitCount_;
    } else {
        result.squaredDistance = std::numeric_limits<double>::max();
    }
    return result;
}

PointCloudSurfaceMapIndexStats PointCloudSurfaceMap::spatialIndexStats(
    bool rebuildIfDirty) const
{
    if (rebuildIfDirty) {
        ensureSpatialIndex();
    }
    PointCloudSurfaceMapIndexStats stats;
    stats.voxelSizeMm = spatialIndexVoxelSizeMm_;
    stats.indexedPointCount = spatialIndexPointCount_;
    stats.voxelCount = spatialIndex_.size();
    stats.dirty = spatialIndexDirty_;
    stats.nearestQueryCount = nearestQueryCount_;
    stats.nearestHitCount = nearestHitCount_;
    stats.nearestCandidateCount = nearestCandidateCount_;
    return stats;
}

SurfacePointSetSnapshot PointCloudSurfaceMap::pointSetSnapshot(
    std::size_t maxPointCount) const
{
    SurfacePointSetSnapshot result;
    result.integratedFrameCount = integratedFrameCount_;
    if (vertices_.empty() || maxPointCount == 0U) {
        return result;
    }

    const std::size_t stride = vertices_.size() <= maxPointCount
        ? 1U
        : (vertices_.size() + maxPointCount - 1U) / maxPointCount;
    result.vertices.reserve(std::min(vertices_.size(), maxPointCount));
    result.normals.reserve(std::min(normals_.size(), maxPointCount));
    for (std::size_t index = 0; index < vertices_.size(); index += stride) {
        if (!isFiniteVector(vertices_[index])) {
            continue;
        }
        result.vertices.push_back(vertices_[index]);
        if (index < normals_.size() && isFiniteVector(normals_[index])) {
            result.normals.push_back(normals_[index]);
        } else {
            result.normals.emplace_back(0.0F, 0.0F, 1.0F);
        }
    }
    return result;
}

void PointCloudSurfaceMap::setSpatialIndexVoxelSizeMm(double voxelSizeMm) noexcept
{
    const double sanitized = std::isfinite(voxelSizeMm) && voxelSizeMm > 0.0
        ? voxelSizeMm
        : 1.0;
    if (std::abs(sanitized - spatialIndexVoxelSizeMm_) > 1.0e-6) {
        spatialIndexVoxelSizeMm_ = sanitized;
        markSpatialIndexDirty();
    }
}

void PointCloudSurfaceMap::setSpatialIndexMaxPointCount(std::size_t maxPointCount) noexcept
{
    const std::size_t sanitized = std::max<std::size_t>(maxPointCount, 1U);
    if (sanitized != spatialIndexMaxPointCount_) {
        spatialIndexMaxPointCount_ = sanitized;
        markSpatialIndexDirty();
    }
}

void PointCloudSurfaceMap::setSpatialIndexMaxPointsPerVoxel(
    std::size_t maxPointsPerVoxel) noexcept
{
    if (maxPointsPerVoxel != spatialIndexMaxPointsPerVoxel_) {
        spatialIndexMaxPointsPerVoxel_ = maxPointsPerVoxel;
        markSpatialIndexDirty();
    }
}

void PointCloudSurfaceMap::setRetentionLimits(std::size_t maxFrameCount,
                                              std::size_t maxPointCount) noexcept
{
    maxRetainedFrameCount_ = maxFrameCount;
    maxRetainedPointCount_ = maxPointCount;
    trimRetainedFrames();
}

PointCloudSurfaceMapSnapshot PointCloudSurfaceMap::snapshot() const
{
    PointCloudSurfaceMapSnapshot result;
    result.vertices = vertices_;
    result.colors = colors_;
    result.normals = normals_;
    result.integratedFrameCount = integratedFrameCount_;
    return result;
}

void PointCloudSurfaceMap::replaceWithSnapshot(PointCloudSurfaceMapSnapshot snapshot)
{
    vertices_ = std::move(snapshot.vertices);
    colors_ = std::move(snapshot.colors);
    normals_ = std::move(snapshot.normals);
    derivedTargetNormals_.clear();
    integratedFrameCount_ = snapshot.integratedFrameCount;
    retainedFrameSpans_.clear();
    if (!vertices_.empty()) {
        retainedFrameSpans_.push_back({-1, vertices_.size()});
    }
    trimRetainedFrames();
    markSpatialIndexDirty();
    spatialIndexSourcePointCount_ = 0;
    spatialIndexPointCount_ = 0;
    nearestQueryCount_ = 0;
    nearestHitCount_ = 0;
    nearestCandidateCount_ = 0;
}

void PointCloudSurfaceMap::clear() noexcept
{
    vertices_.clear();
    colors_.clear();
    normals_.clear();
    derivedTargetNormals_.clear();
    retainedFrameSpans_.clear();
    integratedFrameCount_ = 0;
    spatialIndex_.clear();
    spatialIndexDirty_ = true;
    spatialIndexSourcePointCount_ = 0;
    spatialIndexPointCount_ = 0;
    nearestQueryCount_ = 0;
    nearestHitCount_ = 0;
    nearestCandidateCount_ = 0;
}

} // namespace aidite::slam::tracking_v3
