#include "TrackingV3/Reference/MatureSurfaceAnchorIndex.h"

#include "TrackingV3/Surface/SurfaceFrame.h"

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>

namespace aidite::slam::tracking_v3 {
namespace {

constexpr int kAnchorAge = 60;
constexpr int kPointBudget = 1536;
constexpr std::size_t kAnchorBudget = 250; // 8.8 MiB of XYZ and normal samples.

Eigen::Vector3f mapPoint(const Eigen::Matrix4f& pose, const Eigen::Vector3f& local)
{
    return pose.topLeftCorner<3, 3>() * local + pose.topRightCorner<3, 1>();
}

} // namespace

AnchorSurfaceSamples sampleAnchorSurface(const SurfaceFrame& frame)
{
    AnchorSurfaceSamples sample;
    const auto xyz = frame.storage().tensor(SurfaceAttributeKey::Positions);
    if (!xyz || !xyz.value->data() || xyz.value->rank() != 3 ||
        xyz.value->scalarType() != SurfaceScalarType::Float32 || xyz.value->dim(2) < 3) {
        return sample;
    }
    const auto* points = static_cast<const float*>(xyz.value->data());
    const auto aligned = [&](SurfaceAttributeKey attribute, SurfaceScalarType scalar, int channels) {
        const auto tensor = frame.storage().tensor(attribute);
        return tensor && tensor.value->rank() == 3 && tensor.value->scalarType() == scalar &&
            tensor.value->dim(0) == xyz.value->dim(0) && tensor.value->dim(1) == xyz.value->dim(1) &&
            tensor.value->dim(2) == channels ? tensor.value->data() : nullptr;
    };
    const auto* normals = static_cast<const float*>(aligned(SurfaceAttributeKey::Normals,
                                                            SurfaceScalarType::Float32, 3));
    const auto* valid = static_cast<const uint8_t*>(aligned(SurfaceAttributeKey::Validity,
                                                           SurfaceScalarType::UInt8, 1));
    const auto count = static_cast<std::size_t>(xyz.value->dim(0) * xyz.value->dim(1));
    const auto stride = static_cast<std::size_t>(xyz.value->dim(2));
    if (!count) return sample;
    const auto pointValid = [&](std::size_t i) {
        const Eigen::Map<const Eigen::Vector3f> p(points + stride * i);
        return (!valid || valid[i]) && p.allFinite() && p.z() > 0.F;
    };
    // Count valid samples first so the same spatial budget applies to sparse and dense frames.
    std::size_t total = 0;
    for (std::size_t i = 0; i < count; ++i) if (pointValid(i)) ++total;
    const auto budget = std::min<std::size_t>(total, kPointBudget);
    sample.xyz.reserve(3 * budget);
    sample.normals.reserve(3 * budget);
    const auto site = [&](std::size_t slot) { return (slot * total + total / 2) / budget; };
    std::size_t seen = 0, written = 0;
    for (std::size_t i = 0; i < count && written < budget; ++i) {
        if (!pointValid(i) || seen++ != site(written)) continue;
        const Eigen::Map<const Eigen::Vector3f> p(points + stride * i);
        Eigen::Vector3f n = Eigen::Vector3f::Zero();
        if (normals) {
            n = Eigen::Map<const Eigen::Vector3f>(normals + 3 * i);
            if (!n.allFinite() || n.squaredNorm() < 0.01F) n.setZero();
            else {
                n.normalize();
                if (n.dot(p) > 0.F) n = -n;
            }
        }
        sample.xyz.insert(sample.xyz.end(), p.data(), p.data() + 3);
        sample.normals.insert(sample.normals.end(), n.data(), n.data() + 3);
        sample.center += p;
        sample.normal += n;
        ++written;
    }
    if (written) sample.center /= static_cast<float>(written);
    if (sample.normal.squaredNorm() > 1.F) sample.normal.normalize();
    else sample.normal.setZero();
    return sample;
}

void MatureSurfaceAnchorIndex::insert(int frameId, uint64_t ordinal, const Eigen::Matrix4f& pose,
                                      AnchorSurfaceSamples samples)
{
    if (!pose.allFinite() || samples.size() < 128 || samples.normal.isZero()) return;
    if (!anchors_.empty()) {
        const auto& last = anchors_.back();
        if (frameId <= last.frameId) return;
        const Eigen::Matrix3f relative = last.localPose.topLeftCorner<3, 3>().transpose() *
                                         pose.topLeftCorner<3, 3>();
        if ((mapPoint(pose, samples.center) - mapPoint(last.localPose, samples.center)).norm() < 2.5F &&
            Eigen::AngleAxisf(Eigen::Quaternionf(relative).normalized()).angle() < 0.13962634F) {
            return;
        }
    }
    if (anchors_.size() == kAnchorBudget) anchors_.pop_front();
    anchors_.push_back({frameId, ordinal, pose, pose, std::move(samples)});
}

MatureSurfaceAnchorIndex::Matches MatureSurfaceAnchorIndex::query(
    int frameId, const Eigen::Matrix4f& seed, const AnchorSurfaceSamples& surface) const
{
    Matches matches;
    if (!seed.allFinite() || surface.size() < 128 || surface.normal.isZero()) return matches;
    const auto center = mapPoint(seed, surface.center);
    const Eigen::Vector3f normal = seed.topLeftCorner<3, 3>() * surface.normal;
    const auto distance = [&](const MatureSurfaceAnchor& anchor) {
        return (center - mapPoint(anchor.pose, anchor.surface.center)).squaredNorm();
    };
    for (const auto& anchor : anchors_) {
        if (frameId - anchor.frameId < kAnchorAge) break;
        const float facing = normal.dot(anchor.pose.topLeftCorner<3, 3>() * anchor.surface.normal);
        if (distance(anchor) >= 100.F || facing < 0.5735764F) continue;
        const auto it = std::find_if(matches.begin(), matches.end(), [&](const auto* other) {
            return distance(anchor) < distance(*other);
        });
        matches.insert(it, &anchor);
        if (matches.size() > 3) matches.pop_back();
    }
    return matches;
}

void MatureSurfaceAnchorIndex::updatePoses(uint64_t version, const Eigen::Matrix4f& worldToTracking,
                                           const PoseTable& published)
{
    if (version <= poseVersion_ || !worldToTracking.allFinite()) return;
    auto it = published.begin();
    for (auto& anchor : anchors_) {
        while (it != published.end() && it->first < anchor.commitOrdinal) ++it;
        anchor.pose = anchor.localPose;
        if (it != published.end() && it->first == anchor.commitOrdinal && it->second.allFinite()) {
            anchor.pose = worldToTracking * it->second;
            anchor.pose.topLeftCorner<3, 3>() =
                Eigen::Quaternionf(anchor.pose.topLeftCorner<3, 3>()).normalized().toRotationMatrix();
        }
    }
    poseVersion_ = version;
}

} // namespace aidite::slam::tracking_v3
