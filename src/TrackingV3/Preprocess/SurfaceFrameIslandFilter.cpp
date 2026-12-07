#include "TrackingV3/Preprocess/SurfaceFrameIslandFilter.h"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <vector>

namespace aidite::slam::tracking_v3 {
namespace {

class UnionFind {
public:
    explicit UnionFind(std::size_t count)
        : parent_(count)
        , size_(count, 1U)
    {
        std::iota(parent_.begin(), parent_.end(), 0U);
    }

    std::size_t find(std::size_t value)
    {
        if (parent_[value] == value) {
            return value;
        }
        parent_[value] = find(parent_[value]);
        return parent_[value];
    }

    std::size_t uniteRoots(std::size_t a, std::size_t b)
    {
        if (size_[a] < size_[b]) {
            std::swap(a, b);
        }
        parent_[b] = a;
        size_[a] += size_[b];
        return a;
    }

    std::size_t sizeOfRoot(std::size_t root) const { return size_[root]; }

private:
    std::vector<std::size_t> parent_;
    std::vector<std::size_t> size_;
};

bool validAt(const SurfaceFrameIslandFilterInput& input, std::size_t index) noexcept
{
    if (input.validity == nullptr || input.validityChannels <= 0) {
        return true;
    }
    return input.validity[index * static_cast<std::size_t>(input.validityChannels)] != 0U;
}

void setValidAt(const SurfaceFrameIslandFilterInput& input, std::size_t index, bool valid) noexcept
{
    if (input.validity == nullptr || input.validityChannels <= 0) {
        return;
    }
    input.validity[index * static_cast<std::size_t>(input.validityChannels)] =
        valid ? static_cast<unsigned char>(1U) : static_cast<unsigned char>(0U);
}

bool finitePositivePointAt(const SurfaceFrameIslandFilterInput& input, std::size_t index) noexcept
{
    const auto base = index * static_cast<std::size_t>(input.positionChannels);
    const float x = input.positions[base];
    const float y = input.positions[base + 1U];
    const float z = input.positions[base + 2U];
    return std::isfinite(x) && std::isfinite(y) && std::isfinite(z) && z > 0.0F;
}

float squaredDistance(const float* a, const float* b) noexcept
{
    const float dx = a[0] - b[0];
    const float dy = a[1] - b[1];
    const float dz = a[2] - b[2];
    return dx * dx + dy * dy + dz * dz;
}

TrackingResult<SurfaceFrameIslandFilterResult> invalidInput(SurfaceFrameIslandFilterResult result,
                                                            const char* reason)
{
    result.status = TrackingStatusCode::InvalidInput;
    auto failure = TrackingResult<SurfaceFrameIslandFilterResult>::failure(
        TrackingStatusCode::InvalidInput,
        "SurfaceFrameIslandFilter",
        reason);
    return failure;
}

} // namespace

TrackingResult<SurfaceFrameIslandFilterResult> filterSurfaceFrameIslands(
    const SurfaceFrameIslandFilterInput& input)
{
    SurfaceFrameIslandFilterResult result;
    result.width = input.width;
    result.height = input.height;

    if (input.positions == nullptr) {
        return invalidInput(result, "positions are required");
    }
    if (input.validity == nullptr) {
        return invalidInput(result, "mutable validity mask is required");
    }
    if (input.width <= 0 || input.height <= 0 || input.positionChannels < 3 ||
        input.validityChannels <= 0) {
        return invalidInput(result, "surface layout is invalid");
    }
    if (input.options.neighborhoodRadius < 0 ||
        input.options.distanceThresholdMm <= 0.0F ||
        input.options.minComponentSize < 0) {
        return invalidInput(result, "island filter options are invalid");
    }

    const int width = input.width;
    const int height = input.height;
    const std::size_t totalPointCount =
        static_cast<std::size_t>(width) * static_cast<std::size_t>(height);
    result.totalPointCount = totalPointCount;

    std::vector<unsigned char> active(totalPointCount, 0U);
    for (std::size_t index = 0; index < totalPointCount; ++index) {
        if (validAt(input, index) && finitePositivePointAt(input, index)) {
            active[index] = 1U;
            ++result.inputValidCount;
        }
    }

    if (result.inputValidCount == 0U) {
        result.status = TrackingStatusCode::Ok;
        return TrackingResult<SurfaceFrameIslandFilterResult>::success(result);
    }

    UnionFind unionFind(totalPointCount);
    const int radius = input.options.neighborhoodRadius;
    const auto stride = static_cast<std::size_t>(input.positionChannels);
    const float maxDistanceSq =
        input.options.distanceThresholdMm * input.options.distanceThresholdMm;

    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            const auto index = static_cast<std::size_t>(y) *
                                   static_cast<std::size_t>(width) +
                               static_cast<std::size_t>(x);
            if (active[index] == 0U) {
                continue;
            }
            const float* point = input.positions + index * stride;
            auto root = unionFind.find(index);

            // No distance measurement is needed once the pair is connected.
            for (int dy = 0; dy <= std::min(radius, height - 1 - y); ++dy) {
                const auto row = static_cast<std::size_t>(y + dy) *
                                 static_cast<std::size_t>(width);
                for (int dx = dy == 0 ? 1 : -std::min(radius, x);
                     dx <= std::min(radius, width - 1 - x); ++dx) {
                    const auto neighbor = row + static_cast<std::size_t>(x + dx);
                    if (active[neighbor] == 0U) {
                        continue;
                    }
                    const auto otherRoot = unionFind.find(neighbor);
                    if (otherRoot != root &&
                        squaredDistance(point, input.positions + neighbor * stride) < maxDistanceSq) {
                        root = unionFind.uniteRoots(root, otherRoot);
                    }
                }
            }
        }
    }

    const auto minComponentSize = static_cast<std::size_t>(input.options.minComponentSize);
    auto largestRoot = totalPointCount;
    for (std::size_t index = 0; index < totalPointCount; ++index) {
        if (active[index] == 0U || unionFind.find(index) != index) {
            continue;
        }
        ++result.componentCount;
        const auto size = unionFind.sizeOfRoot(index);
        if (size > result.largestComponentSize) {
            result.largestComponentSize = size;
            largestRoot = index;
        }
        if (minComponentSize != 0U && size >= minComponentSize) {
            ++result.keptComponentCount;
        }
    }
    if (minComponentSize == 0U) {
        result.keptComponentCount = 1U;
    }
    result.removedComponentCount = result.componentCount - result.keptComponentCount;

    for (std::size_t index = 0; index < totalPointCount; ++index) {
        if (active[index] == 0U) {
            setValidAt(input, index, false);
            continue;
        }
        const std::size_t root = unionFind.find(index);
        const bool keep = minComponentSize == 0U
            ? root == largestRoot
            : unionFind.sizeOfRoot(root) >= minComponentSize;
        setValidAt(input, index, keep);
        if (keep) {
            ++result.outputValidCount;
        } else {
            ++result.removedPointCount;
        }
    }

    result.status = TrackingStatusCode::Ok;
    return TrackingResult<SurfaceFrameIslandFilterResult>::success(result);
}

} // namespace aidite::slam::tracking_v3
