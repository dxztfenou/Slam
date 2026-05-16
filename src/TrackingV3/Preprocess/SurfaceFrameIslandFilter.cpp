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

    void unite(std::size_t a, std::size_t b)
    {
        a = find(a);
        b = find(b);
        if (a == b) {
            return;
        }
        if (size_[a] < size_[b]) {
            std::swap(a, b);
        }
        parent_[b] = a;
        size_[a] += size_[b];
    }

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

float squaredDistanceAt(const SurfaceFrameIslandFilterInput& input,
                        std::size_t a,
                        std::size_t b) noexcept
{
    const auto baseA = a * static_cast<std::size_t>(input.positionChannels);
    const auto baseB = b * static_cast<std::size_t>(input.positionChannels);
    const float dx = input.positions[baseA] - input.positions[baseB];
    const float dy = input.positions[baseA + 1U] - input.positions[baseB + 1U];
    const float dz = input.positions[baseA + 2U] - input.positions[baseB + 2U];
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
    failure.value = result;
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

            for (int dy = -radius; dy <= radius; ++dy) {
                const int ny = y + dy;
                if (ny < 0 || ny >= height) {
                    continue;
                }
                for (int dx = -radius; dx <= radius; ++dx) {
                    if (dx == 0 && dy == 0) {
                        continue;
                    }
                    const int nx = x + dx;
                    if (nx < 0 || nx >= width) {
                        continue;
                    }
                    const auto neighbor = static_cast<std::size_t>(ny) *
                                              static_cast<std::size_t>(width) +
                                          static_cast<std::size_t>(nx);
                    if (active[neighbor] == 0U) {
                        continue;
                    }
                    if (squaredDistanceAt(input, index, neighbor) < maxDistanceSq) {
                        unionFind.unite(index, neighbor);
                    }
                }
            }
        }
    }

    std::vector<std::size_t> componentSizes(totalPointCount, 0U);
    for (std::size_t index = 0; index < totalPointCount; ++index) {
        if (active[index] == 0U) {
            continue;
        }
        ++componentSizes[unionFind.find(index)];
    }

    result.componentCount = std::count_if(componentSizes.begin(),
                                          componentSizes.end(),
                                          [](std::size_t size) { return size > 0U; });
    result.largestComponentSize =
        *std::max_element(componentSizes.begin(), componentSizes.end());

    std::vector<unsigned char> keepComponent(totalPointCount, 0U);
    if (input.options.minComponentSize == 0) {
        const auto largestIt = std::max_element(componentSizes.begin(), componentSizes.end());
        if (largestIt != componentSizes.end() && *largestIt > 0U) {
            keepComponent[static_cast<std::size_t>(std::distance(componentSizes.begin(), largestIt))] = 1U;
        }
    } else {
        const auto minComponentSize = static_cast<std::size_t>(input.options.minComponentSize);
        for (std::size_t root = 0; root < componentSizes.size(); ++root) {
            if (componentSizes[root] >= minComponentSize) {
                keepComponent[root] = 1U;
            }
        }
    }

    for (std::size_t root = 0; root < componentSizes.size(); ++root) {
        if (componentSizes[root] == 0U) {
            continue;
        }
        if (keepComponent[root] != 0U) {
            ++result.keptComponentCount;
        } else {
            ++result.removedComponentCount;
        }
    }

    for (std::size_t index = 0; index < totalPointCount; ++index) {
        if (active[index] == 0U) {
            setValidAt(input, index, false);
            continue;
        }
        const std::size_t root = unionFind.find(index);
        const bool keep = keepComponent[root] != 0U;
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
