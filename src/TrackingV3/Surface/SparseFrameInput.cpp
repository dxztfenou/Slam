#include "TrackingV3/Surface/SparseFrameInput.h"

#include <cmath>
#include <functional>
#include <limits>
#include <unordered_set>
#include <vector>

namespace aidite::slam::tracking_v3 {
namespace {

struct EventPixel {
    uint32_t eventId;
    float u, v;

    bool operator==(const EventPixel& other) const noexcept
    {
        return eventId == other.eventId && u == other.u && v == other.v;
    }
};

struct EventPixelHash {
    std::size_t operator()(const EventPixel& pixel) const noexcept
    {
        auto result = std::hash<uint32_t>{}(pixel.eventId);
        for (const float coordinate : {pixel.u, pixel.v}) {
            const auto h = std::hash<float>{}(coordinate);
            result ^= h + 0x9e3779b9U + (result << 6) + (result >> 2);
        }
        return result;
    }
};

struct SparseFramePayload {
    std::vector<float> xyz;
    std::vector<float> uv;
    std::vector<uint8_t> rgb;
    std::vector<uint32_t> eventIds;
    std::vector<int32_t> inputIndices;
};

bool validPoint(const SparsePoint& point) noexcept
{
    return std::isfinite(point.x) && std::isfinite(point.y) &&
        std::isfinite(point.z) && point.z > 0.0f &&
        std::isfinite(point.u) && std::isfinite(point.v);
}

} // namespace

TrackingResult<BuiltSparseFrame> buildSparseSurfaceFrame(const SparseFrameInput& input)
{
    SparseFrameBuildStats stats;
    stats.inputPoints = input.pointCount;
    const auto fail = [&stats](const char* reason) {
        auto failure = TrackingResult<BuiltSparseFrame>::failure(TrackingStatusCode::InvalidInput,
            "SparseFrameInput", reason);
        failure.value.stats = stats;
        return failure;
    };

    if (input.sourceId < 0) {
        return fail("invalid_source_id");
    }
    if (input.pointCount == 0) {
        return fail("empty_input");
    }
    if (!input.points) {
        return fail("null_points");
    }
    // Packed tensor dimensions and source indices use signed 32-bit integers.
    if (input.pointCount > static_cast<std::size_t>((std::numeric_limits<int>::max)())) {
        return fail("point_count_out_of_range");
    }

    auto payload = std::make_shared<SparseFramePayload>();
    payload->xyz.reserve(input.pointCount * 3U);
    payload->uv.reserve(input.pointCount * 2U);
    payload->eventIds.reserve(input.pointCount);
    payload->inputIndices.reserve(input.pointCount);
    if (input.hasColors) {
        payload->rgb.reserve(input.pointCount * 3U);
    }

    std::unordered_set<EventPixel, EventPixelHash> seen;
    seen.reserve(input.pointCount);
    for (std::size_t i = 0; i < input.pointCount; ++i) {
        const auto& point = input.points[i];
        if (!validPoint(point)) {
            ++stats.invalidPoints;
            continue;
        }
        if (!seen.insert({point.eventId, point.u, point.v}).second) {
            ++stats.duplicatePoints;
            continue;
        }
        payload->xyz.insert(payload->xyz.end(), {point.x, point.y, point.z});
        payload->uv.insert(payload->uv.end(), {point.u, point.v});
        payload->eventIds.push_back(point.eventId);
        payload->inputIndices.push_back(static_cast<int32_t>(i));
        if (input.hasColors) {
            payload->rgb.insert(payload->rgb.end(), {point.r, point.g, point.b});
        }
    }
    stats.retainedPoints = payload->inputIndices.size();
    if (stats.retainedPoints == 0) {
        return fail("no_valid_points");
    }

    const auto count = static_cast<int>(stats.retainedPoints);
    SurfaceFrameDescriptor descriptor;
    descriptor.frameId = input.sourceId;
    descriptor.extent.packedCount = count;
    descriptor.source.kind = SurfaceSourceKind::PackedSparse;
    descriptor.source.sourceFrame = payload->xyz.data();
    descriptor.source.burstId = input.burstId;
    descriptor.source.calibrationReference = input.calibrationReference;
    // SDK does not supply a timestamp or a raster/pinhole camera for these UVs.

    SurfaceStorage storage;
    const auto attach = [&storage, count](SurfaceAttributeKey key, SurfaceScalarType type,
                                         int channels, const void* data) {
        return storage.setTensor(SurfaceTensor::external(key, type,
            SurfaceTensorShape::packed(count, channels), data,
            FrameResidency::HostOnly)) == TrackingStatusCode::Ok;
    };
    if (!attach(SurfaceAttributeKey::Positions, SurfaceScalarType::Float32, 3, payload->xyz.data()) ||
        !attach(SurfaceAttributeKey::Uv, SurfaceScalarType::Float32, 2, payload->uv.data()) ||
        !attach(SurfaceAttributeKey::EventIds, SurfaceScalarType::UInt32, 1, payload->eventIds.data()) ||
        !attach(SurfaceAttributeKey::InputIndices, SurfaceScalarType::Int32, 1, payload->inputIndices.data()) ||
        (input.hasColors && !attach(SurfaceAttributeKey::Colors, SurfaceScalarType::UInt8, 3, payload->rgb.data()))) {
        return fail("tensor_attach_failed");
    }

    auto frame = makeOwnedSurfaceFrame(std::move(descriptor), std::move(payload), std::move(storage));
    if (!frame) {
        return fail("frame_handle_capture_failed");
    }
    return TrackingResult<BuiltSparseFrame>::success({std::move(frame.value), stats});
}

} // namespace aidite::slam::tracking_v3
