#pragma once

#include "TrackingV3/TrackingTypes.h"

#include <cstddef>
#include <cstdint>
#include <string>

namespace aidite::slam::tracking_v3 {

enum class SurfaceAttributeKey : uint8_t {
    Positions,
    Normals,
    Colors,
    Confidence,
    Labels,
    Validity,
    Uv,
    EventIds,
    InputIndices,
};

enum class SurfaceScalarType : uint8_t {
    Unknown,
    UInt8,
    Int32,
    Float32,
    Float64,
    UInt32,
};

enum class SurfaceSourceKind : uint8_t {
    Unknown,
    Synthetic,
    SurfaceTensor,
    LegacyPointImage,
    LegacyRangeImage,
    PackedSparse,
};

struct SurfaceExtent {
    int width = 0;
    int height = 0;
    int packedCount = 0;

    bool ordered() const noexcept
    {
        return width > 0 && height > 0;
    }
};

struct SurfaceCameraModel {
    double fx = 0.0;
    double fy = 0.0;
    double cx = 0.0;
    double cy = 0.0;
    bool valid = false;
};

struct SurfaceFrameQualityHint {
    bool valid = false;
    std::size_t totalPointCount = 0;
    std::size_t validPointCount = 0;
    std::size_t validNormalCount = 0;
};

struct SurfaceSource {
    SurfaceSourceKind kind = SurfaceSourceKind::Unknown;
    const void* sourceFrame = nullptr;
    const void* legacyFrame = nullptr;
    const void* legacyPointImageFrame = nullptr;
    const void* ownerToken = nullptr;
    uint64_t burstId = 0;
    std::string calibrationReference;
};

struct SurfaceFrameDescriptor {
    int frameId = -1;
    int64_t timestampNs = 0;
    SurfaceExtent extent{};
    SurfaceCameraModel camera{};
    FrameResidency residency = FrameResidency::HostOnly;
    SurfaceSource source{};
    SurfaceFrameQualityHint qualityHint{};
};

constexpr std::size_t surfaceScalarTypeSize(SurfaceScalarType type) noexcept
{
    switch (type) {
    case SurfaceScalarType::UInt8:
        return 1;
    case SurfaceScalarType::Int32:
    case SurfaceScalarType::UInt32:
    case SurfaceScalarType::Float32:
        return 4;
    case SurfaceScalarType::Float64:
        return 8;
    case SurfaceScalarType::Unknown:
    default:
        return 0;
    }
}

inline bool isDeviceResidency(FrameResidency residency) noexcept
{
    return residency == FrameResidency::DeviceAvailable ||
           residency == FrameResidency::DevicePreferred ||
           residency == FrameResidency::DeviceRequired;
}

} // namespace aidite::slam::tracking_v3
