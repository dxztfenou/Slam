#pragma once

#include <cstdint>

namespace aidite::slam::tracking_v3 {

enum class TrackingStatusCode : int32_t {
    Ok = 0,
    ComputeFailed = -1,
    InvalidInput = -2,
    HostMemory = -3,
    DeviceMemory = -4,
    DeviceUnavailable = -5,
    Timeout = -6,
    Cancelled = -7,
    NotImplemented = -8,
    LegacyModuleFailed = -9,
};

inline bool isOk(TrackingStatusCode code) noexcept
{
    return code == TrackingStatusCode::Ok;
}

inline bool isFailure(TrackingStatusCode code) noexcept
{
    return static_cast<int32_t>(code) < 0;
}

inline const char* toString(TrackingStatusCode code) noexcept
{
    switch (code) {
    case TrackingStatusCode::Ok:
        return "Ok";
    case TrackingStatusCode::ComputeFailed:
        return "ComputeFailed";
    case TrackingStatusCode::InvalidInput:
        return "InvalidInput";
    case TrackingStatusCode::HostMemory:
        return "HostMemory";
    case TrackingStatusCode::DeviceMemory:
        return "DeviceMemory";
    case TrackingStatusCode::DeviceUnavailable:
        return "DeviceUnavailable";
    case TrackingStatusCode::Timeout:
        return "Timeout";
    case TrackingStatusCode::Cancelled:
        return "Cancelled";
    case TrackingStatusCode::NotImplemented:
        return "NotImplemented";
    case TrackingStatusCode::LegacyModuleFailed:
        return "LegacyModuleFailed";
    default:
        return "Unknown";
    }
}

} // namespace aidite::slam::tracking_v3
