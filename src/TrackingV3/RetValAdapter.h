#pragma once

#include "TrackingV3/TrackingResult.h"
#include "Utils/RetVal.h"

namespace aidite::slam::tracking_v3 {

inline TrackingStatusCode mapRetValToTrackingStatus(RetVal ret) noexcept
{
    switch (ret) {
    case RetVal_OK:
    case RetVal_FINISHED:
        return TrackingStatusCode::Ok;
    case RetVal_ILLEGAL_INPUT:
        return TrackingStatusCode::InvalidInput;
    case RetVal_RUNNING_ERROR:
        return TrackingStatusCode::ComputeFailed;
    case RetVal_FATAL_ERROR:
        return TrackingStatusCode::LegacyModuleFailed;
    case RetVal_CANCELLED:
        return TrackingStatusCode::Cancelled;
    case RetVal_NOT_ENOUGH_MEMORY:
        return TrackingStatusCode::HostMemory;
    case RetVal_MULTIPLY_REGIONS:
        return TrackingStatusCode::LegacyModuleFailed;
    default:
        return TrackingStatusCode::LegacyModuleFailed;
    }
}

inline TrackingStatusCode mapLegacyIntToTrackingStatus(int legacyCode) noexcept
{
    switch (legacyCode) {
    case 0:
        return TrackingStatusCode::Ok;
    case -1:
        return TrackingStatusCode::ComputeFailed;
    case -2:
        return TrackingStatusCode::InvalidInput;
    case -3:
        return TrackingStatusCode::HostMemory;
    case -4:
        return TrackingStatusCode::DeviceMemory;
    case -5:
        return TrackingStatusCode::DeviceUnavailable;
    case -6:
        return TrackingStatusCode::Timeout;
    case -7:
        return TrackingStatusCode::Cancelled;
    case -8:
        return TrackingStatusCode::NotImplemented;
    case -9:
        return TrackingStatusCode::LegacyModuleFailed;
    default:
        return TrackingStatusCode::LegacyModuleFailed;
    }
}

inline TrackingError makeRetValTrackingError(RetVal ret, std::string module, std::string reason = {})
{
    const TrackingStatusCode code = mapRetValToTrackingStatus(ret);
    return makeTrackingError(code, std::move(module), std::move(reason), static_cast<int>(ret));
}

inline TrackingError makeLegacyIntTrackingError(int legacyCode, std::string module, std::string reason = {})
{
    const TrackingStatusCode code = mapLegacyIntToTrackingStatus(legacyCode);
    return makeTrackingError(code, std::move(module), std::move(reason), legacyCode);
}

} // namespace aidite::slam::tracking_v3
