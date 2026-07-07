#pragma once

#include "TrackingV3/TrackingStatusCode.h"

#include <string>
#include <utility>

namespace aidite::slam::tracking_v3 {

struct TrackingError {
    TrackingStatusCode code = TrackingStatusCode::Ok;
    std::string module;
    std::string reason;
    int legacyCode = 0;

    explicit operator bool() const noexcept
    {
        return isFailure(code);
    }
};

inline TrackingError makeTrackingError(TrackingStatusCode code,
                                       std::string module,
                                       std::string reason,
                                       int legacyCode = 0)
{
    TrackingError error;
    error.code = code;
    error.module = std::move(module);
    error.reason = std::move(reason);
    error.legacyCode = legacyCode;
    return error;
}

template <class T>
struct TrackingResult {
    TrackingStatusCode code = TrackingStatusCode::Ok;
    T value{};
    TrackingError error{};

    static TrackingResult success(T resultValue)
    {
        TrackingResult result{TrackingStatusCode::Ok,
                              std::move(resultValue),
                              TrackingError{}};
        result.code = TrackingStatusCode::Ok;
        return result;
    }

    static TrackingResult failure(TrackingStatusCode failureCode,
                                  std::string module = {},
                                  std::string reason = {},
                                  int legacyCode = 0)
    {
        TrackingResult result;
        result.code = failureCode;
        result.error = makeTrackingError(failureCode, std::move(module), std::move(reason), legacyCode);
        return result;
    }

    explicit operator bool() const noexcept
    {
        return isOk(code);
    }
};

} // namespace aidite::slam::tracking_v3
