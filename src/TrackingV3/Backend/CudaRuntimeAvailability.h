#pragma once

#include "TrackingV3/TrackingStatusCode.h"

#include <cstddef>
#include <string>

namespace aidite::slam::tracking_v3 {

struct CudaRuntimeAvailabilityResult {
    bool compiledWithCuda = false;
    bool available = false;
    int deviceCount = 0;
    int selectedDevice = -1;
    int computeCapabilityMajor = 0;
    int computeCapabilityMinor = 0;
    std::size_t totalMemoryBytes = 0;
    std::string deviceName{};
    std::string failureReason{};
    TrackingStatusCode status = TrackingStatusCode::DeviceUnavailable;
};

CudaRuntimeAvailabilityResult queryCudaRuntimeAvailability(int requestedDevice = 0) noexcept;

} // namespace aidite::slam::tracking_v3
