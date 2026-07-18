#include "TrackingV3/Backend/CudaRuntimeAvailability.h"

#ifdef AIDITE_SLAM_TRACKING_V3_WITH_CUDA
#include <cuda_runtime.h>
#endif

#include <sstream>

namespace aidite::slam::tracking_v3 {

CudaRuntimeAvailabilityResult queryCudaRuntimeAvailability(int requestedDevice) noexcept
{
    CudaRuntimeAvailabilityResult result;

#ifdef AIDITE_SLAM_TRACKING_V3_WITH_CUDA
    result.compiledWithCuda = true;

    int deviceCount = 0;
    const cudaError_t countStatus = cudaGetDeviceCount(&deviceCount);
    if (countStatus != cudaSuccess || deviceCount <= 0) {
        result.deviceCount = deviceCount;
        result.status = TrackingStatusCode::DeviceUnavailable;
        result.failureReason = cudaGetErrorString(countStatus);
        return result;
    }

    const int selectedDevice =
        requestedDevice >= 0 && requestedDevice < deviceCount ? requestedDevice : 0;
    cudaDeviceProp props{};
    const cudaError_t propsStatus = cudaGetDeviceProperties(&props, selectedDevice);
    if (propsStatus != cudaSuccess) {
        result.deviceCount = deviceCount;
        result.selectedDevice = selectedDevice;
        result.status = TrackingStatusCode::DeviceUnavailable;
        result.failureReason = cudaGetErrorString(propsStatus);
        return result;
    }

    result.available = true;
    result.deviceCount = deviceCount;
    result.selectedDevice = selectedDevice;
    result.computeCapabilityMajor = props.major;
    result.computeCapabilityMinor = props.minor;
    result.totalMemoryBytes = static_cast<std::size_t>(props.totalGlobalMem);
    result.deviceName = props.name;
    result.status = TrackingStatusCode::Ok;
    return result;
#else
    (void)requestedDevice;
    result.compiledWithCuda = false;
    result.status = TrackingStatusCode::DeviceUnavailable;
    result.failureReason = "Tracking V3 was built without CUDA support";
    return result;
#endif
}

} // namespace aidite::slam::tracking_v3
