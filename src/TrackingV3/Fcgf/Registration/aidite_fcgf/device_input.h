#pragma once
#include "api.h"

// Borrowed Stage A geometry. valid_indices preserves the host filter's pixel
// order. Owner must outlive registration and may reuse buffers only afterwards.
// ready_event is a cudaEvent_t recorded after uploading both frames.
typedef struct AiditeFcgfDevicePointCloud
{
    const float *xyz;
    const int32_t *valid_indices;
    int64_t point_count;
    void *ready_event;
} AiditeFcgfDevicePointCloud;

#ifdef __cplusplus
extern "C" {
#endif
AiditeFcgfStatus aidite_fcgf_register_device_pair_cached_reference(
    AiditeFcgfHandle handle, const AiditeFcgfDevicePointCloud *current, const AiditeFcgfDevicePointCloud *reference,
    AiditeFcgfFeatureCache *reference_cache, AiditeFcgfPose *pose, char *error_message, size_t error_message_capacity);

#ifdef __cplusplus
}
#endif
