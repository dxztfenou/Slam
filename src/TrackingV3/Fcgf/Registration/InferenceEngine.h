#pragma once
#include <aidite_fcgf/inference.h>
#include <cstdint>
#include <cuda_runtime_api.h>
#include <filesystem>
#include <memory>
#include <string>
namespace aidite::fcgf
{
using DeviceInferenceBindings = AiditeFcgfInferenceBindings;
// Adapter keeps TensorRT types and ownership inside the inference DLL.
class InferenceEngine final
{
  public:
    static std::unique_ptr<InferenceEngine> load(const std::filesystem::path &path, std::string &error)
    {
        auto result = std::unique_ptr<InferenceEngine>(new InferenceEngine);
        char message[1024]{};
        if (!aidite_fcgf_inference_create(path.string().c_str(), &result->handle_, &result->profile_, message,
                                          sizeof(message)))
        {
            error = message;
            return nullptr;
        }
        return result;
    }
    ~InferenceEngine()
    {
        aidite_fcgf_inference_destroy(handle_);
    }
    bool enqueue(const DeviceInferenceBindings &bindings, cudaStream_t stream, std::string &error) noexcept
    {
        char message[1024]{};
        bool ok = aidite_fcgf_inference_enqueue(handle_, &bindings, stream, message, sizeof(message)) != 0;
        if (!ok)
            error = message;
        return ok;
    }
    int64_t minPointCount() const
    {
        return profile_.min_point_count;
    }
    int64_t maxPointCount() const
    {
        return profile_.max_point_count;
    }
    int32_t descriptorChannels() const
    {
        return profile_.descriptor_channels;
    }

  private:
    AiditeFcgfInferenceHandle handle_{};
    AiditeFcgfInferenceProfile profile_{};
};
} // namespace aidite::fcgf
