#pragma once

#include "aidite_fcgf/api.h"

#include <cstdint>
#include <istream>
#include <ostream>
#include <stdexcept>

namespace aidite::fcgf::persistence
{
struct CacheFormat
{
    std::uint64_t signature;
    std::int64_t vladDimension;
};

CacheFormat cacheFormat(AiditeFcgfHandle handle);
void writeFeatureCache(AiditeFcgfHandle handle, AiditeFcgfFeatureCache cache, std::ostream& output);
AiditeFcgfFeatureCache readFeatureCache(AiditeFcgfHandle handle, std::istream& input,
                                      std::streampos end, bool restore);

template <typename T>
void write(std::ostream& output, const T* values, std::size_t count = 1)
{
    if (count && !output.write(reinterpret_cast<const char*>(values),
                               static_cast<std::streamsize>(sizeof(T) * count)))
        throw std::runtime_error("cannot write FCGF cache");
}

template <typename T>
void read(std::istream& input, T* values, std::size_t count = 1)
{
    if (count && !input.read(reinterpret_cast<char*>(values),
                             static_cast<std::streamsize>(sizeof(T) * count)))
        throw std::runtime_error("truncated FCGF cache");
}

inline std::uint64_t remaining(std::istream& input, std::streampos end)
{
    const auto position = input.tellg();
    if (position == std::streampos(-1) || position > end)
        throw std::runtime_error("invalid FCGF cache position");
    return static_cast<std::uint64_t>(end - position);
}
} // namespace aidite::fcgf::persistence
