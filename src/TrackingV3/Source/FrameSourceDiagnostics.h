#pragma once

#include "TrackingV3/Surface/SurfaceTypes.h"

#include <array>
#include <cstddef>

namespace aidite::slam::tracking_v3 {

enum class FrameSourceDiagnosticField : uint8_t {
    Frames,
    Exhausted,
    Failures,
    Synthetic,
    SurfaceTensor,
    LegacyPoint,
    LegacyRange,
    Unknown,
};

struct FrameSourceDiagnosticValue {
    FrameSourceDiagnosticField field = FrameSourceDiagnosticField::Frames;
    const char* name = "";
    std::size_t value = 0;
};

struct FrameSourceDiagnostics {
    std::size_t frameCount = 0;
    std::size_t exhaustedCount = 0;
    std::size_t failureCount = 0;
    std::size_t syntheticCount = 0;
    std::size_t surfaceTensorCount = 0;
    std::size_t legacyPointCount = 0;
    std::size_t legacyRangeCount = 0;
    std::size_t unknownCount = 0;

    void recordFrame(SurfaceSourceKind kind) noexcept
    {
        ++frameCount;
        switch (kind) {
        case SurfaceSourceKind::Synthetic:
            ++syntheticCount;
            break;
        case SurfaceSourceKind::SurfaceTensor:
            ++surfaceTensorCount;
            break;
        case SurfaceSourceKind::LegacyPointImage:
            ++legacyPointCount;
            break;
        case SurfaceSourceKind::LegacyRangeImage:
            ++legacyRangeCount;
            break;
        case SurfaceSourceKind::Unknown:
        default:
            ++unknownCount;
            break;
        }
    }

    void recordExhausted() noexcept
    {
        ++exhaustedCount;
    }

    void recordFailure() noexcept
    {
        ++failureCount;
    }

    std::size_t countFor(SurfaceSourceKind kind) const noexcept
    {
        switch (kind) {
        case SurfaceSourceKind::Synthetic:
            return syntheticCount;
        case SurfaceSourceKind::SurfaceTensor:
            return surfaceTensorCount;
        case SurfaceSourceKind::LegacyPointImage:
            return legacyPointCount;
        case SurfaceSourceKind::LegacyRangeImage:
            return legacyRangeCount;
        case SurfaceSourceKind::Unknown:
        default:
            return unknownCount;
        }
    }
};

inline const char* frameSourceDiagnosticFieldName(FrameSourceDiagnosticField field) noexcept
{
    switch (field) {
    case FrameSourceDiagnosticField::Frames:
        return "sourceFrames";
    case FrameSourceDiagnosticField::Exhausted:
        return "sourceExhausted";
    case FrameSourceDiagnosticField::Failures:
        return "sourceFailures";
    case FrameSourceDiagnosticField::Synthetic:
        return "sourceSynthetic";
    case FrameSourceDiagnosticField::SurfaceTensor:
        return "sourceSurfaceTensor";
    case FrameSourceDiagnosticField::LegacyPoint:
        return "sourceLegacyPoint";
    case FrameSourceDiagnosticField::LegacyRange:
        return "sourceLegacyRange";
    case FrameSourceDiagnosticField::Unknown:
    default:
        return "sourceUnknown";
    }
}

inline std::size_t frameSourceDiagnosticValue(const FrameSourceDiagnostics& diagnostics,
                                              FrameSourceDiagnosticField field) noexcept
{
    switch (field) {
    case FrameSourceDiagnosticField::Frames:
        return diagnostics.frameCount;
    case FrameSourceDiagnosticField::Exhausted:
        return diagnostics.exhaustedCount;
    case FrameSourceDiagnosticField::Failures:
        return diagnostics.failureCount;
    case FrameSourceDiagnosticField::Synthetic:
        return diagnostics.syntheticCount;
    case FrameSourceDiagnosticField::SurfaceTensor:
        return diagnostics.surfaceTensorCount;
    case FrameSourceDiagnosticField::LegacyPoint:
        return diagnostics.legacyPointCount;
    case FrameSourceDiagnosticField::LegacyRange:
        return diagnostics.legacyRangeCount;
    case FrameSourceDiagnosticField::Unknown:
    default:
        return diagnostics.unknownCount;
    }
}

inline std::array<FrameSourceDiagnosticValue, 8> frameSourceDiagnosticValues(
    const FrameSourceDiagnostics& diagnostics) noexcept
{
    return {{{FrameSourceDiagnosticField::Frames,
              frameSourceDiagnosticFieldName(FrameSourceDiagnosticField::Frames),
              frameSourceDiagnosticValue(diagnostics, FrameSourceDiagnosticField::Frames)},
             {FrameSourceDiagnosticField::Exhausted,
              frameSourceDiagnosticFieldName(FrameSourceDiagnosticField::Exhausted),
              frameSourceDiagnosticValue(diagnostics, FrameSourceDiagnosticField::Exhausted)},
             {FrameSourceDiagnosticField::Failures,
              frameSourceDiagnosticFieldName(FrameSourceDiagnosticField::Failures),
              frameSourceDiagnosticValue(diagnostics, FrameSourceDiagnosticField::Failures)},
             {FrameSourceDiagnosticField::Synthetic,
              frameSourceDiagnosticFieldName(FrameSourceDiagnosticField::Synthetic),
              frameSourceDiagnosticValue(diagnostics, FrameSourceDiagnosticField::Synthetic)},
             {FrameSourceDiagnosticField::SurfaceTensor,
              frameSourceDiagnosticFieldName(FrameSourceDiagnosticField::SurfaceTensor),
              frameSourceDiagnosticValue(diagnostics, FrameSourceDiagnosticField::SurfaceTensor)},
             {FrameSourceDiagnosticField::LegacyPoint,
              frameSourceDiagnosticFieldName(FrameSourceDiagnosticField::LegacyPoint),
              frameSourceDiagnosticValue(diagnostics, FrameSourceDiagnosticField::LegacyPoint)},
             {FrameSourceDiagnosticField::LegacyRange,
              frameSourceDiagnosticFieldName(FrameSourceDiagnosticField::LegacyRange),
              frameSourceDiagnosticValue(diagnostics, FrameSourceDiagnosticField::LegacyRange)},
             {FrameSourceDiagnosticField::Unknown,
              frameSourceDiagnosticFieldName(FrameSourceDiagnosticField::Unknown),
              frameSourceDiagnosticValue(diagnostics, FrameSourceDiagnosticField::Unknown)}}};
}

} // namespace aidite::slam::tracking_v3
