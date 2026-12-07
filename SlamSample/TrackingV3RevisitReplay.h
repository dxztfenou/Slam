#pragma once

#include <filesystem>
#include <optional>

namespace tracking_v3_revisit {

// Reads the SHA-pinned P1 archive and optionally verifies sealed camera-local
// proposals or runs fit-only FCGF recall. Does not rerun tracking or call the scheduler.
int Run(const std::filesystem::path& frozenManifest,
        const std::filesystem::path& outputReport,
        const std::optional<std::filesystem::path>& proposalManifest = std::nullopt,
        bool useFcgf = false,
        const std::optional<std::filesystem::path>& algorithmConfig = std::nullopt);

} // namespace tracking_v3_revisit
