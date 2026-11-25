#pragma once

#include <filesystem>
#include <optional>

namespace tracking_v3_revisit {

// Reads the SHA-pinned P1 archive and optionally verifies sealed camera-local
// proposals. Does not rerun tracking, call the scheduler, or emit graph factors.
int Run(const std::filesystem::path& frozenManifest,
        const std::filesystem::path& outputReport,
        const std::optional<std::filesystem::path>& proposalManifest = std::nullopt);

} // namespace tracking_v3_revisit
