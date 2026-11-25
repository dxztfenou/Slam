#pragma once

#include <filesystem>
#include <string_view>

namespace tracking_v3_sparse {

int RunReplay(const std::filesystem::path& manifestPath,
              const std::filesystem::path& configPath,
              const std::filesystem::path& reportPath,
              const std::filesystem::path& oneShotPriorPath = {},
              std::string_view traceSourceIds = {},
              const std::filesystem::path& recoveryProbePath = {},
              const std::filesystem::path& selectionReplayPath = {});

} // namespace tracking_v3_sparse
