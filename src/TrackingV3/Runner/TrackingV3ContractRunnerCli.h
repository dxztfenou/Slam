#pragma once

#include <iosfwd>

namespace aidite::slam::tracking_v3 {

int runTrackingV3ContractRunnerCli(int argc, const char* const* argv, std::ostream& out, std::ostream& err);

} // namespace aidite::slam::tracking_v3
