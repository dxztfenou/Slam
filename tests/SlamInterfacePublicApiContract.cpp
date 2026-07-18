#include "SlamInterface.h"
#include "Log.h"

#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>
#include <filesystem>
#include <string>

namespace {

std::string trackingV3SlamInterfaceConfig()
{
    return R"({"trackingV3":{"slamInterfaceBackend":"v3"}})";
}

class ScopedContractLog {
public:
    ScopedContractLog()
    {
        logPath_ = std::filesystem::temp_directory_path() /
            "SlamInterfacePublicApiContract.log";
        aftercure::Log::Init(logPath_.string().c_str(),
                             "SlamInterfacePublicApiContract",
                             false);
    }

    ~ScopedContractLog()
    {
        if (auto* logger = aftercure::Log::GetLog()) {
            logger->flush();
        }
        aftercure::Log::DeleteLog();
        std::error_code ignored;
        std::filesystem::remove(logPath_, ignored);
    }

    ScopedContractLog(const ScopedContractLog&) = delete;
    ScopedContractLog& operator=(const ScopedContractLog&) = delete;

private:
    std::filesystem::path logPath_;
};

} // namespace

int main()
{
    ScopedContractLog log;
    SlamInterface slam;
    assert(slam.Init(trackingV3SlamInterfaceConfig(), false));

    const bool optimizationResult = slam.GlobalOptimization();
    assert(!optimizationResult);

    assert(slam.Stop());
    return 0;
}
