#include "SlamInterface.h"
#include "Log.h"

#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>
#include <filesystem>
#include <fstream>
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

class ScopedTrackingV3MeshCache {
public:
    ScopedTrackingV3MeshCache()
        : path_(std::filesystem::temp_directory_path() /
              "SlamInterfacePublicApiContract.mesh-cache")
    {
        std::ofstream out(path_, std::ios::out | std::ios::trunc);
        assert(out.is_open());
        out << "AIDITE_TRACKING_V3_MESH_CACHE 1\n"
            << "pose\n"
            << "1 0 0 12.5\n"
            << "0 1 0 -3.25\n"
            << "0 0 1 7.75\n"
            << "0 0 0 1\n"
            << "counts 3 3 3 1\n"
            << "vertices\n"
            << "0 0 0\n"
            << "1 0 0\n"
            << "0 1 0\n"
            << "colors\n"
            << "1 0 0\n"
            << "0 1 0\n"
            << "0 0 1\n"
            << "normals\n"
            << "0 0 1\n"
            << "0 0 1\n"
            << "0 0 1\n"
            << "faces\n"
            << "0 1 2\n";
        assert(out.good());
    }

    ~ScopedTrackingV3MeshCache()
    {
        std::error_code ignored;
        std::filesystem::remove(path_, ignored);
    }

    ScopedTrackingV3MeshCache(const ScopedTrackingV3MeshCache&) = delete;
    ScopedTrackingV3MeshCache& operator=(const ScopedTrackingV3MeshCache&) = delete;

    const std::filesystem::path& path() const noexcept
    {
        return path_;
    }

private:
    std::filesystem::path path_;
};

} // namespace

int main()
{
    ScopedContractLog log;
    SlamInterface slam;
    assert(!slam.SetFramePointCloudCallback({}));
    assert(!slam.SetOptimizationVisualCallback({}));
    assert(slam.Init(trackingV3SlamInterfaceConfig(), false));
    assert(slam.SetFramePointCloudCallback([](const auto&) {}));
    assert(slam.SetOptimizationVisualCallback([](const auto&) {}));

    assert(slam.Start());
    assert(slam.Pause());
    assert(slam.IsPaused());
    assert(slam.Finish(3000));
    assert(slam.IsPaused());

    mastercontrol::MeshData meshData;
    assert(!slam.GetFusionData(meshData, true, true));
    assert(std::get<0>(meshData).empty());
    assert(std::get<1>(meshData).empty());
    assert(std::get<2>(meshData).empty());
    assert(std::get<3>(meshData).empty());

    mastercontrol::MeshData pointMapData;
    assert(slam.GetFusionData(pointMapData, false, true));
    assert(std::get<3>(pointMapData).empty());

    ScopedTrackingV3MeshCache meshCache;
    Eigen::Matrix4f resumePose = Eigen::Matrix4f::Identity();
    bool hasResumePose = false;
    assert(slam.LoadTsdfVolume(meshCache.path().string(), resumePose, hasResumePose));
    assert(hasResumePose);
    assert(resumePose(0, 3) == 12.5f);
    assert(resumePose(1, 3) == -3.25f);
    assert(resumePose(2, 3) == 7.75f);

    mastercontrol::MeshData loadedMeshData;
    assert(slam.GetFusionData(loadedMeshData, true, true));
    assert(std::get<0>(loadedMeshData).size() == 3);
    assert(std::get<1>(loadedMeshData).size() == 3);
    assert(std::get<2>(loadedMeshData).size() == 3);
    assert(std::get<3>(loadedMeshData).size() == 1);

    std::vector<Eigen::Vector3f> loadedPointMap;
    std::vector<Eigen::Vector3f> loadedPointMapNormals;
    std::vector<Eigen::Vector3f> loadedPointMapColors;
    slam.OutputPointClouds(loadedPointMap, loadedPointMapNormals, loadedPointMapColors);
    assert(loadedPointMap.empty());
    assert(loadedPointMapNormals.empty());
    assert(loadedPointMapColors.empty());

    const bool optimizationResult = slam.GlobalOptimization();
    assert(optimizationResult);

    assert(slam.Stop());
    return 0;
}
