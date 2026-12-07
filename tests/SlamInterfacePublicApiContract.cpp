#include "SlamInterface.h"
#include "Log.h"

#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>
#include <chrono>
#include <condition_variable>
#include <filesystem>
#include <fstream>
#include <mutex>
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

void checkPointCallbackSurvivesClear()
{
    std::mutex mutex;
    std::condition_variable ready;
    std::uint64_t epoch = 0;
    SlamInterface slam;
    assert(slam.Init(trackingV3SlamInterfaceConfig(), false));
    assert(slam.SetFramePointCloudCallback([&](const auto& event) {
        const auto lock = std::lock_guard(mutex);
        assert(event.globalVersion == 0U);
        assert(event.commitOrdinal == 1U && event.frameId == 1);
        assert(!event.pointsCam.empty());
        assert(event.sessionEpoch > epoch);
        epoch = event.sessionEpoch;
        ready.notify_one();
    }));
    cv::Mat points(128, 128, CV_32FC3);
    cv::Mat normals(128, 128, CV_32FC3, cv::Scalar(0, 0, -1));
    cv::Mat colors(128, 128, CV_8UC3, cv::Scalar(160, 190, 210));
    for (int y = 0; y < points.rows; ++y) {
        for (int x = 0; x < points.cols; ++x) {
            points.at<cv::Vec3f>(y,x) = {x * 0.12f, y * 0.12f, 105.0f};
        }
    }
    for (int scan = 0; scan < 2; ++scan) {
        if (scan) assert(slam.ClearTsdfVolume());
        const auto previous = epoch;
        assert(slam.Start());
        assert(slam.InputFrameMat(points, colors, normals, 1));
        std::unique_lock<std::mutex> lock(mutex);
        assert(ready.wait_for(lock, std::chrono::seconds(4), [&] { return epoch > previous; }));
    }
    assert(slam.Stop());
}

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
    checkPointCallbackSurvivesClear();
    return 0;
}
