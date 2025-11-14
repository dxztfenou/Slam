#include "SlamInterface.h"

#include <filesystem>
#include <string>
#include <vector>
#include <iostream>
#include <fstream>
#include <sstream>
#include <opencv2/opencv.hpp>
#include "Log.h"
#ifdef _GTEST
#include <gtest/gtest.h>
#endif // _GTEST



using namespace mastercontrol;

// 从文件读取JSON配置字符串
std::string LoadJsonConfigFromFile(const std::string& jsonFilePath)
{
    std::ifstream file(jsonFilePath);
    if (!file.is_open()) {
     std::cerr << "Warning: Could not open config file: " << jsonFilePath << std::endl;
  return "";
    }

    std::stringstream buffer;
    buffer << file.rdbuf();
    return buffer.str();
}


#ifdef _GTEST
TEST(SlamSampleTest, BasicTest) {
    // 您的测试代码
    EXPECT_TRUE(true);
}
#endif // _GTEST



int main(int argc, char* argv[])
{
#ifdef _GTEST //如果定义了_GTEST宏，则执行测试
    // 初始化LOG组件
    std::filesystem::path log_dir = std::filesystem::current_path() / "log.log";
    aftercure::Log::Init(log_dir.string().c_str(), "", true);

    // 执行测试
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();

#else
    // 0.1 命令行参数: 帧目录 起始索引 帧数量 配置文件路径
    std::string path = "D:\\Data\\output251023\\";
    int startIdx = 0;
    int count = 5;
    std::string jsonConfigPath = "../SlamSample/algPara.json";
    if (argc >= 4) {
        path = argv[1];
        startIdx = std::stoi(argv[2]);
        count = std::stoi(argv[3]);
    }
    if (argc >= 5) {
        jsonConfigPath = argv[4];
    }

    // 0.2 读取JSON配置文件（如果存在）
    std::string jsonConfig;
    if (std::filesystem::exists(jsonConfigPath)) {
        jsonConfig = LoadJsonConfigFromFile(jsonConfigPath);
        if (!jsonConfig.empty()) {
            std::cout << "Loaded config from: " << jsonConfigPath << std::endl;
        }
    }
    else {
        std::cout << "Config file not found: " << jsonConfigPath << ", using default parameters." << std::endl;
    }

    // 0.3 初始化LOG组件
    std::filesystem::path log_dir = std::filesystem::current_path() / "log.log";
    aftercure::Log::Init(log_dir.string().c_str(), "", true);

    // 1. 创建并初始化接口（使用JSON数据流配置, bool值为true则打印参数方便定位）
    SlamInterface slam;
    if (!slam.Init(jsonConfig, true)) {
        std::cerr << "Failed to init SlamInterface." << std::endl;
        return -1;
    }
    // 可选1.1 设置相机内参矩阵（如果需要实时配置，而不是从默认json文件读取）
    cv::Mat cameraParamsQ = (cv::Mat_<double>(4, 4) << 1., 0., 0., -199.63, 0., 1., 0.,
        -259.62, 0., 0., 0., 3114.5987, 0.,
        0., -5.5676623064496326e-02, 2.8598656566419432e+01); // 来源于相机标定的4*4 Q矩阵
    slam.SetCameraMatrix(cameraParamsQ);

    // 2. 启动SLAM系统
    if (!slam.Start()) {
        std::cerr << "Failed to start SlamInterface." << std::endl;
        return -1;
    }

#ifdef _CONSOLE
    // 可选：注册简单的回调函数
    slam.SetTrackingStatusCallback([](bool tracking) {
        std::cout << "[DefaultCallback] Tracking: " << (tracking ? "ON" : "OFF") << std::endl;
        });
#endif // _CONSOLE

    // 3. 逐帧输入数据
    for (int i = startIdx; i < startIdx + count; ++i) {
        std::filesystem::path folder = std::filesystem::path(path) / std::to_string(i);
        std::filesystem::path fileDepth = folder / "0.exr";
        std::filesystem::path fileNorm = folder / "1.exr";
        std::filesystem::path fileColor = folder / "2.png";

        if (!std::filesystem::exists(fileDepth) || !std::filesystem::exists(fileNorm)) {
            std::cerr << "Skip frame " << i << ": missing files (" << fileDepth.string() << ", " << fileNorm.string() << ")" << std::endl;
            continue;
        }

        cv::Mat imgDepth = cv::imread(fileDepth.string(), cv::IMREAD_UNCHANGED);
        cv::Mat imgNorm = cv::imread(fileNorm.string(), cv::IMREAD_UNCHANGED);
        cv::Mat imgColor = cv::imread(fileColor.string(), cv::IMREAD_UNCHANGED);

        if (imgDepth.empty() || imgNorm.empty()) {
            std::cerr << "Skip frame " << i << ": failed to read EXR images." << std::endl;
            continue;
        }

        // 如果设备是否输出有彩色图像，可在此加载，但Slam算法并不依赖色彩信息。可以传递空的Mat。
        //cv::Mat imgColor; 

        // 序列中的ID从0开始
        int id = i - startIdx;
        slam.InputFrameMat(imgDepth, imgColor, imgNorm, id);

        std::cout << "Fed frame id=" << id << std::endl;
    }

    // 4. 停止SLAM系统（可选暂停）
    slam.Stop();

    // 5. 获取输出

#ifdef _CONSOLE
    // 如果是控制台程序，等待用户回车后退出，便于查看输出
    std::cout << "Press Enter to exit..." << std::endl;
    std::cin.get();
#endif // _CONSOLE
#endif // _GTEST
	

    return 0;
}


