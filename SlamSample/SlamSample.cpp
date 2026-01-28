#include "SlamInterface.h"

#include <filesystem>
#include <string>
#include <vector>
#include <iostream>
#include <fstream>
#include <sstream>
#include <chrono>
#include <ctime>
#include <algorithm>
#include <thread>
#include <opencv2/opencv.hpp>
#include "Log.h"

#ifdef _GTEST
#include <gtest/gtest.h>
#endif // _GTEST

using namespace mastercontrol;

// 日志等级枚举
enum class LogLevel {
	Trace,   ///< 最详细的日志级别
	Debug,   ///< 调试信息
	Info,    ///< 常规信息（默认）
	Warning, ///< 警告信息
	Error,   ///< 错误信息
	Critical ///< 严重错误
};

/// @brief 初始化日志系统，包含文件轮转功能
/// @param logLevel 日志级别，默认为 Info
/// @param maxLogFiles 保留的最大日志文件数，也是最大天数，默认为 10
/// @return 成功返回 true，失败返回 false
bool InitializeLog(LogLevel logLevel = LogLevel::Info, size_t maxLogFiles = 10)
{
	try {
		// 获取当前日期作为日志文件名
		auto now = std::chrono::system_clock::now();
		auto time = std::chrono::system_clock::to_time_t(now);
		struct tm timeinfo;
		localtime_s(&timeinfo, &time);

		// 格式化日期字符串: log_YYYY-MM-DD_HH-MM-SS.log
		char dateBuffer[64];
		strftime(dateBuffer, sizeof(dateBuffer), "log_%Y-%m-%d_%H-%M-%S.log", &timeinfo);

		// 获取当前工作目录
		std::filesystem::path log_dir = std::filesystem::current_path() / dateBuffer;

		// 日志文件轮转逻辑：检查并删除超过指定数量的最老文件
		{
			std::filesystem::path current_dir = std::filesystem::current_path();
			std::vector<std::filesystem::path> log_files;

			// 收集所有 log_*.log 格式的文件
			try {
				for (const auto& entry : std::filesystem::directory_iterator(current_dir)) {
					if (entry.is_regular_file()) {
						std::string filename = entry.path().filename().string();
						// 匹配 log_YYYY-MM-DD.log 的格式
						if (filename.find("log_") == 0 && filename.find(".log") != std::string::npos) {
							log_files.push_back(entry.path());
						}
					}
				}
			}
			catch (const std::exception& e) {
				std::cerr << "Warning: Failed to enumerate log files: " << e.what() << std::endl;
			}

			// 如果日志文件超过指定数量，删除最老的文件
			if (log_files.size() > maxLogFiles) {
				// 按文件修改时间排序
				std::sort(log_files.begin(), log_files.end(),
					[](const std::filesystem::path& a, const std::filesystem::path& b) {
						return std::filesystem::last_write_time(a) < std::filesystem::last_write_time(b);
					});

				// 删除最老的文件，保留最新的 maxLogFiles 个
				size_t files_to_delete = log_files.size() - maxLogFiles;
				for (size_t i = 0; i < files_to_delete; ++i) {
					try {
						std::filesystem::remove(log_files[i]);
						std::cout << "Deleted old log file: " << log_files[i].filename().string() << std::endl;
					}
					catch (const std::exception& e) {
						std::cerr << "Warning: Failed to delete log file " << log_files[i].filename().string()
							<< ": " << e.what() << std::endl;
					}
				}
			}
		}

		// 初始化 Log 组件
		aftercure::Log::Init(log_dir.string().c_str(), "", true);

		// 设置日志级别
		spdlog::logger* logger = aftercure::Log::GetLog();
		if (logger) {
			switch (logLevel) {
			case LogLevel::Trace:
				logger->set_level(spdlog::level::trace);
				LogInfo("Log level set to: TRACE");
				break;
			case LogLevel::Debug:
				logger->set_level(spdlog::level::debug);
				LogInfo("Log level set to: DEBUG");
				break;
			case LogLevel::Info:
				logger->set_level(spdlog::level::info);
				LogInfo("Log level set to: INFO");
				break;
			case LogLevel::Warning:
				logger->set_level(spdlog::level::warn);
				LogInfo("Log level set to: WARNING");
				break;
			case LogLevel::Error:
				logger->set_level(spdlog::level::err);
				LogInfo("Log level set to: ERROR");
				break;
			case LogLevel::Critical:
				logger->set_level(spdlog::level::critical);
				LogInfo("Log level set to: CRITICAL");
				break;
			default:
				logger->set_level(spdlog::level::info);
				break;
			}
		}

		LogInfo("Log initialized at: {}", log_dir.string());
		return true;
	}
	catch (const std::exception& e) {
		std::cerr << "Error: Failed to initialize log: " << e.what() << std::endl;
		return false;
	}
}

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
// Helper frame feeder
void FeedFrames(SlamInterface& slam, int startIdx, int count, std::function<void(int)> periodicAction = nullptr) {
	std::string path = "D:\\code\\slam_frame\\build\\output\\Upper\\";
	for (int i = startIdx; i < startIdx + count; ++i) {
		std::filesystem::path folder = std::filesystem::path(path) / std::to_string(i);
		std::filesystem::path fileDepth = folder / "0.exr";
		std::filesystem::path fileNorm = folder / "1.exr";
		std::filesystem::path fileColor = folder / "2.png";
		std::filesystem::path fileMask = folder / "3.png"; 

		if (!std::filesystem::exists(fileDepth) || !std::filesystem::exists(fileNorm)) {
			LogInfo("Skip frame {}: missing files", i);
			continue;
		}

		cv::Mat imgDepth = cv::imread(fileDepth.string(), cv::IMREAD_UNCHANGED);
		cv::Mat imgNorm = cv::imread(fileNorm.string(), cv::IMREAD_UNCHANGED);
		cv::Mat imgColor = cv::imread(fileColor.string(), cv::IMREAD_UNCHANGED);
		cv::Mat imgMask;
		if (std::filesystem::exists(fileMask)) {
			imgMask = cv::imread(fileMask.string(), cv::IMREAD_UNCHANGED);
		}

		if (imgDepth.empty() || imgNorm.empty()) {
			continue;
		}

		int id = i - startIdx;
		slam.InputFrameMat(imgDepth, imgColor, imgNorm, imgMask, id);

		if (id % 10 == 0) {
			LogInfo("Fed frame id={}", id);
		}
		else {
			LogDebug("Fed frame id={}", id);
		}

		if (periodicAction) periodicAction(id);
	}
}

class SlamTest : public ::testing::Test {
protected:
	SlamInterface slam;
	const int totalFrames = 500;

	void SetUp() override {
		// Init logic similar to main
		std::string jsonConfigPath = "D:\\code\\slam_frame\\build\\algPara.json";
		std::string jsonConfig = LoadJsonConfigFromFile(jsonConfigPath);
		ASSERT_TRUE(slam.Init(jsonConfig, true));

		cv::Mat cameraParamsQ = (cv::Mat_<double>(4, 4) <<
			1., 0., 0., -1.8486478805541992e+02, 0., 1., 0.,
			-2.1491562461853027e+02, 0., 0., 0., 2.9533773364010653e+03, 0.,
			0., -5.4867004763840349e-02, 3.0748767847560458e+01);
		slam.SetCameraMatrix(cameraParamsQ);

		ASSERT_TRUE(slam.Start());
	}

	void TearDown() override {
		// slam.Stop() is called in tests usually
	}
};

// 1. Stop Immediately
TEST_F(SlamTest, Stop_001) {
	LogInfo("=== TEST: StopImmediately ===");
	FeedFrames(slam, 0, totalFrames);
	slam.Stop();
	LogInfo("=== TEST END: StopImmediately ===");
}

// 2. Finish with Short Timeout (1s)
TEST_F(SlamTest, Stop_002) {
	LogInfo("=== TEST: FinishShortTimeout ===");
	FeedFrames(slam, 0, totalFrames);
	slam.Finish(1000); // 1s
	slam.Stop();
	LogInfo("=== TEST END: FinishShortTimeout ===");
}

// 3. Finish with Long Timeout (180s)
TEST_F(SlamTest, Stop_003) {
	LogInfo("=== TEST: FinishLongTimeout ===");
	FeedFrames(slam, 0, totalFrames);
	slam.Finish(180000); // 180s
	slam.Stop();
	LogInfo("=== TEST END: FinishLongTimeout ===");
}

// 4. Pause and Resume(ZhouDev1210,注意，当前优先级不高，很多逻辑还没弄明白，极大概率卡死)
TEST_F(SlamTest, Stop_Death004) {
	LogInfo("=== TEST: PauseAndResume ===");
	// Input 400 frames
	FeedFrames(slam, 0, 400);

	LogInfo("Pausing for 20s...");
	slam.Pause();
	std::this_thread::sleep_for(std::chrono::seconds(20));

	LogInfo("Resuming...");
	slam.Start(); // Resume

	// Input remaining 280 frames
	FeedFrames(slam, 400, 280);

	slam.Finish(30000); // Wait a bit
	slam.Stop();
	LogInfo("=== TEST END: PauseAndResume ===");
}
#endif // _GTEST

/**
 * @brief 全局优化结果回调函数，将优化后的点云保存为PLY格式的Mesh文件
 * @param points 顶点坐标集合
 * @param normals 顶点法向量集合
 */
void SaveGlobalOptimizationMeshCallback(std::vector<Eigen::Vector3f>& points, std::vector<Eigen::Vector3f>& normals)
{
	LogInfo("[GlobalOptCallback] Received {} points, {} normals", points.size(), normals.size());
	if (points.size() == 0) {
		LogWarn("[GlobalOptCallback] Empty point cloud received!");
		return;
	}

	// 保存为 PLY 格式
	std::string outputPath = "D:\\code\\slam_frame\\build\\global_opt_result.ply";
	std::ofstream ply(outputPath);
	if (!ply.is_open()) {
		LogError("[GlobalOptCallback] Failed to open output file: {}", outputPath);
		return;
	}

	size_t numPoints = points.size();
	ply << "ply\n";
	ply << "format ascii 1.0\n";
	ply << "element vertex " << numPoints << "\n";
	ply << "property float x\n";
	ply << "property float y\n";
	ply << "property float z\n";
	if (normals.size() == points.size()) {
		ply << "property float nx\n";
		ply << "property float ny\n";
		ply << "property float nz\n";
	}
	ply << "end_header\n";

	for (size_t i = 0; i < numPoints; ++i) {
		ply << points[i].x() << " " << points[i].y() << " " << points[i].z();
		if (normals.size() == points.size()) {
			ply << " " << normals[i].x() << " " << normals[i].y() << " " << normals[i].z();
		}
		ply << "\n";
	}

	ply.close();
	LogInfo("[GlobalOptCallback] Saved point cloud to: {}", outputPath);
}

bool ExportPlyFile(const MeshData& mesh, std::string fileName)
{
	const auto& vertices = std::get<0>(mesh);
	const auto& colors = std::get<1>(mesh);
	const auto& normals = std::get<2>(mesh);
	const auto& faces = std::get<3>(mesh);

	if (vertices.empty()) {
		LogError("ExportPlyFile {} Error: No vertices to export.", fileName);
		return false;
	}

	bool hasColors = (!colors.empty() && colors.size() == vertices.size());
	bool hasNormals = (!normals.empty() && normals.size() == vertices.size());

	std::ofstream file(fileName, std::ios::binary);
	if (!file.is_open()) {
		LogError("Error: Cannot open file {} ", fileName);
		return false;
	}

	try {
		// 写入PLY文件头
		file << "ply\n";
		file << "format binary_little_endian 1.0\n";
		file << "comment Exported mesh\n";

		file << "element vertex " << vertices.size() << "\n";
		file << "property float x\n";
		file << "property float y\n";
		file << "property float z\n";

		if (hasNormals) {
			file << "property float nx\n";
			file << "property float ny\n";
			file << "property float nz\n";
		}

		if (hasColors) {
			file << "property uchar red\n";
			file << "property uchar green\n";
			file << "property uchar blue\n";
		}

		if (!faces.empty()) {
			file << "element face " << faces.size() << "\n";
			file << "property list uchar int vertex_indices\n";
		}

		file << "end_header\n";

		// 写入二进制顶点数据
		for (size_t i = 0; i < vertices.size(); ++i) {
			const auto& vertex = vertices[i];
			file.write(reinterpret_cast<const char*>(vertex.data()), 3 * sizeof(float));

			if (hasNormals) {
				const auto& normal = normals[i];
				file.write(reinterpret_cast<const char*>(normal.data()), 3 * sizeof(float));
			}

			if (hasColors) {
				const auto& color = colors[i];
				unsigned char r = static_cast<unsigned char>(std::clamp(color.x(), 0.0f, 1.0f) * 255);
				unsigned char g = static_cast<unsigned char>(std::clamp(color.y(), 0.0f, 1.0f) * 255);
				unsigned char b = static_cast<unsigned char>(std::clamp(color.z(), 0.0f, 1.0f) * 255);
				file.write(reinterpret_cast<const char*>(&r), sizeof(unsigned char));
				file.write(reinterpret_cast<const char*>(&g), sizeof(unsigned char));
				file.write(reinterpret_cast<const char*>(&b), sizeof(unsigned char));
			}
		}

		// 写入二进制面片数据
		for (const auto& face : faces) {
			unsigned char vertexCount = 3;
			file.write(reinterpret_cast<const char*>(&vertexCount), sizeof(unsigned char));
			file.write(reinterpret_cast<const char*>(face.data()), 3 * sizeof(int));
		}

		file.close();
		LogInfo("Successfully exported binary PLY file: {} ", fileName);
		return true;

	}
	catch (const std::exception& e) {
		LogError("Error writing binary PLY file {} ", fileName);
		file.close();
		return false;
	}
	return true;
}

int main(int argc, char* argv[])
{
#ifndef _SINGLE_FRAME_TEST
	// 0.1 命令行参数: 帧目录 起始索引 帧数量 配置文件路径
	std::string path = "D:\\Data\\output260128_CastModel_bareEquip_01\\Upper\\";
	int startIdx = 7;
	int count = 1141-7;
	std::string jsonConfigPath = "..\\build\\algPara.json";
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

	// 0.3 初始化LOG组件，调试阶段的日志级别为Debug，正式发布建议改为Info
	if (!InitializeLog(LogLevel::Info)) {
		std::cerr << "Failed to initialize log." << std::endl;
		return -1;
	}

	// 1. 创建并初始化接口（使用JSON数据流配置, bool值为true则打印参数方便定位）
	SlamInterface slam;
	if (!slam.Init(jsonConfig, true)) {
		LogError("Failed to init SlamInterface.");
		return -1;
	}
	// 可选1.1 设置相机内参矩阵（如果需要实时配置，而不是从默认json文件读取）
	cv::Mat cameraParamsQ = (cv::Mat_<double>(4, 4) <<
		1., 0., 0., -9.1115505218505859e+01, 0., 1., 0.,
		-2.2150330162048340e+02, 0., 0., 0., 3.1070187837016779e+03, 0.,
		0., -5.5154631403425775e-02, 4.9149376141469332e+01); // 来源于相机标定的4*4 Q矩阵
	slam.SetCameraMatrix(cameraParamsQ);

	// 可选1.2 注册点云回调（另外也可以后续主动调用SlamInterface::SaveMesh()）
	slam.SetGlobalOptimizationPointCloudCallback(SaveGlobalOptimizationMeshCallback);

	// 2. 启动SLAM系统
	if (!slam.Start()) {
		LogError("Failed to start SlamInterface.");
		return -1;
	}

#ifdef _CONSOLE
	// 可选：注册简单的回调函数
	slam.SetTrackingStatusCallback([](bool tracking) {
		LogInfo("[DefaultCallback] Tracking: {}", (tracking ? "ON" : "OFF"));
		});
#endif // _CONSOLE

	// 3. 逐帧输入数据
	for (int i = startIdx; i < startIdx + count; ++i) {
		std::filesystem::path folder = std::filesystem::path(path) / std::to_string(i);
		std::filesystem::path fileDepth = folder / "0.exr";
		std::filesystem::path fileNorm = folder / "1.exr";
		std::filesystem::path fileColor = folder / "2.png";
		std::filesystem::path fileMask = folder / "3.png"; // New mask file

		if (!std::filesystem::exists(fileDepth) || !std::filesystem::exists(fileNorm)) {
			LogError("Skip frame {}: missing files ({}, {})", i, fileDepth.string(), fileNorm.string());
			continue;
		}

		cv::Mat imgDepth = cv::imread(fileDepth.string(), cv::IMREAD_UNCHANGED);
		cv::Mat imgNorm = cv::imread(fileNorm.string(), cv::IMREAD_UNCHANGED);
		cv::Mat imgColor = cv::imread(fileColor.string(), cv::IMREAD_UNCHANGED);
		cv::Mat imgMask;
		if (std::filesystem::exists(fileMask)) {
			imgMask = cv::imread(fileMask.string(), cv::IMREAD_UNCHANGED);
		}

		if (imgDepth.empty() || imgNorm.empty()) {
			LogError("Skip frame {}: failed to read EXR images.", i);
			continue;
		}

		// 序列中的ID从0开始
		int id = i - startIdx;
		slam.InputFrameMat(imgDepth, imgColor, imgNorm, imgMask, id);

		if (id % 10 == 0) {
			LogInfo("Fed frame id={}", id);
		}
		else {
			LogDebug("Fed frame id={}", id);
		}

		// 为了观察后台优化器的多次触发，手动降低输入速度
		std::this_thread::sleep_for(std::chrono::milliseconds(50));
	}

	//// 4. 手动强行触发全局优化
	////保存优化前点云数据
	//std::this_thread::sleep_for(std::chrono::milliseconds(10000)); // 等待一段时间，等待SLAM线程运行
	//mastercontrol::MeshData frontMeshData;
	//slam.GetFusionData(frontMeshData, true, true);
	//ExportPlyFile(frontMeshData, "Front.ply");

	//slam.SetOptimizationMode(false); //true:使用DirectImpl，false:使用标记位置换触发优化
	//// 可选：配置参数 (仅当上一句Mode为true时有效)
	//slam.ConfigureTeethScanOptDirectImpl(5, 10.0, 90.0, 5.0, 10.0, true, 0, 1000);
	//LogInfo("Triggering global optimization by force");
	//slam.GlobalOptimization();

	//保存优化后点云数据
	std::this_thread::sleep_for(std::chrono::milliseconds(10000)); // 等待一段时间，等待SLAM线程运行
	mastercontrol::MeshData AftOptMeshData;
	slam.GetFusionData(AftOptMeshData, true, true);
	ExportPlyFile(AftOptMeshData, "AftOpt.ply");

	// 5. 停止SLAM系统（可选暂停）
	std::this_thread::sleep_for(std::chrono::milliseconds(5000)); // 等待一段时间，等待SLAM线程运行
	slam.Finish(10000);
	slam.Stop();

	// 6. 获取输出

//#ifdef _CONSOLE
//	// 如果是控制台程序，等待用户回车后退出，便于查看输出
//	 std::cout << "Press Enter to exit..." << std::endl;
//	 std::cin.get(); 
//#endif // _CONSOLE

#else
	std::string path = "D:\\Data\\output260127_StandardMetal_SingleFrame\\Upper\\";
	int targetFrameId = 113;

	if (argc >= 2) path = argv[1];
	if (argc >= 3) targetFrameId = std::stoi(argv[2]);

	if (!InitializeLog(LogLevel::Info)) return -1;

	LogInfo(">>> SINGLE FRAME RAW VERIFICATION <<<");
	LogInfo("Target Frame: {}", targetFrameId);
	std::filesystem::path folder = std::filesystem::path(path) / std::to_string(targetFrameId);
	std::filesystem::path fileXYZ = folder / "0.exr"; // Assuming 0.exr contains XYZ data

	if (!std::filesystem::exists(fileXYZ)) {
		LogError("File not found: {}", fileXYZ.string());
		return -1;
	}

	LogInfo("Loading EXR: {}", fileXYZ.string());
	cv::Mat xyzMap = cv::imread(fileXYZ.string(), cv::IMREAD_UNCHANGED);

	if (xyzMap.empty()) {
		LogError("Failed to load image.");
		return -1;
	}

	LogInfo("Image loaded. Size: {}x{}, Channels: {}, Depth: {}",
		xyzMap.cols, xyzMap.rows, xyzMap.channels(), xyzMap.depth());

	if (xyzMap.channels() != 3) {
		LogError("Expected 3 channels (XYZ) but got {}. This tool currently expects pre-computed coord maps.", xyzMap.channels());
		return -1;
	}

	// Create Output PLY
	std::string outName = (folder / ("SingleFrameRaw_" + std::to_string(targetFrameId) + ".ply")).string();
	std::ofstream ply(outName);
	if (!ply.is_open()) {
		LogError("Failed to create output file: {}", outName);
		return -1;
	}

	// Count valid points first (optional, but good for header)
	std::vector<cv::Vec3f> validPoints;
	validPoints.reserve(xyzMap.rows * xyzMap.cols);

	for (int y = 0; y < xyzMap.rows; y++) {
		for (int x = 0; x < xyzMap.cols; x++) {
			cv::Vec3f point = xyzMap.at<cv::Vec3f>(y, x);
			// Check for validity (not 0,0,0 and not inf/nan)
			if (std::abs(point[0]) < 1e-6 && std::abs(point[1]) < 1e-6 && std::abs(point[2]) < 1e-6) continue;
			if (std::isinf(point[0]) || std::isnan(point[0])) continue;

			validPoints.push_back(point);
		}
	}

	LogInfo("Found {} valid points.", validPoints.size());

	// Write PLY Header
	ply << "ply\n";
	ply << "format ascii 1.0\n";
	ply << "element vertex " << validPoints.size() << "\n";
	ply << "property float x\n";
	ply << "property float y\n";
	ply << "property float z\n";
	ply << "end_header\n";

	// Write Data
	for (const auto& p : validPoints) {
		ply << p[0] << " " << p[1] << " " << p[2] << "\n";
	}

	ply.close();
	LogInfo("Saved raw point cloud to: {}", outName);

	return 0;
#endif
}