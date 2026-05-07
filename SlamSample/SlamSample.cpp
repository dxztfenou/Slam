#include "SlamInterface.h"

#include "Log.h"
#include <algorithm>
#include <chrono>
#include <cctype>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <opencv2/opencv.hpp>
#include <sstream>
#include <string>
#include <thread>
#include <vector>


// VTK 直接引用 (轻量级网格显示)
#include <vtkActor.h>
#include <vtkCallbackCommand.h>
#include <vtkCellArray.h>
#include <vtkCommand.h>
#include <vtkInteractorStyleTrackballCamera.h>
#include <vtkPoints.h>
#include <vtkPolyData.h>
#include <vtkPolyDataMapper.h>
#include <vtkProperty.h>
#include <vtkRenderWindow.h>
#include <vtkRenderWindowInteractor.h>
#include <vtkRenderer.h>
#include <vtkSmartPointer.h>


#ifdef _GTEST
#include <gtest/gtest.h>
#endif // _GTEST

using namespace mastercontrol;

double GetEnvDoubleOrDefault(const char *name, double defaultValue) {
  const char *value = std::getenv(name);
  if (!value || value[0] == '\0') {
    return defaultValue;
  }
  char *end = nullptr;
  const double parsed = std::strtod(value, &end);
  if (end == value) {
    LogWarn("Invalid {}='{}', using default {}", name, value, defaultValue);
    return defaultValue;
  }
  return parsed;
}

bool GetEnvFlagOrDefault(const char *name, bool defaultValue) {
  const char *value = std::getenv(name);
  if (!value || value[0] == '\0') {
    return defaultValue;
  }
  std::string text(value);
  std::transform(text.begin(), text.end(), text.begin(),
                 [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  return text == "1" || text == "true" || text == "on" || text == "yes";
}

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
/// @param maxLogFiles 保留的最大日志文件数，默认为 10
/// @return 成功返回 true，失败返回 false
bool InitializeLog(LogLevel logLevel = LogLevel::Info, size_t maxLogFiles = 10,
                   const std::string &logTag = "") {
  try {
    // 获取当前日期作为日志文件名
    auto now = std::chrono::system_clock::now();
    auto time = std::chrono::system_clock::to_time_t(now);
    struct tm timeinfo;
    localtime_s(&timeinfo, &time);

    // 格式化日期字符串: log_YYYY-MM-DD_HH-MM-SS.log
    char dateBuffer[64];
    if (logTag.empty()) {
      strftime(dateBuffer, sizeof(dateBuffer), "log_%Y-%m-%d_%H-%M-%S.log",
               &timeinfo);
    } else {
      char timeBuffer[48];
      strftime(timeBuffer, sizeof(timeBuffer), "%Y-%m-%d_%H-%M-%S", &timeinfo);
      _snprintf_s(dateBuffer, sizeof(dateBuffer), _TRUNCATE, "log_%s_%s.log",
                  logTag.c_str(), timeBuffer);
    }

    // 获取当前工作目录
    std::filesystem::path log_dir =
        std::filesystem::current_path() / dateBuffer;

    // 日志文件轮转逻辑：检查并删除超过指定数量的最老文件
    {
      std::filesystem::path current_dir = std::filesystem::current_path();
      std::vector<std::filesystem::path> log_files;

      // 收集所有 log_*.log 格式的文件
      try {
        for (const auto &entry :
             std::filesystem::directory_iterator(current_dir)) {
          if (entry.is_regular_file()) {
            std::string filename = entry.path().filename().string();
            // 匹配 log_YYYY-MM-DD.log 的格式
            if (filename.find("log_") == 0 &&
                filename.find(".log") != std::string::npos) {
              log_files.push_back(entry.path());
            }
          }
        }
      } catch (const std::exception &e) {
        std::cerr << "Warning: Failed to enumerate log files: " << e.what()
                  << std::endl;
      }

      // 如果日志文件超过指定数量，删除最老的文件
      if (log_files.size() > maxLogFiles) {
        // 按文件修改时间排序
        std::sort(
            log_files.begin(), log_files.end(),
            [](const std::filesystem::path &a, const std::filesystem::path &b) {
              return std::filesystem::last_write_time(a) <
                     std::filesystem::last_write_time(b);
            });

        // 删除最老的文件，保留最新的 maxLogFiles 个
        size_t files_to_delete = log_files.size() - maxLogFiles;
        for (size_t i = 0; i < files_to_delete; ++i) {
          try {
            std::filesystem::remove(log_files[i]);
            std::cout << "Deleted old log file: "
                      << log_files[i].filename().string() << std::endl;
          } catch (const std::exception &e) {
            std::cerr << "Warning: Failed to delete log file "
                      << log_files[i].filename().string() << ": " << e.what()
                      << std::endl;
          }
        }
      }
    }

    // 初始化 Log 组件
    aftercure::Log::Init(log_dir.string().c_str(), "", true);

    // 设置日志级别
    spdlog::logger *logger = aftercure::Log::GetLog();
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
  } catch (const std::exception &e) {
    std::cerr << "Error: Failed to initialize log: " << e.what() << std::endl;
    return false;
  }
}

// 从文件读取JSON配置字符串
std::string LoadJsonConfigFromFile(const std::string &jsonFilePath) {
  std::ifstream file(jsonFilePath);
  if (!file.is_open()) {
    std::cerr << "Warning: Could not open config file: " << jsonFilePath
              << std::endl;
    return "";
  }

  std::stringstream buffer;
  buffer << file.rdbuf();
  return buffer.str();
}

/**
 * @brief 全局优化结果回调函数，将优化后的点云保存为PLY格式的Mesh文件
 * @param points 顶点坐标集合
 * @param normals 顶点法向量集合
 */
void SaveGlobalOptimizationMeshCallback(std::vector<Eigen::Vector3f> &points,
                                        std::vector<Eigen::Vector3f> &normals) {
  LogInfo("[GlobalOptCallback] Received {} points, {} normals", points.size(),
          normals.size());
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
      ply << " " << normals[i].x() << " " << normals[i].y() << " "
          << normals[i].z();
    }
    ply << "\n";
  }

  ply.close();
  LogInfo("[GlobalOptCallback] Saved point cloud to: {}", outputPath);
}

/**
 * @brief 使用 VTK 显示 MeshData 网格 (轻量级实现，直接调用 VTK API)
 * @param mesh 要显示的网格数据
 * @param windowTitle 窗口标题
 * @param autoCloseSeconds 自动关闭时间（秒），0 表示不自动关闭
 */
void ShowMeshVTK(const MeshData &mesh,
                 const std::string &windowTitle = "Mesh Viewer",
                 int autoCloseSeconds = 5) {
  const auto &vertices = std::get<0>(mesh);
  const auto &faces = std::get<3>(mesh);

  if (vertices.empty()) {
    LogWarn("[VTK] No mesh data (vertices: 0)");
    return;
  }

  LogInfo("[VTK] Preparing: {} vertices, {} faces, auto-close: {}s",
          vertices.size(), faces.size(), autoCloseSeconds);

  auto points = vtkSmartPointer<vtkPoints>::New();
  points->SetNumberOfPoints(vertices.size());
  for (size_t i = 0; i < vertices.size(); ++i) {
    points->SetPoint(i, vertices[i][0], vertices[i][1], vertices[i][2]);
  }

  auto cells = vtkSmartPointer<vtkCellArray>::New();
  for (const auto &f : faces) {
    cells->InsertNextCell(3);
    cells->InsertCellPoint(f[0]);
    cells->InsertCellPoint(f[1]);
    cells->InsertCellPoint(f[2]);
  }

  auto polyData = vtkSmartPointer<vtkPolyData>::New();
  polyData->SetPoints(points);
  polyData->SetPolys(cells);

  auto mapper = vtkSmartPointer<vtkPolyDataMapper>::New();
  mapper->SetInputData(polyData);

  auto actor = vtkSmartPointer<vtkActor>::New();
  actor->SetMapper(mapper);
  actor->GetProperty()->SetColor(0.8, 0.8, 0.9);
  actor->GetProperty()->SetEdgeVisibility(false);

  auto renderer = vtkSmartPointer<vtkRenderer>::New();
  renderer->AddActor(actor);
  renderer->SetBackground(0.1, 0.1, 0.15);
  renderer->ResetCamera();

  auto renderWindow = vtkSmartPointer<vtkRenderWindow>::New();
  renderWindow->AddRenderer(renderer);
  renderWindow->SetSize(1280, 960);
  renderWindow->SetWindowName(windowTitle.c_str());

  auto interactor = vtkSmartPointer<vtkRenderWindowInteractor>::New();
  interactor->SetRenderWindow(renderWindow);
  interactor->SetInteractorStyle(
      vtkSmartPointer<vtkInteractorStyleTrackballCamera>::New());

  interactor->Initialize(); // 必须在设置定时器前

  if (autoCloseSeconds > 0) {
    auto timerCallback = vtkSmartPointer<vtkCallbackCommand>::New();
    timerCallback->SetCallback(
        [](vtkObject *caller, unsigned long, void *, void *) {
          auto *iren = static_cast<vtkRenderWindowInteractor *>(caller);
          LogInfo("[VTK] Callback: Closing window via TerminateApp...");
          iren->TerminateApp();
        });
    interactor->AddObserver(vtkCommand::TimerEvent, timerCallback);
    interactor->CreateOneShotTimer(autoCloseSeconds * 1000);
  }

  renderWindow->Render();
  LogInfo("[VTK] Window initialized and rendered. Starting interactor...");
  interactor->Start();

  // 退出循环后显式清理
  renderWindow->Finalize();
  LogInfo("[VTK] Visualization window finalized and closed");
}

bool ExportPlyFile(const MeshData &mesh, std::string fileName) {
  const auto &vertices = std::get<0>(mesh);
  const auto &colors = std::get<1>(mesh);
  const auto &normals = std::get<2>(mesh);
  const auto &faces = std::get<3>(mesh);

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
      const auto &vertex = vertices[i];
      file.write(reinterpret_cast<const char *>(vertex.data()),
                 3 * sizeof(float));

      if (hasNormals) {
        const auto &normal = normals[i];
        file.write(reinterpret_cast<const char *>(normal.data()),
                   3 * sizeof(float));
      }

      if (hasColors) {
        const auto &color = colors[i];
        unsigned char r =
            static_cast<unsigned char>(std::clamp(color.x(), 0.0f, 1.0f) * 255);
        unsigned char g =
            static_cast<unsigned char>(std::clamp(color.y(), 0.0f, 1.0f) * 255);
        unsigned char b =
            static_cast<unsigned char>(std::clamp(color.z(), 0.0f, 1.0f) * 255);
        file.write(reinterpret_cast<const char *>(&r), sizeof(unsigned char));
        file.write(reinterpret_cast<const char *>(&g), sizeof(unsigned char));
        file.write(reinterpret_cast<const char *>(&b), sizeof(unsigned char));
      }
    }

    // 写入二进制面片数据
    for (const auto &face : faces) {
      unsigned char vertexCount = 3;
      file.write(reinterpret_cast<const char *>(&vertexCount),
                 sizeof(unsigned char));
      file.write(reinterpret_cast<const char *>(face.data()), 3 * sizeof(int));
    }

    file.close();
    LogInfo("Successfully exported binary PLY file: {} ", fileName);
    return true;

  } catch (const std::exception &e) {
    LogError("Error writing binary PLY file {} ", fileName);
    file.close();
    return false;
  }
  return true;
}

int main(int argc, char *argv[]) {
  // 0.1 运行参数: 帧目录 起始索引 帧数量 配置文件路径，等等
  std::string path = "D:\\Data\\output260128_CastModel_bareEquip_01\\Upper\\";
  std::filesystem::path exeDir = std::filesystem::current_path();
  try {
    exeDir = std::filesystem::canonical(argv[0]).parent_path();
  } catch (const std::exception &) {
  }
  std::string jsonConfigPath = (exeDir / "algPara.json").string(); // 算法参数配置文件路径
  std::string endMode = "finish";
  std::string logTag;
  int finishTimeoutMs = 60000;
  int startIdx = 0;       // 起始ID
  int step = 2;           // 步长
  int endIdx = 1110;      // 结束ID
  int nFPS = 22;          // 模拟输入帧率
  int pauseIdx = 1060;       // 暂停帧ID（如果为0则不暂停）
  int pauseDuration = 8; // 暂停持续时间（秒）

  if (argc >= 4) {
    path = argv[1];
    startIdx = std::stoi(argv[2]);
    endIdx = std::stoi(argv[3]);
  }
  if (argc >= 5) {
    jsonConfigPath = argv[4];
  }
  if (argc >= 6) {
    endMode = argv[5];
  }
  if (argc >= 7) {
    logTag = argv[6];
  }
  if (argc >= 8) {
    finishTimeoutMs = std::atoi(argv[7]);
  }

  // 0.2 读取JSON配置文件（如果存在）
  std::string jsonConfig;
  if (std::filesystem::exists(jsonConfigPath)) {
    jsonConfig = LoadJsonConfigFromFile(jsonConfigPath);
    if (!jsonConfig.empty()) {
      std::cout << "Loaded config from: " << jsonConfigPath << std::endl;
    }
  } else {
      std::cerr << "Config file not found: " << jsonConfigPath
              << ", using default parameters." << std::endl;
  }

  // 0.3 初始化LOG组件，调试阶段的日志级别为Debug，正式发布建议改为Info
  if (!InitializeLog(LogLevel::Info, 10, logTag)) {
    std::cerr << "Failed to initialize log." << std::endl;
    return -1;
  }

  const bool printInitParams = GetEnvFlagOrDefault("SLAM_SAMPLE_PRINT_PARAMS", false);
  const bool enableVtkDisplay = GetEnvFlagOrDefault("SLAM_SAMPLE_ENABLE_VTK", false);
  const bool exportMeshArtifacts = GetEnvFlagOrDefault("SLAM_SAMPLE_EXPORT_MESH", false);
  LogInfo("SlamSample runtime output options: printParams={}, vtkDisplay={}, exportMesh={}",
          printInitParams, enableVtkDisplay, exportMeshArtifacts);

  // 1. 创建并初始化接口（使用JSON数据流配置, bool值为true则打印参数方便定位）
  SlamInterface slam;
  if (!slam.Init(jsonConfig, printInitParams)) {
    LogError("Failed to init SlamInterface.");
    return -1;
  }
  // 可选1.1 设置相机内参矩阵（如果需要实时配置，而不是从默认json文件读取）
  cv::Mat cameraParamsQ =
      (cv::Mat_<double>(4, 4) << 1, 0, 0, 52.06142997741699, 0, 1, 0,
          -221.489465713501, 0, 0, 0, 3202.82728194167, 0, 0, -0.05515463140342577,
          31.56884695474645);
  slam.SetCameraMatrix(cameraParamsQ);

  const bool useDirectImplOptimization = true;
  const int directImplSimpleRate = 5;
  const double directImplMaxDistance = 5.0;
  const double directImplCenterDiffThr =
      GetEnvDoubleOrDefault("SLAM_DIRECT_CENTER_DIFF_THR", 30.0);
  const double directImplAngleDiffThr =
      GetEnvDoubleOrDefault("SLAM_DIRECT_ANGLE_DIFF_THR", 30.0);
  const double directImplAdjMeanDisThr = 0.5;
  const double directImplDeleteThr = 10.0;
  const bool directImplAccurateMode = true;
  const int directImplLeastNum = 10;
  const int directImplAdjPairNumThr = 10;

  slam.SetOptimizationMode(useDirectImplOptimization);
  if (useDirectImplOptimization) {
    LogInfo(
        "SlamSample: ConfigureTeethScanOptDirectImpl(simpleRate={}, maxDistance={}, centerDiffThr={}, angleDiffThr={}, adjMeanDisThr={}, deleteThr={}, accurateMode={}, leastNum={}, adjPairNumThr={})",
        directImplSimpleRate, directImplMaxDistance, directImplCenterDiffThr,
        directImplAngleDiffThr, directImplAdjMeanDisThr, directImplDeleteThr,
        directImplAccurateMode, directImplLeastNum, directImplAdjPairNumThr);
    slam.ConfigureTeethScanOptDirectImpl(
        directImplSimpleRate, directImplMaxDistance, directImplCenterDiffThr,
        directImplAngleDiffThr, directImplAdjMeanDisThr, directImplDeleteThr,
        directImplAccurateMode, directImplLeastNum, directImplAdjPairNumThr);
  }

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
  int id = 0;
  for (int i = startIdx; i <= endIdx; i = i + step) {
    std::filesystem::path folder =
        std::filesystem::path(path) / std::to_string(i);
    std::filesystem::path fileDepth = folder / "0.exr";
    std::filesystem::path fileNorm = folder / "1.exr";
    std::filesystem::path fileColor = folder / "2.png";
    std::filesystem::path fileMask = folder / "3.png"; // New mask file

    if (!std::filesystem::exists(fileDepth) ||
        !std::filesystem::exists(fileNorm)) {
      LogError("Skip frame {}: missing files ({}, {})", i, fileDepth.string(),
               fileNorm.string());
      continue;
    }

    cv::Mat imgDepth = cv::imread(fileDepth.string(), cv::IMREAD_UNCHANGED);
    cv::Mat imgNorm = cv::imread(fileNorm.string(), cv::IMREAD_UNCHANGED);
    cv::Mat imgColor = cv::imread(fileColor.string(), cv::IMREAD_UNCHANGED);
    cv::Mat imgMask;
    if (std::filesystem::exists(fileMask)) {
      imgMask = cv::imread(fileMask.string(), cv::IMREAD_UNCHANGED);
    }

    if (imgDepth.empty() || imgNorm.empty() || imgColor.empty()) {
      LogError("Skip frame {}: failed to read images.", i);
      continue;
    }

    // 序列中的ID从0开始
    id++;
    slam.InputFrameMat(imgDepth, imgColor, imgNorm, imgMask, id);

    if (id % 10 == 0) {
      LogInfo("Fed frame id={}", id);
    } else {
      LogDebug("Fed frame id={}", id);
    }

    // 为了观察后台优化器的多次触发，手动降低输入速度，模拟帧率为nFPS
    std::this_thread::sleep_for(std::chrono::milliseconds(1000 / nFPS));

    // 3.5 Pause 功能：当帧ID首次超过 pauseIdx
    // 时，模拟用户暂停扫描，等待一段时间后模拟用户恢复
    static bool hasPaused = false;
    if (pauseIdx) {
      if (!hasPaused && i > pauseIdx) {
        hasPaused = true;
        LogInfo(">>> [PauseTest] Pausing at frame i={}, id={}", i, id);

        // 3.5.0. 获取当前点云数据(未优化)
        if (exportMeshArtifacts) {
          mastercontrol::MeshData pauseMeshDataBfOpt;
          slam.GetFusionData(pauseMeshDataBfOpt, true, true);
          ExportPlyFile(pauseMeshDataBfOpt, "PausedBfOpt.ply");
        }

        // 3.5.1. 调用 Pause() 通知 SLAM 系统扫描暂停
        slam.Pause();

        // 3.5.2. 等待一小段时间让后台处理完成
        std::this_thread::sleep_for(std::chrono::milliseconds(20000));

        // 3.5.3. 获取当前点云数据
        mastercontrol::MeshData pauseMeshData;
        if (enableVtkDisplay || exportMeshArtifacts) {
          slam.GetFusionData(pauseMeshData, true, true);
        }

        // 3.5.4. VTK 显示（pauseDuration秒后自动关闭）并保存到磁盘
        if (enableVtkDisplay) {
          ShowMeshVTK(pauseMeshData,
                      "Paused - will close and resume in few seconds",
                      pauseDuration);
        }
        if (exportMeshArtifacts) {
          ExportPlyFile(pauseMeshData, "Paused.ply");
        }

        // 3.5.5. 调用 Start() (现在具备智能恢复功能) 重新启动 SLAM 处理
        slam.Start();
        LogInfo(">>> [PauseTest] Resumed frame input via Start()...");
      }
    }
  }

  //// 4. 手动强行触发全局优化(本功能仅作保留项，非产品正常功能)
  ////保存优化前点云数据
  // std::this_thread::sleep_for(std::chrono::milliseconds(10000)); //
  // 等待一段时间，等待SLAM线程运行 mastercontrol::MeshData frontMeshData;
  // slam.GetFusionData(frontMeshData, true, true);
  // ExportPlyFile(frontMeshData, "Front.ply");
  // slam.SetOptimizationMode(false);
  // //true:使用DirectImpl，false:使用标记位置换触发优化
  //// 可选：配置参数 (仅当上一句Mode为true时有效)
  // slam.ConfigureTeethScanOptDirectImpl(5, 10.0, 90.0, 5.0, 10.0, true, 0,
  // 1000); LogInfo("Triggering global optimization by force");
  // slam.GlobalOptimization();

  // 5. 根据测试模式执行结束流程
  if (endMode == "finish") {
    LogInfo("SlamSample: Running Finish({}) only...", finishTimeoutMs);
    slam.Finish(finishTimeoutMs);
  } else if (endMode == "stop") {
    LogInfo("SlamSample: Running Stop() only...");
    slam.Stop();
  } else {
    LogWarn("Unknown end mode: {}. Fallback to Finish().", endMode);
    slam.Finish(60000);
  }

  // 6. 可选保存最终优化后点云数据。内部日志实验默认关闭，避免 VTK/PLY I/O 干扰耗时。
  if (enableVtkDisplay || exportMeshArtifacts) {
    mastercontrol::MeshData AftOptMeshDataFront;
    slam.GetFusionData(AftOptMeshDataFront, true, true);
    if (enableVtkDisplay) {
      ShowMeshVTK(AftOptMeshDataFront, "Self destroying in few seconds", 5);
    }
    if (exportMeshArtifacts) {
      ExportPlyFile(AftOptMeshDataFront, "AftOptFront.ply");
    }
  }
  if (enableVtkDisplay || exportMeshArtifacts) {
    mastercontrol::MeshData AftOptMeshDataBack;
    slam.GetFusionData(AftOptMeshDataBack, true, false);
    if (enableVtkDisplay) {
      ShowMeshVTK(AftOptMeshDataBack, "Self destroying in few seconds", 5);
    }
    if (exportMeshArtifacts) {
      ExportPlyFile(AftOptMeshDataBack, "AftOptBack.ply");
    }
  }
  if (endMode != "stop") {
    slam.Stop();
  }
}
