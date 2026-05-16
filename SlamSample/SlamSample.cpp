#include "SlamInterface.h"

#include "Log.h"
#include "TrackingV3/Align/PriorPoseFineAligner.h"
#include "TrackingV3/Commit/HistoryStateCommitStage.h"
#include "TrackingV3/History/InMemoryFrameHistory.h"
#include "TrackingV3/Init/HighestConfidencePoseInitializer.h"
#include "TrackingV3/Map/LegacyOctreeTsdfBackend.h"
#include "TrackingV3/Map/PointCloudSurfaceMap.h"
#include "TrackingV3/Map/TrackingFusionSurfaceMap.h"
#include "TrackingV3/Metrics/NullTrackingMetricsSink.h"
#include "TrackingV3/Optimization/OptimizationScheduler.h"
#include "TrackingV3/Pose/SequentialSurfacePoseProvider.h"
#include "TrackingV3/Pipeline/BasicTrackingPipeline.h"
#include "TrackingV3/Preprocess/PassThroughPreprocessStage.h"
#include "TrackingV3/Preprocess/SurfaceFrameIslandFilter.h"
#include "TrackingV3/Prior/SequentialMotionPriorEstimator.h"
#include "TrackingV3/Publish/NullResultPublisher.h"
#include "TrackingV3/Quality/StaticFrameQualityEvaluator.h"
#include "TrackingV3/Recovery/NullReLOCAdapter.h"
#include "TrackingV3/Reference/SurfaceMapReferenceProvider.h"
#include "TrackingV3/Runtime/SourceDrivenTrackingRuntime.h"
#include "TrackingV3/Source/SurfaceFrameSource.h"
#include "TrackingV3/Surface/SurfaceFrame.h"
#include "TrackingV3/Surface/SurfaceTensor.h"
#include "TrackingV3/TrackingFacade.h"
#include "TrackingV3/Validate/SurfacePoseValidator.h"
#include "Utils/json.hpp"
#include <algorithm>
#include <array>
#include <chrono>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <Eigen/Eigenvalues>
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

bool ExportPlyFile(const MeshData &mesh, std::string fileName);

namespace {
constexpr const char *kPauseBeforeOptimizationFrontPly =
    "PauseBeforeOptimizationFront.ply";
constexpr const char *kPauseAfterOptimizationFrontPly =
    "PauseAfterOptimizationFront.ply";
constexpr const char *kFinalFusionFrontPly = "FinalFusionFront.ply";
constexpr const char *kFinalFusionBackPly = "FinalFusionBack.ply";
constexpr const char *kTrackingV3PointCloudSurfaceMapPly =
    "TrackingV3PointCloudSurfaceMap.ply";
constexpr const char *kTrackingV3IdentityPointCloudPly =
    "TrackingV3IdentityPointCloud.ply";
constexpr const char *kTrackingV3InitialPosePointCloudPly =
    "TrackingV3InitialPosePointCloud.ply";
constexpr const char *kTrackingV3RefinedPosePointCloudPly =
    "TrackingV3RefinedPosePointCloud.ply";
constexpr const char *kTrackingV3OctreeTsdfFusionMeshPly =
    "TrackingV3OctreeTsdfFusionMesh.ply";
constexpr const char *kTrackingV3PoseDiagnosticsCsv =
    "TrackingV3PoseDiagnostics.csv";
constexpr int kTrackingV3SmokeFrameCount = 20;

std::string FormatFrameIdsCompact(const std::vector<int> &frameIds) {
  if (frameIds.empty()) {
    return "none";
  }

  std::ostringstream oss;
  for (std::size_t i = 0; i < frameIds.size();) {
    const int rangeBegin = frameIds[i];
    int rangeEnd = rangeBegin;
    std::size_t next = i + 1U;
    while (next < frameIds.size() && frameIds[next] == rangeEnd + 1) {
      rangeEnd = frameIds[next];
      ++next;
    }
    if (i != 0U) {
      oss << ';';
    }
    if (rangeBegin == rangeEnd) {
      oss << rangeBegin;
    } else {
      oss << rangeBegin << '-' << rangeEnd;
    }
    i = next;
  }
  return oss.str();
}

bool MeshHasVertices(const MeshData &mesh) {
  return !std::get<0>(mesh).empty();
}

std::array<double, 3>
ComputePcaBoundingBoxExtents(const std::vector<Eigen::Vector3f> &vertices) {
  if (vertices.empty()) {
    return {0.0, 0.0, 0.0};
  }

  Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
  for (const auto &vertex : vertices) {
    centroid += vertex.cast<double>();
  }
  centroid /= static_cast<double>(vertices.size());

  Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
  for (const auto &vertex : vertices) {
    const Eigen::Vector3d centered = vertex.cast<double>() - centroid;
    covariance += centered * centered.transpose();
  }
  covariance /= static_cast<double>(vertices.size());

  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(covariance);
  if (solver.info() != Eigen::Success) {
    return {0.0, 0.0, 0.0};
  }

  const Eigen::Matrix3d axes = solver.eigenvectors();
  Eigen::Vector3d minCoord =
      Eigen::Vector3d::Constant(std::numeric_limits<double>::max());
  Eigen::Vector3d maxCoord =
      Eigen::Vector3d::Constant(std::numeric_limits<double>::lowest());

  for (const auto &vertex : vertices) {
    const Eigen::Vector3d projected =
        axes.transpose() * (vertex.cast<double>() - centroid);
    minCoord = minCoord.cwiseMin(projected);
    maxCoord = maxCoord.cwiseMax(projected);
  }

  std::array<double, 3> extents = {
      maxCoord.x() - minCoord.x(),
      maxCoord.y() - minCoord.y(),
      maxCoord.z() - minCoord.z(),
  };
  std::sort(extents.begin(), extents.end(), std::greater<double>());
  return extents;
}

Eigen::Vector3f PoseTranslation(const Eigen::Matrix4f &pose) {
  return pose.block<3, 1>(0, 3);
}

struct PosePathStats {
  int poseCount = 0;
  std::array<double, 3> pcaBBoxMm = {0.0, 0.0, 0.0};
  double cumulativeTranslationMm = 0.0;
  double maxStepTranslationMm = 0.0;
  double firstToLastTranslationMm = 0.0;
};

PosePathStats ComputePosePathStats(
    const std::vector<aidite::slam::tracking_v3::
                          PriorPoseFineAlignerFrameDiagnostic> &diagnostics,
    bool refinedPose) {
  PosePathStats stats;
  std::vector<Eigen::Vector3f> translations;
  translations.reserve(diagnostics.size());
  for (const auto &diagnostic : diagnostics) {
    const bool valid =
        refinedPose ? diagnostic.refinedPoseValid : diagnostic.initialPoseValid;
    if (!valid) {
      continue;
    }
    translations.push_back(
        PoseTranslation(refinedPose ? diagnostic.refinedPose
                                    : diagnostic.initialPose));
  }

  stats.poseCount = static_cast<int>(translations.size());
  stats.pcaBBoxMm = ComputePcaBoundingBoxExtents(translations);
  if (translations.empty()) {
    return stats;
  }

  for (std::size_t i = 1; i < translations.size(); ++i) {
    const double step =
        static_cast<double>((translations[i] - translations[i - 1]).norm());
    stats.cumulativeTranslationMm += step;
    stats.maxStepTranslationMm = std::max(stats.maxStepTranslationMm, step);
  }
  stats.firstToLastTranslationMm =
      static_cast<double>((translations.back() - translations.front()).norm());
  return stats;
}

struct PoseRefineStats {
  int frameCount = 0;
  double averageUpdateTranslationMm = 0.0;
  double maxUpdateTranslationMm = 0.0;
  double averageUpdateRotationRad = 0.0;
  double maxUpdateRotationRad = 0.0;
};

PoseRefineStats ComputePoseRefineStats(
    const std::vector<aidite::slam::tracking_v3::
                          PriorPoseFineAlignerFrameDiagnostic> &diagnostics) {
  PoseRefineStats stats;
  for (const auto &diagnostic : diagnostics) {
    if (!diagnostic.initialPoseValid || !diagnostic.refinedPoseValid) {
      continue;
    }
    ++stats.frameCount;
    stats.averageUpdateTranslationMm += diagnostic.poseUpdateTranslationMm;
    stats.averageUpdateRotationRad += diagnostic.poseUpdateRotationRad;
    stats.maxUpdateTranslationMm =
        std::max(stats.maxUpdateTranslationMm,
                 diagnostic.poseUpdateTranslationMm);
    stats.maxUpdateRotationRad =
        std::max(stats.maxUpdateRotationRad, diagnostic.poseUpdateRotationRad);
  }
  if (stats.frameCount > 0) {
    stats.averageUpdateTranslationMm /= static_cast<double>(stats.frameCount);
    stats.averageUpdateRotationRad /= static_cast<double>(stats.frameCount);
  }
  return stats;
}

std::string LowerAscii(std::string value) {
  std::transform(value.begin(), value.end(), value.begin(),
                 [](unsigned char c) {
                   return static_cast<char>(std::tolower(c));
                 });
  return value;
}

bool IsTrackingV3SmokeMode(const std::string &endMode) {
  const std::string mode = LowerAscii(endMode);
  return mode == "v3-smoke" || mode == "v3-smoke20" ||
         mode == "tracking-v3-smoke" || mode == "tracking-v3-smoke20";
}

bool IsTrackingV3Smoke20Mode(const std::string &endMode) {
  const std::string mode = LowerAscii(endMode);
  return mode == "v3-smoke20" || mode == "tracking-v3-smoke20";
}

struct TrackingV3SmokeFrame {
  int sourceIndex = -1;
  int frameId = -1;
  cv::Mat depth;
  cv::Mat normal;
  cv::Mat color;
  cv::Mat mask;
  std::vector<unsigned char> validity;
  std::vector<unsigned char> colorsRgb;
  std::size_t rawValidCount = 0;
  std::size_t filteredValidCount = 0;
  std::size_t islandRemovedCount = 0;
  std::size_t islandComponentCount = 0;
  std::size_t islandRemovedComponentCount = 0;
  aidite::slam::tracking_v3::SurfaceFrame surfaceFrame;
};

cv::Mat ContinuousClone(const cv::Mat &image) { return image.clone(); }

bool IsValidXyz(const cv::Vec3f &xyz) {
  return std::isfinite(xyz[0]) && std::isfinite(xyz[1]) &&
         std::isfinite(xyz[2]) && xyz[2] > 0.0f;
}

aidite::slam::tracking_v3::SurfaceFrameIslandFilterOptions
LoadTrackingV3IslandFilterOptions(const std::string &jsonConfig) {
  using aidite::slam::tracking_v3::SurfaceFrameIslandFilterOptions;

  SurfaceFrameIslandFilterOptions options;
  if (jsonConfig.empty()) {
    return options;
  }

  const auto root = nlohmann::json::parse(jsonConfig, nullptr, false);
  if (root.is_discarded()) {
    LogWarn("TrackingV3 smoke failed to parse algPara.json for island filter; using defaults.");
    return options;
  }

  const nlohmann::json *common = &root;
  if (root.contains("common") && root["common"].is_object()) {
    common = &root["common"];
  }

  if (common->contains("frameIslandRange") &&
      (*common)["frameIslandRange"].is_number_integer()) {
    options.neighborhoodRadius = (*common)["frameIslandRange"].get<int>();
  }
  if (common->contains("frameIslandDist") &&
      (*common)["frameIslandDist"].is_number()) {
    options.distanceThresholdMm = (*common)["frameIslandDist"].get<float>();
  }
  if (common->contains("frameIslandThre") &&
      (*common)["frameIslandThre"].is_number_integer()) {
    options.minComponentSize = (*common)["frameIslandThre"].get<int>();
  }

  return options;
}

aidite::slam::tracking_v3::LegacyOctreeTsdfBackendOptions
LoadTrackingV3LegacyOctreeOptions(const std::string &jsonConfig) {
  using aidite::slam::tracking_v3::LegacyOctreeTsdfBackendOptions;

  LegacyOctreeTsdfBackendOptions options;
  options.codeNum =
      static_cast<int>(std::max(1U, std::thread::hardware_concurrency()));
  if (jsonConfig.empty()) {
    return options;
  }

  const auto root = nlohmann::json::parse(jsonConfig, nullptr, false);
  if (root.is_discarded()) {
    LogWarn("TrackingV3 smoke failed to parse algPara.json for legacy Octree TSDF; using defaults.");
    return options;
  }

  if (root.contains("fusion") && root["fusion"].is_object()) {
    const auto &fusion = root["fusion"];
    if (fusion.contains("treeDepth") && fusion["treeDepth"].is_number_integer()) {
      options.treeDepth = fusion["treeDepth"].get<int>();
    }
    if (fusion.contains("pointDis") && fusion["pointDis"].is_number()) {
      options.pointDisMm = fusion["pointDis"].get<float>();
    }
    if (fusion.contains("viewBox") && fusion["viewBox"].is_array() &&
        fusion["viewBox"].size() >= 2) {
      options.minDepthMm = fusion["viewBox"][0].get<float>();
      options.maxDepthMm = fusion["viewBox"][1].get<float>();
      options.enableDepthRangeFilter = options.maxDepthMm > options.minDepthMm;
    }
  }

  if (root.contains("track") && root["track"].is_object()) {
    const auto &track = root["track"];
    if (track.contains("disUniform") && track["disUniform"].is_number()) {
      options.consistencyDeleteDistanceMm = track["disUniform"].get<float>();
    }
    if (track.contains("frameConsistencyQueueSize") &&
        track["frameConsistencyQueueSize"].is_number_integer()) {
      options.consistencyQueueSize =
          std::max(track["frameConsistencyQueueSize"].get<int>(), 2);
    }
    if (track.contains("frameConsistencyCorrDistance") &&
        track["frameConsistencyCorrDistance"].is_number()) {
      options.consistencyCorrDistanceMm =
          track["frameConsistencyCorrDistance"].get<float>();
    }
    if (track.contains("enableFrameConsistencyFilter") &&
        track["enableFrameConsistencyFilter"].is_boolean()) {
      options.enableFrameConsistencyFilter =
          track["enableFrameConsistencyFilter"].get<bool>();
    }
  }

  if (root.contains("common") && root["common"].is_object()) {
    const auto &common = root["common"];
    if (common.contains("sampleRata") && common["sampleRata"].is_number_integer()) {
      const int sample = common["sampleRata"].get<int>();
      options.sampleX = sample;
      options.sampleY = sample;
    }
    if (common.contains("leftUpCoor") && common["leftUpCoor"].is_array() &&
        common["leftUpCoor"].size() >= 2) {
      options.leftUpCoor = Eigen::Vector2f(
          common["leftUpCoor"][0].get<float>(),
          common["leftUpCoor"][1].get<float>());
    }
    if (common.contains("camPar") && common["camPar"].is_object()) {
      const auto &cam = common["camPar"];
      if (cam.contains("fx") && cam.contains("fy") && cam.contains("cx") &&
          cam.contains("cy")) {
        options.fallbackCamera.fx = cam["fx"].get<double>();
        options.fallbackCamera.fy = cam["fy"].get<double>();
        options.fallbackCamera.cx = cam["cx"].get<double>();
        options.fallbackCamera.cy = cam["cy"].get<double>();
        options.fallbackCamera.valid = true;
      }
    }
  }

  return options;
}

bool BuildTrackingV3SmokeSurfaceFrame(
    TrackingV3SmokeFrame &frame,
    const aidite::slam::tracking_v3::SurfaceFrameIslandFilterOptions
        &islandFilterOptions) {
  using namespace aidite::slam::tracking_v3;

  if (frame.depth.empty() || frame.normal.empty() || frame.color.empty()) {
    LogError("TrackingV3 smoke frame {} has empty input images.",
             frame.sourceIndex);
    return false;
  }
  if (frame.depth.type() != CV_32FC3 || frame.normal.type() != CV_32FC3) {
    LogError("TrackingV3 smoke frame {} requires CV_32FC3 depth/normal, got depthType={} normalType={}.",
             frame.sourceIndex, frame.depth.type(), frame.normal.type());
    return false;
  }
  if (frame.color.type() != CV_8UC3) {
    LogError("TrackingV3 smoke frame {} requires CV_8UC3 color, got colorType={}.",
             frame.sourceIndex, frame.color.type());
    return false;
  }
  if (frame.depth.rows != frame.normal.rows ||
      frame.depth.cols != frame.normal.cols ||
      frame.depth.rows != frame.color.rows ||
      frame.depth.cols != frame.color.cols) {
    LogError("TrackingV3 smoke frame {} image extents mismatch.",
             frame.sourceIndex);
    return false;
  }

  const int rows = frame.depth.rows;
  const int cols = frame.depth.cols;
  frame.validity.assign(static_cast<std::size_t>(rows) *
                            static_cast<std::size_t>(cols),
                        0);
  frame.colorsRgb.assign(static_cast<std::size_t>(rows) *
                             static_cast<std::size_t>(cols) * 3U,
                         0);
  frame.rawValidCount = 0;
  frame.filteredValidCount = 0;
  frame.islandRemovedCount = 0;
  frame.islandComponentCount = 0;
  frame.islandRemovedComponentCount = 0;

  for (int v = 0; v < rows; ++v) {
    const auto *depthRow = frame.depth.ptr<cv::Vec3f>(v);
    const auto *colorRow = frame.color.ptr<cv::Vec3b>(v);
    auto *validRow =
        frame.validity.data() +
        static_cast<std::size_t>(v) * static_cast<std::size_t>(cols);
    auto *rgbRow =
        frame.colorsRgb.data() +
        static_cast<std::size_t>(v) * static_cast<std::size_t>(cols) * 3U;
    for (int u = 0; u < cols; ++u) {
      validRow[u] = IsValidXyz(depthRow[u]) ? static_cast<unsigned char>(1)
                                            : static_cast<unsigned char>(0);
      if (validRow[u] != 0U) {
        ++frame.rawValidCount;
      }
      const cv::Vec3b &bgr = colorRow[u];
      const std::size_t base = static_cast<std::size_t>(u) * 3U;
      rgbRow[base] = bgr[2];
      rgbRow[base + 1U] = bgr[1];
      rgbRow[base + 2U] = bgr[0];
    }
  }

  SurfaceFrameIslandFilterInput islandFilterInput;
  islandFilterInput.positions =
      reinterpret_cast<const float *>(frame.depth.ptr<cv::Vec3f>(0));
  islandFilterInput.width = cols;
  islandFilterInput.height = rows;
  islandFilterInput.positionChannels = 3;
  islandFilterInput.validity = frame.validity.data();
  islandFilterInput.validityChannels = 1;
  islandFilterInput.options = islandFilterOptions;
  const auto islandFilter = filterSurfaceFrameIslands(islandFilterInput);
  if (!islandFilter) {
    LogError("TrackingV3 smoke frame {} island filter failed: code={} reason={}.",
             frame.sourceIndex, static_cast<int>(islandFilter.code),
             islandFilter.error.reason);
    return false;
  }
  frame.filteredValidCount = islandFilter.value.outputValidCount;
  frame.islandRemovedCount = islandFilter.value.removedPointCount;
  frame.islandComponentCount = islandFilter.value.componentCount;
  frame.islandRemovedComponentCount = islandFilter.value.removedComponentCount;

  SurfaceFrameDescriptor descriptor;
  descriptor.frameId = frame.frameId;
  descriptor.timestampNs =
      static_cast<int64_t>(frame.sourceIndex) * static_cast<int64_t>(1000000);
  descriptor.extent.width = cols;
  descriptor.extent.height = rows;
  descriptor.extent.packedCount = rows * cols;
  descriptor.residency = FrameResidency::HostOnly;
  descriptor.source.kind = SurfaceSourceKind::LegacyPointImage;
  descriptor.source.sourceFrame = frame.depth.data;
  descriptor.source.legacyFrame = frame.depth.data;
  descriptor.source.ownerToken = nullptr;

  SurfaceFrame surfaceFrame(descriptor);
  const auto image3 = SurfaceTensorShape::image(rows, cols, 3);
  const auto image1 = SurfaceTensorShape::image(rows, cols, 1);
  const bool tensorsAttached =
      surfaceFrame.storage().setTensor(SurfaceTensor::external(
          SurfaceAttributeKey::Positions, SurfaceScalarType::Float32, image3,
          frame.depth.ptr<void>(0), FrameResidency::HostOnly)) ==
          TrackingStatusCode::Ok &&
      surfaceFrame.storage().setTensor(SurfaceTensor::external(
          SurfaceAttributeKey::Normals, SurfaceScalarType::Float32, image3,
          frame.normal.ptr<void>(0), FrameResidency::HostOnly)) ==
          TrackingStatusCode::Ok &&
      surfaceFrame.storage().setTensor(SurfaceTensor::external(
          SurfaceAttributeKey::Colors, SurfaceScalarType::UInt8, image3,
          frame.colorsRgb.data(), FrameResidency::HostOnly)) ==
          TrackingStatusCode::Ok &&
      surfaceFrame.storage().setTensor(SurfaceTensor::external(
          SurfaceAttributeKey::Validity, SurfaceScalarType::UInt8, image1,
          frame.validity.data(), FrameResidency::HostOnly)) ==
          TrackingStatusCode::Ok;
  if (!tensorsAttached) {
    LogError("TrackingV3 smoke frame {} failed to attach SurfaceFrame tensors.",
             frame.sourceIndex);
    return false;
  }

  if (!frame.mask.empty() && frame.mask.type() == CV_8UC1 &&
      frame.mask.rows == rows && frame.mask.cols == cols) {
    (void)surfaceFrame.storage().setTensor(SurfaceTensor::external(
        SurfaceAttributeKey::Labels, SurfaceScalarType::UInt8, image1,
        frame.mask.ptr<void>(0), FrameResidency::HostOnly));
  }

  frame.surfaceFrame = surfaceFrame;
  return true;
}

class TrackingV3SmokeFrameSource final
    : public aidite::slam::tracking_v3::SurfaceFrameSource {
public:
  explicit TrackingV3SmokeFrameSource(
      const std::vector<TrackingV3SmokeFrame> &frames)
      : frames_(frames) {}

  aidite::slam::tracking_v3::TrackingResult<
      aidite::slam::tracking_v3::SurfaceFrameSourceOutput>
  nextFrame() override {
    using namespace aidite::slam::tracking_v3;

    SurfaceFrameSourceOutput output;
    if (nextIndex_ >= frames_.size()) {
      return TrackingResult<SurfaceFrameSourceOutput>::success(output);
    }

    const TrackingV3SmokeFrame &frame = frames_[nextIndex_++];
    output.frameId = frame.frameId;
    output.frame = frame.surfaceFrame;
    return TrackingResult<SurfaceFrameSourceOutput>::success(std::move(output));
  }

private:
  const std::vector<TrackingV3SmokeFrame> &frames_;
  std::size_t nextIndex_ = 0;
};

std::vector<TrackingV3SmokeFrame>
LoadTrackingV3SmokeFrames(const std::string &path, int startIdx, int endIdx,
                          int step, int maxFrames,
                          const aidite::slam::tracking_v3::
                              SurfaceFrameIslandFilterOptions
                                  &islandFilterOptions) {
  std::vector<TrackingV3SmokeFrame> frames;
  const int boundedFrameCount =
      step > 0 && endIdx >= startIdx ? ((endIdx - startIdx) / step) + 1 : 0;
  const int reserveFrameCount =
      maxFrames > 0 ? maxFrames : boundedFrameCount;
  // SurfaceFrame tensors below are non-owning views into TrackingV3SmokeFrame
  // buffers. Reserve the finite replay range up front so vector growth cannot
  // relocate already-attached frames and leave stale tensor pointers behind.
  frames.reserve(static_cast<std::size_t>(std::max(reserveFrameCount, 0)));

  int frameId = 0;
  for (int i = startIdx; i <= endIdx; i += step) {
    if (maxFrames > 0 && static_cast<int>(frames.size()) >= maxFrames) {
      break;
    }

    const std::filesystem::path folder =
        std::filesystem::path(path) / std::to_string(i);
    const std::filesystem::path fileDepth = folder / "0.exr";
    const std::filesystem::path fileNorm = folder / "1.exr";
    const std::filesystem::path fileColor = folder / "2.png";
    const std::filesystem::path fileMask = folder / "3.png";

    if (!std::filesystem::exists(fileDepth) ||
        !std::filesystem::exists(fileNorm) ||
        !std::filesystem::exists(fileColor)) {
      LogWarn("TrackingV3 smoke skip source frame {}: missing depth/normal/color files.",
              i);
      continue;
    }

    TrackingV3SmokeFrame frame;
    frame.sourceIndex = i;
    frame.frameId = ++frameId;
    frame.depth = ContinuousClone(cv::imread(fileDepth.string(),
                                             cv::IMREAD_UNCHANGED));
    frame.normal = ContinuousClone(cv::imread(fileNorm.string(),
                                              cv::IMREAD_UNCHANGED));
    frame.color = ContinuousClone(cv::imread(fileColor.string(),
                                             cv::IMREAD_UNCHANGED));
    if (std::filesystem::exists(fileMask)) {
      frame.mask = ContinuousClone(cv::imread(fileMask.string(),
                                              cv::IMREAD_UNCHANGED));
    }

    if (!BuildTrackingV3SmokeSurfaceFrame(frame, islandFilterOptions)) {
      LogWarn("TrackingV3 smoke skip source frame {}: failed to build SurfaceFrame.",
              i);
      --frameId;
      continue;
    }

    frames.push_back(std::move(frame));
  }

  return frames;
}

bool WriteTrackingV3PoseDiagnosticsCsv(
    const std::vector<aidite::slam::tracking_v3::
                          PriorPoseFineAlignerFrameDiagnostic> &diagnostics,
    const std::filesystem::path &fileName) {
  std::ofstream csv(fileName, std::ios::out | std::ios::trunc);
  if (!csv.is_open()) {
    LogWarn("TrackingV3 pose diagnostics failed to open CSV: {}",
            fileName.string());
    return false;
  }

  csv << "frameId,status,priorSource,initialValid,refinedValid,"
         "initialTx,initialTy,initialTz,refinedTx,refinedTy,refinedTz,"
         "initialStepMm,refinedStepMm,initToRefinedMm,initToRefinedRad,"
         "residual,overlap,correspondenceCount,iterationCount,confidence,"
         "pointToPlaneUsed,pointToPointFallbackUsed,pclGicpAttempted,"
         "pclGicpUsed,pclGicpFallbackUsed,pclGicpFailed,pclGicpDecision,"
         "internalIcpValid,internalIcpResidual,internalIcpOverlap,"
         "internalIcpCorr,internalIcpUpdateMm,internalIcpUpdateRad,"
         "pclGicpCandidateValid,pclGicpCandidateResidual,"
         "pclGicpCandidateOverlap,pclGicpCandidateCorr,"
         "pclGicpCandidateUpdateMm,pclGicpCandidateUpdateRad,"
         "pclGicpResidualRatio,pclGicpExtraUpdateMm,"
         "pclGicpExtraUpdateRad\n";
  csv << std::fixed << std::setprecision(6);

  bool hasPreviousInitial = false;
  bool hasPreviousRefined = false;
  Eigen::Vector3f previousInitial = Eigen::Vector3f::Zero();
  Eigen::Vector3f previousRefined = Eigen::Vector3f::Zero();

  for (const auto &diagnostic : diagnostics) {
    const Eigen::Vector3f initialT = PoseTranslation(diagnostic.initialPose);
    const Eigen::Vector3f refinedT = PoseTranslation(diagnostic.refinedPose);
    double initialStep = 0.0;
    double refinedStep = 0.0;
    if (diagnostic.initialPoseValid && hasPreviousInitial) {
      initialStep = static_cast<double>((initialT - previousInitial).norm());
    }
    if (diagnostic.refinedPoseValid && hasPreviousRefined) {
      refinedStep = static_cast<double>((refinedT - previousRefined).norm());
    }

    csv << diagnostic.frameId << ','
        << static_cast<int>(diagnostic.status) << ','
        << static_cast<int>(diagnostic.priorSource) << ','
        << (diagnostic.initialPoseValid ? 1 : 0) << ','
        << (diagnostic.refinedPoseValid ? 1 : 0) << ','
        << initialT.x() << ',' << initialT.y() << ',' << initialT.z() << ','
        << refinedT.x() << ',' << refinedT.y() << ',' << refinedT.z() << ','
        << initialStep << ',' << refinedStep << ','
        << diagnostic.poseUpdateTranslationMm << ','
        << diagnostic.poseUpdateRotationRad << ','
        << diagnostic.residual << ',' << diagnostic.overlap << ','
        << diagnostic.correspondenceCount << ','
        << diagnostic.iterationCount << ',' << diagnostic.confidence << ','
        << (diagnostic.pointToPlaneUsed ? 1 : 0) << ','
        << (diagnostic.pointToPointFallbackUsed ? 1 : 0) << ','
        << (diagnostic.pclGicpAttempted ? 1 : 0) << ','
        << (diagnostic.pclGicpUsed ? 1 : 0) << ','
        << (diagnostic.pclGicpFallbackUsed ? 1 : 0) << ','
        << (diagnostic.pclGicpFailed ? 1 : 0) << ','
        << static_cast<int>(diagnostic.pclGicpDecision) << ','
        << (diagnostic.internalIcpValid ? 1 : 0) << ','
        << diagnostic.internalIcpResidual << ','
        << diagnostic.internalIcpOverlap << ','
        << diagnostic.internalIcpCorrespondenceCount << ','
        << diagnostic.internalIcpPoseUpdateTranslationMm << ','
        << diagnostic.internalIcpPoseUpdateRotationRad << ','
        << (diagnostic.pclGicpCandidateValid ? 1 : 0) << ','
        << diagnostic.pclGicpCandidateResidual << ','
        << diagnostic.pclGicpCandidateOverlap << ','
        << diagnostic.pclGicpCandidateCorrespondenceCount << ','
        << diagnostic.pclGicpCandidatePoseUpdateTranslationMm << ','
        << diagnostic.pclGicpCandidatePoseUpdateRotationRad << ','
        << diagnostic.pclGicpResidualRatio << ','
        << diagnostic.pclGicpExtraPoseUpdateTranslationMm << ','
        << diagnostic.pclGicpExtraPoseUpdateRotationRad << '\n';

    if (diagnostic.initialPoseValid) {
      previousInitial = initialT;
      hasPreviousInitial = true;
    }
    if (diagnostic.refinedPoseValid) {
      previousRefined = refinedT;
      hasPreviousRefined = true;
    }
  }

  return true;
}

bool ExportTrackingV3PoseDiagnosticPointCloud(
    const std::vector<TrackingV3SmokeFrame> &frames,
    const std::vector<aidite::slam::tracking_v3::
                          PriorPoseFineAlignerFrameDiagnostic> &diagnostics,
    bool refinedPose, const char *fileName, const char *kind) {
  using namespace aidite::slam::tracking_v3;

  PointCloudSurfaceMap diagnosticMap;
  int integratedFrames = 0;
  for (const auto &diagnostic : diagnostics) {
    const bool poseValid =
        refinedPose ? diagnostic.refinedPoseValid : diagnostic.initialPoseValid;
    if (!poseValid || diagnostic.frameId <= 0 ||
        static_cast<std::size_t>(diagnostic.frameId) > frames.size()) {
      continue;
    }

    SurfaceMapIntegrationRequest request;
    request.frame = &frames[static_cast<std::size_t>(diagnostic.frameId - 1)]
                         .surfaceFrame;
    request.frameToMapPose =
        refinedPose ? diagnostic.refinedPose : diagnostic.initialPose;
    request.poseValid = true;
    auto update = diagnosticMap.integrate(request);
    if (!update) {
      LogWarn("TrackingV3 pose diagnostic map skip frame {} kind={} reason={}",
              diagnostic.frameId, kind, update.error.reason);
      continue;
    }
    ++integratedFrames;
  }

  PointCloudSurfaceMapSnapshot snapshot = diagnosticMap.snapshot();
  MeshData pointCloud{std::move(snapshot.vertices), std::move(snapshot.colors),
                      std::move(snapshot.normals),
                      std::vector<Eigen::Vector3i>{}};
  const auto &vertices = std::get<0>(pointCloud);
  const auto pcaExtents = ComputePcaBoundingBoxExtents(vertices);
  LogInfo("TRACKING_V3_POSE_DIAGNOSTIC_POINT_CLOUD_SUMMARY kind={} file={} frames={} vertices={} faces=0 pcaBBoxMm={:.3f}x{:.3f}x{:.3f}",
          kind, fileName, integratedFrames, vertices.size(), pcaExtents[0],
          pcaExtents[1], pcaExtents[2]);

  return ExportPlyFile(pointCloud, fileName);
}

bool ExportTrackingV3IdentityDiagnosticPointCloud(
    const std::vector<TrackingV3SmokeFrame> &frames) {
  using namespace aidite::slam::tracking_v3;

  PointCloudSurfaceMap identityMap;
  for (const auto &frame : frames) {
    SurfaceMapIntegrationRequest request;
    request.frame = &frame.surfaceFrame;
    request.frameToMapPose = Eigen::Matrix4f::Identity();
    request.poseValid = true;
    auto update = identityMap.integrate(request);
    if (!update) {
      LogWarn("TrackingV3 identity diagnostic map skip frame {} reason={}",
              frame.frameId, update.error.reason);
    }
  }

  PointCloudSurfaceMapSnapshot snapshot = identityMap.snapshot();
  MeshData pointCloud{std::move(snapshot.vertices), std::move(snapshot.colors),
                      std::move(snapshot.normals),
                      std::vector<Eigen::Vector3i>{}};
  const auto &vertices = std::get<0>(pointCloud);
  const auto pcaExtents = ComputePcaBoundingBoxExtents(vertices);
  LogInfo("TRACKING_V3_POSE_DIAGNOSTIC_POINT_CLOUD_SUMMARY kind=identity file={} frames={} vertices={} faces=0 pcaBBoxMm={:.3f}x{:.3f}x{:.3f}",
          kTrackingV3IdentityPointCloudPly, frames.size(), vertices.size(),
          pcaExtents[0], pcaExtents[1], pcaExtents[2]);

  return ExportPlyFile(pointCloud, kTrackingV3IdentityPointCloudPly);
}

int RunTrackingV3Smoke(const std::string &path, int startIdx, int endIdx,
                       int step, bool force20Frames,
                       const aidite::slam::tracking_v3::
                           SurfaceFrameIslandFilterOptions
                               &islandFilterOptions,
                       const aidite::slam::tracking_v3::
                           LegacyOctreeTsdfBackendOptions
                               &legacyOctreeOptions) {
  using namespace aidite::slam::tracking_v3;

  const int maxFrames = force20Frames ? kTrackingV3SmokeFrameCount : 0;
  auto frames =
      LoadTrackingV3SmokeFrames(path, startIdx, endIdx, step, maxFrames,
                                islandFilterOptions);
  if (force20Frames &&
      static_cast<int>(frames.size()) != kTrackingV3SmokeFrameCount) {
    LogError("TrackingV3 smoke20 requires {} frames, loaded {}.",
             kTrackingV3SmokeFrameCount, frames.size());
    return -2;
  }
  if (frames.empty()) {
    LogError("TrackingV3 smoke has no valid frames to process.");
    return -2;
  }

  TrackingFacade facade;
  TrackingV3SmokeFrameSource source(frames);
  PointCloudSurfaceMap pointMap;
  LegacyOctreeTsdfBackend legacyOctreeMap(legacyOctreeOptions);
  TrackingFusionSurfaceMap surfaceMap(pointMap, legacyOctreeMap);
  PassThroughPreprocessStage preprocessStage;
  StaticFrameQualityEvaluator qualityEvaluator;
  SurfaceMapReferenceProvider referenceProvider(surfaceMap);
  SequentialSurfacePoseProvider poseProvider;
  SequentialMotionPriorEstimator motionPrior(poseProvider);
  HighestConfidencePoseInitializer poseInitializer;
  PriorPoseFineAlignerOptions fineAlignerOptions;
  fineAlignerOptions.enablePclGicp = true;
  fineAlignerOptions.adoptPclGicp = false;
  PriorPoseFineAligner fineAligner(fineAlignerOptions);
  SurfacePoseValidator poseValidator;
  NullReLOCAdapter relocAdapter;
  HistoryStateCommitStage stateCommit(facade.defaultComponents().history());
  BasicTrackingPipeline surfaceMapPipeline(
      preprocessStage, qualityEvaluator, referenceProvider, motionPrior,
      poseInitializer, fineAligner, poseValidator, relocAdapter, stateCommit,
      facade.defaultComponents().metricsSink(),
      facade.defaultComponents().publisher(),
      facade.defaultComponents().scheduler(), &surfaceMap);
  SourceDrivenTrackingRuntime runtime;
  ComputeContext context;
  context.requestedResidency = FrameResidency::HostOnly;
  context.preferredBackend = ComputeBackendKind::Cpu;
  context.allowCpuFallback = true;

  const auto runtimeResult = runtime.run(facade, source, surfaceMapPipeline, context);
  const auto &runtimeSummary = runtimeResult.value;
  if (!runtimeResult) {
    LogError("TrackingV3 smoke runtime failed: code={} module={} reason={}",
             static_cast<int>(runtimeResult.code), runtimeResult.error.module,
             runtimeResult.error.reason);
    return static_cast<int>(runtimeResult.code);
  }

  PointCloudSurfaceMapSnapshot mapSnapshot = pointMap.snapshot();
  MeshData surfaceMapPointCloud{std::move(mapSnapshot.vertices),
                                std::move(mapSnapshot.colors),
                                std::move(mapSnapshot.normals),
                                std::vector<Eigen::Vector3i>{}};
  const auto &vertices = std::get<0>(surfaceMapPointCloud);
  const auto pcaExtents = ComputePcaBoundingBoxExtents(vertices);
  const auto &poseSummary = poseProvider.summary();
  const auto &alignSummary = fineAligner.summary();
  const auto &validatorSummary = poseValidator.summary();
  const auto indexStats = pointMap.spatialIndexStats();
  std::size_t rawValidTotal = 0;
  std::size_t filteredValidTotal = 0;
  std::size_t islandRemovedTotal = 0;
  std::size_t islandComponentTotal = 0;
  std::size_t islandRemovedComponentTotal = 0;
  for (const auto &frame : frames) {
    rawValidTotal += frame.rawValidCount;
    filteredValidTotal += frame.filteredValidCount;
    islandRemovedTotal += frame.islandRemovedCount;
    islandComponentTotal += frame.islandComponentCount;
    islandRemovedComponentTotal += frame.islandRemovedComponentCount;
  }
  LogInfo("TRACKING_V3_SURFACE_MAP_RUNTIME_SUMMARY loadedFrames={} processedFrames={} sourceFrames={} sourceExhausted={} sourceFailures={} frameStatus={} frameCompleted={} historySize={} schedulerEvents={} mapFrames={} mapVertices={} poseMode={} poseFrames={} poseLk={} poseOrdered={} poseConstantVelocity={} poseCentroid={} poseRejectedMotion={} poseFailed={} poseLastResidual={:.3f} poseLastConfidence={:.3f} alignFrames={} alignBootstrap={} alignIcp={} alignFailed={} alignInitialFallback={} alignLargeUpdateReject={} alignPointToPlaneCandidate={} alignPointToPlane={} alignPointToPointFallback={} alignPclGicpCandidate={} alignPclGicp={} alignPclGicpFallback={} alignPclGicpFailed={} alignPclGicpRejectDisabled={} alignPclGicpRejectResidual={} alignPclGicpRejectPoseUpdate={} alignPclGicpRejectUpdateGrowth={} alignPclGicpRejectOverlap={} alignPclGicpRejectCorr={} alignPclGicpInternalUnavailable={} alignLastResidual={:.3f} alignLastOverlap={:.3f} alignLastCorr={} alignLastIter={}",
          frames.size(), runtimeSummary.facadeSummary.processedFrameCount,
          runtimeSummary.sourceDiagnostics.frameCount,
          runtimeSummary.sourceDiagnostics.exhaustedCount,
          runtimeSummary.sourceDiagnostics.failureCount,
          static_cast<int>(runtimeSummary.frameStatus),
          runtimeSummary.frameCompleted,
          runtimeSummary.facadeSummary.historySize,
          runtimeSummary.facadeSummary.schedulerEventCount,
          pointMap.integratedFrameCount(), pointMap.vertexCount(),
          poseProvider.modeName(), poseSummary.processedFrameCount,
          poseSummary.lkAcceptedFrameCount,
          poseSummary.orderedRigidFallbackFrameCount,
          poseSummary.constantVelocityFallbackFrameCount,
          poseSummary.centroidFallbackFrameCount,
          poseSummary.rejectedMotionFrameCount,
          poseSummary.failedFrameCount,
          poseSummary.lastResidual, poseSummary.lastConfidence,
          alignSummary.alignmentCount, alignSummary.bootstrapCount,
          alignSummary.refinedCount, alignSummary.failedCount,
          alignSummary.initialPoseFallbackCount,
          alignSummary.rejectedLargeUpdateCount,
          alignSummary.pointToPlaneCandidateCount,
          alignSummary.pointToPlaneCount,
          alignSummary.pointToPointFallbackCount,
          alignSummary.pclGicpCandidateCount,
          alignSummary.pclGicpCount,
          alignSummary.pclGicpFallbackCount,
          alignSummary.pclGicpFailedCount,
          alignSummary.pclGicpRejectedDisabledCount,
          alignSummary.pclGicpRejectedResidualCount,
          alignSummary.pclGicpRejectedPoseUpdateCount,
          alignSummary.pclGicpRejectedUpdateGrowthCount,
          alignSummary.pclGicpRejectedOverlapCount,
          alignSummary.pclGicpRejectedCorrespondenceCount,
          alignSummary.pclGicpInternalUnavailableCount,
          alignSummary.lastResidual, alignSummary.lastOverlap,
          alignSummary.lastCorrespondenceCount, alignSummary.lastIterationCount);
  LogInfo("TRACKING_V3_SURFACE_MAP_VALIDATION_SUMMARY evaluated={} accepted={} rejected={} bootstrapAccepted={} lowConfidence={} lowOverlap={} lowCorr={} highResidual={} largeJump={} lowFrameQuality={} unstable={} lastDecision={} lastReason={} lastResidual={:.3f} lastOverlap={:.3f} lastCorr={} lastConfidence={:.3f} lastPoseUpdateMm={:.3f} lastPoseUpdateRad={:.6f} lastFrameValidRatio={:.6f}",
          validatorSummary.evaluatedCount,
          validatorSummary.acceptedCount,
          validatorSummary.rejectedCount,
          validatorSummary.bootstrapAcceptedCount,
          validatorSummary.lowConfidenceCount,
          validatorSummary.lowOverlapCount,
          validatorSummary.lowCorrespondenceCount,
          validatorSummary.highResidualCount,
          validatorSummary.largeJumpCount,
          validatorSummary.lowFrameQualityCount,
          validatorSummary.unstableAlignmentCount,
          static_cast<int>(validatorSummary.lastDecisionType),
          static_cast<int>(validatorSummary.lastReason),
          validatorSummary.lastResidual,
          validatorSummary.lastOverlap,
          validatorSummary.lastCorrespondenceCount,
          validatorSummary.lastConfidence,
          validatorSummary.lastPoseUpdateTranslationMm,
          validatorSummary.lastPoseUpdateRotationRad,
          validatorSummary.lastFrameValidRatio);
  LogInfo("TRACKING_V3_SURFACE_MAP_INDEX_SUMMARY backend=voxel voxelSizeMm={:.3f} indexedVertices={} voxels={} nearestQueries={} nearestHits={} nearestCandidates={} avgCandidatesPerQuery={:.3f}",
          indexStats.voxelSizeMm,
          indexStats.indexedPointCount,
          indexStats.voxelCount,
          indexStats.nearestQueryCount,
          indexStats.nearestHitCount,
          indexStats.nearestCandidateCount,
          indexStats.averageCandidatesPerQuery());
  LogInfo("TRACKING_V3_SURFACE_MAP_INPUT_CLEAN_SUMMARY filter=frame-island range={} distMm={:.3f} minComponent={} rawValid={} filteredValid={} removedPoints={} components={} removedComponents={}",
          islandFilterOptions.neighborhoodRadius,
          islandFilterOptions.distanceThresholdMm,
          islandFilterOptions.minComponentSize,
          rawValidTotal,
          filteredValidTotal,
          islandRemovedTotal,
          islandComponentTotal,
          islandRemovedComponentTotal);

  const auto &poseDiagnostics = fineAligner.frameDiagnostics();
  const auto initialPathStats = ComputePosePathStats(poseDiagnostics, false);
  const auto refinedPathStats = ComputePosePathStats(poseDiagnostics, true);
  const auto refineStats = ComputePoseRefineStats(poseDiagnostics);
  LogInfo("TRACKING_V3_POSE_PATH_SUMMARY kind=initial poses={} pcaBBoxMm={:.3f}x{:.3f}x{:.3f} cumulativeTranslationMm={:.3f} maxStepTranslationMm={:.3f} firstToLastTranslationMm={:.3f}",
          initialPathStats.poseCount, initialPathStats.pcaBBoxMm[0],
          initialPathStats.pcaBBoxMm[1], initialPathStats.pcaBBoxMm[2],
          initialPathStats.cumulativeTranslationMm,
          initialPathStats.maxStepTranslationMm,
          initialPathStats.firstToLastTranslationMm);
  LogInfo("TRACKING_V3_POSE_PATH_SUMMARY kind=refined poses={} pcaBBoxMm={:.3f}x{:.3f}x{:.3f} cumulativeTranslationMm={:.3f} maxStepTranslationMm={:.3f} firstToLastTranslationMm={:.3f}",
          refinedPathStats.poseCount, refinedPathStats.pcaBBoxMm[0],
          refinedPathStats.pcaBBoxMm[1], refinedPathStats.pcaBBoxMm[2],
          refinedPathStats.cumulativeTranslationMm,
          refinedPathStats.maxStepTranslationMm,
          refinedPathStats.firstToLastTranslationMm);
  LogInfo("TRACKING_V3_POSE_REFINE_SUMMARY frames={} avgUpdateTranslationMm={:.3f} maxUpdateTranslationMm={:.3f} avgUpdateRotationRad={:.6f} maxUpdateRotationRad={:.6f}",
          refineStats.frameCount, refineStats.averageUpdateTranslationMm,
          refineStats.maxUpdateTranslationMm,
          refineStats.averageUpdateRotationRad,
          refineStats.maxUpdateRotationRad);
  if (WriteTrackingV3PoseDiagnosticsCsv(poseDiagnostics,
                                        kTrackingV3PoseDiagnosticsCsv)) {
    LogInfo("TRACKING_V3_POSE_DIAGNOSTICS_CSV file={} rows={}",
            kTrackingV3PoseDiagnosticsCsv, poseDiagnostics.size());
  }
  if (!ExportTrackingV3IdentityDiagnosticPointCloud(frames)) {
    return -1;
  }
  if (!ExportTrackingV3PoseDiagnosticPointCloud(
          frames, poseDiagnostics, false, kTrackingV3InitialPosePointCloudPly,
          "initial")) {
    return -1;
  }
  if (!ExportTrackingV3PoseDiagnosticPointCloud(
          frames, poseDiagnostics, true, kTrackingV3RefinedPosePointCloudPly,
          "refined")) {
    return -1;
  }
  LogInfo("TRACKING_V3_SURFACE_MAP_POINT_CLOUD_SUMMARY file={} vertices={} faces=0 pcaBBoxMm={:.3f}x{:.3f}x{:.3f} poseMode={}",
          kTrackingV3PointCloudSurfaceMapPly, vertices.size(), pcaExtents[0],
          pcaExtents[1], pcaExtents[2], poseProvider.modeName());

  if (!ExportPlyFile(surfaceMapPointCloud, kTrackingV3PointCloudSurfaceMapPly)) {
    return -1;
  }

  auto octreeMeshResult = surfaceMap.extractMesh();
  if (!octreeMeshResult) {
    LogError("TrackingV3 legacy Octree TSDF mesh extraction failed: code={} reason={}.",
             static_cast<int>(octreeMeshResult.code),
             octreeMeshResult.error.reason);
    return static_cast<int>(octreeMeshResult.code);
  }
  MeshData octreeMesh{std::move(octreeMeshResult.value.vertices),
                      std::move(octreeMeshResult.value.colors),
                      std::move(octreeMeshResult.value.normals),
                      std::move(octreeMeshResult.value.faces)};
  const auto &octreeVertices = std::get<0>(octreeMesh);
  const auto &octreeFaces = std::get<3>(octreeMesh);
  const auto octreePcaExtents = ComputePcaBoundingBoxExtents(octreeVertices);
  const auto &legacyStats = legacyOctreeMap.stats();
  const auto &fusionEligibility = surfaceMap.fusionEligibilitySummary();
  const auto &fusionEligibilityOptions = surfaceMap.fusionEligibilityOptions();
  const auto &fusionReference = surfaceMap.referenceSummary();
  LogInfo("TRACKING_V3_REFERENCE_SUMMARY requested={} meshCandidate={} meshPatch={} pointMapFallback={} meshAdoptionDisabled={} meshRejectMissingPose={} meshRejectQuality={} meshRejectPointMapBetter={} tsdfRaycastCandidate={} tsdfRaycastReference={} tsdfRaycastAdoptionDisabled={} tsdfRaycastRejectMissingContext={} tsdfRaycastRejectQuality={} tsdfRaycastRejectPointMapBetter={} mapProjectiveCandidate={} mapProjectiveReference={} mapProjectiveAdoptionDisabled={} mapProjectiveRejectMissingContext={} mapProjectiveRejectFusionContext={} mapProjectiveRejectQuality={} mapProjectiveRejectPointMapBetter={} mapProjectiveRejectPoseStep={} guideCandidate={} guideFrameReference={} guideAdoptionDisabled={} guideRejectMissingContext={} guideRejectQuality={} guideRejectPointMapBetter={} guideRejectPoseStep={} guideRejectFusionRisk={} guideRejectConsecutive={} meshRefresh={} meshRefreshSkipped={} meshRefreshFailed={} lastMeshFrames={} lastMeshVertices={} lastMeshFaces={} lastMeshStatus={} lastMeshValid={} lastMeshOverlap={:.3f} lastTsdfRaycastValid={} lastTsdfRaycastOverlap={:.3f} lastMapProjectiveValid={} lastMapProjectiveOverlap={:.3f} lastMapProjectiveFrames={} lastMapProjectiveFusionEligibleFrames={} lastMapProjectivePoints={} lastMapProjectiveStepMm={:.3f} lastMapProjectiveStepRad={:.6f} lastGuideValid={} lastGuideOverlap={:.3f} lastGuideStepMm={:.3f} lastGuideStepRad={:.6f} lastGuideConsecutive={} lastPointMapValid={} lastPointMapOverlap={:.3f} meshMinValid={} meshMinOverlap={:.3f} meshMaxOverlapDrop={:.3f} tsdfRaycastMinValid={} tsdfRaycastMinOverlap={:.3f} tsdfRaycastMaxOverlapDrop={:.3f} mapProjectiveMinFrames={} mapProjectiveMaxFrames={} mapProjectiveMinEligibleFrames={} mapProjectiveMinValid={} mapProjectiveMinOverlap={:.3f} mapProjectiveMaxOverlapDrop={:.3f} mapProjectiveMaxStepMm={:.3f} mapProjectiveMaxStepRad={:.6f} guideMinValid={} guideMinOverlap={:.3f} guideMaxOverlapDrop={:.3f} guideMaxStepMm={:.3f} guideMaxStepRad={:.6f} guideRequireLastFusionEligible={} guideMaxConsecutive={}",
          fusionReference.requestedCount,
          fusionReference.meshCandidateCount,
          fusionReference.meshReferenceCount,
          fusionReference.pointMapFallbackCount,
          fusionReference.meshAdoptionDisabledCount,
          fusionReference.meshMissingPoseRejectCount,
          fusionReference.meshQualityRejectCount,
          fusionReference.meshPointMapBetterRejectCount,
          fusionReference.tsdfRaycastCandidateCount,
          fusionReference.tsdfRaycastReferenceCount,
          fusionReference.tsdfRaycastAdoptionDisabledCount,
          fusionReference.tsdfRaycastMissingContextRejectCount,
          fusionReference.tsdfRaycastQualityRejectCount,
          fusionReference.tsdfRaycastPointMapBetterRejectCount,
          fusionReference.mapProjectiveCandidateCount,
          fusionReference.mapProjectiveReferenceCount,
          fusionReference.mapProjectiveAdoptionDisabledCount,
          fusionReference.mapProjectiveMissingContextRejectCount,
          fusionReference.mapProjectiveFusionContextRejectCount,
          fusionReference.mapProjectiveQualityRejectCount,
          fusionReference.mapProjectivePointMapBetterRejectCount,
          fusionReference.mapProjectivePoseStepRejectCount,
          fusionReference.guideFrameCandidateCount,
          fusionReference.guideFrameReferenceCount,
          fusionReference.guideFrameAdoptionDisabledCount,
          fusionReference.guideFrameMissingContextRejectCount,
          fusionReference.guideFrameQualityRejectCount,
          fusionReference.guideFramePointMapBetterRejectCount,
          fusionReference.guideFramePoseStepRejectCount,
          fusionReference.guideFrameFusionRiskRejectCount,
          fusionReference.guideFrameConsecutiveRejectCount,
          fusionReference.meshRefreshCount,
          fusionReference.meshRefreshSkippedCount,
          fusionReference.meshRefreshFailedCount,
          fusionReference.lastMeshIntegratedFrameCount,
          fusionReference.lastMeshVertexCount,
          fusionReference.lastMeshFaceCount,
          static_cast<int>(fusionReference.lastMeshStatus),
          fusionReference.lastMeshReferenceValidCount,
          fusionReference.lastMeshReferenceOverlap,
          fusionReference.lastTsdfRaycastReferenceValidCount,
          fusionReference.lastTsdfRaycastReferenceOverlap,
          fusionReference.lastMapProjectiveReferenceValidCount,
          fusionReference.lastMapProjectiveReferenceOverlap,
          fusionReference.lastMapProjectiveFrameCount,
          fusionReference.lastMapProjectiveFusionEligibleFrameCount,
          fusionReference.lastMapProjectivePointCount,
          fusionReference.lastMapProjectivePredictedStepMm,
          fusionReference.lastMapProjectivePredictedRotationRad,
          fusionReference.lastGuideFrameReferenceValidCount,
          fusionReference.lastGuideFrameReferenceOverlap,
          fusionReference.lastGuideFramePredictedStepMm,
          fusionReference.lastGuideFramePredictedRotationRad,
          fusionReference.lastGuideFrameConsecutiveCount,
          fusionReference.lastPointMapReferenceValidCount,
          fusionReference.lastPointMapReferenceOverlap,
          surfaceMap.referenceOptions().minMeshReferenceValidCount,
          surfaceMap.referenceOptions().minMeshReferenceOverlap,
          surfaceMap.referenceOptions().maxMeshReferenceOverlapDropFromPointMap,
          surfaceMap.referenceOptions().minTsdfRaycastReferenceValidCount,
          surfaceMap.referenceOptions().minTsdfRaycastReferenceOverlap,
          surfaceMap.referenceOptions().maxTsdfRaycastReferenceOverlapDropFromPointMap,
          surfaceMap.referenceOptions().minMapProjectiveReferenceFrames,
          surfaceMap.referenceOptions().maxMapProjectiveReferenceFrames,
          surfaceMap.referenceOptions().minMapProjectiveFusionEligibleFrames,
          surfaceMap.referenceOptions().minMapProjectiveReferenceValidCount,
          surfaceMap.referenceOptions().minMapProjectiveReferenceOverlap,
          surfaceMap.referenceOptions().maxMapProjectiveReferenceOverlapDropFromPointMap,
          surfaceMap.referenceOptions().maxMapProjectivePredictedStepMm,
          surfaceMap.referenceOptions().maxMapProjectivePredictedRotationRad,
          surfaceMap.referenceOptions().minGuideFrameReferenceValidCount,
          surfaceMap.referenceOptions().minGuideFrameReferenceOverlap,
          surfaceMap.referenceOptions().maxGuideFrameReferenceOverlapDropFromPointMap,
          surfaceMap.referenceOptions().maxGuideFramePredictedStepMm,
          surfaceMap.referenceOptions().maxGuideFramePredictedRotationRad,
          surfaceMap.referenceOptions().requireLastFusionEligibleForGuideFrameReference,
          surfaceMap.referenceOptions().maxConsecutiveGuideFrameReferences);
  LogInfo("TRACKING_V3_FUSION_ELIGIBILITY_SUMMARY evaluated={} eligible={} skipped={} integrated={} bootstrapAccepted={} insufficientPoints={} lowValidRatio={} initialOnly={} unstable={} lowOverlap={} lowCorr={} highResidual={} largePoseUpdate={} largeStep={} lastFrameId={} lastReason={} lastStepMm={:.3f} minValidPoints={} minOverlap={:.3f} minCorr={} maxResidualMm={:.3f} maxStepMm={:.3f}",
          fusionEligibility.evaluatedCount,
          fusionEligibility.eligibleCount,
          fusionEligibility.skippedCount,
          fusionEligibility.integratedFrameCount,
          fusionEligibility.bootstrapAcceptedCount,
          fusionEligibility.insufficientPointsCount,
          fusionEligibility.lowValidRatioCount,
          fusionEligibility.initialOnlyAfterBootstrapCount,
          fusionEligibility.unstableAlignmentCount,
          fusionEligibility.lowOverlapCount,
          fusionEligibility.lowCorrespondenceCount,
          fusionEligibility.highResidualCount,
          fusionEligibility.largePoseUpdateCount,
          fusionEligibility.largeStepFromLastFusionCount,
          fusionEligibility.lastFrameId,
          fusionEligibilityReasonName(fusionEligibility.lastReason),
          fusionEligibility.lastStepFromLastFusionMm,
          fusionEligibilityOptions.minValidPointCount,
          fusionEligibilityOptions.minOverlap,
          fusionEligibilityOptions.minCorrespondenceCount,
          fusionEligibilityOptions.maxResidualMm,
          fusionEligibilityOptions.maxStepFromLastFusionMm);
  LogInfo("TRACKING_V3_FUSION_FRAMESET_SUMMARY eligibleFrames={} skippedFrames={}",
          FormatFrameIdsCompact(fusionEligibility.eligibleFrameIds),
          FormatFrameIdsCompact(fusionEligibility.skippedFrameIds));
  const double avgSpaceContribution =
      legacyStats.spaceContributionCheckedFrameCount > 0
          ? static_cast<double>(legacyStats.spaceContributionPointCount) /
                static_cast<double>(legacyStats.spaceContributionCheckedFrameCount)
          : 0.0;
  LogInfo("TRACKING_V3_LEGACY_OCTREE_TSDF_SUMMARY file={} frames={} attemptedPoints={} acceptedInputPoints={} depthRangeRejected={} consistencyQueued={} consistencyReady={} consistencyVotes={} consistencyRemoved={} spaceContributionChecks={} spaceContributionTotal={} spaceContributionAvg={:.3f} spaceContributionMin={} spaceContributionMax={} spaceContributionBelowThreshold={} spaceContributionThreshold={} raycastRefRequests={} raycastRefSuccess={} raycastRefFailure={} raycastRefGuidePoints={} raycastRefValid={} raycastRefOverlap={:.3f} validLeaves={} vertices={} faces={} pcaBBoxMm={:.3f}x{:.3f}x{:.3f} treeDepth={} pointDisMm={:.3f} depthFilter={} consistencyFilter={} consistencyQueueSize={} consistencyDeleteDisMm={:.3f} consistencyCorrDisMm={:.3f}",
          kTrackingV3OctreeTsdfFusionMeshPly,
          legacyStats.integratedFrameCount,
          legacyStats.attemptedPointCount,
          legacyStats.acceptedInputPointCount,
          legacyStats.depthRangeRejectedPointCount,
          legacyStats.consistencyQueuedFrameCount,
          legacyStats.consistencyReadyFrameCount,
          legacyStats.consistencyVoteCount,
          legacyStats.consistencyRemovedPointCount,
          legacyStats.spaceContributionCheckedFrameCount,
          legacyStats.spaceContributionPointCount,
          avgSpaceContribution,
          legacyStats.spaceContributionMinPointCount,
          legacyStats.spaceContributionMaxPointCount,
          legacyStats.spaceContributionBelowThresholdFrameCount,
          legacyOctreeOptions.spaceContributionThreshold,
          legacyStats.raycastReferenceRequestCount,
          legacyStats.raycastReferenceSuccessCount,
          legacyStats.raycastReferenceFailureCount,
          legacyStats.raycastReferenceGuidePointCount,
          legacyStats.raycastReferenceValidPointCount,
          legacyStats.raycastReferenceOverlap,
          legacyStats.validLeafCount,
          octreeVertices.size(),
          octreeFaces.size(),
          octreePcaExtents[0],
          octreePcaExtents[1],
          octreePcaExtents[2],
          legacyOctreeOptions.treeDepth,
          legacyOctreeOptions.pointDisMm,
          legacyOctreeOptions.enableDepthRangeFilter ? "enabled" : "disabled",
          legacyOctreeOptions.enableFrameConsistencyFilter ? "enabled" : "disabled",
          legacyOctreeOptions.consistencyQueueSize,
          legacyOctreeOptions.consistencyDeleteDistanceMm,
          legacyOctreeOptions.consistencyCorrDistanceMm);
  if (!ExportPlyFile(octreeMesh, kTrackingV3OctreeTsdfFusionMeshPly)) {
    return -1;
  }

  return 0;
}
} // namespace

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
    const auto pcaExtents = ComputePcaBoundingBoxExtents(vertices);
    LogInfo(
        "PLY_EXPORT_SUMMARY file={} vertices={} faces={} pcaBBoxMm={:.3f}x{:.3f}x{:.3f}",
        fileName,
        vertices.size(),
        faces.size(),
        pcaExtents[0],
        pcaExtents[1],
        pcaExtents[2]);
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

  if (IsTrackingV3SmokeMode(endMode)) {
    const auto islandFilterOptions =
        LoadTrackingV3IslandFilterOptions(jsonConfig);
    const auto legacyOctreeOptions =
        LoadTrackingV3LegacyOctreeOptions(jsonConfig);
    LogInfo("SlamSample: Running Tracking V3 smoke mode '{}' with path={} startIdx={} endIdx={} step={}.",
            endMode, path, startIdx, endIdx, step);
    return RunTrackingV3Smoke(path, startIdx, endIdx, step,
                              IsTrackingV3Smoke20Mode(endMode),
                              islandFilterOptions,
                              legacyOctreeOptions);
  }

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
          ExportPlyFile(pauseMeshDataBfOpt, kPauseBeforeOptimizationFrontPly);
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
          ExportPlyFile(pauseMeshData, kPauseAfterOptimizationFrontPly);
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

  // 6. 可选保存最终融合结果。此处未必经过二次优化，避免使用 AftOpt 命名。
  if (enableVtkDisplay || exportMeshArtifacts) {
    mastercontrol::MeshData finalFusionMeshFront;
    slam.GetFusionData(finalFusionMeshFront, true, true);
    if (enableVtkDisplay) {
      ShowMeshVTK(finalFusionMeshFront, "Self destroying in few seconds", 5);
    }
    if (exportMeshArtifacts) {
      ExportPlyFile(finalFusionMeshFront, kFinalFusionFrontPly);
    }
  }
  if (enableVtkDisplay || exportMeshArtifacts) {
    mastercontrol::MeshData finalFusionMeshBack;
    slam.GetFusionData(finalFusionMeshBack, true, false);
    if (enableVtkDisplay) {
      ShowMeshVTK(finalFusionMeshBack, "Self destroying in few seconds", 5);
    }
    if (exportMeshArtifacts && MeshHasVertices(finalFusionMeshBack)) {
      ExportPlyFile(finalFusionMeshBack, kFinalFusionBackPly);
    } else if (exportMeshArtifacts) {
      LogDebug("SlamSample: Skip {} export because background fusion field is empty.",
               kFinalFusionBackPly);
    }
  }
  if (endMode != "stop") {
    slam.Stop();
  }
}
