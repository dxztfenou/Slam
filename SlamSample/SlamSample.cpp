#include "SlamInterface.h"

#include "Log.h"
#include "TrackingV3/Align/PriorPoseFineAligner.h"
#include "TrackingV3/Backend/CudaRuntimeProbe.h"
#include "TrackingV3/Backend/CudaTsdfSurfaceState.h"
#include "TrackingV3/Coarse/LegacyRaycastParticleCoarseAligner.h"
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
#include "TrackingV3/Prior/DiagnosticMotionPriorEstimator.h"
#include "TrackingV3/Prior/LkMotionPriorEstimator.h"
#include "TrackingV3/Prior/SequentialMotionPriorEstimator.h"
#include "TrackingV3/Publish/NullResultPublisher.h"
#include "TrackingV3/Quality/StaticFrameQualityEvaluator.h"
#include "TrackingV3/Recovery/LegacyFeatureReLOCAdapter.h"
#include "TrackingV3/Reference/CpuSurfaceMapTrackingReferenceMapService.h"
#include "TrackingV3/Reference/SurfaceMapReferenceProvider.h"
#include "TrackingV3/Reference/TrackingReferenceRecoverySurfaceMap.h"
#include "TrackingV3/Reference/TrackingReferenceSurfaceMapService.h"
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
#include <condition_variable>
#include <cctype>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <ctime>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <Eigen/Eigenvalues>
#include <opencv2/opencv.hpp>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <thread>
#include <unordered_map>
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
constexpr const char *kTrackingV3MotionPriorDiagnosticsCsv =
    "TrackingV3MotionPriorDiagnostics.csv";
constexpr const char *kTrackingV3WorldPoseDiagnosticsCsv =
    "TrackingV3WorldPoseDiagnostics.csv";
constexpr const char *kTrackingV3WorldPoseTextDump =
    "TrackingV3WorldPoses.txt";
constexpr const char *kTrackingV3ReferenceDiagnosticsCsv =
    "TrackingV3ReferenceDiagnostics.csv";
constexpr const char *kLegacyWorldPoseDiagnosticsCsv =
    "LegacyWorldPoseDiagnostics.csv";
constexpr const char *kLegacyFramePoseDiagnosticsCsv =
    "LegacyFramePoseDiagnostics.csv";
constexpr const char *kLegacyWorldPoseTextDump =
    "LegacyWorldPoses.txt";
constexpr const char *kLegacyWorldPoseSummaryJson =
    "LegacyWorldPoseSummary.json";
constexpr int kTrackingV3SmokeFrameCount = 20;

struct TrackingV3SmokeOutputOptions {
  bool exportDiagnosticPointClouds = false;
  bool exportPointCloudSurfaceMap = false;
  bool exportOctreeTsdfMesh = false;
};

cv::Mat BuildLegacySlamSampleCameraMatrix() {
  return (cv::Mat_<double>(4, 4)
          << 1, 0, 0, 52.06142997741699,
             0, 1, 0, -221.489465713501,
             0, 0, 0, 3202.82728194167,
             0, 0, -0.05515463140342577, 31.56884695474645);
}

aidite::slam::tracking_v3::SurfaceCameraModel
TrackingV3CameraModelFromLegacyMatrix(const cv::Mat &cameraParamsQ) {
  aidite::slam::tracking_v3::SurfaceCameraModel camera;
  if (cameraParamsQ.rows < 3 || cameraParamsQ.cols < 4 ||
      cameraParamsQ.depth() != CV_64F) {
    return camera;
  }

  camera.fx = cameraParamsQ.at<double>(2, 3);
  camera.fy = cameraParamsQ.at<double>(2, 3);
  camera.cx = -cameraParamsQ.at<double>(0, 3);
  camera.cy = -cameraParamsQ.at<double>(1, 3);
  camera.valid = std::isfinite(camera.fx) && std::isfinite(camera.fy) &&
                 std::isfinite(camera.cx) && std::isfinite(camera.cy) &&
                 std::abs(camera.fx) > 1.0e-9 &&
                 std::abs(camera.fy) > 1.0e-9;
  return camera;
}

std::filesystem::path gCurrentLogFilePath;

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

std::string NormalizePolicyToken(std::string value) {
  value = LowerAscii(std::move(value));
  value.erase(std::remove_if(value.begin(), value.end(),
                             [](unsigned char c) {
                               return c == '-' || c == '_' ||
                                      std::isspace(c) != 0;
                             }),
              value.end());
  return value;
}

enum class TrackingV3FallbackPolicy {
  Default,
  LegacyTsdfReferenceRescue,
  LegacyGuideFrameReferenceRescue,
  LegacyRaycastParticleReferenceRescue,
};

const char *TrackingV3FallbackPolicyName(TrackingV3FallbackPolicy policy) {
  switch (policy) {
  case TrackingV3FallbackPolicy::Default:
    return "default";
  case TrackingV3FallbackPolicy::LegacyTsdfReferenceRescue:
    return "legacyTsdfReferenceRescue";
  case TrackingV3FallbackPolicy::LegacyGuideFrameReferenceRescue:
    return "legacyGuideFrameReferenceRescue";
  case TrackingV3FallbackPolicy::LegacyRaycastParticleReferenceRescue:
    return "legacyRaycastParticleReferenceRescue";
  }
  return "default";
}

TrackingV3FallbackPolicy ParseTrackingV3FallbackPolicy(
    const std::string &policyName) {
  const std::string token = NormalizePolicyToken(policyName);
  if (token.empty() || token == "default" || token == "conservative" ||
      token == "none") {
    return TrackingV3FallbackPolicy::Default;
  }
  if (token == "legacytsdfreferencerescue" ||
      token == "legacyreferencerescue" ||
      token == "tsdfreferencerescue") {
    return TrackingV3FallbackPolicy::LegacyTsdfReferenceRescue;
  }
  if (token == "legacyguideframereferencerescue" ||
      token == "guideframereferencerescue" ||
      token == "guidereferencerescue") {
    return TrackingV3FallbackPolicy::LegacyGuideFrameReferenceRescue;
  }
  if (token == "legacyraycastparticlereferencerescue" ||
      token == "raycastparticlereferencerescue" ||
      token == "legacytsdfparticlereferencerescue" ||
      token == "tsdfparticlereferencerescue") {
    return TrackingV3FallbackPolicy::LegacyRaycastParticleReferenceRescue;
  }

  LogWarn("TrackingV3 unknown fallbackPolicy='{}'; using default.",
          policyName);
  return TrackingV3FallbackPolicy::Default;
}

TrackingV3FallbackPolicy LoadTrackingV3FallbackPolicy(
    const std::string &jsonConfig) {
  if (jsonConfig.empty()) {
    return TrackingV3FallbackPolicy::Default;
  }

  const auto root = nlohmann::json::parse(jsonConfig, nullptr, false);
  if (root.is_discarded() || !root.contains("trackingV3") ||
      !root["trackingV3"].is_object()) {
    return TrackingV3FallbackPolicy::Default;
  }

  const auto &trackingV3 = root["trackingV3"];
  if (trackingV3.contains("fallbackPolicy") &&
      trackingV3["fallbackPolicy"].is_string()) {
    return ParseTrackingV3FallbackPolicy(
        trackingV3["fallbackPolicy"].get<std::string>());
  }
  if (trackingV3.contains("reference") &&
      trackingV3["reference"].is_object()) {
    const auto &reference = trackingV3["reference"];
    if (reference.contains("fallbackPolicy") &&
        reference["fallbackPolicy"].is_string()) {
      return ParseTrackingV3FallbackPolicy(
          reference["fallbackPolicy"].get<std::string>());
    }
  }
  return TrackingV3FallbackPolicy::Default;
}

void ApplyTrackingV3FallbackPolicy(
    TrackingV3FallbackPolicy policy,
    aidite::slam::tracking_v3::TrackingFusionReferenceOptions &options) {
  switch (policy) {
  case TrackingV3FallbackPolicy::Default:
    return;
  case TrackingV3FallbackPolicy::LegacyTsdfReferenceRescue:
    options.tsdfRaycastReferenceEnabled = true;
    options.adoptTsdfRaycastReference = false;
    options.allowTsdfRaycastReferenceRescue = true;
    return;
  case TrackingV3FallbackPolicy::LegacyRaycastParticleReferenceRescue:
    options.tsdfRaycastReferenceEnabled = true;
    options.adoptTsdfRaycastReference = false;
    options.allowTsdfRaycastReferenceRescue = true;
    options.mapProjectiveReferenceEnabled = true;
    return;
  case TrackingV3FallbackPolicy::LegacyGuideFrameReferenceRescue:
    options.guideFrameReferenceEnabled = true;
    options.adoptGuideFrameReference = true;
    options.allowGuideFramePointMapRescue = true;
    return;
  }
}

void ApplyTrackingV3FallbackPolicy(
    TrackingV3FallbackPolicy policy,
    aidite::slam::tracking_v3::PriorPoseFineAlignerOptions &options) {
  (void)policy;
  (void)options;
}

void ApplyTrackingV3FallbackPolicy(
    TrackingV3FallbackPolicy policy,
    aidite::slam::tracking_v3::BasicTrackingPipelineOptions &options) {
  switch (policy) {
  case TrackingV3FallbackPolicy::Default:
  case TrackingV3FallbackPolicy::LegacyGuideFrameReferenceRescue:
    return;
  case TrackingV3FallbackPolicy::LegacyTsdfReferenceRescue:
    options.retryRecoverableWithTsdfRaycastReference = true;
    return;
  case TrackingV3FallbackPolicy::LegacyRaycastParticleReferenceRescue:
    options.preferTsdfRaycastReference = true;
    options.retryRecoverableWithTsdfRaycastReference = true;
    options.retryRecoverableWithLegacyIcpReference = true;
    options.retryParticlePriorBeforeReferenceRescue = true;
    options.arbitrateAcceptedUngroundedReference = true;
    options.diagnoseLegacyIcpReferenceForRelocTrigger = true;
    options.triggerRelocOnSustainedLegacyIcpFailure = true;
    return;
  }
}

void ApplyTrackingV3FallbackPolicy(
    TrackingV3FallbackPolicy policy,
    aidite::slam::tracking_v3::SequentialSurfacePoseProviderOptions &options) {
  switch (policy) {
  case TrackingV3FallbackPolicy::Default:
  case TrackingV3FallbackPolicy::LegacyTsdfReferenceRescue:
  case TrackingV3FallbackPolicy::LegacyGuideFrameReferenceRescue:
    return;
  case TrackingV3FallbackPolicy::LegacyRaycastParticleReferenceRescue:
    options.enableLegacyParticleFallback = true;
    options.largeLkStepParticleFallbackThresholdMm = 2.0;
    options.enableTrackingOnlyPriorChain = true;
    return;
  }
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
  std::string sourceFolder;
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

struct TrackingV3SmokeFrameInfo {
  int sourceIndex = -1;
  std::string sourceFolder;
  int frameId = -1;
  std::size_t rawValidCount = 0;
  std::size_t filteredValidCount = 0;
  std::size_t islandRemovedCount = 0;
  std::size_t islandComponentCount = 0;
  std::size_t islandRemovedComponentCount = 0;
};

TrackingV3SmokeFrameInfo MakeTrackingV3SmokeFrameInfo(
    const TrackingV3SmokeFrame &frame) {
  TrackingV3SmokeFrameInfo info;
  info.sourceIndex = frame.sourceIndex;
  info.sourceFolder = frame.sourceFolder;
  info.frameId = frame.frameId;
  info.rawValidCount = frame.rawValidCount;
  info.filteredValidCount = frame.filteredValidCount;
  info.islandRemovedCount = frame.islandRemovedCount;
  info.islandComponentCount = frame.islandComponentCount;
  info.islandRemovedComponentCount = frame.islandRemovedComponentCount;
  return info;
}

std::vector<TrackingV3SmokeFrameInfo> MakeTrackingV3SmokeFrameInfos(
    const std::vector<TrackingV3SmokeFrame> &frames) {
  std::vector<TrackingV3SmokeFrameInfo> infos;
  infos.reserve(frames.size());
  for (const auto &frame : frames) {
    infos.push_back(MakeTrackingV3SmokeFrameInfo(frame));
  }
  return infos;
}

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
    // fusionLimitNum is a fusion admission threshold, not a TSDF reference
    // raycast hard gate. Keep raycast gating under trackingV3.* options.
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

  if (root.contains("trackingV3") && root["trackingV3"].is_object()) {
    const auto &trackingV3 = root["trackingV3"];
    if (trackingV3.contains("legacyOctreeTsdf") &&
        trackingV3["legacyOctreeTsdf"].is_object()) {
      const auto &legacyTsdf = trackingV3["legacyOctreeTsdf"];
      if (legacyTsdf.contains("minRaycastReferenceValidCount") &&
          legacyTsdf["minRaycastReferenceValidCount"].is_number_integer()) {
        options.minRaycastReferenceValidCount =
            std::max(legacyTsdf["minRaycastReferenceValidCount"].get<int>(), 1);
      }
      if (legacyTsdf.contains("raycastGuideDistanceVoxels") &&
          legacyTsdf["raycastGuideDistanceVoxels"].is_number()) {
        options.raycastGuideDistanceVoxels =
            legacyTsdf["raycastGuideDistanceVoxels"].get<float>();
      }
      if (legacyTsdf.contains("codeNum") &&
          legacyTsdf["codeNum"].is_number_integer()) {
        options.codeNum = std::max(legacyTsdf["codeNum"].get<int>(), 1);
      }
      if (legacyTsdf.contains("enableRaycastReferenceMapQuality") &&
          legacyTsdf["enableRaycastReferenceMapQuality"].is_boolean()) {
        options.enableRaycastReferenceMapQuality =
            legacyTsdf["enableRaycastReferenceMapQuality"].get<bool>();
      }
      if (legacyTsdf.contains("enableCudaOrderedReferenceQuality") &&
          legacyTsdf["enableCudaOrderedReferenceQuality"].is_boolean()) {
        options.enableCudaOrderedReferenceQuality =
            legacyTsdf["enableCudaOrderedReferenceQuality"].get<bool>();
      }
      if (legacyTsdf.contains("enableCudaTsdfIntegrationPrepass") &&
          legacyTsdf["enableCudaTsdfIntegrationPrepass"].is_boolean()) {
        options.enableCudaTsdfIntegrationPrepass =
            legacyTsdf["enableCudaTsdfIntegrationPrepass"].get<bool>();
      }
      if (legacyTsdf.contains("enableSpaceContributionStats") &&
          legacyTsdf["enableSpaceContributionStats"].is_boolean()) {
        options.enableSpaceContributionStats =
            legacyTsdf["enableSpaceContributionStats"].get<bool>();
      }
    }
  }

  return options;
}

aidite::slam::tracking_v3::CudaTsdfSurfaceStateOptions
LoadTrackingV3CudaTsdfSurfaceStateOptions(const std::string &jsonConfig) {
  aidite::slam::tracking_v3::CudaTsdfSurfaceStateOptions options;
  if (jsonConfig.empty()) {
    return options;
  }

  const auto root = nlohmann::json::parse(jsonConfig, nullptr, false);
  if (root.is_discarded()) {
    LogWarn("TrackingV3 smoke failed to parse algPara.json for CUDA TSDF surface state; using defaults.");
    return options;
  }
  if (!root.contains("trackingV3") || !root["trackingV3"].is_object()) {
    return options;
  }
  const auto &trackingV3 = root["trackingV3"];
  if (!trackingV3.contains("cudaTsdfSurfaceState") ||
      !trackingV3["cudaTsdfSurfaceState"].is_object()) {
    return options;
  }

  const auto &state = trackingV3["cudaTsdfSurfaceState"];
  if (state.contains("enabled") && state["enabled"].is_boolean()) {
    options.enabled = state["enabled"].get<bool>();
  }
  if (state.contains("enableResidentReferenceOutput") &&
      state["enableResidentReferenceOutput"].is_boolean()) {
    options.enableResidentReferenceOutput =
        state["enableResidentReferenceOutput"].get<bool>();
  }
  if (state.contains("allowResidentReferenceAsPrimaryTsdf") &&
      state["allowResidentReferenceAsPrimaryTsdf"].is_boolean()) {
    options.allowResidentReferenceAsPrimaryTsdf =
        state["allowResidentReferenceAsPrimaryTsdf"].get<bool>();
  }
  if (state.contains("enableOccupancyFirstHitRaycast") &&
      state["enableOccupancyFirstHitRaycast"].is_boolean()) {
    options.enableOccupancyFirstHitRaycast =
        state["enableOccupancyFirstHitRaycast"].get<bool>();
  }
  if (state.contains("requestedDevice") &&
      state["requestedDevice"].is_number_integer()) {
    options.requestedDevice = state["requestedDevice"].get<int>();
  }
  if (state.contains("voxelSizeMm") && state["voxelSizeMm"].is_number()) {
    options.voxelSizeMm = state["voxelSizeMm"].get<float>();
  }
  if (state.contains("truncationDistanceMm") &&
      state["truncationDistanceMm"].is_number()) {
    options.truncationDistanceMm =
        std::max(state["truncationDistanceMm"].get<float>(), options.voxelSizeMm);
  }
  if (state.contains("gridDimX") && state["gridDimX"].is_number_integer()) {
    options.gridDimX = state["gridDimX"].get<int>();
  }
  if (state.contains("gridDimY") && state["gridDimY"].is_number_integer()) {
    options.gridDimY = state["gridDimY"].get<int>();
  }
  if (state.contains("gridDimZ") && state["gridDimZ"].is_number_integer()) {
    options.gridDimZ = state["gridDimZ"].get<int>();
  }
  if (state.contains("minResidentReferenceValidCount") &&
      state["minResidentReferenceValidCount"].is_number_integer()) {
    options.minResidentReferenceValidCount =
        std::max(state["minResidentReferenceValidCount"].get<int>(), 1);
  }
  if (state.contains("residentReferenceSubsample") &&
      state["residentReferenceSubsample"].is_number_integer()) {
    options.residentReferenceSubsample =
        std::max(state["residentReferenceSubsample"].get<int>(), 1);
  }
  return options;
}

aidite::slam::tracking_v3::FusionEligibilityOptions
LoadTrackingV3FusionEligibilityOptions(const std::string &jsonConfig) {
  using aidite::slam::tracking_v3::FusionEligibilityOptions;

  FusionEligibilityOptions options;
  // Legacy still lets accepted low-density frames contribute to the raycast
  // TSDF. Keep quality-risk gates, but do not let the point-count gate starve
  // the Tracking V3 raycast reference.
  options.bypassFusionMapGateForInsufficientPoints = true;
  if (jsonConfig.empty()) {
    return options;
  }

  const auto root = nlohmann::json::parse(jsonConfig, nullptr, false);
  if (root.is_discarded()) {
    LogWarn("TrackingV3 smoke failed to parse algPara.json for fusion eligibility; using defaults.");
    return options;
  }
  if (!root.contains("trackingV3") || !root["trackingV3"].is_object()) {
    return options;
  }
  const auto &trackingV3 = root["trackingV3"];
  if (!trackingV3.contains("fusionEligibility") ||
      !trackingV3["fusionEligibility"].is_object()) {
    return options;
  }

  const auto &eligibility = trackingV3["fusionEligibility"];
  if (eligibility.contains("minValidPointCount") &&
      eligibility["minValidPointCount"].is_number_integer()) {
    const auto value = eligibility["minValidPointCount"].get<long long>();
    options.minValidPointCount =
        static_cast<std::size_t>(std::max<long long>(value, 0));
  }
  if (eligibility.contains("minValidRatio") &&
      eligibility["minValidRatio"].is_number()) {
    options.minValidRatio = eligibility["minValidRatio"].get<double>();
  }
  if (eligibility.contains("requireFineAlignmentAfterBootstrap") &&
      eligibility["requireFineAlignmentAfterBootstrap"].is_boolean()) {
    options.requireFineAlignmentAfterBootstrap =
        eligibility["requireFineAlignmentAfterBootstrap"].get<bool>();
  }
  if (eligibility.contains("requireStableAlignmentAfterBootstrap") &&
      eligibility["requireStableAlignmentAfterBootstrap"].is_boolean()) {
    options.requireStableAlignmentAfterBootstrap =
        eligibility["requireStableAlignmentAfterBootstrap"].get<bool>();
  }
  if (eligibility.contains("minOverlap") &&
      eligibility["minOverlap"].is_number()) {
    options.minOverlap = eligibility["minOverlap"].get<double>();
  }
  if (eligibility.contains("minCorrespondenceCount") &&
      eligibility["minCorrespondenceCount"].is_number_integer()) {
    options.minCorrespondenceCount =
        std::max(eligibility["minCorrespondenceCount"].get<int>(), 0);
  }
  if (eligibility.contains("maxResidualMm") &&
      eligibility["maxResidualMm"].is_number()) {
    options.maxResidualMm = eligibility["maxResidualMm"].get<double>();
  }
  if (eligibility.contains("maxPoseUpdateTranslationMm") &&
      eligibility["maxPoseUpdateTranslationMm"].is_number()) {
    options.maxPoseUpdateTranslationMm =
        eligibility["maxPoseUpdateTranslationMm"].get<double>();
  }
  if (eligibility.contains("maxPoseUpdateRotationRad") &&
      eligibility["maxPoseUpdateRotationRad"].is_number()) {
    options.maxPoseUpdateRotationRad =
        eligibility["maxPoseUpdateRotationRad"].get<double>();
  }
  if (eligibility.contains("allowLargePoseUpdateRecovery") &&
      eligibility["allowLargePoseUpdateRecovery"].is_boolean()) {
    options.allowLargePoseUpdateRecovery =
        eligibility["allowLargePoseUpdateRecovery"].get<bool>();
  }
  if (eligibility.contains("maxLargePoseUpdateRecoveryStepFromLastFusionMm") &&
      eligibility["maxLargePoseUpdateRecoveryStepFromLastFusionMm"].is_number()) {
    options.maxLargePoseUpdateRecoveryStepFromLastFusionMm =
        eligibility["maxLargePoseUpdateRecoveryStepFromLastFusionMm"].get<double>();
  }
  if (eligibility.contains("maxStepFromLastFusionMm") &&
      eligibility["maxStepFromLastFusionMm"].is_number()) {
    options.maxStepFromLastFusionMm =
        eligibility["maxStepFromLastFusionMm"].get<double>();
  }
  if (eligibility.contains("routineFusionFrameStride") &&
      eligibility["routineFusionFrameStride"].is_number_integer()) {
    options.routineFusionFrameStride =
        std::max(eligibility["routineFusionFrameStride"].get<int>(), 1);
  }
  if (eligibility.contains("gateFusionMapIntegration") &&
      eligibility["gateFusionMapIntegration"].is_boolean()) {
    options.gateFusionMapIntegration =
        eligibility["gateFusionMapIntegration"].get<bool>();
  }
  if (eligibility.contains("bypassFusionMapGateForInsufficientPoints") &&
      eligibility["bypassFusionMapGateForInsufficientPoints"].is_boolean()) {
    options.bypassFusionMapGateForInsufficientPoints =
        eligibility["bypassFusionMapGateForInsufficientPoints"].get<bool>();
  }

  return options;
}

aidite::slam::tracking_v3::TrackingFusionReferenceOptions
LoadTrackingV3ReferenceOptions(const std::string &jsonConfig) {
  using aidite::slam::tracking_v3::TrackingFusionReferenceOptions;

  TrackingFusionReferenceOptions options;
  if (jsonConfig.empty()) {
    return options;
  }

  const auto root = nlohmann::json::parse(jsonConfig, nullptr, false);
  if (root.is_discarded()) {
    LogWarn("TrackingV3 smoke failed to parse algPara.json for reference options; using defaults.");
    return options;
  }
  if (!root.contains("trackingV3") || !root["trackingV3"].is_object()) {
    return options;
  }
  const auto &trackingV3 = root["trackingV3"];
  if (!trackingV3.contains("reference") ||
      !trackingV3["reference"].is_object()) {
    return options;
  }

  const auto &reference = trackingV3["reference"];
  if (reference.contains("tsdfRaycastReferenceEnabled") &&
      reference["tsdfRaycastReferenceEnabled"].is_boolean()) {
    options.tsdfRaycastReferenceEnabled =
        reference["tsdfRaycastReferenceEnabled"].get<bool>();
  }
  if (reference.contains("adoptTsdfRaycastReference") &&
      reference["adoptTsdfRaycastReference"].is_boolean()) {
    options.adoptTsdfRaycastReference =
        reference["adoptTsdfRaycastReference"].get<bool>();
  }
  if (reference.contains("allowTsdfRaycastReferenceRescue") &&
      reference["allowTsdfRaycastReferenceRescue"].is_boolean()) {
    options.allowTsdfRaycastReferenceRescue =
        reference["allowTsdfRaycastReferenceRescue"].get<bool>();
  }
  if (reference.contains("minTsdfRaycastReferenceValidCount") &&
      reference["minTsdfRaycastReferenceValidCount"].is_number_integer()) {
    options.minTsdfRaycastReferenceValidCount =
        std::max(reference["minTsdfRaycastReferenceValidCount"].get<int>(), 1);
  }
  if (reference.contains("minTsdfRaycastReferenceOverlap") &&
      reference["minTsdfRaycastReferenceOverlap"].is_number()) {
    options.minTsdfRaycastReferenceOverlap =
        reference["minTsdfRaycastReferenceOverlap"].get<double>();
  }
  if (reference.contains("minTsdfRaycastWeakPointMapRescueOverlap") &&
      reference["minTsdfRaycastWeakPointMapRescueOverlap"].is_number()) {
    options.minTsdfRaycastWeakPointMapRescueOverlap =
        reference["minTsdfRaycastWeakPointMapRescueOverlap"].get<double>();
  }
  if (reference.contains("maxTsdfRaycastReferenceOverlapDropFromPointMap") &&
      reference["maxTsdfRaycastReferenceOverlapDropFromPointMap"].is_number()) {
    options.maxTsdfRaycastReferenceOverlapDropFromPointMap =
        reference["maxTsdfRaycastReferenceOverlapDropFromPointMap"].get<double>();
  }
  if (reference.contains("guideFrameReferenceEnabled") &&
      reference["guideFrameReferenceEnabled"].is_boolean()) {
    options.guideFrameReferenceEnabled =
        reference["guideFrameReferenceEnabled"].get<bool>();
  }
  if (reference.contains("adoptGuideFrameReference") &&
      reference["adoptGuideFrameReference"].is_boolean()) {
    options.adoptGuideFrameReference =
        reference["adoptGuideFrameReference"].get<bool>();
  }
  if (reference.contains("requireLastFusionEligibleForGuideFrameReference") &&
      reference["requireLastFusionEligibleForGuideFrameReference"].is_boolean()) {
    options.requireLastFusionEligibleForGuideFrameReference =
        reference["requireLastFusionEligibleForGuideFrameReference"].get<bool>();
  }
  if (reference.contains("allowGuideFrameFusionRiskRescue") &&
      reference["allowGuideFrameFusionRiskRescue"].is_boolean()) {
    options.allowGuideFrameFusionRiskRescue =
        reference["allowGuideFrameFusionRiskRescue"].get<bool>();
  }
  if (reference.contains("allowGuideFramePointMapRescue") &&
      reference["allowGuideFramePointMapRescue"].is_boolean()) {
    options.allowGuideFramePointMapRescue =
        reference["allowGuideFramePointMapRescue"].get<bool>();
  }
  if (reference.contains("allowGuideFrameStaleRestartRecovery") &&
      reference["allowGuideFrameStaleRestartRecovery"].is_boolean()) {
    options.allowGuideFrameStaleRestartRecovery =
        reference["allowGuideFrameStaleRestartRecovery"].get<bool>();
  }
  if (reference.contains("maxPointMapOverlapForGuideFrameFusionRiskRescue") &&
      reference["maxPointMapOverlapForGuideFrameFusionRiskRescue"].is_number()) {
    options.maxPointMapOverlapForGuideFrameFusionRiskRescue =
        reference["maxPointMapOverlapForGuideFrameFusionRiskRescue"].get<double>();
  }
  if (reference.contains("minGuideFrameReferenceValidCount") &&
      reference["minGuideFrameReferenceValidCount"].is_number_integer()) {
    options.minGuideFrameReferenceValidCount =
        std::max(reference["minGuideFrameReferenceValidCount"].get<int>(), 1);
  }
  if (reference.contains("minGuideFrameReferenceOverlap") &&
      reference["minGuideFrameReferenceOverlap"].is_number()) {
    options.minGuideFrameReferenceOverlap =
        reference["minGuideFrameReferenceOverlap"].get<double>();
  }
  if (reference.contains("maxGuideFrameReferenceOverlapDropFromPointMap") &&
      reference["maxGuideFrameReferenceOverlapDropFromPointMap"].is_number()) {
    options.maxGuideFrameReferenceOverlapDropFromPointMap =
        reference["maxGuideFrameReferenceOverlapDropFromPointMap"].get<double>();
  }
  if (reference.contains("maxGuideFramePredictedStepMm") &&
      reference["maxGuideFramePredictedStepMm"].is_number()) {
    options.maxGuideFramePredictedStepMm =
        reference["maxGuideFramePredictedStepMm"].get<double>();
  }
  if (reference.contains("maxGuideFramePredictedRotationRad") &&
      reference["maxGuideFramePredictedRotationRad"].is_number()) {
    options.maxGuideFramePredictedRotationRad =
        reference["maxGuideFramePredictedRotationRad"].get<double>();
  }
  if (reference.contains("maxConsecutiveGuideFrameReferences") &&
      reference["maxConsecutiveGuideFrameReferences"].is_number_integer()) {
    options.maxConsecutiveGuideFrameReferences =
        std::max(reference["maxConsecutiveGuideFrameReferences"].get<int>(), 0);
  }
  if (reference.contains("maxGuideFrameStaleRestartStepMm") &&
      reference["maxGuideFrameStaleRestartStepMm"].is_number()) {
    options.maxGuideFrameStaleRestartStepMm =
        reference["maxGuideFrameStaleRestartStepMm"].get<double>();
  }
  if (reference.contains("maxGuideFrameStaleRestartRotationRad") &&
      reference["maxGuideFrameStaleRestartRotationRad"].is_number()) {
    options.maxGuideFrameStaleRestartRotationRad =
        reference["maxGuideFrameStaleRestartRotationRad"].get<double>();
  }
  if (reference.contains("minGuideFrameStaleRestartFrameGap") &&
      reference["minGuideFrameStaleRestartFrameGap"].is_number_integer()) {
    options.minGuideFrameStaleRestartFrameGap =
        std::max(reference["minGuideFrameStaleRestartFrameGap"].get<int>(), 0);
  }
  if (reference.contains("mapProjectiveReferenceEnabled") &&
      reference["mapProjectiveReferenceEnabled"].is_boolean()) {
    options.mapProjectiveReferenceEnabled =
        reference["mapProjectiveReferenceEnabled"].get<bool>();
  }
  if (reference.contains("adoptMapProjectiveReference") &&
      reference["adoptMapProjectiveReference"].is_boolean()) {
    options.adoptMapProjectiveReference =
        reference["adoptMapProjectiveReference"].get<bool>();
  }
  if (reference.contains("allowMapProjectiveReferenceRescue") &&
      reference["allowMapProjectiveReferenceRescue"].is_boolean()) {
    options.allowMapProjectiveReferenceRescue =
        reference["allowMapProjectiveReferenceRescue"].get<bool>();
  }
  if (reference.contains("maxPointMapRetainedFrames") &&
      reference["maxPointMapRetainedFrames"].is_number_integer()) {
    options.maxPointMapRetainedFrames =
        std::max(reference["maxPointMapRetainedFrames"].get<int>(), 0);
  }
  if (reference.contains("maxPointMapRetainedPoints") &&
      reference["maxPointMapRetainedPoints"].is_number_integer()) {
    const auto value =
        reference["maxPointMapRetainedPoints"].get<long long>();
    options.maxPointMapRetainedPoints =
        static_cast<std::size_t>(std::max<long long>(value, 0LL));
  }
  if (reference.contains("maxPointMapSpatialIndexPoints") &&
      reference["maxPointMapSpatialIndexPoints"].is_number_integer()) {
    const auto value =
        reference["maxPointMapSpatialIndexPoints"].get<long long>();
    options.maxPointMapSpatialIndexPoints =
        static_cast<std::size_t>(std::max<long long>(value, 1LL));
  }
  if (reference.contains("maxPointMapSpatialIndexPointsPerVoxel") &&
      reference["maxPointMapSpatialIndexPointsPerVoxel"].is_number_integer()) {
    const auto value =
        reference["maxPointMapSpatialIndexPointsPerVoxel"].get<long long>();
    options.maxPointMapSpatialIndexPointsPerVoxel =
        static_cast<std::size_t>(std::max<long long>(value, 0LL));
  }
  if (reference.contains("pointMapSpatialIndexVoxelSizeMm") &&
      reference["pointMapSpatialIndexVoxelSizeMm"].is_number()) {
    options.pointMapSpatialIndexVoxelSizeMm =
        reference["pointMapSpatialIndexVoxelSizeMm"].get<double>();
  }
  if (reference.contains("pointMapUpdateFollowsFusionMap") &&
      reference["pointMapUpdateFollowsFusionMap"].is_boolean()) {
    options.pointMapUpdateFollowsFusionMap =
        reference["pointMapUpdateFollowsFusionMap"].get<bool>();
  }
  if (reference.contains("useDedicatedTrackingReferenceTsdfMap") &&
      reference["useDedicatedTrackingReferenceTsdfMap"].is_boolean()) {
    options.useDedicatedTrackingReferenceTsdfMap =
        reference["useDedicatedTrackingReferenceTsdfMap"].get<bool>();
  }
  if (reference.contains("enableTrackingReferenceTsdfConsistencyFilter") &&
      reference["enableTrackingReferenceTsdfConsistencyFilter"].is_boolean()) {
    options.enableTrackingReferenceTsdfConsistencyFilter =
        reference["enableTrackingReferenceTsdfConsistencyFilter"].get<bool>();
  }
  if (reference.contains("integrateRoutineCadenceTrackingReferenceMap") &&
      reference["integrateRoutineCadenceTrackingReferenceMap"].is_boolean()) {
    options.integrateRoutineCadenceTrackingReferenceMap =
        reference["integrateRoutineCadenceTrackingReferenceMap"].get<bool>();
  }
  if (reference.contains("suppressRoutineCadenceTrackingReferenceGuideRefresh") &&
      reference["suppressRoutineCadenceTrackingReferenceGuideRefresh"]
          .is_boolean()) {
    options.suppressRoutineCadenceTrackingReferenceGuideRefresh =
        reference["suppressRoutineCadenceTrackingReferenceGuideRefresh"]
            .get<bool>();
  }
  if (reference.contains(
          "suppressFinalFusionGuideRefreshWhenTrackingReferenceReady") &&
      reference["suppressFinalFusionGuideRefreshWhenTrackingReferenceReady"]
          .is_boolean()) {
    options.suppressFinalFusionGuideRefreshWhenTrackingReferenceReady =
        reference["suppressFinalFusionGuideRefreshWhenTrackingReferenceReady"]
            .get<bool>();
  }
  if (reference.contains("suppressFinalFusionGuideAfterTrackingReferenceReady") &&
      reference["suppressFinalFusionGuideAfterTrackingReferenceReady"]
          .is_boolean()) {
    options.suppressFinalFusionGuideRefreshWhenTrackingReferenceReady =
        reference["suppressFinalFusionGuideAfterTrackingReferenceReady"]
            .get<bool>();
  }
  if (reference.contains(
          "skipFinalFusionConsistencyAfterTrackingReferenceReady") &&
      reference["skipFinalFusionConsistencyAfterTrackingReferenceReady"]
          .is_boolean()) {
    options.skipFinalFusionConsistencyAfterTrackingReferenceReady =
        reference["skipFinalFusionConsistencyAfterTrackingReferenceReady"]
            .get<bool>();
  }
  if (reference.contains("useTrackingReferenceMapForFinalMesh") &&
      reference["useTrackingReferenceMapForFinalMesh"].is_boolean()) {
    options.useTrackingReferenceMapForFinalMesh =
        reference["useTrackingReferenceMapForFinalMesh"].get<bool>();
  }
  if (reference.contains("useTrackingReferenceMapForDeferredFinalMesh") &&
      reference["useTrackingReferenceMapForDeferredFinalMesh"].is_boolean()) {
    options.useTrackingReferenceMapForDeferredFinalMesh =
        reference["useTrackingReferenceMapForDeferredFinalMesh"].get<bool>();
  }
  if (reference.contains("asyncFusionMapIntegration") &&
      reference["asyncFusionMapIntegration"].is_boolean()) {
    options.asyncFusionMapIntegration =
        reference["asyncFusionMapIntegration"].get<bool>();
  }
  if (reference.contains("deferFinalFusionVolumeAfterTrackingReferenceReady") &&
      reference["deferFinalFusionVolumeAfterTrackingReferenceReady"]
          .is_boolean()) {
    options.deferFinalFusionVolumeAfterTrackingReferenceReady =
        reference["deferFinalFusionVolumeAfterTrackingReferenceReady"]
            .get<bool>();
  }
  if (reference.contains("maxAsyncFusionMapQueueSize") &&
      reference["maxAsyncFusionMapQueueSize"].is_number_integer()) {
    options.maxAsyncFusionMapQueueSize =
        std::max(reference["maxAsyncFusionMapQueueSize"].get<int>(), 1);
  }
  return options;
}

aidite::slam::tracking_v3::BasicTrackingPipelineOptions
LoadTrackingV3PipelineOptions(const std::string &jsonConfig) {
  using aidite::slam::tracking_v3::BasicTrackingPipelineOptions;

  BasicTrackingPipelineOptions options;
  if (jsonConfig.empty()) {
    return options;
  }

  const auto root = nlohmann::json::parse(jsonConfig, nullptr, false);
  if (root.is_discarded()) {
    LogWarn("TrackingV3 smoke failed to parse algPara.json for pipeline options; using defaults.");
    return options;
  }
  if (!root.contains("trackingV3") || !root["trackingV3"].is_object()) {
    return options;
  }
  const auto &trackingV3 = root["trackingV3"];
  if (!trackingV3.contains("pipeline") ||
      !trackingV3["pipeline"].is_object()) {
    return options;
  }

  const auto &pipeline = trackingV3["pipeline"];
  if (pipeline.contains("retryRecoverableWithTsdfRaycastReference") &&
      pipeline["retryRecoverableWithTsdfRaycastReference"].is_boolean()) {
    options.retryRecoverableWithTsdfRaycastReference =
        pipeline["retryRecoverableWithTsdfRaycastReference"].get<bool>();
  }
  if (pipeline.contains("preferTsdfRaycastReference") &&
      pipeline["preferTsdfRaycastReference"].is_boolean()) {
    options.preferTsdfRaycastReference =
        pipeline["preferTsdfRaycastReference"].get<bool>();
  }
  if (pipeline.contains("retryRecoverableWithLegacyIcpReference") &&
      pipeline["retryRecoverableWithLegacyIcpReference"].is_boolean()) {
    options.retryRecoverableWithLegacyIcpReference =
        pipeline["retryRecoverableWithLegacyIcpReference"].get<bool>();
  }
  if (pipeline.contains("retryRecoverableWithParticlePrior") &&
      pipeline["retryRecoverableWithParticlePrior"].is_boolean()) {
    options.retryRecoverableWithParticlePrior =
        pipeline["retryRecoverableWithParticlePrior"].get<bool>();
  }
  if (pipeline.contains("retryParticlePriorBeforeReferenceRescue") &&
      pipeline["retryParticlePriorBeforeReferenceRescue"].is_boolean()) {
    options.retryParticlePriorBeforeReferenceRescue =
        pipeline["retryParticlePriorBeforeReferenceRescue"].get<bool>();
  }
  if (pipeline.contains("arbitrateAcceptedUngroundedReference") &&
      pipeline["arbitrateAcceptedUngroundedReference"].is_boolean()) {
    options.arbitrateAcceptedUngroundedReference =
        pipeline["arbitrateAcceptedUngroundedReference"].get<bool>();
  }
  if (pipeline.contains("diagnoseLegacyIcpReferenceForRelocTrigger") &&
      pipeline["diagnoseLegacyIcpReferenceForRelocTrigger"].is_boolean()) {
    options.diagnoseLegacyIcpReferenceForRelocTrigger =
        pipeline["diagnoseLegacyIcpReferenceForRelocTrigger"].get<bool>();
  }
  if (pipeline.contains("triggerRelocOnSustainedLegacyIcpFailure") &&
      pipeline["triggerRelocOnSustainedLegacyIcpFailure"].is_boolean()) {
    options.triggerRelocOnSustainedLegacyIcpFailure =
        pipeline["triggerRelocOnSustainedLegacyIcpFailure"].get<bool>();
  }
  if (pipeline.contains("boundFeatureRelocToLostRecoveryEpisode") &&
      pipeline["boundFeatureRelocToLostRecoveryEpisode"].is_boolean()) {
    options.boundFeatureRelocToLostRecoveryEpisode =
        pipeline["boundFeatureRelocToLostRecoveryEpisode"].get<bool>();
  }
  if (pipeline.contains("dropAcceptedPoseOnRelocFailure") &&
      pipeline["dropAcceptedPoseOnRelocFailure"].is_boolean()) {
    options.dropAcceptedPoseOnRelocFailure =
        pipeline["dropAcceptedPoseOnRelocFailure"].get<bool>();
  }
  if (pipeline.contains("deferPrimaryCoarseAlignment") &&
      pipeline["deferPrimaryCoarseAlignment"].is_boolean()) {
    options.deferPrimaryCoarseAlignment =
        pipeline["deferPrimaryCoarseAlignment"].get<bool>();
  }
  if (pipeline.contains("suppressLkWhenPrimaryCoarseAlignment") &&
      pipeline["suppressLkWhenPrimaryCoarseAlignment"].is_boolean()) {
    options.suppressLkWhenPrimaryCoarseAlignment =
        pipeline["suppressLkWhenPrimaryCoarseAlignment"].get<bool>();
  }
  if (pipeline.contains("useLightweightPriorWhenPrimaryCoarseDeferred") &&
      pipeline["useLightweightPriorWhenPrimaryCoarseDeferred"].is_boolean()) {
    options.useLightweightPriorWhenPrimaryCoarseDeferred =
        pipeline["useLightweightPriorWhenPrimaryCoarseDeferred"].get<bool>();
  }
  if (pipeline.contains("enablePrimaryCoarseArbiter") &&
      pipeline["enablePrimaryCoarseArbiter"].is_boolean()) {
    options.enablePrimaryCoarseArbiter =
        pipeline["enablePrimaryCoarseArbiter"].get<bool>();
  }
  if (pipeline.contains("enableNativePrimaryInitializerArbiter") &&
      pipeline["enableNativePrimaryInitializerArbiter"].is_boolean()) {
    options.enableNativePrimaryInitializerArbiter =
        pipeline["enableNativePrimaryInitializerArbiter"].get<bool>();
  }
  if (pipeline.contains("nativePrimaryInitializerMaxConsecutiveBypassAccepted") &&
      pipeline["nativePrimaryInitializerMaxConsecutiveBypassAccepted"].is_number_integer()) {
    options.nativePrimaryInitializerMaxConsecutiveBypassAccepted =
        std::max(pipeline["nativePrimaryInitializerMaxConsecutiveBypassAccepted"].get<int>(), 0);
  }
  if (pipeline.contains("confirmLowObservableParticleAfterArbiterBypass") &&
      pipeline["confirmLowObservableParticleAfterArbiterBypass"].is_boolean()) {
    options.confirmLowObservableParticleAfterArbiterBypass =
        pipeline["confirmLowObservableParticleAfterArbiterBypass"].get<bool>();
  }
  if (pipeline.contains("probeAcceptedLocalBasinWithCoarseAlignment") &&
      pipeline["probeAcceptedLocalBasinWithCoarseAlignment"].is_boolean()) {
    options.probeAcceptedLocalBasinWithCoarseAlignment =
        pipeline["probeAcceptedLocalBasinWithCoarseAlignment"].get<bool>();
  }
  if (pipeline.contains("probeLowObservableLegacyIcpWithCoarseAlignment") &&
      pipeline["probeLowObservableLegacyIcpWithCoarseAlignment"].is_boolean()) {
    options.probeLowObservableLegacyIcpWithCoarseAlignment =
        pipeline["probeLowObservableLegacyIcpWithCoarseAlignment"].get<bool>();
  }
  if (pipeline.contains("enableLostRecoveryFastReject") &&
      pipeline["enableLostRecoveryFastReject"].is_boolean()) {
    options.enableLostRecoveryFastReject =
        pipeline["enableLostRecoveryFastReject"].get<bool>();
  }
  if (pipeline.contains("enableLostRecoveryLightweightReacquisition") &&
      pipeline["enableLostRecoveryLightweightReacquisition"].is_boolean()) {
    options.enableLostRecoveryLightweightReacquisition =
        pipeline["enableLostRecoveryLightweightReacquisition"].get<bool>();
  }
  if (pipeline.contains("suppressLegacyIcpInLostRecoveryLightweightReacquisition") &&
      pipeline["suppressLegacyIcpInLostRecoveryLightweightReacquisition"].is_boolean()) {
    options.suppressLegacyIcpInLostRecoveryLightweightReacquisition =
        pipeline["suppressLegacyIcpInLostRecoveryLightweightReacquisition"].get<bool>();
  }
  if (pipeline.contains("prioritizePendingRecoveryConfirmation") &&
      pipeline["prioritizePendingRecoveryConfirmation"].is_boolean()) {
    options.prioritizePendingRecoveryConfirmation =
        pipeline["prioritizePendingRecoveryConfirmation"].get<bool>();
  }
  if (pipeline.contains("suppressAcceptedOrderedPrimaryPriorHypothesis") &&
      pipeline["suppressAcceptedOrderedPrimaryPriorHypothesis"].is_boolean()) {
    options.suppressAcceptedOrderedPrimaryPriorHypothesis =
        pipeline["suppressAcceptedOrderedPrimaryPriorHypothesis"].get<bool>();
  }
  if (pipeline.contains("suppressLegacyIcpInParticlePriorRetry") &&
      pipeline["suppressLegacyIcpInParticlePriorRetry"].is_boolean()) {
    options.suppressLegacyIcpInParticlePriorRetry =
        pipeline["suppressLegacyIcpInParticlePriorRetry"].get<bool>();
  }
  if (pipeline.contains("suppressLegacyIcpInRescuePriorHypothesis") &&
      pipeline["suppressLegacyIcpInRescuePriorHypothesis"].is_boolean()) {
    options.suppressLegacyIcpInRescuePriorHypothesis =
        pipeline["suppressLegacyIcpInRescuePriorHypothesis"].get<bool>();
  }
  if (pipeline.contains("suppressOrderedIcpInParticlePriorRetry") &&
      pipeline["suppressOrderedIcpInParticlePriorRetry"].is_boolean()) {
    options.suppressOrderedIcpInParticlePriorRetry =
        pipeline["suppressOrderedIcpInParticlePriorRetry"].get<bool>();
  }
  if (pipeline.contains("suppressOrderedIcpInRescuePriorHypothesis") &&
      pipeline["suppressOrderedIcpInRescuePriorHypothesis"].is_boolean()) {
    options.suppressOrderedIcpInRescuePriorHypothesis =
        pipeline["suppressOrderedIcpInRescuePriorHypothesis"].get<bool>();
  }
  if (pipeline.contains("lostRecoveryLightweightReacquisitionStride") &&
      pipeline["lostRecoveryLightweightReacquisitionStride"].is_number_integer()) {
    options.lostRecoveryLightweightReacquisitionStride =
        pipeline["lostRecoveryLightweightReacquisitionStride"].get<int>();
  }
  if (pipeline.contains("lostRecoveryLightweightReacquisitionMinSuppressedFrames") &&
      pipeline["lostRecoveryLightweightReacquisitionMinSuppressedFrames"].is_number_integer()) {
    options.lostRecoveryLightweightReacquisitionMinSuppressedFrames =
        pipeline["lostRecoveryLightweightReacquisitionMinSuppressedFrames"].get<int>();
  }
  if (pipeline.contains("confirmAcceptedLowObservableLegacyIcpWithParticlePrior") &&
      pipeline["confirmAcceptedLowObservableLegacyIcpWithParticlePrior"].is_boolean()) {
    options.confirmAcceptedLowObservableLegacyIcpWithParticlePrior =
        pipeline["confirmAcceptedLowObservableLegacyIcpWithParticlePrior"].get<bool>();
  }
  if (pipeline.contains("reuseRetainedFrameForMotionPriorNotify") &&
      pipeline["reuseRetainedFrameForMotionPriorNotify"].is_boolean()) {
    options.reuseRetainedFrameForMotionPriorNotify =
        pipeline["reuseRetainedFrameForMotionPriorNotify"].get<bool>();
  }
  if (pipeline.contains("legacyIcpFailureRelocThreshold") &&
      pipeline["legacyIcpFailureRelocThreshold"].is_number_integer()) {
    options.legacyIcpFailureRelocThreshold =
        std::max(pipeline["legacyIcpFailureRelocThreshold"].get<int>(), 0);
  }
  if (pipeline.contains("legacyIcpFailureRelocMinValidPoints") &&
      pipeline["legacyIcpFailureRelocMinValidPoints"].is_number_unsigned()) {
    options.legacyIcpFailureRelocMinValidPoints =
        pipeline["legacyIcpFailureRelocMinValidPoints"].get<std::size_t>();
  }

  return options;
}

struct TrackingV3DiagnosticLkMotionPriorConfig {
  bool enabled = false;
  aidite::slam::tracking_v3::LkMotionPriorEstimatorOptions options{};
};

aidite::slam::tracking_v3::SequentialSurfacePoseProviderOptions
LoadTrackingV3MotionPriorOptions(const std::string &jsonConfig) {
  using aidite::slam::tracking_v3::SequentialSurfacePoseProviderOptions;

  SequentialSurfacePoseProviderOptions options;
  if (jsonConfig.empty()) {
    return options;
  }

  const auto root = nlohmann::json::parse(jsonConfig, nullptr, false);
  if (root.is_discarded()) {
    LogWarn("TrackingV3 smoke failed to parse algPara.json for motion prior; using defaults.");
    return options;
  }
  if (root.contains("track") && root["track"].is_object()) {
    const auto &track = root["track"];
    if (track.contains("icpDis") && track["icpDis"].is_array() &&
        track["icpDis"].size() >= 2 && track["icpDis"][1].is_number()) {
      options.legacyParticleInterDistanceMm =
          track["icpDis"][1].get<float>();
    }
    if (track.contains("icpRataRay") && track["icpRataRay"].is_array() &&
        !track["icpRataRay"].empty() && track["icpRataRay"][0].is_number()) {
      options.legacyParticleCorrRatio =
          track["icpRataRay"][0].get<float>();
    }
  }
  if (root.contains("fusion") && root["fusion"].is_object()) {
    const auto &fusion = root["fusion"];
    if (fusion.contains("codeNumSet") && fusion["codeNumSet"].is_number_integer()) {
      options.legacyParticleCodeNum =
          std::max(fusion["codeNumSet"].get<int>(), 1);
    }
  }
  if (root.contains("common") && root["common"].is_object()) {
    const auto &common = root["common"];
    if (common.contains("sampleRata") && common["sampleRata"].is_number_integer()) {
      const int sample = std::max(common["sampleRata"].get<int>(), 1);
      options.legacyParticleSampleX = sample;
      options.legacyParticleSampleY = sample;
    }
    if (common.contains("leftUpCoor") && common["leftUpCoor"].is_array() &&
        common["leftUpCoor"].size() >= 2) {
      options.legacyParticleLeftUpCoor = Eigen::Vector2f(
          common["leftUpCoor"][0].get<float>(),
          common["leftUpCoor"][1].get<float>());
    }
  }
  if (!root.contains("trackingV3") || !root["trackingV3"].is_object()) {
    return options;
  }
  const auto &trackingV3 = root["trackingV3"];
  if (!trackingV3.contains("motionPrior") ||
      !trackingV3["motionPrior"].is_object()) {
    return options;
  }

  const auto &motionPrior = trackingV3["motionPrior"];
  if (motionPrior.contains("maxLkFeatures") &&
      motionPrior["maxLkFeatures"].is_number_integer()) {
    options.maxLkFeatures =
        std::max(motionPrior["maxLkFeatures"].get<int>(), 1);
  }
  if (motionPrior.contains("lkQualityLevel") &&
      motionPrior["lkQualityLevel"].is_number()) {
    options.lkQualityLevel =
        std::clamp(motionPrior["lkQualityLevel"].get<double>(), 0.0, 1.0);
  }
  if (motionPrior.contains("lkMinDistancePx") &&
      motionPrior["lkMinDistancePx"].is_number()) {
    options.lkMinDistancePx =
        std::max(motionPrior["lkMinDistancePx"].get<double>(), 0.0);
  }
  if (motionPrior.contains("lkWindowSizePx") &&
      motionPrior["lkWindowSizePx"].is_number_integer()) {
    options.lkWindowSizePx =
        std::max(motionPrior["lkWindowSizePx"].get<int>(), 1);
  }
  if (motionPrior.contains("lkMaxLevel") &&
      motionPrior["lkMaxLevel"].is_number_integer()) {
    options.lkMaxLevel = std::max(motionPrior["lkMaxLevel"].get<int>(), 0);
  }
  if (motionPrior.contains("maxForwardBackwardErrorPx") &&
      motionPrior["maxForwardBackwardErrorPx"].is_number()) {
    options.maxForwardBackwardErrorPx =
        std::max(motionPrior["maxForwardBackwardErrorPx"].get<double>(), 0.0);
  }
  if (motionPrior.contains("maxRawPairDistanceMm") &&
      motionPrior["maxRawPairDistanceMm"].is_number()) {
    options.maxRawPairDistanceMm =
        std::max(motionPrior["maxRawPairDistanceMm"].get<double>(), 0.0);
  }
  if (motionPrior.contains("maxAcceptedResidualMm") &&
      motionPrior["maxAcceptedResidualMm"].is_number()) {
    options.maxAcceptedResidualMm =
        std::max(motionPrior["maxAcceptedResidualMm"].get<double>(), 0.0);
  }
  if (motionPrior.contains("enableOrderedRigidFallback") &&
      motionPrior["enableOrderedRigidFallback"].is_boolean()) {
    options.enableOrderedRigidFallback =
        motionPrior["enableOrderedRigidFallback"].get<bool>();
  }
  if (motionPrior.contains("orderedFallbackStridePx") &&
      motionPrior["orderedFallbackStridePx"].is_number_integer()) {
    options.orderedFallbackStridePx =
        std::max(motionPrior["orderedFallbackStridePx"].get<int>(), 1);
  }
  if (motionPrior.contains("maxOrderedFallbackPairs") &&
      motionPrior["maxOrderedFallbackPairs"].is_number_integer()) {
    options.maxOrderedFallbackPairs =
        std::max(motionPrior["maxOrderedFallbackPairs"].get<int>(), 1);
  }
  if (motionPrior.contains("minCorrespondences") &&
      motionPrior["minCorrespondences"].is_number_integer()) {
    options.minCorrespondences =
        std::max(motionPrior["minCorrespondences"].get<int>(), 1);
  }
  if (motionPrior.contains("minAcceptedConfidence") &&
      motionPrior["minAcceptedConfidence"].is_number()) {
    options.minAcceptedConfidence =
        motionPrior["minAcceptedConfidence"].get<double>();
  }
  if (motionPrior.contains("maxAcceptedStepTranslationMm") &&
      motionPrior["maxAcceptedStepTranslationMm"].is_number()) {
    options.maxAcceptedStepTranslationMm =
        motionPrior["maxAcceptedStepTranslationMm"].get<double>();
  }
  if (motionPrior.contains("maxAcceptedStepRotationRad") &&
      motionPrior["maxAcceptedStepRotationRad"].is_number()) {
    options.maxAcceptedStepRotationRad =
        motionPrior["maxAcceptedStepRotationRad"].get<double>();
  }
  if (motionPrior.contains("forcedParticleRecoveryMaxStepTranslationMm") &&
      motionPrior["forcedParticleRecoveryMaxStepTranslationMm"].is_number()) {
    options.forcedParticleRecoveryMaxStepTranslationMm =
        std::max(motionPrior["forcedParticleRecoveryMaxStepTranslationMm"].get<double>(),
                 0.0);
  }
  if (motionPrior.contains("forcedParticleRecoveryMaxStepRotationRad") &&
      motionPrior["forcedParticleRecoveryMaxStepRotationRad"].is_number()) {
    options.forcedParticleRecoveryMaxStepRotationRad =
        std::max(motionPrior["forcedParticleRecoveryMaxStepRotationRad"].get<double>(),
                 0.0);
  }
  if (motionPrior.contains("constantVelocityFallbackConfidence") &&
      motionPrior["constantVelocityFallbackConfidence"].is_number()) {
    options.constantVelocityFallbackConfidence =
        motionPrior["constantVelocityFallbackConfidence"].get<double>();
  }
  if (motionPrior.contains("enableLegacyParticleFallback") &&
      motionPrior["enableLegacyParticleFallback"].is_boolean()) {
    options.enableLegacyParticleFallback =
        motionPrior["enableLegacyParticleFallback"].get<bool>();
  }
  if (motionPrior.contains("largeLkStepParticleFallbackThresholdMm") &&
      motionPrior["largeLkStepParticleFallbackThresholdMm"].is_number()) {
    options.largeLkStepParticleFallbackThresholdMm = std::max(
        motionPrior["largeLkStepParticleFallbackThresholdMm"].get<double>(),
        0.0);
  }
  if (motionPrior.contains("legacyParticlePointSampleCount") &&
      motionPrior["legacyParticlePointSampleCount"].is_number_integer()) {
    options.legacyParticlePointSampleCount =
        std::max(motionPrior["legacyParticlePointSampleCount"].get<int>(), 1);
  }
  if (motionPrior.contains("legacyParticleInterDistanceMm") &&
      motionPrior["legacyParticleInterDistanceMm"].is_number()) {
    options.legacyParticleInterDistanceMm =
        motionPrior["legacyParticleInterDistanceMm"].get<float>();
  }
  if (motionPrior.contains("legacyParticleInterNum") &&
      motionPrior["legacyParticleInterNum"].is_number_integer()) {
    options.legacyParticleInterNum =
        std::max(motionPrior["legacyParticleInterNum"].get<int>(), 1);
  }
  if (motionPrior.contains("legacyParticleCodeNum") &&
      motionPrior["legacyParticleCodeNum"].is_number_integer()) {
    options.legacyParticleCodeNum =
        std::max(motionPrior["legacyParticleCodeNum"].get<int>(), 1);
  }
  if (motionPrior.contains("legacyParticleCorrRatio") &&
      motionPrior["legacyParticleCorrRatio"].is_number()) {
    options.legacyParticleCorrRatio =
        motionPrior["legacyParticleCorrRatio"].get<float>();
  }
  if (motionPrior.contains("legacyParticleCorrDeleteRatio") &&
      motionPrior["legacyParticleCorrDeleteRatio"].is_number()) {
    options.legacyParticleCorrDeleteRatio =
        motionPrior["legacyParticleCorrDeleteRatio"].get<float>();
  }
  if (motionPrior.contains("legacyParticleSampleX") &&
      motionPrior["legacyParticleSampleX"].is_number_integer()) {
    options.legacyParticleSampleX =
        std::max(motionPrior["legacyParticleSampleX"].get<int>(), 1);
  }
  if (motionPrior.contains("legacyParticleSampleY") &&
      motionPrior["legacyParticleSampleY"].is_number_integer()) {
    options.legacyParticleSampleY =
        std::max(motionPrior["legacyParticleSampleY"].get<int>(), 1);
  }
  if (motionPrior.contains("enableTrackingOnlyPriorChain") &&
      motionPrior["enableTrackingOnlyPriorChain"].is_boolean()) {
    options.enableTrackingOnlyPriorChain =
        motionPrior["enableTrackingOnlyPriorChain"].get<bool>();
  }
  if (motionPrior.contains("advanceTransientStateOnEstimate") &&
      motionPrior["advanceTransientStateOnEstimate"].is_boolean()) {
    options.advanceTransientStateOnEstimate =
        motionPrior["advanceTransientStateOnEstimate"].get<bool>();
  }

  return options;
}

void ApplyTrackingV3MotionPriorExplicitOverrides(
    const std::string &jsonConfig,
    aidite::slam::tracking_v3::SequentialSurfacePoseProviderOptions &options) {
  if (jsonConfig.empty()) {
    return;
  }

  const auto root = nlohmann::json::parse(jsonConfig, nullptr, false);
  if (root.is_discarded() || !root.contains("trackingV3") ||
      !root["trackingV3"].is_object() ||
      !root["trackingV3"].contains("motionPrior") ||
      !root["trackingV3"]["motionPrior"].is_object()) {
    return;
  }

  const auto &motionPrior = root["trackingV3"]["motionPrior"];
  if (motionPrior.contains("enableLegacyParticleFallback") &&
      motionPrior["enableLegacyParticleFallback"].is_boolean()) {
    options.enableLegacyParticleFallback =
        motionPrior["enableLegacyParticleFallback"].get<bool>();
  }
  if (motionPrior.contains("largeLkStepParticleFallbackThresholdMm") &&
      motionPrior["largeLkStepParticleFallbackThresholdMm"].is_number()) {
    options.largeLkStepParticleFallbackThresholdMm = std::max(
        motionPrior["largeLkStepParticleFallbackThresholdMm"].get<double>(),
        0.0);
  }
  if (motionPrior.contains("enableTrackingOnlyPriorChain") &&
      motionPrior["enableTrackingOnlyPriorChain"].is_boolean()) {
    options.enableTrackingOnlyPriorChain =
        motionPrior["enableTrackingOnlyPriorChain"].get<bool>();
  }
}

TrackingV3DiagnosticLkMotionPriorConfig LoadTrackingV3DiagnosticLkMotionPriorConfig(
    const std::string &jsonConfig,
    const aidite::slam::tracking_v3::SequentialSurfacePoseProviderOptions
        &baseOptions) {
  TrackingV3DiagnosticLkMotionPriorConfig config;
  config.options.poseProviderOptions = baseOptions;
  config.options.diagnosticOnly = true;
  if (jsonConfig.empty()) {
    return config;
  }

  const auto root = nlohmann::json::parse(jsonConfig, nullptr, false);
  if (root.is_discarded() || !root.contains("trackingV3") ||
      !root["trackingV3"].is_object()) {
    return config;
  }
  const auto &trackingV3 = root["trackingV3"];
  if (!trackingV3.contains("motionPrior") ||
      !trackingV3["motionPrior"].is_object()) {
    return config;
  }

  const auto &motionPrior = trackingV3["motionPrior"];
  if (motionPrior.contains("enableDiagnosticLkCandidate") &&
      motionPrior["enableDiagnosticLkCandidate"].is_boolean()) {
    config.enabled =
        motionPrior["enableDiagnosticLkCandidate"].get<bool>();
  }
  if (motionPrior.contains("adoptDiagnosticLkCandidate") &&
      motionPrior["adoptDiagnosticLkCandidate"].is_boolean()) {
    config.options.diagnosticOnly =
        !motionPrior["adoptDiagnosticLkCandidate"].get<bool>();
  }
  return config;
}

aidite::slam::tracking_v3::PriorPoseFineAlignerOptions
LoadTrackingV3FineAlignerOptions(const std::string &jsonConfig) {
  using aidite::slam::tracking_v3::PriorPoseFineAlignerOptions;

  PriorPoseFineAlignerOptions options;
  options.enablePclGicp = true;
  options.adoptPclGicp = false;
  if (jsonConfig.empty()) {
    return options;
  }

  const auto root = nlohmann::json::parse(jsonConfig, nullptr, false);
  if (root.is_discarded()) {
    LogWarn("TrackingV3 smoke failed to parse algPara.json for fine aligner; using defaults.");
    return options;
  }
  if (root.contains("track") && root["track"].is_object()) {
    const auto &track = root["track"];
    if (track.contains("icpIterNum") && track["icpIterNum"].is_number_integer()) {
      options.maxIterations = std::max(track["icpIterNum"].get<int>(), 1);
      options.legacyIcpIterations = options.maxIterations;
    }
    if (track.contains("icpInterNumFixed") &&
        track["icpInterNumFixed"].is_number_integer()) {
      options.legacyIcpFixedIterations =
          std::max(track["icpInterNumFixed"].get<int>(), 0);
    }
    if (track.contains("icpDis") && track["icpDis"].is_array() &&
        !track["icpDis"].empty() && track["icpDis"][0].is_number()) {
      const double fineMaxDistanceMm = track["icpDis"][0].get<double>();
      if (fineMaxDistanceMm > 0.0) {
        options.maxCorrespondenceDistanceMm = fineMaxDistanceMm;
        options.legacyProjectiveMaxCorrespondenceDistanceMm =
            fineMaxDistanceMm;
        options.legacyIcpDistanceMm =
            Eigen::Vector2f(static_cast<float>(fineMaxDistanceMm),
                            static_cast<float>(fineMaxDistanceMm));
      }
    }
    if (track.contains("icpDisAvgThread") &&
        track["icpDisAvgThread"].is_number()) {
      options.legacyIcpResidualThresholdMm =
          track["icpDisAvgThread"].get<float>();
    }
    if (track.contains("icpDisAvgThreadMax") &&
        track["icpDisAvgThreadMax"].is_number()) {
      options.legacyIcpResidualThresholdMaxMm =
          track["icpDisAvgThreadMax"].get<float>();
    }
    if (track.contains("icpRataRay") && track["icpRataRay"].is_array() &&
        track["icpRataRay"].size() >= 2) {
      options.legacyIcpRataRay = Eigen::Vector2f(
          track["icpRataRay"][0].get<float>(),
          track["icpRataRay"][1].get<float>());
    }
    if (track.contains("icpRataRayMax") &&
        track["icpRataRayMax"].is_number()) {
      options.legacyIcpRataRayMax = track["icpRataRayMax"].get<float>();
    }
  }
  if (root.contains("fusion") && root["fusion"].is_object()) {
    const auto &fusion = root["fusion"];
    if (fusion.contains("viewBox") && fusion["viewBox"].is_array() &&
        fusion["viewBox"].size() >= 2) {
      options.legacyIcpViewBoxMm = Eigen::Vector2f(
          fusion["viewBox"][0].get<float>(),
          fusion["viewBox"][1].get<float>());
    }
  }
  if (!root.contains("trackingV3") || !root["trackingV3"].is_object()) {
    return options;
  }
  const auto &trackingV3 = root["trackingV3"];
  if (!trackingV3.contains("fineAligner") ||
      !trackingV3["fineAligner"].is_object()) {
    return options;
  }

  const auto &fineAligner = trackingV3["fineAligner"];
  if (fineAligner.contains("maxIterations") &&
      fineAligner["maxIterations"].is_number_integer()) {
    options.maxIterations =
        std::max(fineAligner["maxIterations"].get<int>(), 1);
  }
  if (fineAligner.contains("maxSourcePoints") &&
      fineAligner["maxSourcePoints"].is_number_integer()) {
    options.maxSourcePoints =
        std::max(fineAligner["maxSourcePoints"].get<int>(), 1);
  }
  if (fineAligner.contains("maxReferencePoints") &&
      fineAligner["maxReferencePoints"].is_number_integer()) {
    options.maxReferencePoints =
        std::max(fineAligner["maxReferencePoints"].get<int>(), 1);
  }
  if (fineAligner.contains("pclGicpMaxReferencePoints") &&
      fineAligner["pclGicpMaxReferencePoints"].is_number_integer()) {
    options.pclGicpMaxReferencePoints =
        std::max(fineAligner["pclGicpMaxReferencePoints"].get<int>(), 1);
  }
  if (fineAligner.contains("maxCorrespondenceDistanceMm") &&
      fineAligner["maxCorrespondenceDistanceMm"].is_number()) {
    options.maxCorrespondenceDistanceMm =
        fineAligner["maxCorrespondenceDistanceMm"].get<double>();
  }
  if (fineAligner.contains("maxPoseUpdateTranslationMm") &&
      fineAligner["maxPoseUpdateTranslationMm"].is_number()) {
    options.maxPoseUpdateTranslationMm =
        fineAligner["maxPoseUpdateTranslationMm"].get<double>();
  }
  if (fineAligner.contains("maxPoseUpdateRotationRad") &&
      fineAligner["maxPoseUpdateRotationRad"].is_number()) {
    options.maxPoseUpdateRotationRad =
        fineAligner["maxPoseUpdateRotationRad"].get<double>();
  }
  if (fineAligner.contains("preferPointToPlane") &&
      fineAligner["preferPointToPlane"].is_boolean()) {
    options.preferPointToPlane = fineAligner["preferPointToPlane"].get<bool>();
  }
  if (fineAligner.contains("fallbackToPointToPoint") &&
      fineAligner["fallbackToPointToPoint"].is_boolean()) {
    options.fallbackToPointToPoint =
        fineAligner["fallbackToPointToPoint"].get<bool>();
  }
  if (fineAligner.contains("fallbackToInitialPoseOnLargeUpdate") &&
      fineAligner["fallbackToInitialPoseOnLargeUpdate"].is_boolean()) {
    options.fallbackToInitialPoseOnLargeUpdate =
        fineAligner["fallbackToInitialPoseOnLargeUpdate"].get<bool>();
  }
  if (fineAligner.contains("pointToPlaneRequiredResidualRatio") &&
      fineAligner["pointToPlaneRequiredResidualRatio"].is_number()) {
    options.pointToPlaneRequiredResidualRatio =
        fineAligner["pointToPlaneRequiredResidualRatio"].get<double>();
  }
  if (fineAligner.contains("enableInitialGeometryFastAccept") &&
      fineAligner["enableInitialGeometryFastAccept"].is_boolean()) {
    options.enableInitialGeometryFastAccept =
        fineAligner["enableInitialGeometryFastAccept"].get<bool>();
  }
  if (fineAligner.contains("enableCoarseInitialGeometryFastAccept") &&
      fineAligner["enableCoarseInitialGeometryFastAccept"].is_boolean()) {
    options.enableCoarseInitialGeometryFastAccept =
        fineAligner["enableCoarseInitialGeometryFastAccept"].get<bool>();
  }
  if (fineAligner.contains("enableOrderedReferenceIcp") &&
      fineAligner["enableOrderedReferenceIcp"].is_boolean()) {
    options.enableOrderedReferenceIcp =
        fineAligner["enableOrderedReferenceIcp"].get<bool>();
  }
  if (fineAligner.contains("adoptOrderedReferenceIcp") &&
      fineAligner["adoptOrderedReferenceIcp"].is_boolean()) {
    options.adoptOrderedReferenceIcp =
        fineAligner["adoptOrderedReferenceIcp"].get<bool>();
  }
  if (fineAligner.contains("evaluateNonPreferredOrderedReferenceIcp") &&
      fineAligner["evaluateNonPreferredOrderedReferenceIcp"].is_boolean()) {
    options.evaluateNonPreferredOrderedReferenceIcp =
        fineAligner["evaluateNonPreferredOrderedReferenceIcp"].get<bool>();
  }
  if (fineAligner.contains("enableLegacyProjectiveGuideAlignment") &&
      fineAligner["enableLegacyProjectiveGuideAlignment"].is_boolean()) {
    options.enableLegacyProjectiveGuideAlignment =
        fineAligner["enableLegacyProjectiveGuideAlignment"].get<bool>();
  }
  if (fineAligner.contains("adoptLegacyProjectiveGuideAlignment") &&
      fineAligner["adoptLegacyProjectiveGuideAlignment"].is_boolean()) {
    options.adoptLegacyProjectiveGuideAlignment =
        fineAligner["adoptLegacyProjectiveGuideAlignment"].get<bool>();
  }
  if (fineAligner.contains("legacyProjectiveFallbackToPointToPoint") &&
      fineAligner["legacyProjectiveFallbackToPointToPoint"].is_boolean()) {
    options.legacyProjectiveFallbackToPointToPoint =
        fineAligner["legacyProjectiveFallbackToPointToPoint"].get<bool>();
  }
  if (fineAligner.contains("legacyProjectiveStridePx") &&
      fineAligner["legacyProjectiveStridePx"].is_number_integer()) {
    options.legacyProjectiveStridePx =
        std::max(fineAligner["legacyProjectiveStridePx"].get<int>(), 1);
  }
  if (fineAligner.contains("legacyProjectiveSearchRadiusPx") &&
      fineAligner["legacyProjectiveSearchRadiusPx"].is_number_integer()) {
    options.legacyProjectiveSearchRadiusPx =
        std::max(fineAligner["legacyProjectiveSearchRadiusPx"].get<int>(), 0);
  }
  if (fineAligner.contains("legacyProjectiveMinCorrespondences") &&
      fineAligner["legacyProjectiveMinCorrespondences"].is_number_integer()) {
    options.legacyProjectiveMinCorrespondences =
        std::max(fineAligner["legacyProjectiveMinCorrespondences"].get<int>(), 1);
  }
  if (fineAligner.contains("legacyProjectiveMaxCorrespondenceDistanceMm") &&
      fineAligner["legacyProjectiveMaxCorrespondenceDistanceMm"].is_number()) {
    options.legacyProjectiveMaxCorrespondenceDistanceMm =
        fineAligner["legacyProjectiveMaxCorrespondenceDistanceMm"].get<double>();
  }
  if (fineAligner.contains("legacyProjectiveMaxResidualMm") &&
      fineAligner["legacyProjectiveMaxResidualMm"].is_number()) {
    options.legacyProjectiveMaxResidualMm =
        fineAligner["legacyProjectiveMaxResidualMm"].get<double>();
  }
  if (fineAligner.contains("legacyProjectiveMinOverlap") &&
      fineAligner["legacyProjectiveMinOverlap"].is_number()) {
    options.legacyProjectiveMinOverlap =
        fineAligner["legacyProjectiveMinOverlap"].get<double>();
  }
  if (fineAligner.contains("legacyProjectiveMinNormalDot") &&
      fineAligner["legacyProjectiveMinNormalDot"].is_number()) {
    options.legacyProjectiveMinNormalDot =
        fineAligner["legacyProjectiveMinNormalDot"].get<double>();
  }
  if (fineAligner.contains("legacyProjectiveMaxPoseUpdateTranslationMm") &&
      fineAligner["legacyProjectiveMaxPoseUpdateTranslationMm"].is_number()) {
    options.legacyProjectiveMaxPoseUpdateTranslationMm =
        fineAligner["legacyProjectiveMaxPoseUpdateTranslationMm"].get<double>();
  }
  if (fineAligner.contains("legacyProjectiveMaxPoseUpdateRotationRad") &&
      fineAligner["legacyProjectiveMaxPoseUpdateRotationRad"].is_number()) {
    options.legacyProjectiveMaxPoseUpdateRotationRad =
        fineAligner["legacyProjectiveMaxPoseUpdateRotationRad"].get<double>();
  }
  if (fineAligner.contains("legacyProjectiveMaxStepFromLastAcceptedTranslationMm") &&
      fineAligner["legacyProjectiveMaxStepFromLastAcceptedTranslationMm"].is_number()) {
    options.legacyProjectiveMaxStepFromLastAcceptedTranslationMm =
        fineAligner["legacyProjectiveMaxStepFromLastAcceptedTranslationMm"].get<double>();
  }
  if (fineAligner.contains("legacyProjectiveMaxStepFromLastAcceptedRotationRad") &&
      fineAligner["legacyProjectiveMaxStepFromLastAcceptedRotationRad"].is_number()) {
    options.legacyProjectiveMaxStepFromLastAcceptedRotationRad =
        fineAligner["legacyProjectiveMaxStepFromLastAcceptedRotationRad"].get<double>();
  }
  if (fineAligner.contains("legacyProjectiveMaxStepFromLastAcceptedFrameGap") &&
      fineAligner["legacyProjectiveMaxStepFromLastAcceptedFrameGap"].is_number_integer()) {
    options.legacyProjectiveMaxStepFromLastAcceptedFrameGap =
        std::max(fineAligner["legacyProjectiveMaxStepFromLastAcceptedFrameGap"].get<int>(), 0);
  }
  if (fineAligner.contains("enableLegacyIcpReferenceAlignment") &&
      fineAligner["enableLegacyIcpReferenceAlignment"].is_boolean()) {
    options.enableLegacyIcpReferenceAlignment =
        fineAligner["enableLegacyIcpReferenceAlignment"].get<bool>();
  }
  if (fineAligner.contains("adoptLegacyIcpReferenceAlignment") &&
      fineAligner["adoptLegacyIcpReferenceAlignment"].is_boolean()) {
    options.adoptLegacyIcpReferenceAlignment =
        fineAligner["adoptLegacyIcpReferenceAlignment"].get<bool>();
  }
  if (fineAligner.contains("legacyIcpIterations") &&
      fineAligner["legacyIcpIterations"].is_number_integer()) {
    options.legacyIcpIterations =
        std::max(fineAligner["legacyIcpIterations"].get<int>(), 1);
  }
  if (fineAligner.contains("legacyIcpUseBoxDepth") &&
      fineAligner["legacyIcpUseBoxDepth"].is_boolean()) {
    options.legacyIcpUseBoxDepth =
        fineAligner["legacyIcpUseBoxDepth"].get<bool>();
  }
  if (fineAligner.contains("legacyParticleReferencePointSampleCount") &&
      fineAligner["legacyParticleReferencePointSampleCount"].is_number_integer()) {
    options.legacyParticleReferencePointSampleCount = std::max(
        fineAligner["legacyParticleReferencePointSampleCount"].get<int>(), 1);
  }
  if (fineAligner.contains("legacyParticleReferenceInterDistanceMm") &&
      fineAligner["legacyParticleReferenceInterDistanceMm"].is_number()) {
    options.legacyParticleReferenceInterDistanceMm =
        fineAligner["legacyParticleReferenceInterDistanceMm"].get<float>();
  }
  if (fineAligner.contains("legacyParticleReferenceInterNum") &&
      fineAligner["legacyParticleReferenceInterNum"].is_number_integer()) {
    options.legacyParticleReferenceInterNum =
        std::max(fineAligner["legacyParticleReferenceInterNum"].get<int>(), 1);
  }
  if (fineAligner.contains("legacyParticleReferenceCodeNum") &&
      fineAligner["legacyParticleReferenceCodeNum"].is_number_integer()) {
    options.legacyParticleReferenceCodeNum =
        std::max(fineAligner["legacyParticleReferenceCodeNum"].get<int>(), 1);
  }
  if (fineAligner.contains("legacyParticleReferenceCorrRatio") &&
      fineAligner["legacyParticleReferenceCorrRatio"].is_number()) {
    options.legacyParticleReferenceCorrRatio =
        fineAligner["legacyParticleReferenceCorrRatio"].get<float>();
  }
  if (fineAligner.contains("legacyParticleReferenceCorrDeleteRatio") &&
      fineAligner["legacyParticleReferenceCorrDeleteRatio"].is_number()) {
    options.legacyParticleReferenceCorrDeleteRatio =
        fineAligner["legacyParticleReferenceCorrDeleteRatio"].get<float>();
  }
  if (fineAligner.contains("legacyParticleReferenceSampleX") &&
      fineAligner["legacyParticleReferenceSampleX"].is_number_integer()) {
    options.legacyParticleReferenceSampleX =
        std::max(fineAligner["legacyParticleReferenceSampleX"].get<int>(), 1);
  }
  if (fineAligner.contains("legacyParticleReferenceSampleY") &&
      fineAligner["legacyParticleReferenceSampleY"].is_number_integer()) {
    options.legacyParticleReferenceSampleY =
        std::max(fineAligner["legacyParticleReferenceSampleY"].get<int>(), 1);
  }
  if (fineAligner.contains("legacyParticleReferenceMaxResidualMm") &&
      fineAligner["legacyParticleReferenceMaxResidualMm"].is_number()) {
    options.legacyParticleReferenceMaxResidualMm =
        fineAligner["legacyParticleReferenceMaxResidualMm"].get<double>();
  }
  if (fineAligner.contains("legacyParticleReferenceMaxPoseUpdateTranslationMm") &&
      fineAligner["legacyParticleReferenceMaxPoseUpdateTranslationMm"].is_number()) {
    options.legacyParticleReferenceMaxPoseUpdateTranslationMm =
        fineAligner["legacyParticleReferenceMaxPoseUpdateTranslationMm"].get<double>();
  }
  if (fineAligner.contains("legacyParticleReferenceMaxPoseUpdateRotationRad") &&
      fineAligner["legacyParticleReferenceMaxPoseUpdateRotationRad"].is_number()) {
    options.legacyParticleReferenceMaxPoseUpdateRotationRad =
        fineAligner["legacyParticleReferenceMaxPoseUpdateRotationRad"].get<double>();
  }
  if (fineAligner.contains("legacyParticleReferenceUsePredictedPoseSearchCenter") &&
      fineAligner["legacyParticleReferenceUsePredictedPoseSearchCenter"].is_boolean()) {
    options.legacyParticleReferenceUsePredictedPoseSearchCenter =
        fineAligner["legacyParticleReferenceUsePredictedPoseSearchCenter"].get<bool>();
  }
  if (fineAligner.contains("legacyParticleReferenceAllowParticleFallbackPredictedPoseSearchCenter") &&
      fineAligner["legacyParticleReferenceAllowParticleFallbackPredictedPoseSearchCenter"].is_boolean()) {
    options.legacyParticleReferenceAllowParticleFallbackPredictedPoseSearchCenter =
        fineAligner["legacyParticleReferenceAllowParticleFallbackPredictedPoseSearchCenter"].get<bool>();
  }
  if (fineAligner.contains("legacyParticleReferenceAllowNonContiguousParticleFallbackPredictedPoseSearchCenter") &&
      fineAligner["legacyParticleReferenceAllowNonContiguousParticleFallbackPredictedPoseSearchCenter"].is_boolean()) {
    options.legacyParticleReferenceAllowNonContiguousParticleFallbackPredictedPoseSearchCenter =
        fineAligner["legacyParticleReferenceAllowNonContiguousParticleFallbackPredictedPoseSearchCenter"].get<bool>();
  }
  if (fineAligner.contains("enablePclGicp") &&
      fineAligner["enablePclGicp"].is_boolean()) {
    options.enablePclGicp = fineAligner["enablePclGicp"].get<bool>();
  }
  if (fineAligner.contains("adoptPclGicp") &&
      fineAligner["adoptPclGicp"].is_boolean()) {
    options.adoptPclGicp = fineAligner["adoptPclGicp"].get<bool>();
  }
  if (fineAligner.contains("pclGicpRequireGroundedReference") &&
      fineAligner["pclGicpRequireGroundedReference"].is_boolean()) {
    options.pclGicpRequireGroundedReference =
        fineAligner["pclGicpRequireGroundedReference"].get<bool>();
  }
  if (fineAligner.contains("adoptPclGicpOnLargeInternalUpdate") &&
      fineAligner["adoptPclGicpOnLargeInternalUpdate"].is_boolean()) {
    options.adoptPclGicpOnLargeInternalUpdate =
        fineAligner["adoptPclGicpOnLargeInternalUpdate"].get<bool>();
  }
  if (fineAligner.contains("adoptPclGicpRecovery") &&
      fineAligner["adoptPclGicpRecovery"].is_boolean()) {
    options.adoptPclGicpRecovery =
        fineAligner["adoptPclGicpRecovery"].get<bool>();
  }
  if (fineAligner.contains("adoptGroundedLargeUpdateRecovery") &&
      fineAligner["adoptGroundedLargeUpdateRecovery"].is_boolean()) {
    options.adoptGroundedLargeUpdateRecovery =
        fineAligner["adoptGroundedLargeUpdateRecovery"].get<bool>();
  }
  if (fineAligner.contains("pclGicpRecoveryMaxResidualMm") &&
      fineAligner["pclGicpRecoveryMaxResidualMm"].is_number()) {
    options.pclGicpRecoveryMaxResidualMm =
        fineAligner["pclGicpRecoveryMaxResidualMm"].get<double>();
  }
  if (fineAligner.contains("pclGicpRecoveryMinOverlap") &&
      fineAligner["pclGicpRecoveryMinOverlap"].is_number()) {
    options.pclGicpRecoveryMinOverlap =
        fineAligner["pclGicpRecoveryMinOverlap"].get<double>();
  }
  if (fineAligner.contains("pclGicpRecoveryMinCorrespondences") &&
      fineAligner["pclGicpRecoveryMinCorrespondences"].is_number_integer()) {
    options.pclGicpRecoveryMinCorrespondences =
        std::max(fineAligner["pclGicpRecoveryMinCorrespondences"].get<int>(), 1);
  }
  if (fineAligner.contains("pclGicpRecoveryRequiredResidualRatio") &&
      fineAligner["pclGicpRecoveryRequiredResidualRatio"].is_number()) {
    options.pclGicpRecoveryRequiredResidualRatio =
        fineAligner["pclGicpRecoveryRequiredResidualRatio"].get<double>();
  }
  if (fineAligner.contains("pclGicpRecoveryMaxPoseUpdateTranslationMm") &&
      fineAligner["pclGicpRecoveryMaxPoseUpdateTranslationMm"].is_number()) {
    options.pclGicpRecoveryMaxPoseUpdateTranslationMm =
        fineAligner["pclGicpRecoveryMaxPoseUpdateTranslationMm"].get<double>();
  }
  if (fineAligner.contains("pclGicpRecoveryMaxPoseUpdateRotationRad") &&
      fineAligner["pclGicpRecoveryMaxPoseUpdateRotationRad"].is_number()) {
    options.pclGicpRecoveryMaxPoseUpdateRotationRad =
        fineAligner["pclGicpRecoveryMaxPoseUpdateRotationRad"].get<double>();
  }
  if (fineAligner.contains("pclGicpRecoveryMaxStepFromLastAcceptedTranslationMm") &&
      fineAligner["pclGicpRecoveryMaxStepFromLastAcceptedTranslationMm"].is_number()) {
    options.pclGicpRecoveryMaxStepFromLastAcceptedTranslationMm =
        fineAligner["pclGicpRecoveryMaxStepFromLastAcceptedTranslationMm"].get<double>();
  }
  if (fineAligner.contains("pclGicpRecoveryMaxStepFromLastAcceptedRotationRad") &&
      fineAligner["pclGicpRecoveryMaxStepFromLastAcceptedRotationRad"].is_number()) {
    options.pclGicpRecoveryMaxStepFromLastAcceptedRotationRad =
        fineAligner["pclGicpRecoveryMaxStepFromLastAcceptedRotationRad"].get<double>();
  }

  return options;
}

aidite::slam::tracking_v3::LegacyRaycastParticleCoarseAlignerOptions
MakeLegacyRaycastParticleCoarseAlignerOptions(
    const aidite::slam::tracking_v3::PriorPoseFineAlignerOptions
        &fineAlignerOptions) {
  aidite::slam::tracking_v3::LegacyRaycastParticleCoarseAlignerOptions options;
  options.pointSampleCount =
      fineAlignerOptions.legacyParticleReferencePointSampleCount;
  options.interDistanceMm =
      fineAlignerOptions.legacyParticleReferenceInterDistanceMm;
  options.interNum =
      fineAlignerOptions.legacyParticleReferenceInterNum;
  options.codeNum =
      fineAlignerOptions.legacyParticleReferenceCodeNum;
  options.corrRatio =
      fineAlignerOptions.legacyParticleReferenceCorrRatio;
  options.corrDeleteRatio =
      fineAlignerOptions.legacyParticleReferenceCorrDeleteRatio;
  options.sampleX =
      fineAlignerOptions.legacyParticleReferenceSampleX;
  options.sampleY =
      fineAlignerOptions.legacyParticleReferenceSampleY;
  options.residualConfidenceScaleMm =
      fineAlignerOptions.legacyParticleReferenceMaxResidualMm;
  options.enablePredictedPoseSearchCenter =
      fineAlignerOptions.legacyParticleReferenceUsePredictedPoseSearchCenter;
  options.allowParticleFallbackPredictedPoseSearchCenter =
      fineAlignerOptions
          .legacyParticleReferenceAllowParticleFallbackPredictedPoseSearchCenter;
  options.allowNonContiguousParticleFallbackPredictedPoseSearchCenter =
      fineAlignerOptions
          .legacyParticleReferenceAllowNonContiguousParticleFallbackPredictedPoseSearchCenter;
  return options;
}

aidite::slam::tracking_v3::SurfacePoseValidatorOptions
LoadTrackingV3PoseValidatorOptions(
    const std::string &jsonConfig,
    const aidite::slam::tracking_v3::FusionEligibilityOptions
        &fusionEligibilityOptions) {
  using aidite::slam::tracking_v3::SurfacePoseValidatorOptions;

  SurfacePoseValidatorOptions options;
  options.minOverlap = fusionEligibilityOptions.minOverlap;
  options.minCorrespondenceCount =
      fusionEligibilityOptions.minCorrespondenceCount;
  options.maxResidualMm = fusionEligibilityOptions.maxResidualMm;
  options.maxPoseUpdateTranslationMm =
      fusionEligibilityOptions.maxPoseUpdateTranslationMm;
  options.maxPoseUpdateRotationRad =
      fusionEligibilityOptions.maxPoseUpdateRotationRad;
  options.minFrameValidRatio = fusionEligibilityOptions.minValidRatio;
  if (jsonConfig.empty()) {
    return options;
  }

  const auto root = nlohmann::json::parse(jsonConfig, nullptr, false);
  if (root.is_discarded()) {
    LogWarn("TrackingV3 smoke failed to parse algPara.json for pose validator; using defaults.");
    return options;
  }
  if (!root.contains("trackingV3") || !root["trackingV3"].is_object()) {
    return options;
  }
  const auto &trackingV3 = root["trackingV3"];
  if (!trackingV3.contains("poseValidator") ||
      !trackingV3["poseValidator"].is_object()) {
    return options;
  }

  const auto &validator = trackingV3["poseValidator"];
  if (validator.contains("minConfidence") &&
      validator["minConfidence"].is_number()) {
    options.minConfidence = validator["minConfidence"].get<double>();
  }
  if (validator.contains("minOverlap") &&
      validator["minOverlap"].is_number()) {
    options.minOverlap = validator["minOverlap"].get<double>();
  }
  if (validator.contains("minCorrespondenceCount") &&
      validator["minCorrespondenceCount"].is_number_integer()) {
    options.minCorrespondenceCount =
        std::max(validator["minCorrespondenceCount"].get<int>(), 0);
  }
  if (validator.contains("minLargeStepCorrespondenceCount") &&
      validator["minLargeStepCorrespondenceCount"].is_number_integer()) {
    options.minLargeStepCorrespondenceCount =
        std::max(validator["minLargeStepCorrespondenceCount"].get<int>(), 0);
  }
  if (validator.contains("largeStepLowCorrespondenceTranslationMm") &&
      validator["largeStepLowCorrespondenceTranslationMm"].is_number()) {
    options.largeStepLowCorrespondenceTranslationMm =
        validator["largeStepLowCorrespondenceTranslationMm"].get<double>();
  }
  if (validator.contains("largeStepLowCorrespondenceRotationRad") &&
      validator["largeStepLowCorrespondenceRotationRad"].is_number()) {
    options.largeStepLowCorrespondenceRotationRad =
        validator["largeStepLowCorrespondenceRotationRad"].get<double>();
  }
  if (validator.contains("maxResidualMm") &&
      validator["maxResidualMm"].is_number()) {
    options.maxResidualMm = validator["maxResidualMm"].get<double>();
  }
  if (validator.contains("maxPoseUpdateTranslationMm") &&
      validator["maxPoseUpdateTranslationMm"].is_number()) {
    options.maxPoseUpdateTranslationMm =
        validator["maxPoseUpdateTranslationMm"].get<double>();
  }
  if (validator.contains("maxPoseUpdateRotationRad") &&
      validator["maxPoseUpdateRotationRad"].is_number()) {
    options.maxPoseUpdateRotationRad =
        validator["maxPoseUpdateRotationRad"].get<double>();
  }
  if (validator.contains("maxUngroundedReferencePoseUpdateTranslationMm") &&
      validator["maxUngroundedReferencePoseUpdateTranslationMm"].is_number()) {
    options.maxUngroundedReferencePoseUpdateTranslationMm =
        validator["maxUngroundedReferencePoseUpdateTranslationMm"].get<double>();
  }
  if (validator.contains("maxUngroundedReferencePoseUpdateRotationRad") &&
      validator["maxUngroundedReferencePoseUpdateRotationRad"].is_number()) {
    options.maxUngroundedReferencePoseUpdateRotationRad =
        validator["maxUngroundedReferencePoseUpdateRotationRad"].get<double>();
  }
  if (validator.contains(
          "maxUngroundedReferenceStepFromLastAcceptedTranslationMm") &&
      validator["maxUngroundedReferenceStepFromLastAcceptedTranslationMm"]
          .is_number()) {
    options.maxUngroundedReferenceStepFromLastAcceptedTranslationMm =
        validator["maxUngroundedReferenceStepFromLastAcceptedTranslationMm"]
            .get<double>();
  }
  if (validator.contains(
          "maxUngroundedReferenceStepFromLastAcceptedRotationRad") &&
      validator["maxUngroundedReferenceStepFromLastAcceptedRotationRad"]
          .is_number()) {
    options.maxUngroundedReferenceStepFromLastAcceptedRotationRad =
        validator["maxUngroundedReferenceStepFromLastAcceptedRotationRad"]
            .get<double>();
  }
  if (validator.contains(
          "minUngroundedReferenceStepFromLastAcceptedFrameGap") &&
      validator["minUngroundedReferenceStepFromLastAcceptedFrameGap"]
          .is_number_integer()) {
    options.minUngroundedReferenceStepFromLastAcceptedFrameGap =
        std::max(
            validator["minUngroundedReferenceStepFromLastAcceptedFrameGap"]
                .get<int>(),
            0);
  }
  if (validator.contains(
          "maxStaleAcceptedPoseStepFromLastAcceptedTranslationMm") &&
      validator["maxStaleAcceptedPoseStepFromLastAcceptedTranslationMm"]
          .is_number()) {
    options.maxStaleAcceptedPoseStepFromLastAcceptedTranslationMm =
        validator["maxStaleAcceptedPoseStepFromLastAcceptedTranslationMm"]
            .get<double>();
  }
  if (validator.contains(
          "maxStaleAcceptedPoseStepFromLastAcceptedRotationRad") &&
      validator["maxStaleAcceptedPoseStepFromLastAcceptedRotationRad"]
          .is_number()) {
    options.maxStaleAcceptedPoseStepFromLastAcceptedRotationRad =
        validator["maxStaleAcceptedPoseStepFromLastAcceptedRotationRad"]
            .get<double>();
  }
  if (validator.contains("minStaleAcceptedPoseStepFromLastAcceptedFrameGap") &&
      validator["minStaleAcceptedPoseStepFromLastAcceptedFrameGap"]
          .is_number_integer()) {
    options.minStaleAcceptedPoseStepFromLastAcceptedFrameGap =
        std::max(
            validator["minStaleAcceptedPoseStepFromLastAcceptedFrameGap"]
                .get<int>(),
            0);
  }
  if (validator.contains("maxGroundedReferencePoseUpdateTranslationMm") &&
      validator["maxGroundedReferencePoseUpdateTranslationMm"].is_number()) {
    options.maxGroundedReferencePoseUpdateTranslationMm =
        validator["maxGroundedReferencePoseUpdateTranslationMm"].get<double>();
  }
  if (validator.contains("maxGroundedReferencePoseUpdateRotationRad") &&
      validator["maxGroundedReferencePoseUpdateRotationRad"].is_number()) {
    options.maxGroundedReferencePoseUpdateRotationRad =
        validator["maxGroundedReferencePoseUpdateRotationRad"].get<double>();
  }
  if (validator.contains("maxPclGicpRecoveryPoseUpdateTranslationMm") &&
      validator["maxPclGicpRecoveryPoseUpdateTranslationMm"].is_number()) {
    options.maxPclGicpRecoveryPoseUpdateTranslationMm =
        validator["maxPclGicpRecoveryPoseUpdateTranslationMm"].get<double>();
  }
  if (validator.contains("maxPclGicpRecoveryPoseUpdateRotationRad") &&
      validator["maxPclGicpRecoveryPoseUpdateRotationRad"].is_number()) {
    options.maxPclGicpRecoveryPoseUpdateRotationRad =
        validator["maxPclGicpRecoveryPoseUpdateRotationRad"].get<double>();
  }
  if (validator.contains("minFrameValidRatio") &&
      validator["minFrameValidRatio"].is_number()) {
    options.minFrameValidRatio =
        validator["minFrameValidRatio"].get<double>();
  }
  if (validator.contains("minFrameValidPointCount") &&
      validator["minFrameValidPointCount"].is_number_integer()) {
    const auto value = validator["minFrameValidPointCount"].get<long long>();
    options.minFrameValidPointCount =
        static_cast<std::size_t>(std::max<long long>(value, 0));
  }
  if (validator.contains("allowBootstrapWithoutGeometry") &&
      validator["allowBootstrapWithoutGeometry"].is_boolean()) {
    options.allowBootstrapWithoutGeometry =
        validator["allowBootstrapWithoutGeometry"].get<bool>();
  }
  if (validator.contains("requireStableAlignment") &&
      validator["requireStableAlignment"].is_boolean()) {
    options.requireStableAlignment =
        validator["requireStableAlignment"].get<bool>();
  }

  return options;
}

bool BuildTrackingV3SmokeSurfaceFrame(
    TrackingV3SmokeFrame &frame,
    const aidite::slam::tracking_v3::SurfaceFrameIslandFilterOptions
        &islandFilterOptions,
    const aidite::slam::tracking_v3::SurfaceCameraModel &cameraModel) {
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
  descriptor.camera = cameraModel;
  descriptor.qualityHint.valid = true;
  descriptor.qualityHint.totalPointCount =
      static_cast<std::size_t>(rows) * static_cast<std::size_t>(cols);
  descriptor.qualityHint.validPointCount = frame.filteredValidCount;
  descriptor.qualityHint.validNormalCount = frame.filteredValidCount;
  descriptor.residency = FrameResidency::HostOnly;
  descriptor.source.kind = SurfaceSourceKind::SurfaceTensor;
  descriptor.source.sourceFrame = frame.depth.data;
  descriptor.source.legacyFrame = frame.depth.data;
  descriptor.source.legacyPointImageFrame = nullptr;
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

bool ReattachTrackingV3SmokeSurfaceFrame(
    TrackingV3SmokeFrame &frame,
    const aidite::slam::tracking_v3::SurfaceCameraModel &cameraModel) {
  using namespace aidite::slam::tracking_v3;

  if (frame.depth.empty() || frame.normal.empty() || frame.color.empty() ||
      frame.validity.empty() || frame.colorsRgb.empty()) {
    LogError("TrackingV3 smoke frame {} cannot reattach empty SurfaceFrame buffers.",
             frame.sourceIndex);
    return false;
  }
  if (frame.depth.type() != CV_32FC3 || frame.normal.type() != CV_32FC3 ||
      frame.color.type() != CV_8UC3) {
    LogError("TrackingV3 smoke frame {} cannot reattach invalid image tensor types.",
             frame.sourceIndex);
    return false;
  }
  if (frame.depth.rows != frame.normal.rows ||
      frame.depth.cols != frame.normal.cols ||
      frame.depth.rows != frame.color.rows ||
      frame.depth.cols != frame.color.cols) {
    LogError("TrackingV3 smoke frame {} cannot reattach mismatched image extents.",
             frame.sourceIndex);
    return false;
  }

  const int rows = frame.depth.rows;
  const int cols = frame.depth.cols;
  const std::size_t pointCount =
      static_cast<std::size_t>(rows) * static_cast<std::size_t>(cols);
  if (frame.validity.size() < pointCount ||
      frame.colorsRgb.size() < pointCount * 3U) {
    LogError("TrackingV3 smoke frame {} cannot reattach undersized SurfaceFrame buffers.",
             frame.sourceIndex);
    return false;
  }

  SurfaceFrameDescriptor descriptor;
  descriptor.frameId = frame.frameId;
  descriptor.timestampNs =
      static_cast<int64_t>(frame.sourceIndex) * static_cast<int64_t>(1000000);
  descriptor.extent.width = cols;
  descriptor.extent.height = rows;
  descriptor.extent.packedCount = rows * cols;
  descriptor.camera = cameraModel;
  descriptor.qualityHint.valid = true;
  descriptor.qualityHint.totalPointCount = pointCount;
  descriptor.qualityHint.validPointCount = frame.filteredValidCount;
  descriptor.qualityHint.validNormalCount = frame.filteredValidCount;
  descriptor.residency = FrameResidency::HostOnly;
  descriptor.source.kind = SurfaceSourceKind::SurfaceTensor;
  descriptor.source.sourceFrame = frame.depth.data;
  descriptor.source.legacyFrame = frame.depth.data;
  descriptor.source.legacyPointImageFrame = nullptr;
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
    LogError("TrackingV3 smoke frame {} failed to reattach SurfaceFrame tensors.",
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

std::optional<TrackingV3SmokeFrame> LoadTrackingV3SmokeFrameAt(
    const std::string &path, int sourceIndex, int frameId,
    const aidite::slam::tracking_v3::SurfaceFrameIslandFilterOptions
        &islandFilterOptions,
    const aidite::slam::tracking_v3::SurfaceCameraModel &cameraModel) {
  const std::filesystem::path folder =
      std::filesystem::path(path) / std::to_string(sourceIndex);
  const std::filesystem::path fileDepth = folder / "0.exr";
  const std::filesystem::path fileNorm = folder / "1.exr";
  const std::filesystem::path fileColor = folder / "2.png";
  const std::filesystem::path fileMask = folder / "3.png";

  if (!std::filesystem::exists(fileDepth) ||
      !std::filesystem::exists(fileNorm) ||
      !std::filesystem::exists(fileColor)) {
    LogWarn("TrackingV3 smoke skip source frame {}: missing depth/normal/color files.",
            sourceIndex);
    return std::nullopt;
  }

  TrackingV3SmokeFrame frame;
  frame.sourceIndex = sourceIndex;
  frame.sourceFolder = folder.string();
  frame.frameId = frameId;
  frame.depth =
      ContinuousClone(cv::imread(fileDepth.string(), cv::IMREAD_UNCHANGED));
  frame.normal =
      ContinuousClone(cv::imread(fileNorm.string(), cv::IMREAD_UNCHANGED));
  frame.color =
      ContinuousClone(cv::imread(fileColor.string(), cv::IMREAD_UNCHANGED));
  if (std::filesystem::exists(fileMask)) {
    frame.mask =
        ContinuousClone(cv::imread(fileMask.string(), cv::IMREAD_UNCHANGED));
  }

  if (!BuildTrackingV3SmokeSurfaceFrame(frame, islandFilterOptions,
                                        cameraModel)) {
    LogWarn("TrackingV3 smoke skip source frame {}: failed to build SurfaceFrame.",
            sourceIndex);
    return std::nullopt;
  }

  return frame;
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
                                  &islandFilterOptions,
                          const aidite::slam::tracking_v3::SurfaceCameraModel
                              &cameraModel) {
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

    auto frame = LoadTrackingV3SmokeFrameAt(path, i, frameId + 1,
                                            islandFilterOptions, cameraModel);
    if (!frame.has_value()) {
      continue;
    }

    ++frameId;
    frames.push_back(std::move(*frame));
  }

  return frames;
}

class PrefetchingTrackingV3SmokeFrameSource final
    : public aidite::slam::tracking_v3::SurfaceFrameSource {
public:
  PrefetchingTrackingV3SmokeFrameSource(
      std::string path, int startIdx, int endIdx, int step, int maxFrames,
      aidite::slam::tracking_v3::SurfaceFrameIslandFilterOptions
          islandFilterOptions,
      aidite::slam::tracking_v3::SurfaceCameraModel cameraModel)
      : path_(std::move(path)), startIdx_(startIdx), endIdx_(endIdx),
        step_(step), maxFrames_(maxFrames),
        islandFilterOptions_(islandFilterOptions),
        cameraModel_(cameraModel) {}

  ~PrefetchingTrackingV3SmokeFrameSource() override { join(); }

  aidite::slam::tracking_v3::TrackingResult<
      aidite::slam::tracking_v3::SurfaceFrameSourceOutput>
  nextFrame() override {
    using namespace aidite::slam::tracking_v3;

    ensureStarted();

    std::unique_lock<std::mutex> lock(mutex_);
    const auto waitStart = std::chrono::steady_clock::now();
    condition_.wait(lock, [this] {
      return !readyFrames_.empty() || finished_ || failed_;
    });
    consumerWaitSeconds_ +=
        std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                      waitStart)
            .count();

    if (failed_ && readyFrames_.empty()) {
      auto failure = TrackingResult<SurfaceFrameSourceOutput>::failure(
          TrackingStatusCode::InvalidInput, "TrackingV3SmokeFrameSource",
          failureReason_);
      failure.value.frameId = -1;
      return failure;
    }

    SurfaceFrameSourceOutput output;
    if (readyFrames_.empty() && finished_) {
      return TrackingResult<SurfaceFrameSourceOutput>::success(
          std::move(output));
    }

    currentFrame_ = std::move(readyFrames_.front());
    readyFrames_.pop_front();
    condition_.notify_all();
    lock.unlock();

    if (!ReattachTrackingV3SmokeSurfaceFrame(currentFrame_, cameraModel_)) {
      auto failure = TrackingResult<SurfaceFrameSourceOutput>::failure(
          TrackingStatusCode::InvalidInput, "TrackingV3SmokeFrameSource",
          "failed to reattach prefetched smoke frame buffers");
      failure.value.frameId = currentFrame_.frameId;
      return failure;
    }

    fedFrameInfos_.push_back(MakeTrackingV3SmokeFrameInfo(currentFrame_));
    output.frameId = currentFrame_.frameId;
    output.frame = currentFrame_.surfaceFrame;
    return TrackingResult<SurfaceFrameSourceOutput>::success(std::move(output));
  }

  void join() {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stopRequested_ = true;
    }
    condition_.notify_all();
    if (loaderThread_.joinable()) {
      loaderThread_.join();
    }
  }

  const std::vector<TrackingV3SmokeFrameInfo> &frameInfos() const noexcept {
    return fedFrameInfos_;
  }

  double producerLoadSeconds() const noexcept { return producerLoadSeconds_; }

  double consumerWaitSeconds() const noexcept { return consumerWaitSeconds_; }

  std::size_t prefetchCapacity() const noexcept { return kMaxPrefetchFrames; }

private:
  static constexpr std::size_t kMaxPrefetchFrames = 2U;

  void ensureStarted() {
    if (started_) {
      return;
    }
    started_ = true;
    loaderThread_ =
        std::thread(&PrefetchingTrackingV3SmokeFrameSource::loaderLoop, this);
  }

  void loaderLoop() noexcept {
    double loadSeconds = 0.0;
    try {
      int frameId = 0;
      int loadedFrames = 0;
      if (step_ <= 0 || endIdx_ < startIdx_) {
        markFinished(loadSeconds);
        return;
      }

      for (int sourceIndex = startIdx_; sourceIndex <= endIdx_;
           sourceIndex += step_) {
        if (maxFrames_ > 0 && loadedFrames >= maxFrames_) {
          break;
        }

        const auto loadStart = std::chrono::steady_clock::now();
        auto frame = LoadTrackingV3SmokeFrameAt(
            path_, sourceIndex, frameId + 1, islandFilterOptions_,
            cameraModel_);
        loadSeconds +=
            std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                          loadStart)
                .count();
        if (!frame.has_value()) {
          continue;
        }

        ++frameId;
        ++loadedFrames;

        std::unique_lock<std::mutex> lock(mutex_);
        condition_.wait(lock, [this] {
          return stopRequested_ || readyFrames_.size() < kMaxPrefetchFrames;
        });
        if (stopRequested_) {
          producerLoadSeconds_ = loadSeconds;
          return;
        }
        readyFrames_.push_back(std::move(*frame));
        condition_.notify_all();
      }

      markFinished(loadSeconds);
    } catch (const std::exception &e) {
      markFailure(loadSeconds, e.what());
    } catch (...) {
      markFailure(loadSeconds, "unknown exception while loading smoke frames");
    }
  }

  void markFinished(double loadSeconds) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      producerLoadSeconds_ = loadSeconds;
      finished_ = true;
    }
    condition_.notify_all();
  }

  void markFailure(double loadSeconds, std::string reason) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      producerLoadSeconds_ = loadSeconds;
      failureReason_ = std::move(reason);
      failed_ = true;
    }
    condition_.notify_all();
  }

  std::string path_;
  int startIdx_ = 0;
  int endIdx_ = 0;
  int step_ = 1;
  int maxFrames_ = 0;
  aidite::slam::tracking_v3::SurfaceFrameIslandFilterOptions
      islandFilterOptions_{};
  aidite::slam::tracking_v3::SurfaceCameraModel cameraModel_{};

  mutable std::mutex mutex_;
  std::condition_variable condition_;
  std::deque<TrackingV3SmokeFrame> readyFrames_;
  TrackingV3SmokeFrame currentFrame_;
  std::thread loaderThread_;
  bool started_ = false;
  bool finished_ = false;
  bool failed_ = false;
  bool stopRequested_ = false;
  std::string failureReason_;
  std::vector<TrackingV3SmokeFrameInfo> fedFrameInfos_;
  double producerLoadSeconds_ = 0.0;
  double consumerWaitSeconds_ = 0.0;
};

const char *MotionPriorSourceName(
    aidite::slam::tracking_v3::MotionPriorSource source) {
  using aidite::slam::tracking_v3::MotionPriorSource;
  switch (source) {
  case MotionPriorSource::None:
    return "none";
  case MotionPriorSource::Lk:
    return "lk";
  case MotionPriorSource::ConstantVelocity:
    return "constantVelocity";
  case MotionPriorSource::SurfaceCorrespondence:
    return "surfaceCorrespondence";
  case MotionPriorSource::SurfaceCentroid:
    return "surfaceCentroid";
  case MotionPriorSource::ParticleFallback:
    return "particleFallback";
  case MotionPriorSource::Reloc:
    return "reloc";
  }
  return "unknown";
}

const char *ReferenceSourceName(
    aidite::slam::tracking_v3::ReferenceSource source) {
  using aidite::slam::tracking_v3::ReferenceSource;
  switch (source) {
  case ReferenceSource::None:
    return "none";
  case ReferenceSource::TsdfRaycast:
    return "tsdfRaycast";
  case ReferenceSource::Cached:
    return "cached";
  case ReferenceSource::LocalSurfel:
    return "localSurfel";
  case ReferenceSource::MeshPatch:
    return "meshPatch";
  case ReferenceSource::ProjectiveMapAssociation:
    return "projectiveMapAssociation";
  }
  return "unknown";
}

const char *ReferenceCandidateName(
    aidite::slam::tracking_v3::TrackingFusionReferenceCandidate candidate) {
  using aidite::slam::tracking_v3::TrackingFusionReferenceCandidate;
  switch (candidate) {
  case TrackingFusionReferenceCandidate::None:
    return "none";
  case TrackingFusionReferenceCandidate::PointMap:
    return "pointMap";
  case TrackingFusionReferenceCandidate::MeshPatch:
    return "meshPatch";
  case TrackingFusionReferenceCandidate::TsdfRaycast:
    return "tsdfRaycast";
  case TrackingFusionReferenceCandidate::GuideFrame:
    return "guideFrame";
  case TrackingFusionReferenceCandidate::MapProjective:
    return "mapProjective";
  }
  return "unknown";
}

const char *ReferenceDecisionName(
    aidite::slam::tracking_v3::TrackingFusionReferenceDecision decision) {
  using aidite::slam::tracking_v3::TrackingFusionReferenceDecision;
  switch (decision) {
  case TrackingFusionReferenceDecision::None:
    return "none";
  case TrackingFusionReferenceDecision::NotEvaluated:
    return "notEvaluated";
  case TrackingFusionReferenceDecision::MissingContext:
    return "missingContext";
  case TrackingFusionReferenceDecision::CandidateFailed:
    return "candidateFailed";
  case TrackingFusionReferenceDecision::QualityRejected:
    return "qualityRejected";
  case TrackingFusionReferenceDecision::LowSourceSupport:
    return "lowSourceSupport";
  case TrackingFusionReferenceDecision::PointMapBetter:
    return "pointMapBetter";
  case TrackingFusionReferenceDecision::RiskRejected:
    return "riskRejected";
  case TrackingFusionReferenceDecision::AdoptionDisabled:
    return "adoptionDisabled";
  case TrackingFusionReferenceDecision::Adopted:
    return "adopted";
  case TrackingFusionReferenceDecision::Fallback:
    return "fallback";
  }
  return "unknown";
}

const char *TrackingV3AttemptKindName(int attemptKind) {
  switch (attemptKind) {
  case 0:
    return "primaryReference";
  case 1:
    return "tsdfRetry";
  case 2:
    return "particlePriorRetry";
  case 3:
    return "legacyIcpReferenceRescue";
  case 4:
    return "acceptedCoarseProbe";
  case 5:
    return "provisionalRecoveryConfirmation";
  default:
    if (attemptKind >= 10) {
      return "priorHypothesis";
    }
    return "unknown";
  }
}

struct LegacyFedFrame {
  int frameId = 0;
  int sourceIndex = 0;
  std::string sourceFolder;
};

struct LegacyWorldPoseLogRecord {
  int frameId = 0;
  int rtRecordIndex = -1;
  int logOrdinal = 0;
  std::string source;
  double tx = 0.0;
  double ty = 0.0;
  double tz = 0.0;
  std::array<double, 9> r{};
};

std::string CsvEscape(const std::string &value) {
  bool needsQuotes = false;
  for (char c : value) {
    if (c == '"' || c == ',' || c == '\n' || c == '\r') {
      needsQuotes = true;
      break;
    }
  }
  if (!needsQuotes) {
    return value;
  }
  std::string escaped;
  escaped.reserve(value.size() + 2);
  escaped.push_back('"');
  for (char c : value) {
    if (c == '"') {
      escaped.push_back('"');
    }
    escaped.push_back(c);
  }
  escaped.push_back('"');
  return escaped;
}

std::optional<std::string> ExtractLogValue(const std::string &line,
                                           const std::string &key) {
  const std::string needle = key + "=";
  const std::size_t pos = line.find(needle);
  if (pos == std::string::npos) {
    return std::nullopt;
  }
  const std::size_t start = pos + needle.size();
  std::size_t end = start;
  while (end < line.size() && !std::isspace(static_cast<unsigned char>(line[end]))) {
    ++end;
  }
  return line.substr(start, end - start);
}

std::optional<int> ExtractLogInt(const std::string &line,
                                 const std::string &key) {
  const auto value = ExtractLogValue(line, key);
  if (!value) {
    return std::nullopt;
  }
  try {
    return std::stoi(*value);
  } catch (const std::exception &) {
    return std::nullopt;
  }
}

std::optional<double> ExtractLogDouble(const std::string &line,
                                       const std::string &key) {
  const auto value = ExtractLogValue(line, key);
  if (!value) {
    return std::nullopt;
  }
  try {
    return std::stod(*value);
  } catch (const std::exception &) {
    return std::nullopt;
  }
}

std::optional<LegacyWorldPoseLogRecord>
ParseLegacyWorldPoseLine(const std::string &line, int logOrdinal) {
  if (line.find("LEGACY_FRAME_POSE") == std::string::npos) {
    return std::nullopt;
  }

  LegacyWorldPoseLogRecord record;
  record.logOrdinal = logOrdinal;
  const auto frameId = ExtractLogInt(line, "frameId");
  if (!frameId) {
    return std::nullopt;
  }
  record.frameId = *frameId;
  record.rtRecordIndex =
      ExtractLogInt(line, "rtRecordIndex").value_or(logOrdinal - 1);
  record.source = ExtractLogValue(line, "source").value_or("unknown");
  const auto tx = ExtractLogDouble(line, "tx");
  const auto ty = ExtractLogDouble(line, "ty");
  const auto tz = ExtractLogDouble(line, "tz");
  if (!tx || !ty || !tz) {
    return std::nullopt;
  }
  record.tx = *tx;
  record.ty = *ty;
  record.tz = *tz;

  constexpr const char *kRotationKeys[9] = {
      "r00", "r01", "r02", "r10", "r11", "r12", "r20", "r21", "r22"};
  for (std::size_t i = 0; i < record.r.size(); ++i) {
    const auto value = ExtractLogDouble(line, kRotationKeys[i]);
    if (!value) {
      return std::nullopt;
    }
    record.r[i] = *value;
  }
  return record;
}

std::vector<LegacyWorldPoseLogRecord>
ReadLegacyWorldPoseRecords(const std::filesystem::path &logFilePath) {
  std::vector<LegacyWorldPoseLogRecord> records;
  if (logFilePath.empty()) {
    return records;
  }
  std::ifstream input(logFilePath);
  if (!input.is_open()) {
    LogWarn("Legacy world pose diagnostics failed to open log file: {}",
            logFilePath.string());
    return records;
  }

  std::string line;
  int ordinal = 0;
  while (std::getline(input, line)) {
    auto record = ParseLegacyWorldPoseLine(line, ordinal + 1);
    if (!record) {
      continue;
    }
    ++ordinal;
    record->logOrdinal = ordinal;
    if (record->rtRecordIndex < 0) {
      record->rtRecordIndex = ordinal - 1;
    }
    records.push_back(*record);
  }
  return records;
}

double LegacyPoseTranslationStep(const LegacyWorldPoseLogRecord &previous,
                                 const LegacyWorldPoseLogRecord &current) {
  const double dx = current.tx - previous.tx;
  const double dy = current.ty - previous.ty;
  const double dz = current.tz - previous.tz;
  return std::sqrt(dx * dx + dy * dy + dz * dz);
}

void WriteLegacyPoseTextRecord(std::ofstream &output,
                               int frameId,
                               const std::array<double, 9> &rotation,
                               double tx,
                               double ty,
                               double tz) {
  output << "Frame " << frameId << ":\n"
         << rotation[0] << ' ' << rotation[1] << ' ' << rotation[2] << '\n'
         << rotation[3] << ' ' << rotation[4] << ' ' << rotation[5] << '\n'
         << rotation[6] << ' ' << rotation[7] << ' ' << rotation[8] << '\n'
         << tx << ' ' << ty << ' ' << tz << '\n';
}

void WriteEigenPoseTextRecord(std::ofstream &output,
                              int frameId,
                              const Eigen::Matrix4f &pose) {
  output << "Frame " << frameId << ":\n";
  for (int row = 0; row < 3; ++row) {
    output << static_cast<double>(pose(row, 0)) << ' '
           << static_cast<double>(pose(row, 1)) << ' '
           << static_cast<double>(pose(row, 2)) << '\n';
  }
  output << static_cast<double>(pose(0, 3)) << ' '
         << static_cast<double>(pose(1, 3)) << ' '
         << static_cast<double>(pose(2, 3)) << '\n';
}

bool WriteLegacyWorldPoseTextDump(
    const std::vector<LegacyWorldPoseLogRecord> &records,
    const std::filesystem::path &fileName) {
  std::ofstream output(fileName, std::ios::out | std::ios::trunc);
  if (!output.is_open()) {
    LogWarn("Legacy world pose text dump failed to open file: {}",
            fileName.string());
    return false;
  }

  output << std::fixed << std::setprecision(6);
  for (const auto &record : records) {
    WriteLegacyPoseTextRecord(output, record.frameId, record.r, record.tx,
                              record.ty, record.tz);
  }
  return true;
}

bool WriteLegacyFramePoseCompatibilityCsv(
    const std::vector<LegacyWorldPoseLogRecord> &records,
    const std::filesystem::path &fileName) {
  std::ofstream csv(fileName, std::ios::out | std::ios::trunc);
  if (!csv.is_open()) {
    LogWarn("Legacy frame pose diagnostics failed to open CSV: {}",
            fileName.string());
    return false;
  }

  csv << "frameId,source,tx,ty,tz,r00,r01,r02,r10,r11,r12,r20,r21,r22\n";
  csv << std::fixed << std::setprecision(9);
  for (const auto &record : records) {
    csv << record.frameId << ',' << CsvEscape(record.source) << ','
        << record.tx << ',' << record.ty << ',' << record.tz << ','
        << record.r[0] << ',' << record.r[1] << ',' << record.r[2] << ','
        << record.r[3] << ',' << record.r[4] << ',' << record.r[5] << ','
        << record.r[6] << ',' << record.r[7] << ',' << record.r[8] << '\n';
  }
  return true;
}

bool WriteLegacyWorldPoseDiagnosticsCsv(
    const std::vector<LegacyWorldPoseLogRecord> &records,
    const std::vector<LegacyFedFrame> &fedFrames,
    const std::filesystem::path &csvFileName,
    const std::filesystem::path &summaryFileName) {
  std::ofstream csv(csvFileName, std::ios::out | std::ios::trunc);
  if (!csv.is_open()) {
    LogWarn("Legacy world pose diagnostics failed to open CSV: {}",
            csvFileName.string());
    return false;
  }

  std::unordered_map<int, std::size_t> recordByFrameId;
  int duplicatePoseRecords = 0;
  for (std::size_t i = 0; i < records.size(); ++i) {
    if (recordByFrameId.find(records[i].frameId) != recordByFrameId.end()) {
      ++duplicatePoseRecords;
    }
    recordByFrameId[records[i].frameId] = i;
  }

  csv << "frameId,sourceIndex,sourceFolder,hasWorldPose,poseSource,"
         "rtRecordIndex,logOrdinal,tx,ty,tz,"
         "r00,r01,r02,r10,r11,r12,r20,r21,r22,"
         "m00,m01,m02,m03,m10,m11,m12,m13,"
         "m20,m21,m22,m23,m30,m31,m32,m33,"
         "stepTranslationMm,cumulativeTranslationMm\n";
  csv << std::fixed << std::setprecision(9);

  int rows = 0;
  int rowsWithPose = 0;
  double cumulativeTranslation = 0.0;
  double maxStepTranslation = 0.0;
  std::optional<LegacyWorldPoseLogRecord> previousPose;
  std::vector<int> missingFrameIds;
  std::vector<int> missingSourceIndices;

  auto writeRow = [&](const LegacyFedFrame &fedFrame) {
    ++rows;
    const auto it = recordByFrameId.find(fedFrame.frameId);
    if (it == recordByFrameId.end()) {
      missingFrameIds.push_back(fedFrame.frameId);
      missingSourceIndices.push_back(fedFrame.sourceIndex);
      csv << fedFrame.frameId << ',' << fedFrame.sourceIndex << ','
          << CsvEscape(fedFrame.sourceFolder)
          << ",0,missing,-1,-1";
      for (int emptyColumn = 0; emptyColumn < 30; ++emptyColumn) {
        csv << ',';
      }
      csv << '\n';
      return;
    }

    const auto &record = records[it->second];
    double stepTranslation = 0.0;
    if (previousPose) {
      stepTranslation = LegacyPoseTranslationStep(*previousPose, record);
      cumulativeTranslation += stepTranslation;
      maxStepTranslation = std::max(maxStepTranslation, stepTranslation);
    }
    previousPose = record;
    ++rowsWithPose;

    csv << fedFrame.frameId << ',' << fedFrame.sourceIndex << ','
        << CsvEscape(fedFrame.sourceFolder) << ",1,"
        << CsvEscape(record.source) << ',' << record.rtRecordIndex << ','
        << record.logOrdinal << ',' << record.tx << ',' << record.ty << ','
        << record.tz << ',' << record.r[0] << ',' << record.r[1] << ','
        << record.r[2] << ',' << record.r[3] << ',' << record.r[4] << ','
        << record.r[5] << ',' << record.r[6] << ',' << record.r[7] << ','
        << record.r[8] << ',' << record.r[0] << ',' << record.r[1] << ','
        << record.r[2] << ',' << record.tx << ',' << record.r[3] << ','
        << record.r[4] << ',' << record.r[5] << ',' << record.ty << ','
        << record.r[6] << ',' << record.r[7] << ',' << record.r[8] << ','
        << record.tz << ",0,0,0,1," << stepTranslation << ','
        << cumulativeTranslation << '\n';
  };

  if (!fedFrames.empty()) {
    for (const auto &fedFrame : fedFrames) {
      writeRow(fedFrame);
    }
  } else {
    for (const auto &record : records) {
      LegacyFedFrame fedFrame;
      fedFrame.frameId = record.frameId;
      fedFrame.sourceIndex = -1;
      fedFrame.sourceFolder = "";
      writeRow(fedFrame);
    }
  }

  nlohmann::json summary;
  summary["fedFrames"] = fedFrames.empty() ? rows : static_cast<int>(fedFrames.size());
  summary["loggedPoseRecords"] = static_cast<int>(records.size());
  summary["rows"] = rows;
  summary["rowsWithWorldPose"] = rowsWithPose;
  summary["missingWorldPoseRows"] = rows - rowsWithPose;
  summary["duplicatePoseRecords"] = duplicatePoseRecords;
  summary["cumulativeTranslationMm"] = cumulativeTranslation;
  summary["maxStepTranslationMm"] = maxStepTranslation;
  summary["missingFrameIds"] = missingFrameIds;
  summary["missingSourceIndices"] = missingSourceIndices;

  std::ofstream summaryFile(summaryFileName, std::ios::out | std::ios::trunc);
  if (summaryFile.is_open()) {
    summaryFile << std::setw(2) << summary << '\n';
  } else {
    LogWarn("Legacy world pose summary failed to open JSON: {}",
            summaryFileName.string());
  }

  LogInfo("LEGACY_WORLD_POSE_DIAGNOSTICS_CSV file={} rows={} fedFrames={} poses={} missing={} cumulativeTranslationMm={:.3f} maxStepTranslationMm={:.3f}",
          csvFileName.filename().string(), rows,
          fedFrames.empty() ? rows : static_cast<int>(fedFrames.size()),
          rowsWithPose, rows - rowsWithPose, cumulativeTranslation,
          maxStepTranslation);
  if (!missingFrameIds.empty()) {
    LogInfo("LEGACY_WORLD_POSE_MISSING frameIds={} sourceIndices={}",
            FormatFrameIdsCompact(missingFrameIds),
            FormatFrameIdsCompact(missingSourceIndices));
  }
  LogInfo("LEGACY_WORLD_POSE_SUMMARY_JSON file={}",
          summaryFileName.filename().string());
  return true;
}

bool ExportLegacyWorldPoseDiagnosticsFromLog(
    const std::filesystem::path &logFilePath,
    const std::vector<LegacyFedFrame> &fedFrames) {
  const auto records = ReadLegacyWorldPoseRecords(logFilePath);
  if (records.empty()) {
    LogWarn("Legacy world pose diagnostics found no LEGACY_FRAME_POSE records in {}",
            logFilePath.string());
    return false;
  }

  const auto compatibilityCsv =
      std::filesystem::current_path() / kLegacyFramePoseDiagnosticsCsv;
  const auto worldPoseCsv =
      std::filesystem::current_path() / kLegacyWorldPoseDiagnosticsCsv;
  const auto worldPoseText =
      std::filesystem::current_path() / kLegacyWorldPoseTextDump;
  const auto summaryJson =
      std::filesystem::current_path() / kLegacyWorldPoseSummaryJson;
  WriteLegacyFramePoseCompatibilityCsv(records, compatibilityCsv);
  if (WriteLegacyWorldPoseTextDump(records, worldPoseText)) {
    LogInfo("LEGACY_WORLD_POSE_TEXT_DUMP file={} rows={}",
            worldPoseText.filename().string(), records.size());
  }
  return WriteLegacyWorldPoseDiagnosticsCsv(records, fedFrames, worldPoseCsv,
                                            summaryJson);
}

bool WriteTrackingV3WorldPoseDiagnosticsCsv(
    const std::vector<TrackingV3SmokeFrameInfo> &frames,
    const std::vector<aidite::slam::tracking_v3::TrackingFrameRecord>
        &committedRecords,
    const std::filesystem::path &csvFileName,
    const std::filesystem::path &textFileName) {
  std::ofstream csv(csvFileName, std::ios::out | std::ios::trunc);
  if (!csv.is_open()) {
    LogWarn("TrackingV3 world pose diagnostics failed to open CSV: {}",
            csvFileName.string());
    return false;
  }

  std::ofstream text(textFileName, std::ios::out | std::ios::trunc);
  if (!text.is_open()) {
    LogWarn("TrackingV3 world pose text dump failed to open file: {}",
            textFileName.string());
  }

  std::unordered_map<int, const aidite::slam::tracking_v3::TrackingFrameRecord *>
      committedRecordByFrameId;
  committedRecordByFrameId.reserve(committedRecords.size());
  std::unordered_map<int, int> committedOrdinalByFrameId;
  committedOrdinalByFrameId.reserve(committedRecords.size());
  for (std::size_t i = 0; i < committedRecords.size(); ++i) {
    committedRecordByFrameId[committedRecords[i].frameId] =
        &committedRecords[i];
    committedOrdinalByFrameId[committedRecords[i].frameId] =
        static_cast<int>(i) + 1;
  }

  csv << "frameId,sourceIndex,sourceFolder,hasWorldPose,poseSource,"
         "rtRecordIndex,logOrdinal,tx,ty,tz,"
         "r00,r01,r02,r10,r11,r12,r20,r21,r22,"
         "m00,m01,m02,m03,m10,m11,m12,m13,"
         "m20,m21,m22,m23,m30,m31,m32,m33,"
         "stepTranslationMm,cumulativeTranslationMm\n";
  csv << std::fixed << std::setprecision(9);
  if (text.is_open()) {
    text << std::fixed << std::setprecision(6);
  }

  int rows = 0;
  int rowsWithPose = 0;
  double cumulativeTranslation = 0.0;
  double maxStepTranslation = 0.0;
  Eigen::Vector3f previousTranslation = Eigen::Vector3f::Zero();
  bool hasPreviousPose = false;
  std::vector<int> missingFrameIds;
  std::vector<int> missingSourceIndices;

  for (const auto &frame : frames) {
    ++rows;
    const auto committedIt = committedRecordByFrameId.find(frame.frameId);
    const bool hasPose =
        committedIt != committedRecordByFrameId.end() &&
        committedIt->second->poseValid;

    if (!hasPose) {
      missingFrameIds.push_back(frame.frameId);
      missingSourceIndices.push_back(frame.sourceIndex);
      csv << frame.frameId << ',' << frame.sourceIndex << ','
          << CsvEscape(frame.sourceFolder) << ",0,missing,-1,-1";
      for (int emptyColumn = 0; emptyColumn < 30; ++emptyColumn) {
        csv << ',';
      }
      csv << '\n';
      continue;
    }

    const auto &committedRecord = *committedIt->second;
    const Eigen::Matrix4f &pose = committedRecord.pose;
    const Eigen::Vector3f t = PoseTranslation(pose);
    double stepTranslation = 0.0;
    if (hasPreviousPose) {
      stepTranslation = static_cast<double>((t - previousTranslation).norm());
      cumulativeTranslation += stepTranslation;
      maxStepTranslation = std::max(maxStepTranslation, stepTranslation);
    }
    previousTranslation = t;
    hasPreviousPose = true;

    const int rtRecordIndex = rowsWithPose;
    ++rowsWithPose;

    csv << frame.frameId << ',' << frame.sourceIndex << ','
        << CsvEscape(frame.sourceFolder) << ",1,v3-committed,"
        << rtRecordIndex << ','
        << committedOrdinalByFrameId[frame.frameId] << ','
        << static_cast<double>(t.x()) << ',' << static_cast<double>(t.y())
        << ',' << static_cast<double>(t.z()) << ',';

    for (int row = 0; row < 3; ++row) {
      for (int col = 0; col < 3; ++col) {
        csv << static_cast<double>(pose(row, col)) << ',';
      }
    }
    csv << static_cast<double>(pose(0, 0)) << ','
        << static_cast<double>(pose(0, 1)) << ','
        << static_cast<double>(pose(0, 2)) << ','
        << static_cast<double>(pose(0, 3)) << ','
        << static_cast<double>(pose(1, 0)) << ','
        << static_cast<double>(pose(1, 1)) << ','
        << static_cast<double>(pose(1, 2)) << ','
        << static_cast<double>(pose(1, 3)) << ','
        << static_cast<double>(pose(2, 0)) << ','
        << static_cast<double>(pose(2, 1)) << ','
        << static_cast<double>(pose(2, 2)) << ','
        << static_cast<double>(pose(2, 3))
        << ",0,0,0,1," << stepTranslation << ','
        << cumulativeTranslation << '\n';

    if (text.is_open()) {
      WriteEigenPoseTextRecord(text, frame.frameId, pose);
    }
  }

  LogInfo("TRACKING_V3_WORLD_POSE_DIAGNOSTICS_CSV file={} rows={} fedFrames={} poses={} missing={} cumulativeTranslationMm={:.3f} maxStepTranslationMm={:.3f}",
          csvFileName.filename().string(), rows, static_cast<int>(frames.size()),
          rowsWithPose, rows - rowsWithPose, cumulativeTranslation,
          maxStepTranslation);
  if (!missingFrameIds.empty()) {
    LogInfo("TRACKING_V3_WORLD_POSE_MISSING frameIds={} sourceIndices={}",
            FormatFrameIdsCompact(missingFrameIds),
            FormatFrameIdsCompact(missingSourceIndices));
  }
  if (text.is_open()) {
    LogInfo("TRACKING_V3_WORLD_POSE_TEXT_DUMP file={} rows={}",
            textFileName.filename().string(), rowsWithPose);
  }
  return true;
}

bool WriteTrackingV3PoseDiagnosticsCsv(
    const std::vector<aidite::slam::tracking_v3::
                          PriorPoseFineAlignerFrameDiagnostic> &diagnostics,
    const std::vector<aidite::slam::tracking_v3::TrackingFrameSummary>
        &frameSummaries,
    const std::vector<TrackingV3SmokeFrameInfo> &frameInfos,
    const std::filesystem::path &fileName) {
  std::ofstream csv(fileName, std::ios::out | std::ios::trunc);
  if (!csv.is_open()) {
    LogWarn("TrackingV3 pose diagnostics failed to open CSV: {}",
            fileName.string());
    return false;
  }

  csv << "frameId,sourceIndex,sourceFolder,status,priorSource,"
         "attemptKind,attemptKindName,parentAttemptKind,"
         "alternatePriorHypothesis,"
         "initialValid,refinedValid,"
         "frameSummaryEvent,frameSummaryStatus,frameSummaryAccepted,"
         "frameSummaryPriorSource,frameSummaryReferenceSource,"
         "frameSummaryDecisionReason,"
         "frameSummaryPreRelocDecisionType,"
         "frameSummaryPreRelocDecisionReason,"
         "frameSummaryFrameQualityStatus,"
         "frameSummaryFrameQualityReason,"
         "frameSummaryFrameValidPoints,"
         "frameSummaryFrameTotalPoints,"
         "frameSummaryFrameValidRatio,"
         "frameSummaryLastAcceptedPoseValid,"
         "frameSummaryLastAcceptedFrameId,"
         "frameSummaryAcceptedFrameOrdinalBeforeFrame,"
         "frameSummaryLastAcceptedPriorSource,"
         "frameSummaryLastAcceptedReferenceSource,"
         "frameSummaryStatePromotionSuppressed,"
         "frameSummaryFinalAttemptKind,frameSummaryFinalAttemptKindName,"
         "frameSummaryPrimaryCoarseArbiterBypassed,"
         "frameSummaryPrimaryCoarseArbiterComparablePriorSource,"
         "frameSummaryPrimaryCoarseArbiterPriorStepMm,"
         "frameSummaryPrimaryCoarseArbiterPriorStepRad,"
         "frameSummaryPrimaryCoarseArbiterReferenceCoverage,"
         "frameSummaryPrimaryCoarseArbiterReferenceLowObservable,"
         "frameSummaryNativePrimaryInitializerBypassed,"
         "frameSummaryNativePrimaryInitializerRejectedLargeUpdate,"
         "frameSummaryPrimaryAttemptDecisionType,"
         "frameSummaryPrimaryAttemptDecisionReason,"
         "frameSummaryTsdfRetryAttempted,"
         "frameSummaryTsdfRetryAccepted,"
         "frameSummaryTsdfRetryDecisionType,"
         "frameSummaryTsdfRetryDecisionReason,"
         "frameSummaryParticlePriorRetryAttempted,"
         "frameSummaryParticlePriorRetryStatus,"
         "frameSummaryParticlePriorRetryLegacyCode,"
         "frameSummaryParticlePriorRetryFailureReason,"
         "frameSummaryParticlePriorRetryPriorAvailable,"
         "frameSummaryParticlePriorRetryReferenceAvailable,"
         "frameSummaryParticlePriorRetryAccepted,"
         "frameSummaryParticlePriorRetryPriorSource,"
         "frameSummaryParticlePriorRetryReferenceSource,"
         "frameSummaryParticlePriorRetryDecisionType,"
         "frameSummaryParticlePriorRetryDecisionReason,"
         "frameSummaryParticlePriorRetryResidual,"
         "frameSummaryParticlePriorRetryOverlap,"
         "frameSummaryParticlePriorRetryCorr,"
         "frameSummaryCoarseAttempted,"
         "frameSummaryCoarseUsed,"
         "frameSummaryCoarseSource,"
         "frameSummaryCoarseResidual,"
         "frameSummaryCoarseCorr,"
         "frameSummaryCoarseReferenceSource,"
         "frameSummaryCoarseReferenceFrameId,"
         "frameSummaryCoarseInitialToRefinedMm,"
         "frameSummaryCoarseInitialToRefinedRad,"
         "frameSummaryReferenceValidCount,"
         "frameSummaryReferenceSourceValidCount,"
         "frameSummaryReferenceOverlap,"
         "frameSummaryReferenceSupportsLargeUpdateRecovery,"
         "frameSummarySelectedFromGuideFrame,"
         "frameSummaryReferenceRequestedSource,"
         "frameSummaryReferenceSelectionKind,"
         "frameSummaryReferenceAdoptionDisabled,"
         "frameSummaryReferenceRiskRejected,"
         "frameSummaryReferenceQualityRejected,"
         "frameSummaryReferenceContributingFrames,"
         "frameSummaryReferenceGroundedFrames,"
         "frameSummaryReferenceProvisionalFrames,"
         "frameSummaryReferencePointCount,"
          "initialTx,initialTy,initialTz,refinedTx,refinedTy,refinedTz,"
         "initialR00,initialR01,initialR02,initialR10,initialR11,initialR12,"
         "initialR20,initialR21,initialR22,"
         "refinedR00,refinedR01,refinedR02,refinedR10,refinedR11,refinedR12,"
         "refinedR20,refinedR21,refinedR22,"
         "initialStepMm,refinedStepMm,initToRefinedMm,initToRefinedRad,"
         "residual,overlap,correspondenceCount,iterationCount,confidence,"
         "initialFromCoarse,initialCoarseSource,"
         "initialCoarseReferenceSource,initialCoarseReferenceFrameId,"
         "initialCoarseResidual,initialCoarseCorr,"
         "pointToPlaneUsed,pointToPointFallbackUsed,"
         "orderedReferenceIcpAttempted,orderedReferenceIcpUsed,"
         "orderedReferenceIcpFailed,orderedReferenceIcpCandidateValid,"
         "orderedReferenceIcpCandidateResidual,"
         "orderedReferenceIcpCandidateOverlap,"
         "orderedReferenceIcpCandidateCorr,"
         "orderedReferenceIcpFixedValid,orderedReferenceIcpMovingValid,"
         "orderedReferenceIcpInitialStepMm,"
         "orderedReferenceIcpInitialStepRad,"
         "orderedReferenceIcpUpdateMm,orderedReferenceIcpUpdateRad,"
         "orderedReferenceIcpFailureCode,"
         "legacyProjectiveAttempted,legacyProjectiveUsed,"
         "legacyProjectiveFallbackUsed,legacyProjectiveFailed,"
         "legacyProjectiveCandidateValid,legacyProjectiveCandidateResidual,"
         "legacyProjectiveCandidateOverlap,legacyProjectiveCandidateCorr,"
         "legacyProjectiveCandidateStepFromLastAcceptedMm,"
         "legacyProjectiveCandidateStepFromLastAcceptedRad,"
         "legacyProjectiveFailureCode,"
         "legacyIcpAttempted,legacyIcpUsed,legacyIcpFailed,"
         "legacyIcpCandidateValid,legacyIcpCandidateResidual,"
         "legacyIcpCandidateOverlap,legacyIcpCandidateCorr,"
         "legacyIcpFixedValid,legacyIcpMovingValid,"
         "legacyIcpInitialStepMm,legacyIcpInitialStepRad,"
         "legacyIcpRetVal,legacyIcpStable,legacyIcpUpdateMm,"
         "legacyIcpUpdateRad,"
         "legacyParticleReferenceAttempted,legacyParticleReferenceUsed,"
         "legacyParticleReferenceFailed,legacyParticleReferenceResidual,"
         "legacyParticleReferenceUpdateMm,legacyParticleReferenceUpdateRad,"
         "pclGicpAttempted,"
         "pclGicpUsed,pclGicpRecoveryUsed,pclGicpFallbackUsed,"
         "pclGicpFailed,pclGicpDecision,"
         "frameSummaryLegacyIcpRelocEligible,"
         "frameSummaryLegacyIcpFailureCount,"
         "frameSummaryLegacyIcpRelocTriggered,"
         "frameSummaryRelocAttempted,"
         "frameSummaryRelocAccepted,"
         "frameSummaryRelocFailureStage,"
         "frameSummaryRelocCandidateCount,"
         "frameSummaryRelocSelectedDeltaMm,"
         "frameSummaryRelocMapMeshVertices,"
         "frameSummaryRelocMapMeshFaces,"
         "frameSummaryRelocFrameMeshVertices,"
         "frameSummaryRelocFrameMeshFaces,"
         "frameSummaryRelocReferenceValidCount,"
         "frameSummaryRelocReferenceOverlap,"
         "frameSummaryRelocCoarseResidual,"
         "frameSummaryRelocCoarseCorr,"
         "frameSummaryRelocCoarsePoseValid,"
         "frameSummaryRelocFineResidual,"
         "frameSummaryRelocFineOverlap,"
         "frameSummaryRelocFineCorr,"
         "frameSummaryRelocFineCandidateValid,"
         "frameSummaryRelocFineRetVal,"
         "largeUpdateRecoveryUsed,"
         "internalIcpValid,internalIcpResidual,internalIcpOverlap,"
         "internalIcpCorr,internalIcpUpdateMm,internalIcpUpdateRad,"
         "pclGicpCandidateValid,pclGicpCandidateResidual,"
         "pclGicpCandidateOverlap,pclGicpCandidateCorr,"
         "pclGicpCandidateUpdateMm,pclGicpCandidateUpdateRad,"
         "pclGicpResidualRatio,pclGicpExtraUpdateMm,"
         "pclGicpExtraUpdateRad,pclGicpRecoveryStepFromLastAcceptedMm,"
         "pclGicpRecoveryStepFromLastAcceptedRad,"
         "competingCandidateStepFromLastAcceptedMm,"
         "competingCandidateStepFromLastAcceptedRad\n";
  csv << std::fixed << std::setprecision(6);

  std::unordered_map<int, aidite::slam::tracking_v3::TrackingFrameSummary>
      summaryByFrameId;
  summaryByFrameId.reserve(frameSummaries.size());
  for (const auto &summary : frameSummaries) {
    summaryByFrameId.emplace(summary.frameId, summary);
  }
  std::unordered_map<int, TrackingV3SmokeFrameInfo> frameInfoByFrameId;
  frameInfoByFrameId.reserve(frameInfos.size());
  for (const auto &frameInfo : frameInfos) {
    frameInfoByFrameId.emplace(frameInfo.frameId, frameInfo);
  }

  bool hasPreviousInitial = false;
  bool hasPreviousRefined = false;
  Eigen::Vector3f previousInitial = Eigen::Vector3f::Zero();
  Eigen::Vector3f previousRefined = Eigen::Vector3f::Zero();

  const auto writeRotation = [&csv](const Eigen::Matrix4f &pose) {
    for (int row = 0; row < 3; ++row) {
      for (int col = 0; col < 3; ++col) {
        csv << pose(row, col) << ',';
      }
    }
  };

  for (const auto &diagnostic : diagnostics) {
    const Eigen::Vector3f initialT = PoseTranslation(diagnostic.initialPose);
    const Eigen::Vector3f refinedT = PoseTranslation(diagnostic.refinedPose);
    const auto summaryIt = summaryByFrameId.find(diagnostic.frameId);
    const aidite::slam::tracking_v3::TrackingFrameSummary* frameSummary =
        summaryIt != summaryByFrameId.end() ? &summaryIt->second : nullptr;
    const auto frameInfoIt = frameInfoByFrameId.find(diagnostic.frameId);
    const TrackingV3SmokeFrameInfo* frameInfo =
        frameInfoIt != frameInfoByFrameId.end() ? &frameInfoIt->second : nullptr;
    double initialStep = 0.0;
    double refinedStep = 0.0;
    if (diagnostic.initialPoseValid && hasPreviousInitial) {
      initialStep = static_cast<double>((initialT - previousInitial).norm());
    }
    if (diagnostic.refinedPoseValid && hasPreviousRefined) {
      refinedStep = static_cast<double>((refinedT - previousRefined).norm());
    }

    const int finalAttemptKind = frameSummary ? frameSummary->finalAttemptKind : 0;
    csv << diagnostic.frameId << ','
        << (frameInfo ? frameInfo->sourceIndex : -1) << ','
        << CsvEscape(frameInfo ? frameInfo->sourceFolder : std::string{}) << ','
        << static_cast<int>(diagnostic.status) << ','
        << static_cast<int>(diagnostic.priorSource) << ','
        << diagnostic.attemptKind << ','
        << TrackingV3AttemptKindName(diagnostic.attemptKind) << ','
        << diagnostic.parentAttemptKind << ','
        << (diagnostic.alternatePriorHypothesis ? 1 : 0) << ','
        << (diagnostic.initialPoseValid ? 1 : 0) << ','
        << (diagnostic.refinedPoseValid ? 1 : 0) << ','
        << static_cast<int>(frameSummary ? frameSummary->event
                                         : aidite::slam::tracking_v3::TrackingMetricsEvent::FrameRejected)
        << ','
        << static_cast<int>(frameSummary ? frameSummary->status
                                         : aidite::slam::tracking_v3::TrackingStatusCode::NotImplemented)
        << ','
        << ((frameSummary != nullptr &&
             frameSummary->event == aidite::slam::tracking_v3::TrackingMetricsEvent::FrameAccepted)
                ? 1
                : 0)
        << ','
        << static_cast<int>(frameSummary ? frameSummary->priorSource
                                         : aidite::slam::tracking_v3::MotionPriorSource::None)
        << ','
        << static_cast<int>(frameSummary ? frameSummary->referenceSource
                                         : aidite::slam::tracking_v3::ReferenceSource::None)
        << ','
        << static_cast<int>(frameSummary ? frameSummary->decisionReason
                                         : aidite::slam::tracking_v3::TrackingRiskReason::None)
        << ','
        << static_cast<int>(frameSummary ? frameSummary->preRelocDecisionType
                                         : aidite::slam::tracking_v3::TrackingDecisionType::Dropped)
        << ','
        << static_cast<int>(frameSummary ? frameSummary->preRelocDecisionReason
                                         : aidite::slam::tracking_v3::TrackingRiskReason::None)
        << ','
        << static_cast<int>(frameSummary ? frameSummary->frameQualityStatus
                                         : aidite::slam::tracking_v3::TrackingStatusCode::NotImplemented)
        << ','
        << static_cast<int>(frameSummary ? frameSummary->frameQualityReason
                                         : aidite::slam::tracking_v3::FrameQualityReason::NotEvaluated)
        << ','
        << (frameSummary ? frameSummary->frameValidPointCount : 0U)
        << ','
        << (frameSummary ? frameSummary->frameTotalPointCount : 0U)
        << ','
        << (frameSummary ? frameSummary->frameValidRatio : 0.0)
        << ','
        << ((frameSummary != nullptr && frameSummary->lastAcceptedPoseValid) ? 1 : 0)
        << ','
        << (frameSummary ? frameSummary->lastAcceptedFrameId : -1)
        << ','
        << (frameSummary ? frameSummary->acceptedFrameOrdinalBeforeFrame : 0)
        << ','
        << static_cast<int>(frameSummary ? frameSummary->lastAcceptedPriorSource
                                          : aidite::slam::tracking_v3::MotionPriorSource::None)
        << ','
        << static_cast<int>(frameSummary ? frameSummary->lastAcceptedReferenceSource
                                          : aidite::slam::tracking_v3::ReferenceSource::None)
        << ','
        << ((frameSummary != nullptr && frameSummary->statePromotionSuppressed) ? 1 : 0)
        << ','
        << finalAttemptKind
        << ','
        << TrackingV3AttemptKindName(finalAttemptKind)
        << ','
        << ((frameSummary != nullptr &&
             frameSummary->primaryCoarseArbiterBypassed)
                ? 1
                : 0)
        << ','
        << static_cast<int>(
               frameSummary
                   ? frameSummary->primaryCoarseArbiterComparablePriorSource
                   : aidite::slam::tracking_v3::MotionPriorSource::None)
        << ','
        << (frameSummary ? frameSummary->primaryCoarseArbiterPriorStepMm
                         : 0.0)
        << ','
        << (frameSummary ? frameSummary->primaryCoarseArbiterPriorStepRad
                         : 0.0)
        << ','
        << (frameSummary
                ? frameSummary->primaryCoarseArbiterReferenceCoverage
                : 0.0)
        << ','
        << ((frameSummary != nullptr &&
             frameSummary->primaryCoarseArbiterReferenceLowObservable)
                ? 1
                : 0)
        << ','
        << ((frameSummary != nullptr &&
             frameSummary->nativePrimaryInitializerBypassed)
                ? 1
                : 0)
        << ','
        << ((frameSummary != nullptr &&
             frameSummary->nativePrimaryInitializerRejectedLargeUpdate)
                ? 1
                : 0)
        << ','
        << static_cast<int>(frameSummary ? frameSummary->primaryAttemptDecisionType
                                         : aidite::slam::tracking_v3::TrackingDecisionType::Dropped)
        << ','
        << static_cast<int>(frameSummary ? frameSummary->primaryAttemptDecisionReason
                                         : aidite::slam::tracking_v3::TrackingRiskReason::None)
        << ','
        << ((frameSummary != nullptr && frameSummary->tsdfRetryAttempted) ? 1 : 0)
        << ','
        << ((frameSummary != nullptr && frameSummary->tsdfRetryAccepted) ? 1 : 0)
        << ','
        << static_cast<int>(frameSummary ? frameSummary->tsdfRetryDecisionType
                                         : aidite::slam::tracking_v3::TrackingDecisionType::Dropped)
        << ','
        << static_cast<int>(frameSummary ? frameSummary->tsdfRetryDecisionReason
                                         : aidite::slam::tracking_v3::TrackingRiskReason::None)
        << ','
        << ((frameSummary != nullptr && frameSummary->particlePriorRetryAttempted) ? 1 : 0)
        << ','
        << static_cast<int>(frameSummary ? frameSummary->particlePriorRetryStatus
                                         : aidite::slam::tracking_v3::TrackingStatusCode::NotImplemented)
        << ','
        << (frameSummary ? frameSummary->particlePriorRetryLegacyCode : 0)
        << ','
        << CsvEscape(frameSummary ? frameSummary->particlePriorRetryFailureReason
                                  : std::string{})
        << ','
        << ((frameSummary != nullptr && frameSummary->particlePriorRetryPriorAvailable) ? 1 : 0)
        << ','
        << ((frameSummary != nullptr && frameSummary->particlePriorRetryReferenceAvailable) ? 1 : 0)
        << ','
        << ((frameSummary != nullptr && frameSummary->particlePriorRetryAccepted) ? 1 : 0)
        << ','
        << static_cast<int>(frameSummary ? frameSummary->particlePriorRetryPriorSource
                                         : aidite::slam::tracking_v3::MotionPriorSource::None)
        << ','
        << static_cast<int>(frameSummary ? frameSummary->particlePriorRetryReferenceSource
                                         : aidite::slam::tracking_v3::ReferenceSource::None)
        << ','
        << static_cast<int>(frameSummary ? frameSummary->particlePriorRetryDecisionType
                                         : aidite::slam::tracking_v3::TrackingDecisionType::Dropped)
        << ','
        << static_cast<int>(frameSummary ? frameSummary->particlePriorRetryDecisionReason
                                         : aidite::slam::tracking_v3::TrackingRiskReason::None)
        << ','
        << (frameSummary ? frameSummary->particlePriorRetryResidual : 0.0)
        << ','
        << (frameSummary ? frameSummary->particlePriorRetryOverlap : 0.0)
        << ','
        << (frameSummary ? frameSummary->particlePriorRetryCorrespondenceCount : 0)
        << ','
        << ((frameSummary != nullptr && frameSummary->coarseAttempted) ? 1 : 0)
        << ','
        << ((frameSummary != nullptr && frameSummary->coarseUsed) ? 1 : 0)
        << ','
        << static_cast<int>(frameSummary ? frameSummary->coarseSource
                                         : aidite::slam::tracking_v3::CoarseAlignmentSource::None)
        << ','
        << (frameSummary ? frameSummary->coarseResidual : 0.0)
        << ','
        << (frameSummary ? frameSummary->coarseCorrespondenceCount : 0)
        << ','
        << static_cast<int>(frameSummary ? frameSummary->coarseReferenceSource
                                         : aidite::slam::tracking_v3::ReferenceSource::None)
        << ','
        << (frameSummary ? frameSummary->coarseReferenceFrameId : -1)
        << ','
        << (frameSummary ? frameSummary->coarseInitialToRefinedMm : 0.0)
        << ','
        << (frameSummary ? frameSummary->coarseInitialToRefinedRad : 0.0)
        << ','
        << (frameSummary ? frameSummary->referenceValidCount : 0)
        << ','
        << (frameSummary ? frameSummary->referenceSourceValidCount : 0)
        << ','
        << (frameSummary ? frameSummary->referenceOverlap : 0.0)
        << ','
        << ((frameSummary != nullptr &&
             frameSummary->referenceSupportsLargeUpdateRecovery)
                ? 1
                : 0)
        << ','
        << ((frameSummary != nullptr && frameSummary->selectedFromGuideFrame)
                ? 1
                : 0)
        << ','
        << static_cast<int>(frameSummary ? frameSummary->referenceRequestedSource
                                         : aidite::slam::tracking_v3::ReferenceSource::None)
        << ','
        << static_cast<int>(frameSummary ? frameSummary->referenceSelectionKind
                                         : aidite::slam::tracking_v3::ReferenceSelectionKind::Unknown)
        << ','
        << ((frameSummary != nullptr &&
             frameSummary->referenceProvenanceAdoptionDisabled)
                ? 1
                : 0)
        << ','
        << ((frameSummary != nullptr &&
             frameSummary->referenceProvenanceRiskRejected)
                ? 1
                : 0)
        << ','
        << ((frameSummary != nullptr &&
             frameSummary->referenceProvenanceQualityRejected)
                ? 1
                : 0)
        << ','
        << (frameSummary ? frameSummary->referenceProvenanceContributingFrames
                         : 0)
        << ','
        << (frameSummary ? frameSummary->referenceProvenanceGroundedFrames : 0)
        << ','
        << (frameSummary ? frameSummary->referenceProvenanceProvisionalFrames
                         : 0)
        << ','
        << (frameSummary ? frameSummary->referenceProvenancePointCount : 0U)
        << ','
        << initialT.x() << ',' << initialT.y() << ',' << initialT.z() << ','
        << refinedT.x() << ',' << refinedT.y() << ',' << refinedT.z() << ',';
    writeRotation(diagnostic.initialPose);
    writeRotation(diagnostic.refinedPose);
    csv << initialStep << ',' << refinedStep << ','
        << diagnostic.poseUpdateTranslationMm << ','
        << diagnostic.poseUpdateRotationRad << ','
        << diagnostic.residual << ',' << diagnostic.overlap << ','
        << diagnostic.correspondenceCount << ','
        << diagnostic.iterationCount << ',' << diagnostic.confidence << ','
        << (diagnostic.initialFromCoarseAlignment ? 1 : 0) << ','
        << static_cast<int>(diagnostic.initialCoarseSource) << ','
        << static_cast<int>(diagnostic.initialCoarseReferenceSource) << ','
        << diagnostic.initialCoarseReferenceFrameId << ','
        << diagnostic.initialCoarseResidual << ','
        << diagnostic.initialCoarseCorrespondenceCount << ','
        << (diagnostic.pointToPlaneUsed ? 1 : 0) << ','
        << (diagnostic.pointToPointFallbackUsed ? 1 : 0) << ','
        << (diagnostic.orderedReferenceIcpAttempted ? 1 : 0) << ','
        << (diagnostic.orderedReferenceIcpUsed ? 1 : 0) << ','
        << (diagnostic.orderedReferenceIcpFailed ? 1 : 0) << ','
        << (diagnostic.orderedReferenceIcpCandidateValid ? 1 : 0) << ','
        << diagnostic.orderedReferenceIcpCandidateResidual << ','
        << diagnostic.orderedReferenceIcpCandidateOverlap << ','
        << diagnostic.orderedReferenceIcpCandidateCorrespondenceCount << ','
        << diagnostic.orderedReferenceIcpFixedValidCount << ','
        << diagnostic.orderedReferenceIcpMovingValidCount << ','
        << diagnostic.orderedReferenceIcpInitialStepTranslationMm << ','
        << diagnostic.orderedReferenceIcpInitialStepRotationRad << ','
        << diagnostic.orderedReferenceIcpPoseUpdateTranslationMm << ','
        << diagnostic.orderedReferenceIcpPoseUpdateRotationRad << ','
        << diagnostic.orderedReferenceIcpFailureCode << ','
        << (diagnostic.legacyProjectiveAttempted ? 1 : 0) << ','
        << (diagnostic.legacyProjectiveUsed ? 1 : 0) << ','
        << (diagnostic.legacyProjectiveFallbackUsed ? 1 : 0) << ','
        << (diagnostic.legacyProjectiveFailed ? 1 : 0) << ','
        << (diagnostic.legacyProjectiveCandidateValid ? 1 : 0) << ','
        << diagnostic.legacyProjectiveCandidateResidual << ','
        << diagnostic.legacyProjectiveCandidateOverlap << ','
        << diagnostic.legacyProjectiveCandidateCorrespondenceCount << ','
        << diagnostic.legacyProjectiveCandidateStepFromLastAcceptedTranslationMm
        << ','
        << diagnostic.legacyProjectiveCandidateStepFromLastAcceptedRotationRad
        << ','
        << diagnostic.legacyProjectiveFailureCode << ','
        << (diagnostic.legacyIcpAttempted ? 1 : 0) << ','
        << (diagnostic.legacyIcpUsed ? 1 : 0) << ','
        << (diagnostic.legacyIcpFailed ? 1 : 0) << ','
        << (diagnostic.legacyIcpCandidateValid ? 1 : 0) << ','
        << diagnostic.legacyIcpCandidateResidual << ','
        << diagnostic.legacyIcpCandidateOverlap << ','
        << diagnostic.legacyIcpCandidateCorrespondenceCount << ','
        << diagnostic.legacyIcpFixedValidCount << ','
        << diagnostic.legacyIcpMovingValidCount << ','
        << diagnostic.legacyIcpInitialStepTranslationMm << ','
        << diagnostic.legacyIcpInitialStepRotationRad << ','
        << diagnostic.legacyIcpRetVal << ','
        << (diagnostic.legacyIcpStable ? 1 : 0) << ','
        << diagnostic.legacyIcpPoseUpdateTranslationMm << ','
        << diagnostic.legacyIcpPoseUpdateRotationRad << ','
        << (diagnostic.legacyParticleReferenceAttempted ? 1 : 0) << ','
        << (diagnostic.legacyParticleReferenceUsed ? 1 : 0) << ','
        << (diagnostic.legacyParticleReferenceFailed ? 1 : 0) << ','
        << diagnostic.legacyParticleReferenceResidual << ','
        << diagnostic.legacyParticleReferencePoseUpdateTranslationMm << ','
        << diagnostic.legacyParticleReferencePoseUpdateRotationRad << ','
        << (diagnostic.pclGicpAttempted ? 1 : 0) << ','
        << (diagnostic.pclGicpUsed ? 1 : 0) << ','
        << (diagnostic.pclGicpRecoveryUsed ? 1 : 0) << ','
        << (diagnostic.pclGicpFallbackUsed ? 1 : 0) << ','
        << (diagnostic.pclGicpFailed ? 1 : 0) << ','
        << static_cast<int>(diagnostic.pclGicpDecision) << ','
        << ((frameSummary != nullptr && frameSummary->legacyIcpRelocEligible) ? 1 : 0)
        << ','
        << (frameSummary ? frameSummary->legacyIcpFailureCount : 0)
        << ','
        << ((frameSummary != nullptr && frameSummary->legacyIcpRelocTriggered) ? 1 : 0)
        << ','
        << ((frameSummary != nullptr && frameSummary->relocAttempted) ? 1 : 0)
        << ','
        << ((frameSummary != nullptr && frameSummary->relocAccepted) ? 1 : 0)
        << ','
        << static_cast<int>(frameSummary ? frameSummary->relocFailureStage
                                         : aidite::slam::tracking_v3::ReLOCFailureStage::None)
        << ','
        << (frameSummary ? frameSummary->relocCandidateCount : 0)
        << ','
        << (frameSummary ? frameSummary->relocSelectedDelta : 0.0)
        << ','
        << (frameSummary ? frameSummary->relocMapMeshVertexCount : 0)
        << ','
        << (frameSummary ? frameSummary->relocMapMeshFaceCount : 0)
        << ','
        << (frameSummary ? frameSummary->relocFrameMeshVertexCount : 0)
        << ','
        << (frameSummary ? frameSummary->relocFrameMeshFaceCount : 0)
        << ','
        << (frameSummary ? frameSummary->relocReferenceValidCount : 0)
        << ','
        << (frameSummary ? frameSummary->relocReferenceOverlap : 0.0)
        << ','
        << (frameSummary ? frameSummary->relocCoarseResidual : 0.0)
        << ','
        << (frameSummary ? frameSummary->relocCoarseCorrespondenceCount : 0)
        << ','
        << ((frameSummary != nullptr && frameSummary->relocCoarsePoseValid) ? 1 : 0)
        << ','
        << (frameSummary ? frameSummary->relocFineResidual : 0.0)
        << ','
        << (frameSummary ? frameSummary->relocFineOverlap : 0.0)
        << ','
        << (frameSummary ? frameSummary->relocFineCorrespondenceCount : 0)
        << ','
        << ((frameSummary != nullptr && frameSummary->relocFineCandidateValid) ? 1 : 0)
        << ','
        << (frameSummary ? frameSummary->relocFineRetVal : 0)
        << ','
        << (diagnostic.largeUpdateRecoveryUsed ? 1 : 0) << ','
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
        << diagnostic.pclGicpExtraPoseUpdateRotationRad << ','
        << diagnostic.pclGicpRecoveryStepFromLastAcceptedTranslationMm << ','
        << diagnostic.pclGicpRecoveryStepFromLastAcceptedRotationRad << ','
        << diagnostic.competingCandidateStepFromLastAcceptedTranslationMm
        << ','
        << diagnostic.competingCandidateStepFromLastAcceptedRotationRad << '\n';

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

bool WriteTrackingV3MotionPriorDiagnosticsCsv(
    const std::vector<aidite::slam::tracking_v3::LkMotionPriorFrameDiagnostic>
        &diagnostics,
    const std::filesystem::path &fileName) {
  std::ofstream csv(fileName, std::ios::out | std::ios::trunc);
  if (!csv.is_open()) {
    LogWarn("TrackingV3 motion prior diagnostics failed to open CSV: {}",
            fileName.string());
    return false;
  }

  csv << "frameId,requested,candidateValid,diagnosticOnly,usable,"
         "providerSource,providerSourceName,confidence,actualConfidence,"
         "inlierRatio,residual,overlap,correspondenceCount,lkTrackedCount,"
         "lkInlierCount,failureReason\n";
  csv << std::fixed << std::setprecision(6);
  for (const auto &diagnostic : diagnostics) {
    csv << diagnostic.frameId << ','
        << (diagnostic.requested ? 1 : 0) << ','
        << (diagnostic.candidateValid ? 1 : 0) << ','
        << (diagnostic.diagnosticOnly ? 1 : 0) << ','
        << (diagnostic.usable ? 1 : 0) << ','
        << static_cast<int>(diagnostic.providerSource) << ','
        << MotionPriorSourceName(diagnostic.providerSource) << ','
        << diagnostic.confidence << ','
        << diagnostic.actualConfidence << ','
        << diagnostic.inlierRatio << ','
        << diagnostic.residual << ','
        << diagnostic.overlap << ','
        << diagnostic.correspondenceCount << ','
        << diagnostic.lkTrackedCount << ','
        << diagnostic.lkInlierCount << ','
        << CsvEscape(diagnostic.failureReason) << '\n';
  }
  return true;
}

bool WriteTrackingV3ReferenceDiagnosticsCsv(
    const std::vector<aidite::slam::tracking_v3::
                          TrackingFusionReferenceFrameDiagnostic> &diagnostics,
    const std::vector<TrackingV3SmokeFrameInfo> &frameInfos,
    const std::filesystem::path &fileName) {
  std::ofstream csv(fileName, std::ios::out | std::ios::trunc);
  if (!csv.is_open()) {
    LogWarn("TrackingV3 reference diagnostics failed to open CSV: {}",
            fileName.string());
    return false;
  }

  csv << "frameId,sourceIndex,sourceFolder,requestedSource,requestedSourceName,predictedPoseValid,"
         "predictedPoseSource,predictedPoseSourceName,predictedPoseConfidence,"
         "lastAcceptedPoseValid,lastAcceptedFrameId,allowReferenceRescue,selectedCandidate,"
         "selectedCandidateName,selectedSource,selectedSourceName,"
         "selectedStatus,pointMapEvaluated,pointMapStatus,pointMapValid,"
         "pointMapOverlap,pointMapDecision,pointMapDecisionName,"
         "meshEvaluated,meshStatus,meshValid,meshOverlap,meshDecision,"
         "meshDecisionName,tsdfRaycastEvaluated,tsdfRaycastStatus,"
         "tsdfRaycastValid,tsdfRaycastSourceValid,tsdfRaycastTemplateValid,"
         "tsdfRaycastNativeValid,tsdfRaycastGuidePoint,tsdfRaycastGuideSource,"
         "tsdfRaycastOverlap,tsdfRaycastDecision,"
         "tsdfRaycastDecisionName,guideEvaluated,guideStatus,guideValid,"
         "guideOverlap,guideStepMm,guideStepRad,guideConsecutive,"
         "guideStaleRestartRecovery,guideDecision,guideDecisionName,"
          "mapProjectiveEvaluated,"
          "mapProjectiveStatus,mapProjectiveValid,mapProjectiveOverlap,"
          "mapProjectiveFrames,mapProjectiveFusionEligibleFrames,"
          "mapProjectiveGroundedFrames,mapProjectiveProvisionalFrames,"
          "mapProjectivePoints,"
          "mapProjectiveStepMm,mapProjectiveStepRad,"
         "mapProjectiveDecision,mapProjectiveDecisionName\n";
  csv << std::fixed << std::setprecision(6);

  std::unordered_map<int, TrackingV3SmokeFrameInfo> frameInfoByFrameId;
  frameInfoByFrameId.reserve(frameInfos.size());
  for (const auto &frameInfo : frameInfos) {
    frameInfoByFrameId.emplace(frameInfo.frameId, frameInfo);
  }

  for (const auto &diagnostic : diagnostics) {
    const auto frameInfoIt = frameInfoByFrameId.find(diagnostic.frameId);
    const TrackingV3SmokeFrameInfo* frameInfo =
        frameInfoIt != frameInfoByFrameId.end() ? &frameInfoIt->second : nullptr;
    csv << diagnostic.frameId << ','
        << (frameInfo ? frameInfo->sourceIndex : -1) << ','
        << CsvEscape(frameInfo ? frameInfo->sourceFolder : std::string{}) << ','
        << static_cast<int>(diagnostic.requestedSource) << ','
        << ReferenceSourceName(diagnostic.requestedSource) << ','
        << (diagnostic.predictedPoseValid ? 1 : 0) << ','
        << static_cast<int>(diagnostic.predictedPoseSource) << ','
        << MotionPriorSourceName(diagnostic.predictedPoseSource) << ','
        << diagnostic.predictedPoseConfidence << ','
        << (diagnostic.lastAcceptedPoseValid ? 1 : 0) << ','
        << diagnostic.lastAcceptedFrameId << ','
        << (diagnostic.allowReferenceRescue ? 1 : 0) << ','
        << static_cast<int>(diagnostic.selectedCandidate) << ','
        << ReferenceCandidateName(diagnostic.selectedCandidate) << ','
        << static_cast<int>(diagnostic.selectedSource) << ','
        << ReferenceSourceName(diagnostic.selectedSource) << ','
        << static_cast<int>(diagnostic.selectedStatus) << ','
        << (diagnostic.pointMapEvaluated ? 1 : 0) << ','
        << static_cast<int>(diagnostic.pointMapStatus) << ','
        << diagnostic.pointMapValidCount << ','
        << diagnostic.pointMapOverlap << ','
        << static_cast<int>(diagnostic.pointMapDecision) << ','
        << ReferenceDecisionName(diagnostic.pointMapDecision) << ','
        << (diagnostic.meshEvaluated ? 1 : 0) << ','
        << static_cast<int>(diagnostic.meshStatus) << ','
        << diagnostic.meshValidCount << ','
        << diagnostic.meshOverlap << ','
        << static_cast<int>(diagnostic.meshDecision) << ','
        << ReferenceDecisionName(diagnostic.meshDecision) << ','
        << (diagnostic.tsdfRaycastEvaluated ? 1 : 0) << ','
        << static_cast<int>(diagnostic.tsdfRaycastStatus) << ','
        << diagnostic.tsdfRaycastValidCount << ','
        << diagnostic.tsdfRaycastSourceValidCount << ','
        << diagnostic.tsdfRaycastTemplateValidCount << ','
        << diagnostic.tsdfRaycastNativeValidCount << ','
        << diagnostic.tsdfRaycastGuidePointCount << ','
        << diagnostic.tsdfRaycastGuideSource << ','
        << diagnostic.tsdfRaycastOverlap << ','
        << static_cast<int>(diagnostic.tsdfRaycastDecision) << ','
        << ReferenceDecisionName(diagnostic.tsdfRaycastDecision) << ','
        << (diagnostic.guideEvaluated ? 1 : 0) << ','
        << static_cast<int>(diagnostic.guideStatus) << ','
        << diagnostic.guideValidCount << ','
        << diagnostic.guideOverlap << ','
        << diagnostic.guideStepMm << ','
        << diagnostic.guideStepRad << ','
        << diagnostic.guideConsecutive << ','
        << (diagnostic.guideStaleRestartRecovery ? 1 : 0) << ','
        << static_cast<int>(diagnostic.guideDecision) << ','
        << ReferenceDecisionName(diagnostic.guideDecision) << ','
        << (diagnostic.mapProjectiveEvaluated ? 1 : 0) << ','
        << static_cast<int>(diagnostic.mapProjectiveStatus) << ','
        << diagnostic.mapProjectiveValidCount << ','
        << diagnostic.mapProjectiveOverlap << ','
        << diagnostic.mapProjectiveFrameCount << ','
        << diagnostic.mapProjectiveFusionEligibleFrameCount << ','
        << diagnostic.mapProjectiveGroundedFrameCount << ','
        << diagnostic.mapProjectiveProvisionalFrameCount << ','
        << diagnostic.mapProjectivePointCount << ','
        << diagnostic.mapProjectiveStepMm << ','
        << diagnostic.mapProjectiveStepRad << ','
        << static_cast<int>(diagnostic.mapProjectiveDecision) << ','
        << ReferenceDecisionName(diagnostic.mapProjectiveDecision) << '\n';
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
                                &legacyOctreeOptions,
                        const aidite::slam::tracking_v3::
                            CudaTsdfSurfaceStateOptions
                                &cudaTsdfStateOptions,
                        const aidite::slam::tracking_v3::FusionEligibilityOptions
                            &fusionEligibilityOptions,
                        const aidite::slam::tracking_v3::
                            SequentialSurfacePoseProviderOptions
                                &poseProviderOptions,
                        const TrackingV3DiagnosticLkMotionPriorConfig
                            &diagnosticLkPriorConfig,
                        const aidite::slam::tracking_v3::
                            PriorPoseFineAlignerOptions &fineAlignerOptions,
                        const aidite::slam::tracking_v3::
                            LegacyRaycastParticleCoarseAlignerOptions
                                &coarseAlignerOptions,
                        const aidite::slam::tracking_v3::
                            SurfacePoseValidatorOptions &poseValidatorOptions,
                       const aidite::slam::tracking_v3::
                           BasicTrackingPipelineOptions &pipelineOptions,
                       const aidite::slam::tracking_v3::
                           TrackingFusionReferenceOptions &referenceOptions,
                       TrackingV3FallbackPolicy fallbackPolicy,
                       const TrackingV3SmokeOutputOptions &outputOptions) {
  using namespace aidite::slam::tracking_v3;

  const auto secondsBetween =
      [](const std::chrono::steady_clock::time_point &begin,
         const std::chrono::steady_clock::time_point &end) {
        return std::chrono::duration<double>(end - begin).count();
      };
  const auto smokeStartTime = std::chrono::steady_clock::now();
  const int maxFrames = force20Frames ? kTrackingV3SmokeFrameCount : 0;
  const bool retainInputFrames =
      force20Frames || outputOptions.exportDiagnosticPointClouds;
  std::vector<TrackingV3SmokeFrame> retainedFrames;
  std::vector<TrackingV3SmokeFrameInfo> frameInfos;
  std::unique_ptr<TrackingV3SmokeFrameSource> retainedSource;
  std::unique_ptr<PrefetchingTrackingV3SmokeFrameSource> prefetchSource;
  SurfaceFrameSource *source = nullptr;
  const char *inputSourceMode = retainInputFrames ? "retained" : "prefetch";
  if (retainInputFrames) {
    retainedFrames =
        LoadTrackingV3SmokeFrames(path, startIdx, endIdx, step, maxFrames,
                                  islandFilterOptions,
                                  legacyOctreeOptions.fallbackCamera);
    frameInfos = MakeTrackingV3SmokeFrameInfos(retainedFrames);
    retainedSource =
        std::make_unique<TrackingV3SmokeFrameSource>(retainedFrames);
    source = retainedSource.get();
  } else {
    prefetchSource = std::make_unique<PrefetchingTrackingV3SmokeFrameSource>(
        path, startIdx, endIdx, step, maxFrames, islandFilterOptions,
        legacyOctreeOptions.fallbackCamera);
    source = prefetchSource.get();
  }
  const auto framesLoadedTime = std::chrono::steady_clock::now();
  if (force20Frames &&
      static_cast<int>(retainedFrames.size()) != kTrackingV3SmokeFrameCount) {
    LogError("TrackingV3 smoke20 requires {} frames, loaded {}.",
             kTrackingV3SmokeFrameCount, retainedFrames.size());
    return -2;
  }
  if (retainInputFrames && retainedFrames.empty()) {
    LogError("TrackingV3 smoke has no valid frames to process.");
    return -2;
  }

  TrackingFacade facade;
  PointCloudSurfaceMap pointMap;
  LegacyOctreeTsdfBackend legacyOctreeMap(legacyOctreeOptions);
  LegacyOctreeTsdfBackendOptions trackingReferenceOctreeOptions =
      legacyOctreeOptions;
  trackingReferenceOctreeOptions.enableFrameConsistencyFilter =
      referenceOptions.enableTrackingReferenceTsdfConsistencyFilter;
  trackingReferenceOctreeOptions.enableRaycastReferenceMapQuality = false;
  LegacyOctreeTsdfBackend trackingReferenceOctreeMap(
      trackingReferenceOctreeOptions);
  LegacyOctreeTsdfBackend nativeReferenceRecoveryOctreeMap(
      trackingReferenceOctreeOptions);
  SurfaceMap& trackingReferenceMap = trackingReferenceOctreeMap;
  TrackingFusionSurfaceMap surfaceMap(pointMap,
                                      legacyOctreeMap,
                                      trackingReferenceMap,
                                      fusionEligibilityOptions,
                                      referenceOptions);
  const auto cudaProbe = aidite::slam::tracking_v3::probeCudaRuntime();
  LogInfo("TRACKING_V3_CUDA_BACKEND_SUMMARY compiledWithCuda={} available={} deviceCount={} selectedDevice={} deviceName={} computeCapability={}.{} totalMemoryMb={} fallbackReason={}",
          cudaProbe.compiledWithCuda,
          cudaProbe.available,
          cudaProbe.deviceCount,
          cudaProbe.selectedDevice,
          cudaProbe.deviceName.empty() ? "none" : cudaProbe.deviceName,
          cudaProbe.computeCapabilityMajor,
          cudaProbe.computeCapabilityMinor,
          static_cast<unsigned long long>(cudaProbe.totalMemoryBytes / (1024ULL * 1024ULL)),
          cudaProbe.failureReason.empty() ? "none" : cudaProbe.failureReason);
  CudaTsdfSurfaceState cudaTsdfState(cudaTsdfStateOptions);
  (void)cudaTsdfState.ensureAllocated();
  surfaceMap.setCudaTsdfSurfaceState(
      cudaTsdfStateOptions.enabled ? &cudaTsdfState : nullptr);
  LogInfo("TRACKING_V3_CUDA_TSDF_STATE_SUMMARY enabled={} residentReferenceOutput={} allowResidentReferenceAsPrimaryTsdf={} occupancyFirstHitRaycast={} voxelSizeMm={:.3f} truncationDistanceMm={:.3f} gridDim={}x{}x{} minResidentReferenceValidCount={} residentReferenceSubsample={} compiledWithCuda={} available={} allocated={} voxelCapacity={} allocatedBytes={} residentFrameCapacity={} residentFrameBytes={} selectedDevice={} allocateSec={:.6f} resetSec={:.6f} resetCount={} originInitialized={} originMm={:.3f},{:.3f},{:.3f} integrationAttempts={} integrationSuccess={} integrationFallback={} uploadedPoints={} integratedPoints={} droppedPoints={} updatedVoxels={} residentFrameUploads={} residentFrameUploadReuse={} residentFramePoints={} referenceOutputSupported={} orderedReferenceOutputSupported={} raycastReferenceOutputSupported={} usedForTrackingReference={} residentReferenceAttempts={} residentReferenceSuccess={} residentReferenceFallback={} residentReferencePoints={} residentReferenceValid={} residentReferencePackSec={:.6f} residentReferenceKernelSec={:.6f} residentReferenceTransferSec={:.6f} integrationPackSec={:.6f} integrationUploadSec={:.6f} integrationKernelSec={:.6f} status={}",
          cudaTsdfStateOptions.enabled,
          cudaTsdfStateOptions.enableResidentReferenceOutput,
          cudaTsdfStateOptions.allowResidentReferenceAsPrimaryTsdf,
          cudaTsdfStateOptions.enableOccupancyFirstHitRaycast,
          cudaTsdfStateOptions.voxelSizeMm,
          cudaTsdfStateOptions.truncationDistanceMm,
          cudaTsdfStateOptions.gridDimX,
          cudaTsdfStateOptions.gridDimY,
          cudaTsdfStateOptions.gridDimZ,
          cudaTsdfStateOptions.minResidentReferenceValidCount,
          cudaTsdfStateOptions.residentReferenceSubsample,
          cudaTsdfState.stats().compiledWithCuda,
          cudaTsdfState.stats().available,
          cudaTsdfState.stats().allocated,
          static_cast<unsigned long long>(cudaTsdfState.stats().voxelCapacity),
          static_cast<unsigned long long>(cudaTsdfState.stats().allocatedBytes),
          static_cast<unsigned long long>(cudaTsdfState.stats().residentFrameCapacity),
          static_cast<unsigned long long>(cudaTsdfState.stats().residentFrameBytes),
          cudaTsdfState.stats().selectedDevice,
          cudaTsdfState.stats().allocateSeconds,
          cudaTsdfState.stats().resetSeconds,
          cudaTsdfState.stats().resetCount,
          cudaTsdfState.stats().originInitialized,
          cudaTsdfState.stats().originX,
          cudaTsdfState.stats().originY,
          cudaTsdfState.stats().originZ,
          cudaTsdfState.stats().integrationAttemptCount,
          cudaTsdfState.stats().integrationSuccessCount,
          cudaTsdfState.stats().integrationFallbackCount,
          static_cast<unsigned long long>(cudaTsdfState.stats().uploadedPointCount),
          static_cast<unsigned long long>(cudaTsdfState.stats().integratedPointCount),
          static_cast<unsigned long long>(cudaTsdfState.stats().droppedPointCount),
          static_cast<unsigned long long>(cudaTsdfState.stats().updatedVoxelCount),
          static_cast<unsigned long long>(cudaTsdfState.stats().residentFrameUploadCount),
          static_cast<unsigned long long>(cudaTsdfState.stats().residentFrameUploadReuseCount),
          static_cast<unsigned long long>(cudaTsdfState.stats().residentFramePointCount),
          cudaTsdfState.stats().referenceOutputSupported,
          cudaTsdfState.stats().orderedReferenceOutputSupported,
          cudaTsdfState.stats().raycastReferenceOutputSupported,
          cudaTsdfState.stats().usedForTrackingReference,
          cudaTsdfState.stats().residentReferenceAttemptCount,
          cudaTsdfState.stats().residentReferenceSuccessCount,
          cudaTsdfState.stats().residentReferenceFallbackCount,
          static_cast<unsigned long long>(cudaTsdfState.stats().residentReferencePointCount),
          static_cast<unsigned long long>(cudaTsdfState.stats().residentReferenceValidCount),
          cudaTsdfState.stats().residentReferencePackSeconds,
          cudaTsdfState.stats().residentReferenceKernelSeconds,
          cudaTsdfState.stats().residentReferenceTransferSeconds,
          cudaTsdfState.stats().integrationPackSeconds,
          cudaTsdfState.stats().integrationUploadSeconds,
          cudaTsdfState.stats().integrationKernelSeconds,
          toString(cudaTsdfState.stats().status));
  LogInfo("TRACKING_V3_SURFACE_CAMERA_MODEL fx={:.9f} fy={:.9f} cx={:.9f} cy={:.9f} valid={}",
          legacyOctreeOptions.fallbackCamera.fx,
          legacyOctreeOptions.fallbackCamera.fy,
          legacyOctreeOptions.fallbackCamera.cx,
          legacyOctreeOptions.fallbackCamera.cy,
          legacyOctreeOptions.fallbackCamera.valid);
  LogInfo("TRACKING_V3_LEGACY_OCTREE_OPTIONS codeNum={} treeDepth={} pointDisMm={:.3f} sampleX={} sampleY={} minDepthMm={:.3f} maxDepthMm={:.3f} depthFilter={} enableRaycastReferenceMapQuality={} enableCudaOrderedReferenceQuality={} enableCudaTsdfIntegrationPrepass={} enableSpaceContributionStats={}",
          legacyOctreeOptions.codeNum,
          legacyOctreeOptions.treeDepth,
          legacyOctreeOptions.pointDisMm,
          legacyOctreeOptions.sampleX,
          legacyOctreeOptions.sampleY,
          legacyOctreeOptions.minDepthMm,
          legacyOctreeOptions.maxDepthMm,
          legacyOctreeOptions.enableDepthRangeFilter,
          legacyOctreeOptions.enableRaycastReferenceMapQuality,
          legacyOctreeOptions.enableCudaOrderedReferenceQuality,
          legacyOctreeOptions.enableCudaTsdfIntegrationPrepass,
          legacyOctreeOptions.enableSpaceContributionStats);
  LogInfo("TRACKING_V3_TRACKING_REFERENCE_OCTREE_OPTIONS enableRaycastReferenceMapQuality={} enableFrameConsistencyFilter={} enableCudaOrderedReferenceQuality={} enableCudaTsdfIntegrationPrepass={} enableSpaceContributionStats={}",
          trackingReferenceOctreeOptions.enableRaycastReferenceMapQuality,
          trackingReferenceOctreeOptions.enableFrameConsistencyFilter,
          trackingReferenceOctreeOptions.enableCudaOrderedReferenceQuality,
          trackingReferenceOctreeOptions.enableCudaTsdfIntegrationPrepass,
          trackingReferenceOctreeOptions.enableSpaceContributionStats);
  LogInfo("TRACKING_V3_FALLBACK_POLICY policy={} tsdfRaycastReferenceEnabled={} adoptTsdfRaycastReference={} allowTsdfRaycastReferenceRescue={} adoptMapProjectiveReference={} allowMapProjectiveReferenceRescue={} allowGuideFrameFusionRiskRescue={} allowGuideFramePointMapRescue={} backendMinRaycastReferenceValidCount={} referenceMinTsdfRaycastReferenceValidCount={} fusionLimitNumFeedsRaycastGate=false",
          TrackingV3FallbackPolicyName(fallbackPolicy),
          referenceOptions.tsdfRaycastReferenceEnabled,
          referenceOptions.adoptTsdfRaycastReference,
          referenceOptions.allowTsdfRaycastReferenceRescue,
          referenceOptions.adoptMapProjectiveReference,
          referenceOptions.allowMapProjectiveReferenceRescue,
          referenceOptions.allowGuideFrameFusionRiskRescue,
          referenceOptions.allowGuideFramePointMapRescue,
          legacyOctreeOptions.minRaycastReferenceValidCount,
          referenceOptions.minTsdfRaycastReferenceValidCount);
  LogInfo("TRACKING_V3_POINT_MAP_OPTIONS retainedFrames={} retainedPoints={} indexPoints={} indexPointsPerVoxel={} voxelSizeMm={:.3f} updateFollowsFusionMap={} dedicatedTrackingReferenceTsdfMap={} trackingReferenceTsdfConsistencyFilter={} integrateRoutineCadenceTrackingReferenceMap={} useTrackingReferenceMapForFinalMesh={} useTrackingReferenceMapForDeferredFinalMesh={} asyncFusionMapIntegration={} deferFinalFusionVolumeAfterTrackingReferenceReady={} maxAsyncFusionMapQueueSize={}",
          referenceOptions.maxPointMapRetainedFrames,
          referenceOptions.maxPointMapRetainedPoints,
          referenceOptions.maxPointMapSpatialIndexPoints,
          referenceOptions.maxPointMapSpatialIndexPointsPerVoxel,
          referenceOptions.pointMapSpatialIndexVoxelSizeMm,
          referenceOptions.pointMapUpdateFollowsFusionMap,
          referenceOptions.useDedicatedTrackingReferenceTsdfMap,
          referenceOptions.enableTrackingReferenceTsdfConsistencyFilter,
          referenceOptions.integrateRoutineCadenceTrackingReferenceMap,
          referenceOptions.useTrackingReferenceMapForFinalMesh,
          referenceOptions.useTrackingReferenceMapForDeferredFinalMesh,
          referenceOptions.asyncFusionMapIntegration,
          referenceOptions.deferFinalFusionVolumeAfterTrackingReferenceReady,
          referenceOptions.maxAsyncFusionMapQueueSize);
  LogInfo("TRACKING_V3_TRACKING_REFERENCE_GUIDE_REFRESH_OPTIONS suppressRoutineCadenceTrackingReferenceGuideRefresh={} suppressFinalFusionGuideRefreshWhenTrackingReferenceReady={}",
          referenceOptions.suppressRoutineCadenceTrackingReferenceGuideRefresh,
          referenceOptions.suppressFinalFusionGuideRefreshWhenTrackingReferenceReady);
  LogInfo("TRACKING_V3_PIPELINE_OPTIONS preferTsdfRaycastReference={} retryRecoverableWithTsdfRaycastReference={} retryRecoverableWithLegacyIcpReference={} retryRecoverableWithParticlePrior={} retryParticlePriorBeforeReferenceRescue={} arbitrateAcceptedUngroundedReference={} diagnoseLegacyIcpReferenceForRelocTrigger={} triggerRelocOnSustainedLegacyIcpFailure={} boundFeatureRelocToLostRecoveryEpisode={} legacyIcpFailureRelocThreshold={} legacyIcpFailureRelocMinValidPoints={} dropAcceptedPoseOnRelocFailure={} deferPrimaryCoarseAlignment={} suppressLkWhenPrimaryCoarseAlignment={} useLightweightPriorWhenPrimaryCoarseDeferred={} enablePrimaryCoarseArbiter={} enableNativePrimaryInitializerArbiter={} nativePrimaryInitializerMaxConsecutiveBypassAccepted={} confirmLowObservableParticleAfterArbiterBypass={} confirmAcceptedLowObservableLegacyIcpWithParticlePrior={} reuseRetainedFrameForMotionPriorNotify={} probeAcceptedLocalBasinWithCoarseAlignment={} probeLowObservableLegacyIcpWithCoarseAlignment={} enableLostRecoveryFastReject={} enableLostRecoveryLightweightReacquisition={} suppressLegacyIcpInLostRecoveryLightweightReacquisition={} prioritizePendingRecoveryConfirmation={} suppressAcceptedOrderedPrimaryPriorHypothesis={} suppressLegacyIcpInParticlePriorRetry={} suppressLegacyIcpInRescuePriorHypothesis={} suppressOrderedIcpInParticlePriorRetry={} suppressOrderedIcpInRescuePriorHypothesis={} lostRecoveryLightweightReacquisitionStride={} lostRecoveryLightweightReacquisitionMinSuppressedFrames={}",
          pipelineOptions.preferTsdfRaycastReference,
          pipelineOptions.retryRecoverableWithTsdfRaycastReference,
          pipelineOptions.retryRecoverableWithLegacyIcpReference,
          pipelineOptions.retryRecoverableWithParticlePrior,
          pipelineOptions.retryParticlePriorBeforeReferenceRescue,
          pipelineOptions.arbitrateAcceptedUngroundedReference,
          pipelineOptions.diagnoseLegacyIcpReferenceForRelocTrigger,
          pipelineOptions.triggerRelocOnSustainedLegacyIcpFailure,
          pipelineOptions.boundFeatureRelocToLostRecoveryEpisode,
          pipelineOptions.legacyIcpFailureRelocThreshold,
          pipelineOptions.legacyIcpFailureRelocMinValidPoints,
          pipelineOptions.dropAcceptedPoseOnRelocFailure,
          pipelineOptions.deferPrimaryCoarseAlignment,
          pipelineOptions.suppressLkWhenPrimaryCoarseAlignment,
          pipelineOptions.useLightweightPriorWhenPrimaryCoarseDeferred,
          pipelineOptions.enablePrimaryCoarseArbiter,
          pipelineOptions.enableNativePrimaryInitializerArbiter,
          pipelineOptions.nativePrimaryInitializerMaxConsecutiveBypassAccepted,
          pipelineOptions.confirmLowObservableParticleAfterArbiterBypass,
          pipelineOptions.confirmAcceptedLowObservableLegacyIcpWithParticlePrior,
          pipelineOptions.reuseRetainedFrameForMotionPriorNotify,
          pipelineOptions.probeAcceptedLocalBasinWithCoarseAlignment,
          pipelineOptions.probeLowObservableLegacyIcpWithCoarseAlignment,
          pipelineOptions.enableLostRecoveryFastReject,
          pipelineOptions.enableLostRecoveryLightweightReacquisition,
          pipelineOptions.suppressLegacyIcpInLostRecoveryLightweightReacquisition,
          pipelineOptions.prioritizePendingRecoveryConfirmation,
          pipelineOptions.suppressAcceptedOrderedPrimaryPriorHypothesis,
          pipelineOptions.suppressLegacyIcpInParticlePriorRetry,
          pipelineOptions.suppressLegacyIcpInRescuePriorHypothesis,
          pipelineOptions.suppressOrderedIcpInParticlePriorRetry,
          pipelineOptions.suppressOrderedIcpInRescuePriorHypothesis,
          pipelineOptions.lostRecoveryLightweightReacquisitionStride,
          pipelineOptions.lostRecoveryLightweightReacquisitionMinSuppressedFrames);
  PassThroughPreprocessStage preprocessStage;
  StaticFrameQualityEvaluator qualityEvaluator;
  TrackingReferenceSurfaceMapServiceOptions trackingReferenceServiceOptions;
  trackingReferenceServiceOptions.pointMapUpdateFollowsTrackingMap =
      referenceOptions.pointMapUpdateFollowsFusionMap;
  trackingReferenceServiceOptions.updatePointMapInHotPath = false;
  trackingReferenceServiceOptions.allowPointMapReferenceFallback = false;
  trackingReferenceServiceOptions.updateFinalFusionInHotPath = false;
  trackingReferenceServiceOptions.preferTrackingMapForFinalMesh = true;
  trackingReferenceServiceOptions.retainAcceptedFramesForFinalMesh = true;
  trackingReferenceServiceOptions.flushAcceptedFrameJournalForFinalMesh = true;
  trackingReferenceServiceOptions.preferResidentCudaReference =
      cudaTsdfStateOptions.enabled &&
      cudaTsdfStateOptions.enableResidentReferenceOutput;
  trackingReferenceServiceOptions.allowResidentCudaReferenceAsPrimaryTsdf =
      cudaTsdfStateOptions.enabled &&
      cudaTsdfStateOptions.enableResidentReferenceOutput &&
      cudaTsdfStateOptions.allowResidentReferenceAsPrimaryTsdf;
  trackingReferenceServiceOptions.updateTrackingMapInHotPath =
      !trackingReferenceServiceOptions.allowResidentCudaReferenceAsPrimaryTsdf;
  TrackingReferenceSurfaceMapService trackingReferenceService(
      pointMap,
      trackingReferenceOctreeMap,
      legacyOctreeMap,
      fusionEligibilityOptions,
      trackingReferenceServiceOptions,
      cudaTsdfStateOptions.enabled ? &cudaTsdfState : nullptr,
      &nativeReferenceRecoveryOctreeMap);
  TrackingReferenceRecoverySurfaceMap recoverySurfaceMap(
      trackingReferenceService);
  SurfaceMapReferenceProvider referenceProvider(trackingReferenceService);
  SequentialSurfacePoseProvider poseProvider(poseProviderOptions);
  SequentialMotionPriorEstimator motionPrior(poseProvider);
  LkMotionPriorEstimator diagnosticLkPrior(
      diagnosticLkPriorConfig.options);
  DiagnosticMotionPriorEstimator diagnosticMotionPrior(motionPrior,
                                                       diagnosticLkPrior);
  MotionPriorEstimator *activeMotionPrior = &motionPrior;
  if (diagnosticLkPriorConfig.enabled) {
    activeMotionPrior = &diagnosticMotionPrior;
  }
  HighestConfidencePoseInitializer poseInitializer;
  PriorPoseFineAligner fineAligner(fineAlignerOptions);
  LegacyRaycastParticleCoarseAligner coarseAligner(coarseAlignerOptions);
  LogInfo("TRACKING_V3_COARSE_ALIGNER_OPTIONS source=LegacyRaycastParticle pointSampleCount={} interDistanceMm={:.3f} interNum={} codeNum={} corrRatio={:.3f} corrDeleteRatio={:.3f} sampleX={} sampleY={} residualConfidenceScaleMm={:.3f} enablePredictedPoseSearchCenter={} allowParticleFallbackPredictedPoseSearchCenter={} allowNonContiguousParticleFallbackPredictedPoseSearchCenter={}",
          coarseAlignerOptions.pointSampleCount,
          coarseAlignerOptions.interDistanceMm,
          coarseAlignerOptions.interNum,
          coarseAlignerOptions.codeNum,
          coarseAlignerOptions.corrRatio,
          coarseAlignerOptions.corrDeleteRatio,
          coarseAlignerOptions.sampleX,
          coarseAlignerOptions.sampleY,
          coarseAlignerOptions.residualConfidenceScaleMm,
          coarseAlignerOptions.enablePredictedPoseSearchCenter,
          coarseAlignerOptions.allowParticleFallbackPredictedPoseSearchCenter,
          coarseAlignerOptions
              .allowNonContiguousParticleFallbackPredictedPoseSearchCenter);
  LogInfo("TRACKING_V3_FINE_ALIGNER_OPTIONS maxIterations={} maxSourcePoints={} maxReferencePoints={} maxCorrespondenceDistanceMm={:.3f} maxPoseUpdateMm={:.3f} maxPoseUpdateRad={:.6f} preferPointToPlane={} fallbackToPointToPoint={} fallbackToInitialPoseOnLargeUpdate={} pointToPlaneRequiredResidualRatio={:.3f} enableInitialGeometryFastAccept={} enableCoarseInitialGeometryFastAccept={} enableOrderedReferenceIcp={} adoptOrderedReferenceIcp={} evaluateNonPreferredOrderedReferenceIcp={} enableLegacyProjectiveGuideAlignment={} adoptLegacyProjectiveGuideAlignment={} legacyProjectiveStridePx={} legacyProjectiveSearchRadiusPx={} legacyProjectiveMinCorr={} legacyProjectiveMaxDistanceMm={:.3f} legacyProjectiveMaxResidualMm={:.3f} legacyProjectiveMinOverlap={:.3f} legacyProjectiveMaxPoseUpdateMm={:.3f} legacyProjectiveMaxPoseUpdateRad={:.6f} legacyProjectiveMaxStepFromLastAcceptedMm={:.3f} legacyProjectiveMaxStepFromLastAcceptedRad={:.6f} legacyProjectiveMaxStepFromLastAcceptedFrameGap={} legacyProjectiveFallbackToPointToPoint={} enableLegacyIcpReferenceAlignment={} adoptLegacyIcpReferenceAlignment={} legacyIcpIterations={} legacyIcpFixedIterations={} legacyIcpDistanceMm={:.3f}/{:.3f} legacyIcpResidualThresholdMm={:.3f} legacyIcpResidualThresholdMaxMm={:.3f} legacyIcpUseBoxDepth={} legacyParticleReferencePointSampleCount={} legacyParticleReferenceInterDistanceMm={:.3f} legacyParticleReferenceInterNum={} legacyParticleReferenceCodeNum={} legacyParticleReferenceCorrRatio={:.3f} legacyParticleReferenceCorrDeleteRatio={:.3f} legacyParticleReferenceSampleX={} legacyParticleReferenceSampleY={} legacyParticleReferenceMaxResidualMm={:.3f} legacyParticleReferenceMaxPoseUpdateMm={:.3f} legacyParticleReferenceMaxPoseUpdateRad={:.6f} enablePclGicp={} adoptPclGicp={} pclGicpRequireGroundedReference={} adoptPclGicpOnLargeInternalUpdate={} adoptPclGicpRecovery={} adoptGroundedLargeUpdateRecovery={} pclGicpMaxReferencePoints={} pclGicpRecoveryMaxResidualMm={:.3f} pclGicpRecoveryMinOverlap={:.3f} pclGicpRecoveryMinCorr={} pclGicpRecoveryRequiredResidualRatio={:.3f} pclGicpRecoveryMaxPoseUpdateMm={:.3f} pclGicpRecoveryMaxPoseUpdateRad={:.6f} pclGicpRecoveryMaxStepFromLastAcceptedMm={:.3f} pclGicpRecoveryMaxStepFromLastAcceptedRad={:.6f}",
          fineAlignerOptions.maxIterations,
          fineAlignerOptions.maxSourcePoints,
          fineAlignerOptions.maxReferencePoints,
          fineAlignerOptions.maxCorrespondenceDistanceMm,
          fineAlignerOptions.maxPoseUpdateTranslationMm,
          fineAlignerOptions.maxPoseUpdateRotationRad,
          fineAlignerOptions.preferPointToPlane,
          fineAlignerOptions.fallbackToPointToPoint,
          fineAlignerOptions.fallbackToInitialPoseOnLargeUpdate,
          fineAlignerOptions.pointToPlaneRequiredResidualRatio,
          fineAlignerOptions.enableInitialGeometryFastAccept,
          fineAlignerOptions.enableCoarseInitialGeometryFastAccept,
          fineAlignerOptions.enableOrderedReferenceIcp,
          fineAlignerOptions.adoptOrderedReferenceIcp,
          fineAlignerOptions.evaluateNonPreferredOrderedReferenceIcp,
          fineAlignerOptions.enableLegacyProjectiveGuideAlignment,
          fineAlignerOptions.adoptLegacyProjectiveGuideAlignment,
          fineAlignerOptions.legacyProjectiveStridePx,
          fineAlignerOptions.legacyProjectiveSearchRadiusPx,
          fineAlignerOptions.legacyProjectiveMinCorrespondences,
          fineAlignerOptions.legacyProjectiveMaxCorrespondenceDistanceMm,
          fineAlignerOptions.legacyProjectiveMaxResidualMm,
          fineAlignerOptions.legacyProjectiveMinOverlap,
          fineAlignerOptions.legacyProjectiveMaxPoseUpdateTranslationMm,
          fineAlignerOptions.legacyProjectiveMaxPoseUpdateRotationRad,
          fineAlignerOptions.legacyProjectiveMaxStepFromLastAcceptedTranslationMm,
          fineAlignerOptions.legacyProjectiveMaxStepFromLastAcceptedRotationRad,
          fineAlignerOptions.legacyProjectiveMaxStepFromLastAcceptedFrameGap,
          fineAlignerOptions.legacyProjectiveFallbackToPointToPoint,
          fineAlignerOptions.enableLegacyIcpReferenceAlignment,
          fineAlignerOptions.adoptLegacyIcpReferenceAlignment,
          fineAlignerOptions.legacyIcpIterations,
          fineAlignerOptions.legacyIcpFixedIterations,
          fineAlignerOptions.legacyIcpDistanceMm.x(),
          fineAlignerOptions.legacyIcpDistanceMm.y(),
          fineAlignerOptions.legacyIcpResidualThresholdMm,
          fineAlignerOptions.legacyIcpResidualThresholdMaxMm,
          fineAlignerOptions.legacyIcpUseBoxDepth,
          fineAlignerOptions.legacyParticleReferencePointSampleCount,
          fineAlignerOptions.legacyParticleReferenceInterDistanceMm,
          fineAlignerOptions.legacyParticleReferenceInterNum,
          fineAlignerOptions.legacyParticleReferenceCodeNum,
          fineAlignerOptions.legacyParticleReferenceCorrRatio,
          fineAlignerOptions.legacyParticleReferenceCorrDeleteRatio,
          fineAlignerOptions.legacyParticleReferenceSampleX,
          fineAlignerOptions.legacyParticleReferenceSampleY,
          fineAlignerOptions.legacyParticleReferenceMaxResidualMm,
          fineAlignerOptions.legacyParticleReferenceMaxPoseUpdateTranslationMm,
          fineAlignerOptions.legacyParticleReferenceMaxPoseUpdateRotationRad,
          fineAlignerOptions.enablePclGicp,
          fineAlignerOptions.adoptPclGicp,
          fineAlignerOptions.pclGicpRequireGroundedReference,
          fineAlignerOptions.adoptPclGicpOnLargeInternalUpdate,
          fineAlignerOptions.adoptPclGicpRecovery,
          fineAlignerOptions.adoptGroundedLargeUpdateRecovery,
          fineAlignerOptions.pclGicpMaxReferencePoints,
          fineAlignerOptions.pclGicpRecoveryMaxResidualMm,
          fineAlignerOptions.pclGicpRecoveryMinOverlap,
          fineAlignerOptions.pclGicpRecoveryMinCorrespondences,
          fineAlignerOptions.pclGicpRecoveryRequiredResidualRatio,
          fineAlignerOptions.pclGicpRecoveryMaxPoseUpdateTranslationMm,
          fineAlignerOptions.pclGicpRecoveryMaxPoseUpdateRotationRad,
          fineAlignerOptions.pclGicpRecoveryMaxStepFromLastAcceptedTranslationMm,
          fineAlignerOptions.pclGicpRecoveryMaxStepFromLastAcceptedRotationRad);
  LogInfo("TRACKING_V3_MOTION_PRIOR_OPTIONS maxLkFeatures={} lkQualityLevel={:.6f} lkMinDistancePx={:.3f} lkWindowSizePx={} lkMaxLevel={} maxForwardBackwardErrorPx={:.3f} maxRawPairDistanceMm={:.3f} maxAcceptedResidualMm={:.3f} enableDiagnosticLkCandidate={} adoptDiagnosticLkCandidate={} enableOrderedRigidFallback={} orderedFallbackStridePx={} maxOrderedFallbackPairs={} minCorrespondences={} minAcceptedConfidence={:.3f} maxAcceptedStepTranslationMm={:.3f} maxAcceptedStepRotationRad={:.6f} forcedParticleRecoveryMaxStepTranslationMm={:.3f} forcedParticleRecoveryMaxStepRotationRad={:.6f} constantVelocityFallbackConfidence={:.3f} enableLegacyParticleFallback={} largeLkStepParticleFallbackThresholdMm={:.3f} legacyParticlePointSampleCount={} legacyParticleInterDistanceMm={:.3f} legacyParticleInterNum={} legacyParticleCodeNum={} legacyParticleCorrRatio={:.3f} legacyParticleCorrDeleteRatio={:.3f} legacyParticleSampleX={} legacyParticleSampleY={} enableTrackingOnlyPriorChain={} advanceTransientStateOnEstimate={}",
          poseProviderOptions.maxLkFeatures,
          poseProviderOptions.lkQualityLevel,
          poseProviderOptions.lkMinDistancePx,
          poseProviderOptions.lkWindowSizePx,
          poseProviderOptions.lkMaxLevel,
          poseProviderOptions.maxForwardBackwardErrorPx,
          poseProviderOptions.maxRawPairDistanceMm,
          poseProviderOptions.maxAcceptedResidualMm,
          diagnosticLkPriorConfig.enabled,
          !diagnosticLkPriorConfig.options.diagnosticOnly,
          poseProviderOptions.enableOrderedRigidFallback,
          poseProviderOptions.orderedFallbackStridePx,
          poseProviderOptions.maxOrderedFallbackPairs,
          poseProviderOptions.minCorrespondences,
          poseProviderOptions.minAcceptedConfidence,
          poseProviderOptions.maxAcceptedStepTranslationMm,
          poseProviderOptions.maxAcceptedStepRotationRad,
          poseProviderOptions.forcedParticleRecoveryMaxStepTranslationMm,
          poseProviderOptions.forcedParticleRecoveryMaxStepRotationRad,
          poseProviderOptions.constantVelocityFallbackConfidence,
          poseProviderOptions.enableLegacyParticleFallback,
          poseProviderOptions.largeLkStepParticleFallbackThresholdMm,
          poseProviderOptions.legacyParticlePointSampleCount,
          poseProviderOptions.legacyParticleInterDistanceMm,
          poseProviderOptions.legacyParticleInterNum,
          poseProviderOptions.legacyParticleCodeNum,
          poseProviderOptions.legacyParticleCorrRatio,
          poseProviderOptions.legacyParticleCorrDeleteRatio,
          poseProviderOptions.legacyParticleSampleX,
          poseProviderOptions.legacyParticleSampleY,
          poseProviderOptions.enableTrackingOnlyPriorChain,
          poseProviderOptions.advanceTransientStateOnEstimate);
  SurfacePoseValidator poseValidator(poseValidatorOptions);
  LegacyFeatureReLOCAdapterOptions relocAdapterOptions =
      makeLegacyFeatureReLOCAdapterOptions(coarseAlignerOptions,
                                           fineAlignerOptions);
  LogInfo("TRACKING_V3_RELOC_ADAPTER_OPTIONS source=LegacyFeatureReLOC minMapVertices={} minFrameVertices={} minFrameFaces={} maxFineResidualMm={:.6f} flareRx={:.3f}",
          relocAdapterOptions.minMapMeshVertices,
          relocAdapterOptions.minFrameMeshVertices,
          relocAdapterOptions.minFrameMeshFaces,
          relocAdapterOptions.maxFineResidualMm,
          relocAdapterOptions.flareTangentRadiusInMeshResolution);
  LegacyFeatureReLOCAdapter relocAdapter(relocAdapterOptions);
  HistoryStateCommitStage stateCommit(facade.defaultComponents().history());
  BasicTrackingPipeline surfaceMapPipeline(
      preprocessStage, qualityEvaluator, referenceProvider, coarseAligner, *activeMotionPrior,
      poseInitializer, fineAligner, poseValidator, relocAdapter, stateCommit,
      facade.defaultComponents().metricsSink(),
      facade.defaultComponents().publisher(),
      facade.defaultComponents().scheduler(), nullptr, pipelineOptions,
      &trackingReferenceService, &recoverySurfaceMap);
  SourceDrivenTrackingRuntime runtime;
  ComputeContext context;
  context.requestedResidency = FrameResidency::HostOnly;
  context.preferredBackend = ComputeBackendKind::Cpu;
  context.allowCpuFallback = true;

  const auto runtimeStartTime = std::chrono::steady_clock::now();
  const auto runtimeResult =
      runtime.run(facade, *source, surfaceMapPipeline, context);
  const auto runtimeEndTime = std::chrono::steady_clock::now();
  if (prefetchSource) {
    prefetchSource->join();
    frameInfos = prefetchSource->frameInfos();
  }
  const auto &runtimeSummary = runtimeResult.value;
  if (!runtimeResult) {
    LogError("TrackingV3 smoke runtime failed: code={} module={} reason={}",
             static_cast<int>(runtimeResult.code), runtimeResult.error.module,
             runtimeResult.error.reason);
    const auto &failedPipeline = runtimeResult.value.lastPipelineResult;
    LogError("TRACKING_V3_RUNTIME_FAILURE_DIAG frameId={} status={} completed={} decisionType={} decisionReason={} stageCount={}",
             failedPipeline.frameId,
             static_cast<int>(failedPipeline.status),
             failedPipeline.completed,
             static_cast<int>(failedPipeline.decision.type),
             static_cast<int>(failedPipeline.decision.reason),
             failedPipeline.stageStatuses.size());
    for (const auto &stageStatus : failedPipeline.stageStatuses) {
      LogError("TRACKING_V3_RUNTIME_FAILURE_STAGE frameId={} stage={} status={}",
               failedPipeline.frameId, static_cast<int>(stageStatus.stage),
               static_cast<int>(stageStatus.status));
    }
    const auto &failureFrameSummaries =
        facade.defaultComponents().metricsSink().frameSummaries();
    if (!failureFrameSummaries.empty()) {
      const auto &lastSummary = failureFrameSummaries.back();
      LogError("TRACKING_V3_RUNTIME_FAILURE_FRAME_SUMMARY frameId={} status={} accepted={} prior={} reference={} requestedReference={} selection={} refValid={} refSourceValid={} refOverlap={:.6f} supportsLargeUpdateRecovery={} selectedFromGuide={} coarseAttempted={} coarseUsed={} coarseSource={} coarseReference={} coarseRefFrame={} coarseResidual={:.6f} coarseCorr={} fineResidual={:.6f} fineOverlap={:.6f} fineCorr={} legacyIcpUsed={} legacyParticleReferenceUsed={} pclGicpUsed={} pclGicpRecoveryUsed={} pclGicpDecision={} decisionType={} decisionReason={} relocAttempted={} relocAccepted={} relocStage={}",
               lastSummary.frameId,
               static_cast<int>(lastSummary.status),
               lastSummary.event ==
                   aidite::slam::tracking_v3::TrackingMetricsEvent::FrameAccepted,
               static_cast<int>(lastSummary.priorSource),
               static_cast<int>(lastSummary.referenceSource),
               static_cast<int>(lastSummary.referenceRequestedSource),
               static_cast<int>(lastSummary.referenceSelectionKind),
               lastSummary.referenceValidCount,
               lastSummary.referenceSourceValidCount,
               lastSummary.referenceOverlap,
               lastSummary.referenceSupportsLargeUpdateRecovery,
               lastSummary.selectedFromGuideFrame,
               lastSummary.coarseAttempted,
               lastSummary.coarseUsed,
               static_cast<int>(lastSummary.coarseSource),
               static_cast<int>(lastSummary.coarseReferenceSource),
               lastSummary.coarseReferenceFrameId,
               lastSummary.coarseResidual,
               lastSummary.coarseCorrespondenceCount,
               lastSummary.residual,
               lastSummary.overlap,
               lastSummary.correspondenceCount,
               lastSummary.legacyIcpUsed,
               lastSummary.legacyParticleReferenceUsed,
               lastSummary.pclGicpUsed,
               lastSummary.pclGicpRecoveryUsed,
               lastSummary.pclGicpDecision,
               static_cast<int>(lastSummary.preRelocDecisionType),
               static_cast<int>(lastSummary.preRelocDecisionReason),
               lastSummary.relocAttempted,
               lastSummary.relocAccepted,
               static_cast<int>(lastSummary.relocFailureStage));
    }
    return static_cast<int>(runtimeResult.code);
  }

  const auto &poseSummary = poseProvider.summary();
  const auto &coarseSummary = coarseAligner.summary();
  const auto &pipelineRuntimeSummary = surfaceMapPipeline.runtimeSummary();
  const auto &trackingReferenceServiceStats = trackingReferenceService.stats();
  const auto &alignSummary = fineAligner.summary();
  const auto &validatorSummary = poseValidator.summary();
  const auto indexStats = pointMap.spatialIndexStats(false);
  std::size_t rawValidTotal = 0;
  std::size_t filteredValidTotal = 0;
  std::size_t islandRemovedTotal = 0;
  std::size_t islandComponentTotal = 0;
  std::size_t islandRemovedComponentTotal = 0;
  for (const auto &frame : frameInfos) {
    rawValidTotal += frame.rawValidCount;
    filteredValidTotal += frame.filteredValidCount;
    islandRemovedTotal += frame.islandRemovedCount;
    islandComponentTotal += frame.islandComponentCount;
    islandRemovedComponentTotal += frame.islandRemovedComponentCount;
  }
  const double retainedLoadSeconds =
      secondsBetween(smokeStartTime, framesLoadedTime);
  const double inputProducerLoadSeconds =
      prefetchSource ? prefetchSource->producerLoadSeconds()
                     : retainedLoadSeconds;
  const double inputConsumerWaitSeconds =
      prefetchSource ? prefetchSource->consumerWaitSeconds() : 0.0;
  const std::size_t inputPrefetchCapacity =
      prefetchSource ? prefetchSource->prefetchCapacity() : 0U;
  LogInfo("TRACKING_V3_SMOKE_INPUT_SOURCE mode={} retainedFrames={} loadedFrames={} prefetchCapacity={} producerLoadSec={:.3f} consumerWaitSec={:.3f}",
          inputSourceMode,
          retainInputFrames,
          frameInfos.size(),
          inputPrefetchCapacity,
          inputProducerLoadSeconds,
          inputConsumerWaitSeconds);
  LogInfo("TRACKING_V3_MOTION_PRIOR_TIMING_SUMMARY estimateCandidatesSec={:.3f} estimatePrimarySec={:.3f} estimateFromAnchorSec={:.3f} lkEstimateSec={:.3f} legacyParticleFallbackSec={:.3f} legacyParticleAttempts={} legacyParticleSuccess={} legacyParticleFailed={} legacyParticleFixedPointImageSec={:.3f} legacyParticleMovingPointImageSec={:.3f} legacyParticleTrackSec={:.3f} legacyParticleDataPrepareSec={:.3f} legacyParticleSeedSec={:.3f} legacyParticleRoughSearchSec={:.3f} legacyParticleRoughSelectSec={:.3f} legacyParticleResampleGenerateSec={:.3f} legacyParticleResampleSearchSec={:.3f} legacyParticleResampleSelectSec={:.3f} legacyParticleFineSearchSec={:.3f} legacyParticleFinalSelectSec={:.3f} constantVelocityFallbackSec={:.3f} centroidFallbackSec={:.3f} retainFrameSec={:.3f} centroidComputeSec={:.3f} notifyAcceptedSec={:.3f}",
          poseSummary.estimateCandidatesSeconds,
          poseSummary.estimatePrimarySeconds,
          poseSummary.estimateFromAnchorSeconds,
          poseSummary.lkEstimateSeconds,
          poseSummary.legacyParticleFallbackSeconds,
          poseSummary.legacyParticleAttemptCount,
          poseSummary.legacyParticleSuccessCount,
          poseSummary.legacyParticleFailedCount,
          poseSummary.legacyParticleFixedPointImageSeconds,
          poseSummary.legacyParticleMovingPointImageSeconds,
          poseSummary.legacyParticleTrackSeconds,
          poseSummary.legacyParticleDataPrepareSeconds,
          poseSummary.legacyParticleSeedSeconds,
          poseSummary.legacyParticleRoughSearchSeconds,
          poseSummary.legacyParticleRoughSelectSeconds,
          poseSummary.legacyParticleResampleGenerateSeconds,
          poseSummary.legacyParticleResampleSearchSeconds,
          poseSummary.legacyParticleResampleSelectSeconds,
          poseSummary.legacyParticleFineSearchSeconds,
          poseSummary.legacyParticleFinalSelectSeconds,
          poseSummary.constantVelocityFallbackSeconds,
          poseSummary.centroidFallbackSeconds,
          poseSummary.retainFrameSeconds,
          poseSummary.centroidComputeSeconds,
          poseSummary.notifyAcceptedSeconds);
  LogInfo("TRACKING_V3_SURFACE_MAP_RUNTIME_SUMMARY loadedFrames={} processedFrames={} sourceFrames={} sourceExhausted={} sourceFailures={} frameStatus={} frameCompleted={} historySize={} schedulerEvents={} mapFrames={} mapVertices={} poseMode={} poseFrames={} poseLk={} poseOrdered={} poseParticle={} poseTrackingOnly={} poseConstantVelocity={} poseCentroid={} poseRejectedMotion={} poseFailed={} poseLastResidual={:.3f} poseLastConfidence={:.3f} poseLastParticleResidual={:.3f} alignFrames={} alignBootstrap={} alignIcp={} alignFailed={} alignInitialFallback={} alignLargeUpdateReject={} alignGroundedLargeUpdateRecovery={} alignPointToPlaneCandidate={} alignPointToPlane={} alignPointToPointFallback={} alignInitialGeometryFastAcceptCandidate={} alignInitialGeometryFastAccept={} alignInitialGeometryFastAcceptRejected={} alignCoarseInitialGeometryFastAcceptCandidate={} alignCoarseInitialGeometryFastAccept={} alignCoarseInitialGeometryFastAcceptRejected={} alignOrderedReferenceIcpCandidate={} alignOrderedReferenceIcp={} alignOrderedReferenceIcpFailed={} alignOrderedReferenceIcpSkippedNonPreferred={} alignLegacyProjectiveCandidate={} alignLegacyProjective={} alignLegacyProjectiveFallback={} alignLegacyProjectiveFailed={} alignLegacyIcpCandidate={} alignLegacyIcp={} alignLegacyIcpFailed={} alignLegacyParticleReferenceCandidate={} alignLegacyParticleReference={} alignLegacyParticleReferenceFailed={} alignLegacyParticleReferenceLastResidual={:.3f} alignPclGicpCandidate={} alignPclGicp={} alignPclGicpRecovery={} alignPclGicpFallback={} alignPclGicpFailed={} alignPclGicpRejectDisabled={} alignPclGicpRejectResidual={} alignPclGicpRejectPoseUpdate={} alignPclGicpRejectUpdateGrowth={} alignPclGicpRejectOverlap={} alignPclGicpRejectCorr={} alignPclGicpInternalUnavailable={} alignPclGicpRejectUngrounded={} alignLastResidual={:.3f} alignLastOverlap={:.3f} alignLastCorr={} alignLastIter={} alignTotalSec={:.3f} alignCollectSec={:.3f} alignReferenceSelectSec={:.3f} alignInitialGeometrySec={:.3f} alignOrderedReferenceIcpSec={:.3f} alignOrderedReferenceIcpPrepareSec={:.3f} alignOrderedReferenceIcpAccessSec={:.3f} alignOrderedReferenceIcpSampleSec={:.3f} alignOrderedReferenceIcpReferencePixelSec={:.3f} alignOrderedReferenceIcpCollectSec={:.3f} alignOrderedReferenceIcpTrimSec={:.3f} alignOrderedReferenceIcpSolveSec={:.3f} alignOrderedReferenceIcpResidualSec={:.3f} alignLegacyProjectiveSec={:.3f} alignLegacyIcpSec={:.3f} alignLegacyIcpFixedPointImageSec={:.3f} alignLegacyIcpMovingPointImageSec={:.3f} alignLegacyIcpCoreSec={:.3f} alignLegacyIcpResultReadSec={:.3f} alignCompetingSec={:.3f}",
          frameInfos.size(), runtimeSummary.facadeSummary.processedFrameCount,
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
          poseSummary.legacyParticleFallbackFrameCount,
          poseSummary.trackingOnlyPriorChainFrameCount,
          poseSummary.constantVelocityFallbackFrameCount,
          poseSummary.centroidFallbackFrameCount,
          poseSummary.rejectedMotionFrameCount,
          poseSummary.failedFrameCount,
          poseSummary.lastResidual, poseSummary.lastConfidence,
          poseSummary.lastParticleResidual,
          alignSummary.alignmentCount, alignSummary.bootstrapCount,
          alignSummary.refinedCount, alignSummary.failedCount,
          alignSummary.initialPoseFallbackCount,
          alignSummary.rejectedLargeUpdateCount,
          alignSummary.groundedLargeUpdateRecoveryCount,
          alignSummary.pointToPlaneCandidateCount,
          alignSummary.pointToPlaneCount,
          alignSummary.pointToPointFallbackCount,
          alignSummary.initialGeometryFastAcceptCandidateCount,
          alignSummary.initialGeometryFastAcceptCount,
          alignSummary.initialGeometryFastAcceptRejectedCount,
          alignSummary.coarseInitialGeometryFastAcceptCandidateCount,
          alignSummary.coarseInitialGeometryFastAcceptCount,
          alignSummary.coarseInitialGeometryFastAcceptRejectedCount,
          alignSummary.orderedReferenceIcpCandidateCount,
          alignSummary.orderedReferenceIcpCount,
          alignSummary.orderedReferenceIcpFailedCount,
          alignSummary.orderedReferenceIcpSkippedNonPreferredCount,
          alignSummary.legacyProjectiveCandidateCount,
          alignSummary.legacyProjectiveCount,
          alignSummary.legacyProjectiveFallbackCount,
          alignSummary.legacyProjectiveFailedCount,
          alignSummary.legacyIcpCandidateCount,
          alignSummary.legacyIcpCount,
          alignSummary.legacyIcpFailedCount,
          alignSummary.legacyParticleReferenceCandidateCount,
          alignSummary.legacyParticleReferenceCount,
          alignSummary.legacyParticleReferenceFailedCount,
          alignSummary.lastLegacyParticleReferenceResidual,
          alignSummary.pclGicpCandidateCount,
          alignSummary.pclGicpCount,
          alignSummary.pclGicpRecoveryCount,
          alignSummary.pclGicpFallbackCount,
          alignSummary.pclGicpFailedCount,
          alignSummary.pclGicpRejectedDisabledCount,
          alignSummary.pclGicpRejectedResidualCount,
          alignSummary.pclGicpRejectedPoseUpdateCount,
          alignSummary.pclGicpRejectedUpdateGrowthCount,
          alignSummary.pclGicpRejectedOverlapCount,
          alignSummary.pclGicpRejectedCorrespondenceCount,
          alignSummary.pclGicpInternalUnavailableCount,
          alignSummary.pclGicpRejectedUngroundedCount,
          alignSummary.lastResidual, alignSummary.lastOverlap,
          alignSummary.lastCorrespondenceCount, alignSummary.lastIterationCount,
          alignSummary.totalAlignSeconds,
          alignSummary.collectFramePointsSeconds,
          alignSummary.orderedReferenceSelectionSeconds,
          alignSummary.initialGeometrySeconds,
          alignSummary.orderedReferenceIcpSeconds,
          alignSummary.orderedReferenceIcpPrepareSeconds,
          alignSummary.orderedReferenceIcpAccessSeconds,
          alignSummary.orderedReferenceIcpSampleSeconds,
          alignSummary.orderedReferenceIcpReferencePixelSeconds,
          alignSummary.orderedReferenceIcpCollectSeconds,
          alignSummary.orderedReferenceIcpTrimSeconds,
          alignSummary.orderedReferenceIcpSolveSeconds,
          alignSummary.orderedReferenceIcpResidualSeconds,
          alignSummary.legacyProjectiveSeconds,
          alignSummary.legacyIcpSeconds,
          alignSummary.legacyIcpFixedPointImageSeconds,
          alignSummary.legacyIcpMovingPointImageSeconds,
          alignSummary.legacyIcpCoreSeconds,
          alignSummary.legacyIcpResultReadSeconds,
          alignSummary.competingRefinementSeconds);
  LogInfo("TRACKING_V3_COARSE_ALIGNER_SUMMARY source=LegacyRaycastParticle attempts={} success={} failed={} skippedInput={} lastResidual={:.3f} lastSupport={} lastReferenceSource={} lastReferenceFrameId={} predictedPoseSearchCenterCount={} particleFallbackPredictedPoseSearchCenterSkipped={} nonContiguousParticleFallbackPredictedPoseSearchCenterSkipped={} lastPredictedPoseSource={} lastPredictedPoseStepMm={:.3f} lastPredictedPoseStepDeg={:.3f} totalSec={:.3f} buildPointImageSec={:.3f} particleTrackSec={:.3f} particleDataPrepareSec={:.3f} particleSeedSec={:.3f} particleRoughSearchSec={:.3f} particleRoughSelectSec={:.3f} particleResampleGenerateSec={:.3f} particleResampleSearchSec={:.3f} particleResampleSelectSec={:.3f} particleFineSearchSec={:.3f} particleFinalSelectSec={:.3f} lastParticleMovingSamples={} lastParticleInitial={} lastParticleRoughSelected={} lastParticleResample={} lastParticleResampleSelected={} lastParticleFine={}",
          coarseSummary.attemptCount,
          coarseSummary.successCount,
          coarseSummary.failedCount,
          coarseSummary.skippedInputCount,
          coarseSummary.lastResidual,
          coarseSummary.lastSupportCount,
          static_cast<int>(coarseSummary.lastReferenceSource),
          coarseSummary.lastReferenceFrameId,
          coarseSummary.predictedPoseSearchCenterCount,
          coarseSummary.particleFallbackPredictedPoseSearchCenterSkipCount,
          coarseSummary
              .nonContiguousParticleFallbackPredictedPoseSearchCenterSkipCount,
          static_cast<int>(coarseSummary.lastPredictedPoseSource),
          coarseSummary.lastPredictedPoseStepMm,
          coarseSummary.lastPredictedPoseStepRad * 57.2957795130823208768,
          coarseSummary.totalAlignSeconds,
          coarseSummary.buildPointImageSeconds,
          coarseSummary.particleTrackSeconds,
          coarseSummary.particleDataPrepareSeconds,
          coarseSummary.particleSeedSeconds,
          coarseSummary.particleRoughSearchSeconds,
          coarseSummary.particleRoughSelectSeconds,
          coarseSummary.particleResampleGenerateSeconds,
          coarseSummary.particleResampleSearchSeconds,
          coarseSummary.particleResampleSelectSeconds,
          coarseSummary.particleFineSearchSeconds,
          coarseSummary.particleFinalSelectSeconds,
          coarseSummary.lastParticleMovingSampleCount,
          coarseSummary.lastParticleInitialCount,
          coarseSummary.lastParticleRoughSelectedCount,
          coarseSummary.lastParticleResampleCount,
          coarseSummary.lastParticleResampleSelectedCount,
          coarseSummary.lastParticleFineCount);
  LogInfo("TRACKING_V3_PIPELINE_RUNTIME_SUMMARY frames={} referenceBuilds={} coarseCalls={} fineCalls={} validationCalls={} mapUpdates={} retainedSnapshots={} lostRecoveryFrames={} lostRecoveryEscalationsAllowed={} lostRecoveryEscalationsSuppressed={} featureRelocAttemptsAllowed={} featureRelocAttemptsSuppressed={} featureRelocAttemptsDeferred={} lostRecoveryLightweightSkipped={} lostRecoveryLightweightReacquisitionAllowed={} lostRecoveryLightweightLegacyIcpSuppressed={} pendingRecoveryConfirmationPrioritized={} pendingRecoveryConfirmationShortCircuit={} pendingRecoveryConfirmationFallbackToPrimary={} acceptedOrderedPrimaryPriorHypothesisSuppressed={} legacyIcpRescuePriorHypothesisSuppressed={} particlePriorRetryLegacyIcpSuppressed={} rescuePriorHypothesisLegacyIcpSuppressed={} particlePriorRetryOrderedIcpSuppressed={} rescuePriorHypothesisOrderedIcpSuppressed={} totalSec={:.3f} preprocessSec={:.3f} qualitySec={:.3f} motionPriorSec={:.3f} referenceSec={:.3f} coarseSec={:.3f} initializerSec={:.3f} fineSec={:.3f} validationSec={:.3f} relocSec={:.3f} stateCommitSec={:.3f} mapUpdateSec={:.3f} retainSnapshotSec={:.3f} motionPriorNotifySec={:.3f} schedulerSec={:.3f} metricsSec={:.3f} publishSec={:.3f}",
          pipelineRuntimeSummary.processCount,
          pipelineRuntimeSummary.referenceBuildCount,
          pipelineRuntimeSummary.coarseAlignCount,
          pipelineRuntimeSummary.fineAlignCount,
          pipelineRuntimeSummary.validationCount,
          pipelineRuntimeSummary.mapUpdateCount,
          pipelineRuntimeSummary.retainedSnapshotCount,
          pipelineRuntimeSummary.lostRecoveryEpisodeFrameCount,
          pipelineRuntimeSummary.lostRecoveryEscalationAllowedCount,
          pipelineRuntimeSummary.lostRecoveryEscalationSuppressedCount,
          pipelineRuntimeSummary.featureRelocAttemptAllowedCount,
          pipelineRuntimeSummary.featureRelocAttemptSuppressedCount,
          pipelineRuntimeSummary.featureRelocAttemptDeferredCount,
          pipelineRuntimeSummary.lostRecoveryLightweightSkippedCount,
          pipelineRuntimeSummary.lostRecoveryLightweightReacquisitionAllowedCount,
          pipelineRuntimeSummary.lostRecoveryLightweightLegacyIcpSuppressedCount,
          pipelineRuntimeSummary.pendingRecoveryConfirmationPrioritizedCount,
          pipelineRuntimeSummary.pendingRecoveryConfirmationShortCircuitCount,
          pipelineRuntimeSummary.pendingRecoveryConfirmationFallbackToPrimaryCount,
          pipelineRuntimeSummary.acceptedOrderedPrimaryPriorHypothesisSuppressedCount,
          pipelineRuntimeSummary.legacyIcpRescuePriorHypothesisSuppressedCount,
          pipelineRuntimeSummary.particlePriorRetryLegacyIcpSuppressedCount,
          pipelineRuntimeSummary.rescuePriorHypothesisLegacyIcpSuppressedCount,
          pipelineRuntimeSummary.particlePriorRetryOrderedIcpSuppressedCount,
          pipelineRuntimeSummary.rescuePriorHypothesisOrderedIcpSuppressedCount,
          pipelineRuntimeSummary.totalProcessSeconds,
          pipelineRuntimeSummary.preprocessSeconds,
          pipelineRuntimeSummary.frameQualitySeconds,
          pipelineRuntimeSummary.motionPriorSeconds,
          pipelineRuntimeSummary.referenceSeconds,
          pipelineRuntimeSummary.coarseSeconds,
          pipelineRuntimeSummary.initializerSeconds,
          pipelineRuntimeSummary.fineAlignSeconds,
          pipelineRuntimeSummary.validationSeconds,
          pipelineRuntimeSummary.relocSeconds,
          pipelineRuntimeSummary.stateCommitSeconds,
          pipelineRuntimeSummary.mapUpdateSeconds,
          pipelineRuntimeSummary.retainSnapshotSeconds,
          pipelineRuntimeSummary.motionPriorNotifySeconds,
          pipelineRuntimeSummary.schedulerSeconds,
          pipelineRuntimeSummary.metricsSeconds,
          pipelineRuntimeSummary.publishSeconds);
  LogInfo("TRACKING_V3_REFERENCE_MAP_SERVICE_SUMMARY backend={} updateAcceptedFrames={} trackingOnlyUpdates={} compatibilityUpdates={} pointMapUpdateAttempts={} pointMapUpdateSuccess={} pointMapUpdateSkipped={} trackingMapUpdateAttempts={} trackingMapUpdateSuccess={} trackingMapUpdateSkipped={} finalFusionHotPathAttempts={} finalFusionHotPathSuccess={} finalFusionHotPathSkipped={} acquireReferences={} trackingReferenceAcquireSuccess={} pointMapFallbackAcquireSuccess={} bootstrapReferenceAcquire={} extractFinalMeshes={} extractTrackingMapAttempts={} extractTrackingMapSuccess={} extractFallbackAttempts={} extractFallbackSuccess={} finalMeshJournalFrames={} finalMeshJournalFlushAttempts={} finalMeshJournalFlushSuccess={} finalMeshJournalFlushSkipped={} nativeReferenceCacheHits={} nativeReferenceReplayAttempts={} nativeReferenceReplaySuccess={} nativeReferenceReplaySkipped={} nativeReferenceReplayFrames={} residentReferenceAttempts={} residentReferenceSuccess={} residentReferenceFallback={} residentReferenceValid={} updateAcceptedSec={:.3f} pointMapUpdateSec={:.3f} trackingMapUpdateSec={:.3f} finalFusionHotPathSec={:.3f} acquireReferenceSec={:.3f} trackingReferenceAcquireSec={:.3f} pointMapFallbackAcquireSec={:.3f} residentReferenceSec={:.3f} extractFinalMeshSec={:.3f} extractTrackingMapSec={:.3f} extractFallbackSec={:.3f} finalMeshJournalFlushSec={:.3f} nativeReferenceReplaySec={:.3f}",
          static_cast<int>(trackingReferenceServiceStats.backendKind),
          trackingReferenceServiceStats.updateAcceptedFrameCount,
          trackingReferenceServiceStats.trackingReferenceOnlyUpdateCount,
          trackingReferenceServiceStats.compatibilitySurfaceMapUpdateCount,
          trackingReferenceServiceStats.pointMapUpdateAttemptCount,
          trackingReferenceServiceStats.pointMapUpdateSuccessCount,
          trackingReferenceServiceStats.pointMapUpdateSkippedCount,
          trackingReferenceServiceStats.trackingMapUpdateAttemptCount,
          trackingReferenceServiceStats.trackingMapUpdateSuccessCount,
          trackingReferenceServiceStats.trackingMapUpdateSkippedCount,
          trackingReferenceServiceStats.finalFusionHotPathUpdateAttemptCount,
          trackingReferenceServiceStats.finalFusionHotPathUpdateSuccessCount,
          trackingReferenceServiceStats.finalFusionHotPathUpdateSkippedCount,
          trackingReferenceServiceStats.acquireReferenceCount,
          trackingReferenceServiceStats.trackingReferenceAcquireSuccessCount,
          trackingReferenceServiceStats.pointMapFallbackAcquireSuccessCount,
          trackingReferenceServiceStats.bootstrapReferenceAcquireCount,
          trackingReferenceServiceStats.extractFinalMeshCount,
          trackingReferenceServiceStats.extractFinalMeshTrackingMapAttemptCount,
          trackingReferenceServiceStats.extractFinalMeshTrackingMapSuccessCount,
          trackingReferenceServiceStats.extractFinalMeshFallbackAttemptCount,
          trackingReferenceServiceStats.extractFinalMeshFallbackSuccessCount,
          trackingReferenceServiceStats.finalMeshJournalFrameCount,
          trackingReferenceServiceStats.finalMeshJournalFlushAttemptCount,
          trackingReferenceServiceStats.finalMeshJournalFlushSuccessCount,
          trackingReferenceServiceStats.finalMeshJournalFlushSkippedCount,
          trackingReferenceServiceStats.nativeReferenceCacheHitCount,
          trackingReferenceServiceStats.nativeReferenceJournalReplayAttemptCount,
          trackingReferenceServiceStats.nativeReferenceJournalReplaySuccessCount,
          trackingReferenceServiceStats.nativeReferenceJournalReplaySkippedCount,
          trackingReferenceServiceStats.nativeReferenceJournalReplayFrameCount,
          trackingReferenceServiceStats.residentReferenceAttemptCount,
          trackingReferenceServiceStats.residentReferenceSuccessCount,
          trackingReferenceServiceStats.residentReferenceFallbackCount,
          trackingReferenceServiceStats.residentReferenceValidCount,
          trackingReferenceServiceStats.updateAcceptedFrameSeconds,
          trackingReferenceServiceStats.pointMapUpdateSeconds,
          trackingReferenceServiceStats.trackingMapUpdateSeconds,
          trackingReferenceServiceStats.finalFusionHotPathUpdateSeconds,
          trackingReferenceServiceStats.acquireReferenceSeconds,
          trackingReferenceServiceStats.trackingReferenceAcquireSeconds,
          trackingReferenceServiceStats.pointMapFallbackAcquireSeconds,
          trackingReferenceServiceStats.residentReferenceSeconds,
          trackingReferenceServiceStats.extractFinalMeshSeconds,
          trackingReferenceServiceStats.extractFinalMeshTrackingMapSeconds,
          trackingReferenceServiceStats.extractFinalMeshFallbackSeconds,
          trackingReferenceServiceStats.finalMeshJournalFlushSeconds,
          trackingReferenceServiceStats.nativeReferenceJournalReplaySeconds);
  constexpr std::size_t kPrimaryCoarseIndex = 0;
  constexpr std::size_t kTsdfRetryCoarseIndex = 1;
  constexpr std::size_t kParticlePriorRetryCoarseIndex = 2;
  constexpr std::size_t kLegacyIcpRescueCoarseIndex = 3;
  constexpr std::size_t kAcceptedProbeCoarseIndex = 4;
  constexpr std::size_t kProvisionalRecoveryCoarseIndex = 5;
  LogInfo("TRACKING_V3_PIPELINE_COARSE_ATTEMPT_SUMMARY total={} deferred={} primaryAttempts={} primarySuccess={} primaryFailure={} tsdfRetryAttempts={} tsdfRetrySuccess={} tsdfRetryFailure={} particlePriorRetryAttempts={} particlePriorRetrySuccess={} particlePriorRetryFailure={} legacyIcpRescueAttempts={} legacyIcpRescueSuccess={} legacyIcpRescueFailure={} acceptedProbeAttempts={} acceptedProbeSuccess={} acceptedProbeFailure={} provisionalRecoveryAttempts={} provisionalRecoverySuccess={} provisionalRecoveryFailure={} lowObservableParticlePending={}",
          pipelineRuntimeSummary.coarseAlignCount,
          pipelineRuntimeSummary.coarseDeferredCount,
          pipelineRuntimeSummary.coarseAttemptCountByKind[kPrimaryCoarseIndex],
          pipelineRuntimeSummary
              .coarseAttemptSuccessCountByKind[kPrimaryCoarseIndex],
          pipelineRuntimeSummary
              .coarseAttemptFailureCountByKind[kPrimaryCoarseIndex],
          pipelineRuntimeSummary.coarseAttemptCountByKind[kTsdfRetryCoarseIndex],
          pipelineRuntimeSummary
              .coarseAttemptSuccessCountByKind[kTsdfRetryCoarseIndex],
          pipelineRuntimeSummary
              .coarseAttemptFailureCountByKind[kTsdfRetryCoarseIndex],
          pipelineRuntimeSummary
              .coarseAttemptCountByKind[kParticlePriorRetryCoarseIndex],
          pipelineRuntimeSummary
              .coarseAttemptSuccessCountByKind[kParticlePriorRetryCoarseIndex],
          pipelineRuntimeSummary
              .coarseAttemptFailureCountByKind[kParticlePriorRetryCoarseIndex],
          pipelineRuntimeSummary
              .coarseAttemptCountByKind[kLegacyIcpRescueCoarseIndex],
          pipelineRuntimeSummary
              .coarseAttemptSuccessCountByKind[kLegacyIcpRescueCoarseIndex],
          pipelineRuntimeSummary
              .coarseAttemptFailureCountByKind[kLegacyIcpRescueCoarseIndex],
          pipelineRuntimeSummary
              .coarseAttemptCountByKind[kAcceptedProbeCoarseIndex],
          pipelineRuntimeSummary
              .coarseAttemptSuccessCountByKind[kAcceptedProbeCoarseIndex],
          pipelineRuntimeSummary
              .coarseAttemptFailureCountByKind[kAcceptedProbeCoarseIndex],
          pipelineRuntimeSummary
              .coarseAttemptCountByKind[kProvisionalRecoveryCoarseIndex],
          pipelineRuntimeSummary
              .coarseAttemptSuccessCountByKind[kProvisionalRecoveryCoarseIndex],
          pipelineRuntimeSummary
              .coarseAttemptFailureCountByKind[kProvisionalRecoveryCoarseIndex],
          pipelineRuntimeSummary
              .primaryCoarseArbiterLowObservableParticlePendingCount);
  LogInfo("TRACKING_V3_PIPELINE_COARSE_ATTEMPT_TIMING primarySec={:.3f} tsdfRetrySec={:.3f} particlePriorRetrySec={:.3f} legacyIcpRescueSec={:.3f} acceptedProbeSec={:.3f} provisionalRecoverySec={:.3f}",
          pipelineRuntimeSummary
              .coarseAttemptSecondsByKind[kPrimaryCoarseIndex],
          pipelineRuntimeSummary
              .coarseAttemptSecondsByKind[kTsdfRetryCoarseIndex],
          pipelineRuntimeSummary
              .coarseAttemptSecondsByKind[kParticlePriorRetryCoarseIndex],
          pipelineRuntimeSummary
              .coarseAttemptSecondsByKind[kLegacyIcpRescueCoarseIndex],
          pipelineRuntimeSummary
              .coarseAttemptSecondsByKind[kAcceptedProbeCoarseIndex],
          pipelineRuntimeSummary
              .coarseAttemptSecondsByKind[kProvisionalRecoveryCoarseIndex]);
  constexpr double kRadToDeg = 57.2957795130823208768;
  const double primaryCoarseAvgDeltaMm =
      pipelineRuntimeSummary.primaryCoarsePriorComparisonCount > 0
          ? pipelineRuntimeSummary.primaryCoarseVsPriorTranslationSumMm /
                static_cast<double>(
                    pipelineRuntimeSummary.primaryCoarsePriorComparisonCount)
          : 0.0;
  const double primaryCoarseAvgDeltaDeg =
      pipelineRuntimeSummary.primaryCoarsePriorComparisonCount > 0
          ? pipelineRuntimeSummary.primaryCoarseVsPriorRotationSumRad *
                kRadToDeg /
                static_cast<double>(
                    pipelineRuntimeSummary.primaryCoarsePriorComparisonCount)
          : 0.0;
  const double primaryCoarseAcceptedAvgDeltaMm =
      pipelineRuntimeSummary.primaryCoarseSelectedAcceptedComparisonCount > 0
          ? pipelineRuntimeSummary
                    .primaryCoarseSelectedAcceptedTranslationSumMm /
                static_cast<double>(
                    pipelineRuntimeSummary
                        .primaryCoarseSelectedAcceptedComparisonCount)
          : 0.0;
  const double primaryCoarseAcceptedAvgDeltaDeg =
      pipelineRuntimeSummary.primaryCoarseSelectedAcceptedComparisonCount > 0
          ? pipelineRuntimeSummary.primaryCoarseSelectedAcceptedRotationSumRad *
                kRadToDeg /
                static_cast<double>(
                    pipelineRuntimeSummary
                        .primaryCoarseSelectedAcceptedComparisonCount)
          : 0.0;
  LogInfo("TRACKING_V3_PRIMARY_COARSE_PRIOR_SUMMARY compared={} noComparablePrior={} coarseSelected={} coarseSelectedAccepted={} coarseSelectedRejected={} coarseSelectedOrderedIcpUsed={} coarseSelectedLegacyIcpUsed={} coarseSelectedLegacyIcpFailed={} within0p5mm1deg={} within1mm2deg={} over2mm5deg={} avgDeltaMm={:.3f} avgDeltaDeg={:.3f} maxDeltaMm={:.3f} maxDeltaDeg={:.3f} acceptedCompared={} acceptedWithin0p5mm1deg={} acceptedWithin1mm2deg={} acceptedOver2mm5deg={} acceptedAvgDeltaMm={:.3f} acceptedAvgDeltaDeg={:.3f} acceptedMaxDeltaMm={:.3f} acceptedMaxDeltaDeg={:.3f}",
          pipelineRuntimeSummary.primaryCoarsePriorComparisonCount,
          pipelineRuntimeSummary.primaryCoarseNoComparablePriorCount,
          pipelineRuntimeSummary.primaryCoarseSelectedCount,
          pipelineRuntimeSummary.primaryCoarseSelectedAcceptedCount,
          pipelineRuntimeSummary.primaryCoarseSelectedRejectedCount,
          pipelineRuntimeSummary.primaryCoarseSelectedOrderedIcpUsedCount,
          pipelineRuntimeSummary.primaryCoarseSelectedLegacyIcpUsedCount,
          pipelineRuntimeSummary.primaryCoarseSelectedLegacyIcpFailedCount,
          pipelineRuntimeSummary
              .primaryCoarseVsPriorWithinHalfMmOneDegCount,
          pipelineRuntimeSummary.primaryCoarseVsPriorWithinOneMmTwoDegCount,
          pipelineRuntimeSummary.primaryCoarseVsPriorOverTwoMmFiveDegCount,
          primaryCoarseAvgDeltaMm,
          primaryCoarseAvgDeltaDeg,
          pipelineRuntimeSummary.primaryCoarseVsPriorTranslationMaxMm,
          pipelineRuntimeSummary.primaryCoarseVsPriorRotationMaxRad *
              kRadToDeg,
          pipelineRuntimeSummary.primaryCoarseSelectedAcceptedComparisonCount,
          pipelineRuntimeSummary
              .primaryCoarseSelectedAcceptedWithinHalfMmOneDegCount,
          pipelineRuntimeSummary
              .primaryCoarseSelectedAcceptedWithinOneMmTwoDegCount,
          pipelineRuntimeSummary
              .primaryCoarseSelectedAcceptedOverTwoMmFiveDegCount,
          primaryCoarseAcceptedAvgDeltaMm,
          primaryCoarseAcceptedAvgDeltaDeg,
          pipelineRuntimeSummary
              .primaryCoarseSelectedAcceptedTranslationMaxMm,
          pipelineRuntimeSummary.primaryCoarseSelectedAcceptedRotationMaxRad *
              kRadToDeg);
  LogInfo("TRACKING_V3_PRIMARY_COARSE_ARBITER_SUMMARY enabled={} considered={} bypassed={} noComparablePrior={} nonCvPrior={} largeStepRejected={} lowReferenceRejected={} bypassAccepted={} bypassRecoverable={} bypassDropped={} bypassBefore16Accepted={} bypassBefore32Accepted={} bypassAfter32Accepted={} priorHypothesisSuppressed={} maxCvStepMm=1.000 maxCvStepDeg=2.000 minReferenceCoverage={:.6f}",
          pipelineOptions.enablePrimaryCoarseArbiter,
          pipelineRuntimeSummary.primaryCoarseArbiterConsideredCount,
          pipelineRuntimeSummary.primaryCoarseArbiterBypassCount,
          pipelineRuntimeSummary.primaryCoarseArbiterNoComparablePriorCount,
          pipelineRuntimeSummary.primaryCoarseArbiterNonCvPriorCount,
          pipelineRuntimeSummary.primaryCoarseArbiterLargeStepRejectCount,
          pipelineRuntimeSummary.primaryCoarseArbiterLowReferenceRejectCount,
          pipelineRuntimeSummary.primaryCoarseArbiterAcceptedCount,
          pipelineRuntimeSummary.primaryCoarseArbiterRecoverableCount,
          pipelineRuntimeSummary.primaryCoarseArbiterDroppedCount,
          pipelineRuntimeSummary
              .primaryCoarseArbiterBypassBefore16AcceptedCount,
          pipelineRuntimeSummary
              .primaryCoarseArbiterBypassBefore32AcceptedCount,
          pipelineRuntimeSummary
              .primaryCoarseArbiterBypassAfter32AcceptedCount,
          pipelineRuntimeSummary
              .primaryCoarseArbiterPriorHypothesisSuppressedCount,
          0.0075);
  LogInfo("TRACKING_V3_NATIVE_PRIMARY_INITIALIZER_SUMMARY enabled={} maxConsecutiveBypassAccepted={} considered={} bypassed={} noPrior={} lowReferenceRejected={} largeUpdateRejected={} consecutiveBypassRejected={} bypassAccepted={} bypassRecoverable={} bypassDropped={}",
          pipelineOptions.enableNativePrimaryInitializerArbiter,
          pipelineOptions.nativePrimaryInitializerMaxConsecutiveBypassAccepted,
          pipelineRuntimeSummary.nativePrimaryInitializerConsideredCount,
          pipelineRuntimeSummary.nativePrimaryInitializerBypassCount,
          pipelineRuntimeSummary.nativePrimaryInitializerNoPriorCount,
          pipelineRuntimeSummary.nativePrimaryInitializerLowReferenceRejectCount,
          pipelineRuntimeSummary.nativePrimaryInitializerLargeUpdateRejectCount,
          pipelineRuntimeSummary.nativePrimaryInitializerConsecutiveBypassRejectCount,
          pipelineRuntimeSummary.nativePrimaryInitializerAcceptedCount,
          pipelineRuntimeSummary.nativePrimaryInitializerRecoverableCount,
          pipelineRuntimeSummary.nativePrimaryInitializerDroppedCount);
  constexpr std::size_t kConstantVelocityPriorIndex = 2;
  constexpr std::size_t kSurfaceCorrespondencePriorIndex = 3;
  constexpr std::size_t kSurfaceCentroidPriorIndex = 4;
  const int primaryCoarseAcceptedCloseCount =
      pipelineRuntimeSummary
          .primaryCoarseSelectedAcceptedWithinOneMmTwoDegCount;
  const int primaryCoarseAcceptedLargeCount =
      pipelineRuntimeSummary
          .primaryCoarseSelectedAcceptedOverTwoMmFiveDegCount;
  const auto avgOrZero = [](double sum, int count) {
      return count > 0 ? sum / static_cast<double>(count) : 0.0;
  };
  LogInfo("TRACKING_V3_PRIMARY_COARSE_PRIOR_SIGNAL_SUMMARY closeCount={} closeCv={} closeSurfaceCorrespondence={} closeCentroid={} closeAvgConfidence={:.3f} closeAvgResidual={:.3f} closeAvgStepMm={:.3f} closeAvgStepDeg={:.3f} closeMaxStepMm={:.3f} closeMaxStepDeg={:.3f} largeCount={} largeCv={} largeSurfaceCorrespondence={} largeCentroid={} largeAvgConfidence={:.3f} largeAvgResidual={:.3f} largeAvgStepMm={:.3f} largeAvgStepDeg={:.3f} largeMaxStepMm={:.3f} largeMaxStepDeg={:.3f}",
          primaryCoarseAcceptedCloseCount,
          pipelineRuntimeSummary
              .primaryCoarseSelectedAcceptedCloseByPriorSource
                  [kConstantVelocityPriorIndex],
          pipelineRuntimeSummary
              .primaryCoarseSelectedAcceptedCloseByPriorSource
                  [kSurfaceCorrespondencePriorIndex],
          pipelineRuntimeSummary
              .primaryCoarseSelectedAcceptedCloseByPriorSource
                  [kSurfaceCentroidPriorIndex],
          avgOrZero(pipelineRuntimeSummary
                        .primaryCoarseSelectedAcceptedClosePriorConfidenceSum,
                    primaryCoarseAcceptedCloseCount),
          avgOrZero(pipelineRuntimeSummary
                        .primaryCoarseSelectedAcceptedClosePriorResidualSum,
                    primaryCoarseAcceptedCloseCount),
          avgOrZero(pipelineRuntimeSummary
                        .primaryCoarseSelectedAcceptedClosePriorStepSumMm,
                    primaryCoarseAcceptedCloseCount),
          avgOrZero(pipelineRuntimeSummary
                            .primaryCoarseSelectedAcceptedClosePriorStepRotSumRad *
                        kRadToDeg,
                    primaryCoarseAcceptedCloseCount),
          pipelineRuntimeSummary
              .primaryCoarseSelectedAcceptedClosePriorStepMaxMm,
          pipelineRuntimeSummary
              .primaryCoarseSelectedAcceptedClosePriorStepRotMaxRad *
              kRadToDeg,
          primaryCoarseAcceptedLargeCount,
          pipelineRuntimeSummary
              .primaryCoarseSelectedAcceptedLargeByPriorSource
                  [kConstantVelocityPriorIndex],
          pipelineRuntimeSummary
              .primaryCoarseSelectedAcceptedLargeByPriorSource
                  [kSurfaceCorrespondencePriorIndex],
          pipelineRuntimeSummary
              .primaryCoarseSelectedAcceptedLargeByPriorSource
                  [kSurfaceCentroidPriorIndex],
          avgOrZero(pipelineRuntimeSummary
                        .primaryCoarseSelectedAcceptedLargePriorConfidenceSum,
                    primaryCoarseAcceptedLargeCount),
          avgOrZero(pipelineRuntimeSummary
                        .primaryCoarseSelectedAcceptedLargePriorResidualSum,
                    primaryCoarseAcceptedLargeCount),
          avgOrZero(pipelineRuntimeSummary
                        .primaryCoarseSelectedAcceptedLargePriorStepSumMm,
                    primaryCoarseAcceptedLargeCount),
          avgOrZero(pipelineRuntimeSummary
                            .primaryCoarseSelectedAcceptedLargePriorStepRotSumRad *
                        kRadToDeg,
                    primaryCoarseAcceptedLargeCount),
          pipelineRuntimeSummary
              .primaryCoarseSelectedAcceptedLargePriorStepMaxMm,
          pipelineRuntimeSummary
              .primaryCoarseSelectedAcceptedLargePriorStepRotMaxRad *
              kRadToDeg);
  LogInfo("TRACKING_V3_PRIMARY_COARSE_PRIOR_ROUTE_SUMMARY closeCount={} closeOrderedIcpUsed={} closeLegacyIcpUsed={} closeLegacyIcpFailed={} largeCount={} largeOrderedIcpUsed={} largeLegacyIcpUsed={} largeLegacyIcpFailed={}",
          primaryCoarseAcceptedCloseCount,
          pipelineRuntimeSummary
              .primaryCoarseSelectedAcceptedCloseOrderedIcpUsedCount,
          pipelineRuntimeSummary
              .primaryCoarseSelectedAcceptedCloseLegacyIcpUsedCount,
          pipelineRuntimeSummary
              .primaryCoarseSelectedAcceptedCloseLegacyIcpFailedCount,
          primaryCoarseAcceptedLargeCount,
          pipelineRuntimeSummary
              .primaryCoarseSelectedAcceptedLargeOrderedIcpUsedCount,
          pipelineRuntimeSummary
              .primaryCoarseSelectedAcceptedLargeLegacyIcpUsedCount,
          pipelineRuntimeSummary
              .primaryCoarseSelectedAcceptedLargeLegacyIcpFailedCount);
  LogInfo("TRACKING_V3_PRIMARY_COARSE_PRIOR_REFINED_SUMMARY compared={} within0p5mm1deg={} within1mm2deg={} over2mm5deg={} closeOrderedIcpUsed={} closeLegacyIcpUsed={} largeOrderedIcpUsed={} largeLegacyIcpUsed={} avgDeltaMm={:.3f} avgDeltaDeg={:.3f} maxDeltaMm={:.3f} maxDeltaDeg={:.3f}",
          pipelineRuntimeSummary
              .primaryCoarseSelectedAcceptedPriorToRefinedComparisonCount,
          pipelineRuntimeSummary
              .primaryCoarseSelectedAcceptedPriorToRefinedWithinHalfMmOneDegCount,
          pipelineRuntimeSummary
              .primaryCoarseSelectedAcceptedPriorToRefinedWithinOneMmTwoDegCount,
          pipelineRuntimeSummary
              .primaryCoarseSelectedAcceptedPriorToRefinedOverTwoMmFiveDegCount,
          pipelineRuntimeSummary
              .primaryCoarseSelectedAcceptedPriorToRefinedCloseOrderedIcpUsedCount,
          pipelineRuntimeSummary
              .primaryCoarseSelectedAcceptedPriorToRefinedCloseLegacyIcpUsedCount,
          pipelineRuntimeSummary
              .primaryCoarseSelectedAcceptedPriorToRefinedLargeOrderedIcpUsedCount,
          pipelineRuntimeSummary
              .primaryCoarseSelectedAcceptedPriorToRefinedLargeLegacyIcpUsedCount,
          avgOrZero(pipelineRuntimeSummary
                        .primaryCoarseSelectedAcceptedPriorToRefinedTranslationSumMm,
                    pipelineRuntimeSummary
                        .primaryCoarseSelectedAcceptedPriorToRefinedComparisonCount),
          avgOrZero(pipelineRuntimeSummary
                            .primaryCoarseSelectedAcceptedPriorToRefinedRotationSumRad *
                        kRadToDeg,
                    pipelineRuntimeSummary
                        .primaryCoarseSelectedAcceptedPriorToRefinedComparisonCount),
          pipelineRuntimeSummary
              .primaryCoarseSelectedAcceptedPriorToRefinedTranslationMaxMm,
          pipelineRuntimeSummary
              .primaryCoarseSelectedAcceptedPriorToRefinedRotationMaxRad *
              kRadToDeg);
  const double primaryCoarseOrderedIcpAvgUpdateMm =
      pipelineRuntimeSummary
                  .primaryCoarseSelectedAcceptedOrderedIcpUpdateComparisonCount > 0
          ? pipelineRuntimeSummary
                    .primaryCoarseSelectedAcceptedOrderedIcpUpdateTranslationSumMm /
                static_cast<double>(
                    pipelineRuntimeSummary
                        .primaryCoarseSelectedAcceptedOrderedIcpUpdateComparisonCount)
          : 0.0;
  const double primaryCoarseOrderedIcpAvgUpdateDeg =
      pipelineRuntimeSummary
                  .primaryCoarseSelectedAcceptedOrderedIcpUpdateComparisonCount > 0
          ? pipelineRuntimeSummary
                        .primaryCoarseSelectedAcceptedOrderedIcpUpdateRotationSumRad *
                kRadToDeg /
                static_cast<double>(
                    pipelineRuntimeSummary
                        .primaryCoarseSelectedAcceptedOrderedIcpUpdateComparisonCount)
          : 0.0;
  const double primaryCoarseLegacyIcpAvgUpdateMm =
      pipelineRuntimeSummary
                  .primaryCoarseSelectedAcceptedLegacyIcpUpdateComparisonCount > 0
          ? pipelineRuntimeSummary
                    .primaryCoarseSelectedAcceptedLegacyIcpUpdateTranslationSumMm /
                static_cast<double>(
                    pipelineRuntimeSummary
                        .primaryCoarseSelectedAcceptedLegacyIcpUpdateComparisonCount)
          : 0.0;
  const double primaryCoarseLegacyIcpAvgUpdateDeg =
      pipelineRuntimeSummary
                  .primaryCoarseSelectedAcceptedLegacyIcpUpdateComparisonCount > 0
          ? pipelineRuntimeSummary
                        .primaryCoarseSelectedAcceptedLegacyIcpUpdateRotationSumRad *
                kRadToDeg /
                static_cast<double>(
                    pipelineRuntimeSummary
                        .primaryCoarseSelectedAcceptedLegacyIcpUpdateComparisonCount)
          : 0.0;
  LogInfo("TRACKING_V3_PRIMARY_COARSE_ACCEPTED_UPDATE_SUMMARY orderedCount={} orderedWithin0p5mm1deg={} orderedWithin1mm2deg={} orderedOver2mm5deg={} orderedAvgUpdateMm={:.3f} orderedAvgUpdateDeg={:.3f} orderedMaxUpdateMm={:.3f} orderedMaxUpdateDeg={:.3f} legacyCount={} legacyWithin0p5mm1deg={} legacyWithin1mm2deg={} legacyOver2mm5deg={} legacyAvgUpdateMm={:.3f} legacyAvgUpdateDeg={:.3f} legacyMaxUpdateMm={:.3f} legacyMaxUpdateDeg={:.3f}",
          pipelineRuntimeSummary
              .primaryCoarseSelectedAcceptedOrderedIcpUpdateComparisonCount,
          pipelineRuntimeSummary
              .primaryCoarseSelectedAcceptedOrderedIcpUpdateWithinHalfMmOneDegCount,
          pipelineRuntimeSummary
              .primaryCoarseSelectedAcceptedOrderedIcpUpdateWithinOneMmTwoDegCount,
          pipelineRuntimeSummary
              .primaryCoarseSelectedAcceptedOrderedIcpUpdateOverTwoMmFiveDegCount,
          primaryCoarseOrderedIcpAvgUpdateMm,
          primaryCoarseOrderedIcpAvgUpdateDeg,
          pipelineRuntimeSummary
              .primaryCoarseSelectedAcceptedOrderedIcpUpdateTranslationMaxMm,
          pipelineRuntimeSummary
              .primaryCoarseSelectedAcceptedOrderedIcpUpdateRotationMaxRad *
              kRadToDeg,
          pipelineRuntimeSummary
              .primaryCoarseSelectedAcceptedLegacyIcpUpdateComparisonCount,
          pipelineRuntimeSummary
              .primaryCoarseSelectedAcceptedLegacyIcpUpdateWithinHalfMmOneDegCount,
          pipelineRuntimeSummary
              .primaryCoarseSelectedAcceptedLegacyIcpUpdateWithinOneMmTwoDegCount,
          pipelineRuntimeSummary
              .primaryCoarseSelectedAcceptedLegacyIcpUpdateOverTwoMmFiveDegCount,
          primaryCoarseLegacyIcpAvgUpdateMm,
          primaryCoarseLegacyIcpAvgUpdateDeg,
          pipelineRuntimeSummary
              .primaryCoarseSelectedAcceptedLegacyIcpUpdateTranslationMaxMm,
          pipelineRuntimeSummary
              .primaryCoarseSelectedAcceptedLegacyIcpUpdateRotationMaxRad *
              kRadToDeg);
  LogInfo("TRACKING_V3_SURFACE_MAP_VALIDATION_SUMMARY evaluated={} accepted={} rejected={} bootstrapAccepted={} lowConfidence={} lowOverlap={} lowCorr={} highResidual={} largeJump={} staleAcceptedPoseRestart={} ungroundedReferenceLargeUpdate={} groundedReferenceLargeUpdate={} pclGicpRecoveryLargeUpdate={} lowFrameQuality={} lowFramePoints={} unstable={} lastDecision={} lastReason={} lastResidual={:.3f} lastOverlap={:.3f} lastCorr={} lastConfidence={:.3f} lastPoseUpdateMm={:.3f} lastPoseUpdateRad={:.6f} lastUngroundedReferenceStepFromLastAcceptedMm={:.3f} lastUngroundedReferenceStepFromLastAcceptedRad={:.6f} lastUngroundedReferenceFrameGap={} lastStaleAcceptedPoseStepFromLastAcceptedMm={:.3f} lastStaleAcceptedPoseStepFromLastAcceptedRad={:.6f} lastStaleAcceptedPoseFrameGap={} lastGroundedReferencePoseUpdateMm={:.3f} lastGroundedReferencePoseUpdateRad={:.6f} lastPclGicpRecoveryPoseUpdateMm={:.3f} lastPclGicpRecoveryPoseUpdateRad={:.6f} lastFrameValidPoints={} lastFrameValidRatio={:.6f}",
          validatorSummary.evaluatedCount,
          validatorSummary.acceptedCount,
          validatorSummary.rejectedCount,
          validatorSummary.bootstrapAcceptedCount,
          validatorSummary.lowConfidenceCount,
          validatorSummary.lowOverlapCount,
          validatorSummary.lowCorrespondenceCount,
          validatorSummary.highResidualCount,
          validatorSummary.largeJumpCount,
          validatorSummary.staleAcceptedPoseRestartCount,
          validatorSummary.ungroundedReferenceLargeUpdateCount,
          validatorSummary.groundedReferenceLargeUpdateCount,
          validatorSummary.pclGicpRecoveryLargeUpdateCount,
          validatorSummary.lowFrameQualityCount,
          validatorSummary.lowFramePointCount,
          validatorSummary.unstableAlignmentCount,
          static_cast<int>(validatorSummary.lastDecisionType),
          static_cast<int>(validatorSummary.lastReason),
          validatorSummary.lastResidual,
          validatorSummary.lastOverlap,
          validatorSummary.lastCorrespondenceCount,
          validatorSummary.lastConfidence,
          validatorSummary.lastPoseUpdateTranslationMm,
          validatorSummary.lastPoseUpdateRotationRad,
          validatorSummary.lastUngroundedReferenceStepFromLastAcceptedTranslationMm,
          validatorSummary.lastUngroundedReferenceStepFromLastAcceptedRotationRad,
          validatorSummary.lastUngroundedReferenceFrameGap,
          validatorSummary.lastStaleAcceptedPoseStepFromLastAcceptedTranslationMm,
          validatorSummary.lastStaleAcceptedPoseStepFromLastAcceptedRotationRad,
          validatorSummary.lastStaleAcceptedPoseFrameGap,
          validatorSummary.lastGroundedReferencePoseUpdateTranslationMm,
          validatorSummary.lastGroundedReferencePoseUpdateRotationRad,
          validatorSummary.lastPclGicpRecoveryPoseUpdateTranslationMm,
          validatorSummary.lastPclGicpRecoveryPoseUpdateRotationRad,
          validatorSummary.lastFrameValidPointCount,
          validatorSummary.lastFrameValidRatio);
  const auto &validatorOptions = poseValidator.options();
  LogInfo("TRACKING_V3_SURFACE_MAP_VALIDATION_OPTIONS minConfidence={:.3f} minOverlap={:.3f} minCorr={} minLargeStepCorr={} largeStepLowCorrTranslationMm={:.3f} largeStepLowCorrRotationRad={:.6f} maxResidualMm={:.3f} maxPoseUpdateMm={:.3f} maxPoseUpdateRad={:.6f} maxUngroundedReferencePoseUpdateMm={:.3f} maxUngroundedReferencePoseUpdateRad={:.6f} maxUngroundedReferenceStepFromLastAcceptedMm={:.3f} maxUngroundedReferenceStepFromLastAcceptedRad={:.6f} minUngroundedReferenceStepFromLastAcceptedFrameGap={} maxStaleAcceptedPoseStepFromLastAcceptedMm={:.3f} maxStaleAcceptedPoseStepFromLastAcceptedRad={:.6f} minStaleAcceptedPoseStepFromLastAcceptedFrameGap={} maxGroundedReferencePoseUpdateMm={:.3f} maxGroundedReferencePoseUpdateRad={:.6f} maxPclGicpRecoveryPoseUpdateMm={:.3f} maxPclGicpRecoveryPoseUpdateRad={:.6f} minFrameValidPoints={} minFrameValidRatio={:.6f} requireStableAlignment={} allowBootstrapWithoutGeometry={}",
          validatorOptions.minConfidence,
          validatorOptions.minOverlap,
          validatorOptions.minCorrespondenceCount,
          validatorOptions.minLargeStepCorrespondenceCount,
          validatorOptions.largeStepLowCorrespondenceTranslationMm,
          validatorOptions.largeStepLowCorrespondenceRotationRad,
          validatorOptions.maxResidualMm,
          validatorOptions.maxPoseUpdateTranslationMm,
          validatorOptions.maxPoseUpdateRotationRad,
          validatorOptions.maxUngroundedReferencePoseUpdateTranslationMm,
          validatorOptions.maxUngroundedReferencePoseUpdateRotationRad,
          validatorOptions.maxUngroundedReferenceStepFromLastAcceptedTranslationMm,
          validatorOptions.maxUngroundedReferenceStepFromLastAcceptedRotationRad,
          validatorOptions.minUngroundedReferenceStepFromLastAcceptedFrameGap,
          validatorOptions.maxStaleAcceptedPoseStepFromLastAcceptedTranslationMm,
          validatorOptions.maxStaleAcceptedPoseStepFromLastAcceptedRotationRad,
          validatorOptions.minStaleAcceptedPoseStepFromLastAcceptedFrameGap,
          validatorOptions.maxGroundedReferencePoseUpdateTranslationMm,
          validatorOptions.maxGroundedReferencePoseUpdateRotationRad,
          validatorOptions.maxPclGicpRecoveryPoseUpdateTranslationMm,
          validatorOptions.maxPclGicpRecoveryPoseUpdateRotationRad,
          validatorOptions.minFrameValidPointCount,
          validatorOptions.minFrameValidRatio,
          validatorOptions.requireStableAlignment,
          validatorOptions.allowBootstrapWithoutGeometry);
  LogInfo("TRACKING_V3_SURFACE_MAP_INDEX_SUMMARY backend=voxel voxelSizeMm={:.3f} indexedVertices={} voxels={} dirty={} nearestQueries={} nearestHits={} nearestCandidates={} avgCandidatesPerQuery={:.3f}",
          indexStats.voxelSizeMm,
          indexStats.indexedPointCount,
          indexStats.voxelCount,
          indexStats.dirty,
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
  const auto &frameSummaries =
      facade.defaultComponents().metricsSink().frameSummaries();
  const auto &committedHistoryRecords =
      facade.defaultComponents().history().records();
  if (WriteTrackingV3WorldPoseDiagnosticsCsv(
          frameInfos, committedHistoryRecords,
          kTrackingV3WorldPoseDiagnosticsCsv,
          kTrackingV3WorldPoseTextDump)) {
    LogInfo("TRACKING_V3_WORLD_POSE_OUTPUTS csv={} text={} rows={}",
            kTrackingV3WorldPoseDiagnosticsCsv,
            kTrackingV3WorldPoseTextDump,
            frameInfos.size());
  }
  if (WriteTrackingV3PoseDiagnosticsCsv(poseDiagnostics,
                                        frameSummaries,
                                        frameInfos,
                                        kTrackingV3PoseDiagnosticsCsv)) {
    LogInfo("TRACKING_V3_POSE_DIAGNOSTICS_CSV file={} rows={}",
            kTrackingV3PoseDiagnosticsCsv, poseDiagnostics.size());
  }
  const auto &referenceDiagnostics = surfaceMap.referenceFrameDiagnostics();
  if (WriteTrackingV3ReferenceDiagnosticsCsv(
          referenceDiagnostics, frameInfos, kTrackingV3ReferenceDiagnosticsCsv)) {
    LogInfo("TRACKING_V3_REFERENCE_DIAGNOSTICS_CSV file={} rows={}",
            kTrackingV3ReferenceDiagnosticsCsv,
            referenceDiagnostics.size());
  }
  if (diagnosticLkPriorConfig.enabled) {
    const auto &lkSummary = diagnosticLkPrior.summary();
    LogInfo("TRACKING_V3_MOTION_PRIOR_LK_DIAGNOSTIC_SUMMARY requested={} candidate={} usable={} diagnosticOnly={} skipped={} failed={} lastCorr={} lastTracked={} lastInlier={} lastConfidence={:.3f} lastActualConfidence={:.3f} lastResidual={:.3f} lastOverlap={:.3f} lastFailure={}",
            lkSummary.requestedFrameCount,
            lkSummary.candidateFrameCount,
            lkSummary.usableCandidateFrameCount,
            lkSummary.diagnosticOnlyFrameCount,
            lkSummary.skippedFrameCount,
            lkSummary.failedFrameCount,
            lkSummary.lastCorrespondenceCount,
            lkSummary.lastLkTrackedCount,
            lkSummary.lastLkInlierCount,
            lkSummary.lastConfidence,
            lkSummary.lastActualConfidence,
            lkSummary.lastResidual,
            lkSummary.lastOverlap,
            lkSummary.lastFailureReason);
    if (WriteTrackingV3MotionPriorDiagnosticsCsv(
            diagnosticLkPrior.frameDiagnostics(),
            kTrackingV3MotionPriorDiagnosticsCsv)) {
      LogInfo("TRACKING_V3_MOTION_PRIOR_DIAGNOSTICS_CSV file={} rows={}",
              kTrackingV3MotionPriorDiagnosticsCsv,
              diagnosticLkPrior.frameDiagnostics().size());
    }
  }
  if (outputOptions.exportDiagnosticPointClouds) {
    if (!ExportTrackingV3IdentityDiagnosticPointCloud(retainedFrames)) {
      return -1;
    }
    if (!ExportTrackingV3PoseDiagnosticPointCloud(
            retainedFrames, poseDiagnostics, false, kTrackingV3InitialPosePointCloudPly,
            "initial")) {
      return -1;
    }
    if (!ExportTrackingV3PoseDiagnosticPointCloud(
            retainedFrames, poseDiagnostics, true, kTrackingV3RefinedPosePointCloudPly,
            "refined")) {
      return -1;
    }
  } else {
    LogInfo("TRACKING_V3_POSE_DIAGNOSTIC_POINT_CLOUD_EXPORT skipped files={},{},{}",
            kTrackingV3IdentityPointCloudPly,
            kTrackingV3InitialPosePointCloudPly,
            kTrackingV3RefinedPosePointCloudPly);
  }
  const auto diagnosticsEndTime = std::chrono::steady_clock::now();
  double pointMapSnapshotSec = 0.0;
  if (outputOptions.exportPointCloudSurfaceMap) {
    const auto pointMapSnapshotStartTime = std::chrono::steady_clock::now();
    PointCloudSurfaceMapSnapshot mapSnapshot = pointMap.snapshot();
    MeshData surfaceMapPointCloud{std::move(mapSnapshot.vertices),
                                  std::move(mapSnapshot.colors),
                                  std::move(mapSnapshot.normals),
                                  std::vector<Eigen::Vector3i>{}};
    const auto &vertices = std::get<0>(surfaceMapPointCloud);
    const auto pcaExtents = ComputePcaBoundingBoxExtents(vertices);
    LogInfo("TRACKING_V3_SURFACE_MAP_POINT_CLOUD_SUMMARY file={} vertices={} faces=0 pcaBBoxMm={:.3f}x{:.3f}x{:.3f} poseMode={} export=true",
            kTrackingV3PointCloudSurfaceMapPly, vertices.size(), pcaExtents[0],
            pcaExtents[1], pcaExtents[2], poseProvider.modeName());
    if (!ExportPlyFile(surfaceMapPointCloud, kTrackingV3PointCloudSurfaceMapPly)) {
      return -1;
    }
    const auto pointMapSnapshotEndTime = std::chrono::steady_clock::now();
    pointMapSnapshotSec =
        secondsBetween(pointMapSnapshotStartTime, pointMapSnapshotEndTime);
  } else {
    LogInfo("TRACKING_V3_SURFACE_MAP_POINT_CLOUD_SUMMARY file={} vertices={} faces=0 pcaBBoxMm=skipped poseMode={} export=false",
            kTrackingV3PointCloudSurfaceMapPly, pointMap.vertexCount(),
            poseProvider.modeName());
  }

  const auto meshExtractStartTime = std::chrono::steady_clock::now();
  double meshServiceExtractSec = 0.0;
  double meshPcaSummarySec = 0.0;
  MeshData octreeMesh{};
  std::array<double, 3> octreePcaExtents{0.0, 0.0, 0.0};
  if (outputOptions.exportOctreeTsdfMesh) {
    const auto meshServiceExtractStartTime = std::chrono::steady_clock::now();
    auto octreeMeshResult = trackingReferenceService.extractFinalMesh();
    const auto meshServiceExtractEndTime = std::chrono::steady_clock::now();
    meshServiceExtractSec =
        secondsBetween(meshServiceExtractStartTime, meshServiceExtractEndTime);
    if (!octreeMeshResult) {
      LogError("TrackingV3 legacy Octree TSDF mesh extraction failed: code={} reason={}.",
               static_cast<int>(octreeMeshResult.code),
               octreeMeshResult.error.reason);
      return static_cast<int>(octreeMeshResult.code);
    }
    octreeMesh = MeshData{std::move(octreeMeshResult.value.vertices),
                          std::move(octreeMeshResult.value.colors),
                          std::move(octreeMeshResult.value.normals),
                          std::move(octreeMeshResult.value.faces)};
    const auto meshPcaStartTime = std::chrono::steady_clock::now();
    octreePcaExtents = ComputePcaBoundingBoxExtents(std::get<0>(octreeMesh));
    const auto meshPcaEndTime = std::chrono::steady_clock::now();
    meshPcaSummarySec = secondsBetween(meshPcaStartTime, meshPcaEndTime);
  } else {
    LogInfo("TRACKING_V3_OCTREE_TSDF_MESH_EXPORT skipped file={} export=false",
            kTrackingV3OctreeTsdfFusionMeshPly);
  }
  const auto &octreeVertices = std::get<0>(octreeMesh);
  const auto &octreeFaces = std::get<3>(octreeMesh);
  const auto meshExtractEndTime = std::chrono::steady_clock::now();
  const auto &legacyStats = legacyOctreeMap.stats();
  const auto &trackingReferenceStats = trackingReferenceOctreeMap.stats();
  const auto &fusionEligibility = surfaceMap.fusionEligibilitySummary();
  const auto &fusionEligibilityConfigOptions = surfaceMap.fusionEligibilityOptions();
  const auto &fusionReference = surfaceMap.referenceSummary();
  LogInfo("TRACKING_V3_REFERENCE_SUMMARY requested={} meshCandidate={} meshPatch={} pointMapFallback={} meshAdoptionDisabled={} meshRejectMissingPose={} meshRejectQuality={} meshRejectPointMapBetter={} tsdfRaycastCandidate={} tsdfRaycastReference={} tsdfRaycastAdoptionDisabled={} tsdfRaycastRejectMissingContext={} tsdfRaycastRejectLowSource={} tsdfRaycastRejectQuality={} tsdfRaycastRejectPointMapBetter={} tsdfRaycastBuildRequests={} tsdfRaycastRepeatedFrameRequests={} tsdfRaycastEquivalentRepeatRequests={} tsdfRaycastLastRequestFrameId={} tsdfRaycastLastRequestLastAcceptedFrameId={} tsdfRaycastLastRequestPredictedPoseSource={} tsdfRaycastLastRequestPredictedStepMm={:.3f} tsdfRaycastLastRequestPredictedStepRad={:.6f} mapProjectiveCandidate={} mapProjectiveReference={} mapProjectiveAdoptionDisabled={} mapProjectiveRejectMissingContext={} mapProjectiveRejectFusionContext={} mapProjectiveRejectQuality={} mapProjectiveRejectPointMapBetter={} mapProjectiveRejectPoseStep={} guideCandidate={} guideFrameReference={} guideAdoptionDisabled={} guideRejectMissingContext={} guideRejectQuality={} guideRejectPointMapBetter={} guidePointMapRescue={} guideStaleRestartBypass={} guideStaleRestartRecovery={} guideRejectPoseStep={} guideRejectFusionRisk={} guideRejectConsecutive={} meshRefresh={} meshRefreshSkipped={} meshRefreshFailed={} lastMeshFrames={} lastMeshVertices={} lastMeshFaces={} lastMeshStatus={} lastMeshValid={} lastMeshOverlap={:.3f} lastTsdfRaycastValid={} lastTsdfRaycastSourceValid={} lastTsdfRaycastOverlap={:.3f} lastMapProjectiveValid={} lastMapProjectiveOverlap={:.3f} lastMapProjectiveFrames={} lastMapProjectiveFusionEligibleFrames={} lastMapProjectiveGroundedFrames={} lastMapProjectiveProvisionalFrames={} lastMapProjectivePoints={} lastMapProjectiveStepMm={:.3f} lastMapProjectiveStepRad={:.6f} lastGuideValid={} lastGuideOverlap={:.3f} lastGuideStepMm={:.3f} lastGuideStepRad={:.6f} lastGuideConsecutive={} lastPointMapValid={} lastPointMapOverlap={:.3f} meshMinValid={} meshMinOverlap={:.3f} meshMaxOverlapDrop={:.3f} tsdfRaycastMinValid={} tsdfRaycastMinOverlap={:.3f} tsdfRaycastWeakPointMapRescueMinOverlap={:.3f} tsdfRaycastMaxOverlapDrop={:.3f} mapProjectiveMinFrames={} mapProjectiveMaxFrames={} mapProjectiveMinEligibleFrames={} mapProjectiveMinValid={} mapProjectiveMinOverlap={:.3f} mapProjectiveMaxOverlapDrop={:.3f} mapProjectiveMaxStepMm={:.3f} mapProjectiveMaxStepRad={:.6f} guideMinValid={} guideMinOverlap={:.3f} guideMaxOverlapDrop={:.3f} guideMaxStepMm={:.3f} guideMaxStepRad={:.6f} guideRequireLastFusionEligible={} guideMaxConsecutive={} guideAllowStaleRestart={} guideStaleRestartMaxStepMm={:.3f} guideStaleRestartMaxStepRad={:.6f} guideStaleRestartMinFrameGap={} refTotalSec={:.3f} refPointMapSec={:.3f} refMeshRefreshSec={:.3f} refMeshSec={:.3f} refTsdfRaycastSec={:.3f} refMapProjectiveSec={:.3f} refGuideSec={:.3f} integrateTotalSec={:.3f} integrateReferenceMapSec={:.3f} integrateFusionMapSec={:.3f} integrateTrackingReferenceMapSec={:.3f} integrateFinalFusionMapSec={:.3f} integrateFusionGuideUpdateSec={:.3f} asyncFusionEnqueueSec={:.3f} asyncFusionWorkerSec={:.3f} trackingReferenceMapUpdates={} trackingReferenceSupplementalUpdates={} trackingReferenceFusionAlignedUpdates={} trackingReferenceRoutineCadenceUpdates={} trackingReferenceLowOverlapUpdates={} trackingReferenceBootstrapUpdates={} trackingReferenceOtherUpdates={} trackingReferenceSkippedUpdates={} asyncFusionQueued={} asyncFusionIntegrated={} asyncFusionFailed={} skippedReferenceMapUpdates={} skippedGuideUpdates={} skippedRoutineGuideUpdates={} suppressedInsufficientGuideUpdates={}",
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
          fusionReference.tsdfRaycastLowSourceRejectCount,
          fusionReference.tsdfRaycastQualityRejectCount,
          fusionReference.tsdfRaycastPointMapBetterRejectCount,
          fusionReference.tsdfRaycastBuildRequestCount,
          fusionReference.tsdfRaycastRepeatedFrameRequestCount,
          fusionReference.tsdfRaycastEquivalentRepeatRequestCount,
          fusionReference.tsdfRaycastLastRequestFrameId,
          fusionReference.tsdfRaycastLastRequestLastAcceptedFrameId,
          fusionReference.tsdfRaycastLastRequestPredictedPoseSource,
          fusionReference.tsdfRaycastLastRequestPredictedStepMm,
          fusionReference.tsdfRaycastLastRequestPredictedRotationRad,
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
          fusionReference.guideFramePointMapRescueCount,
          fusionReference.guideFrameStaleRestartBypassCount,
          fusionReference.guideFrameStaleRestartRecoveryCount,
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
          fusionReference.lastTsdfRaycastReferenceSourceValidCount,
          fusionReference.lastTsdfRaycastReferenceOverlap,
          fusionReference.lastMapProjectiveReferenceValidCount,
          fusionReference.lastMapProjectiveReferenceOverlap,
          fusionReference.lastMapProjectiveFrameCount,
          fusionReference.lastMapProjectiveFusionEligibleFrameCount,
          fusionReference.lastMapProjectiveGroundedFrameCount,
          fusionReference.lastMapProjectiveProvisionalFrameCount,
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
          surfaceMap.referenceOptions().minTsdfRaycastWeakPointMapRescueOverlap,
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
          surfaceMap.referenceOptions().maxConsecutiveGuideFrameReferences,
          surfaceMap.referenceOptions().allowGuideFrameStaleRestartRecovery,
          surfaceMap.referenceOptions().maxGuideFrameStaleRestartStepMm,
          surfaceMap.referenceOptions().maxGuideFrameStaleRestartRotationRad,
          surfaceMap.referenceOptions().minGuideFrameStaleRestartFrameGap,
          fusionReference.totalBuildReferenceSeconds,
          fusionReference.pointMapReferenceSeconds,
          fusionReference.meshRefreshSeconds,
          fusionReference.meshReferenceSeconds,
          fusionReference.tsdfRaycastReferenceSeconds,
          fusionReference.mapProjectiveReferenceSeconds,
          fusionReference.guideFrameReferenceSeconds,
          fusionReference.totalIntegrateSeconds,
          fusionReference.referenceMapIntegrateSeconds,
          fusionReference.fusionMapIntegrateSeconds,
          fusionReference.trackingReferenceMapIntegrateSeconds,
          fusionReference.finalFusionMapIntegrateSeconds,
          fusionReference.fusionGuideUpdateSeconds,
          fusionReference.asyncFusionMapEnqueueSeconds,
          fusionReference.asyncFusionMapWorkerSeconds,
          fusionReference.trackingReferenceMapIntegrateCount,
          fusionReference.trackingReferenceMapSupplementalIntegrateCount,
          fusionReference.trackingReferenceMapFusionAlignedIntegrateCount,
          fusionReference.trackingReferenceMapRoutineCadenceIntegrateCount,
          fusionReference.trackingReferenceMapLowOverlapIntegrateCount,
          fusionReference.trackingReferenceMapBootstrapIntegrateCount,
          fusionReference.trackingReferenceMapOtherIntegrateCount,
          fusionReference.trackingReferenceMapSkippedCount,
          fusionReference.asyncFusionMapQueuedCount,
          fusionReference.asyncFusionMapIntegratedCount,
          fusionReference.asyncFusionMapFailedCount,
          fusionReference.skippedReferenceMapIntegrateCount,
          fusionReference.skippedFusionGuideUpdateCount,
          fusionReference.skippedFusionGuideUpdateSuppressedRoutineCount,
          fusionReference.integratedGuideUpdateSuppressedInsufficientPointCount);
  LogInfo("TRACKING_V3_FINAL_FUSION_CONSISTENCY_SKIP_SUMMARY enabled={} suppressedAfterTrackingReferenceReady={}",
          referenceOptions.skipFinalFusionConsistencyAfterTrackingReferenceReady,
          fusionReference.finalFusionMapConsistencySuppressedAfterTrackingReferenceReadyCount);
  LogInfo("TRACKING_V3_TRACKING_REFERENCE_UPDATE_REASON_SUMMARY updates={} supplemental={} fusionAligned={} routineCadence={} lowOverlap={} bootstrap={} other={} routineGuideRefreshSuppressed={} skipped={}",
          fusionReference.trackingReferenceMapIntegrateCount,
          fusionReference.trackingReferenceMapSupplementalIntegrateCount,
          fusionReference.trackingReferenceMapFusionAlignedIntegrateCount,
          fusionReference.trackingReferenceMapRoutineCadenceIntegrateCount,
          fusionReference.trackingReferenceMapLowOverlapIntegrateCount,
          fusionReference.trackingReferenceMapBootstrapIntegrateCount,
          fusionReference.trackingReferenceMapOtherIntegrateCount,
          fusionReference.trackingReferenceMapRoutineGuideRefreshSuppressedCount,
          fusionReference.trackingReferenceMapSkippedCount);
  LogInfo("TRACKING_V3_FINAL_FUSION_LIFECYCLE_SUMMARY attempts={} withDedicatedTrackingReference={} beforeTrackingReferenceReady={} afterTrackingReferenceReady={} withReferenceGuideRefresh={} guideRefreshSuppressedAfterTrackingReferenceReady={} withFusionAlignedTrackingReferenceUpdate={} deferredQueued={} deferredFlushed={} deferredFailed={} deferredPending={} deferredDiscardedForTrackingReferenceMesh={} deferredFlushSec={:.3f}",
          fusionReference.finalFusionMapAttemptCount,
          fusionReference.finalFusionMapWithDedicatedTrackingReferenceCount,
          fusionReference.finalFusionMapBeforeTrackingReferenceReadyCount,
          fusionReference.finalFusionMapAfterTrackingReferenceReadyCount,
          fusionReference.finalFusionMapWithReferenceGuideRefreshCount,
          fusionReference
              .finalFusionMapGuideRefreshSuppressedAfterTrackingReferenceReadyCount,
          fusionReference.finalFusionMapWithFusionAlignedTrackingReferenceUpdateCount,
          fusionReference.deferredFinalFusionVolumeQueuedCount,
          fusionReference.deferredFinalFusionVolumeFlushedCount,
          fusionReference.deferredFinalFusionVolumeFailedCount,
          fusionReference.deferredFinalFusionVolumePendingCount,
          fusionReference
              .deferredFinalFusionVolumeDiscardedForTrackingReferenceMeshCount,
          fusionReference.deferredFinalFusionVolumeFlushSeconds);
  LogInfo("TRACKING_V3_FUSION_ELIGIBILITY_SUMMARY evaluated={} eligible={} skipped={} integrated={} bootstrapAccepted={} insufficientPoints={} lowValidRatio={} initialOnly={} unstable={} lowOverlap={} lowCorr={} highResidual={} largePoseUpdate={} largePoseUpdateRecovery={} largeStep={} routineCadence={} lastFrameId={} lastReason={} lastStepMm={:.3f} minValidPoints={} minOverlap={:.3f} minCorr={} maxResidualMm={:.3f} maxPoseUpdateMm={:.3f} allowLargePoseUpdateRecovery={} maxLargePoseUpdateRecoveryStepMm={:.3f} maxStepMm={:.3f} routineStride={} gateFusionMap={} bypassInsufficientPoints={}",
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
          fusionEligibility.largePoseUpdateRecoveryCount,
          fusionEligibility.largeStepFromLastFusionCount,
          fusionEligibility.routineFusionCadenceCount,
          fusionEligibility.lastFrameId,
          fusionEligibilityReasonName(fusionEligibility.lastReason),
          fusionEligibility.lastStepFromLastFusionMm,
          fusionEligibilityConfigOptions.minValidPointCount,
          fusionEligibilityConfigOptions.minOverlap,
          fusionEligibilityConfigOptions.minCorrespondenceCount,
          fusionEligibilityConfigOptions.maxResidualMm,
          fusionEligibilityConfigOptions.maxPoseUpdateTranslationMm,
          fusionEligibilityConfigOptions.allowLargePoseUpdateRecovery,
          fusionEligibilityConfigOptions.maxLargePoseUpdateRecoveryStepFromLastFusionMm,
          fusionEligibilityConfigOptions.maxStepFromLastFusionMm,
          fusionEligibilityConfigOptions.routineFusionFrameStride,
          fusionEligibilityConfigOptions.gateFusionMapIntegration,
          fusionEligibilityConfigOptions.bypassFusionMapGateForInsufficientPoints);
  LogInfo("TRACKING_V3_FUSION_FRAMESET_SUMMARY eligibleFrames={} skippedFrames={}",
          FormatFrameIdsCompact(fusionEligibility.eligibleFrameIds),
          FormatFrameIdsCompact(fusionEligibility.skippedFrameIds));
  const double avgSpaceContribution =
      legacyStats.spaceContributionCheckedFrameCount > 0
          ? static_cast<double>(legacyStats.spaceContributionPointCount) /
                static_cast<double>(legacyStats.spaceContributionCheckedFrameCount)
          : 0.0;
  LogInfo("TRACKING_V3_LEGACY_OCTREE_TSDF_SUMMARY file={} frames={} deferredPrepared={} deferredFlushed={} deferredPending={} attemptedPoints={} acceptedInputPoints={} depthRangeRejected={} consistencyQueued={} consistencyReady={} consistencyVotes={} consistencyRemoved={} spaceContributionChecks={} spaceContributionTotal={} spaceContributionAvg={:.3f} spaceContributionMin={} spaceContributionMax={} spaceContributionBelowThreshold={} spaceContributionThreshold={} raycastRefRequests={} raycastRefSuccess={} raycastRefFailure={} raycastRefGuidePoints={} raycastRefGuideHistory={} raycastRefGuideLastAccepted={} raycastRefGuideNone={} raycastRefValid={} raycastRefOverlap={:.3f} validLeaves={} vertices={} faces={} pcaBBoxMm={:.3f}x{:.3f}x{:.3f} treeDepth={} pointDisMm={:.3f} depthFilter={} consistencyFilter={} consistencyQueueSize={} consistencyDeleteDisMm={:.3f} consistencyCorrDisMm={:.3f}",
          kTrackingV3OctreeTsdfFusionMeshPly,
          legacyStats.integratedFrameCount,
          legacyStats.deferredFusionPreparedCount,
          legacyStats.deferredFusionFlushedCount,
          legacyStats.deferredFusionPendingCount,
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
          legacyStats.raycastReferenceHistoryGuideCount,
          legacyStats.raycastReferenceLastAcceptedGuideCount,
          legacyStats.raycastReferenceNoGuideCount,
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
  LogInfo("TRACKING_V3_LEGACY_OCTREE_CONSISTENCY_SKIP_SUMMARY skipped={}",
          legacyStats.consistencySkippedFrameCount);
  LogInfo("TRACKING_V3_LEGACY_OCTREE_RAYCAST_GUIDE_SUMMARY historySamePose={} historyProjected={} historyProjectionFailures={} lastAcceptedBuildAttempts={} lastAcceptedBuildSuccess={} lastAcceptedProjected={} lastAcceptedProjectionFailures={} forceUnguided={} lastSourcePoints={} lastProjectedPoints={} sourcePoints={} projectedPoints={}",
          legacyStats.raycastGuideHistorySamePoseCount,
          legacyStats.raycastGuideHistoryProjectedCount,
          legacyStats.raycastGuideHistoryProjectionFailureCount,
          legacyStats.raycastGuideLastAcceptedBuildAttemptCount,
          legacyStats.raycastGuideLastAcceptedBuildSuccessCount,
          legacyStats.raycastGuideLastAcceptedProjectedCount,
          legacyStats.raycastGuideLastAcceptedProjectionFailureCount,
          legacyStats.raycastGuideForceUnguidedCount,
          legacyStats.raycastGuideLastSourcePointCount,
          legacyStats.raycastGuideLastProjectedPointCount,
          legacyStats.raycastGuideSourcePointCount,
          legacyStats.raycastGuideProjectedPointCount);
  LogInfo("TRACKING_V3_LEGACY_OCTREE_TSDF_TIMING integratePointImageBuildSec={:.3f} integrateConsistencySec={:.3f} integrateCudaConsistencyKernelSec={:.3f} integrateCudaConsistencyTransferSec={:.3f} integrateCudaConsistencyAttempts={} integrateCudaConsistencySuccess={} integrateCudaConsistencyFallback={} integrateCudaConsistencyCurrentUploads={} integrateCudaConsistencyCurrentCacheHits={} integrateCudaConsistencyReferenceUploads={} integrateCudaConsistencyReferenceCacheHits={} integrateSpaceContributionSec={:.3f} integrateFusionSec={:.3f} integrateFusionCollectSec={:.3f} integrateFusionParallelSec={:.3f} integrateFusionMeasuredTotalSec={:.3f} integrateFusionMeasuredCalls={} cudaTsdfSnapshotPackSec={:.3f} cudaTsdfSnapshotTransferSec={:.3f} cudaTsdfSnapshotKernelSec={:.3f} cudaTsdfSnapshotAttempts={} cudaTsdfSnapshotSuccess={} cudaTsdfSnapshotFallback={} cudaTsdfSnapshotUploads={} cudaTsdfSnapshotCacheHits={} cudaTsdfSnapshotLastLeafCount={} cudaTsdfSnapshotLastPositiveWeightCount={} cudaTsdfRaycastProbePackSec={:.3f} cudaTsdfRaycastProbeTransferSec={:.3f} cudaTsdfRaycastProbeKernelSec={:.3f} cudaTsdfRaycastProbeAttempts={} cudaTsdfRaycastProbeSuccess={} cudaTsdfRaycastProbeFallback={} cudaTsdfRaycastProbeUploads={} cudaTsdfRaycastProbeCacheHits={} cudaTsdfRaycastProbeGuidePoints={} cudaTsdfRaycastProbeSampledGuidePoints={} cudaTsdfRaycastProbeLeafHits={} cudaTsdfRaycastProbePositiveWeightHits={} cudaTsdfGuidedRaycastPackSec={:.3f} cudaTsdfGuidedRaycastTransferSec={:.3f} cudaTsdfGuidedRaycastKernelSec={:.3f} cudaTsdfGuidedRaycastAttempts={} cudaTsdfGuidedRaycastSuccess={} cudaTsdfGuidedRaycastFallback={} cudaTsdfGuidedRaycastUploads={} cudaTsdfGuidedRaycastCacheHits={} cudaTsdfGuidedRaycastGuidePoints={} cudaTsdfGuidedRaycastSampledRays={} cudaTsdfGuidedRaycastSurfaceHits={} cudaTsdfGuidedRaycastNormalHits={} cudaGuideProjectionPackSec={:.3f} cudaGuideProjectionTransferSec={:.3f} cudaGuideProjectionKernelSec={:.3f} cudaGuideProjectionAttempts={} cudaGuideProjectionSuccess={} cudaGuideProjectionFallback={} cudaGuideProjectionSourcePoints={} cudaGuideProjectionCandidates={} cudaGuideProjectionApplied={} cudaTsdfIntegrationPrepassPackSec={:.3f} cudaTsdfIntegrationPrepassTransferSec={:.3f} cudaTsdfIntegrationPrepassKernelSec={:.3f} cudaTsdfIntegrationPrepassAttempts={} cudaTsdfIntegrationPrepassSuccess={} cudaTsdfIntegrationPrepassFallback={} cudaTsdfIntegrationPrepassSourcePoints={} cudaTsdfIntegrationPrepassCandidates={} integrateGuideUpdateSec={:.3f} integrateGuideReferenceBuildSec={:.3f} integrateGuideProjectionSec={:.3f} integrateGuideUpdateAttempts={} integrateGuideUpdateSuccess={} integrateGuideNativeRef={} integrateGuidePendingRef={} integrateGuideRebuiltRef={} integrateGuideReferenceBuildFailures={} integrateGuideCurrentBuildAttempts={} integrateGuideCurrentBuildSuccess={} integrateGuideProjectionAttempts={} integrateGuideProjectionSuccess={} integrateGuideProjectionFailures={} integrateGuideLastSourcePoints={} integrateGuideLastProjectedPoints={} integrateGuideSourcePoints={} integrateGuideProjectedPoints={} raycastTemplateBuildSec={:.3f} raycastGuideBuildSec={:.3f} raycastCallSec={:.3f} raycastSnapshotSec={:.3f} raycastResultFramePrepareSec={:.3f} raycastNativeFramePrepareSec={:.3f} raycastNativeTransformSec={:.3f} raycastNativeValidCountSec={:.3f} raycastGeometryCacheStoreSec={:.3f} raycastReferenceMapSec={:.3f} raycastOrderedQualitySec={:.3f} raycastCudaOrderedQualityKernelSec={:.3f} raycastCudaOrderedQualityTransferSec={:.3f} raycastCudaOrderedQualityAttempts={} raycastCudaOrderedQualitySuccess={} raycastCudaOrderedQualityFallback={} raycastOrderedFrameBuildSec={:.3f} raycastNativeFramePublishSec={:.3f} raycastGuideFramePublishSec={:.3f} raycastReferenceMapSkipped={} raycastGeometryCacheHits={} raycastGeometryCacheMisses={} finalFusionIntegrateSec={:.3f} finalFusionIntegrateCount={}",
          legacyStats.integratePointImageBuildSeconds,
          legacyStats.integrateConsistencySeconds,
          legacyStats.integrateCudaConsistencyKernelSeconds,
          legacyStats.integrateCudaConsistencyTransferSeconds,
          legacyStats.integrateCudaConsistencyAttemptCount,
          legacyStats.integrateCudaConsistencySuccessCount,
          legacyStats.integrateCudaConsistencyFallbackCount,
          legacyStats.integrateCudaConsistencyCurrentUploadCount,
          legacyStats.integrateCudaConsistencyCurrentCacheHitCount,
          legacyStats.integrateCudaConsistencyReferenceUploadCount,
          legacyStats.integrateCudaConsistencyReferenceCacheHitCount,
          legacyStats.integrateSpaceContributionSeconds,
          legacyStats.integrateFusionSeconds,
          legacyStats.integrateFusionValidPointCollectSeconds,
          legacyStats.integrateFusionParallelSeconds,
          legacyStats.integrateFusionMeasuredTotalSeconds,
          legacyStats.integrateFusionMeasuredCallCount,
          legacyStats.cudaTsdfSnapshotPackSeconds,
          legacyStats.cudaTsdfSnapshotTransferSeconds,
          legacyStats.cudaTsdfSnapshotKernelSeconds,
          legacyStats.cudaTsdfSnapshotAttempts,
          legacyStats.cudaTsdfSnapshotSuccess,
          legacyStats.cudaTsdfSnapshotFallback,
          legacyStats.cudaTsdfSnapshotUploads,
          legacyStats.cudaTsdfSnapshotCacheHits,
          legacyStats.cudaTsdfSnapshotLastLeafCount,
          legacyStats.cudaTsdfSnapshotLastPositiveWeightCount,
          legacyStats.cudaTsdfRaycastProbePackSeconds,
          legacyStats.cudaTsdfRaycastProbeTransferSeconds,
          legacyStats.cudaTsdfRaycastProbeKernelSeconds,
          legacyStats.cudaTsdfRaycastProbeAttempts,
          legacyStats.cudaTsdfRaycastProbeSuccess,
          legacyStats.cudaTsdfRaycastProbeFallback,
          legacyStats.cudaTsdfRaycastProbeUploads,
          legacyStats.cudaTsdfRaycastProbeCacheHits,
          legacyStats.cudaTsdfRaycastProbeGuidePoints,
          legacyStats.cudaTsdfRaycastProbeSampledGuidePoints,
          legacyStats.cudaTsdfRaycastProbeLeafHits,
          legacyStats.cudaTsdfRaycastProbePositiveWeightHits,
          legacyStats.cudaTsdfGuidedRaycastPackSeconds,
          legacyStats.cudaTsdfGuidedRaycastTransferSeconds,
          legacyStats.cudaTsdfGuidedRaycastKernelSeconds,
          legacyStats.cudaTsdfGuidedRaycastAttempts,
          legacyStats.cudaTsdfGuidedRaycastSuccess,
          legacyStats.cudaTsdfGuidedRaycastFallback,
          legacyStats.cudaTsdfGuidedRaycastUploads,
          legacyStats.cudaTsdfGuidedRaycastCacheHits,
          legacyStats.cudaTsdfGuidedRaycastGuidePoints,
          legacyStats.cudaTsdfGuidedRaycastSampledRays,
          legacyStats.cudaTsdfGuidedRaycastSurfaceHits,
          legacyStats.cudaTsdfGuidedRaycastNormalHits,
          legacyStats.cudaGuideProjectionPackSeconds,
          legacyStats.cudaGuideProjectionTransferSeconds,
          legacyStats.cudaGuideProjectionKernelSeconds,
          legacyStats.cudaGuideProjectionAttempts,
          legacyStats.cudaGuideProjectionSuccess,
          legacyStats.cudaGuideProjectionFallback,
          legacyStats.cudaGuideProjectionSourcePoints,
          legacyStats.cudaGuideProjectionCandidates,
          legacyStats.cudaGuideProjectionApplied,
          legacyStats.cudaTsdfIntegrationPrepassPackSeconds,
          legacyStats.cudaTsdfIntegrationPrepassTransferSeconds,
          legacyStats.cudaTsdfIntegrationPrepassKernelSeconds,
          legacyStats.cudaTsdfIntegrationPrepassAttempts,
          legacyStats.cudaTsdfIntegrationPrepassSuccess,
          legacyStats.cudaTsdfIntegrationPrepassFallback,
          legacyStats.cudaTsdfIntegrationPrepassSourcePoints,
          legacyStats.cudaTsdfIntegrationPrepassCandidates,
          legacyStats.integrateGuideUpdateSeconds,
          legacyStats.integrateGuideReferenceBuildSeconds,
          legacyStats.integrateGuideProjectionSeconds,
          legacyStats.integrateGuideUpdateAttemptCount,
          legacyStats.integrateGuideUpdateSuccessCount,
          legacyStats.integrateGuideNativeReferenceCount,
          legacyStats.integrateGuidePendingReferenceCount,
          legacyStats.integrateGuideRebuiltReferenceCount,
          legacyStats.integrateGuideReferenceBuildFailureCount,
          legacyStats.integrateGuideCurrentBuildAttemptCount,
          legacyStats.integrateGuideCurrentBuildSuccessCount,
          legacyStats.integrateGuideProjectionAttemptCount,
          legacyStats.integrateGuideProjectionSuccessCount,
          legacyStats.integrateGuideProjectionFailureCount,
          legacyStats.integrateGuideLastSourcePointCount,
          legacyStats.integrateGuideLastProjectedPointCount,
          legacyStats.integrateGuideSourcePointCount,
          legacyStats.integrateGuideProjectedPointCount,
          legacyStats.raycastTemplateBuildSeconds,
          legacyStats.raycastGuideBuildSeconds,
          legacyStats.raycastCallSeconds,
          legacyStats.raycastSnapshotSeconds,
          legacyStats.raycastResultFramePrepareSeconds,
          legacyStats.raycastNativeFramePrepareSeconds,
          legacyStats.raycastNativeTransformSeconds,
          legacyStats.raycastNativeValidCountSeconds,
          legacyStats.raycastGeometryCacheStoreSeconds,
          legacyStats.raycastReferenceMapSeconds,
          legacyStats.raycastOrderedQualitySeconds,
          legacyStats.raycastCudaOrderedQualityKernelSeconds,
          legacyStats.raycastCudaOrderedQualityTransferSeconds,
          legacyStats.raycastCudaOrderedQualityAttemptCount,
          legacyStats.raycastCudaOrderedQualitySuccessCount,
          legacyStats.raycastCudaOrderedQualityFallbackCount,
          legacyStats.raycastOrderedFrameBuildSeconds,
          legacyStats.raycastNativeFramePublishSeconds,
          legacyStats.raycastGuideFramePublishSeconds,
          legacyStats.raycastReferenceMapSkippedCount,
          legacyStats.raycastGeometryCacheHitCount,
          legacyStats.raycastGeometryCacheMissCount,
          legacyStats.finalFusionIntegrateSeconds,
          legacyStats.finalFusionIntegrateCount);
  const double trackingReferenceAvgSpaceContribution =
      trackingReferenceStats.spaceContributionCheckedFrameCount > 0
          ? static_cast<double>(trackingReferenceStats.spaceContributionPointCount) /
                static_cast<double>(trackingReferenceStats.spaceContributionCheckedFrameCount)
          : 0.0;
  LogInfo("TRACKING_V3_TRACKING_REFERENCE_RAYCAST_GUIDE_SUMMARY historySamePose={} historyProjected={} historyProjectionFailures={} lastAcceptedBuildAttempts={} lastAcceptedBuildSuccess={} lastAcceptedProjected={} lastAcceptedProjectionFailures={} forceUnguided={} lastSourcePoints={} lastProjectedPoints={} sourcePoints={} projectedPoints={}",
          trackingReferenceStats.raycastGuideHistorySamePoseCount,
          trackingReferenceStats.raycastGuideHistoryProjectedCount,
          trackingReferenceStats.raycastGuideHistoryProjectionFailureCount,
          trackingReferenceStats.raycastGuideLastAcceptedBuildAttemptCount,
          trackingReferenceStats.raycastGuideLastAcceptedBuildSuccessCount,
          trackingReferenceStats.raycastGuideLastAcceptedProjectedCount,
          trackingReferenceStats.raycastGuideLastAcceptedProjectionFailureCount,
          trackingReferenceStats.raycastGuideForceUnguidedCount,
          trackingReferenceStats.raycastGuideLastSourcePointCount,
          trackingReferenceStats.raycastGuideLastProjectedPointCount,
          trackingReferenceStats.raycastGuideSourcePointCount,
          trackingReferenceStats.raycastGuideProjectedPointCount);
  LogInfo("TRACKING_V3_TRACKING_REFERENCE_TSDF_SUMMARY enabled={} frames={} deferredPrepared={} deferredFlushed={} deferredPending={} attemptedPoints={} acceptedInputPoints={} depthRangeRejected={} spaceContributionChecks={} spaceContributionTotal={} spaceContributionAvg={:.3f} spaceContributionMin={} spaceContributionMax={} spaceContributionBelowThreshold={} raycastRefRequests={} raycastRefSuccess={} raycastRefFailure={} raycastRefGuidePoints={} raycastRefValid={} raycastRefOverlap={:.3f} validLeaves={} integratePointImageBuildSec={:.3f} integrateConsistencySec={:.3f} integrateCudaConsistencyKernelSec={:.3f} integrateCudaConsistencyTransferSec={:.3f} integrateCudaConsistencyAttempts={} integrateCudaConsistencySuccess={} integrateCudaConsistencyFallback={} integrateCudaConsistencyCurrentUploads={} integrateCudaConsistencyCurrentCacheHits={} integrateCudaConsistencyReferenceUploads={} integrateCudaConsistencyReferenceCacheHits={} integrateSpaceContributionSec={:.3f} integrateFusionSec={:.3f} integrateFusionCollectSec={:.3f} integrateFusionParallelSec={:.3f} integrateFusionMeasuredTotalSec={:.3f} integrateFusionMeasuredCalls={} cudaTsdfSnapshotPackSec={:.3f} cudaTsdfSnapshotTransferSec={:.3f} cudaTsdfSnapshotKernelSec={:.3f} cudaTsdfSnapshotAttempts={} cudaTsdfSnapshotSuccess={} cudaTsdfSnapshotFallback={} cudaTsdfSnapshotUploads={} cudaTsdfSnapshotCacheHits={} cudaTsdfSnapshotLastLeafCount={} cudaTsdfSnapshotLastPositiveWeightCount={} cudaTsdfRaycastProbePackSec={:.3f} cudaTsdfRaycastProbeTransferSec={:.3f} cudaTsdfRaycastProbeKernelSec={:.3f} cudaTsdfRaycastProbeAttempts={} cudaTsdfRaycastProbeSuccess={} cudaTsdfRaycastProbeFallback={} cudaTsdfRaycastProbeUploads={} cudaTsdfRaycastProbeCacheHits={} cudaTsdfRaycastProbeGuidePoints={} cudaTsdfRaycastProbeSampledGuidePoints={} cudaTsdfRaycastProbeLeafHits={} cudaTsdfRaycastProbePositiveWeightHits={} cudaTsdfGuidedRaycastPackSec={:.3f} cudaTsdfGuidedRaycastTransferSec={:.3f} cudaTsdfGuidedRaycastKernelSec={:.3f} cudaTsdfGuidedRaycastAttempts={} cudaTsdfGuidedRaycastSuccess={} cudaTsdfGuidedRaycastFallback={} cudaTsdfGuidedRaycastUploads={} cudaTsdfGuidedRaycastCacheHits={} cudaTsdfGuidedRaycastGuidePoints={} cudaTsdfGuidedRaycastSampledRays={} cudaTsdfGuidedRaycastSurfaceHits={} cudaGuideProjectionPackSec={:.3f} cudaGuideProjectionTransferSec={:.3f} cudaGuideProjectionKernelSec={:.3f} cudaGuideProjectionAttempts={} cudaGuideProjectionSuccess={} cudaGuideProjectionFallback={} cudaGuideProjectionSourcePoints={} cudaGuideProjectionCandidates={} cudaGuideProjectionApplied={} cudaTsdfIntegrationPrepassPackSec={:.3f} cudaTsdfIntegrationPrepassTransferSec={:.3f} cudaTsdfIntegrationPrepassKernelSec={:.3f} cudaTsdfIntegrationPrepassAttempts={} cudaTsdfIntegrationPrepassSuccess={} cudaTsdfIntegrationPrepassFallback={} cudaTsdfIntegrationPrepassSourcePoints={} cudaTsdfIntegrationPrepassCandidates={} integrateGuideUpdateSec={:.3f} integrateGuideReferenceBuildSec={:.3f} integrateGuideProjectionSec={:.3f} integrateGuideUpdateAttempts={} integrateGuideUpdateSuccess={} integrateGuideNativeRef={} integrateGuidePendingRef={} integrateGuideRebuiltRef={} integrateGuideReferenceBuildFailures={} integrateGuideCurrentBuildAttempts={} integrateGuideCurrentBuildSuccess={} integrateGuideProjectionAttempts={} integrateGuideProjectionSuccess={} integrateGuideProjectionFailures={} integrateGuideLastSourcePoints={} integrateGuideLastProjectedPoints={} integrateGuideSourcePoints={} integrateGuideProjectedPoints={} raycastTemplateBuildSec={:.3f} raycastGuideBuildSec={:.3f} raycastCallSec={:.3f} raycastSnapshotSec={:.3f} raycastResultFramePrepareSec={:.3f} raycastNativeFramePrepareSec={:.3f} raycastNativeTransformSec={:.3f} raycastNativeValidCountSec={:.3f} raycastGeometryCacheStoreSec={:.3f} raycastReferenceMapSec={:.3f} raycastCudaOrderedQualityKernelSec={:.3f} raycastCudaOrderedQualityTransferSec={:.3f} raycastCudaOrderedQualityAttempts={} raycastCudaOrderedQualitySuccess={} raycastCudaOrderedQualityFallback={} raycastOrderedFrameBuildSec={:.3f} raycastNativeFramePublishSec={:.3f} raycastGuideFramePublishSec={:.3f} raycastGeometryCacheHits={} raycastGeometryCacheMisses={} fusionAlignedIntegrateSec={:.3f} fusionAlignedIntegrateCount={} routineCadenceIntegrateSec={:.3f} routineCadenceIntegrateCount={} lowOverlapIntegrateSec={:.3f} lowOverlapIntegrateCount={} bootstrapIntegrateSec={:.3f} bootstrapIntegrateCount={} otherIntegrateSec={:.3f} otherIntegrateCount={}",
          referenceOptions.useDedicatedTrackingReferenceTsdfMap,
          trackingReferenceStats.integratedFrameCount,
          trackingReferenceStats.deferredFusionPreparedCount,
          trackingReferenceStats.deferredFusionFlushedCount,
          trackingReferenceStats.deferredFusionPendingCount,
          trackingReferenceStats.attemptedPointCount,
          trackingReferenceStats.acceptedInputPointCount,
          trackingReferenceStats.depthRangeRejectedPointCount,
          trackingReferenceStats.spaceContributionCheckedFrameCount,
          trackingReferenceStats.spaceContributionPointCount,
          trackingReferenceAvgSpaceContribution,
          trackingReferenceStats.spaceContributionMinPointCount,
          trackingReferenceStats.spaceContributionMaxPointCount,
          trackingReferenceStats.spaceContributionBelowThresholdFrameCount,
          trackingReferenceStats.raycastReferenceRequestCount,
          trackingReferenceStats.raycastReferenceSuccessCount,
          trackingReferenceStats.raycastReferenceFailureCount,
          trackingReferenceStats.raycastReferenceGuidePointCount,
          trackingReferenceStats.raycastReferenceValidPointCount,
          trackingReferenceStats.raycastReferenceOverlap,
          trackingReferenceStats.validLeafCount,
          trackingReferenceStats.integratePointImageBuildSeconds,
          trackingReferenceStats.integrateConsistencySeconds,
          trackingReferenceStats.integrateCudaConsistencyKernelSeconds,
          trackingReferenceStats.integrateCudaConsistencyTransferSeconds,
          trackingReferenceStats.integrateCudaConsistencyAttemptCount,
          trackingReferenceStats.integrateCudaConsistencySuccessCount,
          trackingReferenceStats.integrateCudaConsistencyFallbackCount,
          trackingReferenceStats.integrateCudaConsistencyCurrentUploadCount,
          trackingReferenceStats.integrateCudaConsistencyCurrentCacheHitCount,
          trackingReferenceStats.integrateCudaConsistencyReferenceUploadCount,
          trackingReferenceStats.integrateCudaConsistencyReferenceCacheHitCount,
          trackingReferenceStats.integrateSpaceContributionSeconds,
          trackingReferenceStats.integrateFusionSeconds,
          trackingReferenceStats.integrateFusionValidPointCollectSeconds,
          trackingReferenceStats.integrateFusionParallelSeconds,
          trackingReferenceStats.integrateFusionMeasuredTotalSeconds,
          trackingReferenceStats.integrateFusionMeasuredCallCount,
          trackingReferenceStats.cudaTsdfSnapshotPackSeconds,
          trackingReferenceStats.cudaTsdfSnapshotTransferSeconds,
          trackingReferenceStats.cudaTsdfSnapshotKernelSeconds,
          trackingReferenceStats.cudaTsdfSnapshotAttempts,
          trackingReferenceStats.cudaTsdfSnapshotSuccess,
          trackingReferenceStats.cudaTsdfSnapshotFallback,
          trackingReferenceStats.cudaTsdfSnapshotUploads,
          trackingReferenceStats.cudaTsdfSnapshotCacheHits,
          trackingReferenceStats.cudaTsdfSnapshotLastLeafCount,
          trackingReferenceStats.cudaTsdfSnapshotLastPositiveWeightCount,
          trackingReferenceStats.cudaTsdfRaycastProbePackSeconds,
          trackingReferenceStats.cudaTsdfRaycastProbeTransferSeconds,
          trackingReferenceStats.cudaTsdfRaycastProbeKernelSeconds,
          trackingReferenceStats.cudaTsdfRaycastProbeAttempts,
          trackingReferenceStats.cudaTsdfRaycastProbeSuccess,
          trackingReferenceStats.cudaTsdfRaycastProbeFallback,
          trackingReferenceStats.cudaTsdfRaycastProbeUploads,
          trackingReferenceStats.cudaTsdfRaycastProbeCacheHits,
          trackingReferenceStats.cudaTsdfRaycastProbeGuidePoints,
          trackingReferenceStats.cudaTsdfRaycastProbeSampledGuidePoints,
          trackingReferenceStats.cudaTsdfRaycastProbeLeafHits,
          trackingReferenceStats.cudaTsdfRaycastProbePositiveWeightHits,
          trackingReferenceStats.cudaTsdfGuidedRaycastPackSeconds,
          trackingReferenceStats.cudaTsdfGuidedRaycastTransferSeconds,
          trackingReferenceStats.cudaTsdfGuidedRaycastKernelSeconds,
          trackingReferenceStats.cudaTsdfGuidedRaycastAttempts,
          trackingReferenceStats.cudaTsdfGuidedRaycastSuccess,
          trackingReferenceStats.cudaTsdfGuidedRaycastFallback,
          trackingReferenceStats.cudaTsdfGuidedRaycastUploads,
          trackingReferenceStats.cudaTsdfGuidedRaycastCacheHits,
          trackingReferenceStats.cudaTsdfGuidedRaycastGuidePoints,
          trackingReferenceStats.cudaTsdfGuidedRaycastSampledRays,
          trackingReferenceStats.cudaTsdfGuidedRaycastSurfaceHits,
          trackingReferenceStats.cudaGuideProjectionPackSeconds,
          trackingReferenceStats.cudaGuideProjectionTransferSeconds,
          trackingReferenceStats.cudaGuideProjectionKernelSeconds,
          trackingReferenceStats.cudaGuideProjectionAttempts,
          trackingReferenceStats.cudaGuideProjectionSuccess,
          trackingReferenceStats.cudaGuideProjectionFallback,
          trackingReferenceStats.cudaGuideProjectionSourcePoints,
          trackingReferenceStats.cudaGuideProjectionCandidates,
          trackingReferenceStats.cudaGuideProjectionApplied,
          trackingReferenceStats.cudaTsdfIntegrationPrepassPackSeconds,
          trackingReferenceStats.cudaTsdfIntegrationPrepassTransferSeconds,
          trackingReferenceStats.cudaTsdfIntegrationPrepassKernelSeconds,
          trackingReferenceStats.cudaTsdfIntegrationPrepassAttempts,
          trackingReferenceStats.cudaTsdfIntegrationPrepassSuccess,
          trackingReferenceStats.cudaTsdfIntegrationPrepassFallback,
          trackingReferenceStats.cudaTsdfIntegrationPrepassSourcePoints,
          trackingReferenceStats.cudaTsdfIntegrationPrepassCandidates,
          trackingReferenceStats.integrateGuideUpdateSeconds,
          trackingReferenceStats.integrateGuideReferenceBuildSeconds,
          trackingReferenceStats.integrateGuideProjectionSeconds,
          trackingReferenceStats.integrateGuideUpdateAttemptCount,
          trackingReferenceStats.integrateGuideUpdateSuccessCount,
          trackingReferenceStats.integrateGuideNativeReferenceCount,
          trackingReferenceStats.integrateGuidePendingReferenceCount,
          trackingReferenceStats.integrateGuideRebuiltReferenceCount,
          trackingReferenceStats.integrateGuideReferenceBuildFailureCount,
          trackingReferenceStats.integrateGuideCurrentBuildAttemptCount,
          trackingReferenceStats.integrateGuideCurrentBuildSuccessCount,
          trackingReferenceStats.integrateGuideProjectionAttemptCount,
          trackingReferenceStats.integrateGuideProjectionSuccessCount,
          trackingReferenceStats.integrateGuideProjectionFailureCount,
          trackingReferenceStats.integrateGuideLastSourcePointCount,
          trackingReferenceStats.integrateGuideLastProjectedPointCount,
          trackingReferenceStats.integrateGuideSourcePointCount,
          trackingReferenceStats.integrateGuideProjectedPointCount,
          trackingReferenceStats.raycastTemplateBuildSeconds,
          trackingReferenceStats.raycastGuideBuildSeconds,
          trackingReferenceStats.raycastCallSeconds,
          trackingReferenceStats.raycastSnapshotSeconds,
          trackingReferenceStats.raycastResultFramePrepareSeconds,
          trackingReferenceStats.raycastNativeFramePrepareSeconds,
          trackingReferenceStats.raycastNativeTransformSeconds,
          trackingReferenceStats.raycastNativeValidCountSeconds,
          trackingReferenceStats.raycastGeometryCacheStoreSeconds,
          trackingReferenceStats.raycastReferenceMapSeconds,
          trackingReferenceStats.raycastCudaOrderedQualityKernelSeconds,
          trackingReferenceStats.raycastCudaOrderedQualityTransferSeconds,
          trackingReferenceStats.raycastCudaOrderedQualityAttemptCount,
          trackingReferenceStats.raycastCudaOrderedQualitySuccessCount,
          trackingReferenceStats.raycastCudaOrderedQualityFallbackCount,
          trackingReferenceStats.raycastOrderedFrameBuildSeconds,
          trackingReferenceStats.raycastNativeFramePublishSeconds,
          trackingReferenceStats.raycastGuideFramePublishSeconds,
          trackingReferenceStats.raycastGeometryCacheHitCount,
          trackingReferenceStats.raycastGeometryCacheMissCount,
          trackingReferenceStats.trackingReferenceFusionAlignedIntegrateSeconds,
          trackingReferenceStats.trackingReferenceFusionAlignedIntegrateCount,
          trackingReferenceStats.trackingReferenceRoutineCadenceIntegrateSeconds,
          trackingReferenceStats.trackingReferenceRoutineCadenceIntegrateCount,
          trackingReferenceStats.trackingReferenceLowOverlapIntegrateSeconds,
          trackingReferenceStats.trackingReferenceLowOverlapIntegrateCount,
          trackingReferenceStats.trackingReferenceBootstrapIntegrateSeconds,
          trackingReferenceStats.trackingReferenceBootstrapIntegrateCount,
          trackingReferenceStats.trackingReferenceOtherIntegrateSeconds,
          trackingReferenceStats.trackingReferenceOtherIntegrateCount);
  double meshExportSec = 0.0;
  if (outputOptions.exportOctreeTsdfMesh) {
    const auto meshExportStartTime = std::chrono::steady_clock::now();
    if (!ExportPlyFile(octreeMesh, kTrackingV3OctreeTsdfFusionMeshPly)) {
      return -1;
    }
    const auto meshExportEndTime = std::chrono::steady_clock::now();
    meshExportSec = secondsBetween(meshExportStartTime, meshExportEndTime);
  }

  const auto smokeEndTime = std::chrono::steady_clock::now();
  LogInfo("TRACKING_V3_CUDA_TSDF_STATE_FINAL_SUMMARY enabled={} voxelSizeMm={:.3f} gridDim={}x{}x{} compiledWithCuda={} available={} allocated={} voxelCapacity={} allocatedBytes={} residentFrameCapacity={} residentFrameBytes={} selectedDevice={} allocateSec={:.6f} resetSec={:.6f} resetCount={} originInitialized={} originMm={:.3f},{:.3f},{:.3f} integrationAttempts={} integrationSuccess={} integrationFallback={} uploadedPoints={} integratedPoints={} droppedPoints={} updatedVoxels={} residentFrameUploads={} residentFrameUploadReuse={} residentFramePoints={} referenceOutputSupported={} orderedReferenceOutputSupported={} raycastReferenceOutputSupported={} usedForTrackingReference={} integrationPackSec={:.6f} integrationUploadSec={:.6f} integrationKernelSec={:.6f} status={}",
          cudaTsdfStateOptions.enabled,
          cudaTsdfStateOptions.voxelSizeMm,
          cudaTsdfStateOptions.gridDimX,
          cudaTsdfStateOptions.gridDimY,
          cudaTsdfStateOptions.gridDimZ,
          cudaTsdfState.stats().compiledWithCuda,
          cudaTsdfState.stats().available,
          cudaTsdfState.stats().allocated,
          static_cast<unsigned long long>(cudaTsdfState.stats().voxelCapacity),
          static_cast<unsigned long long>(cudaTsdfState.stats().allocatedBytes),
          static_cast<unsigned long long>(cudaTsdfState.stats().residentFrameCapacity),
          static_cast<unsigned long long>(cudaTsdfState.stats().residentFrameBytes),
          cudaTsdfState.stats().selectedDevice,
          cudaTsdfState.stats().allocateSeconds,
          cudaTsdfState.stats().resetSeconds,
          cudaTsdfState.stats().resetCount,
          cudaTsdfState.stats().originInitialized,
          cudaTsdfState.stats().originX,
          cudaTsdfState.stats().originY,
          cudaTsdfState.stats().originZ,
          cudaTsdfState.stats().integrationAttemptCount,
          cudaTsdfState.stats().integrationSuccessCount,
          cudaTsdfState.stats().integrationFallbackCount,
          static_cast<unsigned long long>(cudaTsdfState.stats().uploadedPointCount),
          static_cast<unsigned long long>(cudaTsdfState.stats().integratedPointCount),
          static_cast<unsigned long long>(cudaTsdfState.stats().droppedPointCount),
          static_cast<unsigned long long>(cudaTsdfState.stats().updatedVoxelCount),
          static_cast<unsigned long long>(cudaTsdfState.stats().residentFrameUploadCount),
          static_cast<unsigned long long>(cudaTsdfState.stats().residentFrameUploadReuseCount),
          static_cast<unsigned long long>(cudaTsdfState.stats().residentFramePointCount),
          cudaTsdfState.stats().referenceOutputSupported,
          cudaTsdfState.stats().orderedReferenceOutputSupported,
          cudaTsdfState.stats().raycastReferenceOutputSupported,
          cudaTsdfState.stats().usedForTrackingReference,
          cudaTsdfState.stats().integrationPackSeconds,
          cudaTsdfState.stats().integrationUploadSeconds,
          cudaTsdfState.stats().integrationKernelSeconds,
          toString(cudaTsdfState.stats().status));
  const double v3LoadFramesSec = secondsBetween(smokeStartTime, framesLoadedTime);
  const double v3RuntimeRunSec = secondsBetween(runtimeStartTime, runtimeEndTime);
  const double v3RuntimeRunSourceNeutralSec =
      std::max(0.0, v3RuntimeRunSec - inputConsumerWaitSeconds);
  const double v3TotalSec = secondsBetween(smokeStartTime, smokeEndTime);
  const double v3TotalSourceNeutralSec =
      std::max(0.0, v3TotalSec - inputConsumerWaitSeconds);
  const double meshExtractSec =
      secondsBetween(meshExtractStartTime, meshExtractEndTime);
  LogInfo("TRACKING_V3_SMOKE_TIMING loadFramesSec={:.3f} runtimeRunSec={:.3f} runtimeRunSourceNeutralSec={:.3f} inputProducerLoadSec={:.3f} inputConsumerWaitSec={:.3f} diagnosticsSec={:.3f} pointMapSnapshotSec={:.3f} meshExtractSec={:.3f} meshServiceExtractSec={:.3f} meshPcaSummarySec={:.3f} meshExportSec={:.3f} totalSec={:.3f} totalSourceNeutralSec={:.3f}",
          v3LoadFramesSec,
          v3RuntimeRunSec,
          v3RuntimeRunSourceNeutralSec,
          inputProducerLoadSeconds,
          inputConsumerWaitSeconds,
          secondsBetween(runtimeEndTime, diagnosticsEndTime),
          pointMapSnapshotSec,
          meshExtractSec,
          meshServiceExtractSec,
          meshPcaSummarySec,
          meshExportSec,
          v3TotalSec,
          v3TotalSourceNeutralSec);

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
    gCurrentLogFilePath = log_dir;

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
  const auto processStartTime = std::chrono::steady_clock::now();
  const auto secondsBetween = [](const std::chrono::steady_clock::time_point &a,
                                 const std::chrono::steady_clock::time_point &b) {
    return std::chrono::duration<double>(b - a).count();
  };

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
  int startIdx = 30;      // 起始ID
  int step = 1;           // 步长
  int endIdx = 70;        // 结束ID
  int nFPS = 22;          // 模拟输入帧率
  int legacyFeedSleepMsOverride = -1; // harness-only override; negative keeps nFPS pacing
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
  if (argc >= 9) {
    legacyFeedSleepMsOverride = std::atoi(argv[8]);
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
  TrackingV3SmokeOutputOptions trackingV3SmokeOutputOptions;
  trackingV3SmokeOutputOptions.exportDiagnosticPointClouds =
      GetEnvFlagOrDefault(
          "SLAM_SAMPLE_EXPORT_TRACKING_V3_DIAGNOSTIC_POINTCLOUDS", false);
  trackingV3SmokeOutputOptions.exportPointCloudSurfaceMap =
      GetEnvFlagOrDefault("SLAM_SAMPLE_EXPORT_TRACKING_V3_POINT_SURFACE_MAP",
                          false);
  trackingV3SmokeOutputOptions.exportOctreeTsdfMesh =
      GetEnvFlagOrDefault("SLAM_SAMPLE_EXPORT_TRACKING_V3_TSDF_MESH",
                          exportMeshArtifacts);
  LogInfo("SlamSample runtime output options: printParams={}, vtkDisplay={}, exportMesh={}, trackingV3DiagnosticPointClouds={}, trackingV3PointSurfaceMap={}, trackingV3TsdfMesh={}, legacyFeedSleepMsOverride={}",
          printInitParams, enableVtkDisplay, exportMeshArtifacts,
          trackingV3SmokeOutputOptions.exportDiagnosticPointClouds,
          trackingV3SmokeOutputOptions.exportPointCloudSurfaceMap,
          trackingV3SmokeOutputOptions.exportOctreeTsdfMesh,
          legacyFeedSleepMsOverride);

  cv::Mat cameraParamsQ = BuildLegacySlamSampleCameraMatrix();
  if (IsTrackingV3SmokeMode(endMode)) {
    const auto islandFilterOptions =
        LoadTrackingV3IslandFilterOptions(jsonConfig);
    auto legacyOctreeOptions =
        LoadTrackingV3LegacyOctreeOptions(jsonConfig);
    const auto cudaTsdfStateOptions =
        LoadTrackingV3CudaTsdfSurfaceStateOptions(jsonConfig);
    const auto legacyCamera =
        TrackingV3CameraModelFromLegacyMatrix(cameraParamsQ);
    if (legacyCamera.valid) {
      legacyOctreeOptions.fallbackCamera = legacyCamera;
    }
    const auto fusionEligibilityOptions =
        LoadTrackingV3FusionEligibilityOptions(jsonConfig);
    auto motionPriorOptions =
        LoadTrackingV3MotionPriorOptions(jsonConfig);
    const auto fallbackPolicy = LoadTrackingV3FallbackPolicy(jsonConfig);
    ApplyTrackingV3FallbackPolicy(fallbackPolicy, motionPriorOptions);
    ApplyTrackingV3MotionPriorExplicitOverrides(jsonConfig,
                                                motionPriorOptions);
    const auto diagnosticLkMotionPriorConfig =
        LoadTrackingV3DiagnosticLkMotionPriorConfig(jsonConfig,
                                                    motionPriorOptions);
    auto fineAlignerOptions = LoadTrackingV3FineAlignerOptions(jsonConfig);
    const auto coarseAlignerOptions =
        MakeLegacyRaycastParticleCoarseAlignerOptions(fineAlignerOptions);
    const auto poseValidatorOptions =
        LoadTrackingV3PoseValidatorOptions(jsonConfig, fusionEligibilityOptions);
    auto trackingV3ReferenceOptions = LoadTrackingV3ReferenceOptions(jsonConfig);
    auto trackingV3PipelineOptions = LoadTrackingV3PipelineOptions(jsonConfig);
    ApplyTrackingV3FallbackPolicy(fallbackPolicy, trackingV3ReferenceOptions);
    ApplyTrackingV3FallbackPolicy(fallbackPolicy, trackingV3PipelineOptions);
    ApplyTrackingV3FallbackPolicy(fallbackPolicy, fineAlignerOptions);
    LogInfo("SlamSample: Running Tracking V3 smoke mode '{}' with path={} startIdx={} endIdx={} step={}.",
            endMode, path, startIdx, endIdx, step);
    return RunTrackingV3Smoke(path, startIdx, endIdx, step,
                              IsTrackingV3Smoke20Mode(endMode),
                              islandFilterOptions,
                              legacyOctreeOptions,
                              cudaTsdfStateOptions,
                              fusionEligibilityOptions,
                              motionPriorOptions,
                              diagnosticLkMotionPriorConfig,
                              fineAlignerOptions,
                              coarseAlignerOptions,
                              poseValidatorOptions,
                              trackingV3PipelineOptions,
                              trackingV3ReferenceOptions,
                              fallbackPolicy,
                              trackingV3SmokeOutputOptions);
  }

  const auto legacyHarnessStartTime = std::chrono::steady_clock::now();
  // 1. 创建并初始化接口（使用JSON数据流配置, bool值为true则打印参数方便定位）
  SlamInterface slam;
  if (!slam.Init(jsonConfig, printInitParams)) {
    LogError("Failed to init SlamInterface.");
    return -1;
  }
  // 可选1.1 设置相机内参矩阵（如果需要实时配置，而不是从默认json文件读取）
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
  const auto legacyStartedTime = std::chrono::steady_clock::now();

#ifdef _CONSOLE
  // 可选：注册简单的回调函数
  slam.SetTrackingStatusCallback([](bool tracking) {
    LogInfo("[DefaultCallback] Tracking: {}", (tracking ? "ON" : "OFF"));
  });
  slam.SetChunkColorMeshCallback(
      [](mastercontrol::ScanChunkMesh &mesh, Eigen::Matrix4f &, int frameId) {
        std::size_t vertices = 0;
        std::size_t faces = 0;
        for (const auto &kv : mesh) {
          vertices += std::get<0>(kv.second).size();
          faces += std::get<3>(kv.second).size();
        }
        LogInfo("SLAM_SAMPLE_CHUNK_COLOR_MESH frameId={} chunks={} vertices={} faces={}",
                frameId, mesh.size(), vertices, faces);
      });
#endif // _CONSOLE

  // 3. 逐帧输入数据
  int id = 0;
  std::vector<LegacyFedFrame> legacyFedFrames;
  const int legacyFeedSleepMs =
      legacyFeedSleepMsOverride >= 0
          ? legacyFeedSleepMsOverride
          : (nFPS > 0 ? (1000 / nFPS) : 0);
  int legacyFeedSleepCount = 0;
  double legacyFeedSleepSec = 0.0;
  const auto feedStartTime = std::chrono::steady_clock::now();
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
    legacyFedFrames.push_back(
        LegacyFedFrame{id, i, folder.string()});
    slam.InputFrameMat(imgDepth, imgColor, imgNorm, imgMask, id);

    if (id % 10 == 0) {
      LogInfo("Fed frame id={}", id);
    } else {
      LogDebug("Fed frame id={}", id);
    }

    // 为了观察后台优化器的多次触发，手动降低输入速度，模拟帧率为nFPS
    const auto feedSleepStartTime = std::chrono::steady_clock::now();
    if (legacyFeedSleepMs > 0) {
      std::this_thread::sleep_for(std::chrono::milliseconds(legacyFeedSleepMs));
    }
    const auto feedSleepEndTime = std::chrono::steady_clock::now();
    legacyFeedSleepSec += secondsBetween(feedSleepStartTime, feedSleepEndTime);
    legacyFeedSleepCount++;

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
  const auto feedEndTime = std::chrono::steady_clock::now();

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
  const auto finishStartTime = std::chrono::steady_clock::now();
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
  const auto finishEndTime = std::chrono::steady_clock::now();

  // 6. 可选保存最终融合结果。此处未必经过二次优化，避免使用 AftOpt 命名。
  double meshExtractSec = 0.0;
  double meshExportSec = 0.0;
  if (enableVtkDisplay || exportMeshArtifacts) {
    const auto meshExtractStartTime = std::chrono::steady_clock::now();
    mastercontrol::MeshData finalFusionMeshFront;
    slam.GetFusionData(finalFusionMeshFront, true, true);
    const auto meshExtractEndTime = std::chrono::steady_clock::now();
    meshExtractSec += secondsBetween(meshExtractStartTime, meshExtractEndTime);
    if (enableVtkDisplay) {
      ShowMeshVTK(finalFusionMeshFront, "Self destroying in few seconds", 5);
    }
    if (exportMeshArtifacts) {
      const auto meshExportStartTime = std::chrono::steady_clock::now();
      ExportPlyFile(finalFusionMeshFront, kFinalFusionFrontPly);
      const auto meshExportEndTime = std::chrono::steady_clock::now();
      meshExportSec += secondsBetween(meshExportStartTime, meshExportEndTime);
    }
  }
  if (enableVtkDisplay || exportMeshArtifacts) {
    const auto meshExtractStartTime = std::chrono::steady_clock::now();
    mastercontrol::MeshData finalFusionMeshBack;
    slam.GetFusionData(finalFusionMeshBack, true, false);
    const auto meshExtractEndTime = std::chrono::steady_clock::now();
    meshExtractSec += secondsBetween(meshExtractStartTime, meshExtractEndTime);
    if (enableVtkDisplay) {
      ShowMeshVTK(finalFusionMeshBack, "Self destroying in few seconds", 5);
    }
    if (exportMeshArtifacts && MeshHasVertices(finalFusionMeshBack)) {
      const auto meshExportStartTime = std::chrono::steady_clock::now();
      ExportPlyFile(finalFusionMeshBack, kFinalFusionBackPly);
      const auto meshExportEndTime = std::chrono::steady_clock::now();
      meshExportSec += secondsBetween(meshExportStartTime, meshExportEndTime);
    } else if (exportMeshArtifacts) {
      LogDebug("SlamSample: Skip {} export because background fusion field is empty.",
               kFinalFusionBackPly);
    }
  }
  if (endMode != "stop") {
    slam.Stop();
  }
  const auto stopEndTime = std::chrono::steady_clock::now();
  const auto diagnosticsStartTime = std::chrono::steady_clock::now();
  ExportLegacyWorldPoseDiagnosticsFromLog(gCurrentLogFilePath, legacyFedFrames);
  const auto diagnosticsEndTime = std::chrono::steady_clock::now();
  const double legacyInitSec =
      secondsBetween(legacyHarnessStartTime, legacyStartedTime);
  const double legacyFeedFramesSec = secondsBetween(feedStartTime, feedEndTime);
  const double legacyFinishSec = secondsBetween(finishStartTime, finishEndTime);
  const double legacyStopSec = secondsBetween(finishEndTime, stopEndTime);
  const double legacyDiagnosticsSec =
      secondsBetween(diagnosticsStartTime, diagnosticsEndTime);
  const double legacyRuntimeRunSec = secondsBetween(feedStartTime, finishEndTime);
  const double legacyTotalSec =
      secondsBetween(legacyHarnessStartTime, diagnosticsEndTime);
  const double legacyProcessTotalSec =
      secondsBetween(processStartTime, diagnosticsEndTime);
  const double legacyFeedSleepExpectedSec =
      static_cast<double>(legacyFeedSleepCount * legacyFeedSleepMs) / 1000.0;
  const double legacyRuntimeRunNoFeedSleepSec =
      legacyRuntimeRunSec > legacyFeedSleepSec
          ? legacyRuntimeRunSec - legacyFeedSleepSec
          : 0.0;
  const double legacyTotalNoFeedSleepSec =
      legacyTotalSec > legacyFeedSleepSec ? legacyTotalSec - legacyFeedSleepSec
                                          : 0.0;
  LogInfo("SLAM_SAMPLE_LEGACY_TIMING initSec={:.3f} feedFramesSec={:.3f} fedFrames={} feedSleepMs={} feedSleepCount={} feedSleepExpectedSec={:.3f} feedSleepSec={:.3f} finishSec={:.3f} meshExtractSec={:.3f} meshExportSec={:.3f} stopSec={:.3f} diagnosticsSec={:.3f} runtimeRunSec={:.3f} runtimeRunNoFeedSleepSec={:.3f} totalSec={:.3f} totalNoFeedSleepSec={:.3f} processTotalSec={:.3f}",
          legacyInitSec,
          legacyFeedFramesSec,
          id,
          legacyFeedSleepMs,
          legacyFeedSleepCount,
          legacyFeedSleepExpectedSec,
          legacyFeedSleepSec,
          legacyFinishSec,
          meshExtractSec,
          meshExportSec,
          legacyStopSec,
          legacyDiagnosticsSec,
          legacyRuntimeRunSec,
          legacyRuntimeRunNoFeedSleepSec,
          legacyTotalSec,
          legacyTotalNoFeedSleepSec,
          legacyProcessTotalSec);
  if (auto *logger = aftercure::Log::GetLog()) {
    logger->flush();
  }
  return 0;
}
