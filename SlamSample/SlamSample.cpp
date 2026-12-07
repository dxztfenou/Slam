#include "SlamInterface.h"
#include "TrackingV3GoFreeze.h"
#include "TrackingV3GoFusion.h"
#include "TrackingV3PacedReplay.h"
#include "TrackingV3RevisitReplay.h"
#include "TrackingV3SparseReplay.h"

#include "Log.h"
#include "Utils/ReplayCameraConfig.h"
#include "TrackingV3/Align/PriorPoseFineAligner.h"
#include "TrackingV3/Backend/CudaRuntimeAvailability.h"
#include "TrackingV3/Backend/CudaTsdfSurfaceState.h"
#include "TrackingV3/Coarse/LegacyRaycastParticleCoarseAligner.h"
#include "TrackingV3/Commit/AcceptedFrameMapProjections.h"
#include "TrackingV3/Commit/AcceptedFrameStore.h"
#include "TrackingV3/Init/HighestConfidencePoseInitializer.h"
#include "TrackingV3/Map/LegacyOctreeTsdfBackend.h"
#include "TrackingV3/Map/PointCloudSurfaceMap.h"
#include "TrackingV3/Map/TrackingFusionSurfaceMap.h"
#include "TrackingV3/Metrics/CollectingTrackingMetricsSink.h"
#include "TrackingV3/Metrics/StreamingTrackingMetricsSink.h"
#include "TrackingV3/Optimization/LoopClosureTypes.h"
#include "TrackingV3/Optimization/OptimizationScheduler.h"
#include "TrackingV3/Pose/SequentialSurfacePoseProvider.h"
#include "TrackingV3/Pipeline/BasicTrackingPipeline.h"
#include "TrackingV3/Preprocess/PassThroughPreprocessStage.h"
#include "TrackingV3/Preprocess/SurfaceFrameIslandFilter.h"
#include "TrackingV3/Prior/DiagnosticMotionPriorEstimator.h"
#include "TrackingV3/Prior/LkMotionPriorEstimator.h"
#include "TrackingV3/Prior/SequentialMotionPriorEstimator.h"
#include "TrackingV3/Publish/StreamingResultPublisher.h"
#include "TrackingV3/Quality/StaticFrameQualityEvaluator.h"
#include "TrackingV3/Recovery/LegacyFeatureReLOCAdapter.h"
#include "TrackingV3/Reference/CpuSurfaceMapTrackingReferenceMapService.h"
#include "TrackingV3/Reference/CudaResidentTrackingMapBackend.h"
#include "TrackingV3/Reference/SurfaceMapReferenceProvider.h"
#include "TrackingV3/Reference/TrackingReferenceSurfaceMapService.h"
#include "TrackingV3/Runtime/SourceDrivenTrackingRuntime.h"
#include "TrackingV3/Runtime/TrackingV3ComponentGraph.h"
#include "TrackingV3/Runtime/TrackingV3Config.h"
#include "TrackingV3/Runtime/TrackingV3SessionFactory.h"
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
#include <Eigen/Geometry>
#include <opencv2/opencv.hpp>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <thread>
#include <unordered_map>
#include <unordered_set>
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
constexpr const char *kTrackingV3OctreeTsdfFusionMeshPly = kFinalFusionFrontPly;
constexpr const char *kTrackingV3PoseDiagnosticsCsv =
    "TrackingV3PoseDiagnostics.csv";
constexpr const char *kTrackingV3ReLOCPoseChainDiagnosticsCsv =
    "TrackingV3ReLOCPoseChainDiagnostics.csv";
constexpr const char *kTrackingV3MotionPriorDiagnosticsCsv =
    "TrackingV3MotionPriorDiagnostics.csv";
constexpr const char *kTrackingV3WorldPoseDiagnosticsCsv =
    "TrackingV3WorldPoseDiagnostics.csv";
constexpr const char *kTrackingV3WorldPoseTextDump =
    "TrackingV3WorldPoses.txt";
constexpr const char *kTrackingV3OptimizedPoseOverlayCsv =
    "TrackingV3OptimizedPoseOverlay.csv";
constexpr const char *kTrackingV3PoseGraphEdgeDiagnosticsCsv =
    "TrackingV3PoseGraphEdgeDiagnostics.csv";
constexpr const char *kTrackingV3Go4ShadowRefusionPrefix =
    "FinalFusionFront_go4_shadow";
constexpr const char *kTrackingV3ReferenceDiagnosticsCsv =
    "TrackingV3ReferenceDiagnostics.csv";
constexpr const char *kLegacyWorldPoseDiagnosticsCsv =
    "LegacyWorldPoseDiagnostics.csv";
constexpr const char *kLegacyWorldPoseTextDump =
    "LegacyWorldPoses.txt";

class TrackingV3DiagnosticMetricsTee final
    : public aidite::slam::tracking_v3::TrackingMetricsSink {
public:
  TrackingV3DiagnosticMetricsTee(
      aidite::slam::tracking_v3::TrackingMetricsSink &primary,
      aidite::slam::tracking_v3::CollectingTrackingMetricsSink &diagnostics)
      : primary_(primary), diagnostics_(diagnostics) {}

  aidite::slam::tracking_v3::TrackingStatusCode publishFrameSummary(
      const aidite::slam::tracking_v3::TrackingFrameSummary &summary) override {
    const auto primaryStatus = primary_.publishFrameSummary(summary);
    const auto diagnosticStatus = diagnostics_.publishFrameSummary(summary);
    return primaryStatus == aidite::slam::tracking_v3::TrackingStatusCode::Ok
               ? diagnosticStatus
               : primaryStatus;
  }

  aidite::slam::tracking_v3::TrackingStatusCode publishFrameSourceSummary(
      const aidite::slam::tracking_v3::TrackingFrameSourceSummary &summary) override {
    const auto primaryStatus = primary_.publishFrameSourceSummary(summary);
    const auto diagnosticStatus = diagnostics_.publishFrameSourceSummary(summary);
    return primaryStatus == aidite::slam::tracking_v3::TrackingStatusCode::Ok
               ? diagnosticStatus
               : primaryStatus;
  }

  aidite::slam::tracking_v3::TrackingStatusCode publishStageLog(
      const aidite::slam::tracking_v3::TrackingStageLogRecord &record) override {
    const auto primaryStatus = primary_.publishStageLog(record);
    const auto diagnosticStatus = diagnostics_.publishStageLog(record);
    return primaryStatus == aidite::slam::tracking_v3::TrackingStatusCode::Ok
               ? diagnosticStatus
               : primaryStatus;
  }

private:
  aidite::slam::tracking_v3::TrackingMetricsSink &primary_;
  aidite::slam::tracking_v3::CollectingTrackingMetricsSink &diagnostics_;
};
constexpr const char *kLegacyWorldPoseSummaryJson =
    "LegacyWorldPoseSummary.json";
constexpr int kTrackingV3SmokeFrameCount = 20;
constexpr const char *kTrackingV3GoPairManifest = "TrackingV3GoPair.json";

struct TrackingV3SmokeOutputOptions {
  bool exportDiagnosticPointClouds = false;
  bool exportPointCloudSurfaceMap = false;
  bool exportOctreeTsdfMesh = false;
  bool exportGoMeshPair = false;
  std::optional<std::array<int, 2>> reviewedGoEdgeSources;
  std::optional<tracking_v3_go::FreezeSource> freeze;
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

std::string FormatRt3x4ForLog(const Eigen::Matrix4f &pose) {
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(6);
  for (int row = 0; row < 3; ++row) {
    if (row != 0) {
      oss << "; ";
    }
    oss << pose(row, 0) << ' ' << pose(row, 1) << ' ' << pose(row, 2) << ' '
        << pose(row, 3);
  }
  return oss.str();
}

double PoseTranslationDeltaMm(const Eigen::Matrix4f &before,
                              const Eigen::Matrix4f &after) {
  return static_cast<double>(
      (after.block<3, 1>(0, 3) - before.block<3, 1>(0, 3)).norm());
}

double PoseRotationDeltaRad(const Eigen::Matrix4f &before,
                            const Eigen::Matrix4f &after) {
  Eigen::Quaterniond rotationDelta(
      before.block<3, 3>(0, 0).cast<double>().transpose() *
      after.block<3, 3>(0, 0).cast<double>());
  if (!rotationDelta.coeffs().allFinite() || rotationDelta.norm() <= 0.0) {
    return 0.0;
  }
  rotationDelta.normalize();
  return Eigen::AngleAxisd(rotationDelta).angle();
}

void WriteMatrix4CsvFields(std::ostream &csv, const Eigen::Matrix4f &pose) {
  for (int row = 0; row < 4; ++row) {
    for (int col = 0; col < 4; ++col) {
      csv << ',' << pose(row, col);
    }
  }
}

void WriteMatrix4CsvHeader(std::ostream &csv, const std::string &prefix) {
  for (int row = 0; row < 4; ++row) {
    for (int col = 0; col < 4; ++col) {
      csv << ',' << prefix << row << col;
    }
  }
}

const char *ToCsvString(aidite::slam::tracking_v3::PoseGraphEdgeKind kind) {
  switch (kind) {
  case aidite::slam::tracking_v3::PoseGraphEdgeKind::Sequential:
    return "Sequential";
  case aidite::slam::tracking_v3::PoseGraphEdgeKind::SurfaceRevisit:
    return "SurfaceRevisit";
  default:
    return "Unknown";
  }
}

std::string FormatSurfaceRevisitRejectReasonCounts(
    const aidite::slam::tracking_v3::SurfaceRevisitEdgeDiagnosticsSummary
        &summary) {
  std::ostringstream oss;
  bool wrote = false;
  for (std::size_t i = 0; i < summary.rejectReasonCounts.size(); ++i) {
    const std::size_t count = summary.rejectReasonCounts[i];
    if (count == 0U) {
      continue;
    }
    if (wrote) {
      oss << ';';
    }
    oss << aidite::slam::tracking_v3::toString(
               static_cast<aidite::slam::tracking_v3::SurfaceRevisitRejectReason>(
                   i))
        << '=' << count;
    wrote = true;
  }
  return wrote ? oss.str() : "none";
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
         mode == "tracking-v3-smoke" || mode == "tracking-v3-smoke20" ||
         mode == "v3-go-pair" || mode == "v3-go-freeze";
}

bool IsTrackingV3Smoke20Mode(const std::string &endMode) {
  const std::string mode = LowerAscii(endMode);
  return mode == "v3-smoke20" || mode == "tracking-v3-smoke20";
}

struct TrackingV3SmokeFramePayload {
  cv::Mat depth;
  cv::Mat normal;
  cv::Mat color;
  cv::Mat mask;
  std::vector<unsigned char> validity;
  std::vector<unsigned char> colorsRgb;
};

struct TrackingV3SmokeFrame {
  int sourceIndex = -1;
  std::string sourceFolder;
  int frameId = -1;
  std::shared_ptr<TrackingV3SmokeFramePayload> payload;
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

bool BuildTrackingV3SmokeSurfaceFrame(
    TrackingV3SmokeFrame &frame,
    const aidite::slam::tracking_v3::SurfaceFrameIslandFilterOptions
        &islandFilterOptions,
    const aidite::slam::tracking_v3::SurfaceCameraModel &cameraModel) {
  using namespace aidite::slam::tracking_v3;

  if (!frame.payload) {
    LogError("TrackingV3 smoke frame {} has no payload.", frame.sourceIndex);
    return false;
  }
  auto &payload = *frame.payload;

  if (payload.depth.empty() || payload.normal.empty() || payload.color.empty()) {
    LogError("TrackingV3 smoke frame {} has empty input images.",
             frame.sourceIndex);
    return false;
  }
  if (payload.depth.type() != CV_32FC3 || payload.normal.type() != CV_32FC3) {
    LogError("TrackingV3 smoke frame {} requires CV_32FC3 depth/normal, got depthType={} normalType={}.",
             frame.sourceIndex, payload.depth.type(), payload.normal.type());
    return false;
  }
  if (payload.color.type() != CV_8UC3) {
    LogError("TrackingV3 smoke frame {} requires CV_8UC3 color, got colorType={}.",
             frame.sourceIndex, payload.color.type());
    return false;
  }
  if (payload.depth.rows != payload.normal.rows ||
      payload.depth.cols != payload.normal.cols ||
      payload.depth.rows != payload.color.rows ||
      payload.depth.cols != payload.color.cols) {
    LogError("TrackingV3 smoke frame {} image extents mismatch.",
             frame.sourceIndex);
    return false;
  }

  const int rows = payload.depth.rows;
  const int cols = payload.depth.cols;
  payload.validity.assign(static_cast<std::size_t>(rows) *
                            static_cast<std::size_t>(cols),
                        0);
  payload.colorsRgb.assign(static_cast<std::size_t>(rows) *
                             static_cast<std::size_t>(cols) * 3U,
                         0);
  frame.rawValidCount = 0;
  frame.filteredValidCount = 0;
  frame.islandRemovedCount = 0;
  frame.islandComponentCount = 0;
  frame.islandRemovedComponentCount = 0;

  for (int v = 0; v < rows; ++v) {
    const auto *depthRow = payload.depth.ptr<cv::Vec3f>(v);
    const auto *colorRow = payload.color.ptr<cv::Vec3b>(v);
    auto *validRow =
        payload.validity.data() +
        static_cast<std::size_t>(v) * static_cast<std::size_t>(cols);
    auto *rgbRow =
        payload.colorsRgb.data() +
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
      reinterpret_cast<const float *>(payload.depth.ptr<cv::Vec3f>(0));
  islandFilterInput.width = cols;
  islandFilterInput.height = rows;
  islandFilterInput.positionChannels = 3;
  islandFilterInput.validity = payload.validity.data();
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
  descriptor.source.sourceFrame = payload.depth.data;
  descriptor.source.legacyFrame = payload.depth.data;
  descriptor.source.legacyPointImageFrame = nullptr;
  descriptor.source.ownerToken = frame.payload.get();

  SurfaceFrame surfaceFrame(descriptor, frame.payload);
  const auto image3 = SurfaceTensorShape::image(rows, cols, 3);
  const auto image1 = SurfaceTensorShape::image(rows, cols, 1);
  const bool tensorsAttached =
      surfaceFrame.storage().setTensor(SurfaceTensor::external(
          SurfaceAttributeKey::Positions, SurfaceScalarType::Float32, image3,
          payload.depth.ptr<void>(0), FrameResidency::HostOnly)) ==
          TrackingStatusCode::Ok &&
      surfaceFrame.storage().setTensor(SurfaceTensor::external(
          SurfaceAttributeKey::Normals, SurfaceScalarType::Float32, image3,
          payload.normal.ptr<void>(0), FrameResidency::HostOnly)) ==
          TrackingStatusCode::Ok &&
      surfaceFrame.storage().setTensor(SurfaceTensor::external(
          SurfaceAttributeKey::Colors, SurfaceScalarType::UInt8, image3,
          payload.colorsRgb.data(), FrameResidency::HostOnly)) ==
          TrackingStatusCode::Ok &&
      surfaceFrame.storage().setTensor(SurfaceTensor::external(
          SurfaceAttributeKey::Validity, SurfaceScalarType::UInt8, image1,
          payload.validity.data(), FrameResidency::HostOnly)) ==
          TrackingStatusCode::Ok;
  if (!tensorsAttached) {
    LogError("TrackingV3 smoke frame {} failed to attach SurfaceFrame tensors.",
             frame.sourceIndex);
    return false;
  }

  if (!payload.mask.empty() && payload.mask.type() == CV_8UC1 &&
      payload.mask.rows == rows && payload.mask.cols == cols) {
    (void)surfaceFrame.storage().setTensor(SurfaceTensor::external(
        SurfaceAttributeKey::Labels, SurfaceScalarType::UInt8, image1,
        payload.mask.ptr<void>(0), FrameResidency::HostOnly));
  }
  if (surfaceFrame.captureStorage(frame.payload) != TrackingStatusCode::Ok) {
    LogError("TrackingV3 smoke frame {} failed to capture immutable FrameHandle.",
             frame.sourceIndex);
    return false;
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
  frame.payload = std::make_shared<TrackingV3SmokeFramePayload>();
  frame.payload->depth =
      ContinuousClone(cv::imread(fileDepth.string(), cv::IMREAD_UNCHANGED));
  frame.payload->normal =
      ContinuousClone(cv::imread(fileNorm.string(), cv::IMREAD_UNCHANGED));
  frame.payload->color =
      ContinuousClone(cv::imread(fileColor.string(), cv::IMREAD_UNCHANGED));
  if (std::filesystem::exists(fileMask)) {
    frame.payload->mask =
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

const char *ReferenceNativeViewKindName(
    aidite::slam::tracking_v3::ReferenceNativeViewKind kind) {
  using aidite::slam::tracking_v3::ReferenceNativeViewKind;
  switch (kind) {
  case ReferenceNativeViewKind::None:
    return "none";
  case ReferenceNativeViewKind::LegacyPointImage:
    return "legacyPointImage";
  }
  return "unknown";
}

const char *RaycastViewPoseSourceName(int source) {
  switch (source) {
  case 1:
    return "lastAccepted";
  case 2:
    return "predicted";
  default:
    return "none";
  }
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

const char *ReferenceRequestAnchorSourceName(
    aidite::slam::tracking_v3::ReferenceRequestAnchorSource source) {
  using aidite::slam::tracking_v3::ReferenceRequestAnchorSource;
  switch (source) {
  case ReferenceRequestAnchorSource::Unknown:
    return "unknown";
  case ReferenceRequestAnchorSource::AcceptedState:
    return "acceptedState";
  case ReferenceRequestAnchorSource::ReferenceAnchor:
    return "referenceAnchor";
  case ReferenceRequestAnchorSource::CommittedAcceptedRecord:
    return "committedAcceptedRecord";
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
  case TrackingFusionReferenceDecision::DiagnosticOnly:
    return "diagnosticOnly";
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
    return "acceptedCoarseValidation";
  case 5:
    return "provisionalRecoveryConfirmation";
  default:
    if (attemptKind >= 10) {
      return "priorHypothesis";
    }
    return "unknown";
  }
}

const char *RecoveryNoWorkReasonName(int reason) {
  switch (reason) {
  case 0:
    return "none";
  case 1:
    return "noAlternativeHypothesis";
  case 2:
    return "selectedDirectParticlePrior";
  case 3:
    return "retryOptionsDisabled";
  case 4:
    return "legacyReferenceUnavailable";
  case 5:
    return "alreadyUsesTsdfRaycast";
  case 6:
    return "noRetryConditionMatched";
  case 7:
    return "lostRecoveryEscalationDeferred";
  default:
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

  const auto worldPoseCsv =
      std::filesystem::current_path() / kLegacyWorldPoseDiagnosticsCsv;
  const auto worldPoseText =
      std::filesystem::current_path() / kLegacyWorldPoseTextDump;
  const auto summaryJson =
      std::filesystem::current_path() / kLegacyWorldPoseSummaryJson;
  if (WriteLegacyWorldPoseTextDump(records, worldPoseText)) {
    LogInfo("LEGACY_WORLD_POSE_TEXT_DUMP file={} rows={}",
            worldPoseText.filename().string(), records.size());
  }
  return WriteLegacyWorldPoseDiagnosticsCsv(records, fedFrames, worldPoseCsv,
                                            summaryJson);
}

bool WriteTrackingV3WorldPoseDiagnosticsCsv(
    const std::vector<TrackingV3SmokeFrameInfo> &frames,
    const aidite::slam::tracking_v3::AcceptedFrameStore &acceptedFrames,
    const std::vector<aidite::slam::tracking_v3::TrackingFrameSummary>
        &frameSummaries,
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

  const auto committedRecords = acceptedFrames.committedRecords();
  std::unordered_map<int, const aidite::slam::tracking_v3::AcceptedFrameRecord *>
      committedRecordByFrameId;
  committedRecordByFrameId.reserve(committedRecords.size());
  std::unordered_map<int, int> committedOrdinalByFrameId;
  committedOrdinalByFrameId.reserve(committedRecords.size());
  for (std::size_t i = 0; i < committedRecords.size(); ++i) {
    committedRecordByFrameId[committedRecords[i].frameId] =
        &committedRecords[i];
    committedOrdinalByFrameId[committedRecords[i].frameId] =
        static_cast<int>(committedRecords[i].commitOrdinal);
  }
  std::unordered_map<
      int, const aidite::slam::tracking_v3::TrackingFrameSummary *>
      frameSummaryByFrameId;
  frameSummaryByFrameId.reserve(frameSummaries.size());
  for (const auto &summary : frameSummaries) {
    frameSummaryByFrameId[summary.frameId] = &summary;
  }
  std::unordered_set<int> confirmedProvisionalFrameIds;
  for (const auto &summary : frameSummaries) {
    if (summary.currentFrameConfirmsPendingRecovery &&
        summary.pendingRecoveryFrameId >= 0) {
      confirmedProvisionalFrameIds.insert(summary.pendingRecoveryFrameId);
    }
  }

  csv << "frameId,sourceIndex,sourceFolder,hasWorldPose,poseSource,"
         "rtRecordIndex,logOrdinal,tx,ty,tz,"
         "r00,r01,r02,r10,r11,r12,r20,r21,r22,"
         "m00,m01,m02,m03,m10,m11,m12,m13,"
         "m20,m21,m22,m23,m30,m31,m32,m33,"
         "stepTranslationMm,cumulativeTranslationMm,"
         "lostRecoveryEpisodeAnchorFrameId,"
         "contextAcceptedRecoveryEpisodeId,contextAcceptedPoseFingerprint,"
         "contextAcceptedSequenceFingerprint,acceptedRecoveryEpisodeId,"
         "acceptedPoseFingerprint,acceptedSequenceFingerprint,"
         "acceptedTrackingMapIntegrated\n";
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
    const auto frameSummaryIt = frameSummaryByFrameId.find(frame.frameId);
    const auto *frameSummary =
        frameSummaryIt != frameSummaryByFrameId.end()
            ? frameSummaryIt->second
            : nullptr;
    const auto committedIt = committedRecordByFrameId.find(frame.frameId);
    const bool hasCommittedRecord =
        committedIt != committedRecordByFrameId.end();
    const bool statePromotionDeferred =
        hasCommittedRecord &&
        committedIt->second->mapRequest.integrationMode ==
            aidite::slam::tracking_v3::SurfaceMapIntegrationMode::
                ReferenceOnlyProvisional;
    const bool provisionalConfirmed =
        statePromotionDeferred &&
        confirmedProvisionalFrameIds.count(frame.frameId) != 0U;
    const bool hasPose =
        hasCommittedRecord && (!statePromotionDeferred || provisionalConfirmed) &&
        committedIt->second->decision.poseValid;

    if (!hasPose) {
      missingFrameIds.push_back(frame.frameId);
      missingSourceIndices.push_back(frame.sourceIndex);
      csv << frame.frameId << ',' << frame.sourceIndex << ','
          << CsvEscape(frame.sourceFolder) << ",0,"
          << (statePromotionDeferred ? "v3-provisional-deferred" : "missing")
          << ",-1,-1";
      for (int emptyColumn = 0; emptyColumn < 30; ++emptyColumn) {
        csv << ',';
      }
      csv << ','
          << (frameSummary ? frameSummary->lostRecoveryEpisodeAnchorFrameId
                           : -1)
          << ','
          << (frameSummary ? frameSummary->contextAcceptedRecoveryEpisodeId
                           : 0U)
          << ','
          << (frameSummary ? frameSummary->contextAcceptedPoseFingerprint
                           : 0U)
          << ','
          << (frameSummary ? frameSummary->contextAcceptedSequenceFingerprint
                           : 0U)
          << ','
          << (frameSummary ? frameSummary->acceptedRecoveryEpisodeId : 0U)
          << ','
          << (frameSummary ? frameSummary->acceptedPoseFingerprint : 0U)
          << ','
          << (frameSummary ? frameSummary->acceptedSequenceFingerprint : 0U)
          << ','
          << ((frameSummary && frameSummary->acceptedTrackingMapIntegrated)
                  ? 1
                  : 0)
          << '\n';
      continue;
    }

    const auto &committedRecord = *committedIt->second;
    const Eigen::Matrix4f &pose = committedRecord.pose;
    const char *poseSource =
        statePromotionDeferred ? "v3-provisional-confirmed" : "v3-committed";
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
        << CsvEscape(frame.sourceFolder) << ",1," << poseSource << ','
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
        << cumulativeTranslation << ','
        << (frameSummary ? frameSummary->lostRecoveryEpisodeAnchorFrameId : -1)
        << ','
        << (frameSummary ? frameSummary->contextAcceptedRecoveryEpisodeId : 0U)
        << ','
        << (frameSummary ? frameSummary->contextAcceptedPoseFingerprint : 0U)
        << ','
        << (frameSummary ? frameSummary->contextAcceptedSequenceFingerprint
                         : 0U)
        << ',' << committedRecord.recoveryEpisodeId << ','
        << committedRecord.poseFingerprint << ','
        << committedRecord.sequenceFingerprint << ','
        << ((frameSummary && frameSummary->acceptedTrackingMapIntegrated) ? 1
                                                                          : 0)
        << '\n';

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

bool WriteTrackingV3OptimizedPoseOverlayCsv(
    const aidite::slam::tracking_v3::OptimizedPoseOverlay &overlay,
    const std::filesystem::path &fileName) {
  std::ofstream csv(fileName, std::ios::out | std::ios::trunc);
  if (!csv.is_open()) {
    LogWarn("TrackingV3 optimized pose overlay failed to open CSV: {}",
            fileName.string());
    return false;
  }

  csv << "commitOrdinal,frameId,poseValid,changed,deltaTranslationMm,"
         "deltaRotationRad";
  for (const char *prefix : {"tracking", "optimized"}) {
    for (int row = 0; row < 4; ++row) {
      for (int col = 0; col < 4; ++col) {
        csv << ',' << prefix << row << col;
      }
    }
  }
  csv << '\n' << std::fixed << std::setprecision(9);
  for (const auto &patch : overlay.poses) {
    csv << patch.node.commitOrdinal << ',' << patch.node.frameId << ','
        << (patch.poseValid ? 1 : 0) << ',' << (patch.changed ? 1 : 0) << ','
        << PoseTranslationDeltaMm(patch.trackingPose, patch.globalPose) << ','
        << PoseRotationDeltaRad(patch.trackingPose, patch.globalPose);
    WriteMatrix4CsvFields(csv, patch.trackingPose);
    WriteMatrix4CsvFields(csv, patch.globalPose);
    csv << '\n';
  }
  return true;
}

bool WriteTrackingV3PoseGraphEdgeDiagnosticsCsv(
    const aidite::slam::tracking_v3::OptimizedPoseOverlay &overlay,
    const std::filesystem::path &fileName) {
  std::ofstream csv(fileName, std::ios::out | std::ios::trunc);
  if (!csv.is_open()) {
    LogWarn("TrackingV3 pose graph edge diagnostics failed to open CSV: {}",
            fileName.string());
    return false;
  }

  csv << "kind,fromCommitOrdinal,fromFrameId,toCommitOrdinal,toFrameId,"
         "usedInGraph,recoveryContext,revisitStatus,residual,overlap,"
         "correspondenceCount,poseMismatchMm,robustWeight,switchedOut\n";
  csv << std::fixed << std::setprecision(9);
  for (const auto &edge : overlay.edgeDiagnostics) {
    csv << ToCsvString(edge.kind) << ',' << edge.from.commitOrdinal << ','
        << edge.from.frameId << ',' << edge.to.commitOrdinal << ','
        << edge.to.frameId << ',' << (edge.usedInGraph ? 1 : 0) << ','
        << (edge.recoveryContext ? 1 : 0) << ','
        << aidite::slam::tracking_v3::toString(edge.revisitStatus) << ','
        << edge.residual << ',' << edge.overlap << ','
        << edge.correspondenceCount << ',' << edge.poseMismatchMm << ','
        << edge.robustWeight << ',' << (edge.switchedOut ? 1 : 0) << '\n';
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
         "referenceSource,referenceValidCount,referenceSourceValidCount,"
         "referenceNativeViewKind,referenceNativeViewKindName,"
         "referenceNativeViewAvailable,referenceOrderedFrameAvailable,"
         "referenceOrderedPoseValid,referenceSupportsLargeUpdateRecovery,"
         "referencePointCount,"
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
         "frameSummaryAcceptedCommitOrdinal,"
         "frameSummaryAcceptedTrackingMapProjectionOrdinal,"
         "frameSummaryAcceptedMotionHistoryProjectionOrdinal,"
         "frameSummaryAcceptedMapProjectionFrameId,"
         "frameSummaryAcceptedMotionHistoryProjectionFrameId,"
         "frameSummaryAcceptedMotionHistorySize,"
         "frameSummaryAcceptedMapProjectionStatus,"
         "frameSummaryAcceptedMotionHistoryProjectionStatus,"
         "frameSummaryAcceptedMapProjectionUsesAcceptedHandle,"
         "frameSummaryAcceptedInputHandleMatchesRecord,"
         "frameSummaryAcceptedRecordCommitted,"
         "frameSummaryLostRecoveryEpisodeAnchorFrameId,"
         "frameSummaryContextAcceptedRecoveryEpisodeId,"
         "frameSummaryContextAcceptedPoseFingerprint,"
         "frameSummaryContextAcceptedSequenceFingerprint,"
         "frameSummaryAcceptedRecoveryEpisodeId,"
         "frameSummaryAcceptedPoseFingerprint,"
         "frameSummaryAcceptedSequenceFingerprint,"
         "frameSummaryAcceptedTrackingMapIntegrated,"
          "frameSummaryLastAcceptedPriorSource,"
          "frameSummaryLastAcceptedReferenceSource,"
          "frameSummaryStatePromotionDeferred,"
          "frameSummaryPendingRecoveryActiveAtFrameStart,"
          "frameSummaryPendingRecoveryWasContiguous,"
          "frameSummaryPendingRecoveryFrameId,"
          "frameSummaryCurrentFrameStartsPendingRecovery,"
          "frameSummaryCurrentFrameConfirmsPendingRecovery,"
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
           "frameSummaryRecoveryInitialAttemptRecoverable,"
           "frameSummaryRecoveryWorkAvailable,"
           "frameSummaryRecoveryNoWorkReason,"
           "frameSummaryRecoveryNoWorkReasonName,"
           "frameSummaryRecoveryInitialNeedsAlternativeHypothesis,"
          "frameSummaryRecoveryInitialLegacyIcpReferenceRescueAllowed,"
          "frameSummaryRecoveryInitialTsdfRetryAllowed,"
          "frameSummaryRecoveryInitialNativeTsdfRetryRequired,"
          "frameSummaryRecoveryInitialParticlePriorRetryAllowed,"
          "frameSummaryRecoveryInitialSelectedDirectParticlePrior,"
          "frameSummaryAcceptedFrameReferenceRescueSustainedLost,"
          "frameSummaryAcceptedFrameReferenceRescueAttemptNotAccepted,"
          "frameSummaryAcceptedFrameReferenceRescueUsesTsdfRaycast,"
          "frameSummaryAcceptedFrameReferenceRescueLowLegacyFixedReference,"
          "frameSummaryAcceptedFrameReferenceRescueAcceptedPoseValid,"
          "frameSummaryAcceptedFrameReferenceRescueAcceptedFrameAvailable,"
          "frameSummaryAcceptedFrameReferenceRescueEligible,"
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
         "frameSummaryAlignmentCandidateCount,"
         "frameSummarySelectedAlignmentCandidateSource,"
         "frameSummarySelectedAlignmentCandidateStatus,"
         "frameSummarySelectedAlignmentCandidatePoseValid,"
         "frameSummarySelectedAlignmentCandidateFitScore,"
         "frameSummarySelectedAlignmentCandidateUpdateMm,"
         "frameSummarySelectedAlignmentCandidateUpdateRad,"
         "frameSummarySelectedAlignmentCandidateStepFromLastAcceptedMm,"
         "frameSummarySelectedAlignmentCandidateStepFromLastAcceptedRad,"
         "frameSummaryAlignmentCandidateSummary,"
         "frameSummaryCoarseAttempted,"
         "frameSummaryCoarseUsed,"
         "frameSummaryCoarseSource,"
         "frameSummaryCoarseResidual,"
         "frameSummaryCoarseCorr,"
         "frameSummaryCoarseReferenceSource,"
         "frameSummaryCoarseReferenceFrameId,"
         "frameSummaryCoarseNativeReferenceUsed,"
         "frameSummaryCoarseFixedValid,frameSummaryCoarseMovingValid,"
         "frameSummaryCoarsePredictedSearchCenterUsed,"
         "frameSummaryCoarsePredictedSearchCenterSource,"
         "frameSummaryCoarsePredictedSearchCenterSourceName,"
         "frameSummaryCoarsePredictedSearchCenterStepMm,"
         "frameSummaryCoarsePredictedSearchCenterStepRad,"
         "frameSummaryCoarseInitialToRefinedMm,"
         "frameSummaryCoarseInitialToRefinedRad,"
         "frameSummaryReferenceValidCount,"
         "frameSummaryReferenceSourceValidCount,"
         "frameSummaryReferenceOverlap,"
         "frameSummaryReferenceSupportsLargeUpdateRecovery,"
         "frameSummarySelectedFromGuideFrame,"
         "frameSummaryReferenceRequestedSource,"
         "frameSummaryReferenceSelectionKind,"
         "frameSummaryReferenceDiagnosticOnly,"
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
         "initialCoarseFineReferenceStepValid,"
         "initialCoarseFineReferenceStepMm,"
         "initialCoarseFineReferenceStepRad,"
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
         "legacyIcpRetVal,legacyIcpStable,legacyIcpUsedNativeReference,"
         "legacyIcpUpdateMm,"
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
         "frameSummaryRelocSelectedCandidateSource,"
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
        << static_cast<int>(diagnostic.referenceSource) << ','
        << diagnostic.referenceValidCount << ','
        << diagnostic.referenceSourceValidCount << ','
        << static_cast<int>(diagnostic.referenceNativeViewKind) << ','
        << ReferenceNativeViewKindName(diagnostic.referenceNativeViewKind)
        << ','
        << (diagnostic.referenceNativeViewAvailable ? 1 : 0) << ','
        << (diagnostic.referenceOrderedFrameAvailable ? 1 : 0) << ','
        << (diagnostic.referenceOrderedPoseValid ? 1 : 0) << ','
        << (diagnostic.referenceSupportsLargeUpdateRecovery ? 1 : 0)
        << ','
        << diagnostic.referencePointCount << ','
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
        << (frameSummary ? frameSummary->acceptedCommitOrdinal : 0U)
        << ','
        << (frameSummary ? frameSummary->acceptedTrackingMapProjectionOrdinal : 0U)
        << ','
        << (frameSummary ? frameSummary->acceptedMotionHistoryProjectionOrdinal : 0U)
        << ','
        << (frameSummary ? frameSummary->acceptedMapProjectionFrameId : -1)
        << ','
        << (frameSummary ? frameSummary->acceptedMotionHistoryProjectionFrameId : -1)
        << ','
        << (frameSummary ? frameSummary->acceptedMotionHistorySize : 0U)
        << ','
        << static_cast<int>(frameSummary ? frameSummary->acceptedMapProjectionStatus
                                         : aidite::slam::tracking_v3::TrackingStatusCode::NotImplemented)
        << ','
        << static_cast<int>(frameSummary
                                ? frameSummary->acceptedMotionHistoryProjectionStatus
                                : aidite::slam::tracking_v3::TrackingStatusCode::NotImplemented)
        << ','
        << ((frameSummary != nullptr &&
             frameSummary->acceptedMapProjectionUsesAcceptedHandle)
                ? 1
                : 0)
        << ','
        << ((frameSummary != nullptr &&
             frameSummary->acceptedInputHandleMatchesRecord)
                ? 1
                : 0)
        << ','
        << ((frameSummary != nullptr && frameSummary->acceptedRecordCommitted)
                ? 1
                : 0)
        << ','
        << (frameSummary ? frameSummary->lostRecoveryEpisodeAnchorFrameId : -1)
        << ','
        << (frameSummary ? frameSummary->contextAcceptedRecoveryEpisodeId : 0U)
        << ','
        << (frameSummary ? frameSummary->contextAcceptedPoseFingerprint : 0U)
        << ','
        << (frameSummary ? frameSummary->contextAcceptedSequenceFingerprint
                         : 0U)
        << ','
        << (frameSummary ? frameSummary->acceptedRecoveryEpisodeId : 0U)
        << ','
        << (frameSummary ? frameSummary->acceptedPoseFingerprint : 0U)
        << ','
        << (frameSummary ? frameSummary->acceptedSequenceFingerprint : 0U)
        << ','
        << ((frameSummary != nullptr &&
             frameSummary->acceptedTrackingMapIntegrated)
                ? 1
                : 0)
        << ','
        << static_cast<int>(frameSummary ? frameSummary->lastAcceptedPriorSource
                                          : aidite::slam::tracking_v3::MotionPriorSource::None)
        << ','
        << static_cast<int>(frameSummary ? frameSummary->lastAcceptedReferenceSource
                                          : aidite::slam::tracking_v3::ReferenceSource::None)
        << ','
        << ((frameSummary != nullptr && frameSummary->statePromotionDeferred) ? 1 : 0)
        << ','
        << ((frameSummary != nullptr &&
             frameSummary->pendingRecoveryActiveAtFrameStart)
                ? 1
                : 0)
        << ','
        << ((frameSummary != nullptr &&
             frameSummary->pendingRecoveryWasContiguous)
                ? 1
                : 0)
        << ','
        << (frameSummary ? frameSummary->pendingRecoveryFrameId : -1)
        << ','
        << ((frameSummary != nullptr &&
             frameSummary->currentFrameStartsPendingRecovery)
                ? 1
                : 0)
        << ','
        << ((frameSummary != nullptr &&
             frameSummary->currentFrameConfirmsPendingRecovery)
                ? 1
                : 0)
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
        << ((frameSummary != nullptr &&
             frameSummary->recoveryInitialAttemptRecoverable)
                ? 1
                : 0)
        << ','
        << ((frameSummary != nullptr && frameSummary->recoveryWorkAvailable) ? 1 : 0)
        << ','
        << (frameSummary ? frameSummary->recoveryNoWorkReason : 0)
        << ','
        << RecoveryNoWorkReasonName(frameSummary ? frameSummary->recoveryNoWorkReason : 0)
        << ','
        << ((frameSummary != nullptr &&
             frameSummary->recoveryInitialNeedsAlternativeHypothesis)
                ? 1
                : 0)
        << ','
        << ((frameSummary != nullptr &&
             frameSummary->recoveryInitialLegacyIcpReferenceRescueAllowed)
                ? 1
                : 0)
        << ','
        << ((frameSummary != nullptr &&
             frameSummary->recoveryInitialTsdfRetryAllowed)
                ? 1
                : 0)
        << ','
        << ((frameSummary != nullptr &&
             frameSummary->recoveryInitialNativeTsdfRetryRequired)
                ? 1
                : 0)
        << ','
        << ((frameSummary != nullptr &&
             frameSummary->recoveryInitialParticlePriorRetryAllowed)
                ? 1
                : 0)
        << ','
        << ((frameSummary != nullptr &&
             frameSummary->recoveryInitialSelectedDirectParticlePrior)
                ? 1
                : 0)
        << ','
        << ((frameSummary != nullptr &&
             frameSummary->acceptedFrameReferenceRescueSustainedLost)
                ? 1
                : 0)
        << ','
        << ((frameSummary != nullptr &&
             frameSummary->acceptedFrameReferenceRescueAttemptNotAccepted)
                ? 1
                : 0)
        << ','
        << ((frameSummary != nullptr &&
             frameSummary->acceptedFrameReferenceRescueUsesTsdfRaycast)
                ? 1
                : 0)
        << ','
        << ((frameSummary != nullptr &&
             frameSummary->acceptedFrameReferenceRescueLowLegacyFixedReference)
                ? 1
                : 0)
        << ','
        << ((frameSummary != nullptr &&
             frameSummary->acceptedFrameReferenceRescueAcceptedPoseValid)
                ? 1
                : 0)
        << ','
        << ((frameSummary != nullptr &&
             frameSummary->acceptedFrameReferenceRescueAcceptedFrameAvailable)
                ? 1
                : 0)
        << ','
        << ((frameSummary != nullptr &&
             frameSummary->acceptedFrameReferenceRescueEligible)
                ? 1
                : 0)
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
        << (frameSummary ? frameSummary->alignmentCandidateCount : 0)
        << ','
        << (frameSummary ? frameSummary->selectedAlignmentCandidateSource : 0)
        << ','
        << static_cast<int>(frameSummary
                                ? frameSummary->selectedAlignmentCandidateStatus
                                : aidite::slam::tracking_v3::TrackingStatusCode::NotImplemented)
        << ','
        << ((frameSummary != nullptr &&
             frameSummary->selectedAlignmentCandidatePoseValid)
                ? 1
                : 0)
        << ','
        << (frameSummary ? frameSummary->selectedAlignmentCandidateFitScore
                         : -1.0)
        << ','
        << (frameSummary ? frameSummary->selectedAlignmentCandidateUpdateMm
                         : 0.0)
        << ','
        << (frameSummary ? frameSummary->selectedAlignmentCandidateUpdateRad
                         : 0.0)
        << ','
        << (frameSummary
                ? frameSummary->selectedAlignmentCandidateStepFromLastAcceptedMm
                : 0.0)
        << ','
        << (frameSummary
                ? frameSummary->selectedAlignmentCandidateStepFromLastAcceptedRad
                : 0.0)
        << ','
        << CsvEscape(frameSummary ? frameSummary->alignmentCandidateSummary
                                  : std::string{})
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
        << ((frameSummary != nullptr && frameSummary->coarseNativeReferenceUsed)
                ? 1
                : 0)
        << ','
        << (frameSummary ? frameSummary->coarseFixedValidCount : 0)
        << ','
        << (frameSummary ? frameSummary->coarseMovingValidCount : 0)
        << ','
        << ((frameSummary != nullptr &&
             frameSummary->coarsePredictedSearchCenterUsed)
                ? 1
                : 0)
        << ','
        << static_cast<int>(
               frameSummary
                   ? frameSummary->coarsePredictedSearchCenterSource
                   : aidite::slam::tracking_v3::MotionPriorSource::None)
        << ','
        << MotionPriorSourceName(
               frameSummary
                   ? frameSummary->coarsePredictedSearchCenterSource
                   : aidite::slam::tracking_v3::MotionPriorSource::None)
        << ','
        << (frameSummary ? frameSummary->coarsePredictedSearchCenterStepMm
                         : 0.0)
        << ','
        << (frameSummary ? frameSummary->coarsePredictedSearchCenterStepRad
                         : 0.0)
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
             frameSummary->referenceProvenanceDiagnosticOnly)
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
        << (diagnostic.initialCoarseFineReferenceStepValid ? 1 : 0) << ','
        << diagnostic.initialCoarseFineReferenceStepTranslationMm << ','
        << diagnostic.initialCoarseFineReferenceStepRotationRad << ','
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
        << (diagnostic.legacyIcpUsedNativeReference ? 1 : 0) << ','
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
        << static_cast<int>(
               frameSummary ? frameSummary->relocSelectedCandidateSource
                            : aidite::slam::tracking_v3::ReLOCCandidateSource::None)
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
         "lastAcceptedPoseValid,lastAcceptedFrameId,lastAcceptedAnchorSource,"
         "lastAcceptedAnchorSourceName,acceptedStateFrameId,referenceAnchorFrameId,"
         "committedAcceptedFrameId,allowReferenceRescue,"
         "requireNativeLegacyReference,raycastViewPoseSource,"
         "raycastViewPoseSourceName,dedicatedNativeReferenceMapRequested,"
         "dedicatedNativeReferenceMapFallbackUsed,"
         "selectedNativeReferenceAvailable,selectedNativeReferenceKind,"
         "selectedNativeReferenceKindName,"
         "selectedOrderedReferenceFrameAvailable,"
         "selectedOrderedReferencePoseValid,selectedCandidate,"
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
        << static_cast<int>(diagnostic.lastAcceptedAnchorSource) << ','
        << ReferenceRequestAnchorSourceName(
               diagnostic.lastAcceptedAnchorSource) << ','
        << diagnostic.acceptedStateFrameId << ','
        << diagnostic.referenceAnchorFrameId << ','
        << diagnostic.committedAcceptedFrameId << ','
        << (diagnostic.allowReferenceRescue ? 1 : 0) << ','
        << (diagnostic.requireNativeLegacyReference ? 1 : 0) << ','
        << diagnostic.raycastViewPoseSource << ','
        << RaycastViewPoseSourceName(diagnostic.raycastViewPoseSource) << ','
        << (diagnostic.dedicatedNativeReferenceMapRequested ? 1 : 0) << ','
        << (diagnostic.dedicatedNativeReferenceMapFallbackUsed ? 1 : 0)
        << ','
        << (diagnostic.selectedNativeReferenceAvailable ? 1 : 0) << ','
        << static_cast<int>(diagnostic.selectedNativeReferenceKind) << ','
        << ReferenceNativeViewKindName(diagnostic.selectedNativeReferenceKind)
        << ','
        << (diagnostic.selectedOrderedReferenceFrameAvailable ? 1 : 0)
        << ','
        << (diagnostic.selectedOrderedReferencePoseValid ? 1 : 0) << ','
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

bool WriteTrackingV3ReLOCPoseChainDiagnosticsCsv(
    const std::vector<aidite::slam::tracking_v3::TrackingFrameSummary>
        &frameSummaries,
    const std::filesystem::path &fileName) {
  std::ofstream csv(fileName, std::ios::out | std::ios::trunc);
  if (!csv.is_open()) {
    LogWarn("TrackingV3 ReLOC pose-chain diagnostics failed to open CSV: {}",
            fileName.string());
    return false;
  }

  csv << "frameId,relocAccepted,relocFailureStage,relocCandidateCount,"
         "relocSelectedDeltaMm,frameMeshBuildMode,frameMeshFallbackUsed,"
         "frameMeshInputPointSlotCount,frameMeshInputValidPointCount,"
         "frameMeshInputPositionFingerprint,frameMeshInputNormalFingerprint,"
         "frameMeshInputWeightFingerprint,frameMeshTreeShiftFingerprint,"
         "frameMeshTsdfLeafCount,"
         "frameMeshTsdfLeafCoordinateOrderFingerprint,"
         "frameMeshTsdfLeafCoordinateSetFingerprint,"
         "frameMeshTsdfLeafDataOrderFingerprint,"
         "frameMeshTsdfLeafDataSetFingerprint,"
         "frameMeshRawVertexCount,frameMeshRawFaceCount,"
         "frameMeshRawVertexOrderFingerprint,frameMeshRawVertexSetFingerprint,"
         "frameMeshRawTriangleOrderFingerprint,"
         "frameMeshRawTriangleSetFingerprint,"
         "frameMeshCanonicalVertexCount,frameMeshCanonicalFaceCount,"
         "frameMeshCanonicalVertexOrderFingerprint,"
         "frameMeshCanonicalVertexSetFingerprint,"
         "frameMeshCanonicalTriangleOrderFingerprint,"
         "frameMeshCanonicalTriangleSetFingerprint,"
         "rawPreparationSucceeded,rawStage,"
         "rawMapMeshVertexCount,rawMapMeshFaceCount,"
         "rawMapMeshVertexOrderFingerprint,rawMapMeshVertexSetFingerprint,"
         "rawMapMeshTriangleOrderFingerprint,rawMapMeshTriangleSetFingerprint,"
         "rawMapFeatureCount,rawFrameFeatureCount,rawMapDescriptorCount,"
         "rawFrameDescriptorCount,rawMapDescriptorLength,"
         "rawFrameDescriptorLength,rawMapFeatureOrderHash,"
         "rawFrameFeatureOrderHash,rawMapFeatureSetHash,"
         "rawFrameFeatureSetHash,rawMapFeaturePositionOrderHash,"
         "rawFrameFeaturePositionOrderHash,"
         "rawMapFeatureReferenceFrameOrderHash,"
         "rawFrameFeatureReferenceFrameOrderHash,"
         "rawMapFeatureScalarOrderHash,rawFrameFeatureScalarOrderHash,"
         "rawMapDescriptorValueOrderHash,rawFrameDescriptorValueOrderHash,"
         "rawMatchCount,rawHoughMaximaCount,"
         "rawHoughSupportCount,rawRansacConsensusCount,"
         "rawRansacConsensusRatio,rawRansacConsensusIndexOrderHash,"
         "rawRansacConsensusIndexSetHash,rawRansacConsensusMatchOrderHash,"
         "rawRansacConsensusMatchSetHash,"
         "rawRansacConsensusMatchIdentityOrderHash,"
         "rawRansacConsensusMatchIdentitySetHash,"
         "rawRansacConsensusMatchScoreOrderHash,"
         "rawRansacConsensusTargetPointOrderHash,"
         "rawRansacConsensusReferencePointOrderHash,rawTransformSlotCount,"
         "rawValidTransformCount,rawTransformValid,"
         "raycastOrderedPointSlotCount,raycastOrderedPositionFingerprint,"
         "raycastOrderedNormalFingerprint,raycastOrderedValidityFingerprint,"
         "nativeFixedPointImageUsed,fixedPointImageSlotCount,"
         "fixedParticleValidCount,fixedPointImageMetadataFingerprint,"
         "fixedPointImagePositionFingerprint,fixedPointImageNormalFingerprint,"
         "fixedPointImageWeightFingerprint,fixedPointImageFingerprint,"
         "movingPointImageSlotCount,movingParticleValidCount,"
         "movingPointImageMetadataFingerprint,"
         "movingPointImagePositionFingerprint,movingPointImageNormalFingerprint,"
         "movingPointImageWeightFingerprint,movingPointImageFingerprint,"
         "coarseCorr,"
         "coarseCorrIsSupportProxy,"
         "fineFirstCorr,fineFinalCorr,fineCoreRet,finePostCheckRet,fineRet,"
         "fineExitCause,featurePoseFineAttempted,"
         "featurePoseFineCandidateValid,featurePoseFineFirstCorr,"
         "featurePoseFineFinalCorr,featurePoseFineCoreRet,"
         "featurePoseFinePostCheckRet,featurePoseFineRet,"
         "featurePoseFineExitCause,featurePoseFineResidual,"
         "featurePoseFineOverlap,featurePoseFineInitialCurrentToReferencePoseValid,"
         "featurePoseFineRefinedCurrentToReferencePoseValid,"
         "featurePoseFineWorldPoseValid,featureDeltaFromLastAcceptedMm,"
         "featureDeltaFromLastAcceptedRad,raycastPoseDeltaFromFeatureMm,"
         "raycastPoseDeltaFromFeatureRad,particleDeltaFromFeatureMm,"
         "particleDeltaFromFeatureRad,fineDeltaFromParticleMm,"
         "fineDeltaFromParticleRad,fineInitialComposeErrMm,"
         "fineInitialComposeErrRad,fineResultComposeErrMm,"
         "fineResultComposeErrRad,finalWorldComposeErrMm,"
         "finalWorldComposeErrRad,featureWorldPoseValid,"
         "raycastReferenceWorldPoseValid,particleCurrentToReferencePoseValid,"
         "fineInitialCurrentToReferencePoseValid,"
         "fineResultCurrentToReferencePoseValid,finalWorldPoseValid";
  WriteMatrix4CsvHeader(csv, "rawTransform");
  WriteMatrix4CsvHeader(csv, "featureWorldPose");
  WriteMatrix4CsvHeader(csv, "raycastReferenceWorldPose");
  WriteMatrix4CsvHeader(csv, "particleCurrentToReferencePose");
  WriteMatrix4CsvHeader(csv, "fineInitialCurrentToReferencePose");
  WriteMatrix4CsvHeader(csv, "fineResultCurrentToReferencePose");
  WriteMatrix4CsvHeader(csv, "finalWorldPose");
  WriteMatrix4CsvHeader(csv, "featurePoseFineInitialCurrentToReferencePose");
  WriteMatrix4CsvHeader(csv, "featurePoseFineRefinedCurrentToReferencePose");
  WriteMatrix4CsvHeader(csv, "featurePoseFineWorldPose");
  csv << '\n' << std::fixed << std::setprecision(9);

  int rows = 0;
  for (const auto &summary : frameSummaries) {
    if (!summary.relocAttempted) {
      continue;
    }
    ++rows;
    const auto &chain = summary.relocPoseChain;
    const auto &raw = summary.relocRawFeature;
    const auto &refinementInput = summary.relocRefinementInput;
    const auto &frameMesh = summary.relocFrameMeshDiagnostics;
    const auto &featurePoseFine = summary.relocFeaturePoseFine;
    csv << summary.frameId << ',' << (summary.relocAccepted ? 1 : 0) << ','
        << static_cast<int>(summary.relocFailureStage) << ','
        << summary.relocCandidateCount << ',' << summary.relocSelectedDelta
        << ',' << summary.relocFrameMeshBuildMode << ','
        << summary.relocFrameMeshFallbackUsed << ','
        << frameMesh.inputPointSlotCount << ','
        << frameMesh.inputValidPointCount << ','
        << frameMesh.inputPositionFingerprint << ','
        << frameMesh.inputNormalFingerprint << ','
        << frameMesh.inputWeightFingerprint << ','
        << frameMesh.treeShiftFingerprint << ','
        << frameMesh.tsdfLeafCount << ','
        << frameMesh.tsdfLeafCoordinateOrderFingerprint << ','
        << frameMesh.tsdfLeafCoordinateSetFingerprint << ','
        << frameMesh.tsdfLeafDataOrderFingerprint << ','
        << frameMesh.tsdfLeafDataSetFingerprint << ','
        << frameMesh.rawMeshVertexCount << ','
        << frameMesh.rawMeshFaceCount << ','
        << frameMesh.rawMeshVertexOrderFingerprint << ','
        << frameMesh.rawMeshVertexSetFingerprint << ','
        << frameMesh.rawMeshTriangleOrderFingerprint << ','
        << frameMesh.rawMeshTriangleSetFingerprint << ','
        << frameMesh.canonicalMeshVertexCount << ','
        << frameMesh.canonicalMeshFaceCount << ','
        << frameMesh.canonicalMeshVertexOrderFingerprint << ','
        << frameMesh.canonicalMeshVertexSetFingerprint << ','
        << frameMesh.canonicalMeshTriangleOrderFingerprint << ','
        << frameMesh.canonicalMeshTriangleSetFingerprint << ','
        << (raw.preparationSucceeded ? 1 : 0) << ','
        << static_cast<int>(raw.stage) << ',' << raw.mapMeshVertexCount << ','
        << raw.mapMeshFaceCount << ',' << raw.mapMeshVertexOrderFingerprint
        << ',' << raw.mapMeshVertexSetFingerprint << ','
        << raw.mapMeshTriangleOrderFingerprint << ','
        << raw.mapMeshTriangleSetFingerprint << ',' << raw.mapFeatureCount
        << ','
        << raw.frameFeatureCount << ',' << raw.mapDescriptorCount << ','
        << raw.frameDescriptorCount << ',' << raw.mapDescriptorLength << ','
        << raw.frameDescriptorLength << ',' << raw.mapFeatureOrderHash << ','
        << raw.frameFeatureOrderHash << ',' << raw.mapFeatureSetHash << ','
        << raw.frameFeatureSetHash << ','
        << raw.mapFeaturePositionOrderHash << ','
        << raw.frameFeaturePositionOrderHash << ','
        << raw.mapFeatureReferenceFrameOrderHash << ','
        << raw.frameFeatureReferenceFrameOrderHash << ','
        << raw.mapFeatureScalarOrderHash << ','
        << raw.frameFeatureScalarOrderHash << ','
        << raw.mapDescriptorValueOrderHash << ','
        << raw.frameDescriptorValueOrderHash << ',' << raw.rawMatchCount << ','
         << raw.houghMaximaCount << ',' << raw.houghSupportCount << ','
         << raw.ransacConsensusCount << ',' << raw.ransacConsensusRatio << ','
         << raw.ransacConsensusIndexOrderHash << ','
         << raw.ransacConsensusIndexSetHash << ','
         << raw.ransacConsensusMatchOrderHash << ','
         << raw.ransacConsensusMatchSetHash << ','
         << raw.ransacConsensusMatchIdentityOrderHash << ','
         << raw.ransacConsensusMatchIdentitySetHash << ','
         << raw.ransacConsensusMatchScoreOrderHash << ','
         << raw.ransacConsensusTargetPointOrderHash << ','
         << raw.ransacConsensusReferencePointOrderHash << ','
         << raw.transformSlotCount << ',' << raw.validTransformCount << ','
        << (raw.rawTransformValid ? 1 : 0)
        << ',' << refinementInput.raycastOrderedPointSlotCount << ','
        << refinementInput.raycastOrderedPositionFingerprint << ','
        << refinementInput.raycastOrderedNormalFingerprint << ','
        << refinementInput.raycastOrderedValidityFingerprint << ','
        << (refinementInput.nativeFixedPointImageUsed ? 1 : 0) << ','
        << refinementInput.fixedPointImageSlotCount << ','
        << refinementInput.fixedParticleValidCount << ','
        << refinementInput.fixedPointImageMetadataFingerprint << ','
        << refinementInput.fixedPointImagePositionFingerprint << ','
        << refinementInput.fixedPointImageNormalFingerprint << ','
        << refinementInput.fixedPointImageWeightFingerprint << ','
        << refinementInput.fixedPointImageFingerprint << ','
        << refinementInput.movingPointImageSlotCount << ','
        << refinementInput.movingParticleValidCount << ','
        << refinementInput.movingPointImageMetadataFingerprint << ','
        << refinementInput.movingPointImagePositionFingerprint << ','
        << refinementInput.movingPointImageNormalFingerprint << ','
        << refinementInput.movingPointImageWeightFingerprint << ','
        << refinementInput.movingPointImageFingerprint
        << ',' << summary.relocCoarseCorrespondenceCount << ','
        << (summary.relocCoarseCorrespondenceIsSupportProxy ? 1 : 0) << ','
        << summary.relocFineInitialCorrespondenceCount << ','
        << summary.relocFineFinalCorrespondenceCount << ','
        << summary.relocFineCoreRetVal << ','
        << summary.relocFinePostCheckRetVal << ',' << summary.relocFineRetVal
        << ',' << static_cast<int>(summary.relocFineExitCause) << ','
        << (featurePoseFine.attempted ? 1 : 0) << ','
        << (featurePoseFine.candidateValid ? 1 : 0) << ','
        << featurePoseFine.firstCorrespondenceCount << ','
        << featurePoseFine.finalCorrespondenceCount << ','
        << featurePoseFine.coreRetVal << ','
        << featurePoseFine.postCheckRetVal << ',' << featurePoseFine.retVal
        << ',' << static_cast<int>(featurePoseFine.exitCause) << ','
        << featurePoseFine.residual << ',' << featurePoseFine.overlap << ','
        << (featurePoseFine.initialCurrentToReferencePoseValid ? 1 : 0)
        << ',' << (featurePoseFine.refinedCurrentToReferencePoseValid ? 1 : 0)
        << ',' << (featurePoseFine.worldPoseValid ? 1 : 0) << ','
        << chain.featureDeltaFromLastAccepted.translationMm << ','
        << chain.featureDeltaFromLastAccepted.rotationRad << ','
        << chain.raycastPoseDeltaFromFeature.translationMm << ','
        << chain.raycastPoseDeltaFromFeature.rotationRad << ','
        << chain.particleDeltaFromFeature.translationMm << ','
        << chain.particleDeltaFromFeature.rotationRad << ','
        << chain.fineDeltaFromParticle.translationMm << ','
        << chain.fineDeltaFromParticle.rotationRad << ','
        << chain.fineInitialRelativeCompositionError.translationMm << ','
        << chain.fineInitialRelativeCompositionError.rotationRad << ','
        << chain.fineResultRelativeCompositionError.translationMm << ','
        << chain.fineResultRelativeCompositionError.rotationRad << ','
        << chain.finalWorldRecompositionError.translationMm << ','
        << chain.finalWorldRecompositionError.rotationRad << ','
        << (chain.featureWorldPoseValid ? 1 : 0) << ','
        << (chain.raycastReferenceWorldPoseValid ? 1 : 0) << ','
        << (chain.particleCurrentToReferencePoseValid ? 1 : 0) << ','
        << (chain.fineInitialCurrentToReferencePoseValid ? 1 : 0) << ','
        << (chain.fineResultCurrentToReferencePoseValid ? 1 : 0) << ','
        << (chain.finalWorldPoseValid ? 1 : 0);
    WriteMatrix4CsvFields(csv, raw.rawTransform);
    WriteMatrix4CsvFields(csv, chain.featureWorldPose);
    WriteMatrix4CsvFields(csv, chain.raycastReferenceWorldPose);
    WriteMatrix4CsvFields(csv, chain.particleCurrentToReferencePose);
    WriteMatrix4CsvFields(csv, chain.fineInitialCurrentToReferencePose);
    WriteMatrix4CsvFields(csv, chain.fineResultCurrentToReferencePose);
    WriteMatrix4CsvFields(csv, chain.finalWorldPose);
    WriteMatrix4CsvFields(csv, featurePoseFine.initialCurrentToReferencePose);
    WriteMatrix4CsvFields(csv, featurePoseFine.refinedCurrentToReferencePose);
    WriteMatrix4CsvFields(csv, featurePoseFine.worldPose);
    csv << '\n';
  }
  LogInfo("TRACKING_V3_RELOC_POSE_CHAIN_DIAGNOSTICS_CSV file={} rows={}",
          fileName.filename().string(), rows);
  return true;
}

struct TrackingV3Go4ShadowRefusionExport {
  bool attempted = false;
  bool exported = false;
  std::string gate = "NotAttempted";
  std::string fileName = "none";
  uint64_t globalVersion = 0;
  uint64_t baseGeneration = 0;
  std::size_t overlayPoses = 0;
  int integratedFrames = 0;
  int skippedFrames = 0;
  int failedFrames = 0;
  std::size_t vertices = 0;
  std::size_t faces = 0;
  std::array<double, 3> pcaBBoxMm{0.0, 0.0, 0.0};
};

std::string TrackingV3Go4ShadowRefusionFileName(uint64_t globalVersion,
                                                uint64_t baseGeneration) {
  std::ostringstream name;
  name << kTrackingV3Go4ShadowRefusionPrefix << "_v" << globalVersion << "_g"
       << baseGeneration << ".ply";
  return name.str();
}

aidite::slam::tracking_v3::SurfaceMapIntegrationRequest
MakeTrackingV3ShadowRefusionRequest(
    const aidite::slam::tracking_v3::AcceptedFrameRecord &record,
    const Eigen::Matrix4f &pose) {
  return tracking_v3_go::MakeRefusionRequest(record, pose);
}

TrackingV3Go4ShadowRefusionExport ExportTrackingV3Go4ShadowRefusionMesh(
    const aidite::slam::tracking_v3::OptimizationResult *result,
    const std::optional<aidite::slam::tracking_v3::OptimizedPoseOverlay>
        &overlay,
    const aidite::slam::tracking_v3::AcceptedFrameStore &acceptedFrames,
    const aidite::slam::tracking_v3::LegacyOctreeTsdfBackendOptions
        &legacyOctreeOptions) {
  using namespace aidite::slam::tracking_v3;

  TrackingV3Go4ShadowRefusionExport exportResult;
  if (result == nullptr) {
    exportResult.gate = "NoOptimizationResult";
    return exportResult;
  }
  exportResult.globalVersion = result->globalVersion;
  exportResult.baseGeneration = result->baseEpoch.generation;
  if (!overlay.has_value()) {
    exportResult.gate = "NoOverlay";
    return exportResult;
  }
  exportResult.overlayPoses = overlay->poses.size();
  if (!result->refusionReady || result->refusionGate != OptimizationRefusionGate::Ready) {
    exportResult.gate = "RefusionGateNotReady";
    return exportResult;
  }
  if (!result->se3BackendValidationPassed) {
    exportResult.gate = "Se3ValidationFailed";
    return exportResult;
  }
  if (!overlay->ready || overlay->poses.empty()) {
    exportResult.gate = "OverlayNotReady";
    return exportResult;
  }
  if (overlay->globalVersion != result->globalVersion ||
      overlay->baseEpoch.generation != result->baseEpoch.generation) {
    exportResult.gate = "StaleOverlay";
    return exportResult;
  }
  if (result->surfaceRevisitEdgeCount == 0U) {
    exportResult.gate = "NoUsableSurfaceRevisitEdges";
    return exportResult;
  }

  exportResult.attempted = true;
  LegacyOctreeTsdfBackend refusionMap(legacyOctreeOptions);
  for (const OptimizedPosePatch &patch : overlay->poses) {
    if (!patch.poseValid) {
      ++exportResult.skippedFrames;
      continue;
    }
    const auto recordResult = acceptedFrames.record(patch.node.commitOrdinal);
    if (!recordResult || !recordResult.value.has_value() ||
        recordResult.value->state != AcceptedFrameRecordState::Committed ||
        recordResult.value->frameId != patch.node.frameId) {
      ++exportResult.failedFrames;
      continue;
    }

    const AcceptedFrameRecord &record = recordResult.value.value();
    const auto request = MakeTrackingV3ShadowRefusionRequest(record, patch.globalPose);

    const auto update = refusionMap.integrate(request);
    if (!update) {
      ++exportResult.failedFrames;
      LogWarn("TRACKING_V3_GO4_SHADOW_REFUSION_FRAME_SKIP ordinal={} frameId={} code={} reason={}",
              patch.node.commitOrdinal, patch.node.frameId,
              static_cast<int>(update.code), update.error.reason);
      continue;
    }
    if (update.value.integrated) {
      ++exportResult.integratedFrames;
    } else {
      ++exportResult.skippedFrames;
    }
  }

  const auto mesh = refusionMap.extractMesh();
  if (!mesh) {
    exportResult.gate = "MeshExtractFailed";
    LogWarn("TRACKING_V3_GO4_SHADOW_REFUSION_MESH_SKIP code={} reason={}",
            static_cast<int>(mesh.code), mesh.error.reason);
    return exportResult;
  }
  exportResult.vertices = mesh.value.vertices.size();
  exportResult.faces = mesh.value.faces.size();
  if (mesh.value.vertices.empty() || mesh.value.faces.empty()) {
    exportResult.gate = "EmptyMesh";
    return exportResult;
  }

  MeshData diagnosticMesh{std::move(mesh.value.vertices),
                          std::move(mesh.value.colors),
                          std::move(mesh.value.normals),
                          std::move(mesh.value.faces)};
  exportResult.pcaBBoxMm = ComputePcaBoundingBoxExtents(std::get<0>(diagnosticMesh));
  exportResult.fileName = TrackingV3Go4ShadowRefusionFileName(
      exportResult.globalVersion, exportResult.baseGeneration);
  exportResult.exported = ExportPlyFile(diagnosticMesh, exportResult.fileName);
  exportResult.gate = exportResult.exported ? "Ready" : "ExportFailed";
  return exportResult;
}

// Sensitivity test for one visually reviewed edge, using the original
// verifier fact, nodes, odometry, solver and refusion gate.
bool SolveTrackingV3ReviewedGoEdge(
    const aidite::slam::tracking_v3::OptimizationScheduler &original,
    const std::vector<TrackingV3SmokeFrameInfo> &frames,
    const std::array<int, 2> &sources,
    aidite::slam::tracking_v3::OptimizationScheduler &reviewed,
    nlohmann::json &evidence) {
  using namespace aidite::slam::tracking_v3;
  evidence = {{"sourceIndices", sources}, {"selected", false}};
  const auto lookup = [&](int source) {
    return std::find_if(frames.begin(), frames.end(), [&](const auto &frame) {
      return frame.sourceIndex == source;
    });
  };
  const auto a = lookup(sources[0]);
  const auto b = lookup(sources[1]);
  if (a == frames.end() || b == frames.end() || original.currentEpoch().needsResync) {
    return false;
  }
  const auto &edges = original.surfaceRevisitEdges();
  const auto edge = std::find_if(edges.begin(), edges.end(), [&](const auto &fact) {
    return fact.from.frameId == b->frameId && fact.to.frameId == a->frameId &&
           fact.status == SurfaceRevisitEdgeStatus::Accepted &&
           fact.relativePoseValid && !fact.recoveryContext;
  });
  if (edge == edges.end()) {
    return false;
  }

  reviewed.setOptimizationMode(original.mode());
  for (auto snapshot : original.snapshots()) {
    // Replay frozen node/odometry facts; expose no surfaces for discovering
    // additional revisit factors in this sensitivity test.
    snapshot.retainedFrame = SurfaceFrame{};
    snapshot.retainedFrameHasOwnedStorage = false;
    if (isFailure(reviewed.publishSnapshot(std::move(snapshot)))) {
      return false;
    }
  }
  if (reviewed.sequentialEdges().size() != original.sequentialEdges().size() ||
      isFailure(reviewed.publishSurfaceRevisitEdgeFact(*edge)) ||
      isFailure(reviewed.requestOptimization(OptimizationRequestKind::BatchEnd))) {
    return false;
  }
  evidence = {{"sourceIndices", sources},
              {"frameIds", {a->frameId, b->frameId}},
              {"selected", true},
              {"residualMm", edge->residual},
              {"overlap", edge->overlap},
              {"correspondences", edge->correspondenceCount}};
  return static_cast<bool>(reviewed.runNextOptimizationCycle());
}

// Offline A/B: build fresh volumes from one committed sequence. Only the
// integration pose varies between the two meshes; the live map is never used.
bool ExportTrackingV3GoMeshPair(
    const aidite::slam::tracking_v3::OptionalOptimizationResult &result,
    const std::optional<aidite::slam::tracking_v3::OptimizedPoseOverlay> &overlay,
    const aidite::slam::tracking_v3::AcceptedFrameStore &store,
    const aidite::slam::tracking_v3::LegacyOctreeTsdfBackendOptions &options,
    std::size_t loadedFrames, std::size_t requestedFrames,
    const nlohmann::json &reviewedEdge = nullptr,
    const char *automaticGraphGate = nullptr) {
  using namespace aidite::slam::tracking_v3;
  constexpr const char *beforeFile = "TrackingV3GoPairBefore.ply";
  constexpr const char *afterFile = "TrackingV3GoPairAfter.ply";
  constexpr const char *anchorFile = "TrackingV3GoPairAnchor.ply";
  constexpr std::size_t anchorFrameLimit = 20;
  nlohmann::json manifest = {
      {"schemaVersion", 1},
      {"loadedFrames", loadedFrames},
      {"requestedFrames", requestedFrames},
      {"committedFrames", store.summary().committedCount},
      {"acceptedSequenceFingerprint",
       std::to_string(store.summary().acceptedSequenceFingerprint)},
      {"refusionGate", result ? toString(result->refusionGate) : "NoResult"},
      {"edgePolicy", reviewedEdge.is_null() ? "automatic" : "reviewed-single-edge"}};
  if (!reviewedEdge.is_null()) {
    manifest["reviewedEdge"] = reviewedEdge;
    manifest["automaticGraphGate"] = automaticGraphGate;
  }
  if (result) {
    manifest["globalVersion"] = result->globalVersion;
    manifest["baseGeneration"] = result->baseEpoch.generation;
    manifest["surfaceRevisitEdges"] = result->surfaceRevisitEdgeCount;
    manifest["changedPoses"] = result->changedPoseCount;
    manifest["maxDeltaMm"] = result->poseDeltaMaxMm;
    manifest["maxDeltaRad"] = result->poseRotationDeltaMaxRad;
  }
  const auto finish = [&](bool success, const char *reason) {
    manifest["status"] = success ? "ready" : "blocked";
    manifest["reason"] = reason;
    std::ofstream file(kTrackingV3GoPairManifest);
    file << manifest.dump(2) << '\n';
    file.close();
    const bool written = static_cast<bool>(file);
    LogInfo("TRACKING_V3_GO_PAIR status={} reason={} manifest={}",
            success && written ? "ready" : "blocked", reason,
            written ? kTrackingV3GoPairManifest : "none");
    return success && written;
  };
  if (loadedFrames != requestedFrames) {
    return finish(false, "IncompleteReplay");
  }
  if (!reviewedEdge.is_null() && !result) {
    return finish(false, "ReviewedEdgeOrSolveUnavailable");
  }
  if (!result || !result->refusionReady ||
      result->refusionGate != OptimizationRefusionGate::Ready ||
      !result->se3BackendValidationPassed || result->surfaceRevisitEdgeCount == 0) {
    return finish(false, "RefusionGateRejected");
  }

  const auto records = store.committedRecords();
  if (!overlay || !overlay->ready || records.empty() ||
      overlay->poses.size() != records.size() ||
      overlay->globalVersion != result->globalVersion ||
      overlay->baseEpoch.generation != result->baseEpoch.generation ||
      overlay->baseEpoch.sessionEpoch != result->baseEpoch.sessionEpoch) {
    return finish(false, "OverlayDoesNotCoverCommittedSequence");
  }
  for (std::size_t i = 0; i < records.size(); ++i) {
    const auto &record = records[i];
    const auto &patch = overlay->poses[i];
    if (record.commitOrdinal != patch.node.commitOrdinal ||
        record.frameId != patch.node.frameId || !patch.poseValid ||
        !record.pose.isApprox(patch.trackingPose, 1.e-5f)) {
      return finish(false, "OverlayRecordMismatch");
    }
  }
  // A single scan-to-reference transform is valid only in a shared gauge.
  if (!records.front().pose.isApprox(overlay->poses.front().globalPose, 1.e-5f)) {
    return finish(false, "AnchorPoseChanged");
  }
  if (std::any_of(records.begin(), records.end(), [&](const auto &record) {
        return !record.pose.allFinite();
      })) {
    return finish(false, "NonFiniteTrackingPose");
  }

  const auto exportMesh = [&](const char *name, std::size_t count, bool optimized) {
    LogInfo("TRACKING_V3_GO_PAIR_REFUSION file={} frames={}", name, count);
    try {
      auto mesh = tracking_v3_go::BuildFusionMesh(
          records, options, count, optimized ? &*overlay : nullptr, false);
      return ExportPlyFile(
          MeshData{std::move(mesh.vertices), std::move(mesh.colors),
                   std::move(mesh.normals), std::move(mesh.faces)}, name);
    } catch (const std::exception &error) {
      LogWarn("TRACKING_V3_GO_PAIR_REFUSION_FAILED file={} reason={}", name, error.what());
      return false;
    }
  };

  const auto anchorCount = std::min(anchorFrameLimit, records.size());
  if (!exportMesh(beforeFile, records.size(), false) ||
      !exportMesh(afterFile, records.size(), true) ||
      !exportMesh(anchorFile, anchorCount, false)) {
    return finish(false, "StrictRefusionFailed");
  }
  manifest["before"] = beforeFile;
  manifest["after"] = afterFile;
  manifest["anchor"] = anchorFile;
  manifest["integratedFramesPerMesh"] = records.size();
  manifest["anchorFrames"] = anchorCount;
  manifest["frames"] = nlohmann::json::array();
  for (const auto &record : records) {
    manifest["frames"].push_back({{"ordinal", record.commitOrdinal},
                                  {"frameId", record.frameId}});
  }
  return finish(true, "Complete");
}

int RunTrackingV3Smoke(const std::string &path, int startIdx, int endIdx,
                       int step, bool force20Frames,
                       const aidite::slam::tracking_v3::
                           SurfaceFrameIslandFilterOptions
                               &islandFilterOptions,
                       const aidite::slam::tracking_v3::
                           TrackingV3ComponentGraphOptions &graphOptions,
                       aidite::slam::tracking_v3::OptimizationMode optimizationMode,
                       bool deferRoutineRevisits,
                       aidite::slam::tracking_v3::TrackingV3FallbackPolicy fallbackPolicy,
                       const TrackingV3SmokeOutputOptions &outputOptions) {
  using namespace aidite::slam::tracking_v3;

  if (outputOptions.exportGoMeshPair &&
      (step <= 0 || startIdx > endIdx ||
       std::filesystem::exists(kTrackingV3GoPairManifest))) {
    LogError("v3-go-pair requires a valid range and a fresh output directory.");
    return 7;
  }
  if (outputOptions.freeze &&
      (step != 1 || startIdx < 0 || endIdx < startIdx ||
       optimizationMode != OptimizationMode::Mode01 || std::filesystem::exists("frozen"))) {
    LogError("v3-go-freeze requires a contiguous range, batchEnd mode and a fresh frozen directory.");
    return 7;
  }
  const auto &legacyOctreeOptions = graphOptions.legacyOctreeOptions;
  const auto &cudaTsdfStateOptions = graphOptions.cudaTsdfSurfaceStateOptions;
  const auto &poseProviderOptions = graphOptions.poseProviderOptions;
  const auto &fineAlignerOptions = graphOptions.fineAlignerOptions;
  const auto &coarseAlignerOptions = graphOptions.coarseAlignerOptions;
  const auto &pipelineOptions = graphOptions.pipelineOptions;
  const auto &referenceOptions = graphOptions.referenceOptions;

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
  TrackingV3ComponentGraph componentGraph(facade, graphOptions);
  auto &pointMap = componentGraph.pointMap();
  auto &legacyOctreeMap = componentGraph.legacyOctreeMap();
  auto &trackingReferenceOctreeMap =
      componentGraph.trackingReferenceOctreeMap();
  auto &surfaceMap = componentGraph.surfaceMap();
  auto &trackingReferenceService = componentGraph.trackingReferenceService();
  auto &poseProvider = componentGraph.poseProvider();
  auto &coarseAligner = componentGraph.coarseAligner();
  auto &legacyCoarseAligner = componentGraph.legacyCoarseAligner();
  auto &fineAligner = componentGraph.fineAligner();
  auto &poseValidator = componentGraph.poseValidator();
  auto &recoveryMapProjection = componentGraph.recoveryMapProjection();
  auto &outputFusionProjection = componentGraph.outputFusionProjection();
  const auto &cudaTsdfState = componentGraph.cudaTsdfState();
  const TrackingStatusCode cudaStartupStatus =
      componentGraph.cudaStartupStatus();
  const bool gpuSessionSelected = componentGraph.gpuSessionSelected();
  const bool startupCpuFallback = componentGraph.startupCpuFallback();
  LegacyOctreeTsdfBackendOptions trackingReferenceOctreeOptions =
      legacyOctreeOptions;
  trackingReferenceOctreeOptions.useFrameConsistencyFilter =
      referenceOptions.useTrackingReferenceTsdfConsistencyFilter;
  trackingReferenceOctreeOptions.useRaycastReferenceMapQuality = false;
  const auto cudaRuntimeAvailability = aidite::slam::tracking_v3::queryCudaRuntimeAvailability();
  LogInfo("TRACKING_V3_CUDA_BACKEND_SUMMARY compiledWithCuda={} available={} deviceCount={} selectedDevice={} deviceName={} computeCapability={}.{} totalMemoryMb={} fallbackReason={}",
          cudaRuntimeAvailability.compiledWithCuda,
          cudaRuntimeAvailability.available,
          cudaRuntimeAvailability.deviceCount,
          cudaRuntimeAvailability.selectedDevice,
          cudaRuntimeAvailability.deviceName.empty() ? "none" : cudaRuntimeAvailability.deviceName,
          cudaRuntimeAvailability.computeCapabilityMajor,
          cudaRuntimeAvailability.computeCapabilityMinor,
          static_cast<unsigned long long>(cudaRuntimeAvailability.totalMemoryBytes / (1024ULL * 1024ULL)),
          cudaRuntimeAvailability.failureReason.empty() ? "none" : cudaRuntimeAvailability.failureReason);
  if (!componentGraph.validCudaConfiguration()) {
    LogError("TRACKING_V3_SESSION_BACKEND requestedGpu=true selectedBackend=none startupStatus={} reason=invalid_cuda_configuration",
             static_cast<int>(cudaStartupStatus));
    return -1;
  }
  LogInfo("TRACKING_V3_SESSION_BACKEND requestedGpu={} selectedBackend={} startupStatus={} compiledWithCuda={} available={} allocated={} selectedDevice={} cpuFallbackAtStartup={} fallbackReason={}",
          cudaTsdfStateOptions.useCudaTsdfSurfaceState,
          gpuSessionSelected ? "cuda" : "cpu",
          static_cast<int>(cudaStartupStatus),
          cudaTsdfState.stats().compiledWithCuda,
          cudaTsdfState.stats().available,
          cudaTsdfState.stats().allocated,
          cudaTsdfState.stats().selectedDevice,
          startupCpuFallback,
          componentGraph.cudaFallbackReason());
  LogInfo("TRACKING_V3_CUDA_TSDF_STATE_SUMMARY useCudaTsdfSurfaceState={} useResidentReferenceOutput={} allowResidentReferenceAsPrimaryTsdf={} useOccupancyFirstHitRaycast={} voxelSizeMm={:.3f} truncationDistanceMm={:.3f} gridDim={}x{}x{} minResidentReferenceValidCount={} residentReferenceSubsample={} compiledWithCuda={} available={} allocated={} voxelCapacity={} allocatedBytes={} residentFrameCapacity={} residentFrameBytes={} selectedDevice={} allocateSec={:.6f} resetSec={:.6f} resetCount={} originInitialized={} originMm={:.3f},{:.3f},{:.3f} integrationAttempts={} integrationSuccess={} integrationFallback={} uploadedPoints={} integratedPoints={} droppedPoints={} updatedVoxels={} residentFrameUploads={} residentFrameUploadReuse={} residentFramePoints={} referenceOutputSupported={} orderedReferenceOutputSupported={} raycastReferenceOutputSupported={} usedForTrackingReference={} residentReferenceAttempts={} residentReferenceSuccess={} residentReferenceFallback={} residentReferencePoints={} residentReferenceValid={} residentReferencePackSec={:.6f} residentReferenceKernelSec={:.6f} residentReferenceTransferSec={:.6f} integrationPackSec={:.6f} integrationUploadSec={:.6f} integrationKernelSec={:.6f} status={}",
          cudaTsdfStateOptions.useCudaTsdfSurfaceState,
          cudaTsdfStateOptions.useResidentReferenceOutput,
          cudaTsdfStateOptions.allowResidentReferenceAsPrimaryTsdf,
          cudaTsdfStateOptions.useOccupancyFirstHitRaycast,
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
  LogInfo("TRACKING_V3_LEGACY_OCTREE_OPTIONS codeNum={} treeDepth={} pointDisMm={:.3f} sampleX={} sampleY={} minDepthMm={:.3f} maxDepthMm={:.3f} depthFilter={} useRaycastReferenceMapQuality={} useCudaOrderedReferenceQuality={} useCudaTsdfIntegrationPrepass={} useSpaceContributionStats={}",
          legacyOctreeOptions.codeNum,
          legacyOctreeOptions.treeDepth,
          legacyOctreeOptions.pointDisMm,
          legacyOctreeOptions.sampleX,
          legacyOctreeOptions.sampleY,
          legacyOctreeOptions.minDepthMm,
          legacyOctreeOptions.maxDepthMm,
          legacyOctreeOptions.useDepthRangeFilter,
          legacyOctreeOptions.useRaycastReferenceMapQuality,
          legacyOctreeOptions.useCudaOrderedReferenceQuality,
          legacyOctreeOptions.useCudaTsdfIntegrationPrepass,
          legacyOctreeOptions.useSpaceContributionStats);
  LogInfo("TRACKING_V3_TRACKING_REFERENCE_OCTREE_OPTIONS useRaycastReferenceMapQuality={} useFrameConsistencyFilter={} useCudaOrderedReferenceQuality={} useCudaTsdfIntegrationPrepass={} useSpaceContributionStats={}",
          trackingReferenceOctreeOptions.useRaycastReferenceMapQuality,
          trackingReferenceOctreeOptions.useFrameConsistencyFilter,
          trackingReferenceOctreeOptions.useCudaOrderedReferenceQuality,
          trackingReferenceOctreeOptions.useCudaTsdfIntegrationPrepass,
          trackingReferenceOctreeOptions.useSpaceContributionStats);
  LogInfo("TRACKING_V3_FALLBACK_POLICY policy={} useTsdfRaycastReferenceCandidate={} allowTsdfRaycastReferenceRescue={} allowMapProjectiveReferenceRescue={} allowGuideFrameFusionRiskRescue={} allowGuideFramePointMapRescue={} backendMinRaycastReferenceValidCount={} referenceMinTsdfRaycastReferenceValidCount={} fusionLimitNumFeedsRaycastGate=false",
          trackingV3FallbackPolicyName(fallbackPolicy),
          referenceOptions.useTsdfRaycastReferenceCandidate,
          referenceOptions.allowTsdfRaycastReferenceRescue,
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
          referenceOptions.useTrackingReferenceTsdfConsistencyFilter,
          referenceOptions.integrateRoutineCadenceTrackingReferenceMap,
          referenceOptions.useTrackingReferenceMapForFinalMesh,
          referenceOptions.useTrackingReferenceMapForDeferredFinalMesh,
          referenceOptions.asyncFusionMapIntegration,
          referenceOptions.deferFinalFusionVolumeAfterTrackingReferenceReady,
          referenceOptions.maxAsyncFusionMapQueueSize);
  LogInfo("TRACKING_V3_PIPELINE_OPTIONS preferTsdfRaycastReference={} retryRecoverableWithTsdfRaycastReference={} retryRecoverableWithLegacyIcpReference={} retryRecoverableWithParticlePrior={} retryParticlePriorBeforeReferenceRescue={} arbitrateAcceptedUngroundedReference={} diagnoseLegacyIcpReferenceForRelocTrigger={} triggerRelocOnSustainedLegacyIcpFailure={} boundFeatureRelocToLostRecoveryEpisode={} legacyIcpFailureRelocThreshold={} legacyIcpFailureRelocMinValidPoints={} dropAcceptedPoseOnRelocFailure={} deferPrimaryCoarseAlignment={} useLightweightPriorWhenPrimaryCoarseDeferred={} usePrimaryCoarseArbiter={} useNativePrimaryInitializerArbiter={} nativePrimaryInitializerMaxConsecutiveBypassAccepted={} reuseRetainedFrameForMotionPriorNotify={} useLostRecoveryFastReject={} useLostRecoveryLightweightReacquisition={} lostRecoveryLightweightReacquisitionStride={}",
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
          pipelineOptions.useLightweightPriorWhenPrimaryCoarseDeferred,
          pipelineOptions.usePrimaryCoarseArbiter,
          pipelineOptions.useNativePrimaryInitializerArbiter,
          pipelineOptions.nativePrimaryInitializerMaxConsecutiveBypassAccepted,
          pipelineOptions.reuseRetainedFrameForMotionPriorNotify,
          pipelineOptions.useLostRecoveryFastReject,
          pipelineOptions.useLostRecoveryLightweightReacquisition,
          pipelineOptions.lostRecoveryLightweightReacquisitionStride);
  LogInfo("TRACKING_V3_COARSE_ALIGNER_OPTIONS source=LegacyRaycastParticle pointSampleCount={} interDistanceMm={:.3f} interNum={} codeNum={} corrRatio={:.3f} corrDeleteRatio={:.3f} sampleX={} sampleY={} residualConfidenceScaleMm={:.3f} usePredictedPoseSearchCenter={} allowParticleFallbackPredictedPoseSearchCenter={} allowNonContiguousParticleFallbackPredictedPoseSearchCenter={}",
          coarseAlignerOptions.pointSampleCount,
          coarseAlignerOptions.interDistanceMm,
          coarseAlignerOptions.interNum,
          coarseAlignerOptions.codeNum,
          coarseAlignerOptions.corrRatio,
          coarseAlignerOptions.corrDeleteRatio,
          coarseAlignerOptions.sampleX,
          coarseAlignerOptions.sampleY,
          coarseAlignerOptions.residualConfidenceScaleMm,
          coarseAlignerOptions.usePredictedPoseSearchCenter,
          coarseAlignerOptions.allowParticleFallbackPredictedPoseSearchCenter,
          coarseAlignerOptions
              .allowNonContiguousParticleFallbackPredictedPoseSearchCenter);
  LogInfo("TRACKING_V3_FINE_ALIGNER_OPTIONS maxIterations={} maxSourcePoints={} maxReferencePoints={} maxCorrespondenceDistanceMm={:.3f} maxPoseUpdateMm={:.3f} maxPoseUpdateRad={:.6f} preferPointToPlane={} fallbackToPointToPoint={} fallbackToInitialPoseOnLargeUpdate={} pointToPlaneRequiredResidualRatio={:.3f} useInitialGeometryFastAccept={} useCoarseInitialGeometryFastAccept={} useOrderedReferenceIcp={} evaluateNonPreferredOrderedReferenceIcp={} useLegacyProjectiveGuideAlignment={} legacyProjectiveStridePx={} legacyProjectiveSearchRadiusPx={} legacyProjectiveMinCorr={} legacyProjectiveMaxDistanceMm={:.3f} legacyProjectiveMaxResidualMm={:.3f} legacyProjectiveMinOverlap={:.3f} legacyProjectiveMaxPoseUpdateMm={:.3f} legacyProjectiveMaxPoseUpdateRad={:.6f} legacyProjectiveMaxStepFromLastAcceptedMm={:.3f} legacyProjectiveMaxStepFromLastAcceptedRad={:.6f} legacyProjectiveMaxStepFromLastAcceptedFrameGap={} legacyProjectiveFallbackToPointToPoint={} useLegacyIcpReferenceAlignment={} legacyIcpIterations={} legacyIcpFixedIterations={} legacyIcpCodeNum={} legacyIcpDistanceMm={:.3f}/{:.3f} legacyIcpResidualThresholdMm={:.3f} legacyIcpResidualThresholdMaxMm={:.3f} legacyIcpUseBoxDepth={} legacyParticleReferencePointSampleCount={} legacyParticleReferenceInterDistanceMm={:.3f} legacyParticleReferenceInterNum={} legacyParticleReferenceCodeNum={} legacyParticleReferenceCorrRatio={:.3f} legacyParticleReferenceCorrDeleteRatio={:.3f} legacyParticleReferenceSampleX={} legacyParticleReferenceSampleY={} legacyParticleReferenceMaxResidualMm={:.3f} legacyParticleReferenceMaxPoseUpdateMm={:.3f} legacyParticleReferenceMaxPoseUpdateRad={:.6f} usePclGicp={} pclGicpRequireGroundedReference={} pclGicpMaxReferencePoints={} pclGicpRecoveryMaxResidualMm={:.3f} pclGicpRecoveryMinOverlap={:.3f} pclGicpRecoveryMinCorr={} pclGicpRecoveryRequiredResidualRatio={:.3f} pclGicpRecoveryMaxPoseUpdateMm={:.3f} pclGicpRecoveryMaxPoseUpdateRad={:.6f} pclGicpRecoveryMaxStepFromLastAcceptedMm={:.3f} pclGicpRecoveryMaxStepFromLastAcceptedRad={:.6f}",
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
          fineAlignerOptions.useInitialGeometryFastAccept,
          fineAlignerOptions.useCoarseInitialGeometryFastAccept,
          fineAlignerOptions.useOrderedReferenceIcp,
          fineAlignerOptions.evaluateNonPreferredOrderedReferenceIcp,
          fineAlignerOptions.useLegacyProjectiveGuideAlignment,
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
          fineAlignerOptions.useLegacyIcpReferenceAlignment,
          fineAlignerOptions.legacyIcpIterations,
          fineAlignerOptions.legacyIcpFixedIterations,
          fineAlignerOptions.legacyIcpCodeNum,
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
          fineAlignerOptions.usePclGicp,
          fineAlignerOptions.pclGicpRequireGroundedReference,
          fineAlignerOptions.pclGicpMaxReferencePoints,
          fineAlignerOptions.pclGicpRecoveryMaxResidualMm,
          fineAlignerOptions.pclGicpRecoveryMinOverlap,
          fineAlignerOptions.pclGicpRecoveryMinCorrespondences,
          fineAlignerOptions.pclGicpRecoveryRequiredResidualRatio,
          fineAlignerOptions.pclGicpRecoveryMaxPoseUpdateTranslationMm,
          fineAlignerOptions.pclGicpRecoveryMaxPoseUpdateRotationRad,
          fineAlignerOptions.pclGicpRecoveryMaxStepFromLastAcceptedTranslationMm,
          fineAlignerOptions.pclGicpRecoveryMaxStepFromLastAcceptedRotationRad);
  LogInfo("TRACKING_V3_MOTION_PRIOR_OPTIONS maxLkFeatures={} lkQualityLevel={:.6f} lkMinDistancePx={:.3f} lkWindowSizePx={} lkMaxLevel={} maxForwardBackwardErrorPx={:.3f} maxRawPairDistanceMm={:.3f} maxAcceptedResidualMm={:.3f} useDiagnosticLkCandidate={} useOrderedRigidFallback={} orderedFallbackStridePx={} maxOrderedFallbackPairs={} minCorrespondences={} minAcceptedConfidence={:.3f} maxAcceptedStepTranslationMm={:.3f} maxAcceptedStepRotationRad={:.6f} forcedParticleRecoveryMaxStepTranslationMm={:.3f} forcedParticleRecoveryMaxStepRotationRad={:.6f} constantVelocityFallbackConfidence={:.3f} useLegacyParticleFallback={} largeLkStepParticleFallbackThresholdMm={:.3f} legacyParticlePointSampleCount={} legacyParticleInterDistanceMm={:.3f} legacyParticleInterNum={} legacyParticleCodeNum={} legacyParticleCorrRatio={:.3f} legacyParticleCorrDeleteRatio={:.3f} legacyParticleSampleX={} legacyParticleSampleY={} useTrackingOnlyPriorChain={}",
          poseProviderOptions.maxLkFeatures,
          poseProviderOptions.lkQualityLevel,
          poseProviderOptions.lkMinDistancePx,
          poseProviderOptions.lkWindowSizePx,
          poseProviderOptions.lkMaxLevel,
          poseProviderOptions.maxForwardBackwardErrorPx,
          poseProviderOptions.maxRawPairDistanceMm,
          poseProviderOptions.maxAcceptedResidualMm,
          graphOptions.useDiagnosticLkMotionPrior,
          poseProviderOptions.useOrderedRigidFallback,
          poseProviderOptions.orderedFallbackStridePx,
          poseProviderOptions.maxOrderedFallbackPairs,
          poseProviderOptions.minCorrespondences,
          poseProviderOptions.minAcceptedConfidence,
          poseProviderOptions.maxAcceptedStepTranslationMm,
          poseProviderOptions.maxAcceptedStepRotationRad,
          poseProviderOptions.forcedParticleRecoveryMaxStepTranslationMm,
          poseProviderOptions.forcedParticleRecoveryMaxStepRotationRad,
          poseProviderOptions.constantVelocityFallbackConfidence,
          poseProviderOptions.useLegacyParticleFallback,
          poseProviderOptions.largeLkStepParticleFallbackThresholdMm,
          poseProviderOptions.legacyParticlePointSampleCount,
          poseProviderOptions.legacyParticleInterDistanceMm,
          poseProviderOptions.legacyParticleInterNum,
          poseProviderOptions.legacyParticleCodeNum,
          poseProviderOptions.legacyParticleCorrRatio,
          poseProviderOptions.legacyParticleCorrDeleteRatio,
          poseProviderOptions.legacyParticleSampleX,
          poseProviderOptions.legacyParticleSampleY,
          poseProviderOptions.useTrackingOnlyPriorChain);
  const auto &relocAdapterOptions = componentGraph.relocAdapterOptions();
  LogInfo("TRACKING_V3_RELOC_ADAPTER_OPTIONS source=LegacyFeatureReLOC minMapVertices={} minFrameVertices={} minFrameFaces={} maxFineResidualMm={:.6f} flareRx={:.3f}",
          relocAdapterOptions.minMapMeshVertices,
          relocAdapterOptions.minFrameMeshVertices,
          relocAdapterOptions.minFrameMeshFaces,
          relocAdapterOptions.maxFineResidualMm,
          relocAdapterOptions.flareTangentRadiusInMeshResolution);
  StreamingTrackingMetricsSink sessionMetricsSink;
  StreamingResultPublisher sessionResultPublisher;
  // A freeze must keep a scheduler snapshot for every accepted frame in the
  // requested range. Keep the regular smoke and runtime backlog limit.
  auto sessionScheduler = outputOptions.freeze
      ? OptimizationScheduler(static_cast<std::size_t>(endIdx) -
                              static_cast<std::size_t>(startIdx) + 1U)
      : OptimizationScheduler{};
  (void)sessionScheduler.setOptimizationMode(optimizationMode);
  sessionScheduler.setDeferRoutineRevisits(deferRoutineRevisits);
  CollectingTrackingMetricsSink diagnosticMetricsSink;
  TrackingV3DiagnosticMetricsTee metricsSink(
      sessionMetricsSink, diagnosticMetricsSink);
  const auto factoryResult = componentGraph.install(
      facade,
      metricsSink,
      sessionResultPublisher,
      sessionScheduler,
      &sessionMetricsSink,
      &sessionResultPublisher);
  if (!factoryResult) {
    LogError("TrackingV3 smoke failed to install the session pipeline: {}",
             factoryResult.error.reason);
    return -2;
  }
  BasicTrackingPipeline *surfaceMapPipeline = componentGraph.pipeline();
  SourceDrivenTrackingRuntime runtime;
  const ComputeContext context = componentGraph.sessionComputeContext();

  const auto runtimeStartTime = std::chrono::steady_clock::now();
  const auto runtimeResult = runtime.run(facade, *source, context);
  const auto runtimeEndTime = std::chrono::steady_clock::now();
  if (prefetchSource) {
    prefetchSource->join();
    frameInfos = prefetchSource->frameInfos();
  }
  if (!runtimeResult) {
    LogError("TrackingV3 smoke runtime failed: code={} module={} reason={}",
             static_cast<int>(runtimeResult.code), runtimeResult.error.module,
             runtimeResult.error.reason);
    const auto &failureFrameSummaries = diagnosticMetricsSink.frameSummaries();
    if (!failureFrameSummaries.empty()) {
      const auto &lastSummary = failureFrameSummaries.back();
      LogError("TRACKING_V3_RUNTIME_FAILURE_FRAME_SUMMARY frameId={} status={} accepted={} prior={} reference={} requestedReference={} selection={} refValid={} refSourceValid={} refOverlap={:.6f} supportsLargeUpdateRecovery={} selectedFromGuide={} coarseAttempted={} coarseUsed={} coarseSource={} coarseReference={} coarseRefFrame={} coarseResidual={:.6f} coarseCorr={} fineResidual={:.6f} fineOverlap={:.6f} fineCorr={} legacyIcpUsed={} legacyParticleReferenceUsed={} pclGicpUsed={} pclGicpRecoveryUsed={} pclGicpDecision={} decisionType={} decisionReason={} relocAttempted={} relocAccepted={} relocStage={} relocSelectedSource={}",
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
               static_cast<int>(lastSummary.relocFailureStage),
               static_cast<int>(lastSummary.relocSelectedCandidateSource));
    }
    return static_cast<int>(runtimeResult.code);
  }

  const auto &runtimeSummary = runtimeResult.value;
  const bool runShadowEvidence =
      sessionScheduler.mode() != OptimizationMode::Mode00;
  TrackingStatusCode shadowRequestStatus = TrackingStatusCode::NotImplemented;
  TrackingStatusCode shadowCycleStatus = TrackingStatusCode::NotImplemented;
  TrackingStatusCode shadowResultStatus = TrackingStatusCode::NotImplemented;
  bool shadowHasResult = false;
  FrozenPoseGraph freezeGraph;
  const auto shadowStartTime = std::chrono::steady_clock::now();
  if (runShadowEvidence) {
    shadowRequestStatus =
        sessionScheduler.requestOptimization(OptimizationRequestKind::BatchEnd);
    const auto shadowCycle = sessionScheduler.runNextOptimizationCycle(
        outputOptions.freeze ? &freezeGraph : nullptr);
    shadowCycleStatus = shadowCycle.code;
    shadowHasResult = shadowCycle && shadowCycle.value.has_value();
    if (shadowHasResult) {
      shadowResultStatus = shadowCycle.value->status;
    }
  }
  const auto shadowEndTime = std::chrono::steady_clock::now();
  const auto &shadowOverlay = sessionScheduler.lastOptimizedPoseOverlay();
  const auto &shadowResult = sessionScheduler.lastOptimizationResult();
  if (outputOptions.freeze) {
    try {
      if (!shadowOverlay || !shadowResult || !isOk(shadowRequestStatus) || !isOk(shadowCycleStatus)) {
        LogError("TRACKING_V3_GO_FREEZE_GRAPH requestStatus={} cycleStatus={} "
                 "resultStatus={} snapshots={} generation={} overflow={} needsResync={}",
                 static_cast<int>(shadowRequestStatus), static_cast<int>(shadowCycleStatus),
                 static_cast<int>(shadowResultStatus), sessionScheduler.snapshots().size(),
                 sessionScheduler.currentEpoch().generation, sessionScheduler.backlogOverflowCount(),
                 sessionScheduler.currentEpoch().needsResync);
        throw std::runtime_error("Batch-end InternalPoseGraph result unavailable");
      }
      tracking_v3_go::SubmittedFrames submitted;
      submitted.reserve(frameInfos.size());
      for (const auto &frame : frameInfos) submitted.emplace_back(frame.sourceIndex, frame.frameId);
      tracking_v3_go::Freeze(*outputOptions.freeze, submitted, facade.acceptedFrames(),
                            legacyOctreeOptions, freezeGraph, sessionScheduler,
                            {*shadowOverlay, *shadowResult}, ExportPlyFile);
      return 0;
    } catch (const std::exception &error) {
      LogError("TRACKING_V3_GO_FREEZE_FAILED reason={}", error.what());
      std::cerr << "GO freeze failed: " << error.what() << '\n';
      return 7;
    }
  }
  std::size_t shadowOverlayChangedPoses = 0U;
  std::size_t shadowOverlayUsedSurfaceEdges = 0U;
  std::size_t shadowOverlaySwitchedSurfaceEdges = 0U;
  std::size_t shadowOverlayRejectedSurfaceEdges = 0U;
  double shadowMaxPoseMismatchMm = 0.0;
  double shadowMinNonZeroRobustWeight = 0.0;
  double shadowChangedPoseMinDeltaMm = 0.0;
  double shadowChangedPoseMaxDeltaMm = 0.0;
  double shadowChangedPoseSumDeltaMm = 0.0;
  double shadowChangedPoseMaxRotationDeltaRad = 0.0;
  double shadowChangedPoseSumRotationDeltaRad = 0.0;
  if (shadowOverlay.has_value()) {
    for (const auto &patch : shadowOverlay->poses) {
      if (patch.changed) {
        ++shadowOverlayChangedPoses;
        const double deltaMm =
            PoseTranslationDeltaMm(patch.trackingPose, patch.globalPose);
        const double deltaRotationRad =
            PoseRotationDeltaRad(patch.trackingPose, patch.globalPose);
        shadowChangedPoseSumDeltaMm += deltaMm;
        shadowChangedPoseSumRotationDeltaRad += deltaRotationRad;
        shadowChangedPoseMinDeltaMm =
            shadowOverlayChangedPoses == 1U
                ? deltaMm
                : std::min(shadowChangedPoseMinDeltaMm, deltaMm);
        shadowChangedPoseMaxDeltaMm =
            std::max(shadowChangedPoseMaxDeltaMm, deltaMm);
        shadowChangedPoseMaxRotationDeltaRad =
            std::max(shadowChangedPoseMaxRotationDeltaRad, deltaRotationRad);
        LogInfo("TRACKING_V3_OPTIMIZED_POSE_DELTA nodeOrdinal={} frameId={} "
                "deltaTranslationMm={:.6f} deltaRotationRad={:.9f} "
                "beforeRt=[{}] afterRt=[{}]",
                patch.node.commitOrdinal,
                patch.node.frameId,
                deltaMm,
                deltaRotationRad,
                FormatRt3x4ForLog(patch.trackingPose),
                FormatRt3x4ForLog(patch.globalPose));
      }
    }
    for (const auto &edge : shadowOverlay->edgeDiagnostics) {
      if (edge.kind != PoseGraphEdgeKind::SurfaceRevisit) {
        continue;
      }
      if (edge.usedInGraph) {
        ++shadowOverlayUsedSurfaceEdges;
      }
      if (edge.switchedOut) {
        ++shadowOverlaySwitchedSurfaceEdges;
      }
      if (edge.revisitStatus == SurfaceRevisitEdgeStatus::Rejected) {
        ++shadowOverlayRejectedSurfaceEdges;
      }
      shadowMaxPoseMismatchMm =
          std::max(shadowMaxPoseMismatchMm, edge.poseMismatchMm);
      if (edge.robustWeight > 0.0) {
        shadowMinNonZeroRobustWeight =
            shadowMinNonZeroRobustWeight == 0.0
                ? edge.robustWeight
                : std::min(shadowMinNonZeroRobustWeight, edge.robustWeight);
      }
    }
    const bool wroteOverlayCsv = WriteTrackingV3OptimizedPoseOverlayCsv(
        *shadowOverlay,
        std::filesystem::current_path() / kTrackingV3OptimizedPoseOverlayCsv);
    const bool wroteEdgeCsv = WriteTrackingV3PoseGraphEdgeDiagnosticsCsv(
        *shadowOverlay,
        std::filesystem::current_path() /
            kTrackingV3PoseGraphEdgeDiagnosticsCsv);
    LogInfo("TRACKING_V3_OPTIMIZATION_QUALITY_OUTPUTS poseCsv={} edgeCsv={} "
            "poseRows={} edgeRows={}",
            wroteOverlayCsv ? kTrackingV3OptimizedPoseOverlayCsv : "none",
            wroteEdgeCsv ? kTrackingV3PoseGraphEdgeDiagnosticsCsv : "none",
            shadowOverlay->poses.size(),
            shadowOverlay->edgeDiagnostics.size());
  }
  sessionScheduler.materializeDeferredRoutineRevisits();
  LogOptimizationSchedulerTiming(sessionScheduler);
  const SurfaceRevisitEdgeDiagnosticsSummary revisitDiagnostics =
      summarizeSurfaceRevisitEdges(sessionScheduler.surfaceRevisitEdges());
  LogInfo("TRACKING_V3_SURFACE_REVISIT_DIAGNOSTIC_SUMMARY total={} accepted={} "
          "promoted={} rejected={} rejectReasons=[{}] "
          "geometryMismatchRejected={} centroidGateRejected={} "
          "centroidPrealigned={} "
          "minGeometryMismatchCentroidMm={:.3f} "
          "maxGeometryMismatchCentroidMm={:.3f} "
          "maxGeometryMismatchResidual={:.3f} maxCentroidGateDistanceMm={:.3f} "
          "maxCentroidGateFromOrdinal={} maxCentroidGateFromFrame={} "
          "maxCentroidGateToOrdinal={} maxCentroidGateToFrame={} "
          "maxGeometryMismatchFromOrdinal={} "
          "maxGeometryMismatchFromFrame={} maxGeometryMismatchToOrdinal={} "
          "maxGeometryMismatchToFrame={}",
          revisitDiagnostics.total,
          revisitDiagnostics.accepted,
          revisitDiagnostics.promoted,
          revisitDiagnostics.rejected,
          FormatSurfaceRevisitRejectReasonCounts(revisitDiagnostics),
          revisitDiagnostics.geometryMismatchRejected,
          revisitDiagnostics.centroidGateRejected,
          revisitDiagnostics.centroidPrealigned,
          revisitDiagnostics.hasGeometryMismatch
              ? revisitDiagnostics.minGeometryMismatchCentroidDistanceMm
              : 0.0,
          revisitDiagnostics.hasGeometryMismatch
              ? revisitDiagnostics.maxGeometryMismatchCentroidDistanceMm
              : 0.0,
          revisitDiagnostics.hasGeometryMismatch
              ? revisitDiagnostics.maxGeometryMismatchResidual
              : 0.0,
          revisitDiagnostics.hasCentroidGateReject
              ? revisitDiagnostics.maxCentroidGateDistanceMm
              : 0.0,
          revisitDiagnostics.maxCentroidGateFrom.commitOrdinal,
          revisitDiagnostics.maxCentroidGateFrom.frameId,
          revisitDiagnostics.maxCentroidGateTo.commitOrdinal,
          revisitDiagnostics.maxCentroidGateTo.frameId,
          revisitDiagnostics.maxGeometryMismatchFrom.commitOrdinal,
          revisitDiagnostics.maxGeometryMismatchFrom.frameId,
          revisitDiagnostics.maxGeometryMismatchTo.commitOrdinal,
          revisitDiagnostics.maxGeometryMismatchTo.frameId);
  LogInfo("TRACKING_V3_POSE_GRAPH_SHADOW_SUMMARY enabled={} mode={} requestStatus={} cycleStatus={} hasResult={} resultStatus={} backend={} fallbackUsed={} fallbackReason={} graphAdmissibility={} externalSolverInputReady={} validationPassed={} refusionReady={} refusionGate={} resultPoseDeltaAvgMm={:.6f} resultPoseDeltaMaxMm={:.6f} resultPoseRotationDeltaAvgRad={:.9f} resultPoseRotationDeltaMaxRad={:.9f} requestState={} overlayReady={} globalVersion={} baseGeneration={} resultNodes={} resultSequentialEdges={} resultSurfaceEdges={} resultRejectedSurfaceEdges={} resultSwitchedSurfaceEdges={} resultChangedPoses={} overlayPoses={} overlayEdges={} overlayChangedPoses={} overlayUsedSurfaceEdges={} overlaySwitchedSurfaceEdges={} overlayRejectedSurfaceEdges={} maxPoseMismatchMm={:.3f} minNonZeroRobustWeight={:.3f} requestQueueSize={} backlogOverflow={} seconds={:.6f}",
          runShadowEvidence,
          static_cast<int>(sessionScheduler.mode()),
          static_cast<int>(shadowRequestStatus),
          static_cast<int>(shadowCycleStatus),
          shadowHasResult,
          static_cast<int>(shadowResultStatus),
          shadowResult.has_value()
              ? aidite::slam::tracking_v3::toString(shadowResult->backend)
              : "None",
          shadowResult.has_value() ? shadowResult->fallbackUsed : false,
          shadowResult.has_value()
              ? aidite::slam::tracking_v3::toString(
                    shadowResult->fallbackReason)
              : "None",
          shadowResult.has_value()
              ? aidite::slam::tracking_v3::toString(
                    shadowResult->graphAdmissibility)
              : "Unknown",
          shadowResult.has_value() ? shadowResult->externalSolverInputReady : false,
          shadowResult.has_value()
              ? shadowResult->se3BackendValidationPassed
              : false,
          shadowResult.has_value() ? shadowResult->refusionReady : false,
          shadowResult.has_value()
              ? aidite::slam::tracking_v3::toString(
                    shadowResult->refusionGate)
              : "Unknown",
           shadowResult.has_value() ? shadowResult->poseDeltaAverageMm : 0.0,
           shadowResult.has_value() ? shadowResult->poseDeltaMaxMm : 0.0,
           shadowResult.has_value() ? shadowResult->poseRotationDeltaAverageRad
                                    : 0.0,
           shadowResult.has_value() ? shadowResult->poseRotationDeltaMaxRad
                                    : 0.0,
           static_cast<int>(sessionScheduler.lastRequestState()),
          shadowOverlay.has_value() && shadowOverlay->ready,
          shadowOverlay.has_value() ? shadowOverlay->globalVersion : 0U,
          shadowOverlay.has_value() ? shadowOverlay->baseEpoch.generation : 0U,
          shadowResult.has_value() ? shadowResult->nodeCount : 0U,
          shadowResult.has_value() ? shadowResult->sequentialEdgeCount : 0U,
          shadowResult.has_value() ? shadowResult->surfaceRevisitEdgeCount : 0U,
          shadowResult.has_value()
              ? shadowResult->rejectedSurfaceRevisitEdgeCount
              : 0U,
          shadowResult.has_value()
              ? shadowResult->switchedSurfaceRevisitEdgeCount
              : 0U,
          shadowResult.has_value() ? shadowResult->changedPoseCount : 0U,
          shadowOverlay.has_value() ? shadowOverlay->poses.size() : 0U,
          shadowOverlay.has_value() ? shadowOverlay->edgeDiagnostics.size()
                                    : 0U,
          shadowOverlayChangedPoses,
          shadowOverlayUsedSurfaceEdges,
          shadowOverlaySwitchedSurfaceEdges,
          shadowOverlayRejectedSurfaceEdges,
          shadowMaxPoseMismatchMm,
          shadowMinNonZeroRobustWeight,
          sessionScheduler.requestQueueSize(),
          sessionScheduler.backlogOverflowCount(),
          secondsBetween(shadowStartTime, shadowEndTime));
  LogInfo("TRACKING_V3_OPTIMIZATION_QUALITY_SUMMARY changedPoses={} "
          "deltaMinMm={:.6f} deltaAvgMm={:.6f} deltaMaxMm={:.6f} "
          "rotationDeltaAvgRad={:.9f} rotationDeltaMaxRad={:.9f} "
          "usedSurfaceEdges={} switchedSurfaceEdges={} rejectedSurfaceEdges={} "
          "maxPoseMismatchMm={:.6f} minNonZeroRobustWeight={:.6f}",
          shadowOverlayChangedPoses,
          shadowOverlayChangedPoses == 0U ? 0.0 : shadowChangedPoseMinDeltaMm,
           shadowOverlayChangedPoses == 0U
               ? 0.0
               : shadowChangedPoseSumDeltaMm /
                     static_cast<double>(shadowOverlayChangedPoses),
           shadowOverlayChangedPoses == 0U ? 0.0 : shadowChangedPoseMaxDeltaMm,
           shadowOverlayChangedPoses == 0U
               ? 0.0
               : shadowChangedPoseSumRotationDeltaRad /
                     static_cast<double>(shadowOverlayChangedPoses),
           shadowOverlayChangedPoses == 0U
               ? 0.0
               : shadowChangedPoseMaxRotationDeltaRad,
           shadowOverlayUsedSurfaceEdges,
          shadowOverlaySwitchedSurfaceEdges,
          shadowOverlayRejectedSurfaceEdges,
          shadowMaxPoseMismatchMm,
          shadowMinNonZeroRobustWeight);
  if (outputOptions.exportGoMeshPair) {
    const auto requested = 1 + (static_cast<int64_t>(endIdx) - startIdx) / step;
    if (outputOptions.reviewedGoEdgeSources) {
      OptimizationScheduler reviewed;
      nlohmann::json edgeEvidence;
      SolveTrackingV3ReviewedGoEdge(sessionScheduler, frameInfos,
                                   *outputOptions.reviewedGoEdgeSources,
                                   reviewed, edgeEvidence);
      const auto &candidate = reviewed.lastOptimizationResult();
      const auto &candidateOverlay = reviewed.lastOptimizedPoseOverlay();
      if (candidateOverlay) {
        WriteTrackingV3OptimizedPoseOverlayCsv(
            *candidateOverlay, "TrackingV3ReviewedOptimizedPoseOverlay.csv");
        WriteTrackingV3PoseGraphEdgeDiagnosticsCsv(
            *candidateOverlay, "TrackingV3ReviewedPoseGraphEdgeDiagnostics.csv");
      }
      return ExportTrackingV3GoMeshPair(
                 candidate, candidateOverlay, facade.acceptedFrames(),
                 legacyOctreeOptions, frameInfos.size(),
                 static_cast<std::size_t>(requested), edgeEvidence,
                 shadowResult ? toString(shadowResult->refusionGate) : "NoResult")
                 ? 0 : 7;
    }
    return ExportTrackingV3GoMeshPair(
               shadowResult, shadowOverlay, facade.acceptedFrames(),
               legacyOctreeOptions, frameInfos.size(),
               static_cast<std::size_t>(requested))
               ? 0 : 7;
  }
  const uint64_t go4ShadowOutputCursorBefore =
      outputFusionProjection.stats().consumedCommitOrdinal;
  const auto go4ShadowRefusion = ExportTrackingV3Go4ShadowRefusionMesh(
      shadowResult.has_value() ? &shadowResult.value() : nullptr,
      shadowOverlay,
      facade.acceptedFrames(),
      legacyOctreeOptions);
  const uint64_t go4ShadowOutputCursorAfter =
      outputFusionProjection.stats().consumedCommitOrdinal;
  LogInfo("TRACKING_V3_GO4_SHADOW_REFUSION_SUMMARY attempted={} exported={} gate={} file={} globalVersion={} baseGeneration={} overlayPoses={} integratedFrames={} skippedFrames={} failedFrames={} vertices={} faces={} pcaBBoxMm={:.3f}x{:.3f}x{:.3f} outputProjectionCursorBefore={} outputProjectionCursorAfter={}",
          go4ShadowRefusion.attempted,
          go4ShadowRefusion.exported,
          go4ShadowRefusion.gate,
          go4ShadowRefusion.fileName,
          go4ShadowRefusion.globalVersion,
          go4ShadowRefusion.baseGeneration,
          go4ShadowRefusion.overlayPoses,
          go4ShadowRefusion.integratedFrames,
          go4ShadowRefusion.skippedFrames,
          go4ShadowRefusion.failedFrames,
          go4ShadowRefusion.vertices,
          go4ShadowRefusion.faces,
          go4ShadowRefusion.pcaBBoxMm[0],
          go4ShadowRefusion.pcaBBoxMm[1],
          go4ShadowRefusion.pcaBBoxMm[2],
          go4ShadowOutputCursorBefore,
          go4ShadowOutputCursorAfter);
  const auto &poseSummary = poseProvider.summary();
  const auto &coarseSummary = legacyCoarseAligner.summary();
  const auto coarseStats = coarseAligner.coarseStats();
  const auto &pipelineRuntimeSummary = surfaceMapPipeline->runtimeSummary();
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
  LogInfo("TRACKING_V3_ACTIVE_COARSE_SUMMARY mode={} attempts={} success={} failed={} skipped={} ndtSuccess={} ndtFallback={} fcgfSuccess={} totalSec={:.3f} lastResidualMm={:.3f} lastSupport={} lastInlierRatio={:.3f}",
          componentGraph.activeCoarseAlignerModeName(),
          coarseStats.attemptCount,
          coarseStats.successCount,
          coarseStats.failedCount,
          coarseStats.skippedInputCount,
          coarseStats.ndtSuccessCount,
          coarseStats.ndtFallbackCount,
          coarseStats.fcgfSuccessCount,
          coarseStats.totalAlignSeconds,
          coarseStats.lastResidual,
          coarseStats.lastSupportCount,
          coarseStats.lastInlierRatio);
  LogInfo("TRACKING_V3_PIPELINE_RUNTIME_SUMMARY frames={} referenceBuilds={} coarseCalls={} fineCalls={} validationCalls={} mapUpdates={} retainedSnapshots={} lostRecoveryFrames={} lostRecoveryEscalationsAllowed={} featureRelocAttemptsAllowed={} featureRelocAttemptsDeferred={} lostRecoveryLightweightSkipped={} lostRecoveryLightweightReacquisitionAllowed={} totalSec={:.3f} preprocessSec={:.3f} qualitySec={:.3f} motionPriorSec={:.3f} referenceSec={:.3f} coarseSec={:.3f} initializerSec={:.3f} fineSec={:.3f} validationSec={:.3f} relocSec={:.3f} stateCommitSec={:.3f} mapUpdateSec={:.3f} retainSnapshotSec={:.3f} motionPriorNotifySec={:.3f} schedulerSec={:.3f} metricsSec={:.3f} publishSec={:.3f}",
          pipelineRuntimeSummary.processCount,
          pipelineRuntimeSummary.referenceBuildCount,
          pipelineRuntimeSummary.coarseAlignCount,
          pipelineRuntimeSummary.fineAlignCount,
          pipelineRuntimeSummary.validationCount,
          pipelineRuntimeSummary.mapUpdateCount,
          pipelineRuntimeSummary.retainedSnapshotCount,
          pipelineRuntimeSummary.lostRecoveryEpisodeFrameCount,
          pipelineRuntimeSummary.lostRecoveryEscalationAllowedCount,
          pipelineRuntimeSummary.featureRelocAttemptAllowedCount,
          pipelineRuntimeSummary.featureRelocAttemptDeferredCount,
          pipelineRuntimeSummary.lostRecoveryLightweightSkippedCount,
          pipelineRuntimeSummary.lostRecoveryLightweightReacquisitionAllowedCount,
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
  LogInfo("TRACKING_V3_TRACKING_MAP_SERVICE_SUMMARY backend={} updateAcceptedFrames={} trackingOnlyUpdates={} pointMapUpdateAttempts={} pointMapUpdateSuccess={} pointMapUpdateSkipped={} trackingMapUpdateAttempts={} trackingMapUpdateSuccess={} trackingMapUpdateSkipped={} acquireReferences={} trackingReferenceAcquireSuccess={} pointMapFallbackAcquireSuccess={} bootstrapReferenceAcquire={} residentReferenceAttempts={} residentReferenceSuccess={} residentReferenceFallback={} residentReferenceValid={} updateAcceptedSec={:.3f} pointMapUpdateSec={:.3f} trackingMapUpdateSec={:.3f} acquireReferenceSec={:.3f} trackingReferenceAcquireSec={:.3f} pointMapFallbackSec={:.3f} residentReferenceSec={:.3f}",
          static_cast<int>(trackingReferenceServiceStats.backendKind),
          trackingReferenceServiceStats.updateAcceptedFrameCount,
          trackingReferenceServiceStats.trackingReferenceOnlyUpdateCount,
          trackingReferenceServiceStats.pointMapUpdateAttemptCount,
          trackingReferenceServiceStats.pointMapUpdateSuccessCount,
          trackingReferenceServiceStats.pointMapUpdateSkippedCount,
          trackingReferenceServiceStats.trackingMapUpdateAttemptCount,
          trackingReferenceServiceStats.trackingMapUpdateSuccessCount,
          trackingReferenceServiceStats.trackingMapUpdateSkippedCount,
          trackingReferenceServiceStats.acquireReferenceCount,
          trackingReferenceServiceStats.trackingReferenceAcquireSuccessCount,
          trackingReferenceServiceStats.pointMapFallbackAcquireSuccessCount,
          trackingReferenceServiceStats.bootstrapReferenceAcquireCount,
          trackingReferenceServiceStats.residentReferenceAttemptCount,
          trackingReferenceServiceStats.residentReferenceSuccessCount,
          trackingReferenceServiceStats.residentReferenceFallbackCount,
          trackingReferenceServiceStats.residentReferenceValidCount,
          trackingReferenceServiceStats.updateAcceptedFrameSeconds,
          trackingReferenceServiceStats.pointMapUpdateSeconds,
          trackingReferenceServiceStats.trackingMapUpdateSeconds,
          trackingReferenceServiceStats.acquireReferenceSeconds,
          trackingReferenceServiceStats.trackingReferenceAcquireSeconds,
          trackingReferenceServiceStats.pointMapFallbackAcquireSeconds,
          trackingReferenceServiceStats.residentReferenceSeconds);
  const auto& recoveryProjectionStats = recoveryMapProjection.stats();
  const auto& outputProjectionStats = outputFusionProjection.stats();
  LogInfo("TRACKING_V3_STORE_PROJECTION_SUMMARY recoveryOrdinal={} recoveryAttempts={} recoverySuccess={} recoveryLastFrameId={} recoveryEpisode={} recoveryPoseHash={} recoverySequenceHash={} recoveryUpdateStatus={} recoveryIntegrated={} recoveryIntegratedPoints={} recoveryCatchUpSec={:.3f} outputOrdinal={} outputAttempts={} outputSuccess={} outputLastFrameId={} outputEpisode={} outputPoseHash={} outputSequenceHash={} outputUpdateStatus={} outputIntegrated={} outputIntegratedPoints={} outputCatchUpSec={:.3f}",
          recoveryProjectionStats.consumedCommitOrdinal,
          recoveryProjectionStats.integrationAttemptCount,
          recoveryProjectionStats.integrationSuccessCount,
          recoveryProjectionStats.lastConsumedFrameId,
          recoveryProjectionStats.lastConsumedRecoveryEpisodeId,
          recoveryProjectionStats.lastConsumedPoseFingerprint,
          recoveryProjectionStats.lastConsumedSequenceFingerprint,
          static_cast<int>(recoveryProjectionStats.lastUpdateStatus),
          recoveryProjectionStats.lastUpdateIntegrated,
          recoveryProjectionStats.lastUpdateIntegratedPointCount,
          recoveryProjectionStats.catchUpSeconds,
          outputProjectionStats.consumedCommitOrdinal,
          outputProjectionStats.integrationAttemptCount,
          outputProjectionStats.integrationSuccessCount,
          outputProjectionStats.lastConsumedFrameId,
          outputProjectionStats.lastConsumedRecoveryEpisodeId,
          outputProjectionStats.lastConsumedPoseFingerprint,
          outputProjectionStats.lastConsumedSequenceFingerprint,
          static_cast<int>(outputProjectionStats.lastUpdateStatus),
          outputProjectionStats.lastUpdateIntegrated,
          outputProjectionStats.lastUpdateIntegratedPointCount,
          outputProjectionStats.catchUpSeconds);
  constexpr std::size_t kPrimaryCoarseIndex = 0;
  constexpr std::size_t kTsdfRetryCoarseIndex = 1;
  constexpr std::size_t kParticlePriorRetryCoarseIndex = 2;
  constexpr std::size_t kLegacyIcpRescueCoarseIndex = 3;
  constexpr std::size_t kProvisionalRecoveryCoarseIndex = 5;
  LogInfo("TRACKING_V3_PIPELINE_COARSE_ATTEMPT_SUMMARY total={} deferred={} primaryAttempts={} primarySuccess={} primaryFailure={} tsdfRetryAttempts={} tsdfRetrySuccess={} tsdfRetryFailure={} particlePriorRetryAttempts={} particlePriorRetrySuccess={} particlePriorRetryFailure={} legacyIcpRescueAttempts={} legacyIcpRescueSuccess={} legacyIcpRescueFailure={} provisionalRecoveryAttempts={} provisionalRecoverySuccess={} provisionalRecoveryFailure={} lowObservableParticlePending={}",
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
              .coarseAttemptCountByKind[kProvisionalRecoveryCoarseIndex],
          pipelineRuntimeSummary
              .coarseAttemptSuccessCountByKind[kProvisionalRecoveryCoarseIndex],
          pipelineRuntimeSummary
              .coarseAttemptFailureCountByKind[kProvisionalRecoveryCoarseIndex],
          pipelineRuntimeSummary
              .primaryCoarseArbiterLowObservableParticlePendingCount);
  LogInfo("TRACKING_V3_PIPELINE_COARSE_ATTEMPT_TIMING primarySec={:.3f} tsdfRetrySec={:.3f} particlePriorRetrySec={:.3f} legacyIcpRescueSec={:.3f} provisionalRecoverySec={:.3f}",
          pipelineRuntimeSummary
              .coarseAttemptSecondsByKind[kPrimaryCoarseIndex],
          pipelineRuntimeSummary
              .coarseAttemptSecondsByKind[kTsdfRetryCoarseIndex],
          pipelineRuntimeSummary
              .coarseAttemptSecondsByKind[kParticlePriorRetryCoarseIndex],
          pipelineRuntimeSummary
              .coarseAttemptSecondsByKind[kLegacyIcpRescueCoarseIndex],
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
  LogInfo("TRACKING_V3_PRIMARY_COARSE_ARBITER_SUMMARY usePrimaryCoarseArbiter={} considered={} bypassed={} noComparablePrior={} nonCvPrior={} largeStepRejected={} lowReferenceRejected={} bypassAccepted={} bypassRecoverable={} bypassDropped={} bypassBefore16Accepted={} bypassBefore32Accepted={} bypassAfter32Accepted={} maxCvStepMm=1.000 maxCvStepDeg=2.000 minReferenceCoverage={:.6f}",
          pipelineOptions.usePrimaryCoarseArbiter,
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
          0.0075);
  LogInfo("TRACKING_V3_NATIVE_PRIMARY_INITIALIZER_SUMMARY useNativePrimaryInitializerArbiter={} maxConsecutiveBypassAccepted={} considered={} bypassed={} noPrior={} lowReferenceRejected={} largeUpdateRejected={} consecutiveBypassRejected={} bypassAccepted={} bypassRecoverable={} bypassDropped={}",
          pipelineOptions.useNativePrimaryInitializerArbiter,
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
  const auto &frameSummaries = diagnosticMetricsSink.frameSummaries();
  if (WriteTrackingV3WorldPoseDiagnosticsCsv(
          frameInfos, facade.acceptedFrames(),
          frameSummaries,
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
  (void)WriteTrackingV3ReLOCPoseChainDiagnosticsCsv(
      frameSummaries, kTrackingV3ReLOCPoseChainDiagnosticsCsv);
  const auto &referenceDiagnostics =
      trackingReferenceService.referenceFrameDiagnostics();
  if (WriteTrackingV3ReferenceDiagnosticsCsv(
          referenceDiagnostics, frameInfos, kTrackingV3ReferenceDiagnosticsCsv)) {
    LogInfo("TRACKING_V3_REFERENCE_DIAGNOSTICS_CSV file={} rows={}",
            kTrackingV3ReferenceDiagnosticsCsv,
            referenceDiagnostics.size());
  }
  if (graphOptions.useDiagnosticLkMotionPrior) {
    const auto &diagnosticLkPrior =
        componentGraph.diagnosticLkMotionPrior();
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

  const auto octreeDrainStatus = trackingReferenceService.drainTrackingMap();
  trackingReferenceService.logAsyncTrackingMapTiming();
  if (isFailure(octreeDrainStatus)) {
    return static_cast<int>(octreeDrainStatus);
  }
  const auto meshExtractStartTime = std::chrono::steady_clock::now();
  double meshServiceExtractSec = 0.0;
  double meshPcaSummarySec = 0.0;
  MeshData octreeMesh{};
  std::array<double, 3> octreePcaExtents{0.0, 0.0, 0.0};
  if (outputOptions.exportOctreeTsdfMesh) {
    const auto meshServiceExtractStartTime = std::chrono::steady_clock::now();
    const int outputProjectionAttemptsBefore =
        outputFusionProjection.stats().integrationAttemptCount;
    auto octreeMeshResult = componentGraph.extractFinalMesh();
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
    const auto& outputProjectionStats = outputFusionProjection.stats();
    const bool usedOutputProjectionReplay =
        outputFusionProjection.stats().integrationAttemptCount >
        outputProjectionAttemptsBefore;
    LogInfo("TRACKING_V3_FINAL_MESH_SOURCE_SUMMARY source={} trackingReferenceFrames={} trackingReferenceVertices={} outputConsumedOrdinal={} outputIntegrationAttempts={} outputIntegrationSuccess={} outputLastFrameId={} outputEpisode={} outputPoseHash={} outputSequenceHash={} outputUpdateStatus={} outputIntegrated={} outputIntegratedPoints={} outputCatchUpSec={:.3f}",
            usedOutputProjectionReplay ? "outputProjectionReplay"
                                       : "trackingReferenceMap",
            trackingReferenceOctreeMap.stats().integratedFrameCount,
            trackingReferenceOctreeMap.stats().meshVertexCount,
            outputProjectionStats.consumedCommitOrdinal,
            outputProjectionStats.integrationAttemptCount,
            outputProjectionStats.integrationSuccessCount,
            outputProjectionStats.lastConsumedFrameId,
            outputProjectionStats.lastConsumedRecoveryEpisodeId,
            outputProjectionStats.lastConsumedPoseFingerprint,
            outputProjectionStats.lastConsumedSequenceFingerprint,
            static_cast<int>(outputProjectionStats.lastUpdateStatus),
            outputProjectionStats.lastUpdateIntegrated,
            outputProjectionStats.lastUpdateIntegratedPointCount,
            outputProjectionStats.catchUpSeconds);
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
  const auto &referenceServiceStats = componentGraph.trackingReferenceService().stats();
  const auto &referenceServiceFusionEligibility =
      componentGraph.trackingReferenceService().fusionEligibilitySummary();
  LogInfo("TRACKING_V3_REFERENCE_SUMMARY requested={} meshCandidate={} meshPatch={} pointMapFallback={} meshRejectMissingPose={} meshRejectQuality={} meshRejectPointMapBetter={} tsdfRaycastCandidate={} tsdfRaycastReference={} tsdfRaycastRejectMissingContext={} tsdfRaycastRejectLowSource={} tsdfRaycastRejectQuality={} tsdfRaycastRejectPointMapBetter={} tsdfRaycastBuildRequests={} tsdfRaycastRepeatedFrameRequests={} tsdfRaycastEquivalentRepeatRequests={} tsdfRaycastLastRequestFrameId={} tsdfRaycastLastRequestLastAcceptedFrameId={} tsdfRaycastLastRequestPredictedPoseSource={} tsdfRaycastLastRequestPredictedStepMm={:.3f} tsdfRaycastLastRequestPredictedStepRad={:.6f} mapProjectiveCandidate={} mapProjectiveReference={} mapProjectiveRejectMissingContext={} mapProjectiveRejectFusionContext={} mapProjectiveRejectQuality={} mapProjectiveRejectPointMapBetter={} mapProjectiveRejectPoseStep={} guideCandidate={} guideFrameReference={} guideRejectMissingContext={} guideRejectQuality={} guideRejectPointMapBetter={} guidePointMapRescue={} guideStaleRestartBypass={} guideStaleRestartRecovery={} guideRejectPoseStep={} guideRejectFusionRisk={} guideRejectConsecutive={} meshRefresh={} meshRefreshSkipped={} meshRefreshFailed={} lastMeshFrames={} lastMeshVertices={} lastMeshFaces={} lastMeshStatus={} lastMeshValid={} lastMeshOverlap={:.3f} lastTsdfRaycastValid={} lastTsdfRaycastSourceValid={} lastTsdfRaycastOverlap={:.3f} lastMapProjectiveValid={} lastMapProjectiveOverlap={:.3f} lastMapProjectiveFrames={} lastMapProjectiveFusionEligibleFrames={} lastMapProjectiveGroundedFrames={} lastMapProjectiveProvisionalFrames={} lastMapProjectivePoints={} lastMapProjectiveStepMm={:.3f} lastMapProjectiveStepRad={:.6f} lastGuideValid={} lastGuideOverlap={:.3f} lastGuideStepMm={:.3f} lastGuideStepRad={:.6f} lastGuideConsecutive={} lastPointMapValid={} lastPointMapOverlap={:.3f} meshMinValid={} meshMinOverlap={:.3f} meshMaxOverlapDrop={:.3f} tsdfRaycastMinValid={} tsdfRaycastMinOverlap={:.3f} tsdfRaycastWeakPointMapRescueMinOverlap={:.3f} tsdfRaycastMaxOverlapDrop={:.3f} mapProjectiveMinFrames={} mapProjectiveMaxFrames={} mapProjectiveMinEligibleFrames={} mapProjectiveMinValid={} mapProjectiveMinOverlap={:.3f} mapProjectiveMaxOverlapDrop={:.3f} mapProjectiveMaxStepMm={:.3f} mapProjectiveMaxStepRad={:.6f} guideMinValid={} guideMinOverlap={:.3f} guideMaxOverlapDrop={:.3f} guideMaxStepMm={:.3f} guideMaxStepRad={:.6f} guideRequireLastFusionEligible={} guideMaxConsecutive={} guideAllowStaleRestart={} guideStaleRestartMaxStepMm={:.3f} guideStaleRestartMaxStepRad={:.6f} guideStaleRestartMinFrameGap={} refTotalSec={:.3f} refPointMapSec={:.3f} refMeshRefreshSec={:.3f} refMeshSec={:.3f} refTsdfRaycastSec={:.3f} refMapProjectiveSec={:.3f} refGuideSec={:.3f} integrateTotalSec={:.3f} integrateReferenceMapSec={:.3f} integrateFusionMapSec={:.3f} integrateTrackingReferenceMapSec={:.3f} integrateFinalFusionMapSec={:.3f} integrateFusionGuideUpdateSec={:.3f} asyncFusionEnqueueSec={:.3f} asyncFusionWorkerSec={:.3f} trackingReferenceMapUpdates={} trackingReferenceSupplementalUpdates={} trackingReferenceFusionAlignedUpdates={} trackingReferenceRoutineCadenceUpdates={} trackingReferenceLowOverlapUpdates={} trackingReferenceBootstrapUpdates={} trackingReferenceOtherUpdates={} trackingReferenceSkippedUpdates={} asyncFusionQueued={} asyncFusionIntegrated={} asyncFusionFailed={} skippedReferenceMapUpdates={} skippedGuideUpdates={} skippedRoutineGuideUpdates={}",
          fusionReference.requestedCount,
          fusionReference.meshCandidateCount,
          fusionReference.meshReferenceCount,
          fusionReference.pointMapFallbackCount,
          fusionReference.meshMissingPoseRejectCount,
          fusionReference.meshQualityRejectCount,
          fusionReference.meshPointMapBetterRejectCount,
          fusionReference.tsdfRaycastCandidateCount,
          fusionReference.tsdfRaycastReferenceCount,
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
          fusionReference.mapProjectiveMissingContextRejectCount,
          fusionReference.mapProjectiveFusionContextRejectCount,
          fusionReference.mapProjectiveQualityRejectCount,
          fusionReference.mapProjectivePointMapBetterRejectCount,
          fusionReference.mapProjectivePoseStepRejectCount,
          fusionReference.guideFrameCandidateCount,
          fusionReference.guideFrameReferenceCount,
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
          fusionReference.skippedFusionGuideUpdateRoutineCadenceCount);
  LogInfo("TRACKING_V3_REFERENCE_SERVICE_SUMMARY backend={} updates={} refOnly={} pointMapAttempt={} pointMapSuccess={} pointMapSkipped={} trackingMapAttempt={} trackingMapSuccess={} trackingMapSkipped={} acquire={} trackingAcquireSuccess={} pointMapFallbackSuccess={} bootstrap={} residentAttempt={} residentSuccess={} residentFallback={} residentValid={} updateSec={:.3f} pointMapSec={:.3f} trackingMapSec={:.3f} acquireSec={:.3f} trackingAcquireSec={:.3f} pointMapFallbackSec={:.3f}",
          static_cast<int>(referenceServiceStats.backendKind),
          referenceServiceStats.updateAcceptedFrameCount,
          referenceServiceStats.trackingReferenceOnlyUpdateCount,
          referenceServiceStats.pointMapUpdateAttemptCount,
          referenceServiceStats.pointMapUpdateSuccessCount,
          referenceServiceStats.pointMapUpdateSkippedCount,
          referenceServiceStats.trackingMapUpdateAttemptCount,
          referenceServiceStats.trackingMapUpdateSuccessCount,
          referenceServiceStats.trackingMapUpdateSkippedCount,
          referenceServiceStats.acquireReferenceCount,
          referenceServiceStats.trackingReferenceAcquireSuccessCount,
          referenceServiceStats.pointMapFallbackAcquireSuccessCount,
          referenceServiceStats.bootstrapReferenceAcquireCount,
          referenceServiceStats.residentReferenceAttemptCount,
          referenceServiceStats.residentReferenceSuccessCount,
          referenceServiceStats.residentReferenceFallbackCount,
          referenceServiceStats.residentReferenceValidCount,
          referenceServiceStats.updateAcceptedFrameSeconds,
          referenceServiceStats.pointMapUpdateSeconds,
          referenceServiceStats.trackingMapUpdateSeconds,
          referenceServiceStats.acquireReferenceSeconds,
          referenceServiceStats.trackingReferenceAcquireSeconds,
          referenceServiceStats.pointMapFallbackAcquireSeconds);
  LogInfo("TRACKING_V3_REFERENCE_SERVICE_FUSION_ELIGIBILITY_SUMMARY evaluated={} eligible={} skipped={} integrated={} bootstrapAccepted={} insufficientPoints={} lowValidRatio={} initialOnly={} unstable={} lowOverlap={} lowCorr={} highResidual={} largePoseUpdate={} largePoseUpdateRecovery={} largeStep={} routineCadence={} lastFrameId={} lastReason={} lastStepMm={:.3f} eligibleFrames={} skippedFrames={}",
          referenceServiceFusionEligibility.evaluatedCount,
          referenceServiceFusionEligibility.eligibleCount,
          referenceServiceFusionEligibility.skippedCount,
          referenceServiceFusionEligibility.integratedFrameCount,
          referenceServiceFusionEligibility.bootstrapAcceptedCount,
          referenceServiceFusionEligibility.insufficientPointsCount,
          referenceServiceFusionEligibility.lowValidRatioCount,
          referenceServiceFusionEligibility.initialOnlyAfterBootstrapCount,
          referenceServiceFusionEligibility.unstableAlignmentCount,
          referenceServiceFusionEligibility.lowOverlapCount,
          referenceServiceFusionEligibility.lowCorrespondenceCount,
          referenceServiceFusionEligibility.highResidualCount,
          referenceServiceFusionEligibility.largePoseUpdateCount,
          referenceServiceFusionEligibility.largePoseUpdateRecoveryCount,
          referenceServiceFusionEligibility.largeStepFromLastFusionCount,
          referenceServiceFusionEligibility.routineFusionCadenceCount,
          referenceServiceFusionEligibility.lastFrameId,
          fusionEligibilityReasonName(referenceServiceFusionEligibility.lastReason),
          referenceServiceFusionEligibility.lastStepFromLastFusionMm,
          FormatFrameIdsCompact(referenceServiceFusionEligibility.eligibleFrameIds),
          FormatFrameIdsCompact(referenceServiceFusionEligibility.skippedFrameIds));
  LogInfo("TRACKING_V3_FINAL_FUSION_CONSISTENCY_SKIP_SUMMARY skipFinalFusionConsistencyAfterTrackingReferenceReady={}",
          referenceOptions.skipFinalFusionConsistencyAfterTrackingReferenceReady);
  LogInfo("TRACKING_V3_TRACKING_REFERENCE_UPDATE_REASON_SUMMARY updates={} supplemental={} fusionAligned={} routineCadence={} lowOverlap={} bootstrap={} other={} skipped={}",
          fusionReference.trackingReferenceMapIntegrateCount,
          fusionReference.trackingReferenceMapSupplementalIntegrateCount,
          fusionReference.trackingReferenceMapFusionAlignedIntegrateCount,
          fusionReference.trackingReferenceMapRoutineCadenceIntegrateCount,
          fusionReference.trackingReferenceMapLowOverlapIntegrateCount,
          fusionReference.trackingReferenceMapBootstrapIntegrateCount,
          fusionReference.trackingReferenceMapOtherIntegrateCount,
          fusionReference.trackingReferenceMapSkippedCount);
  LogInfo("TRACKING_V3_FINAL_FUSION_LIFECYCLE_SUMMARY attempts={} withDedicatedTrackingReference={} beforeTrackingReferenceReady={} afterTrackingReferenceReady={} withReferenceGuideRefresh={} withFusionAlignedTrackingReferenceUpdate={} deferredQueued={} deferredFlushed={} deferredFailed={} deferredPending={} deferredDiscardedForTrackingReferenceMesh={} deferredFlushSec={:.3f}",
          fusionReference.finalFusionMapAttemptCount,
          fusionReference.finalFusionMapWithDedicatedTrackingReferenceCount,
          fusionReference.finalFusionMapBeforeTrackingReferenceReadyCount,
          fusionReference.finalFusionMapAfterTrackingReferenceReadyCount,
          fusionReference.finalFusionMapWithReferenceGuideRefreshCount,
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
          legacyOctreeOptions.useDepthRangeFilter ? "active" : "inactive",
          legacyOctreeOptions.useFrameConsistencyFilter ? "active" : "inactive",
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
  LogInfo("TRACKING_V3_LEGACY_OCTREE_TSDF_TIMING integratePointImageBuildSec={:.3f} integrateConsistencySec={:.3f} integrateCudaConsistencyKernelSec={:.3f} integrateCudaConsistencyTransferSec={:.3f} integrateCudaConsistencyAttempts={} integrateCudaConsistencySuccess={} integrateCudaConsistencyFallback={} integrateCudaConsistencyCurrentUploads={} integrateCudaConsistencyCurrentCacheHits={} integrateCudaConsistencyReferenceUploads={} integrateCudaConsistencyReferenceCacheHits={} integrateSpaceContributionSec={:.3f} integrateFusionSec={:.3f} integrateFusionCollectSec={:.3f} integrateFusionParallelSec={:.3f} integrateFusionMeasuredTotalSec={:.3f} integrateFusionMeasuredCalls={} cudaTsdfSnapshotPackSec={:.3f} cudaTsdfSnapshotTransferSec={:.3f} cudaTsdfSnapshotKernelSec={:.3f} cudaTsdfSnapshotAttempts={} cudaTsdfSnapshotSuccess={} cudaTsdfSnapshotFallback={} cudaTsdfSnapshotUploads={} cudaTsdfSnapshotCacheHits={} cudaTsdfSnapshotLastLeafCount={} cudaTsdfSnapshotLastPositiveWeightCount={} cudaTsdfGuidedRaycastPackSec={:.3f} cudaTsdfGuidedRaycastTransferSec={:.3f} cudaTsdfGuidedRaycastKernelSec={:.3f} cudaTsdfGuidedRaycastAttempts={} cudaTsdfGuidedRaycastSuccess={} cudaTsdfGuidedRaycastFallback={} cudaTsdfGuidedRaycastUploads={} cudaTsdfGuidedRaycastCacheHits={} cudaTsdfGuidedRaycastGuidePoints={} cudaTsdfGuidedRaycastSampledRays={} cudaTsdfGuidedRaycastSurfaceHits={} cudaTsdfGuidedRaycastNormalHits={} cudaGuideProjectionPackSec={:.3f} cudaGuideProjectionTransferSec={:.3f} cudaGuideProjectionKernelSec={:.3f} cudaGuideProjectionAttempts={} cudaGuideProjectionSuccess={} cudaGuideProjectionFallback={} cudaGuideProjectionSourcePoints={} cudaGuideProjectionCandidates={} cudaGuideProjectionApplied={} cudaTsdfIntegrationPrepassPackSec={:.3f} cudaTsdfIntegrationPrepassTransferSec={:.3f} cudaTsdfIntegrationPrepassKernelSec={:.3f} cudaTsdfIntegrationPrepassAttempts={} cudaTsdfIntegrationPrepassSuccess={} cudaTsdfIntegrationPrepassFallback={} cudaTsdfIntegrationPrepassSourcePoints={} cudaTsdfIntegrationPrepassCandidates={} integrateGuideUpdateSec={:.3f} integrateGuideReferenceBuildSec={:.3f} integrateGuideProjectionSec={:.3f} integrateGuideUpdateAttempts={} integrateGuideUpdateSuccess={} integrateGuideNativeRef={} integrateGuidePendingRef={} integrateGuideRebuiltRef={} integrateGuideReferenceBuildFailures={} integrateGuideCurrentBuildAttempts={} integrateGuideCurrentBuildSuccess={} integrateGuideProjectionAttempts={} integrateGuideProjectionSuccess={} integrateGuideProjectionFailures={} integrateGuideLastSourcePoints={} integrateGuideLastProjectedPoints={} integrateGuideSourcePoints={} integrateGuideProjectedPoints={} raycastTemplateBuildSec={:.3f} raycastGuideBuildSec={:.3f} raycastCallSec={:.3f} raycastSnapshotSec={:.3f} raycastResultFramePrepareSec={:.3f} raycastNativeFramePrepareSec={:.3f} raycastNativeTransformSec={:.3f} raycastNativeValidCountSec={:.3f} raycastGeometryCacheStoreSec={:.3f} raycastReferenceMapSec={:.3f} raycastOrderedQualitySec={:.3f} raycastCudaOrderedQualityKernelSec={:.3f} raycastCudaOrderedQualityTransferSec={:.3f} raycastCudaOrderedQualityAttempts={} raycastCudaOrderedQualitySuccess={} raycastCudaOrderedQualityFallback={} raycastOrderedFrameBuildSec={:.3f} raycastNativeFramePublishSec={:.3f} raycastGuideFramePublishSec={:.3f} raycastReferenceMapSkipped={} raycastGeometryCacheHits={} raycastGeometryCacheMisses={} finalFusionIntegrateSec={:.3f} finalFusionIntegrateCount={}",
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
  LogInfo("TRACKING_V3_TRACKING_REFERENCE_TSDF_SUMMARY active={} frames={} deferredPrepared={} deferredFlushed={} deferredPending={} attemptedPoints={} acceptedInputPoints={} depthRangeRejected={} spaceContributionChecks={} spaceContributionTotal={} spaceContributionAvg={:.3f} spaceContributionMin={} spaceContributionMax={} spaceContributionBelowThreshold={} raycastRefRequests={} raycastRefSuccess={} raycastRefFailure={} raycastRefGuidePoints={} raycastRefValid={} raycastRefOverlap={:.3f} validLeaves={} integratePointImageBuildSec={:.3f} integrateConsistencySec={:.3f} integrateCudaConsistencyKernelSec={:.3f} integrateCudaConsistencyTransferSec={:.3f} integrateCudaConsistencyAttempts={} integrateCudaConsistencySuccess={} integrateCudaConsistencyFallback={} integrateCudaConsistencyCurrentUploads={} integrateCudaConsistencyCurrentCacheHits={} integrateCudaConsistencyReferenceUploads={} integrateCudaConsistencyReferenceCacheHits={} integrateSpaceContributionSec={:.3f} integrateFusionSec={:.3f} integrateFusionCollectSec={:.3f} integrateFusionParallelSec={:.3f} integrateFusionMeasuredTotalSec={:.3f} integrateFusionMeasuredCalls={} cudaTsdfSnapshotPackSec={:.3f} cudaTsdfSnapshotTransferSec={:.3f} cudaTsdfSnapshotKernelSec={:.3f} cudaTsdfSnapshotAttempts={} cudaTsdfSnapshotSuccess={} cudaTsdfSnapshotFallback={} cudaTsdfSnapshotUploads={} cudaTsdfSnapshotCacheHits={} cudaTsdfSnapshotLastLeafCount={} cudaTsdfSnapshotLastPositiveWeightCount={} cudaTsdfGuidedRaycastPackSec={:.3f} cudaTsdfGuidedRaycastTransferSec={:.3f} cudaTsdfGuidedRaycastKernelSec={:.3f} cudaTsdfGuidedRaycastAttempts={} cudaTsdfGuidedRaycastSuccess={} cudaTsdfGuidedRaycastFallback={} cudaTsdfGuidedRaycastUploads={} cudaTsdfGuidedRaycastCacheHits={} cudaTsdfGuidedRaycastGuidePoints={} cudaTsdfGuidedRaycastSampledRays={} cudaTsdfGuidedRaycastSurfaceHits={} cudaGuideProjectionPackSec={:.3f} cudaGuideProjectionTransferSec={:.3f} cudaGuideProjectionKernelSec={:.3f} cudaGuideProjectionAttempts={} cudaGuideProjectionSuccess={} cudaGuideProjectionFallback={} cudaGuideProjectionSourcePoints={} cudaGuideProjectionCandidates={} cudaGuideProjectionApplied={} cudaTsdfIntegrationPrepassPackSec={:.3f} cudaTsdfIntegrationPrepassTransferSec={:.3f} cudaTsdfIntegrationPrepassKernelSec={:.3f} cudaTsdfIntegrationPrepassAttempts={} cudaTsdfIntegrationPrepassSuccess={} cudaTsdfIntegrationPrepassFallback={} cudaTsdfIntegrationPrepassSourcePoints={} cudaTsdfIntegrationPrepassCandidates={} integrateGuideUpdateSec={:.3f} integrateGuideReferenceBuildSec={:.3f} integrateGuideProjectionSec={:.3f} integrateGuideUpdateAttempts={} integrateGuideUpdateSuccess={} integrateGuideNativeRef={} integrateGuidePendingRef={} integrateGuideRebuiltRef={} integrateGuideReferenceBuildFailures={} integrateGuideCurrentBuildAttempts={} integrateGuideCurrentBuildSuccess={} integrateGuideProjectionAttempts={} integrateGuideProjectionSuccess={} integrateGuideProjectionFailures={} integrateGuideLastSourcePoints={} integrateGuideLastProjectedPoints={} integrateGuideSourcePoints={} integrateGuideProjectedPoints={} raycastTemplateBuildSec={:.3f} raycastGuideBuildSec={:.3f} raycastCallSec={:.3f} raycastSnapshotSec={:.3f} raycastResultFramePrepareSec={:.3f} raycastNativeFramePrepareSec={:.3f} raycastNativeTransformSec={:.3f} raycastNativeValidCountSec={:.3f} raycastGeometryCacheStoreSec={:.3f} raycastReferenceMapSec={:.3f} raycastCudaOrderedQualityKernelSec={:.3f} raycastCudaOrderedQualityTransferSec={:.3f} raycastCudaOrderedQualityAttempts={} raycastCudaOrderedQualitySuccess={} raycastCudaOrderedQualityFallback={} raycastOrderedFrameBuildSec={:.3f} raycastNativeFramePublishSec={:.3f} raycastGuideFramePublishSec={:.3f} raycastGeometryCacheHits={} raycastGeometryCacheMisses={} fusionAlignedIntegrateSec={:.3f} fusionAlignedIntegrateCount={} routineCadenceIntegrateSec={:.3f} routineCadenceIntegrateCount={} lowOverlapIntegrateSec={:.3f} lowOverlapIntegrateCount={} bootstrapIntegrateSec={:.3f} bootstrapIntegrateCount={} otherIntegrateSec={:.3f} otherIntegrateCount={}",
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
  LogInfo("TRACKING_V3_CUDA_TSDF_STATE_FINAL_SUMMARY useCudaTsdfSurfaceState={} voxelSizeMm={:.3f} gridDim={}x{}x{} compiledWithCuda={} available={} allocated={} voxelCapacity={} allocatedBytes={} residentFrameCapacity={} residentFrameBytes={} selectedDevice={} allocateSec={:.6f} resetSec={:.6f} resetCount={} originInitialized={} originMm={:.3f},{:.3f},{:.3f} integrationAttempts={} integrationSuccess={} integrationFallback={} uploadedPoints={} integratedPoints={} droppedPoints={} updatedVoxels={} residentFrameUploads={} residentFrameUploadReuse={} residentFramePoints={} referenceOutputSupported={} orderedReferenceOutputSupported={} raycastReferenceOutputSupported={} usedForTrackingReference={} residentReferenceAttempts={} residentReferenceSuccess={} residentReferenceFallback={} residentReferencePoints={} residentReferenceValid={} residentReferencePackSec={:.6f} residentReferenceKernelSec={:.6f} residentReferenceTransferSec={:.6f} integrationPackSec={:.6f} integrationUploadSec={:.6f} integrationKernelSec={:.6f} status={}",
          cudaTsdfStateOptions.useCudaTsdfSurfaceState,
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

std::string GetEnvStringOrDefault(const char *name, const std::string &defaultValue) {
  const char *value = std::getenv(name);
  if (!value || value[0] == '\0') {
    return defaultValue;
  }
  return value;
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

static bool WritePlyFile(const MeshData &mesh, const std::string &fileName,
                         bool logDiagnostics) {
  const auto &vertices = std::get<0>(mesh);
  const auto &colors = std::get<1>(mesh);
  const auto &normals = std::get<2>(mesh);
  const auto &faces = std::get<3>(mesh);

  if (vertices.empty()) {
    if (logDiagnostics) LogError("ExportPlyFile {} Error: No vertices to export.", fileName);
    return false;
  }

  bool hasColors = (!colors.empty() && colors.size() == vertices.size());
  bool hasNormals = (!normals.empty() && normals.size() == vertices.size());

  std::ofstream file(fileName, std::ios::binary);
  if (!file.is_open()) {
    if (logDiagnostics) LogError("Error: Cannot open file {} ", fileName);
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
    if (!file) return false;
    if (!logDiagnostics) return true;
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
    if (logDiagnostics) LogError("Error writing binary PLY file {} ", fileName);
    file.close();
    return false;
  }
  return true;
}

bool ExportPlyFile(const MeshData &mesh, std::string fileName) {
  return WritePlyFile(mesh, fileName, true);
}

int main(int argc, char *argv[]) {
  if (argc > 1 && std::string(argv[1]) == "--revisit-submaps") {
    const bool fcgf = argc >= 5 && std::string(argv[4]) == "--fcgf";
    if (argc < 4 || argc > (fcgf ? 6 : 5)) {
      std::cerr << "Usage: SlamSample --revisit-submaps <frozen-scan.json> <new-report.json> [proposals.json | --fcgf [algPara.json]]\n";
      return 8;
    }
    if (fcgf) {
      return tracking_v3_revisit::Run(argv[2], argv[3], std::nullopt, true,
          argc == 6 ? std::optional<std::filesystem::path>(argv[5]) : std::nullopt);
    }
    if (argc == 5) {
      return tracking_v3_revisit::Run(argv[2], argv[3], std::filesystem::path(argv[4]));
    }
    return tracking_v3_revisit::Run(argv[2], argv[3]);
  }
  if (argc > 1 && std::string(argv[1]) == "--sparse-replay") {
    int next = 5;
    const char* priorPath = "";
    const char* traceSourceIds = "";
    const char* recoveryProbePath = "";
    const char* selectionReplayPath = "";
    if (next < argc && std::string_view(argv[next]).substr(0, 2) != "--") {
      priorPath = argv[next++];
    }
    while (next + 1 < argc && argv[next + 1][0] != '\0') {
      const std::string_view option = argv[next];
      if (option == "--trace" && traceSourceIds[0] == '\0') {
        traceSourceIds = argv[next + 1];
      } else if (option == "--recovery-probe" && recoveryProbePath[0] == '\0') {
        recoveryProbePath = argv[next + 1];
      } else if (option == "--selection-replay" && selectionReplayPath[0] == '\0') {
        selectionReplayPath = argv[next + 1];
      } else {
        break;
      }
      next += 2;
    }
    if (next != argc || (priorPath[0] != '\0' && recoveryProbePath[0] != '\0') ||
        (selectionReplayPath[0] != '\0' && priorPath[0] == '\0')) {
      std::cerr << "Usage: SlamSample --sparse-replay <manifest.json> <algPara.json> <report.json>"
                   " [one-shot-prior.json | --recovery-probe probe.json] [--trace sourceId,sourceId,...]"
                   " [--selection-replay binding.json]\n";
      return 2;
    }
    if (!InitializeLog(LogLevel::Info, 10, "v3_sparse_replay")) {
      return 2;
    }
    return tracking_v3_sparse::RunReplay(argv[2], argv[3], argv[4], priorPath, traceSourceIds, recoveryProbePath, selectionReplayPath);
  }
  if (argc > 1 && std::string(argv[1]) == "--go-refusion") {
    if (argc != 5) {
      std::cerr << "Usage: SlamSample --go-refusion <manifest.json> <solutions/index.json> <output-dir>\n";
      return 7;
    }
    return tracking_v3_go::RefuseFrozen(argv[2], argv[3], argv[4],
        [](const MeshData &mesh, std::string path) { return WritePlyFile(mesh, path, false); });
  }
  if (argc > 1 && std::string(argv[1]) == "--go-check-frozen") {
    if (argc != 3) {
      std::cerr << "Usage: SlamSample --go-check-frozen <manifest.json>\n";
      return 7;
    }
    return tracking_v3_go::CheckFrozen(argv[2]);
  }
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
  std::string jsonConfigPath = (exeDir / "algCfg_slam.json").string(); // 算法参数配置文件路径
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
  const bool freezeGo = LowerAscii(endMode) == "v3-go-freeze";
  if (argc >= 9 && LowerAscii(endMode) != "v3-go-pair" && !freezeGo) {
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

  const auto trackingV3Config =
      aidite::slam::tracking_v3::TrackingV3ConfigLoader::load(jsonConfig);
  if (!trackingV3Config) {
    LogError("SlamSample TrackingV3ConfigLoader rejected config: {}.",
             trackingV3Config.error.reason);
    return -1;
  } else {
    LogInfo("TRACKING_V3_CONFIG digest={} componentGraphDigest={} slamInterfaceEnabled={}",
            trackingV3Config.value.digest(),
            trackingV3Config.value.componentGraphDigest(),
            trackingV3Config.value.usesSlamInterface());
  }

  const bool printInitParams = GetEnvFlagOrDefault("SLAM_SAMPLE_PRINT_PARAMS", false);
  const bool enableVtkDisplay = GetEnvFlagOrDefault("SLAM_SAMPLE_ENABLE_VTK", false);
  const bool exportMeshArtifacts = GetEnvFlagOrDefault("SLAM_SAMPLE_EXPORT_MESH", false);
  TrackingV3SmokeOutputOptions trackingV3SmokeOutputOptions;
  trackingV3SmokeOutputOptions.exportGoMeshPair = LowerAscii(endMode) == "v3-go-pair";
  if ((trackingV3SmokeOutputOptions.exportGoMeshPair || freezeGo) && argc > 8) {
    if (argc != 10) {
      LogError("{} expects both reviewed source frame IDs when a pair is specified.", endMode);
      return 7;
    }
    std::array<int, 2> sources{};
    try {
      for (std::size_t i = 0; i < sources.size(); ++i) {
        const std::string raw = argv[8 + i];
        std::size_t parsed = 0;
        sources[i] = std::stoi(raw, &parsed);
        if (parsed != raw.size()) {
          LogError("Invalid reviewed source frame ID: {}", raw);
          return 7;
        }
      }
    } catch (const std::exception &error) {
      LogError("Invalid reviewed source frame IDs: {}", error.what());
      return 7;
    }
    if (sources[0] < startIdx || sources[1] > endIdx || sources[0] >= sources[1]) {
      LogError("Reviewed source IDs must be ordered and inside the replay range.");
      return 7;
    }
    trackingV3SmokeOutputOptions.reviewedGoEdgeSources = sources;
  }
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
  std::string calibParamsPath =
      GetEnvStringOrDefault("SLAM_SAMPLE_CALIB_PARAMS", "");
  if (freezeGo) {
    auto caseCalibration = std::filesystem::path(path) / "calibParams.json";
    std::error_code error;
    if (!std::filesystem::is_regular_file(caseCalibration, error)) {
      caseCalibration = std::filesystem::path(path) / "calibParams.yml";
    }
    if (jsonConfig.empty() || !std::filesystem::is_regular_file(caseCalibration, error) ||
        (!calibParamsPath.empty() && !std::filesystem::equivalent(caseCalibration, calibParamsPath, error))) {
      LogError("v3-go-freeze requires an explicit config and the case-local calibParams.json/.yml.");
      return 7;
    }
    calibParamsPath = caseCalibration.string();
    trackingV3SmokeOutputOptions.freeze = tracking_v3_go::FreezeSource{
        path, caseCalibration, jsonConfigPath, exeDir / "SlamSample.exe", startIdx, endIdx, step,
        trackingV3SmokeOutputOptions.reviewedGoEdgeSources};
  }
  if (!calibParamsPath.empty()) {
    auto ext = std::filesystem::path(calibParamsPath).extension().string();
    std::transform(ext.begin(), ext.end(), ext.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    if (ext == ".json") {
      std::ifstream calibFile(calibParamsPath);
      if (!calibFile.is_open()) {
        LogError("Failed to open calibration params: {}", calibParamsPath);
        return -1;
      }
      const auto j = nlohmann::json::parse(calibFile);
      if (j.contains("Q") && j["Q"].is_array()) {
        const auto& qArr = j["Q"];
        if (qArr.size() == 4 && qArr[0].is_array()) {
          cameraParamsQ = cv::Mat(4, 4, CV_64F);
          for (int r = 0; r < 4; ++r)
            for (int c = 0; c < 4; ++c) cameraParamsQ.at<double>(r, c) = qArr[r][c].get<double>();
        } else if (qArr.size() == 16 && qArr[0].is_number()) {
          cameraParamsQ = cv::Mat(4, 4, CV_64F);
          for (int idx = 0; idx < 16; ++idx) cameraParamsQ.at<double>(idx / 4, idx % 4) = qArr[idx].get<double>();
        }
      }
    } else {
      cv::FileStorage calibParams(calibParamsPath, cv::FileStorage::READ);
      if (!calibParams.isOpened()) {
        LogError("Failed to open calibration params: {}", calibParamsPath);
        return -1;
      }
      calibParams["Q"] >> cameraParamsQ;
    }
    if (cameraParamsQ.empty() || cameraParamsQ.rows != 4 ||
        cameraParamsQ.cols != 4) {
      LogError("Calibration params missing 4x4 Q matrix: {}",
               calibParamsPath);
      return -1;
    }
    LogInfo("Loaded camera Q matrix from calibration params: {}",
            calibParamsPath);
  }
  const bool paced = endMode == "v3-paced" || endMode == "v3-paced-slow-ui" || endMode == "v3-paced-pause";
  const bool initReplayCamera = trackingV3Config.value.usesSlamInterface() &&
      (paced || !calibParamsPath.empty());
  if (initReplayCamera) {
    try {
      auto effectiveConfig = trackingV3Config.value.root();
      slam_replay::applyCameraQ(effectiveConfig, cameraParamsQ);
      jsonConfig = effectiveConfig.dump();
    } catch (const std::exception& error) {
      LogError("Invalid Tracking V3 replay calibration: {}", error.what());
      return 2;
    }
  }
  if (paced) {
    if (!trackingV3Config.value.usesSlamInterface()) {
      LogError("v3-paced requires the Tracking V3 SlamInterface backend");
      return 2;
    }
    const int periodMs = legacyFeedSleepMsOverride > 0 ? legacyFeedSleepMsOverride : 40;
    MeshData mesh, chunks, resync;
    const int result = RunTrackingV3PacedReplay(
        path, startIdx, endIdx, jsonConfig, periodMs,
        finishTimeoutMs, exportMeshArtifacts ? &mesh : nullptr,
        exportMeshArtifacts ? &chunks : nullptr, exportMeshArtifacts ? &resync : nullptr,
        endMode == "v3-paced-slow-ui" ? 120 : 0, endMode == "v3-paced-pause" ? 350 : 0);
    if (result == 0 && exportMeshArtifacts &&
        (!ExportPlyFile(mesh, "TrackingV3PacedFinal.ply") ||
         (MeshHasVertices(chunks) && !ExportPlyFile(chunks, "TrackingV3PacedChunks.ply")) ||
         (MeshHasVertices(resync) && !ExportPlyFile(resync, "TrackingV3PacedResync.ply")))) {
      return 6;
    }
    return result;
  }
  if (IsTrackingV3SmokeMode(endMode)) {
    const auto& sharedTrackingV3Config = trackingV3Config.value;
    const auto islandFilterOptions = sharedTrackingV3Config.islandFilterOptions();
    auto legacyOctreeOptions = sharedTrackingV3Config.legacyOctreeOptions();
    const auto legacyCamera =
        TrackingV3CameraModelFromLegacyMatrix(cameraParamsQ);
    if (legacyCamera.valid) {
      legacyOctreeOptions.fallbackCamera = legacyCamera;
    }
    const auto graphOptions =
        aidite::slam::tracking_v3::TrackingV3ComponentGraph::makeOptions(
            sharedTrackingV3Config, legacyOctreeOptions);
    const auto fallbackPolicy = sharedTrackingV3Config.fallbackPolicy();
    LogInfo("SlamSample: Running Tracking V3 smoke mode '{}' with path={} startIdx={} endIdx={} step={}.",
            endMode, path, startIdx, endIdx, step);
    return RunTrackingV3Smoke(path, startIdx, endIdx, step,
                              IsTrackingV3Smoke20Mode(endMode),
                              islandFilterOptions,
                              graphOptions,
                              sharedTrackingV3Config.optimizationMode(),
                              sharedTrackingV3Config.deferRoutineRevisits(),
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
  if (!initReplayCamera) slam.SetCameraMatrix(cameraParamsQ);

  if (!trackingV3Config.value.usesSlamInterface()) {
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
    LogInfo(
        "SlamSample: ConfigureTeethScanOptDirectImpl(simpleRate={}, maxDistance={}, centerDiffThr={}, angleDiffThr={}, adjMeanDisThr={}, deleteThr={}, accurateMode={}, leastNum={}, adjPairNumThr={})",
        directImplSimpleRate, directImplMaxDistance, directImplCenterDiffThr,
        directImplAngleDiffThr, directImplAdjMeanDisThr, directImplDeleteThr,
        directImplAccurateMode, directImplLeastNum, directImplAdjPairNumThr);
    slam.ConfigureTeethScanOptDirectImpl(
        directImplSimpleRate, directImplMaxDistance, directImplCenterDiffThr,
        directImplAngleDiffThr, directImplAdjMeanDisThr, directImplDeleteThr,
        directImplAccurateMode, directImplLeastNum, directImplAdjPairNumThr);
  } else {
    LogInfo("SlamSample: TrackingV3 global optimization mode is controlled by JSON.");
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
