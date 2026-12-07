#include "aidite_fcgf/coarse_registration.hpp"

#include <Eigen/Cholesky>
#include <Eigen/Geometry>

#include <tbb/blocked_range.h>
#include <tbb/parallel_reduce.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <unordered_set>

namespace aidite::fcgf {
namespace {

using Matrix6f = Eigen::Matrix<float, 6, 6>;
using Vector6f = Eigen::Matrix<float, 6, 1>;

struct NormalEquations {
  Matrix6f hessian{Matrix6f::Zero()};
  Vector6f gradient{Vector6f::Zero()};

  void join(const NormalEquations& other) {
    hessian += other.hessian;
    gradient += other.gradient;
  }
};

struct Normalization {
  Eigen::Vector3f firstCenter{Eigen::Vector3f::Zero()};
  Eigen::Vector3f secondCenter{Eigen::Vector3f::Zero()};
  float scale{};
};

void setError(std::string* error, const std::string& message) {
  if (error != nullptr) {
    *error = message;
  }
}

Eigen::Vector3f pointAt(const float* xyz, std::int64_t index) {
  const auto offset = static_cast<std::size_t>(index) * 3U;
  return {xyz[offset], xyz[offset + 1U], xyz[offset + 2U]};
}

Eigen::Vector3f centroid(const float* xyz, std::int64_t count,
                         const char* name) {
  Eigen::Vector3d sum = Eigen::Vector3d::Zero();
  for (std::int64_t index = 0; index < count; ++index) {
    const auto point = pointAt(xyz, index);
    if (!point.allFinite()) {
      throw std::invalid_argument(std::string(name) +
                                  " point cloud contains NaN or infinity");
    }
    sum += point.cast<double>();
  }
  return (sum / static_cast<double>(count)).cast<float>();
}

Normalization normalizeClouds(const float* firstXyz,
                              std::int64_t firstPointCount,
                              const float* secondXyz,
                              std::int64_t secondPointCount) {
  Normalization normalization;
  normalization.firstCenter = centroid(firstXyz, firstPointCount, "First");
  normalization.secondCenter =
      centroid(secondXyz, secondPointCount, "Second");

  float maximumRadius{};
  const auto updateScale = [&maximumRadius](const float* xyz,
                                             std::int64_t count,
                                             const Eigen::Vector3f& center) {
    for (std::int64_t index = 0; index < count; ++index) {
      maximumRadius = std::max(maximumRadius,
                               (pointAt(xyz, index) - center).norm());
    }
  };
  updateScale(firstXyz, firstPointCount, normalization.firstCenter);
  updateScale(secondXyz, secondPointCount, normalization.secondCenter);
  if (!std::isfinite(maximumRadius) || maximumRadius <= 1.0e-7F) {
    throw std::invalid_argument(
        "FGR requires point clouds with non-zero spatial extent");
  }
  normalization.scale = maximumRadius;
  return normalization;
}

Eigen::Matrix4f rigidIncrement(const Vector6f& step) {
  const auto rotation = step.head<3>();
  const auto angle = rotation.norm();
  Eigen::Matrix3f rotationMatrix = Eigen::Matrix3f::Identity();
  if (angle > 1.0e-8F) {
    rotationMatrix = Eigen::AngleAxisf(angle, rotation / angle).toRotationMatrix();
  }
  Eigen::Matrix4f increment = Eigen::Matrix4f::Identity();
  increment.block<3, 3>(0, 0) = rotationMatrix;
  increment.block<3, 1>(0, 3) = step.tail<3>();
  return increment;
}

}  // namespace

bool estimateTransformFgr(
    const float* firstXyz, std::int64_t firstPointCount,
    const float* secondXyz, std::int64_t secondPointCount,
    const std::vector<FeatureMatch>& matches,
    const AiditeFcgfConfig& options, FgrResult* result, std::string* error) {
  if (result != nullptr) {
    *result = FgrResult{};
  }
  if (error != nullptr) {
    error->clear();
  }
  try {
    if (firstXyz == nullptr || secondXyz == nullptr || result == nullptr ||
        firstPointCount < 3 || secondPointCount < 3) {
      setError(error, "FGR needs two non-null point clouds with at least 3 points");
      return false;
    }
    if (static_cast<std::uint64_t>(firstPointCount) >
            std::numeric_limits<std::size_t>::max() / 3U ||
        static_cast<std::uint64_t>(secondPointCount) >
            std::numeric_limits<std::size_t>::max() / 3U) {
      setError(error, "FGR point-cloud size is too large");
      return false;
    }
    if (matches.size() < 3U) {
      setError(error, "FGR requires at least 3 feature correspondences");
      return false;
    }

    std::unordered_set<std::int64_t> firstIndices;
    std::unordered_set<std::int64_t> secondIndices;
    firstIndices.reserve(matches.size());
    secondIndices.reserve(matches.size());
    for (const auto& match : matches) {
      if (match.firstIndex < 0 || match.firstIndex >= firstPointCount ||
          match.secondIndex < 0 || match.secondIndex >= secondPointCount) {
        setError(error, "A feature correspondence index is outside its point cloud");
        return false;
      }
      firstIndices.insert(match.firstIndex);
      secondIndices.insert(match.secondIndex);
    }
    if (firstIndices.size() < 3U || secondIndices.size() < 3U) {
      setError(error, "FGR requires at least 3 distinct points on each cloud");
      return false;
    }

    const auto normalization = normalizeClouds(
        firstXyz, firstPointCount, secondXyz, secondPointCount);
    Eigen::Matrix4f normalizedTransform = Eigen::Matrix4f::Identity();

    const float exponent =
        options.fgr_iterations > 1
            ? std::log(options.fgr_final_mu / options.fgr_initial_mu) /
                  static_cast<float>(options.fgr_iterations - 1)
            : 0.0F;
    for (int iteration = 0; iteration < options.fgr_iterations; ++iteration) {
      const float mu = options.fgr_iterations == 1
                           ? options.fgr_final_mu
                           : options.fgr_initial_mu *
                                 std::exp(exponent * static_cast<float>(iteration));
      // 使用确定性归约固定浮点累加合并树结构，避免工作窃取调度引入 ULP 漂移。
      const auto normal = tbb::parallel_deterministic_reduce(
          tbb::blocked_range<std::size_t>(0, matches.size(), 64), NormalEquations{},
          [&](const tbb::blocked_range<std::size_t>& range,
              NormalEquations local) {
            for (std::size_t index = range.begin(); index != range.end();
                 ++index) {
              const auto& match = matches[index];
              const Eigen::Vector3f first =
                  (pointAt(firstXyz, match.firstIndex) -
                   normalization.firstCenter) /
                  normalization.scale;
              const Eigen::Vector3f second =
                  (pointAt(secondXyz, match.secondIndex) -
                   normalization.secondCenter) /
                  normalization.scale;
              const Eigen::Vector3f transformed =
                  normalizedTransform.block<3, 3>(0, 0) * first +
                  normalizedTransform.block<3, 1>(0, 3);
              const Eigen::Vector3f residual = transformed - second;
              const float squaredDistance = residual.squaredNorm();
              const float ratio = mu / (squaredDistance + mu);
              const float weight = ratio * ratio;

              Eigen::Matrix<float, 3, 6> jacobian;
              jacobian << 0.0F, transformed.z(), -transformed.y(), 1.0F,
                  0.0F, 0.0F, -transformed.z(), 0.0F, transformed.x(), 0.0F,
                  1.0F, 0.0F, transformed.y(), -transformed.x(), 0.0F, 0.0F,
                  0.0F, 1.0F;
              local.hessian.noalias() += weight * jacobian.transpose() * jacobian;
              local.gradient.noalias() += weight * jacobian.transpose() * residual;
            }
            return local;
          },
          [](NormalEquations left, const NormalEquations& right) {
            left.join(right);
            return left;
          });

      Matrix6f hessian = normal.hessian;
      hessian.diagonal().array() += 1.0e-6F;
      Eigen::LDLT<Matrix6f> solver(hessian);
      if (solver.info() != Eigen::Success) {
        setError(error, "FGR normal equation decomposition failed");
        return false;
      }
      const Vector6f step = solver.solve(-normal.gradient);
      if (solver.info() != Eigen::Success || !step.allFinite()) {
        setError(error, "FGR could not solve a finite rigid-motion update");
        return false;
      }
      normalizedTransform = rigidIncrement(step) * normalizedTransform;
    }

    const Eigen::Matrix3f rotation = normalizedTransform.block<3, 3>(0, 0);
    const Eigen::Vector3f translation =
        normalization.scale * normalizedTransform.block<3, 1>(0, 3) +
        normalization.secondCenter - rotation * normalization.firstCenter;
    result->sourceToTarget = Eigen::Matrix4f::Identity();
    result->sourceToTarget.block<3, 3>(0, 0) = rotation;
    result->sourceToTarget.block<3, 1>(0, 3) = translation;
    if (!result->sourceToTarget.allFinite()) {
      setError(error, "FGR produced a non-finite transform");
      return false;
    }

    const float inlierDistanceSquared =
        options.geometric_inlier_distance * options.geometric_inlier_distance;
    double inlierSquaredResidualSum = 0.0;
    for (const auto& match : matches) {
      const Eigen::Vector3f transformed =
          rotation * pointAt(firstXyz, match.firstIndex) + translation;
      const float squaredResidual =
          (transformed - pointAt(secondXyz, match.secondIndex)).squaredNorm();
      if (std::isfinite(squaredResidual) &&
          squaredResidual <= inlierDistanceSquared) {
        ++result->inlierCount;
        inlierSquaredResidualSum += static_cast<double>(squaredResidual);
      }
    }
    if (result->inlierCount > 0) {
      result->inlierResidual = static_cast<float>(std::sqrt(
          inlierSquaredResidualSum / static_cast<double>(result->inlierCount)));
    }

    return true;
  } catch (const std::exception& exception) {
    setError(error, exception.what());
    return false;
  }
}

}  // namespace aidite::fcgf
