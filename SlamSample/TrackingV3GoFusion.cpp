#include "TrackingV3GoFusion.h"

#include <Eigen/LU>
#include <tbb/global_control.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <limits>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <variant>

namespace tracking_v3_go {
namespace {

using namespace aidite::slam::tracking_v3;
using Json = nlohmann::json;
using TsdfOptions = LegacyOctreeTsdfBackendOptions;

constexpr char kObservationFormat[] = "contiguous-surface-tensors-le-v1";
constexpr char kRefusionPolicy[] = "legacy-octree-tsdf-single-tbb-worker";

void Require(bool valid, const char *message) {
  if (!valid) {
    throw std::runtime_error(message);
  }
}

void RequireLittleEndian() {
  const uint16_t marker = 1;
  Require(*reinterpret_cast<const unsigned char *>(&marker) == 1,
          "frozen observation and mesh format requires a little-endian host");
  static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559);
  static_assert(sizeof(double) == 8 && std::numeric_limits<double>::is_iec559);
}

Json WriteCamera(const SurfaceCameraModel &camera) {
  return {{"fx", camera.fx}, {"fy", camera.fy}, {"cx", camera.cx},
          {"cy", camera.cy}, {"valid", camera.valid}};
}

SurfaceCameraModel ReadCamera(const Json &json) {
  return {json.at("fx").get<double>(), json.at("fy").get<double>(),
          json.at("cx").get<double>(), json.at("cy").get<double>(),
          json.at("valid").get<bool>()};
}

template <typename Options, typename Visit>
void VisitOptions(Options &o, const Visit &field) {
  field("treeDepth", o.treeDepth);
  field("pointDisMm", o.pointDisMm);
  field("codeNum", o.codeNum);
  field("sampleX", o.sampleX);
  field("sampleY", o.sampleY);
  field("leftUpX", o.leftUpCoor.x());
  field("leftUpY", o.leftUpCoor.y());
  field("useDepthRangeFilter", o.useDepthRangeFilter);
  field("minDepthMm", o.minDepthMm);
  field("maxDepthMm", o.maxDepthMm);
  field("useFrameConsistencyFilter", o.useFrameConsistencyFilter);
  field("consistencyQueueSize", o.consistencyQueueSize);
  field("consistencyCorrDistanceMm", o.consistencyCorrDistanceMm);
  field("consistencyDeleteDistanceMm", o.consistencyDeleteDistanceMm);
  field("spaceContributionThreshold", o.spaceContributionThreshold);
  field("raycastNormalRange", o.raycastNormalRange);
  field("raycastNormalDistanceMm", o.raycastNormalDistanceMm);
  field("raycastGuideDistanceVoxels", o.raycastGuideDistanceVoxels);
  field("minRaycastReferenceValidCount", o.minRaycastReferenceValidCount);
  field("useRaycastReferenceMapQuality", o.useRaycastReferenceMapQuality);
  field("useCudaOrderedReferenceQuality", o.useCudaOrderedReferenceQuality);
  field("useCudaTsdfIntegrationPrepass", o.useCudaTsdfIntegrationPrepass);
  field("useSpaceContributionStats", o.useSpaceContributionStats);
}

Json WriteTsdfOptions(const TsdfOptions &options) {
  Json result = {{"fallbackCamera", WriteCamera(options.fallbackCamera)}};
  VisitOptions(options, [&](const char *key, const auto &value) {
    result[key] = value;
  });
  return result;
}

TsdfOptions ReadTsdfOptions(const Json &json) {
  TsdfOptions options;
  VisitOptions(options, [&](const char *key, auto &value) {
    json.at(key).get_to(value);
  });
  options.fallbackCamera = ReadCamera(json.at("fallbackCamera"));
  Require(options.treeDepth > 2 && options.treeDepth < 30 &&
              std::isfinite(options.pointDisMm) && options.pointDisMm > 0.0f &&
              options.sampleX > 0 && options.sampleY > 0 &&
              options.consistencyQueueSize > 0,
          "invalid frozen TSDF settings");
  return options;
}

bool IsRigidPose(const Eigen::Matrix4f &pose) {
  const auto r = pose.block<3, 3>(0, 0);
  return pose.allFinite() &&
         (pose.row(3) - Eigen::RowVector4f(0, 0, 0, 1)).cwiseAbs().maxCoeff() <
             1.e-5f &&
         (r.transpose() * r - Eigen::Matrix3f::Identity()).cwiseAbs().maxCoeff() <
             2.e-3f &&
         std::abs(r.determinant() - 1.f) < 2.e-3f;
}

std::array<float, 16> PoseValues(const Eigen::Matrix4f &pose) {
  std::array<float, 16> values;
  Eigen::Map<Eigen::Matrix<float, 4, 4, Eigen::RowMajor>> mapped(values.data());
  mapped = pose;
  return values;
}

Eigen::Matrix4f ReadPose(const Json &json) {
  Require(json.is_array() && json.size() == 16, "invalid frozen originalPose");
  const auto values = json.get<std::array<float, 16>>();
  const Eigen::Matrix4f pose =
      Eigen::Map<const Eigen::Matrix<float, 4, 4, Eigen::RowMajor>>(values.data());
  Require(IsRigidPose(pose), "frozen originalPose is not rigid");
  return pose;
}

constexpr std::array<std::pair<SurfaceAttributeKey, const char *>, 7> kAttributes{{
    {SurfaceAttributeKey::Positions, "Positions"},
    {SurfaceAttributeKey::Normals, "Normals"},
    {SurfaceAttributeKey::Colors, "Colors"},
    {SurfaceAttributeKey::Confidence, "Confidence"},
    {SurfaceAttributeKey::Labels, "Labels"},
    {SurfaceAttributeKey::Validity, "Validity"},
    {SurfaceAttributeKey::Uv, "Uv"},
}};

const char *ScalarName(SurfaceScalarType scalar) {
  switch (scalar) {
  case SurfaceScalarType::UInt8: return "uint8";
  case SurfaceScalarType::Int32: return "int32";
  case SurfaceScalarType::Float32: return "float32";
  case SurfaceScalarType::Float64: return "float64";
  default: throw std::runtime_error("unsupported frozen tensor scalar type");
  }
}

SurfaceScalarType ReadScalar(const std::string &name) {
  for (auto scalar : {SurfaceScalarType::UInt8, SurfaceScalarType::Int32,
                      SurfaceScalarType::Float32, SurfaceScalarType::Float64}) {
    if (name == ScalarName(scalar)) {
      return scalar;
    }
  }
  throw std::runtime_error("invalid frozen tensor scalar type");
}

SurfaceAttributeKey ReadAttribute(const std::string &name) {
  for (const auto &[key, label] : kAttributes) {
    if (name == label) {
      return key;
    }
  }
  throw std::runtime_error("invalid frozen tensor attribute");
}

void ReadExact(std::istream &file, void *data, std::size_t size) {
  Require(size <= static_cast<std::size_t>(std::numeric_limits<std::streamsize>::max()),
          "frozen binary read is too large");
  Require(static_cast<bool>(file.read(static_cast<char *>(data),
                                      static_cast<std::streamsize>(size))),
          "incomplete frozen binary payload");
}

bool IsValidRecord(const AcceptedFrameRecord &record, std::size_t index) {
  return record.state == AcceptedFrameRecordState::Committed &&
         record.commitOrdinal == index + 1 && record.frameId >= 0 &&
         record.frameId == record.frame.frameId() && record.frame.handle() &&
         record.frame.handle()->payloadOwner() && IsRigidPose(record.pose);
}

bool HasDenseRefusionTensors(const SurfaceFrame &frame) {
  const auto &extent = frame.extent();
  if (!extent.ordered()) {
    return false;
  }
  for (const auto key : {SurfaceAttributeKey::Positions, SurfaceAttributeKey::Normals}) {
    const auto value = frame.storage().tensor(key);
    if (!value || value.value->scalarType() != SurfaceScalarType::Float32 ||
        value.value->rank() != 3 || value.value->dim(0) != extent.height ||
        value.value->dim(1) != extent.width || value.value->dim(2) < 3) {
      return false;
    }
  }
  return true;
}

struct TensorData {
  std::variant<std::vector<uint8_t>, std::vector<int32_t>,
               std::vector<float>, std::vector<double>> values;

  const void *read(SurfaceScalarType scalar, std::size_t count, std::istream &file) {
    switch (scalar) {
    case SurfaceScalarType::UInt8: values.emplace<std::vector<uint8_t>>(); break;
    case SurfaceScalarType::Int32: values.emplace<std::vector<int32_t>>(); break;
    case SurfaceScalarType::Float32: values.emplace<std::vector<float>>(); break;
    case SurfaceScalarType::Float64: values.emplace<std::vector<double>>(); break;
    default: throw std::runtime_error("unsupported frozen tensor scalar type");
    }
    return std::visit([&](auto &buffer) -> const void * {
      buffer.resize(count);
      ReadExact(file, buffer.data(), sizeof(buffer.front()) * count);
      return buffer.data();
    }, values);
  }
};

using ObservationStorage = std::map<SurfaceAttributeKey, TensorData>;

SurfaceFrame ReadFrame(const Json &frame, std::istream &file,
                       uint64_t &offset, uint64_t fileSize) {
  SurfaceFrameDescriptor descriptor;
  descriptor.frameId = frame.at("frameId").get<int>();
  descriptor.timestampNs = frame.at("timestampNs").get<int64_t>();
  const auto &extent = frame.at("extent");
  descriptor.extent = {extent.at("width").get<int>(), extent.at("height").get<int>(),
                       extent.at("packedCount").get<int>()};
  descriptor.camera = ReadCamera(frame.at("camera"));
  const auto &quality = frame.at("quality");
  descriptor.qualityHint = {quality.at("valid").get<bool>(),
                            quality.at("totalPointCount").get<std::size_t>(),
                            quality.at("validPointCount").get<std::size_t>(),
                            quality.at("validNormalCount").get<std::size_t>()};
  auto owner = std::make_shared<ObservationStorage>();
  descriptor.source.kind = SurfaceSourceKind::SurfaceTensor;
  descriptor.source.ownerToken = owner.get();
  SurfaceFrame result(descriptor);
  const auto &tensors = frame.at("tensors");
  Require(tensors.is_array() && tensors.size() <= kAttributes.size(),
          "invalid frozen tensor list");
  for (const auto &tensor : tensors) {
    const auto key = ReadAttribute(tensor.at("attribute").get<std::string>());
    const auto scalar = ReadScalar(tensor.at("scalar").get<std::string>());
    const auto &dimensions = tensor.at("shape");
    Require(dimensions.is_array() &&
                (dimensions.size() == 2 || dimensions.size() == 3),
            "unsupported frozen tensor rank");
    std::vector<int> dims;
    std::size_t size = surfaceScalarTypeSize(scalar);
    Require(offset <= fileSize && tensor.at("byteOffset").get<uint64_t>() == offset,
            "invalid frozen tensor offset");
    for (const auto &dimension : dimensions) {
      const int dim = dimension.get<int>();
      Require(dim > 0 && static_cast<uint64_t>(dim) <= (fileSize - offset) / size,
              "invalid frozen tensor extent or truncated binary");
      size *= static_cast<std::size_t>(dim);
      dims.push_back(dim);
    }
    Require(tensor.at("byteCount").get<std::size_t>() == size,
            "frozen tensor size differs from its shape");
    const auto shape = dims.size() == 3 ? SurfaceTensorShape::image(dims[0], dims[1], dims[2])
                                       : SurfaceTensorShape::packed(dims[0], dims[1]);
    auto [storage, inserted] = owner->try_emplace(key);
    Require(inserted, "duplicate frozen tensor attribute");
    const auto *data = storage->second.read(scalar, size / surfaceScalarTypeSize(scalar), file);
    Require(!isFailure(result.storage().setTensor(
                SurfaceTensor::external(key, scalar, shape, data, FrameResidency::HostOnly))),
            "could not attach frozen tensor");
    offset += size;
  }
  Require(HasDenseRefusionTensors(result) && !isFailure(result.captureStorage(owner)),
          "missing essential frozen dense observations");
  return result;
}

} // namespace

Json WriteFusionObservations(const std::filesystem::path &path,
                             const std::vector<AcceptedFrameRecord> &records,
                             const TsdfOptions &options) {
  RequireLittleEndian();
  Require(!records.empty(), "cannot freeze an empty accepted sequence");
  std::ofstream file(path, std::ios::binary);
  Require(static_cast<bool>(file), "cannot create frozen fusion observations");
  Json frames = Json::array();
  uint64_t offset = 0;
  for (std::size_t i = 0; i < records.size(); ++i) {
    const auto &record = records[i];
    Require(IsValidRecord(record, i), "invalid committed fusion observation");
    const auto &frame = record.frame;
    const auto &extent = frame.extent();
    const auto &quality = frame.qualityHint();
    Json tensors = Json::array();
    for (const auto &[key, attribute] : kAttributes) {
      const auto entry = frame.storage().tensor(key);
      if (!entry) {
        continue;
      }
      const auto &tensor = *entry.value;
      Require(!isDeviceResidency(tensor.residency()) &&
                  (tensor.rank() == 2 || tensor.rank() == 3),
              "freeze requires contiguous host tensors");
      std::vector<int64_t> shape;
      for (int axis = 0; axis < tensor.rank(); ++axis) {
        shape.push_back(tensor.dim(axis));
      }
      const auto size = tensor.byteSize();
      Require(size <= static_cast<std::size_t>(std::numeric_limits<std::streamsize>::max()),
              "frozen tensor is too large");
      file.write(static_cast<const char *>(tensor.data()), static_cast<std::streamsize>(size));
      Require(static_cast<bool>(file), "failed writing frozen fusion observation");
      tensors.push_back({{"attribute", attribute}, {"scalar", ScalarName(tensor.scalarType())},
                         {"shape", shape}, {"byteOffset", offset}, {"byteCount", size}});
      offset += size;
    }
    Require(HasDenseRefusionTensors(frame) &&
                tensors.size() == frame.storage().size(),
            "missing essential dense capture tensors or unknown tensor attribute");
    frames.push_back({
        {"commitOrdinal", record.commitOrdinal}, {"frameId", record.frameId},
        {"timestampNs", frame.timestampNs()}, {"originalPose", PoseValues(record.pose)},
        {"poseFingerprint", std::to_string(record.poseFingerprint)},
        {"sequenceFingerprint", std::to_string(record.sequenceFingerprint)},
        {"recoveryEpisodeId", record.recoveryEpisodeId},
        {"extent", {{"width", extent.width}, {"height", extent.height},
                    {"packedCount", extent.packedCount}}},
        {"camera", WriteCamera(frame.camera())},
        {"quality", {{"valid", quality.valid}, {"totalPointCount", quality.totalPointCount},
                     {"validPointCount", quality.validPointCount},
                     {"validNormalCount", quality.validNormalCount}}},
        {"skipFrameConsistencyFilter", record.mapRequest.skipFrameConsistencyFilter},
        {"refreshReferenceGuide", record.mapRequest.refreshReferenceGuide},
        {"tensors", std::move(tensors)},
    });
  }
  file.close();
  Require(static_cast<bool>(file), "failed closing frozen fusion observations");
  return {{"observationFormat", kObservationFormat}, {"byteCount", offset},
          {"tsdf", WriteTsdfOptions(options)}, {"refusionPolicy", kRefusionPolicy},
          {"acceptedSequenceFingerprint", std::to_string(records.back().sequenceFingerprint)},
          {"frames", std::move(frames)}};
}

FrozenFusion ReadFusionObservations(const std::filesystem::path &path, const Json &metadata) {
  RequireLittleEndian();
  Require(metadata.at("observationFormat") == kObservationFormat &&
              metadata.at("refusionPolicy") == kRefusionPolicy,
          "unsupported frozen fusion format or refusion policy");
  const auto options = ReadTsdfOptions(metadata.at("tsdf"));
  const auto fileSize = std::filesystem::file_size(path);
  std::ifstream file(path, std::ios::binary);
  Require(static_cast<bool>(file) && metadata.at("byteCount").get<uint64_t>() == fileSize,
          "missing or incorrectly sized frozen fusion observations");
  const auto &frames = metadata.at("frames");
  Require(frames.is_array() && !frames.empty(), "no frozen fusion observation metadata");
  AcceptedFrameStore store;
  uint64_t offset = 0;
  for (const auto &frame : frames) {
    AcceptedFrameDraft draft;
    draft.frameId = frame.at("frameId").get<int>();
    draft.frame = ReadFrame(frame, file, offset, fileSize);
    draft.pose = ReadPose(frame.at("originalPose"));
    draft.decision.type = TrackingDecisionType::Accepted;
    draft.decision.frameId = draft.frameId;
    draft.decision.pose = draft.pose;
    draft.decision.poseValid = true;
    draft.recoveryEpisodeId = frame.at("recoveryEpisodeId").get<uint64_t>();
    draft.mapRequest.skipFrameConsistencyFilter = frame.at("skipFrameConsistencyFilter").get<bool>();
    draft.mapRequest.refreshReferenceGuide = frame.at("refreshReferenceGuide").get<bool>();

    const auto prepared = store.prepare(std::move(draft));
    const auto ordinal = frame.at("commitOrdinal").get<uint64_t>();
    Require(prepared && prepared.value.commitOrdinal == ordinal &&
                frame.at("poseFingerprint") == std::to_string(prepared.value.poseFingerprint) &&
                frame.at("sequenceFingerprint") == std::to_string(prepared.value.sequenceFingerprint) &&
                !isFailure(store.markProjectionApplied(ordinal, AcceptedFrameProjection::TrackingMap)) &&
                !isFailure(store.markProjectionApplied(ordinal, AcceptedFrameProjection::MotionHistory)) &&
                static_cast<bool>(store.commit(ordinal)),
            "frozen committed frame sequence or original pose fingerprint mismatch");
  }
  Require(offset == fileSize &&
              metadata.at("acceptedSequenceFingerprint") ==
                  std::to_string(store.summary().acceptedSequenceFingerprint),
          "frozen input has unclaimed bytes or incorrect sequence fingerprint");
  return {store.committedRecords(), options};
}

SurfaceMapIntegrationRequest MakeRefusionRequest(const AcceptedFrameRecord &record,
                                                 const Eigen::Matrix4f &pose) {
  SurfaceMapIntegrationRequest request = record.mapRequest;
  request.frame = &record.frame;
  request.frameToMapPose = pose;
  request.poseValid = true;
  request.integrationMode = SurfaceMapIntegrationMode::Full;
  request.attribution = SurfaceMapIntegrationAttribution::FinalFusion;
  request.orderedReferenceFrame = nullptr;
  request.orderedReferencePose = Eigen::Matrix4f::Identity();
  request.orderedReferencePoseValid = false;
  request.orderedReferenceNativeView = nullptr;
  request.orderedReferenceNativeViewKind = ReferenceNativeViewKind::None;
  return request;
}

SurfaceMapMeshResult BuildFusionMesh(const std::vector<AcceptedFrameRecord> &records,
                                    const TsdfOptions &options, std::size_t count,
                                    const OptimizedPoseOverlay *overlay, bool deterministic) {
  Require(count > 0 && count <= records.size(), "invalid frozen refusion frame count");
  if (overlay != nullptr) {
    Require(overlay->ready && overlay->poses.size() == records.size(),
            "refusion overlay does not cover committed observations");
    Require(records.front().pose.isApprox(overlay->poses.front().globalPose, 1.e-5f),
            "refusion overlay moved the first anchor");
  }
  // Parallel legacy fusion can change accumulation order; marching cubes can
  // change output index order. Freeze both under a single-worker offline policy.
  std::optional<tbb::global_control> threadLimit;
  if (deterministic) {
    Require(!options.useCudaTsdfIntegrationPrepass,
            "deterministic frozen refusion does not support a CUDA integration prepass");
    threadLimit.emplace(tbb::global_control::max_allowed_parallelism, 1);
  }
  LegacyOctreeTsdfBackend map(options);
  for (std::size_t i = 0; i < count; ++i) {
    const auto &record = records[i];
    Require(IsValidRecord(record, i), "invalid committed record in strict refusion");
    const Eigen::Matrix4f *pose = &record.pose;
    if (overlay != nullptr) {
      const auto &patch = overlay->poses[i];
      Require(patch.poseValid && patch.node.commitOrdinal == record.commitOrdinal &&
                  patch.node.frameId == record.frameId &&
                  patch.trackingPose.isApprox(record.pose, 1.e-5f) &&
                  IsRigidPose(patch.globalPose),
              "refusion overlay pose does not match a committed record");
      pose = &patch.globalPose;
    }
    const auto update = map.integrate(MakeRefusionRequest(record, *pose));
    if (!update || !update.value.integrated) {
      throw std::runtime_error("strict TSDF refused ordinal " +
                               std::to_string(record.commitOrdinal) +
                               " frame " + std::to_string(record.frameId) + ": " +
                               update.error.reason);
    }
  }
  auto mesh = map.extractMesh();
  Require(mesh && static_cast<std::size_t>(mesh.value.integratedFrameCount) == count &&
              !mesh.value.vertices.empty() && !mesh.value.faces.empty(),
          "strict TSDF refusion did not produce a mesh from every observation");
  return std::move(mesh.value);
}

Json CheckFusionMeshPly(const std::filesystem::path &path,
                        const SurfaceMapMeshResult &replayed) {
  RequireLittleEndian();
  std::ifstream file(path, std::ios::binary);
  Require(static_cast<bool>(file), "cannot open frozen mesh PLY");
  const auto readLine = [&] {
    std::string line;
    Require(static_cast<bool>(std::getline(file, line)), "incomplete frozen PLY header");
    return line;
  };
  const auto expect = [&](const char *line) {
    Require(readLine() == line, "unexpected frozen PLY header");
  };
  const auto readCount = [&](const std::string &prefix) {
    const auto line = readLine();
    Require(line.compare(0, prefix.size(), prefix) == 0 &&
                line.size() > prefix.size() &&
                line.find_first_not_of("0123456789", prefix.size()) == std::string::npos,
            "invalid frozen PLY element count");
    return std::stoull(line.substr(prefix.size()));
  };
  expect("ply");
  expect("format binary_little_endian 1.0");
  expect("comment Exported mesh");
  const auto vertices = readCount("element vertex ");
  expect("property float x");
  expect("property float y");
  expect("property float z");
  std::string line = readLine();
  const bool hasNormals = line == "property float nx";
  if (hasNormals) {
    expect("property float ny");
    expect("property float nz");
    line = readLine();
  }
  const bool hasColors = line == "property uchar red";
  if (hasColors) {
    expect("property uchar green");
    expect("property uchar blue");
    line = readLine();
  }
  constexpr std::string_view facePrefix = "element face ";
  Require(line.compare(0, facePrefix.size(), facePrefix) == 0 &&
              line.size() > facePrefix.size() &&
              line.find_first_not_of("0123456789", facePrefix.size()) == std::string::npos,
          "invalid frozen PLY face count");
  const auto faces = std::stoull(line.substr(facePrefix.size()));
  expect("property list uchar int vertex_indices");
  expect("end_header");

  Json result = {{"passed", false}, {"frozenVertices", vertices}, {"frozenFaces", faces},
                 {"replayedVertices", replayed.vertices.size()},
                 {"replayedFaces", replayed.faces.size()},
                 {"integratedFrames", replayed.integratedFrameCount},
                 {"comparison", "same indexed vertices, normals, RGB8 and faces in fixed gauge"}};
  if (vertices != replayed.vertices.size() || faces != replayed.faces.size() ||
      hasNormals != (replayed.normals.size() == vertices) ||
      hasColors != (replayed.colors.size() == vertices)) {
    result["reason"] = "MeshCountOrAttributeMismatch";
    return result;
  }
  double maxVertexDifferenceMm = 0.0;
  double maxNormalDifference = 0.0;
  std::size_t differingVertices = 0;
  std::size_t differingNormals = 0;
  std::size_t differingColors = 0;
  std::size_t differingFaces = 0;
  for (std::size_t i = 0; i < vertices; ++i) {
    Eigen::Vector3f position;
    ReadExact(file, position.data(), 3 * sizeof(float));
    Require(position.allFinite() && replayed.vertices[i].allFinite(),
            "non-finite frozen or replayed mesh vertex");
    const double positionError =
        (position.cast<double>() - replayed.vertices[i].cast<double>()).norm();
    maxVertexDifferenceMm = std::max(maxVertexDifferenceMm, positionError);
    differingVertices += (positionError > 0.0);
    if (hasNormals) {
      Eigen::Vector3f normal;
      ReadExact(file, normal.data(), 3 * sizeof(float));
      Require(normal.allFinite() && replayed.normals[i].allFinite(),
              "non-finite frozen or replayed mesh normal");
      const double normalError = (normal.cast<double>() - replayed.normals[i].cast<double>()).norm();
      maxNormalDifference = std::max(maxNormalDifference, normalError);
      differingNormals += (normalError > 0.0);
    }
    if (hasColors) {
      std::array<uint8_t, 3> color{};
      ReadExact(file, color.data(), color.size());
      const auto &replayedColor = replayed.colors[i];
      Require(replayedColor.allFinite(), "non-finite replayed color");
      const auto quantize = [](float channel) {
        return static_cast<uint8_t>(std::clamp(channel, 0.f, 1.f) * 255);
      };
      const std::array<uint8_t, 3> expectedColor{
          quantize(replayedColor.x()), quantize(replayedColor.y()), quantize(replayedColor.z())};
      differingColors += (color != expectedColor);
    }
  }
  for (std::size_t i = 0; i < faces; ++i) {
    uint8_t count = 0;
    ReadExact(file, &count, sizeof(count));
    Require(count == 3, "non-triangle in frozen mesh");
    std::array<int32_t, 3> face{};
    ReadExact(file, face.data(), 3 * sizeof(int32_t));
    for (const auto index : face) {
      Require(index >= 0 && static_cast<std::size_t>(index) < vertices,
              "invalid triangle index in frozen mesh");
    }
    differingFaces += (face[0] != replayed.faces[i].x() || face[1] != replayed.faces[i].y() ||
                       face[2] != replayed.faces[i].z());
  }
  Require(file.peek() == std::istream::traits_type::eof(), "extra data in frozen mesh");
  const bool passed = !differingVertices && !differingNormals && !differingColors && !differingFaces;
  result.update({{"passed", passed}, {"reason", passed ? "Exact" : "IndexedMeshMismatch"},
                 {"maxVertexDifferenceMm", maxVertexDifferenceMm},
                 {"maxNormalDifference", maxNormalDifference},
                 {"differingVertices", differingVertices}, {"differingNormals", differingNormals},
                 {"differingColors", differingColors}, {"differingFaces", differingFaces}});
  return result;
}

} // namespace tracking_v3_go
