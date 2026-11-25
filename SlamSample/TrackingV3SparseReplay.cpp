#include "TrackingV3SparseReplay.h"

#include "TrackingV3/Commit/AcceptedFrameProjections.h"
#include "TrackingV3/Metrics/CollectingTrackingMetricsSink.h"
#include "TrackingV3/Optimization/SubmapRevisitVerifier.h"
#include "TrackingV3/Runtime/SourceDrivenTrackingRuntime.h"
#include "TrackingV3/Runtime/TrackingV3ComponentGraph.h"
#include "TrackingV3/Surface/SparseFrameInput.h"

#include <Eigen/LU>
#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <fstream>
#include <functional>
#include <iostream>
#include <iterator>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>
#include <unordered_set>
#include <utility>
#include <vector>

namespace tracking_v3_go {
std::string HashFrozenInput(const std::filesystem::path& path);
}

namespace tracking_v3_sparse {
namespace {

namespace fs = std::filesystem;
namespace v3 = aidite::slam::tracking_v3;
using nlohmann::json;

constexpr const char* kModule = "TrackingV3SparseReplay";

void Require(bool ok, const std::string& reason)
{
    if (!ok) {
        throw std::runtime_error(reason);
    }
}

std::string ReadText(const fs::path& path)
{
    std::ifstream stream(path, std::ios::binary);
    Require(stream.is_open(), "Unable to open " + path.u8string());
    return {std::istreambuf_iterator<char>(stream), {}};
}

struct FrameEntry {
    int sourceId = -1;
    uint64_t burstId = 0;
    fs::path dataPath;
};

struct ReplayManifest {
    std::string inputKind;
    std::string xyzDomain;
    std::string uvDomain;
    fs::path calibrationPath;
    std::vector<FrameEntry> frames;

    bool isRecordedXyz() const { return inputKind == "recorded_xyz_sequence"; }
};

fs::path InputPath(const fs::path& directory, const json& pathValue)
{
    const auto text = pathValue.get<std::string>();
    Require(!text.empty(), "Input path cannot be empty");
    return fs::canonical(directory / fs::u8path(text));
}

uint64_t ParseJsonId(const json& value, const char* name)
{
    if (value.is_number_unsigned()) {
        return value.get<uint64_t>();
    }
    if (value.is_number_integer() && value.get<int64_t>() >= 0) {
        return static_cast<uint64_t>(value.get<int64_t>());
    }
    throw std::runtime_error(std::string(name) + " must be a nonnegative integer");
}

ReplayManifest ReadManifest(const fs::path& path)
{
    const auto manifest = json::parse(ReadText(path));
    ReplayManifest out;
    Require(manifest.at("schemaVersion") == 1, "Expected schemaVersion=1");
    out.inputKind = manifest.at("inputKind").get<std::string>();
    Require(out.inputKind == "simulated_static" || out.inputKind == "captured_sequence" || out.isRecordedXyz(),
            "inputKind must be simulated_static, captured_sequence, or recorded_xyz_sequence");
    out.xyzDomain = manifest.at("xyzDomain").get<std::string>();
    out.uvDomain = manifest.at("uvDomain").get<std::string>();
    if (out.isRecordedXyz()) {
        Require(out.xyzDomain == "rectified_left_camera_mm" && out.uvDomain == "rectified_left_pixels",
                "Recorded XYZ requires rectified-left XYZ in mm and rectified left UV");
    } else {
        Require(out.xyzDomain == "original_left_camera_mm" && out.uvDomain == "original_left_distorted_pixels",
                "Point CSV requires original-left XYZ in mm and distorted left UV");
    }
    out.calibrationPath = InputPath(path.parent_path(), manifest.at("calibration"));
    const auto& frames = manifest.at("frames");
    Require(frames.is_array() && (out.inputKind == "simulated_static"
            ? frames.size() == 1 : frames.size() >= 2),
            "Use one frame per simulated_static replay and at least two for a sequence");

    int lastSourceId = -1;
    std::unordered_set<uint64_t> burstIds;
    std::set<fs::path> frameFiles;
    for (const auto& frame : frames) {
        const auto sourceId = ParseJsonId(frame.at("sourceId"), "sourceId");
        Require(sourceId <= static_cast<uint64_t>((std::numeric_limits<int>::max)()) &&
                static_cast<int>(sourceId) > lastSourceId,
                "sourceId values must fit int and increase in capture order");
        lastSourceId = static_cast<int>(sourceId);
        // The archive has a source folder ID but no separate exposure burst ID.
        const auto burstId = out.isRecordedXyz() ? sourceId : ParseJsonId(frame.at("burstId"), "burstId");
        Require(burstIds.insert(burstId).second, "Duplicate burstId in replay");
        auto dataPath = InputPath(path.parent_path(), frame.at(out.isRecordedXyz() ? "xyz" : "points"));
        if (out.isRecordedXyz()) {
            Require(dataPath.filename() == "0.exr" && dataPath.parent_path().filename() == std::to_string(sourceId),
                    "Recorded XYZ must name the source folder's 0.exr (not its 1.exr normals)");
        }
        Require(frameFiles.insert(dataPath).second, "Frame file reused for multiple source IDs");
        out.frames.push_back({lastSourceId, burstId, std::move(dataPath)});
    }
    return out;
}

struct Calibration {
    cv::Mat leftK, leftDistortion, rightK, rightDistortion, rightRotationVector, rightT;
    cv::Matx34d rectifiedLeftP = cv::Matx34d::zeros();
    cv::Size imageSize;
};

cv::Mat CalibrationMatrix(const cv::FileStorage& storage, const char* key, int rows, int cols)
{
    cv::Mat matrix;
    storage[key] >> matrix;
    Require(matrix.rows == rows && matrix.cols == cols && matrix.channels() == 1,
            std::string("Invalid calibration matrix ") + key);
    matrix.convertTo(matrix, CV_64F);
    Require(cv::checkRange(matrix), std::string("Nonfinite calibration matrix ") + key);
    return matrix;
}

Calibration ReadCalibration(const ReplayManifest& manifest)
{
    cv::FileStorage storage(ReadText(manifest.calibrationPath), cv::FileStorage::READ | cv::FileStorage::MEMORY);
    Require(storage.isOpened(), "Unable to read calibration YAML");
    const auto* sizeKey = manifest.isRecordedXyz() ? "rectified_image_size" : "image_size";
    const auto size = storage[sizeKey];
    Require(size.isSeq() && size.size() == 2 && size[0].isInt() && size[1].isInt(),
            std::string("Expected calibration ") + sizeKey + ": [width, height]");
    Calibration result;
    result.imageSize = cv::Size(static_cast<int>(size[0]), static_cast<int>(size[1]));
    Require(result.imageSize.width > 0 && result.imageSize.height > 0,
            "Calibration image width and height must be positive");
    if (manifest.isRecordedXyz()) {
        const auto projection = CalibrationMatrix(storage, "P_L", 3, 4);
        Require(projection.at<double>(0, 0) > 0.0 && projection.at<double>(1, 1) > 0.0 &&
                projection.at<double>(2, 2) == 1.0 && projection.at<double>(2, 0) == 0.0 &&
                projection.at<double>(2, 1) == 0.0 && projection.at<double>(2, 3) == 0.0,
                "Invalid left rectified pinhole projection in calibration");
        for (int row = 0; row < projection.rows; ++row) {
            for (int col = 0; col < projection.cols; ++col) {
                result.rectifiedLeftP(row, col) = projection.at<double>(row, col);
            }
        }
        return result;
    }
    // SDK point-table UV carry original camera distortion.
    result.leftK = CalibrationMatrix(storage, "KK_L", 3, 3);
    result.leftDistortion = CalibrationMatrix(storage, "Dist_L", 5, 1);
    result.rightK = CalibrationMatrix(storage, "KK_R", 3, 3);
    result.rightDistortion = CalibrationMatrix(storage, "Dist_R", 5, 1);
    cv::Rodrigues(CalibrationMatrix(storage, "R", 3, 3), result.rightRotationVector);
    result.rightT = CalibrationMatrix(storage, "T", 3, 1);
    Require(result.leftK.at<double>(0, 0) > 0.0 && result.leftK.at<double>(1, 1) > 0.0 &&
            result.rightK.at<double>(0, 0) > 0.0 && result.rightK.at<double>(1, 1) > 0.0 &&
            cv::norm(result.rightT) > 0.0, "Invalid focal length or stereo baseline in calibration");
    return result;
}

// GroupCodedReplay emits a numeric, unquoted CSV with a single header row.
void SplitCsv(std::string_view line, std::vector<std::string_view>& fields)
{
    if (!line.empty() && line.back() == '\r') {
        line.remove_suffix(1);
    }
    fields.clear();
    for (;;) {
        const auto comma = line.find(',');
        fields.push_back(line.substr(0, comma));
        if (comma == std::string_view::npos) {
            return;
        }
        line.remove_prefix(comma + 1);
    }
}

template <typename Number>
Number ParseNumber(std::string_view field)
{
    Number value{};
    const auto end = field.data() + field.size();
    const auto result = std::from_chars(field.data(), end, value);
    if (result.ec != std::errc{} || result.ptr != end) {
        throw std::runtime_error("Invalid numeric CSV value: " + std::string(field));
    }
    return value;
}

uint8_t ParseColor(std::string_view field)
{
    const auto value = ParseNumber<unsigned>(field);
    Require(value <= 255, "RGB channels must be integers in [0, 255]");
    return static_cast<uint8_t>(value);
}

struct Cloud {
    std::vector<v3::SparsePoint> points;
    std::vector<cv::Point2d> rightPixels;
    bool hasColors = false;
};

Cloud ReadPointCsv(const fs::path& path)
{
    std::ifstream stream(path);
    Require(stream.is_open(), "Unable to open " + path.u8string());
    std::string line;
    Require(static_cast<bool>(std::getline(stream, line)), "No header in " + path.u8string());
    std::vector<std::string_view> fields;
    if (line.compare(0, 3, "\xef\xbb\xbf") == 0) {
        line.erase(0, 3);
    }
    SplitCsv(line, fields);
    const auto width = fields.size();
    std::map<std::string, std::size_t> columns;
    for (std::size_t i = 0; i < width; ++i) {
        Require(!fields[i].empty() && columns.emplace(fields[i], i).second,
                "Empty or repeated CSV column in " + path.u8string());
    }
    const auto column = [&](const char* name) {
        const auto it = columns.find(name);
        Require(it != columns.end(), "Missing CSV column " + std::string(name) + " in " + path.u8string());
        return it->second;
    };
    const auto x = column("x"), y = column("y"), z = column("z");
    const auto u = column("u"), v = column("v"), event = column("event_id");
    const auto colorColumns = columns.count("r") + columns.count("g") + columns.count("b");
    const auto rightColumns = columns.count("right_u") + columns.count("right_v");
    Require(colorColumns == 0 || colorColumns == 3, "Color requires all r,g,b columns");
    Require(rightColumns == 0 || rightColumns == 2, "Stereo audit requires both right_u,right_v columns");
    const auto r = colorColumns ? column("r") : 0;
    const auto g = colorColumns ? column("g") : 0;
    const auto b = colorColumns ? column("b") : 0;
    const auto rightU = rightColumns ? column("right_u") : 0;
    const auto rightV = rightColumns ? column("right_v") : 0;

    Cloud cloud;
    cloud.hasColors = colorColumns != 0;
    std::size_t lineNumber = 1;
    while (std::getline(stream, line)) {
        ++lineNumber;
        try {
            SplitCsv(line, fields);
            Require(fields.size() == width, "Unexpected number of CSV fields");
            v3::SparsePoint point{ParseNumber<float>(fields[x]), ParseNumber<float>(fields[y]),
                                  ParseNumber<float>(fields[z]), ParseNumber<float>(fields[u]),
                                  ParseNumber<float>(fields[v]), ParseNumber<uint32_t>(fields[event])};
            if (cloud.hasColors) {
                point.r = ParseColor(fields[r]);
                point.g = ParseColor(fields[g]);
                point.b = ParseColor(fields[b]);
            }
            cloud.points.push_back(point);
            if (rightColumns) {
                cloud.rightPixels.emplace_back(ParseNumber<double>(fields[rightU]),
                                               ParseNumber<double>(fields[rightV]));
            }
        } catch (const std::exception& e) {
            throw std::runtime_error(path.u8string() + ":" + std::to_string(lineNumber) + ": " + e.what());
        }
    }
    Require(!stream.bad(), "CSV read failed: " + path.u8string());
    return cloud;
}

Cloud ReadRecordedXyz(const fs::path& path, cv::Size imageSize)
{
    const auto xyz = cv::imread(path.string(), cv::IMREAD_UNCHANGED);
    Require(!xyz.empty() && xyz.type() == CV_32FC3 && xyz.size() == imageSize,
            "Recorded XYZ must be a three-channel float EXR matching rectified_image_size: " + path.u8string());
    Cloud cloud;
    cloud.points.reserve(xyz.total());
    for (int v = 0; v < xyz.rows; ++v) {
        const auto* row = xyz.ptr<cv::Vec3f>(v);
        for (int u = 0; u < xyz.cols; ++u) {
            const auto& p = row[u];
            // Keep invalid pixels until packing, so the retained input index is v * width + u.
            // Event zero means the archive does not record the projection event.
            cloud.points.push_back({p[0], p[1], p[2], static_cast<float>(u), static_cast<float>(v), 0});
        }
    }
    return cloud;
}

json ErrorSummary(std::vector<double> errors)
{
    if (errors.empty()) {
        return {{"compared", 0}, {"p50", nullptr}, {"p95", nullptr}, {"max", nullptr}};
    }
    std::sort(errors.begin(), errors.end());
    const auto rank = [&](double p) -> double {
        return errors[static_cast<std::size_t>(std::ceil(p * errors.size())) - 1];
    };
    return {{"compared", errors.size()}, {"p50", rank(0.50)}, {"p95", rank(0.95)}, {"max", errors.back()}};
}

json ErrorSummary(const std::vector<cv::Point2d>& predicted, const std::vector<cv::Point2d>& observed)
{
    std::vector<double> errors;
    for (std::size_t i = 0; i < predicted.size(); ++i) {
        const auto delta = predicted[i] - observed[i];
        const double error = std::hypot(delta.x, delta.y);
        if (std::isfinite(error)) {
            errors.push_back(error);
        }
    }
    return ErrorSummary(std::move(errors));
}

bool ValidGeometry(const v3::SparsePoint& point)
{
    return std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z) &&
           point.z > 0 && std::isfinite(point.u) && std::isfinite(point.v);
}

json AuditRecordedXyz(const Cloud& cloud, const Calibration& calibration)
{
    std::vector<double> errors;
    errors.reserve(cloud.points.size());
    for (const auto& point : cloud.points) {
        if (!ValidGeometry(point)) {
            continue;
        }
        const auto q = calibration.rectifiedLeftP * cv::Vec4d(point.x, point.y, point.z, 1.0);
        const double error = std::hypot(q[0] / q[2] - point.u, q[1] / q[2] - point.v);
        if (std::isfinite(error)) {
            errors.push_back(error);
        }
    }
    return {{"rectifiedLeftReprojectionPx", ErrorSummary(std::move(errors))}};
}

json AuditPointCsv(const Cloud& cloud, const Calibration& calibration)
{
    std::vector<cv::Point3d> xyz;
    std::vector<cv::Point2d> left, right;
    std::set<uint32_t> eventIds;
    std::size_t outside = 0;
    for (std::size_t i = 0; i < cloud.points.size(); ++i) {
        const auto& point = cloud.points[i];
        if (!ValidGeometry(point)) {
            continue;
        }
        xyz.emplace_back(point.x, point.y, point.z);
        left.emplace_back(point.u, point.v);
        if (!cloud.rightPixels.empty()) {
            right.push_back(cloud.rightPixels[i]);
        }
        eventIds.insert(point.eventId);
        if (point.u < 0 || point.u >= calibration.imageSize.width ||
            point.v < 0 || point.v >= calibration.imageSize.height) {
            ++outside;
        }
    }
    std::vector<cv::Point2d> projectedLeft, projectedRight;
    if (!xyz.empty()) {
        cv::projectPoints(xyz, cv::Vec3d{}, cv::Vec3d{}, calibration.leftK,
                          calibration.leftDistortion, projectedLeft);
        if (!right.empty()) {
            cv::projectPoints(xyz, calibration.rightRotationVector, calibration.rightT,
                              calibration.rightK, calibration.rightDistortion, projectedRight);
        }
    }
    return {{"originalLeftReprojectionPx", ErrorSummary(projectedLeft, left)},
            {"rightReprojectionPxAtCalibrationScale", ErrorSummary(projectedRight, right)},
            {"outsideOriginalLeftImage", outside}, {"eventIds", eventIds}};
}

json PackedFingerprint(const v3::SurfaceFrame& frame)
{
    const auto view = frame.view(v3::FrameResidency::HostOnly);
    uint64_t hash = 14695981039346656037ULL;
    for (const auto key : {v3::SurfaceAttributeKey::Positions, v3::SurfaceAttributeKey::Uv,
                           v3::SurfaceAttributeKey::EventIds, v3::SurfaceAttributeKey::InputIndices}) {
        const auto tensor = view.tensor(key);
        if (!tensor || !tensor.value->data()) {
            return nullptr;
        }
        const auto* data = static_cast<const unsigned char*>(tensor.value->data());
        for (std::size_t i = 0; i < tensor.value->byteSize(); ++i) {
            hash ^= data[i];
            hash *= 1099511628211ULL;
        }
    }
    // A JSON string preserves all 64 bits when opened in JavaScript.
    return std::to_string(hash);
}

class PackedReplaySource final : public v3::SurfaceFrameSource {
public:
    PackedReplaySource(const ReplayManifest& manifest, const Calibration& calibration,
                       std::function<void(const v3::SurfaceFrame&)> inspect = {})
        : manifest_(manifest), calibration_(calibration),
          calibrationReference_(manifest.calibrationPath.u8string()), inspect_(std::move(inspect))
    {
        for (const auto& entry : manifest_.frames) {
            reportFrames_.push_back({{"sourceId", entry.sourceId}, {"burstId", entry.burstId},
                {manifest_.isRecordedXyz() ? "xyz" : "points", entry.dataPath.u8string()},
                {"inputStatus", "not_reached"}, {"submitted", false}});
        }
    }

    v3::TrackingResult<v3::SurfaceFrameSourceOutput> nextFrame() override
    {
        using Result = v3::TrackingResult<v3::SurfaceFrameSourceOutput>;
        while (cursor_ < manifest_.frames.size()) {
            const auto& entry = manifest_.frames[cursor_];
            auto& description = reportFrames_.at(cursor_++);
            try {
                const bool recordedXyz = manifest_.isRecordedXyz();
                const auto cloud = recordedXyz ? ReadRecordedXyz(entry.dataPath, calibration_.imageSize)
                                               : ReadPointCsv(entry.dataPath);
                const v3::SparseFrameInput input{cloud.points.data(), cloud.points.size(),
                                               entry.sourceId, entry.burstId,
                                               calibrationReference_, cloud.hasColors};
                auto built = v3::buildSparseSurfaceFrame(input);
                const auto& stats = built.value.stats;
                description.update(recordedXyz ? AuditRecordedXyz(cloud, calibration_)
                                               : AuditPointCsv(cloud, calibration_));
                description.update({{"inputStatus", "read"}, {"inputPoints", cloud.points.size()},
                    {"invalidPoints", stats.invalidPoints}, {"duplicatePoints", stats.duplicatePoints},
                    {"retainedPoints", stats.retainedPoints}, {"hasColors", cloud.hasColors},
                    {"ingressStatus", v3::toString(built.code)}});
                if (!built) {
                    description["ingressReason"] = built.error.reason;
                } else {
                    const bool hasNormals = built.value.frame.storage().hasTensor(v3::SurfaceAttributeKey::Normals);
                    description["inputHasNormals"] = hasNormals;
                    Require(!hasNormals, "Packed replay unexpectedly provided a normal tensor to tracking");
                    const auto fingerprint = PackedFingerprint(built.value.frame);
                    Require(!fingerprint.is_null(), "Cannot fingerprint packed tracking input");
                    description["packedGeometryFnv1a64"] = fingerprint;
                    if (inspect_) {
                        inspect_(built.value.frame);
                    }
                    description["submitted"] = true;
                    return Result::success({std::move(built.value.frame), entry.sourceId});
                }
            } catch (const std::exception& e) {
                description["inputStatus"] = "failed";
                description["inputReason"] = e.what();
                auto failure = Result::failure(v3::TrackingStatusCode::InvalidInput, kModule,
                                               "sourceId=" + std::to_string(entry.sourceId) + ": " + e.what());
                failure.value.frameId = entry.sourceId;
                return failure;
            }
        }
        return Result::success({});
    }

    json& reportFrames() noexcept { return reportFrames_; }

private:
    const ReplayManifest& manifest_;
    const Calibration& calibration_;
    std::string calibrationReference_;
    std::function<void(const v3::SurfaceFrame&)> inspect_;
    std::size_t cursor_ = 0;
    json reportFrames_ = json::array();
};

json EncodePose(const Eigen::Matrix4f& pose)
{
    json rows = json::array();
    for (Eigen::Index i = 0; i < pose.rows(); ++i) {
        rows.push_back({pose(i, 0), pose(i, 1), pose(i, 2), pose(i, 3)});
    }
    return rows;
}

std::set<int> ParseTraceSources(std::string_view ids, const ReplayManifest& manifest)
{
    std::set<int> requested;
    if (ids.empty()) {
        return requested;
    }
    std::set<int> manifestIds;
    for (const auto& frame : manifest.frames) {
        manifestIds.insert(frame.sourceId);
    }
    for (;;) {
        const auto comma = ids.find(',');
        const auto token = ids.substr(0, comma);
        int id = -1;
        const auto end = token.data() + token.size();
        const auto parsed = std::from_chars(token.data(), end, id);
        Require(parsed.ec == std::errc{} && parsed.ptr == end && manifestIds.count(id) == 1,
                "--trace expects comma-separated source IDs present in the manifest: " + std::string(token));
        Require(requested.insert(id).second, "Duplicate --trace source ID: " + std::to_string(id));
        if (comma == std::string_view::npos) {
            return requested;
        }
        ids.remove_prefix(comma + 1);
    }
}

json EncodeStep(const Eigen::Matrix4f* anchor, const Eigen::Matrix4f& pose, bool valid)
{
    if (!anchor || !valid || !pose.allFinite()) {
        return nullptr;
    }
    const auto relativeRotation = anchor->topLeftCorner<3, 3>().transpose() * pose.topLeftCorner<3, 3>();
    const double cosine = std::clamp((relativeRotation.trace() - 1.0) * 0.5, -1.0, 1.0);
    return {{"mm", (anchor->topRightCorner<3, 1>() - pose.topRightCorner<3, 1>()).norm()},
            {"rad", std::acos(cosine)}};
}

const char* PreferenceReasonName(v3::CandidatePreferenceReason reason) noexcept
{
    using Reason = v3::CandidatePreferenceReason;
    switch (reason) {
    case Reason::Validation: return "validation";
    case Reason::NonFiniteFit: return "non_finite_fit";
    case Reason::FitDominance: return "fit_dominance";
    case Reason::ParticleRaycastFit: return "particle_raycast_fit";
    case Reason::Continuity: return "continuity";
    case Reason::RaycastFitTie: return "raycast_fit_tie";
    case Reason::FitTie: return "fit_tie";
    }
    return "unknown";
}

json EncodeComparedAttempt(const v3::TrackingPoseAttempt& attempt,
                           const v3::TrackingAcceptedState& accepted)
{
    const auto& alignment = attempt.alignmentResult.value;
    const auto& validation = attempt.validationResult.value;
    const bool alignmentPoseValid = alignment.poseValid && alignment.pose.allFinite();
    const bool poseValid = validation.poseValid && validation.pose.allFinite();
    const auto* anchor = accepted.poseValid ? &accepted.pose : nullptr;
    return {{"kind", attempt.attemptKind},
            {"priorSource", static_cast<int>(attempt.initializerResult.value.selectedPriorSource)},
            {"referenceSource", static_cast<int>(attempt.referenceResult.value.source)},
            {"alignmentCandidateSource", static_cast<int>(alignment.candidateSource)},
            {"alignmentStatus", v3::toString(alignment.status)},
            {"alignmentWorldFromFrame", alignmentPoseValid ? EncodePose(alignment.pose) : json(nullptr)},
            {"residualMm", alignment.residual}, {"overlap", alignment.overlap},
            {"correspondenceCount", alignment.correspondenceCount},
            {"validationStatus", v3::toString(attempt.validationResult.code)},
            {"validationFrameId", validation.frameId},
            {"validationType", static_cast<int>(validation.type)},
            {"validationReason", static_cast<int>(validation.reason)},
            {"validationPoseValid", validation.poseValid},
            {"validatedWorldFromFrame", poseValid ? EncodePose(validation.pose) : json(nullptr)},
            {"validatedStepFromAnchor", EncodeStep(anchor, validation.pose, poseValid)}};
}

json EncodeSourceTrace(
    const std::set<int>& requested,
    const std::map<int, const v3::TrackingFrameSummary*>& decisions,
    const std::map<int, const v3::AcceptedFrameRecord*>& committed,
    const std::vector<v3::PriorPoseFineAlignerFrameDiagnostic>& alignments,
    const std::map<int, json>& priorComparisons)
{
    std::map<int, std::vector<const v3::PriorPoseFineAlignerFrameDiagnostic*>> attempts;
    for (const auto& d : alignments) {
        if (requested.count(d.frameId)) {
            attempts[d.frameId].push_back(&d);
        }
    }
    json trace = json::array();
    for (const auto id : requested) {
        const auto decision = decisions.find(id);
        const Eigen::Matrix4f* anchorPose = nullptr;
        json summary = nullptr;
        if (decision != decisions.end()) {
            const auto& d = *decision->second;
            const auto anchor = committed.find(d.lastAcceptedFrameId);
            if (d.lastAcceptedPoseValid && anchor != committed.end() && anchor->second->pose.allFinite()) {
                anchorPose = &anchor->second->pose;
            }
            const bool selectedStepValid = d.selectedAlignmentCandidatePoseValid && anchorPose;
            summary = {{"status", v3::toString(d.status)}, {"lastAcceptedSourceId", d.lastAcceptedFrameId},
                {"worldFromLastAccepted", anchorPose ? EncodePose(*anchorPose) : json(nullptr)},
                {"primaryType", static_cast<int>(d.primaryAttemptDecisionType)},
                {"primaryReason", static_cast<int>(d.primaryAttemptDecisionReason)},
                {"preRelocType", static_cast<int>(d.preRelocDecisionType)},
                {"preRelocReason", static_cast<int>(d.preRelocDecisionReason)},
                {"finalReason", static_cast<int>(d.decisionReason)}, {"finalAttemptKind", d.finalAttemptKind},
                {"priorSource", static_cast<int>(d.priorSource)}, {"referenceSource", static_cast<int>(d.referenceSource)},
                {"selectedCandidateSource", d.selectedAlignmentCandidateSource},
                {"selectedCandidateStatus", v3::toString(d.selectedAlignmentCandidateStatus)},
                {"selectedCandidateUpdateFromInitial",
                    d.selectedAlignmentCandidatePoseValid ? json{{"mm", d.selectedAlignmentCandidateUpdateMm},
                                                                 {"rad", d.selectedAlignmentCandidateUpdateRad}} : json(nullptr)},
                // The competing step can survive a fine-aligner fallback to the initial matrix.
                {"selectedCandidateStepFromLastAccepted",
                    selectedStepValid ? json{{"mm", d.selectedAlignmentCandidateStepFromLastAcceptedMm},
                                             {"rad", d.selectedAlignmentCandidateStepFromLastAcceptedRad}} : json(nullptr)},
                {"statePromotionDeferred", d.statePromotionDeferred},
                {"acceptedRecordCommitted", d.acceptedRecordCommitted},
                {"relocAttempted", d.relocAttempted}, {"relocAccepted", d.relocAccepted},
                {"relocFailureStage", static_cast<int>(d.relocFailureStage)},
                {"relocCandidateCount", d.relocCandidateCount}, {"relocMapMeshVertexCount", d.relocMapMeshVertexCount}};
        }
        // The aligner's own output can retain the initial pose. The frame
        // summary above identifies the candidate the pipeline actually selected.
        json fineAttempts = json::array();
        for (const auto* attempt : attempts[id]) {
            const auto& d = *attempt;
            fineAttempts.push_back({{"kind", d.attemptKind}, {"parentKind", d.parentAttemptKind},
                {"alternatePrior", d.alternatePriorHypothesis}, {"status", v3::toString(d.status)},
                {"priorSource", static_cast<int>(d.priorSource)}, {"referenceSource", static_cast<int>(d.referenceSource)},
                {"referenceValidCount", d.referenceValidCount}, {"referencePointCount", d.referencePointCount},
                {"correspondenceCount", d.correspondenceCount}, {"residualMm", d.residual},
                {"overlap", d.overlap}, {"iterations", d.iterationCount},
                {"initialWorldFromFrame", d.initialPoseValid ? EncodePose(d.initialPose) : json(nullptr)},
                {"refinedWorldFromFrame", d.refinedPoseValid ? EncodePose(d.refinedPose) : json(nullptr)},
                {"initialStepFromLastAccepted", EncodeStep(anchorPose, d.initialPose, d.initialPoseValid)},
                {"refinedStepFromLastAccepted", EncodeStep(anchorPose, d.refinedPose, d.refinedPoseValid)}});
        }
        const auto comparisons = priorComparisons.find(id);
        trace.push_back({{"sourceId", id}, {"decision", std::move(summary)}, {"fineAttempts", std::move(fineAttempts)},
            {"alternatePriorComparisons", comparisons == priorComparisons.end() ? json::array() : comparisons->second}});
    }
    return trace;
}

struct CommittedStepContinuation {
    int sourceId;
    std::string sourceGeometryFingerprint;
};

struct OneShotPrior {
    int anchorId = -1;
    int sourceId = -1;
    uint64_t anchorOrdinal = 0;
    std::string anchorPoseFingerprint;
    std::string anchorGeometryFingerprint;
    std::string sourceGeometryFingerprint;
    std::string sha256;
    Eigen::Matrix4f anchorFromSource = Eigen::Matrix4f::Identity();
    std::optional<CommittedStepContinuation> continuation;
};

OneShotPrior ReadOneShotPrior(const json& spec,
                             const fs::path& seedPath,
                             const fs::path& manifestPath,
                             const fs::path& configPath,
                             const ReplayManifest& manifest)
{
    using tracking_v3_go::HashFrozenInput;
    Require(manifest.isRecordedXyz(), "One-shot prior requires a recorded XYZ sequence");
    Require(spec.at("schemaVersion") == 1 && spec.at("kind") == "xyz_one_shot_prior" &&
            spec.at("manifestSha256") == HashFrozenInput(manifestPath) &&
            spec.at("configSha256") == HashFrozenInput(configPath) &&
            spec.at("calibrationSha256") == HashFrozenInput(manifest.calibrationPath),
            "One-shot prior does not match replay or calibration identity");
    const auto source = ParseJsonId(spec.at("sourceId"), "sourceId");
    const auto anchor = ParseJsonId(spec.at("anchorId"), "anchorId");
    Require(source <= static_cast<uint64_t>((std::numeric_limits<int>::max)()) &&
            source > anchor && source - anchor <= 2, "One-shot prior must be a local one- or two-frame step");
    std::set<uint64_t> verifiedSources;
    const auto& files = spec.at("xyzInputs");
    Require(files.is_array() && files.size() >= 2 && files.size() <= 4, "One-shot prior expects two to four XYZ inputs");
    for (const auto& file : files) {
        const auto id = ParseJsonId(file.at("sourceId"), "sourceId");
        const auto found = std::find_if(manifest.frames.begin(), manifest.frames.end(), [id](const auto& entry) {
            return static_cast<uint64_t>(entry.sourceId) == id;
        });
        Require(found != manifest.frames.end() && (id == source || (id <= anchor && anchor - id <= 2)) &&
                verifiedSources.insert(id).second && file.at("sha256") == HashFrozenInput(found->dataPath),
                "One-shot prior has an unexpected, noncausal or changed XYZ source");
    }
    Require(verifiedSources.count(anchor) == 1 && verifiedSources.count(source) == 1,
            "One-shot prior must bind both source and anchor XYZ");
    OneShotPrior out;
    out.anchorId = static_cast<int>(anchor);
    out.sourceId = static_cast<int>(source);
    out.anchorOrdinal = ParseJsonId(spec.at("anchorOrdinal"), "anchorOrdinal");
    out.anchorPoseFingerprint = spec.at("anchorPoseFingerprint").get<std::string>();
    out.anchorGeometryFingerprint = spec.at("anchorGeometryFingerprint").get<std::string>();
    out.sourceGeometryFingerprint = spec.at("sourceGeometryFingerprint").get<std::string>();
    out.sha256 = HashFrozenInput(seedPath);
    const auto& pose = spec.at("anchorFromSource");
    Require(pose.is_array() && pose.size() == 4, "One-shot prior must be a 4x4 rigid transform");
    for (int row = 0; row < 4; ++row) {
        Require(pose.at(row).is_array() && pose.at(row).size() == 4, "One-shot prior must be a 4x4 rigid transform");
        for (int col = 0; col < 4; ++col) {
            out.anchorFromSource(row, col) = pose.at(row).at(col).get<float>();
        }
    }
    const auto rotation = out.anchorFromSource.block<3, 3>(0, 0);
    Require(out.anchorOrdinal > 0 && out.anchorFromSource.allFinite() &&
            out.anchorFromSource.row(3) == Eigen::RowVector4f(0, 0, 0, 1) &&
            (rotation.transpose() * rotation).isApprox(Eigen::Matrix3f::Identity(), 1e-5f) &&
            std::abs(rotation.determinant() - 1.0f) < 1e-5f,
            "One-shot prior must be finite and rigid with a committed anchor ordinal");
    if (spec.contains("continueWithCommittedStep")) {
        const auto& continuation = spec.at("continueWithCommittedStep");
        const auto id = ParseJsonId(continuation.at("sourceId"), "continuation sourceId");
        Require(source - anchor == 1 && id == source + 1 &&
                id <= static_cast<uint64_t>((std::numeric_limits<int>::max)()) &&
                out.anchorOrdinal < (std::numeric_limits<uint64_t>::max)(),
                "Committed step continuation requires two consecutive source steps");
        const auto frame = std::find_if(manifest.frames.begin(), manifest.frames.end(), [id](const FrameEntry& entry) {
            return static_cast<uint64_t>(entry.sourceId) == id;
        });
        Require(frame != manifest.frames.end() && continuation.at("xyzSha256") == HashFrozenInput(frame->dataPath),
                "Committed step continuation XYZ source changed or is not in the replay");
        out.continuation = CommittedStepContinuation{static_cast<int>(id),
            continuation.at("sourceGeometryFingerprint").get<std::string>()};
    }
    return out;
}

class OneShotMotionPrior final : public v3::MotionPriorEstimator {
public:
    OneShotMotionPrior(OneShotPrior spec, v3::MotionPriorEstimator& next, const v3::AcceptedFrameStore& store)
        : spec_(std::move(spec)), next_(next), store_(store) {}

    v3::TrackingResult<v3::MotionPriorCandidateSet> estimate(const v3::MotionPriorRequest& request) override
    {
        auto result = next_.estimate(request);
        if (spec_.continuation && request.frameId == spec_.continuation->sourceId &&
            !continued_ && !request.forceParticleFallback) {
            continued_ = true;
            continueFromCommits(request, result);
            return result;
        }
        if (request.frameId != spec_.sourceId || tried_ || request.forceParticleFallback) {
            return result;
        }
        tried_ = true;
        const auto anchor = store_.lastCommitted();
        if (!result || request.frame == nullptr || request.frame->frameId() != spec_.sourceId ||
            request.frame->storage().hasTensor(v3::SurfaceAttributeKey::Normals) ||
            PackedFingerprint(*request.frame) != spec_.sourceGeometryFingerprint ||
            !anchor || !anchor.value || anchor.value->state != v3::AcceptedFrameRecordState::Committed ||
            anchor.value->frameId != spec_.anchorId || anchor.value->commitOrdinal != spec_.anchorOrdinal ||
            std::to_string(anchor.value->poseFingerprint) != spec_.anchorPoseFingerprint ||
            PackedFingerprint(anchor.value->frame) != spec_.anchorGeometryFingerprint ||
            anchor.value->frame.storage().hasTensor(v3::SurfaceAttributeKey::Normals)) {
            seed_.status = "anchor_or_input_mismatch";
            return result;
        }
        offer(seed_, result.value, anchor.value->pose * spec_.anchorFromSource);
        return result;
    }

    v3::TrackingStatusCode notifyFrameAccepted(const v3::SurfaceFrame& frame, const Eigen::Matrix4f& pose) override
    {
        return next_.notifyFrameAccepted(frame, pose);
    }

    const OneShotPrior& spec() const noexcept { return spec_; }
    bool offered() const noexcept { return seed_.status == "offered"; }

    json report(const std::vector<v3::PriorPoseFineAlignerFrameDiagnostic>& diagnostics) const
    {
        auto out = reportTrial(spec_.sourceId, seed_, diagnostics);
        out["anchorId"] = spec_.anchorId;
        out["anchorOrdinal"] = spec_.anchorOrdinal;
        out["seedSha256"] = spec_.sha256;
        if (spec_.continuation) {
            out["continuation"] = reportTrial(spec_.continuation->sourceId, continuation_, diagnostics);
        }
        return out;
    }

private:
    struct PriorTrial {
        std::string_view status = "not_requested_by_pipeline";
        std::size_t removed = 0;
        Eigen::Matrix4f worldPose = Eigen::Matrix4f::Identity();
    };

    void continueFromCommits(const v3::MotionPriorRequest& request,
                             v3::TrackingResult<v3::MotionPriorCandidateSet>& result)
    {
        const auto last = store_.lastCommitted();
        const auto previous = store_.record(spec_.anchorOrdinal);
        if (!offered() || !result || request.frame == nullptr || request.frame->frameId() != request.frameId ||
            request.frame->storage().hasTensor(v3::SurfaceAttributeKey::Normals) ||
            PackedFingerprint(*request.frame) != spec_.continuation->sourceGeometryFingerprint ||
            !previous || !previous.value || previous.value->state != v3::AcceptedFrameRecordState::Committed ||
            previous.value->frameId != spec_.anchorId ||
            std::to_string(previous.value->poseFingerprint) != spec_.anchorPoseFingerprint ||
            !last || !last.value || last.value->state != v3::AcceptedFrameRecordState::Committed ||
            last.value->frameId != spec_.sourceId || last.value->commitOrdinal != spec_.anchorOrdinal + 1 ||
            last.value->frame.storage().hasTensor(v3::SurfaceAttributeKey::Normals) ||
            PackedFingerprint(last.value->frame) != spec_.sourceGeometryFingerprint) {
            continuation_.status = "anchor_or_input_mismatch";
            return;
        }
        const Eigen::Matrix4f step = previous.value->pose.inverse() * last.value->pose;
        Eigen::Matrix4f predicted = last.value->pose * step;
        // The inverse of an affine matrix can round its homogeneous scale.
        predicted.row(3) = Eigen::RowVector4f(0.0f, 0.0f, 0.0f, 1.0f);
        offer(continuation_, result.value, predicted);
    }

    static void offer(PriorTrial& trial, v3::MotionPriorCandidateSet& priors, const Eigen::Matrix4f& worldPose)
    {
        if (!worldPose.allFinite()) {
            trial.status = "invalid_prediction";
            return;
        }
        const auto before = priors.size();
        priors.erase(std::remove_if(priors.begin(), priors.end(), [](const auto& prior) {
            return prior.source == v3::MotionPriorSource::SurfaceCorrespondence;
        }), priors.end());
        trial.removed = before - priors.size();
        trial.worldPose = worldPose;
        v3::MotionPriorCandidate candidate;
        candidate.source = v3::MotionPriorSource::SurfaceCorrespondence;
        candidate.pose = worldPose;
        candidate.poseValid = true;
        // This ranks the experiment's seed. No alignment count, overlap or
        // fit confidence is supplied; real observations must establish them.
        candidate.confidence = 1.0;
        for (const auto& prior : priors) {
            if (prior.usable()) {
                candidate.confidence = (std::max)(candidate.confidence, prior.confidence + 0.001);
            }
        }
        priors.push_back(candidate);
        trial.status = "offered";
    }

    static json reportTrial(int sourceId, const PriorTrial& trial,
                            const std::vector<v3::PriorPoseFineAlignerFrameDiagnostic>& diagnostics)
    {
        json trials = json::array();
        for (const auto& d : diagnostics) {
            if (d.frameId != sourceId) {
                continue;
            }
            const bool used = trial.status == "offered" && d.initialPoseValid && !d.initialFromCoarseAlignment &&
                d.priorSource == v3::MotionPriorSource::SurfaceCorrespondence &&
                (d.initialPose - trial.worldPose).cwiseAbs().maxCoeff() <= 1e-5f;
            trials.push_back({{"usedSeedAsInitialPose", used}, {"attemptKind", d.attemptKind},
                {"parentAttemptKind", d.parentAttemptKind}, {"priorSource", static_cast<int>(d.priorSource)},
                {"status", v3::toString(d.status)}, {"iterations", d.iterationCount}, {"overlap", d.overlap},
                {"correspondenceCount", d.correspondenceCount}, {"residualMm", d.residual},
                {"initialPose", d.initialPoseValid ? EncodePose(d.initialPose) : json(nullptr)},
                {"refinedPose", d.refinedPoseValid ? EncodePose(d.refinedPose) : json(nullptr)}});
        }
        return {{"sourceId", sourceId}, {"status", trial.status}, {"sameSourceCandidatesReplaced", trial.removed},
            {"worldPose", trial.status == "offered" ? EncodePose(trial.worldPose) : json(nullptr)},
            {"fineAttempts", std::move(trials)}};
    }

    OneShotPrior spec_;
    v3::MotionPriorEstimator& next_;
    const v3::AcceptedFrameStore& store_;
    PriorTrial seed_;
    PriorTrial continuation_;
    bool tried_ = false;
    bool continued_ = false;
};

json EncodeTrialStore(const v3::AcceptedFrameStore& store)
{
    const auto& s = store.summary();
    return {{"committedOrdinal", s.committedOrdinal}, {"committedCount", s.committedCount},
        {"nextCommitOrdinal", s.nextCommitOrdinal}, {"preparedCount", s.preparedCount}, {"degradedCount", s.degradedCount},
        {"acceptedSequenceFingerprint", std::to_string(s.acceptedSequenceFingerprint)},
        {"applied", {{"trackingMapOrdinal", s.applied.trackingMapOrdinal}, {"motionHistoryOrdinal", s.applied.motionHistoryOrdinal},
            {"recoveryMapOrdinal", s.applied.recoveryMapOrdinal}, {"outputFusionOrdinal", s.applied.outputFusionOrdinal}}}};
}

struct TrialObservation {
    v3::SurfaceFrame frame;
    Eigen::Matrix4f pose;
};

class TrialPointMap final : public v3::SurfaceMap {
public:
    TrialPointMap() { points.setRetentionLimits(2, 0); }
    v3::SurfaceMapBackendKind backendKind() const noexcept override { return points.backendKind(); }
    const char* name() const noexcept override { return "SampleRecoveryTrialPointMap"; }
    v3::TrackingResult<v3::SurfaceMapReferenceResult> buildReference(const v3::SurfaceMapReferenceRequest& r) override
    {
        return points.buildReference(r);
    }
    v3::TrackingResult<v3::SurfaceMapUpdateResult> integrate(const v3::SurfaceMapIntegrationRequest& r) override
    {
        Require(r.frame && r.poseValid && r.integrationMode == v3::SurfaceMapIntegrationMode::Full &&
                r.frame->handle() && r.frame->handle()->payloadOwner() &&
                !r.frame->storage().hasTensor(v3::SurfaceAttributeKey::Normals) &&
                !r.orderedReferenceFrame && !r.orderedReferenceNativeView,
                "Recovery trial map received an unexpected observation");
        auto update = points.integrate(r);
        Require(update && update.value.integrated && update.value.integratedPointCount > 0,
                "Recovery trial point integration failed");
        sourceIds.push_back(r.frame->frameId());
        integratedCounts.push_back(update.value.integratedPointCount);
        return update;
    }
    v3::PointCloudSurfaceMap points;
    std::vector<int> sourceIds;
    std::vector<std::size_t> integratedCounts;
};

class TrialMotionProjection final : public v3::AcceptedFrameProjectionStage {
public:
    TrialMotionProjection(std::vector<int>& attempts, bool failOnce)
        : attempts_(attempts), failOnce_(failOnce) {}

    v3::AcceptedFrameProjection projection() const noexcept override { return actual_.projection(); }
    v3::TrackingStatusCode apply(const v3::AcceptedFrameRecord& r) override
    {
        attempts_.push_back(r.frameId);
        if (std::exchange(failOnce_, false)) return v3::TrackingStatusCode::ComputeFailed;
        return actual_.apply(r);
    }

private:
    std::vector<int>& attempts_;
    bool failOnce_;
    v3::StoreMotionHistoryAcceptedFrameProjection actual_;
};

void RequireTrialObservation(const TrialObservation& observation)
{
    const auto& p = observation.pose;
    const Eigen::Matrix3f r = p.topLeftCorner<3, 3>();
    Require(observation.frame.frameId() >= 0 && observation.frame.handle() && observation.frame.handle()->payloadOwner() &&
            !PackedFingerprint(observation.frame).is_null() &&
            !observation.frame.storage().hasTensor(v3::SurfaceAttributeKey::Normals) &&
            p.allFinite() && p.row(3).isApprox(Eigen::RowVector4f(0, 0, 0, 1), 1e-5f) &&
            (r.transpose() * r).isApprox(Eigen::Matrix3f::Identity(), 1e-3f) &&
            std::abs(r.determinant() - 1.0f) <= 1e-3f, "Invalid owned recovery trial observation or measured pose");
}

json RunDisposableCommitTrial(const v3::AcceptedFrameStore& prefix,
    const std::vector<TrialObservation>& observations, std::optional<std::size_t> faultIndex)
{
    // The only state inherited from tracking is the copied ledger. All
    // mutable projections are constructed here and die with the trial.
    auto store = prefix;
    TrialPointMap trackingMap, outputMap;
    std::vector<int> motionAttempts;
    v3::AcceptedFrameCommitCoordinator coordinator(store);
    v3::OutputFusionProjection output(store, outputMap);
    const auto head = prefix.summary().committedOrdinal;
    const auto ids = prefix.committedRecords();
    Require(observations.size() >= 2 && (!faultIndex || *faultIndex < observations.size()) &&
            !ids.empty() && ids.back().frameId < observations.front().frame.frameId(),
            "Recovery trial requires separate committed prefix and observations");
    for (std::size_t i = 0; i < observations.size(); ++i) {
        RequireTrialObservation(observations[i]);
        Require(i == 0 || observations[i].frame.frameId() - observations[i - 1].frame.frameId() == 1,
                "Recovery trial observations must be consecutive");
    }
    std::vector<int> expectedOutputIds;
    expectedOutputIds.reserve(ids.size() + observations.size());
    for (const auto& record : ids) expectedOutputIds.push_back(record.frameId);
    Require(output.catchUp() && output.consumedCommitOrdinal() == head &&
            outputMap.sourceIds == expectedOutputIds,
            "Recovery trial could not replay the committed prefix");
    const auto prefixState = EncodeTrialStore(store);

    auto commit = [&](const TrialObservation& t, bool fault) {
        v3::AcceptedFrameDraft draft;
        draft.frameId = t.frame.frameId();
        draft.frame = t.frame;
        draft.pose = t.pose;
        draft.decision.type = v3::TrackingDecisionType::Accepted; // Disposable ledger only.
        draft.decision.frameId = draft.frameId;
        draft.decision.pose = draft.pose;
        draft.decision.poseValid = true;
        draft.metrics.frameId = draft.frameId;
        draft.mapRequest.frameToMapPose = draft.pose;
        draft.mapRequest.poseValid = true;
        v3::TrackingReferenceUpdateRequest trackingRequest;
        trackingRequest.mapRequest = draft.mapRequest;
        std::vector<std::unique_ptr<v3::AcceptedFrameProjectionStage>> stages;
        stages.push_back(std::make_unique<v3::TrackingMapAcceptedFrameProjection>(nullptr, &trackingMap, trackingRequest));
        stages.push_back(std::make_unique<TrialMotionProjection>(motionAttempts, fault));
        return coordinator.commitOwned(std::move(draft), std::move(stages));
    };
    json afterFirst = nullptr;
    json fault = nullptr;
    std::vector<int> appendedIds, expectedMotion;
    for (std::size_t i = 0; i < observations.size(); ++i) {
        const auto ordinal = head + i + 1U;
        const auto& input = observations[i];
        const int source = input.frame.frameId();
        const bool injectFault = faultIndex == i;
        appendedIds.push_back(source);
        expectedMotion.push_back(source);
        auto accepted = commit(input, injectFault);
        if (injectFault) {
            const auto degraded = store.record(ordinal);
            Require(accepted.code == v3::TrackingStatusCode::ComputeFailed && coordinator.hasPendingCommit() &&
                    coordinator.pendingCommitOrdinal() == ordinal && degraded && degraded.value &&
                    degraded.value->state == v3::AcceptedFrameRecordState::Degraded &&
                    store.summary().committedOrdinal == ordinal - 1U && output.consumedCommitOrdinal() == head &&
                    store.summary().applied.trackingMapOrdinal == ordinal &&
                    store.summary().applied.motionHistoryOrdinal == ordinal - 1U &&
                    trackingMap.sourceIds == appendedIds && motionAttempts == expectedMotion &&
                    outputMap.sourceIds == expectedOutputIds,
                    "Recovery trial fault did not preserve the retry barrier");
            fault = {{"status", v3::toString(accepted.code)}, {"pendingOrdinal", coordinator.pendingCommitOrdinal()},
                {"store", EncodeTrialStore(store)}, {"outputCursor", output.consumedCommitOrdinal()},
                {"trackingSourceIds", trackingMap.sourceIds}, {"motionAttempts", motionAttempts}};
            expectedMotion.push_back(source);
            accepted = coordinator.replayPending();
        }
        Require(accepted && accepted.value.commitOrdinal == ordinal && coordinator.lastReport().trackingMapIntegrated &&
                !coordinator.hasPendingCommit() && trackingMap.sourceIds == appendedIds &&
                motionAttempts == expectedMotion && outputMap.sourceIds == expectedOutputIds,
                "Recovery trial changed the ordinal or duplicated a projection");
        if (i == 0) afterFirst = EncodeTrialStore(store);
    }
    expectedOutputIds.insert(expectedOutputIds.end(), appendedIds.begin(), appendedIds.end());
    const auto end = head + observations.size();
    Require(output.catchUp() && output.consumedCommitOrdinal() == end &&
            outputMap.sourceIds == expectedOutputIds && output.catchUp() && outputMap.sourceIds == expectedOutputIds &&
            output.stats().integrationSkippedInputCount == 0 &&
            output.stats().integrationSuccessCount == static_cast<int>(expectedOutputIds.size()),
            "Recovery trial output catch-up missed or repeated an observation");

    auto describe = [&](uint64_t ordinal, const TrialObservation& observation) {
        const auto record = store.record(ordinal);
        Require(record && record.value && record.value->frame.handle() == observation.frame.handle() &&
                record.value->frameId == observation.frame.frameId() && record.value->pose == observation.pose &&
                record.value->state == v3::AcceptedFrameRecordState::Committed &&
                record.value->applied.outputFusionOrdinal == ordinal, "Recovery trial scratch readback mismatch");
        const auto& r = *record.value;
        return json{{"sourceId", r.frameId}, {"commitOrdinal", r.commitOrdinal},
            {"packedGeometryFnv1a64", PackedFingerprint(r.frame)}, {"poseFingerprint", std::to_string(r.poseFingerprint)},
            {"sequenceFingerprint", std::to_string(r.sequenceFingerprint)}, {"worldFromFrame", EncodePose(r.pose)},
            {"recoveryEpisodeId", r.recoveryEpisodeId}, {"hasNormals", r.frame.storage().hasTensor(v3::SurfaceAttributeKey::Normals)}};
    };
    auto frames = json::array();
    for (std::size_t i = 0; i < observations.size(); ++i) frames.push_back(describe(head + i + 1U, observations[i]));
    Require(outputMap.integratedCounts.size() == expectedOutputIds.size() &&
            outputMap.points.vertexCount() == outputMap.integratedCounts[end - 2U] + outputMap.integratedCounts[end - 1U],
            "Recovery trial retained point count does not match the last two appended observations");
    return {{"prefix", prefixState}, {"afterFirst", afterFirst},
        {observations.size() == 2U ? "afterPair" : "afterWindow", EncodeTrialStore(store)},
        {"failure", std::move(fault)}, {"frames", std::move(frames)},
        {"trackingSourceIds", trackingMap.sourceIds}, {"motionAttempts", motionAttempts},
        {"outputSourceIds", outputMap.sourceIds}, {"outputIntegratedPointCounts", outputMap.integratedCounts},
        {"outputCursor", output.consumedCommitOrdinal()}, {"outputTailRetainedVertices", outputMap.points.vertexCount()}};
}

std::vector<Eigen::Vector3f> packedPoints(const v3::SurfaceFrame& frame)
{
    const auto view = frame.view(v3::FrameResidency::HostOnly);
    const auto positions = view.tensor(v3::SurfaceAttributeKey::Positions);
    Require(positions && positions.value->data() &&
            positions.value->scalarType() == v3::SurfaceScalarType::Float32 &&
            positions.value->rank() == 2 && positions.value->dim(1) == 3 && positions.value->dim(0) > 0,
            "Replay probe expected contiguous packed XYZ");
    const auto count = static_cast<std::size_t>(positions.value->dim(0));
    const auto* data = static_cast<const float*>(positions.value->data());
    Require(positions.value->byteSize() == count * 3U * sizeof(float), "Replay probe XYZ size mismatch");
    std::vector<Eigen::Vector3f> points;
    points.reserve(count);
    for (std::size_t i = 0; i < count; ++i) points.emplace_back(data[3 * i], data[3 * i + 1], data[3 * i + 2]);
    return points;
}

json directionStats(const v3::RevisitDirectionStats& stats)
{
    return {{"samples", stats.samples}, {"correspondences", stats.correspondences},
        {"coverage", stats.coverage}, {"p95MatchedMm", stats.p95MatchedMm},
        {"spanMajorMm", stats.spanMajorMm}, {"spanMinorMm", stats.spanMinorMm}};
}

json encodeHoldout(const v3::FixedRevisitPoseCheck& check)
{
    return {{"passed", check.passed}, {"reason", check.reason},
        {"forward", directionStats(check.forward)}, {"reverse", directionStats(check.reverse)},
        {"forwardObservableDof", check.forwardObservableDof}, {"reverseObservableDof", check.reverseObservableDof}};
}

// Read-only relative to the live tracking pipeline. Even the optional commit
// test only receives a const source ledger and owns every projection it writes.
class RecoveryProbe final {
public:
    RecoveryProbe(const fs::path& path, json spec, const fs::path& manifestPath, const fs::path& configPath,
                  const ReplayManifest& manifest, const v3::AcceptedFrameStore& store,
                  v3::TrackingV3ComponentGraph& graph, const v3::StreamingResultPublisher& publisher,
                  const v3::AcceptedFrameCommitCoordinator& coordinator, const v3::OptimizationScheduler& scheduler)
        : store_(store), graph_(graph), publisher_(publisher),
          coordinator_(coordinator), scheduler_(scheduler),
          aligner_(graph.options().fineAlignerOptions), validator_(graph.options().poseValidatorOptions),
          spec_(std::move(spec))
    {
        using tracking_v3_go::HashFrozenInput;
        Require(spec_.at("schemaVersion") == 1 && spec_.at("kind") == "xyz_recovery_probe" &&
                spec_.at("manifestSha256") == HashFrozenInput(manifestPath) &&
                spec_.at("configSha256") == HashFrozenInput(configPath) &&
                spec_.at("calibrationSha256") == HashFrozenInput(manifest.calibrationPath),
                "Recovery probe does not match the recorded input, config or calibration");
        auto sourceId = [&](const char* key) {
            const auto v = ParseJsonId(spec_.at(key), key);
            Require(v <= static_cast<uint64_t>((std::numeric_limits<int>::max)()), "Invalid recovery source ID");
            return static_cast<int>(v);
        };
        source_ = sourceId("candidateSourceId");
        confirm_ = sourceId("confirmSourceId");
        anchor_ = sourceId("historicalAnchorId");
        last_ = sourceId("lastCommittedSourceId");
        anchorOrdinal_ = ParseJsonId(spec_.at("historicalAnchorOrdinal"), "historicalAnchorOrdinal");
        lastOrdinal_ = ParseJsonId(spec_.at("lastCommittedOrdinal"), "lastCommittedOrdinal");
        const auto candidate = std::find_if(manifest.frames.begin(), manifest.frames.end(),
            [&](const auto& f) { return f.sourceId == source_; });
        Require(anchorOrdinal_ > 0 && lastOrdinal_ > anchorOrdinal_ && anchor_ < last_ && last_ < source_ &&
                confirm_ > source_ && confirm_ - source_ == 1 && candidate != manifest.frames.end() &&
                std::next(candidate) != manifest.frames.end() && std::next(candidate)->sourceId == confirm_,
                "Recovery probe requires separate historical, latest, candidate and next raw source IDs");
        if (spec_.contains("historicalHoldoutId") || spec_.contains("historicalHoldoutOrdinal") ||
            spec_.contains("holdoutPoseFingerprint") || spec_.contains("holdoutGeometryFingerprint")) {
            holdout_ = sourceId("historicalHoldoutId");
            holdoutOrdinal_ = ParseJsonId(spec_.at("historicalHoldoutOrdinal"), "historicalHoldoutOrdinal");
            Require(holdout_ != anchor_ && holdout_ < last_ &&
                    holdoutOrdinal_ > 0 && holdoutOrdinal_ != anchorOrdinal_ && holdoutOrdinal_ < lastOrdinal_ &&
                    spec_.at("holdoutPoseFingerprint").is_string() && spec_.at("holdoutGeometryFingerprint").is_string(),
                    "Fixed-pose holdout must be a distinct historical commit");
        }
        trialEnabled_ = spec_.value("isolatedCommitTrial", false);
        Require(!trialEnabled_ || holdout_ >= 0, "Isolated commit trial requires independently held historical geometry");
        tailUsesPlanes_ = spec_.value("tailUseSupportedTargetPlanes", false);
        Require(!tailUsesPlanes_ || spec_.contains("tailFrames"), "Supported planes require a bound recovery tail");
        if (spec_.contains("tailFrames")) {
            const auto& frames = spec_.at("tailFrames");
            Require(trialEnabled_ && frames.is_array() && !frames.empty() && frames.size() <= 32U,
                    "Recovery tail needs a bounded isolated commit trial");
            tailHoldout_ = sourceId("tailHoldoutId");
            tailHoldoutOrdinal_ = ParseJsonId(spec_.at("tailHoldoutOrdinal"), "tailHoldoutOrdinal");
            Require(tailHoldout_ != anchor_ && tailHoldout_ != holdout_ && tailHoldout_ < last_ &&
                    tailHoldoutOrdinal_ > 0 && tailHoldoutOrdinal_ < lastOrdinal_ &&
                    tailHoldoutOrdinal_ != anchorOrdinal_ && tailHoldoutOrdinal_ != holdoutOrdinal_ &&
                    spec_.at("tailHoldoutPoseFingerprint").is_string() &&
                    spec_.at("tailHoldoutGeometryFingerprint").is_string(),
                    "Recovery tail needs a second distinct historical commit");
            auto previous = std::next(candidate);
            for (const auto& bound : frames) {
                const auto next = std::next(previous);
                Require(next != manifest.frames.end() && next->sourceId > previous->sourceId &&
                        next->sourceId - previous->sourceId == 1 &&
                        ParseJsonId(bound.at("sourceId"), "tail sourceId") == static_cast<uint64_t>(next->sourceId) &&
                        bound.at("packedGeometryFnv1a64").is_string(),
                        "Recovery tail must follow the original consecutive source observations");
                tailSourceIds_.push_back(next->sourceId);
                previous = next;
            }
        }
        if (spec_.contains("isolatedWindowTrialFaultSourceId")) {
            const int faultSource = sourceId("isolatedWindowTrialFaultSourceId");
            const auto fault = std::find(tailSourceIds_.begin(), tailSourceIds_.end(), faultSource);
            Require(tailUsesPlanes_ && fault != tailSourceIds_.end() && std::next(fault) != tailSourceIds_.end(),
                    "Isolated window trial requires a supported-plane tail and a retry before its last frame");
            windowFaultSource_ = faultSource;
        }
        const auto& transform = spec_.at("anchorFromCandidate");
        Require(transform.is_array() && transform.size() == 4, "Recovery seed must be a 4x4 transform");
        for (int i = 0; i < 4; ++i) {
            Require(transform.at(i).is_array() && transform.at(i).size() == 4, "Recovery seed must be a 4x4 transform");
            for (int j = 0; j < 4; ++j) {
                seed_(i, j) = transform.at(i).at(j).get<float>();
            }
        }
        const auto r = seed_.topLeftCorner<3, 3>();
        Require(seed_.allFinite() && seed_.row(3) == Eigen::RowVector4f(0, 0, 0, 1) &&
                (r.transpose() * r).isApprox(Eigen::Matrix3f::Identity(), 1e-5f) &&
                std::abs(r.determinant() - 1.0f) < 1e-5f, "Recovery seed is not rigid");
        sha_ = HashFrozenInput(path);
    }

    void observe(const v3::SurfaceFrame& frame)
    {
        if (frame.frameId() == source_) {
            snapshots_["beforeCandidate"] = snapshot();
            const auto history = store_.record(anchorOrdinal_);
            const auto last = store_.lastCommitted();
            if (!history || !last || !history.value || !last.value ||
                !matches(*history.value, anchor_, anchorOrdinal_, "anchor") ||
                !matches(*last.value, last_, lastOrdinal_, "last") ||
                !noNormals(frame) || PackedFingerprint(frame) != spec_.at("candidateGeometryFingerprint")) {
                status_ = "identity_mismatch";
            } else if (!loadHoldout()) {
                status_ = "holdout_identity_mismatch";
            } else {
                v3::SurfaceMapIntegrationRequest build;
                build.frame = &history.value->frame;
                build.frameToMapPose = history.value->pose;
                build.poseValid = true;
                const auto loaded = reference_.integrate(build);
                if (!loaded || !loaded.value.integrated) {
                    status_ = "history_reference_failed";
                } else {
                    const Eigen::Matrix4f initial = history.value->pose * seed_;
                    pending_ = measure(frame, initial, anchor_, history.value->pose, &*last.value, candidate_);
                    if (trialEnabled_ && pending_) {
                        pendingTrialFrame_ = frame;
                        trialCandidatePrefix_ = EncodeTrialStore(store_);
                    }
                    status_ = pending_ ? "waiting_for_confirmation" : "candidate_rejected";
                }
            }
            snapshots_["afterCandidate"] = snapshot();
        } else if (pending_) {
            const auto pose = *pending_;
            pending_.reset();
            auto firstFrame = std::exchange(pendingTrialFrame_, std::nullopt);
            if (frame.frameId() != confirm_) {
                status_ = "confirmation_missing";
                return;
            }
            snapshots_["beforeConfirmation"] = snapshot();
            if (!noNormals(frame) || PackedFingerprint(frame) != spec_.at("confirmationGeometryFingerprint")) {
                status_ = "confirmation_identity_mismatch";
            } else {
                const auto refined = measure(frame, pose, source_, pose, nullptr, confirmation_);
                status_ = refined ? "confirmed_diagnostic_pair" : "confirmation_rejected";
                if (refined && firstFrame) {
                    const std::vector<TrialObservation> pair{{std::move(*firstFrame), pose}, {frame, *refined}};
                    runIsolatedTrial(pair, 1U, trial_);
                    if (!tailSourceIds_.empty() && trial_.at("status") == "completed_disposable_pair") {
                        const auto held = store_.record(tailHoldoutOrdinal_);
                        if (!held || !held.value ||
                            !matches(*held.value, tailHoldout_, tailHoldoutOrdinal_, "tailHoldout")) {
                            tailStatus_ = "holdout_identity_mismatch";
                        } else {
                            tailHoldoutPoints_ = packedPoints(held.value->frame);
                            tailHoldoutFromWorld_ = held.value->pose.cast<double>().inverse();
                            // The isolated trial verifies exact readback of this same native pose.
                            tailPrevious_ = *refined;
                            if (windowFaultSource_) windowObservations_ = pair;
                        }
                    }
                }
            }
            snapshots_["afterConfirmation"] = snapshot();
        } else if (tailPrevious_) {
            observeTail(frame);
        }
    }

    json report() const
    {
        json result = {{"kind", "sample_read_only_recovery"}, {"authority", "diagnostic_only_no_promotion"},
            {"status", pending_ ? "confirmation_missing" : status_}, {"candidateSourceId", source_},
            {"confirmSourceId", confirm_}, {"historicalAnchorId", anchor_}, {"historicalAnchorOrdinal", anchorOrdinal_},
            {"seedSpecSha256", sha_}, {"snapshots", snapshots_}, {"candidate", candidate_}, {"confirmation", confirmation_}};
        if (holdout_ >= 0) {
            result["mode"] = "fixed_pose_holdout";
            result["historicalHoldoutId"] = holdout_;
            result["historicalHoldoutOrdinal"] = holdoutOrdinal_;
        }
        if (trialEnabled_) result["isolatedCommitTrial"] = trial_;
        if (windowFaultSource_) result["isolatedWindowTrial"] = windowTrial_;
        if (!tailSourceIds_.empty()) {
            result["readOnlyTail"] = {{"status", tailPrevious_ ? "tail_incomplete" : tailStatus_},
                {"historicalHoldoutId", tailHoldout_}, {"historicalHoldoutOrdinal", tailHoldoutOrdinal_},
                {"requestedSourceIds", tailSourceIds_}, {"rows", tailRows_}};
            if (tailUsesPlanes_) result["readOnlyTail"]["targetPlanes"] = tailPlaneReport_;
        }
        return result;
    }

private:
    static bool noNormals(const v3::SurfaceFrame& frame)
    {
        return !frame.storage().hasTensor(v3::SurfaceAttributeKey::Normals);
    }

    bool matches(const v3::AcceptedFrameRecord& r, int id, uint64_t ordinal, const std::string& key) const
    {
        return r.state == v3::AcceptedFrameRecordState::Committed && r.frameId == id &&
            r.frame.frameId() == id && r.commitOrdinal == ordinal && r.decision.poseValid &&
            r.pose.allFinite() && noNormals(r.frame) &&
            json(std::to_string(r.poseFingerprint)) == spec_.at(key + "PoseFingerprint") &&
            PackedFingerprint(r.frame) == spec_.at(key + "GeometryFingerprint");
    }

    bool loadHoldout()
    {
        if (holdout_ < 0) return true;
        const auto record = store_.record(holdoutOrdinal_);
        if (!record || !record.value || !matches(*record.value, holdout_, holdoutOrdinal_, "holdout")) return false;
        holdoutPoints_ = packedPoints(record.value->frame);
        holdoutFromWorld_ = record.value->pose.cast<double>().inverse();
        return true;
    }

    json snapshot() const
    {
        // This diagnostic never queues a map job. Drain started work before
        // reading worker-owned counters; leave ordinary replay unchanged.
        Require(graph_.trackingReferenceService().drainTrackingMap() == v3::TrackingStatusCode::Ok,
                "Recovery probe could not drain pending reference work");
        const auto& s = store_.summary();
        const auto last = store_.lastCommitted();
        return {{"committedCount", s.committedCount}, {"nextCommitOrdinal", s.nextCommitOrdinal},
            {"acceptedSequenceFingerprint", std::to_string(s.acceptedSequenceFingerprint)},
            {"lastCommittedSourceId", last && last.value ? last.value->frameId : -1},
            {"pointMapIntegratedFrames", graph_.pointMap().integratedFrameCount()},
            {"trackingReferenceTsdfIntegratedFrames", graph_.trackingReferenceOctreeMap().stats().integratedFrameCount},
            {"legacyOutputTsdfIntegratedFrames", graph_.legacyOctreeMap().stats().integratedFrameCount},
            {"cudaTsdfIntegrationSuccesses", graph_.cudaTsdfState().stats().integrationSuccessCount},
            {"publishCount", publisher_.publishCount()}, {"emittedCallbackCount", publisher_.emittedCallbackCount()}};
    }

    json liveTrialFence() const
    {
        auto fence = snapshot();
        fence["store"] = EncodeTrialStore(store_);
        fence["pendingCommitOrdinal"] = coordinator_.pendingCommitOrdinal();
        fence["recoveryProjectionOrdinal"] = graph_.recoveryMapProjection().consumedCommitOrdinal();
        fence["outputProjectionOrdinal"] = graph_.outputFusionProjection().consumedCommitOrdinal();
        const auto& epoch = scheduler_.currentEpoch();
        fence["scheduler"] = {{"mode", static_cast<int>(scheduler_.mode())}, {"sessionEpoch", epoch.sessionEpoch},
            {"generation", epoch.generation}, {"needsResync", epoch.needsResync}, {"events", scheduler_.eventCount()},
            {"snapshots", scheduler_.snapshots().size()}, {"requests", scheduler_.requestQueueSize()},
            {"sequentialEdges", scheduler_.sequentialEdges().size()}, {"recoveryObservations", scheduler_.recoveryObservations().size()},
            {"recoveryEdges", scheduler_.recoveryEdges().size()}, {"attributedRecoveryEdges", scheduler_.attributedRecoveryEdges().size()},
            {"recoveryPromotions", scheduler_.recoveryPromotionDecisions().size()}, {"revisitEdges", scheduler_.surfaceRevisitEdges().size()},
            {"pendingRoutineRevisits", scheduler_.pendingRoutineRevisits()}, {"overlay", scheduler_.lastOptimizedPoseOverlay().has_value()}};
        return fence;
    }

    void runIsolatedTrial(const std::vector<TrialObservation>& observations, std::size_t faultIndex, json& result)
    {
        const auto before = liveTrialFence();
        const auto& s = store_.summary();
        const auto last = store_.lastCommitted();
        if (!last || !last.value || !matches(*last.value, last_, lastOrdinal_, "last") ||
            s.nextCommitOrdinal != lastOrdinal_ + 1U || s.committedOrdinal != lastOrdinal_ ||
            s.applied.trackingMapOrdinal != lastOrdinal_ || s.applied.motionHistoryOrdinal != lastOrdinal_ ||
            coordinator_.hasPendingCommit() || trialCandidatePrefix_ != before.at("store")) {
            result["status"] = "prefix_changed";
            return;
        }
        const bool pair = observations.size() == 2U;
        const auto direct = RunDisposableCommitTrial(store_, observations, std::nullopt);
        const auto retry = RunDisposableCommitTrial(store_, observations, faultIndex);
        const auto after = liveTrialFence();
        const auto* finalStore = pair ? "afterPair" : "afterWindow";
        Require(before == after && direct.at("frames") == retry.at("frames") &&
                direct.at("outputIntegratedPointCounts") == retry.at("outputIntegratedPointCounts") &&
                direct.at(finalStore).at("applied") == retry.at(finalStore).at("applied"),
                "Recovery trial diverged on retry or touched the live session");
        result["status"] = pair ? "completed_disposable_pair" : "completed_disposable_window";
        result["liveBefore"] = before;
        result["liveAfter"] = after;
        result["runs"] = {{"direct", direct}, {"retry", retry}};
    }

    bool loadTailPlaneReference()
    {
        if (tailPlaneReference_.vertexCount() != 0) return true;
        const auto history = store_.record(anchorOrdinal_);
        if (!history || !history.value || !matches(*history.value, anchor_, anchorOrdinal_, "anchor")) return false;
        auto planes = v3::estimateRevisitTargetPlanes(packedPoints(history.value->frame));
        tailPlaneReport_ = {{"referenceSourceId", anchor_}, {"testedPoints", planes.testedPoints},
            {"supportedPoints", planes.points.size()}, {"fromSingleObservationXyz", true}};
        if (planes.points.empty()) return false;
        const Eigen::Matrix3f rotation = history.value->pose.topLeftCorner<3, 3>();
        const Eigen::Vector3f translation = history.value->pose.topRightCorner<3, 1>();
        for (auto& p : planes.points) p = (rotation * p + translation).eval();
        for (auto& n : planes.normals) n = (rotation * n).eval();
        v3::PointCloudSurfaceMapSnapshot data;
        data.integratedFrameCount = 1;
        data.vertices = std::move(planes.points);
        data.normals = std::move(planes.normals);
        data.colors.resize(data.vertices.size(), Eigen::Vector3f::Zero());
        tailPlaneReference_.replaceWithSnapshot(std::move(data));
        return true;
    }

    void observeTail(const v3::SurfaceFrame& frame)
    {
        const auto index = tailRows_.size();
        const auto previous = std::exchange(tailPrevious_, std::nullopt);
        const int expected = tailSourceIds_.at(index);
        json row = {{"sourceId", frame.frameId()}, {"expectedSourceId", expected}};
        if (frame.frameId() != expected || !noNormals(frame) ||
            PackedFingerprint(frame) != spec_.at("tailFrames").at(index).at("packedGeometryFnv1a64")) {
            tailStatus_ = "tail_identity_mismatch";
        } else {
            const auto before = liveTrialFence();
            std::optional<Eigen::Matrix4f> refined;
            if (!tailUsesPlanes_ || loadTailPlaneReference()) {
                refined = measure(frame, *previous, expected - 1, *previous, nullptr, row["measurement"],
                    tailUsesPlanes_ ? &tailPlaneReference_ : nullptr);
            }
            if (!row.contains("measurement")) {
                tailStatus_ = "tail_target_planes_unavailable";
            } else if (!refined) {
                tailStatus_ = "tail_measurement_rejected";
            } else {
                const Eigen::Matrix4d inHoldout = tailHoldoutFromWorld_ * refined->cast<double>();
                const auto check = v3::checkFixedRevisitPose(packedPoints(frame), tailHoldoutPoints_, inHoldout);
                row["secondHoldout"] = encodeHoldout(check);
                if (!check.passed) {
                    tailStatus_ = "tail_second_holdout_rejected";
                } else {
                    if (windowFaultSource_) windowObservations_.push_back({frame, *refined});
                    if (index + 1U < tailSourceIds_.size()) {
                        tailPrevious_ = *refined;
                        tailStatus_ = "tail_incomplete";
                    } else {
                        tailStatus_ = "tail_verified_read_only";
                        if (windowFaultSource_) {
                            Require(windowObservations_.size() == tailSourceIds_.size() + 2U,
                                    "Isolated window trial requires all measured observations");
                            const auto fault = std::find(tailSourceIds_.begin(), tailSourceIds_.end(), *windowFaultSource_);
                            const std::size_t faultIndex = 2U + static_cast<std::size_t>(fault - tailSourceIds_.begin());
                            runIsolatedTrial(windowObservations_, faultIndex, windowTrial_);
                        }
                    }
                }
            }
            const auto after = liveTrialFence();
            Require(before == after, "Recovery tail changed the live session");
            row["liveBefore"] = before;
            row["liveAfter"] = after;
        }
        row["status"] = tailStatus_;
        tailRows_.push_back(std::move(row));
        if (!tailPrevious_) windowObservations_.clear();
    }

    std::optional<Eigen::Matrix4f> measure(const v3::SurfaceFrame& frame, const Eigen::Matrix4f& initial,
        int motionAnchor, const Eigen::Matrix4f& anchorPose, const v3::AcceptedFrameRecord* latest, json& output,
        v3::PointCloudSurfaceMap* planeReference = nullptr)
    {
        auto& reference = planeReference == nullptr ? reference_ : *planeReference;
        v3::SurfaceMapReferenceRequest refRequest;
        refRequest.frameId = frame.frameId();
        refRequest.frame = &frame;
        refRequest.predictedPose = initial;
        refRequest.predictedPoseValid = true;
        const auto ref = reference.buildReference(refRequest);
        output = {{"sourceId", frame.frameId()}, {"referenceSourceId", anchor_},
            {"motionAnchorSourceId", motionAnchor}, {"packedGeometryFnv1a64", PackedFingerprint(frame)},
            {"initialWorldFromFrame", EncodePose(initial)}, {"refinedWorldFromFrame", nullptr},
            {"referenceStatus", v3::toString(ref.code)}, {"referencePointCount", reference.vertexCount()},
            {"referenceOverlap", ref.value.reference.quality.overlap}, {"alignmentStatus", "not_run"},
            {"candidates", json::array()}, {"passesAnchorValidator", false}, {"passesLastCommittedValidator", false}};
        if (!ref) return std::nullopt;
        v3::AlignmentRequest request;
        request.frameId = frame.frameId();
        request.frame = &frame;
        request.reference = ref.value.reference;
        request.referenceSource = request.reference.source;
        request.initialPose = initial;
        request.initialPoseValid = true;
        request.lastAcceptedPose = anchorPose;
        request.lastAcceptedPoseValid = true;
        request.lastAcceptedFrameId = motionAnchor;
        if (holdout_ >= 0 && latest != nullptr) {
            request.lastAcceptedPose = latest->pose;
            request.lastAcceptedFrameId = latest->frameId;
        }
        request.skipOrderedReferenceIcp = true;
        request.skipLegacyIcpReferenceAlignment = true;
        const auto fit = aligner_.alignCandidates(request);
        const auto quality = quality_.evaluate({frame.frameId(), &frame});
        output["alignmentStatus"] = v3::toString(fit.code);
        if (holdout_ >= 0) output["alignmentMotionAnchorSourceId"] = request.lastAcceptedFrameId;
        std::optional<Eigen::Matrix4f> selected;
        for (const auto& a : fit.value) {
            const bool eligible = a.candidateSource == v3::AlignmentCandidateSource::InternalIcp &&
                a.status == v3::TrackingStatusCode::Ok && a.poseValid && a.pose.allFinite() && a.iterationCount > 0 &&
                (planeReference == nullptr || (a.pointToPlaneUsed && !a.pointToPointFallbackUsed));
            v3::ValidationInput v;
            v.frameId = frame.frameId();
            v.alignment = a;
            v.reference = request.reference;
            v.referenceQuality = request.reference.quality;
            v.frameQuality = quality.value;
            v.lastAcceptedPose = anchorPose;
            v.lastAcceptedPoseValid = true;
            v.lastAcceptedFrameId = motionAnchor;
            const auto local = validator_.decide(v);
            const bool localAccepted = eligible && local && local.value.type == v3::TrackingDecisionType::Accepted;
            if (localAccepted) output["passesAnchorValidator"] = true;
            json row = {{"kind", static_cast<int>(a.candidateSource)}, {"status", v3::toString(a.status)},
                {"eligible", eligible}, {"iterations", a.iterationCount}, {"correspondenceCount", a.correspondenceCount},
                {"overlap", a.overlap}, {"residualMm", a.residual}, {"pointToPlaneUsed", a.pointToPlaneUsed},
                {"validationType", static_cast<int>(local.value.type)}, {"validationReason", static_cast<int>(local.value.reason)},
                {"pose", a.poseValid ? EncodePose(a.pose) : json(nullptr)}};
            if (planeReference != nullptr) row["pointToPointFallbackUsed"] = a.pointToPointFallbackUsed;
            if (latest != nullptr) {
                v.lastAcceptedPose = latest->pose;
                v.lastAcceptedFrameId = latest->frameId;
                const auto ordinary = validator_.decide(v);
                row["lastCommittedValidationType"] = static_cast<int>(ordinary.value.type);
                row["lastCommittedValidationReason"] = static_cast<int>(ordinary.value.reason);
                if (eligible && ordinary && ordinary.value.type == v3::TrackingDecisionType::Accepted) {
                    output["passesLastCommittedValidator"] = true;
                }
            }
            bool passed = localAccepted;
            if (holdout_ >= 0) {
                // The long gap is not a continuous tracking step. Use the
                // actual measured ICP pose; the separate history may score it
                // only. Confirmation still requires the local step validator.
                passed = false;
                if (eligible && fit && quality) {
                    const Eigen::Matrix4d holdoutFromFrame = holdoutFromWorld_ * a.pose.cast<double>();
                    const auto check = v3::checkFixedRevisitPose(packedPoints(frame), holdoutPoints_, holdoutFromFrame);
                    row["fixedPoseHoldout"] = encodeHoldout(check);
                    if (!output.contains("fixedPoseHoldout")) output["fixedPoseHoldout"] = row["fixedPoseHoldout"];
                    passed = check.passed && (latest != nullptr || localAccepted);
                }
            }
            if (passed && !selected) {
                selected = a.pose;
                output["refinedWorldFromFrame"] = EncodePose(a.pose);
                if (holdout_ >= 0) output["fixedPoseHoldout"] = row.at("fixedPoseHoldout");
            }
            output["candidates"].push_back(std::move(row));
        }
        return selected;
    }

    const v3::AcceptedFrameStore& store_;
    v3::TrackingV3ComponentGraph& graph_;
    const v3::StreamingResultPublisher& publisher_;
    const v3::AcceptedFrameCommitCoordinator& coordinator_;
    const v3::OptimizationScheduler& scheduler_;
    v3::PointCloudSurfaceMap reference_;
    v3::PointCloudSurfaceMap tailPlaneReference_;
    v3::PriorPoseFineAligner aligner_;
    v3::SurfacePoseValidator validator_;
    v3::StaticFrameQualityEvaluator quality_;
    json spec_, candidate_, confirmation_;
    json snapshots_ = {{"beforeCandidate", nullptr}, {"afterCandidate", nullptr},
                       {"beforeConfirmation", nullptr}, {"afterConfirmation", nullptr}};
    int source_ = -1, confirm_ = -1, anchor_ = -1, last_ = -1, holdout_ = -1;
    uint64_t anchorOrdinal_ = 0, lastOrdinal_ = 0, holdoutOrdinal_ = 0;
    Eigen::Matrix4f seed_ = Eigen::Matrix4f::Identity();
    Eigen::Matrix4d holdoutFromWorld_ = Eigen::Matrix4d::Identity();
    std::vector<Eigen::Vector3f> holdoutPoints_;
    std::optional<Eigen::Matrix4f> pending_;
    std::optional<v3::SurfaceFrame> pendingTrialFrame_;
    bool trialEnabled_ = false;
    json trialCandidatePrefix_;
    json trial_ = {{"authority", "disposable_sample_only"}, {"status", "not_run"},
        {"chronologyStatus", "departure_unproven"}, {"liveBefore", nullptr}, {"liveAfter", nullptr}, {"runs", nullptr}};
    int tailHoldout_ = -1;
    uint64_t tailHoldoutOrdinal_ = 0;
    std::vector<int> tailSourceIds_;
    Eigen::Matrix4d tailHoldoutFromWorld_ = Eigen::Matrix4d::Identity();
    std::vector<Eigen::Vector3f> tailHoldoutPoints_;
    std::optional<Eigen::Matrix4f> tailPrevious_;
    json tailRows_ = json::array();
    json tailPlaneReport_ = nullptr;
    bool tailUsesPlanes_ = false;
    std::optional<int> windowFaultSource_;
    std::vector<TrialObservation> windowObservations_;
    json windowTrial_ = trial_;
    const char* tailStatus_ = "tail_not_started";
    std::string sha_;
    const char* status_ = "candidate_not_seen";
};

v3::PriorPoseFineAlignerOptions adjacentPlaneOptions(v3::PriorPoseFineAlignerOptions options)
{
    options.preferPointToPlane = true;
    options.fallbackToPointToPoint = false;
    options.fallbackToInitialPoseOnLargeUpdate = false;
    options.useInitialGeometryFastAccept = false;
    options.useCoarseInitialGeometryFastAccept = false;
    options.useOrderedReferenceIcp = false;
    options.useLegacyProjectiveGuideAlignment = false;
    options.useLegacyIcpReferenceAlignment = false;
    options.usePclGicp = false;
    return options;
}

struct AdjacentPlaneBinding { int sourceId; std::string fingerprint; };

bool MatchesRecordedPriorInputs(const json& spec, std::size_t fieldCount,
    const fs::path& manifestPath, const fs::path& configPath, const ReplayManifest& manifest)
{
    using tracking_v3_go::HashFrozenInput;
    return manifest.isRecordedXyz() && spec.size() == fieldCount && spec.at("schemaVersion") == 1 &&
            spec.at("manifestSha256") == HashFrozenInput(manifestPath) &&
            spec.at("configSha256") == HashFrozenInput(configPath) &&
            spec.at("calibrationSha256") == HashFrozenInput(manifest.calibrationPath);
}

std::vector<AdjacentPlaneBinding> ReadAdjacentPlaneBindings(
    const json& spec, const fs::path& manifestPath, const fs::path& configPath, const ReplayManifest& manifest)
{
    Require(MatchesRecordedPriorInputs(spec, 6, manifestPath, configPath, manifest),
            "Adjacent XYZ binding does not match the recorded input, config or calibration");
    const auto& frames = spec.at("frames");
    Require(frames.is_array() && frames.size() >= 2 && frames.size() <= 8,
            "Adjacent XYZ binding requires 2 to 8 sources");
    std::vector<AdjacentPlaneBinding> bindings;
    bindings.reserve(frames.size());
    for (const auto& row : frames) {
        const auto id = ParseJsonId(row.at("sourceId"), "sourceId");
        Require(id <= static_cast<uint64_t>((std::numeric_limits<int>::max)()), "Invalid adjacent XYZ source ID");
        const auto sourceId = static_cast<int>(id);
        auto fingerprint = row.at("packedGeometryFnv1a64").get<std::string>();
        Require(row.size() == 2 && !fingerprint.empty() && fingerprint.size() <= 20 &&
                std::all_of(fingerprint.begin(), fingerprint.end(), [](char ch) { return ch >= '0' && ch <= '9'; }),
                "Adjacent XYZ binding requires a packed geometry fingerprint for each source");
        Require((bindings.empty() || (sourceId > bindings.back().sourceId &&
                sourceId - bindings.back().sourceId <= 2)) &&
                std::any_of(manifest.frames.begin(), manifest.frames.end(),
                    [sourceId](const auto& f) { return f.sourceId == sourceId; }),
                "Adjacent XYZ binding sources must be present and consecutive or every second source");
        bindings.push_back({sourceId, std::move(fingerprint)});
    }
    return bindings;
}

bool MatchesAdjacentPlaneBinding(const v3::SurfaceFrame& frame, const AdjacentPlaneBinding& binding)
{
    return frame.frameId() == binding.sourceId && !frame.storage().hasTensor(v3::SurfaceAttributeKey::Normals) &&
        PackedFingerprint(frame) == binding.fingerprint;
}

struct AdjacentPlaneMeasurement {
    json report;
    std::optional<Eigen::Matrix4f> acceptedPose;
};

AdjacentPlaneMeasurement MeasureAdjacentPlanes(v3::PriorPoseFineAligner& aligner, const v3::SurfaceFrame& frame,
    int targetId, const std::vector<Eigen::Vector3f>& source, const std::vector<Eigen::Vector3f>& target)
{
    auto planes = v3::estimateRevisitTargetPlanes(target);
    json row = {{"sourceId", frame.frameId()}, {"targetSourceId", targetId},
        {"targetTested", planes.testedPoints}, {"targetSupported", planes.points.size()},
        {"targetFromSource", nullptr}, {"samePairPassed", false}, {"status", "insufficient_target_planes"}};
    if (planes.points.empty()) return {std::move(row), std::nullopt};
    v3::PointCloudSurfaceMap reference;
    v3::PointCloudSurfaceMapSnapshot snapshot;
    snapshot.integratedFrameCount = 1;
    snapshot.vertices = std::move(planes.points);
    snapshot.normals = std::move(planes.normals);
    snapshot.colors.resize(snapshot.vertices.size(), Eigen::Vector3f::Zero());
    reference.replaceWithSnapshot(std::move(snapshot));
    v3::SurfaceMapReferenceRequest refRequest;
    refRequest.frameId = frame.frameId();
    refRequest.frame = &frame;
    refRequest.predictedPoseValid = true;
    const auto ref = reference.buildReference(refRequest);
    if (!ref) {
        row["status"] = "reference_rejected";
        return {std::move(row), std::nullopt};
    }
    v3::AlignmentRequest request;
    request.frameId = frame.frameId();
    request.frame = &frame;
    request.reference = ref.value.reference;
    request.referenceSource = request.reference.source;
    request.initialPoseValid = true;
    request.lastAcceptedPoseValid = true;
    request.lastAcceptedFrameId = targetId;
    request.skipOrderedReferenceIcp = true;
    request.skipLegacyIcpReferenceAlignment = true;
    const auto fit = aligner.align(request);
    const auto& a = fit.value;
    row.update({{"alignmentStatus", v3::toString(fit.code)}, {"iterations", a.iterationCount},
        {"correspondences", a.correspondenceCount}, {"residualMm", a.residual}, {"overlap", a.overlap},
        {"pointToPlaneUsed", a.pointToPlaneUsed}, {"pointToPointFallbackUsed", a.pointToPointFallbackUsed}});
    if (!fit || !a.poseValid || !a.pose.allFinite() || a.iterationCount <= 0 ||
            !a.pointToPlaneUsed || a.pointToPointFallbackUsed) {
        row["status"] = "native_point_to_plane_unavailable";
        return {std::move(row), std::nullopt};
    }
    const auto check = v3::checkFixedRevisitPose(source, target, a.pose.cast<double>());
    row["targetFromSource"] = EncodePose(a.pose);
    row["samePairCheck"] = encodeHoldout(check);
    row["samePairPassed"] = check.passed;
    row["status"] = check.passed ? "fixed" : "rejected_by_same_pair_check";
    return {std::move(row), check.passed ? std::optional<Eigen::Matrix4f>{a.pose} : std::nullopt};
}

// A bounded diagnostic, with no access to the facade, committed poses, or
// history. No measurements until every source identity in the window matches.
class AdjacentPlaneProbe final {
public:
    AdjacentPlaneProbe(const json& spec, const fs::path& path, const fs::path& manifestPath,
                       const fs::path& configPath, const ReplayManifest& manifest,
                       const v3::PriorPoseFineAlignerOptions& options)
        : bindings_(ReadAdjacentPlaneBindings(spec, manifestPath, configPath, manifest)),
          bindingSha256_(tracking_v3_go::HashFrozenInput(path)), aligner_(adjacentPlaneOptions(options))
    {
        frames_.reserve(bindings_.size());
    }

    void observe(const v3::SurfaceFrame& frame)
    {
        if (finished_) return;
        const auto& expected = bindings_.at(frames_.size());
        const int id = frame.frameId();
        if (id < expected.sourceId) return;
        if (!MatchesAdjacentPlaneBinding(frame, expected)) {
            rejectedSource_ = id;
            status_ = "window_identity_mismatch";
            frames_.clear();
            finished_ = true;
            return;
        }
        verified_.push_back({{"sourceId", id}, {"packedGeometryFnv1a64", expected.fingerprint}, {"hasNormals", false}});
        frames_.push_back(frame);
        if (frames_.size() != bindings_.size()) return;

        finished_ = true;
        std::vector<std::vector<Eigen::Vector3f>> points;
        points.reserve(frames_.size());
        for (const auto& f : frames_) points.push_back(packedPoints(f));
        for (std::size_t i = 1; i < frames_.size(); ++i) {
            auto fwd = MeasureAdjacentPlanes(aligner_, frames_[i], frames_[i - 1].frameId(), points[i], points[i - 1]);
            auto rev = MeasureAdjacentPlanes(aligner_, frames_[i - 1], frames_[i].frameId(), points[i - 1], points[i]);
            pairs_.push_back({{"forward", std::move(fwd.report)}, {"reverse", std::move(rev.report)}});
        }
        const bool allPassed = std::all_of(pairs_.begin(), pairs_.end(), [](const auto& p) {
            return p.at("forward").value("samePairPassed", false) && p.at("reverse").value("samePairPassed", false);
        });
        status_ = allPassed ? "window_measured" : "window_measurement_rejected";
        frames_.clear();
    }

    json report() const
    {
        auto ids = json::array();
        for (const auto& b : bindings_) ids.push_back(b.sourceId);
        return {{"bindingSha256", bindingSha256_}, {"status", status_}, {"requestedSourceIds", std::move(ids)},
            {"verifiedInputs", verified_}, {"rejectedSourceId", rejectedSource_}, {"pairs", pairs_},
            {"initialization", "identity_in_each_target_camera"}, {"authority", "sample_measurement_only"}};
    }

private:
    std::vector<AdjacentPlaneBinding> bindings_;
    std::vector<v3::SurfaceFrame> frames_;
    std::string bindingSha256_;
    v3::PriorPoseFineAligner aligner_;
    json verified_ = json::array(), pairs_ = json::array();
    int rejectedSource_ = -1;
    bool finished_ = false;
    const char* status_ = "waiting_for_window";
};

double CyclePointDisplacementP95(const Eigen::Matrix4d& cycle, const std::vector<Eigen::Vector3f>& points)
{
    const Eigen::Matrix3d deltaRotation = cycle.block<3, 3>(0, 0) - Eigen::Matrix3d::Identity();
    const Eigen::Vector3d translation = cycle.block<3, 1>(0, 3);
    std::vector<double> errors;
    errors.reserve(points.size());
    for (const auto& p : points) {
        errors.push_back((deltaRotation * p.cast<double>() + translation).norm());
    }
    const auto percentile = errors.begin() + static_cast<std::ptrdiff_t>(std::ceil(0.95 * errors.size()) - 1);
    std::nth_element(errors.begin(), percentile, errors.end());
    return *percentile;
}

// Unlike the read-only window probe, this sees one pair during the actual
// tracking attempt. It never consults an incoming frame before its request.
class AdjacentPlaneMotionPrior final : public v3::MotionPriorEstimator {
public:
    // A present binding limits a historical diagnostic. Without one, eligibility
    // comes entirely from the current request and the latest committed observation.
    AdjacentPlaneMotionPrior(std::optional<std::vector<AdjacentPlaneBinding>> bindings, std::string bindingSha256,
                             const v3::PriorPoseFineAlignerOptions& options,
                             v3::MotionPriorEstimator& next, const v3::AcceptedFrameStore& store)
        : bindings_(std::move(bindings)), bindingSha256_(std::move(bindingSha256)),
          aligner_(adjacentPlaneOptions(options)), next_(next), store_(store) {}

    v3::TrackingResult<v3::MotionPriorCandidateSet> estimate(const v3::MotionPriorRequest& request) override
    {
        auto result = next_.estimate(request);
        if (request.forceParticleFallback || request.frameId < 0 || trials_.count(request.frameId)) return result;
        const AdjacentPlaneBinding* bound = nullptr;
        const AdjacentPlaneBinding* expectedAnchor = nullptr;
        if (bindings_) {
            const auto match = std::lower_bound(std::next(bindings_->begin()), bindings_->end(), request.frameId,
                [](const auto& b, int id) { return b.sourceId < id; });
            if (match == bindings_->end() || match->sourceId != request.frameId) return result;
            bound = &*match;
            expectedAnchor = &*std::prev(match);
        }
        auto& row = trials_[request.frameId];
        const int precedingSource = request.frameId - 1;
        row = {{"sourceId", request.frameId},
               {"expectedAnchorSourceId", expectedAnchor ? expectedAnchor->sourceId : precedingSource},
               {"status", "default_prior_unavailable"}};
        if (!result) return result;
        const auto anchor = store_.lastCommitted();
        if (!anchor || !anchor.value || anchor.value->state != v3::AcceptedFrameRecordState::Committed) {
            row["status"] = "missing_committed_anchor";
            return result;
        }
        const auto& record = *anchor.value;
        row["anchorSourceId"] = record.frameId;
        row["anchorOrdinal"] = record.commitOrdinal;
        if (record.frameId != precedingSource) {
            row["status"] = "non_adjacent_committed_source";
            return result;
        }
        if (!request.frame || request.frame->frameId() != request.frameId || record.frame.frameId() != record.frameId ||
                !record.decision.poseValid || !record.pose.allFinite() ||
                request.frame->storage().hasTensor(v3::SurfaceAttributeKey::Normals) ||
                record.frame.storage().hasTensor(v3::SurfaceAttributeKey::Normals) ||
                (bound && (!MatchesAdjacentPlaneBinding(*request.frame, *bound) ||
                           !MatchesAdjacentPlaneBinding(record.frame, *expectedAnchor)))) {
            row["status"] = "anchor_or_input_mismatch";
            return result;
        }

        const auto sourcePoints = packedPoints(*request.frame);
        const auto anchorPoints = packedPoints(record.frame);
        auto fwd = MeasureAdjacentPlanes(aligner_, *request.frame, record.frameId, sourcePoints, anchorPoints);
        auto rev = MeasureAdjacentPlanes(aligner_, record.frame, request.frameId, anchorPoints, sourcePoints);
        row["measurement"] = {{"forward", std::move(fwd.report)}, {"reverse", std::move(rev.report)}};
        if (!fwd.acceptedPose || !rev.acceptedPose) {
            row["status"] = "same_pair_measurement_rejected";
            return result;
        }
        const Eigen::Matrix4d anchorFromSource = fwd.acceptedPose->cast<double>();
        const Eigen::Matrix4d sourceFromAnchor = rev.acceptedPose->cast<double>();
        const Eigen::Matrix4d sourceCycle = sourceFromAnchor * anchorFromSource;
        const Eigen::Matrix4d anchorCycle = anchorFromSource * sourceFromAnchor;
        const double trace = sourceCycle.block<3, 3>(0, 0).trace();
        const double cycleAngleDeg = std::acos(std::clamp(0.5 * (trace - 1.0), -1.0, 1.0)) *
            (180.0 / 3.14159265358979323846);
        const double sourceP95 = CyclePointDisplacementP95(sourceCycle, sourcePoints);
        const double anchorP95 = CyclePointDisplacementP95(anchorCycle, anchorPoints);
        row["agreement"] = {{"rotationDeg", cycleAngleDeg}, {"sourceDisplacementP95Mm", sourceP95},
            {"anchorDisplacementP95Mm", anchorP95}};
        if (!(cycleAngleDeg <= 3.0 && sourceP95 <= 0.35 && anchorP95 <= 0.35)) {
            row["status"] = "forward_reverse_disagree";
            return result;
        }

        v3::MotionPriorCandidate candidate;
        candidate.source = v3::MotionPriorSource::SurfaceCorrespondence;
        candidate.pose = record.pose * *fwd.acceptedPose;
        candidate.poseValid = candidate.pose.allFinite();
        if (!candidate.poseValid) {
            row["status"] = "invalid_seed_pose";
            return result;
        }
        // Rank the seed for the ordinary initializer; leave its original
        // candidates and all tracking decisions in the normal pipeline.
        candidate.confidence = 1.0;
        for (const auto& prior : result.value) {
            if (prior.usable()) {
                candidate.confidence = (std::max)(candidate.confidence, prior.confidence + 0.001);
            }
        }
        result.value.push_back(candidate);
        row["worldPose"] = EncodePose(candidate.pose);
        row["status"] = "offered";
        return result;
    }

    v3::TrackingStatusCode notifyFrameAccepted(const v3::SurfaceFrame& frame, const Eigen::Matrix4f& pose) override
    {
        return next_.notifyFrameAccepted(frame, pose);
    }

    bool offeredAt(int sourceId) const
    {
        const auto row = trials_.find(sourceId);
        return row != trials_.end() && row->second.value("status", std::string{}) == "offered";
    }

    json report() const
    {
        auto attempts = json::array();
        if (bindings_) {
            for (auto it = std::next(bindings_->begin()); it != bindings_->end(); ++it) {
                const auto found = trials_.find(it->sourceId);
                attempts.push_back(found == trials_.end() ? json{{"sourceId", it->sourceId},
                    {"expectedAnchorSourceId", std::prev(it)->sourceId}, {"status", "not_requested_by_pipeline"}} : found->second);
            }
        } else {
            for (const auto& trial : trials_) attempts.push_back(trial.second);
        }
        json summary = {{"bindingSha256", bindingSha256_}, {"authority", "sample_prior_only"},
            {"initialization", "identity_in_each_target_camera"}, {"attempts", std::move(attempts)}};
        if (!bindings_) summary["mode"] = "causal_consecutive_sources";
        return summary;
    }

private:
    std::optional<std::vector<AdjacentPlaneBinding>> bindings_;
    std::string bindingSha256_;
    v3::PriorPoseFineAligner aligner_;
    v3::MotionPriorEstimator& next_;
    const v3::AcceptedFrameStore& store_;
    std::map<int, json> trials_;
};

} // namespace

int RunReplay(const fs::path& manifestPath, const fs::path& configPath, const fs::path& reportPath,
              const fs::path& priorPath, std::string_view traceSourceIds, const fs::path& recoveryProbePath,
              const fs::path& selectionReplayPath)
{
    try {
        // A report must not overwrite any input or earlier result.
        Require(!fs::exists(reportPath), "Replay requires a fresh report filename");
        const auto manifest = ReadManifest(fs::canonical(manifestPath));
        const auto traceSources = ParseTraceSources(traceSourceIds, manifest);
        const auto calibration = ReadCalibration(manifest);
        const auto config = v3::TrackingV3ConfigLoader::load(ReadText(configPath));
        Require(static_cast<bool>(config), "Unable to load Tracking V3 config: " + config.error.reason);
        Require(config.value.usesSlamInterface() && config.value.optimizationMode() == v3::OptimizationMode::Mode00,
                "Sparse replay requires Tracking V3 and global optimization mode off");
        const auto priorSpec = priorPath.empty() ? json{} : json::parse(ReadText(priorPath));
        const auto priorKind = priorPath.empty() ? std::string{} : priorSpec.at("kind").get<std::string>();
        const bool useAdjacentPrior = priorKind == "xyz_adjacent_plane_prior";
        const bool useCausalPrior = priorKind == "xyz_causal_plane_prior";
        if (useCausalPrior) {
            Require(recoveryProbePath.empty() && fs::file_size(priorPath) <= 16384 &&
                    MatchesRecordedPriorInputs(priorSpec, 5, manifestPath, configPath, manifest),
                    "Causal XYZ prior requires the bound recorded input and no recovery probe");
        }
        const auto preceding = priorSpec.find("precedingAdjacentPlanePrior");
        const json* adjacentSpec = useAdjacentPrior ? &priorSpec :
            (preceding == priorSpec.end() ? nullptr : &*preceding);
        const auto following = priorSpec.find("followingOneShotPrior");
        if (following != priorSpec.end()) {
            Require(!useAdjacentPrior && selectionReplayPath.empty() && recoveryProbePath.empty() &&
                    fs::file_size(priorPath) <= 16384 && following->is_object() &&
                    !following->contains("precedingAdjacentPlanePrior") &&
                    !following->contains("followingOneShotPrior") &&
                    !following->contains("continueWithCommittedStep"),
                    "Following one-shot prior requires one bounded seed after the original prior");
        }
        std::unique_ptr<AdjacentPlaneMotionPrior> adjacentPrior;
        std::unique_ptr<OneShotMotionPrior> oneShot;
        std::unique_ptr<OneShotMotionPrior> followingOneShot;
        json selectionBinding;
        std::string selectionBindingSha256;
        std::string_view selectionStatus = "comparison_not_reached";
        std::vector<int> selectionRetainedPrimaryKinds;
        int causalSelectionSource = -1;
        int causalSelectionAnchor = -1;
        if (!selectionReplayPath.empty()) {
            Require(!priorPath.empty() && adjacentSpec == nullptr && recoveryProbePath.empty(),
                    "Selection replay requires a bound prior and no recovery probe");
            Require(!useCausalPrior || fs::file_size(selectionReplayPath) <= 16384,
                    "Causal selection replay requires a bounded specification");
            selectionBinding = json::parse(ReadText(selectionReplayPath));
            Require(selectionBinding.at("schemaVersion") == 1 &&
                    selectionBinding.at("kind") == (useCausalPrior
                        ? "xyz_causal_selection_replay_binding" : "xyz_selection_replay_binding") &&
                    selectionBinding.at(useCausalPrior ? "causalPriorSha256" : "oneShotPriorSha256") ==
                        tracking_v3_go::HashFrozenInput(priorPath),
                    "Selection replay binding does not match the frozen prior");
            const auto expectedPose = [&](const char* key) {
                const auto& pose = selectionBinding.at(key);
                if (!pose.is_array() || pose.size() != 4) {
                    return false;
                }
                return std::all_of(pose.begin(), pose.end(), [](const auto& row) {
                    return row.is_array() && row.size() == 4 &&
                        std::all_of(row.begin(), row.end(), [](const auto& x) { return x.is_number(); });
                });
            };
            Require(expectedPose("expectedPrimaryWorldFromFrame") &&
                    expectedPose("expectedAlternateWorldFromFrame"),
                    "Selection replay requires both expected native candidate matrices");
            if (useCausalPrior) {
                const auto source = ParseJsonId(selectionBinding.at("sourceId"), "sourceId");
                const auto anchor = ParseJsonId(selectionBinding.at("anchorSourceId"), "anchorSourceId");
                Require(selectionBinding.size() == 8 && source > 0 &&
                        source <= static_cast<uint64_t>((std::numeric_limits<int>::max)()) && anchor == source - 1 &&
                        expectedPose("expectedAnchorWorldFromFrame"),
                        "Causal selection replay requires a single source, its preceding anchor and the expected anchor pose");
                causalSelectionSource = static_cast<int>(source);
                causalSelectionAnchor = static_cast<int>(anchor);
                const auto current = std::find_if(manifest.frames.begin(), manifest.frames.end(), [&](const auto& frame) {
                    return frame.sourceId == causalSelectionSource;
                });
                Require(current != manifest.frames.end() && current != manifest.frames.begin() &&
                        std::prev(current)->sourceId == causalSelectionAnchor,
                        "Causal selection replay source and its preceding anchor must be present in the input");
            }
            selectionBindingSha256 = tracking_v3_go::HashFrozenInput(selectionReplayPath);
        }
        v3::TrackingFacade facade;
        auto octree = config.value.legacyOctreeOptions();
        // Both replay sources feed packed observations; neither provides an
        // organized reference image for legacy octree sampling.
        octree.fallbackCamera = {};
        std::map<int, json> priorComparisons;
        auto graphOptions = v3::TrackingV3ComponentGraph::makeOptions(config.value, octree);
        if (!selectionReplayPath.empty()) {
            graphOptions.pipelineOptions.keepPrimaryForSelectionReplay =
                [&](int frameId, const v3::TrackingAcceptedState& accepted,
                    const v3::TrackingPoseAttempt& primary, const v3::TrackingPoseAttempt& alternate) {
                    const bool firstComparison = primary.attemptKind == v3::attempt_kind::kPrimaryReference &&
                        selectionStatus == "comparison_not_reached";
                    const bool tsdfRetry = primary.attemptKind == v3::attempt_kind::kTsdfRetry &&
                        selectionStatus == "retained_validated_primary";
                    if ((!useCausalPrior && !oneShot) ||
                        frameId != (useCausalPrior ? causalSelectionSource : oneShot->spec().sourceId) ||
                        (!firstComparison && !tsdfRetry) ||
                        alternate.attemptKind != primary.attemptKind + v3::attempt_kind::kPriorHypothesisOffset) {
                        return false;
                    }
                    const bool boundPrior = useCausalPrior
                        ? adjacentPrior && adjacentPrior->offeredAt(frameId) && accepted.poseValid &&
                            accepted.frameId == causalSelectionAnchor &&
                            primary.initializerResult.value.selectedPriorSource == v3::MotionPriorSource::SurfaceCorrespondence &&
                            EncodePose(accepted.pose) == selectionBinding.at("expectedAnchorWorldFromFrame")
                        : oneShot->offered() && accepted.frameId == oneShot->spec().anchorId;
                    if (!boundPrior ||
                        EncodePose(primary.validationResult.value.pose) != selectionBinding.at("expectedPrimaryWorldFromFrame") ||
                        EncodePose(alternate.validationResult.value.pose) != selectionBinding.at("expectedAlternateWorldFromFrame")) {
                        selectionStatus = tsdfRetry ? "retry_candidates_differ" : "native_candidates_differ";
                        return false;
                    }
                    selectionStatus = "retained_validated_primary";
                    selectionRetainedPrimaryKinds.push_back(primary.attemptKind);
                    return true;
                };
        }
        if (!traceSources.empty()) {
            graphOptions.pipelineOptions.observeAlternatePriorComparison =
                [&](int frameId, const v3::TrackingAcceptedState& accepted,
                    const v3::TrackingPoseAttempt& primary, const v3::TrackingPoseAttempt& alternate,
                    v3::CandidatePreference preference) {
                if (traceSources.count(frameId)) {
                    priorComparisons[frameId].push_back({
                        {"anchorSourceId", accepted.frameId},
                        {"reason", PreferenceReasonName(preference.reason)},
                        {"alternateSelected", preference.prefersCandidate},
                        {"primary", EncodeComparedAttempt(primary, accepted)},
                        {"alternate", EncodeComparedAttempt(alternate, accepted)}});
                }
            };
        }
        v3::TrackingV3ComponentGraph graph(facade, std::move(graphOptions));
        Require(graph.validCudaConfiguration(), "Invalid CUDA backend configuration");
        v3::MotionPriorEstimator* motionPriorOverride = nullptr;
        auto oneShotSpec = priorPath.empty() || useAdjacentPrior || useCausalPrior ? std::optional<OneShotPrior>{} :
            std::optional<OneShotPrior>{ReadOneShotPrior(priorSpec, priorPath, manifestPath, configPath, manifest)};
        std::optional<std::vector<AdjacentPlaneBinding>> bindings;
        if (adjacentSpec != nullptr) {
            Require(fs::file_size(priorPath) <= 16384, "Adjacent XYZ prior requires a bounded specification");
            Require(adjacentSpec->at("kind") == "xyz_adjacent_plane_prior", "Invalid preceding adjacent XYZ prior");
            bindings = ReadAdjacentPlaneBindings(*adjacentSpec, manifestPath, configPath, manifest);
            Require(!oneShotSpec || bindings->back().sourceId < oneShotSpec->sourceId,
                    "The adjacent XYZ prior must end before the one-shot prior");
        }
        if (bindings || useCausalPrior) {
            adjacentPrior = std::make_unique<AdjacentPlaneMotionPrior>(
                std::move(bindings),
                tracking_v3_go::HashFrozenInput(priorPath), graph.options().fineAlignerOptions,
                graph.defaultMotionPrior(), facade.acceptedFrames());
            motionPriorOverride = adjacentPrior.get();
        }
        if (oneShotSpec) {
            auto& next = motionPriorOverride != nullptr ? *motionPriorOverride : graph.defaultMotionPrior();
            oneShot = std::make_unique<OneShotMotionPrior>(
                std::move(*oneShotSpec), next, facade.acceptedFrames());
            motionPriorOverride = oneShot.get();
        }
        if (following != priorSpec.end()) {
            Require(oneShot != nullptr, "Following one-shot prior requires the original one-shot prior");
            auto spec = ReadOneShotPrior(*following, priorPath, manifestPath, configPath, manifest);
            const auto& original = oneShot->spec();
            const int lastOriginalSource =
                original.continuation ? original.continuation->sourceId : original.sourceId;
            Require(spec.anchorId >= lastOriginalSource, "Following one-shot prior overlaps the original prior");
            followingOneShot = std::make_unique<OneShotMotionPrior>(
                std::move(spec), *oneShot, facade.acceptedFrames());
            motionPriorOverride = followingOneShot.get();
        }
        v3::CollectingTrackingMetricsSink metrics;
        v3::StreamingResultPublisher publisher;
        v3::OptimizationScheduler scheduler;
        const auto installed = graph.install(facade, metrics, publisher, scheduler, nullptr, &publisher, motionPriorOverride);
        Require(static_cast<bool>(installed), "Unable to install Tracking V3 pipeline: " + installed.error.reason);
        Require(facade.setOptimizationMode(v3::OptimizationMode::Mode00) == v3::TrackingStatusCode::Ok,
                "Unable to set optimization mode off");

        std::unique_ptr<RecoveryProbe> recoveryProbe;
        std::unique_ptr<AdjacentPlaneProbe> adjacentProbe;
        std::function<void(const v3::SurfaceFrame&)> inspect;
        if (!recoveryProbePath.empty()) {
            Require(priorPath.empty(), "Recovery probe cannot run with a prior override");
            Require(manifest.isRecordedXyz() && fs::file_size(recoveryProbePath) <= 16384,
                    "Replay probe requires a bounded recorded XYZ specification");
            auto spec = json::parse(ReadText(recoveryProbePath));
            if (spec.at("kind") == "xyz_adjacent_plane_probe") {
                adjacentProbe = std::make_unique<AdjacentPlaneProbe>(spec, recoveryProbePath, manifestPath,
                    configPath, manifest, graph.options().fineAlignerOptions);
                inspect = [&](const auto& frame) { adjacentProbe->observe(frame); };
            } else {
                recoveryProbe = std::make_unique<RecoveryProbe>(recoveryProbePath, std::move(spec),
                    manifestPath, configPath, manifest, facade.acceptedFrames(), graph, publisher,
                    facade.acceptedFrameCommitCoordinator(), scheduler);
                inspect = [&](const auto& frame) { recoveryProbe->observe(frame); };
            }
        }
        PackedReplaySource source(manifest, calibration, std::move(inspect));
        const auto result = v3::SourceDrivenTrackingRuntime{}.run(facade, source, graph.sessionComputeContext());

        const auto records = facade.acceptedFrames().committedRecords();
        std::map<int, const v3::AcceptedFrameRecord*> committed;
        for (const auto& record : records) {
            committed.emplace(record.frameId, &record);
        }
        std::map<int, const v3::TrackingFrameSummary*> decisions;
        for (const auto& summary : metrics.frameSummaries()) {
            decisions[summary.frameId] = &summary;
        }
        std::size_t read = 0, submitted = 0, accepted = 0;
        std::size_t worldPoses = 0, nonBootstrapWorldPoses = 0, nonBootstrapReadbackPoses = 0;
        std::size_t inputFramesCheckedForNormals = 0, inputFramesWithNormals = 0;
        std::size_t retainedFramesWithNormals = 0;
        std::size_t inputPoints = 0, retainedPoints = 0;
        for (auto& frame : source.reportFrames()) {
            const int sourceId = frame.at("sourceId").get<int>();
            const auto decision = decisions.find(sourceId);
            const auto record = committed.find(sourceId);
            const bool poseAccepted = decision != decisions.end() &&
                decision->second->event == v3::TrackingMetricsEvent::FrameAccepted;
            const bool hasWorldPose = record != committed.end() &&
                record->second->decision.poseValid && record->second->pose.allFinite();
            read += frame.at("inputStatus") == "read";
            submitted += frame.at("submitted").get<bool>();
            inputFramesCheckedForNormals += frame.contains("inputHasNormals");
            inputFramesWithNormals += frame.value("inputHasNormals", false);
            accepted += poseAccepted;
            worldPoses += hasWorldPose;
            inputPoints += frame.value("inputPoints", std::size_t{0});
            retainedPoints += frame.value("retainedPoints", std::size_t{0});
            frame["accepted"] = poseAccepted;
            frame["worldFromFrame"] = hasWorldPose ? EncodePose(record->second->pose) : json(nullptr);
            frame["trackingStatus"] = decision == decisions.end()
                ? json(nullptr) : json(v3::toString(decision->second->status));
            if (record != committed.end()) {
                const auto& retained = record->second->frame;
                const auto hash = PackedFingerprint(retained);
                frame["commitOrdinal"] = record->second->commitOrdinal;
                frame["committedPoseFingerprint"] = std::to_string(record->second->poseFingerprint);
                frame["committedPackedGeometryFnv1a64"] = hash;
                const bool retainedHasNormals = retained.storage().hasTensor(v3::SurfaceAttributeKey::Normals);
                frame["retainedHasNormals"] = retainedHasNormals;
                retainedFramesWithNormals += retainedHasNormals;
                const bool retainedObservationMatches = !hash.is_null() &&
                    hash == frame.at("packedGeometryFnv1a64") && retained.frameId() == sourceId &&
                    retained.source().burstId == frame.at("burstId").get<uint64_t>() &&
                    retained.source().calibrationReference == manifest.calibrationPath.u8string() &&
                    !retainedHasNormals;
                const bool bootstrap = record->second->mapRequest.bootstrapFrame;
                frame["bootstrapPose"] = bootstrap;
                frame["retainedObservationMatches"] = retainedObservationMatches;
                nonBootstrapWorldPoses += hasWorldPose && !bootstrap;
                nonBootstrapReadbackPoses += hasWorldPose && !bootstrap && retainedObservationMatches;
            }
            if (decision != decisions.end()) {
                frame["decisionReason"] = static_cast<int>(decision->second->decisionReason);
                frame["referenceSource"] = static_cast<int>(decision->second->referenceSource);
                frame["referenceSelectionKind"] = static_cast<int>(decision->second->referenceSelectionKind);
                frame["alignmentCorrespondenceCount"] = decision->second->correspondenceCount;
                frame["alignmentResidualMm"] = decision->second->residual;
            }
        }

        const auto &volume = graph.trackingReferenceOctreeMap().stats();
        const auto &outputVolume = graph.legacyOctreeMap().stats();
        const auto &cudaVolume = graph.cudaTsdfState().stats();
        json report = {{"schemaVersion", 1}, {"inputKind", manifest.inputKind},
            {"xyzDomain", manifest.xyzDomain}, {"uvDomain", manifest.uvDomain},
            {"manifest", fs::canonical(manifestPath).u8string()}, {"calibration", manifest.calibrationPath.u8string()},
            {"config", fs::canonical(configPath).u8string()}, {"configDigest", config.value.digest()},
            {"imageSizeWh", {calibration.imageSize.width, calibration.imageSize.height}},
            {"backend", graph.gpuSessionSelected() ? "cuda" : "cpu"},
            {"inputNormals", inputFramesWithNormals != 0},
            {"inputFramesCheckedForNormals", inputFramesCheckedForNormals},
            {"inputFramesWithNormals", inputFramesWithNormals},
            {"retainedFramesWithNormals", retainedFramesWithNormals},
            {"runtimeStatus", v3::toString(result.code)},
            {"runtimeReason", result.error.reason}, {"manifestFrames", manifest.frames.size()},
            {"readFrames", read}, {"submittedFrames", submitted},
            {"acceptedFrames", accepted}, {"committedFrames", records.size()}, {"worldPoses", worldPoses},
            {"nonBootstrapWorldPoses", nonBootstrapWorldPoses},
            {"nonBootstrapReadbackPoses", nonBootstrapReadbackPoses},
            {"inputPoints", inputPoints}, {"retainedPoints", retainedPoints},
            {"pointMapIntegratedFrames", graph.pointMap().integratedFrameCount()},
            {"pointMapVertices", graph.pointMap().vertexCount()},
            {"trackingReferenceTsdfIntegratedFrames", volume.integratedFrameCount},
            {"trackingReferenceTsdfAcceptedInputPoints", volume.acceptedInputPointCount},
            {"legacyOutputTsdfIntegratedFrames", outputVolume.integratedFrameCount},
            {"cudaTsdfIntegrationAttempts", cudaVolume.integrationAttemptCount},
            {"cudaTsdfIntegrationSuccesses", cudaVolume.integrationSuccessCount},
            {"cudaTsdfIntegratedPoints", cudaVolume.integratedPointCount},
            {"frames", std::move(source.reportFrames())}};
        if (manifest.isRecordedXyz()) {
            report["archiveBurstIdPolicy"] = "source_id_surrogate";
            report["archiveEventIdPolicy"] = "zero_unavailable";
        }
        if (!traceSources.empty()) {
            report["sourceTrace"] = EncodeSourceTrace(traceSources, decisions, committed,
                graph.fineAligner().frameDiagnostics(), priorComparisons);
        }
        if (recoveryProbe) {
            report["recoveryProbe"] = recoveryProbe->report();
        }
        if (adjacentProbe) {
            report["adjacentPlaneProbe"] = adjacentProbe->report();
        }
        if (adjacentPrior) {
            report["adjacentPlanePrior"] = adjacentPrior->report();
        }
        if (oneShot) {
            const auto found = decisions.find(oneShot->spec().sourceId);
            auto diagnostic = oneShot->report(graph.fineAligner().frameDiagnostics());
            if (found != decisions.end()) {
                const auto& d = *found->second;
                diagnostic["decision"] = {{"primaryType", static_cast<int>(d.primaryAttemptDecisionType)},
                    {"primaryReason", static_cast<int>(d.primaryAttemptDecisionReason)},
                    {"preRelocType", static_cast<int>(d.preRelocDecisionType)},
                    {"preRelocReason", static_cast<int>(d.preRelocDecisionReason)}, {"priorSource", static_cast<int>(d.priorSource)},
                    {"finalAttemptKind", d.finalAttemptKind}, {"statePromotionDeferred", d.statePromotionDeferred},
                    {"selectedAlignmentCandidateSource", d.selectedAlignmentCandidateSource},
                    {"relocAttempted", d.relocAttempted}, {"relocAccepted", d.relocAccepted},
                    {"acceptedRecordCommitted", d.acceptedRecordCommitted},
                    {"selectedAlignmentStepMm", d.selectedAlignmentCandidateStepFromLastAcceptedMm},
                    {"selectedAlignmentStepRad", d.selectedAlignmentCandidateStepFromLastAcceptedRad}};
            }
            report["oneShotPrior"] = std::move(diagnostic);
        }
        if (followingOneShot) {
            report["followingOneShotPrior"] = followingOneShot->report(graph.fineAligner().frameDiagnostics());
        }
        if (!selectionReplayPath.empty()) {
            const int sourceId = useCausalPrior ? causalSelectionSource : oneShot->spec().sourceId;
            const auto readback = committed.find(sourceId);
            report["selectionReplay"] = {
                {"bindingSha256", selectionBindingSha256}, {"sourceId", sourceId},
                {"status", selectionStatus}, {"counterfactualOnly", true},
                {"retainedPrimaryAttemptKinds", selectionRetainedPrimaryKinds},
                {"committedExpectedPrimary", readback != committed.end() &&
                    EncodePose(readback->second->pose) == selectionBinding.at("expectedPrimaryWorldFromFrame")}};
        }
        std::ofstream output(reportPath);
        output << report.dump(2) << '\n';
        output.close();
        Require(static_cast<bool>(output), "Unable to write " + reportPath.u8string());
        std::cout << "Tracking V3 sparse replay: " << manifest.inputKind << ", submitted=" << submitted
                  << ", accepted=" << accepted << ", worldPoses=" << worldPoses
                  << ", nonBootstrapReadbackPoses=" << nonBootstrapReadbackPoses << '\n';
        return result ? 0 : 3;
    } catch (const std::exception& e) {
        std::cerr << "SlamSample --sparse-replay: " << e.what() << '\n';
        return 2;
    }
}

} // namespace tracking_v3_sparse
