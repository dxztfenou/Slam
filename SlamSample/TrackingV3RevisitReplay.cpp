#include "TrackingV3RevisitReplay.h"

#include "TrackingV3/Optimization/RevisitSubmaps.h"
#include "TrackingV3/Optimization/SubmapRevisitVerifier.h"
#include "TrackingV3/Optimization/FcgfRevisitProposer.h"
#include "TrackingV3/Fcgf/FcgfJson.h"
#include "TrackingV3/Surface/SparseFrameInput.h"
#include "json.hpp"

#include <Eigen/Geometry>
#include <Eigen/LU>
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>

#include <cmath>
#include <chrono>
#include <cstdio>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <iterator>
#include <limits>
#include <map>
#include <memory>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace tracking_v3_go {
std::string HashFrozenInput(const std::filesystem::path& path);
}

namespace tracking_v3_revisit {
namespace {

namespace fs = std::filesystem;
namespace v3 = aidite::slam::tracking_v3;
using json = nlohmann::json;

void Require(bool condition, const std::string& message)
{
    if (!condition) {
        throw std::invalid_argument(message);
    }
}

std::string ReadText(const fs::path& path)
{
    std::ifstream input(path, std::ios::binary);
    Require(static_cast<bool>(input), "Cannot read " + path.u8string());
    return {std::istreambuf_iterator<char>(input), {}};
}

fs::path InputPath(const fs::path& owner, const json& field)
{
    const auto name = field.get<std::string>();
    Require(!name.empty(), "Empty frozen input path");
    return fs::canonical(owner.parent_path() / fs::u8path(name));
}

std::string VerifyHash(const fs::path& path, const json& expected)
{
    const auto hash = tracking_v3_go::HashFrozenInput(path);
    Require(hash == expected, "SHA256 mismatch: " + path.u8string());
    return hash;
}

std::uint64_t ReadUnsigned(const json& field)
{
    if (field.is_number_unsigned()) {
        return field.get<std::uint64_t>();
    }
    if (field.is_number_integer()) {
        const auto value = field.get<std::int64_t>();
        if (value >= 0) {
            return static_cast<std::uint64_t>(value);
        }
    }
    throw std::invalid_argument("Expected a nonnegative integer in frozen input");
}

int ReadSourceId(const json& field)
{
    const auto value = ReadUnsigned(field);
    Require(value <= static_cast<std::uint64_t>((std::numeric_limits<int>::max)()),
            "Source ID exceeds the supported integer range");
    return static_cast<int>(value);
}

int SourceId(const json& row)
{
    return ReadSourceId(row.at("sourceId"));
}

std::vector<int> ReadWindowStarts(const json& manifest)
{
    const auto field = manifest.find("submapStartSourceIds");
    if (field == manifest.end()) return {};
    Require(field->is_array() && !field->empty(), "Expected a nonempty array of explicit submap start source IDs");
    std::vector<int> starts;
    starts.reserve(field->size());
    for (const auto& value : *field) {
        starts.push_back(ReadSourceId(value));
    }
    return starts;
}

template<typename Scalar = float>
Eigen::Matrix<Scalar, 4, 4> ReadPose(const json& matrix)
{
    Require(matrix.is_array() && matrix.size() == 4, "Expected four rows in frozen pose");
    Eigen::Matrix<Scalar, 4, 4> pose;
    for (int row = 0; row < 4; ++row) {
        const auto& values = matrix.at(row);
        Require(values.is_array() && values.size() == 4, "Expected four columns in frozen pose");
        for (int col = 0; col < 4; ++col) {
            const auto& value = values.at(col);
            Require(value.is_number(), "Frozen pose element is not numeric");
            const auto number = value.get<double>();
            Require(std::isfinite(number) && std::abs(number) <= (std::numeric_limits<Scalar>::max)(),
                    "Frozen pose element is outside the supported finite range");
            pose(row, col) = static_cast<Scalar>(number);
        }
    }
    return pose;
}

struct ProposalInput {
    std::string sha256;
    std::vector<v3::RevisitGeometryProposal> rows;
};

ProposalInput ReadProposals(const fs::path& path, const std::string& frozenSha256)
{
    constexpr std::uintmax_t maxBytes = 1024 * 1024;
    constexpr std::size_t maxRows = 512;
    Require(!path.empty() && fs::is_regular_file(path), "Expected a regular proposal manifest file");
    const auto bytes = fs::file_size(path);
    const auto timestamp = fs::last_write_time(path);
    Require(bytes > 0 && bytes <= maxBytes, "Proposal manifest must be between 1 byte and 1 MiB");
    std::ifstream input(path, std::ios::binary);
    Require(static_cast<bool>(input), "Cannot read proposal manifest: " + path.u8string());
    std::string text(static_cast<std::size_t>(bytes), '\0');
    Require(input.read(text.data(), static_cast<std::streamsize>(text.size())) &&
            input.peek() == std::char_traits<char>::eof() && !input.bad(),
            "Proposal manifest changed or could not be read");

    ProposalInput result;
    result.sha256 = tracking_v3_go::HashFrozenInput(path);
    Require(fs::file_size(path) == bytes && fs::last_write_time(path) == timestamp,
            "Proposal manifest changed while being read");
    const auto manifest = json::parse(text);
    Require(ReadUnsigned(manifest.at("schemaVersion")) == 1 &&
            manifest.at("kind") == "tracking-v3-xyz-revisit-proposals",
            "Expected a schema 1 XYZ revisit proposal manifest");
    Require(manifest.at("frozenManifestSha256") == frozenSha256,
            "Proposal manifest does not match the frozen input SHA256");
    const auto& rows = manifest.at("proposals");
    Require(rows.is_array() && rows.size() <= maxRows, "Expected at most 512 proposal rows");

    std::set<std::pair<int, int>> pairs;
    std::set<std::pair<int, std::size_t>> ranks;
    result.rows.reserve(rows.size());
    for (const auto& row : rows) {
        v3::RevisitGeometryProposal proposal;
        proposal.anchorSourceId = ReadSourceId(row.at("anchorSourceId"));
        proposal.currentSourceId = ReadSourceId(row.at("currentSourceId"));
        Require(proposal.anchorSourceId < proposal.currentSourceId &&
                proposal.anchorSourceId % 2 == 0 && proposal.currentSourceId % 2 == 0,
                "Proposal must reference distinct even source IDs in capture order");
        const auto rank = ReadUnsigned(row.at("rank"));
        Require(rank >= 1 && rank <= 4, "Proposal rank must be in 1..4");
        proposal.rank = static_cast<std::size_t>(rank);
        Require(pairs.emplace(proposal.anchorSourceId, proposal.currentSourceId).second,
                "Duplicate proposal source pair");
        Require(ranks.emplace(proposal.currentSourceId, proposal.rank).second,
                "Duplicate proposal rank for the current source ID");
        proposal.anchorFrameFromCurrentFrame = ReadPose<double>(row.at("anchorFrameFromCurrentFrame"));
        const auto& pose = proposal.anchorFrameFromCurrentFrame;
        const Eigen::Matrix3d rotation = pose.block<3, 3>(0, 0);
        Require((pose.row(3) - Eigen::RowVector4d(0.0, 0.0, 0.0, 1.0)).cwiseAbs().maxCoeff() <= 1.e-8 &&
                (rotation.transpose() * rotation - Eigen::Matrix3d::Identity()).cwiseAbs().maxCoeff() <= 1.e-6 &&
                std::abs(rotation.determinant() - 1.0) <= 1.e-6,
                "Proposal must specify a proper rigid camera-to-camera transform");
        result.rows.push_back(std::move(proposal));
    }
    return result;
}

cv::Size ReadImageSize(const json& report, const fs::path& calibration)
{
    const cv::FileStorage yaml(ReadText(calibration), cv::FileStorage::READ | cv::FileStorage::MEMORY);
    Require(yaml.isOpened(), "Cannot open frozen calibration");
    const auto rectifiedSize = yaml["rectified_image_size"];
    Require(rectifiedSize.isSeq() && rectifiedSize.size() == 2 &&
            rectifiedSize[0].isInt() && rectifiedSize[1].isInt(),
            "Calibration must declare rectified_image_size");
    const cv::Size size(static_cast<int>(rectifiedSize[0]), static_cast<int>(rectifiedSize[1]));
    Require(size.width > 0 && size.height > 0 && report.at("imageSizeWh") == json::array({size.width, size.height}),
            "Calibration and replay rectified sizes differ");
    return size;
}

std::string PackedFingerprint(const v3::SurfaceView& view)
{
    std::uint64_t hash = 14695981039346656037ULL;
    for (const auto key : {v3::SurfaceAttributeKey::Positions, v3::SurfaceAttributeKey::Uv,
                           v3::SurfaceAttributeKey::EventIds, v3::SurfaceAttributeKey::InputIndices}) {
        const auto tensor = view.tensor(key);
        Require(tensor && tensor.value->data(), "A rebuilt packed fingerprint tensor is missing");
        const auto* bytes = static_cast<const unsigned char*>(tensor.value->data());
        for (std::size_t j = 0; j < tensor.value->byteSize(); ++j) {
            hash ^= bytes[j];
            hash *= 1099511628211ULL;
        }
    }
    return std::to_string(hash);
}

v3::RevisitFrame LoadFrame(const json& row, const fs::path& xyz, const fs::path& calibration,
                           cv::Size imageSize, std::size_t expectedPoints)
{
    const int source = SourceId(row);
    const auto ordinal = ReadUnsigned(row.at("commitOrdinal"));
    Require(row.at("submitted") == true && row.at("inputStatus") == "read" &&
            row.at("inputHasNormals") == false && row.at("retainedHasNormals") == false &&
            row.at("retainedObservationMatches") == true &&
            ReadUnsigned(row.at("burstId")) == static_cast<std::uint64_t>(source),
            "Expected a committed archive observation without source normals: " + std::to_string(source));
    const auto data = cv::imread(xyz.string(), cv::IMREAD_UNCHANGED);
    Require(!data.empty() && data.type() == CV_32FC3 && data.size() == imageSize,
            "Cannot read matching float32 XYZ EXR: " + xyz.u8string());
    Require(data.total() == ReadUnsigned(row.at("inputPoints")), "Frozen raster length mismatch");

    std::vector<v3::SparsePoint> packed;
    packed.reserve(data.total());
    for (int y = 0; y < data.rows; ++y) {
        const auto* points = data.ptr<cv::Vec3f>(y);
        for (int x = 0; x < data.cols; ++x) {
            const auto& point = points[x];
            packed.push_back({point[0], point[1], point[2], static_cast<float>(x), static_cast<float>(y), 0});
        }
    }
    const v3::SparseFrameInput input{packed.data(), packed.size(), source,
                                    static_cast<std::uint64_t>(source), calibration.u8string(), false};
    const auto rebuilt = v3::buildSparseSurfaceFrame(input);
    Require(rebuilt && rebuilt.value.stats.retainedPoints == expectedPoints &&
            rebuilt.value.stats.retainedPoints == ReadUnsigned(row.at("retainedPoints")),
            "Frozen retained XYZ count mismatch: " + std::to_string(source));
    const auto view = rebuilt.value.frame.view(v3::FrameResidency::HostOnly);
    const auto fingerprint = PackedFingerprint(view);
    Require(!view.hasAttribute(v3::SurfaceAttributeKey::Normals) &&
            fingerprint == row.at("packedGeometryFnv1a64") &&
            fingerprint == row.at("committedPackedGeometryFnv1a64"),
            "Frozen packed XYZ/UV/ID fingerprint mismatch: " + std::to_string(source));
    const auto positions = view.tensor(v3::SurfaceAttributeKey::Positions);
    Require(positions && positions.value->scalarType() == v3::SurfaceScalarType::Float32 &&
            positions.value->rank() == 2 && positions.value->dim(1) == 3 &&
            positions.value->elementCount() == expectedPoints * 3,
            "Rebuilt archive does not contain packed float32 XYZ");

    v3::RevisitFrame frame;
    frame.sourceId = source;
    frame.commitOrdinal = ordinal;
    frame.worldFromFrame = ReadPose(row.at("worldFromFrame"));
    frame.points.reserve(expectedPoints);
    const auto* xyzData = static_cast<const float*>(positions.value->data());
    for (std::size_t idx = 0; idx < expectedPoints; ++idx) {
        frame.points.emplace_back(xyzData[3 * idx], xyzData[3 * idx + 1], xyzData[3 * idx + 2]);
    }
    return frame;
}

json Value(double value)
{
    return std::isfinite(value) ? json(value) : json(nullptr);
}

template<typename Derived>
json Matrix(const Eigen::MatrixBase<Derived>& matrix)
{
    auto rows = json::array();
    for (Eigen::Index row = 0; row < matrix.rows(); ++row) {
        auto columns = json::array();
        for (Eigen::Index col = 0; col < matrix.cols(); ++col) {
            columns.push_back(Value(matrix(row, col)));
        }
        rows.push_back(std::move(columns));
    }
    return rows;
}

json Direction(const v3::RevisitDirectionStats& stats)
{
    return {{"samples", stats.samples}, {"correspondences", stats.correspondences},
            {"coverage", Value(stats.coverage)}, {"p95MatchedMm", Value(stats.p95MatchedMm)},
            {"spanMajorMm", Value(stats.spanMajorMm)}, {"spanMinorMm", Value(stats.spanMinorMm)}};
}

json Submap(const v3::RevisitSubmap& submap,
            const std::map<int, int>& frameIdOfSource,
            const std::map<int, std::array<double, 16>>& rawPoseOfSource)
{
    auto members = json::array();
    for (const auto& member : submap.members) {
        json m{{"sourceId", member.sourceId}, {"commitOrdinal", member.commitOrdinal},
               {"submapFromFrame", Matrix(member.submapFromFrame)}, {"holdout", member.holdout}};
        const auto fidIt = frameIdOfSource.find(member.sourceId);
        if (fidIt != frameIdOfSource.end()) {
            m["frameId"] = fidIt->second;
        }
        const auto rawIt = rawPoseOfSource.find(member.sourceId);
        if (rawIt != rawPoseOfSource.end()) {
            m["rawOriginalPose"] = rawIt->second;
        }
        members.push_back(std::move(m));
    }
    Eigen::Vector3d focus = Eigen::Vector3d(0.0, 0.0, 50.0);
    if (!submap.fitPoints.empty()) {
        focus.setZero();
        for (const auto& p : submap.fitPoints) focus += p.cast<double>();
        focus /= static_cast<double>(submap.fitPoints.size());
    }
    return {{"id", submap.id}, {"worldFromSubmap", Matrix(submap.worldFromSubmap)},
            {"surfaceFocusMm", {Value(focus.x()), Value(focus.y()), Value(focus.z())}},
            {"fitPoints", submap.fitPoints.size()}, {"holdoutPoints", submap.holdoutPoints.size()},
            {"members", std::move(members)}};
}

json Candidate(const v3::RevisitCandidateResult& candidate)
{
    auto eigenvalues = json::array();
    for (Eigen::Index i = 0; i < candidate.observabilityEigenvalues.size(); ++i) {
        eigenvalues.push_back(Value(candidate.observabilityEigenvalues(i)));
    }
    return {{"anchorId", candidate.anchorId}, {"currentId", candidate.currentId}, {"rank", candidate.rank},
            {"seedSource", candidate.seedSource},
            {"coarseOverlap", Value(candidate.coarseOverlap)}, {"accepted", candidate.accepted},
            {"admittedFactor", candidate.admittedFactor},
            {"reason", candidate.reason},
            {"chronologyStatus", candidate.chronologyStatus},
            {"interveningWindows", candidate.interveningWindows},
            {"jointlyVisibleWindows", candidate.jointlyVisibleWindows},
            {"awayObservedWindows", candidate.awayObservedWindows},
            {"maxInterveningExcursionMm", Value(candidate.maxInterveningExcursionMm)},
            {"maxInterveningExcursionDeg", Value(candidate.maxInterveningExcursionDeg)},
            {"anchorFromCurrent", candidate.accepted ? Matrix(candidate.anchorFromCurrent) : json(nullptr)},
            {"diagnosticFitAnchorFromCurrent", candidate.fitAvailable ? Matrix(candidate.anchorFromCurrent) : json(nullptr)},
            {"predictedAnchorFromCurrent", Matrix(candidate.predictedAnchorFromCurrent)},
            {"forward", Direction(candidate.forward)}, {"reverse", Direction(candidate.reverse)},
            {"predictedForward", Direction(candidate.predictedForward)},
            {"predictedReverse", Direction(candidate.predictedReverse)},
            {"commonFitSupport", candidate.fitAvailable ? json{
                {"pairedFitSites", candidate.commonSupport.fitPairedSites},
                {"footprintRadiusMm", 0.75}, {"forward", Direction(candidate.commonSupport.forward)},
                {"reverse", Direction(candidate.commonSupport.reverse)}} : json(nullptr)},
            {"cycleAtTargetMm", Value(candidate.cycleAtTargetMm)}, {"cycleAngleDeg", Value(candidate.cycleAngleDeg)},
            {"observableDof", candidate.observableDof},
            {"information", candidate.accepted ? Matrix(candidate.information) : json(nullptr)},
            {"observabilityEigenvalues", std::move(eigenvalues)}};
}

void WriteNewReport(const fs::path& path, const json& report)
{
    const auto text = report.dump(2) + '\n';
#ifdef _WIN32
    std::FILE* file = nullptr;
    if (_wfopen_s(&file, path.c_str(), L"wbx") != 0) {
        file = nullptr;
    }
#else
    std::FILE* file = std::fopen(path.c_str(), "wbx");
#endif
    std::unique_ptr<std::FILE, decltype(&std::fclose)> output(file, &std::fclose);
    Require(output != nullptr, "Cannot create new report (existing files are not overwritten): " + path.u8string());
    Require(std::fwrite(text.data(), 1, text.size(), output.get()) == text.size() &&
            std::fflush(output.get()) == 0, "Cannot write report: " + path.u8string());
}

} // namespace

int Run(const fs::path& frozenManifest, const fs::path& outputReport,
        const std::optional<fs::path>& proposalManifest, bool useFcgf,
        const std::optional<fs::path>& algorithmConfig)
{
    try {
        Require(!outputReport.empty() && fs::symlink_status(outputReport).type() == fs::file_type::not_found,
                "Use a new report path; existing paths are not overwritten");
        const auto frozen = fs::canonical(frozenManifest);
        const auto manifestHash = tracking_v3_go::HashFrozenInput(frozen);
        const auto manifest = json::parse(ReadText(frozen));
        Require(manifest.at("schemaVersion") == 1, "Expected a schema 1 frozen manifest");
        const auto kind = manifest.at("kind").get<std::string>();
        Require(kind == "tracking-v3-revisit-input" || kind == "tracking-v3-go-freeze",
                "Expected tracking-v3-revisit-input or tracking-v3-go-freeze manifest");
        const auto windowStarts = ReadWindowStarts(manifest);
        const auto proposals = proposalManifest
            ? std::optional<ProposalInput>(ReadProposals(*proposalManifest, manifestHash))
            : std::nullopt;

        std::string reportHash, auditHash, calibrationHash;
        std::vector<v3::RevisitFrame> accepted;
        std::map<int, int> frameIdOfSource;
        std::map<int, std::array<double, 16>> rawPoseOfSource;
        const bool fromGoFreeze = (kind == "tracking-v3-go-freeze");

        if (!fromGoFreeze) {
            const auto replayPath = InputPath(frozen, manifest.at("replayReport"));
            const auto auditPath = InputPath(frozen, manifest.at("sourceAudit"));
            reportHash = VerifyHash(replayPath, manifest.at("replayReportSha256"));
            auditHash = VerifyHash(auditPath, manifest.at("sourceAuditSha256"));
            const auto report = json::parse(ReadText(replayPath));
            const auto audit = json::parse(ReadText(auditPath));
            Require(report.at("schemaVersion") == 1 && report.at("inputKind") == "recorded_xyz_sequence" &&
                    report.at("runtimeStatus") == "Ok" && report.at("inputNormals") == false &&
                    report.at("inputFramesWithNormals") == 0 && report.at("retainedFramesWithNormals") == 0 &&
                    report.at("xyzDomain") == "rectified_left_camera_mm" && report.at("uvDomain") == "rectified_left_pixels" &&
                    report.at("archiveBurstIdPolicy") == "source_id_surrogate" &&
                    report.at("archiveEventIdPolicy") == "zero_unavailable" && audit.at("readsOnly") == "0.exr",
                    "Frozen replay must come from the XYZ-only archive ingress");
            const auto calibration = InputPath(auditPath, audit.at("calibration"));
            Require(fs::equivalent(calibration, InputPath(replayPath, report.at("calibration"))),
                    "Replay and source audit refer to different calibration files");
            calibrationHash = VerifyHash(calibration, audit.at("calibrationSha256"));
            const auto imageSize = ReadImageSize(report, calibration);

            std::map<int, const json*> entries;
            const auto& auditFrames = audit.at("frames");
            const auto& replayFrames = report.at("frames");
            Require(auditFrames.is_array() && replayFrames.is_array() &&
                    replayFrames.size() == ReadUnsigned(report.at("manifestFrames")), "Invalid frozen frame lists");
            for (const auto& entry : auditFrames) {
                Require(entries.emplace(SourceId(entry), &entry).second, "Duplicate source ID in the audit");
            }
            int lastSource = -1;
            for (const auto& row : replayFrames) {
                const auto source = SourceId(row);
                Require(source > lastSource && row.at("accepted").is_boolean(), "Invalid ordering in frozen replay report");
                lastSource = source;
                if (row.at("accepted") == false) {
                    continue;
                }
                const auto it = entries.find(source);
                Require(it != entries.end(), "Frozen source is missing from audit: " + std::to_string(source));
                const auto& entry = *it->second;
                const auto xyz = InputPath(auditPath, entry.at("xyz"));
                Require(xyz.filename() == "0.exr" && xyz.parent_path().filename() == std::to_string(source),
                        "Expected source-specific 0.exr; normal files are not replay inputs");
                Require(fs::equivalent(xyz, InputPath(replayPath, row.at("xyz"))), "Frozen XYZ path mismatch");
                VerifyHash(xyz, entry.at("sha256"));
                const auto sampleCount = ReadUnsigned(entry.at("validPositiveZ"));
                Require(sampleCount <= (std::numeric_limits<std::size_t>::max)() / 3,
                        "Frozen packed point count exceeds the supported range");
                accepted.push_back(LoadFrame(row, xyz, calibration, imageSize, static_cast<std::size_t>(sampleCount)));
            }
            Require(!accepted.empty() && accepted.size() == ReadUnsigned(report.at("acceptedFrames")) &&
                    accepted.size() == ReadUnsigned(report.at("committedFrames")) &&
                    accepted.size() == ReadUnsigned(report.at("worldPoses")), "Frozen acceptance counts disagree");
        } else {
            // 直接读取 v3-go-freeze 真实旧数据轨迹，并仅从各源帧 0.exr 提取无源法向 packed XYZ
            const auto calibRel = manifest.at("calibration").get<std::string>();
            const auto calibration = InputPath(frozen, manifest.at("calibration"));
            calibrationHash = VerifyHash(calibration, manifest.at("files").at(calibRel).at("sha256"));
            const cv::FileStorage yaml(ReadText(calibration), cv::FileStorage::READ | cv::FileStorage::MEMORY);
            Require(yaml.isOpened(), "Cannot open frozen calibration");
            const auto rectifiedSize = yaml["rectified_image_size"];
            Require(rectifiedSize.isSeq() && rectifiedSize.size() == 2 &&
                    rectifiedSize[0].isInt() && rectifiedSize[1].isInt(),
                    "Calibration must declare rectified_image_size");
            const cv::Size imageSize(static_cast<int>(rectifiedSize[0]), static_cast<int>(rectifiedSize[1]));
            const auto caseDir = fs::canonical(fs::u8path(manifest.at("caseDirectory").get<std::string>()));

            int lastSource = -1;
            for (const auto& row : manifest.at("frames")) {
                const int source = ReadSourceId(row.at("sourceIndex"));
                Require(source > lastSource && row.at("accepted").is_boolean(), "Invalid frame ordering in go-freeze manifest");
                lastSource = source;
                if (!row.at("accepted").get<bool>()) continue;
                const int frameId = ReadSourceId(row.at("frameId"));
                const auto ordinal = ReadUnsigned(row.at("commitOrdinal"));
                const auto flatPose = row.at("originalPose").get<std::array<double, 16>>();
                Eigen::Matrix4f worldFromFrame;
                for (int r = 0; r < 4; ++r) {
                    for (int c = 0; c < 4; ++c) {
                        worldFromFrame(r, c) = static_cast<float>(flatPose[4 * r + c]);
                    }
                }
                const auto xyz = caseDir / std::to_string(source) / "0.exr";
                const auto data = cv::imread(xyz.string(), cv::IMREAD_UNCHANGED);
                Require(!data.empty() && data.type() == CV_32FC3 && data.size() == imageSize,
                        "Cannot read matching float32 XYZ EXR: " + xyz.u8string());
                std::vector<v3::SparsePoint> packed;
                packed.reserve(data.total());
                for (int y = 0; y < data.rows; ++y) {
                    const auto* points = data.ptr<cv::Vec3f>(y);
                    for (int x = 0; x < data.cols; ++x) {
                        const auto& pt = points[x];
                        packed.push_back({pt[0], pt[1], pt[2], static_cast<float>(x), static_cast<float>(y), 0});
                    }
                }
                const v3::SparseFrameInput input{packed.data(), packed.size(), source,
                                                 static_cast<std::uint64_t>(source), calibration.u8string(), false};
                const auto rebuilt = v3::buildSparseSurfaceFrame(input);
                Require(static_cast<bool>(rebuilt), "Failed to rebuild packed XYZ frame: " + std::to_string(source));
                const auto view = rebuilt.value.frame.view(v3::FrameResidency::HostOnly);
                Require(!view.hasAttribute(v3::SurfaceAttributeKey::Normals), "Unexpected normals in rebuilt packed frame");
                const auto positions = view.tensor(v3::SurfaceAttributeKey::Positions);
                const std::size_t nPts = rebuilt.value.stats.retainedPoints;
                Require(positions && positions.value->elementCount() == nPts * 3, "Invalid packed XYZ element count");

                v3::RevisitFrame frame;
                frame.sourceId = source;
                frame.commitOrdinal = ordinal;
                frame.worldFromFrame = worldFromFrame;
                frame.points.reserve(nPts);
                const auto* xyzData = static_cast<const float*>(positions.value->data());
                for (std::size_t idx = 0; idx < nPts; ++idx) {
                    frame.points.emplace_back(xyzData[3 * idx], xyzData[3 * idx + 1], xyzData[3 * idx + 2]);
                }
                accepted.push_back(std::move(frame));
                frameIdOfSource.emplace(source, frameId);
                rawPoseOfSource.emplace(source, flatPose);
            }
            Require(!accepted.empty() && accepted.size() == ReadUnsigned(manifest.at("acceptedFrames")),
                    "Accepted frame count mismatch in go-freeze manifest");
        }

        const auto submaps = v3::sealRevisitSubmaps(accepted, 8U, 0.45, windowStarts);
        using Clock = std::chrono::steady_clock;
        const auto beginRecall = Clock::now();
        v3::FcgfRevisitProposals fcgf;
        if (useFcgf) {
            v3::FcgfOptions options;
            if (algorithmConfig) {
                const auto config = json::parse(ReadText(*algorithmConfig));
                options = v3::readFcgfOptions(config.at("trackingV3").at("revisitFcgf"), options);
            }
            fcgf = v3::proposeFcgfRevisits(submaps, options);
        }
        const auto beginVerification = Clock::now();
        auto candidates = proposals ? v3::evaluateRevisitProposals(submaps, proposals->rows)
            : fcgf.available ? v3::evaluateRevisitProposals(submaps, fcgf.proposals)
                             : v3::evaluateRevisitCandidates(submaps);
        const auto verificationTime = Clock::now() - beginVerification;
        if (fcgf.available) {
            for (auto& candidate : candidates) candidate.seedSource = "fcgf_vlad_fgr";
        }
        Require(!proposals || candidates.size() == proposals->rows.size(),
                "Proposal verifier did not return one result per input row");
        auto windows = json::array();
        for (const auto& submap : submaps) {
            windows.push_back(Submap(submap, frameIdOfSource, rawPoseOfSource));
        }
        auto results = json::array();
        std::size_t acceptedCount = 0;
        // 按 (anchorId, currentId) 对准入回环因子去重，保留共视与排序最优的独立因子
        std::map<std::pair<int, int>, std::size_t> bestAdmittedByPair;
        for (std::size_t index = 0; index < candidates.size(); ++index) {
            const auto& candidate = candidates[index];
            acceptedCount += candidate.accepted ? 1U : 0U;
            if (candidate.admittedFactor && candidate.anchorId >= 0 && candidate.currentId >= 0) {
                const std::pair<int, int> key{candidate.anchorId, candidate.currentId};
                const auto it = bestAdmittedByPair.find(key);
                if (it == bestAdmittedByPair.end()) {
                    bestAdmittedByPair.emplace(key, index);
                } else {
                    const auto& prev = candidates[it->second];
                    if (candidate.commonSupport.fitPairedSites > prev.commonSupport.fitPairedSites ||
                        (candidate.commonSupport.fitPairedSites == prev.commonSupport.fitPairedSites &&
                         candidate.rank < prev.rank)) {
                        it->second = index;
                    }
                }
            }
            auto result = Candidate(candidate);
            if (proposals) {
                const auto& proposal = proposals->rows[index];
                result["anchorSourceId"] = proposal.anchorSourceId;
                result["currentSourceId"] = proposal.currentSourceId;
                result["anchorFrameFromCurrentFrame"] = Matrix(proposal.anchorFrameFromCurrentFrame);
                if (candidate.anchorId < 0 || candidate.currentId < 0) {
                    result["predictedAnchorFromCurrent"] = nullptr;
                }
            }
            results.push_back(std::move(result));
        }

        auto admittedFactors = json::array();
        for (const auto& [pairKey, candIndex] : bestAdmittedByPair) {
            (void)pairKey;
            const auto& c = candidates[candIndex];
            const auto& anchorSubmap = submaps.at(static_cast<std::size_t>(c.anchorId));
            const auto& currentSubmap = submaps.at(static_cast<std::size_t>(c.currentId));
            Eigen::Vector3d focusCurrent = Eigen::Vector3d::Zero();
            for (const auto& p : currentSubmap.fitPoints) focusCurrent += p.cast<double>();
            focusCurrent /= static_cast<double>(currentSubmap.fitPoints.size());

            const Eigen::Isometry3d predPose(c.predictedAnchorFromCurrent);
            const Eigen::Isometry3d measPose(c.anchorFromCurrent);
            const double closureAtTargetMm = (measPose * focusCurrent - predPose * focusCurrent).norm();
            const double closureAngleDeg = Eigen::AngleAxisd(
                predPose.linear().transpose() * measPose.linear()).angle() * 180.0 / 3.141592653589793;

            admittedFactors.push_back({
                {"id", "submap-revisit:" + std::to_string(c.anchorId) + "-" + std::to_string(c.currentId)},
                {"anchorSubmapId", c.anchorId},
                {"currentSubmapId", c.currentId},
                {"anchorSourceRange", {anchorSubmap.members.front().sourceId, anchorSubmap.members.back().sourceId}},
                {"currentSourceRange", {currentSubmap.members.front().sourceId, currentSubmap.members.back().sourceId}},
                {"firstAvailableEventOrdinal", currentSubmap.members.back().commitOrdinal},
                {"seedSource", c.seedSource},
                {"chronologyStatus", c.chronologyStatus},
                {"awayObservedWindows", c.awayObservedWindows},
                {"maxInterveningExcursionMm", Value(c.maxInterveningExcursionMm)},
                {"maxInterveningExcursionDeg", Value(c.maxInterveningExcursionDeg)},
                {"closureDiscrepancyAtTargetMm", Value(closureAtTargetMm)},
                {"closureDiscrepancyAngleDeg", Value(closureAngleDeg)},
                {"anchorFromCurrent", Matrix(c.anchorFromCurrent)},
                {"information", Matrix(c.information)}
            });
        }

        const bool loopDetected = !admittedFactors.empty();
        json output{{"schemaVersion", 1}, {"kind", "tracking-v3-revisit-diagnostic"},
                        {"frozenManifestSha256", manifestHash}, {"replayReportSha256", reportHash},
                        {"sourceAuditSha256", auditHash}, {"calibrationSha256", calibrationHash},
                        {"geometrySource", "sha256_and_packed_fingerprint_verified_xyz_only"},
                        {"acceptanceScope", loopDetected ? "verified_revisit_factors_ready" : "no_admitted_revisit_factors"},
                        {"loopClosureDetected", loopDetected},
                        {"admittedFactorCount", admittedFactors.size()},
                        {"admittedFactors", std::move(admittedFactors)},
                        {"tangentConvention", "right_perturbation_rx_ry_rz_rad_tx_ty_tz_mm"},
                        {"informationKind", "unweighted_geometric_not_sensor_covariance"},
                        {"acceptedFrames", accepted.size()}, {"acceptedCandidates", acceptedCount},
                        {"windows", std::move(windows)}, {"candidates", std::move(results)}};
        if (fromGoFreeze) {
            output["frozenGoManifestSha256"] = manifestHash;
        }
        if (!windowStarts.empty()) {
            output["submapStartSourceIds"] = windowStarts;
        }
        if (proposals) {
            output["proposalManifestSha256"] = proposals->sha256;
        }
        if (useFcgf) {
            auto recallRows = json::array();
            for (const auto& row : fcgf.recall) {
                recallRows.push_back({{"anchorId", row.anchorId}, {"currentId", row.currentId},
                                      {"rank", row.rank}, {"similarity", row.similarity}});
            }
            output["fcgf"] = {{"available", fcgf.available}, {"error", fcgf.error},
                              {"indexed", fcgf.indexed}, {"coarseProposals", fcgf.proposals.size()},
                              {"recall", std::move(recallRows)}};
        }
        WriteNewReport(outputReport, output);
        std::cout << "Verified " << accepted.size() << " source observations in " << submaps.size()
                  << " independent submaps; " << acceptedCount << '/' << candidates.size()
                  << " geometry passed; " << bestAdmittedByPair.size()
                  << " loop-closure factors admitted (loopClosureDetected="
                  << (loopDetected ? "true" : "false") << ")\n";
        std::cout << "recallAndRegistrationMs=" << std::chrono::duration<double, std::milli>(
            beginVerification - beginRecall).count() << " verificationMs="
                  << std::chrono::duration<double, std::milli>(verificationTime).count() << '\n';
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "SlamSample --revisit-submaps: " << error.what() << '\n';
        return 8;
    }
}

} // namespace tracking_v3_revisit
