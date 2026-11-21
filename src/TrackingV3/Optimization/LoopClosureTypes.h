#pragma once

#include "TrackingV3/Optimization/GraphTypes.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <iosfwd>
#include <vector>

namespace aidite::slam::tracking_v3 {

enum class LoopCueProvenance : uint8_t {
    MetadataTemporal,
};

struct LoopCueDetectorOptions {
    uint64_t minCommitOrdinalSeparation = 3U;
    std::size_t maxCandidates = 4U;
};

struct SurfaceRevisitVerifierOptions {
    uint64_t minCommitOrdinalSeparation = 3U;
    double maxCentroidDistanceMm = 1.0;
    double maxPointToPlaneResidualMm = 1.0;
    double maxCorrespondenceDistanceMm = 2.0;
    double huberLossDeltaMm = 1.0;
    std::size_t minFinitePointsPerPatch = 1U;
    std::size_t minCorrespondences = 1U;
    std::size_t maxPatchSamples = 128U;
    int maxIcpIterations = 4;
    int minObservableDof = 1;
};

struct LoopCueCandidate {
    GraphNodeRef current{};
    GraphNodeRef anchor{};
    std::size_t anchorSnapshotIndex = 0U;
    uint64_t commitOrdinalGap = 0U;
    bool recoveryContext = false;
    LoopCueProvenance provenance = LoopCueProvenance::MetadataTemporal;
};

struct SurfaceRevisitVerification {
    SurfaceRevisitEdgeFact fact{};
    bool accepted = false;
};

constexpr std::size_t kSurfaceRevisitRejectReasonCount =
    static_cast<std::size_t>(SurfaceRevisitRejectReason::GeometryMismatch) + 1U;

struct SurfaceRevisitEdgeDiagnosticsSummary {
    std::size_t total = 0U;
    std::size_t accepted = 0U;
    std::size_t promoted = 0U;
    std::size_t rejected = 0U;
    std::array<std::size_t, kSurfaceRevisitRejectReasonCount>
        rejectReasonCounts{};
    std::size_t geometryMismatchRejected = 0U;
    std::size_t centroidGateRejected = 0U;
    std::size_t centroidPrealigned = 0U;
    bool hasGeometryMismatch = false;
    double minGeometryMismatchCentroidDistanceMm = 0.0;
    double maxGeometryMismatchCentroidDistanceMm = 0.0;
    double maxGeometryMismatchResidual = 0.0;
    GraphNodeRef maxGeometryMismatchFrom{};
    GraphNodeRef maxGeometryMismatchTo{};
    bool hasCentroidGateReject = false;
    double maxCentroidGateDistanceMm = 0.0;
    GraphNodeRef maxCentroidGateFrom{};
    GraphNodeRef maxCentroidGateTo{};
};

class LoopCueDetector {
public:
    explicit LoopCueDetector(LoopCueDetectorOptions options = {}) noexcept;

    std::vector<LoopCueCandidate> detect(
        const std::vector<GraphFrameSnapshot>& historicalSnapshots,
        const GraphFrameSnapshot& current) const;
    std::vector<LoopCueCandidate> detect(
        const std::vector<GraphFrameSnapshot>& snapshots,
        const GraphFrameSnapshot& current,
        std::size_t historyCount) const;
    static bool isRecoveryRevisit(const GraphFrameSnapshot& current) noexcept;

    SurfaceRevisitRejectReason classifyCandidate(
        const GraphFrameSnapshot& current,
        const GraphFrameSnapshot& anchor) const noexcept;

private:
    LoopCueDetectorOptions options_{};
};

class SurfaceRevisitVerifier {
public:
    explicit SurfaceRevisitVerifier(
        SurfaceRevisitVerifierOptions options = {}) noexcept;

    SurfaceRevisitVerification verify(
        const GraphFrameSnapshot& current,
        const GraphFrameSnapshot& anchor,
        const LoopCueCandidate& candidate) const;

private:
    SurfaceRevisitVerifierOptions options_{};
};

uint64_t commitOrdinalGap(uint64_t lhs, uint64_t rhs) noexcept;
GraphNodeRef graphNodeRef(const GraphFrameSnapshot& snapshot) noexcept;
const char* toString(LoopCueProvenance provenance) noexcept;
const char* toString(SurfaceRevisitEdgeStatus status) noexcept;
const char* toString(SurfaceRevisitRejectReason reason) noexcept;
SurfaceRevisitEdgeDiagnosticsSummary summarizeSurfaceRevisitEdges(
    const std::vector<SurfaceRevisitEdgeFact>& facts) noexcept;
void writeLoopCueCandidateCsvHeader(std::ostream& output);
void writeLoopCueCandidateCsvRow(std::ostream& output,
                                 const LoopCueCandidate& candidate);
void writeSurfaceRevisitEdgeCsvHeader(std::ostream& output);
void writeSurfaceRevisitEdgeCsvRow(std::ostream& output,
                                   const SurfaceRevisitEdgeFact& fact);
void writeSurfaceRevisitEdgesCsv(std::ostream& output,
                                 const std::vector<SurfaceRevisitEdgeFact>& facts);

} // namespace aidite::slam::tracking_v3
