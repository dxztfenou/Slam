#pragma once

#include "TrackingV3/Optimization/RevisitSubmaps.h"

#include <deque>
#include <memory>

namespace aidite::slam::tracking_v3 {

inline constexpr int kRevisitMinInterveningSources = 16;
inline constexpr std::size_t kRevisitMaxProposals = 4;

// Online probes can broaden candidate recall. Measurement and admission
// still use exactly the same geometry, observability and chronology checks.
struct RevisitRecallOptions {
    int anchorBeforeSource = -1;
    bool boosted = false;

    std::size_t proposalLimit() const noexcept { return boosted ? 2 * kRevisitMaxProposals : kRevisitMaxProposals; }
    double spatialRadiusMm() const noexcept { return boosted ? 64.0 : 32.0; }
};

struct RevisitDirectionStats {
    std::size_t samples = 0;
    std::size_t correspondences = 0;
    double coverage = 0.0;
    double p95MatchedMm = 0.0; // interpreted with coverage; includes only supported matches
    double spanMajorMm = 0.0; // RMS extents of matched source points
    double spanMinorMm = 0.0;
};

struct RevisitCommonSupportStats {
    // Paired sites that recur in two separate fit observations on each side.
    std::size_t fitPairedSites = 0;
    RevisitDirectionStats forward, reverse;
};

struct FixedRevisitPoseCheck {
    RevisitDirectionStats forward, reverse;
    int forwardObservableDof = 0;
    int reverseObservableDof = 0;
    bool passed = false;
    const char* reason = "not_verified";
};

struct RevisitTargetPlanes {
    std::size_t testedPoints = 0;
    std::vector<Eigen::Vector3f> points, normals;
};

// Derives a private reference from a single XYZ observation. Unsupported
// centers are omitted; result normals never become frame attributes.
RevisitTargetPlanes estimateRevisitTargetPlanes(const std::vector<Eigen::Vector3f>& target);

// Checks an already measured pose without ever modifying it. Each array
// contains the packed XYZ of one observation, in its own camera coordinates.
// This cross check has no authority to accept an edge or establish chronology.
FixedRevisitPoseCheck checkFixedRevisitPose(
    const std::vector<Eigen::Vector3f>& current, const std::vector<Eigen::Vector3f>& historical,
    const Eigen::Matrix4d& historicalFromCurrent);

struct RevisitCandidateResult {
    int anchorId = -1;
    int currentId = -1;
    std::size_t rank = 0;
    double coarseOverlap = 0.0;
    const char* seedSource = "tracking_prediction";
    bool accepted = false;
    bool admittedFactor = false;
    const char* reason = "not_verified";
    // A geometric measurement alone never proves that the scanner left and
    // returned. A missing observation is not evidence of a departure.
    const char* chronologyStatus = "not_checked";
    std::size_t interveningWindows = 0;
    std::size_t jointlyVisibleWindows = 0;
    std::size_t awayObservedWindows = 0;
    double maxInterveningExcursionMm = 0.0;
    double maxInterveningExcursionDeg = 0.0;
    bool fitAvailable = false;
    Eigen::Matrix4d anchorFromCurrent = Eigen::Matrix4d::Identity();
    Eigen::Matrix4d predictedAnchorFromCurrent = Eigen::Matrix4d::Identity();
    RevisitDirectionStats forward, reverse, predictedForward, predictedReverse;
    RevisitCommonSupportStats commonSupport;
    double cycleAtTargetMm = 0.0;
    double cycleAngleDeg = 0.0;
    int observableDof = 0;
    // Unweighted geometric normal matrix at Zij, for right increments in the
    // current local frame, [rx ry rz in rad, tx ty tz in mm]. Not covariance.
    Eigen::Matrix<double, 6, 6> information = Eigen::Matrix<double, 6, 6>::Zero();
    Eigen::Matrix<double, 6, 1> observabilityEigenvalues =
        Eigen::Matrix<double, 6, 1>::Zero();
};

// Offline diagnostic. Tracking poses propose and initialize the candidates.
// Only independent local surfaces provide the measurement. No graph mutation.
std::vector<RevisitCandidateResult> evaluateRevisitCandidates(
    const std::vector<RevisitSubmap>& submaps);

struct RevisitGeometryProposal {
    int anchorSourceId = -1;
    int currentSourceId = -1;
    std::size_t rank = 0;
    Eigen::Matrix4d anchorFrameFromCurrentFrame = Eigen::Matrix4d::Identity();
};

// Sealed coarse proposals only seed refinement. Both sources must already be
// committed fit observations; the original RT still supplies the baseline.
// Reports one geometry diagnostic per proposal, in input order, with no writes.
std::vector<RevisitCandidateResult> evaluateRevisitProposals(
    const std::vector<RevisitSubmap>& submaps,
    const std::vector<RevisitGeometryProposal>& proposals);

// Submaps in this sequence are appended in place and never moved or edited.
// Keep their geometric indices across new windows; query by the original index.
class IncrementalRevisitVerifier final {
public:
    explicit IncrementalRevisitVerifier(const std::deque<RevisitSubmap>& submaps, bool fastOnline = false);
    ~IncrementalRevisitVerifier();
    std::vector<RevisitCandidateResult> verifyWindow(
        std::size_t current, const std::vector<RevisitGeometryProposal>& proposals, bool allowRelief,
        const RevisitRecallOptions& recall = {});

private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace aidite::slam::tracking_v3
