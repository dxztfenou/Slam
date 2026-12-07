#pragma once

#include "TrackingV3/Fcgf/FcgfDescriptorIndex.h"
#include "TrackingV3/Optimization/SubmapRevisitVerifier.h"

#include <map>

namespace aidite::slam::tracking_v3 {

struct FcgfSubmapRecall {
    int anchorId = -1;
    int currentId = -1;
    std::size_t rank = 0;
    float similarity = 0.0F;
};

struct FcgfRevisitProposals {
    bool available = false;
    std::string error;
    std::size_t indexed = 0;
    std::vector<FcgfSubmapRecall> recall;
    std::vector<RevisitGeometryProposal> proposals;
};

class FcgfRevisitProposer final {
public:
    explicit FcgfRevisitProposer(FcgfOptions options);
    bool available() const noexcept { return index_.available(); }
    const std::string& error() const noexcept { return index_.error(); }
    // Query previous submaps before indexing this sealed fit-only observation.
    // False defers this complete query/insert until foreground recovery ends.
    bool append(const RevisitSubmap& current, FcgfRevisitProposals& result,
                bool yieldToForegroundRecovery = false, const RevisitRecallOptions& recall = {});
    // A skipped online window still becomes a historical recall target.
    bool indexOnly(const RevisitSubmap& submap);

private:
    bool process(const RevisitSubmap& current, FcgfRevisitProposals* result,
                 bool yieldToForegroundRecovery, const RevisitRecallOptions& recall);
    FcgfDescriptorIndex index_;
    std::size_t candidateLimit_;
    std::map<int, std::pair<int, int>> anchorByLastSource_;
};

// Offline causal search. Uses sealed fit geometry only, in submap coordinates.
FcgfRevisitProposals proposeFcgfRevisits(const std::vector<RevisitSubmap>& submaps,
                                         FcgfOptions options);

} // namespace aidite::slam::tracking_v3
