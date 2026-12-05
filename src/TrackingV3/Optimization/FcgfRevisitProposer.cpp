#include "TrackingV3/Optimization/FcgfRevisitProposer.h"

#include <algorithm>

namespace aidite::slam::tracking_v3 {

FcgfRevisitProposer::FcgfRevisitProposer(FcgfOptions options)
    : index_([&] {
        options.maxCandidates = std::min(options.maxCandidates, kRevisitMaxProposals);
        return options;
    }())
{
}

bool FcgfRevisitProposer::append(const RevisitSubmap& current, FcgfRevisitProposals& result,
                                 bool yieldToForegroundRecovery)
{
    result.available = index_.available();
    if (!result.available) {
        result.error = index_.error();
        return true;
    }
    if (current.members.size() < 4 || current.fitPoints.empty()) return true;
    // The first member is a fit observation and fixes submap coordinates.
    const int first = current.members.front().sourceId;
    const int last = current.members.back().sourceId;
    std::vector<float> xyz;
    xyz.reserve(current.fitPoints.size() * 3);
    for (const auto& point : current.fitPoints) {
        xyz.insert(xyz.end(), point.data(), point.data() + 3);
    }
    if (yieldToForegroundRecovery && FcgfRecoveryActivity::active()) return false;
    std::vector<FcgfRecall> recall;
    const auto matches = index_.query(xyz.data(), xyz.size() / 3,
                                      first - kRevisitMinInterveningSources - 1, false, &recall);
    if (yieldToForegroundRecovery && FcgfRecoveryActivity::active()) return false;
    for (std::size_t i = 0; i < recall.size(); ++i) {
        result.recall.push_back({anchorByLastSource_.at(recall[i].id).first, current.id, i + 1, recall[i].similarity});
    }
    for (const auto& match : matches) {
        result.proposals.push_back({anchorByLastSource_.at(match.id).second,
                                    first, match.rank, match.targetFromQuery.cast<double>()});
    }
    if (index_.insert(last, Eigen::Matrix4f::Identity(), xyz.data(), xyz.size() / 3)) {
        ++result.indexed;
        anchorByLastSource_.emplace(last, std::make_pair(current.id, first));
    } else {
        result.error = index_.error();
    }
    return true;
}

FcgfRevisitProposals proposeFcgfRevisits(const std::vector<RevisitSubmap>& submaps, FcgfOptions options)
{
    FcgfRevisitProposals result;
    FcgfRevisitProposer proposer(std::move(options));
    result.available = proposer.available();
    if (!result.available) {
        result.error = proposer.error();
        return result;
    }
    for (const auto& current : submaps) {
        proposer.append(current, result);
    }
    return result;
}

} // namespace aidite::slam::tracking_v3
