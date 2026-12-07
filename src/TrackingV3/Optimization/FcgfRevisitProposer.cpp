#include "TrackingV3/Optimization/FcgfRevisitProposer.h"

#include <algorithm>

namespace aidite::slam::tracking_v3 {

FcgfRevisitProposer::FcgfRevisitProposer(FcgfOptions options)
    : index_(options), candidateLimit_(std::min(options.maxCandidates, kRevisitMaxProposals))
{
}

bool FcgfRevisitProposer::append(const RevisitSubmap& current, FcgfRevisitProposals& result,
                                 bool yieldToForegroundRecovery, const RevisitRecallOptions& recall)
{
    return process(current, &result, yieldToForegroundRecovery, recall);
}

bool FcgfRevisitProposer::indexOnly(const RevisitSubmap& submap)
{
    return process(submap, nullptr, true, {});
}

bool FcgfRevisitProposer::process(const RevisitSubmap& current, FcgfRevisitProposals* result,
                                bool yieldToForegroundRecovery, const RevisitRecallOptions& settings)
{
    if (result) result->available = available();
    if (!available()) {
        if (result) result->error = error();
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
    if (result && candidateLimit_ != 0) {
        int lastReference = first - kRevisitMinInterveningSources - 1;
        // 若已有更早的历史锚点（跨度 >= 40 帧），直接对齐最小回环帧距排除刚扫过的顺扫近邻，避免占满 Top-K 名额.
        const bool hasLongRangeHistory = std::any_of(anchorByLastSource_.begin(), anchorByLastSource_.end(),
            [first](const auto& kv) { return kv.first <= first - 40; });
        if (hasLongRangeHistory) {
            lastReference = std::min(lastReference, first - 40);
        }
        if (settings.anchorBeforeSource >= 0) lastReference = std::min(lastReference, settings.anchorBeforeSource - 1);
        std::vector<FcgfRecall> recall;
        const auto limit = settings.boosted ? 2 * candidateLimit_ : candidateLimit_;
        const auto matches = index_.query(xyz.data(), xyz.size() / 3, lastReference, true, &recall, limit, 16);
        if (yieldToForegroundRecovery && FcgfRecoveryActivity::active()) return false;
        for (std::size_t i = 0; i < recall.size(); ++i) {
            result->recall.push_back({anchorByLastSource_.at(recall[i].id).first, current.id, i + 1, recall[i].similarity});
        }
        for (const auto& match : matches) {
            result->proposals.push_back({anchorByLastSource_.at(match.id).second,
                                         first, match.rank, match.targetFromQuery.cast<double>()});
        }
    }
    if (anchorByLastSource_.find(last) != anchorByLastSource_.end()) return true;
    if (index_.insert(last, current.worldFromSubmap, xyz.data(), xyz.size() / 3)) {
        if (result) ++result->indexed;
        anchorByLastSource_.emplace(last, std::make_pair(current.id, first));
    } else if (result) {
        result->error = error();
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
