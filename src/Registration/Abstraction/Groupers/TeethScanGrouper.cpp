#include "TeethScanGrouper.h"
#include "../InterFaces/IFinder.h"
#include "../RegistrationHelper.h"
#include <RangeData.h>
#include <DebugHelper.h>
#include <algorithm>
#include <chrono>
#include <limits>

using namespace std;

namespace {
inline double elapsed_ms(const std::chrono::steady_clock::time_point& start)
{
	return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
}

struct Reg9PairSample
{
	int chainId = -1;
	int src = -1;
	int dst = -1;
	double queryMs = 0.0;
	int pairNum = 0;
	double meanDis = 0.0;
};
}

	const std::vector<Eigen::Vector3d>& TeethScanGrouper::centers()
	{
		return grouper->centers();
	}

	int TeethScanGrouper::update_center(IFinder* finder)
	{
		return grouper->update_center(finder);
	}

	const std::vector<std::vector<int>>& TeethScanGrouper::group_info()
	{
		return grouper->group_info();
	}

	bool TeethScanGrouper::check_connections(const std::vector<std::vector<bool>>& connections, std::vector<std::vector<int>>& regions)
	{
		return grouper->check_connections(connections, regions);
	}

	bool TeethScanGrouper::update_groups(const std::vector<std::vector<int>>& regions)
	{
		return grouper->update_groups(regions);
	}

	std::set<int> TeethScanGrouper::deleted_frames()
	{
		return grouper->deleted_frames();
	}

	static int group_by_pos(const std::vector<RigidMatrix>& RTs,
		std::vector<bool> validFlag,
		std::vector<std::vector<int>>& groupInfo,
		TeethScanGrouper::Option opt,
		IFinder* finder,
		bool useTbb,
		bool silence,
		const std::vector<std::vector<int>>* pregrouped);

	TeethScanGrouper::TeethScanGrouper(
		const std::vector<RigidMatrix>& RTs,
		IFinder* finder,
		Option opt,
		RegistrationObject* parent,
		const std::vector<std::vector<int>>* pregrouped)
		:RegistrationObject(parent), opt(opt)
	{
		grouper = new NullGrouper(this);
		if (!finder)
		{
			return;
		}
		int sz = finder->frame_size();
		if (sz <= 0 || RTs.size() != sz ||  !finder->support_type(CorrPointType(CorrPointClass_e::CLASS_CLOUD, CorrPointErrorType_e::TYPE_NORMAL_DIS)))
		{
			return;
		}
		std::vector<bool> validFlag;
		std::vector<std::vector<int>> groupInfo;
		if (0 != group_by_pos(RTs, validFlag, groupInfo, opt, finder, _useTBB, _silence, pregrouped))
			return;

		delete grouper;
		grouper = new DefaultGrouper(finder, groupInfo, opt.defaultOption, this);
	}
	
	TeethScanGrouper::TeethScanGrouper(
		const std::vector<RigidMatrix>& RTs,
		IFinder* finder,
		const std::vector<bool>& validFlag,
		Option opt,
		RegistrationObject* parent,
		const std::vector<std::vector<int>>* pregrouped)
	{
		grouper = new NullGrouper(this);
		if (!finder)
		{
			return;
		}
		int sz = finder->frame_size();
		if (sz <= 0 || RTs.size() != sz || !finder->support_type(CorrPointType(CorrPointClass_e::CLASS_CLOUD, CorrPointErrorType_e::TYPE_NORMAL_DIS)))
		{
			return;
		}
		std::vector<std::vector<int>> groupInfo;
		if (0 != group_by_pos(RTs, validFlag, groupInfo, opt, finder, _useTBB, _silence, pregrouped))
			return;

		delete grouper;
		grouper = new DefaultGrouper(finder, groupInfo, opt.defaultOption, this);
	}

	static int group_by_pos(const std::vector<RigidMatrix>& RTs,
		std::vector<bool> validFlag,
		std::vector<std::vector<int>>& groupInfo,
		TeethScanGrouper::Option opt,
		IFinder* finder,
		bool useTbb,
		bool silence,
		const std::vector<std::vector<int>>* pregrouped)
	{
		while (validFlag.size() < finder->frame_size())
			validFlag.push_back(true);
		std::vector<int> chain;
		for (int i = 0; i < finder->frame_size(); ++i)
			if(validFlag[i])
				chain.push_back(i);
		useTbb = false; // Force non-parallel execution to ensure stable sequential grouping
		
		auto _removeFinderRt = RegistrationHelper::remove_finder_delta_rt(finder);
		auto sz = chain.size();
		//from Teeth scan opt
		vector<double> meanDis; //与上一帧的平均距离
		vector<int> pairNum; //与上一帧的点对数
		vector<Reg9PairSample> pairSamples;

		RigidMatrix temp1, temp2;

		meanDis.assign(sz, 0.0);
		pairNum.assign(sz, 0);
		pairSamples.reserve(sz > 0 ? static_cast<size_t>(sz - 1) : 0);

		CorrPointType t(CorrPointClass_e::CLASS_CLOUD, CorrPointErrorType_e::TYPE_NORMAL_DIS);
		auto  calc_pair_Teeth = [&](uint64_t s, uint64_t e) ->void
		{
			FinderBuffer finderBuf;
			IFinder::Output datas;
			auto& sPoints = datas[0];
			auto& dPoints = datas[1];
			auto& dNorms = datas[2];
			for (size_t chainId = s; chainId != e; ++chainId)
			{
				auto queryTimer = std::chrono::steady_clock::now();
				finder->get_corr_points_d(chain[chainId], chain[chainId - 1], t, datas, finderBuf);
				double queryMs = elapsed_ms(queryTimer);
				if (sPoints.size() != 0)
				{
					for (int i = 0; i < sPoints.size(); ++i)
					{
						meanDis[chainId] += std::abs((sPoints[i] - dPoints[i]).dot(dNorms[i]));
					}
					meanDis[chainId] /= sPoints.size();
					pairNum[chainId] = sPoints.size();
					// LogInfo("calc_pair_Teeth: chainId={}, pairNum={}, meanDis={}", chainId, pairNum[chainId], meanDis[chainId]);
				}
				else
				{
					pairNum[chainId] = 0;
					// LogInfo("calc_pair_Teeth: chainId={} NO POINTS found", chainId);
				}
				Reg9PairSample sample;
				sample.chainId = static_cast<int>(chainId);
				sample.src = chain[chainId];
				sample.dst = chain[chainId - 1];
				sample.queryMs = queryMs;
				sample.pairNum = pairNum[chainId];
				sample.meanDis = meanDis[chainId];
				pairSamples.push_back(sample);
			}
		};
		if (useTbb)
			RegistrationHelper::tbb_run(1, sz, calc_pair_Teeth);
		else
			calc_pair_Teeth(1, sz);

		if (!pairSamples.empty())
		{
			auto topPairs = pairSamples;
			std::sort(topPairs.begin(), topPairs.end(), [](const Reg9PairSample& a, const Reg9PairSample& b) { return a.queryMs > b.queryMs; });
			double totalQueryMs = 0.0;
			int totalPairNum = 0;
			for (const auto& sample : pairSamples)
			{
				totalQueryMs += sample.queryMs;
				totalPairNum += sample.pairNum;
			}
			LogInfo("[PERF] component=registration event=grouper_pair_summary pair_count={} total_query_ms={:.3f} avg_query_ms={:.3f} total_pair_num={} avg_pair_num={:.3f}",
				static_cast<int>(pairSamples.size()), totalQueryMs, totalQueryMs / pairSamples.size(), totalPairNum, static_cast<double>(totalPairNum) / pairSamples.size());
		}

		// for (int i = 1; i < sz; ++i) {
		//	LogInfo("Frame {} - {}: pairNum={}, meanDis={}", chain[i], chain[i - 1], pairNum[i], meanDis[i]);
		// }

		//分组
		groupInfo.clear();
		std::vector<bool> flag(finder->frame_size(), false);
		const int pregroupedCount = pregrouped ? static_cast<int>(pregrouped->size()) : 0;
		if (pregrouped)
		{
			groupInfo = *pregrouped;
			for (auto& g : *pregrouped)
				for (auto& s : g)
					flag[s] = true;
		}
		int splitByPairNum = 0;
		int splitByMeanDis = 0;
		int splitByCenterDiff = 0;
		int splitByAngleDiff = 0;
		int beginId = 0;
		while (true)
		{
			if (beginId >= chain.size())
				break;
			if (flag[chain[beginId]])
			{
				++beginId;
				continue;
			}
			int endId = 0;
			for (endId = beginId + 1; endId < sz; ++endId)
			{
				bool exceedThr = false;

				if (pairNum[endId] < opt.adjPairNumThr) {
					LogWarn("!!! GROUP SPLIT (PairNum) at frame {}-{}: current={} < thrill={}", chain[endId], chain[endId-1], pairNum[endId], opt.adjPairNumThr);
					exceedThr = true;
					++splitByPairNum;
				}
				if (!exceedThr && meanDis[endId] > opt.adjMeanDisThr) {
					LogWarn("!!! GROUP SPLIT (MeanDis) at frame {}-{}: current={:.4f} > thrill={:.4f}", chain[endId], chain[endId-1], meanDis[endId], opt.adjMeanDisThr);
					exceedThr = true;
					++splitByMeanDis;
				}

				const Eigen::Vector3d& currCameraPos = RTs[chain[endId]].get_translation();
				Eigen::Vector3d currViewDir = RTs[chain[endId]].get_rotation().col(2);
				Eigen::Vector3d currGCenter = finder->center(chain[endId]);
				for (int fId1 = beginId; !exceedThr && fId1 < endId; ++fId1)
				{
					const Eigen::Vector3d& prevCameraPos = RTs[chain[fId1]].get_translation();
					Eigen::Vector3d prevViewDir = RTs[chain[fId1]].get_rotation().col(2);
					Eigen::Vector3d prevGCenter = finder->center(chain[fId1]);

					if ((currGCenter - prevGCenter).norm() > opt.centerDiffThr) {
						LogInfo("Split at local {} (frame {}) vs {}: centerDiff {} > {}", endId, chain[endId], chain[fId1], (currGCenter - prevGCenter).norm(), opt.centerDiffThr);
						exceedThr = true;
						++splitByCenterDiff;
					}
					const double viewDot = std::max(-1.0, std::min(1.0, currViewDir.dot(prevViewDir)));
					const double angleDiff = std::acos(viewDot) * 180.0;
					if (angleDiff > opt.angleDiffThr) {
						LogInfo("Split at local {} (frame {}) vs {}: angleDiff {} > {}", endId, chain[endId], chain[fId1], angleDiff, opt.angleDiffThr);
						exceedThr = true;
						++splitByAngleDiff;
					}
				}


				if (exceedThr) break;
			}

			std::vector<int> temp;
			for (int i = beginId; i < endId; ++i) temp.push_back(chain[i]);
				groupInfo.push_back(temp);

			beginId = endId;
			if (beginId >= sz) break;

		}
		if (!silence)
		{
			std::vector<int> groupSizes;
			groupSizes.reserve(groupInfo.size());
			int minGroupSize = groupInfo.empty() ? 0 : std::numeric_limits<int>::max();
			int maxGroupSize = 0;
			int totalGroupSize = 0;
			for (const auto& group : groupInfo)
			{
				const int groupSize = static_cast<int>(group.size());
				groupSizes.push_back(groupSize);
				minGroupSize = std::min(minGroupSize, groupSize);
				maxGroupSize = std::max(maxGroupSize, groupSize);
				totalGroupSize += groupSize;
			}
			std::sort(groupSizes.begin(), groupSizes.end());
			const double avgGroupSize = groupInfo.empty()
				? 0.0
				: static_cast<double>(totalGroupSize) / static_cast<double>(groupInfo.size());
			const int p95GroupSize = groupSizes.empty()
				? 0
				: groupSizes[std::min(groupSizes.size() - 1, static_cast<size_t>(groupSizes.size() * 0.95))];
			LogInfo("TeethScanGrouperDiagnostics: frameSize={}, validChainFrames={}, pregroupedGroups={}, finalGroups={}, groupSize[min={}, avg={}, p95={}, max={}], params[centerDiffThr={}, angleDiffThr={}, adjMeanDisThr={}, adjPairNumThr={}, maxDistance={}], splits[pairNum={}, meanDis={}, centerDiff={}, angleDiff={}]",
				finder->frame_size(),
				chain.size(),
				pregroupedCount,
				groupInfo.size(),
				minGroupSize,
				avgGroupSize,
				p95GroupSize,
				maxGroupSize,
				opt.centerDiffThr,
				opt.angleDiffThr,
				opt.adjMeanDisThr,
				opt.adjPairNumThr,
				opt.maxDistance,
				splitByPairNum,
				splitByMeanDis,
				splitByCenterDiff,
				splitByAngleDiff);
		}

		return 0;
	}
