#include "TeethScanGrouper.h"
#include "../InterFaces/IFinder.h"
#include "../RegistrationHelper.h"
#include <RangeData.h>
#include <DebugHelper.h>

using namespace std;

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

		RigidMatrix temp1, temp2;

		meanDis.assign(sz, 0.0);
		pairNum.assign(sz, 0);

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
				finder->get_corr_points_d(chain[chainId], chain[chainId - 1], t, datas, finderBuf);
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
			}
		};
		if (useTbb)
			RegistrationHelper::tbb_run(1, sz, calc_pair_Teeth);
		else
			calc_pair_Teeth(1, sz);

		// for (int i = 1; i < sz; ++i) {
		//	LogInfo("Frame {} - {}: pairNum={}, meanDis={}", chain[i], chain[i - 1], pairNum[i], meanDis[i]);
		// }

		//分组
		groupInfo.clear();
		std::vector<bool> flag(finder->frame_size(), false);
		if (pregrouped)
		{
			groupInfo = *pregrouped;
			for (auto& g : *pregrouped)
				for (auto& s : g)
					flag[s] = true;
		}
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
				}
				if (!exceedThr && meanDis[endId] > opt.adjMeanDisThr) {
					LogWarn("!!! GROUP SPLIT (MeanDis) at frame {}-{}: current={:.4f} > thrill={:.4f}", chain[endId], chain[endId-1], meanDis[endId], opt.adjMeanDisThr);
					exceedThr = true;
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
					}
					if (std::acos(currViewDir.dot(prevViewDir)) * 180.0 >opt.angleDiffThr) {
						LogInfo("Split at local {} (frame {}) vs {}: angleDiff {} > {}", endId, chain[endId], chain[fId1], std::acos(currViewDir.dot(prevViewDir)) * 180.0, opt.angleDiffThr);
						exceedThr = true;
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
			//LogInfo("group Num: %llu \n", groupInfo.size());

		return 0;
	}