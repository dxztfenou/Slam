#include "ExpandGrouper.h"
#include "../InterFaces/IFinder.h"
#include <common/nearestSearch.h>
#include "../RegistrationHelper.h"

using Eigen::Vector3;
using Eigen::Vector3f;
using Eigen::Vector2;
using Eigen::Vector3d;
using namespace std;

	const std::vector<Eigen::Vector3d>& ExpandGrouper::centers()
	{
		return grouper->centers();
	}

	int ExpandGrouper::update_center(IFinder* finder)
	{
		return grouper->update_center(finder);
	}

	const std::vector<std::vector<int>>& ExpandGrouper::group_info()
	{
		return grouper->group_info();
	}

	bool ExpandGrouper::check_connections(const std::vector<std::vector<bool>>& connections, std::vector<std::vector<int>>& regions)
	{
		return grouper->check_connections(connections, regions);
	}

	bool ExpandGrouper::update_groups(const std::vector<std::vector<int>>& regions)
	{
		return grouper->update_groups(regions);
	}

	std::set<int> ExpandGrouper::deleted_frames()
	{
		return grouper->deleted_frames();
	}

	static int group_by_pos(const std::vector<RigidMatrix>& RTs,
		const std::vector<CameraInParam>& cams,
		const std::vector<bool>& flag,
		std::vector<std::vector<int>>& groupInfo,
		ExpandGrouper::Option opt,
		IFinder* finder,
		const std::vector<int>* fixGroup,
		const std::vector<std::vector<int>>* preGrouped,
		bool useRefWithId = false);
	
	ExpandGrouper::ExpandGrouper(
		const std::vector<RigidMatrix>& RTs, 
		const std::vector<CameraInParam>& cams, 
		IFinder* finder, 
		const std::vector<bool>& validFlag, 
		Option opt, 
		RegistrationObject* parent,
		const std::vector<int>* fixGroup,
		const std::vector<std::vector<int>>* preGrouped, 
		bool useRefWithId)
		:RegistrationObject(parent)
	{
		init(RTs, cams, finder, validFlag, opt, fixGroup, preGrouped, useRefWithId);
	}


	void ExpandGrouper::init(const std::vector<RigidMatrix>& RTs, const std::vector<CameraInParam>& cams, IFinder* finder, const std::vector<bool>& validFlag, Option opt,
		const std::vector<int>* fixGroup, const std::vector<std::vector<int>>* preGrouped, bool useRefWithId)
	{
		grouper = new NullGrouper(this);
		if (!finder)
		{
			return;
		}
		int sz = finder->frame_size();
		if (sz <= 0 || RTs.size() != sz || cams.size() != sz)
		{
			return;
		}
		if(!useRefWithId)
		{
			if (
				!finder->support_type(CorrPointType(CorrPointClass_e::CLASS_CLOUD, CorrPointErrorType_e::TYPE_NORMAL_DIS))
				&& !finder->support_type(CorrPointType(CorrPointClass_e::CLASS_CLOUD, CorrPointErrorType_e::TYPE_DIS))
				)
				return;
		}
		else
		{
			if (!finder->support_type(CorrPointType(CorrPointClass_e::CLASS_REF_WITH_ID, CorrPointErrorType_e::TYPE_DIS)))
				return;
		}
		if (opt.kRadius * 2.0 >= sz - 1)
		{
			return;
		}
		std::vector<std::vector<int>> groupInfo;
		if (0 != group_by_pos(RTs, cams, validFlag, groupInfo, opt, finder, fixGroup, preGrouped, useRefWithId))
			return;
		if (opt.sort)
		{
			for (auto& g : groupInfo)
				std::sort(g.begin(), g.end());
		}

		delete grouper;
		grouper = new DefaultGrouper(finder, groupInfo, opt.defaultOption, this);
	}

	static void stop()
	{

	}
	static int group_by_pos(const std::vector<RigidMatrix>& RTs,
		const std::vector<CameraInParam>& cams,
		const std::vector<bool>& valid,
		std::vector<std::vector<int>>& groupInfo,
		ExpandGrouper::Option opt,
		IFinder* finder, 
		const std::vector<int>* fixGroup,
		const std::vector<std::vector<int>>* expandGroup,
		bool useRefWithId)
	{
		if (RTs.size() != cams.size())
			return -1;
		if (RTs.size() != valid.size())
			return -1;
		if (RTs.size() > finder->frame_size())
			return -1;
		std::shared_ptr<RegistrationHelper::Deletable> _removeFinderRt;
		if (opt.noDeltaRT)
			_removeFinderRt = RegistrationHelper::remove_finder_delta_rt(finder);
		struct DTP{
			Eigen::Vector3d dir;
			Eigen::Vector3d top;
			Eigen::Vector3d pos;
		};
		std::vector<DTP> dtps;
		std::vector<int> idExpand;
		std::vector<int> idShrink(finder->frame_size(), -1);
		std::vector<bool> fixFlag(finder->frame_size(), false);
		std::vector<bool> expandFlag(finder->frame_size(), false);
		if (fixGroup)
			for (auto& s : *fixGroup)
			{
				if (s < 0 || s >= fixFlag.size())
				{
					stop();
					return -1;
				}
				fixFlag[s] = true;
			}
		if (expandGroup)
		{
			if (expandGroup->size() > 0)
				int j = 0;
			for (auto& t : *expandGroup)
				for (auto& s : t)
				{
					if (s < 0 || s >= expandFlag.size())
					{
						stop();
						return -1;
					}
					expandFlag[s] = true;
				}
		}
		for (int i = 0; i < RTs.size(); ++i)
		{
			if (!valid[i])
				continue;
			if (fixFlag[i])
				continue;
			auto rtInverse = RTs[i].inverse();
			auto& camInfo = cams[i];
			Eigen::Vector3d p1(-camInfo.get_cx() / camInfo.get_fx(), -camInfo.get_cy() / camInfo.get_fy(), 1);
			Eigen::Vector3d p2 = p1 * 2.0f;
			Eigen::Vector3d p3(p1.x(), (1 - camInfo.get_cy()) / camInfo.get_fy(), 1);
			p1 = rtInverse * p1;
			p2 = rtInverse * p2;
			p3 = rtInverse * p3;
			DTP t;
			t.dir = p2 - p1;
			t.dir.normalize();
			t.pos = 2.0 * p1 - p2;
			t.top = p3 - p2;
			t.top.normalize();
			dtps.push_back(t);
			idShrink[i] = idExpand.size();
			idExpand.push_back(i);
		}
		groupInfo.clear();
		int sz = dtps.size();
		if (1 == opt.kRadius)
		{
			if (fixGroup)
				groupInfo.push_back(*fixGroup);
			if(expandGroup)
				for(auto& t : *expandGroup)
					groupInfo.push_back(t);
			if (sz > 0)
				for (int i = 0; i < sz; ++i)
				{
					if (expandFlag[idExpand[i]])
						continue;
					groupInfo.push_back(std::vector<int>());
					groupInfo.back().push_back(idExpand[i]);
				}
			return 0;
		}
		double kRadius = opt.kRadius;
		if (opt.kRadius < 0)
		{
			kRadius = (double)sz / 1000.0;
		}
		kRadius = std::max(kRadius, opt.minDradius);
		if (sz < kRadius * 5)
		{
			groupInfo.clear();
			if (fixGroup)
				groupInfo.push_back(*fixGroup);
			if (expandGroup)
				for (auto& t : *expandGroup)
					groupInfo.push_back(t);
			if (sz > 0)
				for (int i = 0; i < sz; ++i)
				{
					if (expandFlag[idExpand[i]])
						continue;
					groupInfo.push_back(std::vector<int>());
					groupInfo.back().push_back(idExpand[i]);
				}
			return 0;
		}
		std::vector<Vector3d> centers(sz);
		for (int i = 0; i < sz; ++i)
			centers[i] = finder->center(idExpand[i]);
		KdTree<Vector3d> kdtree;
		kdtree.set_input_cloud(centers);

		/*---------------------- buf -----------------------*/
		std::vector<int> pId;
		std::vector<KdTree<Vector3d>::DistanceType> dis2;
		std::vector<double> weights;
		IFinder::Output datas;
		double err = 0;
		/*--------------------------------------------------*/

		std::vector<int> sToGroup(sz, -1);
		double plus = 1.0;
		FinderBuffer finderBuf;
		auto errType = finder->support_type(CorrPointType(CorrPointClass_e::CLASS_CLOUD, CorrPointErrorType_e::TYPE_NORMAL_DIS)) ?
			CorrPointErrorType_e::TYPE_NORMAL_DIS : CorrPointErrorType_e::TYPE_DIS;
		auto is_connect = [&](int i1, int i2)->bool
		{
			if (i1 < 0 || i2 < 0 || i1 >= idExpand.size() || i2 >= idExpand.size())
				return false;
			if(useRefWithId)
			{
				finder->get_corr_points_d(idExpand[i1], idExpand[i2], CorrPointType(CorrPointClass_e::CLASS_REF_WITH_ID, CorrPointErrorType_e::TYPE_DIS), datas, finderBuf);
				if (datas[0].size() < opt.refCheckN)
					return false;
				return true;
			}
			if(opt.refCheck)
			{
				finder->get_corr_points_d(idExpand[i1], idExpand[i2], CorrPointType(CorrPointClass_e::CLASS_REF, CorrPointErrorType_e::TYPE_NORMAL_DIS), datas, finderBuf);
				if (datas[0].size() < opt.refCheckN)
					return false;
			}
			auto& direct1 = dtps[i1].dir;
			auto& direct2 = dtps[i2].dir;
			//相机夹角
			if (direct1.dot(direct2) < opt.dotVal)
				return false;
			//点对数量			
			finder->get_corr_points_d(idExpand[i1], idExpand[i2], CorrPointType(CorrPointClass_e::CLASS_CLOUD, errType), datas, finderBuf);
			if (datas[0].size() <= opt.minCorrPointNum)
				return false;
			//error阈值
			weights.assign(datas[0].size(), 1.0);
			err = finder->cal_error_value_d(datas, errType, weights) / (double)weights.size();
			if (err > opt.errThre)
				return false;

			auto& sPts = datas[0];
			auto& dPts = datas[1];
			auto& dNorms = datas[2];
			for (int i = 0; i < sPts.size(); ++i)
			{
				auto& p1 = sPts[i];
				auto& p2 = dPts[i];
				auto& w = weights[i];
				double e = std::abs((p1 - p2).dot(datas[2][i]));
				if (e > opt.maxThre)
					return false;
			}

			return true;
		};

		int initPlus = 2.0;
		if (opt.initPlus > 0)
			initPlus = opt.initPlus;
		if (expandGroup)
		{
			for (auto& t : *expandGroup)
			{
				groupInfo.push_back(std::vector<int>());
				auto& g = groupInfo.back();
				for (auto& v : t)
				{
					if (!valid[v])
						continue;
					if (idShrink[v] < 0)
						continue;
					g.push_back(idShrink[v]);
				}
				if (g.empty())
					groupInfo.pop_back();
			}
			for (auto& t : groupInfo)
			{
				for (auto& v : t)
					sToGroup[v] = &t - groupInfo.data();
			}
		}
		int currentGroup = 0;
		int idx = 0;
		auto oldGSz = groupInfo.size();
		while (true)
		{
			//one group
			bool bexpand = false;
			if (currentGroup >= groupInfo.size())
				groupInfo.push_back(std::vector<int>());
			else
				bexpand = true;
			auto& g = groupInfo[currentGroup];
			if (g.empty())
				g.push_back(idx);
			else
				idx = g[0];
			if (g.size() < kRadius)
			{
				kdtree.knnSearch(centers[idx], kRadius * initPlus, pId, dis2);
				for (auto& id : pId)
				{
					if (id < 0 || id >= sToGroup.size()) continue;
					if (sToGroup[id] >= 0) continue;
					if (idx == id) continue;
					if (!is_connect(idx, id)) continue;
					if (bexpand)
						int j = 0;
					g.push_back(id);
					if (g.size() >= kRadius)
						break;
				}
			}
			for (auto& f : g)
				sToGroup[f] = currentGroup;
			currentGroup++;
			/*---------------------- search next start -----------------------*/
			int cur = idx;
			plus = 2.0;
			idx = -1;
			//level1 未通过的帧
			for (auto& f : pId)
			{
				if (f < 0 || f >= sToGroup.size()) continue;
				if (sToGroup[f] >= 0) continue;
				idx = f;
				break;
			}
			if (idx >= 0) continue;
			//level2 扩散区域
			kdtree.knnSearch(centers[cur], kRadius * plus, pId, dis2);
			for (auto& f : pId)
			{
				if (f < 0 || f >= sToGroup.size()) continue;
				if (sToGroup[f] >= 0) continue;
				idx = f;
				break;
			}
			if (idx >= 0) continue;
			//level3 全局
			plus = 1.0;
			for (int i = 0; i < sz; ++i)
			{
				if (i < 0 || i >= sToGroup.size()) continue;
				if (sToGroup[i] >= 0) continue;
				idx = i;
				break;
			}
			if (idx >= 0) continue;
			break;
		}
		for (auto& g : groupInfo)
		{
			for (auto& f : g)
				if (sToGroup[f] != &g - &groupInfo.front())
				{
                        //LogInfo("grouper error");
				}
		}

		if (!opt.silence)
		//try to remove small group
		if (groupInfo.size() > kRadius * 2.0)
		{
			for (auto& g : groupInfo)
			{
				if (g.size() >= kRadius / 2.0) continue;
				auto thisGid = &g - &groupInfo.front();
				if (thisGid < oldGSz)
				{
					//merge to one group
					int dstGid = -1;
					for (auto& s : g)
					{
						kdtree.knnSearch(centers[s], kRadius * 1.5, pId, dis2);
						for (auto& id : pId)
						{
							if (id < 0 || id >= sToGroup.size())
								continue;
							if (s == id) continue;
							auto gId = sToGroup[id];
							if (gId >= oldGSz)
								continue;
							//greater merge to minor
							if (gId > thisGid)
								continue;
							if (gId == thisGid)
								continue;
							if (groupInfo[gId].size() > kRadius) 
								continue;
							const auto& g2 = groupInfo[gId];
							bool allPass = g2.size() > 0;
							for(auto& s2 : g2)
								if (!is_connect(s, s2))
								{
									allPass = false;
									break;
								}
							if (!allPass) continue;
							dstGid = gId;
							break;
						}
						if (dstGid < 0)
							continue;
						break;
					}
					//merge
					if (dstGid >= 0)
					{
						for (auto& s : g)
						{
							groupInfo[dstGid].push_back(s);
							sToGroup[s] = dstGid;
							s = -1;
						}
						g.clear();
					}
					continue;
				}
				for (auto& s : g)
				{
					//merge to many group
					kdtree.knnSearch(centers[s], kRadius * 1.5, pId, dis2);
					for (auto& id : pId)
					{
						if (id < 0 || id >= sToGroup.size())
							continue;
						if (s == id) continue;
						auto gId = sToGroup[id];
						//can be merge to old group
						//if (gId < oldGSz && gId >= 0)
						//	continue;
						if (gId == thisGid)
							continue;
						if (gId >= oldGSz && groupInfo[gId].size() < kRadius / 2.0)
							continue;
						if (groupInfo[gId].size() > kRadius * 2.0) 
							continue;
						if (!is_connect(s, id)) continue;

						groupInfo[gId].push_back(s);
						sToGroup[s] = gId;
						s = -1;
						break;
					}
				}
				//remove all -1
				auto iter = std::remove(g.begin(), g.end(), -1);
				if (iter == g.begin())
					g.clear();
				else
					g.resize(iter - g.begin());
			}
		}
		auto iEnd = std::remove_if(groupInfo.begin(), groupInfo.end(), [&](const std::vector<int>& vec)->bool
		{
			return vec.empty();
		});
		if (iEnd == groupInfo.begin())
		{
			groupInfo.clear();
			return -1;
		}
		groupInfo.resize(iEnd - groupInfo.begin());
		for (auto& g : groupInfo)
			for (auto& s : g)
				s = idExpand[s];

		if (!opt.silence)
		if (fixGroup)
		{
			groupInfo.insert(groupInfo.begin(), *fixGroup);
		}

		return 0;
	}