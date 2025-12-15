#include "FastRunningPairs.h"
#include "DefaultRunningPairs.h"
#include "../InterFaces/IGrouper.h"
#include <mutex>
#include <nearestSearch.h>
#include "../RegistrationHelper.h"
#include <common/baseType/BitFlagVec.h>

using namespace std;
using Eigen::Vector3;
using Eigen::Vector3f;
using Eigen::Vector2;
using Eigen::Vector3d;

namespace Sn3DAlgorithm
{

	FastRunningPairs::FastRunningPairs(IFinder* finder, IGrouper* grouper, Option opt, const sn_vector<std::pair<int, int>>& chainPairs, RegistrationObject* parent)
		:RegistrationObject(parent), opt(opt), m_finder(finder), m_grouper(grouper)
	{
		m_pairs = std::make_shared<sn_vector<PairInfo>>();

		gen_neighbors(finder, grouper);
		gen_running_pairs(m_finder, m_grouper, opt.skipZeroGroup);

		auto tmp = finder->support_types();
		CorrPointType cloudType;
		for (auto& t : tmp)
		{
			if (t.classType == CorrPointClass_e::CLASS_REF || t.classType == CorrPointClass_e::CLASS_REF_WITH_ID)
				;
			else
				cloudType = t;
		}
		auto cmp = [](const PairInfo& v1, const PairInfo& v2)
		{
			if (v1.site1 != v2.site1)
				return v1.site1 < v2.site1;
			return v1.site2 < v2.site2;
		};
		std::sort(m_pairs->begin(), m_pairs->end(), cmp);
		auto backupSz = m_pairs->size();
		for(auto& t : chainPairs)
		{
			PairInfo info;
			info.site1 = t.first;
			info.site2 = t.second;
			info.add_type(cloudType);
			auto pos = std::lower_bound(m_pairs->data(), m_pairs->data() + backupSz, info, cmp) - m_pairs->data();
			if(pos >= 0 && pos < backupSz)
			{
				auto& v1 = m_pairs->at(pos);
				if (v1.site1 == info.site1 && v1.site2 == info.site2)
					continue;
			}
			m_pairs->push_back(info);
		}
		m_default = new DefaultRunningPairs(m_pairs, this);
	}

	bool FastRunningPairs::has_next()
	{
		return m_default->has_next();
	}

	int FastRunningPairs::next_buf(PairInfo** ppInfo, int num)
	{
		return m_default->next_buf(ppInfo, num);
	}

	int FastRunningPairs::pairs_size()
	{
		return m_default->pairs_size();
	}

	bool FastRunningPairs::reset()
	{
		return m_default->reset();
	}

	bool FastRunningPairs::update(IFinder* finder, IGrouper* grouper)
	{
		return true;
	}

	static void ref_connect(int i1, int i2, set<CorrPointType>& types, IFinder::Output& datas, IFinder* finder, const std::set<CorrPointType>& refTypes)
	{
		types.clear();
		// ref check
		FinderBuffer finderBuf;
		for (auto& t : refTypes)
		{
			int iRet = finder->get_corr_points_d(i1, i2, t, datas, finderBuf);
			if (iRet != 0)
				continue;
			if (datas[0].size() <= 0)
				continue;
			types.insert(t);
		}
		return;
	}
	int FastRunningPairs::gen_running_pairs(IFinder* finder, IGrouper* grouper, bool skipZeroGroup)
	{
		const int conditionNum = skipZeroGroup ? 0 : -1;
		sn_vector<int> sToGroup(finder->frame_size(), -1);
		auto& groupInfo = grouper->group_info();
		for (auto& g : groupInfo)
			for (auto& s : g)
				sToGroup[s] = &g - &groupInfo.front();

		sn_vector<double> vs;
		for (auto& g : groupInfo)
		{
			if (g.size() <= 2)
				continue;
			double maxLen = -1;
			int s1 = -1, s2 = -1;
			for (int i = 0; i < g.size(); ++i)
				for (int j = i + 1; j < g.size(); ++j)
				{
					auto len = (finder->center(g[i]) - finder->center(g[j])).squaredNorm();
					if (len <= maxLen)
						continue;
					maxLen = len;
					s1 = g[i];
					s2 = g[j];
				}
			if (maxLen <= opt.fastPairInGroupDisThre * opt.fastPairInGroupDisThre)
				s1 = s2 = g[0];
			for (auto& s : g)
			{
				if (s == s1 || s == s2)
					continue;
				m_neighbors[s].clear();
			}
		}

		
		auto& pairs = m_pairs;
		int lastSz = pairs->size();
		/*---------------------- buf -----------------------*/
		pairs->clear();

		auto tmp = finder->support_types();
		std::set<CorrPointType> refTypes;
		CorrPointType cloudType;
		for (auto& t : tmp)
		{
			if (t.classType == CorrPointClass_e::CLASS_REF || t.classType == CorrPointClass_e::CLASS_REF_WITH_ID)
				refTypes.insert(t);
			else
				cloudType = t;
		}
		/*--------------------------------------------------*/
		BitFlagVec flags, flagsRef;
		int64_t frameSz = finder->frame_size();
		flags.assign(frameSz * frameSz, false);
		flagsRef.assign(frameSz * frameSz, false);

		{
			sn_vector<sn_vector<bool>> gFlags;
			gFlags.resize(groupInfo.size());
			for (auto& t : gFlags)
				t.assign(groupInfo.size(), false);
			IFinder::Output datas;
			sn_vector<bool> flag;
			set<CorrPointType> exTypes;
			int64_t frameSz = finder->frame_size();
			for (int64_t currentFrameid = 0; currentFrameid != frameSz; ++currentFrameid)
			{
				if (sToGroup[currentFrameid] <= conditionNum) continue;
				auto& neighbors = m_neighbors[currentFrameid];
				flag.assign(groupInfo.size(), false);
				flag[sToGroup[currentFrameid]] = true;	//对自己组
				for (auto& other : neighbors)
				{
					if (sToGroup[other] < 0) continue;	//那一组已匹配过
					if (other <= currentFrameid) continue;//只允许currentFrameid比较大
					if (flag[sToGroup[other]]) continue;//编辑该组已匹配(对于当前帧)
					flag[sToGroup[other]] = true;
					bool cloudConnected = true;
					//if (!finderFine->has_connection(currentFrameid, other))
					//	if (!finder->has_connection(currentFrameid, other))
					//		cloudConnected = false;
					ref_connect(other, currentFrameid, exTypes, datas, finder, refTypes);
					if (!cloudConnected && exTypes.empty())
						continue;

					flag[sToGroup[other]] = true;

					//初始化时，在外面一起生成运行对
					flags.set_flag(currentFrameid * frameSz + other, cloudConnected);//有点云接触
					flagsRef.set_flag(currentFrameid * frameSz + other, exTypes.size() >= 1);//有公共标志点
				}
			}
		}

		//get
		set<CorrPointType> buf;
		IFinder::Output datas;
		int sz = 0;
		for (int gId1 = 0; gId1 < grouper->group_info().size(); ++gId1)
		{
			for (int gId2 = 0; gId2 < grouper->group_info().size(); ++gId2)
			{
				if (gId1 == gId2)
					continue;
				auto& g1 = grouper->group_info()[gId1];
				auto& g2 = grouper->group_info()[gId2];
				for (auto& i1 : g1)
					for (auto& i2 : g2)
					{
						if (!flagsRef[i1 * frameSz + i2] && !flags[i1 * frameSz + i2])
							continue;
						++sz;
					}
			}
		}
		if (sz > 0)
			pairs->reserve(sz);
		for (int gId1 = 0; gId1 < grouper->group_info().size(); ++gId1)
		{
			for (int gId2 = 0; gId2 < grouper->group_info().size(); ++gId2)
			{
				if (gId1 == gId2)
					continue;
				auto& g1 = grouper->group_info()[gId1];
				auto& g2 = grouper->group_info()[gId2];
				for (auto& i1 : g1)
					for (auto& i2 : g2)
					{
						if (!flagsRef[i1 * frameSz + i2] && !flags[i1 * frameSz + i2])
							continue;
						buf.clear();
						if (flagsRef[i1 * frameSz + i2])
							ref_connect(i1, i2, buf, datas, finder, refTypes);
						if (flags[i1 * frameSz + i2])
						{
							buf.insert(cloudType);
						}
						PairInfo info;
						info.site1 = i1;
						info.site2 = i2;
						for (auto& t : buf)
							info.add_type(t);
						if (i1 < i2)
							std::swap(info.site1, info.site2);
						pairs->push_back(info);
					}
			}
		}


		//remove same
		if (!pairs->empty() && lastSz < pairs->size())
		{
			auto p0 = &pairs->at(0);
			std::sort(p0 + lastSz, p0 + pairs->size(), [](const PairInfo& i1, const PairInfo& i2)
			{
				if (i1.site1 != i2.site1)
					return i1.site1 < i2.site1;
				return i1.site2 < i2.site2;
			});
			auto iter = std::unique(p0 + lastSz, p0 + pairs->size(), [](const PairInfo& i1, const PairInfo& i2)
			{
				return i1.site1 == i2.site1 && i1.site2 == i2.site2;
			});
			auto sz = iter - p0;
			if (sz == 0)
				pairs->clear();
			else
				pairs->resize(sz);
		}

		log("initial size running pairs size is: " + to_string(pairs->size()));

		return 0;
	}

	void FastRunningPairs::gen_neighbors(IFinder* finder, IGrouper* grouper)
	{
		sn_vector<int> sToGroup(finder->frame_size(), -1);
		auto& groupInfo = grouper->group_info();
		for (auto& g : groupInfo)
			for (auto& s : g)
				sToGroup[s] = &g - &groupInfo.front();

		m_neighbors.clear();
		m_neighbors.resize(finder->frame_size());
		auto calc_center_Body = [&](uint64_t s, uint64_t e) ->void
		{
			sn_vector<KdTree<Vector3d>::DistanceType> dis2;
			sn_vector<pair<int, double>> buf;
			for (size_t id = s; id != e; ++id)
			{
				if (sToGroup[id] < 0)
					continue;
				buf.clear();
				auto r1 = finder->frame_radiaus(id);
				for (int i = 0; i < finder->frame_size(); ++i)
				{
					if (sToGroup[i] < 0)
						continue;
					if (sToGroup[i] == sToGroup[id])
						continue;
					auto d2 = (finder->center(i) - finder->center(id)).squaredNorm();
					auto rdis = finder->frame_radiaus(i) + r1;
					if (d2 > rdis * rdis)
						continue;
					buf.push_back(pair<int, double>(i, d2));
				}
				std::sort(buf.begin(), buf.end(), [](const pair<int, double>& p1, pair<int, double>& p2)->bool{
					return p1.second < p2.second;
				});
				for (auto& t : buf)
					m_neighbors[id].push_back(t.first);
			}
		};
		if (_useTBB)
			RegistrationHelper::tbb_run(0, finder->frame_size(), calc_center_Body);
		else
			RegistrationHelper::tbb_run(0, finder->frame_size(), calc_center_Body, 1);

		return;
	}
} // namespace Sn3DAlgorithm
