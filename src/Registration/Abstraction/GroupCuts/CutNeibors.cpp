#include "CutNeibors.h"
#include "../InterFaces/IGrouper.h"
#include "../InterFaces/IRunningPairs.h"
#include <Abstraction/DebugHelper/DumpDataStructure.h>
#include <commonTool.h>
#include "Abstraction/RegistrationHelper.h"

using namespace std;

static int gen_surf_to_group(IGrouper* grouper, std::vector<int>& sToG)
{
	sToG.clear();
	int maxId = 0;
	for (auto& t : grouper->group_info())
		for (auto& frame : t)
		{
			if (frame < 0)
				return -1;
			maxId = std::max(maxId, frame);
		}
	sToG.assign(maxId + 1, -1);
	for (auto& t : grouper->group_info())
		for (auto& frame : t)
		{
			sToG[frame] = &t - &grouper->group_info().front();
		}
	return 0;
}

void CutNeighbors::flush_flag(const std::vector<int>& sToG,
	int groupSz, 
	IRunningPairs* pairs, 
	std::vector<std::vector<int>>& groupToGroup,
	std::vector<std::vector<bool>>& flags)
{
	flags.resize(groupSz);
	groupToGroup.resize(groupSz);
	for (auto& t : groupToGroup) t.clear();
	for (auto& flag : flags)
		flag.assign(groupSz, false);
	IRunningPairs::PairInfo* ppInfo = nullptr;
	pairs->reset();
	auto num = pairs->next_buf(&ppInfo, -1);
	for (int i = 0; i < num; ++i)
	{
		auto& info = ppInfo[i];
		auto g1 = sToG[info.site1];
		auto g2 = sToG[info.site2];
		if (g1 == g2)
			continue;
		flags[g1][g2] = true;
		flags[g2][g1] = true;
	}
	for (int g1 = 0; g1 < groupSz; ++g1)
	{
		for (int g2 = 0; g2 < groupSz; ++g2)
		{
			if (!flags[g1][g2])
				continue;
			groupToGroup[g1].push_back(g2);
		}
	}
	return;
}

	CutNeighborsForDental::CutNeighborsForDental(IFinder* finder, RegistrationObject* parent)
		:CutNeighbors(parent), m_finder(finder)
	{

	}

	void CutNeighborsForDental::flush_flag(const std::vector<int>& sToG, int groupSz, IRunningPairs* pairs, std::vector<std::vector<int>>& groupToGroup, std::vector<std::vector<bool>>& flags)
{
	flags.resize(groupSz);
	groupToGroup.resize(groupSz);
	for (auto& t : groupToGroup) t.clear();
	for (auto& flag : flags)
		flag.assign(groupSz, false);
	IRunningPairs::PairInfo* ppInfo = nullptr;
	pairs->reset();
	auto num = pairs->next_buf(&ppInfo, -1);
	for (int i = 0; i < num; ++i)
	{
		auto& info = ppInfo[i];
		auto g1 = sToG[info.site1];
		auto g2 = sToG[info.site2];
		if (g1 == g2)
			continue;
		//校验链接质量
		bool fine = false;
		fine = m_finder->has_connection(info.site1, info.site2);
		if (!fine)
			continue;
		flags[g1][g2] = true;
		flags[g2][g1] = true;
	}
	for (int g1 = 0; g1 < groupSz; ++g1)
	{
		for (int g2 = 0; g2 < groupSz; ++g2)
		{
			if (!flags[g1][g2])
				continue;
			groupToGroup[g1].push_back(g2);
		}
	}
	return;
}

	CutNeighborsForRegBaseSLAM::CutNeighborsForRegBaseSLAM(std::function<bool(int, int, FinderBuffer&, std::vector<double>&, IFinder::Output&)> connectCheck, RegistrationObject* parent)
		:CutNeighbors(parent), connectCheck(connectCheck)
	{

	}

	void CutNeighborsForRegBaseSLAM::flush_flag(const std::vector<int>& sToG, int groupSz, IRunningPairs* pairs, std::vector<std::vector<int>>& groupToGroup, std::vector<std::vector<bool>>& flags)
	{
		bool useTbb = this->use_tbb();
		flags.resize(groupSz);
		groupToGroup.resize(groupSz);
		for (auto& t : groupToGroup) t.clear();
		for (auto& flag : flags)
			flag.assign(groupSz, false);
		IRunningPairs::PairInfo* ppInfo = nullptr;
		pairs->reset();
		auto num = pairs->next_buf(&ppInfo, -1);
		std::vector<std::vector<int>> groupToPairs(groupSz);
		for (int i = 0; i < num; ++i)
		{
			auto& info = ppInfo[i];
			auto g1 = sToG[info.site1];
			auto g2 = sToG[info.site2];
			if (g1 == g2)
				continue;
			auto g = std::max(g1, g2);
			groupToPairs[g].push_back(i);
		}


		auto tbb_func = [&](uint64_t s, uint64_t e) ->void
		{
			FinderBuffer b1;
			std::vector<double> b2;
			IFinder::Output b3;
			for (size_t idx = s; idx != e; ++idx)
			{
				auto& ppId = groupToPairs[groupToPairs.size() - idx - 1];
				if (ppId.empty())
					continue;
				for (auto& id : ppId)
				{
					auto& info = ppInfo[id];
					auto g1 = sToG[info.site1];
					auto g2 = sToG[info.site2];
					auto g = std::max(g1, g2);
					auto gm = std::min(g1, g2);
					if (flags[g][gm])
						continue;
					//校验链接质量
					bool fine = false;
					fine = connectCheck(info.site1, info.site2, b1, b2, b3);
					if (!fine)
						continue;
					flags[g][gm] = true;
				}
			}
		};
		if (useTbb)
			RegistrationHelper::tbb_run(0, groupSz, tbb_func);
		else
			tbb_func(0, groupSz);

		for(int g1 = 0; g1 < groupSz; ++g1)
		{
			for(int g2 = g1 + 1; g2 < groupSz; ++g2)
			{
				if (flags[g2][g1])
					flags[g1][g2] = true;
			}
		}

		for (int g1 = 0; g1 < groupSz; ++g1)
		{
			for (int g2 = 0; g2 < groupSz; ++g2)
			{
				if (!flags[g1][g2])
					continue;
				groupToGroup[g1].push_back(g2);
			}
		}
		return;
	}

	CutNeighborsWithKey::CutNeighborsWithKey(
		std::function<bool(int, int, FinderBuffer&, std::vector<double>&, IFinder::Output&)> connectCheck, 
		const std::vector<int>& keys,
		RegistrationObject* parent)
		:CutNeighbors(parent), connectCheck(connectCheck), _keys(keys)
	{

	}

	void CutNeighborsWithKey::flush_flag(
		const std::vector<int>& sToG, 
		int groupSz, 
		IRunningPairs* pairs,
		std::vector<std::vector<int>>& groupToGroup, 
		std::vector<std::vector<bool>>& flags)
	{
		_isKeyG.assign(groupSz, false);
		for (auto& t : _keys)
		{
			if (sToG[t] < 0)
				continue;
			_isKeyG[sToG[t]] = true;
		}
		bool useTbb = this->use_tbb();
		flags.resize(groupSz);
		groupToGroup.resize(groupSz);
		for (auto& t : groupToGroup) t.clear();
		for (auto& flag : flags)
			flag.assign(groupSz, false);
		IRunningPairs::PairInfo* ppInfo = nullptr;
		pairs->reset();
		auto num = pairs->next_buf(&ppInfo, -1);
		std::vector<std::vector<int>> groupToPairs(groupSz);
		for (int i = 0; i < num; ++i)
		{
			auto& info = ppInfo[i];
			auto g1 = sToG[info.site1];
			auto g2 = sToG[info.site2];
			if (g1 == g2)
				continue;
			auto g = std::max(g1, g2);
			groupToPairs[g].push_back(i);
		}


		auto tbb_func = [&](uint64_t s, uint64_t e) ->void
		{
			FinderBuffer b1;
			std::vector<double> b2;
			IFinder::Output b3;
			for (size_t idx = s; idx != e; ++idx)
			{
				auto& ppId = groupToPairs[groupToPairs.size() - idx - 1];
				if (ppId.empty())
					continue;
				for (auto& id : ppId)
				{
					auto& info = ppInfo[id];
					auto g1 = sToG[info.site1];
					auto g2 = sToG[info.site2];
					auto g = std::max(g1, g2);
					auto gm = std::min(g1, g2);
					if (flags[g][gm])
						continue;
					//校验链接质量
					bool fine = false;
					fine = connectCheck(info.site1, info.site2, b1, b2, b3);
					if (!fine)
						continue;
					flags[g][gm] = true;
				}
			}
		};
		if (useTbb)
			RegistrationHelper::tbb_run(0, groupSz, tbb_func);
		else
			tbb_func(0, groupSz);

		for (int g1 = 0; g1 < groupSz; ++g1)
		{
			for (int g2 = g1 + 1; g2 < groupSz; ++g2)
			{
				if (flags[g2][g1])
					flags[g1][g2] = true;
			}
		}

		for (int g1 = 0; g1 < groupSz; ++g1)
		{
			for (int g2 = 0; g2 < groupSz; ++g2)
			{
				if (!flags[g1][g2])
					continue;
				groupToGroup[g1].push_back(g2);
			}
		}
		return;
	}
	bool CutNeighborsWithKey::can_be_cut(int g1, int g2)
	{
		if (g1 < 0 || g2 < 0 || g1 >= _isKeyG.size() || g2 >= _isKeyG.size())
			return false;
		if (_isKeyG[g1] && _isKeyG[g2])
			return false;
		return true;
	}

CutNeighbors::CutNeighbors(RegistrationObject* parent)
	:RegistrationObject(parent)
{

}

bool CutNeighbors::is_cutted(int groupId1, int groupId2)
{
	if (groupId1 == groupId2)
		return true;
	if (groupId1 < 0 || groupId2 < 0 || groupId1 >= m_flags.size() || groupId2 >= m_flags.size())
		return true;
	return m_flags[groupId1][groupId2];
}

void CutNeighbors::cut(std::vector<std::vector<bool>>& m_flags, int gSz, const std::vector<std::vector<int>>& m_groupToGroup,
	const std::vector<std::vector<bool>>& m_gFlags,
	const std::vector<std::vector<bool>>& canBeCut)
{
	//删除子节点联系
	int cutNum = 0;
	int seedNum = 0;
	for (auto& t : m_groupToGroup)
		seedNum += t.size();
	RandEngine engine(seedNum);
	auto order = gen_random_order(engine, gSz);
	for(auto& g1 : order)
	{
		auto& vec1 = m_groupToGroup[g1];
		auto order2 = gen_random_order(engine, vec1.size());
		for(auto& i : order2)
		{
			for(int j = i + 1; j < vec1.size(); ++j)
			{
				auto g2 = vec1[i];
				auto g3 = vec1[j];
				if (g2 < canBeCut.size() && g3 < canBeCut.size())
				{
					if (!canBeCut[g2][g3])
						continue;
				}
				// 不相邻
				if (!m_gFlags[g2][g3] || !m_gFlags[g1][g2] || !m_gFlags[g1][g3])
					continue;
				// 被剪掉了导致不相邻
				if (m_flags[g2][g3] || m_flags[g1][g2] || m_flags[g1][g3])
					continue;
				auto& vec2 = m_groupToGroup[g2];
				auto& vec3 = m_groupToGroup[g3];
				int g4 = 0;
				bool cut = CutNeighbors::need_cut(g1, g2, g3, g4,
					vec1, vec2, vec3, m_gFlags, m_flags);
				if (!cut)
					continue;
				++cutNum;
				double dis = -1;
				auto c1 = g2;
				auto c2 = g3;
				m_flags[c1][c2] = true;
				m_flags[c2][c1] = true;
			}// j
		}// i
	}// each g

}

bool CutNeighbors::update(IGrouper* grouper, IRunningPairs* pairs)
{
	if (!grouper || !pairs)
		return false;
	if (0 != gen_surf_to_group(grouper, m_surfToGroup))
		return false;
	auto gSz = grouper->group_info().size();
	flush_flag(m_surfToGroup, gSz, pairs, m_groupToGroup, m_gFlags/*两个组是否有链接*/);
	m_canBeCut.resize(gSz);
	for (auto& t : m_canBeCut)
		t.assign(gSz, true);
	for (int i = 0; i < gSz; ++i)
	{
		for (int j = i; j < gSz; ++j)
		{
			m_canBeCut[i][j] = this->can_be_cut(i, j);
			m_canBeCut[j][i] = m_canBeCut[i][j];
		}
	}


	m_flags.resize(gSz);			// 被剪掉为true，否则为false，不要剪掉没有链接的两组
	for (auto& flag : m_flags)
		flag.assign(gSz, false);
	cut(m_flags, gSz, m_groupToGroup, m_gFlags, m_canBeCut);

	//log
	if (m_loged)
		return true;
	m_loged = true;
	IRunningPairs::PairInfo* ppInfo = nullptr;
	pairs->reset();
	auto num = pairs->next_buf(&ppInfo, -1);
	int remainPairs = 0;
	for (int i = 0; i < num; ++i)
	{
		auto& info = ppInfo[i];
		auto g1 = m_surfToGroup[info.site1];
		auto g2 = m_surfToGroup[info.site2];
		if (m_flags[g1][g2])
			continue;
		remainPairs++;
	}
	log("After cut, pairs num is: " + to_string(remainPairs));
	m_cutSize = remainPairs;

	return true;
}

bool CutNeighbors::need_cut(int g1,
	int g2,
	int g3, 
	int& g4,
	const std::vector<int>& vec1,
	const std::vector<int>& vec2, 
	const std::vector<int>& vec3, 
	const std::vector<std::vector<bool>>& gFlag,
	const std::vector<std::vector<bool>>& cutFlag)
{
	int idx1 = 0, idx2 = 0, idx3 = 0;
	auto is_connect = [&](int i1, int i2)->bool
	{
		auto b = gFlag[i1][i2];
		auto b2 = !cutFlag[i1][i2];
		return b && b2;
	};
	while (true)
	{
		int val = -1;
		while (true)
		{
			if (idx2 >= vec2.size())
				return false;
			if (idx3 >= vec3.size())
				return false;
			if (vec2[idx2] == vec3[idx3])
			{
				auto t = vec2[idx2];
				++idx2;
				++idx3;
				if (t == g1)
					continue;
				if (is_connect(g2, t) && is_connect(g3, t))
				{
					val = t;
					break;
				}
				continue;
			}
			if (vec2[idx2] < vec3[idx3])
				++idx2;
			else
				++idx3;
		}
		if (val < 0)
			return false;
		while (true)
		{
			if (idx1 >= vec1.size())
			{
				return false;
			}
			if (vec1[idx1] == val && is_connect(g1, val))
			{
				if (!is_connect(g1, val))
					break;//继续下一个
				g4 = val;
				return true;
			}
			if (vec1[idx1] > val)
			{
				return false;
			}
			++idx1;
		}
	}
	return true;
}

