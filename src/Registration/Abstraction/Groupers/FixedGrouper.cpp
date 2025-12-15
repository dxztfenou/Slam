#include "FixedGrouper.h"
#include <map>
#include "../InterFaces/IFinder.h"

const std::vector<Eigen::Vector3d>& FixedGrouper::centers()
{
	return m_groupCenters;
}

int FixedGrouper::update_center(IFinder* finder)
{
	if (!finder) return -1;
	auto frameSz = finder->frame_size();
	m_groupCenters.resize(m_groupInfo.size());
	for (auto& g : m_groupInfo)
	{
		auto& c = m_groupCenters[&g - &m_groupInfo.front()];
		c.setZero();
		for (auto& frameId : g)
		{
			if (frameId < 0 || frameId >= frameSz)
				return -1;
			c += finder->center(frameId);
		}
		if (g.size() > 0)
			c /= static_cast<double>(g.size());
	}
	return 0;
}

const std::vector<std::vector<int>>& FixedGrouper::group_info()
{
	return m_groupInfo;
}

bool FixedGrouper::check_connections(const std::vector<std::vector<bool>>& connections, std::vector<std::vector<int>>& regions)
{
	regions.clear();

	if (0 != compute_region(m_groupInfo.size(), connections, regions))
		return false;

	return is_accepted(regions);
}

std::set<int> FixedGrouper::deleted_frames()
{
	return m_deletes;
}

int FixedGrouper::compute_region(int groupSz, const std::vector<std::vector<bool>>& connections, std::vector<std::vector<int>>& regions)
{
	if (groupSz <= 1 || connections.size() != groupSz)
		return -1;
	for (auto& f : connections)
		if (f.size() != groupSz)
			return -1;
	
	//start
	int color = 0;
	std::vector<int> flags;
	flags.reserve(groupSz);
	for (int i = 0; i < groupSz; ++i)
		flags.push_back(-i - 1);
	for (int g1 = 0; g1 < groupSz; ++g1)
		for (int g2 = g1 + 1; g2 < groupSz; ++g2)
		{
			if (!connections[g1][g2] && !connections[g2][g1])
				continue;
			if (flags[g1] < 0 && flags[g2] < 0)
			{
				flags[g1] = flags[g2] = color++;
				continue;
			}
			if (flags[g1] < 0 || flags[g2] < 0)
			{
				int c = std::max(flags[g1], flags[g2]);
				flags[g1] = flags[g2] = c;
				continue;
			}
			if (flags[g1] == flags[g2])
				continue;
			int to = std::min(flags[g1], flags[g2]);
			int other = std::max(flags[g1], flags[g2]);
			for (auto& c : flags)
				if (c == other)
					c = to;
		}

	std::map<int, int> cToIdx;
	int idx = 0;
	for (auto& c : flags)
	{
		if (cToIdx.find(c) != cToIdx.end())
			continue;

		cToIdx[c] = idx++;
	}
	regions.clear();
	regions.resize(cToIdx.size());
	for (int gId = 0; gId < groupSz; ++gId)
	{
		auto& f = flags[gId];
		idx = cToIdx[f];
		regions[idx].push_back(gId);
	}
	for (auto& region : regions)
		std::sort(region.begin(), region.end());
	std::sort(regions.begin(), regions.end(), [](const std::vector<int>& r1, const std::vector<int>& r2)
	{
		return r1.size() > r2.size();
	});

	return 0;
}
