#include "DefaultGrouper.h"
#include "../InterFaces/IFinder.h"

DefaultGrouper::DefaultGrouper(IFinder* finder, Option opt, RegistrationObject* parent)
	:RegistrationObject(parent), opt(opt)
{
	if (!finder)
		return;
	auto frameSz = finder->frame_size();
	if (frameSz <= 0)
		return;
	m_totalFrameSize = frameSz;
	m_groupInfo.resize(frameSz);
	for (auto& g : m_groupInfo)
		g.push_back(&g - &m_groupInfo.front());
	m_groupCenters.resize(frameSz);
	for (int i = 0; i < frameSz; ++i)
	{
		m_groupCenters[i] = finder->center(i);
	}
	return;
}

DefaultGrouper::DefaultGrouper(IFinder* finder, const std::vector<bool>& validFlag, Option opt, RegistrationObject* parent)
	:RegistrationObject(parent), opt(opt)
{
	if (!finder)
		return;
	auto frameSz = finder->frame_size();
	if (frameSz <= 0)
		return;
	m_totalFrameSize = 0;
	for(int i = 0; i < frameSz; ++i)
	{
		if (validFlag.size() > i && !validFlag[i])
			continue;
		++m_totalFrameSize;
		m_groupInfo.push_back(std::vector<int>());
		m_groupInfo.back().push_back(i);
		m_groupCenters.push_back(finder->center(i));
	}
	return;
}


DefaultGrouper::DefaultGrouper(IFinder* finder, const std::vector<std::vector<int>>& groupInfo, Option opt, RegistrationObject* parent)
	:RegistrationObject(parent), opt(opt)
{
	if (!finder)
		return;
	if (groupInfo.size() <= 0)
		return;
	for (auto& g : groupInfo)
		if (g.size() == 0)
			return;
	
	m_groupInfo = groupInfo;
	m_totalFrameSize = 0;
	for (auto& t : groupInfo)
		m_totalFrameSize += t.size();
	m_groupCenters.resize(groupInfo.size());
	for (int i = 0; i < groupInfo.size(); ++i)
	{
		auto& c = m_groupCenters[i];
		c.setZero();
		double sz = 0.0;
		for (auto& frame : groupInfo[i])
			c += finder->center(frame),
			sz += 1.0;
		if (sz > 0)
			c /= sz;
	}
	return;
}

bool DefaultGrouper::is_accepted(const std::vector<std::vector<int>>& regions)
{
	if (m_totalFrameSize <= 0)//not init
		return false;
	if (opt.supportMultiRegion)
		return true;
	//这个模式下，只保留一个区域。已删除的也加入计数
	double deleteSz = deleted_frames().size();
	for (int i = 1; i < regions.size(); ++i)
	{
		for (auto& gId : regions[i])
		{
			deleteSz += group_info()[gId].size();
		}
	}
	if (opt.maxDeleteFrameRate >= 0.0)
	{
		//删掉了过多的帧
		double percentage = deleteSz / (double)m_totalFrameSize;
		if (percentage > opt.maxDeleteFrameRate)
			return false;
	}
	if (opt.maxDeleteFrameNum >= 0)
	{
		if (deleteSz > opt.maxDeleteFrameNum)
			return false;
	}
	//虽然删帧，但是没有超出范围
	return true;
}

bool DefaultGrouper::update_groups(const std::vector<std::vector<int>>& regions)
{
	if (m_totalFrameSize <= 0)//not init
		return false;
	if (opt.supportMultiRegion)
		return true;
	if (regions.size() <= 0)
		return false;
	auto& region = regions[0];
	if (region.size() <= 0)
		return false;

	//更新分组、中心点(会影响外界RT正确性)
	auto backUp = m_groupInfo;
	auto centers = m_groupCenters;
	m_groupInfo.clear();
	m_groupCenters.clear();
	for (auto& g : region)
		m_groupInfo.push_back(backUp[g]),
		m_groupCenters.push_back(centers[g]);
	//更新删帧
	auto sz0 = m_deletes.size();
	for (int i = 1; i < regions.size(); ++i)
		for (auto& g : regions[i])
		{
			if (g < 0 || g >= backUp.size())
			{
				return false;
			}
			for (auto& f : backUp[g])
				m_deletes.insert(f);
		}
	log(std::to_string(m_deletes.size() - sz0) + " frames add to deleted.");

	return true;
}


NullGrouper::NullGrouper(RegistrationObject* parent)
	:RegistrationObject(parent)
{
}

const std::vector<Eigen::Vector3d>& NullGrouper::centers()
{
	return nullCenter;
}

int NullGrouper::update_center(IFinder* finder)
{
	return -1;
}

const std::vector<std::vector<int>>& NullGrouper::group_info()
{
	return nullGroup;
}

bool NullGrouper::check_connections(const std::vector<std::vector<bool>>& connections, std::vector<std::vector<int>>& regions)
{
	return false;
}

std::set<int> NullGrouper::deleted_frames()
{
	return nullSet;
}

bool NullGrouper::update_groups(const std::vector<std::vector<int>>& regions)
{
	return false;
}
