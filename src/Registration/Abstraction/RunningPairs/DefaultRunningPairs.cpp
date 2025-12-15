#include "DefaultRunningPairs.h"

DefaultRunningPairs::DefaultRunningPairs(int frameSz, std::set<CorrPointType> types, RegistrationObject* parent)
	:RegistrationObject(parent)
{
	m_pairs = std::make_shared<std::vector<PairInfo>>();
	if (frameSz <= 1)
		return;
	for (int i = 0; i < frameSz; ++i)
		for (int j = 0; j < frameSz; ++j)
		{
			if (i == j)
				continue;
			PairInfo info;
			info.site1 = i;
			info.site2 = j;
			for (auto& t : types)
				info.add_type(t);
			m_pairs->push_back(info);
		}
	m_current = 0;
}

DefaultRunningPairs::DefaultRunningPairs(std::shared_ptr<std::vector<PairInfo>> pairs, RegistrationObject* parent)
	:RegistrationObject(parent)
{
	if (!pairs.get())
	{
		m_pairs = std::make_shared<std::vector<PairInfo>>();
		return;
	}
	m_pairs = pairs;
}

bool DefaultRunningPairs::has_next()
{
	return m_current < m_pairs->size();
}

int DefaultRunningPairs::next_buf(PairInfo** ppInfo, int num)
{
	if (m_pairs->empty())
		return -1;
	if (!has_next())
	{
		return -1;
	}
	if (num <= 0)
	{
		num = m_pairs->size();
	}
	auto start = m_current;
	auto end = start + num;
	if (end > m_pairs->size())
		end = m_pairs->size();
	m_current = end;
	*ppInfo = &m_pairs->at(start);
	return end - start;
}

int DefaultRunningPairs::pairs_size()
{
	return m_pairs->size();
}

bool DefaultRunningPairs::reset()
{
	m_current = 0;
	return true;
}

bool DefaultRunningPairs::update(IFinder* finder, IGrouper* grouper)
{
	return true;
}
