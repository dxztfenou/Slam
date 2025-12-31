#include "OnePerGroupPair.h"
#include "DefaultRunningPairs.h"
#include "../InterFaces/IGrouper.h"
#include "../RegistrationHelper.h"
#include <commonTool.h>
#include "../InterFaces/IFinder.h"
#include <DebugHelper.h>

using namespace std;
using namespace Eigen;

	OnePerGroupPair::OnePerGroupPair(IFinder* finder, IGrouper* grouper, Option opt, RegistrationObject* parent)
		:RegistrationObject(parent), opt(opt), m_finder(finder), m_grouper(grouper)
	{
		m_pairs = std::make_shared<std::vector<PairInfo>>();
		m_default = new DefaultRunningPairs(m_pairs, this);
		OnePerGroupPair::update(finder, grouper);
		log(to_string(m_pairs->size()) + " pairs initially.");
	}

	bool OnePerGroupPair::has_next()
	{
		return m_default->has_next();
	}

	int OnePerGroupPair::next_buf(PairInfo** ppInfo, int num)
	{
		return m_default->next_buf(ppInfo, num);
	}

	int OnePerGroupPair::pairs_size()
	{
		return m_default->pairs_size();
	}

	bool OnePerGroupPair::reset()
	{
		return m_default->reset();
	}

	bool OnePerGroupPair::update(IFinder* finder, IGrouper* grouper)
	{
		if (!m_default)
			return false;
		if (!grouper || !finder)
			return false;
		finder->init_corr_points();
		m_default->reset();
		m_pairs->clear();
		auto& gInfo = grouper->group_info();
		std::vector<pair<int, int>> pairs;
		PairInfo infoBuf;
		auto types = finder->support_types();
		LogInfo("OnePerGroupPair::update: gInfo.size()={}, types.size()={}", gInfo.size(), types.size());
		for (auto& t : types)
			infoBuf.add_type(t);
		for (int g1 = 1; g1 < gInfo.size(); ++g1)
			for (int g2 = 0; g2 < g1; ++g2)
			{
				get_range_image_pairs(gInfo[g1], gInfo[g2], pairs);
				for (auto& pair : pairs)
				{
					infoBuf.site1 = pair.first;
					infoBuf.site2 = pair.second;
					m_pairs->push_back(infoBuf);
				}
			}
		return true;
	}

	typedef struct OnePerGroupPairCPPItem
	{
		double dis = 0.0;
		int id1 = 0;
		int id2 = 0;
		OnePerGroupPairCPPItem() {}
		OnePerGroupPairCPPItem(double d, int d1, int d2) :dis(d), id1(d1), id2(d2) {}
		bool operator < (const OnePerGroupPairCPPItem& a) const
		{
			return dis < a.dis;
		}
	}Item;

	void OnePerGroupPair::get_range_image_pairs(const std::vector<int>& group1,
		const std::vector<int>& group2, std::vector<pair<int, int>>& pairs)
	{

		//计算全局重心
		std::vector<Vector3d> center1(group1.size()), center2(group2.size());
		for (int i = 0; i < group1.size(); ++i)
		{
			auto frameId = group1[i];
			center1[i] = m_finder->center(frameId);
		}
		for (int i = 0; i < group2.size(); ++i)
		{
			auto frameId = group2[i];
			center2[i] = m_finder->center(frameId);
		}

		//填充items
		std::vector<Item> items;
		items.reserve(group1.size() * group2.size());
		for (int i1 = 0; i1 < group1.size(); ++i1)
		{
			for (int i2 = 0; i2 < group2.size(); ++i2)
			{
				items.emplace_back((center1[i1] - center2[i2]).norm(), i1, i2);
			}
		}

		sort(items.begin(), items.end());

		//获得pairs
		pairs.clear();
		std::vector<bool> used1(group1.size(), false), used2(group2.size(), false);
		for (int i = 0; i < items.size(); ++i)
		{
			if (used1[items[i].id1]) continue;
			if (used2[items[i].id2]) continue;
			pairs.emplace_back(group1[items[i].id1], group2[items[i].id2]);
			used1[items[i].id1] = true;
			used2[items[i].id2] = true;
		}
	}
