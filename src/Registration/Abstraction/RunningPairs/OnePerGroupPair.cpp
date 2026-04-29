#include "OnePerGroupPair.h"
#include "DefaultRunningPairs.h"
#include "../InterFaces/IGrouper.h"
#include "../RegistrationHelper.h"
#include <commonTool.h>
#include "../InterFaces/IFinder.h"
#include <DebugHelper.h>
#include <cstdlib>
#include <limits>
#include <string>

using namespace std;
using namespace Eigen;

	struct OnePerGroupPair::PairBuildStats
	{
		int groupPairCount = 0;
		int nonEmptyGroupPairCount = 0;
		uint64_t candidateFramePairCount = 0;
		double selectedDistanceSum = 0.0;
		double selectedDistanceMin = std::numeric_limits<double>::max();
		double selectedDistanceMax = 0.0;
		std::vector<double> selectedDistances;

		void add_group_pair(size_t group1Size, size_t group2Size, const std::vector<double>& distances)
		{
			++groupPairCount;
			candidateFramePairCount += static_cast<uint64_t>(group1Size) * static_cast<uint64_t>(group2Size);
			if (!distances.empty())
				++nonEmptyGroupPairCount;
			for (double distance : distances)
			{
				selectedDistanceSum += distance;
				selectedDistanceMin = std::min(selectedDistanceMin, distance);
				selectedDistanceMax = std::max(selectedDistanceMax, distance);
				selectedDistances.push_back(distance);
			}
		}
	};

	OnePerGroupPair::OnePerGroupPair(IFinder* finder, IGrouper* grouper, Option opt, RegistrationObject* parent)
		:RegistrationObject(parent), opt(opt), m_finder(finder), m_grouper(grouper)
	{
		m_pairs = std::make_shared<std::vector<PairInfo>>();
		m_default = new DefaultRunningPairs(m_pairs, this);
		OnePerGroupPair::update(finder, grouper);
		LogInfo("OnePerGroupPair: {} pairs initially.", m_pairs->size());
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
		std::vector<double> pairDistances;
		PairInfo infoBuf;
		auto types = finder->support_types();
		const char* distanceCapEnv = std::getenv("SLAM_PAIR_DISTANCE_CAP");
		const double distanceCap = distanceCapEnv ? std::atof(distanceCapEnv) : 0.0;
		const bool enableDistanceCap = distanceCap > 0.0;
		int distanceCapDroppedPairs = 0;
		if (enableDistanceCap)
			LogInfo("OnePerGroupPair::update: enabling selected-pair distance cap from SLAM_PAIR_DISTANCE_CAP={}", distanceCap);
		const char* bandTopKPolicyEnv = std::getenv("SLAM_PAIR_BAND_TOPK_POLICY");
		const std::string bandTopKPolicy = bandTopKPolicyEnv ? bandTopKPolicyEnv : "";
		const bool enableBandTopKPolicy = bandTopKPolicy == "d70_all_d80_k5"
			|| bandTopKPolicy == "d60_all_d80_k5"
			|| bandTopKPolicy == "d50_all_d70_k5_d80_k3";
		int bandTopKDroppedPairs = 0;
		if (enableBandTopKPolicy)
			LogInfo("OnePerGroupPair::update: enabling band top-k policy from SLAM_PAIR_BAND_TOPK_POLICY={}", bandTopKPolicy);
		else if (bandTopKPolicyEnv && !bandTopKPolicy.empty())
			LogInfo("OnePerGroupPair::update: ignoring unknown SLAM_PAIR_BAND_TOPK_POLICY={}", bandTopKPolicy);
		auto keepByRank = [](const IRunningPairs::PairInfo& info, int topK)
		{
			return info.diagRankInGroupPair < 0 || info.diagRankInGroupPair < topK;
		};
		auto keepByBandTopKPolicy = [&](const IRunningPairs::PairInfo& info)
		{
			if (bandTopKPolicy == "d70_all_d80_k5")
			{
				if (info.diagDistance <= 70.0)
					return true;
				if (info.diagDistance <= 80.0)
					return keepByRank(info, 5);
				return false;
			}
			if (bandTopKPolicy == "d60_all_d80_k5")
			{
				if (info.diagDistance <= 60.0)
					return true;
				if (info.diagDistance <= 80.0)
					return keepByRank(info, 5);
				return false;
			}
			if (bandTopKPolicy == "d50_all_d70_k5_d80_k3")
			{
				if (info.diagDistance <= 50.0)
					return true;
				if (info.diagDistance <= 70.0)
					return keepByRank(info, 5);
				if (info.diagDistance <= 80.0)
					return keepByRank(info, 3);
				return false;
			}
			return true;
		};
		size_t minGroupSize = gInfo.empty() ? 0 : std::numeric_limits<size_t>::max();
		size_t maxGroupSize = 0;
		uint64_t totalGroupSize = 0;
		for (const auto& group : gInfo)
		{
			minGroupSize = std::min(minGroupSize, group.size());
			maxGroupSize = std::max(maxGroupSize, group.size());
			totalGroupSize += group.size();
		}
		const double avgGroupSize = gInfo.empty() ? 0.0 : static_cast<double>(totalGroupSize) / static_cast<double>(gInfo.size());
		LogInfo("OnePerGroupPair::update: gInfo.size()={}, types.size()={}, groupSize[min={}, avg={}, max={}]",
			gInfo.size(), types.size(), minGroupSize, avgGroupSize, maxGroupSize);
		PairBuildStats pairStats;
		for (auto& t : types)
			infoBuf.add_type(t);
		for (int g1 = 1; g1 < gInfo.size(); ++g1)
			for (int g2 = 0; g2 < g1; ++g2)
			{
				get_range_image_pairs(gInfo[g1], gInfo[g2], pairs, pairDistances, &pairStats);
				for (int pairIdx = 0; pairIdx < pairs.size(); ++pairIdx)
				{
					auto& pair = pairs[pairIdx];
					infoBuf.site1 = pair.first;
					infoBuf.site2 = pair.second;
					infoBuf.diagGroup1 = g1;
					infoBuf.diagGroup2 = g2;
					infoBuf.diagRankInGroupPair = pairIdx;
					infoBuf.diagSelectedInGroupPair = static_cast<int>(pairs.size());
					infoBuf.diagDistance = pairIdx < pairDistances.size() ? pairDistances[pairIdx] : 0.0;
					if (enableDistanceCap && infoBuf.diagDistance > distanceCap)
					{
						++distanceCapDroppedPairs;
						continue;
					}
					if (enableBandTopKPolicy && !keepByBandTopKPolicy(infoBuf))
					{
						++bandTopKDroppedPairs;
						continue;
					}
					m_pairs->push_back(infoBuf);
				}
			}
		double distanceAvg = 0.0;
		double distanceP95 = 0.0;
		double distanceMin = 0.0;
		if (!pairStats.selectedDistances.empty())
		{
			auto sortedDistances = pairStats.selectedDistances;
			sort(sortedDistances.begin(), sortedDistances.end());
			const size_t p95Index = std::min(sortedDistances.size() - 1,
				static_cast<size_t>(sortedDistances.size() * 0.95));
			distanceP95 = sortedDistances[p95Index];
			distanceAvg = pairStats.selectedDistanceSum / static_cast<double>(pairStats.selectedDistances.size());
			distanceMin = pairStats.selectedDistanceMin;
		}
		const auto rawSelectedPairs = pairStats.selectedDistances.size();
		LogInfo("OnePerGroupPair::update summary: groupPairs={}, nonEmptyGroupPairs={}, candidateFramePairs={}, rawSelectedPairs={}, selectedPairs={}, rawSelectedDistance[min={}, avg={}, p95={}, max={}]",
			pairStats.groupPairCount, pairStats.nonEmptyGroupPairCount, pairStats.candidateFramePairCount,
			rawSelectedPairs, m_pairs->size(), distanceMin, distanceAvg, distanceP95, pairStats.selectedDistanceMax);
		if (enableDistanceCap)
		{
			LogInfo("OnePerGroupPair::update distance-cap applied: cap={}, rawSelectedPairs={}, keptSelectedPairs={}, droppedSelectedPairs={}",
				distanceCap, rawSelectedPairs, m_pairs->size(), distanceCapDroppedPairs);
		}
		if (enableBandTopKPolicy)
		{
			LogInfo("OnePerGroupPair::update band-topk applied: policy={}, rawSelectedPairs={}, keptSelectedPairs={}, droppedSelectedPairs={}",
				bandTopKPolicy, rawSelectedPairs, m_pairs->size(), bandTopKDroppedPairs);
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
		const std::vector<int>& group2, std::vector<pair<int, int>>& pairs, std::vector<double>& distances, PairBuildStats* stats)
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
		distances.clear();
		std::vector<bool> used1(group1.size(), false), used2(group2.size(), false);
		for (int i = 0; i < items.size(); ++i)
		{
			if (used1[items[i].id1]) continue;
			if (used2[items[i].id2]) continue;
			pairs.emplace_back(group1[items[i].id1], group2[items[i].id2]);
			distances.push_back(items[i].dis);
			used1[items[i].id1] = true;
			used2[items[i].id2] = true;
		}
		if (stats)
			stats->add_group_pair(group1.size(), group2.size(), distances);
	}
