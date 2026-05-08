#include "OnePerGroupPair.h"
#include "DefaultRunningPairs.h"
#include "../InterFaces/IGrouper.h"
#include "../RegistrationHelper.h"
#include <commonTool.h>
#include "../InterFaces/IFinder.h"
#include <DebugHelper.h>
#include <algorithm>
#include <cstdlib>
#include <limits>
#include <string>

using namespace std;
using namespace Eigen;

	static bool get_env_flag(const char* name, bool defaultValue)
	{
		const char* value = std::getenv(name);
		if (!value)
			return defaultValue;
		const std::string text(value);
		return text == "1" || text == "true" || text == "TRUE" || text == "on" || text == "ON" || text == "yes" || text == "YES";
	}

	static int get_env_int(const char* name, int defaultValue)
	{
		const char* value = std::getenv(name);
		return value ? std::atoi(value) : defaultValue;
	}

	static double get_env_double(const char* name, double defaultValue)
	{
		const char* value = std::getenv(name);
		return value ? std::atof(value) : defaultValue;
	}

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
		std::vector<PairInfo> rawPairInfos;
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
		const char* qualityPolicyEnv = std::getenv("SLAM_PAIR_QUALITY_POLICY");
		const std::string qualityPolicy = qualityPolicyEnv ? qualityPolicyEnv : "";
		const bool enableQualityPolicy = qualityPolicy == "distance_rank_v1"
			|| qualityPolicy == "distance_rank_v1_guard"
			|| qualityPolicy == "distance_rank_v1_bridge"
			|| qualityPolicy == "distance_rank_v2"
			|| qualityPolicy == "distance_weight_floor_v1";
		int qualityPolicyDroppedPairs = 0;
		int qualityLowDegreeRestoredPairs = 0;
		int qualityLowDegreeRepairedGroups = 0;
		if (enableQualityPolicy)
			LogInfo("OnePerGroupPair::update: enabling quality-aware policy from SLAM_PAIR_QUALITY_POLICY={}", qualityPolicy);
		else if (qualityPolicyEnv && !qualityPolicy.empty())
			LogInfo("OnePerGroupPair::update: ignoring unknown SLAM_PAIR_QUALITY_POLICY={}", qualityPolicy);
		const bool enableLongRangeReserve = get_env_flag("SLAM_PAIR_LONG_RANGE_RESERVE", false);
		const double longRangeReserveThr = get_env_double("SLAM_PAIR_LONG_RANGE_THRESHOLD", enableDistanceCap ? distanceCap : 80.0);
		const int longRangeReservePerGroup = std::max(0, get_env_int("SLAM_PAIR_LONG_RANGE_PER_GROUP", 1));
		int longRangeReserveRestoredPairs = 0;
		if (enableLongRangeReserve)
			LogInfo("OnePerGroupPair::update: enabling long-range reserve threshold={}, perGroup={}", longRangeReserveThr, longRangeReservePerGroup);
		const bool enableGraphProtect = get_env_flag("SLAM_PAIR_GRAPH_PROTECT", enableDistanceCap || enableBandTopKPolicy || enableQualityPolicy);
		int graphProtectRestoredPairs = 0;
		if (enableGraphProtect)
			LogInfo("OnePerGroupPair::update: enabling candidate group graph protection");
		const int defaultQualityMinGroupDegree = qualityPolicy == "distance_rank_v2" ? 16
			: (qualityPolicy == "distance_rank_v1_guard" ? 3 : 0);
		const int qualityMinGroupDegree = std::max(0, get_env_int("SLAM_PAIR_QUALITY_MIN_GROUP_DEGREE", defaultQualityMinGroupDegree));
		if (qualityPolicy == "distance_rank_v2" || qualityPolicy == "distance_rank_v1_guard")
			LogInfo("OnePerGroupPair::update: quality low-degree reserve policy={}, minGroupDegree={}", qualityPolicy, qualityMinGroupDegree);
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
		auto keepByQualityPolicy = [&](const IRunningPairs::PairInfo& info)
		{
			if (qualityPolicy == "distance_rank_v1" || qualityPolicy == "distance_rank_v1_guard")
			{
				if (info.diagDistance <= 60.0)
					return true;
				if (info.diagDistance <= 80.0)
					return keepByRank(info, 8);
				return keepByRank(info, 1);
			}
			if (qualityPolicy == "distance_rank_v1_bridge")
			{
				if (info.diagDistance <= 60.0)
					return true;
				if (info.diagDistance <= 80.0)
					return keepByRank(info, 8);
				return false;
			}
			if (qualityPolicy == "distance_rank_v2")
			{
				if (info.diagDistance <= 60.0)
					return true;
				if (info.diagDistance <= 80.0)
					return keepByRank(info, 10);
				return keepByRank(info, 1);
			}
			if (qualityPolicy == "distance_weight_floor_v1")
			{
				if (info.diagDistance <= 80.0)
					return true;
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
					rawPairInfos.push_back(infoBuf);
				}
			}
		rawPairInfos.shrink_to_fit();

		std::vector<char> keepFlags(rawPairInfos.size(), 0);
		std::vector<int> droppedIndices;
		droppedIndices.reserve(rawPairInfos.size());
		auto addKeptPair = [&](int pairIndex)
		{
			if (pairIndex < 0 || pairIndex >= static_cast<int>(rawPairInfos.size()) || keepFlags[pairIndex])
				return false;
			keepFlags[pairIndex] = 1;
			m_pairs->push_back(rawPairInfos[pairIndex]);
			return true;
		};
		for (int i = 0; i < static_cast<int>(rawPairInfos.size()); ++i)
		{
			const auto& info = rawPairInfos[i];
			bool keepPair = true;
			if (enableDistanceCap && info.diagDistance > distanceCap)
			{
				keepPair = false;
				++distanceCapDroppedPairs;
			}
			if (keepPair && enableBandTopKPolicy && !keepByBandTopKPolicy(info))
			{
				keepPair = false;
				++bandTopKDroppedPairs;
			}
			if (keepPair && enableQualityPolicy && !keepByQualityPolicy(info))
			{
				keepPair = false;
				++qualityPolicyDroppedPairs;
			}
			if (keepPair)
				addKeptPair(i);
			else
				droppedIndices.push_back(i);
		}

		auto sortedDroppedIndices = droppedIndices;
		std::sort(sortedDroppedIndices.begin(), sortedDroppedIndices.end(), [&](int lhs, int rhs)
		{
			const auto& a = rawPairInfos[lhs];
			const auto& b = rawPairInfos[rhs];
			if (a.diagDistance != b.diagDistance)
				return a.diagDistance < b.diagDistance;
			return a.diagRankInGroupPair < b.diagRankInGroupPair;
		});
		auto restorePair = [&](int pairIndex, int& counter)
		{
			if (addKeptPair(pairIndex))
			{
				++counter;
				return true;
			}
			return false;
		};

		auto calcCandidateGroupDegree = [&]()
		{
			std::vector<int> groupDegree(gInfo.size(), 0);
			for (int i = 0; i < static_cast<int>(rawPairInfos.size()); ++i)
			{
				if (!keepFlags[i])
					continue;
				const auto& info = rawPairInfos[i];
				const int g1 = info.diagGroup1;
				const int g2 = info.diagGroup2;
				if (g1 < 0 || g2 < 0 || g1 >= gInfo.size() || g2 >= gInfo.size() || g1 == g2)
					continue;
				++groupDegree[g1];
				++groupDegree[g2];
			}
			return groupDegree;
		};

		struct CandidateDegreeStats
		{
			int minDegree = 0;
			double avgDegree = 0.0;
			int p95Degree = 0;
			int maxDegree = 0;
			int lowDegreeGroups = 0;
		};
		auto calcUniqueCandidateGroupDegree = [&]()
		{
			const int groupSz = static_cast<int>(gInfo.size());
			std::vector<std::vector<char>> adjacency(groupSz, std::vector<char>(groupSz, 0));
			std::vector<int> groupDegree(groupSz, 0);
			for (int i = 0; i < static_cast<int>(rawPairInfos.size()); ++i)
			{
				if (!keepFlags[i])
					continue;
				const auto& info = rawPairInfos[i];
				const int g1 = info.diagGroup1;
				const int g2 = info.diagGroup2;
				if (g1 < 0 || g2 < 0 || g1 >= groupSz || g2 >= groupSz || g1 == g2 || adjacency[g1][g2])
					continue;
				adjacency[g1][g2] = 1;
				adjacency[g2][g1] = 1;
				++groupDegree[g1];
				++groupDegree[g2];
			}
			return groupDegree;
		};
		auto calcCandidateDegreeStats = [&](const std::vector<int>& groupDegree)
		{
			CandidateDegreeStats stats;
			std::vector<int> activeDegrees;
			activeDegrees.reserve(groupDegree.size());
			for (int g = 0; g < static_cast<int>(groupDegree.size()); ++g)
			{
				if (gInfo[g].empty())
					continue;
				activeDegrees.push_back(groupDegree[g]);
				stats.avgDegree += groupDegree[g];
				if (groupDegree[g] < qualityMinGroupDegree)
					++stats.lowDegreeGroups;
			}
			if (activeDegrees.empty())
				return stats;
			std::sort(activeDegrees.begin(), activeDegrees.end());
			stats.minDegree = activeDegrees.front();
			stats.maxDegree = activeDegrees.back();
			stats.p95Degree = activeDegrees[std::min(activeDegrees.size() - 1,
				static_cast<size_t>(activeDegrees.size() * 0.95))];
			stats.avgDegree /= static_cast<double>(activeDegrees.size());
			return stats;
		};
		auto hasKeptGroupEdge = [&](int group1, int group2)
		{
			for (int i = 0; i < static_cast<int>(rawPairInfos.size()); ++i)
			{
				if (!keepFlags[i])
					continue;
				const auto& info = rawPairInfos[i];
				if ((info.diagGroup1 == group1 && info.diagGroup2 == group2)
					|| (info.diagGroup1 == group2 && info.diagGroup2 == group1))
					return true;
			}
			return false;
		};
		CandidateDegreeStats qualityDegreeBeforeGuard;
		CandidateDegreeStats qualityDegreeAfterGuard;

		if (qualityPolicy == "distance_rank_v2" && qualityMinGroupDegree > 0)
		{
			auto groupDegree = calcCandidateGroupDegree();
			bool restored = true;
			while (restored)
			{
				restored = false;
				for (int pairIndex : sortedDroppedIndices)
				{
					if (keepFlags[pairIndex])
						continue;
					const auto& info = rawPairInfos[pairIndex];
					const int g1 = info.diagGroup1;
					const int g2 = info.diagGroup2;
					if (g1 < 0 || g2 < 0 || g1 >= groupDegree.size() || g2 >= groupDegree.size() || g1 == g2)
						continue;
					if (groupDegree[g1] >= qualityMinGroupDegree && groupDegree[g2] >= qualityMinGroupDegree)
						continue;
					const bool qualityEnough = info.diagDistance <= 80.0 || keepByRank(info, 1);
					if (!qualityEnough)
						continue;
					if (restorePair(pairIndex, qualityLowDegreeRestoredPairs))
					{
						++groupDegree[g1];
						++groupDegree[g2];
						restored = true;
					}
				}
			}
		}

		if (qualityPolicy == "distance_rank_v1_guard" && qualityMinGroupDegree > 0)
		{
			auto groupDegree = calcUniqueCandidateGroupDegree();
			qualityDegreeBeforeGuard = calcCandidateDegreeStats(groupDegree);
			bool restored = true;
			while (restored)
			{
				restored = false;
				for (int pairIndex : sortedDroppedIndices)
				{
					if (keepFlags[pairIndex])
						continue;
					const auto& info = rawPairInfos[pairIndex];
					const int g1 = info.diagGroup1;
					const int g2 = info.diagGroup2;
					if (g1 < 0 || g2 < 0 || g1 >= groupDegree.size() || g2 >= groupDegree.size() || g1 == g2)
						continue;
					if (groupDegree[g1] >= qualityMinGroupDegree && groupDegree[g2] >= qualityMinGroupDegree)
						continue;
					if (hasKeptGroupEdge(g1, g2))
						continue;
					// Guarded restore stays conservative: mid-range pairs are allowed, long-range pairs must be the best pair of that group pair.
					const bool qualityEnough = info.diagDistance <= 80.0 || keepByRank(info, 1);
					if (!qualityEnough)
						continue;
					if (restorePair(pairIndex, qualityLowDegreeRestoredPairs))
					{
						groupDegree = calcUniqueCandidateGroupDegree();
						restored = true;
						break;
					}
				}
			}
			qualityDegreeAfterGuard = calcCandidateDegreeStats(calcUniqueCandidateGroupDegree());
			qualityLowDegreeRepairedGroups = std::max(0, qualityDegreeBeforeGuard.lowDegreeGroups - qualityDegreeAfterGuard.lowDegreeGroups);
		}

		if (enableLongRangeReserve && longRangeReservePerGroup > 0)
		{
			std::vector<int> longRangeReserveCount(gInfo.size(), 0);
			for (int pairIndex : sortedDroppedIndices)
			{
				const auto& info = rawPairInfos[pairIndex];
				const int g1 = info.diagGroup1;
				const int g2 = info.diagGroup2;
				if (keepFlags[pairIndex] || info.diagDistance <= longRangeReserveThr
					|| g1 < 0 || g2 < 0 || g1 >= gInfo.size() || g2 >= gInfo.size())
					continue;
				if (longRangeReserveCount[g1] >= longRangeReservePerGroup
					&& longRangeReserveCount[g2] >= longRangeReservePerGroup)
					continue;
				if (restorePair(pairIndex, longRangeReserveRestoredPairs))
				{
					++longRangeReserveCount[g1];
					++longRangeReserveCount[g2];
				}
			}
		}

		struct CandidateGraphStats
		{
			int activeGroups = 0;
			int edgeCount = 0;
			int componentCount = 0;
			int largestComponentGroups = 0;
			int isolatedActiveGroups = 0;
			double largestComponentPct = 0.0;
		};
		auto calcCandidateGraphStats = [&](std::vector<int>* groupComponent) -> CandidateGraphStats
		{
			CandidateGraphStats stats;
			const int groupSz = static_cast<int>(gInfo.size());
			std::vector<std::vector<int>> adj(groupSz);
			std::vector<char> activeGroup(groupSz, 0);
			if (groupComponent)
				groupComponent->assign(groupSz, -1);
			for (int g = 0; g < groupSz; ++g)
			{
				activeGroup[g] = !gInfo[g].empty() ? 1 : 0;
				if (activeGroup[g])
					++stats.activeGroups;
			}
			for (int i = 0; i < static_cast<int>(rawPairInfos.size()); ++i)
			{
				if (!keepFlags[i])
					continue;
				const auto& info = rawPairInfos[i];
				const int g1 = info.diagGroup1;
				const int g2 = info.diagGroup2;
				if (g1 < 0 || g2 < 0 || g1 >= groupSz || g2 >= groupSz || g1 == g2)
					continue;
				adj[g1].push_back(g2);
				adj[g2].push_back(g1);
				++stats.edgeCount;
			}
			for (int g = 0; g < groupSz; ++g)
			{
				if (activeGroup[g] && adj[g].empty())
					++stats.isolatedActiveGroups;
			}
			std::vector<char> visited(groupSz, 0);
			std::vector<int> stack;
			for (int g = 0; g < groupSz; ++g)
			{
				if (!activeGroup[g] || visited[g])
					continue;
				const int componentId = stats.componentCount++;
				int componentSize = 0;
				stack.clear();
				stack.push_back(g);
				visited[g] = 1;
				if (groupComponent)
					(*groupComponent)[g] = componentId;
				while (!stack.empty())
				{
					const int cur = stack.back();
					stack.pop_back();
					++componentSize;
					for (int next : adj[cur])
					{
						if (next < 0 || next >= groupSz || !activeGroup[next] || visited[next])
							continue;
						visited[next] = 1;
						if (groupComponent)
							(*groupComponent)[next] = componentId;
						stack.push_back(next);
					}
				}
				stats.largestComponentGroups = std::max(stats.largestComponentGroups, componentSize);
			}
			stats.largestComponentPct = stats.activeGroups > 0
				? static_cast<double>(stats.largestComponentGroups) * 100.0 / static_cast<double>(stats.activeGroups)
				: 0.0;
			return stats;
		};

		CandidateGraphStats candidateGraphBeforeProtect = calcCandidateGraphStats(nullptr);
		if (enableGraphProtect && candidateGraphBeforeProtect.componentCount > 1)
		{
			while (true)
			{
				std::vector<int> groupComponent;
				auto graphStats = calcCandidateGraphStats(&groupComponent);
				if (graphStats.componentCount <= 1)
					break;
				bool restoredOne = false;
				for (int pairIndex : sortedDroppedIndices)
				{
					if (keepFlags[pairIndex])
						continue;
					const auto& info = rawPairInfos[pairIndex];
					const int g1 = info.diagGroup1;
					const int g2 = info.diagGroup2;
					if (g1 < 0 || g2 < 0 || g1 >= groupComponent.size() || g2 >= groupComponent.size())
						continue;
					if (groupComponent[g1] < 0 || groupComponent[g2] < 0 || groupComponent[g1] == groupComponent[g2])
						continue;
					restoredOne = restorePair(pairIndex, graphProtectRestoredPairs);
					break;
				}
				if (!restoredOne)
					break;
			}
		}
		CandidateGraphStats candidateGraphAfterProtect = calcCandidateGraphStats(nullptr);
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
		if (enableQualityPolicy)
		{
			LogInfo("OnePerGroupPair::update quality-policy applied: policy={}, rawSelectedPairs={}, keptSelectedPairs={}, droppedSelectedPairs={}",
				qualityPolicy, rawSelectedPairs, m_pairs->size(), qualityPolicyDroppedPairs);
			if (qualityPolicy == "distance_rank_v1_guard")
			{
				LogInfo("OnePerGroupPair::update quality-policy low-degree reserve: policy={}, minGroupDegree={}, restoredPairs={}, repairedGroups={}, degreeBefore[min={}, avg={}, p95={}, max={}, lowGroups={}], degreeAfter[min={}, avg={}, p95={}, max={}, lowGroups={}]",
					qualityPolicy, qualityMinGroupDegree, qualityLowDegreeRestoredPairs, qualityLowDegreeRepairedGroups,
					qualityDegreeBeforeGuard.minDegree, qualityDegreeBeforeGuard.avgDegree, qualityDegreeBeforeGuard.p95Degree,
					qualityDegreeBeforeGuard.maxDegree, qualityDegreeBeforeGuard.lowDegreeGroups,
					qualityDegreeAfterGuard.minDegree, qualityDegreeAfterGuard.avgDegree, qualityDegreeAfterGuard.p95Degree,
					qualityDegreeAfterGuard.maxDegree, qualityDegreeAfterGuard.lowDegreeGroups);
			}
			else if (qualityLowDegreeRestoredPairs > 0 || qualityPolicy == "distance_rank_v2")
			{
				LogInfo("OnePerGroupPair::update quality-policy low-degree reserve: policy={}, minGroupDegree={}, restoredPairs={}",
					qualityPolicy, qualityMinGroupDegree, qualityLowDegreeRestoredPairs);
			}
		}
		if (enableLongRangeReserve)
		{
			LogInfo("OnePerGroupPair::update long-range reserve: threshold={}, perGroup={}, restoredPairs={}",
				longRangeReserveThr, longRangeReservePerGroup, longRangeReserveRestoredPairs);
		}
		if (enableGraphProtect)
		{
			LogInfo("OnePerGroupPair::update graph-protect: before[activeGroups={}, edges={}, components={}, largestComponentPct={}%, isolatedActiveGroups={}], after[edges={}, components={}, largestComponentPct={}%, isolatedActiveGroups={}], restoredPairs={}",
				candidateGraphBeforeProtect.activeGroups,
				candidateGraphBeforeProtect.edgeCount,
				candidateGraphBeforeProtect.componentCount,
				candidateGraphBeforeProtect.largestComponentPct,
				candidateGraphBeforeProtect.isolatedActiveGroups,
				candidateGraphAfterProtect.edgeCount,
				candidateGraphAfterProtect.componentCount,
				candidateGraphAfterProtect.largestComponentPct,
				candidateGraphAfterProtect.isolatedActiveGroups,
				graphProtectRestoredPairs);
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
