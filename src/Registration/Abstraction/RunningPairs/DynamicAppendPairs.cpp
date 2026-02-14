#include "DynamicAppendPairs.h"
#include <DebugHelper.h>
#include "DefaultRunningPairs.h"
#include "../InterFaces/IGrouper.h"
#include <mutex>
#include <common/nearestSearch.h>
#include "../RegistrationHelper.h"
#include <iostream>
#include <fstream>
using namespace std;
using namespace Eigen;

	DynamicAppendPairs::DynamicAppendPairs(IFinder* finder, IGrouper* grouper, Option opt, RegistrationObject* parent)
		:RegistrationObject(parent), opt(opt), m_finder(finder), m_grouper(grouper)
	{
		LogInfo("[DEBUG] DynamicAppendPairs ctor: opt.searchRadius={}", opt.searchRadius);
		m_pairs = std::make_shared<std::vector<PairInfo>>();
		finder->init_corr_points();

		gen_neighbors(finder, grouper);
		gen_running_pairs(m_finder, m_grouper, false, opt.skipZeroGroup);
		m_default = new DefaultRunningPairs(m_pairs, this);
	}

	bool DynamicAppendPairs::has_next()
	{
		return m_default->has_next();
	}

	int DynamicAppendPairs::next_buf(PairInfo** ppInfo, int num)
	{
		return m_default->next_buf(ppInfo, num);
	}

	int DynamicAppendPairs::pairs_size()
	{
		return m_default->pairs_size();
	}

	bool DynamicAppendPairs::reset()
	{
		return m_default->reset();
	}

	bool DynamicAppendPairs::update(IFinder* finder, IGrouper* grouper)
	{
		if (!grouper || !finder)
			return false;
		finder->init_corr_points();
		if (0 != gen_running_pairs(finder, grouper, true, opt.skipZeroGroup))
		{
			return false;
		}
		return true;
	}

	int DynamicAppendPairs::gen_running_pairs(IFinder* finder, IGrouper* grouper, bool append, bool skipZeroGroup)
	{
		// [FIX] Ensure finder uses the correct search radius for has_connection checks
		// Without this, Finder might use a default small radius (e.g. 0.08) while we expect 35.0
		if (opt.searchRadius > 0.0)
			finder->update_search_radius(opt.searchRadius);

		const int conditionNum = skipZeroGroup ? 0 : -1;
		std::vector<int> sToGroup(finder->frame_size(), -1);
		auto& groupInfo = grouper->group_info();
		for (auto& g : groupInfo)
			for (auto& s : g)
				sToGroup[s] = &g - &groupInfo.front();
		auto& pairs = m_pairs;                                               //m_pairs引用给pairs
		int lastSz = pairs->size();
		/*---------------------- buf -----------------------*/
		std::vector<std::vector<bool>> existed;                    
		existed.resize(groupInfo.size());                    
		for (auto& t : existed)
			t.assign(groupInfo.size(), false);                              //初始化关联矩阵existed
		if (!append)
			pairs->clear();                                                 //执行这里
		else
		{
			for (auto& pair : *pairs)
			{
				int g1 = sToGroup[pair.site1];
				int g2 = sToGroup[pair.site2];
				if (g1 == g2 || g1 < 0 || g2 < 0)
					continue;
				existed[g1][g2] = existed[g2][g1] = true;                   //这里不执行，作用时如果预先设定了关联帧，则设定关联矩阵中相应位置为true
			}
		}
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
		auto is_connect_cloud = [&](int i, int j)
		{
			//LOG(INFO) << "[DEBUG_CONN] calling has_connection_f(" << i << ", " << j << ")";
			bool res = finder->has_connection(i, j);
			//LOG(INFO) << "[DEBUG_DAP] has_connection(" << i << ", " << j << ") returned " << (res ? "TRUE" : "FALSE");
			return res;
		};
		auto ref_connect = [&](int i1, int i2, set<CorrPointType>& types, IFinder::Output& datas)->bool             //判定框架点重合
		{
			if (opt.noRefCheck)
				return false;
			types.clear();
			// ref check
			FinderBuffer finderBuf;
			auto ret = false;
			for (auto& t : refTypes)
			{
				int iRet = finder->get_corr_points_d(i1, i2, t, datas, finderBuf);
				if (iRet != 0)
					continue;
				if (datas[0].size() <= 0)
					continue;
				ret = datas[0].size() >= 3;
				types.insert(t);
			}
			return ret;
		};
		/*--------------------------------------------------*/
		std::vector<std::vector<bool>> flags, flagsRef;                                                           //点云相交和标志点重合标记矩阵
		if (!append)
		{
			flags.resize(finder->frame_size());
			flagsRef.resize(finder->frame_size());
			for (auto& f : flags)
				f.assign(finder->frame_size(), false);
			for (auto& f : flagsRef)
				f.assign(finder->frame_size(), false);
		}

		std::mutex mtx;
		bool useCloud = false;
		{
			auto v = finder->support_types();
			for (auto& t : v)
				if (t.classType == CorrPointClass_e::CLASS_CLOUD)
					useCloud = true;
		}
		auto calc_center_Body = [&](uint64_t s, uint64_t e) ->void
		{
			std::vector<double> weights;
			IFinder::Output datas;
			std::vector<bool> flag;
			set<CorrPointType> exTypes;
			for (size_t id = s; id != e; ++id)
			{
				if (sToGroup[id] <= conditionNum)
					continue;
				auto& neighbors = m_neighbors[id];                                      //这里的neighbors可以断点看一下，找到了每一帧的相邻
				flag.assign(groupInfo.size(), false);
				flag[sToGroup[id]] = true;
				for (auto& other : neighbors)
				{
					if (sToGroup[other] < 0) 
						continue;
					if (other == id)
						continue;
					if (existed[sToGroup[id]][sToGroup[other]]) 
						continue;
					if (flag[sToGroup[other]]) 
						continue;
					//if (append)
					if(useCloud)
						flag[sToGroup[other]] = true;
					bool cloudConnected = is_connect_cloud(other, id);
					auto ret = ref_connect(other, id, exTypes, datas);
					if (opt.skipZeroGroup && sToGroup[other] == 0)               //不执行这一段
					{
						if (!cloudConnected)
							flag[sToGroup[other]] = false;
					}
					if (!cloudConnected && exTypes.empty())
						continue;
					if(cloudConnected || ret)
						flag[sToGroup[other]] = true;
					if (append)
					{
						//append mode
						mtx.lock();
						PairInfo info;
						info.site1 = id;
						info.site2 = other;
						if (!opt.alWaysUseAllCorrType)
						{
							for (auto& t : exTypes)
								info.add_type(t);
							info.add_type(cloudType);
						}
						else
						{
							for (auto& t : tmp)
								info.add_type(t);
						}
						if (id < other)
							std::swap(info.site1, info.site2);
						pairs->push_back(info);
						mtx.unlock();
					}
					else
					{
						//初始化时，在外面一起生成运行对                                          //前面还有flag标记当前帧的关联帧，这里把前面的判定结果填到标记矩阵里
						flags[id][other] = cloudConnected;//有点云接触
						flagsRef[id][other] = exTypes.size() >= 1;//有公共标志点
					}
				}
			}
		};
		{
			// Force synchronous execution to avoid Parallel/TBB issues and ensure logic runs
			//LogInfo("[DEBUG_DAP] Checkpoint: Starting calc_center_Body synchronously. Size={}", finder->frame_size());
			calc_center_Body(0, finder->frame_size());
			//LogInfo("[DEBUG_DAP] Checkpoint: Finished calc_center_Body.");
		}
		// append 分支使用与 OnePerGroupPair 一样的逻辑
		if (!append)
		{
			std::vector<std::vector<bool>> gFlags;
			gFlags.resize(groupInfo.size());
			for (auto& t : gFlags)
				t.assign(groupInfo.size(), false);
			for (int gId1 = 0; gId1 < grouper->group_info().size(); ++gId1)
			{
				for (int gId2 = 0; gId2 < grouper->group_info().size(); ++gId2)
				{
					if (gId1 == gId2)
						continue;
					auto& g1 = grouper->group_info()[gId1];
					auto& g2 = grouper->group_info()[gId2];
					for (auto& i : g1)
						for (auto& j : g2)
						{
							if (!flagsRef[i][j] && !flags[i][j])                                 //这里的逻辑是，两帧有关联那么两grouper就有关联？
								continue;
							gFlags[sToGroup[i]][sToGroup[j]] = true;
							gFlags[sToGroup[j]][sToGroup[i]] = true;
						}
				}
			}

			std::vector<bool> visited;
			for (int i = 0; i < m_neighbors.size(); ++i)
			{
				auto& neighbor = m_neighbors[i];
				visited.assign(groupInfo.size(), false);
				for (int j = 0; j < neighbor.size(); ++j)                         //一个帧的邻居，不是它自己，不是同组，不是已经设置为true了，就设置成true，否则把这个邻居标号设置成-1
				{
					auto& k = neighbor[j];
					if (k < 0)
						continue;
					if (k == i)
					{
						k = -1;
						continue;
					}
					//同一组
					if (sToGroup[i] == sToGroup[k])
					{
						// LogInfo("[DEBUG_DAP] Check {}->{} REJECT SAME_GROUP {}=={}", i, k, sToGroup[i], sToGroup[k]);
						k = -1;
						continue;
					}
					//已访问的组
					if (visited[sToGroup[k]])
					{
						// LogInfo("[DEBUG_DAP] Check {}->{} REJECT VISITED Group {}", i, k, sToGroup[k]);
						k = -1;
						continue;
					}
					visited[sToGroup[k]] = true;
					//已有链接
					if (gFlags[sToGroup[i]][sToGroup[k]])
					{
						// LogInfo("[DEBUG_DAP] Check {}->{} REJECT GFLAGS Group {}->{}", i, k, sToGroup[i], sToGroup[k]);
						k = -1;
						continue;
					}
					
					// LogInfo("[DEBUG_DAP] Check {}->{} Candidate Kept (OnePerGroup constraint)", i, k);
					//pass
					continue;
				}
				//remove -1
				int i1 = 0;
				int i2 = 0;
				for (; i2 < neighbor.size(); ++i2)
				{
					if (neighbor[i2] < 0)
						continue;
					if (i1 == i2)
						continue;
					neighbor[i1] = neighbor[i2];
					++i1;
				}
				neighbor.resize(i1);
			}
		}

		//get
		if (!append)                                                                 //关联边计数
		{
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
							if (!flagsRef[i1][i2] && !flags[i1][i2])
								continue;
							++sz;
						}
				}
			}
			if (sz > 0)
				pairs->reserve(sz);                                                                                   //啥意思？后面还没看，看一下pairs类型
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
							if (!flagsRef[i1][i2] && !flags[i1][i2])
								continue;
							buf.clear();
							if (flagsRef[i1][i2])
								ref_connect(i1, i2, buf, datas);
							if (flags[i1][i2] == true)
							{
								buf.insert(cloudType);
							}
							PairInfo info;
							info.site1 = i1;
							info.site2 = i2;
							if (!opt.alWaysUseAllCorrType)
							{
								for (auto& t : buf)
									info.add_type(t);
							}
							else
							{
								for (auto& t : tmp)
									info.add_type(t);
							}
							if (i1 < i2)
								std::swap(info.site1, info.site2);
							pairs->push_back(info);
						}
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

		if (!append)
		{
			log("initial size running pairs size is: " + to_string(pairs->size()));
		}

		return 0;
	}

	void DynamicAppendPairs::gen_neighbors(IFinder* finder, IGrouper* grouper)
	{
		std::vector<int> sToGroup(finder->frame_size(), -1);
		auto& groupInfo = grouper->group_info();
		for (auto& g : groupInfo)
			for (auto& s : g)
				sToGroup[s] = (int)(&g - &groupInfo.front());
		m_neighbors.clear();
		m_neighbors.resize(finder->frame_size());
		int ls = 0;
		if (opt.skipZeroGroup)
			ls = 1;

		auto calc_center_Body = [&](uint64_t s, uint64_t e) ->void
		{
			std::vector<KdTree<Vector3d>::DistanceType> dis2;
			std::vector<pair<int, double>> buf;
			for (size_t id = s; id != e; ++id)
			{
				if (sToGroup[id] < ls)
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
					
					auto rdis = finder->frame_radiaus(i) + r1 + opt.searchRadius;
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
		// RegistrationHelper::tbb_run (或 Parallel 类) 在某些环境下可能存在任务分配失败的问题
		// 为确保搜索逻辑百分之百执行，此处强制使用单线程
		calc_center_Body(0, finder->frame_size());
		
		return;
	}
