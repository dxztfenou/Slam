#include "RegistrationPipelineImp.h"
#include "../Abstraction/AllHeader.h"
#include "../Abstraction/RegistrationHelper.h"
#include <Component/DebugHelper.h>
#include <CryptoBaseType.h>
#include <DataArchive/DataArchive.h>
#include <commonTool.h>
#include "Buffer.h"
#include <baseTypeIO/baseTypeIO.h>
#include "../Component/KeyFrameSelector.h"
#include "Parallel.h"
#include "../ExtremeNum/InGroupRegistration.h"

#define check_and_ret(f) { ret = f(); if(ret != RetVal_OK) return ret;}
#undef max
using namespace std;

	static bool option_ex_bool(const std::map<std::string, std::string>& map, const char* key)
	{
		auto iter = map.find(std::string(key));
		if (iter == map.end())
			return false;
		auto b = iter->second == std::string("true");
		return b;
	}

	static bool check_cloud_size(const RangeImage* cloud)
	{
		if (!cloud)
			return false;
		return cloud->get_vn() != 0;
	}

	RegistrationPipelineImp::RegistrationPipelineImp()
	{
	}

	RegistrationPipelineImp::~RegistrationPipelineImp()
	{
		// 清理所有动态分配的资源
		if (m_finder) { delete m_finder; m_finder = nullptr; }
		if (m_grouper) { delete m_grouper; m_grouper = nullptr; }
		if (m_pairs) { delete m_pairs; m_pairs = nullptr; }
		if (m_groupCut) { delete m_groupCut; m_groupCut = nullptr; }
		if (m_solver) { delete m_solver; m_solver = nullptr; }
		if (m_gen) { delete m_gen; m_gen = nullptr; }
		if (m_con) { delete m_con; m_con = nullptr; }
	}

	RetVal RegistrationPipelineImp::process(
		std::vector<RigidMatrix>& deltaRigids, 
		double& errorValue, 
		std::vector<bool>& isDel,
		const std::vector<const RangeImage*>* data,
		const Vector2Ref<Eigen::Vector3d>* refPoints,
		const Vector2Ref<Eigen::Vector3d>* refNormals, 
		RegGroupOpt			groupOp,
		RegGraphCut			regGraphCutOpt,
		RegIterationOpt		iterOpt, 
		RegSearchOpt		searchOpt,
		RegMultiRegionOpt	multiRegionOpt,
		RegAdvancedOpt		regAdvancedOpt,
		RegistrationObject* top,
		bool useInitPos,
		Registration::Buffer& buffer,
		CallbackProcFun func,
		std::map<std::string, std::string> optionEx)
	{
		if (!data || !top)
		{
			return RetVal_ILLEGAL_INPUT;
		}
		// 直接使用 std::vector（不再需要转换）
		std::vector<bool> localIsDel;
		
		auto threadN = regAdvancedOpt.threadNum;
		if (threadN <= 0)
			threadN = Parallel::sys_thread_num() - 2;
		top->set_tbb_thread_num(threadN);
		m_optionEx = optionEx;
		m_data = data;
		m_groupOpt = groupOp;
		m_regGraphCutOpt = regGraphCutOpt;
		m_iterOpt = iterOpt;
		m_searchOpt = searchOpt;
		m_multiRegionOpt = multiRegionOpt;
		m_regAdvancedOpt = regAdvancedOpt;
		m_top = top;
		m_refPoints = refPoints;
		m_refNormals = refNormals;
		m_useInitPos = useInitPos;
		m_pBuffer = &buffer;
		m_progress.set_callback(func);
		m_progress.reset_current();
		m_pInputDeltaRts = &localDeltaRigids;

		RetVal ret = RetVal_OK;
		try
		{
			dump();
			if (m_groupOpt.groupInfo)
				m_groupOpt.preGrouped = nullptr;
			// check
			if (!check_opt()) return RetVal_ILLEGAL_INPUT;
			flush_final_type();
			check_and_ret(create_finder);
			// 注意：精简版不需要 restore RT，因为 RangeImage 不会修改原始数据
			if (m_iterOpt.loopTime <= 0)
				return RetVal_ILLEGAL_INPUT;//延迟返回，以便转换数据格式
			check_and_ret(select_key_frame);                                              //各个求解器在这里定义的
			check_and_ret(create_grouper);
			check_and_ret(create_pairs);
			check_and_ret(create_group_cut);                                              //空的
			check_and_ret(create_solver);                                                 //eigen的稀疏求解器
			check_and_ret(create_matgen);
			check_and_ret(create_converage);

			//组内拼接
			if (groupOp.inGroupReg)                                                     //false
			{
				InGroupRegistration inreg(m_finder, m_grouper);
				inreg.process_ingroup(true, true, true, m_regAdvancedOpt.refWeight, m_inGroupRegNum, 0, m_dumpOnce);
			}

			RegProcessCallBack callBack;
			callBack.set_callback(func);

			RegistrationHelper::ExecOption oo;
			oo.maxRadius = m_searchOpt.maxRadius;
			oo.minRadius = m_searchOpt.minRadius;
			ret = RegistrationHelper::exec(m_gen, m_grouper, m_finder, m_pairs, m_groupCut, m_solver, m_con,
				RegistrationHelper::ExecOption(m_searchOpt.maxRadius, m_searchOpt.minRadius, &callBack),
				&errorValue);
			if (ret != RetVal_OK)
				return ret;

			auto deleted = m_grouper->deleted_frames();
			localIsDel.assign(m_finder->frame_size(), false);
			for (auto& f : deleted)
				localIsDel[f] = true;
			if (deleted.size() > 0)
				m_top->log("deleted frame num: " + to_string(deleted.size()));

			// 直接赋值（已经是 std::vector）
			deltaRigids = m_deltaRts;
			isDel = localIsDel;
		}
		catch (RetVal r)
		{
			ret = r;
		}
		catch (...)
		{
			m_top->log("exception in RegistrationPipelineImp::process");
			ret = RetVal_RUNNING_ERROR;
		}
		
		// 注意：资源清理由析构函数自动处理，无需手动清理
		return ret;
	}

	bool RegistrationPipelineImp::check_opt()
	{
		if (!m_top)
			return false;
		if (m_groupOpt.adjMeanDisThr <= 0 || m_groupOpt.minNumOfExtreme <= 0 || m_groupOpt.centerDiffThr <= 0)
		{
			m_top->log("grouper option is not right.");
			return false;
		}
		if (m_groupOpt.groupInfo)
		{

			std::set<int> counter;
			m_maxFrameInGroupOpt = -1;
			for (auto& t : *m_groupOpt.groupInfo)
			{
				for (auto& frameId : t)
				{
					if (frameId < 0 || counter.find(frameId) != counter.end())
					{
						m_top->log("grouper option is not right.");
						return false;
					}
					counter.insert(frameId);
					m_maxFrameInGroupOpt = std::max(m_maxFrameInGroupOpt, frameId);
				}
			}
		}

		if (m_iterOpt.convergence <= 0)
		{
			m_top->log("iter option is not right.");
			return false;
		}

		if (m_searchOpt.percentage > 100.0 || m_searchOpt.percentage < 50.0 || m_searchOpt.angleThre <= 0 || m_searchOpt.angleThre > 90.0
			|| m_searchOpt.maxRadius <= 0 || m_searchOpt.simplification <= 0)
		{
			m_top->log("search option is not right.");
			return false;
		}
		// 精简版不支持标志点，只检查 useCloud
		if (!m_searchOpt.useCloud)
		{
			m_top->log("search option is not right: useCloud must be true.");
			return false;
		}

		if (m_multiRegionOpt.support)
		{
			if (m_multiRegionOpt.maxDeleteFrameRate > 0.5)
			{
				m_top->log("multi region option is not right.");
				return false;
			}
		}

		return true;
	}

	RetVal RegistrationPipelineImp::create_finder()
	{
		if (!m_data || !m_top)
		{
			return RetVal_ILLEGAL_INPUT;
		}
		m_top->log("creating finder...");
		m_refs.clear();
		m_cams.clear();
		validFlag.clear();

		// 只处理 RangeImage 类型（直接使用 std::vector）
		const auto& data = *m_data;
		int deln = 0;
		for (auto& d : data)
		{
			if (!check_cloud_size(d))
			{
				++deln;
				validFlag.push_back(false);
			}
			else
				validFlag.push_back(true);
		}
		if (deln == data.size())
		{
			m_top->log("all frame's cloud size is 0!");
			return RetVal_ILLEGAL_INPUT;
		}
		else if(deln > 0)
		{
			m_top->log("Warning: Some frame's cloud size is 0!");
		}
		// 精简版不支持标志点，跳过标志点检查
		if (!m_useInitPos)
			m_deltaRts.assign(data.size(), RigidMatrix());
		else if (data.size() != m_pInputDeltaRts->size())
			return RetVal_ILLEGAL_INPUT;
		else
			m_deltaRts = *m_pInputDeltaRts;
		m_RT0 = m_deltaRts;
		// 精简版：不支持标志点，但需要保留 m_refs 用于 Grouper 接口（传入空数据）
		m_refs.assign(data.size(), VectorRef<RefPtsData>(m_refNA));
		m_cams.resize(data.size());
		for (auto& t : data)
		{
			if (!t)
				continue;
			auto id = &t - &data.front();
			m_RT0[id] = t->get_rigidMatrix();
			// 不读取标志点数据，保持 m_refs[id] 为空
			m_cams[id] = t->get_modified_camera_in_param();
		}

		auto useGlobalFinder = option_ex_bool(m_optionEx, "useGlobalFinder");
		FinderForRangeImage* p = nullptr;
		FinderForRangeImageG* pp = nullptr;
		// 不支持标志点，useRefPoint = false, useRefPointNoId = false
		if (useGlobalFinder)
		{
			pp = new FinderForRangeImageG(m_top, false, false, m_searchOpt.useCloud);
			pp->use_global_point(true);
			pp->set_max_num(20000);
			pp->use_radius_filter(true);
			pp->set_init_radius(m_searchOpt.maxRadius * 1.2);
			p = pp;
		}
		else
			p = new FinderForRangeImage(m_top, false, false, m_searchOpt.useCloud);
		m_finder = p;
		FinderForRangeImage::Option opt;
		opt.percentage = m_searchOpt.percentage;
		opt.maxRadius = m_searchOpt.maxRadius;
		opt.minCorrPointNum = 3.0;
		opt.simpleRate = m_searchOpt.simplification;
		opt.dotThre = std::cos(m_searchOpt.angleThre / 180.0 * M_PI);
		if (m_finalType == RegGroupOpt::Extreme || m_finalType == RegGroupOpt::Large)
		{
			if(!m_regAdvancedOpt.foreFinderUseAccurate)
				opt.useCamPos = true;
		}
		// 不支持标志点，始终传入空的 refPointsNoID
		// 转换为 std::vector 用于外部接口调用
		int ret = p->set_data(Data, refPointsNoIDNull, m_searchOpt.rejectPairs, DeltaRts, opt);
		if (pp != nullptr)
		{
			if (m_groupOpt.preGrouped && m_groupOpt.preGrouped->size() > 0 && option_ex_bool(m_optionEx, "globalFinderNoZero"))
			{
				auto& g0 = m_groupOpt.preGrouped->at(0);
				std::vector<bool> flags(pp->frame_size(), true);
				for (auto& t : g0)
					flags[t] = false;
				std::vector<int> seeds;
				for (int i = 0; i < flags.size(); ++i)
				{
					if (flags[i])
						seeds.push_back(i);
				}
				// 转换为 std::vector 用于外部接口调用
				pp->set_seed_frames(sseeds);
			}
			pp->init_corr_points();
		}
		if (0 != ret)
		{
			m_top->log("FinderForRangeImage::set_data failed!");
			return RetVal_ILLEGAL_INPUT;
		}
		m_top->log("frame size: " + to_string(m_finder->frame_size()));
		
		return RetVal_OK;
	}

	RetVal RegistrationPipelineImp::select_key_frame()
	{
		m_keyFrames.clear();
		if (m_regGraphCutOpt.type != m_regGraphCutOpt.CutWithKeyFrame)
		{
			return RetVal_OK;
		}
		auto useGlobalFinder = option_ex_bool(m_optionEx, "useGlobalFinder");
		if (useGlobalFinder)
		{
			auto finder = static_cast<FinderForRangeImageG*>(m_finder);
			auto useG = finder->is_use_global_point();
			finder->use_global_point();
			finder->set_init_radius(m_searchOpt.maxRadius * 3.0);
			finder->set_max_num(2000);
			finder->init_corr_points();
			const auto& d = finder->farame_set();

			std::vector<std::vector<int>> siteToLabels;
			std::vector<bool> pre(d.size(), false);
			if (m_groupOpt.preGrouped)
			{
				for (auto& d : *m_groupOpt.preGrouped)
					for (auto& v : d)
						pre[v] = true;
			}
			for(int imgId = 0; imgId < d.size(); ++imgId)
			{
				auto& v = d[imgId];
				std::vector<int> dd;
				if (pre[imgId])
				{
					siteToLabels.push_back(dd);
					continue;
				}
				for (auto& vv : v) dd.push_back(vv.id);
				siteToLabels.push_back(dd);
			}
			//group - 转换为 std::vector 用于外部接口调用
			auto groups = KeyFrameSelector::group(siteToLabels);
			std::vector<int> groupIds;
			groupIds.assign(siteToLabels.size(), -9);
			for (int i = 0; i < groups.size(); ++i)
				for (auto& s : groups[i])
					groupIds[s] = i;

			// find
			KeyFrameSelector selector;
			KeyFrameSelector::Option tOpt;
			auto use = regDebug.get_property_b("KeyFrameSelector::percentage_set");
			auto v = regDebug.get_property_d("KeyFrameSelector::percentage");
			tOpt.percentage1 = tOpt.percentage2 = use ? v : 0.3;
			selector.set_opt(tOpt);

			// std::set 和 std::map 是外部库类型，保留使用
			std::set<int> allKeyFrames;
			std::vector<std::set<int>> keyFrameIds;
			for (auto& group : groups)
			{
				if (group.size() < 3)//帧太少认为是噪声，最后会加入 m_deletedFrameIds
					continue;
				keyFrameIds.push_back(std::set<int>());
				auto& keyFrame = keyFrameIds.back();
				std::map<int, const KeyFrameSelector::SurfToPoint*> surfs;
				int maxN = 0;
				int maxS = 0;
				for (auto& id : group)
				{
					surfs[id] = &siteToLabels[id];
					if (siteToLabels[id].size() > maxN)
					{
						maxN = siteToLabels[id].size();
						maxS = id;
					}
				}
				keyFrame.insert(maxS);//从良好位置开始
				selector.use_init_key_frame(true);

				selector.find_key_frame(surfs, keyFrame, [&](int s1, int s2)->bool {return true; });
				allKeyFrames.insert(keyFrame.begin(), keyFrame.end());
			}// each group

			finder->set_max_num(20000);
			finder->set_init_radius(m_searchOpt.maxRadius * 1.2);
			finder->use_global_point(useG);
			for (auto& t : allKeyFrames)
			{
				m_keyFrames.push_back(t);
			}

			return RetVal_OK;
		}

		return RetVal_OK;
	}

	RetVal RegistrationPipelineImp::create_grouper()
	{
		if (!m_data || !m_top)
		{
			return RetVal_ILLEGAL_INPUT;
		}
		if (m_groupOpt.groupInfo)
		{
			if (m_finder->frame_size() < m_maxFrameInGroupOpt + 1)
			{
				m_top->log("grouper option is not right.");
				return RetVal_ILLEGAL_INPUT;
			}
		}
		auto& type = m_finalType;
				
		DefaultGrouper::Option defaultOpt;
		defaultOpt.supportMultiRegion = m_multiRegionOpt.support;
		defaultOpt.maxDeleteFrameNum = m_multiRegionOpt.maxDeleteFrameNum;
		defaultOpt.maxDeleteFrameRate = m_multiRegionOpt.maxDeleteFrameRate;
		if (m_groupOpt.groupInfo)
		{
			//固定分组
			type = RegGroupOpt::Never;
			m_top->log("type is: Never");
			// 转换为 std::vector 用于外部接口调用
			m_grouper = new DefaultGrouper(m_finder, *m_groupOpt.groupInfo, defaultOpt, m_top);
			return RetVal_OK;
		}
		string strType = "Never";
		if (type == RegGroupOpt::Large) strType = "Large";
		if (type == RegGroupOpt::Extreme) strType = "Extreme";
		m_top->log("type is: " + strType);
		if (type == RegGroupOpt::Never)
		{
			if (!m_groupOpt.preGrouped)
			{
				// 转换为 std::vector 用于外部接口调用
				m_grouper = new DefaultGrouper(m_finder, validFlag, defaultOpt, m_top);
			}
			else
			{
			std::vector<std::vector<int>> groupInfo = *m_groupOpt.preGrouped;
			std::vector<bool> flag(m_finder->frame_size(), false);
			for (auto& t : groupInfo)
				for (auto& s : t)
					flag[s] = true;
			for (int i = 0; i < m_finder->frame_size(); ++i)
				if (!flag[i])
				{
					if (validFlag.size() > i && !validFlag[i])
						continue;
					groupInfo.push_back(std::vector<int>(1, i));
				}
			// 转换为 std::vector 用于外部接口调用
			m_grouper = new DefaultGrouper(m_finder, groupInfo, defaultOpt, m_top);
			}
			return RetVal_OK;
		}
		m_top->log("grouping...");
		m_progress.notify(0.0);
		CQueryPerformance q;
		if (type == RegGroupOpt::Extreme)
		{
			// grouper
			ExtremeGrouper::Option optGrouper;
			optGrouper.errThre = m_groupOpt.adjMeanDisThr;
			optGrouper.dotVal = std::cos(60.0 / 180.0 * M_PI);
			optGrouper.defaultOption = defaultOpt;
			m_finder->update_percentage(100.0);

			std::vector<std::vector<int>> localGroup;
			if (m_groupOpt.preGrouped)
				localGroup = *m_groupOpt.preGrouped;

			// 转换为 std::vector 用于外部接口调用
			std::vector<std::vector<int>> LocalGroup;
			if (m_groupOpt.preGrouped)
			m_grouper = new ExtremeGrouper(m_RT0, m_cams, m_finder,
				validFlag, optGrouper, m_top, 
				m_groupOpt.preGrouped == nullptr ? nullptr : &localGroup);
			m_finder->update_percentage(m_searchOpt.percentage);
			double time = q.microsecond();
			time /= 1.0e6;
			m_top->log("grouping cost " + to_string(time) + "s.");
			return RetVal_OK;
		}
		m_progress.notify(0.03);

		return RetVal_ILLEGAL_INPUT;
	}

	RetVal RegistrationPipelineImp::create_pairs()
	{
		if (m_finalType == RegGroupOpt::Never)
		{
			DynamicAppendPairs::Option opt;
			m_top->log("gen pairs...");
			CQueryPerformance q;
			m_pairs = new DynamicAppendPairs(m_finder, m_grouper, opt, m_top);
			double time = q.microsecond();
			time /= 1.0e6;
			m_top->log("gen pairs cost " + to_string(time) + "s.");
			m_progress.notify_add(0.07);
			return RetVal_OK;
		}

		if (m_finalType == RegGroupOpt::Extreme)
		{
			DynamicAppendPairs::Option opt;
			opt.skipZeroGroup = m_regAdvancedOpt.skipZeroGroup;
			m_top->log("gen pairs...");
			CQueryPerformance q;
			m_pairs = new DynamicAppendPairs(m_finder, m_grouper, opt, m_top);
			double time = q.microsecond();
			time /= 1.0e6;
			m_top->log("gen pairs cost " + to_string(time) + "s.");
			m_progress.notify_add(0.07);
			return RetVal_OK;
		}

		return RetVal_ILLEGAL_INPUT;
	}

	RetVal RegistrationPipelineImp::create_group_cut()
	{
		CQueryPerformance q;
		if (m_regGraphCutOpt.type == RegGraphCut::CutOneEveryFourDenseConnection)
		{
			m_groupCut = new CutNeighbors(m_top);
		}
		else
		{
			m_groupCut = new NullGroupCut(m_top);
		}
		m_groupCut->update(m_grouper, m_pairs);
		auto t = q.microsecond(true) / 1000.0;

		return RetVal_OK;
	}

	RetVal RegistrationPipelineImp::create_solver()
	{
		m_solver = new SparseSolver(m_top);
		return RetVal_OK;
	}

	RetVal RegistrationPipelineImp::create_matgen()
	{
		ElementBasedRegistration::Option optGen;

		if (m_finder->to_cloud())
		{
			auto str = regDebug.get_property("ElementBasedRegistration::Option::dumpPath");                                             
			optGen.dump = regDebug.get_property_b("ElementBasedRegistration::Option::dump");
			optGen.dumpCorrPoint = regDebug.get_property_b("ElementBasedRegistration::Option::dumpCorrPoint");
			optGen.dumpRefCorrPointOnly = regDebug.get_property_b("ElementBasedRegistration::Option::dumpRefCorrPointOnly");   
			optGen.dumpPath = str;
		}
		optGen.useLenWeight = m_regAdvancedOpt.useLenThre;
		optGen.lenThre = m_regAdvancedOpt.lenThreDis;
		optGen.refRate = m_regAdvancedOpt.refWeight;
		optGen.startCounter = 0;
		optGen.hasEditFrame = m_regAdvancedOpt.hasEditFrame;
		optGen.editFrameThre = m_regAdvancedOpt.editFrameThre;
		if (m_groupOpt.inGroupReg)
		{
			if (m_dumpOnce)
				optGen.startCounter = 1;
			else
				optGen.startCounter = m_inGroupRegNum;
		}
		m_gen = new ElementBasedRegistration(optGen, m_top);
		return RetVal_OK;
	}

	RetVal RegistrationPipelineImp::create_converage()
	{
		m_con = new DefaultIConverge(m_iterOpt.convergence, m_iterOpt.loopTime, m_top);
		return RetVal_OK;
	}

	void RegistrationPipelineImp::dump()
	{
		// 简化版不实现 dump 功能
		// 如果需要可以后续添加
	}

	void RegistrationPipelineImp::flush_final_type()
	{
		auto& type = m_finalType;
		type = m_groupOpt.type;

		if (!m_data)
		{
			throw RetVal_ILLEGAL_INPUT;
		}
		auto frameSz = m_data->size();
		if (frameSz == 0)
		{
			throw RetVal_ILLEGAL_INPUT;
		}
		if (m_groupOpt.preGrouped)
		{
			type = RegGroupOpt::Never;
		}
		if (type == RegGroupOpt::Auto)
		{
			if (frameSz >= m_groupOpt.minNumOfExtreme)
				type = RegGroupOpt::Extreme;
			else
				type = RegGroupOpt::Never;
		}
	}

	// 静态辅助函数实现
	bool RegistrationPipelineImp::option_ex_bool(const std::map<std::string, std::string>& map, const char* key)
	{
		auto iter = map.find(std::string(key));
		if (iter == map.end())
			return false;
		auto b = iter->second == std::string("true");
		return b;
	}

	bool RegistrationPipelineImp::check_cloud_size(const RangeImage* cloud)
	{
		if (!cloud)
			return false;
		return cloud->get_vn() != 0;
	}

