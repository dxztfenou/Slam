#include "TeethScanOpt.h"
#include "TeethScanGrouper.h"
#include <float.h>
#include "../Abstraction/AllHeader.h"
#include <DebugHelper.h>
#include <chrono>

namespace {
inline double elapsed_ms(const std::chrono::steady_clock::time_point& start)
{
	return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
}
}

using namespace std;

	TeethScanOpt::TeethScanOpt()
		:m_maxIter(50), m_infoConverge(0.0),
		_percentage(90.0), _normProduct(0.7), _simpleRate(5), _maxDistance(5.0),
		_centerDiffThr(90.0), _angleDiffThr(60.0), _adjMeanDisThr(0.5), _adjPairNumThr(10),
		_deleteThr(10.0), _refWeight(0.3), _accrateMode(true)
	{}

	RetVal TeethScanOpt::registration(const std::vector<const RangeImage*>& datas, std::vector<RigidMatrix>& deltaRigids, std::vector<bool>& isDel, RegProcessCallBack* callBack, const FinderForRangeImage::ImageExtraInfo* extraInfo)
	{
		auto totalTimer = std::chrono::steady_clock::now();
		//异常情况处理
		if (datas.size() == 0)
		{
			deltaRigids.clear();
			isDel.clear();
			return RetVal_OK;
		}
		if (datas.size() == 1)
		{
			deltaRigids.assign(1, RigidMatrix());
			isDel.assign(1, false);
			return RetVal_OK;
		}

		for (int i = 0; i < datas.size(); ++i)
		{
			if (!datas[i]->is_enable_vNormal())
			{
				LogError("has not normal");
				return RetVal_ILLEGAL_INPUT;
			}
		}

		deltaRigids.assign(datas.size(), RigidMatrix());
		isDel.assign(datas.size(), false);

		// finder
		auto finderPrepTimer = std::chrono::steady_clock::now();
		RegistrationObject topObj;
		auto refPointsTimer = std::chrono::steady_clock::now();
		std::vector<std::vector<Eigen::Vector3d>> refPointsNoID;
		refPointsNoID.resize(datas.size());
		size_t totalRefPointCount = 0;
		for (int i = 0; i < datas.size(); ++i)
		{
			for (auto& t : datas[i]->get_refPts())
			{
				refPointsNoID[i].push_back(t.coord);
				++totalRefPointCount;
			}
		}
		double refPointsBuildMs = elapsed_ms(refPointsTimer);
		auto finderAllocTimer = std::chrono::steady_clock::now();
		FinderForRangeImage* finder = new FinderForRangeImage(&topObj, false, true, true);
		finder->set_name("OptFinder");
		double finderAllocMs = elapsed_ms(finderAllocTimer);
		auto finderOptionTimer = std::chrono::steady_clock::now();
		FinderForRangeImage::Option finderOption;
		finderOption.maxRadius = _maxDistance;
		finderOption.minCorrPointNum = 3;
		finderOption.simpleRate = _simpleRate;
		finderOption.percentage = 100.0;
		finderOption.dotThre = _normProduct;
		finderOption.useCamPos = !_accrateMode;
		double finderOptionMs = elapsed_ms(finderOptionTimer);
		auto finderSetDataTimer = std::chrono::steady_clock::now();
		int finderSetDataRet = 0;
		if (extraInfo) {
			finderSetDataRet = finder->set_data(datas, refPointsNoID, nullptr, deltaRigids, finderOption, *extraInfo);
		} else {
			finderSetDataRet = finder->set_data(datas, refPointsNoID, nullptr, deltaRigids, finderOption);
		}
		double finderSetDataMs = elapsed_ms(finderSetDataTimer);
		if (finderSetDataRet != 0) {
			LogError("FinderForRangeImage::set_data failed with ret={} frame_count={} extraInfoProvided={}",
				finderSetDataRet,
				static_cast<int>(datas.size()),
				extraInfo != nullptr);
			delete finder;
			return RetVal_RUNNING_ERROR;
		}
		LogInfo("[PERF] component=registration event=finder_prep finder_prep_ms={} frame_count={} simpleRate={} maxDistance={:.3f} adjMeanDisThr={:.3f} centerDiffThr={:.3f} leastNum={} adjPairNumThr={}",
			elapsed_ms(finderPrepTimer),
			static_cast<int>(datas.size()),
			_simpleRate,
			_maxDistance,
			_adjMeanDisThr,
			_centerDiffThr,
			_leastNum,
			_adjPairNumThr);
		// grouper
		auto grouperTimer = std::chrono::steady_clock::now();
		if (callBack) callBack->notify(0.0);
		std::vector<RigidMatrix> RTs0;
		RTs0.resize(datas.size());
		for (int i = 0; i < datas.size(); ++i)
		{
			RTs0[i] = datas[i]->get_rigidMatrix();
		}
		TeethScanGrouper::Option optGrouper;
		optGrouper.adjPairNumThr = _adjPairNumThr;
		optGrouper.adjMeanDisThr = _adjMeanDisThr;
		optGrouper.centerDiffThr = _centerDiffThr;
		optGrouper.angleDiffThr = _angleDiffThr;
		optGrouper.maxDistance = _maxDistance;
		optGrouper.defaultOption.maxDeleteFrameRate = _deleteThr / 100.0;
		IGrouper* grouper = new TeethScanGrouper(RTs0, finder, optGrouper, &topObj);
		if (callBack) callBack->notify(0.03);
		LogInfo("[PERF] component=registration event=grouper_build grouper_build_ms={} deleteThr={:.3f}", elapsed_ms(grouperTimer), _deleteThr);

		finderOption.percentage = _percentage;
		auto finderUpdateTimer = std::chrono::steady_clock::now();
		finder->set_opt(finderOption);
		LogInfo("[PERF] component=registration event=finder_update_opt finder_update_opt_ms={} percentage={:.3f}", elapsed_ms(finderUpdateTimer), _percentage);

		// pairs
		auto pairsTimer = std::chrono::steady_clock::now();
		OnePerGroupPair::Option optPairs;
		IRunningPairs* pairs = new OnePerGroupPair(finder, grouper, optPairs, &topObj);
		if (callBack) callBack->notify(0.1);
		LogInfo("[PERF] component=registration event=pairs_build pairs_build_ms={}", elapsed_ms(pairsTimer));

		// gourp cut
		auto groupCutTimer = std::chrono::steady_clock::now();
		IGroupCut* groupCut = new NullGroupCut(&topObj);
		groupCut->update(grouper, pairs);
		LogInfo("[PERF] component=registration event=group_cut group_cut_ms={}", elapsed_ms(groupCutTimer));

		// solver
		auto solverBuildTimer = std::chrono::steady_clock::now();
		IMatSolver* solver = new SparseSolver(&topObj);
		LogInfo("[PERF] component=registration event=solver_build solver_build_ms={}", elapsed_ms(solverBuildTimer));

		// matGen
		auto matGenBuildTimer = std::chrono::steady_clock::now();
		ElementBasedRegistration::Option optGen;
		
		IRegistration* matGen = new ElementBasedRegistration(optGen, &topObj);
		LogInfo("[PERF] component=registration event=matgen_build matgen_build_ms={}", elapsed_ms(matGenBuildTimer));

		// con
		auto convergeBuildTimer = std::chrono::steady_clock::now();
		DefaultIConverge* con = new DefaultIConverge(m_infoConverge, m_maxIter, &topObj);
		con->set_leastNum(_leastNum);
		LogInfo("[PERF] component=registration event=converge_build converge_build_ms={} maxIter={} infoConverge={:.6f}", elapsed_ms(convergeBuildTimer), m_maxIter, m_infoConverge);

		// proc
		auto execTimer = std::chrono::steady_clock::now();
		double err = 0;
		auto ret = RegistrationHelper::exec(matGen, grouper, finder, pairs, groupCut, solver, con, 
			RegistrationHelper::ExecOption(_maxDistance, _maxDistance, callBack),
			&err);
		LogInfo("[PERF] component=registration event=solver_exec exec_ms={} ret={} err={:.6f}", elapsed_ms(execTimer), static_cast<int>(ret), err);


		// [修改] 将优化后的位姿从 finder 同步回 deltaRigids，否则外部拿不到优化结果
		auto syncTimer = std::chrono::steady_clock::now();
		for (int i = 0; i < datas.size(); ++i)
		{
			deltaRigids[i] = finder->get_delta_rt(i);
		}
		LogInfo("[PERF] component=registration event=delta_sync delta_sync_ms={}", elapsed_ms(syncTimer));

		auto deleteCollectTimer = std::chrono::steady_clock::now();
		auto deleted = grouper->deleted_frames();
		for (auto& f : deleted)
			isDel[f] = true;
		LogInfo("[PERF] component=registration event=deleted_collect deleted_collect_ms={} deleted_count={}", elapsed_ms(deleteCollectTimer), static_cast<int>(deleted.size()));

		// 释放资源
		auto cleanupTimer = std::chrono::steady_clock::now();
		delete finder;
		delete grouper;
		delete pairs;
		delete groupCut;
		delete solver;
		delete matGen;
		delete con;
		LogInfo("[PERF] component=registration event=total cleanup_ms={} total_ms={}", elapsed_ms(cleanupTimer), elapsed_ms(totalTimer));

		return ret;
	}
