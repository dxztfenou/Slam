#include "TeethScanOpt.h"
#include "TeethScanGrouper.h"
#include <float.h>
#include "../Abstraction/AllHeader.h"
#include <DebugHelper.h>

using namespace std;

	TeethScanOpt::TeethScanOpt()
		:m_maxIter(50), m_infoConverge(0.0),
		_percentage(90.0), _normProduct(0.7), _simpleRate(5), _maxDistance(5.0),
		_centerDiffThr(90.0), _angleDiffThr(60.0), _adjMeanDisThr(0.5), _adjPairNumThr(10),
		_deleteThr(10.0), _refWeight(0.3), _accrateMode(true)
	{}

	RetVal TeethScanOpt::registration(const std::vector<const RangeImage*>& datas, std::vector<RigidMatrix>& deltaRigids, std::vector<bool>& isDel, RegProcessCallBack* callBack)
	{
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
		RegistrationObject topObj;
		std::vector<std::vector<Eigen::Vector3d>> refPointsNoID;
		refPointsNoID.resize(datas.size());
		for (int i = 0; i < datas.size(); ++i)
		{
			for (auto& t : datas[i]->get_refPts())
				refPointsNoID[i].push_back(t.coord);
		}
		FinderForRangeImage* finder = new FinderForRangeImage(&topObj, false, true, true);
		finder->set_name("OptFinder");
		FinderForRangeImage::Option finderOption;
		finderOption.maxRadius = _maxDistance;
		finderOption.minCorrPointNum = 3;
		finderOption.simpleRate = _simpleRate;
		finderOption.percentage = 100.0;
		finderOption.dotThre = _normProduct;
		finderOption.useCamPos = !_accrateMode;
		finder->set_data(datas, refPointsNoID, nullptr, deltaRigids, finderOption);

		// grouper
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

		finderOption.percentage = _percentage;
		finder->set_opt(finderOption);

		// pairs
		OnePerGroupPair::Option optPairs;
		IRunningPairs* pairs = new OnePerGroupPair(finder, grouper, optPairs, &topObj);
		if (callBack) callBack->notify(0.1);

		// gourp cut
		IGroupCut* groupCut = new NullGroupCut(&topObj);
		groupCut->update(grouper, pairs);

		// solver
		IMatSolver* solver = new SparseSolver(&topObj);

		// matGen
		ElementBasedRegistration::Option optGen;
		
		IRegistration* matGen = new ElementBasedRegistration(optGen, &topObj);

		// con
		DefaultIConverge* con = new DefaultIConverge(m_infoConverge, m_maxIter, &topObj);
		con->set_leastNum(_leastNum);

		// proc
		double err = 0;
		auto ret = RegistrationHelper::exec(matGen, grouper, finder, pairs, groupCut, solver, con, 
			RegistrationHelper::ExecOption(_maxDistance, _maxDistance, callBack),
			&err);


		// [修改] 将优化后的位姿从 finder 同步回 deltaRigids，否则外部拿不到优化结果
		for (int i = 0; i < datas.size(); ++i)
		{
			deltaRigids[i] = finder->get_delta_rt(i);
		}

		auto deleted = grouper->deleted_frames();
		for (auto& f : deleted)
			isDel[f] = true;

		// 释放资源
		delete finder;
		delete grouper;
		delete pairs;
		delete groupCut;
		delete solver;
		delete matGen;
		delete con;

		return ret;
	}
