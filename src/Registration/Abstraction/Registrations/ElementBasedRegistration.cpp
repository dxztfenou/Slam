#include "ElementBasedRegistration.h"
#include <Eigen/Sparse>
#include "../InterFaces/IGrouper.h"
#include "../InterFaces/IFinder.h"
#include "../InterFaces/IRunningPairs.h"
#include "../InterFaces/IMatSolver.h"
#include <algorithm>
#include <atomic>
#include <cstdlib>
#include <Eigen/SparseCholesky>
#include <array>
#include <limits>
#include <sstream>
#include <string>
#include "../RegistrationHelper.h"
#include <commonTool.h>
#include <RangeData.h>
#include <Abstraction/Finders/FinderForRangeImage.h>
#include <Log.h>  // [新增] 用于直接使用 LogInfo
#ifndef NO_TBB_SORT
#include <tbb/parallel_sort.h>
#endif

#undef max
using namespace std;
using Eigen::Vector3;
using Eigen::Vector3f;
using Eigen::Vector2;
using Eigen::Vector3d;
using Eigen::Vector4d;
using Eigen::Matrix;
using namespace RegistrationTest;

	static Eigen::Vector3d sub_p(const Eigen::Vector4d& p1, const Eigen::Vector4d& p2)
	{
		Eigen::Vector4d buf = p1 - p2;
		return Vector3d(buf.data());
	}

	struct PairRuntimeDiag
	{
		bool visited = false;
		bool valid = false;
		bool skippedByActive = false;
		bool skippedBySameGroup = false;
		bool skippedByGroupCut = false;
		bool skippedByFilter = false;
		int totalCorrPoints = 0;
		int acceptedCorrPoints = 0;
		double weight = 0.0;
		double err = 0.0;
	};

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

	static std::pair<int, int> normalize_group_pair(int g1, int g2)
	{
		return g1 < g2 ? std::make_pair(g1, g2) : std::make_pair(g2, g1);
	}

	struct PairDistanceStats
	{
		size_t count = 0;
		double min = 0.0;
		double avg = 0.0;
		double p95 = 0.0;
		double max = 0.0;
	};

	static PairDistanceStats make_pair_distance_stats(std::vector<double> values)
	{
		PairDistanceStats stats;
		stats.count = values.size();
		if (values.empty())
			return stats;
		std::sort(values.begin(), values.end());
		double sum = 0.0;
		for (double value : values)
			sum += value;
		stats.min = values.front();
		stats.avg = sum / static_cast<double>(values.size());
		stats.p95 = values[std::min(values.size() - 1, static_cast<size_t>(values.size() * 0.95))];
		stats.max = values.back();
		return stats;
	}

	struct GroupPairRuntimeDiag
	{
		int g1 = -1;
		int g2 = -1;
		int selected = 0;
		int valid = 0;
		int acceptedCorrPoints = 0;
		double selectedDistanceSum = 0.0;
		double validDistanceSum = 0.0;
		double weight = 0.0;
		double err = 0.0;
	};

	struct PairQualityBucketDiag
	{
		std::string label;
		int selected = 0;
		int valid = 0;
		double weight = 0.0;
		double err = 0.0;
		std::vector<bool> validGroupPair;
	};

	static std::string describe_group_pair_diag(const GroupPairRuntimeDiag& diag)
	{
		std::ostringstream oss;
		const double validRatio = diag.selected > 0 ? static_cast<double>(diag.valid) * 100.0 / static_cast<double>(diag.selected) : 0.0;
		const double selectedDistanceAvg = diag.selected > 0 ? diag.selectedDistanceSum / static_cast<double>(diag.selected) : 0.0;
		const double validDistanceAvg = diag.valid > 0 ? diag.validDistanceSum / static_cast<double>(diag.valid) : 0.0;
		const double errPerWeight = diag.weight > 0.0 ? diag.err / diag.weight : 0.0;
		oss << "[g" << diag.g1 << "-g" << diag.g2
			<< " selected=" << diag.selected
			<< " valid=" << diag.valid
			<< " ratio=" << validRatio
			<< "% distAvg=" << selectedDistanceAvg
			<< " validDistAvg=" << validDistanceAvg
			<< " corr=" << diag.acceptedCorrPoints
			<< " weight=" << diag.weight
			<< " errPerWeight=" << errPerWeight
			<< "]";
		return oss.str();
	}

	// 根据点对构造系数矩阵
	static inline void generate_coefs(const Vector4d& sp, const Vector4d& dp, const double weight, int srcId, int dstId, 
		Matrix<double, 6, 6>* AMats, Matrix<double, 6, 1>* BMats,
		array<Matrix<double, 3, 6>, 2> &buffer36, array<double, 2>& dBuffer, array<Vector3d, 2>& vecBuffer)
	{
		Vector3d& dsp = vecBuffer[0];
		Vector3d& sdp = vecBuffer[1];

		Matrix<double, 3, 6>& Gsrc = buffer36[0], &Gdes = buffer36[1];
		Gsrc.setZero();
		Gsrc.block(0, 3, 3, 3).setIdentity();
		Gdes.setZero();
		Gdes.block(0, 3, 3, 3).setIdentity();

		Gsrc(0, 0) = -sp[1];
		Gsrc(0, 1) = sp[2];
		Gsrc(1, 0) = sp[0];
		Gsrc(1, 2) = -sp[2];
		Gsrc(2, 1) = -sp[0];
		Gsrc(2, 2) = sp[1];

		//只计算下三角，节约计算时间
		for (int i = 0; i < 6; ++i)
			for (int j = 0; j <= i; ++j)
				AMats[0](i, j) += (Gsrc(0, i) * Gsrc(0, j) + Gsrc(1, i) * Gsrc(1, j) + Gsrc(2, i) * Gsrc(2, j))* weight;
		dsp = sub_p(dp, sp);
		for (int i = 0; i < 6; ++i)
			BMats[0][i] += (Gsrc(0, i) * dsp[0] + Gsrc(1, i) * dsp[1] + Gsrc(2, i) * dsp[2])  * weight;


		Gdes(0, 0) = -dp[1];
		Gdes(0, 1) = dp[2];
		Gdes(1, 0) = dp[0];
		Gdes(1, 2) = -dp[2];
		Gdes(2, 1) = -dp[0];
		Gdes(2, 2) = dp[1];

		//只计算下三角，节约计算时间
		for (int i = 0; i < 6; ++i)
			for (int j = 0; j <= i; ++j)
				AMats[2](i, j) += (Gdes(0, i) * Gdes(0, j) + Gdes(1, i) * Gdes(1, j) + Gdes(2, i) * Gdes(2, j))* weight;

		sdp = sub_p(sp, dp);
		for (int i = 0; i < 6; ++i)
			BMats[1][i] += (Gdes(0, i) * sdp[0] + Gdes(1, i) * sdp[1] + Gdes(2, i) * sdp[2])  * weight;


		if (srcId >= dstId)
		{
			for (int i = 0; i < 6; ++i)
				for (int j = 0; j < 6; ++j)
					AMats[1](i, j) -= (Gsrc(0, i) * Gdes(0, j) + Gsrc(1, i) * Gdes(1, j) + Gsrc(2, i) * Gdes(2, j))* weight;
		}
		else
		{
			for (int i = 0; i < 6; ++i)
				for (int j = 0; j < 6; ++j)
					AMats[1](j, i) -= (Gsrc(0, i) * Gdes(0, j) + Gsrc(1, i) * Gdes(1, j) + Gsrc(2, i) * Gdes(2, j))* weight;
		}
		
	}

	//构造系数矩阵(点对带法向)
	static inline void generate_coefs_normal(const Vector4d& sp, const Vector4d& dp, const Vector4d& dn, const double weight, int srcId, int dstId, 
		Matrix<double, 6, 6>* AMats, Matrix<double, 6, 1>* BMats,
		array<Matrix<double, 6, 1>, 2> &buffer61, array<double, 2>& dBuffer, array<Vector3d, 2>& vecBuffer)
	{
		Matrix<double, 6, 1>& Asrc = buffer61[0], &Ades = buffer61[1];
		double& Bsrc = dBuffer[0], &Bdes = dBuffer[1];
		Bsrc = 0; Bdes = 0;
		Vector3d& dsp = vecBuffer[0];
		Vector3d& sdp = vecBuffer[1];

		Asrc[0] = -sp[1] * dn[0] + sp[0] * dn[1];
		Asrc[1] = sp[2] * dn[0] - sp[0] * dn[2];
		Asrc[2] = -sp[2] * dn[1] + sp[1] * dn[2];
		Asrc[3] = dn[0];
		Asrc[4] = dn[1];
		Asrc[5] = dn[2];

		dsp = sub_p(dp, sp);
		Bsrc = Eigen::Vector3d(dn.data()).dot(dsp) * weight;
		//只计算下三角，节约计算时间
		for (int i = 0; i < 6; ++i)
			for (int j = 0; j <= i; ++j)
				AMats[0](i, j) += Asrc[i] * Asrc[j] * weight;
		for (int i = 0; i < 6; ++i)
			BMats[0][i] += Asrc[i] * Bsrc;

		Ades[0] = -dp[1] * dn[0] + dp[0] * dn[1];
		Ades[1] = dp[2] * dn[0] - dp[0] * dn[2];
		Ades[2] = -dp[2] * dn[1] + dp[1] * dn[2];
		Ades[3] = dn[0];
		Ades[4] = dn[1];
		Ades[5] = dn[2];

		sdp = sub_p(sp, dp);
		Bdes = Eigen::Vector3d(dn.data()).dot(sdp) * weight;

		//只计算下三角，节约计算时间
		for (int i = 0; i < 6; ++i)
			for (int j = 0; j <= i; ++j)
				AMats[2](i, j) += Ades[i] * Ades[j] * weight;

		for (int i = 0; i < 6; ++i)
			BMats[1][i] += Ades[i] * Bdes;

		if (srcId > dstId)
		{
			for (int i = 0; i < 6; ++i)
				for (int j = 0; j < 6; ++j)
					AMats[1](i, j) -= Asrc[i] * Ades[j] * weight;
		}
		else
		{
			for (int i = 0; i < 6; ++i)
				for (int j = 0; j < 6; ++j)
					AMats[1](j, i) -= Asrc[i] * Ades[j] * weight;
		}
	}

	static double move_dis(RigidMatrix rt, Eigen::Vector3d center)
	{
		double dis;

		Eigen::Vector3d tt = rt.get_translation() + rt.get_rotation() * center - center;
		dis = tt.norm();

		return dis;
	}


	ElementBasedRegistration::ElementBasedRegistration(Option opt, RegistrationObject* parent)
		:RegistrationObject(parent), opt(opt)
	{
		m_interrupt = []() {return false; };
		m_innerCounter = opt.startCounter;
	}

	int ElementBasedRegistration::set_data(IGrouper* grouper, IRunningPairs* runningPairs, IGroupCut* groupCut, IFinder* parser, int fixedGroupId)
	{
		clear();
		if (!grouper || !runningPairs || !parser || !groupCut)
			return -1;
		
		//check
		auto& groupInfo = grouper->group_info();
		for (auto& g : groupInfo)
		{
			if (g.size() == 0)
			{
				log("groupInfos is not valid.");
				return -1;
			}
			for (auto& s : g)
			{
				if (s < 0)
				{
					log("groupInfo is not valid.");
					return -1;
				}
			}
		}
		if (runningPairs->pairs_size() <= 0)
		{
			log("pairs is empty.");
			return -1;
		}
		if (groupInfo.size() < 2)
		{
			log("groupInfo size if less than 2.");
			return -1;
		}
		if (!parser)
		{
			log("No parser.");
			return -1;
		}
		if (parser->support_types().empty())
		{
			log("No type supported!");
			return -1;
		}
		if (fixedGroupId < 0 || fixedGroupId >= groupInfo.size())
		{
			log("fixedGroupId is not valid.");
			return -1;
		}
		//init
		m_grouper = grouper;
		m_runnint_pairs = runningPairs;
		m_finder = parser;
		m_fixedGroup = fixedGroupId;
		m_groupCut = groupCut;
		m_bValid = true;

		return 0;
	}

	int ElementBasedRegistration::solve_once(double& err, IMatSolver* solver, std::vector<std::vector<int>>& regions)
	{
		if (!m_bValid || !solver)
			return -1;
		++m_innerCounter;
		if (m_pCorrPointCallBack)
			m_pCorrPointCallBack->start_next();
		std::vector<RigidMatrix> tmp;
		try{
			if (m_pCallBack) m_pCallBack->notify(0);
			int siteMax = 0;
			//gen mat
			std::vector<int> fixed;
			int iRet = get_A_and_B_Mat(m_matBUf, err, regions, fixed);
			if (0 != iRet)
				return iRet;
			RegProcessCallBack tmpProcess;
			if (m_pCallBack)
			{
				tmpProcess.set_parent(m_pCallBack, m_pCallBack->current(), 1.0);
			}

			//solve and update
			std::vector<int> siteToGroup;
			gen_site_to_group(siteToGroup);
			std::vector<int> groupToRegion;
			std::vector<int> groupToRegionIdx;
			auto& groupInfo = m_grouper->group_info();
			groupToRegion.assign(groupInfo.size(), -1);
			groupToRegionIdx.assign(groupInfo.size(), -1);
			for (int i = 0; i < regions.size(); ++i)
			{
				for (auto& g : regions[i])
					groupToRegion[g] = i,
					groupToRegionIdx[g] = &g - &regions[i].front();
			}
			for (int i = 0; i < regions.size(); ++i)
			{
				auto& region = regions[i];
				if (region.size() <= 1)
					continue;
				int coefSz = 6 * (region.size() - 1);
				auto pAMat = &m_matBUf.AMat0;
				auto pBMat = &m_matBUf.BMat0;
				if (i > 0)
				{
					pAMat = &m_matBUf.AMatEx[i - 1];
					pBMat = &m_matBUf.BMatEx[i - 1];
				}
				if(m_AMatCB)
					m_AMatCB(*pAMat);
				iRet = solver->solve(*pAMat, *pBMat, m_XMat);
				if (0 != iRet)
					return iRet;

				int fixedGroup = fixed[i];
				if (0 != get_rigid(m_XMat, tmp, region, fixedGroup))
				{
					log("get_rigid failed.");
					return -1;
				}
				//修复中心
				if (groupToRegion[fixedGroup] == groupToRegion[m_fixedGroup])
				{
					for (auto& g:region)
					{
						if (g != m_fixedGroup)
							continue;
						auto rr = tmp[&g - &region.front()].accurate_inverse();
						for (auto& t : tmp)
							t = rr * t;
						tmp[&g - &region.front()] = RigidMatrix();
						break;
					}
				}
				//update
				for (auto& g : region)
				{
					auto& deltart = tmp[&g - &region.front()];
					for (auto& s : groupInfo[g])
					{
						m_finder->update_delta_rt(s, deltart);
					}
				}
				m_grouper->update_center(m_finder);
				//check if need update(Dental)
				if (this->updateQuest )
				{
					bool needUpdate = false;
					m_runnint_pairs->reset();

					IRunningPairs::PairInfo* pInfo = 0;
					int pairSz = 0;
					m_runnint_pairs->reset();
					pairSz = m_runnint_pairs->next_buf(&pInfo, -1);

					std::vector<int> sToGroup;
					gen_site_to_group(sToGroup);

					static double maxDis = 0;
					maxDis = 0;
					for (size_t id = 0; id < pairSz; ++id)
					{
						auto& index = pInfo[id];
						auto& sI = index.site1;
						auto& sJ = index.site2;
						auto& buffer = m_buffer.get_data(id);
						auto& gI = sToGroup[sI];
						auto& gJ = sToGroup[sJ];
						if (groupToRegion[gI] != groupToRegion[gJ] || groupToRegion[gI] != i)
							continue;
						if (!buffer.valid)
						{
							continue;
						}
						auto idx1 = groupToRegionIdx[gI];
						auto idx2 = groupToRegionIdx[gJ];
						auto& delta1 = tmp[idx1];
						auto& delta2 = tmp[idx2];
						auto dd = delta1 * delta2.inverse();
						auto center = m_grouper->centers()[gI];
						//from rt and center, determine whether it needs update
						auto dis = move_dis(dd, center);
						maxDis = std::max(maxDis, dis);
						if (maxDis < 0.15)
							continue;
						needUpdate = true;
						break;
					}

					if (needUpdate)
						this->updateQuest(true);
					if (needUpdate)
						cout<< "TEST: " <<  maxDis <<endl;
				}

				tmpProcess.notify_add(1.0 / (double)regions.size());
			}// each region
			if (m_pCallBack) m_pCallBack->notify(1.0);
			if (opt.dump)
			{
				std::vector<float> rts;
				for (int i = 0; i < m_finder->frame_size(); ++i)
				{
					auto rt = m_finder->get_delta_rt(i);
					for (int row = 0; row < 3; row++)
						for (int col = 0; col < 3; ++col)
						{
							rts.push_back(rt.get_rotation()(row, col));
						}
					for (int row = 0; row < 3; row++)
						rts.push_back(rt.get_translation()[row]);
				}
				sc.set_rts_delta(rts);
				sc.write_corrpoint();
			}
		}//try
		catch (RetVal ret)
		{
			throw ret;
		}
		catch (...)
		{
			return -99;
		}
		return 0;
	}

	int ElementBasedRegistration::calculate_error(double& err)
	{
		if (!m_bValid)
			return -1;
		std::vector<RigidMatrix> tmp;
		try{
			//gen mat
			if (m_pCallBack) m_pCallBack->notify(0);
			int iRet = gen_mat();
			if (0 != iRet)
				return iRet;
			m_needRegen = false;

			//err
			err = 0;
			double w = 0;
			for (auto& t : m_buffer.data) err += t.err, w += t.weight;
			if (w > 0) err /= w;
			if (m_pCallBack) m_pCallBack->notify(1.0);
		}//try
		catch (RetVal ret)
		{
			throw ret;
		}
		catch (...)
		{
			return -99;
		}
		return 0;
	}

	int ElementBasedRegistration::set_process_callback(RegProcessCallBack* pCallBack)
	{
		m_pCallBack = pCallBack;
		return 0;
	}

	void ElementBasedRegistration::dump_cloud()
	{
		if (!opt.dump)
			return;
		if (m_innerCounter != 0)
			return;

		RegistrationTest::Scnene::reset_folder(opt.dumpPath);
		RegistrationTest::Scnene sc;
		auto c = m_finder->to_cloud();
		sc.set_cloud(c);
		sc.set_folder(opt.dumpPath);
		std::vector<int> frames;
		std::set<int> _ss;
		for (auto& t : m_grouper->group_info())
			for (auto& s : t)
				_ss.insert(s);
		for (auto& s : _ss)
			frames.push_back(s);
		sc.write_cloud(frames);
		
		return;
	}

	void ElementBasedRegistration::set_update_quest_func(std::function<void(bool)> updateQuest)
	{
		this->updateQuest = updateQuest;
	}

	void ElementBasedRegistration::set_corr_point_call_back(ICorrPointCallBack* p)
	{
		m_pCorrPointCallBack = p;
	}
	void ElementBasedRegistration::set_chain_flag(std::function<bool(int, int)> p)
	{
		m_chainFunc = p;
	}

	void ElementBasedRegistration::set_interrupt_func(std::function<bool()> interrup)
	{
		if (!interrup) m_interrupt = []() {return false; };
		m_interrupt = interrup;
	}

	void ElementBasedRegistration::gen_site_to_group(std::vector<int>& siteToGroup)
	{
		siteToGroup.clear();
		int siteMax = 0;
		m_runnint_pairs->reset();
		IRunningPairs::PairInfo* ppInfo = 0;
		auto sz = m_runnint_pairs->next_buf(&ppInfo, -1);
		if (!ppInfo)
		{
			log("no pairs");
			throw RetVal_RUNNING_ERROR;
		}
		for (int i = 0; i < sz; ++i)
		{
			auto& t = ppInfo[i];
			siteMax = std::max(siteMax, t.site1);
			siteMax = std::max(siteMax, t.site2);
		}
		for (auto& g : m_grouper->group_info())
			for (auto& s : g)
			{
				siteMax = std::max(siteMax, s);
			}

		siteToGroup.assign(siteMax + 1, -1);
		for (auto& g : m_grouper->group_info())
			for (auto& s : g)
			{
				siteToGroup[s] = &g - &m_grouper->group_info().front();
			}
		m_runnint_pairs->reset();
	}

	typedef struct
	{
		// int id
		uint64_t forSort;
		int dataIdx;
		unsigned char bufferIdx;

	}LocalCap_t;

	int ElementBasedRegistration::get_A_and_B_Mat(MatBuf& buf, double& errValue, std::vector<std::vector<int>>& regions, std::vector<int>& fixed)
	{
		int iRet = gen_mat();
		if (0 != iRet)
			return -1;
		RegProcessCallBack tmp;
		if (m_needRegen)
		{
			if (m_pCallBack) m_pCallBack->notify(0.5);
		}
		if (m_pCallBack)
		{
			tmp.set_parent(m_pCallBack, m_pCallBack->current(), 1.0);
		}
		m_needRegen = true;
		//check
		iRet = check(regions);
		if (0 != iRet)
		{
			return iRet;
		}
		// check may change grouping
		std::vector<int> siteToGroup;
		gen_site_to_group(siteToGroup);
		auto& groupInfo = m_grouper->group_info();

		if (buf.AMatEx.size() != regions.size() - 1)
			buf.AMatEx.resize(regions.size() - 1);
		if (buf.BMatEx.size() != regions.size() - 1)
			buf.BMatEx.resize(regions.size() - 1);

		std::vector<int> groupToRegion;
		std::vector<int> groupToRegionIdx;
		groupToRegion.assign(groupInfo.size(), -1);
		groupToRegionIdx.assign(groupInfo.size(), -1);
		for (int i = 0; i < regions.size(); ++i)
		{
			for (auto& g : regions[i])
				groupToRegion[g] = i,
				groupToRegionIdx[g] = &g - &regions[i].front();
		}
		std::vector<double> vs;
		vs.assign(m_grouper->group_info().size(), 0);
		fixed.resize(regions.size());

		{
			m_runnint_pairs->reset();
			IRunningPairs::PairInfo* pInfo = 0;
			auto pairSz = m_runnint_pairs->next_buf(&pInfo, -1);
			for (int id = 0; id < pairSz; ++id)
			{
				auto& index = pInfo[id];
				auto& buffer = m_buffer.get_data(id);
				if (!buffer.valid)
					continue;
				int gI = siteToGroup[index.site1];
				int gJ = siteToGroup[index.site2];
				if (gI < 0 || gJ < 0)
					continue;
				vs[gI] += buffer.weight;
				vs[gJ] += buffer.weight;
			}
		}

		for (int i = 0; i < regions.size(); ++i)
		{
			auto& region = regions[i];
			int coefSz = 6 * (region.size() - 1);
			auto pAMat = &buf.AMat0;
			auto pBMat = &buf.BMat0;
			if (i > 0)
			{
				pAMat = &buf.AMatEx[i - 1];
				pBMat = &buf.BMatEx[i - 1];
			}
			auto& AMat = *pAMat;
			auto& BMat = *pBMat;
			if (AMat.rows() != coefSz || AMat.cols() != coefSz)
				AMat.resize(coefSz, coefSz);
			if (BMat.rows() != coefSz)
				BMat.resize(coefSz, 1);
			AMat.setZero();
			BMat.setZero();
			auto& data = m_doubleBuf;
			data.clear();
			//init map and BMat
			m_runnint_pairs->reset();
			IRunningPairs::PairInfo* pInfo = 0;
			auto pairSz = m_runnint_pairs->next_buf(&pInfo, -1);
			double maxV = 0;
			auto& fixedGroup = fixed[i];
			fixedGroup = region.front();
			for (auto& g: region)
			{
				if (vs[g] <= maxV)
					continue;
				maxV = vs[g];
				fixedGroup = g;
			}
			std::vector<LocalCap_t> _localIndex;
			_localIndex.resize(pairSz * 3);
			for (auto& t : _localIndex)
				t.forSort = std::numeric_limits<uint64_t>::max();
			for (int id = 0; id < pairSz; ++id)
			{
				auto& index = pInfo[id];
				auto& buffer = m_buffer.get_data(id);
				if (!buffer.valid)
					continue;
				int gI = siteToGroup[index.site1];
				int gJ = siteToGroup[index.site2];
				if (gI < 0 || gJ < 0)
					continue;
				if (groupToRegion[gI] != i || groupToRegion[gJ] != i)
					continue;
				int srcGroupPos = groupToRegionIdx[gI] * 6;
				int desGroupPos = groupToRegionIdx[gJ] * 6;
				if (gI > fixedGroup) srcGroupPos -= 6;
				if (gJ > fixedGroup) desGroupPos -= 6;
				if (gI != fixedGroup)
				{
					LocalCap_t& t = _localIndex[id * 3 + 0];
					t.dataIdx = id;
					t.bufferIdx = 0;
					t.forSort = (uint64_t)srcGroupPos * region.size() * 6 + srcGroupPos;
					BMat.block<6, 1>(srcGroupPos, 0) += buffer.BMats[0];
				}
				if (gJ != fixedGroup)
				{
					LocalCap_t& t = _localIndex[id * 3 + 1];
					t.dataIdx = id;
					t.bufferIdx = 2;
					t.forSort = (uint64_t)desGroupPos * region.size() * 6 + desGroupPos;
					BMat.block<6, 1>(desGroupPos, 0) += buffer.BMats[1];
				}
				if (gI != fixedGroup && gJ != fixedGroup)
				{
					if (srcGroupPos > desGroupPos)
					{
						LocalCap_t& t = _localIndex[id * 3 + 2];
						t.dataIdx = id;
						t.bufferIdx = 1;
						t.forSort = (uint64_t)srcGroupPos * region.size() * 6 + desGroupPos;
					}
					else
					{
						LocalCap_t& t = _localIndex[id * 3 + 2];
						t.dataIdx = id;
						t.bufferIdx = 1;
						t.forSort = (uint64_t)desGroupPos * region.size() * 6 + srcGroupPos;
					}//if
				}//if

			}
			auto newSize = std::remove_if(_localIndex.begin(), _localIndex.end(), [](const LocalCap_t& v)
			{
				return v.forSort == std::numeric_limits<uint64_t>::max();
			}) - _localIndex.begin();
			_localIndex.resize(newSize);
#ifndef NO_TBB_SORT
			if (opt.boost && _useTBB)
			{
				tbb::parallel_sort(_localIndex.begin(), _localIndex.end(), [](const LocalCap_t& v1, const LocalCap_t& v2)
				{
					if (v1.forSort != v2.forSort)
						return v1.forSort < v2.forSort;
					if (v1.dataIdx != v2.dataIdx)
						return v1.dataIdx < v2.dataIdx;
					return v1.bufferIdx < v2.bufferIdx;
				});
			}
			else
			{
				std::sort(_localIndex.begin(), _localIndex.end(), [](const LocalCap_t& v1, const LocalCap_t& v2)
				{
					if (v1.forSort != v2.forSort)
						return v1.forSort < v2.forSort;
					if (v1.dataIdx != v2.dataIdx)
						return v1.dataIdx < v2.dataIdx;
					return v1.bufferIdx < v2.bufferIdx;
				});
			}
#else
			std::sort(_localIndex.begin(), _localIndex.end(), [&](const LocalCap_t& v1, const LocalCap_t& v2)
			{
				if (v1.forSort != v2.forSort)
					return v1.forSort < v2.forSort;
				if (v1.dataIdx != v2.dataIdx)
					return v1.dataIdx < v2.dataIdx;
				return v1.bufferIdx < v2.bufferIdx;
			});
#endif
			std::vector<int> _indexClass;
			if (_localIndex.size() >= 1)
				_indexClass.push_back(0);
			for(int i1 = 1; i1 <= _localIndex.size(); ++i1)
			{
				if (i1 == _localIndex.size())
				{
					_indexClass.push_back(i1);
					break;
				}
				if (_localIndex[i1].forSort != _localIndex[i1 - 1].forSort)
					_indexClass.push_back(i1);
			}

			//init AMat
			if (_indexClass.size() > 1) data.assign((_indexClass.size() - 1) * 36, 0.0);
			typedef Eigen::Map<Matrix<double, 6, 6>> MatMap;
			MatMap* ptmpBuf = new MatMap(0);
			shared_ptr<MatMap> ptmpbufholder(ptmpBuf);
			auto& tmp = *ptmpBuf;
			auto redirect = [&](int pos)
			{
				new (ptmpBuf)MatMap(&data[0] + pos * 36);
			};
			for(int i1 = 1; i1 < _indexClass.size(); ++i1)
			{
				auto s = _indexClass[i1 - 1];
				auto e = _indexClass[i1];
				auto id = i1 - 1;
				redirect(id);
				for (int i2 = s; i2 < e; ++i2)
				{
					auto& buffer = m_buffer.get_data(_localIndex[i2].dataIdx);
					auto bufferIdx = _localIndex[i2].bufferIdx;
					tmp += buffer.AMats[bufferIdx];
				}
			}

			//transfer
			auto& trip = m_trips;
			trip.clear();
			if (_indexClass.size() > 1)
				trip.reserve((_indexClass.size() - 1) * 36);
			for (int i3 = 1; i3 < _indexClass.size(); ++i3)
			{
				auto id = i3 - 1;
				redirect(id);
				auto& d = _localIndex[_indexClass[i3 - 1]];
				auto& g = d.forSort;
				auto i1 = g / (region.size() * 6);
				auto i2 = g % (region.size() * 6);
				for (int row = 0; row < 6; ++row)
					for (int col = 0; col < 6; ++col)
					{
						trip.push_back(Eigen::Triplet<double>(i1 + row, i2 + col, tmp(row, col)));
					}
			}
			for (auto& t : trip)
			{
				if (t.row() == t.col())
					(double&)t.value() += opt.dampingCoef;
			}
			AMat.setFromTriplets(trip.begin(), trip.end());
		}// each region

		//err
		errValue = 0;
		double w = 0;
		for (auto& t : m_buffer.data) errValue += t.err, w += t.weight;
		if (w > 0) errValue /= w;
		tmp.notify(0.2);

		return 0;
	}

	int ElementBasedRegistration::get_rigid(const Eigen::MatrixXd& XMat, std::vector<RigidMatrix>& rigids, std::vector<int>& region, int fixedGroup)
	{
		if (XMat.rows() <= 0 || XMat.rows() % 6 != 0)
			return -2;
		auto& centers = m_grouper->centers();
		int regionSz = XMat.rows() / 6 + 1;
		if (regionSz != region.size())
			return -1;

		rigids.assign(region.size(), RigidMatrix());
		for (int i = 0; i < (int)XMat.rows(); i += 6) {
			double ca = std::cos(XMat(i, 0));
			double cb = std::cos(XMat(i + 1, 0));
			double cr = std::cos(XMat(i + 2, 0));
			double sa = std::sin(XMat(i, 0));
			double sb = std::sin(XMat(i + 1, 0));
			double sr = std::sin(XMat(i + 2, 0));

			// 得到是第一个模型的刚体变换
			size_t id = i / 6;

			if (region[id] >= fixedGroup) ++id;

			rigids[id].get_translation() << XMat(i + 3, 0), XMat(i + 4, 0), XMat(i + 5, 0);
			rigids[id].get_rotation() << ca*cb, ca*sb*sr - sa*cr, ca*sb*cr + sa*sr,
				sa*cb, sa*sb*sr + ca*cr, sa*sb*cr - ca*sr,
				-sb, cb*sr, cb*cr;


			//去除T中,中心点的影响
			rigids[id].get_translation() += centers[fixedGroup] - rigids[id].get_rotation() * centers[region[id]];
		}
		
		return 0;
	}

	void ElementBasedRegistration::clear()
	{
		m_grouper = nullptr;								//< 分组信息
		m_finder = nullptr;									//< parser
		m_runnint_pairs = nullptr;							//< 限制
		m_groupCut = nullptr;
		m_fixedGroup = 0;									//< 固定的组
		m_innerCounter = opt.startCounter;
		/*------------------------ buffer --------------------------*/
		m_buffer.clear();									//< buffer
		m_mapIndex.clear();
		m_doubleBuf.clear();
		m_trips.clear();
		m_runtimeFilteredGroupPairs.clear();
		m_runtimeDownweightedGroupPairs.clear();
		m_runtimeQualityEvidenceHits.clear();
		m_runtimeQualityEvidenceInitialized = false;
		m_bValid = false;
	}

	int ElementBasedRegistration::gen_mat()
	{
		if (!m_needRegen)
			return 0;
		CQueryPerformance q;
		auto& groupInfo = m_grouper->group_info();
		std::vector<int> sToGroup;
		gen_site_to_group(sToGroup);
		const char* runtimeQualityFilterEnv = std::getenv("SLAM_PAIR_RUNTIME_QUALITY_FILTER");
		const std::string runtimeQualityFilter = runtimeQualityFilterEnv ? runtimeQualityFilterEnv : "";
		const bool enableRuntimeQualityFilter = runtimeQualityFilter == "low_weight_high_err_v1";
		const bool enableRuntimeLongRangeAware = runtimeQualityFilter == "low_weight_high_err_downweight_longrange_aware_v1";
		const bool enableRuntimeRoleAware = runtimeQualityFilter == "low_weight_high_err_downweight_role_aware_v1";
		const bool enableRuntimeRecovery = runtimeQualityFilter == "low_weight_high_err_downweight_recovery_v1";
		const bool enableRuntimeStableEvidence = runtimeQualityFilter == "low_weight_high_err_downweight_stable_v1"
			|| enableRuntimeLongRangeAware
			|| enableRuntimeRoleAware
			|| enableRuntimeRecovery;
		const bool enableRuntimeQualityDownweight = runtimeQualityFilter == "low_weight_high_err_downweight_v1"
			|| enableRuntimeStableEvidence;
		const double runtimeLowWeightRatio = get_env_double("SLAM_PAIR_RUNTIME_LOW_WEIGHT_RATIO", 0.25);
		const double runtimeHighErrRatio = get_env_double("SLAM_PAIR_RUNTIME_HIGH_ERR_RATIO", 2.0);
		const int runtimeMinGroupDegree = std::max(0, get_env_int("SLAM_PAIR_RUNTIME_MIN_GROUP_DEGREE", 2));
		const int runtimeMaxFilteredGroupPairs = std::max(0, get_env_int("SLAM_PAIR_RUNTIME_MAX_GROUP_PAIRS", 32));
		const double runtimeDownweightCoef = std::max(0.0, std::min(1.0, get_env_double("SLAM_PAIR_RUNTIME_DOWNWEIGHT_COEF", 0.35)));
		const int runtimeMinEvidenceHits = std::max(1, get_env_int("SLAM_PAIR_RUNTIME_MIN_EVIDENCE_HITS", enableRuntimeStableEvidence ? 2 : 1));
		const double runtimeLongRangeProtectThreshold = get_env_double("SLAM_PAIR_RUNTIME_LONG_RANGE_PROTECT_THRESHOLD", 80.0);
		const double runtimeLocalSupportThreshold = get_env_double("SLAM_PAIR_RUNTIME_LOCAL_SUPPORT_THRESHOLD", 60.0);
		std::atomic<int> runtimeSkippedPairs(0);
		std::atomic<int> runtimeDownweightedPairs(0);
		if (enableRuntimeQualityFilter && !m_runtimeFilteredGroupPairs.empty())
		{
			LogInfo("PairDiagnostics runtime quality filter active: policy={}, blockedGroupPairs={}, minGroupDegree={}",
				runtimeQualityFilter, m_runtimeFilteredGroupPairs.size(), runtimeMinGroupDegree);
		}
		if (enableRuntimeQualityDownweight && !m_runtimeDownweightedGroupPairs.empty())
		{
			LogInfo("PairDiagnostics runtime quality downweight active: policy={}, downweightedGroupPairs={}, coef={}, minGroupDegree={}",
				runtimeQualityFilter, m_runtimeDownweightedGroupPairs.size(), runtimeDownweightCoef, runtimeMinGroupDegree);
		}
		// [新增] 诊断日志：输出初始状态信息（注意：m_innerCounter 在 solve_once 中已递增，所以第一次调用时是 1）
		{
			// std::string msg = "ElementBasedRegistration::gen_mat: Starting, innerCounter=" + std::to_string(m_innerCounter) + ", groupInfo.size()=" + std::to_string(groupInfo.size()) + ", silence=" + (_silence ? "true" : "false");
			// log(msg);
			// LogInfo(msg.c_str());
		}
		//gen running pairs
		std::vector<bool> active(sToGroup.size(), false);
		for (auto& g : groupInfo)
			for (auto& s : g)
				active[s] = true;

		//buffer
		auto ___maxSize = m_buffer.maxSize;
		m_buffer.clear();
		m_buffer.maxSize = ___maxSize;
		if (m_buffer.maxSize < m_runnint_pairs->pairs_size())
			m_buffer.maxSize = m_runnint_pairs->pairs_size();
		if (m_pCorrPointCallBack)
			m_pCorrPointCallBack->set_buffer_size(m_buffer.maxSize, m_innerCounter == 0);

		IRunningPairs::PairInfo* pInfo = 0;
		int pairSz = 0;
		m_runnint_pairs->reset();
		pairSz = m_runnint_pairs->next_buf(&pInfo, -1);
		std::vector<PairRuntimeDiag> pairRuntimeDiag(pairSz);
		//init buffer internal
		std::vector<int> transfer;
		m_buffer.runningOrder.resize(pairSz);
		for (int i = 0; i < pairSz; ++i)
			m_buffer.runningOrder[i] = i;
		m_buffer.transfer.assign(pairSz, -1);
		auto __gSz = m_grouper->group_info().size();

		if (!opt.boost || !this->_useTBB)
		{
			std::sort(m_buffer.runningOrder.begin(), m_buffer.runningOrder.end(), [&](const int v1, const int v2)
			{
				auto& info1 = pInfo[v1];
				auto& info2 = pInfo[v2];
				auto idx1 = sToGroup[info1.site1] * __gSz + sToGroup[info1.site2];
				auto idx2 = sToGroup[info2.site1] * __gSz + sToGroup[info2.site2];
				if (idx1 != idx2)
					return idx1 < idx2;
				return v1 < v2;
			});
		}
		else
		{
#ifndef NO_TBB_SORT
			tbb::parallel_sort(m_buffer.runningOrder.begin(), m_buffer.runningOrder.end(), [&](const int v1, const int v2)
			{
				auto& info1 = pInfo[v1];
				auto& info2 = pInfo[v2];
				auto idx1 = sToGroup[info1.site1] * __gSz + sToGroup[info1.site2];
				auto idx2 = sToGroup[info2.site1] * __gSz + sToGroup[info2.site2];
				if (idx1 != idx2)
					return idx1 < idx2;
				return v1 < v2;
			});
#else
			std::sort(m_buffer.runningOrder.begin(), m_buffer.runningOrder.end(), [&](const int v1, const int v2)
			{
				auto& info1 = pInfo[v1];
				auto& info2 = pInfo[v2];
				auto idx1 = sToGroup[info1.site1] * __gSz + sToGroup[info1.site2];
				auto idx2 = sToGroup[info2.site1] * __gSz + sToGroup[info2.site2];
				if (idx1 != idx2)
					return idx1 < idx2;
				return v1 < v2;
			});
#endif
		}
		int __s = 0;
		int __sz = 0;
		auto maxSz = INT_MAX;
		if(_useTBB)
			maxSz = pairSz / 1000 + 1;
		while(true)
		{
			if (__s >= pairSz)
			{
				m_buffer.runningClass.push_back(__s);
				break;
			}
			auto& info1 = pInfo[m_buffer.runningOrder[__s]];
			auto idx1 = sToGroup[info1.site1] * __gSz + sToGroup[info1.site2];
			int e = __s + 1;
			for(;e < pairSz; ++e)
			{
				if (e - __s >= maxSz)
					break;
				auto& info2 = pInfo[m_buffer.runningOrder[e]];
				auto idx2 = sToGroup[info2.site1] * __gSz + sToGroup[info2.site2];
				if (idx1 != idx2)
					break;
			}
			m_buffer.runningClass.push_back(__s);
			__s = e;
			++__sz;
		}
		if (m_buffer.runningClass.size() < 2) {
			// [已屏蔽] 此日志高频输出
			// std::string msg = "ElementBasedRegistration::gen_mat: m_buffer.runningClass.size()=" + std::to_string(m_buffer.runningClass.size()) + " < 2, returning -1";
			// log(msg);
			// LogInfo(msg.c_str());
			return -1;
		}
		for(int i = 1; i < m_buffer.runningClass.size(); ++i)
		{
			int s = m_buffer.runningClass[i - 1];
			int e = m_buffer.runningClass[i];
			m_buffer.transfer[m_buffer.runningOrder[s]] = i - 1;
		}
		m_buffer.data.resize(__sz);
		std::memset(m_buffer.data.data(), 0, m_buffer.data.size() * sizeof(BufferData));

		auto groupCenters = m_grouper->centers();
		Scnene scTmp;
		if (opt.dump)
		{
			std::vector<float> rts;
			for (int i = 0; i < m_finder->frame_size(); ++i)
			{
				auto rt = m_finder->get_delta_rt(i);
				for (int row = 0; row < 3; row++)
					for (int col = 0; col < 3; ++col)
					{
						rts.push_back(rt.get_rotation()(row, col));
					}
				for (int row = 0; row < 3; row++)
					rts.push_back(rt.get_translation()[row]);
			}
			std::swap(scTmp, sc);
			sc.set_id(m_innerCounter);
			sc.set_rts_init(rts);
			sc.set_groupinfo(m_grouper->group_info());
			sc.set_folder(opt.dumpPath);
		}
		auto& corrPoints = sc.get_corrpoints();
		corrPoints.clear();
		std::vector<uint64_t> frameCover(m_finder->frame_size(), 0);
		std::mutex mtx;
		bool calFrameCover = false;
		std::function<bool(int, int, CorrPointErrorType_e&, float&)> filter;
		// [新增] 诊断日志：输出准备信息（注意：m_innerCounter 在 solve_once 中已递增，所以第一次调用时是 1）
		// {
		// 	std::string msg = "ElementBasedRegistration::gen_mat: About to process " + std::to_string(pairSz) + " pairs, frame_size=" + std::to_string(m_finder->frame_size()) + ", innerCounter=" + std::to_string(m_innerCounter);
		// 	log(msg);
		// 	LogInfo(msg.c_str());
		// }
		auto tbb_func = [&](uint64_t s, uint64_t e)
		{
			// [新增] 在 lambda 函数的最开始就输出日志，确保能看到是否被调用
			// {
			// 	std::string msg = "tbb_func: LAMBDA ENTERED, s=" + std::to_string(s) + ", e=" + std::to_string(e);
			// 	LogInfo(msg.c_str());
			// 	// 强制刷新（如果可能）
			// 	std::flush(std::cout);
			// }
			//buffer
			array<Matrix<double, 6, 1>, 2> buffer61;
			array<double, 2> dBuffer;
			array<Vector3d, 2> vecBuffer;
			array<Matrix<double, 3, 6>, 2> buffer36;

			int typeId = 0;
			std::vector<double> weights;
			IFinder::Output datas;
			auto& sPts = datas[0];
			auto& dPts = datas[1];
			auto& dNorms = datas[2];
			auto& srcWeight = datas.weights;
			FinderBuffer _finderBuf;
			FinderBuffer* pFinderBuf = &_finderBuf;
			if(m_buffer.runningClass.size() - 1 == e - s)
			{
				pFinderBuf = &m_finderBuf;
			}
			auto& finderBuf = *pFinderBuf;
			//loop
			// [新增] 强制输出日志，确保能看到循环是否执行
			// {
			// 	std::string msg = "tbb_func: ENTERED, s=" + std::to_string(s) + ", e=" + std::to_string(e) + ", runningClass.size()=" + std::to_string(m_buffer.runningClass.size()) + ", innerCounter=" + std::to_string(m_innerCounter);
			// 	LogInfo(msg.c_str());
			// }
			for (size_t iii = s; iii < e; ++iii)
			{
				if (m_interrupt())
					break;
				auto s = m_buffer.runningClass[iii];
				auto e = m_buffer.runningClass[iii + 1];
				// [新增] 强制输出前几个 block 的日志
				if (iii < 5) {
					// std::string msg = "tbb_func: Processing block " + std::to_string(iii) + ", block_s=" + std::to_string(s) + ", block_e=" + std::to_string(e) + ", pairs_in_block=" + std::to_string(e - s);
					// LogInfo(msg.c_str());
				}
				for(auto jjj = s; jjj < e; ++jjj)
				{
					auto& dstBuffer = m_buffer.data[iii];
					auto pairId = m_buffer.runningOrder[jjj];
					auto& pairDiag = pairRuntimeDiag[pairId];
					pairDiag.visited = true;
					if (m_interrupt())
						break;
					auto& index = pInfo[pairId];
					auto& sI = index.site1;
					auto& sJ = index.site2;
					auto& buffer = dstBuffer;
					auto& gI = sToGroup[sI];
					auto& gJ = sToGroup[sJ];
					// [新增] 强制输出前几个帧对的日志
#ifdef DEBUG_ELEMENTBASEDREGISTRATION
					if (jjj < s + 5) {
						std::string msg = "tbb_func: Processing pair jjj=" + std::to_string(jjj) + " (pairId=" + std::to_string(pairId) + "), sI=" + std::to_string(sI) + ", sJ=" + std::to_string(sJ) + ", gI=" + std::to_string(gI) + ", gJ=" + std::to_string(gJ) + ", active[sI]=" + (active[sI] ? "true" : "false") + ", active[sJ]=" + (active[sJ] ? "true" : "false");
						LogInfo(msg.c_str());
					}
#endif
								// [新增] 诊断日志：记录为什么某些帧对被跳过（注意：m_innerCounter 可能是 0 或 1，取决于调用路径）
#ifdef DEBUG_ELEMENTBASEDREGISTRATION
					if (m_innerCounter <= 1) {
						if (!active[sI] || !active[sJ]) {
							std::string msg = "Frame pair [" + std::to_string(sI) + ", " + std::to_string(sJ) + "] skipped: frame not active (active[" + std::to_string(sI) + "]=" + (active[sI] ? "true" : "false") + ", active[" + std::to_string(sJ) + "]=" + (active[sJ] ? "true" : "false") + ")";
							log(msg);
							LogInfo(msg.c_str()); // 直接使用 LogInfo 确保输出
						} else if (gI < 0 || gJ < 0) {
							std::string msg = "Frame pair [" + std::to_string(sI) + ", " + std::to_string(sJ) + "] skipped: invalid group (gI=" + std::to_string(gI) + ", gJ=" + std::to_string(gJ) + ")";
							log(msg);
							LogInfo(msg.c_str());
						} else if (gI == gJ) {
							std::string msg = "Frame pair [" + std::to_string(sI) + ", " + std::to_string(sJ) + "] skipped: same group (gI=gJ=" + std::to_string(gI) + ")";
							log(msg);
							LogInfo(msg.c_str());
						}
					}
#endif
					if (!active[sI] || !active[sJ] || gI < 0 || gJ < 0 || gI == gJ)
					{
						if (!active[sI] || !active[sJ] || gI < 0 || gJ < 0)
							pairDiag.skippedByActive = true;
						if (gI == gJ)
							pairDiag.skippedBySameGroup = true;
						buffer.valid = false;
						continue;
					}
					if (enableRuntimeQualityFilter && !m_runtimeFilteredGroupPairs.empty()
						&& m_runtimeFilteredGroupPairs.find(normalize_group_pair(gI, gJ)) != m_runtimeFilteredGroupPairs.end())
					{
						pairDiag.skippedByFilter = true;
						++runtimeSkippedPairs;
						buffer.valid = false;
						continue;
					}
					if (m_groupCut->is_cutted(gI, gJ))
					{
						pairDiag.skippedByGroupCut = true;
						// [新增] 诊断日志：记录被 groupCut 切断的帧对
#ifdef DEBUG_ELEMENTBASEDREGISTRATION
						if (m_innerCounter <= 1) {
							std::string msg = "Frame pair [" + std::to_string(sI) + ", " + std::to_string(sJ) + "] skipped: groupCut cutted (gI=" + std::to_string(gI) + ", gJ=" + std::to_string(gJ) + ")";
							log(msg);
							LogInfo(msg.c_str());
						}
#endif
						buffer.valid = false;
						continue;
					}
					auto filterE = CorrPointErrorType_e::TYPE_UNKNOWN;
					auto filterCoef = 1.0f;
					if (filter)
					{
						auto b = filter(sI, sJ, filterE, filterCoef);
						// [新增] 诊断日志：记录被 filter 过滤掉的帧对
#ifdef DEBUG_ELEMENTBASEDREGISTRATION
						if (m_innerCounter <= 1 && !b) {
							std::string msg = "Frame pair [" + std::to_string(sI) + ", " + std::to_string(sJ) + "] skipped: filtered out by filter function";
							log(msg);
							LogInfo(msg.c_str());
						}
#endif
						if (!b)
						{
							pairDiag.skippedByFilter = true;
							continue;
						}
					}

					const bool runtimePairDownweighted = enableRuntimeQualityDownweight && !m_runtimeDownweightedGroupPairs.empty()
						&& m_runtimeDownweightedGroupPairs.find(normalize_group_pair(gI, gJ)) != m_runtimeDownweightedGroupPairs.end();
					const double runtimePairWeightCoef = runtimePairDownweighted ? runtimeDownweightCoef : 1.0;
					if (runtimePairDownweighted)
						++runtimeDownweightedPairs;

					int disNum = 0;
					Eigen::Vector4d c1(groupCenters[gI][0], groupCenters[gI][1], groupCenters[gI][2], 0.0);
					Eigen::Vector4d c2(groupCenters[gJ][0], groupCenters[gJ][1], groupCenters[gJ][2], 0.0);
					// calculate cloud point
					for (typeId = 0; typeId < index.sz; ++typeId)
					{
						auto t = index.get_type(typeId);
						if (filter)
							t.errorType = filterE;
						if (t.classType != CorrPointClass_e::CLASS_CLOUD)
							continue;
						if (t.errorType != CorrPointErrorType_e::TYPE_DIS
							&& t.errorType != CorrPointErrorType_e::TYPE_NORMAL_DIS
							&& t.errorType != CorrPointErrorType_e::TYPE_MIX_DIS)
							continue;
						m_finder->get_corr_points_d(sI, sJ, t, datas, finderBuf);
						pairDiag.totalCorrPoints += static_cast<int>(sPts.size());
						// [新增] 记录每对帧的对应点数量，用于调试全局优化
#ifdef DEBUG_ELEMENTBASEDREGISTRATION
						if (m_innerCounter <= 1) {
							std::string msg = "Frame pair [" + std::to_string(sI) + ", " + std::to_string(sJ) + "]: " + std::to_string(sPts.size()) + " correspondence points found.";
							log(msg);
							LogInfo(msg.c_str());
							if (sPts.size() < 3) {
								std::string msg2 = "Frame pair [" + std::to_string(sI) + ", " + std::to_string(sJ) + "] skipped: too few correspondence points (" + std::to_string(sPts.size()) + " < 3)";
								log(msg2);
								LogInfo(msg2.c_str());
							}
						}
#endif
						if (sPts.size() < 3)
							continue;
						if (m_pCorrPointCallBack&&t.errorType == CorrPointErrorType_e::TYPE_NORMAL_DIS)
						{
							m_pCorrPointCallBack->deal_with_corr_point(sI, sJ, pairId, m_innerCounter, sPts, dPts, dNorms);
						}
						auto forceUseP2p = false;
						weights.assign(sPts.size(), 1.0);
						bool bChain = m_chainFunc && m_chainFunc(sI, sJ);
						if (opt.useLenWeight)
						{
							for (int k = 0; k < sPts.size(); ++k)
							{
								double dis = 0;
								auto dis2 = 0.0;
								auto thre = opt.lenThre;
								if (bChain)
									thre = std::max(10.0, thre);//TODO
								if (t.errorType == CorrPointErrorType_e::TYPE_NORMAL_DIS)
									dis = (sPts[k] - dPts[k]).dot(dNorms[k]),
									dis2 = dis * dis;
								else
									dis2 = (sPts[k] - dPts[k]).squaredNorm();
								if (dis2 < thre * thre)
									continue;
								weights[k] = thre * thre / dis2;
							}
						}
						if (srcWeight.size() == weights.size())
							for (int j = 0; j < weights.size(); ++j)
								weights[j] *= srcWeight[j];
						if (runtimePairDownweighted)
							for (auto& w : weights)
								w *= runtimePairWeightCoef;
						if (opt.dump && opt.dumpCorrPoint && !opt.dumpRefCorrPointOnly)
						{
							CorrPoints corr;
							corr.srcImageId = sI;
							corr.dstImageId = sJ;
							corr.property["type"] = "cloud";
							CorrPoint cp;
							for (int k = 0; k < sPts.size(); ++k)
							{
								for (int v = 0; v < 3; ++v)
								{
									cp.src[v] = sPts[k][v];
									cp.dst[v] = dPts[k][v];
									if (t.errorType == CorrPointErrorType_e::TYPE_NORMAL_DIS)
									{
										cp.dstNormal[v] = dNorms[k][v];
									}
									else
										cp.dstNormal[v] = 0;
								}
								corr.points.push_back(cp);
							}
							corrPoints.push_back(corr);
						}

						const double errContribution = m_finder->cal_error_value_d(datas, t.errorType, weights);
						buffer.err += errContribution;
						pairDiag.err += errContribution;
						auto avgErr = 0.0;
						if (sPts.size() > 0 && dNorms.size() == sPts.size())
						{
							avgErr = 0;
							for (auto i = 0; i < sPts.size(); ++i)
								avgErr += std::abs((sPts[i] - dPts[i]).dot(dNorms[i]));
							avgErr = avgErr / sPts.size();
						}
						double forceUseP2pCoef = 1.0;
						if (m_pIRelationTip)
							forceUseP2p = m_pIRelationTip->need_use_p2p_dis(sI, sJ, avgErr, forceUseP2pCoef);

						bool bRemote = false;
						bool bFine = false;
						if (calFrameCover)
						{
							mtx.lock();
							frameCover[sI] += sPts.size();
							frameCover[sJ] += sPts.size();
							mtx.unlock();
						}
						if (opt.hasEditFrame && opt.editFrameThre > 0)
						{
							if (sPts.size() > 0)
							{
								bRemote = avgErr > opt.editFrameThre;
								bFine = avgErr < opt.editFrameThre / 2.0;
							}
						}
						
						for (auto& p : sPts) p -= c1;
						for (auto& p : dPts) p -= c2;

						if (t.errorType == CorrPointErrorType_e::TYPE_DIS)
						{
							auto coef = 1.0 * filterCoef;
							for (auto i = 0; i < sPts.size(); ++i)
								generate_coefs(sPts[i], dPts[i], coef * weights[i], gI, gJ, buffer.AMats, buffer.BMats, buffer36, dBuffer, vecBuffer);
						}else if(t.errorType == CorrPointErrorType_e::TYPE_MIX_DIS)
						{
							auto coef = 1.0 * filterCoef;//TODO
							for (auto i = 0; i < sPts.size(); ++i)
								generate_coefs(sPts[i], dPts[i], coef * weights[i], gI, gJ, buffer.AMats, buffer.BMats, buffer36, dBuffer, vecBuffer);
							for (auto i = 0; i < sPts.size(); ++i)
								generate_coefs_normal(sPts[i], dPts[i], dNorms[i], weights[i], gI, gJ, buffer.AMats, buffer.BMats, buffer61, dBuffer, vecBuffer);
						}
						else
						{
							if (bChain || forceUseP2p)
							{
								auto coef = 2.0;
								if (forceUseP2p)
									coef = forceUseP2pCoef;
								for (int i = 0; i < sPts.size(); ++i)
									generate_coefs(sPts[i], dPts[i], coef * weights[i], gI, gJ, buffer.AMats, buffer.BMats, buffer36, dBuffer, vecBuffer);
							}
							else if (opt.hasEditFrame && opt.editFrameThre > 0)
							{
								if ((!bRemote && sPts.size() < 50)
									|| (bFine && sPts.size() > 20))
								{
									auto coef = 2.0;
									if (bFine && sPts.size() > 20)
									{
										coef = 0.1;
									}
									for (int i = 0; i < sPts.size(); ++i)
										generate_coefs(sPts[i], dPts[i], coef * weights[i], gI, gJ, buffer.AMats, buffer.BMats, buffer36, dBuffer, vecBuffer);
								}
								for (auto i = 0; i < sPts.size(); ++i)
									generate_coefs_normal(sPts[i], dPts[i], dNorms[i], weights[i], gI, gJ, buffer.AMats, buffer.BMats, buffer61, dBuffer, vecBuffer);
							}
							else 
							{
								for (auto i = 0; i < sPts.size(); ++i)
									generate_coefs_normal(sPts[i], dPts[i], dNorms[i], weights[i], gI, gJ, buffer.AMats, buffer.BMats, buffer61, dBuffer, vecBuffer);
							}
						}
						double weightContribution = 0.0;
						for (auto& w : weights)
						{
							buffer.weight += w;
							weightContribution += w;
						}
						pairDiag.weight += weightContribution;
						pairDiag.acceptedCorrPoints += static_cast<int>(sPts.size());
						disNum += sPts.size();
						pairDiag.valid = true;
						buffer.valid = true;
					}// round cloud

					 // calculate ref point
					for (typeId = 0; typeId < index.sz; ++typeId)
					{
						auto& t = index.get_type(typeId);
						if (t.classType != CorrPointClass_e::CLASS_REF && t.classType != CorrPointClass_e::CLASS_REF_WITH_ID)
							continue;
						if (t.errorType != CorrPointErrorType_e::TYPE_DIS && t.errorType != CorrPointErrorType_e::TYPE_NORMAL_DIS)
							continue;
						m_finder->get_corr_points_d(sI, sJ, t, datas, finderBuf);
						pairDiag.totalCorrPoints += static_cast<int>(sPts.size());
						// [新增] 记录 ref point 对应点数量
#ifdef DEBUG_ELEMENTBASEDREGISTRATION
						if (m_innerCounter <= 1 && sPts.size() > 0) {
							log("Frame pair [" + std::to_string(sI) + ", " + std::to_string(sJ) + "]: " + std::to_string(sPts.size()) + " ref correspondence points found.");
						}
#endif
						if (sPts.size() <= 0)
							continue;
						if (sPts.size() < 3 && t.classType != CorrPointClass_e::CLASS_REF_WITH_ID && opt.enableRefCheck3)
							continue;
						if (opt.balancedWeight && disNum > 0)
							weights.assign(sPts.size(), (double)disNum * opt.refRate / (double)sPts.size());
						else
							weights.assign(sPts.size(), 1.0);

						if (opt.useLenWeight)
						{
							for (int k = 0; k < sPts.size(); ++k)
							{
								double dis = 0;
								auto dis2 = 0.0;
								if (t.errorType == CorrPointErrorType_e::TYPE_NORMAL_DIS)
									dis = (sPts[k] - dPts[k]).dot(dNorms[k]),
									dis2 = dis * dis;
								else
									dis2 = (sPts[k] - dPts[k]).squaredNorm();
								if (dis2 < opt.lenThre * opt.lenThre)
									continue;
								weights[k] *= opt.lenThre * opt.lenThre / dis2;
							}
						}
						if (runtimePairDownweighted)
							for (auto& w : weights)
								w *= runtimePairWeightCoef;

						if (opt.dump && opt.dumpCorrPoint)
						{
							CorrPoints corr;
							corr.srcImageId = sI;
							corr.dstImageId = sJ;
							corr.property["type"] = "refNoId";
							CorrPoint cp;
							for (int k = 0; k < sPts.size(); ++k)
							{
								for (int v = 0; v < 3; ++v)
								{
									cp.src[v] = sPts[k][v];
									cp.dst[v] = dPts[k][v];
									if (t.errorType == CorrPointErrorType_e::TYPE_NORMAL_DIS)
									{
										cp.dstNormal[v] = dNorms[k][v];
									}
									else
										cp.dstNormal[v] = 0;
								}
								corr.points.push_back(cp);
							}
							corrPoints.push_back(corr);
						}

						const double errContribution = m_finder->cal_error_value_d(datas, t.errorType, weights);
						buffer.err += errContribution;
						pairDiag.err += errContribution;
						for (auto& p : sPts) p -= c1;
						for (auto& p : dPts) p -= c2;
						if (t.errorType == CorrPointErrorType_e::TYPE_DIS)
						{
							for (auto i = 0; i < sPts.size(); ++i)
								generate_coefs(sPts[i], dPts[i], weights[i], gI, gJ, buffer.AMats, buffer.BMats, buffer36, dBuffer, vecBuffer);
						}
						else
						{
							for (auto i = 0; i < sPts.size(); ++i)
								generate_coefs_normal(sPts[i], dPts[i], dNorms[i], weights[i], gI, gJ, buffer.AMats, buffer.BMats, buffer61, dBuffer, vecBuffer);
						}
						double weightContribution = 0.0;
						for (auto& w : weights)
						{
							buffer.weight += w;
							weightContribution += w;
						}
						pairDiag.weight += weightContribution;
						pairDiag.acceptedCorrPoints += static_cast<int>(sPts.size());
						pairDiag.valid = true;
						buffer.valid = true;
					}// round ref
				}//each pair
			}//each block
		};//func

		// [已屏蔽] 此日志高频输出（每次 gen_mat 调用）
		// {
		// 	std::string msg = "ElementBasedRegistration::gen_mat: About to call one_round, runningClass.size()=" + std::to_string(m_buffer.runningClass.size()) + ", opt.boost=" + (opt.boost ? "true" : "false") + ", _useTBB=" + (_useTBB ? "true" : "false") + ", opt.bDentalScanning=" + (opt.bDentalScanning ? "true" : "false");
		// 	log(msg);
		// 	LogInfo(msg.c_str());
		// }
		auto one_round = [&]()
		{
				if (!opt.boost || !this->_useTBB || (opt.dump && opt.dumpCorrPoint))
					tbb_func(0, m_buffer.runningClass.size() - 1);
				else
					RegistrationHelper::tbb_run(0, m_buffer.runningClass.size() - 1, tbb_func, _threadN);
		};
		if (opt.bDentalScanning)
		{
			calFrameCover = true;
			one_round();
			calFrameCover = false;
			filter = [&frameCover](int s1, int s2, CorrPointErrorType_e& e, float& coef)->bool
			{
				e = CorrPointErrorType_e::TYPE_DIS;
				coef = 1.01;
				if (s1 < 0 || s2 < 0 || s1 >= frameCover.size() || s2 >= frameCover.size())
					return false;
				auto a1 = frameCover[s1];
				auto a2 = frameCover[s2];
				if (a1 < 200 || a2 < 200)
					return true;
				return false;
			};
			one_round();
		}
		else
			one_round();
		if (enableRuntimeQualityFilter && runtimeSkippedPairs.load() > 0)
		{
			LogInfo("PairDiagnostics runtime quality filter applied: policy={}, blockedGroupPairs={}, skippedPairs={}",
				runtimeQualityFilter, m_runtimeFilteredGroupPairs.size(), runtimeSkippedPairs.load());
		}
		if (enableRuntimeQualityDownweight && runtimeDownweightedPairs.load() > 0)
		{
			LogInfo("PairDiagnostics runtime quality downweight applied: policy={}, downweightedGroupPairs={}, appliedPairs={}, coef={}",
				runtimeQualityFilter, m_runtimeDownweightedGroupPairs.size(), runtimeDownweightedPairs.load(), runtimeDownweightCoef);
		}
		if (m_interrupt())
			return -1;

		// Tier-0 diagnostics: summarize selected pairs that actually generated constraints.
		if (m_innerCounter <= 1 || enableRuntimeRecovery) {
			int visitedPairs = 0;
			int validPairs = 0;
			int skippedByActive = 0;
			int skippedBySameGroup = 0;
			int skippedByGroupCut = 0;
			int skippedByFilter = 0;
			int totalCorrPoints = 0;
			int acceptedCorrPoints = 0;
			double totalWeight = 0.0;
			double totalErr = 0.0;
			std::vector<double> selectedDistances;
			std::vector<double> validDistances;
			std::vector<double> invalidDistances;
			const int groupSz = static_cast<int>(m_grouper->group_info().size());
			std::vector<GroupPairRuntimeDiag> groupPairDiag(groupSz * groupSz);
			std::vector<PairQualityBucketDiag> qualityBuckets(4);
			qualityBuckets[0].label = "d0_40";
			qualityBuckets[1].label = "d40_60";
			qualityBuckets[2].label = "d60_80";
			qualityBuckets[3].label = "d80_inf";
			for (auto& bucket : qualityBuckets)
				bucket.validGroupPair.assign(groupSz * groupSz, false);
			auto bucketIndexForDistance = [](double distance) -> int
			{
				if (distance <= 40.0)
					return 0;
				if (distance <= 60.0)
					return 1;
				if (distance <= 80.0)
					return 2;
				return 3;
			};

			for (int i = 0; i < pairSz; ++i) {
				auto& index = pInfo[i];
				auto& diag = pairRuntimeDiag[i];
				if (diag.visited)
					++visitedPairs;
				if (diag.valid)
					++validPairs;
				if (diag.skippedByActive)
					++skippedByActive;
				if (diag.skippedBySameGroup)
					++skippedBySameGroup;
				if (diag.skippedByGroupCut)
					++skippedByGroupCut;
				if (diag.skippedByFilter)
					++skippedByFilter;
				totalCorrPoints += diag.totalCorrPoints;
				acceptedCorrPoints += diag.acceptedCorrPoints;
				totalWeight += diag.weight;
				totalErr += diag.err;
				selectedDistances.push_back(index.diagDistance);
				if (diag.valid)
					validDistances.push_back(index.diagDistance);
				else
					invalidDistances.push_back(index.diagDistance);

				int g1 = index.diagGroup1;
				int g2 = index.diagGroup2;
				if ((g1 < 0 || g2 < 0) && index.site1 >= 0 && index.site2 >= 0
					&& index.site1 < sToGroup.size() && index.site2 < sToGroup.size())
				{
					g1 = sToGroup[index.site1];
					g2 = sToGroup[index.site2];
				}
				if (g1 < 0 || g2 < 0 || g1 >= groupSz || g2 >= groupSz)
					continue;

				auto& bucket = qualityBuckets[bucketIndexForDistance(index.diagDistance)];
				++bucket.selected;
				auto& groupDiag = groupPairDiag[g1 * groupSz + g2];
				groupDiag.g1 = g1;
				groupDiag.g2 = g2;
				++groupDiag.selected;
				groupDiag.selectedDistanceSum += index.diagDistance;
				if (diag.valid)
				{
					++groupDiag.valid;
					groupDiag.validDistanceSum += index.diagDistance;
					groupDiag.acceptedCorrPoints += diag.acceptedCorrPoints;
					groupDiag.weight += diag.weight;
					groupDiag.err += diag.err;
					++bucket.valid;
					bucket.weight += diag.weight;
					bucket.err += diag.err;
					bucket.validGroupPair[g1 * groupSz + g2] = true;
				}
			}

			int validBuffers = 0;
			for (auto& buffer : m_buffer.data)
				if (buffer.valid)
					++validBuffers;

			auto selectedStats = make_pair_distance_stats(selectedDistances);
			auto validStats = make_pair_distance_stats(validDistances);
			auto invalidStats = make_pair_distance_stats(invalidDistances);
			const double validRatio = pairSz > 0 ? static_cast<double>(validPairs) * 100.0 / static_cast<double>(pairSz) : 0.0;
			const double errPerWeight = totalWeight > 0.0 ? totalErr / totalWeight : 0.0;

			LogInfo("Correspondence points summary: Total pairs={}, Valid pairs={}", pairSz, validPairs);
			LogInfo("PairDiagnostics summary: selectedPairs={}, visitedPairs={}, validPairs={}, validRatio={}%, skipped[active={}, sameGroup={}, groupCut={}, filter={}], corrPoints[total={}, accepted={}], weight={}, errPerWeight={}",
				pairSz, visitedPairs, validPairs, validRatio, skippedByActive, skippedBySameGroup, skippedByGroupCut, skippedByFilter,
				totalCorrPoints, acceptedCorrPoints, totalWeight, errPerWeight);
			LogInfo("PairDiagnostics distance: selected[count={}, min={}, avg={}, p95={}, max={}], valid[count={}, min={}, avg={}, p95={}, max={}], invalid[count={}, min={}, avg={}, p95={}, max={}]",
				selectedStats.count, selectedStats.min, selectedStats.avg, selectedStats.p95, selectedStats.max,
				validStats.count, validStats.min, validStats.avg, validStats.p95, validStats.max,
				invalidStats.count, invalidStats.min, invalidStats.avg, invalidStats.p95, invalidStats.max);
			LogInfo("PairDiagnostics buffer summary: bufferEntries={}, validBuffers={}", m_buffer.data.size(), validBuffers);
			for (const auto& bucket : qualityBuckets)
			{
				int bucketValidGroupPairs = 0;
				for (bool hasValidGroupPair : bucket.validGroupPair)
					if (hasValidGroupPair)
						++bucketValidGroupPairs;
				const double bucketValidRatio = bucket.selected > 0
					? static_cast<double>(bucket.valid) * 100.0 / static_cast<double>(bucket.selected)
					: 0.0;
				const double bucketErrPerWeight = bucket.weight > 0.0 ? bucket.err / bucket.weight : 0.0;
				LogInfo("PairDiagnostics quality bucket {}: selected={}, valid={}, validRatio={}%, validWeight={}, errPerWeight={}, validGroupPairs={}",
					bucket.label, bucket.selected, bucket.valid, bucketValidRatio, bucket.weight, bucketErrPerWeight, bucketValidGroupPairs);
			}

			int groupPairsWithSelected = 0;
			int groupPairsWithValid = 0;
			int groupPairsWithoutValid = 0;
			std::vector<GroupPairRuntimeDiag> groupPairs;
			for (auto& diag : groupPairDiag)
			{
				if (diag.selected <= 0)
					continue;
				++groupPairsWithSelected;
				if (diag.valid > 0)
					++groupPairsWithValid;
				else
					++groupPairsWithoutValid;
				groupPairs.push_back(diag);
			}
			LogInfo("PairDiagnostics group-pair summary: selectedGroupPairs={}, validGroupPairs={}, noValidGroupPairs={}",
				groupPairsWithSelected, groupPairsWithValid, groupPairsWithoutValid);

			std::vector<std::vector<int>> validGroupAdj(groupSz);
			std::vector<int> validGroupDegree(groupSz, 0);
			int validGroupEdgeCount = 0;
			for (const auto& diag : groupPairs)
			{
				if (diag.valid <= 0 || diag.g1 < 0 || diag.g2 < 0 || diag.g1 >= groupSz || diag.g2 >= groupSz || diag.g1 == diag.g2)
					continue;
				++validGroupEdgeCount;
				validGroupAdj[diag.g1].push_back(diag.g2);
				validGroupAdj[diag.g2].push_back(diag.g1);
				++validGroupDegree[diag.g1];
				++validGroupDegree[diag.g2];
			}
			int activeGroups = 0;
			int validConstraintGroups = 0;
			int isolatedActiveGroups = 0;
			int degreeGe2Groups = 0;
			int degreeGe4Groups = 0;
			std::vector<double> activeGroupDegrees;
			std::vector<char> activeGroup(groupSz, 0);
			for (int g = 0; g < groupSz; ++g)
			{
				const bool active = g < groupInfo.size() && !groupInfo[g].empty();
				activeGroup[g] = active ? 1 : 0;
				if (!active)
					continue;
				++activeGroups;
				activeGroupDegrees.push_back(static_cast<double>(validGroupDegree[g]));
				if (validGroupDegree[g] > 0)
					++validConstraintGroups;
				else
					++isolatedActiveGroups;
				if (validGroupDegree[g] >= 2)
					++degreeGe2Groups;
				if (validGroupDegree[g] >= 4)
					++degreeGe4Groups;
			}
			std::vector<char> visitedGroup(groupSz, 0);
			std::vector<int> stack;
			int componentCount = 0;
			int largestComponentGroups = 0;
			for (int g = 0; g < groupSz; ++g)
			{
				if (!activeGroup[g] || visitedGroup[g])
					continue;
				++componentCount;
				int componentSize = 0;
				stack.clear();
				stack.push_back(g);
				visitedGroup[g] = 1;
				while (!stack.empty())
				{
					const int cur = stack.back();
					stack.pop_back();
					++componentSize;
					for (int next : validGroupAdj[cur])
					{
						if (next < 0 || next >= groupSz || !activeGroup[next] || visitedGroup[next])
							continue;
						visitedGroup[next] = 1;
						stack.push_back(next);
					}
				}
				largestComponentGroups = std::max(largestComponentGroups, componentSize);
			}
			const double selectedToValidGroupPairPct = groupPairsWithSelected > 0
				? static_cast<double>(groupPairsWithValid) * 100.0 / static_cast<double>(groupPairsWithSelected)
				: 0.0;
			const double validGroupCoveragePct = activeGroups > 0
				? static_cast<double>(validConstraintGroups) * 100.0 / static_cast<double>(activeGroups)
				: 0.0;
			const double largestComponentPct = activeGroups > 0
				? static_cast<double>(largestComponentGroups) * 100.0 / static_cast<double>(activeGroups)
				: 0.0;
			const auto degreeStats = make_pair_distance_stats(activeGroupDegrees);
			LogInfo("PairDiagnostics group-pair coverage: selectedToValidGroupPairPct={}%, validGroupCoverage={}%, activeGroups={}, validConstraintGroups={}, isolatedActiveGroups={}",
				selectedToValidGroupPairPct, validGroupCoveragePct, activeGroups, validConstraintGroups, isolatedActiveGroups);
			LogInfo("PairDiagnostics constraint graph: validEdges={}, components={}, largestComponentGroups={}, largestComponentPct={}%",
				validGroupEdgeCount, componentCount, largestComponentGroups, largestComponentPct);
			LogInfo("PairDiagnostics constraint graph degree: activeGroups={}, min={}, avg={}, p95={}, max={}, degreeGe2Groups={}, degreeGe4Groups={}",
				degreeStats.count, degreeStats.min, degreeStats.avg, degreeStats.p95, degreeStats.max, degreeGe2Groups, degreeGe4Groups);

			std::set<std::pair<int, int>> bridgeGroupPairs;
			for (const auto& diag : groupPairs)
			{
				if (diag.valid <= 0 || diag.g1 < 0 || diag.g2 < 0 || diag.g1 >= groupSz || diag.g2 >= groupSz || diag.g1 == diag.g2)
					continue;
				std::vector<char> seen(groupSz, 0);
				std::vector<int> bridgeStack;
				bridgeStack.push_back(diag.g1);
				seen[diag.g1] = 1;
				while (!bridgeStack.empty())
				{
					const int cur = bridgeStack.back();
					bridgeStack.pop_back();
					for (int next : validGroupAdj[cur])
					{
						if (next < 0 || next >= groupSz || !activeGroup[next] || seen[next])
							continue;
						if ((cur == diag.g1 && next == diag.g2) || (cur == diag.g2 && next == diag.g1))
							continue;
						seen[next] = 1;
						bridgeStack.push_back(next);
					}
				}
				if (!seen[diag.g2])
					bridgeGroupPairs.insert(normalize_group_pair(diag.g1, diag.g2));
			}

			struct RoleQualityStats
			{
				int selectedGroupPairs = 0;
				int validGroupPairs = 0;
				int bridgeGroupPairs = 0;
				int validPairs = 0;
				double weight = 0.0;
				double err = 0.0;
			};
			auto addRoleStats = [&](const char* label, const std::function<bool(const GroupPairRuntimeDiag&)>& accept)
			{
				RoleQualityStats stats;
				for (const auto& diag : groupPairs)
				{
					if (!accept(diag))
						continue;
					++stats.selectedGroupPairs;
					if (diag.valid <= 0)
						continue;
					++stats.validGroupPairs;
					stats.validPairs += diag.valid;
					stats.weight += diag.weight;
					stats.err += diag.err;
					if (bridgeGroupPairs.find(normalize_group_pair(diag.g1, diag.g2)) != bridgeGroupPairs.end())
						++stats.bridgeGroupPairs;
				}
				const double errPerWeight = stats.weight > 0.0 ? stats.err / stats.weight : 0.0;
				LogInfo("PairDiagnostics role quality {}: selectedGroupPairs={}, validGroupPairs={}, bridgeGroupPairs={}, validPairs={}, validWeight={}, errPerWeight={}",
					label, stats.selectedGroupPairs, stats.validGroupPairs, stats.bridgeGroupPairs, stats.validPairs, stats.weight, errPerWeight);
			};
			addRoleStats("local_support", [](const GroupPairRuntimeDiag& diag)
			{
				const double avgDistance = diag.valid > 0
					? diag.validDistanceSum / static_cast<double>(diag.valid)
					: (diag.selected > 0 ? diag.selectedDistanceSum / static_cast<double>(diag.selected) : 0.0);
				return avgDistance <= 60.0;
			});
			addRoleStats("mid_range", [](const GroupPairRuntimeDiag& diag)
			{
				const double avgDistance = diag.valid > 0
					? diag.validDistanceSum / static_cast<double>(diag.valid)
					: (diag.selected > 0 ? diag.selectedDistanceSum / static_cast<double>(diag.selected) : 0.0);
				return avgDistance > 60.0 && avgDistance <= 80.0;
			});
			addRoleStats("long_range", [](const GroupPairRuntimeDiag& diag)
			{
				const double avgDistance = diag.valid > 0
					? diag.validDistanceSum / static_cast<double>(diag.valid)
					: (diag.selected > 0 ? diag.selectedDistanceSum / static_cast<double>(diag.selected) : 0.0);
				return avgDistance > 80.0;
			});

			std::vector<double> groupValidWeights(groupSz, 0.0);
			std::vector<double> groupValidErrs(groupSz, 0.0);
			for (const auto& diag : groupPairs)
			{
				if (diag.valid <= 0 || diag.g1 < 0 || diag.g2 < 0 || diag.g1 >= groupSz || diag.g2 >= groupSz || diag.g1 == diag.g2)
					continue;
				groupValidWeights[diag.g1] += diag.weight;
				groupValidWeights[diag.g2] += diag.weight;
				groupValidErrs[diag.g1] += diag.err;
				groupValidErrs[diag.g2] += diag.err;
			}
			std::vector<double> activeGroupWeights;
			std::vector<double> activeGroupErrPerWeights;
			activeGroupWeights.reserve(groupSz);
			activeGroupErrPerWeights.reserve(groupSz);
			for (int g = 0; g < groupSz; ++g)
			{
				if (!activeGroup[g])
					continue;
				activeGroupWeights.push_back(groupValidWeights[g]);
				activeGroupErrPerWeights.push_back(groupValidWeights[g] > 0.0 ? groupValidErrs[g] / groupValidWeights[g] : 0.0);
			}
			const auto groupWeightStats = make_pair_distance_stats(activeGroupWeights);
			const auto groupErrStats = make_pair_distance_stats(activeGroupErrPerWeights);
			int lowValidDegreeGroups = 0;
			int lowValidWeightGroups = 0;
			int highErrGroups = 0;
			const double lowWeightThreshold = groupWeightStats.avg * 0.25;
			const double highErrThreshold = groupErrStats.avg * 2.0;
			for (int g = 0; g < groupSz; ++g)
			{
				if (!activeGroup[g])
					continue;
				if (validGroupDegree[g] < 2)
					++lowValidDegreeGroups;
				if (groupValidWeights[g] <= lowWeightThreshold)
					++lowValidWeightGroups;
				const double groupErrPerWeight = groupValidWeights[g] > 0.0 ? groupValidErrs[g] / groupValidWeights[g] : 0.0;
				if (groupErrPerWeight >= highErrThreshold && groupValidWeights[g] > 0.0)
					++highErrGroups;
			}
			LogInfo("PairDiagnostics effective group quality: activeGroups={}, lowDegreeGroups={}, lowWeightGroups={}, highErrGroups={}, validWeight[min={}, avg={}, p95={}, max={}], errPerWeight[min={}, avg={}, p95={}, max={}]",
				activeGroups, lowValidDegreeGroups, lowValidWeightGroups, highErrGroups,
				groupWeightStats.min, groupWeightStats.avg, groupWeightStats.p95, groupWeightStats.max,
				groupErrStats.min, groupErrStats.avg, groupErrStats.p95, groupErrStats.max);

			std::vector<double> validGroupPairWeights;
			std::vector<double> validGroupPairErrPerWeights;
			validGroupPairWeights.reserve(groupPairsWithValid);
			validGroupPairErrPerWeights.reserve(groupPairsWithValid);
			for (const auto& diag : groupPairs)
			{
				if (diag.valid <= 0)
					continue;
				validGroupPairWeights.push_back(diag.weight);
				validGroupPairErrPerWeights.push_back(diag.weight > 0.0 ? diag.err / diag.weight : 0.0);
			}
			const auto groupPairWeightStats = make_pair_distance_stats(validGroupPairWeights);
			const auto groupPairErrStats = make_pair_distance_stats(validGroupPairErrPerWeights);
			int lowWeightGroupPairs = 0;
			int highErrGroupPairs = 0;
			const double lowGroupPairWeightThreshold = groupPairWeightStats.avg * 0.25;
			const double highGroupPairErrThreshold = groupPairErrStats.avg * 2.0;
			for (const auto& diag : groupPairs)
			{
				if (diag.valid <= 0)
					continue;
				const double groupPairErrPerWeight = diag.weight > 0.0 ? diag.err / diag.weight : 0.0;
				if (diag.weight <= lowGroupPairWeightThreshold)
					++lowWeightGroupPairs;
				if (groupPairErrPerWeight >= highGroupPairErrThreshold && diag.weight > 0.0)
					++highErrGroupPairs;
			}
			LogInfo("PairDiagnostics effective group-pair quality: validGroupPairs={}, lowWeightGroupPairs={}, highErrGroupPairs={}, validWeight[min={}, avg={}, p95={}, max={}], errPerWeight[min={}, avg={}, p95={}, max={}]",
				groupPairsWithValid, lowWeightGroupPairs, highErrGroupPairs,
				groupPairWeightStats.min, groupPairWeightStats.avg, groupPairWeightStats.p95, groupPairWeightStats.max,
				groupPairErrStats.min, groupPairErrStats.avg, groupPairErrStats.p95, groupPairErrStats.max);

			auto worstGroupPairs = groupPairs;
			worstGroupPairs.erase(std::remove_if(worstGroupPairs.begin(), worstGroupPairs.end(),
				[](const GroupPairRuntimeDiag& diag)
			{
				return diag.valid <= 0 || diag.weight <= 0.0;
			}), worstGroupPairs.end());
			std::sort(worstGroupPairs.begin(), worstGroupPairs.end(),
				[](const GroupPairRuntimeDiag& lhs, const GroupPairRuntimeDiag& rhs)
			{
				const double lhsErrPerWeight = lhs.weight > 0.0 ? lhs.err / lhs.weight : 0.0;
				const double rhsErrPerWeight = rhs.weight > 0.0 ? rhs.err / rhs.weight : 0.0;
				if (lhsErrPerWeight != rhsErrPerWeight)
					return lhsErrPerWeight > rhsErrPerWeight;
				return lhs.weight < rhs.weight;
			});
			std::ostringstream worstGroupPairMessage;
			const int worstGroupPairCount = std::min<int>(5, static_cast<int>(worstGroupPairs.size()));
			for (int i = 0; i < worstGroupPairCount; ++i)
			{
				if (i > 0)
					worstGroupPairMessage << " ";
				worstGroupPairMessage << describe_group_pair_diag(worstGroupPairs[i]);
			}
			LogInfo("PairDiagnostics worst group-pairs by errPerWeight: {}", worstGroupPairMessage.str());

			if (enableRuntimeQualityFilter || enableRuntimeQualityDownweight)
			{
				int protectedByLongRange = 0;
				int protectedByBridge = 0;
				int protectedByRole = 0;
				auto candidateGroupPairs = groupPairs;
				candidateGroupPairs.erase(std::remove_if(candidateGroupPairs.begin(), candidateGroupPairs.end(),
					[&](const GroupPairRuntimeDiag& diag)
				{
					if (diag.valid <= 0 || diag.weight <= 0.0 || diag.g1 < 0 || diag.g2 < 0 || diag.g1 >= groupSz || diag.g2 >= groupSz || diag.g1 == diag.g2)
						return true;
					const double errPerWeight = diag.err / diag.weight;
					const double avgDistance = diag.valid > 0
						? diag.validDistanceSum / static_cast<double>(diag.valid)
						: (diag.selected > 0 ? diag.selectedDistanceSum / static_cast<double>(diag.selected) : 0.0);
					if (enableRuntimeLongRangeAware && avgDistance > runtimeLongRangeProtectThreshold)
					{
						++protectedByLongRange;
						return true;
					}
					if (enableRuntimeRoleAware)
					{
						if (avgDistance > runtimeLocalSupportThreshold)
						{
							++protectedByRole;
							return true;
						}
						if (bridgeGroupPairs.find(normalize_group_pair(diag.g1, diag.g2)) != bridgeGroupPairs.end())
						{
							++protectedByBridge;
							return true;
						}
					}
					return diag.weight > groupPairWeightStats.avg * runtimeLowWeightRatio
						|| errPerWeight < groupPairErrStats.avg * runtimeHighErrRatio;
				}), candidateGroupPairs.end());
				std::sort(candidateGroupPairs.begin(), candidateGroupPairs.end(),
					[](const GroupPairRuntimeDiag& lhs, const GroupPairRuntimeDiag& rhs)
				{
					const double lhsErrPerWeight = lhs.weight > 0.0 ? lhs.err / lhs.weight : 0.0;
					const double rhsErrPerWeight = rhs.weight > 0.0 ? rhs.err / rhs.weight : 0.0;
					if (lhsErrPerWeight != rhsErrPerWeight)
						return lhsErrPerWeight > rhsErrPerWeight;
					return lhs.weight < rhs.weight;
				});

				auto protectedDegree = validGroupDegree;
				int learnedGroupPairs = 0;
				int blockedByDegree = 0;
				int waitingForEvidence = 0;
				if (!m_runtimeQualityEvidenceInitialized)
				{
					m_runtimeFilteredGroupPairs.clear();
					m_runtimeDownweightedGroupPairs.clear();
					m_runtimeQualityEvidenceHits.clear();
					m_runtimeQualityEvidenceInitialized = true;
				}
				auto& runtimeTargetGroupPairs = enableRuntimeQualityDownweight
					? m_runtimeDownweightedGroupPairs
					: m_runtimeFilteredGroupPairs;
				std::set<std::pair<int, int>> currentEvidenceGroupPairs;
				if (enableRuntimeStableEvidence)
				{
					for (const auto& diag : candidateGroupPairs)
						currentEvidenceGroupPairs.insert(normalize_group_pair(diag.g1, diag.g2));
					for (auto it = m_runtimeQualityEvidenceHits.begin(); it != m_runtimeQualityEvidenceHits.end();)
					{
						if (currentEvidenceGroupPairs.find(it->first) == currentEvidenceGroupPairs.end())
							it = m_runtimeQualityEvidenceHits.erase(it);
						else
							++it;
					}
				}
				int recoveredGroupPairs = 0;
				if (enableRuntimeRecovery)
				{
					for (auto it = runtimeTargetGroupPairs.begin(); it != runtimeTargetGroupPairs.end();)
					{
						const auto evidenceIt = m_runtimeQualityEvidenceHits.find(*it);
						if (currentEvidenceGroupPairs.find(*it) == currentEvidenceGroupPairs.end()
							|| evidenceIt == m_runtimeQualityEvidenceHits.end()
							|| evidenceIt->second < runtimeMinEvidenceHits)
						{
							it = runtimeTargetGroupPairs.erase(it);
							++recoveredGroupPairs;
						}
						else
						{
							++it;
						}
					}
				}
				for (const auto& diag : candidateGroupPairs)
				{
					if (runtimeMaxFilteredGroupPairs > 0
						&& static_cast<int>(runtimeTargetGroupPairs.size()) >= runtimeMaxFilteredGroupPairs)
						break;
					const auto groupPair = normalize_group_pair(diag.g1, diag.g2);
					if (enableRuntimeStableEvidence)
					{
						const int evidenceHits = ++m_runtimeQualityEvidenceHits[groupPair];
						if (evidenceHits < runtimeMinEvidenceHits)
						{
							++waitingForEvidence;
							continue;
						}
					}
					if (protectedDegree[diag.g1] <= runtimeMinGroupDegree || protectedDegree[diag.g2] <= runtimeMinGroupDegree)
					{
						++blockedByDegree;
						continue;
					}
					if (runtimeTargetGroupPairs.insert(groupPair).second)
					{
						--protectedDegree[diag.g1];
						--protectedDegree[diag.g2];
						++learnedGroupPairs;
					}
				}
				if (enableRuntimeQualityFilter)
				{
					LogInfo("PairDiagnostics runtime quality filter learned: policy={}, candidates={}, blockedGroupPairs={}, blockedByDegree={}, lowWeightRatio={}, highErrRatio={}, minGroupDegree={}, maxBlockedGroupPairs={}",
						runtimeQualityFilter, candidateGroupPairs.size(), m_runtimeFilteredGroupPairs.size(), blockedByDegree,
						runtimeLowWeightRatio, runtimeHighErrRatio, runtimeMinGroupDegree, runtimeMaxFilteredGroupPairs);
				}
				if (enableRuntimeQualityDownweight)
				{
					LogInfo("PairDiagnostics runtime quality downweight learned: policy={}, candidates={}, downweightedGroupPairs={}, blockedByDegree={}, waitingForEvidence={}, recoveredGroupPairs={}, protectedByLongRange={}, protectedByBridge={}, protectedByRole={}, longRangeProtectThreshold={}, localSupportThreshold={}, lowWeightRatio={}, highErrRatio={}, minGroupDegree={}, maxDownweightedGroupPairs={}, minEvidenceHits={}, coef={}",
						runtimeQualityFilter, candidateGroupPairs.size(), m_runtimeDownweightedGroupPairs.size(), blockedByDegree,
						waitingForEvidence, recoveredGroupPairs, protectedByLongRange, protectedByBridge, protectedByRole,
						runtimeLongRangeProtectThreshold, runtimeLocalSupportThreshold, runtimeLowWeightRatio, runtimeHighErrRatio, runtimeMinGroupDegree,
						runtimeMaxFilteredGroupPairs, runtimeMinEvidenceHits, runtimeDownweightCoef);
				}
			}

			auto logDryRun = [&](const std::string& label, const std::function<bool(const IRunningPairs::PairInfo&)>& keepPair)
			{
				int keptSelected = 0;
				int droppedSelected = 0;
				int keptValid = 0;
				int droppedValid = 0;
				double keptValidWeight = 0.0;
				double droppedValidWeight = 0.0;
				std::vector<bool> keptValidGroupPair(groupSz * groupSz, false);
				std::vector<bool> droppedValidGroupPair(groupSz * groupSz, false);

				for (int i = 0; i < pairSz; ++i)
				{
					auto& index = pInfo[i];
					auto& diag = pairRuntimeDiag[i];
					const bool keep = keepPair(index);
					if (keep)
						++keptSelected;
					else
						++droppedSelected;

					if (!diag.valid)
						continue;

					int g1 = index.diagGroup1;
					int g2 = index.diagGroup2;
					if ((g1 < 0 || g2 < 0) && index.site1 >= 0 && index.site2 >= 0
						&& index.site1 < sToGroup.size() && index.site2 < sToGroup.size())
					{
						g1 = sToGroup[index.site1];
						g2 = sToGroup[index.site2];
					}
					const int groupPairIdx = (g1 >= 0 && g2 >= 0 && g1 < groupSz && g2 < groupSz) ? g1 * groupSz + g2 : -1;
					if (keep)
					{
						++keptValid;
						keptValidWeight += diag.weight;
						if (groupPairIdx >= 0)
							keptValidGroupPair[groupPairIdx] = true;
					}
					else
					{
						++droppedValid;
						droppedValidWeight += diag.weight;
						if (groupPairIdx >= 0)
							droppedValidGroupPair[groupPairIdx] = true;
					}
				}

				int keptValidGroupPairs = 0;
				int droppedOnlyValidGroupPairs = 0;
				for (int i = 0; i < keptValidGroupPair.size(); ++i)
				{
					if (keptValidGroupPair[i])
						++keptValidGroupPairs;
					if (!keptValidGroupPair[i] && droppedValidGroupPair[i])
						++droppedOnlyValidGroupPairs;
				}

				LogInfo("PairDiagnostics dry-run {}: keptSelected={}, droppedSelected={}, keptValid={}, droppedValid={}, keptValidWeight={}, droppedValidWeight={}, keptValidGroupPairs={}, droppedOnlyValidGroupPairs={}",
					label, keptSelected, droppedSelected, keptValid, droppedValid, keptValidWeight, droppedValidWeight,
					keptValidGroupPairs, droppedOnlyValidGroupPairs);
			};

			const double distanceCaps[] = { 60.0, 70.0, 80.0, 90.0 };
			for (double cap : distanceCaps)
			{
				logDryRun("distanceCap=" + std::to_string(static_cast<int>(cap)),
					[cap](const IRunningPairs::PairInfo& info)
				{
					return info.diagDistance <= cap;
				});
			}

			const int topKs[] = { 1, 2, 3, 5 };
			for (int topK : topKs)
			{
				logDryRun("topK=" + std::to_string(topK),
					[topK](const IRunningPairs::PairInfo& info)
				{
					return info.diagRankInGroupPair < 0 || info.diagRankInGroupPair < topK;
				});
			}

			auto keepByRank = [](const IRunningPairs::PairInfo& info, int topK)
			{
				return info.diagRankInGroupPair < 0 || info.diagRankInGroupPair < topK;
			};
			logDryRun("bandTopK=d70_all_d80_k5",
				[keepByRank](const IRunningPairs::PairInfo& info)
			{
				if (info.diagDistance <= 70.0)
					return true;
				if (info.diagDistance <= 80.0)
					return keepByRank(info, 5);
				return false;
			});
			logDryRun("bandTopK=d60_all_d80_k5",
				[keepByRank](const IRunningPairs::PairInfo& info)
			{
				if (info.diagDistance <= 60.0)
					return true;
				if (info.diagDistance <= 80.0)
					return keepByRank(info, 5);
				return false;
			});
			logDryRun("bandTopK=d50_all_d70_k5_d80_k3",
				[keepByRank](const IRunningPairs::PairInfo& info)
			{
				if (info.diagDistance <= 50.0)
					return true;
				if (info.diagDistance <= 70.0)
					return keepByRank(info, 5);
				if (info.diagDistance <= 80.0)
					return keepByRank(info, 3);
				return false;
			});

			auto invalidHeavy = groupPairs;
			std::sort(invalidHeavy.begin(), invalidHeavy.end(), [](const GroupPairRuntimeDiag& a, const GroupPairRuntimeDiag& b)
			{
				const int invalidA = a.selected - a.valid;
				const int invalidB = b.selected - b.valid;
				if (invalidA != invalidB)
					return invalidA > invalidB;
				return a.selected > b.selected;
			});
			std::ostringstream invalidHeavyMsg;
			for (size_t i = 0; i < invalidHeavy.size() && i < 8; ++i)
				invalidHeavyMsg << describe_group_pair_diag(invalidHeavy[i]) << " ";
			LogInfo("PairDiagnostics invalid-heavy group-pairs: {}", invalidHeavyMsg.str());

			auto weightHeavy = groupPairs;
			std::sort(weightHeavy.begin(), weightHeavy.end(), [](const GroupPairRuntimeDiag& a, const GroupPairRuntimeDiag& b)
			{
				if (a.weight != b.weight)
					return a.weight > b.weight;
				return a.valid > b.valid;
			});
			std::ostringstream weightHeavyMsg;
			for (size_t i = 0; i < weightHeavy.size() && i < 8; ++i)
				weightHeavyMsg << describe_group_pair_diag(weightHeavy[i]) << " ";
			LogInfo("PairDiagnostics weight-heavy group-pairs: {}", weightHeavyMsg.str());

			if (validPairs == 0) {
				log("WARNING: No valid pairs found! Possible reasons:");
				log("  1. All frame pairs were filtered out (check logs above for 'skipped' messages)");
				log("  2. All frame pairs found < 3 correspondence points");
				log("  3. All frame pairs were cut by groupCut");
				log("  4. All frames are in the same group or have invalid groups");
			}
		}

		//auto t1 = q.microsecond(true) / 1000.0;
		return 0;
	}

	int ElementBasedRegistration::check(std::vector<std::vector<int>>& regions)
	{
		if(opt.foreOneRegion)
		{
			regions.clear();
			std::vector<int> region;
			for(int i = 0; i < m_grouper->group_info().size(); ++i)
			{
				region.push_back(i);
			}
			regions.push_back(region);
			return 0;
		}
		IRunningPairs::PairInfo* pInfo = 0;
		int pairSz = 0;
		m_runnint_pairs->reset();
		pairSz = m_runnint_pairs->next_buf(&pInfo, -1);

		std::vector<std::vector<bool>> flag;
		auto get_region = [&]()->bool
		{
			std::vector<int> sToGroup;
			gen_site_to_group(sToGroup);
			int groupSz = m_grouper->group_info().size();
			flag.resize(groupSz);
			for (auto& f : flag)
				f.assign(groupSz, false);

			for (int i = 0; i < pairSz; ++i)
			{
				auto& buf = m_buffer.get_data(i);
				auto& index = pInfo[i];
				if (!buf.valid)
					continue;
				int g1 = sToGroup[index.site1];
				int g2 = sToGroup[index.site2];
				if (g1 < 0 || g2 < 0 || g1 >= groupSz || g2 >= groupSz)
					continue;
				flag[g1][g2] = true;
				flag[g2][g1] = true;
			}

			auto ret = m_grouper->check_connections(flag, regions);
			return ret;
		};

		auto ret = get_region();
		if (!ret)
			return -1;
		if (regions.empty())
		{
			log("logic error in check.");
			throw RetVal_RUNNING_ERROR;
		}

		return 0;
	}
