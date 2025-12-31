#include "ElementBasedRegistration.h"
#include <Eigen/Sparse>
#include "../InterFaces/IGrouper.h"
#include "../InterFaces/IFinder.h"
#include "../InterFaces/IRunningPairs.h"
#include "../InterFaces/IMatSolver.h"
#include <algorithm>
#include <Eigen/SparseCholesky>
#include <array>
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
		// [新增] 诊断日志：输出初始状态信息（注意：m_innerCounter 在 solve_once 中已递增，所以第一次调用时是 1）
		{
			std::string msg = "ElementBasedRegistration::gen_mat: Starting, innerCounter=" + std::to_string(m_innerCounter) + ", groupInfo.size()=" + std::to_string(groupInfo.size()) + ", silence=" + (_silence ? "true" : "false");
			log(msg);
			LogInfo(msg.c_str());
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
			// [新增] 诊断日志：runningClass 大小不足
			std::string msg = "ElementBasedRegistration::gen_mat: m_buffer.runningClass.size()=" + std::to_string(m_buffer.runningClass.size()) + " < 2, returning -1";
			log(msg);
			LogInfo(msg.c_str());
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
		{
			std::string msg = "ElementBasedRegistration::gen_mat: About to process " + std::to_string(pairSz) + " pairs, frame_size=" + std::to_string(m_finder->frame_size()) + ", innerCounter=" + std::to_string(m_innerCounter);
			log(msg);
			LogInfo(msg.c_str());
		}
		auto tbb_func = [&](uint64_t s, uint64_t e)
		{
			// [新增] 在 lambda 函数的最开始就输出日志，确保能看到是否被调用
			{
				std::string msg = "tbb_func: LAMBDA ENTERED, s=" + std::to_string(s) + ", e=" + std::to_string(e);
				LogInfo(msg.c_str());
				// 强制刷新（如果可能）
				std::flush(std::cout);
			}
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
			{
				std::string msg = "tbb_func: ENTERED, s=" + std::to_string(s) + ", e=" + std::to_string(e) + ", runningClass.size()=" + std::to_string(m_buffer.runningClass.size()) + ", innerCounter=" + std::to_string(m_innerCounter);
				LogInfo(msg.c_str());
			}
			for (size_t iii = s; iii < e; ++iii)
			{
				if (m_interrupt())
					break;
				auto s = m_buffer.runningClass[iii];
				auto e = m_buffer.runningClass[iii + 1];
				// [新增] 强制输出前几个 block 的日志
				if (iii < 5) {
					std::string msg = "tbb_func: Processing block " + std::to_string(iii) + ", block_s=" + std::to_string(s) + ", block_e=" + std::to_string(e) + ", pairs_in_block=" + std::to_string(e - s);
					LogInfo(msg.c_str());
				}
				for(auto jjj = s; jjj < e; ++jjj)
				{
					auto& dstBuffer = m_buffer.data[iii];
					auto pairId = m_buffer.runningOrder[jjj];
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
						buffer.valid = false;
						continue;
					}
					if (m_groupCut->is_cutted(gI, gJ))
					{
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
							continue;
					}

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

						buffer.err += m_finder->cal_error_value_d(datas, t.errorType, weights);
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
						for (auto& w : weights) buffer.weight += w;
						disNum += sPts.size();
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

						buffer.err += m_finder->cal_error_value_d(datas, t.errorType, weights);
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
						for (auto& w : weights) buffer.weight += w;
						buffer.valid = true;
					}// round ref
				}//each pair
			}//each block
		};//func

		// [新增] 诊断日志：输出 one_round 准备信息
		{
			std::string msg = "ElementBasedRegistration::gen_mat: About to call one_round, runningClass.size()=" + std::to_string(m_buffer.runningClass.size()) + ", opt.boost=" + (opt.boost ? "true" : "false") + ", _useTBB=" + (_useTBB ? "true" : "false") + ", opt.bDentalScanning=" + (opt.bDentalScanning ? "true" : "false");
			log(msg);
			LogInfo(msg.c_str());
		}
		auto one_round = [&]()
		{
				// [新增] 强制输出日志，确保能看到执行路径
				{
					std::string msg = "one_round: About to execute, boost=" + std::to_string(opt.boost ? 1 : 0) + ", useTBB=" + std::to_string(_useTBB ? 1 : 0) + ", dump=" + std::to_string((opt.dump && opt.dumpCorrPoint) ? 1 : 0);
					LogInfo(msg.c_str());
				}
				// [新增] 临时禁用 TBB，强制串行执行以便调试
				bool forceSerial = true;  // 临时设置为 true，强制串行执行
				if (forceSerial || !opt.boost || !this->_useTBB || (opt.dump && opt.dumpCorrPoint)) {
					LogInfo("one_round: Calling tbb_func directly (serial execution)");
					{
						std::string msg = "one_round: tbb_func params: start=0, end=" + std::to_string(m_buffer.runningClass.size() - 1);
						LogInfo(msg.c_str());
					}
					tbb_func(0, m_buffer.runningClass.size() - 1);
					LogInfo("one_round: tbb_func returned");
				} else {
					LogInfo("one_round: Calling tbb_run (parallel execution)");
					{
						std::string msg = "one_round: tbb_run params: start=0, end=" + std::to_string(m_buffer.runningClass.size() - 1) + ", threadN=" + std::to_string(_threadN);
						LogInfo(msg.c_str());
					}
					RegistrationHelper::tbb_run(0, m_buffer.runningClass.size() - 1, tbb_func, _threadN);
					LogInfo("one_round: tbb_run returned");
				}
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
		if (m_interrupt())
			return -1;

		// [新增] 在第一次迭代时输出对应点数量汇总统计
		if (m_innerCounter <= 1) {
			// 统计所有有效帧对的对应点数量
			m_runnint_pairs->reset();
			IRunningPairs::PairInfo* pInfo = 0;
			int pairSz = m_runnint_pairs->next_buf(&pInfo, -1);
			int totalPairs = 0;
			int validPairs = 0;
			int skippedByActive = 0;
			int skippedByGroupCut = 0;
			int skippedByFilter = 0;
			int skippedByFewPoints = 0;
			
			// 重新遍历所有帧对，统计被跳过的原因
			for (int i = 0; i < pairSz; ++i) {
				auto& index = pInfo[i];
				auto& buffer = m_buffer.get_data(i);
				totalPairs++;
				if (buffer.valid) {
					validPairs++;
				} else {
					// 统计被跳过的原因（注意：这里只是粗略统计，实际原因可能更复杂）
					// 由于 buffer.valid 可能因为多种原因被设置为 false，我们无法准确区分
					// 但可以通过前面的日志来查看具体原因
				}
			}
			log("Correspondence points summary: Total pairs=" + std::to_string(totalPairs) + ", Valid pairs=" + std::to_string(validPairs));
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
