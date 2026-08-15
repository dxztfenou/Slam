#include "FinderForRangeImageG.h"
#include <RangeImage.h>
#include "FinderBaseImp.h"
#include "../RegistrationHelper.h"
#include <unordered_map>
#include <cstdint>
#include <common/CubicContainer.h>
#include <common/SmallTools.h>
#include <common/commonTool.h>

using namespace Eigen;
using namespace std;

	static void reweight(const std::vector<FinderForRangeImageG::PointWithId>& ps, const std::vector<double>& cover, std::vector<double>& w)
	{
		if (ps.size() == 0)
			return;
		Eigen::Vector3d center(0, 0, 0), normal(0, 0, 0);
		double n = 1.0e-7;
		for (auto& t : ps)
		{
			if (cover[&t - ps.data()] == 0.0)
				continue;
			n += 1.0;
			center += t.p.cast<double>();
			normal += t.n.cast<double>();
		}
		center /= n;
		normal.normalize();

		size_t n1 = 0, n2 = 0;
		w.assign(ps.size(), 1);
		for (size_t i = 0; i < ps.size(); ++i)
		{
			if (cover[i] == 0.0)
				continue;
			Eigen::Vector3d p = ps[i].p.cast<double>();
			Eigen::Vector3d n = ps[i].n.cast<double>();
			p -= center;
			p.normalize();
			auto v = p.dot(n);
			if (v < 0)
				w[i] = 2.0;
			if (v > -0.17 && v < 0.5)
				continue;//角度不好的不统计了
			if (v > 0)
				n1 += cover[i];
			else
				n2 += cover[i];
		}
		if (n1 == 0)
		{
			for (auto& t : w)
				if (t > 1.0)
					t = 1.0;
			return;
		}

		double coef = (double)n2 / n1;
		if (coef > 1.5)
		{
			for (auto& t : w)
				if (t > 1.0)
					t = 1.001;
			
		}
		else
		{
			double k = 2.0 / coef;
			if (isnan(k))
				k = 1.0;
			for (auto& t : w)
				if (t > 1.0)
					t = std::min(k, 6.0);
			
		}
		return;
	}
	void FinderForRangeImageG::Flag::resize(int k)
	{
		n = k;
		if (n == 0)
			flag.clear();
		else
			flag.assign((k - 1) / 64 + 1, 0);
		return;
	}

	static bool compute_points_fine(
		const RangeImage* dstImg,
		double destMeanThre,
		const Eigen::MatrixXi& destMap,
		RigidMatrix destRT,
		const BoundingBox& destLocalBox,
		double maxDis, double normThre,
		const std::vector<FinderForRangeImageG::PointWithId>& sps,
		std::vector<FinderForRangeImageG::PointWithId>& dps,
		const std::vector<int>& loopIndex)
	{
		dps.clear();
		if (!dstImg)
			return false;
		RigidMatrix srcRT;
		auto destCam = dstImg->get_modified_camera_in_param();
		auto destWidth = dstImg->get_width();
		auto destHeight = dstImg->get_height();
		auto meanThre = destMeanThre;
		RigidMatrix src2destRigid = destRT.inverse() * srcRT;
		Eigen::Matrix3f _mat = src2destRigid.get_rotation().cast<float>();
		Eigen::Vector3f _t = src2destRigid.get_translation().cast<float>();
		Vector3f srcPoint, srcNormal, finalDNorm, finalDpt, buf;
		int idx = -1;
		Vector2f imagesCoord;

		for (auto& iii : loopIndex)
		{
		//for (int iii = 0; iii < sps.size(); ++iii)
		//{ 
			auto& pp = sps[iii];
			Vector3f point(pp.p);
			auto& spt = srcPoint;
			spt = _mat * point + _t;
			if (!destLocalBox.is_in_box(spt)) continue;
			buf = spt;

			bool found = false;
			bool fine = false;
			int ijLast[2];
			// srcImage中顶点法向转到destImage的法向
			Eigen::Vector3f s2dNorm = _mat * pp.n;
			for (int k = 0;; ++k)
			{

				// 对Destination找对应点,目标点不存在
				destCam.point_to_image(buf, imagesCoord);
				int xIdx = static_cast<int>(imagesCoord.x());
				int yIdx = static_cast<int>(imagesCoord.y());
				if (k >= 1 && xIdx == ijLast[0] && yIdx == ijLast[1])
				{
					//fine = true;
					break;
				}
				ijLast[0] = xIdx;
				ijLast[1] = yIdx;
				if (xIdx < 0 || xIdx >= destWidth) break;
				if (yIdx < 0 || yIdx >= destHeight) break;
				if (destMap(yIdx, xIdx) < 0)
					break;

				//2 寻找对应点(destImage点), 用直接投影，判断他们距离是接近阈值。
				idx = destMap(yIdx, xIdx);
				Vector3f dpt(dstImg->get_vCoords()[destMap(yIdx, xIdx)].data());
				float  distance = dpt[2] - spt[2];                    ///<转换深度值与destImage深度值
				if (std::fabs(distance) > maxDis)
				{
					break;
				}

				// 两个模型法向夹角，N1 * N2>0.7
				Vector3f dnorm(dstImg->get_vNrvs()[destMap(yIdx, xIdx)].data());
				auto v = s2dNorm.dot(dnorm);
				if (v < normThre)
				{
					break;
				}
				Vector3f dp = dpt - spt;
				found = true;
				finalDpt = dpt;
				finalDNorm = dnorm;
				if (std::abs(dp.dot(dnorm)) >0.86 * dp.norm() && std::abs(dp.dot(s2dNorm)) > 0.86* dp.norm())
				{
					fine = true;
					break;
				}
				if ((finalDpt - spt).squaredNorm() <= meanThre)
				{
					fine = true;
					break;
				}
				if (k == 5)
				{
					break;
				}
				// 下一轮的起点
				buf = spt + dp.dot(dnorm) / v * s2dNorm;
				//验证
				auto v1 = (buf - spt).cross(s2dNorm).norm();
				auto v2 = (buf - dpt).dot(dnorm);
				int ks = 0;
			}
			if (!found || !fine)
			{
				continue;
			}

			//保存对应点
			Eigen::Vector3f temp;

			buf = spt + (finalDpt - spt).dot(finalDNorm) / s2dNorm.dot(finalDNorm) * s2dNorm;
			finalDpt = buf;

			FinderForRangeImageG::PointWithId dp;
			temp = destRT.transform_normal(finalDNorm);
			dp.n = temp;

			temp = destRT * finalDpt;
			dp.p = temp;
			dp.id = iii;//pp.id含义被改了
			dp.aiW = dstImg->get_point_weight(idx);
			dps.push_back(dp);
		}

		return true;
	}


	FinderForRangeImageG::FinderForRangeImageG(RegistrationObject* parent, bool useRefPoint, bool useRefPointNoId, bool useCloud)
		:FinderForRangeImage(parent, useRefPoint, useRefPointNoId, useCloud), maxGlobalNum(20000)
	{

	}

	void FinderForRangeImageG::use_global_point(bool b)
	{
		m_useGlobal = b;
	}
	bool FinderForRangeImageG::is_use_global_point()
	{
		return m_useGlobal;
	}

	void FinderForRangeImageG::use_radius_filter(bool b)
	{
		m_radiusFilter = b;
	}

	void FinderForRangeImageG::set_init_radius(double r)
	{
		if (r != m_initRadius)
			m_needUpdate = true;
		m_initRadius = r;
	}
	
	void FinderForRangeImageG::set_used_frames(const std::vector<int>& key)
	{
		_key = key;
		m_needUpdate = true;
	}
	void FinderForRangeImageG::set_seed_frames(const std::vector<int>& seeds)
	{
		_seeds = seeds;
		m_needUpdate = true;
	}

	void FinderForRangeImageG::update_min_corr_num(int n)
	{
		opt.minCorrPointNum = n;
	}

	int FinderForRangeImageG::update_delta_rt(int frameid, const RigidMatrix& deltaRt)
	{
		if (m_useGlobal)
			m_needUpdate = true;
		return FinderForRangeImage::update_delta_rt(frameid, deltaRt);
	}

	int FinderForRangeImageG::set_rt(int frameid, const RigidMatrix& rt)
	{
		if (m_useGlobal)
			m_needUpdate = true;
		return FinderForRangeImage::set_rt(frameid, rt);
	}

	void FinderForRangeImageG::use_balance_weight(bool v)
	{
		m_useBalanceWeight = v;
	}

	bool FinderForRangeImageG::has_connection(int siteid1, int siteid2)
	{
		if (!m_useGlobal)
			return FinderForRangeImage::has_connection(siteid1, siteid2);
		if (!m_imgs.at(siteid1) || !m_imgs.at(siteid2))
			return false;

		int count = 0;
		auto radius = opt.maxRadius;
		if (m_specialRF)
		{
			if (!m_specialRF->at(siteid1)[siteid2])
				radius = std::min(radius, opt.specialRadius);// 相邻的使用小半径
		}
		auto& s1 = _frameSet[siteid1];
		auto& s2 = _frameSet[siteid2];
		if (s1.empty() || s2.empty())
			return false;

		auto& f1 = _fastCompareFlag[siteid1];
		auto& f2 = _fastCompareFlag[siteid2];
		auto& m1 = _globalToLocal[siteid1];
		auto& m2 = _globalToLocal[siteid2];
		auto flag = m_radiusFilter;
		for (int i = 0; i < f1.flag.size(); ++i)
		{
			auto c = f1.flag[i] & f2.flag[i];
			if (c == 0)
				continue;
			for (int j = 0; j < 8; ++j)
			{
				auto& charFlag = *(reinterpret_cast<char*>(&c) + j);
				if (charFlag == 0)
					continue;
				for (int k = 0; k < 8; ++k)
				{
					if (!(charFlag & 1 << k))
						continue;
					auto idx = i * 64 + j * 8 + k;
					auto& d1 = _frameSet[siteid1][m1[idx]];
					auto& d2 = _frameSet[siteid2][m2[idx]];
					auto& sp = d1.p;
					auto& dp = d2.p;
					auto& dn = d2.n;
					if (flag)
					{
						if (std::fabs((sp - dp).dot(dn)) > radius)
							continue;
					}
					++count;
					if (count >= opt.minCorrPointNum)
						return true;
				}//each bit
			}//each int8
		}//each int64

		return false;
	}

	int FinderForRangeImageG::get_corr_points_d(int siteid1, int siteid2, CorrPointType t, IFinder::Output& datas, FinderBuffer& pbuffer)
	{
		if (!m_useGlobal)
			return FinderForRangeImage::get_corr_points_d(siteid1, siteid2, t, datas, pbuffer);

		datas.clear();
		auto& ws = datas.weights;
		ws.clear();

		if (m_rejected->at(siteid1)[siteid2])
			return 0;
		if (!m_imgs.at(siteid1) || !m_imgs.at(siteid2))
			return 0;
		if (t.classType == CorrPointClass_e::CLASS_CLOUD && useCloud && !_frameSet.empty())
		{
			auto radius = opt.maxRadius;
			if (m_specialRF)
			{
				if (!m_specialRF->at(siteid1)[siteid2])
					radius = std::min(radius, opt.specialRadius);// 相邻的使用小半径
			}
			auto& sps = datas[0];
			auto& dps = datas[1];
			auto& dns = datas[2];
			auto& s1 = _frameSet[siteid1];
			auto& s2 = _frameSet[siteid2];
			if (s1.empty() || s2.empty())
				return 0;

			auto useBalance = m_useBalanceWeight;
			auto& f1 = _fastCompareFlag[siteid1];
			auto& f2 = _fastCompareFlag[siteid2];
			auto& m1 = _globalToLocal[siteid1];
			auto& m2 = _globalToLocal[siteid2];
			auto v = f1;
			for (int i = 0; i < v.flag.size(); ++i)
				v.flag[i] &= f2.flag[i];
			auto flag = m_radiusFilter;
			pbuffer.alloc<std::vector<int>>(10);
			auto _index = pbuffer.get_buf<std::vector<int>>(10);
			_index->clear();
			for (int i = 0; i < v.flag.size(); ++i)
			{
				if (v.flag[i] == 0)
					continue;
				for (int j = 0; j < 8; ++j)
				{
					auto& charFlag = *(reinterpret_cast<char*>(&v.flag[i]) + j);
					if (charFlag == 0)
						continue;
					for (int k = 0; k < 8; ++k)
					{
						if (!(charFlag & 1 << k))
							continue;
						auto idx = i * 64 + j * 8 + k;
						_index->push_back(idx);
						
					}//each bit
				}//each int8
			}//each int64
			for (auto& idx : *_index)
			{
				auto& d1 = _frameSet[siteid1][m1[idx]];
				auto& d2 = _frameSet[siteid2][m2[idx]];
				auto& sp = d1.p;
				auto& dp = d2.p;
				auto& dn = d2.n;
				if (flag)
				{
					if (std::fabs((sp - dp).dot(dn)) > radius)
						continue;
				}
				sps.push_back(Eigen::Vector4d(sp[0], sp[1], sp[2], 1.0));
				dps.push_back(Eigen::Vector4d(dp[0], dp[1], dp[2], 1.0));
				dns.push_back(Eigen::Vector4d(dn[0], dn[1], dn[2], 1.0));
				if (useBalance)
					ws.push_back(_balanceWeight[idx]);
			}
			if(ws.size() == 0)
				reject_worst_inline(opt.percentage, sps, dps, dns, nullptr, false, nullptr);
			else
			{
				std::vector<float>& d(ws);   //这里应该引用吗
				reject_worst_inline(opt.percentage, sps, dps, dns, nullptr, false, &d);
			}
			return 0;
		}
		else
		{
			return FinderForRangeImage::get_corr_points_d(siteid1, siteid2, t, datas, pbuffer);
		}
		return 0;
	}
	static inline bool flush(const std::vector<int>& order, int idx, float lowBound, float upBound, std::vector<uint8_t>& loopFlag,
		const float* pmin, float dim, const std::vector<Eigen::Matrix<uint64_t, 3, 1>>& _idxs,
		const std::vector<FinderForRangeImageG::PointWithId>& ps)
	{
		uint64_t x1 = (lowBound - pmin[idx]) / dim;
		uint64_t x2 = (upBound - pmin[idx]) / dim + 1;
		auto s = std::lower_bound(order.begin(), order.end(), x1,
			[&](const int v1, const uint64_t val)
		{
			return _idxs[v1][idx] < val;
		}) - order.begin();
		auto e = std::upper_bound(order.begin(), order.end(), x2,
			[&](const uint64_t val, const int iter)
		{
			return val < _idxs[iter][idx];
		}) - order.begin();
		s = std::max(0, (int)s);
		e = std::min((int)e, (int)ps.size());
		if (s >= e)
			return false;
		for (int i = s; i < e; ++i)
			loopFlag[order[i]]++;
		return true;
	};

	class FinderForRangeImageGCubinBuf: public IDeleteAble
	{
	public:
		CubinContainer_FixedElement_NoIndex<std::pair<int, int>, float, false> cubin;//每个格子记录帧号+1以及帧内点id
	};
	int FinderForRangeImageG::init_corr_points()
	{
		if (!m_useGlobal)
			return 0;
		if (!m_needUpdate)
			return 0;
		m_needUpdate = false;
		//CQueryPerformance q;
		if (!_cubinBuf)
			_cubinBuf.reset(new FinderForRangeImageGCubinBuf());
		FinderForRangeImageGCubinBuf* _pBuffer = static_cast<FinderForRangeImageGCubinBuf*>(_cubinBuf.get());
		auto& cubin = _pBuffer->cubin;
		Eigen::Vector3f pmin(FLT_MAX, FLT_MAX, FLT_MAX), pmax = pmin * -1.0;
		std::vector<int> runningList = _key;
		if (runningList.empty())
			for (int i = 0; i < m_imgs.size(); ++i)
				runningList.push_back(i);
		auto seedList = runningList;
		if (_seeds.size() > 0)
			seedList = _seeds;
		for(auto i: runningList)
		{
			auto pImg = m_imgs.at(i);
			if (!pImg)
				continue;
			auto c = this->center(i);
			double r = m_radius->at(i);
			r *= 1.4;
			for (int j = 0; j < 3; ++j)
			{
				pmin[j] = std::min((double)pmin[j], c[j] - r);
					pmax[j] = std::max((double)pmax[j], c[j] + r);
			}
		}
		auto dim = m_meanDis * opt.simpleRate * 1.5;
		if (CubinContainerError_e::SUCCESS != 
			cubin.initialize(pmin.data(), pmax.data(), dim, uint64_t(2) * 1024 * 1024 * 1024))
			return -1;
		cubin.set_zero();

		//auto t1 = q.microsecond() / 1000.0; q.reset();
		for (auto i : seedList)
		{
			auto pImg = m_imgs.at(i);
			if (!pImg)
				continue;
			auto rt = m_prigids.at(i) * pImg->get_rigidMatrix();
			for (auto& t : m_gBuf->at(i))
			{
				auto& v = pImg->get_vCoords()[t[2]];
				auto p = rt * Eigen::Vector3f(v.data());
				auto index = cubin.calculate_index(p.data());
				if (!cubin.is_valid_idx(index))
					continue;
				auto pData = cubin.get_data(index);
				if (!pData)
					continue;
				if (pData->first > 0)
					continue;
				pData->first = i + 1;//帧号+1
				pData->second = t[2];//点idx
			}
		}
		auto sz = cubin.data_size();
		auto p = cubin.data_pointer();
		auto& ps = _globalSet;
		_idxs.clear();
		ps.clear();
		for (uint64_t i = 0; i < sz; ++i)
		{
			auto& ii = p[i];
			if (ii.first == 0)
				continue;
			PointWithId tmp;
			tmp.id = ii.first - 1;
			auto pImg = m_imgs.at(tmp.id);
			auto rt = m_prigids.at(tmp.id) * pImg->get_rigidMatrix();
			auto& v = pImg->get_vCoords()[ii.second];
			tmp.p = rt * Eigen::Vector3f(v.data());
			tmp.n = rt.transform_normal(Eigen::Vector3f(pImg->get_vNrvs()[ii.second].data()));
			ps.push_back(tmp);
			ps.back().id = ps.size() - 1;
			auto index = cubin.calculate_index(i);
			_idxs.push_back(Eigen::Matrix<uint64_t, 3, 1>(index.id1, index.id2, index.id3));
		}
		bool logThisFile = 0;
		if (logThisFile)
			
		if (ps.size() > maxGlobalNum)
		{
			const int psz = static_cast<int>(ps.size());
			std::vector<int> dst;
			dst.reserve(maxGlobalNum);
			// ponytail: deterministic stride may bias spatial sampling; replace
			// with seeded reservoir sampling only if this degrades registration.
			for (int i = 0; i < maxGlobalNum; ++i)
			{
				const int id = static_cast<int>(
					(static_cast<int64_t>(i) * psz +
					 static_cast<int64_t>(maxGlobalNum) / 2) /
					maxGlobalNum);
				dst.push_back(id);
			}
			{
				auto tmp = ps;
				ps.clear();
				for (auto& t : dst)
					ps.push_back(tmp[t]);
			}

			auto tmp = _idxs;
			_idxs.clear();
			for (auto& t : dst)
				_idxs.push_back(tmp[t]);
		}
		std::vector<int> psOrderX(ps.size());
		for (int i = 0; i < ps.size(); ++i)
			psOrderX[i] = i;
		auto psOrderY = psOrderX;
		auto psOrderZ = psOrderX;
		std::sort(psOrderX.begin(), psOrderX.end(), [&](int i1, int i2)
		{
			auto& v1 = _idxs[i1];
			auto& v2 = _idxs[i2];
			return v1[0] < v2[0];
		});
		std::sort(psOrderY.begin(), psOrderY.end(), [&](int i1, int i2)
		{
			auto& v1 = _idxs[i1];
			auto& v2 = _idxs[i2];
			return v1[1] < v2[1];
		});
		std::sort(psOrderZ.begin(), psOrderZ.end(), [&](int i1, int i2)
		{
			auto& v1 = _idxs[i1];
			auto& v2 = _idxs[i2];
			return v1[2] < v2[2];
		});
		//auto t2 = q.microsecond() / 1000.0; q.reset();

		_frameSet.resize(m_imgs.size());
		for (auto& t : _frameSet)
			t.clear();
		auto tbb_func = [this, &ps, &psOrderX, &psOrderY, &psOrderZ, &pmin, &dim, &runningList](uint64_t s, uint64_t e)
		{
			//loop
			std::vector<uint8_t> loopFlag;
			std::vector<int> loopIndex;
			for (size_t ii = s; ii < e; ++ii)
			{
				auto i = runningList[ii];
				if (!m_imgs.at(i))
				{
					_frameSet[i].clear();
					continue;
				}
				loopFlag.assign(ps.size(), 0);
				loopIndex.clear();
				auto c = this->center(i);
				auto r = this->m_radius->at(i);
				auto box = m_localBoxs->at(i);
				box.transform_self(m_prigids.at(i) * m_imgs.at(i)->get_rigidMatrix());
				auto b1 = flush(psOrderX, 0, std::max((float)(c[0] - r), box.xMin()), std::min((float)(c[0] + r), box.xMax()), loopFlag,
					pmin.data(), dim, _idxs, ps);
				auto b2 = flush(psOrderY, 1, std::max((float)(c[1] - r), box.yMin()), std::min((float)(c[1] + r), box.yMax()), loopFlag,
					pmin.data(), dim, _idxs, ps);
				auto b3 = flush(psOrderZ, 2, std::max((float)(c[2] - r), box.zMin()), std::min((float)(c[2] + r), box.zMax()), loopFlag,
					pmin.data(), dim, _idxs, ps);
				if (!b1 || !b2 || !b3)
					continue;
				for (int i2 = 0; i2 < loopFlag.size(); ++i2)
					if (loopFlag[i2] == 3)
						loopIndex.push_back(i2);

				compute_points_fine(m_imgs.at(i), m_meanThre, *m_maps->at(i),
					m_prigids.at(i) * m_imgs.at(i)->get_rigidMatrix(), m_localBoxs->at(i),
					m_initRadius, opt.dotThre, ps, _frameSet[i], loopIndex);
			}//for id
		};//func
		if (this->_useTBB)
			RegistrationHelper::tbb_run(0, runningList.size(), tbb_func, this->_threadN);
		else
			tbb_func(0, runningList.size());
		//auto t3 = q.microsecond() / 1000.0; q.reset();

		_fastCompareFlag.resize(m_imgs.size());
		_globalToLocal.resize(m_imgs.size());
		_globalCovers.assign(_globalSet.size(), 0);
		_balanceWeight.assign(_globalSet.size(), 1.0);
		for (int i = 0; i < _globalToLocal.size(); ++i)
		{
			auto& v = _globalToLocal[i];
			v.assign(_globalSet.size(), 0);
			for (auto& t : _frameSet[i])
			{
				v[t.id] = &t - &_frameSet[i].front();
				_globalCovers[t.id] += 1.0;
				_balanceWeight[t.id] = std::min(_balanceWeight[t.id], double(t.aiW));
			}
		}
		auto to_color = [](double n)->Eigen::Vector3f
		{
			auto ret = Eigen::Vector3f::Ones();
			auto coef = n * 10;
			if (coef > 1.0)
				coef = 1.0;
			return ret * coef;
		};
		for (auto& t : _globalSet)
		{
			t.p.setZero();
			t.n.setZero();
		}
		for (int i = 0; i < _globalToLocal.size(); ++i)
		{
			for (auto& t : _frameSet[i])
			{
				_globalSet[t.id].p += t.p;
				_globalSet[t.id].n += t.n;
			}
		}
		for (int i = 0; i < _globalSet.size(); ++i)
		{
			if (_globalCovers[i] == 0)
				continue;
			_globalSet[i].p /= _globalCovers[i];
			_globalSet[i].n.normalize();
		}
		std::vector<double> globalPErr(_globalSet.size(), 0);
		for (int i = 0; i < _globalToLocal.size(); ++i)
		{
			for (auto& t : _frameSet[i])
			{
				globalPErr[t.id] += (t.p - _globalSet[t.id].p).squaredNorm();
				if (isnan(globalPErr[t.id]))
					int j = 0;
			}
		}
		auto gerr = 0.0;
		for (int i = 0; i < globalPErr.size(); ++i)
		{
			if (_globalCovers[i] == 0)
				continue;
			auto& err = globalPErr[i];
			err = sqrt(err);
			err /= _globalCovers[i];
			gerr += err;
		}
		gerr /= globalPErr.size();

		std::vector<double> rw;
		Cloud c1;
		c1.enable_vColor();
		reweight(_globalSet, _globalCovers, rw);
		for (int i = 0; i < _globalCovers.size(); ++i)
		{
			if (_globalCovers[i] == 0)
				continue;

			//c1.add_vCoord(_globalSet[i].p);
			//if (rw[i] > 1.0) c1.set_vColor(c1.get_vn() - 1, Eigen::Vector3f::Ones());
			//if (rw[i] == 1.0) c1.set_vColor(c1.get_vn() - 1, Eigen::Vector3f::Ones() * 0.5);

			_balanceWeight[i] = 1.0 / _globalCovers[i];
			_balanceWeight[i] /= sqrt(_globalCovers[i]);
			_balanceWeight[i] *= rw[i];
			auto cc = gerr / globalPErr[i];
			//if (cc < 1) _balanceWeight[i] *= pow(cc, 2.0);

			//c1.set_vColor(i, to_color(globalPErr[i]));
		}
		//if(c1.get_vn() > 0) write_asc("D:/1.asc", c1);
		for (int i = 0; i < _fastCompareFlag.size(); ++i)
		{
			auto& f = _fastCompareFlag[i];
			f.resize(_globalSet.size());
			for (auto& t : _frameSet[i])
			{
				f.flag[t.id / 64] |= 1ull << (t.id % 64);
			}
		}
		//auto t4 = q.microsecond() / 1000.0; q.reset();

		return 0;
	}


