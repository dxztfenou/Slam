#include "FinderBaseImp.h"
//#include "../RegistrationHelper.h"
#include <algorithm>
#include <vector>

#include <vector>
#include <DebugHelper.h>

using namespace Eigen;

	// reject_worst 函数实现（从头文件移入）
	void reject_worst_inline(
		const double percentage,
		AlignedVecForAvx<Eigen::Vector4d>& sPoints,
		AlignedVecForAvx<Eigen::Vector4d>& dPoints,
		AlignedVecForAvx<Eigen::Vector4d>& dNorms,
		std::vector<std::pair<int, int>>* matchIdx,
		bool parallel,
		std::vector<float>* weights)
	{
		assert(sPoints.size() == dPoints.size());
		assert(dNorms.size() == dPoints.size() || dNorms.empty());
		if (sPoints.empty())
		{
			return;
		}
		if (percentage >= 100.0)
			return;

		int count = (int)sPoints.size();
		int countN = (int)(count * percentage / 100.0);
		if (count <= 3 || count <= countN || countN < 3) {
			return;
		}

		std::vector<double> dists1(sPoints.size());
		std::vector<double> dists2(sPoints.size());
		if (!parallel)
		{
			for (int i = 0; i < (int)dists1.size(); ++i) {
				dists1[i] = dists2[i] = (sPoints[i] - dPoints[i]).squaredNorm();
			}
		}
		else
		{
			// 使用 TBB 并行计算距离
			auto calc_Body = [&](uint64_t s, uint64_t e)->void
				{
					for (size_t i = s; i != e; ++i)
					{
						dists1[i] = dists2[i] = (sPoints[i] - dPoints[i]).squaredNorm();
					}
				};
			//RegistrationHelper::tbb_run(0, dists1.size(), calc_Body);
		}

		int     thN = countN - 1;
		std::nth_element(dists1.begin(), dists1.begin() + (thN), dists1.end());
		double  thVal = dists1[thN];

		int     bIdx = 0;
		int     eIdx = count - 1;
		bool hasWeight = weights && weights->size() == sPoints.size();
		for (; bIdx <= eIdx;) {
			for (; bIdx <= eIdx && dists2[bIdx] <= thVal; ++bIdx);
			for (; bIdx <= eIdx && dists2[eIdx] > thVal; --eIdx);

			if (bIdx < eIdx)
			{
				std::swap(dists2[bIdx], dists2[eIdx]);
				std::swap(sPoints[bIdx], sPoints[eIdx]);
				std::swap(dPoints[bIdx], dPoints[eIdx]);
				if (hasWeight) std::swap(weights->at(bIdx), weights->at(eIdx));
				if (!dNorms.empty()) std::swap(dNorms[bIdx], dNorms[eIdx]);
				if (matchIdx) std::swap(matchIdx->at(bIdx), matchIdx->at(eIdx));

				++bIdx;
				--eIdx;
			}
		}

		sPoints.resize(eIdx + 1);
		dPoints.resize(eIdx + 1);
		if (hasWeight) weights->resize(eIdx + 1);
		if (!dNorms.empty()) { dNorms.resize(eIdx + 1); }
	}

template<class t2>
static double cal_err(const IFinder::Output& datas,
	CorrPointErrorType_e t, const std::vector<t2>& weights)
{
	if (t == CorrPointErrorType_e::TYPE_DIS)
	{
		auto& sPts = datas[0];
		auto& dPts = datas[1];

		double ret = 0;
		for (int i = 0; i < sPts.size(); ++i)
		{
			auto& p1 = sPts[i];
			auto& p2 = dPts[i];
			auto& w = weights[i];
			ret += (p1 - p2).squaredNorm() * w;
		}
		return ret;
	}
	else if (t == CorrPointErrorType_e::TYPE_NORMAL_DIS)
	{
		auto& sPts = datas[0];
		auto& dPts = datas[1];
		auto& dNorms = datas[2];

		double ret = 0;
		for (int i = 0; i < sPts.size(); ++i)
		{
			auto& p1 = sPts[i];
			auto& p2 = dPts[i];
			auto& n = dNorms[i];
			auto& w = weights[i];
			ret += (n.transpose() * (p1 - p2)).squaredNorm() * w;
		}
		return ret;
	}
	else if (t == CorrPointErrorType_e::TYPE_MIX_DIS)
	{
		auto& sPts = datas[0];
		auto& dPts = datas[1];
		auto& dNorms = datas[2];

		double ret = 0;
		for (int i = 0; i < sPts.size(); ++i)
		{
			auto& p1 = sPts[i];
			auto& p2 = dPts[i];
			auto& n = dNorms[i];
			auto& w = weights[i];
			ret += (n.transpose() * (p1 - p2)).squaredNorm() * w;
		}
		return ret;
	}

	return 1e7;// no default impliment
}

double FinderBaseImp::cal_error_value_d(const IFinder::Output& datas, CorrPointErrorType_e t, const std::vector<double>& weights)
{
	return cal_err(datas, t, weights);
}

	bool FinderBaseImp::compute_surface(
		const RigidMatrix& srcRT,
		const BoundingBox& srcLocalBox,
		CameraInParam destCam,
		int destWidth,
		int destHeight,
		const RigidMatrix& destRT,
		const BoundingBox& destLocalBox,
		double    maxDis,
		BoundingBox& intersectBox)
	{
		using Eigen::Vector3f;
		CameraInParam param = destCam;
		//计算x方向的偏移量
		double xoffset1 = -param.get_cx() / param.get_fx() * maxDis;
		double xoffset2 = (destWidth - param.get_cx()) / param.get_fx() * maxDis;
		//计算y方向的偏移量
		double yoffset1 = -param.get_cy() / param.get_fy() * maxDis;
		double yoffset2 = (destHeight - param.get_cy()) / param.get_fy() * maxDis;

		Vector3f pmin, pmax;
		destLocalBox.get_bounding_box(pmin, pmax);

		//获得扩张后的destBos
		BoundingBox destBox;
		destBox.set_bounding_box(pmin + Vector3f(xoffset1, yoffset1, -maxDis), pmax + Vector3f(xoffset2, yoffset2, maxDis));

		//计算两个box的相交
		RigidMatrix prod = srcRT.inverse() * destRT;
		destBox.transform_self(prod);

		if (!srcLocalBox.intersection(destBox, intersectBox)) {
#ifdef DEBUG_ELEMENTBASEDREGISTRATION
             // Log details about why it failed
             Vector3f sMin, sMax, dMin, dMax;
             srcLocalBox.get_bounding_box(sMin, sMax);
             destBox.get_bounding_box(dMin, dMax);
             LogInfo("compute_surface FAIL: srcBox=[({:.3f},{:.3f},{:.3f})-({:.3f},{:.3f},{:.3f})] destBoxTransformed=[({:.3f},{:.3f},{:.3f})-({:.3f},{:.3f},{:.3f})] MaxDis={:.3f}",
                 sMin.x(), sMin.y(), sMin.z(), sMax.x(), sMax.y(), sMax.z(),
                 dMin.x(), dMin.y(), dMin.z(), dMax.x(), dMax.y(), dMax.z(), maxDis);
#endif
             return false;
        }

		return true;
	}

	// use common imp
	typedef std::function<const float* (int)> accessFunc;
	typedef std::function<float(int)> accessWeight;
	template<bool usePindex = false, bool clear = true>
	static bool compute_points_fine_impl(
		const int* pIndex,
		int pSz,
		RigidMatrix srcRT,
		const RigidMatrix& srcDeltaRT,
		const Eigen::MatrixXi& srcMap,
		int srcWidth,
		int srcHeight,
		const BoundingBox& srcLocalBox,
		const std::vector<Eigen::Vector3i>& srcIndex,
		RigidMatrix destRT,
		const RigidMatrix& destDeltaRT,
		const Eigen::MatrixXi& destMap,
		const BoundingBox& destLocalBox,
		CameraInParam destCam,
		int destWidth,
		int destHeight,
		int srcStep, double maxDis, double normThre, double percentage,
		AlignedVecForAvx<Eigen::Vector4d>& sPoints,
		AlignedVecForAvx<Eigen::Vector4d>& dPoints,
		AlignedVecForAvx<Eigen::Vector4d>& dNorms,
		bool parallel, float meanThre,
		accessFunc srcP, accessFunc srcN,
		accessFunc dstP, accessFunc dstN,
		std::vector<std::pair<int, int>>* matchIdx,
		std::vector<float>* weights,
		accessWeight srcW, accessWeight dstW)
	{
		assert(srcStep > 0);
		assert(maxDis > 0);
		assert(normThre > 0);
		assert(percentage > 0 && percentage <= 100);
		if (clear)
		{
			if (matchIdx)
				matchIdx->clear();
			sPoints.resize(0);
			dPoints.resize(0);
			dNorms.resize(0);
		}
		srcRT = srcDeltaRT * srcRT;
		destRT = destDeltaRT * destRT;
		BoundingBox intersectBox;
		if (!FinderBaseImp::compute_surface(srcRT, srcLocalBox, destCam, destWidth,
			destHeight, destRT, destLocalBox, maxDis, intersectBox)) return false;

		RigidMatrix src2destRigid = destRT.inverse() * srcRT;

		Vector3f srcPoint, srcNormal, finalDNorm, finalDpt, buf;
		Vector2f imagesCoord;


		int num = 0;
		int inBoxCount = 0;
		int foundCount = 0;
		int fineCount = 0;
		auto trueSz = srcIndex.size();
		if (usePindex)
			trueSz = pSz;
		for (int iii = 0; iii < trueSz; ++iii)
		{
			const Eigen::Vector3i* p = usePindex ? &srcIndex[pIndex[iii]] : &srcIndex[iii];
			auto idx = (*p)[2];

			auto dst = -1;
			if (idx < 0) continue;
			++num;
			Vector3f point(srcP(idx));
			if (!intersectBox.is_in_box(point)) continue;
			inBoxCount++;
			auto& spt = srcPoint;
			spt = src2destRigid * point;
			buf = spt;

			bool found = false;
			bool fine = false;
			int ijLast[2];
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
				// srcImage中顶点法向转到destImage的法向
				Eigen::Vector3f s2dNorm = src2destRigid.transform_normal(Vector3f(srcN(idx)));

				//2 寻找对应点(destImage点), 用直接投影，判断他们距离是接近阈值。
				Vector3f dpt(dstP(destMap(yIdx, xIdx)));
				float  distance = dpt[2] - spt[2];                    ///<转换深度值与destImage深度值
				if (std::fabs(distance) > maxDis)
				{
					break;
				}

				// 两个模型法向夹角，N1 * N2>0.7
				Vector3f dnorm(dstN(destMap(yIdx, xIdx)));
				auto v = s2dNorm.dot(dnorm);
				if (v < normThre)
				{
					break;
				}
				Vector3f dp = dpt - spt;
				found = true;
				foundCount++;
				finalDpt = dpt;
				finalDNorm = dnorm;
				dst = destMap(yIdx, xIdx);
				if (std::abs(dp.dot(dnorm)) > 0.86 * dp.norm() && std::abs(dp.dot(s2dNorm)) > 0.86 * dp.norm())
				{
					fine = true;
					fineCount++;
					break;
				}
				if ((finalDpt - spt).squaredNorm() <= meanThre)
				{
					fine = true;
					fineCount++;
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
			Eigen::Vector4d temp;
			temp = srcRT * Eigen::Vector4d(point[0], point[1], point[2], 1.0);
			sPoints.push_back(temp);

			temp = destRT * Eigen::Vector4d(finalDNorm[0], finalDNorm[1], finalDNorm[2], 0.0);
			dNorms.push_back(temp);

			temp = destRT * Eigen::Vector4d(finalDpt[0], finalDpt[1], finalDpt[2], 1.0);
			dPoints.push_back(temp);

			if (weights)
			{
				double a1 = 1.0, a2 = 1.0;
				if (!srcW && !dstW)
				{
					weights->push_back(std::min(a1, a2));
					continue;
				}
				if (srcW)
					a1 = srcW(idx);
				if (dstW)
					a2 = dstW(dst);
				weights->push_back(std::min(a1, a2));
			}

			if (matchIdx)
				matchIdx->push_back(std::pair<int, int>(idx, dst));
		}

		if (!usePindex)
		{
			// 使用内联实现 reject_worst 函数，避免依赖 sn3DPointPairFind.h
			reject_worst_inline(percentage, sPoints, dPoints, dNorms, matchIdx, parallel, weights);
		}
#ifdef DEBUG_ELEMENTBASEDREGISTRATION
		LogInfo("compute_points_fine_impl: total={}, inBox={}, found={}, fine={}, final={}", trueSz, inBoxCount, foundCount, fineCount, sPoints.size());
#endif
		return true;
	}

	bool FinderBaseImp::compute_points_fine(
		const RangeImage& srcImage,
		const RigidMatrix& srcDeltaRT,
		const Eigen::MatrixXi& srcMap,
		const BoundingBox& srcLocalBox,
		const std::vector<Eigen::Vector3i>& srcIndex,
		const RangeImage& destImage,
		const RigidMatrix& destDeltaRT,
		const Eigen::MatrixXi& destMap,
		const BoundingBox& destLocalBox,
		int srcStep, double maxDis, double normThre, double percentage,
		AlignedVecForAvx<Eigen::Vector4d>& sPoints,
		AlignedVecForAvx<Eigen::Vector4d>& dPoints,
		AlignedVecForAvx<Eigen::Vector4d>& dNorms,
		std::vector<float>* weights,
		bool parallel, float meanThre)
	{
		accessWeight srcW, dstW;
		srcW = [&srcImage](int id)->float {return srcImage.get_point_weight(id); };
		dstW = [&destImage](int id)->float {return destImage.get_point_weight(id); };
		return compute_points_fine_impl(nullptr, 0,
			srcImage.get_rigidMatrix(), srcDeltaRT, srcMap, srcImage.get_width(), srcImage.get_height(),
			srcLocalBox, srcIndex, destImage.get_rigidMatrix(), destDeltaRT, destMap, destLocalBox, destImage.get_modified_camera_in_param(),
			destImage.get_width(), destImage.get_height(), srcStep, maxDis, normThre, percentage, sPoints, dPoints, dNorms, parallel,
			meanThre,
			[&srcImage](int id)->const float* {return &(srcImage.get_vCoords()[id][0]); },
			[&srcImage](int id)->const float* {return &(srcImage.get_vNrvs()[id][0]); },
			[&destImage](int id)->const float* {return &(destImage.get_vCoords()[id][0]); },
			[&destImage](int id)->const float* {return &(destImage.get_vNrvs()[id][0]); }
			, nullptr, weights, srcW, dstW
		);
	}

