#ifndef ALGORITHM_FINDER_BASEIMP_H
#define ALGORITHM_FINDER_BASEIMP_H

#include "../InterFaces/IFinder.h"
#include "../RegistrationObject.h"
#include <vector>
#include <algorithm>
#include <cassert>
#include "../RegistrationHelper.h"

	class CameraInParam;
	class BoundingBox;
	class RangeImage;

	// 内联实现 reject_worst 函数（用于替代PointPairFind::reject_worst）
	inline void reject_worst_inline(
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
			RegistrationHelper::tbb_run(0, dists1.size(), calc_Body);
		}

		int     thN = countN - 1;
		std::nth_element(dists1.begin(), dists1.begin() + (thN), dists1.end());
		double  thVal = dists1[thN];

		int     bIdx = 0;
		int     eIdx = count - 1;
		bool hasWeight = weights && weights->size() == sPoints.size();
		for (; bIdx <= eIdx;) {
			for (; bIdx <= eIdx && dists2[bIdx] <= thVal; ++bIdx);
			for (; bIdx <= eIdx && dists2[eIdx]>thVal; --eIdx);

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


	class FinderBaseImp
	{
	public:
		// 误差计算
		static double cal_error_value_d(const IFinder::Output& datas, CorrPointErrorType_e t, const std::vector<double>& weights);
		// find for RangeImage
		static bool compute_surface(
			const RigidMatrix& srcRT,
			const BoundingBox& srcLocalBox,
			CameraInParam destCam,
			int destWidth,
			int destHeight,
			const RigidMatrix& destRT,
			const BoundingBox& destLocalBox,
			double    maxDis,
			BoundingBox& intersectBox);
		static bool compute_points_fine(
			const RangeImage& srcImage,
			const RigidMatrix& srcDeltaRT,
			const Eigen::MatrixXi& srcMap,
			const BoundingBox& srcLocalBox,
			const std::vector<Eigen::Vector3i>& srcIndex,
			const RangeImage& destImage,
			const RigidMatrix& destDeltaRT,
			const Eigen::MatrixXi& destMap,
			const BoundingBox& destLocalBox,
			int       srcStep,
			double    maxDis,
			double    normThre,
			double    percentage,
			AlignedVecForAvx<Eigen::Vector4d> &sPoints,
			AlignedVecForAvx<Eigen::Vector4d> &dPoints,
			AlignedVecForAvx<Eigen::Vector4d> &dNorms,
			std::vector<float>* weights,
			bool parallel,
			float meanThre);
	};

#endif 
