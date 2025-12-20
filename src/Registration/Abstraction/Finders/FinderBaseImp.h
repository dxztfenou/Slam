#ifndef ALGORITHM_FINDER_BASEIMP_H
#define ALGORITHM_FINDER_BASEIMP_H

#include "RangeImage.h"
#include "BoundingBox.h"
#include "CameraInParam.h"
#include "../InterFaces/IFinder.h"
#include "../RegistrationObject.h"
#include <vector>
#include <algorithm>
#include <cassert>

	class CameraInParam;
	class BoundingBox;
	class RangeImage;

	// reject_worst 函数声明（用于替代 sn3DPointPairFind::reject_worst）
	// 实现位于 FinderBaseImp.cpp
	void reject_worst_inline(
		const double percentage,
		AlignedVecForAvx<Eigen::Vector4d>& sPoints,
		AlignedVecForAvx<Eigen::Vector4d>& dPoints,
		AlignedVecForAvx<Eigen::Vector4d>& dNorms,
		std::vector<std::pair<int, int>>* matchIdx,
		bool parallel,
		std::vector<float>* weights);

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
			AlignedVecForAvx<Eigen::Vector4d>& sPoints,
			AlignedVecForAvx<Eigen::Vector4d>& dPoints,
			AlignedVecForAvx<Eigen::Vector4d>& dNorms,
			std::vector<float>* weights,
			bool parallel,
			float meanThre);
	};

#endif 
