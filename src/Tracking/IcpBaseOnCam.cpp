#define NOMINMAX
#include "IcpBaseOnCam.h"
#include <algorithm> // Ensure standard algorithms are available
#include "tbb_include_helper.hpp"
#include <tbb\task_arena.h>
#include <tbb\parallel_reduce.h>

float gaussPar = 1 / (sqrt(2 * 3.1415926f) * 3);

IcpBaseOnCam::IcpBaseOnCam(const int iterNum, const int iterNumFixed, const Eigen::Vector2f& icpDis,
	const float& disAvgThread, const Eigen::Vector2f& IcpRataRay, const std::string& outputPath,
	const Eigen::Vector2f& corrDeleteRata, int codeNumSet, const float disAvgThreadMax, const float rataRayMax)
{
	if (icpDis(1) < icpDis(0) || iterNum <= 0 || (iterNum - iterNumFixed) < 1)
	{
		_isIniSuccess = false;
		std::cout << "ini fail because icpDis(1)<icpDis(0) || iterNum <= 0 || (iterNum - iterNumFixed) <= 3" << std::endl;
		return;
	}
	_isIniSuccess = true;
	_iterNum = iterNum;
	_iterNumFixed = iterNumFixed;
	_disAvgThread = disAvgThread;
	_IcpRataRay = IcpRataRay;
	_iterDIsAndThread.resize(_iterNum, 0);
	_converNum = 2;
	_corrNum = 0;
	_allColorResidual = 0;
	_spacksampleRata = 12;
	_outputPath = outputPath;
	_disAvgThreadMax = disAvgThreadMax > 0 ? disAvgThreadMax : _disAvgThread;
	_rataRayMax = rataRayMax;
	//////////////////////////////////////////////////////////////////设置迭代过程中距离阈值和角度阈值的变化
	_icpDis = icpDis;
	float iterBlock;
	float numCount = _iterNumFixed - 1;
	if (numCount <= 0)
	{
		numCount = 1;
	}
	iterBlock = (icpDis(1) - icpDis(0)) / numCount;
	for (int iterNum = 0; iterNum < _iterDIsAndThread.size(); ++iterNum)
	{
		if (iterNum < _iterNumFixed)
		{
			_iterDIsAndThread[iterNum] = icpDis(1) - iterNum * iterBlock;
		}
		else
		{
			_iterDIsAndThread[iterNum] = icpDis(0);
		}
	}
	//////////////////////////////////////////////////////////////////设置迭代过程中距离阈值和角度阈值的变化


	//////////////////////////////////////////////////////////////////设置迭代过程中对应点删除阈值的变化

	float _icpDelRataMax = corrDeleteRata(1), _icpDelRataMin = corrDeleteRata(0);
	float block(0);
	if (iterNumFixed == 1)
	{
		block = 0;
	}
	else
	{
		block = (_icpDelRataMax - _icpDelRataMin) / (iterNumFixed - 1);
	}
	_icpDelRata.resize(_iterNum, 0);
	for (int i = 0; i < _iterNum; ++i)
	{
		if (i < iterNumFixed)
		{
			_icpDelRata[i] = _icpDelRataMin + i * block;
		}
		else
		{
			_icpDelRata[i] = _icpDelRataMax;
		}
	}
	//////////////////////////////////////////////////////////////////设置迭代过程中对应点删除阈值的变化
	_covMat.setZero();
	_isStable = true;

	_codeNumSet = codeNumSet;
	if (_codeNumSet <= 0)
	{
		_codeNumSet = 1;
	}

	_stableThreadhold = 5;
	_stableRatioTH = Eigen::Vector2f(800, 200); _slippageRatio = Eigen::Vector2f(800, 200); _speedRatioforSlip = Eigen::Vector2f(50, 20);
	_validNumMoveOfDisAvgLarge = 5000;
	_allDisAvgTh = _disAvgThreadMax + 0.01;
	_disAvgThOfStable = 0.04;
	_rataRayOfStable = Eigen::Vector2f(0.4, 0.5);
	_AAvg = _BAvg = _Asqu = _Bsqu = _AdotB = _corrlation = 0;
	_isDebug = false;
	_isNormal = true;
}

void IcpBaseOnCam::set_icpDis(const Eigen::Vector2f& icpDisInput)
{
	_icpDis = icpDisInput;
	float iterBlock(0);
	float numCount = _iterNumFixed - 1;
	if (numCount <= 0)
	{
		numCount = 1;
	}
	iterBlock = (_icpDis(1) - _icpDis(0)) / numCount;
	float temp;
	for (int iterNum = 0; iterNum < _iterDIsAndThread.size(); ++iterNum)
	{
		if (iterNum < _iterNumFixed)
		{
			temp = _icpDis(1) - iterNum * iterBlock;
			_iterDIsAndThread[iterNum] = temp;
		}
		else
		{
			_iterDIsAndThread[iterNum] = _icpDis(0);
		}
	}
}

void IcpBaseOnCam::get_iterRT()
{
	Eigen::Matrix<double, 6, 1> result = _covMat.llt().solve(_covMatT);
	Eigen::Matrix3d Rinc = (Eigen::Matrix3d)Eigen::AngleAxisd(result(2), Eigen::Vector3d::UnitZ()) * Eigen::AngleAxisd(result(1), Eigen::Vector3d::UnitY()) * Eigen::AngleAxisd(result(0), Eigen::Vector3d::UnitX());
	Eigen::Vector3d tinc = result.tail<3>();
	_rtIter.set_rotation(Rinc); _rtIter.set_translation(_scaleInver * tinc + _focuseFixCloud - Rinc * _focuseFixCloud);
	_rtIterNow = _rtIter * _rtIterNow;
	regularizationRT(_rtIterNow);
}

void IcpBaseOnCam::get_iterRT(RigidMatrix& rtIter, const Eigen::Matrix<double, 6, 6>& covMat, const Eigen::Matrix<double, 6, 1>& covMatT)
{
	Eigen::Matrix<double, 6, 1> result = covMat.llt().solve(covMatT);
	Eigen::Matrix3d Rinc = (Eigen::Matrix3d)Eigen::AngleAxisd(result(2), Eigen::Vector3d::UnitZ()) * Eigen::AngleAxisd(result(1), Eigen::Vector3d::UnitY()) * Eigen::AngleAxisd(result(0), Eigen::Vector3d::UnitX());
	Eigen::Vector3d tinc = result.tail<3>();
	tinc = tinc + (_focuseFixCloud - Rinc * _focuseFixCloud);
	RigidMatrix rtIterSignal;
	rtIterSignal.set_rotation(Rinc); rtIterSignal.set_translation(tinc);
	rtIter = rtIterSignal * rtIter;
	regularizationRT(rtIter);
}

void IcpBaseOnCam::getmat_tbb(const size_t& pN, const float limit, Eigen::Matrix<double, 6, 1>& covMatBThread, Eigen::Matrix<double, 6, 6>& covMatThread)
{
	float errorDis = _disCorrespond[pN];
	if (errorDis > limit || errorDis < 1e-5)
	{
		return;
	}
	Eigen::Vector3d pointfixed, normalfixed, pointmove;
	Eigen::Vector4i& cloudCorr = _cloudCorr[pN];
	if (!get_corrPoint(pointfixed, normalfixed, pointmove, pN))
	{
		return;
	}
	const PointImage& cloudMoveCopy = (*_cloudMoveCopy);
	double weight = cloudMoveCopy.get_vWeight(cloudCorr(1));
	Vector7d rowTemp; rowTemp.setZero();
	rowTemp.block<3, 1>(0, 0) = weight * pointmove.cross(normalfixed);
	rowTemp.block<3, 1>(3, 0) = weight * normalfixed;
	rowTemp[6] = weight * normalfixed.dot(pointfixed - pointmove);
	covMatBThread.setZero();   covMatThread.setZero();
	for (int rows = 0; rows < 6; ++rows)
	{
		for (int cols = rows; cols < 7; ++cols)
		{
			if (cols == 6)
			{
				covMatBThread(rows, 0) = rowTemp[rows] * rowTemp[6];
			}
			else
			{
				covMatThread(cols, rows) = covMatThread(rows, cols) = rowTemp[rows] * rowTemp[cols];
			}
		}
	}
}

void IcpBaseOnCam::getmat_tbb(const CloudWithWeight* cloudMove, const size_t& pN, const float limit, Eigen::Matrix<double, 6, 1>& covMatBThread, Eigen::Matrix<double, 6, 6>& covMatThread)
{
	float errorDis = _disCorrespond[pN];
	if (errorDis > limit || errorDis < Ad_F_EPS)
	{
		return;
	}
	Eigen::Vector3d pointfixed, normalfixed, pointmove;
	Eigen::Vector4i& cloudCorr = _cloudCorr[pN];
	if (!get_corrPoint(pointfixed, normalfixed, pointmove, pN, 1.0f, cloudMove))
		return;

	double weight = (_cloudFixCopy->is_enable_vWeight() && _cloudFixCopy->get_vWeight(cloudCorr(0)) /*> _weightThreshold*/) ?
		_cloudFixCopy->get_vWeight(cloudCorr(0)) * cloudMove->get_vWeight(cloudCorr(1)) : cloudMove->get_vWeight(cloudCorr(1));
	Vector7d rowTemp; rowTemp.setZero();
	rowTemp.block<3, 1>(0, 0) = weight * pointmove.cross(normalfixed);
	rowTemp.block<3, 1>(3, 0) = weight * normalfixed;
	rowTemp[6] = weight * normalfixed.dot(pointfixed - pointmove);
	covMatBThread.setZero();   covMatThread.setZero();
	for (int rows = 0; rows < 6; ++rows)
	{
		for (int cols = rows; cols < 7; ++cols)
		{
			if (cols == 6)
			{
				covMatBThread(rows, 0) = rowTemp[rows] * rowTemp[6];
			}
			else
			{
				covMatThread(cols, rows) = covMatThread(rows, cols) = rowTemp[rows] * rowTemp[cols];
			}
		}
	}
}

void IcpBaseOnCam::getmat_penalty_tbb(const size_t& pN, const float limit, const float disFactor, Eigen::Matrix<double, 6, 1>& covMatBThread, Eigen::Matrix<double, 6, 6>& covMatThread)
{
	double errorDis = _disCorrespond[pN];
	if (errorDis > limit || errorDis < Ad_F_EPS)
	{
		return;
	}
	Eigen::Vector3d pointfixed, normalfixed, pointmove;
	Eigen::Vector4i& cloudCorr = _cloudCorr[pN];
	if (!get_corrPoint(pointfixed, normalfixed, pointmove, pN, 0.5))
	{
		return;
	}

	// factor 为参考距离因子（disFactor）的倒数
	// penaltyFactor 最大为1
	double factor = 1 / disFactor;
	double penaltyFactor = 1.0f / std::max(errorDis * factor, 1.0);
	//非刚体抖动，增加参考点云权重
	double weight = (_cloudFixCopy->is_enable_vWeight() && _cloudFixCopy->get_vWeight(cloudCorr(0)) /*> _weightThreshold*/) ?
		_cloudFixCopy->get_vWeight(cloudCorr(0)
		) * _cloudMoveCopy->get_vWeight(cloudCorr(1)) * penaltyFactor : _cloudMoveCopy->get_vWeight(cloudCorr(1)) * penaltyFactor;

	Vector7d rowTemp; rowTemp.setZero();
	rowTemp.block<3, 1>(0, 0) = weight * pointmove.cross(normalfixed);
	rowTemp.block<3, 1>(3, 0) = weight * normalfixed;
	rowTemp[6] = weight * normalfixed.dot(pointfixed - pointmove);
	covMatBThread.setZero();   covMatThread.setZero();
	for (int rows = 0; rows < 6; ++rows)
	{
		for (int cols = rows; cols < 7; ++cols)
		{
			if (cols == 6)
			{
				covMatBThread(rows, 0) = rowTemp[rows] * rowTemp[6];
			}
			else
			{
				covMatThread(cols, rows) = covMatThread(rows, cols) = rowTemp[rows] * rowTemp[cols];
			}
		}
	}
}

bool IcpBaseOnCam::get_corrPoint(Eigen::Vector3d& pointfixed, Eigen::Vector3d& normalfixed, Eigen::Vector3d& pointMove, const int corrPn, const float depthLimit, const Cloud* cloudMove)
{
	Eigen::Vector4i& corrIndex = _cloudCorr[corrPn];
	const PointImage& cloudFixCopy = (*_cloudFixCopy);
	const Cloud& cloudMoveCopy = (cloudMove == nullptr ? (*_cloudMoveCopy) : (*cloudMove));
	if (corrIndex(0) < 0 || corrIndex(0) >= cloudFixCopy.get_vn() || corrIndex(1) >= cloudMoveCopy.get_vn() || corrIndex(1) < 0)
	{
		return false;
	}
	Eigen::Vector3d oneMovePoint = cloudMoveCopy.get_vCoord(corrIndex(1)).cast<double>();
	if (corrIndex(2))
	{
		Eigen::Vector2d pointMoveProjectOri;///<像平面投影点
		const CameraInParam& fixCameraPar = cloudFixCopy.get_camPar();
		pointMove = _rtIterNow * oneMovePoint;
		if (!_corrProjectOri.size())
		{
			fixCameraPar.point_to_image(pointMove, pointMoveProjectOri);
		}
		else
			pointMoveProjectOri = _corrProjectOri[corrPn];
		Eigen::Vector2d pointMoveProject = pointMoveProjectOri;
		pointMoveProject(1) -= cloudFixCopy.get_viewRadialY();///<减cloudFixed.get_viewRadialY()是为了把坐标系移动到以像素中心点为原点的坐标系之下
		pointMoveProject(0) -= cloudFixCopy.get_viewRadialX();///<减cloudFixed.get_viewRadialX()是为了把坐标系移动到以像素中心点为原点的坐标系之下
		Eigen::Vector2i leftUpPix;///<插值左上角起始点的图像坐标，在四个点中，点像素坐标X+Y最小的点。
		leftUpPix(1) = int(pointMoveProject(1));
		leftUpPix(0) = int(pointMoveProject(0));
		int pointIdLeftUp = corrIndex(0);///<要明确每个点的影响区域，也就是说明确定义落在每个点像素位置的定义
		int pointIdRightUp = pointIdLeftUp + 1;
		int pointIdLeftDown = pointIdLeftUp + cloudFixCopy.get_image_width();
		int pointIdRightDown = pointIdLeftDown + 1;
		if (pointIdRightDown >= cloudFixCopy.get_vn())
		{
			return false;
		}
		const Eigen::Vector3f& pointLeftUp = cloudFixCopy.get_vCoord(pointIdLeftUp); const Eigen::Vector3f& pointRightUp = cloudFixCopy.get_vCoord(pointIdRightUp);
		const Eigen::Vector3f& pointLeftDown = cloudFixCopy.get_vCoord(pointIdLeftDown); const Eigen::Vector3f& pointRightDown = cloudFixCopy.get_vCoord(pointIdRightDown);

		//考虑用于插值的四个点之间的深度差，如果深度差较大则认为当前对应点无效
		if (abs(pointLeftUp(2) - pointRightUp(2)) > depthLimit || abs(pointLeftUp(2) - pointRightUp(2)) > depthLimit ||
			abs(pointLeftUp(2) - pointLeftDown(2)) > depthLimit || abs(pointLeftUp(2) - pointRightDown(2)) > depthLimit)
		{
			normalfixed = cloudFixCopy.get_vNrv(corrIndex(0)).cast<double>();
			pointfixed = cloudFixCopy.get_vCoord(corrIndex(0)).cast<double>() - _focuseFixCloud; pointfixed *= _scale;///<归一化操作
			pointMove = _rtIterNow * oneMovePoint - _focuseFixCloud;  pointMove *= _scale;///<归一化操作
			return true;
			/*return false;*/
		}

		const Eigen::Vector3f& normalLeftUp = cloudFixCopy.get_vNrv(pointIdLeftUp);  const Eigen::Vector3f& normalRightUp = cloudFixCopy.get_vNrv(pointIdRightUp);
		const Eigen::Vector3f& normalLeftDown = cloudFixCopy.get_vNrv(pointIdLeftDown); const Eigen::Vector3f& normalRightDown = cloudFixCopy.get_vNrv(pointIdRightDown);

		double rata = pointMoveProject(0) - leftUpPix(0);///<在X插值方向上的比例
		double xUp = double(1.0) / double(pointLeftUp(2)) + (double(1.0) / double(pointRightUp(2)) - double(1.0) / double(pointLeftUp(2))) * rata;
		const Eigen::Vector3d& normalUp = normalLeftUp.cast<double>() + (normalRightUp.cast<double>() - normalLeftUp.cast<double>()) * rata;
		double xDown = double(1.0) / double(pointLeftDown(2)) + (double(1.0) / double(pointRightDown(2)) - double(1.0) / double(pointLeftDown(2))) * rata;
		const Eigen::Vector3d& normalDown = normalLeftDown.cast<double>() + (normalRightDown.cast<double>() - normalLeftDown.cast<double>()) * rata;
		rata = pointMoveProject(1) - leftUpPix(1);
		double depthResult = double(1.0) / (xUp + (xDown - xUp) * rata);
		normalfixed = normalUp + (normalDown - normalUp) * rata;  normalfixed.normalize();///<切莫忘记归一
		fixCameraPar.depth_to_point(depthResult, pointMoveProjectOri, pointfixed);
		///<在这个拼接过程中，点云数据都必须在相机坐标系之下，所以点的Z坐标必须大于0
		pointfixed -= _focuseFixCloud; pointfixed *= _scale;///<归一化操作
		pointMove -= _focuseFixCloud; pointMove *= _scale;///<归一化操作
	}
	else
	{
		normalfixed = cloudFixCopy.get_vNrv(corrIndex(0)).cast<double>();
		pointfixed = cloudFixCopy.get_vCoord(corrIndex(0)).cast<double>() - _focuseFixCloud; pointfixed *= _scale;///<归一化操作
		pointMove = _rtIterNow * oneMovePoint - _focuseFixCloud;  pointMove *= _scale;///<归一化操作
	}
	return true;
}

void IcpBaseOnCam::getmat_parallel(const float residualLimit)
{
	_covMat.setZero(); _covMatT.setZero();
	const int corrCount = std::max(_correspondNum, 0);
	if (corrCount <= 0)
	{
		return;
	}
	const int chunkCount = std::min(std::max(_codeNumSet, 1), corrCount);
	std::vector<Eigen::Matrix<double, 6, 6>> covMatChunks(chunkCount);
	std::vector<Eigen::Matrix<double, 6, 1>> covMatTChunks(chunkCount);
	tbb::task_arena threadLimit(chunkCount);
	threadLimit.execute([&]
		{
			tbb::parallel_for(0, chunkCount, [&](int chunkId)
				{
					Eigen::Matrix<double, 6, 6> covMatLocal;
					Eigen::Matrix<double, 6, 1> covMatTLocal;
					covMatLocal.setZero();
					covMatTLocal.setZero();
					const int begin = (corrCount * chunkId) / chunkCount;
					const int end = (corrCount * (chunkId + 1)) / chunkCount;
					for (int pn = begin; pn < end; ++pn)
					{
						Eigen::Matrix<double, 6, 6> covMatPoint;
						Eigen::Matrix<double, 6, 1> covMatTPoint;
						covMatPoint.setZero();
						covMatTPoint.setZero();
						getmat_tbb(static_cast<size_t>(pn), residualLimit, covMatTPoint, covMatPoint);
						covMatLocal += covMatPoint;
						covMatTLocal += covMatTPoint;
					}
					covMatChunks[chunkId] = covMatLocal;
					covMatTChunks[chunkId] = covMatTLocal;
				});
		});
	for (int chunkId = 0; chunkId < chunkCount; ++chunkId)
	{
		_covMat += covMatChunks[chunkId];
		_covMatT += covMatTChunks[chunkId];
	}
}

void IcpBaseOnCam::getmat_with_penalty_parallel(const float residualLimit, const float disFactor)
{
	_covMat.setZero(); _covMatT.setZero();
	bool isWithPenalty = true;
	if (disFactor == 0)
		isWithPenalty = false;
	if (!isWithPenalty)
	{
		getmat_parallel(residualLimit);
		return;
	}
	const int corrCount = std::max(_correspondNum, 0);
	if (corrCount <= 0)
	{
		return;
	}
	const int chunkCount = std::min(std::max(_codeNumSet, 1), corrCount);
	std::vector<Eigen::Matrix<double, 6, 6>> covMatChunks(chunkCount);
	std::vector<Eigen::Matrix<double, 6, 1>> covMatTChunks(chunkCount);
	tbb::task_arena threadLimit(chunkCount);
	threadLimit.execute([&]
		{
			tbb::parallel_for(0, chunkCount, [&](int chunkId)
				{
					Eigen::Matrix<double, 6, 6> covMatLocal;
					Eigen::Matrix<double, 6, 1> covMatTLocal;
					covMatLocal.setZero();
					covMatTLocal.setZero();
					const int begin = (corrCount * chunkId) / chunkCount;
					const int end = (corrCount * (chunkId + 1)) / chunkCount;
					for (int pn = begin; pn < end; ++pn)
					{
						Eigen::Matrix<double, 6, 6> covMatPoint;
						Eigen::Matrix<double, 6, 1> covMatTPoint;
						covMatPoint.setZero();
						covMatTPoint.setZero();
						getmat_penalty_tbb(static_cast<size_t>(pn), residualLimit, disFactor, covMatTPoint, covMatPoint);
						covMatLocal += covMatPoint;
						covMatTLocal += covMatTPoint;
					}
					covMatChunks[chunkId] = covMatLocal;
					covMatTChunks[chunkId] = covMatTLocal;
				});
		});
	for (int chunkId = 0; chunkId < chunkCount; ++chunkId)
	{
		_covMat += covMatChunks[chunkId];
		_covMatT += covMatTChunks[chunkId];
	}
}

void IcpBaseOnCam::get_mat(const std::vector<Eigen::Vector2i>& corrRecord, RigidMatrix& rtResult, const std::vector<float>& disRecord, const std::vector<float>& pointWeight, const float corrDelRate)
{
	const PointImage& fixCloudCopy = (*_cloudFixCopy);
	int corrNum = int(corrRecord.size());
	std::vector<float>disCorrespondCopy = disRecord;
	int nth = corrDelRate * corrNum;
	std::nth_element(&disCorrespondCopy[0], &disCorrespondCopy[0] + nth, &disCorrespondCopy[0] + corrNum);
	float limit = disCorrespondCopy[nth];
	Eigen::Matrix<double, 6, 1> covMatT;///<求解rt的矩阵
	Eigen::Matrix<double, 6, 6> covMat;///<求解rt的矩阵
	covMat.setZero(); covMatT.setZero();
	Eigen::Matrix<float, 7, 1> rowTemp; rowTemp.setZero();
	float thisPointWeight;
	Eigen::Vector3f pointFixed, normalFixed, pointMove;
	int fixCloudCopyNum = fixCloudCopy.get_vn();
	int cloudMoveNum = _cloudMoveCopy->get_vn();
	for (int pointId = 0; pointId < corrNum; ++pointId)
	{
		if (disRecord[pointId] > limit)
		{
			continue;
		}
		const Eigen::Vector2i& thisCorr = corrRecord[pointId];
		if (thisCorr(0) < 0 || thisCorr(1) < 0 || thisCorr(0) >= fixCloudCopyNum || thisCorr(1) >= cloudMoveNum)
		{
			continue;
		}
		pointFixed = fixCloudCopy.get_vCoord(thisCorr(0)) - _focuseFixCloud.cast<float>();
		normalFixed = fixCloudCopy.get_vNrv(thisCorr(0));
		pointMove = rtResult * _cloudMoveCopy->get_vCoord(thisCorr(1)) - _focuseFixCloud.cast<float>();
		thisPointWeight = pointWeight[pointId];

		rowTemp.block<3, 1>(0, 0) = thisPointWeight * (pointMove.cross(normalFixed));
		rowTemp.block<3, 1>(3, 0) = thisPointWeight * normalFixed;
		rowTemp[6] = thisPointWeight * (normalFixed.dot(pointFixed - pointMove));

		for (int rows = 0; rows < 6; ++rows)
		{
			for (int cols = rows; cols < 7; ++cols)
			{
				if (cols == 6)
				{
					covMatT(rows, 0) += rowTemp[rows] * rowTemp[6];
				}
				else
				{
					covMat(rows, cols) += rowTemp[rows] * rowTemp[cols];
					covMat(cols, rows) = covMat(rows, cols);
				}
			}
		}
	}
	get_iterRT(rtResult, covMat, covMatT);
}

void IcpBaseOnCam::find_correspond(const RigidMatrix& inputRt, const float interDis, std::vector<float>& disCorrespond, std::vector<Eigen::Vector2i>& corrRecord, std::vector<float>& pointWeight)
{
	corrRecord.clear();
	const PointImage& fixCloudCopy = (*_cloudFixCopy);
	int pointNum = _cloudMoveCopy->get_vn();
	Eigen::Vector2f pointMoveProject;
	Eigen::Vector2i pointMoveProjectInt;
	float viewRadialX = fixCloudCopy.get_viewRadialX(), viewRadialY = fixCloudCopy.get_viewRadialY();
	int imageHeight = fixCloudCopy.get_image_height(), imageWidth = fixCloudCopy.get_image_width();

	int findId(0);
	const CameraInParam& fixCamPar = (fixCloudCopy).get_camPar();

	for (int pointId = 0; pointId < pointNum; ++pointId)
	{
		Eigen::Vector3f pointTemp = inputRt * _cloudMoveCopy->get_vCoord(pointId);
		fixCamPar.point_to_image(pointTemp, pointMoveProject);
		pointMoveProjectInt(1) = int(pointMoveProject(1) + 0.5 - viewRadialY);
		pointMoveProjectInt(0) = int(pointMoveProject(0) + 0.5 - viewRadialX);
		if (pointMoveProjectInt(0) < 0 || pointMoveProjectInt(0) >= imageWidth
			|| pointMoveProjectInt(1) < 0 || pointMoveProjectInt(1) >= imageHeight)
		{
			continue;
		}
		findId = pointMoveProjectInt(1) * imageWidth + pointMoveProjectInt(0);
		if (!_fixCloudVaildMap[findId])
		{
			continue;
		}
		const Eigen::Vector3f& normalFix = fixCloudCopy.get_vNrv(findId);
		const Eigen::Vector3f& pointFixed = fixCloudCopy.get_vCoord(findId);
		const Eigen::Vector3f& disVector = pointTemp - pointFixed;
		if (disVector.norm() > interDis)
			continue;

		float corrDis = fabs(disVector.dot(normalFix));
		/*if (corrDis > interDis)
		{
			continue;
		}*/
		disCorrespond.push_back(corrDis);
		pointWeight.push_back(_cloudMoveCopy->get_vWeight(pointId));
		corrRecord.push_back(Eigen::Vector2i(findId, pointId));
	}
}

void IcpBaseOnCam::find_correspond_parallel(const int iterId, float& residualLimit, float& disAvg, const Cloud* cloudMove)
{
	if (cloudMove == nullptr)
		cloudMove = _cloudMoveCopy;
	_disCorrespond.assign(_disCorrespond.size(), 0);///<对应点距离残差清空
	_corrNum = 0;///<对应点个数计数清零
	int countNum = _cloudMoveVaildIdRecord.size() / _sampleRata;

	auto fun = [&](const size_t pointIndex)
		{
			int moveCloudId = pointIndex * _sampleRata;
			if (moveCloudId < 0 || moveCloudId >= _cloudMoveVaildIdRecord.size())
			{
				std::cout << "wrong moveCloudId < 0 || moveCloudId >= _cloudMoveVaildIdRecord.size() " << std::endl;
				return;
			}

			int cloudId = _cloudMoveVaildIdRecord[moveCloudId];
			Eigen::Vector2d pointMoveProjectOri;///<像平面投影点
			int pixPointBelongTo;
			float disTemp;
			if (!find_correspond_of_point_and_computer_residual(cloudId, pointMoveProjectOri, pixPointBelongTo, disTemp))
				return;
			if (disTemp > _iterDIsAndThread[iterId])
			{
				return;
			}
			int pointId = _corrNum.fetch_add(1);
			if (pointId < 0 || pointId >= _disCorrespond.size() || pointId >= _cloudCorr.size())
			{
				std:: cout << "wrong pointId < 0 || pointId >= _disCorrespond.size() || pointId >= _cloudCorr.size() " << std::endl;
				return;
			}
			_disCorrespond[pointId] = disTemp;

			///<判断这个点是要靠插值找对应点还是直接靠某个点找对应点
			Eigen::Vector2f pointMoveProject = pointMoveProjectOri.cast<float>();
			pointMoveProject(1) -= _cloudFixCopy->get_viewRadialY();///<减cloudFixed.get_viewRadialY()是为了把坐标系移动到以像素中心点为原点的坐标系之下
			pointMoveProject(0) -= _cloudFixCopy->get_viewRadialX();///<减cloudFixed.get_viewRadialX()是为了把坐标系移动到以像素中心点为原点的坐标系之下
			const Eigen::Vector2i& leftUpPix = Eigen::Vector2i(int(pointMoveProject(0)), int(pointMoveProject(1)));

			int imageWidth = _cloudFixCopy->get_image_width();
			int pointIdLeftUp = leftUpPix(1) * imageWidth + leftUpPix(0);///<要明确每个点的影响区域，也就是说明确定义落在每个点像素位置的定义
			int pointIdRightUp = pointIdLeftUp + 1;
			int pointIdLeftDown = pointIdLeftUp + imageWidth;
			int pointIdRightDown = pointIdLeftDown + 1;
			if (_fixCloudVaildMap[pointIdLeftDown] && _fixCloudVaildMap[pointIdRightDown] && _fixCloudVaildMap[pointIdLeftUp] && _fixCloudVaildMap[pointIdRightUp])///<保证这用于插值的四个点都是有效的
			{
				///<通知后面这个对应点需要用周边四个点进行插值计算。
				_cloudCorr[pointId] = Eigen::Vector4i(pointIdLeftUp, cloudId, 1, pixPointBelongTo);
			}
			else
			{
				///<如果这个点落入的位置周边四个点没有数据，不能插值出中间那个点，那么就取他所落入的那个像素求取的点作为对应点。
				_cloudCorr[pointId] = Eigen::Vector4i(pixPointBelongTo, cloudId, 0, pixPointBelongTo);
			}
		};
	cycle_auto_block_max_thread(0, countNum, _codeNumSet, fun);

	_correspondNum = _corrNum;
	if (_corrNum <= 0)
	{
		disAvg = 1e6;
		return;
	}

	///<计算对应点平均残差
	disAvg = computer_disAvg(iterId, residualLimit);
}

float IcpBaseOnCam::computer_disAvg(const int iterId, float& residualLimit)
{
	if (_correspondNum <= 0)
		return 1e6;
	float disAvg = 0;
	std::vector<float>disCorrespondCopy = _disCorrespond;
	int nth = _icpDelRata[iterId] * _correspondNum, validNum(0);
	std::nth_element(&disCorrespondCopy[0], &disCorrespondCopy[0] + nth, &disCorrespondCopy[0] + _correspondNum);
	residualLimit = disCorrespondCopy[nth];

	for (int pointId = 0; pointId < _correspondNum; ++pointId)
	{
		float oneResidual = _disCorrespond[pointId];
		if (oneResidual > residualLimit)
		{
			continue;
		}
		disAvg += (oneResidual * _tbbfloattoint);
		++validNum;
	}
	long long validConvert = (long long)(validNum) * (long long)(_tbbfloattoint);
	disAvg /= (float)(validConvert);
	return disAvg;
}

void IcpBaseOnCam::count_residual(const RigidMatrix& inputRt, const float interDis, int& corrNum, float& residualAvg)
{
	int pointNum = _cloudMoveCopy->get_vn();
	Eigen::Vector2f pointMoveProject;  Eigen::Vector2i pointMoveProjectInt;
	const PointImage& fixCloudCopy = (*_cloudFixCopy);
	float viewRadialX = fixCloudCopy.get_viewRadialX(), viewRadialY = fixCloudCopy.get_viewRadialY();
	int imageHeight = fixCloudCopy.get_image_height(), imageWidth = fixCloudCopy.get_image_width();
	int findId(0);  float corrDis(0);
	const CameraInParam& fixCamPar = fixCloudCopy.get_camPar();

	corrNum = 0;  residualAvg = 0;
	Eigen::Vector3f pointTemp;///<变换到全局坐标系下的点
	for (int pointId = 0; pointId < pointNum; ++pointId)
	{
		pointTemp = inputRt * _cloudMoveCopy->get_vCoord(pointId);
		fixCamPar.point_to_image(pointTemp, pointMoveProject);
		pointMoveProjectInt(1) = int(pointMoveProject(1) + 0.5 - viewRadialY);
		pointMoveProjectInt(0) = int(pointMoveProject(0) + 0.5 - viewRadialX);
		if (pointMoveProjectInt(0) < 0 || pointMoveProjectInt(0) >= imageWidth || pointMoveProjectInt(1) < 0 || pointMoveProjectInt(1) >= imageHeight)
		{
			continue;
		}
		findId = pointMoveProjectInt(1) * imageWidth + pointMoveProjectInt(0);
		if (!_fixCloudVaildMap[findId])
		{
			continue;
		}
		const Eigen::Vector3f& normalFix = fixCloudCopy.get_vNrv(findId);
		const Eigen::Vector3f& pointFixed = fixCloudCopy.get_vCoord(findId);
		corrDis = fabs((pointTemp - pointFixed).dot(normalFix));
		if (corrDis > interDis)
		{
			continue;
		}
		corrNum++;
		residualAvg += corrDis;
	}
}

bool IcpBaseOnCam::find_correspond_of_point_and_computer_residual(const int pointId, Eigen::Vector2d& pointProject,
	int& fixPointId, float& residual, const Cloud* cloudMove)
{
	const /*PointImage*/Cloud& cloudMoveCopy = (cloudMove == nullptr ? (*_cloudMoveCopy) : (*cloudMove));
	if (pointId < 0 || pointId >= cloudMoveCopy.get_vn())
	{
		std::cout << "wrong pointId < 0 || pointId >= cloudMoveCopy.get_vn() " << std::endl;
		return false;
	}

	Eigen::Vector3f movePoint = _rtIterNow * cloudMoveCopy.get_vCoord(pointId);
	CorrespondInfo corrInfo;
	corrInfo.pointMove = movePoint.cast<double>();
	corrInfo.normalMove = _rtIterNow.transform_normal(cloudMoveCopy.get_vNrv(pointId));
	if (!find_correspond_of_point(pointProject, fixPointId, corrInfo))
		return false;

	const Eigen::Vector3f& subResult = movePoint - corrInfo.pointFix;
	if (subResult.norm() > _iterDIsAndThread[0])
	{//<subResult过大可能是因为相机视角引起的同一个像素不同目标三维点的错误匹配对，不参与计算
		return false;
	}

	if (_isNormal && corrInfo.normalMove.dot(corrInfo.normalFix) < 0)
		return false;	//对应点向量的夹角大于90°，则为无效对应点

	residual = fabs(subResult.dot(corrInfo.normalFix));
	return true;
}

bool IcpBaseOnCam::find_correspond_of_point(Eigen::Vector2d& pointProject, int& fixPointId, CorrespondInfo& corrInfo)
{
	const PointImage& cloudFixCopy = (*_cloudFixCopy);
	const CameraInParam& fixCameraPar = cloudFixCopy.get_camPar();


	fixCameraPar.point_to_image(corrInfo.pointMove, pointProject);

	///<先过滤边缘点
	int imageWidth = cloudFixCopy.get_image_width();
	int imageHeight = cloudFixCopy.get_image_height();
	if (pointProject(0) < 5 || pointProject(0) >= imageWidth - 5 || pointProject(1) < 5 || pointProject(1) >= imageHeight - 5)
	{///<宁可错删，而且边缘点质量本来也比较差。所以直接删掉
		return false;
	}
	///<查找对应点所在像素位置
	Eigen::Vector2f pointMoveProject = pointProject.cast<float>();
	pointMoveProject(1) += (0.5 - cloudFixCopy.get_viewRadialY());///<加(0.5 - cloudFixed.get_viewRadialY())是为了把出数据的中心点挪到像素中心点（0.5 ， 0.5）
	pointMoveProject(0) += (0.5 - cloudFixCopy.get_viewRadialX());///<加(0.5 - cloudFixed.get_viewRadialY())是为了把出数据的中心点挪到像素中心点（0.5 ， 0.5）
	fixPointId = int(pointMoveProject(1)) * imageWidth + int(pointMoveProject(0));
	if (fixPointId < 0 || fixPointId >= _fixCloudVaildMap.size())
	{
		//cout << "wrong pixPointBelongTo < 0 || pixPointBelongTo >= _fixCloudVaildMap.size()"<< endl;
		//cout << "pixPointBelongTo = " << pixPointBelongTo << endl;
		return false;
	}
	if (!_fixCloudVaildMap[fixPointId])
	{
		return false;
	}
	corrInfo.pointFix = cloudFixCopy.get_vCoord(fixPointId);
	corrInfo.normalFix = cloudFixCopy.get_vNrv(fixPointId);

	return true;
}

bool IcpBaseOnCam::find_correspond_of_point_correct_with_normal_and_computer_residual(const int pointId, Eigen::Vector2d& pointProject, int& fixPointId,
	float& residual, const Cloud* cloudMove)
{
	const /*PointImage*/Cloud& cloudMoveCopy = (cloudMove == nullptr ? (*_cloudMoveCopy) : (*cloudMove));
	if (pointId < 0 || pointId >= cloudMoveCopy.get_vn())
	{
		std::cout << "wrong pointId < 0 || pointId >= cloudMoveCopy.get_vn() " << std::endl;
		return false;
	}

	//<重投影查找对应点
	CorrespondInfo corrInfo;
	Eigen::Vector3f pointMove = _rtIterNow * cloudMoveCopy.get_vCoord(pointId);
	corrInfo.pointMove = pointMove.cast<double>();
	corrInfo.normalMove = _rtIterNow.transform_normal(cloudMoveCopy.get_vNrv(pointId));
	if (!find_correspond_of_point(pointProject, fixPointId, corrInfo))
		return false;

	//<利用法向矫正对应点
	//for (int i = 0; i < 3; ++i)
	{
		const Eigen::Vector3f& corr = corrInfo.pointFix - corrInfo.pointMove.cast<float>();
		corrInfo.pointMove = corrInfo.pointMove + (corr.dot(corrInfo.normalMove) * corrInfo.normalMove).cast<double>();
		if (!find_correspond_of_point(pointProject, fixPointId, corrInfo))
			return false;
	}

	const Eigen::Vector3f& subResult = pointMove - corrInfo.pointFix;
	if (subResult.norm() > _iterDIsAndThread[0])
	{//<subResult过大可能是因为相机视角引起的同一个像素不同目标三维点的错误匹配对，不参与计算
		return false;
	}

	if (_isNormal && corrInfo.normalMove.dot(corrInfo.normalFix) < 0)
		return false;	//对应点向量的夹角大于90°，则为无效对应点

	residual = fabs(subResult.dot(corrInfo.normalFix));
	return true;
}

void IcpBaseOnCam::output_corr_point(const int picNum, const int interId, const std::string& outputPath)
{
	char t[512];
	sprintf(t, "corr_%d_%d.obj", picNum, interId);
	std::string path = outputPath + t;
	std::ofstream output; output.open(path.c_str());
	int vaildNum(0);
	std::vector<float>disCorrespondCopy = _disCorrespond;
	float rata;
	if (interId >= _icpDelRata.size())
	{
		rata = _icpDelRata.back();
	}
	else
	{
		rata = _icpDelRata[interId];
	}
	int nth = rata * _correspondNum;
	std::nth_element(&disCorrespondCopy[0], &disCorrespondCopy[0] + nth, &disCorrespondCopy[0] + _correspondNum);
	float limit = disCorrespondCopy[nth];
	std::cout << "rata = " << rata << std::endl;
	std::cout << "limit = " << limit << std::endl;
	float disResidual(0);
	for (int numId = 0; numId < _correspondNum; ++numId)
	{
		disResidual = _disCorrespond[numId];
		if (interId == 100)
		{
			if (disResidual < 1e-6)
			{
				continue;
			}
		}
		else
		{
			if (disResidual > limit || disResidual < 1e-6)
			{
				continue;
			}
		}

		Eigen::Vector3d movePoint, fixPoint, normalfixed;
		if (!get_corrPoint(fixPoint, normalfixed, movePoint, numId))
		{
			continue;
		}
		movePoint /= _scale;
		fixPoint /= _scale;
		movePoint += _focuseFixCloud;
		fixPoint += _focuseFixCloud;
		Eigen::Vector3d thisMiddlePoint = (fixPoint + movePoint) * 0.5;
		output << "v" << "\t" << fixPoint(0) << "\t" << fixPoint(1) << "\t" << fixPoint(2) << std::endl;
		output << "v" << "\t" << thisMiddlePoint(0) << "\t" << thisMiddlePoint(1) << "\t" << thisMiddlePoint(2) << std::endl;
		output << "v" << "\t" << movePoint(0) << "\t" << movePoint(1) << "\t" << movePoint(2) << std::endl;
		++vaildNum;
	}
	for (int faceId = 0; faceId < vaildNum; ++faceId)
	{
		output << "f" << "\t" << (faceId * 3 + 1) << "\t" << (faceId * 3 + 2) << "\t" << (faceId * 3 + 3) << std::endl;
	}
	output.close();
}

CloudWithWeight IcpBaseOnCam::convert_corr_point_to_cloud(const int picNum, const float residualLimit, const int interId)
{
	CloudWithWeight cloud;
	cloud.enable_vWeight();
	cloud.enable_vNormal();
	float disResidual(0);
	for (int numId = 0; numId < _correspondNum; ++numId)
	{
		disResidual = _disCorrespond[numId];

		if (disResidual > residualLimit)
			continue;

		Eigen::Vector3d movePoint, fixPoint, normalfixed;
		if (!get_corrPoint(fixPoint, normalfixed, movePoint, numId))
		{
			continue;
		}
		movePoint /= _scale;
		fixPoint /= _scale;
		movePoint += _focuseFixCloud;
		fixPoint += _focuseFixCloud;
		int vn = cloud.add_vCoord(movePoint.cast<float>());
		float weight = disResidual;
		cloud.set_vNrv(vn, normalfixed.cast<float>());
		cloud.set_vWeight(vn, weight);
		vn = cloud.add_vCoord(fixPoint.cast<float>());
		cloud.set_vNrv(vn, normalfixed.cast<float>());
		cloud.set_vWeight(vn, weight);
		Eigen::Vector3d thisMiddlePoint = fixPoint - movePoint;
		vn = cloud.add_vCoord((movePoint + thisMiddlePoint * 0.3).cast<float>());
		cloud.set_vNrv(vn, normalfixed.cast<float>());
		cloud.set_vWeight(vn, weight);
		vn = cloud.add_vCoord((movePoint + thisMiddlePoint * 0.6).cast<float>());
		cloud.set_vNrv(vn, normalfixed.cast<float>());
		cloud.set_vWeight(vn, weight);
	}

	return std::move(cloud);
}

void IcpBaseOnCam::compact_movecloud(const PointImage& oricloudMove, int& vaildNumMove, int& fixVaildNum)
{
	///<计算定点云重心
	const PointImage& cloudFixCopy = *_cloudFixCopy;
	int fixResolution = cloudFixCopy.get_vn();
	_fixCloudVaildMap.assign(fixResolution, 0);
	fixVaildNum = 0; _focuseFixCloud.setZero();
	std::vector<float> vWeights; vWeights.reserve(fixResolution);
	for (int pointId = 0; pointId < fixResolution; ++pointId)
	{
		const Eigen::Vector3f& pointTemp = cloudFixCopy.get_vCoord(pointId);
		const Eigen::Vector3f& normalTemp = cloudFixCopy.get_vNrv(pointId);
		if (pointTemp(2) < Ad_F_EPS || normalTemp.norm() < Ad_F_EPS || pointTemp.hasNaN() || normalTemp.hasNaN())
		{
			continue;
		}
		_fixCloudVaildMap[pointId] = 1;
		++fixVaildNum;
		_focuseFixCloud += pointTemp.cast<double>();
		vWeights.push_back(cloudFixCopy.get_vWeight(pointId));
	}
	_focuseFixCloud /= double(fixVaildNum);

	int nth = /*_icpDelRata.back()*/0.1 * vWeights.size();
	std::nth_element(&vWeights[0], &vWeights[0] + nth, &vWeights[0] + vWeights.size());
	_weightThreshold = vWeights[nth];
	//LOG(trace) << "Fix Frame weight threshold = " << _weightThreshold;

	///<数据归一化操作
	_scaleInver = 0;
	for (int pointId = 0; pointId < fixResolution; ++pointId)
	{
		if (!_fixCloudVaildMap[pointId])
		{
			continue;
		}
		const Eigen::Vector3f& pointTemp = cloudFixCopy.get_vCoord(pointId);
		_scaleInver += (_focuseFixCloud - pointTemp.cast<double>()).norm();
	}
	_scaleInver /= double(fixVaildNum /** sqrt(3.0)*/);
	_scale = 1 / _scaleInver;///<尺度归一化到点（1 , 1 , 1）
	//_scale = _scaleInver = 1;
	///<数据归一化操作

	///<压缩动点，并且统计定点个数
	vaildNumMove = 0;
	int resolution = oricloudMove.get_vn();  double weight(0);
	const std::vector<float>& cloudMoveWeight = oricloudMove.get_vWeights();
	_cloudMoveVaildIdRecord.clear(); _cloudMoveVaildIdRecord.reserve(resolution);

	for (int pointId = 0; pointId < resolution; ++pointId)
	{
		const Eigen::Vector3f& pointTemp = oricloudMove.get_vCoord(pointId);
		const Eigen::Vector3f& normalTemp = oricloudMove.get_vNrv(pointId);
		weight = cloudMoveWeight[pointId];
		if (pointTemp(2) > Ad_F_EPS && normalTemp.norm() > Ad_F_EPS && !pointTemp.hasNaN() && !normalTemp.hasNaN() && !isnan(weight))
		{
			_cloudMoveVaildIdRecord.push_back(pointId);
		}
	}
	vaildNumMove = _cloudMoveVaildIdRecord.size();
}

void IcpBaseOnCam::compact_movecloud(const CloudWithWeight& oriCloudMove, int& validNumMove, int& fixValidNum)
{
	///<计算定点云重心
	const PointImage& cloudFixCopy = *_cloudFixCopy;
	int fixResolution = cloudFixCopy.get_vn();
	_fixCloudVaildMap.assign(fixResolution, 0);
	fixValidNum = 0; _focuseFixCloud.setZero();
	for (int pointId = 0; pointId < fixResolution; ++pointId)
	{
		const Eigen::Vector3f& pointTemp = cloudFixCopy.get_vCoord(pointId);
		const Eigen::Vector3f& normalTemp = cloudFixCopy.get_vNrv(pointId);
		if (pointTemp(2) < Ad_F_EPS || normalTemp.norm() < Ad_F_EPS || pointTemp.hasNaN() || normalTemp.hasNaN())
		{
			continue;
		}
		_fixCloudVaildMap[pointId] = 1;
		++fixValidNum;
		_focuseFixCloud += pointTemp.cast<double>();
	}
	_focuseFixCloud /= double(fixValidNum);

	///<数据归一化操作
	_scaleInver = 0;
	for (int pointId = 0; pointId < fixResolution; ++pointId)
	{
		if (!_fixCloudVaildMap[pointId])
		{
			continue;
		}
		const Eigen::Vector3f& pointTemp = cloudFixCopy.get_vCoord(pointId);
		_scaleInver += (_focuseFixCloud - pointTemp.cast<double>()).norm();
	}
	_scaleInver /= double(fixValidNum /** sqrt(3.0)*/);
	_scale = 1 / _scaleInver;///<尺度归一化到点（1 , 1 , 1）

	///<压缩动点，并且统计定点个数
	validNumMove = 0;
	int resolution = oriCloudMove.get_vn();  double weight(0);
	const std::vector<float>& cloudMoveWeight = oriCloudMove.get_vWeights();
	_cloudMoveVaildIdRecord.clear(); _cloudMoveVaildIdRecord.reserve(resolution);
	for (int pointId = 0; pointId < resolution; ++pointId)
	{
		const Eigen::Vector3f& pointTemp = oriCloudMove.get_vCoord(pointId);
		const Eigen::Vector3f& normalTemp = oriCloudMove.get_vNrv(pointId);
		weight = cloudMoveWeight[pointId];
		if (fabsf(pointTemp(2)) > Ad_F_EPS && normalTemp.norm() > Ad_F_EPS && !pointTemp.hasNaN() && !normalTemp.hasNaN() && !isnan(weight))
		{
			_cloudMoveVaildIdRecord.push_back(pointId);
		}
	}
	validNumMove = _cloudMoveVaildIdRecord.size();
}

void IcpBaseOnCam::debug_outpu_data(const int picNum, const int interId, const std::string& outputPath, const int vaildNumMove)
{
	output_corr_point(picNum, interId, outputPath);
	char t[512];
	std::string path;
	const PointImage& cloudFixCopy = *_cloudFixCopy;
	if (!interId)
	{
		sprintf(t, "fixCloud_Icp_%d.txt", picNum);
		path = outputPath + t;
		std::ofstream output; output.open(path.c_str());
		int fixNum = _fixCloudVaildMap.size();
		for (int pointId = 0; pointId < fixNum; ++pointId)
		{
			if (!_fixCloudVaildMap[pointId])
			{
				continue;
			}
			const Eigen::Vector3f& pointTemp = cloudFixCopy.get_vCoord(pointId);
			const Eigen::Vector3f& normalTemp = cloudFixCopy.get_vNrv(pointId);
			output << pointTemp(0) << "\t" << pointTemp(1) << "\t" << pointTemp(2) << "\t" << normalTemp(0) << "\t" << normalTemp(1) << "\t" << normalTemp(2) << std::endl;
		}output.close();
	}

	const PointImage& cloudMoveCopy = *_cloudMoveCopy;
	sprintf(t, "moveCloud_Icp_%d_%d.txt", picNum, interId);
	path = outputPath + t;
	int cloudId;
	std::ofstream output; output.open(path.c_str());
	for (int pointId = 0; pointId < vaildNumMove; ++pointId)
	{
		cloudId = _cloudMoveVaildIdRecord[pointId];
		Eigen::Vector3f pointTemp = _rtIterNow * cloudMoveCopy.get_vCoord(cloudId);
		output << pointTemp(0) << "\t" << pointTemp(1) << "\t" << pointTemp(2) << "\t" << cloudMoveCopy.get_vWeight(cloudId) << std::endl;
	} output.close();
}


bool IcpBaseOnCam::prepare_for_next_inter(const float residualLimit)
{
	//SCOPE_LOG_WITHOUT_CHECK_MEM_TRACE("prepare_for_next_inter");
	getmat_parallel(residualLimit);///<计算AX=B矩阵
	if (_covMat.isZero() || _covMatT.isZero() ||
		_covMat.hasNaN() || _covMatT.hasNaN())
	{
		//LOG(err) << "_covMat.isZero() || _covMatT.isZero() || _covMat.hasNaN() || _covMatT.hasNaN()";
		return false;
	}
	//计算矩阵
	float det = _covMat.determinant();
	if (isnan(det) /*|| fabs(det) < 1*/) //abs(det) < 1可用于平面检测
	{
		//LOG(err) << "Icp False covMat.determinant() is too small ";
		return false;
	}
	//计算该次迭代得到的rt
	get_iterRT();///<计算_rtIter		
	return true;
}

bool IcpBaseOnCam::prepare_for_next_inter(const CloudWithWeight* cloudMove, const float residualLimit)
{
	//<计算AX=B矩阵
	_covMat.setZero(); _covMatT.setZero();
	auto fun = [&](size_t pn)
		{
			Eigen::Matrix<double, 6, 1> covMatBThread;   covMatBThread.setZero();
			Eigen::Matrix<double, 6, 6> covMatThread;  covMatThread.setZero();
			getmat_tbb(cloudMove, pn, residualLimit, covMatBThread, covMatThread);
			_covMatT += covMatBThread;
			_covMat += covMatThread;
		};
	cycle_auto_block_max_thread(0, _correspondNum, _codeNumSet, fun);

	//计算矩阵
	float det = _covMat.determinant();
	if (isnan(det) /*|| fabs(det) < 1*/) //abs(det) < 1可用于平面检测
	{
		//LOG(err) << "Icp False covMat.determinant() is too small ";
		return false;
	}
	//计算该次迭代得到的rt
	get_iterRT();///<计算_rtIter		
	return true;
}

bool IcpBaseOnCam::prepare_for_next_inter(const float residualLimit, const float disFactor)
{
	getmat_with_penalty_parallel(residualLimit, disFactor);///<计算AX=B矩阵
	//计算矩阵
	float det = _covMat.determinant();
	if (isnan(det) /*|| fabs(det) < 1*/) //abs(det) < 1可用于平面检测
	{
		//LOG(err) << "Icp False covMat.determinant() is too small ";
		return false;
	}
	//计算该次迭代得到的rt
	get_iterRT();///<计算_rtIter		
	return true;
}

float IcpBaseOnCam::get_residual()
{
	return _residual;
}

bool IcpBaseOnCam::get_isStable_icp()
{
	return _isStable;
}

void IcpBaseOnCam::set_icpStableThreadhold(const float stableThreadhold)
{
	_stableThreadhold = stableThreadhold;
}

const float IcpBaseOnCam::get_Stable_Threadhold()
{
	return _stableThreadhold;
}

RetVal IcpBaseOnCam::realTimeIcp(const PointImage& cloudFixed, const PointImage& cloudMove, RigidMatrix& rtReslut, const RigidMatrix& oriTrack, const int picNum, const bool isCheckAllPoint)
{
	if (!_isIniSuccess)
	{
		std::cout << "ini fail because icpDis(1)<icpDis(0) || icpAng(1) < icpAng(0)|| iterNum <= 0 || (iterNum - iterNumFixed) <= 3" << std::endl;
		return RetVal_RUNNING_ERROR;
	}
	if (!cloudFixed.is_enable_vNormal() || !cloudMove.is_enable_vNormal() || !cloudMove.is_enable_vWeight())
	{
		std::cout << "!cloudFixed.is_enable_vNormal() || !cloudMove.is_enable_vNormal()|| !cloudMove.is_enable_vWeight()" << std::endl;
		return RetVal_ILLEGAL_INPUT;
	}
	int resolution = cloudMove.get_image_width() * cloudMove.get_image_height();
	///<对应点统计记录
	//CQueryPerformance timeCount;///<计时变量
	//timeCount.reset();
	_cloudCorr.resize(resolution);
	_disCorrespond.assign(resolution, 0);///<对应点误差统计记录
	int vaildNumFixed(0), vaildNumMove(0);///<统计参考面和动点面片中有效点个数

	_cloudFixCopy = &cloudFixed;///<对固定点进行拷贝，减少后续函数参数
	_cloudMoveCopy = &cloudMove;///<对固动点进行拷贝，减少后续函数参数
	///<在这种利用相机平面找对应点的算法中不用考虑动点的法向，应为相机位置相反的两帧率不会去拼接，把定点和动点都移动到重心坐标处
	compact_movecloud(cloudMove, vaildNumMove, vaildNumFixed);///<压缩动点，包括有效点的权重,计算定点重心， 计算定点有效位置参考

	///<迭代大循
	_rtIter.set_identity();///<当下两帧点运行结果
	int wrostThanBeforeNum(0);///<记录ICP迭代结果比之前结果更差的次数如果连续三次迭代结果变差则表示收敛
	_correspondNum = 0; ///<记录找到的对应点个数
	float disAvg(0); ///<记录当前迭代平均误差
	float disAVGPre(1e6);///<记录之前最小的平均误差
	float disMin(1e6);///<用于残差最小的值
	float debugId(0);
	/////<变换初始化
	_rtIterNow = oriTrack;///<因为之前迭代给出的rt是在以光心为原点的坐标系之下变换，现在坐标系发生了变化，所以这个rt也要跟着变化
	///<调试参数
	_isDebug = 0;
	bool isOutputTime(0);
	int debugPicId = 1e6;
	///<调试参数
	if (isOutputTime)
	{
		//timeCount.print_spend_time("data prepare cost ");
	}

	_isStable = true;
	_corrPoint.setZero();
	float residualLimit(0);///<用于参与矩阵计算的对应点之间距离阈值

	for (int iterId(0); iterId < _iterNum; ++iterId)
	{
		if (iterId < _iterNumFixed)
		{
			_sampleRata = _spacksampleRata;
		}
		else
		{
			if (iterId > _iterNumFixed)
			{
				disAVGPre = disAvg;
			}
			_sampleRata = 1;
		}
		//查找对应点
		//timeCount.reset();

		{///<查找对应点
			find_correspond_parallel(iterId, residualLimit, disAvg);
		}///<查找对应点
		if (iterId == 0)
		{
			_firstIterationCorrespondenceCount = _correspondNum;
		}

		if (fabs(disAvg) < 1e-6)
		{
			std::cout << "Error!!!! icp failed because average distance = 0" << std::endl;
			//FLOG_INFO("Error!!!! icp failed because average distance = 0");
			return RetVal_ILLEGAL_INPUT;
		}
		if (isOutputTime)
		{
			//timeCount.print_spend_time("find_correspond_parallel cost ");
		}

		if (_correspondNum <= 0)
		{
			printf("icp False correspondNum = 0 \n");
			//FLOG_INFO("Error!!!! icp False correspondNum = 0");
			_residual = 1e6;
			return RetVal_MULTIPLY_REGIONS;
		}

		if (_isDebug)
		{
			if (picNum == debugPicId)
			{
				debug_outpu_data(picNum, iterId, _outputPath, vaildNumMove);
			}
			std::cout << "correspondNum = " << _correspondNum << std::endl;
			std::cout << "disAvg = " << disAvg << std::endl;
			++debugId;
		}

		if (iterId < _iterNumFixed)
		{
			if (!prepare_for_next_inter(residualLimit))///<求取当前找到对应点计算得到的变换
			{
				_residual = 1e6;
				return RetVal_RUNNING_ERROR;
			}
			continue;
		}
		if (disAvg < disMin)
		{
			disMin = disAvg;
			_fineRtRecord = _rtIterNow;
			wrostThanBeforeNum = 0;
		}
		else
		{
			++wrostThanBeforeNum;
		}
		if (wrostThanBeforeNum == _converNum || iterId == _iterNum - 1 || (fabs(disAvg - disAVGPre) < 0.05 * disAVGPre && disAVGPre < _disAvgThread))
		{
			_corrPoint[0] = _correspondNum;
			_corrPoint[1] = _IcpRataRay(0) * vaildNumFixed;
			_corrPoint[2] = _IcpRataRay(1) * vaildNumMove;

			Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6> >solver(_covMat);
			Eigen::VectorXd evalsReal = solver.eigenvalues();
			float minEigenValue = evalsReal(0);
			for (int eigenId = 1; eigenId < 6; ++eigenId)
			{
				const double& value = evalsReal(eigenId);
				if (value > minEigenValue)
				{
					continue;
				}
				minEigenValue = value;
			}
			if (minEigenValue < _stableThreadhold)
			{
				_isStable = false;
				//FLOG_INFO("this is a unstable , icp may fail. %f < %f \n", minEigenValue, _stableThreadhold);
				//LOG(info) << "this is a unstable , icp may fail." << minEigenValue << " < " << _stableThreadhold;

				float ratio_0 = evalsReal(5) / evalsReal(0);
				float ratio_1 = evalsReal(5) / evalsReal(1);
				//LOG(info) << "MAX / Min ratio_0 = " << ratio_0 << "; ratio_1 =  " << ratio_1;
			}

			//timeCount.reset();
			_correspondNum = 0;
			float colorResidualAvg(0);
			error_correspond_detect_parallel(disAvg, colorResidualAvg, isCheckAllPoint);
			_residual = disAvg;

			if (isOutputTime)
			{
				//timeCount.print_spend_time("error_correspond_detect_parallel cost  ");
			}
			if (_isDebug)///<把距离大于阈值的点写出来，用于在Geomagic中显示，指导误差的大致分布
			{
				debugId = 0;
				if (picNum == debugPicId)
				{
					_rtIterNow = _fineRtRecord;
					debug_outpu_data(picNum, 100, _outputPath, vaildNumMove);
				}
				std::cout << "correspondNum = " << _correspondNum << std::endl;
				std::cout << "disAvg = " << disAvg << std::endl;
			}
			if (disAvg < _disAvgThread)
			{
				//LOG(trace) << "disAvg > _disAvgThread" << disAvg << " > " << _disAvgThread;
				if (_correspondNum > _corrPoint[1] && _correspondNum > _corrPoint[2])
				{
					///<用所有误差小于收敛阈值的点的总数作为两片点是否收敛的判断准则更加合理些
					rtReslut = _fineRtRecord;
					if (_isDebug)
					{
						std::cout << "iterId time = " << iterId << std::endl;
					}

					if (isSlippageAnalysis)
					{
						bool flag = slippage_analysis(rtReslut);
						if (!flag)
							return RetVal_RUNNING_ERROR;
					}

					{
						//LOG(trace) << "corrThresholdCloudFix = " << _corrPoint[1] << "; corrThresholdRaCloudMove = " << _corrPoint[2];
						//LOG(trace) << "_IcpRataRay(0) = " << _IcpRataRay(0) << "; _IcpRataRay(1) = " << _IcpRataRay(1);
						//LOG(trace) << "vaildCorrNum = " << _correspondNum;
					}

					return RetVal_OK;
				}
				else
				{
					//<< "_residual > _disAvgThread" << disAvg << " > " << _disAvgThread;
					//<< "icp False , vaildCorrNum too small!!!";
					//<< "corrThresholdCloudFix = " << _corrPoint[1] << "; corrThresholdRaCloudMove = " << _corrPoint[2];
					//<< "_IcpRataRay(0) = " << _IcpRataRay(0) << "; _IcpRataRay(1) = " << _IcpRataRay(1);
					//<< "vaildCorrNum = " << _correspondNum;
					_residual = disAvg;
					rtReslut = _fineRtRecord;
					return RetVal_MULTIPLY_REGIONS;
				}
			}
			else
			{
				//<< "icp False , because disAvg > disThread: " << disAvg << ">" << _disAvgThread;
				_residual = disAvg;
				rtReslut = _fineRtRecord;
				return RetVal_MULTIPLY_REGIONS;
			}

		}

		///<如果上一次迭代没有收敛，再准备下一次的迭代，免得重复计算
		//timeCount.reset();
		if (!prepare_for_next_inter(residualLimit))///<求取当前找到对应点计算得到的变换
		{
			_residual = 1e6;
			return RetVal_RUNNING_ERROR;
		}
		if (isOutputTime)
		{
			//timeCount.print_spend_time("prepare_for_next_inter cost  ");
		}
	}
	return RetVal_MULTIPLY_REGIONS;
}

RetVal IcpBaseOnCam::realTime_icp(const PointImage& cloudFixed, const CloudWithWeight& cloudMove, RigidMatrix& rtResult,
	const RigidMatrix& oriTrack, const int pciNum, const bool isCheckAllPoint)
{
	//"RealTime ICP"
	if (!_isIniSuccess)
	{
		//<< "ini fail because icpDis(1)<icpDis(0) || icpAng(1) < icpAng(0)|| iterNum <= 0 || (iterNum - iterNumFixed) <= 3";
		return RetVal_RUNNING_ERROR;
	}
	if (!cloudFixed.is_enable_vNormal() || !cloudMove.is_enable_vNormal() || !cloudMove.is_enable_vWeight())
	{
		//<< "!cloudFixed.is_enable_vNormal() || !cloudMove.is_enable_vNormal()|| !cloudMove.is_enable_vWeight()";
		return RetVal_ILLEGAL_INPUT;
	}
	int resolution = cloudMove.get_vn();

	///<对应点统计记录
	_cloudCorr.resize(resolution);
	_disCorrespond.assign(resolution, 0);///<对应点误差统计记录
	int validNumFixed(0), validNumMove(0);///<统计参考面和动点面片中有效点个数
	_cloudFixCopy = &cloudFixed;///<对固定点进行拷贝，减少后续函数参数
	compact_movecloud(cloudMove, validNumMove, validNumFixed);

	///<迭代大循
	_rtIter.set_identity();///<当下两帧点运行结果
	int wrostThanBeforeNum(0);///<记录ICP迭代结果比之前结果更差的次数如果连续三次迭代结果变差则表示收敛
	_correspondNum = 0; ///<记录找到的对应点个数
	float disAvg(0); ///<记录当前迭代平均误差
	float disAVGPre(1e6);///<记录之前最小的平均误差
	float disMin(1e6);///<用于残差最小的值
	float debugId(0);
	/////<变换初始化
	_rtIterNow = oriTrack;///<因为之前迭代给出的rt是在以光心为原点的坐标系之下变换，现在坐标系发生了变化，所以这个rt也要跟着变化
	_isStable = true;
	_corrPoint.setZero();
	float residualLimit(0);///<用于参与矩阵计算的对应点之间距离阈值

	for (int iterId(0); iterId < _iterNum; ++iterId)
	{
		if (iterId < _iterNumFixed)
		{
			_sampleRata = _spacksampleRata;
		}
		else
		{
			if (iterId > _iterNumFixed)
			{
				disAVGPre = disAvg;
			}
			_sampleRata = 1;
		}

		find_correspond_parallel(iterId, residualLimit, disAvg, &cloudMove);
		if (fabs(disAvg) < Ad_F_EPS)
		{
			//<< "Error!!!! icp failed because average distance = 0";
			_residual = 1e6;
			return RetVal_ILLEGAL_INPUT;
		}
		if (_correspondNum <= 0)
		{
			//<< "Error!!!! icp failed because correspondNum = 0";
			_residual = 1e6;
			return RetVal_ILLEGAL_INPUT;
		}

		if (iterId < _iterNumFixed)
		{
			if (!prepare_for_next_inter(&cloudMove, residualLimit))///<求取当前找到对应点计算得到的变换
			{
				_residual = 1e6;
				return RetVal_RUNNING_ERROR;
			}
			continue;
		}
		if (disAvg < disMin)
		{
			disMin = disAvg;
			_fineRtRecord = _rtIterNow;
			wrostThanBeforeNum = 0;
		}
		else
		{
			++wrostThanBeforeNum;
		}
		if (wrostThanBeforeNum == _converNum || iterId == _iterNum - 1 || (fabs(disAvg - disAVGPre) < 0.05 * disAVGPre && disAVGPre < _disAvgThread))
		{
			_corrPoint[0] = _correspondNum;
			_corrPoint[1] = _IcpRataRay(0) * validNumFixed;
			_corrPoint[2] = _IcpRataRay(1) * validNumMove;

			//注：当前的固定帧不准，直接算残差偏差较大
			/*_correspondNum = 0;
			float colorResidualAvg(0);
			error_correspond_detect_parallel(disAvg, colorResidualAvg, isCheckAllPoint, &cloudMove);*/
			_residual = disAvg;

			if (disAvg < _disAvgThread)
			{
				if (/*_correspondNum > _corrPoint[1] && _correspondNum > _corrPoint[2]*/1)
				{
					///<用所有误差小于收敛阈值的点的总数作为两片点是否收敛的判断准则更加合理些
					rtResult = _fineRtRecord;

					if (isSlippageAnalysis)
					{
						bool flag = slippage_analysis(rtResult);
						if (!flag)
							return RetVal_RUNNING_ERROR;
					}
					return RetVal_OK;
				}
				else
				{
					//<< "icp False , vaildCorrNum too small ";
					//<< "corrThresholdCloudFix = " << _corrPoint[1] << "  corrThresholdRaCloudMove = " << _corrPoint[2];
					//<< "_IcpRataRay(0) = " << _IcpRataRay(0) << "  _IcpRataRay(1) = " << _IcpRataRay(1);
					//<< "vaildCorrNum = " << _correspondNum;
					_residual = disAvg;
					return RetVal_MULTIPLY_REGIONS;
				}
			}
			else
			{

				//"icp False , because disAvg > disThread\n";
				//"disAvg = " << disAvg << "  disThread = " << _disAvgThread;
				_residual = disAvg;
				rtResult = _fineRtRecord;
				return RetVal_MULTIPLY_REGIONS;
			}
		}

		//<如果上一次迭代没有收敛，再准备下一次的迭代
		if (!prepare_for_next_inter(&cloudMove, residualLimit))///<求取当前找到对应点计算得到的变换
		{
			_residual = 1e6;
			return RetVal_RUNNING_ERROR;
		}
	}
	return RetVal_FINISHED;
}

RetVal IcpBaseOnCam::run_one_icp(const int interNum, const RigidMatrix& oriTrack, RigidMatrix& rtReslut, float& avgDis)
{
	//"Run one icp"
	int validNum = _cloudMoveCopy->get_vn();
	std::vector<Eigen::Vector2i> cloudCorr;  cloudCorr.reserve(validNum);///<记录对应点ID（0）为定点ID，（1）为动点ID
	std::vector<float>disCorrespond; disCorrespond.reserve(validNum);
	std::vector<float>pointWeight; pointWeight.reserve(validNum);
	rtReslut = oriTrack;
	int corrNum(0);

	float disMin(1e6);
	RigidMatrix fineRt;
	int wrostThanBeforeNum(0);
	float disAvgPre(1e6);

	RigidMatrix rtRestltTemp = oriTrack;

	for (int interId = 0; interId < interNum; ++interId)
	{

		find_correspond(rtReslut, _iterDIsAndThread[interId], disCorrespond, cloudCorr, pointWeight);
		corrNum = int(cloudCorr.size());
		if (corrNum <= 0)
		{
			rtReslut.set_identity();
			avgDis = 1e6;
			return RetVal_RUNNING_ERROR;
		}
		get_mat(cloudCorr, rtReslut, disCorrespond, pointWeight, _icpDelRata[interId]);


		avgDis = 0;
		count_residual(rtReslut, _iterDIsAndThread.back(), corrNum, avgDis);
		avgDis /= float(corrNum);

		if (avgDis < disMin)
		{
			disMin = avgDis;
			fineRt = rtReslut;
			wrostThanBeforeNum = 0;
		}
		else
		{
			++wrostThanBeforeNum;
		}

		if (wrostThanBeforeNum == _converNum || interId == interNum || (fabs(avgDis - disAvgPre) < 0.05 * disAvgPre && avgDis < _disAvgThread))
		{
			avgDis = disMin;
			rtReslut = fineRt;
			//"ICP Result avgDis is " << avgDis;
			return RetVal_OK;
		}
		disAvgPre = avgDis;
	}
	avgDis = disMin;
	rtReslut = fineRt;
	//"ICP Result avgDis is " << avgDis;
	return RetVal_OK;
}

bool IcpBaseOnCam::slippage_analysis(const RigidMatrix& rtResult, const bool isFeatureAlign)
{
	//"slippage_analysis"
	const Eigen::Vector3d& translationVec = rtResult.get_translation();
	float linespeed = sqrt(translationVec[0] * translationVec[0] + translationVec[1] * translationVec[1] +
		translationVec[2] * translationVec[2]);

	bool isOverSpeed = false;
	if (linespeed > _speedRatioforSlip[0])
	{
		isOverSpeed = true;
	}
	//旋转矩阵转换欧拉角
	if (!isOverSpeed)
	{
		const Eigen::Vector3d eulrer = rtResult.get_rotation().eulerAngles(0, 1, 2);
		if (fabs(eulrer[0]) > _speedRatioforSlip[1] || fabs(eulrer[1]) > _speedRatioforSlip[1] || fabs(eulrer[2]) > _speedRatioforSlip[1])
		{
			isOverSpeed = true;
		}
	}

	if (isOverSpeed || isFeatureAlign)
	{
		if (_covMat.isZero())
			return false;
		Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6> >solver(_covMat);
		Eigen::VectorXd evalsReal = solver.eigenvalues();
		if (evalsReal.isZero() || evalsReal.hasNaN())
			return false;

		float ratio_0 = evalsReal(5) / evalsReal(0);
		float ratio_1 = evalsReal(5) / evalsReal(1);

		//<< "slippage_analysis, ratio_0 = " << ratio_0 << " ratio_1 = " << ratio_1;

		if (ratio_0 > _slippageRatio(0) || ratio_1 > _slippageRatio(1))
		{
			//<< "slippage_analysis failed, ratio_0 = " << ratio_0 << " > " << _slippageRatio(0)
				//<< " ratio_1 = " << ratio_1 << " > " << _slippageRatio(1);
			return false;
		}
	}

	return true;
}

void IcpBaseOnCam::set_slippage_ratio(const Eigen::Vector2f slipRatio)
{
	_slippageRatio = slipRatio;
}

void IcpBaseOnCam::set_speed_for_slip_ratio(const Eigen::Vector2f slipRatio)
{
	_speedRatioforSlip = slipRatio;
}

RetVal IcpBaseOnCam::realTimeIcp(const PointImage& cloudFixed, const PointImage& cloudMove, RigidMatrix& rtReslut,
	const RigidMatrix& oriTrack, const int picNum, std::vector<Eigen::Vector3f>& deletePoint, const bool isCheckAllPoint)
{
	if (!_isIniSuccess)
	{
		std::cout << "ini fail because icpDis(1)<icpDis(0) || icpAng(1) < icpAng(0)|| iterNum <= 0 || (iterNum - iterNumFixed) <= 3" << std::endl;
		return RetVal_RUNNING_ERROR;
	}
	if (!cloudFixed.is_enable_vNormal() || !cloudMove.is_enable_vNormal() || !cloudMove.is_enable_vWeight())
	{
		std::cout << "!cloudFixed.is_enable_vNormal() || !cloudMove.is_enable_vNormal()|| !cloudMove.is_enable_vWeight()" << std::endl;
		return RetVal_ILLEGAL_INPUT;
	}
	int resolution = cloudMove.get_image_width() * cloudMove.get_image_height();
	///<对应点统计记录
	//CQueryPerformance timeCount;///<计时变量
	//timeCount.reset();
	_cloudCorr.resize(resolution);
	_disCorrespond.assign(resolution, 0);///<对应点误差统计记录
	int vaildNumFixed(0), vaildNumMove(0);///<统计参考面和动点面片中有效点个数

	_cloudFixCopy = &cloudFixed;///<对固定点进行拷贝，减少后续函数参数
	_cloudMoveCopy = &cloudMove;///<对固动点进行拷贝，减少后续函数参数
	///<在这种利用相机平面找对应点的算法中不用考虑动点的法向，应为相机位置相反的两帧率不会去拼接，把定点和动点都移动到重心坐标处
	compact_movecloud(cloudMove, vaildNumMove, vaildNumFixed);///<压缩动点，包括有效点的权重,计算定点重心， 计算定点有效位置参考

	///<迭代大循
	_rtIter.set_identity();///<当下两帧点运行结果
	int wrostThanBeforeNum(0);///<记录ICP迭代结果比之前结果更差的次数如果连续三次迭代结果变差则表示收敛
	_correspondNum = 0; ///<记录找到的对应点个数
	float disAvg(0); ///<记录当前迭代平均误差
	float disAVGPre(1e6);///<记录之前最小的平均误差
	float disMin(1e6);///<用于残差最小的值
	float debugId(0);
	/////<变换初始化
	_rtIterNow = oriTrack;///<因为之前迭代给出的rt是在以光心为原点的坐标系之下变换，现在坐标系发生了变化，所以这个rt也要跟着变化
	///<调试参数
	_isDebug = 0;
	bool isOutputTime(0);
	int debugPicId = 1e6;
	_isStable = true;
	_corrPoint.setZero();
	float residualLimit(0);///<用于参与矩阵计算的对应点之间距离阈值
	///<调试参数
	if (isOutputTime)
	{
		//timeCount.print_spend_time("data prepare cost ");
	}

	for (int iterId(0); iterId < _iterNum; ++iterId)
	{
		if (iterId < _iterNumFixed)
		{
			_sampleRata = _spacksampleRata;
		}
		else
		{
			if (iterId > _iterNumFixed)
			{
				disAVGPre = disAvg;
			}
			_sampleRata = 1;
		}
		//查找对应点
		//timeCount.reset();

		{///<查找对应点
			find_correspond_parallel(iterId, residualLimit, disAvg);
		}///<查找对应点

		if (fabs(disAvg) < 1e-6)
		{
			std::cout << "Error!!!! icp failed because average distance = 0" << std::endl;
			//FLOG_INFO("Error!!!! icp failed because average distance = 0");
			return RetVal_ILLEGAL_INPUT;
		}
		if (isOutputTime)
		{
			//timeCount.print_spend_time("find_correspond_parallel cost ");
		}

		if (_correspondNum <= 0)
		{
			printf("icp False correspondNum = 0 \n");
			//FLOG_INFO("Error!!!! icp False correspondNum = 0");
			_residual = 1e6;
			return RetVal_MULTIPLY_REGIONS;
		}

		if (_isDebug)
		{
			if (picNum == debugPicId)
			{
				debug_outpu_data(picNum, iterId, _outputPath, vaildNumMove);
			}
			std::cout << "correspondNum = " << _correspondNum << std::endl;
			std::cout << "disAvg = " << disAvg << std::endl;
			++debugId;
		}

		if (iterId < _iterNumFixed)
		{
			if (!prepare_for_next_inter(residualLimit))///<求取当前找到对应点计算得到的变换
			{
				_residual = 1e6;
				return RetVal_RUNNING_ERROR;
			}
			continue;
		}
		if (disAvg < disMin)
		{
			disMin = disAvg;
			_fineRtRecord = _rtIterNow;
			wrostThanBeforeNum = 0;
		}
		else
		{
			++wrostThanBeforeNum;
		}
		if (wrostThanBeforeNum == _converNum || iterId == _iterNum - 1 || (fabs(disAvg - disAVGPre) < 0.05 * disAVGPre && disAVGPre < _disAvgThread))
		{
			_corrPoint[0] = _correspondNum;
			_corrPoint[1] = _IcpRataRay(0) * vaildNumFixed;
			_corrPoint[2] = _IcpRataRay(1) * vaildNumMove;

			Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6> >solver(_covMat);
			Eigen::VectorXd evalsReal = solver.eigenvalues();
			float minEigenValue = evalsReal(0);
			for (int eigenId = 1; eigenId < 6; ++eigenId)
			{
				const double& value = evalsReal(eigenId);
				if (value > minEigenValue)
				{
					continue;
				}
				minEigenValue = value;
			}
			if (minEigenValue < _stableThreadhold)
			{
				_isStable = false;
				//FLOG_INFO("this is a unstable , icp may fail. %f < %f \n", minEigenValue, _stableThreadhold);
				printf("this is a unstable , icp may fail. %f < %f \n", minEigenValue, _stableThreadhold);
			}

			//timeCount.reset();
			_correspondNum = 0;
			float colorResidualAvg(0);
			error_correspond_detect_parallel(disAvg, colorResidualAvg, isCheckAllPoint);
			_residual = disAvg;

			if (isOutputTime)
			{
				//timeCount.print_spend_time("error_correspond_detect_parallel cost  ");
			}
			if (_isDebug)///<把距离大于阈值的点写出来，用于在Geomagic中显示，指导误差的大致分布
			{
				debugId = 0;
				if (picNum == debugPicId)
				{
					_rtIterNow = _fineRtRecord;
					debug_outpu_data(picNum, 100, _outputPath, vaildNumMove);
				}
				std::cout << "correspondNum = " << _correspondNum << std::endl;
				std::cout << "disAvg = " << disAvg << std::endl;
			}
			if (disAvg < _disAvgThread)
			{
				//cout << "disAvg = " << disAvg << endl;
				if (_correspondNum > _corrPoint[1] && _correspondNum > _corrPoint[2])
				{
					///<用所有误差小于收敛阈值的点的总数作为两片点是否收敛的判断准则更加合理些
					rtReslut = _fineRtRecord;
					if (_isDebug)
					{
						std::cout << "iterId time = " << iterId << std::endl;
					}

					bool flag = slippage_analysis(rtReslut);
					if (flag)
					{
						//检测删点
						tbb::concurrent_vector<Eigen::Vector2i> deletePair;
						noise_correspond_point_detect_parallel(deletePair);
						for (auto& pair : deletePair)
						{
							deletePoint.push_back(_cloudFixCopy->get_vCoord(pair[0]));
							deletePoint.push_back(_cloudMoveCopy->get_vCoord(pair[1]));
						}
						return RetVal_OK;
					}
					else
						return RetVal_RUNNING_ERROR;
				}
				else
				{
					/*FLOG_INFO("icp False , vaildCorrNum too small:");
					FLOG_INFO("corrThresholdCloudFix = %f    corrThresholdRaCloudMove = %f", _corrPoint[1], _corrPoint[2]);
					FLOG_INFO("_IcpRataRay(0) = %f     _IcpRataRay(1) = %f", _IcpRataRay(0), _IcpRataRay(1));
					FLOG_INFO("vaildCorrNum = %d", _correspondNum);*/

					printf("icp False , vaildCorrNum too small \n");
					printf("corrThresholdCloudFix = %f    corrThresholdRaCloudMove = %f \n", _corrPoint[1], _corrPoint[2]);
					printf("_IcpRataRay(0) = %f     _IcpRataRay(1) = %f  \n", _IcpRataRay(0), _IcpRataRay(1));
					printf("vaildCorrNum = %d \n", _correspondNum);
					_residual = disAvg;
					return RetVal_MULTIPLY_REGIONS;
				}
			}
			else
			{
				//FLOG_INFO("icp False , because disAvg > disThread");
				//FLOG_INFO("disAvg = %f   disThread = %f", disAvg, _disAvgThread);

				printf("icp False , because disAvg > disThread\n");
				printf("disAvg = %f   disThread = %f \n", disAvg, _disAvgThread);
				_residual = disAvg;
				rtReslut = _fineRtRecord;
				return RetVal_MULTIPLY_REGIONS;
			}

		}

		///<如果上一次迭代没有收敛，再准备下一次的迭代，免得重复计算
		//timeCount.reset();
		if (!prepare_for_next_inter(residualLimit))///<求取当前找到对应点计算得到的变换
		{
			_residual = 1e6;
			return RetVal_RUNNING_ERROR;
		}
		if (isOutputTime)
		{
			//timeCount.print_spend_time("prepare_for_next_inter cost  ");
		}
	}
	return RetVal_MULTIPLY_REGIONS;
}

bool IcpBaseOnCam::track_result_posture_analysis(const PointImage& cloudFixed, const PointImage& cloudMove,
	const RigidMatrix& rtResult, const std::vector<Eigen::Vector4i>& corrPointInfo)
{
	//CQueryPerformance timer;
	//timer.reset();
	auto write_map = [&](const std::string filename, const Eigen::MatrixXi& map)
		{
			std::ofstream writer(filename);
			for (size_t y = 0; y < map.rows(); ++y)
			{
				for (size_t x = 0; x < map.cols(); ++x)
				{
					if (map(y, x) == 1)
						writer << 1 << "\t";
					else
						writer << 0 << "\t";
				}
				writer << std::endl;
			}
			writer.close();
		};

	Eigen::MatrixXi resDisMap, resDisMapSwelled, resDisMapErode;
	resDisMap.resize(cloudFixed.get_image_height(), cloudFixed.get_image_width());
	resDisMap.setConstant(1);
	float binaryThre = 0.1;
	const int imageWidth = cloudMove.get_image_width();
	const int imageHeight = cloudMove.get_image_width();
	for (const auto& info : corrPointInfo)
	{
		const float dis = (cloudMove.get_vCoord(info[0]) -
			cloudFixed.get_vCoord(info[1])).dot(cloudFixed.get_vNrv(info[1]));
		const int y = int(info[0] / imageWidth);
		const int x = info[0] - imageWidth * y;
		if (dis > 1e-6)
			resDisMap(y, x) = 1;
		else
			resDisMap(y, x) = -1;
	}
	resDisMapSwelled = resDisMap;
	///膨胀残差map
	int swellRange = 1;

	for (size_t indexY = swellRange; indexY < imageHeight - swellRange; ++indexY)
		for (size_t indexX = swellRange; indexX < imageWidth - swellRange; ++indexX)
		{
			if (resDisMap(indexY, indexX) == 1)
			{
				for (int swellradiusY = -1 * swellRange; swellradiusY <= swellRange; swellradiusY++)
				{
					for (int swellradiusX = -1 * swellRange; swellradiusX <= swellRange; swellradiusX++)
					{
						resDisMapSwelled(indexY + swellradiusY, indexX + swellradiusX) = 1;
					}
				}
			}
		}

	///腐蚀膨胀后的map
	resDisMapErode = resDisMapSwelled;
	for (size_t indexY = swellRange; indexY < imageHeight - swellRange; ++indexY)
		for (size_t indexX = swellRange; indexX < imageWidth - swellRange; ++indexX)
		{
			if (resDisMapSwelled(indexY, indexX) == -1)
			{
				for (int swellradiusY = -1 * swellRange; swellradiusY <= swellRange; swellradiusY++)
				{
					for (int swellradiusX = -1 * swellRange; swellradiusX <= swellRange; swellradiusX++)
					{
						resDisMapErode(indexY + swellradiusY, indexX + swellradiusX) = -1;
					}
				}
			}
		}
	int sumValue = 0;
	for (const auto& info : corrPointInfo)
	{
		const int y = int(info[0] / imageWidth);
		const int x = info[0] - imageWidth * y;
		if (resDisMap(y, x) != resDisMapErode(y, x))
			sumValue++;
	}
	//writer << float(sumValue) / float(corrPointInfo.size()) << "\t" << timer.microsecond() << endl;
	if (sumValue < corrPointInfo.size() * 0.4)
		return false;
	return true;
}

RetVal IcpBaseOnCam::realTime_icp_and_check(const PointImage& cloudFixed, const PointImage& cloudMove, RigidMatrix& rtReslut, const RigidMatrix& oriTrack, const int picNum,
	const Eigen::Vector2f& boxDepth, const bool isCheckAllPoint, const bool isUseBoxDepth, const bool isFeatureAline)
{
	if (isUseBoxDepth)
	{
		if (boxDepth(1) < 0 || boxDepth(1) < boxDepth(0))
		{
			//"If use box depth,please set the boxDepth correctly!!!";
			return RetVal_ILLEGAL_INPUT;
		}
		PointImage isUseBoxCloudMove = cloudMove;
		int movePointNum = isUseBoxCloudMove.get_vn();

		Eigen::Vector3f zero; zero.setZero();
		for (size_t pointIndex = 0; pointIndex < movePointNum; ++pointIndex)
		{
			const Eigen::Vector3f& coordTemp = isUseBoxCloudMove.get_vCoord(pointIndex);
			if (coordTemp(2) < 1e-6) continue;
			if (coordTemp(2) < boxDepth(0) || coordTemp(2) > boxDepth(1))
			{
				isUseBoxCloudMove.set_vCoord(pointIndex, zero);
				isUseBoxCloudMove.set_vNrv(pointIndex, zero);
			}
		}

		if (realTime_icp_teeth(cloudFixed, isUseBoxCloudMove, rtReslut, oriTrack, picNum, isCheckAllPoint, true) != RetVal_OK)
			return RetVal_MULTIPLY_REGIONS;
	}
	else
	{
		if (realTime_icp_teeth(cloudFixed, cloudMove, rtReslut, oriTrack, picNum, isCheckAllPoint, true) != RetVal_OK)
			return RetVal_MULTIPLY_REGIONS;
	}

	return check_overlap_rate_and_Stable_after_icp(cloudFixed, cloudMove, rtReslut, isCheckAllPoint, isFeatureAline);
}

RetVal  IcpBaseOnCam::check_overlap_rate_and_Stable_after_icp(const PointImage& cloudFixed, const PointImage& cloudMove, const RigidMatrix& rtResult,
	const bool isCheckAllPoint, const bool isFeatureAline, const bool isRecomputerCorr)
{
	_cloudFixCopy = &cloudFixed;
	_cloudMoveCopy = &cloudMove;
	int vaildNumFixed(0), vaildNumMove(0);///<统计参考面和动点面片中有效点个数
	compact_movecloud(cloudMove, vaildNumMove, vaildNumFixed);///<压缩动点，包括有效点的权重,计算定点重心， 计算定点有效位置参考

	if (isRecomputerCorr)
	{
		int resolution = cloudMove.get_image_width() * cloudMove.get_image_height();
		///<对应点统计记录
		_cloudCorr.resize(resolution);
		_disCorrespond.assign(resolution, 0);///<对应点误差统计记录
		_correspondNum = 0;
		float residualLimit(0);
		float disAvg(0);
		find_correspond_sparse_parallel(*_cloudFixCopy, _fixCloudVaildMap, *_cloudMoveCopy,
			_cloudMoveVaildIdRecord, _rtIterNow, _cloudFixCopy->get_camPar(),
			Eigen::Vector2f(_cloudFixCopy->get_viewRadialX(), _cloudFixCopy->get_viewRadialY()),
			Eigen::Vector2i(_cloudFixCopy->get_image_width(), _cloudFixCopy->get_image_height()),
			_iterDIsAndThread.back(), _icpDelRata.back(), 1, _codeNumSet, _correspondNum,
			residualLimit, disAvg, _disCorrespond, _cloudCorr);

		getmat_parallel(residualLimit);
	}

	//控制错误匹配对的比例
	//int count = count_if(_disCorrespond.begin(), _disCorrespond.end(), [](const float dis)->bool {return dis > 1.0f; });
	////"Correspond count is " << _correspondNum << "  dis > 1.f, count =  " << count << " ratio is " << (float)count / (float)_correspondNum;

	_corrPoint[0] = _correspondNum;
	_corrPoint[1] = _IcpRataRay(0) * vaildNumFixed;
	_corrPoint[2] = _IcpRataRay(1) * vaildNumMove;
	// cout << "！！！！！！！！！！vaildNumFixed="<<vaildNumFixed<<"; vaildNumMove=" << vaildNumMove << endl;

	if (_correspondNum <= _corrPoint[1] || _correspondNum <= _corrPoint[2])
	{
		//<< "icp False , vaildCorrNum too small!!!";
		//<< "vaildNumFixed="<<vaildNumFixed<<"; vaildNumMove=" << vaildNumMove;
		//<< "corrThresholdCloudFix = " << _corrPoint[1] << "; corrThresholdRaCloudMove = " << _corrPoint[2];
		//<< "_IcpRataRay(0) = " << _IcpRataRay(0) << "; _IcpRataRay(1) = " << _IcpRataRay(1);
		//<< "vaildCorrNum = " << _correspondNum;
		//_residual = disAvg;
		_residual = 1e6; //如果重叠率不够，认为是不稳定的判定拼接失败；将其残值置为最大，即需要不再对该帧做其他操作。
		return RetVal_MULTIPLY_REGIONS;
	}

	{
		//"corrThresholdCloudFix = " << _corrPoint[1] << "; corrThresholdRaCloudMove = " << _corrPoint[2];
		//"_IcpRataRay(0) = " << _IcpRataRay(0) << "; _IcpRataRay(1) = " << _IcpRataRay(1);
		//"vaildCorrNum = " << _correspondNum;
	}

	//判断滑动稳定性
	Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6> >solver(_covMat);
	Eigen::VectorXd evalsReal = solver.eigenvalues();

	float ratio_0 = evalsReal(5) / evalsReal(0);
	float ratio_1 = evalsReal(5) / evalsReal(1);

	//"Stable ratio ratio_0 = " << ratio_0 << "  ratio_1 = " << ratio_1;

	if (ratio_0 > _stableRatioTH(0) || ratio_1 > _stableRatioTH(1))
	{
		if (isFeatureAline)
		{
			_isStable = false;
			//"This is a unstable , icp may fail. "
				//<< ratio_0 << ">" << _stableRatioTH(0) << " || " << ratio_1 << ">" << _stableRatioTH(1);
			return RetVal_MULTIPLY_REGIONS;
		}
		if (noise_check_when_unstable(cloudFixed, cloudMove, rtResult, true, true) != RetVal_OK)
		{
			_isStable = false;
			//"This is a unstable , icp may fail.
				//<< ratio_0 << ">" << _stableRatioTH(0) << " || " << ratio_1 << ">" << _stableRatioTH(1);
			return RetVal_MULTIPLY_REGIONS;
		}
	}

	return RetVal_OK;
}

void IcpBaseOnCam::find_bad_corr_point(const Cloud& corrPoint, const std::vector<float>& corrDis, const float disDelete
	, PointImage& fixFrame, PointImage& moveFrame, const RigidMatrix& rtRsult)
{
	int imageWidth = fixFrame.get_image_width();
	int imageHeight = moveFrame.get_image_height();
	int resolution = imageWidth * imageHeight;
	std::vector<int>picPlan; picPlan.resize(resolution, 0);
	int corrNum = corrDis.size();
	const CameraInParam& fixCamPar = fixFrame.get_camPar();
	Eigen::Vector2f imageIdXy = Eigen::Vector2f(0, 0);
	int deleteNumThre = 10;

	moveFrame.enable_vFlag(); fixFrame.enable_vFlag();
	for (int pointId = 0; pointId < resolution; ++pointId)
	{
		moveFrame.set_vDeleted(pointId, 0);
		fixFrame.set_vDeleted(pointId, 0);
	}

	///<把误差大于阈值的点都投影到像平面上，构建一个像平面
	for (int pointId = 0; pointId < corrNum; ++pointId)
	{
		if (corrDis[pointId] < disDelete)
		{
			continue;
		}
		const Eigen::Vector3f& pointTemp = corrPoint.get_vCoord(pointId);
		fixCamPar.point_to_image(pointTemp, imageIdXy);
		picPlan[int(imageIdXy(1)) * imageWidth + int(imageIdXy(0))] = pointId;


		//测试输出
		//if (0)
		//{
		//}
	}
	std::vector<int> isSelect; isSelect.resize(resolution, 0);
	///<把所有无效的点全部标记为已经选中
	for (int numId = 0; numId < resolution; ++numId)
	{
		if (picPlan[numId] < 1e-6)
		{
			isSelect[numId] = 1;
		}
	}
	int imageId = -1;
	int findRange = 2;
	std::vector<std::vector<int> >deleteSet;
	for (int imageH = 0; imageH < imageHeight; ++imageH)
	{
		for (int imageW = 0; imageW < imageWidth; ++imageW)
		{
			++imageId;
			if (isSelect[imageId])
			{
				continue;
			}
			isSelect[imageId] = true;
			std::vector<int>pointIdSet; pointIdSet.reserve(resolution);
			std::vector<int>resultId; resultId.reserve(resolution);
			pointIdSet.push_back(imageId);  resultId.push_back(picPlan[imageId]);
			int imageId(0), winY, winX, imageWId, imageHId, tempId;
			for (int i = 0; i < pointIdSet.size(); ++i)///<进行聚类，聚出几个岛来
			{
				imageId = pointIdSet[i];///<当前要计算的点的中心位置
				winY = imageId / imageWidth; winX = imageId - winY * imageWidth;///<当前点在图片上的位置ID

				for (int windowH = -findRange; windowH <= findRange; ++windowH)
				{
					for (int windowW = -findRange; windowW <= findRange; ++windowW)
					{
						imageWId = winX + windowW; imageHId = winY + windowH;///<某个当前点位临域的图片位置ID
						if (imageWId < 0 || imageWId >= imageWidth || imageHId < 0 || imageHId >= imageHeight)
						{
							continue;
						}
						tempId = imageWidth * imageHId + imageWId;
						if (isSelect[tempId])
						{
							continue;
						}
						pointIdSet.push_back(tempId);
						resultId.push_back(picPlan[tempId]);
						isSelect[tempId] = true;
					}
				}
			}
			if (resultId.size() > deleteNumThre)
			{
				deleteSet.push_back(resultId);
			}
		}
	}
	int isLandSetNum = deleteSet.size();
	Eigen::Vector2f leftId, rightId;
	int isLandNum(0); int temp(0);
	const CameraInParam& fixCam = fixFrame.get_camPar();
	const CameraInParam& moveCam = fixFrame.get_camPar();
	Eigen::Vector3f moveOriCorr;
	for (int setNum = 0; setNum < isLandSetNum; ++setNum)
	{
		std::vector<int>& thisSet = deleteSet[setNum];
		isLandNum = thisSet.size();
		for (int pointId = 0; pointId < isLandNum; ++pointId)
		{
			temp = thisSet[pointId];
			const Eigen::Vector3f& fixPoint = corrPoint.get_vCoord(temp);
			const Eigen::Vector3f& movePoint = corrPoint.get_vColor(temp);
			fixCam.point_to_image(fixPoint, leftId);
			moveOriCorr = movePoint;
			moveOriCorr = rtRsult * moveOriCorr;
			moveCam.point_to_image(moveOriCorr, rightId);
			temp = int(leftId(1)) * imageWidth + int(leftId(0));
			fixFrame.set_vDeleted(temp, true);
			temp = int(rightId(1)) * imageWidth + int(rightId(0));
			moveFrame.set_vDeleted(temp, true);
		}
	}


	if (_isDebug)
	{
		std::string path = _outputPath + "moveSelect.txt";
		std::ofstream output; output.open(path.c_str());
		int isLandSetNum = deleteSet.size();
		int isLandNum(0); int temp(0);
		for (int setNum = 0; setNum < isLandSetNum; ++setNum)
		{
			std::vector<int>& thisSet = deleteSet[setNum];
			isLandNum = thisSet.size();
			for (int pointId = 0; pointId < isLandNum; ++pointId)
			{
				temp = thisSet[pointId];
				const Eigen::Vector3f& fixPoint = corrPoint.get_vCoord(temp);
				const Eigen::Vector3f& movePoint = corrPoint.get_vColor(temp);
				Eigen::Vector3f realfix = fixPoint;
				Eigen::Vector3f realMove = movePoint;
				output << realfix(0) << "\t" << realfix(1) << "\t" << realfix(2) << std::endl;
				output << realMove(0) << "\t" << realMove(1) << "\t" << realMove(2) << std::endl;
			}
		}
		output.close();
	}
}

void IcpBaseOnCam::error_correspond_detect_parallel(float& disAvg, float& colorResidualAvg, const bool isCheckAllPoint, const Cloud* cloudMove)
{
	_disCorrespond.assign(_disCorrespond.size(), 0);
	int movePointNum = _cloudMoveVaildIdRecord.size();
	_corrNum = 0;
	const PointImage& cloudFixCopy = (*_cloudFixCopy);
	const Cloud& cloudMoveCopy = cloudMove == nullptr ? (*_cloudMoveCopy) : (*cloudMove);
	int imageWidth = cloudFixCopy.get_image_width(), imageHeight = cloudFixCopy.get_image_height();
	std::atomic<long long>allDis;   allDis = 0;
	disAvg = 0;
	std::function<void(size_t)> fun = [&](size_t pointIndex)
		{
			if (pointIndex < 0 || pointIndex >= _cloudMoveVaildIdRecord.size())
			{
				std::cout << "wrong pointIndex < 0 || pointIndex >= _cloudMoveVaildIdRecord.size()" << std::endl;
				return;
			}
			int cloudId = _cloudMoveVaildIdRecord[pointIndex];
			if (cloudId < 0 || cloudId >= cloudMoveCopy.get_vn())
			{
				std::cout << "wrong cloudId < 0 || cloudId >= cloudMoveCopy.get_vn()" << std::endl;
				return;
			}
			const Eigen::Vector3f& pointMoveCount = _fineRtRecord * cloudMoveCopy.get_vCoord(cloudId);
			Eigen::Vector2f pointMoveProject;
			cloudFixCopy.get_camPar().point_to_image(pointMoveCount, pointMoveProject);
			pointMoveProject(1) += (0.5 - cloudFixCopy.get_viewRadialY());///<加(0.5 - cloudFixed.get_viewRadialY())是为了把出数据的中心点挪到像素中心点（0.5 ， 0.5）
			pointMoveProject(0) += (0.5 - cloudFixCopy.get_viewRadialX());///<加(0.5 - cloudFixed.get_viewRadialY())是为了把出数据的中心点挪到像素中心点（0.5 ， 0.5）
			if (pointMoveProject(0) < 5 || pointMoveProject(0) >= imageWidth - 5 || pointMoveProject(1) < 5 || pointMoveProject(1) >= imageHeight - 5)
			{
				return;
			}
			int pointId = int(pointMoveProject(1)) * imageWidth + int(pointMoveProject(0));
			if (pointId < 0 || pointId >= _fixCloudVaildMap.size())
			{
				std::cout << "wrong pointId < 0 || pointId >= _fixCloudVaildMap.size()" << std::endl;
				return;
			}
			if (_fixCloudVaildMap[pointId])
			{
				const Eigen::Vector3f& pointCoor = cloudFixCopy.get_vCoord(pointId);
				const Eigen::Vector3f& normalCoor = cloudFixCopy.get_vNrv(pointId);
				const Eigen::Vector3f& subResult = pointMoveCount - pointCoor;
				if (subResult.norm() > _iterDIsAndThread[0] && !isCheckAllPoint)
				{
					return;
				}
				float disTemp = fabs(subResult.dot(normalCoor));
				allDis.fetch_add(disTemp * _tbbfloattoint);
				int debugId = _corrNum.fetch_add(1);
				if (debugId < 0 || debugId >= _cloudCorr.size())
				{
					std::cout << "wrong debugId < 0 || debugId >= _cloudCorr.size()" << std::endl;
					return;
				}
				_cloudCorr[debugId] = Eigen::Vector4i(pointId, cloudId, 0, 0);///<主要是为了测试输出
				_disCorrespond[debugId] = disTemp;///<主要是为了测试输出
			}
		};
	cycle_auto_block_max_thread(0, movePointNum, _codeNumSet, fun);
	if (_corrNum <= 0)
	{
		disAvg = 1e6;
		return;
	}
	float multiTemp = float(_corrNum) * float(_tbbfloattoint);
	disAvg = float(allDis) / multiTemp;
	_correspondNum = _corrNum;
}

void IcpBaseOnCam::noise_correspond_point_detect_parallel(tbb::concurrent_vector<Eigen::Vector2i>& deletePointPair)
{
	_disCorrespond.assign(_disCorrespond.size(), 0);
	int movePointNum = _cloudMoveVaildIdRecord.size();
	_corrNum = 0;
	const PointImage& cloudFixCopy = (*_cloudFixCopy);
	const PointImage& cloudMoveCopy = (*_cloudMoveCopy);
	int imageWidth = cloudFixCopy.get_image_width(), imageHeight = cloudFixCopy.get_image_height();

	std::function<void(size_t)> fun = [&](size_t pointIndex)
		{
			if (pointIndex < 0 || pointIndex >= _cloudMoveVaildIdRecord.size())
			{
				std::cout << "wrong pointIndex < 0 || pointIndex >= _cloudMoveVaildIdRecord.size()" << std::endl;
				return;
			}
			int cloudId = _cloudMoveVaildIdRecord[pointIndex];
			if (cloudId < 0 || cloudId >= cloudMoveCopy.get_vn())
			{
				std::cout << "wrong cloudId < 0 || cloudId >= cloudMoveCopy.get_vn()" << std::endl;
				return;
			}
			const Eigen::Vector3f& pointMoveCount = _fineRtRecord * cloudMoveCopy.get_vCoord(cloudId);
			Eigen::Vector2f pointMoveProject;
			cloudFixCopy.get_camPar().point_to_image(pointMoveCount, pointMoveProject);
			pointMoveProject(1) += (0.5 - cloudFixCopy.get_viewRadialY());///<加(0.5 - cloudFixed.get_viewRadialY())是为了把出数据的中心点挪到像素中心点（0.5 ， 0.5）
			pointMoveProject(0) += (0.5 - cloudFixCopy.get_viewRadialX());///<加(0.5 - cloudFixed.get_viewRadialY())是为了把出数据的中心点挪到像素中心点（0.5 ， 0.5）
			if (pointMoveProject(0) < 5 || pointMoveProject(0) >= imageWidth - 5 || pointMoveProject(1) < 5 || pointMoveProject(1) >= imageHeight - 5)
			{
				return;
			}
			int pointId = int(pointMoveProject(1)) * imageWidth + int(pointMoveProject(0));
			if (pointId < 0 || pointId >= _fixCloudVaildMap.size())
			{
				std::cout << "wrong pointId < 0 || pointId >= _fixCloudVaildMap.size()" << std::endl;
				return;
			}
			if (_fixCloudVaildMap[pointId])
			{
				const Eigen::Vector3f& pointCoor = cloudFixCopy.get_vCoord(pointId);
				const Eigen::Vector3f& normalCoor = cloudFixCopy.get_vNrv(pointId);
				const Eigen::Vector3f& subResult = pointMoveCount - pointCoor;
				if (subResult.norm() > _iterDIsAndThread[0])
				{
					deletePointPair.push_back(Eigen::Vector2i(pointId, cloudId));
					return;
				}
			}
		};
	cycle_auto_block_max_thread(0, movePointNum, _codeNumSet, fun);

}

RetVal IcpBaseOnCam::realTime_icp_teeth(const PointImage& cloudFixed, const PointImage& cloudMove, RigidMatrix& rtResult,
	const RigidMatrix& oriTrack, const int picNum, const bool isCheckAllPoint, const bool isRigid)
{
	if (!_isIniSuccess)
	{
		return RetVal_RUNNING_ERROR;
	}
	if (!cloudFixed.is_enable_vNormal() || !cloudMove.is_enable_vNormal() || !cloudMove.is_enable_vWeight())
	{
		return RetVal_ILLEGAL_INPUT;
	}
	int resolution = cloudMove.get_image_width() * cloudMove.get_image_height();

	///<对应点统计记录

	_cloudCorr.resize(resolution);
	_disCorrespond.assign(resolution, 0);///<对应点误差统计记录
	_corrProjectOri.resize(resolution);

	int vaildNumFixed(0), vaildNumMove(0);///<统计参考面和动点面片中有效点个数

	/*const bool* ptr = cloudMove.get_property_by_name("isImpressionFrame").get_data<bool>();
	if (ptr && *ptr) _isNormal = false;*/

	_cloudFixCopy = &cloudFixed;///<对固定点进行拷贝，减少后续函数参数
	_cloudMoveCopy = &cloudMove;///<对固动点进行拷贝，减少后续函数参数
	///<在这种利用相机平面找对应点的算法中不用考虑动点的法向，应为相机位置相反的两帧率不会去拼接，把定点和动点都移动到重心坐标处
	compact_movecloud(cloudMove, vaildNumMove, vaildNumFixed);///<压缩动点，包括有效点的权重,计算定点重心， 计算定点有效位置参考

	///<迭代大循
	_rtIter.set_identity();///<当下两帧点运行结果
	int wrostThanBeforeNum(0);///<记录ICP迭代结果比之前结果更差的次数如果连续三次迭代结果变差则表示收敛
	_correspondNum = 0; ///<记录找到的对应点个数
	float disAvg(0); ///<记录当前迭代平均误差
	float disAVGPre(1e6);///<记录之前最小的平均误差
	float disMin(1e6);///<用于残差最小的值
	float debugId(0);
	/////<变换初始化
	_rtIterNow = oriTrack;///<因为之前迭代给出的rt是在以光心为原点的坐标系之下变换，现在坐标系发生了变化，所以这个rt也要跟着变化
	///<调试参数
	_isDebug = 0;
	int debugPicId = 1e6;
	///<调试参数

	_isStable = true;
	_corrPoint.setZero();
	float residualLimit(0);///<用于参与矩阵计算的对应点之间距离阈值
	for (int iterId(0); iterId < _iterNum; ++iterId)
	{
		if (iterId < _iterNumFixed)
		{
			_sampleRata = _spacksampleRata;
		}
		else
		{
			if (iterId > _iterNumFixed)
			{
				disAVGPre = disAvg;
			}
			_sampleRata = 1;
		}
		//查找对应点

		{///<查找对应点
			get_correspond_and_disAvg(iterId, _sampleRata, residualLimit, disAvg, isCheckAllPoint, isRigid);
		}///<查找对应点
		if (iterId == 0)
		{
			_firstIterationCorrespondenceCount = _correspondNum;
		}

		if (fabs(disAvg) < 1e-6)
		{
			return RetVal_ILLEGAL_INPUT;
		}

		if (_correspondNum <= 0)
		{
			_residual = 1e6;
			return RetVal_MULTIPLY_REGIONS;
		}

		if (_isDebug)
		{
			if (picNum == debugPicId)
			{
				//输出debug信息
			}
			std::cout << "correspondNum = " << _correspondNum << std::endl;
			std::cout << "disAvg = " << disAvg << std::endl;
			++debugId;
		}


		if (iterId < _iterNumFixed)
		{
			//固定迭代次数内不考虑距离因子
			if (!prepare_for_next_inter(residualLimit, /*disAvg*/0))///<求取当前找到对应点计算得到的变换
			{
				_residual = 1e6;
				return RetVal_RUNNING_ERROR;
			}
			continue;
		}

		if (disAvg < disMin)
		{
			disMin = disAvg;
			_fineRtRecord = _rtIterNow;
			wrostThanBeforeNum = 0;
		}
		else
		{
			++wrostThanBeforeNum;
		}

		bool condition1 = wrostThanBeforeNum == _converNum;
		bool condition2 = iterId == _iterNum - 1;
		bool condition3 = (fabs(disAvg - disAVGPre) < 0.05 * disAVGPre && disAVGPre < _disAvgThread);
		if (condition1 || condition2 || condition3)
		{
			float colorResidualAvg(0);
			//不再进行粗拼接，所以这里不再利用全部点计算残差
			_residual = disAvg;

			if (disAvg < _disAvgThreadMax)
			{
				_residual = disMin;
				rtResult = _fineRtRecord;
				_rtIterNow = _fineRtRecord;

				return RetVal_OK;
			}
			else {
				_residual = disAvg;
				_rtIterNow = _fineRtRecord;
				rtResult = _fineRtRecord;

				if (_isDebug) {
					//输出debug信息
				}
				return RetVal_MULTIPLY_REGIONS;
			}
		}

		///<如果上一次迭代没有收敛，再准备下一次的迭代，免得重复计算
		if (!prepare_for_next_inter(residualLimit, isRigid ? 0 : disAvg))///<求取当前找到对应点计算得到的变换
		{
			_residual = 1e6;
			return RetVal_RUNNING_ERROR;
		}
	}
	return RetVal_MULTIPLY_REGIONS;
}

RetVal IcpBaseOnCam::check_overlap_rate_and_Stable_after_icp_teeth(const PointImage& cloudFixed, const PointImage& cloudMove,
	const RigidMatrix& rtResult, const bool isCheckAllPoint, const bool isFeatureAline)
{
	_cloudFixCopy = &cloudFixed;
	_cloudMoveCopy = &cloudMove;
	int vaildNumFixed(0), vaildNumMove(0);///<统计参考面和动点面片中有效点个数
	compact_movecloud(cloudMove, vaildNumMove, vaildNumFixed);///<压缩动点，包括有效点的权重,计算定点重心， 计算定点有效位置参考

	float disAvg = _residual;
	float residualLimit(1e6);//所有的匹配对都用于获取 Mat
	if (!isCheckAllPoint)
	{
		//控制拼接的整体残差
		get_correspond_and_disAvg(_iterNum - 1, 1, residualLimit, disAvg, true, false);

		if (/*0 && */disAvg > _allDisAvgTh) //有牙齿时这样
		{
			return RetVal_MULTIPLY_REGIONS;
		}
	}

	//检查固定帧和浮动帧的重叠率
	if (_residual > _disAvgThread)
	{
		_corrPoint[2] = _rataRayMax * vaildNumMove;

		//参考帧较为完整有效点数较多，不适合在这里进行重叠率要求。多以这里仅要求当前帧的重叠率。
		if (/*_correspondNum <= _corrPoint[1] ||*/ _correspondNum <= _corrPoint[2] || vaildNumMove < /*5000*/_validNumMoveOfDisAvgLarge)
		{
			return RetVal_MULTIPLY_REGIONS;
		}
	}
	else
	{
		_corrPoint[0] = _correspondNum;
		_corrPoint[1] = _IcpRataRay(0) * vaildNumFixed;
		_corrPoint[2] = _IcpRataRay(1) * vaildNumMove;

		if ((_correspondNum <= _corrPoint[1] || _correspondNum <= _corrPoint[2]) && _correspondNum < /*1500*/1000)
		{
			//_residual = disAvg;
			_residual = 1e6; //如果重叠率不够，认为是不稳定的判定拼接失败；将其残值置为最大，即需要不再对该帧做其他操作。
			return RetVal_MULTIPLY_REGIONS;
		}
	}

	//判断滑动稳定性
	PointImage* moveFrame = const_cast<PointImage*>(_cloudMoveCopy);
	std::vector<float> vWeights(moveFrame->get_vn(), 1);
	moveFrame->set_vWeights(vWeights);

	getmat_parallel(residualLimit);
	Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6> >solver(_covMat);
	Eigen::VectorXd evalsReal = solver.eigenvalues();

	float ratio_0 = evalsReal(5) / evalsReal(0);
	float ratio_1 = evalsReal(5) / evalsReal(1);


	if (ratio_0 > _stableRatioTH(0) || ratio_1 > _stableRatioTH(1))
	{
		if (isFeatureAline)
		{
			_isStable = false;
			return RetVal_MULTIPLY_REGIONS;
		}


		if (disAvg > _disAvgThOfStable) {
			_isStable = false;
			return RetVal_MULTIPLY_REGIONS;
		}

		//判断重叠率
		{
			_corrPoint[0] = _correspondNum;
			_corrPoint[1] = _rataRayOfStable(0)/*0.4*//*0.3*//*0.2*/ * vaildNumFixed; //无牙颌扫描调整为0.3//种植杆扫描，临时测试0.2
			_corrPoint[2] = _rataRayOfStable(1)/*0.5*/ * vaildNumMove;
			if (_correspondNum <= _corrPoint[1] || _correspondNum <= _corrPoint[2])
			{
				_isStable = false;
				return RetVal_MULTIPLY_REGIONS;
			}
		}

		if (noise_check_when_unstable(cloudFixed, cloudMove, rtResult, false, false) != RetVal_OK)
		{
			_isStable = false;
			return RetVal_MULTIPLY_REGIONS;
		}
	}
	else if (ratio_0 > /*2*/300 || ratio_1 > /*1*/200)
	{
		if (/*disAvg*/_residual > /*_disAvgThOfStable*/_disAvgThread) {
			_isStable = false;

			return RetVal_MULTIPLY_REGIONS;
		}

		//判断重叠率
		{
			_corrPoint[0] = _correspondNum;
			_corrPoint[1] = _rataRayOfStable(0)/*0.4*//*0.3*//*0.2*/ * vaildNumFixed; //无牙颌扫描调整为0.3//种植杆扫描，临时测试0.2
			_corrPoint[2] = _rataRayOfStable(1)/*0.5*/ * vaildNumMove;
			if (_correspondNum <= _corrPoint[1] || _correspondNum <= _corrPoint[2])
			{
				_isStable = false;
				return RetVal_MULTIPLY_REGIONS;
			}
		}

		//检查单帧平面的比例
		//float planeRatio;
		//cloudMove.plane_detect(planeRatio, /*0.3*/0.2);
		//if (0 && planeRatio > 0.9) {
		//	_isStable = false;
		//	return RetVal_MULTIPLY_REGIONS;
		//}
	}
	return RetVal_OK;
}

RetVal IcpBaseOnCam::check_overlap_rate_and_Stable_after_nonRigid_icp_teeth(const PointImage& cloudFixed, const PointImage& cloudMove, const RigidMatrix& rtResult,
	const bool isCheckAllPoint, const bool isFeatureAline, const bool isRecomputerCorr)
{
	_cloudFixCopy = &cloudFixed;
	_cloudMoveCopy = &cloudMove;
	int vaildNumFixed(0), vaildNumMove(0);///<统计参考面和动点面片中有效点个数
	compact_movecloud(cloudMove, vaildNumMove, vaildNumFixed);///<压缩动点，包括有效点的权重,计算定点重心， 计算定点有效位置参考

	float disAvg = _residual;
	float residualLimit(1e6);//所有的匹配对都用于获取 Mat
	//控制拼接的整体残差
	get_correspond_and_disAvg(_iterNum - 1, 1, residualLimit, disAvg, true, false);
	//if (/*0 && */disAvg > _allDisAvgTh) // 无牙齿口腔不检测
	//{
	//
	//	return RetVal_MULTIPLY_REGIONS;
	//}

	//检查固定帧和浮动帧的重叠率
	if (_residual > _disAvgThread)
	{
		//_corrPoint[0] = _correspondNum;
		//_corrPoint[1] = 0.4*vaildNumFixed;
		_corrPoint[2] = _rataRayMax * vaildNumMove;

		//参考帧较为完整有效点数较多，不适合在这里进行重叠率要求。多以这里仅要求当前帧的重叠率。
		if (/*_correspondNum <= _corrPoint[1] ||*/ _correspondNum <= _corrPoint[2])//|| vaildNumMove < /*5000*/_validNumMoveOfDisAvgLarge)
		{
			return RetVal_MULTIPLY_REGIONS;
		}
	}
	else
	{
		_corrPoint[0] = _correspondNum;
		_corrPoint[1] = _IcpRataRay(0) * vaildNumFixed;
		_corrPoint[2] = _IcpRataRay(1) * vaildNumMove;

		if ((_correspondNum <= _corrPoint[1] || _correspondNum <= _corrPoint[2]) && _correspondNum < /*1500*/1000)
		{
			//_residual = disAvg;
			_residual = 1e6; //如果重叠率不够，认为是不稳定的判定拼接失败；将其残值置为最大，即需要不再对该帧做其他操作。
			return RetVal_MULTIPLY_REGIONS;
		}
	}

	PointImage* moveFrame = const_cast<PointImage*>(_cloudMoveCopy);
	std::vector<float> vWeights(moveFrame->get_vn(), 1);
	moveFrame->set_vWeights(vWeights);

	getmat_parallel(residualLimit);
	Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6> >solver(_covMat);
	Eigen::VectorXd evalsReal = solver.eigenvalues();

	float ratio_0 = evalsReal(5) / evalsReal(0);
	float ratio_1 = evalsReal(5) / evalsReal(1);

	if (ratio_0 > _stableRatioTH(0) || ratio_1 > _stableRatioTH(1))
	{
		if (isFeatureAline)
		{
			_isStable = false;
			std::cout << ratio_0 << ">" << _stableRatioTH(0) << " || " << ratio_1 << ">" << _stableRatioTH(1);
			return RetVal_MULTIPLY_REGIONS;
		}


		if (disAvg > _disAvgThOfStable) {
			_isStable = false;
			return RetVal_MULTIPLY_REGIONS;
		}

		//判断重叠率
		{
			_corrPoint[0] = _correspondNum;
			_corrPoint[1] = _rataRayOfStable(0)/*0.4*//*0.3*//*0.2*/ * vaildNumFixed; //无牙颌扫描调整为0.3//种植杆扫描，临时测试0.2
			_corrPoint[2] = _rataRayOfStable(1)/*0.5*/ * vaildNumMove;
			if (_correspondNum <= _corrPoint[1] || _correspondNum <= _corrPoint[2])
			{
				_isStable = false;
				return RetVal_MULTIPLY_REGIONS;
			}
		}

		if (noise_check_when_unstable(cloudFixed, cloudMove, rtResult, false, false) != RetVal_OK)
		{
			_isStable = false;
			return RetVal_MULTIPLY_REGIONS;
		}
	}
	else if (ratio_0 > /*2*/300 || ratio_1 > /*1*/200)
	{
		if (/*disAvg*/_residual > /*_disAvgThOfStable*/_disAvgThread) {
			_isStable = false;
			return RetVal_MULTIPLY_REGIONS;
		}

		//判断重叠率
		{
			_corrPoint[0] = _correspondNum;
			_corrPoint[1] = _rataRayOfStable(0)/*0.4*//*0.3*//*0.2*/ * vaildNumFixed; //无牙颌扫描调整为0.3//种植杆扫描，临时测试0.2
			_corrPoint[2] = _rataRayOfStable(1)/*0.5*/ * vaildNumMove;
			if ((_correspondNum <= _corrPoint[1] || _correspondNum <= _corrPoint[2]) && (_correspondNum < /*1500*/1000 || _correspondNum < 0.8 * vaildNumMove))
			{
				_isStable = false;
				return RetVal_MULTIPLY_REGIONS;
			}
		}
	}
	return RetVal_OK;
}

void IcpBaseOnCam::get_correspond_and_disAvg(const int iterId, const int sampleRata, float& residualLimit, float& disAvg, const bool isCheckAllPoint, const bool isRigid)
{
	int movePointNum = _cloudMoveVaildIdRecord.size();
	_corrNum = 0;
	size_t countNum = _cloudMoveVaildIdRecord.size() / sampleRata;
	// tbb::atomic<long long>allDis;   allDis = 0;
	disAvg = 0;
	// tbb::atomic<long long> allWeight; allWeight = 0;

	_disCorrespond.assign(_disCorrespond.size(), 0);
	std::function<void(size_t)> fun = [&](size_t pointIndex)
		{
			int moveCloudId = pointIndex * sampleRata;
			if (moveCloudId < 0 || moveCloudId >= _cloudMoveVaildIdRecord.size())
			{
				return;
			}
			int cloudId = _cloudMoveVaildIdRecord[moveCloudId];
			Eigen::Vector2d pointMoveProjectOri;
			int pixPointBelongTo;
			float disTemp;
			if (!find_correspond_of_point_and_computer_residual/*find_correspond_of_point_correct_with_normal_and_computer_residual*/(cloudId, pointMoveProjectOri, pixPointBelongTo, disTemp))
				return;

			if (disTemp > _iterDIsAndThread[iterId] && !isCheckAllPoint)
			{
				return;
			}

			//如果计算全部对应点，排除因软组织抖动导致的残差过大
			if (isCheckAllPoint && !isRigid)
				if (disTemp > 1.0) return;

			int pointId = _corrNum++;
			if (pointId < 0 || pointId >= _disCorrespond.size() || pointId >= _cloudCorr.size())
			{
				return;
			}

			_disCorrespond[pointId] = disTemp;

			///<判断这个点是要靠插值找对应点还是直接靠某个点找对应点
			Eigen::Vector2f pointMoveProject = pointMoveProjectOri.cast<float>();
			pointMoveProject(1) -= _cloudFixCopy->get_viewRadialY();///<减cloudFixed.get_viewRadialY()是为了把坐标系移动到以像素中心点为原点的坐标系之下
			pointMoveProject(0) -= _cloudFixCopy->get_viewRadialX();///<减cloudFixed.get_viewRadialX()是为了把坐标系移动到以像素中心点为原点的坐标系之下
			const Eigen::Vector2i& leftUpPix = Eigen::Vector2i(int(pointMoveProject(0)), int(pointMoveProject(1)));

			int imageWidth = _cloudFixCopy->get_image_width();
			int pointIdLeftUp = leftUpPix(1) * imageWidth + leftUpPix(0);///<要明确每个点的影响区域，也就是说明确定义落在每个点像素位置的定义
			int pointIdRightUp = pointIdLeftUp + 1;
			int pointIdLeftDown = pointIdLeftUp + imageWidth;
			int pointIdRightDown = pointIdLeftDown + 1;
			if (_fixCloudVaildMap[pointIdLeftDown] && _fixCloudVaildMap[pointIdRightDown] && _fixCloudVaildMap[pointIdLeftUp] && _fixCloudVaildMap[pointIdRightUp])///<保证这用于插值的四个点都是有效的
			{
				///<通知后面这个对应点需要用周边四个点进行插值计算。
				_cloudCorr[pointId] = Eigen::Vector4i(pointIdLeftUp, cloudId, 1, pixPointBelongTo);
				_corrProjectOri[pointId] = pointMoveProjectOri;
			}
			else
			{
				///<如果这个点落入的位置周边四个点没有数据，不能插值出中间那个点，那么就取他所落入的那个像素求取的点作为对应点。
				_cloudCorr[pointId] = Eigen::Vector4i(pixPointBelongTo, cloudId, 0, pixPointBelongTo);
			}
		};
	cycle_auto_block_max_thread(0, countNum, _codeNumSet, fun);

	_correspondNum = _corrNum;

	if (_correspondNum <= 0)
	{
		disAvg = 1e6;
		return;
	}
	disAvg = computer_disAvg_with_weight(iterId, residualLimit, isCheckAllPoint);

	//test
	if (0)
	{
		static int count(0);
		if (sampleRata == 1 && isCheckAllPoint && disAvg > _allDisAvgTh)
		{
			//输出debug信息
		}
	}
}

float IcpBaseOnCam::computer_disAvg_with_weight(const int iterId, float& residualLimit, const bool isCheckAllPoint)
{
	if (_correspondNum <= 0)
		return 1e6;

	std::vector<float>disCorrespondCopy = _disCorrespond;
	int nth = _icpDelRata[iterId] * _correspondNum, vaildNum(0);
	std::nth_element(&disCorrespondCopy[0], &disCorrespondCopy[0] + nth, &disCorrespondCopy[0] + _correspondNum);
	residualLimit = disCorrespondCopy[nth];

	//vector<float> disSum;
	//vector<float> weightSum;
	//_parallel.set_use_global_limit(false);
	//disSum.resize(_parallel.process_num());
	//weightSum.resize(_parallel.process_num());
	//auto fun = [&](uint64 s, uint64 e, int t)
	//{
	//	for (int i = s; i < e; ++i)
	//	{
	//		float oneResidual = _disCorrespond[i];
	//		if (oneResidual > residualLimit && !isCheckAllPoint)
	//		{
	//			continue;
	//		}
	//		//float weight = _cloudMoveCopy->get_vWeight(_cloudCorr[i][1]);
	//		float weight = (_cloudFixCopy->is_enable_vWeight() && _cloudFixCopy->get_vWeight(_cloudCorr[i](0)) /*> _weightThreshold*/) ?
	//			_cloudFixCopy->get_vWeight(_cloudCorr[i](0)) * _cloudMoveCopy->get_vWeight(_cloudCorr[i](1)) : _cloudMoveCopy->get_vWeight(_cloudCorr[i](1));
	//		disSum[t] += (oneResidual * weight * _tbbfloattoint);
	//		weightSum[t] += (weight * _tbbfloattoint);
	//	}
	//};
	//_parallel.process_with_buffer_id(fun, 0, _correspondNum);

	long long allDis = 0;
	long long allWeight(0);
	/*for (int i = 0; i < disSum.size(); ++i)
	{
		allDis += disSum[i];
		allWeight += weightSum[i];
	}*/

	for (int i = 0; i < _correspondNum; ++i)
	{
		float oneResidual = _disCorrespond[i];
		if (oneResidual > residualLimit && !isCheckAllPoint)
		{
			continue;
		}
		//float weight = _cloudMoveCopy->get_vWeight(_cloudCorr[pointId][1]);
		float weight = (_cloudFixCopy->is_enable_vWeight() && _cloudFixCopy->get_vWeight(_cloudCorr[i](0)) /*> _weightThreshold*/) ?
			_cloudFixCopy->get_vWeight(_cloudCorr[i](0)) * _cloudMoveCopy->get_vWeight(_cloudCorr[i](1)) : _cloudMoveCopy->get_vWeight(_cloudCorr[i](1));
		allDis += (oneResidual * weight * _tbbfloattoint);
		allWeight += (weight * _tbbfloattoint);
	}
	return (float)allDis / float(allWeight);
}


RetVal IcpBaseOnCam::realTime_icp_and_check_teeth(const PointImage& cloudFixed, const PointImage& cloudMove, RigidMatrix& rtReslut,
	const RigidMatrix& oriTrack, const int picNum, const Eigen::Vector2f& boxDepth, const bool isCheckAllPoint, const bool isUseBoxDepth, const bool isFeatureAline)
{
	_firstIterationCorrespondenceCount = -1;
	_lastTeethCoreRet = RetVal_ILLEGAL_INPUT;
	_lastTeethPostCheckRet = RetVal_ILLEGAL_INPUT;
	if (isUseBoxDepth)
	{
		if (boxDepth(1) < 0 || boxDepth(1) < boxDepth(0))
		{
			return RetVal_ILLEGAL_INPUT;
		}
		PointImage isUseBoxCloudMove = cloudMove;
		int movePointNum = isUseBoxCloudMove.get_vn();

		Eigen::Vector3f zero; zero.setZero();
		for (size_t pointIndex = 0; pointIndex < movePointNum; ++pointIndex)
		{
			const Eigen::Vector3f& coordTemp = isUseBoxCloudMove.get_vCoord(pointIndex);
			if (coordTemp(2) < 1e-6) continue;
			if (coordTemp(2) < boxDepth(0) || coordTemp(2) > boxDepth(1))
			{
				isUseBoxCloudMove.set_vCoord(pointIndex, zero);
				isUseBoxCloudMove.set_vNrv(pointIndex, zero);
			}
		}

		_lastTeethCoreRet = realTime_icp_teeth(cloudFixed, isUseBoxCloudMove, rtReslut, oriTrack, picNum, isCheckAllPoint, false);
		if (_lastTeethCoreRet != RetVal_OK)
		{
			_lastTeethPostCheckRet = RetVal_MULTIPLY_REGIONS;
			return RetVal_MULTIPLY_REGIONS;
		}
	}
	else
	{
		_lastTeethCoreRet = realTime_icp_teeth(cloudFixed, cloudMove, rtReslut, oriTrack, picNum, isCheckAllPoint, false);
		if (_lastTeethCoreRet != RetVal_OK)
		{
			_lastTeethPostCheckRet = RetVal_MULTIPLY_REGIONS;
			return RetVal_MULTIPLY_REGIONS;
		}
	}

	_lastTeethPostCheckRet = check_overlap_rate_and_Stable_after_icp_teeth(
		cloudFixed, cloudMove, rtReslut, isCheckAllPoint, isFeatureAline);
	return _lastTeethPostCheckRet;
}

RetVal IcpBaseOnCam::nonRigid_realTime_icp_and_check_teeth(const PointImage& cloudFixed, const PointImage& cloudMove, RigidMatrix& rtReslut, const RigidMatrix& oriTrack, const int picNum,
	const Eigen::Vector2f& boxDepth, const bool isCheckAllPoint, const bool isUseBoxDepth, const bool isFeatureAline)
{
	if (isUseBoxDepth)
	{
		if (boxDepth(1) < 0 || boxDepth(1) < boxDepth(0))
		{
			//"If use box depth,please set the boxDepth correctly!!!";
			return RetVal_ILLEGAL_INPUT;
		}
		PointImage isUseBoxCloudMove = cloudMove;
		int movePointNum = isUseBoxCloudMove.get_vn();

		Eigen::Vector3f zero; zero.setZero();
		for (size_t pointIndex = 0; pointIndex < movePointNum; ++pointIndex)
		{
			const Eigen::Vector3f& coordTemp = isUseBoxCloudMove.get_vCoord(pointIndex);
			if (coordTemp(2) < 1e-6) continue;
			if (coordTemp(2) < boxDepth(0) || coordTemp(2) > boxDepth(1))
			{
				isUseBoxCloudMove.set_vCoord(pointIndex, zero);
				isUseBoxCloudMove.set_vNrv(pointIndex, zero);
			}
		}

		if (realTime_icp_teeth(cloudFixed, isUseBoxCloudMove, rtReslut, oriTrack, picNum, isCheckAllPoint, false) != RetVal_OK)
			return RetVal_MULTIPLY_REGIONS;
	}
	else
	{
		if (realTime_icp_teeth(cloudFixed, cloudMove, rtReslut, oriTrack, picNum, isCheckAllPoint, false) != RetVal_OK)
			return RetVal_MULTIPLY_REGIONS;
	}

	return check_overlap_rate_and_Stable_after_nonRigid_icp_teeth(cloudFixed, cloudMove, rtReslut, isCheckAllPoint, isFeatureAline);
}

void IcpBaseOnCam::set_icpStable_ratio_threshold(const Eigen::Vector2f& stableRatioThreshold)
{
	_stableRatioTH = stableRatioThreshold;
}

const Eigen::Vector2f& IcpBaseOnCam::get_icpStable_ratio_threshold()
{
	return _stableRatioTH;
}

void IcpBaseOnCam::set_icp_check_threshold(const float validNumMoveOfDisAvgLarge, const float allDisAvgTh, const Eigen::Vector2f& rataRay,
	const float disAvgThOfStable, const Eigen::Vector2f& rataRayOfStable)
{
	set_rata(rataRay);
	_validNumMoveOfDisAvgLarge = validNumMoveOfDisAvgLarge;
	_allDisAvgTh = allDisAvgTh;
	_disAvgThOfStable = disAvgThOfStable;
	_rataRayOfStable = rataRayOfStable;
}

RetVal IcpBaseOnCam::noise_check_when_unstable(const PointImage& cloudFix, const PointImage& cloudMove, const RigidMatrix originRt,
	bool isCheckAllPoint, const bool isRigid)
{
	auto debugFun = [&](const RigidMatrix& rt, const std::string suffix)
		{
			PointImage moveTemp = cloudMove;
			moveTemp.rigid_transformation(rt);
			//debug_archive_data_with_log("noise_check_when_unstable_" + suffix, cloudFix, "cloudFix", moveTemp, "cloudMove");
		};
	bool isDebug(0);
	if (isDebug)
	{
		debugFun(originRt, "originRt");
	}

	//初始化多个噪声Rt
	static double noise = 1.5;
	static double badDis = noise / 3.0;
	static std::vector<RigidMatrix> deltaRts;
	static bool isIniDeltaRts = true;
	if (isIniDeltaRts)
	{
		deltaRts.reserve(6);
		for (int i = 0; i < 3; ++i)
		{
			RigidMatrix drt;
			auto& t = drt.get_translation();
			t[i] = noise;
			deltaRts.push_back(drt);
			t[i] = -noise;
			deltaRts.push_back(drt);
		}
		isIniDeltaRts = false;
	}

	//计算移动帧的质心
	Eigen::Vector3d centroidOfMoveCloud; centroidOfMoveCloud.setZero();
	size_t validNum = 0;
	for (const auto& coord : cloudMove.get_vCoords())
	{
		if (coord[2] < Ad_F_EPS)
			continue;
		++validNum;
		centroidOfMoveCloud += coord.cast<double>();
	}
	centroidOfMoveCloud /= double(validNum);
	Eigen::Vector3d transCentroid = originRt * centroidOfMoveCloud;

	//ICP 检查是否能消除扰动
	std::atomic_bool isSuccess; isSuccess.store(true);
	std::atomic<int> badCount(0);

	auto fun = [&](const size_t id) {

		//已经有Error出现，后面不需要继续了
		if (!isSuccess.load()) return;

		RigidMatrix oriRt = originRt * deltaRts[id];
		if (isDebug)
		{
			debugFun(oriRt, "noiseRt");
		}
		RigidMatrix resultRt;
		float avgDis;
		if (run_one_icp(4, oriRt, resultRt, avgDis) != RetVal_OK)
		{
			if (isDebug)
			{
				debugFun(resultRt, "ResultErrorRt");
			}
			//"noise_check_when_unstable ICP failed!!!";
			isSuccess.store(false);
			return;
		}
		double dis = (transCentroid - resultRt * centroidOfMoveCloud).norm();

		if (dis > noise)
		{
			if (isDebug)
			{
				debugFun(resultRt, "DisErrorRt");
			}
			//"noise_check_when_unstable failed, has dis error!!!";
			isSuccess.store(false);
			return;
		}
		if (dis > badDis)
		{
			if (isDebug)
			{
				debugFun(resultRt, "DisBadRt");
			}
			++badCount;
			if (badCount > 2)
			{
				//"noise_check_when_unstable failed, badDis Count >2!!!";
				isSuccess.store(false);
				return;
			}
		}
		if (isDebug)
		{
			debugFun(resultRt, "GoodRt");
		}
		};

	cycle_auto_block_max_thread(0, deltaRts.size(), _codeNumSet, fun);

	if (isSuccess.load())
		return RetVal_OK;
	else
		return RetVal_RUNNING_ERROR;
}

RetVal IcpBaseOnCam::realTimeIcpSparseData(const PointImage& cloudFixed, const PointImage& cloudMove, RigidMatrix& rtReslut, const RigidMatrix& oriTrack, const int picNum, const bool isCheckAllPoint)
{
	//AD_SCOPE_LOG_WITHOUT_CHECK_MEM("realTimeIcpSparseData");
	if (!_isIniSuccess)
	{
		//AD_LOG(warn) << "!_isIniSuccess";
		return RetVal_RUNNING_ERROR;
	}
	if (!cloudFixed.is_enable_vNormal() || !cloudMove.is_enable_vNormal() || !cloudMove.is_enable_vWeight())
	{
		//AD_LOG(warn) << "!cloudFixed.is_enable_vNormal() || !cloudMove.is_enable_vNormal()|| !cloudMove.is_enable_vWeight()";
		return RetVal_ILLEGAL_INPUT;
	}
	int resolution = cloudMove.get_image_width() * cloudMove.get_image_height();
	///<对应点统计记录
	_cloudCorr.resize(resolution);
	_disCorrespond.assign(resolution, 0);///<对应点误差统计记录
	int vaildNumFixed(0), vaildNumMove(0);///<统计参考面和动点面片中有效点个数

	_cloudFixCopy = &cloudFixed;///<对固定点进行拷贝，减少后续函数参数
	_cloudMoveCopy = &cloudMove;///<对固动点进行拷贝，减少后续函数参数
	///<在这种利用相机平面找对应点的算法中不用考虑动点的法向，应为相机位置相反的两帧率不会去拼接，把定点和动点都移动到重心坐标处
	compact_movecloud(cloudMove, vaildNumMove, vaildNumFixed);///<压缩动点，包括有效点的权重,计算定点重心， 计算定点有效位置参考
	if (_isDebug)
	{
		//write_asc(_outputPath + "fixCloud_ICP.asc", cloudFixed);
		//write_asc(_outputPath + "moveCloud_ICP.asc", cloudMove, oriTrack);
	}
	///<迭代大循
	_rtIter.set_identity();///<当下两帧点运行结果
	int wrostThanBeforeNum(0);///<记录ICP迭代结果比之前结果更差的次数如果连续三次迭代结果变差则表示收敛
	_correspondNum = 0; ///<记录找到的对应点个数
	float disAvg(0); ///<记录当前迭代平均误差
	float disAVGPre(1e6);///<记录之前最小的平均误差
	float disMin(1e6);///<用于残差最小的值

	/////<变换初始化
	_rtIterNow = oriTrack;///<因为之前迭代给出的rt是在以光心为原点的坐标系之下变换，现在坐标系发生了变化，所以这个rt也要跟着变化
	///<调试参数
	_isStable = true;
	_corrPoint.setZero();
	float residualLimit(0);///<用于参与矩阵计算的对应点之间距离阈值
	///<调试参数
	auto find_corr_pt = [&](const int iterId, float& residualLimit, float& disAvg) {

		const auto cloudMove = _cloudMoveCopy;
		_disCorrespond.assign(_disCorrespond.size(), 0);///<对应点距离残差清空
		_corrNum = 0;///<对应点个数计数清零
		_sampleRata = 1;
		int countNum = _cloudMoveVaildIdRecord.size() / _sampleRata;

		tbb::task_arena threadLimit(_codeNumSet);
		threadLimit.execute([&]
			{
				tbb::parallel_for(0, countNum, [&](size_t pointIndex)
					{
						int moveCloudId = pointIndex * _sampleRata;
						if (moveCloudId < 0 || moveCloudId >= _cloudMoveVaildIdRecord.size())
						{
							std::cout << "wrong moveCloudId < 0 || moveCloudId >= _cloudMoveVaildIdRecord.size() " << std::endl;
							return;
						}

						int cloudId = _cloudMoveVaildIdRecord[moveCloudId];
						Eigen::Vector2d pointMoveProjectOri;///<像平面投影点
						int pixPointBelongTo;
						float disTemp;
						if (!find_correspond_of_point_and_computer_residual(cloudId, pointMoveProjectOri, pixPointBelongTo, disTemp, cloudMove))
							return;
						if (disTemp > _iterDIsAndThread[iterId])
						{
							return;
						}
						int pointId = _corrNum.fetch_add(1);
						if (pointId < 0 || pointId >= _disCorrespond.size() || pointId >= _cloudCorr.size())
						{
							std::cout << "wrong pointId < 0 || pointId >= _disCorrespond.size() || pointId >= _cloudCorr.size() " << std::endl;
							return;
						}
						_disCorrespond[pointId] = disTemp;

						///<判断这个点是要靠插值找对应点还是直接靠某个点找对应点
						Eigen::Vector2f pointMoveProject = pointMoveProjectOri.cast<float>();
						pointMoveProject(1) -= _cloudFixCopy->get_viewRadialY();///<减cloudFixed.get_viewRadialY()是为了把坐标系移动到以像素中心点为原点的坐标系之下
						pointMoveProject(0) -= _cloudFixCopy->get_viewRadialX();///<减cloudFixed.get_viewRadialX()是为了把坐标系移动到以像素中心点为原点的坐标系之下
						const Eigen::Vector2i& leftUpPix = Eigen::Vector2i(int(pointMoveProject(0)), int(pointMoveProject(1)));

						int imageWidth = _cloudFixCopy->get_image_width();
						int pointIdLeftUp = leftUpPix(1) * imageWidth + leftUpPix(0);///<要明确每个点的影响区域，也就是说明确定义落在每个点像素位置的定义
						int pointIdRightUp = pointIdLeftUp + 1;
						int pointIdLeftDown = pointIdLeftUp + imageWidth;
						int pointIdRightDown = pointIdLeftDown + 1;
						_cloudCorr[pointId] = Eigen::Vector4i(pixPointBelongTo, cloudId, 0, pixPointBelongTo);

					}, tbb::auto_partitioner());
			});
		_correspondNum = _corrNum;
		if (_corrNum <= 0)
		{
			disAvg = 1e6;
			return;
		}

		///<计算对应点平均残差
		disAvg = computer_disAvg(iterId, residualLimit);
		};
	auto write_corr_pt = [](const std::string& path, int iterNum,
		const PointImage& fix, const PointImage& move, int corrCount,
		std::vector<Eigen::Vector4i>& corrPtMap,
		const RigidMatrix& currentRt, const Eigen::Vector3d& focus, const double scale) {
			char t[512];
			//sprintf(t, "moveCloud_ICP_%d.asc", iterNum);
			//write_asc(path + t, move, currentRt);
			sprintf(t, "corr_%d.obj", iterNum);
			std::string fileName = path + t;
			std::ofstream output; output.open(fileName.c_str());
			int vaildNum(0);
			auto get_corr_pt = [](const PointImage& fix, const PointImage& move,
				const Eigen::Vector4i& ptCoor,
				const RigidMatrix& currentRt, const CameraInParam& camPar, const Eigen::Vector3d& fixFocus, const double scale,
				Eigen::Vector3d& pointfixed, Eigen::Vector3d& nrvlfixed, Eigen::Vector3d& pointMove, Eigen::Vector3d& nrvMove) {
					const PointImage& cloudFixCopy = fix;
					const PointImage& cloudMoveCopy = move;
					if (ptCoor(0) < 0 || ptCoor(0) >= cloudFixCopy.get_vn() || ptCoor(1) >= cloudMoveCopy.get_vn() || ptCoor(1) < 0)
					{
						return false;
					}
					Eigen::Vector3d oneMovePoint = cloudMoveCopy.get_vCoord(ptCoor(1)).cast<double>();
					Eigen::Vector3d oneMovePointNrv = cloudMoveCopy.get_vNrv(ptCoor(1)).cast<double>();
					nrvlfixed = cloudFixCopy.get_vNrv(ptCoor(0)).cast<double>();
					pointfixed = cloudFixCopy.get_vCoord(ptCoor(0)).cast<double>() - fixFocus; pointfixed *= scale;///<归一化操作
					pointMove = (currentRt * oneMovePoint).cast<double>() - fixFocus;
					pointMove *= scale;///<归一化操作	
					nrvMove = currentRt.transform_normal(oneMovePointNrv);
					return true;
				};

			for (int numId = 0; numId < corrCount; ++numId)
			{
				Eigen::Vector3d movePoint, moveNrv, fixPoint, normalfixed;
				if (!get_corr_pt(fix, move, corrPtMap[numId], currentRt, fix.get_camPar(), focus, scale, fixPoint,
					normalfixed, movePoint, moveNrv))
				{
					continue;
				}
				movePoint /= scale;
				fixPoint /= scale;
				movePoint += focus;
				fixPoint += focus;
				Eigen::Vector3d thisMiddlePoint = (fixPoint + movePoint) * 0.5;
				output << "v" << "\t" << fixPoint(0) << "\t" << fixPoint(1) << "\t" << fixPoint(2) << std::endl;
				output << "v" << "\t" << thisMiddlePoint(0) << "\t" << thisMiddlePoint(1) << "\t" << thisMiddlePoint(2) << std::endl;
				output << "v" << "\t" << movePoint(0) << "\t" << movePoint(1) << "\t" << movePoint(2) << std::endl;
				++vaildNum;
			}
			for (int faceId = 0; faceId < vaildNum; ++faceId)
			{
				output << "f" << "\t" << (faceId * 3 + 1) << "\t" << (faceId * 3 + 2) << "\t" << (faceId * 3 + 3) << std::endl;
			}
			output.close();
		};
	auto error_correspond_delete = [](const Cloud& fixCloud, const std::vector<bool>& fixValid,
		const Cloud& moveCloud, const std::vector<int>& moveValidId,
		const RigidMatrix& currentRt, const CameraInParam& fixCamPar,
		const Eigen::Vector2i& imgSize, const Eigen::Vector2f& viewRad, int codeNum, float corrDisThre,
		float intToFloat,
		int& corrPtCount,
		std::vector<float>& corrPtDisSet, float& disAvg, std::vector<Eigen::Vector4i>& corrPtInfo)
		{
			//AD_SCOPE_LOG_WITHOUT_CHECK_MEM("error_correspond_delete");
			corrPtDisSet.assign(corrPtDisSet.size(), 0);
			int movePointNum = moveValidId.size();
			corrPtCount = 0;
			int imageWidth = imgSize[0], imageHeight = imgSize[1];
			std::atomic<long long>allDis;   allDis = 0;
			std::atomic<int> corrPtC;   corrPtC = 0;
			struct coorRepeatRemove
			{
			public:
				coorRepeatRemove()
				{
					minDid = 1e6;
				}

				~coorRepeatRemove()
				{

				}

				float minDid = 1e6;
				tbb::spin_mutex _poolLock;
			};
			std::vector<coorRepeatRemove> repeatRecord(fixValid.size());
			auto find_corr_pt_sparse = [](const Cloud& fixCld, const std::vector<bool>& fixValid, std::vector<coorRepeatRemove>& fixRes,
				const Cloud& moveCld, const std::vector<int>& moveValidId,
				const CameraInParam& camPar, const RigidMatrix& currentRt, int validId,
				const Eigen::Vector2i& imgSize, const Eigen::Vector2f& viewRad, float corrDisT,
				Eigen::Vector2f& fixUV, int& fixPtId, float& res) {
					int ptId = moveValidId[validId];
					if (ptId < 0 || ptId >= moveCld.get_vn())
					{
						return false;
					}

					const Eigen::Vector3f& pointMoveCount = currentRt * moveCld.get_vCoord(ptId);
					const Eigen::Vector3f& normalMove = currentRt.transform_normal(moveCld.get_vNrv(ptId));
					camPar.point_to_image(pointMoveCount, fixUV);

					//<先过滤边缘点
					int imageWidth = imgSize[0];
					int imageHeight = imgSize[1];
					if (fixUV(0) < 5 || fixUV(0) >= imageWidth - 5 ||
						fixUV(1) < 5 || fixUV(1) >= imageHeight - 5)
					{
						return false;
					}
					//<查找对应点所在像素位置
					Eigen::Vector2f pointMoveProject = fixUV;
					pointMoveProject(1) += (-viewRad[1]);
					pointMoveProject(0) += (-viewRad[0]);
					fixPtId = int(pointMoveProject(1)) * imageWidth + int(pointMoveProject(0));
					int fixNear = int(pointMoveProject(1) + 0.5) * imageWidth + int(pointMoveProject(0) + 0.5);
					if (!fixValid[fixPtId] && !fixValid[fixNear])
						return false;

					int pointIdLeftUp = fixPtId;
					int pointIdRightUp = fixPtId + 1;
					int pointIdLeftDown = fixPtId + 1 * imageWidth;
					int pointIdRightDown = fixPtId + 1 * imageWidth + 1;

					const Eigen::Vector3f& pointLeftUp = fixCld.get_vCoord(pointIdLeftUp);
					const Eigen::Vector3f& pointRightUp = fixCld.get_vCoord(pointIdRightUp);
					const Eigen::Vector3f& pointLeftDown = fixCld.get_vCoord(pointIdLeftDown);
					const Eigen::Vector3f& pointRightDown = fixCld.get_vCoord(pointIdRightDown);

					if (abs(pointLeftUp(2) - pointRightUp(2)) > 5 || abs(pointLeftUp(2) - pointRightUp(2)) > 5 ||
						abs(pointLeftUp(2) - pointLeftDown(2)) > 5 || abs(pointLeftUp(2) - pointRightDown(2)) > 5)
					{
						int fixPro = fixPtId;
						fixPtId = fixNear;
						Eigen::Vector3f pointCorr = fixCld.get_vCoord(fixPtId);
						Eigen::Vector3f normalCorr = fixCld.get_vNrv(fixPtId);
						if (pointCorr.isZero())
						{
							fixPtId = fixPro;
							pointCorr = fixCld.get_vCoord(fixPtId);
							normalCorr = fixCld.get_vNrv(fixPtId);
						}

						const Eigen::Vector3f& subResult = pointMoveCount - pointCorr;
						if (subResult.norm() > corrDisT)
						{
							return false;
						}

						if (normalMove.dot(normalCorr) < 0.9)
							return false;

						res = fabs(subResult.dot(normalCorr));
						coorRepeatRemove& remover = fixRes[fixPtId];
						bool flag = false;
						remover._poolLock.lock();
						if (res < remover.minDid)
						{
							remover.minDid = res;
							flag = true;
						}
						remover._poolLock.unlock();
						return flag;
					}

					const Eigen::Vector3f& normalLeftUp = fixCld.get_vNrv(pointIdLeftUp);
					const Eigen::Vector3f& normalRightUp = fixCld.get_vNrv(pointIdRightUp);
					const Eigen::Vector3f& normalLeftDown = fixCld.get_vNrv(pointIdLeftDown);
					const Eigen::Vector3f& normalRightDown = fixCld.get_vNrv(pointIdRightDown);

					double rata = pointMoveProject(0) - int(pointMoveProject(0));///<在X插值方向上的比例
					double xUp = double(1.0) / double(pointLeftUp(2)) + (double(1.0) / double(pointRightUp(2)) - double(1.0) / double(pointLeftUp(2))) * rata;
					const Eigen::Vector3d& normalUp = normalLeftUp.cast<double>() + (normalRightUp.cast<double>() - normalLeftUp.cast<double>()) * rata;
					double xDown = double(1.0) / double(pointLeftDown(2)) + (double(1.0) / double(pointRightDown(2)) - double(1.0) / double(pointLeftDown(2))) * rata;
					const Eigen::Vector3d& normalDown = normalLeftDown.cast<double>() + (normalRightDown.cast<double>() - normalLeftDown.cast<double>()) * rata;
					rata = pointMoveProject(1) - int(pointMoveProject(1));
					double depthResult = double(1.0) / (xUp + (xDown - xUp) * rata);
					Eigen::Vector3f nrvIntePo = (normalUp + (normalDown - normalUp) * rata).cast<float>();
					nrvIntePo.normalize();
					Eigen::Vector3f ptIntePo;
					camPar.depth_to_point(float(depthResult), fixUV, ptIntePo);
					const Eigen::Vector3f& subResult = pointMoveCount - ptIntePo;
					if (subResult.norm() > corrDisT)
						return false;

					if (normalMove.dot(nrvIntePo) < 0.9)
						return false;
					res = fabs(subResult.dot(nrvIntePo));
					coorRepeatRemove& remover = fixRes[fixPtId];
					bool flag = false;
					remover._poolLock.lock();
					if (res < remover.minDid)
					{
						remover.minDid = res;
						flag = true;
					}
					remover._poolLock.unlock();
					return flag;
				};
			std::vector<Eigen::Vector2i> fixCorr(fixCloud.get_vn(), Eigen::Vector2i::Zero());
			disAvg = 0;
			tbb::task_arena threadLimit(codeNum);
			threadLimit.execute([&]
				{
					tbb::parallel_for(0, movePointNum, [&](size_t pointIndex)
						{
							int cloudId = moveValidId[pointIndex];
							Eigen::Vector2f pointMoveProject;

							float minRes = 1e6; int minId;

							if (!find_corr_pt_sparse(fixCloud, fixValid, repeatRecord,
								moveCloud, moveValidId, fixCamPar, currentRt, pointIndex, imgSize,
								viewRad, corrDisThre, pointMoveProject, minId, minRes))
								return;
							if (fixCorr[minId][0] > 1)
							{
								allDis.fetch_add(-corrPtDisSet[fixCorr[minId][1]] * intToFloat);
								allDis.fetch_add(minRes * intToFloat);
								corrPtInfo[fixCorr[minId][1]] = Eigen::Vector4i(minId, cloudId, 0, minId);
								corrPtDisSet[fixCorr[minId][1]] = minRes;
								fixCorr[minId][0] = cloudId;
								return;
							}

							allDis.fetch_add(minRes * intToFloat);
							int corrId = corrPtC.fetch_add(1);
							fixCorr[minId][0] = cloudId;
							fixCorr[minId][1] = corrId;
							corrPtInfo[corrId] = Eigen::Vector4i(minId, cloudId, 0, minId);///<主要是为了测试输出
							corrPtDisSet[corrId] = minRes;///<主要是为了测试输出

						}, tbb::auto_partitioner());

				});
			corrPtCount = corrPtC;
			if (corrPtCount <= 0)
			{
				disAvg = 1e6;
				return;
			}
			float multiTemp = float(corrPtC) * float(intToFloat);
			disAvg = float(allDis) / multiTemp;
		};
	auto calculate_rt = [&](
		const std::vector<float>& corrDis, const std::vector<Eigen::Vector4i>& corrPtInfo,
		const PointImage& fixCld, const PointImage& moveCld, const RigidMatrix& currentRt,
		const Eigen::Vector3d fixFocus, float scale, float disThreshold,
		Eigen::Matrix<double, 6, 6>& covMatGlo,
		Eigen::Matrix<double, 6, 1>& covMatGloTr,
		int codeNum, int corrCount, RigidMatrix& resRt) {
			auto get_corr_pt = [](Eigen::Vector3d& pointfixed, Eigen::Vector3d& normalfixed, Eigen::Vector3d& pointMove,
				const Cloud& fixCld, const Cloud& moveCld,
				const RigidMatrix& currentRt, const CameraInParam& fixCamPar,
				const Eigen::Vector2f& viewRad, const Eigen::Vector2f& imgSize,
				const Eigen::Vector3d& fixFocus, float scale,
				const Eigen::Vector4i& corrIndex, const float depthLimit) {

					if (corrIndex(0) < 0 || corrIndex(0) >= fixCld.get_vn() || corrIndex(1) >= moveCld.get_vn() || corrIndex(1) < 0)
					{
						return false;
					}
					Eigen::Vector3d oneMovePoint = moveCld.get_vCoord(corrIndex(1)).cast<double>();
					if (corrIndex(2))
					{
						pointMove = currentRt * oneMovePoint;
						Eigen::Vector2d pointMoveProjectOri;///<像平面投影点
						fixCamPar.point_to_image(pointMove, pointMoveProjectOri);
						Eigen::Vector2d pointMoveProject = pointMoveProjectOri;
						pointMoveProject(1) -= viewRad[1];///<减cloudFixed.get_viewRadialY()是为了把坐标系移动到以像素中心点为原点的坐标系之下
						pointMoveProject(0) -= viewRad[0];///<减cloudFixed.get_viewRadialX()是为了把坐标系移动到以像素中心点为原点的坐标系之下
						Eigen::Vector2i leftUpPix;///<插值左上角起始点的图像坐标，在四个点中，点像素坐标X+Y最小的点。
						leftUpPix(1) = int(pointMoveProject(1));
						leftUpPix(0) = int(pointMoveProject(0));
						int pointIdLeftUp = corrIndex(0);///<要明确每个点的影响区域，也就是说明确定义落在每个点像素位置的定义
						int pointIdRightUp = pointIdLeftUp + 1;
						int pointIdLeftDown = pointIdLeftUp + imgSize[0];
						int pointIdRightDown = pointIdLeftDown + 1;

						const Eigen::Vector3f& pointLeftUp = fixCld.get_vCoord(pointIdLeftUp); const Eigen::Vector3f& pointRightUp = fixCld.get_vCoord(pointIdRightUp);
						const Eigen::Vector3f& pointLeftDown = fixCld.get_vCoord(pointIdLeftDown); const Eigen::Vector3f& pointRightDown = fixCld.get_vCoord(pointIdRightDown);

						//考虑用于插值的四个点之间的深度差，如果深度差较大则认为当前对应点无效
						if (abs(pointLeftUp(2) - pointRightUp(2)) > depthLimit || abs(pointLeftUp(2) - pointRightUp(2)) > depthLimit ||
							abs(pointLeftUp(2) - pointLeftDown(2)) > depthLimit || abs(pointLeftUp(2) - pointRightDown(2)) > depthLimit)
							return false;

						const Eigen::Vector3f& normalLeftUp = fixCld.get_vNrv(pointIdLeftUp);  const Eigen::Vector3f& normalRightUp = fixCld.get_vNrv(pointIdRightUp);
						const Eigen::Vector3f& normalLeftDown = fixCld.get_vNrv(pointIdLeftDown); const Eigen::Vector3f& normalRightDown = fixCld.get_vNrv(pointIdRightDown);

						double rata = pointMoveProject(0) - leftUpPix(0);///<在X插值方向上的比例
						double xUp = double(1.0) / double(pointLeftUp(2)) + (double(1.0) / double(pointRightUp(2)) - double(1.0) / double(pointLeftUp(2))) * rata;
						const Eigen::Vector3d& normalUp = normalLeftUp.cast<double>() + (normalRightUp.cast<double>() - normalLeftUp.cast<double>()) * rata;
						double xDown = double(1.0) / double(pointLeftDown(2)) + (double(1.0) / double(pointRightDown(2)) - double(1.0) / double(pointLeftDown(2))) * rata;
						const Eigen::Vector3d& normalDown = normalLeftDown.cast<double>() + (normalRightDown.cast<double>() - normalLeftDown.cast<double>()) * rata;
						rata = pointMoveProject(1) - leftUpPix(1);
						double depthResult = double(1.0) / (xUp + (xDown - xUp) * rata);
						normalfixed = normalUp + (normalDown - normalUp) * rata;  normalfixed.normalize();///<切莫忘记归一
						fixCamPar.depth_to_point(depthResult, pointMoveProjectOri, pointfixed);
						///<在这个拼接过程中，点云数据都必须在相机坐标系之下，所以点的Z坐标必须大于0
						pointfixed -= fixFocus; pointfixed *= scale;///<归一化操作
						pointMove -= fixFocus; pointMove *= scale;///<归一化操作
					}
					else
					{
						normalfixed = fixCld.get_vNrv(corrIndex(0)).cast<double>();
						pointfixed = fixCld.get_vCoord(corrIndex(0)).cast<double>() - fixFocus; pointfixed *= scale;///<归一化操作
						pointMove = currentRt * oneMovePoint - fixFocus;  pointMove *= scale;///<归一化操作
					}
					return true;

				};
			auto getmat = [&](float errorDis, const Eigen::Vector4i& cloudCorr,
				const PointImage& fixCld, const PointImage& moveCld, const RigidMatrix& currentRt, const Eigen::Vector3d& fixFocus, float scale,
				float limit, Eigen::Matrix<double, 6, 1>& covMatBThread, Eigen::Matrix<double, 6, 6>& covMatThread)
				{
					if (errorDis > limit || errorDis < Ad_F_EPS)
					{
						return;
					}
					Eigen::Vector3d pointfixed, normalfixed, pointmove;
					if (!get_corr_pt(pointfixed, normalfixed, pointmove, fixCld, moveCld, currentRt, fixCld.get_camPar(),
						Eigen::Vector2f(fixCld.get_viewRadialX(), fixCld.get_viewRadialY()), Eigen::Vector2f(fixCld.get_image_width(), fixCld.get_image_height()),
						fixFocus, scale, cloudCorr, 1.0))
					{
						return;
					}
					double weight = moveCld.get_vWeight(cloudCorr(1));
					double weightFix = fixCld.get_vWeight(cloudCorr(0));
					weight *= weightFix;
					Eigen::Matrix<double, 7, 1> rowTemp; rowTemp.setZero();
					rowTemp.block<3, 1>(0, 0) = weight * pointmove.cross(normalfixed);
					rowTemp.block<3, 1>(3, 0) = weight * normalfixed;
					rowTemp[6] = weight * normalfixed.dot(pointfixed - pointmove);
					covMatBThread.setZero();   covMatThread.setZero();
					for (int rows = 0; rows < 6; ++rows)
					{
						for (int cols = rows; cols < 7; ++cols)
						{
							if (cols == 6)
							{
								covMatBThread(rows, 0) = rowTemp[rows] * rowTemp[6];
							}
							else
							{
								covMatThread(cols, rows) = covMatThread(rows, cols) = rowTemp[rows] * rowTemp[cols];
							}
						}
					}
				};
			getmat_parallel(disThreshold);///<计算AX=B矩阵

			//covMatGlo.setZero();
			//covMatGloTr.setZero();
			//Eigen::Matrix<double, 6, 6> covMatGloTmp; covMatGloTmp.setZero();
			//Eigen::Matrix<double, 6, 1> covMatGloTrTmp; covMatGloTrTmp.setZero();
			//codeNum = 1;
			//int blockSize = ceil(float(corrCount) / float(codeNum));
			//tbb::spin_mutex _poolLock;
			//	parallel_for(tbb::blocked_range<size_t>(0, codeNum),
			//		[&](const tbb::blocked_range<size_t>& t) {
			//		for (size_t i = t.begin(); i != t.end(); ++i)
			//		{
			//			Eigen::Matrix<double, 6, 1> covMatB; covMatB.setZero();
			//			Eigen::Matrix<double, 6, 6> covMat; covMat.setZero();
			//			for (int blockInnerId = 0; blockInnerId < blockSize; ++blockInnerId)
			//			{
			//				int corrPtId = blockInnerId + blockSize * i;
			//				if (corrPtId >= corrCount)
			//					break;
			//				Eigen::Matrix<double, 6, 1> covMatBThread;
			//				covMatBThread.setZero();
			//				Eigen::Matrix<double, 6, 6> covMatThread;
			//				covMatThread.setZero();

			//				getmat(corrDis[corrPtId], corrPtInfo[corrPtId],
			//					fixCld, moveCld, currentRt, fixFocus, scale, disThreshold, covMatBThread, covMatThread);

			//				covMatB += covMatBThread;
			//				covMat += covMatThread;
			//			}
			//			_poolLock.lock();
			//			covMatGloTmp += covMat;
			//			covMatGloTrTmp += covMatB;
			//			_poolLock.unlock();
			//		}
			//	});
			//	//covMatGlo = covMatGloTmp;
			//	covMatGloTr = covMatGloTrTmp;
			float det = covMatGlo.determinant();
			//if (ADan(det))
			//{
			//	//AD_LOG(err) << "Icp False covMat.determinant() is too small ";
			//	return false;
			//}
			//calculate rt
			Eigen::Matrix<double, 6, 1> result = covMatGlo.llt().solve(covMatGloTr);
			Eigen::Matrix3d Rinc = (Eigen::Matrix3d)Eigen::AngleAxisd(result(2), Eigen::Vector3d::UnitZ()) * Eigen::AngleAxisd(result(1), Eigen::Vector3d::UnitY()) * Eigen::AngleAxisd(result(0), Eigen::Vector3d::UnitX());
			Eigen::Vector3d tinc = result.tail<3>();
			tinc = tinc + (fixFocus - Rinc * fixFocus);
			RigidMatrix rtIterSignal;
			rtIterSignal.set_rotation(Rinc); rtIterSignal.set_translation(tinc);
			resRt = rtIterSignal * currentRt;
			Eigen::Matrix3d& thisRoation = resRt.get_rotation();
			Eigen::Vector3d tempVector;
			rodrigures(thisRoation, tempVector);
			rodrigures(tempVector, thisRoation);
			return true;
		};
	for (int iterId(0); iterId < _iterNum; ++iterId)
	{
		if (iterId < _iterNumFixed)
		{
			_sampleRata = 1;// _spacksampleRata;
		}
		else
		{
			if (iterId > _iterNumFixed)
			{
				disAVGPre = disAvg;
			}
			_sampleRata = 1;
		}
		{///<查找对应点
			//find_corr_pt(iterId, residualLimit, disAvg);
			//AD_SCOPE_LOG_WITHOUT_CHECK_MEM("find_correspond_sparse_parallel");
			find_correspond_sparse_parallel(*_cloudFixCopy, _fixCloudVaildMap, *_cloudMoveCopy,
				_cloudMoveVaildIdRecord, _rtIterNow, _cloudFixCopy->get_camPar(),
				Eigen::Vector2f(_cloudFixCopy->get_viewRadialX(), _cloudFixCopy->get_viewRadialY()),
				Eigen::Vector2i(_cloudFixCopy->get_image_width(), _cloudFixCopy->get_image_height()),
				_iterDIsAndThread[iterId], _icpDelRata[iterId], _sampleRata, _codeNumSet, _correspondNum,
				residualLimit, disAvg, _disCorrespond, _cloudCorr);
			//find_correspond_parallel(iterId, residualLimit, disAvg);

		}///<查找对应点

		if (fabs(disAvg) < 1e-6)
		{
			//AD_LOG(warn) << "Error!!!! icp failed because average distance = 0";
			std::cout << "Error!!!! icp failed because average distance = 0" << std::endl;
			return RetVal_ILLEGAL_INPUT;
		}
		if (_correspondNum <= 0)
		{
			//AD_LOG(warn) << "icp False correspondNum = 0";
			printf("icp False correspondNum = 0 \n");
			_residual = 1e6;
			return RetVal_MULTIPLY_REGIONS;
		}
		if (_isDebug)
		{
			std::cout << "correspondNum = " << _correspondNum << std::endl;
			std::cout << "disAvg = " << disAvg << std::endl;
		}
		if (iterId < _iterNumFixed)
		{
			if (!prepare_for_next_inter(residualLimit))///<求取当前找到对应点计算得到的变换
			{
				_residual = 1e6;
				return RetVal_RUNNING_ERROR;
			}
			if (_isDebug)
			{
				write_corr_pt(_outputPath, iterId,
					cloudFixed, cloudMove, _correspondNum, _cloudCorr, _rtIterNow, _focuseFixCloud, _scale);
			}
			continue;
		}
		if (disAvg < disMin)
		{
			disMin = disAvg;
			_fineRtRecord = _rtIterNow;
			wrostThanBeforeNum = 0;
		}
		else
		{
			++wrostThanBeforeNum;
		}
		if (wrostThanBeforeNum == _converNum || iterId == _iterNum - 1 || (fabs(disAvg - disAVGPre) < 0.05 * disAVGPre && disAVGPre < _disAvgThread))
		{
			if (_isDebug)
			{
				write_corr_pt(_outputPath, iterId, cloudFixed, cloudMove, _correspondNum, _cloudCorr, _rtIterNow, _focuseFixCloud, _scale);
			}
			_corrPoint[0] = _correspondNum;
			_corrPoint[1] = _IcpRataRay(0) * vaildNumFixed;
			_corrPoint[2] = _IcpRataRay(1) * vaildNumMove;

			//SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6> >solver(_covMat);
			//VectorXd evalsReal = solver.eigenvalues();
			//float minEigenValue = evalsReal(0);
			//for (int eigenId = 1; eigenId < 6; ++eigenId)
			//{
			//	const double&value = evalsReal(eigenId);
			//	if (value > minEigenValue)
			//	{
			//		continue;
			//	}
			//	minEigenValue = value;
			//}
			////if (minEigenValue < _stableThreadhold)
			//float stableRate = evalsReal[0] / minEigenValue;
			//if(stableRate > 300)
			//{
			//	_isStable = false;
			//	//AD_LOG(info) << "this is a unstable , icp may fail.";
			//	printf("this is a unstable , icp may fail. %f < %f \n", minEigenValue, _stableThreadhold);
			//}
			_correspondNum = 0;
			float colorResidualAvg;
			error_correspond_delete(*_cloudFixCopy, _fixCloudVaildMap, *_cloudMoveCopy,
				_cloudMoveVaildIdRecord, _fineRtRecord, _cloudFixCopy->get_camPar(),
				Eigen::Vector2i(_cloudFixCopy->get_image_width(), _cloudFixCopy->get_image_height()),
				Eigen::Vector2f(_cloudFixCopy->get_viewRadialX(), _cloudFixCopy->get_viewRadialY()),
				_codeNumSet, _iterDIsAndThread[0], _tbbfloattoint, _correspondNum, _disCorrespond, disAvg, _cloudCorr);
			//error_correspond_detect_parallel(disAvg, colorResidualAvg, isCheckAllPoint);
			_residual = disAvg;
			if (_isDebug)
			{
				_rtIterNow = _fineRtRecord;
				std::cout << "correspondNum = " << _correspondNum << std::endl;
				std::cout << "disAvg = " << disAvg << std::endl;
				//AD_LOG(info) << "correspondNum = " << _correspondNum << "disAvg = " << disAvg;
			}
			if (disAvg < _disAvgThread)
			{
				//AD_LOG(trace) << "disAvg = " << disAvg << " < " << _disAvgThread;
				if (/*_correspondNum > _corrPoint[1] &&*/ _correspondNum > _corrPoint[2])
				{
					///<用所有误差小于收敛阈值的点的总数作为两片点是否收敛的判断准则更加合理些
					rtReslut = _fineRtRecord;
					if (_isDebug)
					{
						std::cout << "iterId time = " << iterId << std::endl;
					}

					if (isSlippageAnalysis)
					{
						bool flag = slippage_analysis(rtReslut, true);
						if (!flag)
							return RetVal_RUNNING_ERROR;
					}
					return RetVal_OK;
				}
				else
				{
					//AD_LOG(info) << "icp False, vaildCorrNum too smal \n" << 
						//"corrThresholdCloudFix = "<< _corrPoint[1] << "corrThresholdRaCloudMove = " << _corrPoint[2] <<
						//"_IcpRataRay(0) = " << _IcpRataRay(0) << "_IcpRataRay(1) = " << _IcpRataRay(1) << "vaildCorrNum = " << _correspondNum;
					printf("icp False , vaildCorrNum too small \n");
					printf("corrThresholdCloudFix = %f    corrThresholdRaCloudMove = %f \n", _corrPoint[1], _corrPoint[2]);
					printf("_IcpRataRay(0) = %f     _IcpRataRay(1) = %f  \n", _IcpRataRay(0), _IcpRataRay(1));
					printf("vaildCorrNum = %d \n", _correspondNum);
					_residual = disAvg;
					return RetVal_MULTIPLY_REGIONS;
				}
			}
			else
			{
				//AD_LOG(info) << "icp False , because disAvg > disThread \n" <<
					//"disAvg = " << disAvg<< "disThread = " << _disAvgThread;
				printf("icp False , because disAvg > disThread\n");
				printf("disAvg = %f   disThread = %f \n", disAvg, _disAvgThread);
				_residual = disAvg;
				rtReslut = _fineRtRecord;
				return RetVal_MULTIPLY_REGIONS;
			}

		}

		///<如果上一次迭代没有收敛，再准备下一次的迭代，免得重复计算
		if (!prepare_for_next_inter(residualLimit))///<求取当前找到对应点计算得到的变换
			//if(!calculate_rt(_disCorrespond, _cloudCorr, *_cloudFixCopy, *_cloudMoveCopy, _rtIterNow, _focuseFixCloud,
			//	_scale, residualLimit, _covMat, _covMatT, _codeNumSet, _correspondNum, _rtIterNow))
		{
			_residual = 1e6;
			return RetVal_RUNNING_ERROR;
		}
		if (_isDebug)
		{
			write_corr_pt(_outputPath, iterId, cloudFixed, cloudMove, _correspondNum, _cloudCorr, _rtIterNow, _focuseFixCloud, _scale);
		}

	}
	return RetVal_MULTIPLY_REGIONS;
}

void IcpBaseOnCam::find_correspond_sparse_parallel(
	const Cloud& cloudFix, const std::vector<bool>& fixValid,
	const Cloud& cloudMove, const std::vector<int>& moveValidId,
	const RigidMatrix& curretRt,
	const CameraInParam& fixCamPar, const Eigen::Vector2f& viewRad, const Eigen::Vector2i& imgSize,
	float corrDisThreshold, float corrDisDelRate, int sampleRate, int codeNum,
	int& corrPtCount, float& residualLimit, float& disAvg, std::vector<float>& corrDisSet, std::vector<Eigen::Vector4i>& corrPtRecord)
{
	corrDisSet.assign(corrDisSet.size(), 0);
	corrPtRecord.assign(corrDisSet.size(), Eigen::Vector4i::Zero());
	corrPtCount = 0;///<对应点个数计数清零
	sampleRate = std::max(sampleRate, 1);
	int countNum = static_cast<int>(moveValidId.size()) / sampleRate;
	if (countNum <= 0)
	{
		disAvg = 1e6;
		return;
	}

	struct SparseCorrespondenceCandidate
	{
		bool valid = false;
		int fixPointId = -1;
		int movePointId = -1;
		float residual = 0.0F;
		bool interpolated = true;
	};
	std::vector<SparseCorrespondenceCandidate> candidates(static_cast<size_t>(countNum));

	auto find_corr_pt_sparse = [](const Cloud& fixCld, const std::vector<bool>& fixValid,
		const Cloud& moveCld,
		const CameraInParam& camPar, const RigidMatrix& currentRt, int ptId,
		const Eigen::Vector2i& imgSize, const Eigen::Vector2f& viewRad, float corrDisT,
		Eigen::Vector2f& fixUV, int& fixPtId, float& res, bool& isIntPlo) {
			if (ptId < 0 || ptId >= moveCld.get_vn())
			{
				return false;
			}
			Eigen::Vector3d pointMoveCount = moveCld.get_vCoord(ptId).cast<double>();
			pointMoveCount = currentRt * pointMoveCount;
			const Eigen::Vector3f& normalMove = currentRt.transform_normal(moveCld.get_vNrv(ptId));
			Eigen::Vector2d fixdouble;
			camPar.point_to_image(pointMoveCount, fixdouble);
			fixUV = fixdouble.cast<float>();
			//<先过滤边缘点
			int imageWidth = imgSize[0];
			int imageHeight = imgSize[1];
			if (fixUV(0) < 5 || fixUV(0) >= imageWidth - 5 ||
				fixUV(1) < 5 || fixUV(1) >= imageHeight - 5)
			{
				return false;
			}
			//<查找对应点所在像素位置
			Eigen::Vector2f pointMoveProject = fixUV;
			pointMoveProject(1) += (-viewRad[1]);
			pointMoveProject(0) += (-viewRad[0]);
			fixPtId = int(pointMoveProject(1)) * imageWidth + int(pointMoveProject(0));
			int fixPtNear = int(pointMoveProject(1) + 0.5) * imageWidth + int(pointMoveProject(0) + 0.5);
			if (!fixValid[fixPtId] && !fixValid[fixPtNear])
			{
				return false;
			}

			int pointIdLeftUp = fixPtId;
			int pointIdRightUp = fixPtId + 1;
			int pointIdLeftDown = fixPtId + 1 * imageWidth;
			int pointIdRightDown = fixPtId + 1 * imageWidth + 1;

			const Eigen::Vector3f& pointLeftUp = fixCld.get_vCoord(pointIdLeftUp);
			const Eigen::Vector3f& pointRightUp = fixCld.get_vCoord(pointIdRightUp);
			const Eigen::Vector3f& pointLeftDown = fixCld.get_vCoord(pointIdLeftDown);
			const Eigen::Vector3f& pointRightDown = fixCld.get_vCoord(pointIdRightDown);

			if (abs(pointLeftUp(2) - pointRightUp(2)) > 5 || abs(pointLeftUp(2) - pointRightUp(2)) > 5 ||
				abs(pointLeftUp(2) - pointLeftDown(2)) > 5 || abs(pointLeftUp(2) - pointRightDown(2)) > 5)
			{
				int fixPro = fixPtId;
				fixPtId = int(pointMoveProject(1) + 0.5) * imageWidth + int(pointMoveProject(0) + 0.5);
				Eigen::Vector3f pointCorr = fixCld.get_vCoord(fixPtId);
				Eigen::Vector3f normalCorr = fixCld.get_vNrv(fixPtId);
				if (pointCorr.isZero())
				{
					fixPtId = fixPro;
					pointCorr = fixCld.get_vCoord(fixPtId);
					normalCorr = fixCld.get_vNrv(fixPtId);
				}
				const Eigen::Vector3f& subResult = pointMoveCount.cast<float>() - pointCorr;
				if (subResult.norm() > corrDisT)
				{
					return false;
				}

				if (normalMove.dot(normalCorr) < 0.9)
				{
					return false;
				}

				res = fabs(subResult.dot(normalCorr));
				isIntPlo = false;
				return true;
			}

			const Eigen::Vector3f& normalLeftUp = fixCld.get_vNrv(pointIdLeftUp);
			const Eigen::Vector3f& normalRightUp = fixCld.get_vNrv(pointIdRightUp);
			const Eigen::Vector3f& normalLeftDown = fixCld.get_vNrv(pointIdLeftDown);
			const Eigen::Vector3f& normalRightDown = fixCld.get_vNrv(pointIdRightDown);

			double rata = pointMoveProject(0) - int(pointMoveProject(0));///<在X插值方向上的比例
			double xUp = double(1.0) / double(pointLeftUp(2)) + (double(1.0) / double(pointRightUp(2)) - double(1.0) / double(pointLeftUp(2))) * rata;
			const Eigen::Vector3d& normalUp = normalLeftUp.cast<double>() + (normalRightUp.cast<double>() - normalLeftUp.cast<double>()) * rata;
			double xDown = double(1.0) / double(pointLeftDown(2)) + (double(1.0) / double(pointRightDown(2)) - double(1.0) / double(pointLeftDown(2))) * rata;
			const Eigen::Vector3d& normalDown = normalLeftDown.cast<double>() + (normalRightDown.cast<double>() - normalLeftDown.cast<double>()) * rata;
			rata = pointMoveProject(1) - int(pointMoveProject(1));
			double depthResult = double(1.0) / (xUp + (xDown - xUp) * rata);
			Eigen::Vector3f nrvIntePo = (normalUp + (normalDown - normalUp) * rata).cast<float>();
			nrvIntePo.normalize();
			Eigen::Vector3f ptIntePo;
			camPar.depth_to_point(float(depthResult), fixUV, ptIntePo);
			const Eigen::Vector3f& subResult = pointMoveCount.cast<float>() - ptIntePo;
			if (subResult.norm() > corrDisT)
			{
				return false;
			}
			if (normalMove.dot(nrvIntePo) < 0.9)
				return false;
			res = fabs(subResult.dot(nrvIntePo));
			isIntPlo = true;
			return true;

		};

	tbb::task_arena threadLimit(std::max(codeNum, 1));
	threadLimit.execute([&]
		{
			tbb::parallel_for(size_t(0), size_t(countNum), [&](size_t pointIndex)
				{
					int moveCloudId = pointIndex * sampleRate;
					int cloudId = moveValidId[moveCloudId];
					Eigen::Vector2f pointMoveProjectOri;///<像平面投影点
					int pixPointBelongTo;
					float disTemp;
					bool isInterPlo = true;
					if (!find_corr_pt_sparse(cloudFix, fixValid, cloudMove, fixCamPar, curretRt,
						cloudId, imgSize, viewRad, corrDisThreshold, pointMoveProjectOri, pixPointBelongTo, disTemp, isInterPlo))
						return;
					if (disTemp > corrDisThreshold)
					{
						return;
					}
					if (pixPointBelongTo < 0 || pixPointBelongTo >= static_cast<int>(cloudFix.get_vn()))
					{
						return;
					}
					auto& candidate = candidates[pointIndex];
					candidate.valid = true;
					candidate.fixPointId = pixPointBelongTo;
					candidate.movePointId = cloudId;
					candidate.residual = disTemp;
					candidate.interpolated = isInterPlo;

				}, tbb::auto_partitioner());
		});
	std::vector<int> bestCandidateForFix(cloudFix.get_vn(), -1);
	constexpr float residualTieEpsilon = 1.0e-7F;
	for (int candidateId = 0; candidateId < countNum; ++candidateId)
	{
		const auto& candidate = candidates[static_cast<size_t>(candidateId)];
		if (!candidate.valid)
		{
			continue;
		}
		int& currentBest = bestCandidateForFix[static_cast<size_t>(candidate.fixPointId)];
		if (currentBest < 0)
		{
			currentBest = candidateId;
			continue;
		}
		const auto& best = candidates[static_cast<size_t>(currentBest)];
		if (candidate.residual < best.residual - residualTieEpsilon ||
			(std::abs(candidate.residual - best.residual) <= residualTieEpsilon &&
				candidate.movePointId < best.movePointId))
		{
			currentBest = candidateId;
		}
	}
	for (int candidateId = 0; candidateId < countNum; ++candidateId)
	{
		const auto& candidate = candidates[static_cast<size_t>(candidateId)];
		if (!candidate.valid ||
			bestCandidateForFix[static_cast<size_t>(candidate.fixPointId)] != candidateId)
		{
			continue;
		}
		if (corrPtCount >= static_cast<int>(corrDisSet.size()) ||
			corrPtCount >= static_cast<int>(corrPtRecord.size()))
		{
			break;
		}
		corrDisSet[static_cast<size_t>(corrPtCount)] = candidate.residual;
		corrPtRecord[static_cast<size_t>(corrPtCount)] =
			Eigen::Vector4i(candidate.fixPointId,
				candidate.movePointId,
				candidate.interpolated ? 1 : 0,
				candidate.fixPointId);
		++corrPtCount;
	}
	if (corrPtCount <= 0)
	{
		disAvg = 1e6;
		return;
	}

	//<计算对应点平均残差
	auto compute_dis = [](const std::vector<float>& corrDis, int corrPtC,
		float corrDisDeleRate, int tbbFloatToInt, float& averageDis, float& limitRes) {
			float disAvg = 0;
			std::vector<float>disCorrespondCopy = corrDis;
			int nth = corrDisDeleRate * corrPtC, validNum(0);
			std::nth_element(&disCorrespondCopy[0], &disCorrespondCopy[0] + nth, &disCorrespondCopy[0] + corrPtC);
			limitRes = disCorrespondCopy[nth];

			for (int pointId = 0; pointId < corrPtC; ++pointId)
			{
				float oneResidual = corrDis[pointId];
				if (oneResidual > limitRes)
				{
					continue;
				}
				disAvg += (oneResidual * tbbFloatToInt);
				++validNum;
			}
			long long validConvert = (long long)(validNum) * (long long)(tbbFloatToInt);
			averageDis = disAvg / (float)(validConvert);
			return;

		};
	compute_dis(corrDisSet, corrPtCount, corrDisDelRate, 1e6, disAvg, residualLimit);
}
