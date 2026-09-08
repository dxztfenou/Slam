#include "ParticleTrack.h"
#include "Count_one_particle_tbb.h"
#include "Log.h"
#include <tbb/task_arena.h>
#include <tbb/parallel_for.h>
#include <chrono>

int picNumDebug(-1);
char t[512];
std::string path;
bool isDebug(0);

namespace {
class ScopedParticleSeconds
{
public:
	explicit ScopedParticleSeconds(double& targetSeconds)
		: targetSeconds_(targetSeconds),
		  start_(std::chrono::steady_clock::now())
	{
	}

	~ScopedParticleSeconds()
	{
		targetSeconds_ += std::chrono::duration<double>(
			std::chrono::steady_clock::now() - start_).count();
	}

private:
	double& targetSeconds_;
	std::chrono::steady_clock::time_point start_;
};

Eigen::Vector3f transformPointCached(const Eigen::Matrix3d& rotation,
	const Eigen::Vector3d& translation,
	const Eigen::Vector3f& point)
{
	return (rotation * point.cast<double>() + translation).cast<float>();
}

}

ParticleTrack::ParticleTrack(const float interDis, const int interNum, const std::string& outputPath
	, const int pointNumAfterSample, const Eigen::Vector3i& particleCube, const Eigen::Vector3f& particleDis
	, const float corrRata, const float corrDeleteRata, int codeNumSet, bool sowEllipsoid)
{
	_sowEllipsoid = sowEllipsoid;
	_interDis = interDis;
	_interNum = interNum;
	_outputPath = outputPath;
	_corrDeleteRata = corrDeleteRata;
	_pointNumAfterSample = pointNumAfterSample;
	_corrRata = corrRata;
	_particleCube = particleCube;
	_particleDis = particleDis;
	RigidMatrix temp; temp.set_identity();
	_zRoationparticlNum = 10;
	generate_partical(particleCube, particleDis, _particleSetOri, temp, 1);
	_patricleSecondFlow = /*4*/8;
	_theBestPosResidual = 0;
	_badDisThreshold = 1e6;

	_codeNumSet = codeNumSet;
	if (_codeNumSet <= 0)
	{
		_codeNumSet = 1;
	}
	if (_codeNumSet > std::thread::hardware_concurrency())
	{
		_codeNumSet = std::thread::hardware_concurrency();
	}

	///如果比粒子个数比13小则生成补充粒子
	if (particleCube[0] < 13 || particleCube[1] < 13)
	{
		Eigen::Vector3i particlesizesupply(13, 13, 1);
		RigidMatrix oneRt; oneRt.set_identity();
		generate_supplementary_particle(particleCube, particlesizesupply, particleDis, _particleSetSupplementary, oneRt);
	}
	_isDebug = false;

	Eigen::Vector3i particleDenseSize(13, 13, 1);
	Eigen::Vector3f particleDenseDis(4, 4, 1);
	generate_sparse_partical(particleDenseSize, particleDenseDis, _particleSetOriSwarm, temp, 0);
}

void  ParticleTrack::release()
{
    std::vector<RigidMatrix>particleSetTemp;
    _particleSet.swap(particleSetTemp);
    std::vector<RigidMatrix>particleResultSetTemp;
    _particleResultSet.swap(particleResultSetTemp);
    std::vector<float>floatTemp;
    _disAvgRecord.swap(floatTemp);
    std::vector<RigidMatrix>particleSetTempClear;
    _particleSetSupplementary.swap(particleSetTempClear);
}

void ParticleTrack::reset_particleSize(const float particleSize)
{
	_particleDis = Eigen::Vector3f(particleSize, particleSize, 1);
	RigidMatrix temp; temp.set_identity();
	generate_partical(_particleCube, _particleDis, _particleSetOri, temp, 1);

	///如果粒子个数比13小则生成补充粒子
	if (_particleCube[0] < 13 || _particleCube[1] < 13)
	{
		Eigen::Vector3i particlesizesupply(13, 13, 1);
		RigidMatrix oneRt; oneRt.set_identity();
		generate_supplementary_particle(_particleCube, particlesizesupply, _particleDis, _particleSetSupplementary, oneRt);
	}
}

Eigen::Vector3f ParticleTrack::get_particleSize()
{
	return _particleDis;
}

void ParticleTrack::set_diagnostics_enabled(bool enabled)
{
	_diagnosticsEnabled = enabled;
}

void ParticleTrack::generate_partical(const Eigen::Vector3i& particleCube, const Eigen::Vector3f& particleDis,
	std::vector<RigidMatrix>& iniPositionSet, const RigidMatrix& oriPosiont,
	const bool isRound) {
	Eigen::Vector3i particleCubeCopy = particleCube;
	particleCubeCopy(0) = ((particleCubeCopy(0) >> 1) << 1) + 1;  // 保证粒子数是奇数
	particleCubeCopy(1) = ((particleCubeCopy(1) >> 1) << 1) + 1;
	particleCubeCopy(2) = ((particleCubeCopy(2) >> 1) << 1) + 1;

	int xHalf = particleCubeCopy(0) >> 1;
	int yHalf = particleCubeCopy(1) >> 1;
	int zHalf = particleCubeCopy(2) >> 1;

	//! 获取 粒子播撒位置
	int particalNum = (xHalf * 2 + 1) * (yHalf * 2 + 1) * (zHalf * 2 + 1);
	std::string location = std::to_string(xHalf) + "_" + std::to_string(yHalf) + "_" + std::to_string(zHalf);
	auto& particleLoc = _particleTable[location];
	if (particleLoc.size() == 0) {  // 为空 表示 之前没有计算过对应参数的粒子播撒位置，就算一下
		if (_sowEllipsoid) {  // 椭球形的播撒范围
			particleLoc.reserve(particalNum);
			Eigen::Vector3f disThread = (particleCubeCopy / 2).cast<float>();
			disThread = disThread.cwiseProduct(disThread);  // 每个元素都平方，方便后面椭球方程的计算

			Eigen::Vector3f disTmp = Eigen::Vector3f::Zero();  // x、xy、xyz的误差分开存
			for (int xCube = -xHalf; xCube <= xHalf; ++xCube) {
				if (xHalf != 0) disTmp(0) = float(xCube * xCube) / disThread(0);  // 加个if防止除0的情况
				for (int yCube = -yHalf; yCube <= yHalf; ++yCube) {
					if (yHalf != 0) disTmp(1) = disTmp(0) + float(yCube * yCube) / disThread(1);
					else			disTmp(1) = disTmp(0);
					for (int zCube = -zHalf; zCube <= zHalf; ++zCube) {
						if (zHalf != 0) disTmp(2) = disTmp(1) + float(zCube * zCube) / disThread(2);
						else			disTmp(2) = disTmp(1);
						if (disTmp(2) - 1.0 < 1e-5)  // 在椭球外的不要
							particleLoc.emplace_back(xCube, yCube, zCube);
					}
				}
			}
		}
		else {  // 立方体的播撒范围
			particleLoc.resize(particalNum);
			for (int xCube = -xHalf; xCube <= xHalf; ++xCube) {
				for (int yCube = -yHalf; yCube <= yHalf; ++yCube) {
					for (int zCube = -zHalf; zCube <= zHalf; ++zCube) {
						int numId = (xCube + xHalf) * particleCubeCopy(1) * particleCubeCopy(2) +
							(yCube + yHalf) * particleCubeCopy(2) + zCube + zHalf;
						particleLoc[numId] = { xCube, yCube, zCube };
					}
				}
			}
		}
	}
	//! 获取粒子的位姿
	Eigen::Vector3d tranform;
	Eigen::Vector3d tranformOri = oriPosiont.get_translation();
	particalNum = particleLoc.size();
	iniPositionSet.clear();
	iniPositionSet.assign(particalNum, oriPosiont);  // 所有粒子的旋转都一样
	for (int i = 0; i < particalNum; i++) {
		int xCube = std::get<0>(particleLoc[i]);
		int yCube = std::get<1>(particleLoc[i]);
		int zCube = std::get<2>(particleLoc[i]);
		tranform =
			Eigen::Vector3d(xCube * particleDis(0), yCube * particleDis(1), zCube * particleDis(2)) + tranformOri;
		iniPositionSet[i].set_translation(tranform);
	}

	//! 额外加上绕Z轴的18个旋转
	if (!isRound) return;
	RigidMatrix roationRt; roationRt.set_identity();
	Eigen::Matrix3d thisRoation; Eigen::Vector3d thisTranform;
	float angel = 15;
	angel = angel / 180 * M_PI;
	for (int xCube = -1; xCube <= 1; ++xCube) {
		for (int yCube = -1; yCube <= 1; ++yCube) {
			thisTranform = Eigen::Vector3d(xCube * particleDis(0), yCube * particleDis(1), 0);
			thisRoation(0, 0) = cos(-angel); thisRoation(0, 1) = -sin(-angel); thisRoation(0, 2) = 0;
			thisRoation(1, 0) = sin(-angel); thisRoation(1, 1) = cos(-angel); thisRoation(1, 2) = 0;
			thisRoation(2, 0) = 0; thisRoation(2, 1) = 0; thisRoation(2, 2) = 1;
			roationRt.set_rotation(thisRoation); roationRt.set_translation(thisTranform);
			iniPositionSet.push_back(roationRt);

			thisRoation(0, 0) = cos(angel); thisRoation(0, 1) = -sin(angel); thisRoation(0, 2) = 0;
			thisRoation(1, 0) = sin(angel); thisRoation(1, 1) = cos(angel); thisRoation(1, 2) = 0;
			thisRoation(2, 0) = 0; thisRoation(2, 1) = 0; thisRoation(2, 2) = 1;
			roationRt.set_rotation(thisRoation);
			iniPositionSet.push_back(roationRt);
		}
	}
}

void ParticleTrack::generate_sparse_partical(const Eigen::Vector3i& particleCube, const Eigen::Vector3f& particleDis, std::vector<RigidMatrix>& iniPosition, const RigidMatrix& oriPosiont, const bool isRound)
{
}

void ParticleTrack::get_iterRT(RigidMatrix& rtIter, const Eigen::Matrix<double, 6, 6>& covMat, const Eigen::Matrix<double, 6, 1>& covMatT)
{
	Eigen::Matrix<double, 6, 1> result = covMat.llt().solve(covMatT);
	Eigen::Matrix3d Rinc = (Eigen::Matrix3d)Eigen::AngleAxisd(result(2), Eigen::Vector3d::UnitZ()) * Eigen::AngleAxisd(result(1), Eigen::Vector3d::UnitY()) * Eigen::AngleAxisd(result(0), Eigen::Vector3d::UnitX());
	Eigen::Vector3d tinc = result.tail<3>();
	Eigen::Vector3d focuseFixCloudDouble = _focuseFixCloud.cast<double>();
	tinc = tinc + (focuseFixCloudDouble - Rinc * focuseFixCloudDouble);
	RigidMatrix rtIterSignal;
	rtIterSignal.set_rotation(Rinc); rtIterSignal.set_translation(tinc);
	rtIter = rtIterSignal * rtIter;
	regularizationRT(rtIter);
}

void ParticleTrack::data_prepare(const PointImage& cloudFixed, const PointImage& cloudMove)
{
	///<计算固定点中心以及固定点的有效个数
	int resolution = cloudFixed.get_vn();
	int vaildNum(0); _focuseFixCloud.setZero();
	_fixVaildMap.assign(resolution, 0);
	for (int pointId = 0; pointId < resolution; ++pointId)
	{
		const Eigen::Vector3f& pointTemp = cloudFixed.get_vCoord(pointId);
		const Eigen::Vector3f& normalTemp = cloudFixed.get_vNrv(pointId);
		if (fabs(pointTemp(2)) < 1e-5 || isnan(pointTemp(2)) || fabs(normalTemp(2)) < 1e-5 || isnan(normalTemp(2)))
		{
			continue;
		}
		++vaildNum;
		_focuseFixCloud += pointTemp;
		_fixVaildMap[pointId] = 1;
	}
	_focuseFixCloud /= vaildNum;
	///<计算固定点中心以及固定点的有效个数

	int moveResolution = cloudMove.get_vn();
	std::vector<int>vaildIdRecord;  vaildIdRecord.reserve(moveResolution);
	const std::vector<float>& moveWeight = cloudMove.get_vWeights();
	for (int pointId = 0; pointId < moveResolution; ++pointId)
	{
		const Eigen::Vector3f& pointTemp = cloudMove.get_vCoord(pointId);
		const Eigen::Vector3f& normalTemp = cloudMove.get_vNrv(pointId);
		if (fabs(pointTemp(2)) < 1e-5 || fabs(normalTemp(2)) < 1e-5 || isnan(pointTemp(2)) || isnan(normalTemp(2)) || isnan(moveWeight[pointId]))
		{
			continue;
		}
		vaildIdRecord.push_back(pointId);
	}

	int vaildSampleNum(0);
	int sampleRata(0);
	int moveCloudNum = vaildIdRecord.size();
	if (moveCloudNum > _pointNumAfterSample)
	{
		vaildSampleNum = _pointNumAfterSample;
		sampleRata = int(moveCloudNum / _pointNumAfterSample);
	}
	else
	{
		vaildSampleNum = moveCloudNum;
		sampleRata = 1;
	}

	_cloudMoveSample.clear(); _cloudMoveSample.reserve_vn(vaildSampleNum);
	_weightRecord.clear(); _weightRecord.reserve(vaildSampleNum);
	int thisId(0);
	for (int numId = 0; numId < vaildSampleNum; ++numId)
	{
		thisId = vaildIdRecord[numId * sampleRata];
		_cloudMoveSample.add_vCoord(cloudMove.get_vCoord(thisId));
		_weightRecord.push_back(moveWeight[thisId]);
	}
}

void ParticleTrack::get_result(const std::vector<RigidMatrix>& resultMatSet, RigidMatrix& bestResult, const int picNum, const std::vector<float>& disAvgRecord, int& bestParticleId)
{
	int minId = 0; float minDis = disAvgRecord[0];
	int particleSize = disAvgRecord.size();
	for (int particleId = 1; particleId < particleSize; ++particleId)
	{
		if (disAvgRecord[particleId] < minDis)
		{
			minDis = disAvgRecord[particleId];
			minId = particleId;
		}
	}
	if (fabs(disAvgRecord[minId] - float(1e6)) < 1e-6)
	{
		///<如果都是无效值则输出一个无效位置 
		bestResult.set_identity();
		bestParticleId = -1;
	}
	else
	{
		bestResult = resultMatSet[minId];
		bestParticleId = minId;
	}
}

void ParticleTrack::count_residual(const RigidMatrix& particleintput, int& corrNum, float& residualAvg)
{
	int pointNum = _cloudMoveSample.get_vn();
	Eigen::Vector2f pointMoveProject;  Eigen::Vector2i pointMoveProjectInt;
	const PointImage& fixCloudCopy = (*_fixCloudCopy);
	float viewRadialX = fixCloudCopy.get_viewRadialX(), viewRadialY = fixCloudCopy.get_viewRadialY();
	int imageHeight = fixCloudCopy.get_image_height(), imageWidth = fixCloudCopy.get_image_width();
	int findId(0);  float corrDis(0);
	const CameraInParam& fixCamPar = fixCloudCopy.get_camPar();
	corrNum = 0;  residualAvg = 0;
	Eigen::Vector3f pointTemp;///<变换到全局坐标系下的点
	const Eigen::Matrix3d& rotation = particleintput.get_rotation();
	const Eigen::Vector3d& translation = particleintput.get_translation();
	for (int pointId = 0; pointId < pointNum; ++pointId)
	{
		pointTemp = transformPointCached(rotation, translation,
			_cloudMoveSample.get_vCoord(pointId));
		fixCamPar.point_to_image(pointTemp, pointMoveProject);
		pointMoveProjectInt(1) = int(pointMoveProject(1) + 0.5 - viewRadialY);
		pointMoveProjectInt(0) = int(pointMoveProject(0) + 0.5 - viewRadialX);
		if (pointMoveProjectInt(0) < 0 || pointMoveProjectInt(0) >= imageWidth || pointMoveProjectInt(1) < 0 || pointMoveProjectInt(1) >= imageHeight)
		{
			continue;
		}
		findId = pointMoveProjectInt(1) * imageWidth + pointMoveProjectInt(0);
		if (!_fixVaildMap[findId])
		{
			continue;
		}
		const Eigen::Vector3f& normalFix = fixCloudCopy.get_vNrv(findId);
		const Eigen::Vector3f& pointFixed = fixCloudCopy.get_vCoord(findId);
		corrDis = fabs((pointTemp - pointFixed).dot(normalFix));
		if (corrDis > _interDis)
		{
			continue;
		}
		corrNum++;
		residualAvg += corrDis;
	}
}

void ParticleTrack::generate_supplementary_particle(const Eigen::Vector3i& particleCube, const Eigen::Vector3i& particleCubesupply, const Eigen::Vector3f& particleDis, std::vector<RigidMatrix>& iniPosition, const RigidMatrix& oriPosiont)
{
}


/*void ParticleTrack::count_one_particle(const int interNum,const RigidMatrix&particleinput, RigidMatrix&particleoutput, float&avgDis , const int picNum ,
	const int particleId, const bool isDebug, const int corrThread, const string&pathName, std::shared_ptr<AVXImp::Algorithmavx> functor)*/
void ParticleTrack::count_one_particle(const int interNum, const RigidMatrix& particleinput, RigidMatrix& particleoutput, float& avgDis, const int picNum,
	const int particleId, const bool isDebug, const int corrThread, const std::string& pathName)
{
	ParticleTrackEvaluationBuffers buffers;
	count_one_particle(interNum, particleinput, particleoutput, avgDis, picNum,
		particleId, isDebug, corrThread, pathName, buffers);
}

void ParticleTrack::count_one_particle(const int interNum, const RigidMatrix& particleinput, RigidMatrix& particleoutput, float& avgDis, const int picNum,
	const int particleId, const bool isDebug, const int corrThread, const std::string& pathName,
	ParticleTrackEvaluationBuffers& buffers)
{
	int vaildNum = _cloudMoveSample.get_vn();
	std::vector<Eigen::Vector2i>& cloudCorr = buffers.cloudCorr;///<记录对应点ID（0）为定点ID，（1）为动点ID
	std::vector<float>& disCorrespond = buffers.disCorrespond;
	std::vector<float>& pointWeight = buffers.pointWeight;
	cloudCorr.clear();
	disCorrespond.clear();
	pointWeight.clear();
	if (cloudCorr.capacity() < static_cast<size_t>(vaildNum)) {
		cloudCorr.reserve(vaildNum);
	}
	if (disCorrespond.capacity() < static_cast<size_t>(vaildNum)) {
		disCorrespond.reserve(vaildNum);
	}
	if (pointWeight.capacity() < static_cast<size_t>(vaildNum)) {
		pointWeight.reserve(vaildNum);
	}
	particleoutput = particleinput;
	int corrNum(0);

	//if (functor)
	//{
	//	for (int interId = 0; interId < interNum; ++interId)
	//	{
	//		functor->find_correspond_avx_with_point_to_plane_dis(particleoutput, *_fixCloudCopy, _fixVaildMap, _interDis,
	//			_weightRecord, _cloudMoveSample, disCorrespond, cloudCorr, pointWeight);

	//		//迭代过程中，残差大于badDisThreshold则停止迭代
	//		//一次迭代后可能无法达到较好位置
	//		/*if (interId && _badDisThreshold < 1e6) {
	//			float dis(0);
	//			for (size_t id = 0; id < cloudCorr.size(); ++id)
	//			{
	//				dis += disCorrespond[id];
	//			}
	//			dis /= (float)cloudCorr.size();
	//			if (dis > _badDisThreshold)
	//			{
	//				avgDis = dis;
	//				return;
	//			}
	//		}*/

	//		corrNum = int(cloudCorr.size());
	//		if (corrNum <= 0)
	//		{
	//			particleoutput.set_identity();
	//			avgDis = INVAILDDIS;
	//			return;
	//		}

	//		std::vector<float>disCorrespondCopy = disCorrespond;
	//		int nth = _corrDeleteRata * corrNum;
	//		std::nth_element(&disCorrespondCopy[0], &disCorrespondCopy[0] + nth, &disCorrespondCopy[0] + corrNum);
	//		float limit = disCorrespondCopy[nth];

	//		Eigen::Matrix<double, 6, 1> covMatT;///<求解rt的矩阵
	//		Eigen::Matrix<double, 6, 6> covMat;///<求解rt的矩阵
	//		functor->get_Mat_avx(*_fixCloudCopy, _cloudMoveSample, _focuseFixCloud, cloudCorr, particleoutput, disCorrespond,
	//			limit, pointWeight, covMat, covMatT);
	//		get_iterRT(particleoutput, covMat, covMatT);
	//	}
	//}
	//else
	//{
	for (int interId = 0; interId < interNum; ++interId)
	{
		find_correspond(particleoutput, _cloudMoveSample, _weightRecord, disCorrespond, cloudCorr, pointWeight);
		//迭代过程中，残差大于badDisThreshold则停止迭代
		//一次迭代后可能无法达到较好位置
		/*if (interId && _badDisThreshold < 1e6) {
			float dis(0);
			for (size_t id = 0; id < cloudCorr.size(); ++id)
			{
				dis += disCorrespond[id];
			}
			dis /= (float)cloudCorr.size();
			if (dis > _badDisThreshold)
			{
				avgDis = dis;
				return;
			}
		}*/

		corrNum = int(cloudCorr.size());
		if (corrNum <= 0)
		{
			particleoutput.set_identity();
			avgDis = 1e6;
			return;
		}
		get_mat(cloudCorr, particleoutput, disCorrespond,
			buffers.disCorrespondScratch, pointWeight);
	}

	//}
	///<计算对应点残差,考虑控制点，控制点之间的距离直接是两个点之间的距离

	avgDis = 0;
	/*if(functor)
		functor->count_residual_avx(particleoutput, *_fixCloudCopy, _fixVaildMap, _interDis, _cloudMoveSample, corrNum, avgDis);
	else*/
	count_residual(particleoutput, corrNum, avgDis);
	/*if (corrNum < corrThread)
	{
		particleoutput.set_identity();
		avgDis = INVAILDDIS;
		return;
	}*/
	avgDis /= float(corrNum);



	if (isDebug && picNum == picNumDebug)
	{
		if (1)
		{
			std::vector<Eigen::Vector2i> cloudCorrDebug;  cloudCorrDebug.reserve(vaildNum);///<记录对应点ID（0）为定点ID，（1）为动点ID
			std::vector<float>disCorrespondDebug; disCorrespondDebug.reserve(vaildNum);
			//find_correspond(particleoutput, disCorrespondDebug, cloudCorrDebug, pointWeightDebug);
			output_corr_point(particleoutput, cloudCorr, picNum, particleId, _outputPath, disCorrespond);
			//char t[512]; 
			std::string path;
			std::string t = "_%d_%d.asc" + picNum + particleId;
			//sprintf(t, "_%d_%d.asc", picNum, particleId);
			path = _outputPath + pathName + t;
			int pointNum = _cloudMoveSample.get_vn();
			Eigen::Vector3f pointResult;
			std::ofstream output;
			output.open(path);
			for (int pointId = 0; pointId < pointNum; ++pointId)
			{
				pointResult = particleoutput * _cloudMoveSample.get_vCoord(pointId);
				output << pointResult(0) << "\t" << pointResult(1) << "\t" << pointResult(2) << std::endl;
			}output.close();
		}
		std::cout << "particleId = " << particleId << "\t" << "corrThread = " << corrThread << "\t" << "correspondNum = " << corrNum << "\t" << "disAvg = " << avgDis << std::endl;
	}
}

void ParticleTrack::find_correspond(const RigidMatrix& particleintput, const Cloud& moveCloud, const std::vector<float>& weightRecord
	, std::vector<float>& disCorrespond, std::vector<Eigen::Vector2i>& corrRecord, std::vector<float>& pointWeight)
{
	corrRecord.clear();
	pointWeight.clear();
	const PointImage& fixCloudCopy = (*_fixCloudCopy);
	//int pointNum = fixCloudCopy.get_vn();
	int pointNum = moveCloud.get_vn();

	Eigen::Vector2f pointMoveProject;
	Eigen::Vector2i pointMoveProjectInt;
	float viewRadialX = fixCloudCopy.get_viewRadialX(), viewRadialY = fixCloudCopy.get_viewRadialY();
	int imageHeight = fixCloudCopy.get_image_height(), imageWidth = fixCloudCopy.get_image_width();

	int findId(0);
	const CameraInParam& fixCamPar = (fixCloudCopy).get_camPar();
	float corrDis(0); Eigen::Vector3f pointTemp;
	const Eigen::Matrix3d& rotation = particleintput.get_rotation();
	const Eigen::Vector3d& translation = particleintput.get_translation();
	for (int pointId = 0; pointId < pointNum; ++pointId)
	{
		pointTemp = transformPointCached(rotation, translation,
			moveCloud.get_vCoord(pointId));
		fixCamPar.point_to_image(pointTemp, pointMoveProject);

		////原本需要进行补偿，20250902修改尝试去除补偿
		//pointMoveProjectInt(1) = int(pointMoveProject(1) + 0.5 - viewRadialY);
		//pointMoveProjectInt(0) = int(pointMoveProject(0) + 0.5 - viewRadialX);

		pointMoveProjectInt(1) = int(pointMoveProject(1));
		pointMoveProjectInt(0) = int(pointMoveProject(0));

		if (pointMoveProjectInt(0) < 0 || pointMoveProjectInt(0) >= imageWidth
			|| pointMoveProjectInt(1) < 0 || pointMoveProjectInt(1) >= imageHeight)
		{
			continue;
		}
		findId = pointMoveProjectInt(1) * imageWidth + pointMoveProjectInt(0);

		if (!_fixVaildMap[findId])
		{
			continue;
		}
		const Eigen::Vector3f& normalFix = fixCloudCopy.get_vNrv(findId);
		const Eigen::Vector3f& pointFixed = fixCloudCopy.get_vCoord(findId);



		///<在这个拼接过程中，点云数据都必须在相机坐标系之下，所以点的Z坐标必须大于0
		corrDis = fabs((pointTemp - pointFixed).dot(normalFix));



		if (corrDis > _interDis)
		{
			continue;
		}

		disCorrespond.push_back(corrDis);
		pointWeight.push_back(weightRecord[pointId]);
		corrRecord.push_back(Eigen::Vector2i(findId, pointId));
	}
}

void ParticleTrack::get_mat(std::vector<Eigen::Vector2i>& corrRecord, RigidMatrix& rtResult, std::vector<float>& disRecord)
{
	std::vector<float> disRecordScratch;
	std::vector<float> pointWeight(disRecord.size(), 1.0F);
	get_mat(corrRecord, rtResult, disRecord, disRecordScratch, pointWeight);
}

void ParticleTrack::get_mat(std::vector<Eigen::Vector2i>& corrRecord, RigidMatrix& rtResult, std::vector<float>& disRecord,
	std::vector<float>& disRecordScratch,
	const std::vector<float>& pointWeight)
{
	const PointImage& fixCloudCopy = (*_fixCloudCopy);
	int corrNum = int(corrRecord.size());
	disRecordScratch.assign(disRecord.begin(), disRecord.end());
	int nth = _corrDeleteRata * corrNum;
	std::nth_element(&disRecordScratch[0], &disRecordScratch[0] + nth, &disRecordScratch[0] + corrNum);
	float limit = disRecordScratch[nth];
	Eigen::Matrix<double, 6, 1> covMatT;///<求解rt的矩阵
	Eigen::Matrix<double, 6, 6> covMat;///<求解rt的矩阵
	covMat.setZero(); covMatT.setZero();
	Eigen::Matrix<float, 7, 1> rowTemp; rowTemp.setZero();

	float thisPointWeight;
	Eigen::Vector3f pointFixed, normalFixed, pointMove;
	int fixCloudCopyNum = fixCloudCopy.get_vn();
	int cloudMoveSampleNum = _cloudMoveSample.get_vn();
#ifdef BUILD_FOR_JETSON
	Eigen::Matrix3f rot = rtResult.get_rotation().cast<float>();  ///< 旋转矩阵//快
	Eigen::Vector3f trans = rtResult.get_translation().cast<float>(); ///< 平移向量//快
#else
	const Eigen::Matrix3d& rot = rtResult.get_rotation();
	const Eigen::Vector3d& trans = rtResult.get_translation();
#endif

	for (int pointId = 0; pointId < corrNum; ++pointId)
	{
		if (disRecord[pointId] > limit)
		{
			continue;
		}
		const Eigen::Vector2i& thisCorr = corrRecord[pointId];
		if (thisCorr(0) < 0 || thisCorr(1) < 0 || thisCorr(0) >= fixCloudCopyNum || thisCorr(1) >= cloudMoveSampleNum)
		{
			continue;
		}
		pointFixed = fixCloudCopy.get_vCoord(thisCorr(0)) - _focuseFixCloud;
		normalFixed = fixCloudCopy.get_vNrv(thisCorr(0));
#ifdef BUILD_FOR_JETSON
		pointMove = rot * _cloudMoveSample.get_vCoord(thisCorr(1)) + trans - _focuseFixCloud;//快
#else
		pointMove = transformPointCached(rot, trans,
			_cloudMoveSample.get_vCoord(thisCorr(1))) - _focuseFixCloud;
#endif

		thisPointWeight = pointWeight[pointId];
		rowTemp.block<3, 1>(0, 0) = /*thisPointWeight**/(pointMove.cross(normalFixed));
		rowTemp.block<3, 1>(3, 0) = /*thisPointWeight**/normalFixed;
		rowTemp[6] = /*thisPointWeight**/(normalFixed.dot(pointFixed - pointMove));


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

float ParticleTrack::get_the_min_residual()
{
	return _theBestPosResidual;
}


void ParticleTrack::output_corr_point(const RigidMatrix& thisRt, const std::vector<Eigen::Vector2i>& corrIdRecord, const int picNum, const int particleId, const std::string& outputPath, const std::vector<float>& disRecord)
{
	std::vector<float>disCorrespondCopy = disRecord;
	int correspondNum = corrIdRecord.size();
	int nth = _corrDeleteRata * correspondNum;
	std::nth_element(&disCorrespondCopy[0], &disCorrespondCopy[0] + nth, &disCorrespondCopy[0] + correspondNum);
	float limit = disCorrespondCopy[nth];


	//char t[512];
	//sprintf(t, "corr_%d_%d.obj", picNum, particleId);
	std::string t = "corr_%d_%d.obj" + picNum + particleId;
	std::string path = outputPath + t;
	std::ofstream output; output.open(path.c_str());
	int vaildNum(0);
	const PointImage& fixCloudCopy = (*_fixCloudCopy);
	for (int numId = 0; numId < correspondNum; ++numId)
	{
		const Eigen::Vector2i& thisCorr = corrIdRecord[numId];
		const Eigen::Vector3f& fixPoint = fixCloudCopy.get_vCoord(thisCorr(0));
		const Eigen::Vector3f movePoint = thisRt * _cloudMoveSample.get_vCoord(thisCorr(1));
		if (fabs(fixPoint(2)) < 0 || fabs(movePoint(2)) < 1e-5 || disRecord[numId] > limit || disRecord[numId] <= 0)
		{
			continue;
		}
		Eigen::Vector3f thisFixPoint = fixPoint /*+ _focuseFixCloud*/;
		Eigen::Vector3f thisMovePoint = movePoint /*+ _focuseFixCloud*/;
		Eigen::Vector3f thisMiddlePoint = (thisFixPoint + thisMovePoint) / 2;
		output << "v" << "\t" << thisFixPoint(0) << "\t" << thisFixPoint(1) << "\t" << thisFixPoint(2) << std::endl;
		output << "v" << "\t" << thisMiddlePoint(0) << "\t" << thisMiddlePoint(1) << "\t" << thisMiddlePoint(2) << std::endl;
		output << "v" << "\t" << thisMovePoint(0) << "\t" << thisMovePoint(1) << "\t" << thisMovePoint(2) << std::endl;
		++vaildNum;
	}
	for (int faceId = 0; faceId < vaildNum; ++faceId)
	{
		output << "f" << "\t" << (faceId * 3 + 1) << "\t" << (faceId * 3 + 2) << "\t" << (faceId * 3 + 3) << std::endl;
	}
	output.close();
}

void ParticleTrack::partical_track_teeth(const PointImage& cloudFixed,
	const PointImage& cloudMove,
	RigidMatrix& rtReslut,
	const int picNum,
	const std::vector<RigidMatrix>* forGuild,
	const RigidMatrix* searchCenter)
{

	_fixCloudCopy = &cloudFixed;
	_timingSummary = ParticleTrackTimingSummary{};
	_theBestPosResidual = 0.0F;
	{
		ScopedParticleSeconds timer(_timingSummary.dataPrepareSeconds);
		data_prepare(cloudFixed, cloudMove);
	}
	_timingSummary.movingSampleCount = _cloudMoveSample.get_vn();
	///<加载输入的粒子
	{
		ScopedParticleSeconds timer(_timingSummary.seedParticleSeconds);
		if (searchCenter != NULL)
		{
			generate_partical(_particleCube, _particleDis, _particleSet, *searchCenter, 1);
		}
		else
		{
			_particleSet = _particleSetOri;
		}
		if (forGuild != NULL)
		{
			const std::vector<RigidMatrix>& forGuildTemp = *forGuild;
			int addPosSize = forGuildTemp.size();
			for (int addId = 0; addId < addPosSize; ++addId)
			{
				_particleSet.push_back(forGuildTemp[addId]);
			}
		}
	}
	int particleNum = _particleSet.size();///<原始粒子个数
	_timingSummary.initialParticleCount = particleNum;
	_lastInitialParticleNum = particleNum;
	_lastSelectedParticleNum = 0;
	_lastResampleParticleNum = 0;
	_lastBestParticleId = -1;
	RigidMatrix temp; temp.set_identity();
	Eigen::Vector3f tranform(0, 0, 0);
	_disAvgRecord.assign(particleNum, 0);
	temp.set_identity();
	_particleResultSet.assign(particleNum, temp);
	int corrNumThread = _corrRata * _cloudMoveSample.get_vn();
	if (isDebug && picNum == picNumDebug)
	{
		//char t[512]; sprintf(t, "fixCloud_%d.txt", picNum);
		std::string t = "fixCloud_%d.txt" + picNum;
		std::string path = _outputPath + t;
		//write_asc(path, cloudFixed);
	}

	Count_one_particle_tbb roughtPosition(this, 1, _particleSet, _particleResultSet, _disAvgRecord, picNum, isDebug, corrNumThread, "roughtPosition");
	tbb::task_arena threadLimit(_codeNumSet);
	{
		ScopedParticleSeconds timer(_timingSummary.roughSearchSeconds);
		threadLimit.execute([&]
			{
				tbb::parallel_for(tbb::blocked_range<size_t>(0, particleNum), roughtPosition, tbb::auto_partitioner());
			});
	}

	///<跳出排名前4的粒子，以距离作为阈值
	int newSize = 1;
	float disThread = 0.0F;
	{
		ScopedParticleSeconds timer(_timingSummary.roughSelectSeconds);
		std::vector<float> disAvgRecordCopy = _disAvgRecord;
		if (particleNum >= _patricleSecondFlow)
		{
			newSize = _patricleSecondFlow;
		}
		_particleSet.clear();
		_particleSet.reserve(newSize);
		std::nth_element(&disAvgRecordCopy[0], &disAvgRecordCopy[0] + newSize, &disAvgRecordCopy[0] + particleNum);
		disThread = disAvgRecordCopy[newSize];
		for (int particleId = 0; particleId < particleNum; ++particleId)
		{
			if (_disAvgRecord[particleId] - disThread > (-1e-5))
			{
				continue;
			}
			_particleSet.push_back(_particleResultSet[particleId]);
		}
	}
	int vaildParticleSize = _particleSet.size();
	_timingSummary.roughSelectedParticleCount = vaildParticleSize;
	_lastSelectedParticleNum = vaildParticleSize;
	if (vaildParticleSize == 0)
	{
		rtReslut.set_identity();
		//LOG(info) << "partical filter fail because vaildParticleSize == 0";
		if (_diagnosticsEnabled)
		{
			LogInfo("PARTICLE_TRACK_METRIC frame={} status=no_selected_particle initialParticles={} selectedParticles=0 resampleParticles=0 bestParticleId=-1 residual=1000000.000000 particleCube=({}, {}, {}) particleDis=({:.3f}, {:.3f}, {:.3f}) corrRatio={:.3f} corrDeleteRatio={:.3f} samplePoints={} secondFlow={} ellipsoid={}",
				picNum, _lastInitialParticleNum, _particleCube(0), _particleCube(1), _particleCube(2),
				_particleDis(0), _particleDis(1), _particleDis(2), _corrRata, _corrDeleteRata,
				_pointNumAfterSample, _patricleSecondFlow, static_cast<int>(_sowEllipsoid));
		}
		printf("partical filter fail\n");
		return;
	}
	/*LOG(trace) << " Init particle num = " << particleNum << ", selected num = " << vaildParticleSize
				  << ", disThread = " << disThread;*/

				  ///<对粒子重采样
	Eigen::Vector3i nextCube(3, 3, 1);
	Eigen::Vector3f nextParticleDis = _particleDis * 0.2;
	std::vector<RigidMatrix> nextParticleSet;
	{
		ScopedParticleSeconds timer(_timingSummary.resampleGenerateSeconds);
		_particleNextSet.clear(); _particleNextSet.reserve(/*36*/vaildParticleSize * 9); //vaildParticleSize*9
		for (size_t i = 0; i < vaildParticleSize; ++i)
		{
			nextParticleSet.clear();
			generate_partical(nextCube, nextParticleDis, nextParticleSet, _particleSet[i], 0);
			_particleNextSet.insert(_particleNextSet.end(), nextParticleSet.begin(), nextParticleSet.end());
		}
	}

	particleNum = _particleNextSet.size();
	_timingSummary.resampleParticleCount = particleNum;
	_lastResampleParticleNum = particleNum;
	_particleResultNextSet.resize(particleNum);
	_disAvgRecord.assign(particleNum, 0);

	Count_one_particle_tbb resamplePosition(this, 1, _particleNextSet, _particleResultNextSet, _disAvgRecord, picNum, isDebug
		, corrNumThread, "resamplePosition");
	{
		ScopedParticleSeconds timer(_timingSummary.resampleSearchSeconds);
		threadLimit.execute([&]
			{
				tbb::parallel_for(tbb::blocked_range<size_t>(0, particleNum), resamplePosition, tbb::auto_partitioner());
			});
	}

	{
		ScopedParticleSeconds timer(_timingSummary.resampleSelectSeconds);
		_particleNextSet.clear(); _particleNextSet.reserve(newSize);
		std::vector<float> disAvgRecordCopy = _disAvgRecord;
		std::nth_element(&disAvgRecordCopy[0], &disAvgRecordCopy[0] + newSize, &disAvgRecordCopy[0] + particleNum);
		disThread = disAvgRecordCopy[newSize];

		for (int particleId = 0; particleId < particleNum; ++particleId)
		{
			if (_disAvgRecord[particleId] - disThread > (-1e-5))
			{
				continue;
			}
			_particleNextSet.push_back(_particleResultNextSet[particleId]);
		}
	}
	_timingSummary.resampleSelectedParticleCount = static_cast<int>(_particleNextSet.size());
	/*LOG(trace) << " Second particle num = " << particleNum << ", select = " << _particleNextSet.size()
				  << ", disThread = " << disThread;*/


	_particleResultNextSet.clear(); _particleResultNextSet.resize(_particleNextSet.size());
	_disAvgRecord.resize(_particleNextSet.size(), 0);
	//Count_one_particle_tbb finePosition(this, _interNum - /*2*/1, _particleNextSet/*_particleSet*/, _particleResultNextSet, _disAvgRecord, picNum, isDebug
		//, corrNumThread, "finePosition");
	Count_one_particle_tbb finePosition(this, 1, _particleNextSet/*_particleSet*/, _particleResultNextSet, _disAvgRecord, picNum, isDebug
		, corrNumThread, "finePosition");
	_timingSummary.fineParticleCount = static_cast<int>(_particleNextSet.size());
	{
		ScopedParticleSeconds timer(_timingSummary.fineSearchSeconds);
		threadLimit.execute([&]
			{
				tbb::parallel_for(tbb::blocked_range<size_t>(0, _particleNextSet.size()), finePosition, tbb::auto_partitioner());
			});
	}

	int bestParticleId = 0;
	{
		ScopedParticleSeconds timer(_timingSummary.finalSelectSeconds);
		get_result(_particleResultNextSet, rtReslut, picNum, _disAvgRecord, bestParticleId);
	}
	_lastBestParticleId = bestParticleId;
	if (bestParticleId < 0)
	{
		if (_diagnosticsEnabled)
		{
			LogInfo("PARTICLE_TRACK_METRIC frame={} status=no_best_particle initialParticles={} selectedParticles={} resampleParticles={} bestParticleId=-1 residual=1000000.000000 particleCube=({}, {}, {}) particleDis=({:.3f}, {:.3f}, {:.3f}) corrRatio={:.3f} corrDeleteRatio={:.3f} samplePoints={} secondFlow={} ellipsoid={}",
				picNum, _lastInitialParticleNum, _lastSelectedParticleNum, _lastResampleParticleNum,
				_particleCube(0), _particleCube(1), _particleCube(2), _particleDis(0), _particleDis(1), _particleDis(2),
				_corrRata, _corrDeleteRata, _pointNumAfterSample, _patricleSecondFlow, static_cast<int>(_sowEllipsoid));
		}
		std::cout << "partcial filter fails because bestParticleId < 0" << std::endl;
		return;
	}
	_theBestPosResidual = _disAvgRecord[bestParticleId];///<记录最小residual
	if (_diagnosticsEnabled)
	{
		LogInfo("PARTICLE_TRACK_METRIC frame={} status=success initialParticles={} selectedParticles={} resampleParticles={} bestParticleId={} residual={:.6f} particleCube=({}, {}, {}) particleDis=({:.3f}, {:.3f}, {:.3f}) corrRatio={:.3f} corrDeleteRatio={:.3f} samplePoints={} secondFlow={} ellipsoid={}",
			picNum, _lastInitialParticleNum, _lastSelectedParticleNum, _lastResampleParticleNum, _lastBestParticleId,
			_theBestPosResidual, _particleCube(0), _particleCube(1), _particleCube(2),
			_particleDis(0), _particleDis(1), _particleDis(2), _corrRata, _corrDeleteRata,
			_pointNumAfterSample, _patricleSecondFlow, static_cast<int>(_sowEllipsoid));
	}
	/*LOG(trace) << "final particle num " << _particleNextSet.size() << ", select " << newSize
				  << ", max selected distance = " << _theBestPosResidual;*/
	if (isDebug && picNum == picNumDebug)
	{
		std::cout << "minDis = " << _disAvgRecord[bestParticleId] << std::endl;
		std::cout << "minId = " << bestParticleId << std::endl;
	}

	if (isDebug && picNum == picNumDebug)
	{
		/*Cloud cloudMoveSampleCopy = _cloudMoveSample;
		cloudMoveSampleCopy.rigid_transformation(rtReslut);
		sprintf(t, "fineResult_%d.txt", picNum);
		path = _outputPath + t;
		write_asc(path, cloudMoveSampleCopy);*/
	}
}
