/*************************************************
* \brief 该文件定义了全局优化的参数
**************************************************/

#pragma once

#include <string>

struct LargeScaleKeyframeOpt
{
	float sampleRate = 1.0;		//< 转换3DImage的时候，这个参数用来控制sampleRate

	float maxRadius = 2.0f;		//< 点对搜索半径
	int simpleRate = 8;			//< 找点间隔，可以减少点对数量 [1,2,3...]
	double dotThre = 0.7;		//< 点对法向约束 [0-1]
	double percentage = 90;		//< 取最好的百分比 [0-100]

	int iterNum = 50;			//< 最大迭代次数
	double converge = 1.0e-6;	//< 收敛阈值

	bool useAIInfo = true;		//< 是否使用AI信息

	int maxThreadNum = -1;		//< 最大线程数，<0时自动分配

	bool useBalanceWeight = false;	//< 是否使用权重均衡。待开发

	bool supportEdit = false;	//< 是否支持编辑，待开发

	bool refineRt = true;		//< 是否优化RT精度问题。设置参数的目的是方便和旧版本对比。（旧版本是false） //注意一下这里
	float minRadius = 0.1f;		//< 搜索最小半径，会随着迭代慢慢变小
};

struct TeethslamRegistrationOpt
{
	int simplification = 5;			//< 找对应点的简化比例 : 2, 3, 4, 5, ...等
	float maxDistance = 5.0;		//< 找对应点的最大距离
	int repeat = 50;				//< 最大迭代次数
	double centerDiffThr = 90.0;	//< 分组需要的点云重心变化阈值
	double adjMeanDisThr = 0.5;		//< 分组需要的相邻帧平均点距阈值
	double deleteThr = 10.0;		//< 删除的帧数不能超过百分之deleteThr
	int minNumOfExtreme = 1000;		//< 数据量很大的情况下，API内部有特定优化。帧数超过这个参数的数据会使用这个优化。

	bool accurateMode = false;		//< 使用更精确的找点方式，待开发
	int leastIterationNum = 0;		//< 至少迭代次数

	bool useLenThre = false;			//< 是否启用距离惩罚
	double lenThreDis = 0.5;			//< 距离惩罚阈值
};

struct GlobalFramePointRegOpt
{
	double thre = 0.5;		//< [warning:默认值可能无法工作，这个值建议根据实际测试后再设置]。特征匹配阈值。单位毫米，物理意义是同样三个点在两帧中的累计误差综合。
	int leastIterNum = 10;	//< 至少迭代次数，视总数据量而定，数据量少时(<100)建议设置较大值(50)。不可大于 maxIterTime
	int maxIterTime = 50;	//< 最大迭代次数
	double maxLineLen = 100.0;	//< 单位mm。两个点的距离超过这个值的，不计算特征。注意，现在内部使用栅格化加速找特征，这个值不可过大。500封顶。
	int connectionMinNum = 5;	//< 必须等于3。两帧有超过这个数量的点拼上则认为两帧拼接正确。建议视具体情况调高次参数。
};

struct CloudRegistrationOpt
{
	int        seedNum = 2000;//<ICP种子点个数
	int        maxIteNum = 50;//<ICP最大迭代次数
	double     maxNormalAngle = 3.141592653589793 / 4;//<ICP对应点法向量的最大偏差
	double     maxRadius = 1.5;//<ICP寻找对应点时最大的搜索半径
	double     retainRatio = 1.0;//<ICP保留前icpRetainRatio_对应点的比例
	double     stopDiff = double(1e-3);//<ICP误差判断的阈值
};

struct GroupingOption
{
	int adjPairNumThr = 10;			//< 相邻帧点对数阈值
	double adjMeanDisThr = 0.5;		//< 相邻帧平均距离阈值
	double centerDiffThr = 90.0;	//< 中心点距离阈值 (Split trigger)
	double angleDiffThr = 60.0;		//< 角度差异阈值 (Split trigger)
	double maxDistance = 5.0;		//< 最大距离 (Used in grouping logic)
	double searchRadius = 10.0;     //< 配准对搜索半径 (Used in DynamicAppendPairs)
};

struct PairStrategyOption
{
	bool configured = false;			//< true when pairStrategy exists in JSON
	std::string preset;				//< no-cap / cap80 / quality-v1 / downweight8 / stable8LR / custom

	bool enableDistanceCap = false;
	double distanceCap = 80.0;
	std::string bandTopKPolicy;
	bool enableGraphProtect = false;

	bool enableLongRangeReserve = false;
	double longRangeThreshold = 80.0;
	int longRangePerGroup = 1;

	std::string qualityPolicy;
	int qualityMinGroupDegree = 0;

	std::string runtimeQualityFilter;
	double runtimeLowWeightRatio = 0.25;
	double runtimeHighErrRatio = 2.0;
	int runtimeMinGroupDegree = 4;
	int runtimeMaxGroupPairs = 8;
	double runtimeDownweightCoef = 0.35;
	int runtimeMinEvidenceHits = 1;
	double runtimeLongRangeProtectThreshold = 80.0;
	double runtimeLocalSupportThreshold = 60.0;
};

struct RegistrationCheckOption
{
	bool enable = false;

	double fineDis = 0.5;
};

struct ContinuousRegistrationOption
{
	double combineDistance = 0.02;	//< 分组间距，建议使用默认值。待实际测试后修改默认值
	bool threadSafe = false;		//< 是否提供多线程访问保护。true会影响性能
	int simpleRate = 4;				//< 简化比例
	double updateDis = 0.3;			//< 定位误差提示更新阈值，改参数越小，越容易提示更新。
	unsigned int leastUpdateThre = 50;	//< 多少次以内不再重复提示更新，调用done_update()会重置
	unsigned int maxUpdateThre = 100;	//< 每超过这个次数一定会提示更新，调用done_update()会重置
	bool isIntraoral = false;		//< 是否口内环境。口内噪声多，后台会尽可能作优化
	bool reduceShift = true;	    //< 是否降低全局抖动。开启后，第0帧将不是单位矩阵
	bool useGInfo = false;			//< 是否对关键进行分组。旧版本没有
	bool selectFirstIfFramesTooMuch = true;		//< 帧数过多时，优化流程，先选关键帧。
	int switchFrameThreshold = 50;				//< 后台帧数累积到强制自行优化与切换阈值
	double minSeedZThre = 55.0;            //< 种子点最小Z轴过滤阈值
	GroupingOption grouping;				//< 分组参数
	PairStrategyOption pairStrategy;		//< pair selection/runtime weighting strategy
	static ContinuousRegistrationOption defaul() { return ContinuousRegistrationOption(); }
};

struct RealtimeRegistPar
{
	bool bEnable = true; //是否开启实时优化
	ContinuousRegistrationOption opt;
	bool precomputeFinderExtraDuringScan = false; // 默认仍在暂停时计算，打开后可前移到扫描阶段
	//是否应用实时优化结果，如果为false,仍进行后场融合，不进行后场切换
	bool isApplayRealtimeReg = true;
	bool setFlag = false;
};
