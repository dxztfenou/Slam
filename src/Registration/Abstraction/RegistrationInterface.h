/*************************************************
* \brief 该文件定义registration的所有算法接口
**************************************************/

#ifndef ALGORITHM_REGISTRATION_REGISTRATION_INCLUDE_H
#define ALGORITHM_REGISTRATION_REGISTRATION_INCLUDE_H

#include "Cloud.h"
#include "RangeData.h"
#include "PointImage.h"
#include "./common/baseType/TriMesh.h"
#include "RangeImage.h"
#include "./CommonFuncTraits.h"
#include "GlobalRegistPar.h"
#include <memory>
#include <set>
#include <array>



/** 设置拼接接口使用的核心数
	*	@param[in]	num				核心数，>0表示指定核心数，=0表示使用所有核心，<0表示让API自己选择（现在是默认最大核心数-2）
	*	@note		
	*/
void set_parallel_core_num_for_registration(int num);

/** 全局优化
*  @param[in] modelList			优化模型列表
*  @param[in] resampleStep		深度图采样为图像的重采样步长
*  @param[in] simplification	找对应点的简化比例: 2,3,4,5,...等
*  @param[in] maxDistance		找对应点的最大距离
*  @param[in] repeat			最大迭代次数
*  @param[in] convergence		收敛值（点对Error变化量）
*  @param[in] percentage		点对使用率N(0<N<=100)
*  @param[in] useControlPoint	是否使用 关键点 优化
*  @param[out] errorValue		优化后，点对误差值
*  @param[out] deltaRigids		优化后，模型刚体变换 变化量
*  @param[out]  processCallBack   进度回调
*  @return RetVal, NOTE:可能返回RetVal::RetVal_MULTIPLY_REGIONS
*  NOTE: deltaRigids的大小为模型数量
*/ 
RetVal global_registertion(
    const std::vector<const  Pointimage* >& modelList,
    const float   resampleStep   ,
    const int     simplification ,
    const float   maxDistance    ,
    const int     repeat         ,
    const double  convergence    ,
    const double  percentage     ,
    const bool    useControlPoint,
    double&       errorValue,
    std::vector<RigidMatrix>& deltaRigids,
	CallbackProcFun callBack = nullptr);

/** 全局优化
*  @param[in] modelList			优化模型列表
*  @param[in] resampleStep		深度图采样为图像的重采样步长
*  @param[in] simplification	找对应点的简化比例: 2,3,4,5,...等
*  @param[in] maxDistance		找对应点的阈值最大距离
*  @param[in] minDistance		找对应点的阈值最小距离
*  @param[in] repeat			最大迭代次数
*  @param[in] convergence		收敛值（点对Error变化量）
*  @param[in] percentage		点对使用率N(0<N<=100)
*  @param[in] useControlPoint	是否使用 关键点 优化
*  @param[in] useRefPoint		是否使用 标志点 优化
*  @param[out] errorValue		优化后，点对误差值
*  @param[out] deltaRigids		优化后，模型刚体变换 变化量
*  @param[out]  processCallBack   进度回掉
*  @return RetVal, NOTE:可能返回RetVal::RetVal_MULTIPLY_REGIONS
*  NOTE: deltaRigids的大小为模型数量
*/ 
RetVal global_registertion(
    const std::vector<const  Pointimage* >& modelList,
    const float   resampleStep   ,
    const int     simplification ,
    const float   maxDistance    ,
    const float   minDistance    ,
    const int     repeat         ,
    const double  convergence    ,
    const double  percentage     ,
    const bool    useControlPoint,
    const bool    useRefPoint    ,
    double&       errorValue,
    std::vector<RigidMatrix>& deltaRigids,
	CallbackProcFun callBack = nullptr);

   


/** 组组拼接
* @param[in]	floatModelList		浮动模型列表
* @param[in]	FixedModelList		固定模型列表
* @param[in]	factorStep			深度图采样为平均点距的倍数
* @param[in]	simplification		找对应点的简化比例: 2,3,4,5,...等
* @param[in]	maxDistance			找对应点的最大距离
* @param[in]	repeat				最大迭代次数
* @param[in]	convergence			收敛值（点对Error变化量）
* @param[in]	percentage			点对使用率N(0<N<=100)
* @param[in]	useControlPoint		是否使用 关键点 优化
* @param[out]	errorValue			优化后，点对误差值
* @param[out]	deltaRigid			优化后，模型刚体变换 变化量 (floatModelList相对于fixedModelList)
* @param[out]	callBack			进度条
* @param[in]	checkOption 		是否对拼接质量进行校验。必须开启useControlPoint才有效
*  @return RetVal, NOTE:可能返回RetVal::RetVal_MULTIPLY_REGIONS
*  NOTE: 组内模型相对位置不变；
*/
RetVal pair_registertion(
    const std::vector<const Pointimage* >& floatModelList,
    const std::vector<const Pointimage* >& fixedModelList,
    const float   factorStep      ,
    const int     simplification  ,
    const float   maxDistance     ,
    const int     repeat          ,
    const double  convergence     ,
    const double  percentage      ,
    const bool    useControlPoint ,
    const bool    useRefPoint     ,
    double&       errorValue,
	RigidMatrix& deltaRigid,
	CallbackProcFun callBack = nullptr,
	RegistrationCheckOption checkOption = RegistrationCheckOption());


/*!
	* @brief   	超多帧关联简化后全局优化
	* @param[in]	modelList			优化模型列表
	* @param[in]	resampleStep		深度图采样为图像的重采样步长
	* @param[in]	simplification		找对应点的简化比例: 2,3,4,5,...等
	* @param[in]	maxDistance			找对应点的最大距离
	* @param[in]	repeat				最大迭代次数
	* @param[in]	convergence			收敛值（点对Error变化量）
	* @param[in]	percentage			点对使用率N(0<N<=100)
	* @param[in]	useControlPoint		是否使用 关键点 优化
	* @param[out]	errorValue			优化后，点对误差值
	* @param[out]	deltaRigids			优化后，模型刚体变换 变化量， deltaRigids.size() == modelList.size()
	* @param[out]	improved			误差是否降低了，若否，则 deltaRigids 中全为 I 矩阵
	* @param[in]	debug_mode			调试模式，是否显示运行细节
	*/
RetVal largescale_sparse_registration(
	const std::vector<const Pointimage* >& modelList,
	const float		resampleStep,
	const int		simplification,
	const float		maxDistance,
	const int		repeat,
	const double	convergence,
	const double	percentage,
	const bool		useControlPoint,
	double&			errorValue,
	std::vector<RigidMatrix>&	deltaRigids,
	bool&			improved);

/*!
* @brief   		扩展版超多帧关联简化后全局优化 (可容忍异常帧) ，这个和上面哪个先只挑选一个实现
* @param[in]	modelList			优化模型列表
* @param[in]	resampleStep		深度图采样为图像的重采样步长
* @param[in]	simplification		找对应点的简化比例: 2,3,4,5,...等
* @param[in]	maxDistance			找对应点的最大距离
* @param[in]	repeat				最大迭代次数
* @param[in]	convergence			收敛值（点对Error变化量）
* @param[in]	percentage			点对使用率N(0<N<=100)
* @param[in]	useControlPoint		是否使用 关键点 优化
* @param[out]	errorValue			优化后，点对误差值
* @param[out]	deltaRigids			优化后，模型刚体变换 变化量， deltaRigids.size() == modelList.size()
* @param[out]	improved			误差是否降低了
* @param[out]	frames_in_group		各帧是否在最终的全局优化帧系列中
* @param[in]	debug_mode			调试模式，是否显示运行细节
*/
RetVal  largescale_sparse_registration_ext(
	const std::vector<const Pointimage* >& modelList,
	const float		resampleStep,
	const int		simplification,
	const float		maxDistance,
	const int		repeat,
	const double	convergence,
	const double	percentage,
	const bool		useControlPoint,
	double&			errorValue,
	std::vector<RigidMatrix>&	deltaRigids,
	bool&			improved,
	std::vector<bool>&			frames_in_group);

/**	@brief			基于找关键帧的全局Pointimage全局优化
	*	@param[in]		modelList			data
	*	@param[in]		mesh				需要mesh来找关键帧
	*	@param[out]		deltaRigids			deltaRT结果
	*	@param[out]		framesInGroup		标志是否正确帧
	*	@param[out]		groupIds			分组信息
	*	@param[out]		keyFrames			关键帧信息
	*	@param[out]		globalRigids		直接到世界坐标系的rt
	*	@param[in]		opt					算法参数设置
	*	@warning        由于AI信息缺失，输入的RangeImage内部需要填充AI信息
	*	@warning        由于RT精度问题，输入的RangeImage会修改RT，但保证返回后RT和输入时一样。
	*	@return			RetVal
	*/
RetVal largescale_registration_use_keyframe(
	const std::vector<const Pointimage* >& modelList,
	const AdtMesh& mesh,
	std::vector<RigidMatrix>&	deltaRigids,
	std::vector<bool>&			framesInGroup,
	std::vector<int>&			groupIds,
	std::vector<int>&			keyFrames,
	std::vector<RigidMatrix>&	globalRigids,
	LargeScaleKeyframeOpt opt = LargeScaleKeyframeOpt(),
	CallbackProcFun callBack = nullptr
);
//overload functions
static inline RetVal largescale_registration_use_keyframe(
	const std::vector<const Pointimage* >& modelList,
	const AdtMesh& mesh,
	std::vector<RigidMatrix>&	deltaRigids,
	std::vector<bool>&			framesInGroup,
	LargeScaleKeyframeOpt opt = LargeScaleKeyframeOpt(),
	CallbackProcFun callBack = nullptr
)
{
	std::vector<int>			groupIds, keyFrames;
	std::vector<RigidMatrix>	globalRigids;
	return largescale_registration_use_keyframe(modelList, mesh, deltaRigids, framesInGroup, groupIds, keyFrames, globalRigids, opt, callBack);
}
static inline RetVal largescale_registration_use_keyframe(
	const std::vector<const Pointimage* >& modelList,
	const AdtMesh& mesh,
	std::vector<RigidMatrix>&	deltaRigids,
	std::vector<bool>&			framesInGroup,
	std::vector<int>&			groupIds,
	LargeScaleKeyframeOpt opt = LargeScaleKeyframeOpt(),
	CallbackProcFun callBack = nullptr
)
{
	std::vector<int>			keyFrames;
	std::vector<RigidMatrix>	globalRigids;
	return largescale_registration_use_keyframe(modelList, mesh, deltaRigids, framesInGroup, groupIds, keyFrames, globalRigids, opt, callBack);
}
static inline RetVal largescale_registration_use_keyframe(
	const std::vector<const Pointimage* >& modelList,
	const AdtMesh& mesh,
	std::vector<RigidMatrix>&	deltaRigids,
	std::vector<bool>&			framesInGroup,
	std::vector<int>&			groupIds,
	std::vector<int>&			keyFrames,
	LargeScaleKeyframeOpt opt = LargeScaleKeyframeOpt(),
	CallbackProcFun callBack = nullptr
	)
{
	std::vector<RigidMatrix>	globalRigids;
	return largescale_registration_use_keyframe(modelList, mesh, deltaRigids, framesInGroup, groupIds, keyFrames, globalRigids, opt, callBack);
}

/*!
	* @brief   	单点或多点拼接
	* @note		若单点，则仅平移；若点对数目 >= 3，则由点对计算刚体变换 
	* @param[in]	obj				浮动点集
	* @param[in]	ref				固定点集
	* @param[out]	mat				刚体变换
	* @param[in]	weight			对应点的权重，若 weight.size() == 0, 则对应点的权重默认1
	*/
RetVal multi_points_align(const std::vector<Eigen::Vector3d>& obj, const std::vector<Eigen::Vector3d>& ref,
	RigidMatrix& mat, const std::vector<double>& weight = std::vector<double>());

/** 全局组组优化
*  @param[in] modelList	优化模型列表
*  @param[in] groupIdxes	分组信息
*  @param[in] resampleStep		深度图采样为图像的重采样步长
*  @param[in] simplification	找对应点的简化比例: 2,3,4,5,...等
*  @param[in] maxDistance		找对应点的最大距离
*  @param[in] repeat			最大迭代次数
*  @param[in] convergence		收敛值（点对Error变化量）
*  @param[in] percentage		点对使用率N(0<N<=100)
*  @param[in] useControlPoint	是否使用 关键点 优化
*  @param[out] errorValue		优化后，点对误差值
*  @param[out] deltaRigids		优化后，模型刚体变换 变化量
*  @param[out]	callBack		进度条
*  @return RetVal, NOTE:可能返回RetVal::RetVal_MULTIPLY_REGIONS
*  NOTE: 组内模型相对位置不变
*        0<=groupIdxes[g][i]<modelList.size && sum(groupIdxes)==modelList.size
*        deltaRigids的大小为groupIdxes的大小
*/ 
RetVal group_registertion(
    const std::vector<const  Pointimage* >& modelList,
    const std::vector<std::vector<int>>& groupIdxes,
    const float   resampleStep   ,
    const int     simplification ,
    const float   maxDistance    ,
    const int     repeat         ,
    const double  convergence    ,
    const double  percentage     ,
    const bool    useControlPoint,
    double&       errorValue	 ,
    std::vector<RigidMatrix>& deltaRigids,
	CallbackProcFun func = nullptr);


/** 全局组组优化
*  @param[in] modelList	优化模型列表
*  @param[in] groupIdxes	分组信息
*  @param[in] resampleStep		深度图采样为图像的重采样步长
*  @param[in] simplification	找对应点的简化比例: 2,3,4,5,...等
*  @param[in] maxDistance		找对应点的阈值--最大距离
*  @param[in] maxDistance		找对应点的阈值--最小距离
*  @param[in] repeat			最大迭代次数
*  @param[in] convergence		收敛值（点对Error变化量）
*  @param[in] percentage		点对使用率N(0<N<=100)
*  @param[in] weightRatio		点云权重比率(0.0 <W<1.0)；只有当useControlPoint为true时才有意义
*  @param[in] useControlPoint	是否使用 关键点 优化
*  @param[in] useNormal 		RT求解过程 是否使用法向约束
*  @param[out] errorValue		优化后，点对误差值
*  @param[out] deltaRigids		优化后，模型刚体变换 变化量
*  @param[out]	callBack		进度条
*  @return RetVal, NOTE:可能返回RetVal::RetVal_MULTIPLY_REGIONS
*  NOTE: 组内模型相对位置不变
*        0<=groupIdxes[g][i]<modelList.size && sum(groupIdxes)==modelList.size
*        deltaRigids的大小为groupIdxes的大小
*        点对查找半径从maxDistance线性降低到minDistance
*        点云点与标志点 点对权重分配
*        点对查找方式：如果使用法向则用Image查找；否则用基于Image的投影
*/ 
RetVal group_registertion(
    const std::vector<const  Pointimage* >& modelList,
    const std::vector<std::vector<int>>& groupIdxes,
    const float   resampleStep   ,
    const int     simplification ,
    const float   maxDistance    ,
    const float   minDistance    ,
    const int     repeat         ,
    const double  convergence    ,
    const double  percentage     ,
    const double  weightRatio    ,
    const bool    useControlPoint,
    const bool    useNormal      ,
    double&       errorValue     ,
	std::vector<RigidMatrix>& deltaRigids,
	CallbackProcFun func = nullptr, bool low_memory = false);

/** 全局组组优化
*  @param[in] modelList	优化模型列表
*  @param[in] groupIdxes	分组信息
*  @param[in] rejectGroupPairs	不建立对应的的组(groupIdxes)列表
*  @param[in] resampleStep		深度图采样为图像的重采样步长
*  @param[in] simplification	找对应点的简化比例: 2,3,4,5,...等
*  @param[in] maxDistance		找对应点的阈值--最大距离
*  @param[in] maxDistance		找对应点的阈值--最小距离
*  @param[in] repeat			最大迭代次数
*  @param[in] convergence		收敛值（点对Error变化量）
*  @param[in] percentage		点对使用率N(0<N<=100)
*  @param[in] weightRatio		点云权重比率(0.0 <W<1.0)；只有当useControlPoint为true时才有意义
*  @param[in] useControlPoint	是否使用 关键点 优化
*  @param[in] useNormal 		RT求解过程 是否使用法向约束
*  @param[out] errorValue		优化后，点对误差值
*  @param[out] deltaRigids		优化后，模型刚体变换 变化量
*  @param[out]	callBack		进度条
*  @return RetVal, NOTE:可能返回RetVal::RetVal_MULTIPLY_REGIONS
*  NOTE: 组内模型相对位置不变
*        0<=groupIdxes[g][i]<modelList.size && sum(groupIdxes)==modelList.size
*        deltaRigids的大小为groupIdxes的大小
*        点对查找半径从maxDistance线性降低到minDistance
*        点云点与标志点 点对权重分配
*        点对查找方式：如果使用法向则用Image查找；否则用基于Image的投影
*/
RetVal group_registertion(
	const std::vector<const  Pointimage* >& modelList,
	const std::vector<std::vector<int>>& groupIdxes,
	const std::vector<std::pair<int,int>>& rejectGroupPairs,
	const float   resampleStep,
	const int     simplification,
	const float   maxDistance,
	const float   minDistance,
	const int     repeat,
	const double  convergence,
	const double  percentage,
	const double  weightRatio,
	const bool    useControlPoint,
	const bool    useRefPoint,
	const bool    useNormal,
	double&       errorValue,
	std::vector<RigidMatrix>& deltaRigids,
	CallbackProcFun func = nullptr);

/**
* @brief   		计算多片模型的旋转中心轴
* @details		
* @param[in]	modelList       用于计算轴的模型，（模型绕轴旋转）
* @param[in]	factorStep		深度图采样为平均点距的倍数
* @param[in]	simplification	找对应点的简化比例: 2,3,4,5,...等
* @param[in]	maxDistance		找对应点的最大距离
* @param[in]	repeat			最大迭代次数
* @param[in]	convergence		收敛值（点对Error变化量）
* @param[in]	percentage		点对使用率N(0<N<=100)
* @param[in]	calibAngle		标定旋转角度
* @param[in]	toleranceRatio	旋转角度正负偏差比例0.5（第N某个模型的角度范围 [calibAngle*(N-toleranceRatio), calibAngle*(N+toleranceRatio)]）
* @param[in]	axisDotThre		每一帧与第一帧计算出轴的方向，这些轴的dot值之间的最小容忍值。建议值 0.98
* @param[in]	axisDiffDisMax	每一帧与第一针计算出轴的位置（位于点云中间位置），这些点的径向容忍最大值。建议值 2.0
* @param[out]	axisNorm	    中心轴方向向量
* @param[out]	axisPoint	    中心轴所过点
* NOTE: modelList刚体变换矩阵都为单位矩阵,否则返回RetVal_ILLEGAL_INPUT
*/
RetVal compute_rotate_axis(
    const std::vector<const Pointimage*>& modelList,
    const float   factorStep      ,
    const int     simplification  ,
    const float   maxDistance     ,
    const int     repeat          ,
    const double  convergence     ,
    const double  percentage      ,
    const double  calibAngle      ,
	const double  toleranceRatio  ,
	const double  axisDotThre     ,
	const double  axisDiffDisMax  ,
    Eigen::Vector3f& axisNorm      ,
	Eigen::Vector3f& axisPoint);

/**
	* @brief   		轴标定、轴拼接
	* @param[in]	modelList       用于计算轴的模型，至少4帧
	* @param[in]	initAxisNorm	轴的初始位置，如果提供请保证initAxisNorm.norm()接近1，如果不提供则必须全为0.
	* @param[in]	initAxisPoint	轴上的一个点，仅在initAxisNorm有效时使用。
	* @param[in]	initAngles		每一帧的初始转动量，仅在initAxisNorm有效时使用，数组大小与modelList相同。单位为角度
	* @param[out]	axisNorm	    中心轴方向向量
	* @param[out]	axisPoint	    中心轴所过点
	* @param[out]	angles			每一帧的转动量 angles[0] == initAngles[0]
	* @warning		modelList中的rt在此处是无效的，因此，根据轴、转角计算的RT也应该完全覆盖modelList的rt，而不是叠加。
	* @note		所有转角以角度制来表示
	* @note		opt中的一些参数与其他拼接api有区别，请参考定义
	* @note		帧的转动量很小时，可以用来作轴的标定(粗标定)，不需要提供初始位置；
	            帧的转动量很大时，可以用来作轴拼接或者精标定，必须提供初始位置。
	* @note		认为第一帧固定
	*/
RetVal axis_registration(
	const std::vector<const Pointimage*>& modelList,
	Eigen::Vector3d initAxisNorm,
	Eigen::Vector3d initAxisPoint,
	const std::vector<double>& initAngles,
	Eigen::Vector3d& axisNorm,
	Eigen::Vector3d& axisPoint,
	std::vector<double>& angles,
	AxisRegOpt opt = AxisRegOpt());

/**
	* @brief   	基准面计算
	* @param[in]	modelList       用于计算轴的模型，至少4帧
	* @param[in]	axisNorm	    中心轴方向向量
	* @param[in]	axisPoint	    中心轴所过点
	* @param[out]	basePlane	    基准平面
	* @param[in]	bAnticlockwise	转台是否是逆时针
	*/
RetVal axis_calculate_base_plane(
	const std::vector<const Pointimage*>& modelList,
	Eigen::Vector3d axisNorm,
	Eigen::Vector3d axisPoint,
	Eigen::Vector4d& basePlane,
	bool bAnticlockwise = true);
/**
	* @brief   	轴摆正
	* @param[in]	axisNorm	    中心轴方向向量
	* @param[in]	axisPoint	    中心轴所过点
	* @param[in]	dstAxisNorm	    目标轴朝向
	* @param[in]	basePlane	    基准平面,see axis_calculate_base_plane
	* @param[out]	rt				当前坐标系的点乘以rt后到目标坐标系的点
	*/
RetVal axis_translate(
	Eigen::Vector3d axisNorm,
	Eigen::Vector3d axisPoint,
	Eigen::Vector3d dstAxisNorm,
	Eigen::Vector4d basePlane,
	RigidMatrix& rt
);

/**
* @brief   		给定转轴、三给转角，反算转角
* @param[in]	rotate			旋转矩阵
* @param[in]	axis1			第 1 个轴
* @param[in]	axis2			第 2 个轴
* @param[in]	axis3			第 3 个轴
* @param[out]	angles			一次表示绕输入的三个轴的转动角度
* @param[out]	maxErrorAngle	由于角度限制原因导致rotate无法转到时，这个角度表示了误差值
* @param[in]	opt				算法选项
* @return		RetVal
* @note	    	rotate 约等于 r1*r2*r3; ri是绕axisi转动angles[i-1]的旋转矩阵
*/
RetVal axis_rotate_angle_extract(
	Eigen::Matrix3d rotate,
	Eigen::Vector3d axis1,
	Eigen::Vector3d axis2,
	Eigen::Vector3d axis3,
	Eigen::Vector3d& angles,
	double& maxErrorAngle,
	AxisRotateAngleExtractOpt opt = AxisRotateAngleExtractOpt()
	);

/**
* @brief   		计算旋转矩阵
* @details		获取绕轴旋转的旋转矩阵
* @param[in]	angle       绝对角度, 带正负符号
* @param[in]	axisNorm	中心轴方向向量, 已经归一化
* @param[in]	axisPoint	中心轴所过点
* @param[out]	rigid	    旋转矩阵
* NOTE: compute_rotate_axis计算出的axisNorm朝向可能是反向的。
* 旋转角度定义如下：右手大拇指与axisNorm方向保持一致，其余四指抓握方向则为旋转正方向。
* 调用时，注意angle的正负与axisNorm的方向是否匹配。
*/
RetVal compute_rotate_matrix(
    const float angle,
    const Eigen::Vector3f& axisNorm,
    const Eigen::Vector3f& axisPoint,
    RigidMatrix&  rigid);

/** \brief 牙齿数据的快速全局优化
	*  \param[in]   datas            牙齿扫描数据.法向量必须存在
	*  \param[out]  deltaRigids      各帧 RT 增量
	*  \param[out]  isDel            是否在优化的时候删除
	*  \param[in]	simplification	  找对应点的简化比例: 2,3,4,5,...等
	*  \param[in]	maxDistance		  找对应点的最大距离
	*  \param[in]	repeat			  最大迭代次数
	*  \param[in]  centerDiffThr     分组需要的点云重心变化阈值
	*  \param[in]  adjMeanDisThr     分组需要的相邻帧平均点距阈值
	*  \param[in]  deleteThr         删除的帧数不能超过百分之deleteThr
	*	\param[in]  minNumOfExtreme   数据量很大的情况下，API内部要有特定优化。帧数参过这个参数的数据会使用这个优化。
	*	\param[out] processCallBack   进度回掉
	*	\param[in]  useLenThre		  是否启用距离惩罚
	*	\param[in]  lenThreDis        距离惩罚阈值
	\  \note  标志点暂时不考虑法向量
	*/	
RetVal teeth_scan_registration(const std::vector<const Pointimage*>& datas,
	std::vector<RigidMatrix>& deltaRigids, std::vector<bool>& isDel,
	int simplification = 5, float maxDistance = 5.0, int repeat = 50,
	double centerDiffThr = 90.0, double adjMeanDisThr = 0.5, double deleteThr = 10.0, int minNumOfExtreme = 1000,
	CallbackProcFun processCallBack = nullptr,
	bool useLenThre = false,
	double lenThreDis = 0.5);

/** \brief 牙齿数据的快速全局优化重载版本，并多增加两个选项，详情见参数说明
	*  \param[in]   datas            人体扫描数据.法向量必须存在
	*  \param[out]  deltaRigids      各帧 RT 增量
	*  \param[out]  isDel            是否在优化的时候删除
	*  \param[in]	opt				  算法选项
	*	\param[out] processCallBack   进度回掉
	*/
RetVal teeth_scan_registration(const std::vector<const Pointimage*>& datas,
	std::vector<RigidMatrix>& deltaRigids, std::vector<bool>& isDel,
	BodyScanRegistrationOpt opt,
	CallbackProcFun processCallBack = nullptr);



/** @brief		后台持续优化
	*	@warning	如果数据传入有误，内部将会停止功能
	*	@warning	目前所有API都不是线程安全的，如有需要后续修改
	*	@note		内部id由调用add_frame、add_frames时决定，并始终不变。即使某个id帧被删除了，这个id也预留着
	*	@note		所有pointImage的点云不可为空，必须携带法向
	*/
class ContinuousRegistration
{
public:
	struct Option
	{
		double combineDistance = 0.02;	//< 分组间距，建议使用默认值。待实际测试后修改默认值
		bool threadSafe = false;		//< 是否提供多线程访问保护。true会影响性能
		int simpleRate = 4;				//< 简化比例
		double updateDis = 0.3;			//< 定位误差提示更新阈值，改参数越小，越容易提示更新。
		unsigned int leastUpdateThre = 100;	//< 多少次以内不再重复提示更新，调用done_update()会重置
		unsigned int maxUpdateThre = 500;	//< 每超过这个次数一定会提示更新，调用done_update()会重置
		bool isIntraoral = false;		//< 是否口内环境。口内噪声多，后台会尽可能作优化
		bool reduceShift = true;	    //< 是否降低全局抖动。开启后，第0帧将不是单位矩阵
		bool useGInfo = false;			//< 是否对关键进行分组。旧版本没有
		bool selectFirstIfFramesTooMuch = true;		//< 帧数过多时，优化流程，先选关键帧。
		static Option defaul(){ return Option(); }
	};
	typedef enum
	{
		// const RangeImage*均可为空，但是add_frame(s)时最好不要为空。update时为空代表删除。数据必须有法向。
		KeyframeDentalVersion = 1		
	}Version_e;
	typedef std::shared_ptr<ContinuousRegistration> Instance;
	typedef struct
	{
		bool isDel;		//是否删除。这个为true，其他的均无效
		bool needKeep; //表示拼接去冗余结果，true表示不可删除，false表示可删除

		bool isKey;		//是否关键帧
		bool isNormal;	//是否普通帧
		bool unDealed;	//既不是关键帧，也不是普通帧，属于新来的帧，还没有选关键帧，也没有被删除。

		int dstKeyFrameid; //isNormal有效时，指示它对应哪一个关键帧（普通帧与其对应的关键帧之间不存在相互运动）

		RigidMatrix rt;	//当前帧RT
	}FrameInfo_t;
	struct CallBackInfo
	{
		// 如果返回的RT大小小于数据量(接收到的)，则表示后台未完成
		std::vector<FrameInfo_t> frameInfo;
		std::vector<std::vector<int>> keyFrameGroup;//关键帧分组
		//summuraInfo. only for show
		mutable int keyFrameNum = 0;		
		mutable int normalFrameNum = 0;
		mutable int notDealFrameNum = 0;
		void cal_sum() const
		{
			keyFrameNum = 0;
			normalFrameNum = 0;
			notDealFrameNum = 0;
			for (auto& t : frameInfo)
			{
				if (t.isKey) ++keyFrameNum;
				if (t.isNormal) ++normalFrameNum;
				if (t.unDealed) ++notDealFrameNum;
			}
		}
	};
	/**
		*	@brief	回调函数，表示这些帧已在后台拼接好。收到通知时请调用fast_reg拼接那些没有拼接的帧
		*	@note	第一个std::vector<bool>表示是否被删除
		*	@note	第二个std::vector<bool>表示拼接去冗余结果，true表示不可删除，false表示可删除
		*	@note	如果返回的RT大小小于数据量(接收到的)，则表示后台未完成
		*/
	typedef std::function<void(std::vector<RigidMatrix>, std::vector<bool>, std::vector<bool>)> CallBack;
		
	//参考CallBackInfo的定义。infos这个数据的权限只在回调期间有效。
	typedef std::function<void(const CallBackInfo& infos)> CallBackEx;
		
	class IFastReg{
	public:
		virtual ~IFastReg(){}
		/** 快速拼接
			*  @param[in]  datas			要拼接的帧，帧号从idx0开始累加
			*  @param[out] deltaRTs		优化后的deltaRT，与datas长度一致
			*  @param[in]  lastDeltaRts	前台使用的rt状态。size必须大于等于frame_size()
			*  @param[in]  correspondingId	datas中每一帧对应的帧号
			*  @param[in]  parallel		是否并行
			*  @thread		无线程安全
			*	@warning	datas必须带法向，否则内部将终止运作
			*	@note		每次调用后，后台的 idx0 += datas.size()
			*	@ret		RetVal
			*/
		virtual RetVal fast_reg(
			const std::vector<const Pointimage*>& datas,
			std::vector<RigidMatrix>& deltaRTs,
			const std::vector<RigidMatrix>& lastDeltaRts,
			const std::vector<int>& correspondingId,
			bool parallel) = 0;
		//返回当前FastRegObject的后台帧数量。测试可检测前后台帧数是否一致
		virtual int frame_size() = 0;
	};
	typedef std::shared_ptr<IFastReg> FastRegObject;

	virtual ~ContinuousRegistration(){}

		
	/** 获取一个快速拼接对象（可以存储一些缓存，消除多次fast_ret的重复计算）
		*  @param[in]  idx0			起始帧号
		*  @thread		无线程安全
		*	@ret		FastRegObject	可调用对象，可能是null(idx0不正确)
		*/
	virtual FastRegObject create_fast_reg_object(int idx0) = 0;

	/** 阻塞API，初始化已有的帧
		*  @param[in]  datas			 帧
		*  @param[in]  correspondingIds datas中每一帧对应的帧号
		*  @param[in]  initCB			 API返回前会调用initCB。注意，create传入的callBack不会被调用。
		*  @thread		无线程安全
		*	@warning	data必须带法向，否则内部将终止运作
		*	@warning	必须在add_frame(s)接口之前调用。可以不调用
		*	@ret		RetVal			 如果返回的不是RetVal_OK,则其他函数全部失效，请注意这个函数的返回值
		*/
	virtual RetVal init_frames(
		const std::vector<const Pointimage*>& datas,
		const std::vector<int>& correspondingIds,
		CallBackEx initCB) = 0;

	/** 添加帧到后台
		*  @param[in]  data			帧
		*  @param[in]  correspondingId	data对应的帧号，第0帧随意，其它帧必须提供正确的对应帧
		*  @thread		无线程安全
		*	@warning	data必须带法向，否则内部将终止运作
		*	@note		data可以没有数据点甚至可以是nullptr，现在不会出错
		*	@ret		RetVal
		*/
	virtual RetVal add_frame(
		const Pointimage* data,
		int correspondingId) = 0;

	/** 添加帧到后台
		*  @param[in]  datas			 帧
		*  @param[in]  correspondingIds datas中每一帧对应的帧号
		*  @thread		无线程安全
		*	@warning	data必须带法向，否则内部将终止运作
		*	@note		data可以没有数据点甚至可以是nullptr，现在不会出错
		*	@ret		RetVal
		*/
	virtual RetVal add_frames(
		const std::vector<const Pointimage*>& datas,
		const std::vector<int>& correspondingIds) = 0;

	/** 更新帧数据
		*  @param[in]  frameId			 帧id
		*  @param[in]  datas			 新的数据帧
		*  @thread		无线程安全
		*	@warning	data必须带法向，否则内部将终止运作
		*	@note		data可以没有数据点甚至可以是nullptr，这两个都表示删除
		*	@ret		RetVal
		*/
	virtual RetVal update_frame(
		int frameId,
		const Pointimage* data) = 0;

	/** 
		*  @param[in]  rts				通知后台使用这些rt更新了前台数据
		*  @param[in]  idDel			通知后台使用这些flag更新了前台数据
		*  @thread		无线程安全
		*	@note		更新数据后调用，之后一定次数(leastUpdateThre)内不再提示更新
		*/
	virtual void done_update(const std::vector<RigidMatrix>& rts, const std::vector<bool>& isDel) = 0;

	/** 更新帧数据
		*  @thread		无线程安全
		*	@note		返回需要更新。每次调用后，内部会重新置为false
		*/
	virtual bool need_update() = 0;

	/** 是否可用
		*  @thread		无线程安全
		*	@note		过程中，如果添加了非法的数据，则is_alive会返回false，后台停止运行。发布前应修复任何出现false的情况
		*	@ret		boool
		*/
	virtual bool is_alive() = 0;

	/** 停止后台运行
		*  @thread		无线程安全
		*	@note		析构时，自动调用
		*/
	virtual void stop() = 0;
		
	/** 获取keyframe
		*  @thread		无线程安全
		*	@note		必须在stop之后调用
		*	@ret		所有keyframe的id
		*/
	virtual std::vector<int> key_frames() = 0;

	/** 内部使用！获取后台单帧数据
		*  @param[out]	images			单帧数据。只能设置flag，不能squeeze！
		*  @param[in]	imageInfo		关键帧信息等。rt不能使用，都是单位矩阵
		*  @thread		无线程安全
		*	@note		目前只能在call_back里获取。否则返回false
		*	@warning	images会由nullptr。不要delete这里面的指针
		*/
	virtual bool get_interal_frames(
		std::vector<RangeImage*>& images,
		std::vector<FrameInfo_t>& imageInfo) = 0;

	// 创建实例
	//*@thread		无线程安全
	static Instance create(CallBackEx callBack, Version_e version, Option opt);

	/** @brief		创建实例
		*  @param[in]	callBack		回调通知函数
		*  @param[in]	version			固定输入KeyframeDentalVersion
		*  @param[in]	opt				参数
		*  @param[in]	fixFrames		已经扫描出来的固定帧
		*  @thread		无线程安全
		*	@ret		Instance		返回扫描实例
		*	@note		fixFrames中的帧不会占用id，后续Instance。成员函数还是从0开始
		*/
	static Instance create(CallBackEx callBack, Version_e version, Option opt, const std::vector<const RangeImage*>& fixFrames);

private:
	static CallBackEx _cb_trans(CallBack callBack)
	{
		if (!callBack)
			return CallBackEx();
		CallBackEx func = [callBack](const CallBackInfo& infos)
		{
			std::vector<RigidMatrix> rts;
			std::vector<bool> isDel;
			std::vector<bool> needKeep;
			rts.resize(infos.frameInfo.size());
			isDel.resize(infos.frameInfo.size());
			needKeep.resize(infos.frameInfo.size());
			for (size_t i = 0; i < rts.size(); ++i)
			{
				rts[i] = infos.frameInfo[i].rt;
				isDel[i] = infos.frameInfo[i].isDel;
				needKeep[i] = infos.frameInfo[i].needKeep;
			}
			callBack(rts, isDel, needKeep);
			return;
		};
		return func;
	}
};




/** @brief		特征拼接后的简易全局拼接及特征结果判定
	*	@note		所有点云需带法向
	*	@note		
	*/
class CloudPairRegistrationWithCheck
{
public:
	//如果参数不满足需求，则返回的实例是空实例。可通过is_null判断
	struct Option
	{
		double searchRadius = 2.0;	//< 搜索半径，建议使用默认值 [1.0,4.0]
		int maxIterTime = 4;		//< 最大迭代次数，两帧拼接不需要太多次迭代，默认值即可, [1,10]
		double convergence = 1.0e-5;//< 收敛条件，建议使用默认值,(0, 0.01]
		int seedNum = 2000;			//< 随机采样数量，>=1000
			
		double fineDistance = 0.1;	//< 对应点误差小于这个值认为是足够小, [0.1-0.5]
		double finePercentage = 0.6;//< fineDistance对应点比例占这个比例以上才认为全局拼接成功, [0.5, 0.9]
		double maxAvgMoveDis = 3.0;	//< 拼接前后总体平均位移不应超过这个值，[3.0, infinite)
	};
	typedef std::shared_ptr<CloudPairRegistrationWithCheck> Instance;
	// 创建实例
	//*@thread		无线程安全
	static Instance create(Option opt);
	static Instance create_for_edentulous_case(Option opt);

	virtual ~CloudPairRegistrationWithCheck(){}

	/** @brief		设置固定点云
		*  @param[in]	ref				点云
		*	@ret		bool			是否成功
		*/
	virtual bool set_ref_cloud(const Cloud& ref) = 0;

	/** @brief			设置固定点云
		*  @param[in]		obj				点云
		*	@param[in/out]	mat				obj相对于ref的刚体变换，初始值作为初始位置
		*	@param[out]		isAligned		是否成功
		*	@ret			RetVal			
		*/
	virtual RetVal registration(const Cloud& obj, RigidMatrix& mat, bool& isAligned) = 0;

	/** @brief		清除所有缓存和状态
		*	@ret		void
		*/
	virtual void clear() = 0;

	// create时参数不当会得到一个空实例，用这个API验证
	//*@thread		无线程安全
	virtual bool is_null() = 0;
};


#endif //ALGORITHM_REGISTRATION_REGISTRATION_INCLUDE_H
