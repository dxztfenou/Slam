#ifndef ALGORITHM_REGISTRATION_PIPELINE_H
#define ALGORITHM_REGISTRATION_PIPELINE_H

/**
 * @brief 精简版 Pipeline - 只支持 RangeImage 类型
 * @note 接口与完整版RegistrationPipeline 保持一致，可直接替换
 */

#include "Traits.h"
#include "RigidMatrix.h"
#include "GlobalRegistPar.h"
#include "RangeData.h"
#include <memory>
#include <map>

	class RangeImage;

	// ========== 精简版独立定义的结构体和类（与完整版隔离） ==========
	
	// 控制分组行为参数
	struct RegGroupOpt
	{
		typedef enum
		{
			Auto = 0,		//< 自动分组，根据数据量大小。分组的目的是提高拼接速度
			Never,			//< 强制不分组
			Large,			//< 表示数据量较大
			Extreme			//< 表示数据量非常大
		}Type_e;

		int type = Auto;											//< 参考RegGroupOpt::Type_e说明
		const std::vector<std::vector<int>>* groupInfo = nullptr;	//< 如果需要手动指定分组信息，传入到这个参数。传入这个参数时，type参数无效。
																	//< 每一帧不可属于两个组，每一帧必须属于某个特定组。不满足会返回RetVal_ILLEGAL_INPUT

		//以下参数在type时never或者已指定groupInfo时无效
		double centerDiffThr = 90.0;								//< 分组需要的点云重心变化阈值
		double adjMeanDisThr = 0.5;									//< 分组需要的相邻帧平均点距阈值
		double minNumOfExtreme = 1000;								//< type为Auto时，Large和Extreme的交界数量
		const std::vector<std::vector<int>>* preGrouped = nullptr;	//< 预分组，注意，与groupInfo，这个参数设置了也不影响type起作用(仍未分组的帧可继续分组);只在groupInfo为null时生效!

		//两者均有效
		bool inGroupReg = false;									//< 是否启用组内拼接
	};

	// 图简化参数
	struct RegGraphCut
	{
		typedef enum
		{
			Never = 0,								//< 不进行图简化，默认值
			CutOneEveryFourDenseConnection,			//< 如果四个节点(一个组为一个节点)两两连接，则剪掉一个连接。在重复帧非常多时有较好效果
			CutOneEveryFourDenseConnectionFineOnly,	//< 和上一个版本原理一样，但是只考虑较好的连接（上一个版本不管连接质量）
			CutWithKeyFrame,						//< 在保证key之间不cut的前提下，进行裁剪
		}Tpye_e;
		int type = Never;
	};

	// 迭代终止条件
	struct RegIterationOpt
	{
		unsigned int loopTime = 50;			//< 最大迭代次数
		double convergence = 1.0e-5;		//< 收敛误差
	};

	// 找点条件
	struct RegSearchOpt
	{
		double maxRadius = 2.0;				//< 搜索半径最大值
		double minRadius = 2.0;				//< 当minRadius比maxRadius小时，随着迭代，搜索半径逐渐减小到minRadius。这样做能减轻噪声点对影响
		double angleThre = 30.0;			//< 对应点的法向夹角阈值，单位角度
		double percentage = 90.0;			//< 过滤掉较差对应点，取值[50-100]
		int simplification = 1;				//< 找点间隔，取值1，2，3，...

		bool useCloud = true;				//< 使用点云点对
		bool useRefWithId = false;			//< 精简版不支持标志点，固定为false
		bool useRefNoId = false;				//< 精简版不支持标志点，固定为false

		const std::vector<std::pair<int, int>>* rejectPairs = nullptr;  //< rejectPairs中的帧对被强制定义为没有对应点
	};

	// 是否支持多通
	struct RegMultiRegionOpt
	{
		bool support = false;				//< 是否支持多通模型；如果不支持，那么模型多通时将返回RetVal_MULTIPLY_REGIONS错误
		//以下参数在support为false时有效，两个约束可以至少使用一个，否则返回 RetVal_ILLEGAL_INPUT
		double maxDeleteFrameRate = 0.1;	//< 最多删掉多少比例的帧，为负时不生效 (-infinite, 0.5]
		int maxDeleteFrameNum = -1;			//< 最多删掉多上帧，为负时不生效(-infinite, +infinite)
	};

	struct RegAdvancedOpt
	{
		bool useLenThre = false;			//< 是否启用距离惩罚
		double lenThreDis = 1.0;			//< 距离惩罚阈值
		double refWeight = 0.3;				//< 标点权重（精简版不使用）
		bool skipZeroGroup = false;			//< 第一组不与其他组找对应点（反之成立）。只在部分条件下有效
		bool foreFinderUseAccurate = true;
		bool hasEditFrame = false;			//< 是否存在被编辑的点
		float editFrameThre = 0;			//< hasEditFrame的阈值，与编辑系统配合使用，可忽略
		int threadNum = 0;					//< 线程数量
		bool noRangeDataCache = false;		//< RangeData has a 3DImage cache
	};

	// 缓存接口（使用时注意对应的数据没有改变，否则会出错）
	class RegistrationBuffer
	{
	public:
		virtual ~RegistrationBuffer() {}
		virtual void clear() = 0;
		virtual bool clear(int id) = 0;
	};

	// 精简版 Pipeline - 只支持 RangeImage
	class RegistrationPipeline
	{
	private:
		RegistrationPipeline(const RegistrationPipeline&) = delete;
		RegistrationPipeline(RegistrationPipeline&&) = delete;
		RegistrationPipeline& operator=(const RegistrationPipeline&) = delete;
		RegistrationPipeline& operator=(RegistrationPipeline&&) = delete;
	public:
		// construct - 只支持 RangeImage
		RegistrationPipeline() = delete;
		/**
		 * @brief 构造函数 - 只支持 RangeImage
		 * @param[in] frameList  RangeImage 数据列表
		 * @note RangeImage 中的相机参数需要正确给出
		 * @warning 这是精简版，不支持 RangeData
		 */
		explicit RegistrationPipeline(const std::vector<const RangeImage*>& frameList);

		// set - 参数配置接口（与完整版一致）
		void set_group_info_opt(RegGroupOpt regGroupOpt);
		void set_graph_cut_opt(RegGraphCut regGraphCutOpt);
		void set_iteration_opt(RegIterationOpt regIterOpt);
		void set_seach_opt(RegSearchOpt searchOpt);
		void set_support_multi_region(RegMultiRegionOpt multiRegionOpt);
		void set_reg_advance_opt(RegAdvancedOpt regAdvOpt);

		//get/set
		RegGroupOpt& get_group_info_opt() { return m_groupOpt; }
		RegGraphCut& get_graph_cut_opt() { return m_graphCutOpt; }
		RegIterationOpt& get_iteration_opt() { return m_iterOpt; }
		RegSearchOpt& get_seach_opt() { return m_searchOpt; }
		RegMultiRegionOpt& get_support_multi_region() { return m_multiRegionOpt; }
		RegAdvancedOpt& get_reg_advance_opt() { return m_regAdvOpt; }
		const RegGroupOpt& get_group_info_opt()const { return m_groupOpt; }
		const RegGraphCut& get_graph_cut_opt()const { return m_graphCutOpt; }
		const RegIterationOpt& get_iteration_opt()const { return m_iterOpt; }
		const RegSearchOpt& get_seach_opt()const { return m_searchOpt; }
		const RegMultiRegionOpt& get_support_multi_region()const { return m_multiRegionOpt; }
		const RegAdvancedOpt& get_reg_advance_opt() const { return m_regAdvOpt; }

		// 标志点功能已移除（精简版不支持标志点）

		/**
		 * @brief 执行配准
		 * @param[out] deltaRigids 增量RT
		 * @param[out] errorValue 误差值
		 * @param[out] isDel 被删掉的帧
		 * @param[out] func 进度回调
		 * @return RetVal 参考RetVal定义
		 * @thread 无线程安全
		 */
		RetVal run(std::vector<RigidMatrix>& deltaRigids, double& errorValue, std::vector<bool>& isDel, CallbackProcFun func = nullptr);

		/**
		 * @brief 执行配准（带初始位置）
		 * @param[in/out] deltaRigids 增量RT（同时作为初始位置）
		 * @param[out] errorValue 误差值
		 * @param[out] isDel 被删掉的帧
		 * @param[out] func 进度回调
		 * @return RetVal 参考RetVal定义
		 * @thread 无线程安全
		 * @note 与run不同的是，deltaRigids同时作为初始位置。必须保证deltaRigids与点云帧数一致，否则返回RetVal_ILLEGAL_INPUT
		 */
		RetVal run_with_init_pos(std::vector<RigidMatrix>& deltaRigids, double& errorValue, std::vector<bool>& isDel, CallbackProcFun func = nullptr);

		/**
		 * @brief 获取本次运行的缓存
		 * @return buffer
		 * @thread 无线程安全
		 */
		std::shared_ptr<RegistrationBuffer> get_buffer() const { return m_buffer; }

		/**
		 * @brief 设置缓存，以节约一些计算时间
		 * @param[in] buffer get_buffer()获取的buffer
		 * @thread 无线程安全
		 * @warning! 需要保证输入的数据点云数据没有改变(每一个id对过去的还是原来的帧)，否则会出问题(API不检测这种情况)
		 */
		void set_buffer(std::shared_ptr<RegistrationBuffer> buffer) { m_buffer = buffer; }

		std::map<std::string, std::string>& get_option_ex() { return m_optionEx; }

	private:
		const std::vector<const RangeImage*>* m_data = nullptr;
		// 标志点相关成员已移除（精简版不支持标志点）
		RegGroupOpt			m_groupOpt;
		RegGraphCut			m_graphCutOpt;
		RegIterationOpt		m_iterOpt;
		RegSearchOpt		m_searchOpt;
		RegMultiRegionOpt	m_multiRegionOpt;
		RegAdvancedOpt		m_regAdvOpt;
		std::shared_ptr<RegistrationBuffer> m_buffer;
		std::map<std::string, std::string> m_optionEx;
	};

#endif // 

