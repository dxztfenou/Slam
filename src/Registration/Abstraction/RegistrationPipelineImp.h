#ifndef ALGORITHM_REGISTRATION_PIPELINE_IMP_RANGEIMAGE_ONLY_H
#define ALGORITHM_REGISTRATION_PIPELINE_IMP_RANGEIMAGE_ONLY_H

/**
 * @brief RegistrationPipelineImp - 只支持 RangeImage 类型

 */

#include "../RegistrationPipeline.h"
#include "ProcessCallback/ProcessCallback.h"
#include <common/baseType/Image.h>
#include <common/memory/VectorRef.h>
#include <map>

namespace Registration{
	class Buffer;
}

	class RegistrationObject;
	class IFinder;
	class IGrouper;
	class IRunningPairs;
	class IGroupCut;
	class IMatSolver;
	class IConverge;
	class IRegistration;
	
	class RegistrationPipelineImp_RangeImageOnly
	{
	public:
		RegistrationPipelineImp_RangeImageOnly();
		~RegistrationPipelineImp_RangeImageOnly();

		/**
		* @brief 处理配准流程（只支持 RangeImage）
		* @param[out] deltaRigids 增量RT
		* @param[out] errorValue 误差值
		* @param[out] isDel 被删掉的帧
		* @param[in] data RangeImage 数据指针
		* @param[in] refPoints 参考点（可选）
		* @param[in] refNormals 参考点法向（可选）
		* @param[in] groupOp 分组选项
		* @param[in] regGraphCutOpt 图简化选项
		* @param[in] iterOpt 迭代选项
		* @param[in] searchOpt 搜索选项
		* @param[in] multiRegionOpt 多区域选项
		* @param[in] regAdvancedOpt 高级选项
		* @param[in] top RegistrationObject
		* @param[in] useInitPos 是否使用初始位置
		* @param[in] buffer 缓冲区
		* @param[in] func 回调函数
		* @param[in] optionEx 扩展选项
		* @return RetVal
		*/
		RetVal process(
			std::vector<RigidMatrix>& deltaRigids, 
			double& errorValue, 
			std::vector<bool>& isDel,
			const std::vector<const RangeImage*>* data,
			const Vector2Ref<Eigen::Vector3d>* refPoints,  // 精简版不支持标志点，始终为 nullptr
			const Vector2Ref<Eigen::Vector3d>* refNormals, // 精简版不支持标志点，始终为 nullptr 
			RegGroupOpt			groupOp,
			RegGraphCut			regGraphCutOpt,
			RegIterationOpt		iterOpt,
			RegSearchOpt		searchOpt,
			RegMultiRegionOpt	multiRegionOpt,
			RegAdvancedOpt		regAdvancedOpt,
			RegistrationObject* top,
			bool useInitPos,
			Registration::Buffer& buffer,
			CallbackProcFun func,
			std::map<std::string, std::string> optionEx);

	private:
		bool check_opt(); 
		RetVal create_finder();
		RetVal select_key_frame();
		RetVal create_grouper();
		RetVal create_pairs();
		RetVal create_group_cut();
		RetVal create_solver();
		RetVal create_matgen();
		RetVal create_converage();
		RetVal encrypto();
		RetVal decrypto();
		void dump();
		void flush_final_type();

		// 辅助函数
		static bool option_ex_bool(const std::map<std::string, std::string>& map, const char* key);
		static bool check_cloud_size(const RangeImage* cloud);

	private:
		IFinder* m_finder = nullptr;
		IGrouper* m_grouper = nullptr;
		IRunningPairs* m_pairs = nullptr;
		IGroupCut* m_groupCut = nullptr;
		IMatSolver* m_solver = nullptr;
		IConverge* m_con = nullptr;
		IRegistration* m_gen = nullptr;
		RegProcessCallBack m_progress;
		std::vector<RigidMatrix> m_deltaRts;
		std::vector<RigidMatrix>* m_pInputDeltaRts = nullptr;

		const std::vector<const RangeImage*>* m_data = nullptr;
		// 精简版不支持标志点
		RegGroupOpt			m_groupOpt;
		RegGraphCut			m_graphCutOpt;
		RegIterationOpt		m_iterOpt;
		RegSearchOpt		m_searchOpt;
		RegMultiRegionOpt	m_multiRegionOpt;
		RegAdvancedOpt		m_regAdvancedOpt;
		RegistrationObject* m_top = nullptr;
		bool m_useInitPos = false;
		Registration::Buffer* m_pBuffer = nullptr;
		bool m_fastMode = false;
		int m_finalType = 0;
		int m_maxFrameInGroupOpt = -1;

		std::vector<RigidMatrix> m_RT0;
		std::vector<VectorRef<RefPtsData>> m_refs;
		std::vector<RefPtsData> m_refNA;
		std::vector<CameraInParam> m_cams;

		bool m_bTesting = false;
		bool m_needEncryp = false;

		bool m_dumpOnce = true;
		int m_inGroupRegNum = 5;
		//buffer
		std::vector<std::vector<Eigen::Vector3d>> refPointsNoIDNull;
		std::vector<VectorRef<RefPtsData>> refWithIdNull;
		std::vector<bool> validFlag;
		std::shared_ptr<void> m_restoreRt;
		std::map<std::string, std::string> m_optionEx;
		std::vector<int> m_keyFrames;
	};

#endif //ALGORITHM_REGISTRATION_PIPELINE_IMP_RANGEIMAGE_ONLY_H

