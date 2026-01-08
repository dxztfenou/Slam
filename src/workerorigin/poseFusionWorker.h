// *********************************************************************************
// * \brief 该文件组织口扫trackandfusion结束后配准，洗单帧以及后台场融合优化等
// *********************************************************************************/

#ifndef POSEFUSIONWORKER_H
#define POSEFUSIONWORKER_H

#include <boost/interprocess/sync/interprocess_semaphore.hpp>
#include "realTimeRegistWorker.h"
#include <mutex>

namespace Algorithm
{

	/** \brief 注册单片，洗单片以及后台场融合工作类
	*/
	class PoseFusionWorker
	{
	public:
		PoseFusionWorker(void* parentPrt);
		~PoseFusionWorker();

		//是否开启后场融合
		void enable_back_field_fusion(bool enable = true);
		//根据groupID从内存映射中获得单帧数据
		bool load_frames_From_Group(AdSlam::LoadDataTeeth* pLoadData);
		//清除里面数据，并（如果需要）重新创建边扫边优化对像;
		void reset();
		//清除缓存数据及释放边扫边优化对像；
		void clear();
		void add_frame_to_group(AdSlam::ptrScanData buildFusionData, bool isFusionSuccess);
		//暂停或（未先暂停，直接停止时）调用该接口，如果在暂停或停止的时候需要交换场，需要调用这个接口， 内部会自动m_bEnableSwitch=false
		bool switch_scan_fields_ifNeeded();
		//新拼接在fusion的run中进行前后场切换
		bool switch_fields();
		//停止扫描时对pointImage进行洗单片
		bool refine_frame_data();
		//检查是否需要进行前后场切换
		bool check_need_switch() { return _needSwitch; }
		//后场融合
		bool fusion_scan_backField_waitSwitch();
		//获取实时优化的delta rt
		const std::vector<RigidMatrix>& get_deltaRts_of_regist();
	private:
		//前台场完成fusion后，当前帧会被加入到buffer中，然后后续可以一直从buffer中获取
		void add_frame_to_buffer(AdSlam::ptrScanData buildFusionData, bool isFusionSuccess);
		//获得帧数据，加入到算法数据和优化池中
		int add_frames_from_buffer();
		//快速配准 清洗单帧,如果传进来的deleteFrameNum>=0，则会根据实际FastReg片数修改deleteFrameNum并返回
		void fastReg_and_deleteNoise(int &deleteFrameNum, int parallelNum);
		//洗单帧，删除杂数据
		bool delete_frame_noisy_points(int updataFrameNum, int parallelNum);
		//前后场切换,并将_needSwith = false
		bool switch_scan_back_field(int newFrameNum);

		//根据融合场洗单片,rtSet乘以oriDataSet的toGlobal为调整后的转全局坐标系的rt
		bool delete_frames_parallel(std::vector<Pointimage*>&oriDataSet, const std::vector<RigidMatrix>&deltaRts,
			int parallelNum = -1, const float disToIso = 0.15);

		//从resource中得到数据，用于后场融合
		void get_frame_and_rt(int framesNum, std::vector<Pointimage*>& rangeImages, std::vector<RigidMatrix>& deltaRts);

		//获取在buffer中的单帧数
		int get_frame_number_in_buffer();

	private:
		FusionAlgoManagerTeeth* _parentPtr;   //@@@@@@@@@@@@@@@FusionAlgoManagerTeeth这个类型需要定义一下，是scanslam里算法管理指针的继承

		unsigned int _groupId;

		RealtimeRegistWork* _pRealReg;
		//用于存储fusion后的数据容器
		std::vector<AdSlam::AddFrameData> _newAddFrameBuffer;
		std::mutex _mtxForFrameBuffer;//locker for _newAddFrameBuffer

		std::mutex _mtxForUpdata;//  增量网格的读写锁

		volatile bool _enableBackFieldFusion;
		volatile bool _needSwitch;
		boost::interprocess::interprocess_semaphore _switchSemaphore;  //完成switch切换的信号，跨进程通讯
		std::mutex _mtxForGetMesh;//暂停时，如果需要switch需要等待获取完网格
	};
}//Algorithm

#endif // !POSEFUSIONWORKER_H
