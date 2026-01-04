// *********************************************************************************
// * \brief 组织与重建、全局优化相关的以及组织业务端（UI）需要的数据
// *********************************************************************************/

#ifndef FUSIONTRACKWORKER_H
#define FUSIONTRACKWORKER_H

#include <mutex>

namespace Algorithm
{
	/** \brief 扫描过程中fusion线程
	*/
	class FusionTrackWorker
	{
	public:
		FusionTrackWorker(void* parentPtr);
		~FusionTrackWorker();

		bool fusion_operator();

		bool is_algorithim_initialized();

		bool release();

		bool is_pause_fusion() { return _isPaused; }

		void start_fusion() { 
			set_fusionAlgo_pause(false);
			_isPaused = false; 
		}

		void pause_fusion();

		void end_fusion(bool isWait);

		void add_frame_after_fusion(AdSlam::ptrScanData buildFusionData, bool isSucccess);

		//bool get_scan_cloud(Cloud& scanCloud);
		//从场中获得网格，显示
		//bool get_scan_mesh(scanMesh, std::vector<float>& pointsWeight, bool isDelIsland);
		
		//设置将增量网格信息清理后从无开始
		void enable_reSynchDeltaInfo();

		//重新初始化场，不支持扫描状态下清场
		bool reset_ReFusion();

		void set_whether_delete_island(bool isDelIsland);

		void success_fusion_callBack(AdSlam::ptrScanData buildFusionData);

		void fail_fusion_callBack(AdSlam::ptrScanData buildFusionData);

		//bool check_lockArea_exist();

	private:
		//初始化扫描状态
		void initialize();
		//检查并行拼接算法是否为暂停状态
		bool check_fusionAlgo_Pause();
		//设置拼接算法暂停或开始
		bool set_fusionAlgo_pause(bool isPause);
		//squeeze = “压缩重建”全场网格并重新编号，做完后增量信息全废，必须立 flag 告诉算法：下次把整份网格当新增发出去。
		//从融合场中获得网格，网格没有Squeeze
		//bool get_scan_mesh_from_field(scanMesh, std::vector<float>& pointsWeight, bool isDelIsland);
	private:
		bool _isIni;

		FusionAlgoManagerTeeth* _parentPtr;  //一个管理算法的指针，数据，句柄等都在里面找


		//fusion 成功的数目
		int _fusionSuccessNum;
		//fusion 失败的数目
		int _fusionFailedNum;
		//addFrame 成功的数目
		int _addFrameNum;
		
		//squeeze = “压缩重建”全场网格并重新编号，做完后增量信息全废，必须立 flag 告诉算法：下次把整份网格当新增发出去。
		//增量网格是否重新开始的标志位。squeeze后该标志位必须置为true，因为squeeze后网格的与场里的网格不一致了
		bool _bReSynchDeltaInfo;

		//struct AdSlam::FusionDeltaMeshInfo _fusionDeltaMeshInfo;   //需要定义一下，增量网格信息，暂时注释

		//控制是否在抽网格时删孤岛
		bool _isDelIsland;

		//fusion 线程要停止的标志位
		bool _toStop;
		//fusion 线程是否停止的标志位
		bool _isStopped;
		//fusion 线程是否暂停的标志位
		bool _isPaused;
		//是否有锁定区域
		bool _isExistLock;

		//标记扫描是否稳定，可以开始正式扫描
		bool _scanStable;

		//标记融合的下一帧是否参与融合
		bool _nextIsNeed;

		//标记上一帧是否为特征拼接成功
		bool _isLastFrameFeatureAlignSuccess;

		////locker for the process to get mesh from the field
		std::mutex _mtxFusion;

		//<连续拼接失败的次数
		int _countConsecutiveTrackFail;
	};

	//fusion结束后数据，添加到优化池中
	class AddFrameWorker
	{
	public:
		AddFrameWorker(void* parentPrt);
		~AddFrameWorker();

		void addFrame_operator();

		//设置AddFrameWorker 线程是否停止
		void set_stop(bool toStop);
		//接收当前帧fusion 是否成功的标志位
		void set_successFlag(bool flag) { _isSuccess = flag; }
		//判断上一帧是否Add完成
		bool is_lastFrame_AddOk() { return _isLastAddOK; }
		//启动下一次AddFrame
		void addNextFrame(AdSlam::ptrScanData buildFusionData);
		//针对map当前帧失败，为了不导致卡住，强制修改这一帧标志位
		void set_lastframe_AddOK() { _isLastAddOK = true; }
	private:
		FusionAlgoManagerTeeth* _parentPtr;  //一个管理算法的指针，数据，句柄等都在里面找

		AdSlam::SlamBuffer<AdSlam::ScanData> *_buildFusionForAddFrameBuffer;

		bool _toStop;
		bool _isStoped;
		bool _isSuccess;
		bool _isLastAddOK; //标记上一帧Add是否完成
	};
}//Algorithm
#endif // ! FUSIONTRACKWORKER_H
