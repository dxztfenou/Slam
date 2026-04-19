#ifndef REGCONTINUOUSWITHKEYFRAME_H
#define REGCONTINUOUSWITHKEYFRAME_H

#include "ContinousSelectKeyFrame.h"
#include <Traits.h>
#include <RigidMatrix.h>
#include <memory>
#include "ContinuousRegistration.h"
#include <thread>
#include <mutex>
#include <atomic>
#include "ContinuousRegistrationDump.h"
#include "../../Abstraction/Finders/FinderForRangeImage.h"
#include "ParallelContainer.h"
#include "CommonStructure.h"
#include "../../Abstraction/Registrations/ElementBasedRegistration.h"

	class RegContinousWithKeyframeWorker;
	
	// 带关键帧增量拼接实现
	class RegContinousWithKeyFrame : public ContinuousRegistration
	{
	public:
		RegContinousWithKeyFrame() = delete;
        // 禁止拷贝和移动
		RegContinousWithKeyFrame(const RegContinousWithKeyFrame&) = delete;
		RegContinousWithKeyFrame& operator=(const RegContinousWithKeyFrame&) = delete;
		RegContinousWithKeyFrame(RegContinousWithKeyFrame&&) = delete;
		RegContinousWithKeyFrame& operator=(RegContinousWithKeyFrame&&) = delete;

		RegContinousWithKeyFrame(CallBackEx callBack, Option opt);
		RegContinousWithKeyFrame(CallBackEx callBack, Option opt, const std::vector<const RangeImage*>& fixFrames);
		~RegContinousWithKeyFrame();
		/*------------------ implement of ContinuousRegistration ---------------------*/
		virtual FastRegObject create_fast_reg_object(int idx0);

		virtual RetVal init_frames(
			const std::vector<const RangeImage*>& datas,
			const std::vector<int>& correspondingIds,
			CallBackEx initCB);

		virtual RetVal add_frame(
			const RangeImage* data,
			int correspondingId);

		virtual RetVal add_frames(
			const std::vector<const RangeImage*>& datas,
			const std::vector<int>& correspondingId);

		virtual RetVal update_frame(
			int frameId,
			const RangeImage* data);

		virtual bool need_update();

		virtual void done_update(const std::vector<RigidMatrix>& rts, const std::vector<bool>& isDel);

		virtual bool is_alive();
		virtual void stop();
		void pause_worker();
		void resume_worker();
		virtual std::vector<int> key_frames();
		virtual bool get_interal_frames(
			std::vector<RangeImage*>& images,
			std::vector<FrameInfo_t>& imageInfo);
		/*------------------ end implement of ContinuousRegistration ---------------------*/

		/** @brief		供后台线程设置是否需要更新
		 *	@param[in]	update		
	  	 */
		void set_update(bool update) override;

	private:
		//同步锁
		void lock();
		void unlock();
		//检查数据
		bool check_data(const RangeImage*);

	protected:
		CallBackEx m_callBack;						//< 回掉函数
		ParallelContainer<RegContinuousS::DataCap> m_parallelAccess;	//< 传递数据到另一个线程的通道
		int m_idx = 0;								//< 当前帧id
		RegContinousWithKeyframeWorker* m_pWorker = nullptr;	//< 工作线程对象
		bool m_alive = true;									//< 是否正常工作
		std::vector<std::shared_ptr<RangeImage>> imgs;			//< 保存拷贝的数据
		std::vector<int> correspondings;						//< 每一帧对应的帧id
		std::mutex mtx;											//< 锁
		bool m_useLock = false;									//< 是否开启线程安全（对外API）
		RegContinousDump* m_dump = nullptr;						//< 调试dump
		std::mutex update_mtx;									//< 控制m_needUpdate的锁
		bool m_needUpdate = false;								//< 是否需要更新
	};

	// 实际工作线程对象
	class  RegContinousWithKeyframeWorker
	{
	public:
		RegContinousWithKeyframeWorker(const RegContinousWithKeyframeWorker&) = delete;
		RegContinousWithKeyframeWorker& operator=(const RegContinousWithKeyframeWorker&) = delete;
		RegContinousWithKeyframeWorker(RegContinousWithKeyframeWorker&&) = delete;
		RegContinousWithKeyframeWorker& operator=(RegContinousWithKeyframeWorker&&) = delete;
	public:
		class CorrPointCallBack : public ElementBasedRegistration::ICorrPointCallBack
		{
		public:
			struct cap
			{
				int id = 0;
				double maxV = 0;
				int maxNum = 0;
				int minNum = 0;
				int fineNum = 0;
				int totalNum = 0;
				double avg = 0;
				bool operator<(const cap& other) const;
			};
			struct buffer
			{
				cap best;
				cap worst;
				cap last;
				int sId = 0;
				int dId = 0;
				bool lastValid = false;
				bool visited = false;
				bool need_continue(double dis);
			};
			virtual ~CorrPointCallBack(){}
			virtual void deal_with_corr_point(
				int sId,
				int dId,
				int bufferId,
				int iterTime,
				const AlignedVecForAvx<Eigen::Vector4d>& sp,
				const AlignedVecForAvx<Eigen::Vector4d>& dp,
				const AlignedVecForAvx<Eigen::Vector4d>& dn);
			virtual void set_buffer_size(int size, bool reset);
			virtual void start_next();
			void set_dis_thre(double dis){ disThre = dis; }
			std::vector<buffer> buf;
			double disThre = 0.3;
		};
		class FastRegObject : public ContinuousRegistration::IFastReg
		{
		public:
			RetVal fast_reg(
				const std::vector<const RangeImage*>& datas,
				std::vector<RigidMatrix>& deltaRTs,
				const std::vector<RigidMatrix>& lastDeltaRts,
				const std::vector<int>& correspondingId,
				bool parallel) override;
			int frame_size() override;

			FinderForRangeImage::ImageExtraInfo ext;
			std::vector<std::shared_ptr<RangeImage>> rawImgs;
			std::vector<int> corrs;
			std::vector<bool> _isDel;
			std::vector<RigidMatrix> _lastRt;
			std::vector<RegContinuousS::KeyFrameFlag> _keyFrame;
			const FinderForRangeImage::ImageExtraInfo* _fixEx;
			const std::vector<const RangeImage*>* _fixFrames;
		};

		/**
		 *	@param[in]		pParallelAccess		前台传递给当前线程的数据通道
		 *	@param[in]		callBack			callBack
		 *	@param[in]		opt					算法参数集合
		 *	@param[in]		dumpPointer			dump对象
		 *	@param[in]		setUpdate			是否更新回掉
		 *	@note			call in client
		 */
		RegContinousWithKeyframeWorker(ParallelContainer<RegContinuousS::DataCap>* pParallelAccess,
			ContinuousRegistration::CallBackEx callBack
			, ContinuousRegistration::Option opt, 
			RegContinousDump* dumpPointer, 
			std::function<void(bool)> setUpdate,
			const std::vector<const RangeImage*>* fixFrames);
		/**	@brief			析构
		*/
		~RegContinousWithKeyframeWorker();
		void stop();
		// Force trigger
		void force_run();
		// 暂停/恢复后台配准，阻断 force_run 反馈环路
		void set_pause(bool pause);

		std::vector<int> key_frames();

		bool get_interal_frames(
			std::vector<RangeImage*>& images,
			std::vector<ContinuousRegistration::FrameInfo_t>& imageInfo);

		ContinuousRegistration::FastRegObject create_fast_reg_object(std::vector<std::shared_ptr<RangeImage>> imgs,
			std::vector<int> corrs);

		RetVal init_frames(
			std::vector<const RegContinuousS::DataCap*> frames,
			ContinuousRegistration::CallBackInfo& infos
			);

		static RetVal fast_reg_imp(
			const std::vector<const RangeImage*>& datas,
			FinderForRangeImage::ImageExtraInfo& extra,
			std::vector<RigidMatrix>& deltaRTs,
			const std::vector<int>& correspondingId,
			std::vector<RegContinuousS::KeyFrameFlag> keyFrameFlag,
			int simpleRate,
			bool isIntraoral,
			std::vector<RigidMatrix> rts,
			std::vector<RigidMatrix> last,
			std::vector<bool> del,
			std::vector<bool>& outDel,
			bool fine,
			bool parallel,
			const std::vector<const RangeImage*>& m_fixFrames,
			const FinderForRangeImage::ImageExtraInfo& m_fixFramesEx);
		// 前台完成更新后调用该API
		virtual void done_update(const std::vector<RigidMatrix>& rts, const std::vector<bool>& isDel);

	protected:
		// server side
		void deal_next();


		// 拉去数据
		bool pull_data(const std::vector<RegContinuousS::KeyFrameFlag>& keyFrameFlag);
		// 选关键帧
		void select_key_frame(const std::vector<RigidMatrix>& rts, int& addedNum, std::vector<RegContinuousS::KeyFrameFlag>& keyFrameFlag, std::vector<bool>& del);
		// 计算初始rt
		static void solve_init_mat(int cur,
			int corresPond,
			int corresPond2,
			IFinder* finder,
			std::vector<RigidMatrix>& candicate,
			bool isIntraoral);

	public:
		// 全局拼接
		static void registration(std::vector<RigidMatrix>& rts,
			const std::vector<RigidMatrix>& rtsBackups, 
			std::vector<bool>& isDel, 
			const std::vector<RegContinuousS::DataCap>& m_buf,
			FinderForRangeImage::ImageExtraInfo& extraInfo, 
			double m_adjDis,
			unsigned char& needUpdate,
			std::vector<RegContinuousS::KeyFrameFlag> m_keyFrameFlag,
			CorrPointCallBack*, 
			bool isIntraoral,
			double updateDisThre,
			const std::vector<const RangeImage*>& m_fixFrames,
			FinderForRangeImage::ImageExtraInfo& m_fixFramesEx,
			bool reduceShift,
			bool useGInfo,
			const GroupingOption& groupingOpt,
			std::vector<std::vector<int>>& ginfos,
			const std::vector<int>& lastRepresentatives,
			int lastOptimizedMaxFrame,
			std::vector<int>& outRepresentatives);
		// 快速拼接
		static void fast_aligin(
			const std::vector<RegContinuousS::DataCap2>& data,
			std::vector<RigidMatrix>& rts,
			const std::vector<RigidMatrix>& lastRt,
			std::vector<bool>& isDel,
			const FinderForRangeImage::ImageExtraInfo& extraInfo,
			const std::vector<RegContinuousS::KeyFrameFlag> m_keyFrameFlag,
			bool isIntraoral,
			bool parallel,
			const std::vector<const RangeImage*>& m_fixFrames,
			const FinderForRangeImage::ImageExtraInfo& m_fixFramesEx,
			bool timeLog = false);
		// 快速拼接，质量较差，速度快
		static void fast_aligin_f(const std::vector<RegContinuousS::DataCap2>& data,
			std::vector<RigidMatrix>& rts,
			const std::vector<RigidMatrix>& rtsBackups
			, std::vector<bool>& isDel,
			FinderForRangeImage::ImageExtraInfo* extraInfo,
			bool isIntraoral);

	private:
		//server
		static void func(RegContinousWithKeyframeWorker* worker);

	private:
		//option
		std::vector<const RangeImage*> m_fixFrames;
		FinderForRangeImage::ImageExtraInfo m_fixFramesEx;
		ContinuousRegistration::Option m_opt;	//< 参数
		RegContinousDump* dumpPointer;			//< for dump
		double m_adjDis;						//< 分组间距阈值
		//thread
		std::thread* m_thread = nullptr;		//< std线程
		// server side pop
		ParallelContainer<RegContinuousS::DataCap>* m_pParallelAccess = nullptr;	//< 获取数据
		// server side
		std::vector<RegContinuousS::DataCap> m_buf;		//< 所有帧数据
		FinderForRangeImage::ImageExtraInfo m_extInfo;	//< 帧的一些统计数据
		ContinuousRegistration::CallBackEx m_callBack;	//< 回掉
		std::vector<char> m_frameFlag;					//< flag，未使用
		RegContinuousS::UpdateCheck m_checker;			//< 定位误差
		RegContinuousS::UpdateConsole m_upConsole;		//< 提示更新逻辑控制
		ContinousSelectKeyframe m_selector;				//< 选关键帧
		int m_lastSelectorSize = 0;						//< 上次调用选关键帧时的帧数量
		//both side
		bool m_bInCallBack = false;
		std::mutex m_requestMutex;						//< only for m_requestStop
		bool m_requestStop = false;						//< 要求停止
		bool m_requestPause = false;					//< 暂停时跳过配准，阻断 force_run 反馈环路
		std::vector<RigidMatrix> m_lastRT;				//< 上一次done update的rt
		bool m_lastChanged = false;
		std::vector<RigidMatrix> m_deltaRTs;			//< 当前rt
		std::vector<std::vector<int>> m_ginfo, m_test;
		// 上一轮优化的代表帧 ID 列表（全局帧 ID），用于增量优化
		std::vector<int> m_lastRepresentatives;
		// 上一轮优化所覆盖的最大帧 ID，小于此值的非代表帧不参与后续优化
		int m_lastOptimizedMaxFrame = -1;
		std::vector<bool> m_isDel;						//< 删帧信息
		std::vector<RegContinuousS::KeyFrameFlag> m_keyFrameFlag;	//< 当前关键帧相关信息
		std::mutex m_deltaRTsMtx;						//< 同步锁

		std::function<void(bool)> setUpdate;			//< 设置更新回掉
		CorrPointCallBack m_corrPointCallBack;			//< 处理点对得到统计信息的对象

		std::mutex m_initMtx;
		std::mutex m_extInfoMtx;
		std::atomic<bool> m_forceRun{ false };

		ContinuousRegistration::CallBackInfo m_cbCahe;
	};


#endif // REGCONTINUOUSWITHKEYFRAME_H

