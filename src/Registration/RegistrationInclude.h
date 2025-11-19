/*************************************************
* \brief 该文件定义该工程的所有算法接口（精简版 - 仅保留 ContinuousRegistration）
* \note 本版本仅保留 ContinuousRegistration 相关接口，删除所有激光扫描、大规模拼接等冗余接口
**************************************************/

#ifndef ALGORITHM_REGISTRATION_REGISTRATION_INCLUDE_H
#define ALGORITHM_REGISTRATION_REGISTRATION_INCLUDE_H

#include "./common/baseType/RangeImage.h"
#include "./CommonFuncTraits.h"
#include "RegistrationDefines.h"
#include <memory>
#include <vector>
#include <functional>

namespace Algorithm
{
	/** 设置拼接接口使用的核心数
	 *	@param[in]	num				核心数，>0表示指定核心数，=0表示使用所有核心，<0表示让API自己选择（现在是默认最大核心数-2）
	 *	@note		这是全局开关，影响一些拼接接口（但不是全部，一些以前的代码默认使用了全部cpu）。
	 */
	void set_parallel_core_num_for_registration(int num);

	/** @brief		后台持续优化
	 *  @warning	如果启用了数据加解密，传入的数据必须是已解密的
	 *	@warning	如果数据传入有误，内部将会停止功能
	 *	@warning	目前所有API都不是线程安全的，如有需要后续修改
	 *	@warning	这个API目前仅适用于齿科场景，其他场景有需要再暴露参数
	 *	@note		内部id由调用add_frame、add_frames时决定，并始终不变。即使某个id帧被删除了，这个id也预留着
	 *	@note		所有RangeImage的点云不可为空，必须携带法向
	 */
	class ContinuousRegistration
	{
	public:
		struct Option
		{
			double combineDistance = 0.02;	//< 分组间距，建议使用默认值。待实际测试后修改默认值
			bool threadSafe = false;		//< 是否提供多线程访问保护。true会影响性能
			int simpleRate = 4;				//< 简化比例
			double updateDis = 0.3;			//< 定位误差提示更新阈值，改参数越小，越容易提示更新。注意：这个参数的设置比较难，请在默认值附近测试，不宜过大和过小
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
			// 所有const RangeImage*必须非空，且必须有点云数据，否则实例中断工作，is_alive返回false。数据必须有法向。CallBack的第二个参数始终为全部true(不删除任何帧)
			//DefaultDentalVersion = 0,	// 很久没更新了，提示更新存在问题，暂时不能使用
			// const RangeImage*均可为空，但是不建议add_frame(s)时为空。update时为空代表删除。数据必须有法向。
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
		 *	@brief	回掉函数，表示这些帧已在后台拼接好。收到通知时请调用fast_reg拼接那些没有拼接的帧
		 *	@note	第一个std::vector<bool>表示是否被删除
		 *	@note	第二个std::vector<bool>表示拼接去冗余结果，true表示不可删除，false表示可删除
		 *	@note	如果返回的RT大小小于数据量(接收到的)，则表示后台未完成
		 */
		typedef std::function<void(std::vector<RigidMatrix>, std::vector<bool>, std::vector<bool>)> CallBack;
		
		//参考CallBackInfo的定义。注意，infos这个数据的权限，只在回调期间有效。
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
				const std::vector<const RangeImage*>& datas,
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
			const std::vector<const RangeImage*>& datas,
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
			const RangeImage* data,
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
			const std::vector<const RangeImage*>& datas,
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
			const RangeImage* data) = 0;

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

		//创建实例
		//*@thread		无线程安全
		// static Instance create(CallBackEx callBack, Version_e version, Option opt);

		// /** @brief		创建实例
		 // *  @param[in]	callBack		回调通知函数
		 // *  @param[in]	version			固定输入KeyframeDentalVersion
		 // *  @param[in]	opt				参数
		 // *  @param[in]	fixFrames		已经扫描出来的固定帧
		 // *  @thread		无线程安全
		 // *	@ret		Instance		返回扫描实例
		 // *	@note		fixFrames中的帧不会占用id，后续Instance。成员函数还是从0开始
		 // */
		// static Instance create(CallBackEx callBack, Version_e version, Option opt, const std::vector<const RangeImage*>& fixFrames);
		
				/** @brief		创建测试实现实例（原封不动返回帧，所有位姿调整皆为单位变换）
		 *  @param[in]	callBack		回调通知函数（简化版）
		 *  @param[in]	version			版本号（保持与正式接口一致）
		 *  @param[in]	opt				参数选项
		 *  @thread		无线程安全
		 *	@ret		Instance		返回测试实例
		 *	@note		用于测试整个slam流程，所有位姿变换均为单位矩阵
		 */
		static Instance create_test(CallBack callBack, Version_e version, Option opt)
		{
			return create_test(_cb_trans(callBack), version, opt);
		}
		static Instance create_test(CallBackEx callBack, Version_e version, Option opt);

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
}//namespace

#endif //ALGORITHM_REGISTRATION_REGISTRATION_INCLUDE_H

