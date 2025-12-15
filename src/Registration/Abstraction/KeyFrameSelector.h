#ifndef ALGORITHM_REGISTRATION_KEYFRAMESELECTOR_H
#define ALGORITHM_REGISTRATION_KEYFRAMESELECTOR_H

#include "RegistrationDefines.h"
#include <functional>
#include <baseType/RangeImage.h>

	/**	@brief		找关键帧
	*/
	class BitFlagVec;
	class KeyFrameSelector
	{
	public:
		struct ConnectionStatusData
		{
			int id;			//面id
			int outLast;	//最后一圈在最外部的点数量
			int outCur;		//在当前点集外部的点数量
			int total;		//面的点数量
			float value;	//评估值
		};

		typedef std::vector<int> SurfToPoint;
		struct Option
		{
			float percentage1 = 0.5f;
			float percentage2 = 0.5f;
			bool percentageCheck = false;
			float checkThre1 = 0.2f;
			float checkThre2 = 0.2f;
			bool fore3Points = false;
		};
		KeyFrameSelector();
		virtual ~KeyFrameSelector(){}

		void use_init_key_frame(bool v) { _useInitKey = v; }

		//设置参数
		inline void set_opt(Option opt){ this->opt = opt; }

		inline void set_prefer(const BitFlagVec* p) { pPreferFlag = p; }
		
		/**	@brief			寻找关键帧
		 *	@param[in]		surfs				输入面的标志点,key表示surfId，value表示对应的标志点
		 *	@param[out]		keyFrameIds			输出keyFrame下标
		 *	@param[in]		connectCheck		额外的链接确认
		 *	@note			surfId和pointId均需要大于等于0
		 *	@return			int
		 */
		virtual int find_key_frame(const std::map<int, const SurfToPoint*>& surfs, std::set<int>& keyFrameIds, std::function<bool(int, int)> connectCheck = [](int, int)->bool{return true; });
		virtual int find_key_frame(const std::map<int, VectorRef<int>>& surfs, std::set<int>& keyFrameIds, std::function<bool(int, int)> connectCheck = [](int, int)->bool {return true; });

		/**	@brief			映射非关键帧到关键帧
		*	@param[in]		keyFrames			关键帧id
		*	@param[in]		surfToPoint			帧对应的点集
		*	@param[out]		relation			输出
		*	@param[in]		minimumCorrPoint	最小对应点集
		*	@note			surfId和pointId均需要大于等于0
		*	@return			int
		*/
		virtual int map_normal_to_key_frame(const std::set<int>& keyFrames, const std::vector<SurfToPoint>& surfToPoint, std::vector<std::vector<int>>& mapInfo, int minimumCorrPoint = 0, std::function<bool(int, int)> connectCheck = [](int, int)->bool{return true; });

	protected:
		//下一次搜索的起点
		virtual int next_start_point();
		//搜索关键帧
		virtual int search_key_frame(const std::set<int>& old, std::set<int>& out, int startSurf);
		//重置缓存
		virtual void reset_flags();
		/// 添加一个关键帧
		virtual void add_surface(int surfId);
		/**	@brief		寻找下一个关键帧
		*	@param[in]	lastKeyFrames		上一轮搜索的关键帧集合
		*	@param[in]	surfFlagLast		flag,与surfFlag意义相同；为空时表示填充遗漏点(使用较宽的评估算法)
		*	@note		结果存在成员中
		*	@return		bool
		*/
		virtual bool find_next(const std::set<int>& lastKeyFrames, const std::vector<int>& surfFlagLast);
		/// 在关键帧中，是否有与surfId connect的帧
		virtual bool has_neighbor(int surfId);

	protected:
		Option opt;
		const BitFlagVec* pPreferFlag = nullptr;
		const std::map<int, std::vector<int>&>* pData;
		std::function<bool(int, int)> is_connect;
		std::map<int, std::vector<int>> _pointToSurf;

		std::vector<int> _surfFlagRaw;	//< 下标为帧id，值表示该帧的不在上一轮关键帧中的点集的数量
		std::vector<int> _surfFlag;		//< 下标为帧id，值表示该帧的不在当前所有关键帧中的点集的数量
		std::vector<int> _pointFlag;		//< 用来记录点被引用的次数
		std::vector<int> _keyFrames;		//< 关键帧集合
		std::set<int> _dirty;			//< 用来标志已经有部分点在当前点集的面列表
		bool _useInitKey = false;

	public:
		/**	@brief			分组
		 *	@param[in]		mapInfo				映射信息
		 *	@return			分组结果
		 */
		static std::vector<std::vector<int>> group(const std::vector<std::vector<int>>& mapInfo);
	};

	// 带初始关键帧关键帧选择
	class KeyFrameSelectorWithInitval : public KeyFrameSelector
	{
	public:

		/**	@brief			寻找关键帧
		*	@param[in]		surfs				输入面的标志点,key表示surfId，value表示对应的标志点
		*	@param[in/out]	keyFrameIds			输出keyFrame下标
		*	@param[in]		connectCheck		额外的链接确认
		*	@note			surfId和pointId均需要大于等于0
		*	@return			int
		*/
		int find_key_frame(const std::map<int, const SurfToPoint*>& surfs, 
			std::set<int>& keyFrameIds,
			std::function<bool(int, int)> connectCheck,
			std::function<bool(int, int)> isNearby);
		/**	@brief			映射非关键帧到关键帧
		*	@param[in]		keyFrames			关键帧id
		*	@param[in]		surfToPoint			帧对应的点集
		*	@param[out]		relation			输出
		*	@param[in]		minimumCorrPoint	最小对应点集
		*	@note			surfId和pointId均需要大于等于0
		*	@return			int
		*/
		int map_normal_to_key_frame(const std::set<int>& keyFrames, const std::map<int, const SurfToPoint*> &surfToPoint, std::map<int, std::vector<int>>& mapInfo, int minimumCorrPoint = 0, std::function<bool(int, int)> connectCheck = [](int, int)->bool{return true; });

	};


	class RangeImage;

#endif 
