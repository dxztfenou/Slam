#ifndef ALGORITHM_IRUNNINTPAIRS_H
#define ALGORITHM_IRUNNINTPAIRS_H

#include "IFinder.h"

	class IGrouper;

	// 根据具体的场景，并不是所有的帧之间都需要求对应点。这个头文件定义了需要运行的对应点
	class IRunningPairs
	{
	public:
		struct PairInfo {
			int site1 = -1;			//< 帧1
			int site2 = -1;			//< 帧2
			int diagGroup1 = -1;		//< 诊断: site1 所属组
			int diagGroup2 = -1;		//< 诊断: site2 所属组
			int diagRankInGroupPair = -1;	//< 诊断: group-pair 内的选择顺序
			int diagSelectedInGroupPair = 0;	//< 诊断: 当前 group-pair 共选出多少 pair
			double diagDistance = 0.0;	//< 诊断: 构造 pair 时的 center distance
			CorrPointType types[3];	//< 为防止出现大量内存碎片，默认有3个type(目前也没有超过3个的场景)
			std::vector<CorrPointType> typesEx;	//< type超过默认值时，存放在这里
			unsigned char sz = 0;

			const CorrPointType& get_type(int id) const
			{
				if (id < 3) return types[id];
				return typesEx[id - 3];
			}
			void add_type(const CorrPointType& t)
			{
				if (sz < 3) types[sz] = t;
				else typesEx.push_back(t);
				++sz;
			}
			void clear()
			{
				site1 = -1;
				site2 = -1;
				diagGroup1 = -1;
				diagGroup2 = -1;
				diagRankInGroupPair = -1;
				diagSelectedInGroupPair = 0;
				diagDistance = 0.0;
				sz = 0;
				typesEx.clear();
			}
		};
		virtual ~IRunningPairs() {}

		// get
		virtual bool has_next() = 0;
		/**	@brief			访问num个点对
		 *	@param[out]		ppInfo				起始位置
		 *	@param[in]		num					访问的数量，-1时表示剩余全部
		 *	@return			int					ppInfo对应的实际点对数量，不小于0。如果比num参数小，则没有更多点对了
		 */
		virtual int next_buf(IRunningPairs::PairInfo** ppInfo, int num) = 0;
		/**	@brief			总点对数量
		*	@return			int					>= 0
		*/
		virtual int pairs_size() = 0;

		/**	@brief			重置计数
		*	@return			bool
		*/
		virtual bool reset() = 0;

		/**	@brief			更新点对。建议在更新IFinder和IGrouper以后
		 *  @note			注意:每次更新时，应该认为分组信息与上次的不同了
		 *	@return			bool
		 */
		virtual bool update(IFinder* finder, IGrouper* grouper) = 0;
	};

#endif //SN3D_ALGORITHM_SN3D_IRUNNINTPAIRS_H
