#ifndef ALGORITHM_IGROUPCUT_H
#define ALGORITHM_IGROUPCUT_H

	class IGrouper;
	class IRunningPairs;

	class IGroupCut
	{
	public:
		virtual ~IGroupCut(){}

		/**	@brief			访问num个点对
		 *	@param[in]		groupId1			组号
		 *	@param[in]		groupId2			组号
		 *  @note			将两个参数对调必须返回一样的结果。两个参数相等时建议返回true
		 *	@return			bool				true时表示两帧之间的联系被剪掉了
		 */
		virtual bool is_cutted(int groupId1, int groupId2) = 0;

		/**	@brief			更新
		 *  @note			当分组发生变化后(IGrouper::update_groups或者IGrouper构造后)调用
		 *	@note			依赖pairs来判断相交
		 *	@return			bool
		 */
		virtual bool update(IGrouper* grouper, IRunningPairs* pairs) = 0;
	};

#endif 
