#ifndef ALGORITHM_IGROUPING_H
#define ALGORITHM_IGROUPING_H

#include <Eigen/Core>
#include <set>

class IFinder;

// 分组功能接口定义,warning: 禁止在update_groups之外的任何位置改变分组
class IGrouper
{
public:
	virtual ~IGrouper(){}
	
	// 所有组的组中心，考虑DeltaRT
	virtual const std::vector<Eigen::Vector3d>& centers() = 0;

	/**	@brief			更新组中心
	 *	@param[in]		finder				IFinder，用来计算中心点
	 *	@note			建议在更新finder中心和更新分组后调用
	 *	@return			int					非0表示失败
	 */
	virtual int update_center(IFinder* finder) = 0;

	// 获取分组信息，第一个为组号，每一组由至少一个帧组成
	virtual const std::vector<std::vector<int>>& group_info() = 0;

	/**	@brief			检查连通性，返回连通区域regions。如果多通，返回值由具体实现定义。
	*	@param[in]		connections			帧之间的链接标志，true表示有
	*	@param[out]		regions				区域[每一个区域由至少一个组 组成]。每一个区域已排序，并按区域大小排序。第一个id时区域id，第二个是组id而不是帧id
	*	@note			这个接口调用后不能立即更新内部分组信息，要延后到 update_groups 时更新。
	*	@return			bool				接受则返回true，不接受则返回false。不接受时将结束拼接。
	*/
	virtual bool check_connections(const std::vector<std::vector<bool>>& connections, std::vector<std::vector<int>>& regions) = 0;

	/**	@brief			更新分组，这之后group_info、deleted_frames、centers 均可能发生变化，需要重新获取
	*	@param[out]		regions				区域[每一个区域由至少一个组 组成]。每一个区域已排序，并按区域大小排序。第一个id时区域id，第二个是组id而不是帧id
	*	@return			bool				操作结果，false则结束拼接
	*/
	virtual bool update_groups(const std::vector<std::vector<int>>& regions) = 0;

	// 被删掉的帧，拼接完后再调用。如果超过阈值，会在check_connections时体现
	virtual std::set<int> deleted_frames() = 0;
};

#endif 
