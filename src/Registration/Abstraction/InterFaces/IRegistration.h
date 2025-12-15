#ifndef ALGORITHM_IMATGENERATION_H
#define ALGORITHM_IMATGENERATION_H

#include <baseType/RigidMatrix.h>
#include <string>

	class IMatSolver;
	class RegProcessCallBack;

	/**	@brief			对找对应点->更新RT的过程进行了抽象，每次set_data重置缓存，之后可重复调用其他接口
	*/
	class IRegistration
	{
	public:
		virtual ~IRegistration(){}

		/**	@brief			找点->计算矩阵和误差->建立稀疏矩阵->求解
		*	@param[out]		err					上一次位置的误差
		*	@param[in]		solver				求解器，0表示默认
		*	@param[out]		regions				本次的区域信息，见IGrouper
		*	@tip			1.出于性能考虑，err是用上一次迭代的RTs计算的，请知悉。
							2.RTs对应的是site的数量。并且，RTs的初始值认为是有效的，这与其他的API有所不同
		*	@warning		如果设置了RegProcessCallBack，这个API可能会RetVal异常，此时应终止拼接
		*	@return			int					非0表示失败
		*/
		virtual int solve_once(double& err, IMatSolver* solver, std::vector<std::vector<int>>& regions) = 0;

		/**	@brief			找点->计算误差。在需要计算最后一次误差时调用，可计算最终误差，但是可能会很耗时。(非最后一次请调用solve_once)
		*	@param[out]		err					误差
		*	@tip			1.出于性能考虑，不建议调用该接口，除非具体实现有优化。
		*	@warning		如果设置了RegProcessCallBack，这个API可能会RetVal异常，此时应终止拼接
		*	@return			int					非0表示失败
		*/
		virtual int calculate_error(double& err) = 0;

		/**	@brief			设置进度回掉
		 *	@param[in]		pCallBack			回掉对象。注意：calculate_error、solve_once均会回掉0.0到1.0区间的进度
		 *	@return			int					非0表示失败
		 */
		virtual int set_process_callback(RegProcessCallBack* pCallBack) = 0;
		
		/**	@brief			输出点云，仅在调试时用
		 */
		virtual void dump_cloud() = 0;

		virtual std::string reg_type_name() { return ""; }
	};


#endif 
