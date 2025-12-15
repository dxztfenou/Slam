#ifndef ALGORITHM_IREGCONVERGE_H
#define ALGORITHM_IREGCONVERGE_H


	// 收敛条件接口定义
	class IConverge
	{
	public:
		virtual ~IConverge(){}
		/**	@brief			
		 *	@param[in]		err					误差
		 *	@return			bool				是否收敛
		 *	@note			禁止重复调用，每次迭代的误差只能传入一次
		 */
		virtual bool is_converge(double err) = 0;

		/**	@brief
		*	@return			bool				是否已接近收敛。用于进度条控制
		*/
		virtual bool nearly_converge() = 0;

		/**	@brief			重置
		 *	@return			void
		 */
		virtual void reset() = 0;

		/**	@brief			总循环次数
		*	@return			int
		*/
		virtual int loop_times() = 0;
	};


#endif 
