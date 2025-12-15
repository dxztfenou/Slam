#ifndef ALGORITHM_DEFAULT_CONVERGE_H
#define ALGORITHM_DEFAULT_CONVERGE_H

#include "../InterFaces/IConverge.h"
#include "../RegistrationObject.h"


	class DefaultIConverge : public IConverge, public RegistrationObject
	{
	public:
		DefaultIConverge() = delete;
		DefaultIConverge(double convergence, int iterTime, RegistrationObject* parent);
		/**	@brief
		*	@param[in]		err					误差
		*	@return			bool				是否收敛
		*/
		bool is_converge(double err) override;

		bool nearly_converge() override;
		/**	@brief			重置
		*	@return			void
		*/
		void reset() override;

		int loop_times() override;

		/**	@brief			设置收敛值
		 *	@param[in]		convergence			收敛值
		 */
		void set_condition(double convergence){ m_convergence = convergence; }

		/**	@brief			设置至少迭代多少次
		*	@param[in]		num					迭代次数
		*/
		void set_leastNum(int num){ m_leastNum = num; }

		/**	@brief			设置最多迭代多少次
		*	@param[in]		num					迭代次数
		*/
		void set_maxNum(int num) { m_iterTime = num; }

		/**	@brief			返回迭代了多少次
		*/
		int current_iter() const { return m_curIter; }

	private:
		int m_iterTime = 50;			//< 迭代总数
		int m_curIter = 0;				//< 当前迭代
		int m_minIter = -1;				//< 最小值出现的迭代id
		double m_errLast = -1;			//< 当前最小值
		double m_convergence = 1.0e-5;	//< 终止阈值
		bool m_bnearlyConverge = false;	//< 接近收敛
		int m_leastNum = 0;				//< 至少迭代多少次
	};

#endif //ALGORITHM_DEFAULT_CONVERGE_H
