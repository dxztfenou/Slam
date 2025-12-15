#ifndef ALGORITHM_REGISTRATION_PROCESS_CALLBACK_H
#define ALGORITHM_REGISTRATION_PROCESS_CALLBACK_H

#include "../RegistrationObject.h"
#include <common/baseType/Traits.h>

	class RegProcessCallBack
	{
	public:
		RegProcessCallBack();
		RegProcessCallBack(RegProcessCallBack* parent, double beginVal, double endVal);
		// 取值0.0到1.0，返回非0值表示终止
		int notify(double val, bool bThrow = true);
		int notify_add(double val, bool bThrow = true);
		// 设置父进度条
		void set_callback(CallbackProcFun callBack);
		void set_parent(RegProcessCallBack* parent, double beginVal, double endVal);
		void reset_current(){ currentVal = -1.0; }
		double current();

		/**	@brief			预测进度
		*	@param[in]		iter				当前迭代，要小于totalTime，从0开始
		*	@param[in]		totalTime			总迭代次数
		*	@param[in]		nearlyConverge		是否接近收敛
		*	@param[in]		finishHit			接近收敛后的次数，从1开始
		*	@param[in]		fatherCurrent		父进程中的当前进度
		*	@return			double				增量耗时（在父进程中的增量）
		*/
		static double predict(int iter, int totalTime, bool nearlyConverge, int finishHit, double fatherCurrent);

		CallbackProcFun rawFunc() { return callBack; }
	private:
		RegProcessCallBack* parent = nullptr;
		CallbackProcFun callBack;
		double currentVal = -1.0;
		double beginVal = 0.0, endVal = 1.0;
	};
#endif 
