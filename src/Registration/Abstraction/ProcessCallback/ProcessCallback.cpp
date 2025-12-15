#include "ProcessCallback.h"
#include <Traits.h>


	RegProcessCallBack::RegProcessCallBack()
	{

	}

	RegProcessCallBack::RegProcessCallBack(RegProcessCallBack* parent, double beginVal, double endVal)
	{
		set_parent(parent, beginVal, endVal);
	}

	// 取值0.0到1.0，返回非0值表示终止
	int RegProcessCallBack::notify(double val, bool bThrow)                 //提示进度，递归定义
	{
		if (val < 0 || val > 1.0)
		{
			LogInfo("val wrong");
			return 0;
		}
		if (val == currentVal)
		{
			return 0;
		}
		if (val < currentVal)
		{
			LogInfo("illegal val");
			return 0;
		}
		int i1 = currentVal * 100.0;
		int i2 = val * 100.0;
		currentVal = val;

		if (parent)
		{
			auto ret = parent->notify(currentVal * (endVal - beginVal) + beginVal, false);
			if (0 != ret && bThrow)
				throw RetVal_CANCELLED;
			return ret;
		}
		// 顶端了
		if (i1 == i2)
		{
			//不重复报
			//return 0;
		}

		if (callBack)
		{
			auto ret = callBack(i2);
			if (0 != ret && bThrow)
				throw RetVal_CANCELLED;
			return ret;
		}

		return 0;
	}
	int RegProcessCallBack::notify_add(double val, bool bThrow)
	{
		if (val <= 0)
			return 0;
		val += current();
		val = std::min(val, 1.0);
		return notify(val, bThrow);
	}

	void RegProcessCallBack::set_callback(CallbackProcFun callBack)
	{
		this->callBack = callBack;
	}

	// 设置父进度条
	void RegProcessCallBack::set_parent(RegProcessCallBack* parent, double beginVal, double endVal)
	{
		this->parent = parent;
		this->beginVal = beginVal;
		this->endVal = endVal;
	}

	double RegProcessCallBack::current()         //0-1之间的一个数。传currentVal
	{
		double ret = currentVal;
		ret = std::max(ret, 0.0);
		ret = std::min(ret, 1.0);
		return ret;
	}

	double RegProcessCallBack::predict(int iter, int totalTime, bool nearlyConverge, int finishHit, double fatherCurrent)
	{
		//预估耗时
		finishHit--;
		double ret = 0;
		if (iter == 0)
			ret = 0.06;
		else
		{
			if (!nearlyConverge)
			{
				//还没有在收敛中
				if (iter <= 4)
					ret = 0.06;
				else
				{
					auto v = fatherCurrent;
					if (totalTime <= iter)
						return 0;
					ret = (1.0 - v) / (double)(totalTime - iter);
				}
			}
			else
			{
				//收敛中
				auto v = fatherCurrent;
				int tmp = 4;
				double c = 0.9 / (double)tmp;
				if (finishHit < tmp)
					ret = (1.0 - v) * c / (1.0 - c * (double)finishHit);
				else
					ret = (1.0 - v) * 0.33;
			}
		}
		return ret;
	}
