#include "ContinuousRegistration.h"
#include <Abstraction/AllHeader.h>
#include <commonTool.h>
#include <chrono>
#include "./Imp/ContinuousRegistrationWithKeyframe.h"
#include "./TestImp/ContinuousRegistrationTestImp.h"

using namespace std;

static uint64_t microseconds_time_since_epoch()
{
	using namespace std::chrono;
	auto tNow = high_resolution_clock::now();
	auto c = tNow.time_since_epoch();
	auto c2 = duration_cast<microseconds>(c);
	auto ret = c2.count();
	if (ret < 0)
		return 0;
	return ret;
}

	class RegContinousInfoNullImp : public ContinuousRegistration
	{
	public:
		// 禁止拷贝和移动
		RegContinousInfoNullImp(const RegContinousInfoNullImp&) = delete;
		RegContinousInfoNullImp& operator=(const RegContinousInfoNullImp&) = delete;
		RegContinousInfoNullImp(RegContinousInfoNullImp&&) = delete;
		RegContinousInfoNullImp& operator=(RegContinousInfoNullImp&&) = delete;
		
	public:
		struct DataCap
		{
			int correspondingId = -1;
			int currentId = -1;
			const RangeImage* data = nullptr;
		};
		RegContinousInfoNullImp(){}
		
		virtual RetVal init_frames(
			const std::vector<const RangeImage*>& datas,
			const std::vector<int>& correspondingIds,
			CallBackEx initCB)
		{
			return RetVal_FATAL_ERROR;
		}

		virtual FastRegObject create_fast_reg_object(int idx0)
		{
			return nullptr;
		}

		virtual RetVal add_frame(
			const RangeImage* data,
			int correspondingId)
		{
			return RetVal_FATAL_ERROR;
		}

		virtual RetVal add_frames(
			const std::vector<const RangeImage*>& datas,
			const std::vector<int>& correspondingId)
		{
			return RetVal_FATAL_ERROR;
		}

		virtual RetVal update_frame(
			int frameId,
			const RangeImage* data)
		{
			return RetVal_FATAL_ERROR;
		}

		virtual bool need_update(){ return false; }
		virtual void done_update(const std::vector<RigidMatrix>& rts, const std::vector<bool>& isDel){}

		virtual bool is_alive()
		{
			return false;
		}
		virtual void stop(){}
		virtual std::vector<int> key_frames()
		{
			return std::vector<int>();
		}
		virtual bool get_interal_frames(
			std::vector<RangeImage*>& images,
			std::vector<FrameInfo_t>& imageInfo)
		{
			return false;
		}
	};

	ContinuousRegistration::Instance ContinuousRegistration::create(CallBackEx callBack, Version_e version, Option opt)
	{
		auto null = Instance(new RegContinousInfoNullImp);

		if (opt.combineDistance <= 1.0e-3)
		{
			cout<<"combineDistance error. "<<opt.combineDistance<<endl;
			return null;
		}
		if (opt.simpleRate < 1)
		{
			cout<<"simpleRate error. \n";
			return null;
		}
		if (opt.updateDis < 0.000001)
		{
			cout<<"updateDis error. "<<opt.updateDis<<endl;
			return null;
		}
		ContinuousRegistration* p;

		if (version == KeyframeDentalVersion)
			p = new RegContinousWithKeyFrame(callBack, opt);
		else
			return null;
		auto pRegInfo = Instance(p);
		return pRegInfo;
	}

	ContinuousRegistration::Instance ContinuousRegistration::create(CallBackEx callBack, Version_e version, Option opt,
		const std::vector<const RangeImage*>& fixFrames)
	{
		auto null = Instance(new RegContinousInfoNullImp);

		for (auto& t : fixFrames)
			if (!t)
				return null;
		for (auto& t : fixFrames)
		{
			double maxErr, minErr, avgErr;
			t->check_uv(maxErr, minErr, avgErr, *t);
			if (avgErr > 0.5)
				return null;
		}

		if (opt.combineDistance <= 1.0e-3)
		{
			cout<<"error: combineDistance error. "<<opt.combineDistance<<endl;
			return null;
		}
		if (opt.simpleRate < 1)
		{
			cout<<"error: simpleRate error. "<<opt.simpleRate<<endl;
			return null;
		}
		if (opt.updateDis < 0.000001)
		{
			cout<<"error: updateDis error. "<<opt.updateDis<<endl;
			return null;
		}
		ContinuousRegistration* p = nullptr;
		if (version == KeyframeDentalVersion)
			p = new RegContinousWithKeyFrame(callBack, opt, fixFrames);
		else
			return null;
		auto pRegInfo = Instance(p);
		return pRegInfo;
	}
