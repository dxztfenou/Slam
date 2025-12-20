#ifndef CONTINUOUSREGISTRATIONTESTIMP_H
#define CONTINUOUSREGISTRATIONTESTIMP_H

#include "ContinuousRegistration.h"
#include <memory>
#include <mutex>
#include <vector>
#include "log.h"

// 测试实现类：原封不动返回帧，所有位姿调整皆为单位变换
class RegContinousInfoTestImp : public ContinuousRegistration
{
public:
	// 禁止拷贝和移动
	RegContinousInfoTestImp(const RegContinousInfoTestImp&) = delete;
	RegContinousInfoTestImp& operator=(const RegContinousInfoTestImp&) = delete;
	RegContinousInfoTestImp(RegContinousInfoTestImp&&) = delete;
	RegContinousInfoTestImp& operator=(RegContinousInfoTestImp&&) = delete;

	// FastRegObject的测试实现
	class TestFastRegObject : public IFastReg
	{
	public:
		TestFastRegObject(int frameSize);

		virtual RetVal fast_reg(
			const std::vector<const RangeImage*>& datas,
			std::vector<RigidMatrix>& deltaRTs,
			const std::vector<RigidMatrix>& lastDeltaRts,
			const std::vector<int>& correspondingId,
			bool parallel) override;

		virtual int frame_size() override;

	private:
		int m_frameSize;
	};

public:
	RegContinousInfoTestImp(CallBackEx callBack, const ContinuousRegistrationOption& option);
	virtual ~RegContinousInfoTestImp();

	virtual RetVal init_frames(
		const std::vector<const RangeImage*>& datas,
		const std::vector<int>& correspondingIds,
		CallBackEx initCB) override;

	virtual FastRegObject create_fast_reg_object(int idx0) override;

	virtual RetVal add_frame(
		const RangeImage* data,
		int correspondingId) override;

	virtual RetVal add_frames(
		const std::vector<const RangeImage*>& datas,
		const std::vector<int>& correspondingIds) override;

	virtual RetVal update_frame(
		int frameId,
		const RangeImage* data) override;

	virtual bool need_update() override;

	virtual void done_update(const std::vector<RigidMatrix>& rts, const std::vector<bool>& isDel) override;

	virtual bool is_alive() override;

	virtual void stop() override;

	virtual std::vector<int> key_frames() override;

	virtual bool get_interal_frames(
		std::vector<RangeImage*>& images,
		std::vector<FrameInfo_t>& imageInfo) override;

private:
	CallBackEx m_callBack;
	std::vector<std::shared_ptr<RangeImage>> m_imgs;
	std::vector<int> m_correspondings;
	std::vector<FrameInfo_t> m_frameInfos;
	std::mutex m_mtx;
	std::mutex m_updateMtx;
	bool m_alive;
	bool m_needUpdate;
	int m_idx;

	// 触发逻辑相关成员变量
	ContinuousRegistrationOption m_option;
	int m_framesSinceLastUpdate;

	// 触发逻辑辅助方法
	bool should_trigger_optimization();
	void reset_trigger_counter();
};

#endif // CONTINUOUSREGISTRATIONTESTIMP_H
