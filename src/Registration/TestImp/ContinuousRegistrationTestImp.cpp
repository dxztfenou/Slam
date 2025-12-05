#include "ContinuousRegistrationTestImp.h"
#include <thread>
#include <chrono>

// 模拟处理延时
void simulate_processing_delay()
{
	// std::this_thread::sleep_for(std::chrono::milliseconds(10));
}

RegContinousInfoTestImp::TestFastRegObject::TestFastRegObject(int frameSize)
	: m_frameSize(frameSize)
{
}

int RegContinousInfoTestImp::TestFastRegObject::fast_reg(
	const std::vector<const RangeImage*>& datas,
	std::vector<RigidMatrix>& deltaRTs,
	const std::vector<RigidMatrix>& lastDeltaRts,
	const std::vector<int>& correspondingId,
	bool parallel)
{
	// 测试实现：不做任何实际配准，只返回单位矩阵
	deltaRTs.clear();
	for (size_t i = 0; i < datas.size(); ++i)
	{
		RigidMatrix rt;
		rt.set_identity();
		deltaRTs.push_back(rt);
	}
	return (int)RetVal_OK;
}

int RegContinousInfoTestImp::TestFastRegObject::frame_size()
{
	return m_frameSize;
}

RegContinousInfoTestImp::RegContinousInfoTestImp(CallBackEx callBack, const ContinuousRegistrationOption& option)
	: m_callBack(callBack), m_option(option), m_alive(true), m_needUpdate(false), m_idx(0), m_framesSinceLastUpdate(0)
{
}

RegContinousInfoTestImp::~RegContinousInfoTestImp()
{
	stop();
}

int RegContinousInfoTestImp::init_frames(
	const std::vector<const RangeImage*>& datas,
	const std::vector<int>& correspondingIds,
	CallBackEx initCB)
{
	std::lock_guard<std::mutex> lock(m_mtx);

	m_imgs.clear();
	m_correspondings.clear();
	m_frameInfos.clear();

	for (size_t i = 0; i < datas.size(); ++i)
	{
		if (datas[i])
		{
			m_imgs.push_back(std::shared_ptr<RangeImage>(new RangeImage(*datas[i])));
			m_correspondings.push_back(correspondingIds[i]);

			FrameInfo_t info;
			info.isDel = false;
			info.needKeep = true;
			info.isKey = (i == 0); // 第一帧作为关键帧
			info.isNormal = (i > 0);
			info.unDealed = false;
			info.dstKeyFrameid = 0;
			info.rt = datas[i]->get_rigidMatrix();
			m_frameInfos.push_back(info);
		}
	}

	m_idx = static_cast<int>(datas.size());

	// 调用初始化回?
	if (initCB)
	{
		simulate_processing_delay();
		CallBackInfo cbInfo;
		cbInfo.frameInfo = m_frameInfos;
		cbInfo.keyFrameGroup.clear();
		initCB(cbInfo);
	}

	return (int)RetVal_OK;
}

ContinuousRegistration::FastRegObject RegContinousInfoTestImp::create_fast_reg_object(int idx0)
{
	std::lock_guard<std::mutex> lock(m_mtx);
	if (idx0 < 0 || idx0 >= static_cast<int>(m_imgs.size()))
		return nullptr;

	int frameSize = static_cast<int>(m_imgs.size()) - idx0;
	return FastRegObject(new TestFastRegObject(frameSize));
}

RetVal RegContinousInfoTestImp::add_frame(
	const RangeImage* data,
	int correspondingId)
{
	CallBackEx cbToCall = nullptr;
	CallBackInfo cbInfo;

	{
		std::lock_guard<std::mutex> lock(m_mtx);

		LogDebug("RegContinousInfoTestImp::add_frame called: data={}, m_idx={}, m_framesSinceLastUpdate={}",
			data ? "valid" : "null", m_idx, m_framesSinceLastUpdate);

		if (data)
		{
			// 保存帧数?
			m_imgs.push_back(std::shared_ptr<RangeImage>(new RangeImage(*data)));
			m_correspondings.push_back(correspondingId);

			// 创建FrameInfo，使用外部姿?
			FrameInfo_t info;
			info.isDel = false;
			info.needKeep = true;
			info.isKey = false;
			info.isNormal = true;
			info.unDealed = false;
			info.dstKeyFrameid = 0;
			info.rt = data->get_rigidMatrix();
			m_frameInfos.push_back(info);
		}
		else
		{
			// 空数据表示删除，但测试实现中我们仍然添加一个标?
			m_imgs.push_back(nullptr);
			m_correspondings.push_back(correspondingId);

			FrameInfo_t info;
			info.isDel = true;
			info.needKeep = false;
			info.isKey = false;
			info.isNormal = false;
			info.unDealed = false;
			info.dstKeyFrameid = -1;
			info.rt = RigidMatrix();
			m_frameInfos.push_back(info);
		}

		m_idx++;

		// ߼: ֻЧ֡
		if (data) {
			m_framesSinceLastUpdate++;

			// ǷҪȫŻ
			if (should_trigger_optimization()) {
				std::lock_guard<std::mutex> updateLock(m_updateMtx);
				m_needUpdate = true;

				LogInfo("Triggered global optimization: totalFrames={}, validFramesSinceLastUpdate={}",
					m_idx, m_framesSinceLastUpdate);
			}
		}

		if (m_callBack) {
			cbToCall = m_callBack;
			cbInfo.frameInfo = m_frameInfos;
			cbInfo.keyFrameGroup.clear();
		}
	}

	// 触发回调 (Lock released)
	if (cbToCall)
	{
		simulate_processing_delay();
		cbToCall(cbInfo);
	}

	return RetVal_OK;
}

RetVal RegContinousInfoTestImp::add_frames(
	const std::vector<const RangeImage*>& datas,
	const std::vector<int>& correspondingIds)
{
	if (datas.size() != correspondingIds.size())
		return RetVal_FATAL_ERROR;

	CallBackEx cbToCall = nullptr;
	CallBackInfo cbInfo;

	{
		std::lock_guard<std::mutex> lock(m_mtx);

		int validFramesAdded = 0;  // ͳƱЧ֡

		for (size_t i = 0; i < datas.size(); ++i)
		{
			if (datas[i])
			{
				m_imgs.push_back(std::shared_ptr<RangeImage>(new RangeImage(*datas[i])));
				m_correspondings.push_back(correspondingIds[i]);

				FrameInfo_t info;
				info.isDel = false;
				info.needKeep = true;
				info.isKey = false;
				info.isNormal = true;
				info.unDealed = false;
				info.dstKeyFrameid = 0;
				info.rt = datas[i]->get_rigidMatrix();
				m_frameInfos.push_back(info);
			}
			else
			{
				m_imgs.push_back(nullptr);
				m_correspondings.push_back(correspondingIds[i]);

				FrameInfo_t info;
				info.isDel = true;
				info.needKeep = false;
				info.isKey = false;
				info.isNormal = false;
				info.unDealed = false;
				info.dstKeyFrameid = -1;
				info.rt = RigidMatrix();
				m_frameInfos.push_back(info);
			}
			m_idx++;
		}

		// ߼: ֡
		if (validFramesAdded > 0) {
			m_framesSinceLastUpdate += validFramesAdded;

			// ǷҪȫŻ
			if (should_trigger_optimization()) {
				std::lock_guard<std::mutex> updateLock(m_updateMtx);
				m_needUpdate = true;

				LogInfo("Triggered global optimization: totalFrames={}, validFramesSinceLastUpdate={}, batchSize={}",
					m_idx, m_framesSinceLastUpdate, validFramesAdded);
			}
		}

		if (m_callBack) {
			cbToCall = m_callBack;
			cbInfo.frameInfo = m_frameInfos;
			cbInfo.keyFrameGroup.clear();
		}
	}

	// 触发回调 (Lock released)
	if (cbToCall)
	{
		simulate_processing_delay();
		cbToCall(cbInfo);
	}

	return RetVal_OK;
}

RetVal RegContinousInfoTestImp::update_frame(
	int frameId,
	const RangeImage* data)
{
	CallBackEx cbToCall = nullptr;
	CallBackInfo cbInfo;

	{
		std::lock_guard<std::mutex> lock(m_mtx);

		if (frameId < 0 || frameId >= static_cast<int>(m_imgs.size()))
			return RetVal_FATAL_ERROR;

		if (data)
		{
			// 更新帧数?
			m_imgs[frameId] = std::shared_ptr<RangeImage>(new RangeImage(*data));
			m_frameInfos[frameId].isDel = false;
			m_frameInfos[frameId].rt = data->get_rigidMatrix();
		}
		else
		{
			// 删除?
			m_imgs[frameId] = nullptr;
			m_frameInfos[frameId].isDel = true;
			m_frameInfos[frameId].rt = RigidMatrix();
		}

		if (m_callBack) {
			cbToCall = m_callBack;
			cbInfo.frameInfo = m_frameInfos;
			cbInfo.keyFrameGroup.clear();
		}
	}

	// 触发回调 (Lock released)
	if (cbToCall)
	{
		simulate_processing_delay();
		cbToCall(cbInfo);
	}

	return RetVal_OK;
}

bool RegContinousInfoTestImp::need_update()
{
	std::lock_guard<std::mutex> lock(m_updateMtx);
	bool ret = m_needUpdate;
	m_needUpdate = false;
	return ret;
}

void RegContinousInfoTestImp::done_update(const std::vector<RigidMatrix>& rts, const std::vector<bool>& isDel)
{
	std::lock_guard<std::mutex> lock(m_mtx);

	LogInfo("Global optimization done_update called. Updated frames: {}", rts.size());

	// ӦŻ
	if (rts.size() == m_frameInfos.size()) {
		for (size_t i = 0; i < rts.size(); ++i) {
			m_frameInfos[i].rt = rts[i];
			m_frameInfos[i].isDel = isDel[i];
		}
		LogInfo("Applied optimized poses to {} frames", rts.size());
	}
	else {
		LogError("Size mismatch: rts.size()={}, m_frameInfos.size()={}",
			rts.size(), m_frameInfos.size());
	}

	// ô
	reset_trigger_counter();

	// ø±־
	{
		std::lock_guard<std::mutex> updateLock(m_updateMtx);
		m_needUpdate = false;
	}
}

bool RegContinousInfoTestImp::is_alive()
{
	return m_alive;
}

void RegContinousInfoTestImp::stop()
{
	m_alive = false;
}

std::vector<int> RegContinousInfoTestImp::key_frames()
{
	std::lock_guard<std::mutex> lock(m_mtx);
	std::vector<int> keyFrames;
	for (size_t i = 0; i < m_frameInfos.size(); ++i)
	{
		if (m_frameInfos[i].isKey && !m_frameInfos[i].isDel)
		{
			keyFrames.push_back(static_cast<int>(i));
		}
	}
	return keyFrames;
}

bool RegContinousInfoTestImp::get_interal_frames(
	std::vector<RangeImage*>& images,
	std::vector<FrameInfo_t>& imageInfo)
{
	std::lock_guard<std::mutex> lock(m_mtx);
	images.clear();
	imageInfo.clear();

	for (size_t i = 0; i < m_imgs.size(); ++i)
	{
		if (m_imgs[i])
		{
			images.push_back(m_imgs[i].get());
		}
		else
		{
			images.push_back(nullptr);
		}
		imageInfo.push_back(m_frameInfos[i]);
	}

	return true;
}

// : жǷ񴥷Ż
bool RegContinousInfoTestImp::should_trigger_optimization()
{
	LogDebug("should_trigger_optimization: m_framesSinceLastUpdate={}, m_idx={}, leastUpdateThre={}, maxUpdateThre={}",
		m_framesSinceLastUpdate, m_idx, m_option.leastUpdateThre, m_option.maxUpdateThre);

	// ǰʵ: ֡

	// 1: ﵽС
	if (m_framesSinceLastUpdate >= static_cast<int>(m_option.leastUpdateThre)) {
		LogDebug("Trigger condition met: framesSinceLastUpdate({}) >= leastUpdateThre({})",
			m_framesSinceLastUpdate, m_option.leastUpdateThre);
		return true;
	}

	// 2: ǿƴֵ
	if (m_idx >= static_cast<int>(m_option.maxUpdateThre)) {
		LogWarn("Force trigger: totalFrames({}) >= maxUpdateThre({})",
			m_idx, m_option.maxUpdateThre);
		return true;
	}

	return false;
}

// : ô
void RegContinousInfoTestImp::reset_trigger_counter()
{
	LogDebug("Resetting trigger counter: framesSinceLastUpdate was {}",
		m_framesSinceLastUpdate);

	m_framesSinceLastUpdate = 0;
	// ע: m_idx ,ۼƵ֡
}