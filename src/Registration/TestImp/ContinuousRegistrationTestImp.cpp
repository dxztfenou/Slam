#include "ContinuousRegistrationTestImp.h"
#include "ContinuousRegistration.h"
#include <chrono>
#include <thread>
#include "Log.h"

namespace
{
	inline void simulate_processing_delay()
	{
		using namespace std::chrono_literals;
		std::this_thread::sleep_for(50ms);
	}
}

// TestFastRegObject 瀹炵幇
RegContinousInfoTestImp::TestFastRegObject::TestFastRegObject(int frameSize)
	: m_frameSize(frameSize) {
}

int RegContinousInfoTestImp::TestFastRegObject::fast_reg(
	const std::vector<const RangeImage*>& datas,
	std::vector<RigidMatrix>& deltaRTs,
	const std::vector<RigidMatrix>& lastDeltaRts,
	const std::vector<int>& correspondingId,
	bool parallel)
{
	// 鐩存帴鍥炰紶杈撳叆甯ф惡甯︾殑濮挎�侊紙鑻ュ抚涓虹┖鍒欓��鍖栦负鍗曚綅鐭╅樀锛?
	deltaRTs.clear();
	deltaRTs.reserve(datas.size());
	for (const auto* frame : datas)
	{
		if (frame)
			deltaRTs.push_back(frame->get_rigidMatrix());
		else
			deltaRTs.push_back(RigidMatrix());
	}
	return (int)RetVal_OK;
}

int RegContinousInfoTestImp::TestFastRegObject::frame_size()
{
	return m_frameSize;
}

RegContinousInfoTestImp::RegContinousInfoTestImp(CallBackEx callBack, const ContinuousRegistrationOption& option)
	: m_callBack(callBack),
	m_alive(true),
	m_needUpdate(false),
	m_idx(0),
	m_option(option),
	m_framesSinceLastUpdate(0)
{
	LogDebug("RegContinousInfoTestImp created with leastUpdateThre={}, maxUpdateThre={}",
		m_option.leastUpdateThre, m_option.maxUpdateThre);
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
	if (datas.size() != correspondingIds.size())
		return (int)RetVal_FATAL_ERROR;

	std::lock_guard<std::mutex> lock(m_mtx);

	// 淇濆瓨甯ф暟鎹?
	m_imgs.clear();
	m_correspondings.clear();
	m_frameInfos.clear();

	for (size_t i = 0; i < datas.size(); ++i)
	{
		if (datas[i])
		{
			// 鍒涘缓甯х殑鎷疯礉
			m_imgs.push_back(std::shared_ptr<RangeImage>(new RangeImage(*datas[i])));
			m_correspondings.push_back(correspondingIds[i]);

			// 鍒涘缓FrameInfo锛宺t涓哄崟浣嶇煩闃?
			FrameInfo_t info;
			info.isDel = false;
			info.needKeep = true;
			info.isKey = (i == 0); // 绗竴甯т綔涓哄叧閿抚
			info.isNormal = (i > 0);
			info.unDealed = false;
			info.dstKeyFrameid = 0;
			info.rt = datas[i]->get_rigidMatrix();
			m_frameInfos.push_back(info);
		}
	}

	m_idx = static_cast<int>(datas.size());

	// 璋冪敤鍒濆鍖栧洖璋?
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
	std::lock_guard<std::mutex> lock(m_mtx);

	LogInfo("[DEBUG] RegContinousInfoTestImp::add_frame called: data={}, m_idx={}, m_framesSinceLastUpdate={}",
		data ? "valid" : "null", m_idx, m_framesSinceLastUpdate);

	if (data)
	{
		// 淇濆瓨甯ф暟鎹?
		m_imgs.push_back(std::shared_ptr<RangeImage>(new RangeImage(*data)));
		m_correspondings.push_back(correspondingId);

		// 鍒涘缓FrameInfo锛屼娇鐢ㄥ閮ㄥЭ鎬?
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
		// 绌烘暟鎹〃绀哄垹闄わ紝浣嗘祴璇曞疄鐜颁腑鎴戜滑浠嶇劧娣诲姞涓�涓爣璁?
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

	// 触发逻辑: 只对有效帧计数
	if (data) {
		m_framesSinceLastUpdate++;

		// 检查是否需要触发全局优化
		if (should_trigger_optimization()) {
			std::lock_guard<std::mutex> updateLock(m_updateMtx);
			m_needUpdate = true;

			LogInfo("Triggered global optimization: totalFrames={}, validFramesSinceLastUpdate={}",
				m_idx, m_framesSinceLastUpdate);
		}
	}

	// 瑙﹀彂鍥炶皟
	if (m_callBack)
	{
		simulate_processing_delay();
		CallBackInfo cbInfo;
		cbInfo.frameInfo = m_frameInfos;
		cbInfo.keyFrameGroup.clear();
		m_callBack(cbInfo);
	}

	return RetVal_OK;
}

RetVal RegContinousInfoTestImp::add_frames(
	const std::vector<const RangeImage*>& datas,
	const std::vector<int>& correspondingIds)
{
	if (datas.size() != correspondingIds.size())
		return RetVal_FATAL_ERROR;

	std::lock_guard<std::mutex> lock(m_mtx);

	int validFramesAdded = 0;  // 统计本批次有效帧数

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

	// 触发逻辑: 批量添加帧后检查
	if (validFramesAdded > 0) {
		m_framesSinceLastUpdate += validFramesAdded;

		// 检查是否需要触发全局优化
		if (should_trigger_optimization()) {
			std::lock_guard<std::mutex> updateLock(m_updateMtx);
			m_needUpdate = true;

			LogInfo("Triggered global optimization: totalFrames={}, validFramesSinceLastUpdate={}, batchSize={}",
				m_idx, m_framesSinceLastUpdate, validFramesAdded);
		}
	}

	// 瑙﹀彂鍥炶皟
	if (m_callBack)
	{
		simulate_processing_delay();
		CallBackInfo cbInfo;
		cbInfo.frameInfo = m_frameInfos;
		cbInfo.keyFrameGroup.clear();
		m_callBack(cbInfo);
	}

	return RetVal_OK;
}

RetVal RegContinousInfoTestImp::update_frame(
	int frameId,
	const RangeImage* data)
{
	std::lock_guard<std::mutex> lock(m_mtx);

	if (frameId < 0 || frameId >= static_cast<int>(m_imgs.size()))
		return RetVal_FATAL_ERROR;

	if (data)
	{
		// 鏇存柊甯ф暟鎹?
		m_imgs[frameId] = std::shared_ptr<RangeImage>(new RangeImage(*data));
		m_frameInfos[frameId].isDel = false;
		m_frameInfos[frameId].rt = data->get_rigidMatrix();
	}
	else
	{
		// 鍒犻櫎甯?
		m_imgs[frameId] = nullptr;
		m_frameInfos[frameId].isDel = true;
		m_frameInfos[frameId].rt = RigidMatrix();
	}

	// 瑙﹀彂鍥炶皟
	if (m_callBack)
	{
		simulate_processing_delay();
		CallBackInfo cbInfo;
		cbInfo.frameInfo = m_frameInfos;
		cbInfo.keyFrameGroup.clear();
		m_callBack(cbInfo);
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

	// 应用优化结果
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

	// 重置触发计数器
	reset_trigger_counter();

	// 重置更新标志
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

// 新增方法: 判断是否触发优化
bool RegContinousInfoTestImp::should_trigger_optimization()
{
	LogDebug("[DEBUG] should_trigger_optimization: m_framesSinceLastUpdate={}, m_idx={}, leastUpdateThre={}, maxUpdateThre={}",
		m_framesSinceLastUpdate, m_idx, m_option.leastUpdateThre, m_option.maxUpdateThre);

	// 当前实现: 仅基于帧数触发

	// 条件1: 达到最小触发间隔
	if (m_framesSinceLastUpdate >= static_cast<int>(m_option.leastUpdateThre)) {
		LogDebug("Trigger condition met: framesSinceLastUpdate({}) >= leastUpdateThre({})",
			m_framesSinceLastUpdate, m_option.leastUpdateThre);
		return true;
	}

	// 条件2: 超过强制触发阈值
	if (m_idx >= static_cast<int>(m_option.maxUpdateThre)) {
		LogWarn("Force trigger: totalFrames({}) >= maxUpdateThre({})",
			m_idx, m_option.maxUpdateThre);
		return true;
	}

	return false;
}

// 新增方法: 重置触发计数器
void RegContinousInfoTestImp::reset_trigger_counter()
{
	LogDebug("Resetting trigger counter: framesSinceLastUpdate was {}",
		m_framesSinceLastUpdate);

	m_framesSinceLastUpdate = 0;
	// 注意: m_idx 不重置,它是累计的总帧索引
}