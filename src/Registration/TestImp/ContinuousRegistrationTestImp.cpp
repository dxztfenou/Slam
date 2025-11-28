#include "ContinuousRegistrationTestImp.h"
#include "../../RegistrationInclude.h"
#include <chrono>
#include <thread>

namespace Algorithm
{
	namespace
	{
		inline void simulate_processing_delay()
		{
			using namespace std::chrono_literals;
			std::this_thread::sleep_for(50ms);
		}
	}

	// TestFastRegObject 实现
	RegContinousInfoTestImp::TestFastRegObject::TestFastRegObject(int frameSize) 
		: m_frameSize(frameSize) {}

	RetVal RegContinousInfoTestImp::TestFastRegObject::fast_reg(
		const std::vector<const RangeImage*>& datas,
		std::vector<RigidMatrix>& deltaRTs,
		const std::vector<RigidMatrix>& lastDeltaRts,
		const std::vector<int>& correspondingId,
		bool parallel)
	{
		// 直接回传输入帧携带的姿态（若帧为空则退化为单位矩阵）
		deltaRTs.clear();
		deltaRTs.reserve(datas.size());
		for (const auto* frame : datas)
		{
			if (frame)
				deltaRTs.push_back(frame->get_rigidMatrix());
			else
				deltaRTs.push_back(RigidMatrix());
		}
		return RetVal_OK;
	}

	int RegContinousInfoTestImp::TestFastRegObject::frame_size()
	{
		return m_frameSize;
	}

	// RegContinousInfoTestImp 实现
	RegContinousInfoTestImp::RegContinousInfoTestImp(CallBackEx callBack) 
		: m_callBack(callBack), m_alive(true), m_needUpdate(false), m_idx(0) {}

	RegContinousInfoTestImp::~RegContinousInfoTestImp()
	{
		stop();
	}

	RetVal RegContinousInfoTestImp::init_frames(
		const std::vector<const RangeImage*>& datas,
		const std::vector<int>& correspondingIds,
		CallBackEx initCB)
	{
		if (datas.size() != correspondingIds.size())
			return RetVal_FATAL_ERROR;

		std::lock_guard<std::mutex> lock(m_mtx);
		
		// 保存帧数据
		m_imgs.clear();
		m_correspondings.clear();
		m_frameInfos.clear();
		
		for (size_t i = 0; i < datas.size(); ++i)
		{
			if (datas[i])
			{
				// 创建帧的拷贝
				m_imgs.push_back(std::shared_ptr<RangeImage>(new RangeImage(*datas[i])));
				m_correspondings.push_back(correspondingIds[i]);
				
				// 创建FrameInfo，rt为单位矩阵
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

		// 调用初始化回调
		if (initCB)
		{
			simulate_processing_delay();
			CallBackInfo cbInfo;
			cbInfo.frameInfo = m_frameInfos;
			cbInfo.keyFrameGroup.clear();
			initCB(cbInfo);
		}

		return RetVal_OK;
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
		
		if (data)
		{
			// 保存帧数据
			m_imgs.push_back(std::shared_ptr<RangeImage>(new RangeImage(*data)));
			m_correspondings.push_back(correspondingId);
			
			// 创建FrameInfo，使用外部姿态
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
			// 空数据表示删除，但测试实现中我们仍然添加一个标记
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
		
		// 触发回调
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

		// 触发回调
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
			// 更新帧数据
			m_imgs[frameId] = std::shared_ptr<RangeImage>(new RangeImage(*data));
			m_frameInfos[frameId].isDel = false;
			m_frameInfos[frameId].rt = data->get_rigidMatrix();
		}
		else
		{
			// 删除帧
			m_imgs[frameId] = nullptr;
			m_frameInfos[frameId].isDel = true;
			m_frameInfos[frameId].rt = RigidMatrix();
		}

		// 触发回调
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
		// 测试实现中不做任何处理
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
}

