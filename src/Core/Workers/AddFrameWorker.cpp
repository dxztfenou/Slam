#include "AddFrameWorker.h"
#include "FusionAlgoManagerTeeth.h"
#include "Log.h"

AddFrameWorker::AddFrameWorker(void* parentPrt)
{
	_parentPtr = (FusionAlgoManagerTeeth*)parentPrt;
	_buildFusionForAddFrameBuffer = new SlamBuffer<ScanData>(100);

	_toStop = false;
	_isStoped = true;
	_isSuccess = false;
	_isLastAddOK = true;
	_isProcessing = false;
}

AddFrameWorker::~AddFrameWorker()
{
	_parentPtr = nullptr;
	if (_buildFusionForAddFrameBuffer)
	{
		delete _buildFusionForAddFrameBuffer;
		_buildFusionForAddFrameBuffer = nullptr;
	}
}

void AddFrameWorker::addFrame_operator()
{
	LogInfo("AddFrameWorker: Started addFrame_operator");
	_isLastAddOK = true;
	_isStoped = false;
	//while (!_toStop)
	//{
	//    ptrScanData buildFusionData = _buildFusionForAddFrameBuffer->get();

	//    _parentPtr->get_fusionTrackWorker_handle()->add_frame_after_fusion(buildFusionData, _isSuccess);
	//    _isLastAddOK = true;
	//}

	// zhouDev1204：修改退出逻辑，循环直到吃到毒丸
	while (true)
	{
		LogDebug("AddFrameWorker: Waiting for frame...");
		ptrScanData buildFusionData = _buildFusionForAddFrameBuffer->get();
		LogDebug("AddFrameWorker: Got frame");

		// 1. 检查毒丸 (上游已结束)
		if (!buildFusionData) {
			_isProcessing = false;
			if (_toStop) {
				LogInfo("AddFrameWorker: Received poison pill and _toStop is true. Breaking.");
				break; // 收到停止信号且上游已停 -> 真正退出
			}
			else {
				LogDebug("AddFrameWorker: Received poison pill but _toStop is false. Continuing.");
				continue;
			}
		}

		// 2. 检查 Stop 信号
		if (_toStop) {
			// [关键点] Stop模式：拿到数据直接丢弃，不处理！
			// 这样既不阻塞上游，也不执行业务，符合 Stop() 的定义。
			_isProcessing = false;
			_isLastAddOK = true;
			continue;
		}

		// 3. 正常模式：处理数据
		_isProcessing = true;
		LogDebug("AddFrameWorker: Processing frame...");
		_parentPtr->get_fusionTrackWorker_handle()->add_frame_after_fusion(buildFusionData, _isSuccess);
		LogDebug("AddFrameWorker: Frame processed.");
		_isProcessing = false;
		_isLastAddOK = true;
	}

	_isProcessing = false;
	_isLastAddOK = true;
	_isStoped = true;
	LogInfo("AddFrameWorker: Exiting addFrame_operator");
}

void AddFrameWorker::set_stop(bool toStop)
{
	LogInfo("AddFrameWorker: set_stop({})", toStop);
	if (toStop) {
		std::shared_ptr<ScanData> emptyPtr = std::shared_ptr<ScanData>(nullptr);
		_toStop = true;
		if (_buildFusionForAddFrameBuffer) {
			_buildFusionForAddFrameBuffer->put(emptyPtr, false);
			while (!_isStoped) {
				std::this_thread::sleep_for(std::chrono::milliseconds(5));
				_buildFusionForAddFrameBuffer->put(emptyPtr, false);
			}
		}
	}
	else {
		_toStop = false;
	}
	LogInfo("AddFrameWorker: set_stop finished");
}

void AddFrameWorker::addNextFrame(ptrScanData buildFusionData)
{
	_isLastAddOK = false;
	_buildFusionForAddFrameBuffer->put(buildFusionData);
}

bool AddFrameWorker::is_buffer_empty()
{
	if (_buildFusionForAddFrameBuffer)
		return _buildFusionForAddFrameBuffer->get_data_size() == 0;
	return true;
}

bool AddFrameWorker::is_idle()
{
	return is_buffer_empty() && !_isProcessing.load();
}
