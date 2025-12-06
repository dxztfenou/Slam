#include "AddFrameWorker.h"
#include "FusionAlgoManagerTeeth.h"
AddFrameWorker::AddFrameWorker(void* parentPrt)
{
	_parentPtr = (FusionAlgoManagerTeeth*)parentPrt;
	_buildFusionForAddFrameBuffer = new SlamBuffer<ScanData>();

	_toStop = false;
	_isStoped = true;
	_isSuccess = false;
	_isLastAddOK = true;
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
		ptrScanData buildFusionData = _buildFusionForAddFrameBuffer->get();

		// 1. 检查毒丸 (上游已结束)
		if (!buildFusionData) {
			if (_toStop) break; // 收到停止信号且上游已停 -> 真正退出
			else continue;
		}

		// 2. 检查 Stop 信号
		if (_toStop) {
			// [关键点] Stop模式：拿到数据直接丢弃，不处理！
			// 这样既不阻塞上游，也不执行业务，符合 Stop() 的定义。
			_isLastAddOK = true;
			continue;
		}

		// 3. 正常模式：处理数据
		_parentPtr->get_fusionTrackWorker_handle()->add_frame_after_fusion(buildFusionData, _isSuccess);
		_isLastAddOK = true;
	}

	_isLastAddOK = true;
	_isStoped = true;
}

void AddFrameWorker::set_stop(bool toStop)
{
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
}

void AddFrameWorker::addNextFrame(ptrScanData buildFusionData)
{
	_isLastAddOK = false;
	_buildFusionForAddFrameBuffer->put(buildFusionData);
}