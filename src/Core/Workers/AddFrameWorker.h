#pragma once
#include "ScanData.h"
#include "SlamBuffer.hpp"
#include <atomic>

class FusionAlgoManagerTeeth;
class AddFrameWorker
{
public:
	AddFrameWorker(void* parentPrt);
	~AddFrameWorker();

	void addFrame_operator();

	//设置AddFrameWorker 线程是否停止
	void set_stop(bool toStop);
	//接收当前帧fusion 是否成功的标志位
	void set_successFlag(bool flag) { _isSuccess = flag; }
	//判断上一帧是否Add完成
	bool is_lastFrame_AddOk() { return _isLastAddOK; }
	//判断buffer是否为空
	bool is_buffer_empty();
	// 判断 AddFrameWorker 是否完全空闲（无缓冲且无在处理中的帧）
	bool is_idle();
	//启动下一次AddFrame
	void addNextFrame(ptrScanData buildFusionData);
	//针对map当前帧失败，为了不导致卡住，强制修改这一帧标志位
	void set_lastframe_AddOK() { _isLastAddOK = true; }
private:
	FusionAlgoManagerTeeth* _parentPtr;  //一个管理算法的指针，数据，句柄等都在里面找

	SlamBuffer<ScanData>* _buildFusionForAddFrameBuffer;

	std::atomic<bool> _toStop;
	std::atomic<bool> _isStoped;
	std::atomic<bool> _isSuccess;
	std::atomic<bool> _isLastAddOK;//标记上一帧add是否完成
	std::atomic<bool> _isProcessing;
};
