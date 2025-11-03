#pragma once
#include <cstdint>
///算法接口的返回值
enum RetVal : uint32_t {
	RetVal_OK = 0				///< 执行正确
	, RetVal_FINISHED			///< 执行完成，但无操作
	, RetVal_ILLEGAL_INPUT		///< 输入非法
	, RetVal_RUNNING_ERROR		///< 运行时报错
	, RetVal_FATAL_ERROR		///< 执行发生严重错误，不建议继续调用
	, RetVal_CANCELLED          ///< 被外部强制结束
	, RetVal_NOT_ENOUGH_MEMORY	///< 内存不足
	, RetVal_MULTIPLY_REGIONS
};
