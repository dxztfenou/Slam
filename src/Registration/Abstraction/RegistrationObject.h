#ifndef ALGORITHM_REGISTRATIONOBJECT_H
#define ALGORITHM_REGISTRATIONOBJECT_H

#include "../RegistrationDefines.h"
#include <string>

// ========== 必须保留：标准库头文件 ==========
// 用于 std::set<RegistrationObject*> _children
#include <set>

// ========== 可选：Windows 特定代码（如果只在 Windows 平台编译，可以保留）==========
// NOMINMAX: 防止 Windows.h 中的 min/max 宏与 std::min/std::max 冲突
// 注意：RegistrationObject 中未使用 min/max，但如果后续包含 Windows.h 可能需要
#ifndef NOMINMAX
#define NOMINMAX
#endif

// #pragma warning: MSVC 编译器警告控制
// 警告 4275: 导出类的基类未导出（如果使用 DLL 导出可能需要）
#ifdef WIN32
#pragma warning(push)
#pragma warning(disable:4275)
#endif

	/**
	 * @brief RegistrationObject 精简版 - 仅保留 ContinuousReg 需要的功能
	 * 
	 * 功能说明：
	 * 1. 父子关系管理：用于对象生命周期管理，所有组件都需要
	 * 2. 日志输出：log() 方法，FinderForRangeImage 等组件使用
	 * 3. TBB 控制：set_use_tbb() / use_tbb()，ContinuousReg 中多处使用
	 * 4. 静默模式：set_silience()，ContinuousReg 中多处使用
	 * 5. 线程数设置：tbb_thread_num() / set_tbb_thread_num()，可能间接使用
	 */
	class RegistrationObject
	{
	public:
		// ========== 必须保留：构造函数和析构函数 ==========
		RegistrationObject(RegistrationObject* parent = nullptr);
		virtual ~RegistrationObject();

		// ========== 必须保留：日志输出 ==========
		// 被 FinderForRangeImage 等组件使用
		void log(std::string str);

		// ========== 必须保留：TBB 控制 ==========
		// ContinuousReg 中多处使用：set_use_tbb(false/true)
		void set_use_tbb(bool use);
		bool use_tbb() { return _useTBB; }

		// ========== 必须保留：线程数设置 ==========
		// 可能间接使用
		int tbb_thread_num() { return _threadN; }
		void set_tbb_thread_num(int n) { _threadN = n; }

		// ========== 必须保留：静默模式 ==========
		// ContinuousReg 中多处使用：set_silience(true/false)
		void set_silience(bool silence);

	private:
		// ========== 必须保留：父子关系管理 ==========
		// 用于对象生命周期管理，析构时自动删除子对象
		RegistrationObject* _parent = nullptr;
		std::set<RegistrationObject*> _children;
		bool _bDeleting = false;  // 防止析构时的循环删除

	protected:
		// ========== 必须保留：成员变量 ==========
		bool _useTBB = true;      // TBB 使用标志
		bool _silence = false;    // 静默模式标志
		int _threadN = -1;        // TBB 线程数（-1 表示使用默认值）

	private:
		// 禁止拷贝
		RegistrationObject(const RegistrationObject&) = delete;
		RegistrationObject& operator=(const RegistrationObject&) = delete;
	};

// ========== 可选：恢复警告设置 ==========
#ifdef WIN32
#pragma warning(pop)
#endif

#endif // ALGORITHM_REGISTRATIONOBJECT_H

