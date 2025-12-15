#include "RegistrationObject.h"
#include <globalDef.h>

	/**
	 * @brief 构造函数
	 * 
	 * 功能：
	 * 1. 设置父对象
	 * 2. 将自身添加到父对象的子对象集合中
	 * 3. 从父对象继承 TBB、静默模式、线程数设置
	 */
	RegistrationObject::RegistrationObject(RegistrationObject* parent)
		: _parent(parent)
	{
		if (!parent)
			return;
		
		// 将自身添加到父对象的子对象集合中
		parent->_children.insert(this);
		
		// 从父对象继承设置
		this->_useTBB = parent->_useTBB;
		this->_silence = parent->_silence;
		this->_threadN = parent->_threadN;
	}

	/**
	 * @brief 析构函数
	 * 
	 * 功能：
	 * 1. 自动删除所有子对象（父子关系管理）
	 * 2. 从父对象的子对象集合中移除自身
	 */
	RegistrationObject::~RegistrationObject()
	{
		_bDeleting = true;
		
		// 自动删除所有子对象
		for (auto& child : _children)
			delete child;
		
		// 从父对象的子对象集合中移除自身
		if (!_parent)
			return;
		if (_parent->_bDeleting)  // 防止父对象正在析构时的循环操作
			return;
		_parent->_children.erase(this);
	}

	/**
	 * @brief 日志输出
	 * 
	 * 被 FinderForRangeImage 等组件使用
	 * 如果设置了静默模式，则不输出
	 */
	void RegistrationObject::log(std::string str)
	{
		if (_silence)
			return;
		str += '\n';
		LogInfo(str.c_str());
	}

	/**
	 * @brief 设置是否使用 TBB
	 * 
	 * ContinuousReg 中多处使用：
	 * - set_use_tbb(false) - 禁用 TBB
	 * - set_use_tbb(true) - 启用 TBB
	 */
	void RegistrationObject::set_use_tbb(bool use)
	{
		_useTBB = use;
	}

	/**
	 * @brief 设置静默模式
	 * 
	 * ContinuousReg 中多处使用：
	 * - set_silience(true) - 启用静默模式（不输出日志）
	 * - set_silience(false) - 禁用静默模式
	 */
	void RegistrationObject::set_silience(bool silence)
	{
		_silence = silence;
	}

