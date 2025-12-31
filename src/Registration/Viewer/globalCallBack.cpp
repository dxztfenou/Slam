/***********************************************
 * 全局回调函数注册表实现文件
 ***********************************************/

#include "globalCallBack.h"
#include <mutex>
#include <vector>

	// 使用静态局部变量存储回调函数映射表（线程安全）
	// 使用函数内静态变量确保初始化顺序正确
	static std::unordered_map<std::string, std::shared_ptr<GlobalCallBacks::_holder>>& get_callback_map()
	{
		static std::unordered_map<std::string, std::shared_ptr<GlobalCallBacks::_holder>> s_map;
		return s_map;
	}

	// 互斥锁保护回调函数映射表（线程安全）
	static std::mutex& get_callback_mutex()
	{
		static std::mutex s_mutex;
		return s_mutex;
	}

	GlobalCallBacks::Err GlobalCallBacks::_add_cb(std::string key, std::shared_ptr<_holder> holder)
	{
		if (key.empty())
		{
			return UNKNOWN_ERR;
		}

		std::lock_guard<std::mutex> lock(get_callback_mutex());
		auto& map = get_callback_map();
		
		// 检查是否已存在
		if (map.find(key) != map.end())
		{
			return EXISTS;
		}

		// 添加回调函数
		map[key] = holder;
		return SUCCESS;
	}

	GlobalCallBacks::Err GlobalCallBacks::_get_cb(std::string key, std::shared_ptr<_holder>& holder)
	{
		if (key.empty())
		{
			return UNKNOWN_ERR;
		}

		std::lock_guard<std::mutex> lock(get_callback_mutex());
		auto& map = get_callback_map();
		
		auto it = map.find(key);
		if (it == map.end())
		{
			return NOT_EXISTS;
		}

		holder = it->second;
		return SUCCESS;
	}

	GlobalCallBacks::Err GlobalCallBacks::remove_cb(std::string key)
	{
		if (key.empty())
		{
			return UNKNOWN_ERR;
		}

		std::lock_guard<std::mutex> lock(get_callback_mutex());
		auto& map = get_callback_map();
		
		auto it = map.find(key);
		if (it == map.end())
		{
			return NOT_EXISTS;
		}

		map.erase(it);
		return SUCCESS;
	}

	std::vector<std::string> GlobalCallBacks::cb_name_list()
	{
		std::lock_guard<std::mutex> lock(get_callback_mutex());
		auto& map = get_callback_map();
		
		std::vector<std::string> result;
		result.reserve(map.size());
		
		for (const auto& pair : map)
		{
			result.push_back(pair.first);
		}
		
		return result;
	}

