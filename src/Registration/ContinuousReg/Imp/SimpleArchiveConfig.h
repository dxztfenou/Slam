#ifndef SIMPLE_ARCHIVE_CONFIG_H
#define SIMPLE_ARCHIVE_CONFIG_H

#include <string>
#include <set>
#include <chrono>
#include <iomanip>
#include <sstream>
#include <ctime>

	// 简单的数据归档配置类，替代 DataArchiveConfig
	class SimpleArchiveConfig
	{
	public:
		// 获取全局单例
		static SimpleArchiveConfig& instance()
		{
			static SimpleArchiveConfig config;
			return config;
		}

		// 启用/禁用功能
		void set_enabled(bool enabled) { m_enabled = enabled; }
		void set_enable(bool enabled) { set_enabled(enabled); } // 兼容旧接口
		bool is_enabled() const { return m_enabled; }

		// 设置写入模式
		void set_write_mode(bool writeMode) { m_writeMode = writeMode; }
		bool is_write_mode() const { return m_writeMode; }

		// 设置选择模式
		void set_select_mode(bool selectMode) { m_selectMode = selectMode; }
		bool is_select_mode() const { return m_selectMode; }

		// 添加/移除选中的文件
		void add_selected(const std::string& file) { m_selectedFiles.insert(file); }
		void remove_selected(const std::string& file) { m_selectedFiles.erase(file); }
		void clear_selected() { m_selectedFiles.clear(); }
		bool is_selected(const std::string& file) const
		{
			if (!m_selectMode)
				return true;  // 非选择模式下，所有文件都被选中
			return m_selectedFiles.find(file) != m_selectedFiles.end();
		}

		// 设置存储路径
		void set_store_path(const std::string& path) { m_storePath = path; }
		const std::string& get_store_path() const { return m_storePath; }

		// 启用/禁用时间戳
		void set_time_stamp_enabled(bool enabled) { m_timeStampEnabled = enabled; }
		bool is_time_stamp_enabled() const { return m_timeStampEnabled; }

		// 获取当前时间戳字符串
		std::string get_current_ts_string() const
		{
			if (!m_timeStampEnabled)
				return "";
			
			auto now = std::chrono::system_clock::now();
			auto time_t = std::chrono::system_clock::to_time_t(now);
			std::stringstream ss;
			ss << std::put_time(std::localtime(&time_t), "%Y%m%d_%H%M%S");
			return ss.str();
		}

		// 检查是否是跟踪模式（用于调试）
		void set_trace_mode(bool traceMode) { m_traceMode = traceMode; }
		bool is_trace_mode() const { return m_traceMode; }

	private:
		SimpleArchiveConfig()
			: m_enabled(false)
			, m_writeMode(false)
			, m_selectMode(false)
			, m_timeStampEnabled(true)
			, m_traceMode(false)
			, m_storePath("./dump")
		{}

		bool m_enabled;
		bool m_writeMode;
		bool m_selectMode;
		bool m_timeStampEnabled;
		bool m_traceMode;
		std::string m_storePath;
		std::set<std::string> m_selectedFiles;
	};

	// 全局访问函数，替代 gDAConfig
	inline SimpleArchiveConfig& gDAConfig()
	{
		return SimpleArchiveConfig::instance();
	}

#endif // SIMPLE_ARCHIVE_CONFIG_H

