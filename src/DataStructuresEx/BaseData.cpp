#include "BaseData.h"
#include <sstream>
#include <iomanip>

namespace Algorithm
{
	// 数据存储相关静态成员变量（已排除）
	// std::wstring BaseData::_tempFold = L"";

	// 构造函数
	BaseData::BaseData()
		: _type(ObjectType_BASE), _id(-1), _isEncryption(false)
		// 注意：_isInMemory 已排除，不再初始化
	{
	}

	BaseData::BaseData(bool is_in_mem)
		: _type(ObjectType_BASE), _id(-1), _isEncryption(false)
		// 注意：_isInMemory 已排除，参数 is_in_mem 不再使用
		(void)is_in_mem; // 避免未使用参数警告
	{
	}

	// 析构函数
	BaseData::~BaseData() = default;

	// 清空内存
	void BaseData::clear()
	{
		_type = ObjectType_BASE;
		_id = -1;
		// _isInMemory = true;  // 已排除
		_isEncryption = false;
	}

	// 获取 SWIG 地址字符串（用于 Python 绑定）
	// std::string BaseData::get_SWIG_addr()
	.
	// {
		// PythonPointerUnion u;
		// u.p = this;
		// std::ostringstream oss;
		// oss << std::hex << std::setfill('0') << std::setw(16) << u.l;
		// return oss.str();
	// }

	// 序列化相关函数（已排除）
	// void BaseData::read_basedata(ReadAble& is)
	// {
	//     // 从序列化流读取 BaseData 成员变量
	//     // 需要读取：_type, _id, _isInMemory, _isEncryption
	//     // 使用 StreamOption 命名空间进行跨平台序列化
	//     using namespace StreamOption;
	//     is >> _type;
	//     is >> _id;
	//     is >> _isInMemory;
	//     is >> _isEncryption;
	// }
	// 
	// void BaseData::write_basedata(WriteAble& os) const
	// {
	//     // 向序列化流写入 BaseData 成员变量
	//     // 需要写入：_type, _id, _isInMemory, _isEncryption
	//     // 使用 StreamOption 命名空间进行跨平台序列化
	//     using namespace StreamOption;
	//     os << _type;
	//     os << _id;
	//     os << _isInMemory;
	//     os << _isEncryption;
	// }

	// 打印自身信息
	std::string BaseData::print_self(char line_end) const
	{
		std::ostringstream oss;
		oss << "BaseData:" << line_end;
		oss << "  Type: " << static_cast<int>(_type) << line_end;
		oss << "  ID: " << _id << line_end;
		// oss << "  In Memory: " << (_isInMemory ? "Yes" : "No") << line_end;  // 已排除
		oss << "  Encryption: " << (_isEncryption ? "Yes" : "No") << line_end;
		// oss << "  Temp Folder: " << (_tempFold.empty() ? "Not Set" : "[Set]") << line_end;  // 已排除
		return oss.str();
	}

} // namespace Algorithm

