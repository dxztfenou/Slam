#include "Cloud.h"
#include "RigidMatrixOperator.h"
#include "printError.h"
#include "Traits.h"
#include <algorithm>
#include <cmath>
#include <sstream>
#include <limits>

namespace Algorithm
{
	// VertexFlag 序列化相关函数（已排除）
	// void VertexFlag::read_archive(ReadAble& is)
	// {
	//     // 从序列化流读取 VertexFlag
	//     // 读取 flags 字节
	//     is.read(&flags, sizeof(char));
	// }
	// 
	// void VertexFlag::write_archive(WriteAble& os) const
	// {
	//     // 向序列化流写入 VertexFlag
	//     // 写入 flags 字节
	//     os.write(&flags, sizeof(char));
	// }

	// 构造函数
	Cloud::Cloud()
		: _hasVNrv(false), _hasVColor(false), _hasVFlag(false)
	{
		_type = ObjectType_CLOUD;
	}

	Cloud::Cloud(const std::vector<Eigen::Vector3f>& vCoords)
		: _vCoords(vCoords), _hasVNrv(false), _hasVColor(false), _hasVFlag(false)
	{
		_type = ObjectType_CLOUD;
	}

	// 移动构造函数
	Cloud::Cloud(Cloud&& from) NOEXCEPT
		: BaseData(std::move(from))
		, _vCoords(std::move(from._vCoords))
		, _hasVNrv(from._hasVNrv)
		, _vNrvs(std::move(from._vNrvs))
		, _hasVColor(from._hasVColor)
		, _vColors(std::move(from._vColors))
		, _hasVFlag(from._hasVFlag)
		, _vFlags(std::move(from._vFlags))
		// 元数据相关成员（已排除）
		// , _attribs(std::move(from._attribs))
		// , _props(std::move(from._props))
	{
		_type = ObjectType_CLOUD;
		from._hasVNrv = false;
		from._hasVColor = false;
		from._hasVFlag = false;
	}

	// 析构函数
	Cloud::~Cloud() = default;

	// 移动赋值运算符
	Cloud& Cloud::operator=(Cloud&& from)
	{
		if (this != &from)
		{
			BaseData::operator=(std::move(from));
			_vCoords = std::move(from._vCoords);
			_hasVNrv = from._hasVNrv;
			_vNrvs = std::move(from._vNrvs);
			_hasVColor = from._hasVColor;
			_vColors = std::move(from._vColors);
			_hasVFlag = from._hasVFlag;
			_vFlags = std::move(from._vFlags);
			// 元数据相关成员（已排除）
			// _attribs = std::move(from._attribs);
			// _props = std::move(from._props);

			from._hasVNrv = false;
			from._hasVColor = false;
			from._hasVFlag = false;
			_type = ObjectType_CLOUD;
		}
		return *this;
	}

	// 序列化相关函数（已排除）
	// 以下函数用于序列化/反序列化 Cloud 对象
	// 序列化：将对象转换为字节流，用于数据持久化、网络传输等
	//
	// void Cloud::read_archive(ReadAble& is)
	// {
	//     // 从序列化流读取 Cloud 数据
	//     // 读取顺序：
	//     //   1. BaseData 成员（通过 read_basedata）
	//     //   2. 顶点数量
	//     //   3. 顶点坐标（_vCoords）
	//     //   4. 可选组件：法向量（_vNrvs）、颜色（_vColors）、标志位（_vFlags）
	//     //   5. 元数据：属性（_attribs）、属性（_props）
	//     // 使用 StreamOption 命名空间进行跨平台序列化
	//     using namespace StreamOption;
	//     read_basedata(is);
	//     
	//     size_t vn = 0;
	//     is >> vn;
	//     resize_vn(vn);
	//     
	//     // 读取顶点坐标
	//     if (vn > 0) {
	//         is.read((char*)_vCoords.data(), sizeof(Eigen::Vector3f) * vn);
	//     }
	//     
	//     // 读取可选组件
	//     bool hasNormal, hasColor, hasFlag;
	//     is >> hasNormal >> hasColor >> hasFlag;
	//     
	//     if (hasNormal && vn > 0) {
	//         enable_vNormal();
	//         is.read((char*)_vNrvs.data(), sizeof(Eigen::Vector3f) * vn);
	//     }
	//     if (hasColor && vn > 0) {
	//         enable_vColor();
	//         is.read((char*)_vColors.data(), sizeof(Eigen::Vector3f) * vn);
	//     }
	//     if (hasFlag && vn > 0) {
	//         enable_vFlag();
	//         is.read((char*)_vFlags.data(), sizeof(VertexFlag) * vn);
	//     }
	//     
	//     // 读取元数据（如果存在）
	//     // ... 读取 _attribs 和 _props
	// }
	// 
	// void Cloud::write_archive(WriteAble& os) const
	// {
	//     // 向序列化流写入 Cloud 数据
	//     // 写入顺序：
	//     //   1. BaseData 成员（通过 write_basedata）
	//     //   2. 顶点数量
	//     //   3. 顶点坐标（_vCoords）
	//     //   4. 可选组件标志和数据：法向量（_vNrvs）、颜色（_vColors）、标志位（_vFlags）
	//     //   5. 元数据：属性（_attribs）、属性（_props）
	//     // 使用 StreamOption 命名空间进行跨平台序列化
	//     using namespace StreamOption;
	//     write_basedata(os);
	//     
	//     size_t vn = get_vn();
	//     os << vn;
	//     
	//     // 写入顶点坐标
	//     if (vn > 0) {
	//         os.write((const char*)_vCoords.data(), sizeof(Eigen::Vector3f) * vn);
	//     }
	//     
	//     // 写入可选组件标志和数据
	//     os << _hasVNrv << _hasVColor << _hasVFlag;
	//     
	//     if (_hasVNrv && vn > 0) {
	//         os.write((const char*)_vNrvs.data(), sizeof(Eigen::Vector3f) * vn);
	//     }
	//     if (_hasVColor && vn > 0) {
	//         os.write((const char*)_vColors.data(), sizeof(Eigen::Vector3f) * vn);
	//     }
	//     if (_hasVFlag && vn > 0) {
	//         os.write((const char*)_vFlags.data(), sizeof(VertexFlag) * vn);
	//     }
	//     
	//     // 写入元数据（如果存在）
	//     // ... 写入 _attribs 和 _props
	// }

	// 数据存储相关函数（已排除）
	// 以下函数用于实现内存与硬盘之间的数据交换（swap机制）
	// 当内存不足时，可以将数据保存到临时文件，需要时再读回内存
	// 临时文件路径：get_temp_full_name()（格式：{tempFold}\{id}.tmp）
	//
	// int Cloud::swap_out_data()
	// {
	//     // 把 Cloud 数据保存到临时文件
	//     // 使用 std::ofstream 直接写入二进制数据（不进行序列化）
	//     // 文件路径：get_temp_full_name()
	//     std::wstring tempFile = get_temp_full_name();
	//     if (tempFile.empty()) {
	//         return -1; // ID 无效
	//     }
	//     
	//     std::ofstream ofs(tempFile, std::ios::binary);
	//     if (!ofs.is_open()) {
	//         return -1; // 文件打开失败
	//     }
	//     
	//     // 写入数据
	//     size_t vn = get_vn();
	//     ofs.write((const char*)&vn, sizeof(size_t));
	//     
	//     if (vn > 0) {
	//         ofs.write((const char*)_vCoords.data(), sizeof(Eigen::Vector3f) * vn);
	//         if (_hasVNrv) {
	//             ofs.write((const char*)_vNrvs.data(), sizeof(Eigen::Vector3f) * vn);
	//         }
	//         if (_hasVColor) {
	//             ofs.write((const char*)_vColors.data(), sizeof(Eigen::Vector3f) * vn);
	//         }
	//         if (_hasVFlag) {
	//             ofs.write((const char*)_vFlags.data(), sizeof(VertexFlag) * vn);
	//         }
	//     }
	//     
	//     ofs.close();
	//     _isInMemory = false; // 标记为不在内存
	//     return 0;
	// }
	// 
	// int Cloud::swap_in_data()
	// {
	//     // 从临时文件读取 Cloud 数据
	//     // 使用 std::ifstream 直接读取二进制数据（不进行反序列化）
	//     // 文件路径：get_temp_full_name()
	//     std::wstring tempFile = get_temp_full_name();
	//     if (tempFile.empty()) {
	//         return -1; // ID 无效
	//     }
	//     
	//     std::ifstream ifs(tempFile, std::ios::binary);
	//     if (!ifs.is_open()) {
	//         return -1; // 文件打开失败
	//     }
	//     
	//     // 读取数据
	//     size_t vn = 0;
	//     ifs.read((char*)&vn, sizeof(size_t));
	//     
	//     resize_vn(vn);
	//     
	//     if (vn > 0) {
	//         ifs.read((char*)_vCoords.data(), sizeof(Eigen::Vector3f) * vn);
	//         if (_hasVNrv) {
	//             ifs.read((char*)_vNrvs.data(), sizeof(Eigen::Vector3f) * vn);
	//         }
	//         if (_hasVColor) {
	//             ifs.read((char*)_vColors.data(), sizeof(Eigen::Vector3f) * vn);
	//         }
	//         if (_hasVFlag) {
	//             ifs.read((char*)_vFlags.data(), sizeof(VertexFlag) * vn);
	//         }
	//     }
	//     
	//     ifs.close();
	//     _isInMemory = true; // 标记为在内存
	//     return 0;
	// }

	// 内存管理
	void Cloud::clear()
	{
		BaseData::clear();
		_vCoords.clear();
		_hasVNrv = false;
		_vNrvs.clear();
		_hasVColor = false;
		_vColors.clear();
		_hasVFlag = false;
		_vFlags.clear();
		// 元数据相关成员（已排除）
		// _attribs.clear();
		// _props.clear();
	}

	void Cloud::resize_vn(size_t num)
	{
		_vCoords.resize(num);
		if (_hasVNrv) _vNrvs.resize(num);
		if (_hasVColor) _vColors.resize(num);
		if (_hasVFlag) _vFlags.resize(num, VertexFlag());
	}

	void Cloud::shrink_to_fit_vn()
	{
		_vCoords.shrink_to_fit();
		if (_hasVNrv) _vNrvs.shrink_to_fit();
		if (_hasVColor) _vColors.shrink_to_fit();
		if (_hasVFlag) _vFlags.shrink_to_fit();
	}

	size_t Cloud::add_vCoord(const Eigen::Vector3f& vCoord)
	{
		size_t id = _vCoords.size();
		_vCoords.push_back(vCoord);
		if (_hasVNrv) _vNrvs.push_back(Eigen::Vector3f::Zero());
		if (_hasVColor) _vColors.push_back(Eigen::Vector3f::Zero());
		if (_hasVFlag) _vFlags.push_back(VertexFlag());
		return id;
	}

	void Cloud::squeeze(bool disable_flag)
	{
		if (!_hasVFlag)
		{
			// 如果没有标志位，不需要压缩
			return;
		}

		// 创建新索引映射
		std::vector<size_t> oldToNewMap(_vCoords.size());
		size_t newVn = 0;
		for (size_t i = 0; i < _vCoords.size(); ++i)
		{
			if (!_vFlags[i].Deleted)
			{
				oldToNewMap[i] = newVn++;
			}
			else
			{
				oldToNewMap[i] = SIZE_MAX; // 标记为无效
			}
		}

		// 压缩各个向量
		std::vector<Eigen::Vector3f> newVCoords;
		newVCoords.reserve(newVn);
		std::vector<Eigen::Vector3f> newVNrvs;
		if (_hasVNrv) newVNrvs.reserve(newVn);
		std::vector<Eigen::Vector3f> newVColors;
		if (_hasVColor) newVColors.reserve(newVn);
		std::vector<VertexFlag> newVFlags;
		if (_hasVFlag) newVFlags.reserve(newVn);

		for (size_t i = 0; i < _vCoords.size(); ++i)
		{
			if (oldToNewMap[i] != SIZE_MAX)
			{
				newVCoords.push_back(_vCoords[i]);
				if (_hasVNrv) newVNrvs.push_back(_vNrvs[i]);
				if (_hasVColor) newVColors.push_back(_vColors[i]);
				if (_hasVFlag) newVFlags.push_back(_vFlags[i]);
			}
		}

		_vCoords = std::move(newVCoords);
		if (_hasVNrv) _vNrvs = std::move(newVNrvs);
		if (_hasVColor) _vColors = std::move(newVColors);
		if (_hasVFlag) _vFlags = std::move(newVFlags);

		// 如果 disable_flag 为 true，关闭标志位
		if (disable_flag)
		{
			disable_vFlag();
		}
	}

	// 获取包围盒
	void Cloud::get_boundBox(Eigen::Vector3f& boxMin, Eigen::Vector3f& boxMax) const
	{
		if (_vCoords.empty())
		{
			boxMin.setZero();
			boxMax.setZero();
			return;
		}

		boxMin = boxMax = _vCoords[0];
		for (size_t i = 1; i < _vCoords.size(); ++i)
		{
			for (int j = 0; j < 3; ++j)
			{
				if (_vCoords[i][j] < boxMin[j])
					boxMin[j] = _vCoords[i][j];
				if (_vCoords[i][j] > boxMax[j])
					boxMax[j] = _vCoords[i][j];
			}
		}
	}

	// 刚体变换
	void Cloud::rigid_transformation(const RigidMatrix& mat)
	{
		for (auto& coord : _vCoords)
		{
			coord = mat * coord;
		}

		if (_hasVNrv)
		{
			for (auto& nrv : _vNrvs)
			{
				nrv = mat.transform_normal(nrv);
			}
		}
	}

	// 数据验证
	bool Cloud::is_legal() const
	{
		// 检查基本数据合法性
		if (!BaseData::is_legal())
		{
			return false;
		}

		// 检查可选组件大小是否一致
		if (_hasVNrv && _vNrvs.size() != _vCoords.size())
		{
			return false;
		}
		if (_hasVColor && _vColors.size() != _vCoords.size())
		{
			return false;
		}
		if (_hasVFlag && _vFlags.size() != _vCoords.size())
		{
			return false;
		}

		return true;
	}

	// 修复不合法数据
	void Cloud::repair_illegal()
	{
		// 修复可选组件大小不一致的问题
		size_t vn = _vCoords.size();

		if (_hasVNrv && _vNrvs.size() != vn)
		{
			_vNrvs.resize(vn, Eigen::Vector3f::Zero());
		}
		if (_hasVColor && _vColors.size() != vn)
		{
			_vColors.resize(vn, Eigen::Vector3f::Zero());
		}
		if (_hasVFlag && _vFlags.size() != vn)
		{
			_vFlags.resize(vn, VertexFlag());
		}

		// 修复基类数据
		BaseData::repair_illegal();
	}

	// Property 相关函数（元数据功能，已排除）
	// Property 用于存储任意类型的元数据（如字符串、数值、对象等）
	// 使用示例：
	//   cloud.get_property_by_name("name").set_data(std::string("点云名称"));
	//   cloud.get_property_by_name("timestamp").set_data(1234567890.0);
	//
	// Property& Cloud::get_property()
	// {
	//     static Property defaultProp;
	//     if (_props.empty())
	//     {
	//         return defaultProp;
	//     }
	//     return _props.begin()->second;
	// }
	//
	// const Property& Cloud::get_property() const
	// {
	//     static const Property defaultProp;
	//     if (_props.empty())
	//     {
	//         return defaultProp;
	//     }
	//     return _props.begin()->second;
	// }
	//
	// const std::map<std::string, Property>& Cloud::get_props() const
	// {
	//     return _props;
	// }
	//
	// Property& Cloud::get_property_by_name(std::string propertyName)
	// {
	//     return _props[propertyName];
	// }
	//
	// const Property& Cloud::get_property_by_name(std::string propertyName) const
	// {
	//     auto it = _props.find(propertyName);
	//     if (it != _props.end())
	//     {
	//         return it->second;
	//     }
	//     static const Property defaultProp;
	//     return defaultProp;
	// }
	//
	// void Cloud::remove_property(std::string propertyName)
	// {
	//     _props.erase(propertyName);
	// }

	// Attribute 相关函数（元数据功能，已排除）
	// Attribute 用于存储基础类型的属性数据（如浮点数数组、整数数组等）
	// 使用示例：
	//   BaseTypeAttribute& weights = cloud.get_attribute_by_name("weights");
	//   weights.reset(BaseTypeAttribute::FLOAT, 1, cloud.get_vn());
	//   float* weightData = (float*)weights.rdata();
	//
	// bool Cloud::has_attribute(std::string attributeName) const
	// {
	//     return _attribs.find(attributeName) != _attribs.end();
	// }
	//
	// BaseTypeAttribute& Cloud::get_attribute_by_name(std::string attributeName)
	// {
	//     return _attribs[attributeName];
	// }
	//
	// const BaseTypeAttribute& Cloud::get_attribute_by_name(std::string attributeName) const
	// {
	//     auto it = _attribs.find(attributeName);
	//     if (it != _attribs.end())
	//     {
	//         return it->second;
	//     }
	//     static const BaseTypeAttribute defaultAttrib;
	//     return defaultAttrib;
	// }
	//
	// const std::map<std::string, BaseTypeAttribute>& Cloud::get_attribs() const
	// {
	//     return _attribs;
	// }
	//
	// void Cloud::remove_attribute(std::string attributeName)
	// {
	//     _attribs.erase(attributeName);
	// }

	// 打印自身信息
	std::string Cloud::print_self(char line_end) const
	{
		std::ostringstream oss;
		oss << "Cloud:" << line_end;
		oss << "  Vertices: " << get_vn() << line_end;
		oss << "  Has Normal: " << (_hasVNrv ? "Yes" : "No") << line_end;
		oss << "  Has Color: " << (_hasVColor ? "Yes" : "No") << line_end;
		oss << "  Has Flag: " << (_hasVFlag ? "Yes" : "No") << line_end;
		// 元数据相关信息（已排除）
		// oss << "  Attributes: " << _attribs.size() << line_end;
		// oss << "  Properties: " << _props.size() << line_end;
		oss << BaseData::print_self(line_end);
		return oss.str();
	}

} // namespace Algorithm

