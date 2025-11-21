/***********************************************
 * 定义网格，无序点云，有序点云的基类
 ***********************************************/

#ifndef ALGORITHM_COMMON_BASE_DATA_H
#define ALGORITHM_COMMON_BASE_DATA_H

#include "Traits.h"
#include <string>
#include<iostream> 


namespace Algorithm
{
	// 序列化相关前向声明（已排除，但保留声明以便理解接口）
	// class ReadAble;   // 序列化读取接口
	// class WriteAble;  // 序列化写入接口
	///定义几种基本的模型类型
	enum  ObjectType
	{
		ObjectType_BASE,   ///< 基本类型
		ObjectType_TRIMESH, ///< 半边结构表示的三角网格
		ObjectType_CLOUD,   ///< 无序点云
		ObjectType_RANGEDATA, ///< 有序点云
		ObjectType_RANGEIMAGE, ///< 深度图
		ObjectType_BASETRIMESH, ///< 点面表示的三角网格 
		ObjectType_POINTIMAGE, ///<有序点云，稀疏，无效点用(0 , 0 , 0)表达
		ObjectType_CLOUDWITHWEIGHT, ///<带权重项点云
		ObjectType_RANGEDATADENSE, ///< 无畸变有序点云
		ObjectType_DEPTHIMAGE ///<有序深度图，带权重及flag
	};



	/** \brief 网格，无序点云，有序点云的基类
	*/
	class BaseData
	{
	public:
		BaseData();
		BaseData(bool is_in_mem);
		BaseData(const BaseData& from) = default;
		virtual ~BaseData();

		//////////////////////////////////////////////////////模型ID
		inline int get_id() const;
		inline void set_id(int id);

		///////////////////////////////////////////////////////模型类型
		inline ObjectType get_type() const;
		inline bool is_type(ObjectType type) const;
		inline virtual void reset_type() { _type = ObjectType_BASE; }; // 出现类型拷贝时(e.g. Cloud = BaseTriMesh)，默认构造函数会覆盖本类类型，需要更新

		//////////////////////////////////////////////////////硬盘与内存数据交换（数据存储相关，已排除）
		// 以下函数用于实现内存与硬盘之间的数据交换（swap机制）
		// 当内存不足时，可以将数据保存到临时文件，需要时再读回内存
		// 
		// 【注意】如果启用这些函数，子类必须实现 swap_out_data() 和 swap_in_data()
		// 
		// inline bool is_in_memory() const;  // 检查数据是否在内存中
		// virtual int swap_out_data() = 0;   // 把数据保存在硬盘（纯虚函数，子类必须实现）
		// virtual int swap_in_data() = 0;    // 把数据从硬盘读进来（纯虚函数，子类必须实现）
		// inline static void set_temp_fold(const std::wstring& tempFold);  // 设置保存内存数据的临时文件夹
		// inline static const std::wstring& get_temp_flod();  // 得到保存内存数据的临时文件夹
		// virtual const std::wstring get_temp_full_name();  // 得到临时文件完整名称（格式：{tempFold}\{id}.tmp）

		////////////////////////////////////////////////////////内存管理
		///清空内存
		virtual void clear();
		
		///把删除的数据空间释放出来
		virtual void squeeze(bool disable_flag) = 0;

        ///获取模型包围盒
        virtual void get_boundBox(Eigen::Vector3f& boxMin, Eigen::Vector3f& boxMax) const = 0;

		///////////////////////////////////////////////////////operator

		///验证数据是否合法
		virtual bool is_legal() const = 0;

		///修补不合法数据
		virtual void repair_illegal(){/*null*/};

		//////////////////////////////////////////////////////数据加密
		void set_is_encryption(bool is) { _isEncryption = is; }
		bool get_is_encryption() const { return _isEncryption; }

		//! @brief 按SWIG标准生成对象的void*地址字符串，用于python绑定的自有类型与vtk的数据交换
		std::string get_SWIG_addr();

		//////////////////////////////////////////////////////序列化相关（已排除）
		// 以下函数用于序列化/反序列化 BaseData 的成员变量
		// 序列化：将对象转换为字节流，用于数据持久化、网络传输等
		// 
		// void read_basedata(ReadAble& is);   // 从序列化流读取 BaseData 成员（_type, _id, _isInMemory, _isEncryption）
		// void write_basedata(WriteAble& os) const;  // 向序列化流写入 BaseData 成员

		virtual std::string print_self(char line_end = '\n') const;


	protected:
		ObjectType _type;
		int _id;               ///< 模型序号，整个程序唯一ID。只有>=0才被认为是有效id

		// 数据存储相关成员变量（已排除）
		// bool _isInMemory;     ///< 数据是否在内存（用于swap机制）
		// static std::wstring _tempFold;   ///< 保存内存数据的临时文件夹（用于swap机制）

		bool _isEncryption;   ///< 数据是否加密
	};

	/////////////////////////////////////////////////////////////////函数实现
	inline int BaseData::get_id() const 
	{ 
		return _id; 
	}
	inline void BaseData::set_id(int id) 
	{ 
		_id = id; 
	}
	inline ObjectType BaseData::get_type() const 
	{ 
		return _type; 
	}
	inline bool BaseData::is_type(ObjectType type) const 
	{ 
		return (_type == type); 
	} 
	// 数据存储相关函数实现（已排除）
	// inline bool BaseData::is_in_memory() const 
	// { 
	//     return _isInMemory; 
	// }
	// inline void BaseData::set_temp_fold(const std::wstring& tempFold) 
	// {    
	// #ifdef _WIN32 
	//     // 如果路径不存在，则创建;如果路径非法，暂不处理
	//     std::wstring temp(tempFold);
	//     std::vector<std::wstring> paths;
	//     do
	//     {
	//         int ret = ::_wmkdir(temp.c_str());
	//         if (0 == ret || EEXIST == ret)
	//         {
	//             break;
	//         }
	//         paths.push_back(temp);
	//         size_t pos = temp.find_last_of(L"\\");
	//         if (pos == std::wstring::npos)
	//         {
	//             break;
	//         }
	//         temp = temp.substr(0, pos);
	//     }while(!temp.empty());
	//     for (int i = (int)paths.size()-1; i>=0; --i)
	//     {
	//         ::_wmkdir(paths[i].c_str());
	//     }
	//     _tempFold = tempFold; 
	// #else
	//     std::cout << "function: BaseData::set_temp_fold only implemented in windows! Please replace '::_wmkdir' with linux api if you need it in linux" << std::endl;
	// #endif
	// }
	// inline const std::wstring& BaseData::get_temp_flod() 
	// { 
	//     return _tempFold; 
	// }
	// inline const std::wstring BaseData::get_temp_full_name() 
	// {
	//     if (_id < 0)
	//         return std::wstring();
	// #ifdef _WIN32
	//     std::wstring path = _tempFold;
	//     std::wstring name = std::to_wstring((long long)_id);
	//     std::wstring extension = L".tmp";
	//     std::wstring fullName = path + L"\\" + name + extension;
	//     return fullName; 
	// #else
	//     return std::wstring();
	// #endif
	// }

}//namepsace


#endif //ALGORITHM_COMMON_BASE_DATA_H
