/***********************************************
 * 定义无序点云类
 ***********************************************/

#ifndef ALGORITHM_COMMON_CLOUD_H
#define ALGORITHM_COMMON_CLOUD_H

#include "Traits.h"
#include "BaseData.h"
#include "RigidMatrix.h"
// 元数据相关头文件（已排除，但保留注释）
// Property 和 Attribute 用于存储额外的元数据（可选功能）
// Property：存储任意类型的元数据（如字符串、数值、对象等）
// Attribute：存储基础类型的属性数据（如浮点数数组、整数数组等）
// #include "Property.h"
// #include "Attribute.h"
#include <map>
#include <stdint.h>

namespace Algorithm
{
	// 序列化和数据读取相关前向声明（已排除，但保留注释）
	// ReadAble 和 WriteAble 用于序列化/反序列化操作
	// ReadAble：序列化读取接口，用于从流中读取数据
	// WriteAble：序列化写入接口，用于向流中写入数据
	// class ReadAble;   // 序列化读取接口的前向声明
	// class WriteAble;  // 序列化写入接口的前向声明
	// 元数据相关前向声明（已排除，但保留注释）
	// class BaseTypeAttribute;  // Attribute 类的前向声明
	union VertexFlag
	{
		struct
		{
			bool Deleted:	1;
			bool Selected:	1;
			bool Visisted:	1;
			bool Modified:	1;
			bool Boundary:	1;

			///AI识别结果用0，1，2表示，考虑到Flag标志位需要标识是
			///否有AI的情况故设置+1偏移进行储存
			///AIInfo1 | AIInfo2 << 1 == 0 表示不含AI信息
			///AIInfo1 | AIInfo2 << 1 == 1 表示牙齿
			///AIInfo1 | AIInfo2 << 1 == 2 表示牙龈
			bool AIInfo1 : 1;
			bool AIInfo2 : 1;
			bool ReserveForArchie : 1;
		};
		char flags;
		VertexFlag() :flags(0) {}
		//////////////////////////////////////////////////////序列化相关（已排除）
		// void read_archive(ReadAble& is);   // 从序列化流读取 VertexFlag
		// void write_archive(WriteAble& os) const;  // 向序列化流写入 VertexFlag
		
		//统一获取AI值接口 返回值0表示无ai，返回1表示牙齿，返回2表示牙龈，返回3表示其他
		//note： 临时借用 ReserveForArchie = 1 表示备牙，发布需要改为Attribute
		int8_t get_ai_flag()const
		{
			int8_t v1 = AIInfo1 ? 1 : 0;
			int8_t v2 = AIInfo2 ? 1 : 0;
			int8_t ret = v1 + v2 * 2;

			int8_t v3 = ReserveForArchie ? 1 : 0;
			ret += (v3 << 2);
			return ret;
		}

		//统一设置AI值接口 输入值0表示无ai，输入1表示牙齿，输入2表示牙龈，输入3表示其他
		//note： 临时借用 ReserveForArchie 5表示牙齿+备牙，6表示牙龈+备牙
		void set_ai_flag(const unsigned char aiValue)
		{
			AIInfo1 = aiValue & 1;
			AIInfo2 = (aiValue >> 1) & 1;
			ReserveForArchie = (aiValue >> 2) & 1;
		}
	};

	union FaceFlag
	{
		struct
		{
			bool Deleted:	1;
			bool Selected:	1;
			bool Visisted:	1;
			bool Modified:	1;
			bool Boundary:	1;
		};
		char flags;
		FaceFlag() :flags(0) {}
	} ;


	///无序点云类
	class Cloud : public BaseData
	{
	public:
		///////////////////////////////////////////////////////构造函数和析构函数 
		Cloud();
		explicit Cloud(const std::vector<Eigen::Vector3f>& vCoords);
		Cloud(const Cloud& from) = default;
		Cloud(Cloud&& from) NOEXCEPT;//
		virtual ~Cloud();

		//////////////////////////////////////////////////////序列化相关（已排除）
		// 以下函数用于序列化/反序列化 Cloud 对象
		// 序列化：将对象转换为字节流，用于数据持久化、网络传输等
		// 
		// void read_archive(ReadAble& is);   // 从序列化流读取 Cloud 数据
		// void write_archive(WriteAble& os) const;  // 向序列化流写入 Cloud 数据
		//
		// 序列化内容包括：
		//   - BaseData 成员（_type, _id, _isInMemory, _isEncryption）
		//   - 顶点坐标（_vCoords）
		//   - 可选组件：法向量（_vNrvs）、颜色（_vColors）、标志位（_vFlags）
		//   - 元数据：属性（_attribs）、属性（_props）

		//assignment operator
		Cloud& operator=(const Cloud& from) = default;
		Cloud& operator=(Cloud&& from); //
		/////////////////////////////////////////////////////////access and modify
		inline void reset_type() override { _type = ObjectType_CLOUD; }
		inline size_t get_vn() const;
		inline const std::vector<Eigen::Vector3f>& get_vCoords() const;
		inline void get_vCoords(std::vector<Eigen::Vector3f>& vCoords) const;
		inline const Eigen::Vector3f& get_vCoord(size_t id) const;
		inline Eigen::Vector3f& get_vCoord(size_t id);
		inline void set_vCoord(size_t id, const Eigen::Vector3f& vCoord);

		/////////////////////////////////////////////////////////add and delete
		inline virtual void reserve_vn(size_t num);
		virtual void resize_vn(size_t num); 
		virtual void shrink_to_fit_vn();
		
		///调用该函数，顶点的备选状态会全部关闭
		inline virtual void set_vCoords(const std::vector<Eigen::Vector3f>& vCoords);
		inline virtual void set_vCoords(std::vector<Eigen::Vector3f>&& vCoords);
		virtual size_t add_vCoord(const Eigen::Vector3f& vCoord);

		//////////////////////////////////////////////////////////可选组件
		inline void enable_vColor();
		inline void disable_vColor();
		inline bool is_enable_vColor() const;
		inline const std::vector<Eigen::Vector3f>& get_vColors() const;
		inline void get_vColors(std::vector<Eigen::Vector3f>& vColors) const;
		inline const Eigen::Vector3f& get_vColor(size_t id) const;
		inline Eigen::Vector3f& get_vColor(size_t id);
		inline void set_vColor(size_t id, const Eigen::Vector3f& vColor);
		inline RetVal set_vColors(const std::vector<Eigen::Vector3f>& vColors);
		inline RetVal set_vColors(std::vector<Eigen::Vector3f>&& vColors);

		inline void enable_vNormal();
		inline void disable_vNormal();
		inline bool is_enable_vNormal() const;
		inline const std::vector<Eigen::Vector3f>& get_vNrvs() const;
		inline std::vector<Eigen::Vector3f>& get_vNrvs();
		inline void get_vNrvs(std::vector<Eigen::Vector3f>& vNrvs) const;
		inline const Eigen::Vector3f& get_vNrv(size_t id) const;
		inline Eigen::Vector3f& get_vNrv(size_t id);
		inline void set_vNrv(size_t id, const Eigen::Vector3f& vNrv);
		inline RetVal set_vNrvs(const std::vector<Eigen::Vector3f>& vNrvs);
		inline RetVal set_vNrvs(std::vector<Eigen::Vector3f>&& vNrvs);

		inline void enable_vFlag();
		inline void disable_vFlag();
		inline bool is_enable_vFlag() const;
		inline const std::vector<VertexFlag>& get_vFlags() const;
		inline void get_vFlags(std::vector<VertexFlag>& vFlags) const;
		inline const VertexFlag& get_vFlag(size_t id) const;
		inline VertexFlag& get_vFlag(size_t id);
		inline void set_vFlag(size_t id, const VertexFlag& vFlag);
		inline RetVal set_vFlags(const std::vector<VertexFlag>& vFlags);
		inline RetVal set_vFlags(std::vector<VertexFlag>&& vFlags);

		///enable_vFlag后vDeleted才有效. 如果disable_vFlag,则返回false
		inline bool get_vDeleted(size_t id) const;
		///enable_vFlag后vDeleted才有效
		inline void set_vDeleted(size_t id, bool flag);

		/////////////////////////////////////////////////////////////////硬盘与内存数据交换（数据存储相关，已排除）
		// 以下函数用于实现内存与硬盘之间的数据交换（swap机制）
		// 
		// virtual int swap_out_data();  // 把数据保存在硬盘
		// virtual int swap_in_data();   // 把数据从硬盘读进来

		///////////////////////////////////////////////////////////////////内存管理
		///清空内存
		virtual void clear();
		///把删除的数据空间释放出来
		virtual void squeeze(bool disable_flag = true);
		// 根据当前点删除状态紧缩 *点*ID对应vector，需要在squeeze前调用
		// 如果cloud没有vFlag，则不会对vector做任何操作
		template<typename T>
		void squeeze_vector(std::vector<T>& vec) const;

		////////////////////////////////////////////////////////////////////operator
        
        ///获取模型包围盒
        virtual void get_boundBox(Eigen::Vector3f& boxMin, Eigen::Vector3f& boxMax) const;
		///模型经过一个刚体变换
		virtual void rigid_transformation(const RigidMatrix& mat);

		///验证数据是否合法
		virtual bool is_legal() const;
		///修补不合法数据
		virtual void repair_illegal();

		//////////////////////////////////////////////////////Property 和 Attribute（元数据功能，已排除）
		// 以下函数用于存储和管理点云的元数据
		// Property：存储任意类型的元数据（如字符串、数值、对象等），用于点云级别的信息
		// Attribute：存储基础类型的属性数据（如浮点数数组、整数数组等），用于点级别的批量数据
		// 
		// 使用示例：
		//   cloud.get_property_by_name("name").set_data(std::string("点云名称"));
		//   BaseTypeAttribute& weights = cloud.get_attribute_by_name("weights");
		//   weights.reset(BaseTypeAttribute::FLOAT, 1, cloud.get_vn());
		//
		// Property& get_property();
		// const Property& get_property() const;
		// const std::map<std::string, Property>& get_props() const;
		// Property& get_property_by_name(std::string propertyName);
		// const Property& get_property_by_name(std::string propertyName) const;
		// void remove_property(std::string propertyName);
		//
		// bool has_attribute(std::string attributeName) const;
		// BaseTypeAttribute& get_attribute_by_name(std::string attributeName);
		// const BaseTypeAttribute& get_attribute_by_name(std::string attributeName) const;
		// const std::map<std::string, BaseTypeAttribute>& get_attribs() const;
		// void remove_attribute(std::string attributeName);

		virtual std::string print_self(char line_end = '\n') const;

	protected:
		std::vector<Eigen::Vector3f> _vCoords; ///< 顶点的坐标
		

		//可选组件
		bool _hasVNrv;
		std::vector<Eigen::Vector3f> _vNrvs;   ///< 顶点的法向量
		bool _hasVColor;
		std::vector<Eigen::Vector3f> _vColors;  ///< 顶点的颜色, 取值范围：0--1.0
		bool _hasVFlag;
		std::vector<VertexFlag> _vFlags;        ///< 顶点标志位

		// 元数据相关成员变量（已排除，但保留注释）
		// std::map<std::string, BaseTypeAttribute> _attribs;  ///< 属性字典，存储基础类型数组数据
		// std::map<std::string, Property> _props;              ///< 属性字典，存储任意类型元数据
	};


	//////////////////////////////////////////////////////标志点编辑相关函数（已排除）
	// 以下函数用于标志点的编辑、删除追踪等功能
	// 这些函数通过 Attribute 机制存储额外的标志点数据（delete_flag、ref_id、edit_idx）
	// 
	// 使用场景：
	//   - 标志点的删除状态追踪
	//   - 标志点的序号管理
	//   - 编辑历史记录（记录点在哪次编辑中被删除）
	//
	// 注意：这些功能通常通过 Cloud 的 Attribute 机制实现，存储为额外的属性数据
	// 如果不需要标志点编辑功能，可以注释掉以下函数
	//
	/**--------------------- start 标点被编辑删除flag存放位置（已排除） -----------------------------**/
	// 为标志点增加delete_flag（提供编辑使用）。如果之前没有开启，默认为0（没有删除）。如果已经存在则不该变值。
	// 注意，调用Cloud::resize_vn后，增加的新数据初始值是未定义的。
	//  void Cloud_enable_ref_delete_flag(Cloud& c);
	// 获取delete_flag首指针，如果没有enable或者没有点，则返回nullptr。长度与Cloud::get_vn()一样。
	// 非0表示没有删除，1表示已删除。其他值备用。
	//  const uint8_t* Cloud_get_ref_delete_flag(const Cloud& c);
	//  uint8_t* Cloud_get_ref_delete_flag(Cloud& c);
	// 关闭delete_flag属性
	//  void Cloud_disable_ref_delete_flag(Cloud& c);
	//
	// 设置标点的序号
	//  bool Cloud_set_ref_id(Cloud& c, const int32_t* data);
	//  const int32_t* Cloud_get_ref_id_flag(const Cloud& c);
	//  void Cloud_clear_ref_id(Cloud& c);
	//
	// 设置点在第几次编辑被删除，注意，需要从0开始，不要设置成负数。不需要连续，只需要保证不同次编辑使用不同编辑id即可
	//  bool Cloud_set_edit_idx(Cloud& c, const int32_t* data);
	//  const int32_t* Cloud_get_edit_idx(const Cloud& c);
	//  void Cloud_clear_edit_idx(Cloud& c);
	/**--------------------- end 标点被编辑删除flag存放位置（已排除） -----------------------------**/

	/////////////////////////////////////////////////////////acess and modify
	inline size_t Cloud::get_vn() const
	{
		return _vCoords.size();
	}
	inline const std::vector<Eigen::Vector3f>& Cloud::get_vCoords() const
	{
		return _vCoords;
	}
	inline void Cloud::get_vCoords(std::vector<Eigen::Vector3f>& vCoords) const
	{
		vCoords = _vCoords;
	}
	inline const Eigen::Vector3f& Cloud::get_vCoord(size_t id) const
	{
		Ad_Ensure(get_vn() > id);
		return _vCoords[id];
	}
	inline Eigen::Vector3f& Cloud::get_vCoord(size_t id)
	{
		Ad_Ensure(get_vn() > id);
		return _vCoords[id];
	}
	inline void Cloud::set_vCoord(size_t id, const Eigen::Vector3f& vCoord)
	{
		Ad_Ensure(get_vn() > id);
		_vCoords[id] = vCoord;
	}

	/////////////////////////////////////////////////////////add and delete
	inline void Cloud::reserve_vn(size_t num)
	{
		_vCoords.reserve(num);
		if(is_enable_vNormal()) _vNrvs.reserve(num);
		if(is_enable_vColor()) _vColors.reserve(num);
		if(is_enable_vFlag()) _vFlags.reserve(num);
	}

	inline void Cloud::set_vCoords(const std::vector<Eigen::Vector3f>& vCoords)
	{
		_vCoords = vCoords;
		disable_vNormal();
		disable_vColor();
		disable_vFlag();
	}


	inline void Cloud::set_vCoords(std::vector<Eigen::Vector3f>&& vCoords)
	{
		_vCoords = std::move(vCoords);
		disable_vNormal();
		disable_vColor();
		disable_vFlag();
	}

	//////////////////////////////////////////////////////////可选组件
	inline void Cloud::enable_vColor()
	{
		if(!is_enable_vColor())
		{
			_hasVColor = true;
			_vColors.resize(get_vn());
		}
	}
	inline void Cloud::disable_vColor()
	{
		if(is_enable_vColor())
		{
			_hasVColor = false;
			std::vector<Eigen::Vector3f>().swap(_vColors);
		}
	}
	inline bool Cloud::is_enable_vColor() const
	{
		return _hasVColor;
	}
	inline const std::vector<Eigen::Vector3f>& Cloud::get_vColors() const
	{
		return _vColors;
	}
	inline void Cloud::get_vColors(std::vector<Eigen::Vector3f>& vColors) const
	{
		vColors = _vColors;
	}
	inline const Eigen::Vector3f& Cloud::get_vColor(size_t id) const
	{
		Ad_Ensure(_vColors.size() > id);
		return _vColors[id];
	}
	inline Eigen::Vector3f& Cloud::get_vColor(size_t id)
	{
		Ad_Ensure(_vColors.size() > id);
		return _vColors[id];
	}
	inline void Cloud::set_vColor(size_t id, const Eigen::Vector3f& vColor)
	{
		Ad_Ensure(_vColors.size() > id);
		_vColors[id] = vColor;
	}

	inline RetVal Cloud::set_vColors(const std::vector<Eigen::Vector3f>& vColors)
	{
		if (vColors.size() == _vCoords.size())
		{
			_hasVColor = true;
			_vColors = vColors;
			return RetVal_OK;
		}
		return RetVal_ILLEGAL_INPUT;
	}

	inline RetVal Cloud::set_vColors(std::vector<Eigen::Vector3f>&& vColors)
	{
		if (vColors.size() == _vCoords.size())
		{
			_hasVColor = true;
			_vColors = std::move(vColors);
			return RetVal_OK;
		}
		return RetVal_ILLEGAL_INPUT;
	}

	inline void Cloud::enable_vNormal()
	{
		if(!is_enable_vNormal())
		{
			_hasVNrv = true;
			_vNrvs.resize(get_vn());
		}
	}
	inline void Cloud::disable_vNormal()
	{
		if(is_enable_vNormal())
		{
			_hasVNrv = false;
			std::vector<Eigen::Vector3f>().swap(_vNrvs);
		}
	}
	inline bool Cloud::is_enable_vNormal() const
	{
		return _hasVNrv;
	}
	inline const std::vector<Eigen::Vector3f>& Cloud::get_vNrvs() const
	{
		return _vNrvs;
	}
	inline std::vector<Eigen::Vector3f>& Cloud::get_vNrvs()
	{
		return _vNrvs;
	}

	inline void Cloud::get_vNrvs(std::vector<Eigen::Vector3f>& vNrvs) const
	{
		vNrvs = _vNrvs;
	}
	inline const Eigen::Vector3f& Cloud::get_vNrv(size_t id) const
	{
		Ad_Ensure(_vNrvs.size() > id);
		return _vNrvs[id];
	}
	inline Eigen::Vector3f& Cloud::get_vNrv(size_t id)
	{
		Ad_Ensure(_vNrvs.size() > id);
		return _vNrvs[id];
	}
	inline void Cloud::set_vNrv(size_t id, const Eigen::Vector3f& vNrv)
	{
		Ad_Ensure(_vNrvs.size() > id);
		_vNrvs[id] = vNrv;
	}
	inline RetVal Cloud::set_vNrvs(const std::vector<Eigen::Vector3f>& vNrvs)
	{
		if (vNrvs.size() == _vCoords.size()) {
			_hasVNrv = true;
			_vNrvs = vNrvs;
			return RetVal_OK;
		}
		return RetVal_ILLEGAL_INPUT;
	}
	inline RetVal Cloud::set_vNrvs(std::vector<Eigen::Vector3f>&& vNrvs)
	{
		if (vNrvs.size() == _vCoords.size()) {
			_hasVNrv = true;
			_vNrvs = std::move(vNrvs);
			return RetVal_OK;
		}
		return RetVal_ILLEGAL_INPUT;
	}


	inline void Cloud::enable_vFlag()
	{
		if(!is_enable_vFlag())
		{
			_hasVFlag = true;
			_vFlags.resize(get_vn(), VertexFlag());
		}
	}
	inline void Cloud::disable_vFlag()
	{
		if(is_enable_vFlag())
		{
			_hasVFlag = false;
			std::vector<VertexFlag>().swap(_vFlags);
		}
	}
	inline bool Cloud::is_enable_vFlag() const
	{
		return _hasVFlag;
	}
	inline const std::vector<VertexFlag>& Cloud::get_vFlags() const
	{
		return _vFlags;
	}
	inline void Cloud::get_vFlags(std::vector<VertexFlag>& vFlags) const
	{
		vFlags = _vFlags;
	}
	inline const VertexFlag& Cloud::get_vFlag(size_t id) const
	{
		Ad_Ensure(_vFlags.size() > id);
		return _vFlags[id];
	}
	inline VertexFlag& Cloud::get_vFlag(size_t id)
	{
		Ad_Ensure(_vFlags.size() > id);
		return _vFlags[id];
	}
	inline void Cloud::set_vFlag(size_t id, const VertexFlag& vFlag)
	{
		Ad_Ensure(_vFlags.size() > id);
		_vFlags[id] = vFlag;
	}
	inline RetVal Cloud::set_vFlags(const std::vector<VertexFlag>& vFlags)
	{
		if (vFlags.size() == _vCoords.size()) {
			_hasVFlag = true;
			_vFlags = vFlags;
			return RetVal_OK;
		}
		return RetVal_ILLEGAL_INPUT;
	}
	inline RetVal Cloud::set_vFlags(std::vector<VertexFlag>&& vFlags)
	{
		if (vFlags.size() == _vCoords.size()) {
			_hasVFlag = true;
			_vFlags = std::move(vFlags);
			return RetVal_OK;
		}
		return RetVal_ILLEGAL_INPUT;
	}


	inline bool Cloud::get_vDeleted(size_t id) const
	{
		if(!_hasVFlag) return false;
		Ad_Ensure(_vFlags.size() > id);
		return _vFlags[id].Deleted;
	}
	inline void Cloud::set_vDeleted(size_t id, bool flag)
	{
		Ad_Ensure(_vFlags.size() > id);
		_vFlags[id].Deleted = flag;
	}


	template<typename T>
	void Cloud::squeeze_vector(std::vector<T>& vec) const
	{
		size_t v_num = vec.size();
		if (!is_enable_vFlag() || v_num != _vFlags.size()) return;
		int begin = 0, end = _vFlags.size() - 1;
		for (; begin <= end;)
		{
			for (; begin <= end && !get_vDeleted(begin); ++begin);
			for (; begin <= end && get_vDeleted(end); --end);
			if (end > begin)
			{
				vec[begin] = vec[end];
				++begin;
				--end;
			}
		}
		vec.resize(end + 1);
	}


}//namespace


#endif //ALGORITHM_COMMON_CLOUD_H
