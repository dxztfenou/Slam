/***********************************************
 * 定义有序点云类
 ***********************************************/

#ifndef ALGORITHM_COMMON_RANGE_DATA_H
#define ALGORITHM_COMMON_RANGE_DATA_H

#include "Traits.h"
#include "Cloud.h"
#include "GetSet.h"
#include <stdint.h> 
	namespace Algorithm
	{
		class PointImage;
		class UVSearch;
		///标志点的数据类型
		// 序列化相关前向声明（已排除，但保留注释）
		// class ReadAble;
		// class WriteAble;
	
	class RefPtsData
	{
	public:
		// for cross platform
		//////////////////////////////////////////////////////序列化相关（已排除）
		// 以下函数用于序列化/反序列化单个参考点
		// void read_archive(ReadAble& is);
		// void write_archive(WriteAble& os) const;
		
		Eigen::Vector3d coord; ///< 标志点的坐标
		Eigen::Vector3d nrv;   ///< 标志点的法向量
		int32_t corrId = -1;           ///< 标志点的id，相同id的标志点为对应点
		float weight = 1.f;        ///< 标志点的可信权重，范围(0, 1]
		float radius = 0.f;        ///< 标志点半径
	};


	// LOD (Level of Detail，多细节层次) 类型定义（序列化相关，已排除，但保留注释）
	// 用途：用于存储和读取不同采样率的数据，支持多层次细节管理
	//   - level2_sample3: 第2层，采样率3（更稀疏的数据）
	//   - level3_sample2: 第3层，采样率2（更密集的数据）
	// 该枚举原本用于 LOD IO 功能（write_file_header, read_file_header, write_level_header 等），
	// 但这些函数已随序列化功能一起被排除，因此该枚举当前未被使用
	// enum class LODType : int
	// {
	// 	level2_sample3 = 0,
	// 	level3_sample2 = 1
	// };

	//!@ 文件流信息，用于局部修改（序列化相关，已排除，但保留注释）
	// struct RangeDataArchiveInfo
	// {
	// 	char version_major, version_minor; //!< 版本号
	// 	unsigned long long sample_start_pos, full_start_pos, full_end; //!< 完整数据起始位置
	// 	unsigned long long s_ref_pos, //!< 采样数据标志点位置
	// 		s_rt_pos,  //!< 采样数据RT位置
	// 		f_ref_pos, //!< 完整数据标志点位置
	// 		f_rt_pos; //!< 完整数据RT位置
	// };

	/** \brief 定义有序点云类
	 *  \note  保存的所有信息都是基于局部坐标系。保存的RigidMatrix是局部到全局的刚体变换
	 *          在局部坐标系中主相机的位置(0, 0, 0), 朝向(0, 0, 1)
	 *
	 *         ----------> x,v
	 *         |
	 *         |
	 *        \|/ y,u     Z轴朝向里边
	 */
	class RangeData : public Cloud
	{
	public:
		///图像的UV坐标
		class UVCoord
		{
		public:
			UVCoord() : u(0), v(0) {}
			UVCoord(int uu, int vv) :u(uu), v(vv) {}
			int u;   ///< 行坐标  y 范围 [0,height]或 [0, row]
			int v;   ///< 列坐标  x 范围 [0,width] 或 [0, col]
		};

		/////////////////////////////////////////构造函数和析构函数
		RangeData();
		RangeData(const RangeData& from) = default;
		RangeData(RangeData&& from) NOEXCEPT;//! @todo use =default after vs2015
		virtual ~RangeData() = default;

		//assignment operator
		RangeData& operator=(const RangeData& from) = default;
		RangeData& operator=(RangeData&& from);//! @todo use =default after vs2015

		/////////////////////////////////////////////////acess and modify
		inline void reset_type() override { _type = ObjectType_RANGEDATA; }
		///0表示该cell无效，否则表示该cell有效
		void build_cellFlag(const Eigen::MatrixXi& map);//!< 初始化cell Flag

		adVectorGetSetMacro(_vUV, UVCoord);
		adVectorGetSetMacro(_cellFlag, char);
		adGetSetMacro(_meadistance, double);
		adGetSetMacro(_sampleDist, int);
		adGetSetMacro(_cameraDir, Eigen::Vector3d);
		adGetSetMacro(_refPts, std::vector<RefPtsData>);
		adGetSetMacro(_rigidMatrix, RigidMatrix);
		adGetSetMacro(_host_camera_matrix, RigidMatrix);
		adGetSetMacro(_slave_camera_matrix, RigidMatrix);
		adVectorGetSetMacroWithFlag(_FNrv, Eigen::Vector3f, _hasFNrv);

		///获得顶点的全局坐标
		inline void get_global_vCoords(std::vector<Eigen::Vector3f>& vCoords) const;
		inline Eigen::Vector3f get_global_vCoord(size_t id) const;
		inline void get_global_vCoord(size_t id, Eigen::Vector3f& vCoord) const;

		/////////////////////////////////////////////////////////////add and delete
		inline virtual void reserve_vn(size_t num);
		inline virtual void resize_vn(size_t num);

		///调用该函数，备选状态全部关闭，重置cellFlag和UV
		inline virtual void set_vCoords(const std::vector<Eigen::Vector3f>& vCoords);
		inline virtual void set_vCoords(std::vector<Eigen::Vector3f>&& vCoords);
		inline virtual size_t add_vCoord(const Eigen::Vector3f& vCoord);

		///调用该函数，备选状态全部关闭，重置cellFlag
		inline void set_vCoords_and_vUVs(const std::vector<Eigen::Vector3f>& vCoords,
			const std::vector<UVCoord>& vUVs);
		inline size_t add_vCoord_and_vUV(const Eigen::Vector3f& vCoord, const UVCoord& vUV);


		////////////////////////////////////////////height width
		inline void set_size(int h, int w);
		inline int get_height() const;
		inline int get_width() const;

		/////////////////////////////////////////////refPts
		inline bool is_has_refPts() const;

		/////////////////////////////////////////////////////////////////可选组件
		inline void enable_FNormal();
		inline void disable_FNormal();
		inline bool is_enable_FNormal() const;

		///获得cell的全局法向量
		inline void get_global_FNrv(std::vector<Eigen::Vector3f>& FNrvs) const;
		inline Eigen::Vector3f get_global_FNrv(size_t id) const;
		inline void get_global_FNrv(size_t id, Eigen::Vector3f& FNrv) const;

		///点的全局法向量
		inline void get_global_vNrv(std::vector<Eigen::Vector3f>& vNrvs) const;
		inline Eigen::Vector3f get_global_vNrv(size_t id) const;
		inline void get_global_vNrv(size_t id, Eigen::Vector3f& vNrv) const;

		//相机内参
		inline void set_camera_param(double fx, double fy, double cx, double cy) { _fx = fx; _fy = fy; _cx = cx; _cy = cy; }
		inline void get_camera_param(double& fx, double& fy, double& cx, double& cy) const { fx = _fx; fy = _fy; cx = _cx; cy = _cy; }

		/////////////////////////////////////////////////////////////////硬盘与内存数据交换（数据存储相关，已排除）
		// 以下函数用于实现内存与硬盘之间的数据交换（swap机制）
		// int swap_out_data() override;
		// int swap_in_data() override;

		///////////////////////////////////////////////////////////////////内存管理
		///清空内存
		virtual void clear();
		///把删除的数据空间释放出来
		virtual void squeeze(bool disable_flag = true);
		void shrink_to_fit();
		void get_squeeze_map(std::vector<int>& res);
		///////////////////////////////////////////////////////////////////operator
		///删除孤立点，删除点的数据空间需要手动释放
		void delete_isolate_vertices(const Eigen::MatrixXi& map);

		///获取模型包围盒
		inline void get_global_boundBox(Eigen::Vector3f& boxMin, Eigen::Vector3f& boxMax) const;

		/** \brief 创建像素点到顶点的索引关系，
		*  \note map(i, j) = k, 代表像素(i,j)对应第k个点。
		*        map(i, j) = -1, 代表像素(i,j)没有对应点
		*        map.size() = height, width;
		*/
		void create_vertices_index_map(Eigen::MatrixXi& map) const;

		/*!
		 * @fn	void RangeData::create_cell_pids(const Eigen::MatrixXi& uv_map, Eigen::MatrixXi& cid) const;
		 * @brief	创建cell各点Id索引, 每列存储一个cell中另外3个顶点，逆时针存储.
		 * @param [in]	  	uv_map	uv到id的映射
		 * @param [out]	cid   	各cell.
		 */
		void create_cell_pids(const Eigen::MatrixXi& uv_map, Eigen::MatrixXi& cid) const;

		/// 删除顶点，和相邻cell 
		void delete_vertex_and_cell(int id, const Eigen::MatrixXi& map);
		void delete_vertex_and_cell_ex(int id, const UVSearch* uv);

		/** \brief 有序网格转化成四边形网格
		*  \param[in]   map        像素到顶点的索引关系
		*  \param[out]  facePtIdx  facePtIdx[i][j] = k 代表第i个四边形的第j个顶点的id是k
		*/
		void convert_to_quad(const Eigen::MatrixXi& map, std::vector<Eigen::Vector4i>& facePtIdx) const;

		//! @brief 轮换为四边形，保留vid顺序， cell为空时，id[0] == -1
		void convert_to_quad_reserve(const Eigen::MatrixXi& map, std::vector<Eigen::Vector4i>& facePtIdx) const;

		///更新点的法向量
		void update_VNrv(const Eigen::MatrixXi& map);

		///得到点的法向量
		void compute_VNrv(const Eigen::MatrixXi& map, std::vector<Eigen::Vector3f>& vNrvs) const;

		///更新面的法向量
		void update_FNrv(const Eigen::MatrixXi& map);

		///得到面的法向量
		void compute_FNrv(const Eigen::MatrixXi& map, std::vector<Eigen::Vector3f>& FNrvs) const;

		///模型经过一个刚体变换
		virtual void rigid_transformation(const RigidMatrix& mat);

		///验证数据是否合法. UNDO:_refPts中的nrv和weight没有检查
		virtual bool is_legal() const;

		///修补不合法数据. UNDO: _refPts没有检查
		virtual void repair_illegal();

		///根据主从相机参数，计算从相机相对于主相机的位置
		Eigen::Vector3f      get_slave_carama_position() const;

		///为保持读写数据一致

		///计算重心
		virtual Eigen::Vector3f get_barycenter() const;

		virtual std::string print_self(char line_end = '\n') const;

		//! @brief 检查当前数据结构是否合法
		virtual RetVal self_valid_check() const;
	public:
		void delete_isolate_vertices_ex(const UVSearch* uv, const Eigen::MatrixXi* cell);

		void update_VNrv_ex(const UVSearch* uv, const Eigen::MatrixXi* cell);

		///得到点的法向量
		void compute_VNrv_ex(const UVSearch* uv, const Eigen::MatrixXi* cell, std::vector<Eigen::Vector3f>& vNrvs) const;

		///更新面的法向量
		void update_FNrv_ex(const UVSearch* uv, const Eigen::MatrixXi* cell);

		///得到面的法向量
		void compute_FNrv_ex(const UVSearch* uv, const Eigen::MatrixXi* cell, std::vector<Eigen::Vector3f>& FNrvs) const;

	public:
		//////////////////////////////////////////////////////序列化相关（已排除）
		// 以下函数用于读写 RangeData 的二进制/Archive 数据
		// virtual void read_archive(ReadAble& is);
		// virtual void write_archive(WriteAble& os) const;
		// static void get_archive_version(ReadAble& is, char& major, char& minor);
		// static void get_archive_info(ReadAble& is, RangeDataArchiveInfo& info);
		// void write_archive_plain(WriteAble& os, unsigned long long& ref_pos, unsigned long long& rt_pos) const;
		// void read_archive_plain(ReadAble& is);
		// void read_archive_v43(ReadAble& is, int sample_level = 0);
		// void set_write_full(bool v);

	protected:
		// int read_archive_full(ReadAble& is);
		// bool write_archive_full(WriteAble& os) const;
		// int swap_in_data_old();
		// void read_archive_v30(ReadAble& is);
		// void read_archive_v40(ReadAble& is, int sample_level = 0);
		// void read_archive_v41(ReadAble& is, int sample_level = 0);
		// void read_archive_v42(ReadAble& is, int sample_level = 0);
		// void read_archive_plain_v40(ReadAble& is);
		// void read_archive_plain_v41(ReadAble& is);
		// void read_archive_plain_v42(ReadAble& is);

	public:// LOD IO（序列化相关，已排除）
		// int write_file_header(std::ostream& ofs, LODType lod = LODType::level2_sample3) const;
		// int write_file_data(std::ostream& ofs) const;
		// int read_file_header(std::istream& ofs);
		// int read_file_data(std::istream& ofs);
		// int write_level_header(std::ostream& ofs, LODType lod, size_t level) const;
		// int read_level_header(std::istream& ofs);


	protected:
		int _height;     ///<  相机的长分辨率
		int _width;      ///<  相机的宽分辨率
		std::vector<UVCoord> _vUVs;            ///< 点在图片坐标系下的坐标(矫正前)
		std::vector<char> _cellFlags;       ///< 即以{(u,v)(u+1,v)(u+1,v+1)(u,v+1)}组成的面的标志位。1为有效，0为无效   
		RigidMatrix _rigidMatrix;                       ///< 该点云的刚体变换
		std::vector<RefPtsData> _refPts;        ///< 标志点的信息。标志点的位置和是在局部坐标系下

		RigidMatrix  _host_camera_matrix;      ///<主相机矩阵。标定板坐标系转化到主相机坐标系的矩阵
		RigidMatrix  _slave_camera_matrix;     ///<从相机矩阵。标定板坐标系转化到从相机坐标系的矩阵

		//可选属性
		bool _hasFNrv;
		std::vector<Eigen::Vector3f> _FNrvs;     ///< 面片的法向量


		//########################################为保持读写数据一致
		Eigen::Vector3d  _cameraDir;         ///<主相机朝向
		double           _meadistance;           ///<模型平均点距
		int _sampleDist; //!< 当前数据相对于最原始数据的sample比例

		//相机内参， 用于类型转换
		double _fx, _fy, _cx, _cy;
	};

	/////////////////////////////////////////////////acess and modify
	inline void RangeData::get_global_vCoords(std::vector<Eigen::Vector3f>& vCoords) const
	{
		vCoords.resize(get_vn());
		for (size_t i = 0; i < get_vn(); ++i)
		{
			vCoords[i] = _rigidMatrix * _vCoords[i];
		}
	}
	inline Eigen::Vector3f RangeData::get_global_vCoord(size_t id) const
	{
		Ad_Ensure(get_vn() > id);
		return _rigidMatrix * _vCoords[id];
	}
	inline void RangeData::get_global_vCoord(size_t id, Eigen::Vector3f& vCoord) const
	{
		Ad_Ensure(get_vn() > id);
		vCoord = _rigidMatrix * _vCoords[id];
	}

	/////////////////////////////////////////////////////////////add and delete
	inline void RangeData::reserve_vn(size_t num)
	{
		_cellFlags.reserve(num);
		_vUVs.reserve(num);
		Cloud::reserve_vn(num);
		if (is_enable_FNormal()) _FNrvs.reserve(num);
	}
	inline void RangeData::resize_vn(size_t num)
	{
		_cellFlags.resize(num);
		_vUVs.resize(num);
		if (is_enable_FNormal()) _FNrvs.resize(num);
		Cloud::resize_vn(num);
	}

	inline void RangeData::set_vCoords(const std::vector<Eigen::Vector3f>& vCoords)
	{
		Cloud::set_vCoords(vCoords);
		_cellFlags.resize(get_vn());
		_vUVs.resize(get_vn());
		disable_FNormal();
	}
	inline void RangeData::set_vCoords(std::vector<Eigen::Vector3f>&& vCoords)
	{
		Cloud::set_vCoords(std::forward<std::vector<Eigen::Vector3f> >(vCoords));
		_cellFlags.resize(get_vn());
		_vUVs.resize(get_vn());
		disable_FNormal();
	}


	inline size_t RangeData::add_vCoord(const Eigen::Vector3f& vCoord)
	{
		size_t id = Cloud::add_vCoord(vCoord);
		_cellFlags.push_back(0);
		_vUVs.push_back(UVCoord(0, 0));
		if (is_enable_FNormal())_FNrvs.push_back(Eigen::Vector3f(0, 0, -1));
		return id;
	}

	inline void RangeData::set_vCoords_and_vUVs(const std::vector<Eigen::Vector3f>& vCoords,
		const std::vector<UVCoord>& vUVs)
	{
		assert(vUVs.size() == vCoords.size());
		Cloud::set_vCoords(vCoords);
		_vUVs = vUVs;
		_cellFlags.resize(get_vn());
		disable_FNormal();
	}
	inline size_t RangeData::add_vCoord_and_vUV(const Eigen::Vector3f& vCoord, const UVCoord& vUV)
	{
		size_t id = Cloud::add_vCoord(vCoord);
		_vUVs.push_back(vUV);
		_cellFlags.push_back(0);
		if (is_enable_FNormal())_FNrvs.push_back(Eigen::Vector3f(0, 0, -1));
		return id;
	}

	////////////////////////////////////////////height width
	inline void RangeData::set_size(int h, int w)
	{
		Ad_Ensure(h > 0 && w > 0);
		_height = h;
		_width = w;
	}
	inline int RangeData::get_height() const
	{
		return _height;
	}
	inline int RangeData::get_width() const
	{
		return _width;
	}

	inline bool RangeData::is_has_refPts() const
	{
		return _refPts.size() != 0;
	}
	//////////////////////////////////////////////////////////////////////可选组件
	inline void RangeData::enable_FNormal()
	{
		if (!is_enable_FNormal())
		{
			_hasFNrv = true;
			_FNrvs.resize(get_vn());
		}
	}
	inline void RangeData::disable_FNormal()
	{
		if (is_enable_FNormal())
		{
			_hasFNrv = false;
			std::vector<Eigen::Vector3f>().swap(_FNrvs);
		}
	}
	inline bool RangeData::is_enable_FNormal() const
	{
		return _hasFNrv;
	}

	inline void RangeData::get_global_FNrv(std::vector<Eigen::Vector3f>& FNrvs) const
	{
		FNrvs.resize(_FNrvs.size());
		for (int i = 0; i < FNrvs.size(); ++i) FNrvs[i] = _rigidMatrix.transform_normal(_FNrvs[i]);
	}

	inline Eigen::Vector3f RangeData::get_global_FNrv(size_t id) const
	{
		Ad_Ensure(_FNrvs.size() > id);
		return _rigidMatrix.transform_normal(_FNrvs[id]);
	}

	inline void RangeData::get_global_FNrv(size_t id, Eigen::Vector3f& FNrv) const
	{
		Ad_Ensure(_FNrvs.size() > id);
		FNrv = _rigidMatrix.transform_normal(_FNrvs[id]);
	}

	inline void RangeData::get_global_vNrv(std::vector<Eigen::Vector3f>& vNrvs) const
	{
		vNrvs.resize(_vNrvs.size());
		for (int i = 0; i < vNrvs.size(); ++i) vNrvs[i] = _rigidMatrix.transform_normal(_vNrvs[i]);
	}

	inline Eigen::Vector3f RangeData::get_global_vNrv(size_t id) const
	{
		Ad_Ensure(_vNrvs.size() > id);
		return _rigidMatrix.transform_normal(_vNrvs[id]);
	}

	inline void RangeData::get_global_vNrv(size_t id, Eigen::Vector3f& vNrv) const
	{
		Ad_Ensure(_vNrvs.size() > id);
		vNrv = _rigidMatrix.transform_normal(_vNrvs[id]);
	}

	inline void RangeData::get_global_boundBox(Eigen::Vector3f& gBoxMin, Eigen::Vector3f& gBoxMax) const
	{
		gBoxMin.setZero();
		gBoxMax.setZero();

		uint ii = 0;
		uint vn = (uint)_vCoords.size();
		std::vector<Eigen::Vector3f> gCoords(vn);
		get_global_vCoords(gCoords);


		// 寻找第一个点
		for (ii = 0; ii < vn; ii++)
		{
			if (!_vFlags.empty() && _vFlags[ii].Deleted)
			{
				continue;
			}

			gBoxMin = gBoxMax = gCoords[ii];
			break;
		}

		for (; ii < vn; ii++)
		{
			if (!_vFlags.empty() && _vFlags[ii].Deleted)
			{
				continue;
			}

			for (int k = 0; k < 3; k++)
			{
				if (gCoords[ii][k] > gBoxMax[k])
				{
					gBoxMax[k] = gCoords[ii][k];
				}

				if (gCoords[ii][k] < gBoxMin[k])
				{
					gBoxMin[k] = gCoords[ii][k];
				}

			}//end k
		}//end ii
	}

	//只合并坐标，法向，uv
	int join_RangeData(std::vector<const RangeData*> inRges, RangeData& rge);

	class RangeImage;
	int PointImage_convert_to_RangeData(const PointImage& i, RangeData& rge);

	int RangeImage_convert_to_RangeData(const RangeImage& i, RangeData& rge);

}//namespace


#endif //ALGORITHM_COMMON_RANGE_DATA_H
