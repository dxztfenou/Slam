#ifndef ALGORITHM_CUBIC_CONTAINER_H
#define ALGORITHM_CUBIC_CONTAINER_H

#include <stdint.h>

	// 错误定义
	enum class CubinContainerError_e
	{
		SUCCESS = 0
		,LIMIT_SIZE_REACHED		//< 达到限制的内存
		,NOT_ENOUGH_MEMORY		//< 内存不足
		,ILLEGAL_INPUT			//< 输入不对
	};

	struct CubinIndex_t
	{
		CubinIndex_t(){}
		CubinIndex_t(uint64_t id1, uint64_t id2, uint64_t id3) :id1(id1), id2(id2), id3(id3){}
		uint64_t id1 = 0;
		uint64_t id2 = 0;
		uint64_t id3 = 0;
		std::vector<CubinIndex_t> six_neighbor() const;
		std::vector<CubinIndex_t> twenty_six_neighbor() const;
	};

	typedef CubinIndex_t CubinSize_t;

	class NoCopyForCubinContainer
	{
	public:
		NoCopyForCubinContainer(){}
	private:
		NoCopyForCubinContainer(const NoCopyForCubinContainer&);
		NoCopyForCubinContainer(const NoCopyForCubinContainer&&);
		NoCopyForCubinContainer& operator=(const NoCopyForCubinContainer&);
		NoCopyForCubinContainer& operator=(const NoCopyForCubinContainer&&);
	};

	template<typename DataScalar>
	class CubinIndexCalculator
	{
	public:
		CubinIndexCalculator(){}
		CubinIndexCalculator(CubinSize_t sz,const DataScalar* pmin,	DataScalar rDim);
		CubinIndexCalculator(const DataScalar* pmin, const DataScalar* pMax, DataScalar r);
		//center
		bool calculate_center(CubinIndex_t index, DataScalar& x, DataScalar& y, DataScalar& z) const;
		bool calculate_center(CubinIndex_t index, DataScalar* p) const;

		CubinSize_t size()const { return m_sz; }
		const DataScalar* min()const { return m_min; }
		DataScalar rdim()const { return m_rDim; }
		DataScalar dim()const { return m_dim; }
		//id转换
		CubinIndex_t calculate_index(DataScalar x, DataScalar y, DataScalar z) const;
		CubinIndex_t calculate_index(const DataScalar* p) const;
		CubinIndex_t calculate_index(uint64_t idx) const;
		uint64_t calculate_index(const DataScalar* v, int idx) const;

		uint64_t to_idx(CubinIndex_t index) const;
		uint64_t xy_id(CubinIndex_t index) const;
		bool is_valid_idx(CubinIndex_t index) const;

	private:
		uint64_t m_dataSize = 0;
		CubinSize_t m_sz;					//< 包络盒
		DataScalar m_min[3];				//< min
		DataScalar m_rDim;					//< 采样间隔机器倒数
		DataScalar m_dim;
	};

	/*
	 * @brief   		栅格化容器，不带坐标，每个格子里元素就是数据
	 * @param[in]		Value				要存储的数据类型，直接影响容器大小
	 * @param[in]		DataScalar			float或double，建议与点坐标一直。不影响容器大小
	 * @param[in]		check				是否开启一些防止崩溃的检测
	 */
	template<typename Value, typename DataScalar, bool check = false>
	class CubinContainer_FixedElement_NoIndex
	{
	public:
		//析构
		~CubinContainer_FixedElement_NoIndex();
		//包络盒以及允许的内存大小
		/*
		 * @brief   		初始化
		 * @param[in]		minX				X最小值
		 * @param[in]		minY				Y最小值
		 * @param[in]		minZ				Z最小值
		 * @param[in]		maxX				X最大值
		 * @param[in]		maxY				Y最大值
		 * @param[in]		maxZ				Z最大值
		 * @param[in]		dim					间隔
		 * @param[in]		LimitMemory			限制容器使用内存大小，超过报LIMIT_SIZE_REACHED错误。0表示不限制
		 * @ret				CubinContainerError_e		
		 */
		CubinContainerError_e initialize(DataScalar minX, DataScalar minY, DataScalar minZ, DataScalar maxX, DataScalar maxY, DataScalar maxZ, DataScalar dim, uint64_t LimitMemory);
		/*
		 * @brief   		初始化
		 * @param[in]		minP				最小值，3维
		 * @param[in]		maxP				最大值，3维
		 * @param[in]		dim					间隔
		 * @param[in]		LimitMemory			限制容器使用内存大小，超过报LIMIT_SIZE_REACHED错误。0表示不限制
		 * @ret				CubinContainerError_e
		 */
		CubinContainerError_e initialize(const DataScalar* minP, const DataScalar* maxP, DataScalar dim, uint64_t LimitMemory);

		
		//直接访问，方便遍历。也可以使用 calculate_index(uint64_t idx) 可获取index
		Value* data_pointer();
		const Value* const_data_pointer() const;
		uint64_t data_size() const;

		//get
		Value* get_data(CubinIndex_t index);
		const Value* get_data(CubinIndex_t index) const;
		Value* get_data(uint64_t idx);
		const Value* get_data(uint64_t idx) const;
		Value* get_data(DataScalar x, DataScalar y, DataScalar z);
		const Value* get_data(DataScalar x, DataScalar y, DataScalar z) const;

		//check
		bool is_valid_idx(CubinIndex_t index) const;

		//center
		bool calculate_center(CubinIndex_t index, DataScalar& x, DataScalar& y, DataScalar& z) const;

		//id转换
		CubinIndex_t calculate_index(DataScalar x, DataScalar y, DataScalar z) const;
		CubinIndex_t calculate_index(const DataScalar* p) const;
		CubinIndex_t calculate_index(uint64_t idx) const;
		uint64_t to_idx(CubinIndex_t index) const;
		CubinIndexCalculator<DataScalar> get_index_calculator() const;

		//清0
		void set_zero();

		//释放空间
		void release();

		//模板参数Value消耗的字节数
		static uint64_t value_type_size();

		CubinSize_t index_size() const{ return m_sz; }
		const DataScalar* min_p() const { return m_min; }
		const DataScalar* max_p() const { return m_max; }

		const std::vector<Value>& raw_data() const { return m_data; }
	private:
		std::vector<Value> m_data;			//< 数据数组
		uint64_t m_dataSize = 0;			//< 数据大小
		CubinSize_t m_sz;					//< 包络盒
		DataScalar m_min[3], m_max[3];		//< min、max
		DataScalar m_dim, m_rDim;			//< 采样间隔机器倒数
		NoCopyForCubinContainer noCopy;		//< 禁止拷贝
	};

	template<typename DataScalar, bool check>
	class CubinContainer_FixedElement_NoIndex<bool, DataScalar, check>
	{
	public:
		//析构
		~CubinContainer_FixedElement_NoIndex();
		//包络盒以及允许的内存大小
		/*
		* @brief   		初始化
		* @param[in]		minX				X最小值
		* @param[in]		minY				Y最小值
		* @param[in]		minZ				Z最小值
		* @param[in]		maxX				X最大值
		* @param[in]		maxY				Y最大值
		* @param[in]		maxZ				Z最大值
		* @param[in]		dim					间隔
		* @param[in]		LimitMemory			限制容器使用内存大小，超过报LIMIT_SIZE_REACHED错误。0表示不限制
		* @ret				CubinContainerError_e
		*/
		CubinContainerError_e initialize(DataScalar minX, DataScalar minY, DataScalar minZ, DataScalar maxX, DataScalar maxY, DataScalar maxZ, DataScalar dim, uint64_t LimitMemory);
		/*
		* @brief   		初始化
		* @param[in]		minP				最小值，3维
		* @param[in]		maxP				最大值，3维
		* @param[in]		dim					间隔
		* @param[in]		LimitMemory			限制容器使用内存大小，超过报LIMIT_SIZE_REACHED错误。0表示不限制
		* @ret				CubinContainerError_e
		*/
		CubinContainerError_e initialize(const DataScalar* minP, const DataScalar* maxP, DataScalar dim, uint64_t LimitMemory);


		//直接访问，方便遍历。也可以使用 calculate_index(uint64_t idx) 可获取index
		uint64_t data_size() const;

		//get
		bool get_data(CubinIndex_t index) const;
		bool get_data(uint64_t idx) const;
		bool get_data(DataScalar x, DataScalar y, DataScalar z) const;
		void set_data(CubinIndex_t index, bool);
		void set_data(uint64_t idx, bool);
		void set_data(DataScalar x, DataScalar y, DataScalar z, bool);

		//check
		bool is_valid_idx(CubinIndex_t index) const;

		//center
		bool calculate_center(CubinIndex_t index, DataScalar& x, DataScalar& y, DataScalar& z) const;

		//id转换
		CubinIndex_t calculate_index(DataScalar x, DataScalar y, DataScalar z) const;
		CubinIndex_t calculate_index(const DataScalar* p) const;
		CubinIndex_t calculate_index(uint64_t idx) const;
		uint64_t to_idx(CubinIndex_t index) const;
		CubinIndexCalculator<DataScalar> get_index_calculator() const;

		//清0
		void set_zero();

		//释放空间
		void release();
		
		CubinSize_t index_size() const{ return m_sz; }
		const DataScalar* min_p() const { return m_min; }
		const DataScalar* max_p() const { return m_max; }

		const std::vector<char>& raw_data() const { return m_data; }
	private:
		std::vector<char> m_data;			//< 数据数组
		uint64_t m_dataSize = 0;			//< 数据大小
		CubinSize_t m_sz;					//< 包络盒
		DataScalar m_min[3], m_max[3];		//< min、max
		DataScalar m_dim, m_rDim;			//< 采样间隔机器倒数
		NoCopyForCubinContainer noCopy;		//< 禁止拷贝
	};


#include "CubicContainer.inl"

#endif
