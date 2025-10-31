#pragma once
#include <Eigen/Core>

template<class LeafData>
class Octree
{
public:
	Octree() : _pointDis(1.0), _treeShift(0, 0, 0) {}
	Octree& operator=(const Octree<LeafData>& other);
	~Octree();

	void init(int treeDepth, int leafDepth = 1, int topTreeDepth = 8, unsigned oriNodeNumExponential = 20, bool isBuildMiddleNodesNeighbors = false);

	const int get_tree_depth() const { return _treeDepth; }
	const float get_pointDis() const { return _pointDis; }
	void set_pointDis(const float pointDis) { _pointDis = pointDis; }
	const Eigen::Vector3f& get_treeShift() const { return _treeShift; }
	void set_treeShift(const Eigen::Vector3f& treeShift) { _treeShift = treeShift; }

	void global_to_local(const Eigen::Vector3f& gCoord, Eigen::Vector3f& lCoord) const;
	void global_to_local(const Eigen::Vector3f& gCoord, Eigen::Vector3i& lCoord) const;
	void local_to_global(const Eigen::Vector3f& lCoord, Eigen::Vector3f& gCoord) const;

	bool is_outof_tree(const Eigen::Vector3i& coordinate) const;

	LeafData* get_node(const Eigen::Vector3i& coordinate, bool& isCreate);
	LeafData* get_node(const Eigen::Vector3i& coordinate, bool& isCreate, int& leafId);

	LeafData* get_node_parallel(const Eigen::Vector3i& coordinate, bool& isCreate);
	LeafData* get_node_parallel(const Eigen::Vector3i& coordinate, bool& isCreate, int& leafId);
	LeafData* get_node_parallel(const Eigen::Vector3i& coordinate, typename Leaf<LeafData>::LeafNode* centerleafNode, bool& isCreate);
	LeafData* get_node_parallel(const Eigen::Vector3i& coordinate, typename Leaf<LeafData>::LeafNode* centerleafNode, bool& isCreate, int& leafId);

	LeafData* get_node_without_create(const Eigen::Vector3i& coordinate);
	LeafData* get_node_without_create(const Eigen::Vector3i& coordinate, int& leafId);

	const LeafData* get_node_without_create(const Eigen::Vector3i& coordinate, const typename Leaf<LeafData>::LeafNode* centerleafNode) const;
	LeafData* get_node_without_create(const Eigen::Vector3i& coordinate, const typename Leaf<LeafData>::LeafNode* centerleafNode);
	LeafData* get_node_without_create(const Eigen::Vector3i& coordinate, const typename  Leaf<LeafData>::LeafNode* centerleafNode, int& leafId);
	const LeafData* get_node_without_create(const Eigen::Vector3i& coordinate) const;
	const LeafData* get_node_without_create(const Eigen::Vector3i& coordinate, int& leafId) const;

	int get_last_midd_node_without_create(const Eigen::Vector3i& coordinate) const
	{
		return get_last_midd_node_without_create_private(coordinate);
	}

	void recovery_last_midd_node_parallel(const Eigen::Vector3i& coordinate)
	{
		recovery_last_midd_node_parallel_private(coordinate);
	}

	const Leaf<LeafData>& get_leaf() const { return _LeafObject; }
	Leaf<LeafData>& get_leaf() { return _LeafObject; }
	const std::vector<MiddleTree>& get_middle_tree() const { return _middleTreeObject; }
	const TopTree& get_top_tree() const { return _topTreeObject; }

	int get_vaild_leafNum() const;

	///重置该颗树
	void reset_tree();

	/**  \brief 输入为一个在全局坐标系下的坐标，返回该点在树坐标系下的坐标位置
	*   \param[in] point                              一个点在全局坐标系下的坐标位置
	*/
	Eigen::Vector3f get_local_coor(const Eigen::Vector3f& point) const
	{
		return point - _treeShift;
	}

	///释放所有内存
	void clear();

	//############################################################八叉树的文件操作

	/**  \brief 写出整棵树
	*   \param[in] treeName                           写出文件的路径
	*   \param[in] isValid                            为true则只输出有效叶子，false输出所有的叶子
	*/
	void outPut_all_leaf(const std::string& treeName, const bool& isValid) const;

	/**  \brief 以二进制方式输出整棵树，并内存清空。
	*  \param[out] output                             输出对象
	*/
	bool output_whole_tree(std::ofstream& output);

	/**  \brief 以二进制方式读入整棵树
	*  \param[out] input                              读入对象
	*/
	bool read_whole_tree(std::ifstream& input);

	//void read_archive(ReadAble& is);

	/**  \brief 统计树的使用率，包括每层树的有效节点，开辟了多少节点，在这些节点中被使用节点的使用率，使用节点个数，空闲节点个数，被使用节点的使用率。
	*/
	//void get_tree_useRata();


	/**  \brief 清除叶子节点中的数据，并不改变树的结构，只操作已经开辟的节点
	*/
	void reset_ini_leaf();

	/**  \brief 并行清除叶子节点中的数据，并不改变树的结构，只操作已经开辟的节点
	*/
	void reset_ini_leaf_tbb();

	/**  \brief 清除没有锁定的叶子节点中的数据，并不改变树的结构，只操作已经开辟的节点
		 \param[out] delVertexIndex					记录被删除节点关联的网格顶点ID
	*/
	void delete_leaf_without_lock(std::vector<int>& delVertexIndex);

	void set_leafpool_resize_threshold(const int resizeThreshold) { _LeafObject.set_leafpool_resize_threshold(resizeThreshold); }

	/**  \brief 获取中央格子的leafNode指针
	*   \param[in] centerCoordinate                   中央格子坐标
	*   \param[in] isCreate                           该节点是否为新建立的节点
	*/
	typename  Leaf<LeafData>::LeafNode* get_leafnode_parallel(const Eigen::Vector3i& centerCoordinate, bool& isCreate);

	typename  Leaf<LeafData>::LeafNode* get_leafnode_parallel(const Eigen::Vector3i& centerCoordinate, bool& isCreate, int& leafid);

	/**  \brief 获取中央格子的leafNode指针
	*   \param[in] centerCoordinate                   中央格子坐标
	*/
	typename  Leaf<LeafData>::LeafNode* get_leafnode_without_create_parallel(const Eigen::Vector3i& centerCoordinate) const;

	void get_node_parent_parallel(const Eigen::Vector3i& coordinate, int& parentId);

	LeafData* get_node_parallel(const Eigen::Vector3i& coordinate, const int& downTreeIndex, const int& leafshift, bool& isCreate);


	/**  \brief 获取当前坐标点的leafData和对应底层树指针，使用中央节点信息加速
	*   \param[in] coordinate                         当前格子坐标
	*   \param[in] centerleafNode                     中央格子leafNode指针
	*   \param[out] centermiddletreenode              中央格子底层树指针
	*   \param[out] isCreate                           是否为新建的节点
	*   \param[out] leafId                            创建的该节点在叶子节点中的Id
	*   \param[out] pmiddlenode                       当前格子底层树指针
	*/
	LeafData* get_node_middletree_parallel(const Eigen::Vector3i& coordinate,
		typename AdOctree::Leaf<LeafData>::LeafNode* centerleafNode,
		AdOctree::MiddleTree::middleTreeNode* centermiddletreenode,
		bool& isCreate, int& leafId, AdOctree::MiddleTree::middleTreeNode** pmiddlenode);

	/**  \brief 获取当前坐标点的leafData和对应底层树指针，使用中央节点信息加速
	*   \param[in] coordinate                         当前格子坐标
	*   \param[out] isCreate                           是否为新建的节点
	*   \param[out] leafId                            创建的该节点在叶子节点中的Id
	*   \param[out] pmiddlenode                       当前格子底层树指针
	*/
	typename  Leaf<LeafData>::LeafNode* get_node_and_midtree_parallel(const Eigen::Vector3i& coordinate, bool& isCreate, int& leafId,
		AdOctree::MiddleTree::middleTreeNode** pmiddlenode);

	///获取该树的深度
	const int get_leaf_depth() const { return _leafDepth; }

	/**  \brief 获取当前坐标点的leafData和对应底层树指针，使用中央节点信息加速
	*	\return 返回其第一个叶子结点
	*   \param[in] coordinate                         当前查找的middleNode的ID
	*   \param[out] isCreate                           是否为新建的节点
	*   \param[out] leafId                            创建的该节点在叶子节点中的Id
	*   \param[out] pmiddlenode                       当前格子底层树指针
	*/
	typename Leaf<LeafData>::LeafNode* get_midtree_without_create_parallel(const Eigen::Vector3i& coordinate,
		AdOctree::MiddleTree::middleTreeNode** pmiddlenode) const;

	/**  \brief 获取树中coordinate对应的叶子结点和该结点的中间树结点。
	*   \param[in] coordinate                        当前叶子结点的ID
	*   \param[out] pmiddlenode                       当前中间树结点指针
	*/
	typename Leaf<LeafData>::LeafNode* get_node_and_midtree_without_create_parallel(const Eigen::Vector3i& coordinate,
		AdOctree::MiddleTree::middleTreeNode** pmiddlenode);

	/**  \brief 获取某个中间层树最底层的结点，如果没有则开辟，同时开辟该节点下第一个叶子几点
	*	\return 返回其第一个叶子结点
	*   \param[in] coordinate                         当前查找的middleNode的ID
	*   \param[out] isCreate                           是否为新建的节点
	*   \param[out] pmiddlenode                       当前中间树结点指针
	*/
	typename Leaf<LeafData>::LeafNode* get_midtree_parallel(const Eigen::Vector3i& coordinate, AdOctree::MiddleTree::middleTreeNode** pmiddlenode, bool isCreate);

	/**  \brief 给某个中间层树最底层的结点开辟该节点下的叶子结点。
	*   \param[in] pmiddlenode                       当前中间树结点指针
	*   \param[in] coordinate                        当前middleNode的某个叶子结点的ID
	*/
	void create_leafNode_for_midtree_node(MiddleTree::middleTreeNode* pmiddleNode, const Eigen::Vector3i& coordinate);

	/** \brief 将叶子的Id转到long long中，xyz分别由低位到高位各占21位。
	*   \param[in] leafId                   叶子的ID
	*/
	static long long leafId_to_longlong(const Eigen::Vector3i& leafId)
	{
		long long longlongId(0);
		longlongId |= (long long)leafId(2) << 42;
		longlongId |= (long long)leafId(1) << 21;
		longlongId |= (long long)leafId(0);
		return longlongId;
	}

	void get_node_parent_and_midtree_parallel(const Eigen::Vector3i& coordinate, int& parentId, AdOctree::MiddleTree::middleTreeNode** pmiddlenode);

	void get_node_parent_without_create_parallel(const Eigen::Vector3i& coordinate, int& parentId) const;

	/*	\brief 拷贝八叉树某个点下的所有叶子结点，如果要拷贝的结点不存在则不拷贝
	*	\note 必须保证dest后的rangeSize*rangeSize*rangeSize 内存是有效的
	*	\param[in] coordinate			要拷贝的结点的树坐标
	*	\param[out] dest				拷贝目的的首地址
	*	\param[in]	rangeSize			一个维度上结点的数量，拷贝的总结点数为 rangeSize*rangeSize*rangeSize
	*/
	bool copy_nodes_of_midNode_without_creat(const Eigen::Vector3i& coordinate, typename Leaf<LeafData>::LeafNode* dest, const int rangeSize);

	/*	\brief 拷贝八叉树某个点下的所有叶子结点指针，如果要拷贝的结点不存在则重建结点
	*	\note 必须保证dest中startId后的rangeSize*rangeSize*rangeSize 内存是有效的
	*	\param[in] coordinate			要拷贝的结点的树坐标
	*	\param[out] dest				拷贝目的
	*	\param[in] startId				dest的startId作标位置开始拷贝
	*	\param[in]	rangeSize			一个维度上结点的数量，拷贝的总结点数为 rangeSize*rangeSize*rangeSize
	*/
	bool copy_nodesPtr_with_create(const Eigen::Vector3i& coordinate, std::vector<std::vector<std::vector<typename Leaf<LeafData>::LeafNode*>>>& dest, Eigen::Vector3i startId, const int rangeSize);

	bool copy_nodesPtr_without_create(const Eigen::Vector3i& coordinate, std::vector<std::vector<std::vector<typename Leaf<LeafData>::LeafNode*>>>& dest, Eigen::Vector3i startId, const int rangeSize);
	// added for debug archive trace
	//void read_archive(ReadAble& is);
	//void write_archive(WriteAble& os) const;

	bool mem_recycle(
		const std::vector<std::pair<size_t, size_t>>& emptyBeginAndLength);
private:

	/** \brief 获取某个叶子节点的Id如果该节点不存在则返回-1
	*   \param[in]  coordinate                         叶子的空间坐标
	*/
	int get_node_without_create_private(const Eigen::Vector3i& coordinate) const;

	int get_node_without_create_private(const Eigen::Vector3i& coordinate, const typename  Leaf<LeafData>::LeafNode* centerleafNode) const;

	int get_last_midd_node_without_create_private(const Eigen::Vector3i& coordinate) const;

	void recovery_last_midd_node_parallel_private(const Eigen::Vector3i& coordinate);

	/**  \brief 获得某个叶子在顶层数中的位置，返回值为结果
	*   \param[in] coordinate                         输入叶子的空间位置
	*/
	const int get_topindex(const Eigen::Vector3i& coordinate) const;

	/** \brief 根据顶层树的信息，返回值为该节点下一层树子节点的起始位置。如果输入的treeIndex的值异常，则treeIndex返回-1
	*  \param[in,out]  treeIndex                     输入为该节点在顶层树的位置。返回该节点下层子树子节点的起始位置
	*  \param[out] isCreate                          是否为新建的节点
	*/
	void get_top_Index(int& treeIndex, bool& isCreate);


	/** \brief 根据顶层树的信息，返回值为该节点下一层树子节点的起始位置。如果输入的treeIndex的值异常，则treeIndex返回-1,并行接口。
	*  \param[in,out]  treeIndex                     输入为该节点在顶层树的位置。返回该节点下层子树子节点的起始位置
	*  \param[out] isCreate                          是否为新建的节点
	*/
	void get_top_Index_parallal(int& topTreeIndex, bool& isCreate);

	/**  \brief 建立树的过程函数由上层数引导下层数的建立，返回值为该节点下一层树子节点的起始位置,如果输入的upTreeIndex的值为异常，则upTreeIndex返回值为-1;
	*   \param[in out] upTreeIndex                    输入为该节点第一个节点的起始位置，输出为该节点第一个子节点的起始位置
	*   \param[int] coordinate                        输入叶子的空间位置
	*   \param[int] middleTreeDepthNum                该层树的层数
	*   \param[out] isCreate                          该节点是否为新建的节点
	*/
	void get_down_tree_index(int& upTreeIndex, const Eigen::Vector3i& coordinate, const int& middleTreeDepthNum, bool& isCreate);

	/**  \brief 建立树的过程函数由上层数引导下层数的建立，返回值为该节点下一层树子节点的起始位置,如果输入的upTreeIndex的值为异常，则upTreeIndex返回值为-1;
	*   \param[in out] upTreeIndex                    输入为该节点第一个节点的起始位置，输出为该节点第一个子节点的起始位置
	*   \param[int] coordinate                        输入叶子的空间位置
	*   \param[int] middleTreeDepthNum                该层树的层数
	*   \param[out] isCreate                          该节点是否为新建的节点
	*/
	void get_down_tree_index_parallel(int& upTreeIndex, const Eigen::Vector3i& coordinate, const int& middleTreeDepthNum, bool& isCreate);

	void get_down_tree_index_without_create(int& upTreeIndex, const Eigen::Vector3i& coordinate, const int& middleTreeDepthNum);

	/**  \brief 中间树到叶子层引导的建立,返回值为最后一层中间树叶子节点的起始位置
	*   \param[int out] downTreeIndex                 输入为该节点第一个子节点的起始位置，输出为叶子的ID
	*   \param[int] coordinate                        输入叶子的空间位置
	*   \param[out] isCreate                          该节点是否为新建的节点
	*/
	void toleaf(int& downTreeIndex, const Eigen::Vector3i& corrdinate, bool& isCreate);

	/**  \brief 中间树到叶子层引导的建立,返回值为最后一层中间树叶子节点的起始位置,用于并行
	*   \param[int out] downTreeIndex                 输入为该节点第一个子节点的起始位置，输出为叶子的ID
	*   \param[int] coordinate                        输入叶子的空间位置
	*   \param[out] isCreate                          该节点是否为新建的节点
	*/
	void toleaf_parallel(int& downTreeIndex, const Eigen::Vector3i& coordinate, bool& isCreate);


	/**  \brief 中间树到叶子层引导的建立,返回值为最后一层中间树叶子节点的起始位置,用于并行
	*   \param[int out] downTreeIndex                 输入为该节点第一个子节点的起始位置，输出为叶子的ID
	*   \param[int] coordinate                        输入叶子的空间位置
	*   \param[out] isCreate                          该节点是否为新建的节点
	*/
	void toleaf_parallel(int& downTreeIndex, const Eigen::Vector3i& coordinate, const int& parentId, bool& isCreate);


	/**  \brief 用于输出该颗树所有的私有变量
	*/
	bool output_tree_prative(std::ofstream& output);


	/**  \brief 用于读入该颗树所有的私有变量
	*/
	bool read_tree_prative(std::ifstream& input);

	/**  \brief 如果是同一treedepth-1层，直接通过偏移计算对应node
	*   \param[int] coordinate                 输入为该节点第一个子节点的起始位置，输出为叶子的ID
	*   \param[int] centerleafNode             中央体元节点
	*   \param[out] isCreate                   该节点是否为新建的节点
	*   \param[out] leafId                     对应叶子ID
	*/
	LeafData* get_leafdata_firstlayer(const Eigen::Vector3i& coordinate, typename AdOctree::Leaf<LeafData>::LeafNode* centerleafNode, bool& isCreate, int& leafId);

	/**  \brief 如果是同一treedepth-2层，直接通过偏移计算对应node
	*   \param[int] coordinate                 输入为该节点第一个子节点的起始位置，输出为叶子的ID
	*   \param[int] centerleafNode             中央体元节点
	*   \param[out] isCreate                   该节点是否为新建的节点
	*   \param[out] leafId                     对应叶子ID
	*/
	LeafData* get_leafdata_secondlayer(const Eigen::Vector3i& coordinate, typename AdOctree::Leaf<LeafData>::LeafNode* centerleafNode, bool& isCreate, int& leafId);

	/**  \brief 获取下一层树ID和树节点指针
	*   \param[in] upTreeIndex					上层树ID
	*   \param[in] coordinate					当前坐标
	*   \param[in] middleTreeDepthNum           当前树深
	*   \param[out] isCreate                    该节点是否为新建的节点
	*   \param[out] pmiddlenode                 树节点指针
	*/
	void get_down_tree_index_parallel(int& upTreeIndex, const Eigen::Vector3i& coordinate, const int& middleTreeDepthNum, bool& isCreate,
		AdOctree::MiddleTree::middleTreeNode** pmiddlenode);

	int _leafDepth;//叶子层深度默认是1
	int _treeDepth; ///<该树的深度
	TopTree _topTreeObject; ///<顶层数的对象
	std::vector<MiddleTree> _middleTreeObject; ///<中间树对象
	Leaf<LeafData> _LeafObject;///<叶子节点的对象
	float _pointDis;///<每个小体块代表的空间大小
	Eigen::Vector3f _treeShift;///<八叉树坐标系(0,0,0)点在全局坐标系下的坐标

public:

	void octreeMiddleNodesNeighbors_reset_mem();
	void octreeMiddleNodesNeighbors_clear();

	inline void set_node_coord(typename Leaf<LeafData>::LeafNode& leafNode, const Eigen::Vector3i& volumeId, int parentId)
	{
		if ((int)leafNode.leafCoor(0) < 0)
			//if (!leafNode.leafCoor.isApprox(volumeId.cast<short int>()))
		{
			leafNode.indexLock.lock();
			if ((int)leafNode.leafCoor(0) < 0)
				//if(!leafNode.leafCoor.isApprox(volumeId.cast<short int>()))
			{
				leafNode.leafCoor = volumeId.cast<int16_t>();
				leafNode._parentId = parentId;
			}
			leafNode.indexLock.unlock();
		}
	}

	inline typename Leaf<LeafData>::LeafNode& create_leafNode_and_set_coord(MiddleTree::middleTreeNode* middleNode, const Eigen::Vector3i& volumeId, int shift)
	{
		//如果middleNode->index< 0;需要创建叶子
		if (middleNode->index < 0)
			create_leafNode_for_midtree_node(middleNode, volumeId);
		typename Leaf<LeafData>::LeafNode& leafNodeTemp = _LeafObject.leaf[middleNode->index + shift];
		if (!leafNodeTemp.leafCoor.isApprox(volumeId.cast<int16_t>()))
			set_node_coord(leafNodeTemp, volumeId, middleNode->index);
		return leafNodeTemp;
		return _LeafObject.leaf[middleNode->index + shift];
	}

	//获取currentNodeVolumeId一个shiftCoord偏移的结点,结点不存在则创建结点。
	LeafData* get_neighbor_leafData_by_octreeMiddleNodesNeighbors(MiddleNodeNeighbors& middleNodeNeighbor, const Eigen::Vector3i& currentNodeVolumeId,
		const Eigen::Vector3i& shiftCoord, MiddleTree::middleTreeNode** neighborMiddLeafNodePtr);

	//获取currentNodeVolumeId一个shiftCoord偏移的结点,结点不存在不创建结点。
	const LeafData* get_neighbor_leafData_without_create_by_octreeMiddleNodesNeighbors(const MiddleNodeNeighbors* middleNodeNeighbor,
		const Eigen::Vector3i& currentNodeVolumeId, const Eigen::Vector3i& shiftCoord) const;

	//获取currentNodeVolumeId的1阶邻域，如果邻域结点不存在，则创建结点
	void get_neighbors3_of_currentNode_by_octreeMiddleNodesNeighbors(MiddleNodeNeighbors& middleNodeNeighbor, const Eigen::Vector3i& currentNodeVolumeId,
		typename Leaf<LeafData>::LeafNode* neighbor3NodePtr[][3][3], MiddleTree::middleTreeNode* neighbor3MiddleNodePtr[][3][3]);

	//获取currentNodeVolumeId的1阶邻域的leafData
	void get_leafData_of_neighbors3(MiddleNodeNeighbors& middleNodeNeighbor, const Eigen::Vector3i& currentNodeVolumeId,
		LeafData* neighbor3LeafDataPtr[][3][3], MiddleTree::middleTreeNode* neighbor3MiddleNodePtr[][3][3]);

	//查看当前的MiddleNodeNeighbors的邻域是否完成填充，若没有则进行填充
	void add_neighbors_for_middleNodeNeighbor(MiddleNodeNeighbors& middleNodeNeighbor);

	//将middleNode及其邻域添加到_octreeMiddleNodesNeighbors中
	//middleNode->_idInChangeVect 为当前middle node在_octreeMiddleNodesNeighbors的索引
	MiddleNodeNeighbors& get_MiddleNodeNeighbors_of_middleNode(MiddleTree::middleTreeNode* middleNode);

	const MiddleNodeNeighbors* get_MiddleNodeNeighbors_of_middleNode(const MiddleTree::middleTreeNode* middleNode) const;

	bool _isBuildMiddleNodesNeighbors; //是否构建中间树结点的邻域信息 _octreeMiddleNodesNeighbors
	AdOctree::leafPool<MiddleNodeNeighbors> _octreeMiddleNodesNeighbors; //中间树结点的邻域信息
	std::atomic<int> _middleNodesNeighborsCounter;

};

template<class LeafData>
Octree<LeafData>& Octree<LeafData>::operator=(const Octree<LeafData>& other)
{
	_leafDepth = other._leafDepth;
	_treeDepth = other._treeDepth;
	_pointDis = other._pointDis;
	_treeShift = other._treeShift;

	_topTreeObject = other._topTreeObject;
	_middleTreeObject = other._middleTreeObject;
	_LeafObject = other._LeafObject;
	return *this;
}

template<class LeafData>
Octree<LeafData>::~Octree()
{
	clear();
}

template<class LeafData>
void Octree<LeafData>::init(int treeDepth, int leafDepth, int topTreeDepth, unsigned oriNodeNumExponential, bool isBuildMiddleNodesNeighbors)
{
	if (treeDepth < 10)
	{
		treeDepth = 10;
	}

	if (leafDepth < 1)
	{
		leafDepth = 1;
	}
	_treeDepth = treeDepth;
	_leafDepth = leafDepth;

	_topTreeObject.init(topTreeDepth);

	int middleTreeDepth = std::max(treeDepth - _topTreeObject._topTreeDepth - leafDepth, 0);
	if (middleTreeDepth)
	{
		_middleTreeObject.clear();
		_middleTreeObject.resize(middleTreeDepth);
		unsigned exponential = oriNodeNumExponential;
		for (auto middleTreeIter = _middleTreeObject.rbegin(); middleTreeIter != _middleTreeObject.rend(); ++middleTreeIter)
		{
			exponential -= 1;
			middleTreeIter->init(exponential);
		}
	}

	_LeafObject.init(oriNodeNumExponential);

	_isBuildMiddleNodesNeighbors = isBuildMiddleNodesNeighbors;
	if (_isBuildMiddleNodesNeighbors)
	{
		_octreeMiddleNodesNeighbors.clear();
		_octreeMiddleNodesNeighbors.init(oriNodeNumExponential - 2, oriNodeNumExponential - 2);
		_octreeMiddleNodesNeighbors.resize(/*_middleTreeObject.back().middleOriNodeNum*/1 << (oriNodeNumExponential - 2));
		_middleNodesNeighborsCounter = 0;
	}
}

template<class LeafData>
void Octree<LeafData>::global_to_local(const Eigen::Vector3f& gCoord, Eigen::Vector3f& lCoord) const
{
	lCoord = (gCoord - _treeShift) / _pointDis;
}

template<class LeafData>
inline void Octree<LeafData>::global_to_local(const Eigen::Vector3f& gCoord, Eigen::Vector3i& lCoord) const
{
	Eigen::Vector3f lCoordf;
	global_to_local(gCoord, lCoordf);
	lCoord = lCoordf.cast<int>();
	//防止 -1 < lCoordf < 0时出现的bug
	if (lCoordf[0] < 0) --lCoord[0];
	if (lCoordf[1] < 0) --lCoord[1];
	if (lCoordf[2] < 0) --lCoord[2];
}

template<class LeafData>
void Octree<LeafData>::local_to_global(const Eigen::Vector3f& lCoord, Eigen::Vector3f& gCoord) const
{
	gCoord = lCoord * _pointDis + _treeShift;
}

template<class LeafData>
inline bool Octree<LeafData>::is_outof_tree(const Eigen::Vector3i& coordinate) const
{
	int volumeResultion = 1 << _treeDepth;
	if (coordinate(0) >= volumeResultion || coordinate(1) >= volumeResultion || coordinate(2) >= volumeResultion
		|| coordinate(0) < 0 || coordinate(1) < 0 || coordinate(2) < 0)
	{
		return true;
	}
	else
	{
		return false;
	}
}

template<class LeafData>
LeafData* Octree<LeafData>::get_node(const Eigen::Vector3i& coordinate, bool& isCreate)
{
	int leafId;
	return get_node(coordinate, isCreate, leafId);
}

template<class LeafData>
LeafData* Octree<LeafData>::get_node(const Eigen::Vector3i& coordinate, bool& isCreate, int& leafId)
{
	if (coordinate(0) < 0 || coordinate(1) < 0 || coordinate(2) < 0 ||
		coordinate(0) >= 1 << _treeDepth || coordinate(1) >= 1 << _treeDepth || coordinate(2) >= 1 << _treeDepth)
	{
		return NULL;
	}
	int treeIndex = get_topindex(coordinate);
	get_top_Index(treeIndex, isCreate);
	if (treeIndex < 0)
	{
		if (isDe)
		{
			Ad_Error("Error node Input");
		}
		return NULL;
	}
	for (int i = 0; i < _middleTreeObject.size(); ++i)
	{
		get_down_tree_index(treeIndex, coordinate, i, isCreate);
		if (treeIndex < 0)
		{
			if (isDe)
			{
				Ad_Error("Error node Input");
			}
			return NULL;
		}
	}
	toleaf(treeIndex, coordinate, isCreate);
	if (treeIndex < 0)
	{
		if (isDe)
		{
			Ad_Error("Error node Input");
		}

		return NULL;
	}
	leafId = treeIndex;
	return  &_LeafObject.leaf[treeIndex].leafData;
}

template<class LeafData>
LeafData* Octree<LeafData>::get_node_parallel(const Eigen::Vector3i& coordinate, bool& isCreate)
{
	int leafId;
	return get_node_parallel(coordinate, isCreate, leafId);
}

template<class LeafData>
inline LeafData* Octree<LeafData>::get_node_parallel(const Eigen::Vector3i& coordinate, bool& isCreate, int& leafId)
{
	if (coordinate(0) < 0 || coordinate(1) < 0 || coordinate(2) < 0 ||
		coordinate(0) >= 1 << _treeDepth || coordinate(1) >= 1 << _treeDepth || coordinate(2) >= 1 << _treeDepth)
	{
		return NULL;
	}
	int treeIndex = get_topindex(coordinate);
	get_top_Index_parallal(treeIndex, isCreate);
	if (treeIndex < 0)
	{
		if (isDe)
		{
			Ad_Error("Error node Input");
		}
		return NULL;
	}

	for (int i = 0; i < _middleTreeObject.size(); i++)
	{
		get_down_tree_index_parallel(treeIndex, coordinate, i, isCreate);
		if (treeIndex < 0)
		{
			if (isDe)
			{
				Ad_Error("Error node Input");
			}
			return NULL;
		}

	}
	toleaf_parallel(treeIndex, coordinate, isCreate);
	if (treeIndex < 0)
	{
		if (isDe)
		{
			Ad_Error("Error node Input");
		}
		return NULL;
	}
	leafId = treeIndex;
	return  &_LeafObject.leaf[treeIndex].leafData;
}

template<class LeafData>
LeafData* Octree<LeafData>::get_node_parallel(const Eigen::Vector3i& coordinate, typename Leaf<LeafData>::LeafNode* centerleafNode, bool& isCreate)
{
	if (coordinate(0) < 0 || coordinate(1) < 0 || coordinate(2) < 0 ||
		coordinate(0) >= 1 << _treeDepth || coordinate(1) >= 1 << _treeDepth || coordinate(2) >= 1 << _treeDepth)
	{
		return NULL;
	}
	int treeIndex = get_topindex(coordinate);
	get_top_Index_parallal(treeIndex, isCreate);
	if (treeIndex < 0)
	{
		if (isDe)
		{
			Ad_Error("Error node Input");
		}
		return NULL;
	}

	for (int i = 0; i < _middleTreeObject.size(); i++)
	{
		get_down_tree_index_parallel(treeIndex, coordinate, i, isCreate);
		if (treeIndex < 0)
		{
			if (isDe)
			{
				Ad_Error("Error node Input");
			}
			return NULL;
		}

	}
	toleaf_parallel(treeIndex, coordinate, isCreate);
	if (treeIndex < 0)
	{
		if (isDe)
		{
			Ad_Error("Error node Input");
		}
		return NULL;
	}
	leafId = treeIndex;
	return  &_LeafObject.leaf[treeIndex].leafData;
}

template<class LeafData>
LeafData* Octree<LeafData>::get_node_parallel(const Eigen::Vector3i& coordinate, typename Leaf<LeafData>::LeafNode* centerleafNode, bool& isCreate, int& leafId)
{
	int leafId;
	if (centerleafNode == NULL)
	{
		return NULL;
	}
	return get_node_parallel(coordinate, centerleafNode, isCreate, leafId);
}

template<class LeafData>
LeafData* Octree<LeafData>::get_node_without_create(const Eigen::Vector3i& coordinate)
{
	int leafId = get_node_without_create_private(coordinate);
	if (leafId < 0 || leafId >= _LeafObject.leaf.size())
	{
		return NULL;
	}
	auto& temp = _LeafObject.leaf[leafId];
	if ((int)temp.leafCoor(0) < 0)
	{
		return NULL;
	}
	return &temp.leafData;
}

template<class LeafData>
LeafData* Octree<LeafData>::get_node_without_create(const Eigen::Vector3i& coordinate, int& leafId)
{
	leafId = get_node_without_create_private(coordinate);
	if (leafId < 0 || leafId >= _LeafObject.leaf.size())
	{
		return NULL;
	}
	auto& temp = _LeafObject.leaf[leafId];
	if ((int)temp.leafCoor(0) < 0)
	{
		return NULL;
	}
	return &temp.leafData;
}

template<class LeafData>
const LeafData* Octree<LeafData>::get_node_without_create(const Eigen::Vector3i& coordinate, const typename Leaf<LeafData>::LeafNode* centerleafNode) const
{
	int leafId = -1;
	if (centerleafNode != NULL)
	{
		leafId = get_node_without_create_private(coordinate, centerleafNode);
	}
	else
	{
		leafId = get_node_without_create_private(coordinate);
	}

	if (leafId < 0 || leafId >= _LeafObject.leaf.size())
	{
		return NULL;
	}
	const auto& temp = _LeafObject.leaf[leafId];
	if ((int)temp.leafCoor(0) < 0)
	{
		return NULL;
	}
	return &temp.leafData;
}

template<class LeafData>
LeafData* Octree<LeafData>::get_node_without_create(const Eigen::Vector3i& coordinate, const typename Leaf<LeafData>::LeafNode* centerleafNode)
{
	int leafId = -1;
	if (centerleafNode != NULL)
	{
		leafId = get_node_without_create_private(coordinate, centerleafNode);
	}
	else
	{
		leafId = get_node_without_create_private(coordinate);
	}

	if (leafId < 0 || leafId >= _LeafObject.leaf.size())
	{
		return NULL;
	}
	auto& temp = _LeafObject.leaf[leafId];
	if ((int)temp.leafCoor(0) < 0)
	{
		return NULL;
	}
	return &temp.leafData;
}

template<class LeafData>
LeafData* Octree<LeafData>::get_node_without_create(const Eigen::Vector3i& coordinate, const typename Leaf<LeafData>::LeafNode* centerleafNode, int& leafId)
{
	if (centerleafNode != NULL)
	{
		leafId = get_node_without_create_private(coordinate, centerleafNode);
	}
	else
	{
		leafId = get_node_without_create_private(coordinate);
	}

	if (leafId < 0 || leafId >= _LeafObject.leaf.size())
	{
		return NULL;
	}
	auto& temp = _LeafObject.leaf[leafId];
	if ((int)temp.leafCoor(0) < 0)
	{
		return NULL;
	}
	return &temp.leafData;
}

template<class LeafData>
const LeafData* Octree<LeafData>::get_node_without_create(const Eigen::Vector3i& coordinate) const
{
	int leafId = get_node_without_create_private(coordinate);
	if (leafId < 0 || leafId >= _LeafObject.leaf.size())
	{
		return NULL;
	}
	const auto& temp = _LeafObject.leaf[leafId];
	if ((int)temp.leafCoor(0) < 0)
	{
		return NULL;
	}
	return &temp.leafData;
}

template<class LeafData>
const LeafData* Octree<LeafData>::get_node_without_create(const Eigen::Vector3i& coordinate, int& leafId) const
{
	leafId = get_node_without_create_private(coordinate);
	if (leafId < 0 || leafId >= _LeafObject.leaf.size())
	{
		return NULL;
	}
	const auto& temp = _LeafObject.leaf[leafId];
	if ((int)temp.leafCoor(0) < 0)
	{
		return NULL;
	}
	return &temp.leafData;
}


