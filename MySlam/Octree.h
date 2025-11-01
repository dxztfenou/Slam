#pragma once
#include "Leaf.h"
#include "TopTree.h"
#include "MiddleNodeNeighbors.h"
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
	const int get_leaf_depth() const { return _leafDepth; }

	Eigen::Vector3f get_local_coor(const Eigen::Vector3f& point) const { return point - _treeShift; }
	void set_leafpool_resize_threshold(const int resizeThreshold) { _LeafObject.set_leafpool_resize_threshold(resizeThreshold); }

	int get_vaild_leafNum() const;

	void reset_tree();

	void clear();

	void output_all_leaf(const std::string& treeName, const bool& isValid) const;
	bool output_whole_tree(std::ofstream& output);
	bool read_whole_tree(std::ifstream& input);

	void reset_ini_leaf();
	void reset_ini_leaf_tbb();

	void delete_leaf_without_lock(std::vector<int>& delVertexIndex);

	typename  Leaf<LeafData>::LeafNode* get_leafnode_parallel(const Eigen::Vector3i& centerCoordinate, bool& isCreate);

	typename  Leaf<LeafData>::LeafNode* get_leafnode_parallel(const Eigen::Vector3i& centerCoordinate, bool& isCreate, int& leafid);

	typename Leaf<LeafData>::LeafNode* get_leafnode_without_create_parallel(const Eigen::Vector3i& centerCoordinate) const;

	void get_node_parent_parallel(const Eigen::Vector3i& coordinate, int& parentId);

	LeafData* get_node_parallel(const Eigen::Vector3i& coordinate, const int& downTreeIndex, const int& leafshift, bool& isCreate);

	LeafData* get_node_middletree_parallel(const Eigen::Vector3i& coordinate,
		typename Leaf<LeafData>::LeafNode* centerleafNode,
		MiddleTree::middleTreeNode* centermiddletreenode,
		bool& isCreate, int& leafId, MiddleTree::middleTreeNode** pmiddlenode);

	/**  \brief 获取当前坐标点的leafData和对应底层树指针，使用中央节点信息加速
	*   \param[in] coordinate                         当前格子坐标
	*   \param[out] isCreate                           是否为新建的节点
	*   \param[out] leafId                            创建的该节点在叶子节点中的Id
	*   \param[out] pmiddlenode                       当前格子底层树指针
	*/
	typename Leaf<LeafData>::LeafNode* get_node_and_midtree_parallel(const Eigen::Vector3i& coordinate, bool& isCreate, int& leafId,
		MiddleTree::middleTreeNode** pmiddlenode);

	/**  \brief 获取当前坐标点的leafData和对应底层树指针，使用中央节点信息加速
	*	\return 返回其第一个叶子结点
	*   \param[in] coordinate                         当前查找的middleNode的ID
	*   \param[out] isCreate                           是否为新建的节点
	*   \param[out] leafId                            创建的该节点在叶子节点中的Id
	*   \param[out] pmiddlenode                       当前格子底层树指针
	*/
	typename Leaf<LeafData>::LeafNode* get_midtree_without_create_parallel(const Eigen::Vector3i& coordinate,
		MiddleTree::middleTreeNode** pmiddlenode) const;

	/**  \brief 获取树中coordinate对应的叶子结点和该结点的中间树结点。
	*   \param[in] coordinate                        当前叶子结点的ID
	*   \param[out] pmiddlenode                       当前中间树结点指针
	*/
	typename Leaf<LeafData>::LeafNode* get_node_and_midtree_without_create_parallel(const Eigen::Vector3i& coordinate,
		MiddleTree::middleTreeNode** pmiddlenode);

	/**  \brief 获取某个中间层树最底层的结点，如果没有则开辟，同时开辟该节点下第一个叶子几点
	*	\return 返回其第一个叶子结点
	*   \param[in] coordinate                         当前查找的middleNode的ID
	*   \param[out] isCreate                           是否为新建的节点
	*   \param[out] pmiddlenode                       当前中间树结点指针
	*/
	//typename Leaf<LeafData>::LeafNode* get_midtree_parallel(const Eigen::Vector3i& coordinate, MiddleTree::middleTreeNode** pmiddlenode, bool isCreate);

	/**  \brief 给某个中间层树最底层的结点开辟该节点下的叶子结点。
	*   \param[in] pmiddlenode                       当前中间树结点指针
	*   \param[in] coordinate                        当前middleNode的某个叶子结点的ID
	*/
	void create_leafNode_for_midtree_node(MiddleTree::middleTreeNode* pmiddleNode, const Eigen::Vector3i& coordinate);

	void get_node_parent_and_midtree_parallel(const Eigen::Vector3i& coordinate, int& parentId, MiddleTree::middleTreeNode** pmiddlenode);

	void get_node_parent_without_create_parallel(const Eigen::Vector3i& coordinate, int& parentId) const;

	/*	\brief 拷贝八叉树某个点下的所有叶子结点，如果要拷贝的结点不存在则不拷贝
	*	\note 必须保证dest后的rangeSize*rangeSize*rangeSize 内存是有效的
	*	\param[in] coordinate			要拷贝的结点的树坐标
	*	\param[out] dest				拷贝目的的首地址
	*	\param[in]	rangeSize			一个维度上结点的数量，拷贝的总结点数为 rangeSize*rangeSize*rangeSize
	*/
	bool copy_nodes_of_midNode_without_create(const Eigen::Vector3i& coordinate, typename Leaf<LeafData>::LeafNode* dest, const int rangeSize);

	/*	\brief 拷贝八叉树某个点下的所有叶子结点指针，如果要拷贝的结点不存在则重建结点
	*	\note 必须保证dest中startId后的rangeSize*rangeSize*rangeSize 内存是有效的
	*	\param[in] coordinate			要拷贝的结点的树坐标
	*	\param[out] dest				拷贝目的
	*	\param[in] startId				dest的startId作标位置开始拷贝
	*	\param[in]	rangeSize			一个维度上结点的数量，拷贝的总结点数为 rangeSize*rangeSize*rangeSize
	*/
	bool copy_nodesPtr_with_create(const Eigen::Vector3i& coordinate, std::vector<std::vector<std::vector<typename Leaf<LeafData>::LeafNode*>>>& dest, Eigen::Vector3i startId, const int rangeSize);

	bool copy_nodesPtr_without_create(const Eigen::Vector3i& coordinate, std::vector<std::vector<std::vector<typename Leaf<LeafData>::LeafNode*>>>& dest, Eigen::Vector3i startId, const int rangeSize);

	//bool mem_recycle(const std::vector<std::pair<size_t, size_t>>& emptyBeginAndLength);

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
	void toleaf(int& downTreeIndex, const Eigen::Vector3i& coordinate, bool& isCreate);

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
	//void toleaf_parallel(int& downTreeIndex, const Eigen::Vector3i& coordinate, const int& parentId, bool& isCreate);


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
	LeafData* get_leafdata_firstlayer(const Eigen::Vector3i& coordinate, typename Leaf<LeafData>::LeafNode* centerleafNode, bool& isCreate, int& leafId);

	/**  \brief 如果是同一treedepth-2层，直接通过偏移计算对应node
	*   \param[int] coordinate                 输入为该节点第一个子节点的起始位置，输出为叶子的ID
	*   \param[int] centerleafNode             中央体元节点
	*   \param[out] isCreate                   该节点是否为新建的节点
	*   \param[out] leafId                     对应叶子ID
	*/
	LeafData* get_leafdata_secondlayer(const Eigen::Vector3i& coordinate, typename Leaf<LeafData>::LeafNode* centerleafNode, bool& isCreate, int& leafId);

	/**  \brief 获取下一层树ID和树节点指针
	*   \param[in] upTreeIndex					上层树ID
	*   \param[in] coordinate					当前坐标
	*   \param[in] middleTreeDepthNum           当前树深
	*   \param[out] isCreate                    该节点是否为新建的节点
	*   \param[out] pmiddlenode                 树节点指针
	*/
	void get_down_tree_index_parallel(int& upTreeIndex, const Eigen::Vector3i& coordinate, const int& middleTreeDepthNum, bool& isCreate,
		MiddleTree::middleTreeNode** pmiddlenode);



public:

	void octreeMiddleNodesNeighbors_reset_mem();
	void octreeMiddleNodesNeighbors_clear();

	void set_node_coord(typename Leaf<LeafData>::LeafNode& leafNode, const Eigen::Vector3i& volumeId, int parentId);

	typename Leaf<LeafData>::LeafNode& create_leafNode_and_set_coord(MiddleTree::middleTreeNode* middleNode, const Eigen::Vector3i& volumeId, int shift);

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

public:
	bool _isBuildMiddleNodesNeighbors; //是否构建中间树结点的邻域信息 _octreeMiddleNodesNeighbors
	leafPool<MiddleNodeNeighbors> _octreeMiddleNodesNeighbors; //中间树结点的邻域信息
	std::atomic<int> _middleNodesNeighborsCounter;

private:
	int _leafDepth;//叶子层深度默认是1
	int _treeDepth; ///<该树的深度
	TopTree _topTreeObject; ///<顶层数的对象
	std::vector<MiddleTree> _middleTreeObject; ///<中间树对象
	Leaf<LeafData> _LeafObject;///<叶子节点的对象
	float _pointDis;///<每个小体块代表的空间大小
	Eigen::Vector3f _treeShift;///<八叉树坐标系(0,0,0)点在全局坐标系下的坐标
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

template<class LeafData>
inline int Octree<LeafData>::get_vaild_leafNum() const
{
	int tempInt = _middleTreeObject[_middleTreeObject.size() - 1].treeCountatomic;
	return(tempInt << 3 * _leafDepth);
}

template<class LeafData>
inline void Octree<LeafData>::reset_tree()
{
	_topTreeObject.reset_mem();
	for (int i = 0; i < _middleTreeObject.size(); ++i)
	{
		_middleTreeObject[i].reset_mem();
	}
	_LeafObject.reset_mem();
	_treeShift.setZero();
	if (_isBuildMiddleNodesNeighbors)
		octreeMiddleNodesNeighbors_reset_mem();
}

template<class LeafData>
void Octree<LeafData>::clear()
{
	_topTreeObject.clear();
	for (int i = 0; i < _middleTreeObject.size(); i++)
	{
		_middleTreeObject[i].clear();
	}
	_LeafObject.clear();
	if (_isBuildMiddleNodesNeighbors)
		octreeMiddleNodesNeighbors_clear();
}

template<class LeafData>
void Octree<LeafData>::output_all_leaf(const std::string& treeName, const bool& isValid) const
{
	//_LeafObject.printf_out(treeName , isValid);
	int leafSize = _middleTreeObject.back().treeCountatomic.load() << 3;
	_LeafObject.printf_out(treeName, isValid, _treeShift, _pointDis, leafSize);
}

template<class LeafData>
inline bool Octree<LeafData>::output_whole_tree(std::ofstream& output)
{
	if (!output_tree_prative(output))
	{
		return false;
	}
	if (!_topTreeObject.save_tree_binary(output))
	{
		return false;
	}
	for (int i = 0; i < _middleTreeObject.size(); ++i)
	{
		if (!_middleTreeObject[i].save_tree_binary(output))
		{
			return false;
		}
	}
	std::cout << "the max vaild leaf id = " << get_vaild_leafNum() << std::endl;
	if (!_LeafObject.save_leaf_binary(output))
	{
		return false;
	}
	return true;
}

template<class LeafData>
bool Octree<LeafData>::read_whole_tree(std::ifstream& input)
{
	if (!read_tree_prative(input))
	{
		return false;
	}
	if (!_topTreeObject.read_tree_binary(input))
	{
		return false;
	}
	for (int i = 0; i < _middleTreeObject.size(); ++i)
	{
		if (!_middleTreeObject[i].read_tree_binary(input))
		{
			return false;
		}
	}
	if (!_LeafObject.read_leaf_binary(input))
	{
		return false;
	}
	return true;
}

template <class LeafData>
void Octree<LeafData>::reset_ini_leaf()
{
	int vaildLeafNum = get_vaild_leafNum();
	auto& leafPoof = _LeafObject.leaf;

	for (size_t leafId = 0; leafId < vaildLeafNum; leafId++)
	{
		leafPoof[leafId].leafData.reset_ini();
	}
}

template <class LeafData>
void Octree<LeafData>::reset_ini_leaf_tbb()
{
	int vaildLeafNum = get_vaild_leafNum();
	auto& leafPoof = _LeafObject.leaf;

	tbb::parallel_for(0, vaildLeafNum, [&](size_t leafId)
		{
			leafPoof[leafId].leafData.reset_ini();
		}, tbb::auto_partitioner());
}

template <class LeafData>
void Octree<LeafData>::delete_leaf_without_lock(std::vector<int>& delVertexIndex)
{
	int vaildLeafNum = get_vaild_leafNum();
	auto& leafPoof = _LeafObject.leaf;

	for (size_t leafId = 0; leafId < vaildLeafNum; leafId++)
	{
		const LeafData& leafData = leafPoof[leafId].leafData;
		if (!leafData.get_isLock())
		{
			for (int i = 0; i < 3; ++i)
			{
				if (leafData.get_point_id(i) < 0) continue;
				delVertexIndex.push_back(leafData.get_point_id(i));
			}
		}
		leafPoof[leafId].leafData.delete_leaf_without_lock();
	}
}

template<class LeafData>
inline typename Leaf<LeafData>::LeafNode* Octree<LeafData>::get_leafnode_parallel(const Eigen::Vector3i& centerCoordinate, bool& isCreate)
{
	int leafid;
	get_node_parallel(centerCoordinate, isCreate, leafid);
	typename Leaf<LeafData>::LeafNode& thisNode = _LeafObject.leaf[leafid];
	return &thisNode;
}

template<class LeafData>
inline typename Leaf<LeafData>::LeafNode* Octree<LeafData>::get_leafnode_parallel(const Eigen::Vector3i& centerCoordinate, bool& isCreate, int& leafid)
{
	get_node_parallel(centerCoordinate, isCreate, leafid);
	typename Leaf<LeafData>::LeafNode& thisNode = _LeafObject.leaf[leafid];
	return &thisNode;
}

template<class LeafData>
inline typename Leaf<LeafData>::LeafNode* Octree<LeafData>::get_leafnode_without_create_parallel(const Eigen::Vector3i& centerCoordinate) const
{
	if (centerCoordinate(0) < 0 || centerCoordinate(1) < 0 || centerCoordinate(2) < 0 ||
		centerCoordinate(0) >= 1 << _treeDepth || centerCoordinate(1) >= 1 << _treeDepth || centerCoordinate(2) >= 1 << _treeDepth)
	{
		return NULL;
	}
	int leafindex = get_node_without_create_private(centerCoordinate);
	if (leafindex == NULL || leafindex < 0 || leafindex >= _LeafObject.leaf.size())
	{
		return NULL;
	}
	auto& temp = _LeafObject.leaf[leafindex];
	if ((int)temp.leafCoor(0) < 0)
	{
		return NULL;
	}
	return &temp;
}

template<class LeafData>
inline void Octree<LeafData>::get_node_parent_parallel(const Eigen::Vector3i& coordinate, int& parentId)
{
	bool isCreate(false);
	parentId = -1;
	if (coordinate(0) < 0 || coordinate(1) < 0 || coordinate(2) < 0 ||
		coordinate(0) >= 1 << _treeDepth || coordinate(1) >= 1 << _treeDepth || coordinate(2) >= 1 << _treeDepth)
	{
		return;
	}
	int treeIndex = get_topindex(coordinate);
	get_top_Index_parallal(treeIndex, isCreate);
	if (treeIndex < 0)
	{
		return;
	}

	for (int i = 0; i < _middleTreeObject.size(); i++)
	{
		get_down_tree_index_parallel(treeIndex, coordinate, i, isCreate);
		if (treeIndex < 0)
		{
			return;
		}

	}
	parentId = treeIndex;
}

template<class LeafData>
inline LeafData* Octree<LeafData>::get_node_parallel(const Eigen::Vector3i& coordinate, const int& downTreeIndex, const int& leafshift, bool& isCreate)
{
	int parentId = downTreeIndex << (3 * (_leafDepth - 1));
	int leafid = parentId + leafshift;
	if (downTreeIndex < 0)
	{
		return NULL;
	}
	typename Leaf<LeafData>::LeafNode& thisNode = _LeafObject.leaf[leafid];

	if ((int)thisNode.leafCoor(0) < 0)
	{
		thisNode.indexLock.lock();
		if ((int)thisNode.leafCoor(0) < 0)
		{
			isCreate = true;
			thisNode.leafCoor = coordinate.cast<short int>();
			thisNode._parentId = parentId;
		}
		thisNode.indexLock.unlock();
	}

	return &thisNode.leafData;
}

template<class LeafData>
inline LeafData* Octree<LeafData>::get_node_middletree_parallel(const Eigen::Vector3i& coordinate, typename Leaf<LeafData>::LeafNode* centerleafNode, MiddleTree::middleTreeNode* centermiddletreenode, bool& isCreate, int& leafId, MiddleTree::middleTreeNode** pmiddlenode)
{
	if (centerleafNode == NULL)
	{
		leafId = -1;
		isCreate = false;
		return NULL;
	}
	if (coordinate(0) < 0 || coordinate(1) < 0 || coordinate(2) < 0 ||
		coordinate(0) >= 1 << _treeDepth || coordinate(1) >= 1 << _treeDepth || coordinate(2) >= 1 << _treeDepth)
	{
		leafId = -1;
		isCreate = false;
		return NULL;
	}
	const Eigen::Vector3i centerVec = centerleafNode->leafCoor.template cast<int>();
	int shiftId = _leafDepth;
	*pmiddlenode = NULL;
	//判断是否在相同treeDepth-1的节点
	if (!((coordinate(0) >> shiftId) ^ (centerVec(0) >> shiftId)) && !((coordinate(1) >> shiftId) ^ (centerVec(1) >> shiftId)) && !((coordinate(2) >> shiftId) ^ (centerVec(2) >> shiftId)))
	{
		*pmiddlenode = centermiddletreenode;
		return get_leafdata_firstlayer(coordinate, centerleafNode, isCreate, leafId);
	}

	//最近的两层没中的话返回常规方法
	return  &(get_node_and_midtree_parallel(coordinate, isCreate, leafId, pmiddlenode)->leafData);
}

template<class LeafData>
inline typename Leaf<LeafData>::LeafNode* Octree<LeafData>::get_node_and_midtree_parallel(const Eigen::Vector3i& coordinate, bool& isCreate, int& leafId, MiddleTree::middleTreeNode** pmiddlenode)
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
		return NULL;
	}
	*pmiddlenode = NULL;
	for (int i = 0; i < _middleTreeObject.size(); i++)
	{
		get_down_tree_index_parallel(treeIndex, coordinate, i, isCreate, pmiddlenode);
		if (treeIndex < 0)
		{
			return NULL;
		}

	}

	toleaf_parallel(treeIndex, coordinate, isCreate);
	if (treeIndex < 0)
	{
		return NULL;
	}
	leafId = treeIndex;
	return  &_LeafObject.leaf[treeIndex];
}

template<class LeafData>
inline typename Leaf<LeafData>::LeafNode* Octree<LeafData>::get_midtree_without_create_parallel(const Eigen::Vector3i& coordinate, MiddleTree::middleTreeNode** pmiddlenode) const
{
	int treeDepth = _treeDepth - _leafDepth;
	if (coordinate(0) < 0 || coordinate(1) < 0 || coordinate(2) < 0 ||
		coordinate(0) >= 1 << treeDepth || coordinate(1) >= 1 << treeDepth || coordinate(2) >= 1 << treeDepth)
	{
		*pmiddlenode = NULL;
		return NULL;
	}
	int middleTreeSize = _middleTreeObject.size();
	int shiftId = middleTreeSize;
	int X_Index = coordinate(0) >> shiftId;
	int Y_Index = coordinate(1) >> shiftId;
	int Z_Index = coordinate(2) >> shiftId;
	Z_Index = Z_Index << (_topTreeObject._topTreeDepth << 1);
	Y_Index = Y_Index << _topTreeObject._topTreeDepth;
	int topTreeIndex = Z_Index + Y_Index + X_Index;
	if (topTreeIndex > _topTreeObject.index.size())
	{
		*pmiddlenode = NULL;
		return NULL;
	}
	int topTreeIdex = _topTreeObject.index[topTreeIndex];
	if (topTreeIdex < 0)
	{
		*pmiddlenode = NULL;
		return NULL;
	}
	int middleIndex = topTreeIdex; int treeShift = 0, middleIndexTemp = 0;
	int xTemp = 0, yTemp = 0, zTemp = 0; int nextIndex(0);
	int shifttemp = 0;
	*pmiddlenode = NULL;
	for (int i = 0; i < middleTreeSize; i++)
	{
		if (middleIndex < 0)
		{
			*pmiddlenode = NULL;
			return NULL;
		}

		shifttemp = middleTreeSize - i - 1;;
		xTemp = (coordinate(0) >> shifttemp) & 1;
		yTemp = (coordinate(1) >> shifttemp) & 1;
		zTemp = (coordinate(2) >> shifttemp) & 1;
		treeShift = (zTemp << 2) + (yTemp << 1) + xTemp;
		nextIndex = middleIndex + treeShift;
		if (nextIndex > _middleTreeObject[i].index.size())
		{
			*pmiddlenode = NULL;
			return NULL;
		}
		*pmiddlenode = &_middleTreeObject[i].index[nextIndex];
		middleIndexTemp = _middleTreeObject[i].index[nextIndex].index;
		middleIndex = middleIndexTemp;
	}
	if (middleIndexTemp < 0)
		return NULL;
	return &_LeafObject.leaf[middleIndexTemp];
}

template<class LeafData>
inline typename Leaf<LeafData>::LeafNode* Octree<LeafData>::get_node_and_midtree_without_create_parallel(const Eigen::Vector3i& coordinate, MiddleTree::middleTreeNode** pmiddlenode)
{
	if (coordinate(0) < 0 || coordinate(1) < 0 || coordinate(2) < 0 ||
		coordinate(0) >= 1 << _treeDepth || coordinate(1) >= 1 << _treeDepth || coordinate(2) >= 1 << _treeDepth)
	{
		pmiddlenode = NULL;
		return NULL;
	}
	int middleTreeSize = _middleTreeObject.size();
	int shiftId = middleTreeSize + _leafDepth;
	int X_Index = coordinate(0) >> shiftId;
	int Y_Index = coordinate(1) >> shiftId;
	int Z_Index = coordinate(2) >> shiftId;
	Z_Index = Z_Index << (_topTreeObject._topTreeDepth << 1);
	Y_Index = Y_Index << _topTreeObject._topTreeDepth;
	int topTreeIndex = Z_Index + Y_Index + X_Index;
	if (topTreeIndex > _topTreeObject.index.size())
	{
		pmiddlenode = NULL;
		return NULL;
	}
	int nextIndex = _topTreeObject.index[topTreeIndex];
	if (nextIndex < 0)
	{
		pmiddlenode = NULL;
		return NULL;
	}
	for (int i = 0; i < middleTreeSize; ++i)
	{
		shiftId = (middleTreeSize - i) + (_leafDepth - 1);
		X_Index = (coordinate(0) >> shiftId) & 1;
		Y_Index = (coordinate(1) >> shiftId) & 1;
		Z_Index = (coordinate(2) >> shiftId) & 1;
		nextIndex += (X_Index + (Y_Index << 1) + (Z_Index << 2));
		if (nextIndex > _middleTreeObject[i].index.size())
		{
			pmiddlenode = NULL;
			return NULL;
		}
		*pmiddlenode = &_middleTreeObject[i].index[nextIndex];
		nextIndex = (*pmiddlenode)->index;
		if (nextIndex < 0)
		{
			pmiddlenode = NULL;
			return NULL;
		}
	}
	int nodeShift = 0;
	for (int leaflayer = 1; leaflayer <= _leafDepth; ++leaflayer)
	{
		nodeShift <<= 3;
		shiftId = _leafDepth - leaflayer;
		X_Index = (coordinate(0) >> shiftId) & 1;
		Y_Index = (coordinate(1) >> shiftId) & 1;
		Z_Index = (coordinate(2) >> shiftId) & 1;
		nodeShift += (X_Index + (Y_Index << 1) + (Z_Index << 2));
	}
	nextIndex = nextIndex << (3 * (_leafDepth - 1));
	int leafIndex = nodeShift + nextIndex;
	return &_LeafObject.leaf[leafIndex];
}



#if 0
template<class LeafData>
inline typename Leaf<LeafData>::LeafNode* Octree<LeafData>::get_midtree_parallel(const Eigen::Vector3i& coordinate, MiddleTree::middleTreeNode** pmiddlenode, bool isCreate)
{
	int treeDepth = _treeDepth - _leafDepth;
	if (coordinate(0) < 0 || coordinate(1) < 0 || coordinate(2) < 0 ||
		coordinate(0) >= 1 << treeDepth || coordinate(1) >= 1 << treeDepth || coordinate(2) >= 1 << treeDepth)
	{
		*pmiddlenode = NULL;
		return NULL;
	}
	int middleTreeSize = _middleTreeObject.size();
	int shiftId = middleTreeSize;
	int X_Index = coordinate(0) >> shiftId;
	int Y_Index = coordinate(1) >> shiftId;
	int Z_Index = coordinate(2) >> shiftId;
	Z_Index = Z_Index << (_topTreeObject._topTreeDepth << 1);
	Y_Index = Y_Index << _topTreeObject._topTreeDepth;
	int topTreeIndex = Z_Index + Y_Index + X_Index;
	get_top_Index_parallal(topTreeIndex, isCreate);
	if (topTreeIndex < 0)
	{
		std::cout << "get_midtree_parallel function Creata middle node Error!!!" << std::endl;
		*pmiddlenode = NULL;
		return NULL;
	}
	int middleIndex = topTreeIndex; int treeShift = 0, middleIndexTemp = 0;
	int xTemp = 0, yTemp = 0, zTemp = 0; int nextIndex(0);
	int shifttemp = 0;
	*pmiddlenode = NULL;
	for (int i = 0; i < middleTreeSize; i++)
	{
		shifttemp = middleTreeSize - i - 1;;
		xTemp = (coordinate(0) >> shifttemp) & 1;
		yTemp = (coordinate(1) >> shifttemp) & 1;
		zTemp = (coordinate(2) >> shifttemp) & 1;
		treeShift = (zTemp << 2) + (yTemp << 1) + xTemp;
		nextIndex = middleIndex + treeShift;
		//if (nextIndex > _middleTreeObject[i].index.size())
		//{
		//	*pmiddlenode = NULL;
		//	return;
		//}
		*pmiddlenode = &_middleTreeObject[i].index[nextIndex];
		if ((*pmiddlenode)->index < 0)
		{
			tbb::spin_mutex& thisLock = (*pmiddlenode)->indexLock;
			thisLock.lock();
			if ((*pmiddlenode)->index < 0)
			{
				isCreate = true;
				int temp = _middleTreeObject[i].treeCountatomic.fetch_and_increment();
				(*pmiddlenode)->index = temp << 3;
			}
			thisLock.unlock();
		}
		middleIndexTemp = (*pmiddlenode)->index;
		middleIndex = middleIndexTemp;
	}
	//同时给其第一个叶子结点赋上Id
	if (isCreate)
	{
		/* typename AdOctree::Leaf<LeafData>::LeafNode&thisNode = _LeafObject.leaf[middleIndexTemp];
		 if ((int)thisNode.leafCoor(0) < 0)
		 {
			 thisNode.indexLock.lock();
			 if ((int)thisNode.leafCoor(0) < 0)
			 {
				 Eigen::Vector3i coordinateTemp = coordinate;
				 coordinateTemp(0) <<= 1;
				 coordinateTemp(1) <<= 1;
				 coordinateTemp(2) <<= 1;
				 isCreate = true;
				 thisNode.leafCoor = coordinateTemp.cast<short int>();
				 thisNode._parentId = middleIndexTemp;
			 }
			 thisNode.indexLock.unlock();
		 }*/
		typename Leaf<LeafData>::LeafNode* thisNode = &_LeafObject.leaf[middleIndexTemp];

		if ((int)thisNode->leafCoor(0) < 0)
		{
			thisNode->indexLock.lock();
			if ((int)thisNode->leafCoor(0) < 0)
			{
				Eigen::Vector3i coordinateTemp = coordinate;
				coordinateTemp(0) <<= 1;
				coordinateTemp(1) <<= 1;
				coordinateTemp(2) <<= 1;
				isCreate = true;
				typename Leaf<LeafData>::LeafNode* tempNode = thisNode;
				for (int z = 0; z < 2; ++z)for (int y = 0; y < 2; ++y)for (int x = 0; x < 2; ++x)
				{
					tempNode->leafCoor = (coordinateTemp + Eigen::Vector3i(x, y, z)).cast<short int>();
					++tempNode;
				}
			}
			thisNode->indexLock.unlock();
		}
	}
	return &_LeafObject.leaf[middleIndexTemp];
}
#endif

template<class LeafData>
inline void Octree<LeafData>::create_leafNode_for_midtree_node(MiddleTree::middleTreeNode* pmiddleNode, const Eigen::Vector3i& coordinate)
{
	int& leafIndex = pmiddleNode->index;
	int middleTreeDepth = _middleTreeObject.size() - 1;
	if (leafIndex < 0)
	{
		tbb::spin_mutex& thisLock = pmiddleNode->indexLock;
		thisLock.lock();
		if (pmiddleNode->index < 0)
		{
			int temp = _middleTreeObject[middleTreeDepth].treeCountatomic++;
			pmiddleNode->index = temp << 3;
		}
		thisLock.unlock();
	}

	int x = coordinate(0) & 1;
	int y = coordinate(1) & 1;
	int z = coordinate(2) & 1;
	int shift = x + (y << 1) + (z << 2);
	Leaf<LeafData>::LeafNode& thisNode = _LeafObject.leaf[leafIndex + shift];
	if ((int)thisNode.leafCoor(0) < 0)
	{
		thisNode.indexLock.lock();
		if ((int)thisNode.leafCoor(0) < 0)
		{
			thisNode.leafCoor = coordinate.cast<int16_t>();
			thisNode._parentId = leafIndex;
		}
		thisNode.indexLock.unlock();
	}

	//给第一个兄弟结点设置ID
	typename Leaf<LeafData>::LeafNode& firstNode = _LeafObject.leaf[leafIndex];
	if ((int)firstNode.leafCoor(0) < 0)
	{
		firstNode.indexLock.lock();
		if ((int)firstNode.leafCoor(0) < 0)
		{
			const Eigen::Vector3i coordinateTemp = coordinate - Eigen::Vector3i(x, y, z);
			firstNode.leafCoor = coordinateTemp.cast<int16_t>();
			firstNode._parentId = leafIndex;
		}
		firstNode.indexLock.unlock();
	}
}

template<class LeafData>
inline void Octree<LeafData>::get_node_parent_and_midtree_parallel(const Eigen::Vector3i& coordinate, int& parentId, MiddleTree::middleTreeNode** pmiddlenode)
{
	bool isCreate(false);
	parentId = -1;
	if (coordinate(0) < 0 || coordinate(1) < 0 || coordinate(2) < 0 ||
		coordinate(0) >= 1 << _treeDepth || coordinate(1) >= 1 << _treeDepth || coordinate(2) >= 1 << _treeDepth)
	{
		return;
	}
	int treeIndex = get_topindex(coordinate);
	get_top_Index_parallal(treeIndex, isCreate);
	if (treeIndex < 0)
	{
		return;
	}
	*pmiddlenode = NULL;
	for (int i = 0; i < _middleTreeObject.size(); i++)
	{
		get_down_tree_index_parallel(treeIndex, coordinate, i, isCreate, pmiddlenode);
		if (treeIndex < 0)
		{
			return;
		}

	}
	parentId = treeIndex;
}

template<class LeafData>
inline void Octree<LeafData>::get_node_parent_without_create_parallel(const Eigen::Vector3i& coordinate, int& parentId) const
{
	parentId = -1;
	if (coordinate(0) < 0 || coordinate(1) < 0 || coordinate(2) < 0 ||
		coordinate(0) >= 1 << _treeDepth || coordinate(1) >= 1 << _treeDepth || coordinate(2) >= 1 << _treeDepth)
	{
		return;
	}
	int middleTreeSize = _middleTreeObject.size();
	int shiftId = middleTreeSize + _leafDepth;
	int X_Index = coordinate(0) >> shiftId;
	int Y_Index = coordinate(1) >> shiftId;
	int Z_Index = coordinate(2) >> shiftId;
	Z_Index = Z_Index << (_topTreeObject._topTreeDepth << 1);
	Y_Index = Y_Index << _topTreeObject._topTreeDepth;
	int topTreeIndex = Z_Index + Y_Index + X_Index;
	if (topTreeIndex > _topTreeObject.index.size())
	{
		return;
	}
	int topTreeIdex = _topTreeObject.index[topTreeIndex];
	if (topTreeIdex < 0)
	{
		return;
	}
	int middleIndex = topTreeIdex; int treeShift = 0, middleIndexTemp = 0;
	int xTemp = 0, yTemp = 0, zTemp = 0; int nextIndex(0);
	int shifttemp = 0;
	for (int i = 0; i < middleTreeSize; i++)
	{
		shifttemp = ((middleTreeSize - i) + (_leafDepth - 1));
		xTemp = (coordinate(0) >> shifttemp) & 1;
		yTemp = (coordinate(1) >> shifttemp) & 1;
		zTemp = (coordinate(2) >> shifttemp) & 1;
		treeShift = (zTemp << 2) + (yTemp << 1) + xTemp;
		nextIndex = middleIndex + treeShift;
		if (nextIndex > _middleTreeObject[i].index.size())
		{
			return;
		}
		middleIndexTemp = _middleTreeObject[i].index[nextIndex].index;
		if (middleIndexTemp < 0)
		{
			return;
		}
		middleIndex = middleIndexTemp;
	}
	parentId = middleIndex;
}

template<class LeafData>
inline bool Octree<LeafData>::copy_nodes_of_midNode_without_create(const Eigen::Vector3i& coordinate, typename Leaf<LeafData>::LeafNode* dest, const int rangeSize)
{
	if (rangeSize < 2) return false;
	int downLevel = log2(rangeSize);
	int upLevel = _treeDepth - downLevel;

	//<开始的层树再顶层树内先return,后续再完善
	if (upLevel < _topTreeObject._topTreeDepth)
		return false;

	if (coordinate(0) < 0 || coordinate(1) < 0 || coordinate(2) < 0 ||
		coordinate(0) >= 1 << _treeDepth || coordinate(1) >= 1 << _treeDepth || coordinate(2) >= 1 << _treeDepth)
	{
		//Ad_Error("coordinate invalid");
		return false;
	}

	int middleTreeSize = _middleTreeObject.size();
	int shift = middleTreeSize + _leafDepth;
	int X_Index = coordinate(0) >> shift;
	int Y_Index = coordinate(1) >> shift;
	int Z_Index = coordinate(2) >> shift;
	Z_Index = Z_Index << (_topTreeObject._topTreeDepth << 1);
	Y_Index = Y_Index << _topTreeObject._topTreeDepth;
	int topTreeIndex = Z_Index + Y_Index + X_Index;
	if (topTreeIndex > _topTreeObject.index.size())
	{
		//Ad_Error("Out of Volume");
		return false;
	}

	int midTreeIdex = _topTreeObject.index[topTreeIndex];
	if (midTreeIdex < 0)
	{
		//int emptyIndex = (_middleTreeObject[_middleTreeObject.size() - 1].treeCountatomic.load() + 1) << 3; //不可行，因为别的线程可能整在树中写数据
		int subSize = rangeSize * rangeSize * rangeSize;
		int emptyIndex = _LeafObject.leaf.size() - subSize; //<保证emptyIndex索引的叶子为空
		typename Leaf<LeafData>::LeafNode& thisNode = _LeafObject.leaf.get_LeafNode(emptyIndex);
		memcpy(dest, &thisNode, sizeof(typename Leaf<LeafData>::LeafNode) * subSize);
		return false;
	}

	int targetMLevel = std::min((upLevel - _topTreeObject._topTreeDepth), (int)_middleTreeObject.size());
	int mLevel;
	for (mLevel = 0; mLevel < targetMLevel; ++mLevel)
	{
		shift = middleTreeSize - mLevel + (_leafDepth - 1);;
		X_Index = (coordinate(0) >> shift) & 1;
		Y_Index = (coordinate(1) >> shift) & 1;
		Z_Index = (coordinate(2) >> shift) & 1;
		int treeShift = (Z_Index << 2) + (Y_Index << 1) + X_Index;
		int nextIndex = midTreeIdex + treeShift;
		midTreeIdex = _middleTreeObject[mLevel].index[nextIndex].index;
		if (midTreeIdex < 0)
		{
			int subSize = rangeSize * rangeSize * rangeSize;
			int emptyIndex = _LeafObject.leaf.size() - subSize;
			typename Leaf<LeafData>::LeafNode& thisNode = _LeafObject.leaf.get_LeafNode(emptyIndex);
			memcpy(dest, &thisNode, sizeof(typename Leaf<LeafData>::LeafNode) * subSize);
			return false;
		}
	}

	//<从指定中间层树开始，挨个拷贝子节点
	auto fun = [&](int midTreeLevel, int index) {
		std::function<void(int, int)> f = [&](int midTreeLevel, int index) {
			for (int z = 0; z < 2; ++z) for (int y = 0; y < 2; ++y) for (int x = 0; x < 2; ++x)
			{
				if (midTreeLevel < _middleTreeObject.size())
				{
					int downIndex = _middleTreeObject[midTreeLevel].index[index + (z << 2) + (y << 1) + x].index;
					if (downIndex >= 0)
						f(midTreeLevel + 1, downIndex);
					else
					{
						int downNodesNum = 1 << ((_middleTreeObject.size() - midTreeLevel) * 3);
						int emptyIndex = _LeafObject.leaf.size() - downNodesNum;
						typename Leaf<LeafData>::LeafNode& thisNode = _LeafObject.leaf.get_LeafNode(emptyIndex);
						memcpy(dest, &thisNode, sizeof(typename Leaf<LeafData>::LeafNode) * downNodesNum);
						dest += downNodesNum;
					}
				}
				else
				{
					if (index >= 0)
					{
						typename Leaf<LeafData>::LeafNode& thisNode = _LeafObject.leaf[index];
						memcpy(dest, &thisNode, sizeof(typename Leaf<LeafData>::LeafNode) * 8);
					}
					else
					{
						int emptyIndex = _LeafObject.leaf.size() - 8;
						typename Leaf<LeafData>::LeafNode& thisNode = _LeafObject.leaf.get_LeafNode(emptyIndex);
						memcpy(dest, &thisNode, sizeof(typename Leaf<LeafData>::LeafNode) * 8);
					}
					dest += 8;
					return;
				}
			}
			};
		f(midTreeLevel, index);
		};
	fun(mLevel, midTreeIdex);
}

template<class LeafData>
inline bool Octree<LeafData>::copy_nodesPtr_with_create(const Eigen::Vector3i& coordinate, std::vector<std::vector<std::vector<typename Leaf<LeafData>::LeafNode*>>>& dest, Eigen::Vector3i startId, const int rangeSize)
{
	if (rangeSize < 2) return false;
	int downLevel = log2(rangeSize);
	int upLevel = _treeDepth - downLevel;

	//<开始的层树再顶层树内先return,后续再完善
	if (upLevel < _topTreeObject._topTreeDepth)
		return false;

	if (coordinate(0) < 0 || coordinate(1) < 0 || coordinate(2) < 0 ||
		coordinate(0) >= 1 << _treeDepth || coordinate(1) >= 1 << _treeDepth || coordinate(2) >= 1 << _treeDepth)
	{
		return false;
	}

	bool isCreate;
	int treeIndex = get_topindex(coordinate);
	get_top_Index_parallal(treeIndex, isCreate);
	if (treeIndex < 0)
	{
		return false;
	}

	int targetMLevel = std::min((upLevel - _topTreeObject._topTreeDepth), (int)_middleTreeObject.size());
	int mLevel;
	for (mLevel = 0; mLevel < targetMLevel; ++mLevel)
	{
		get_down_tree_index_parallel(treeIndex, coordinate, mLevel, isCreate);
	}
	using Vector3si = Eigen::Vector3<int16_t>;
	Vector3si firstLeafCoord = coordinate.cast<int16_t>();
	firstLeafCoord(0) = (coordinate(0) >> downLevel) << downLevel;
	firstLeafCoord(1) = (coordinate(1) >> downLevel) << downLevel;
	firstLeafCoord(2) = (coordinate(2) >> downLevel) << downLevel;

	auto fun = [&](int midTreeLevel, int index) {
		std::function<void(int, int, Eigen::Vector3i, Vector3si)> f = [&](int midTreeLevel, int index, Eigen::Vector3i copyId, const Vector3si& leafCoord) {
			for (int z = 0; z < 2; ++z) for (int y = 0; y < 2; ++y) for (int x = 0; x < 2; ++x)
			{
				if (midTreeLevel < _middleTreeObject.size())
				{
					int offset = _middleTreeObject.size() - midTreeLevel;
					Vector3si downLeafCoord = leafCoord + Vector3si(x << offset, y << offset, z << offset);

					int& downIndex = _middleTreeObject[midTreeLevel].index[index + (z << 2) + (y << 1) + x].index;
					if (downIndex < 0)
					{
						int temp = _middleTreeObject[midTreeLevel].treeCountatomic.fetch_and_increment();
						downIndex = temp << 3;
					}
					f(midTreeLevel + 1, downIndex, copyId + Eigen::Vector3i(z << offset, y << offset, x << offset), downLeafCoord);
				}
				else
				{
					/*第一个叶子结点要设置坐标，不然前后场切换利用父节点抽网格时会崩溃*/
					typename Leaf<LeafData>::LeafNode* thisNodePtr = &_LeafObject.leaf[index];
					if (thisNodePtr->leafCoor(0) < 0)
						thisNodePtr->leafCoor = leafCoord;
					for (int zl = 0; zl < 2; ++zl) for (int yl = 0; yl < 2; ++yl) for (int xl = 0; xl < 2; ++xl)
					{
						dest[copyId[0] + zl][copyId[1] + yl][copyId[2] + xl] = thisNodePtr++;
					}
					return;
				}
			}
			};
		f(midTreeLevel, index, startId, firstLeafCoord);
		};
	fun(mLevel, treeIndex);

	return true;
}

template<class LeafData>
inline bool Octree<LeafData>::copy_nodesPtr_without_create(const Eigen::Vector3i& coordinate, std::vector<std::vector<std::vector<typename Leaf<LeafData>::LeafNode*>>>& dest, Eigen::Vector3i startId, const int rangeSize)
{
	if (rangeSize < 2) return false;
	int downLevel = log2(rangeSize);
	int upLevel = _treeDepth - downLevel;

	//<开始的层树再顶层树内先return,后续再完善
	if (upLevel < _topTreeObject._topTreeDepth)
		return false;

	if (coordinate(0) < 0 || coordinate(1) < 0 || coordinate(2) < 0 ||
		coordinate(0) >= 1 << _treeDepth || coordinate(1) >= 1 << _treeDepth || coordinate(2) >= 1 << _treeDepth)
	{
		return false;
	}

	int treeIndex = get_topindex(coordinate);
	if (treeIndex >= int(_topTreeObject.index.size()) || treeIndex < 0)
	{
		return false;
	}
	treeIndex = _topTreeObject.index[treeIndex];
	if (treeIndex < 0)
	{
		return false;
	}

	int targetMLevel = std::min((upLevel - _topTreeObject._topTreeDepth), (int)_middleTreeObject.size());
	int mLevel;
	for (mLevel = 0; mLevel < targetMLevel; ++mLevel)
	{
		get_down_tree_index_without_create(treeIndex, coordinate, mLevel);
		if (treeIndex < 0)
			return false;
	}


	bool isCreated = true;

	auto fun = [&](int midTreeLevel, int index) {
		std::function<void(int, int, Eigen::Vector3i)> f = [&](int midTreeLevel, int index, Eigen::Vector3i copyId) {
			for (int z = 0; z < 2; ++z) for (int y = 0; y < 2; ++y) for (int x = 0; x < 2; ++x)
			{
				if (midTreeLevel < _middleTreeObject.size())
				{
					if (index < 0)
					{
						isCreated = false;
						return;
					}
					int downIndex = _middleTreeObject[midTreeLevel].index[index + (z << 2) + (y << 1) + x].index;
					int offset = _middleTreeObject.size() - midTreeLevel;
					f(midTreeLevel + 1, downIndex, copyId + Eigen::Vector3i(z << offset, y << offset, x << offset));
				}
				else
				{
					if (index < 0)
					{
						for (int zl = 0; zl < 2; ++zl) for (int yl = 0; yl < 2; ++yl) for (int xl = 0; xl < 2; ++xl)
						{
							dest[copyId[0] + zl][copyId[1] + yl][copyId[2] + xl] = nullptr;
						}
						isCreated = false;
						return;
					}
					typename Leaf<LeafData>::LeafNode* thisNodePtr = &_LeafObject.leaf[index];
					for (int zl = 0; zl < 2; ++zl) for (int yl = 0; yl < 2; ++yl) for (int xl = 0; xl < 2; ++xl)
					{
						dest[copyId[0] + zl][copyId[1] + yl][copyId[2] + xl] = thisNodePtr++;
					}
				}
			}
			};
		f(midTreeLevel, index, startId);
		};
	fun(mLevel, treeIndex);

	return isCreated;
}

#if 0
template<class LeafData>
inline bool Octree<LeafData>::mem_recycle(const std::vector<std::pair<size_t, size_t>>& emptyBeginAndLength)
{
	std::vector<std::tuple<size_t, size_t, size_t>>oriId2updatedIdAndLength;
	_LeafObject.leaf.mem_recycle(emptyBeginAndLength, oriId2updatedIdAndLength);
	size_t validLeafnum = this->get_vaild_leafNum();
	size_t freedNum = 0;
	for (const auto& oneLength : oriId2updatedIdAndLength)
		freedNum += std::get<2>(oneLength);
	size_t trimedNum = validLeafnum - freedNum;
	size_t block, index, blockTrimed, indexTrimed;
	_LeafObject.leaf.get_pool_id(validLeafnum, block, index);
	_LeafObject.leaf.get_pool_id(trimedNum, blockTrimed, indexTrimed);
	if (block != blockTrimed)
	{
		for (size_t i = block; i > blockTrimed; i--)
			_LeafObject.leaf.free_pool(i);
	}
	_middleTreeObject.back().treeCountatomic = (trimedNum >> (3 * _leafDepth));
	_middleTreeObject.back().mem_recycle(oriId2updatedIdAndLength);
	return true;
}
#endif

template<class LeafData>
inline int Octree<LeafData>::get_node_without_create_private(const Eigen::Vector3i& coordinate) const
{
	if (coordinate(0) < 0 || coordinate(1) < 0 || coordinate(2) < 0 ||
		coordinate(0) >= 1 << _treeDepth || coordinate(1) >= 1 << _treeDepth || coordinate(2) >= 1 << _treeDepth)
	{
		return NULL;
	}
	int middleTreeSize = _middleTreeObject.size();
	int shiftId = middleTreeSize + _leafDepth;
	int X_Index = coordinate(0) >> shiftId;
	int Y_Index = coordinate(1) >> shiftId;
	int Z_Index = coordinate(2) >> shiftId;
	Z_Index = Z_Index << (_topTreeObject._topTreeDepth << 1);
	Y_Index = Y_Index << _topTreeObject._topTreeDepth;
	int topTreeIndex = Z_Index + Y_Index + X_Index;
	if (topTreeIndex > _topTreeObject.index.size())
	{
		return -1;
	}
	int topTreeIdex = _topTreeObject.index[topTreeIndex];
	if (topTreeIdex < 0)
	{
		return -1;
	}
	int middleIndex = topTreeIdex; int treeShift = 0, middleIndexTemp = 0;
	int xTemp = 0, yTemp = 0, zTemp = 0; int nextIndex(0);
	int shifttemp = 0;
	for (int i = 0; i < middleTreeSize; i++)
	{
		shifttemp = ((middleTreeSize - i) + (_leafDepth - 1));
		xTemp = (coordinate(0) >> shifttemp) & 1;
		yTemp = (coordinate(1) >> shifttemp) & 1;
		zTemp = (coordinate(2) >> shifttemp) & 1;
		treeShift = (zTemp << 2) + (yTemp << 1) + xTemp;
		nextIndex = middleIndex + treeShift;
		if (nextIndex > _middleTreeObject[i].index.size())
		{
			return -1;
		}
		middleIndexTemp = _middleTreeObject[i].index[nextIndex].index;
		if (middleIndexTemp < 0)
		{
			return -1;
		}
		middleIndex = middleIndexTemp;
	}
	treeShift = 0;
	int tempshift = 0;
	for (int leaflayer = 1; leaflayer <= _leafDepth; ++leaflayer)
	{
		treeShift = treeShift << 3;
		tempshift = _leafDepth - leaflayer;
		xTemp = (coordinate(0) >> tempshift) & 1;
		yTemp = (coordinate(1) >> tempshift) & 1;
		zTemp = (coordinate(2) >> tempshift) & 1;
		treeShift += (zTemp << 2) + (yTemp << 1) + (xTemp);
	}
	middleIndex = middleIndex << (3 * (_leafDepth - 1));
	int leafIndex = treeShift + middleIndex;
	return leafIndex;
}

template<class LeafData>
inline int Octree<LeafData>::get_node_without_create_private(const Eigen::Vector3i& coordinate, const typename Leaf<LeafData>::LeafNode* centerleafNode) const
{
	if (centerleafNode == NULL)
	{
		return -1;
	}

	if (coordinate(0) < 0 || coordinate(1) < 0 || coordinate(2) < 0 ||
		coordinate(0) >= 1 << _treeDepth || coordinate(1) >= 1 << _treeDepth || coordinate(2) >= 1 << _treeDepth)
	{
		return -10;
	}

	const Eigen::Vector3i centerVec = centerleafNode->leafCoor.template cast<int>();
	const int& shiftId = _leafDepth;

	//判断是否在相同treeDepth-_leafDepth的节点
	if (!((coordinate(0) >> shiftId) ^ (centerVec(0) >> shiftId)) && !((coordinate(1) >> shiftId) ^ (centerVec(1) >> shiftId)) && !((coordinate(2) >> shiftId) ^ (centerVec(2) >> shiftId)))
	{
		const int& uptreeId = centerleafNode->_parentId;
		int leafid = 0;
		int shifttmp = 0;
		for (int leaflayer = 1; leaflayer <= _leafDepth; ++leaflayer)
		{
			leafid = leafid << 3;
			shifttmp = _leafDepth - leaflayer;
			leafid += ((coordinate(0) >> shifttmp) & 1) + (((coordinate(1) >> shifttmp) & 1) << 1) + (((coordinate(2) >> shifttmp) & 1) << 2);
		}
		leafid += uptreeId;
		if (leafid >= _LeafObject.leaf.size())
		{
			return -1;
		}
		return  leafid;
	}

	int leafindex = get_node_without_create_private(coordinate);
	if (leafindex < 0 || leafindex >= _LeafObject.leaf.size())
	{
		return -1;
	}
	return leafindex;

}

template<class LeafData>
inline int Octree<LeafData>::get_last_midd_node_without_create_private(const Eigen::Vector3i& coordinate) const
{
	if (coordinate(0) < 0 || coordinate(1) < 0 || coordinate(2) < 0 ||
		coordinate(0) >= 1 << _treeDepth || coordinate(1) >= 1 << _treeDepth || coordinate(2) >= 1 << _treeDepth)
	{
		return NULL;
	}
	int middleTreeSize = _middleTreeObject.size();
	int shiftId = middleTreeSize + _leafDepth;
	int X_Index = coordinate(0) >> shiftId;
	int Y_Index = coordinate(1) >> shiftId;
	int Z_Index = coordinate(2) >> shiftId;
	Z_Index = Z_Index << (_topTreeObject._topTreeDepth << 1);
	Y_Index = Y_Index << _topTreeObject._topTreeDepth;
	int topTreeIndex = Z_Index + Y_Index + X_Index;
	if (topTreeIndex > _topTreeObject.index.size())
	{
		return -1;
	}
	int topTreeIdex = _topTreeObject.index[topTreeIndex];
	if (topTreeIdex < 0)
	{
		return -1;
	}
	int middleIndex = topTreeIdex; int treeShift = 0, middleIndexTemp = 0;
	int xTemp = 0, yTemp = 0, zTemp = 0; int nextIndex(0);
	int shifttemp = 0;
	for (int i = 0; i < middleTreeSize; i++)
	{
		shifttemp = ((middleTreeSize - i) + (_leafDepth - 1));
		xTemp = (coordinate(0) >> shifttemp) & 1;
		yTemp = (coordinate(1) >> shifttemp) & 1;
		zTemp = (coordinate(2) >> shifttemp) & 1;
		treeShift = (zTemp << 2) + (yTemp << 1) + xTemp;
		nextIndex = middleIndex + treeShift;
		if (nextIndex > _middleTreeObject[i].index.size())
		{
			return -1;
		}
		middleIndexTemp = _middleTreeObject[i].index[nextIndex].index;
		if (middleIndexTemp < 0)
		{
			return -1;
		}
		middleIndex = middleIndexTemp;
	}
	return nextIndex;
}

template<class LeafData>
inline void Octree<LeafData>::recovery_last_midd_node_parallel_private(const Eigen::Vector3i& coordinate)
{
	if (coordinate(0) < 0 || coordinate(1) < 0 || coordinate(2) < 0 ||
		coordinate(0) >= 1 << _treeDepth || coordinate(1) >= 1 << _treeDepth || coordinate(2) >= 1 << _treeDepth)
	{
		return;
	}
	int middleTreeSize = _middleTreeObject.size();
	int shiftId = middleTreeSize + _leafDepth;
	int X_Index = coordinate(0) >> shiftId;
	int Y_Index = coordinate(1) >> shiftId;
	int Z_Index = coordinate(2) >> shiftId;
	Z_Index = Z_Index << (_topTreeObject._topTreeDepth << 1);
	Y_Index = Y_Index << _topTreeObject._topTreeDepth;
	int topTreeIndex = Z_Index + Y_Index + X_Index;
	if (topTreeIndex > _topTreeObject.index.size())
	{
		return;
	}
	int topTreeIdex = _topTreeObject.index[topTreeIndex];
	if (topTreeIdex < 0)
	{
		return;
	}
	int middleIndex = topTreeIdex; int treeShift = 0, middleIndexTemp = 0;
	int xTemp = 0, yTemp = 0, zTemp = 0; int nextIndex(0);
	int shifttemp = 0;
	for (int i = 0; i < middleTreeSize; i++)
	{
		shifttemp = ((middleTreeSize - i) + (_leafDepth - 1));
		xTemp = (coordinate(0) >> shifttemp) & 1;
		yTemp = (coordinate(1) >> shifttemp) & 1;
		zTemp = (coordinate(2) >> shifttemp) & 1;
		treeShift = (zTemp << 2) + (yTemp << 1) + xTemp;
		nextIndex = middleIndex + treeShift;
		if (nextIndex > _middleTreeObject[i].index.size())
		{
			return;
		}
		middleIndexTemp = _middleTreeObject[i].index[nextIndex].index;
		if (middleIndexTemp < 0)
		{
			return;
		}
		middleIndex = middleIndexTemp;
	}

	int lasetMidIdx = middleTreeSize - 1;
	int recIdx = middleIndex;
	_middleTreeObject[lasetMidIdx].index[nextIndex].index = -1;

	for (int i = 0; i < 8; ++i) {
		_LeafObject.leaf[recIdx + i].leafData.reset();
	}
	recIdx = recIdx >> 3;
	_middleTreeObject[lasetMidIdx].recQueue.push(recIdx);
}

template<class LeafData>
inline const int Octree<LeafData>::get_topindex(const Eigen::Vector3i& coordinate) const
{
	Eigen::Vector3i topId;   int shiftId = _middleTreeObject.size() + _leafDepth;
	topId(0) = coordinate(0) >> shiftId;
	topId(1) = coordinate(1) >> shiftId;
	topId(2) = coordinate(2) >> shiftId;
	topId(2) = topId(2) << (_topTreeObject._topTreeDepth << 1);
	topId(1) = topId(1) << _topTreeObject._topTreeDepth;
	return(topId(2) + topId(1) + topId(0));
}

template<class LeafData>
inline void Octree<LeafData>::get_top_Index(int& treeIndex, bool& isCreate)
{
	if (topTreeIndex >= int(_topTreeObject.index.size()) || topTreeIndex < 0)
	{
		topTreeIndex = -1;
		return;
	}
	int& thisTopTreeIndex = _topTreeObject.index[topTreeIndex];
	topTreeIndex = thisTopTreeIndex;
	if (topTreeIndex < 0)
	{
		isCreate = true;
		int topTreeIdexTemp = _topTreeObject.treeCountatomic.fetch_and_increment();
		thisTopTreeIndex = topTreeIndex = topTreeIdexTemp << 3;
	}
}

template<class LeafData>
inline void Octree<LeafData>::get_top_Index_parallal(int& topTreeIndex, bool& isCreate)
{
	if (topTreeIndex >= int(_topTreeObject.index.size()) || topTreeIndex < 0)
	{
		topTreeIndex = -1;
		return;
	}
	isCreate = false;
	int& thisTopTreeIndex = _topTreeObject.index[topTreeIndex];
	if (thisTopTreeIndex < 0)
	{
		tbb::spin_mutex& thisLock = _topTreeObject.indexLock[topTreeIndex];
		thisLock.lock();
		if (thisTopTreeIndex < 0)
		{
			isCreate = true;
			int topTreeIdexTemp = _topTreeObject.treeCountatomic++;
			thisTopTreeIndex = topTreeIndex = topTreeIdexTemp << 3;
		}
		else
		{
			topTreeIndex = thisTopTreeIndex;
		}
		thisLock.unlock();
		return;
	}
	topTreeIndex = thisTopTreeIndex;
}

template<class LeafData>
inline void Octree<LeafData>::get_down_tree_index(int& upTreeIndex, const Eigen::Vector3i& coordinate, const int& middleTreeDepthNum, bool& isCreate)
{
	Eigen::Vector3i shiftInt; int shiftTemp = _middleTreeObject.size() - middleTreeDepthNum + (_leafDepth - 1);
	int Z = (coordinate(2) >> shiftTemp) & 1;
	int Y = (coordinate(1) >> shiftTemp) & 1;
	int X = (coordinate(0) >> shiftTemp) & 1;
	int TreeIndex = upTreeIndex + X + (Y << 1) + (Z << 2);
	if (TreeIndex < 0)
	{
		upTreeIndex = -1;
		return;
	}
	int& thisTreeIndex = _middleTreeObject[middleTreeDepthNum].index[TreeIndex].index;
	upTreeIndex = thisTreeIndex;
	if (upTreeIndex < 0)
	{
		isCreate = true;
		int tempInt = _middleTreeObject[middleTreeDepthNum].treeCountatomic.fetch_and_increment();
		thisTreeIndex = upTreeIndex = tempInt << 3;
	}
}

template<class LeafData>
inline void Octree<LeafData>::get_down_tree_index_parallel(int& upTreeIndex, const Eigen::Vector3i& coordinate, const int& middleTreeDepthNum, bool& isCreate)
{
	Eigen::Vector3i shiftInt; int shiftTemp = int(_middleTreeObject.size()) - middleTreeDepthNum + (_leafDepth - 1);
	int Z = (coordinate(2) >> shiftTemp) & 1;
	int Y = (coordinate(1) >> shiftTemp) & 1;
	int X = (coordinate(0) >> shiftTemp) & 1;
	int TreeIndex = upTreeIndex | X | (Y << 1) | (Z << 2);
	if (TreeIndex < 0)
	{
		upTreeIndex = -1;
		return;
	}
	isCreate = false;
	auto& thisNode = _middleTreeObject[middleTreeDepthNum].index[TreeIndex];
	if (thisNode.index < 0)
	{

		tbb::spin_mutex& thisLock = thisNode.indexLock;
		thisLock.lock();
		if (thisNode.index < 0)
		{
			if (_middleTreeObject[middleTreeDepthNum].recQueue.empty()) {
				isCreate = true;
				int temp = _middleTreeObject[middleTreeDepthNum].treeCountatomic.fetch_and_increment();
				thisNode.index = upTreeIndex = temp << 3;
			}
			else {
				while (true)
				{
					int temp;
					if (_middleTreeObject[middleTreeDepthNum].recQueue.try_pop(temp))
						break;
					else
						std::this_thread::sleep_for(std::chrono::milliseconds(1000));

					thisNode.index = upTreeIndex = temp << 3;
				}
			}
		}
		else
		{
			upTreeIndex = thisNode.index;
		}
		thisLock.unlock();
		return;
	}
	upTreeIndex = thisNode.index;
}

template<class LeafData>
inline void Octree<LeafData>::get_down_tree_index_without_create(int& upTreeIndex, const Eigen::Vector3i& coordinate, const int& middleTreeDepthNum)
{
	Eigen::Vector3i shiftInt; int shiftTemp = int(_middleTreeObject.size()) - middleTreeDepthNum + (_leafDepth - 1);
	int Z = (coordinate(2) >> shiftTemp) & 1;
	int Y = (coordinate(1) >> shiftTemp) & 1;
	int X = (coordinate(0) >> shiftTemp) & 1;
	int TreeIndex = upTreeIndex | X | (Y << 1) | (Z << 2);
	if (TreeIndex < 0)
	{
		upTreeIndex = -1;
		return;
	}
	auto& thisNode = _middleTreeObject[middleTreeDepthNum].index[TreeIndex];
	if (thisNode.index < 0)
	{
		upTreeIndex = -1;
		return;
	}
	upTreeIndex = thisNode.index;
}

template<class LeafData>
inline void Octree<LeafData>::toleaf(int& downTreeIndex, const Eigen::Vector3i& coordinate, bool& isCreate)
{
	int parentId = downTreeIndex << 3 * (_leafDepth - 1);
	Eigen::Vector3i shiftInt;
	int leafShift = 0;
	int tempshift = 0;
	for (int leaflayer = 1; leaflayer <= _leafDepth; ++leaflayer)
	{
		leafShift = leafShift << 3;
		tempshift = _leafDepth - leaflayer;
		shiftInt(2) = (coordinate(2) >> tempshift) & 1;
		shiftInt(1) = (coordinate(1) >> tempshift) & 1;
		shiftInt(0) = (coordinate(0) >> tempshift) & 1;
		leafShift += ((shiftInt(0)) + (shiftInt(1) << 1) + (shiftInt(2) << 2));
	}
	downTreeIndex = parentId + leafShift;
	if (downTreeIndex < 0)
	{
		downTreeIndex = -1;
		return;
	}

	typename Leaf<LeafData>::LeafNode& thisNode = _LeafObject.leaf[downTreeIndex];
	if ((int)thisNode.leafCoor(0) < 0)
	{
		isCreate = true;
		thisNode.leafCoor = coordinate.cast<short int>();
		thisNode._parentId = parentId;
	}

}

template<class LeafData>
inline void Octree<LeafData>::toleaf_parallel(int& downTreeIndex, const Eigen::Vector3i& coordinate, bool& isCreate)
{
	int parentId = downTreeIndex << (3 * (_leafDepth - 1));
	Eigen::Vector3i shiftInt;
	int leafShift = 0;
	int tempshift = 0;
	for (int leaflayer = 1; leaflayer <= _leafDepth; ++leaflayer)
	{
		leafShift = leafShift << 3;
		tempshift = _leafDepth - leaflayer;
		shiftInt(2) = (coordinate(2) >> tempshift) & 1;
		shiftInt(1) = (coordinate(1) >> tempshift) & 1;
		shiftInt(0) = (coordinate(0) >> tempshift) & 1;
		leafShift += ((shiftInt(0)) + (shiftInt(1) << 1) + (shiftInt(2) << 2));
	}
	downTreeIndex = parentId + leafShift;
	if (downTreeIndex < 0)
	{
		downTreeIndex = -1;
		return;
	}
	typename Leaf<LeafData>::LeafNode& thisNode = _LeafObject.leaf[downTreeIndex];
	if ((int)thisNode.leafCoor(0) < 0)
	{
		thisNode.indexLock.lock();
		if ((int)thisNode.leafCoor(0) < 0)
		{
			isCreate = true;
			thisNode.leafCoor = coordinate.cast<int16_t>();
			thisNode._parentId = parentId;
		}
		thisNode.indexLock.unlock();
	}

	//给第一个兄弟附上ID，方便操作中间层结点可以快速通过其第一个叶子结点的ID快速得到自己的ID
	typename Leaf<LeafData>::LeafNode& firstBrotherNode = _LeafObject.leaf[parentId];
	if ((int)firstBrotherNode.leafCoor(0) < 0)
	{
		firstBrotherNode.indexLock.lock();
		if ((int)firstBrotherNode.leafCoor(0) < 0)
		{
			Eigen::Vector3i coord;
			coord(0) = coordinate(0) - shiftInt(0);
			coord(1) = coordinate(1) - shiftInt(1);
			coord(2) = coordinate(2) - shiftInt(2);
			firstBrotherNode.leafCoor = coord.cast<int16_t>();
			firstBrotherNode._parentId = parentId;
		}
		firstBrotherNode.indexLock.unlock();
	}
}

template<class LeafData>
inline bool Octree<LeafData>::output_tree_prative(std::ofstream& output)
{
	std::cout << "save tree prative" << std::endl;
	if (output.fail())
	{
		std::cout << "tree prative open Path Fail" << std::endl;
		return false;
	}
	output.write((char*)(&_treeDepth), sizeof(int));
	output.write((char*)(&_pointDis), sizeof(float));
	output.write((char*)(&_treeShift(0)), sizeof(Eigen::Vector3f));
	return true;
}

template<class LeafData>
inline bool Octree<LeafData>::read_tree_prative(std::ifstream& input)
{
	std::cout << "read tree prative" << std::endl;
	if (input.fail())
	{
		std::cout << "prative read open fail" << std::endl;
		return false;
	}
	int treeDepth(0);
	input.read((char*)(&treeDepth), sizeof(int));
	_treeDepth = treeDepth;
	float pointDis(0);
	input.read((char*)(&pointDis), sizeof(float));
	_pointDis = pointDis;
	Eigen::Vector3f treeShift; treeShift.setZero();
	input.read((char*)(&treeShift(0)), sizeof(Eigen::Vector3f));
	_treeShift = treeShift;
	return true;
}

template<class LeafData>
inline LeafData* Octree<LeafData>::get_leafdata_firstlayer(const Eigen::Vector3i& coordinate, typename Leaf<LeafData>::LeafNode* centerleafNode, bool& isCreate, int& leafId)
{
	if (centerleafNode == NULL)
	{
		return NULL;
	}

	const int& parentId = centerleafNode->_parentId;
	if (parentId < 0) { return NULL; }
	//计算相对中心叶子的偏移
	Eigen::Vector3i shiftInt;
	int leafShift = 0;
	int tempshift = 0;
	for (int leaflayer = 1; leaflayer <= _leafDepth; ++leaflayer)
	{
		leafShift = leafShift << 3;
		tempshift = _leafDepth - leaflayer;
		shiftInt(2) = (coordinate(2) >> tempshift) & 1;
		shiftInt(1) = (coordinate(1) >> tempshift) & 1;
		shiftInt(0) = (coordinate(0) >> tempshift) & 1;
		leafShift += ((shiftInt(0)) + (shiftInt(1) << 1) + (shiftInt(2) << 2));
	}
	leafId = parentId + leafShift;

	if (leafId < 0)
	{
		leafId = -1;
		return NULL;
	}
	typename Leaf<LeafData>::LeafNode& thisNode = _LeafObject.leaf[leafId];
	if (thisNode.leafCoor(0) < 0)
	{
		thisNode.indexLock.lock();
		if (thisNode.leafCoor(0) < 0)
		{
			isCreate = true;
			thisNode.leafCoor = coordinate.cast<short int>();
			thisNode._parentId = centerleafNode->_parentId;
		}
		thisNode.indexLock.unlock();
	}
	return &thisNode.leafData;
}

template<class LeafData>
inline LeafData* Octree<LeafData>::get_leafdata_secondlayer(const Eigen::Vector3i& coordinate, typename Leaf<LeafData>::LeafNode* centerleafNode, bool& isCreate, int& leafId)
{
	if (centerleafNode == NULL)
	{
		return NULL;
	}

	bool createFlag(false);
	int treeindex = centerleafNode->_parentId;
	get_down_tree_index_parallel(treeindex, coordinate, _middleTreeObject.size() - 1, createFlag);
	if (treeindex >= 0)
	{
		treeindex += (coordinate(0) & 1) + ((coordinate(1) & 1) << 1) + ((coordinate(2) & 1) << 2);
		if (treeindex < 0)
		{
			return NULL;
		}
		typename Leaf<LeafData>::LeafNode& thisNode = _LeafObject.leaf[treeindex];
		if ((int)thisNode.leafCoor(0) < 0)
		{
			thisNode.indexLock.lock();
			if ((int)thisNode.leafCoor(0) < 0)
			{
				isCreate = true;
				thisNode.leafCoor = coordinate.cast<short int>();
				thisNode._parentId = centerleafNode->_parentId;
			}
			thisNode.indexLock.unlock();
		}
		leafId = treeindex;
		return &thisNode.leafData;
	}
	return NULL;
}

template<class LeafData>
inline void Octree<LeafData>::get_down_tree_index_parallel(int& upTreeIndex, const Eigen::Vector3i& coordinate, const int& middleTreeDepthNum, bool& isCreate, MiddleTree::middleTreeNode** pmiddlenode)
{
	Eigen::Vector3i shiftInt; int shiftTemp = int(_middleTreeObject.size()) - middleTreeDepthNum + (_leafDepth - 1);
	int Z = (coordinate(2) >> shiftTemp) & 1;
	int Y = (coordinate(1) >> shiftTemp) & 1;
	int X = (coordinate(0) >> shiftTemp) & 1;
	int TreeIndex = upTreeIndex | X | (Y << 1) | (Z << 2);
	if (TreeIndex < 0)
	{
		upTreeIndex = -1;
		return;
	}
	isCreate = false;
	*pmiddlenode = NULL;
	auto& thisNode = _middleTreeObject[middleTreeDepthNum].index[TreeIndex];
	if (thisNode.index < 0)
	{
		tbb::spin_mutex& thisLock = thisNode.indexLock;
		thisLock.lock();
		if (thisNode.index < 0)
		{
			isCreate = true;
			int temp = _middleTreeObject[middleTreeDepthNum].treeCountatomic++;
			thisNode.index = upTreeIndex = temp << 3;
		}
		else
		{
			upTreeIndex = thisNode.index;
		}
		thisLock.unlock();
		*pmiddlenode = &thisNode;
		return;
	}

	*pmiddlenode = &thisNode;
	upTreeIndex = thisNode.index;
}

template<class LeafData>
inline void Octree<LeafData>::octreeMiddleNodesNeighbors_reset_mem()
{
	_octreeMiddleNodesNeighbors.clear();
	_octreeMiddleNodesNeighbors.resize(_middleTreeObject.back().middleOriNodeNum);
	_middleNodesNeighborsCounter = 0;
}

template<class LeafData>
inline void Octree<LeafData>::octreeMiddleNodesNeighbors_clear()
{
	_octreeMiddleNodesNeighbors.clear();
	_middleNodesNeighborsCounter = 0;
}

template<class LeafData>
inline void Octree<LeafData>::set_node_coord(typename Leaf<LeafData>::LeafNode& leafNode, const Eigen::Vector3i& volumeId, int parentId)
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

template<class LeafData>
inline typename Leaf<LeafData>::LeafNode& Octree<LeafData>::create_leafNode_and_set_coord(MiddleTree::middleTreeNode* middleNode, const Eigen::Vector3i& volumeId, int shift)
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

template<class LeafData>
inline LeafData* Octree<LeafData>::get_neighbor_leafData_by_octreeMiddleNodesNeighbors(MiddleNodeNeighbors& middleNodeNeighbor, const Eigen::Vector3i& currentNodeVolumeId, const Eigen::Vector3i& shiftCoord, MiddleTree::middleTreeNode** neighborMiddLeafNodePtr)
{
	int x, y, z;
	x = currentNodeVolumeId(0) & 1;
	y = currentNodeVolumeId(1) & 1;
	z = currentNodeVolumeId(2) & 1;

	int x1, y1, z1;
	x1 = shiftCoord(0) + x;
	y1 = shiftCoord(1) + y;
	z1 = shiftCoord(2) + z;

	int mX, mY, mZ;
	mX = x1 >> 1;
	mY = y1 >> 1;
	mZ = z1 >> 1;

	int mShift = abs(mX) + abs(mY << 1) + abs(mZ << 2);
	int shift;
	bool tempB(false); int leafId(0);

	switch (mShift)
	{
		//与当前结点是兄弟
	case 0:
		shift = x1 + (y1 << 1) + (z1 << 2);
		*neighborMiddLeafNodePtr = middleNodeNeighbor.currentNode;
		{
			typename Leaf<LeafData>::LeafNode& leafNodeTemp = _LeafObject.leaf[middleNodeNeighbor.currentNode->index + shift];
			if ((int)leafNodeTemp.leafCoor(0) < 0)
				set_node_coord(leafNodeTemp, currentNodeVolumeId + shiftCoord, (*neighborMiddLeafNodePtr)->index);
			return &leafNodeTemp.leafData;
		}
		break;
		//x方向偏移
	case 1:
		if (mX > 0)
		{
			if (middleNodeNeighbor.upperNeighbotPtr[0])
			{
				*neighborMiddLeafNodePtr = middleNodeNeighbor.upperNeighbotPtr[0];
				shift = (x1 & 1) + ((y1 & 1) << 1) + ((z1 & 1) << 2);
				typename Leaf<LeafData>::LeafNode& leafNodeTemp = create_leafNode_and_set_coord(*neighborMiddLeafNodePtr, currentNodeVolumeId + shiftCoord, shift);
				return &leafNodeTemp.leafData;
			}
			else
			{
				LeafData* leafDataTemp;
				if (!((currentNodeVolumeId(0) >> 1) & 1))
				{
					//目标结点的父节点与当前父节点是兄弟结点
					*neighborMiddLeafNodePtr = middleNodeNeighbor.currentNode + 1;
					shift = (x1 & 1) + ((y1 & 1) << 1) + ((z1 & 1) << 2);
					typename Leaf<LeafData>::LeafNode& leafNodeTemp = create_leafNode_and_set_coord(*neighborMiddLeafNodePtr, currentNodeVolumeId + shiftCoord, shift);
					leafDataTemp = &leafNodeTemp.leafData;
				}
				else
					leafDataTemp = &get_node_and_midtree_parallel(shiftCoord + currentNodeVolumeId, tempB, leafId, neighborMiddLeafNodePtr)->leafData;
				middleNodeNeighbor.upperNeighbotPtr[0] = *neighborMiddLeafNodePtr;
				MiddleNodeNeighbors& middleNodeNeighborTemp = get_MiddleNodeNeighbors_of_middleNode(*neighborMiddLeafNodePtr);
				middleNodeNeighborTemp.lowerNeighborPtr[0] = middleNodeNeighbor.currentNode;
				return leafDataTemp;
			}
		}
		else
		{
			if (middleNodeNeighbor.lowerNeighborPtr[0])
			{
				*neighborMiddLeafNodePtr = middleNodeNeighbor.lowerNeighborPtr[0];
				shift = (x1 & 1) + ((y1 & 1) << 1) + ((z1 & 1) << 2);
				typename Leaf<LeafData>::LeafNode& leafNodeTemp = create_leafNode_and_set_coord(*neighborMiddLeafNodePtr, currentNodeVolumeId + shiftCoord, shift);
				return &leafNodeTemp.leafData;
			}
			else
			{
				LeafData* leafDataTemp;
				if ((currentNodeVolumeId(0) >> 1) & 1)
				{
					//目标结点的父节点与当前父节点是兄弟结点
					*neighborMiddLeafNodePtr = middleNodeNeighbor.currentNode - 1;
					shift = (x1 & 1) + ((y1 & 1) << 1) + ((z1 & 1) << 2);
					typename Leaf<LeafData>::LeafNode& leafNodeTemp = create_leafNode_and_set_coord(*neighborMiddLeafNodePtr, currentNodeVolumeId + shiftCoord, shift);
					leafDataTemp = &leafNodeTemp.leafData;
				}
				else
					leafDataTemp = &get_node_and_midtree_parallel(shiftCoord + currentNodeVolumeId, tempB, leafId, neighborMiddLeafNodePtr)->leafData;
				middleNodeNeighbor.lowerNeighborPtr[0] = *neighborMiddLeafNodePtr;
				AdOctree::MiddleNodeNeighbors& middleNodeNeighborTemp = get_MiddleNodeNeighbors_of_middleNode(*neighborMiddLeafNodePtr);
				middleNodeNeighborTemp.upperNeighbotPtr[0] = middleNodeNeighbor.currentNode;
				return leafDataTemp;
			}
		}
		break;
		//y方向偏移
	case 2:
		if (mY > 0)
		{
			if (middleNodeNeighbor.upperNeighbotPtr[1])
			{
				*neighborMiddLeafNodePtr = middleNodeNeighbor.upperNeighbotPtr[1];
				shift = (x1 & 1) + ((y1 & 1) << 1) + ((z1 & 1) << 2);
				typename Leaf<LeafData>::LeafNode& leafNodeTemp = create_leafNode_and_set_coord(*neighborMiddLeafNodePtr, currentNodeVolumeId + shiftCoord, shift);
				return &leafNodeTemp.leafData;
			}
			else
			{
				LeafData* leafDataTemp;
				if (!((currentNodeVolumeId(1) >> 1) & 1))
				{
					//目标结点的父节点与当前父节点是兄弟结点
					*neighborMiddLeafNodePtr = middleNodeNeighbor.currentNode + 2;
					shift = (x1 & 1) + ((y1 & 1) << 1) + ((z1 & 1) << 2);
					typename Leaf<LeafData>::LeafNode& leafNodeTemp = create_leafNode_and_set_coord(*neighborMiddLeafNodePtr, currentNodeVolumeId + shiftCoord, shift);
					leafDataTemp = &leafNodeTemp.leafData;
				}
				else
					leafDataTemp = &get_node_and_midtree_parallel(shiftCoord + currentNodeVolumeId, tempB, leafId, neighborMiddLeafNodePtr)->leafData;
				middleNodeNeighbor.upperNeighbotPtr[1] = *neighborMiddLeafNodePtr;
				AdOctree::MiddleNodeNeighbors& middleNodeNeighborTemp = get_MiddleNodeNeighbors_of_middleNode(*neighborMiddLeafNodePtr);
				middleNodeNeighborTemp.lowerNeighborPtr[1] = middleNodeNeighbor.currentNode;
				return leafDataTemp;
			}
		}
		else
		{
			if (middleNodeNeighbor.lowerNeighborPtr[1])
			{
				*neighborMiddLeafNodePtr = middleNodeNeighbor.lowerNeighborPtr[1];
				shift = (x1 & 1) + ((y1 & 1) << 1) + ((z1 & 1) << 2);
				typename Leaf<LeafData>::LeafNode& leafNodeTemp = create_leafNode_and_set_coord(*neighborMiddLeafNodePtr, currentNodeVolumeId + shiftCoord, shift);
				return &leafNodeTemp.leafData;
			}
			else
			{
				LeafData* leafDataTemp;
				if ((currentNodeVolumeId(1) >> 1) & 1)
				{
					//目标结点的父节点与当前父节点是兄弟结点
					*neighborMiddLeafNodePtr = middleNodeNeighbor.currentNode - 2;
					shift = (x1 & 1) + ((y1 & 1) << 1) + ((z1 & 1) << 2);
					typename Leaf<LeafData>::LeafNode& leafNodeTemp = create_leafNode_and_set_coord(*neighborMiddLeafNodePtr, currentNodeVolumeId + shiftCoord, shift);
					leafDataTemp = &leafNodeTemp.leafData;
				}
				else
					leafDataTemp = &get_node_and_midtree_parallel(shiftCoord + currentNodeVolumeId, tempB, leafId, neighborMiddLeafNodePtr)->leafData;
				middleNodeNeighbor.lowerNeighborPtr[1] = *neighborMiddLeafNodePtr;
				AdOctree::MiddleNodeNeighbors& middleNodeNeighborTemp = get_MiddleNodeNeighbors_of_middleNode(*neighborMiddLeafNodePtr);
				middleNodeNeighborTemp.upperNeighbotPtr[1] = middleNodeNeighbor.currentNode;
				return leafDataTemp;
			}
		}
		break;
		//z方向偏移
	case 4:
		if (mZ > 0)
		{
			if (middleNodeNeighbor.upperNeighbotPtr[2])
			{
				*neighborMiddLeafNodePtr = middleNodeNeighbor.upperNeighbotPtr[2];
				shift = (x1 & 1) + ((y1 & 1) << 1) + ((z1 & 1) << 2);
				typename Leaf<LeafData>::LeafNode& leafNodeTemp = create_leafNode_and_set_coord(*neighborMiddLeafNodePtr, currentNodeVolumeId + shiftCoord, shift);
				return &leafNodeTemp.leafData;
			}
			else
			{
				LeafData* leafDataTemp;
				if (!((currentNodeVolumeId(2) >> 1) & 1))
				{
					//目标结点的父节点与当前父节点是兄弟结点
					*neighborMiddLeafNodePtr = middleNodeNeighbor.currentNode + 4;
					shift = (x1 & 1) + ((y1 & 1) << 1) + ((z1 & 1) << 2);
					typename Leaf<LeafData>::LeafNode& leafNodeTemp = create_leafNode_and_set_coord(*neighborMiddLeafNodePtr, currentNodeVolumeId + shiftCoord, shift);
					leafDataTemp = &leafNodeTemp.leafData;
				}
				else
					leafDataTemp = &get_node_and_midtree_parallel(shiftCoord + currentNodeVolumeId, tempB, leafId, neighborMiddLeafNodePtr)->leafData;
				middleNodeNeighbor.upperNeighbotPtr[2] = *neighborMiddLeafNodePtr;
				AdOctree::MiddleNodeNeighbors& middleNodeNeighborTemp = get_MiddleNodeNeighbors_of_middleNode(*neighborMiddLeafNodePtr);
				middleNodeNeighborTemp.lowerNeighborPtr[2] = middleNodeNeighbor.currentNode;
				return leafDataTemp;
			}
		}
		else
		{
			if (middleNodeNeighbor.lowerNeighborPtr[2])
			{
				*neighborMiddLeafNodePtr = middleNodeNeighbor.lowerNeighborPtr[2];
				shift = (x1 & 1) + ((y1 & 1) << 1) + ((z1 & 1) << 2);
				typename Leaf<LeafData>::LeafNode& leafNodeTemp = create_leafNode_and_set_coord(*neighborMiddLeafNodePtr, currentNodeVolumeId + shiftCoord, shift);
				return &leafNodeTemp.leafData;
			}
			else
			{
				LeafData* leafDataTemp;
				if ((currentNodeVolumeId(2) >> 1) & 1)
				{
					//目标结点的父节点与当前父节点是兄弟结点
					*neighborMiddLeafNodePtr = middleNodeNeighbor.currentNode - 4;
					shift = (x1 & 1) + ((y1 & 1) << 1) + ((z1 & 1) << 2);
					typename Leaf<LeafData>::LeafNode& leafNodeTemp = create_leafNode_and_set_coord(*neighborMiddLeafNodePtr, currentNodeVolumeId + shiftCoord, shift);
					leafDataTemp = &leafNodeTemp.leafData;
				}
				else
					leafDataTemp = &get_node_and_midtree_parallel(shiftCoord + currentNodeVolumeId, tempB, leafId, neighborMiddLeafNodePtr)->leafData;
				middleNodeNeighbor.lowerNeighborPtr[2] = *neighborMiddLeafNodePtr;
				AdOctree::MiddleNodeNeighbors& middleNodeNeighborTemp = get_MiddleNodeNeighbors_of_middleNode(*neighborMiddLeafNodePtr);
				middleNodeNeighborTemp.upperNeighbotPtr[2] = middleNodeNeighbor.currentNode;
				return leafDataTemp;
			}
		}
		break;
		//其他偏移
	default:
		LeafData* leafDataTemp = &get_node_and_midtree_parallel(shiftCoord + currentNodeVolumeId, tempB, leafId, neighborMiddLeafNodePtr)->leafData;
		get_MiddleNodeNeighbors_of_middleNode(*neighborMiddLeafNodePtr);
		return leafDataTemp;
		break;
	}
}

template<class LeafData>
inline const LeafData* Octree<LeafData>::get_neighbor_leafData_without_create_by_octreeMiddleNodesNeighbors(const MiddleNodeNeighbors* middleNodeNeighbor, const Eigen::Vector3i& currentNodeVolumeId, const Eigen::Vector3i& shiftCoord) const
{
	int x, y, z;
	int x1, y1, z1;
	int mX, mY, mZ;
	int mShift;
	if (middleNodeNeighbor && middleNodeNeighbor->currentNode && middleNodeNeighbor->currentNode->index >= 0)
	{
		x = currentNodeVolumeId(0) & 1;
		y = currentNodeVolumeId(1) & 1;
		z = currentNodeVolumeId(2) & 1;

		x1 = shiftCoord(0) + x;
		y1 = shiftCoord(1) + y;
		z1 = shiftCoord(2) + z;

		mX = x1 >> 1;
		mY = y1 >> 1;
		mZ = z1 >> 1;

		mShift = abs(mX) + abs(mY << 1) + abs(mZ << 2);
	}
	else
		mShift = -1;
	int shift;
	MiddleTree::middleTreeNode* neighborMiddLeafNodePtr = NULL;
	switch (mShift)
	{
		//与当前结点是兄弟
	case 0:
		shift = x1 + (y1 << 1) + (z1 << 2);
		return &_LeafObject.leaf[middleNodeNeighbor->currentNode->index + shift].leafData;
		break;
		//x方向偏移
	case 1:
		if (mX > 0)
		{
			if (neighborMiddLeafNodePtr = middleNodeNeighbor->upperNeighbotPtr[0])
			{
				shift = (x1 & 1) + ((y1 & 1) << 1) + ((z1 & 1) << 2);
				return neighborMiddLeafNodePtr->index >= 0 ? &(_LeafObject.leaf[neighborMiddLeafNodePtr->index + shift]).leafData : NULL;
			}
			else
				return get_node_without_create(currentNodeVolumeId + shiftCoord);
		}
		else
		{
			if (neighborMiddLeafNodePtr = middleNodeNeighbor->lowerNeighborPtr[0])
			{
				shift = (x1 & 1) + ((y1 & 1) << 1) + ((z1 & 1) << 2);
				return neighborMiddLeafNodePtr->index >= 0 ? &(_LeafObject.leaf[neighborMiddLeafNodePtr->index + shift]).leafData : NULL;
			}
			else
				return get_node_without_create(currentNodeVolumeId + shiftCoord);
		}
		break;
		//y方向偏移
	case 2:
		if (mY > 0)
		{
			if (neighborMiddLeafNodePtr = middleNodeNeighbor->upperNeighbotPtr[1])
			{
				shift = (x1 & 1) + ((y1 & 1) << 1) + ((z1 & 1) << 2);
				return neighborMiddLeafNodePtr->index >= 0 ? &(_LeafObject.leaf[neighborMiddLeafNodePtr->index + shift]).leafData : NULL;
			}
			else
				return get_node_without_create(currentNodeVolumeId + shiftCoord);
		}
		else
		{
			if (neighborMiddLeafNodePtr = middleNodeNeighbor->lowerNeighborPtr[1])
			{
				shift = (x1 & 1) + ((y1 & 1) << 1) + ((z1 & 1) << 2);
				return neighborMiddLeafNodePtr->index >= 0 ? &(_LeafObject.leaf[neighborMiddLeafNodePtr->index + shift]).leafData : NULL;
			}
			else
				return get_node_without_create(currentNodeVolumeId + shiftCoord);
		}
		break;
	case 4:
		if (mZ > 0)
		{
			if (neighborMiddLeafNodePtr = middleNodeNeighbor->upperNeighbotPtr[2])
			{
				shift = (x1 & 1) + ((y1 & 1) << 1) + ((z1 & 1) << 2);
				return neighborMiddLeafNodePtr->index >= 0 ? &(_LeafObject.leaf[neighborMiddLeafNodePtr->index + shift]).leafData : NULL;
			}
			else
				return get_node_without_create(currentNodeVolumeId + shiftCoord);
		}
		else
		{
			if (neighborMiddLeafNodePtr = middleNodeNeighbor->lowerNeighborPtr[2])
			{
				shift = (x1 & 1) + ((y1 & 1) << 1) + ((z1 & 1) << 2);
				return neighborMiddLeafNodePtr->index >= 0 ? &(_LeafObject.leaf[neighborMiddLeafNodePtr->index + shift]).leafData : NULL;
			}
			else
				return get_node_without_create(currentNodeVolumeId + shiftCoord);
		}
		break;
	default:
		return get_node_without_create(currentNodeVolumeId + shiftCoord);
		break;
	}
}

template<class LeafData>
inline void Octree<LeafData>::get_neighbors3_of_currentNode_by_octreeMiddleNodesNeighbors(MiddleNodeNeighbors& middleNodeNeighbor, const Eigen::Vector3i& currentNodeVolumeId, typename Leaf<LeafData>::LeafNode* neighbor3NodePtr[][3][3], MiddleTree::middleTreeNode* neighbor3MiddleNodePtr[][3][3])
{
	if (!middleNodeNeighbor.currentNode)
		return;
	int firstBrotherNodeIndex = middleNodeNeighbor.currentNode->index;
	if (firstBrotherNodeIndex < 0)
		return;

	int i, j, k, x1, y1, z1, x2, y2, z2;
	x1 = currentNodeVolumeId(0) & 1;
	y1 = currentNodeVolumeId(1) & 1;
	z1 = currentNodeVolumeId(2) & 1;
	x2 = (~x1) & 1;
	y2 = (~y1) & 1;
	z2 = (~z1) & 1;

	typename Leaf<LeafData>::LeafNode* firstBrotherNodePtr = &_LeafObject.leaf[firstBrotherNodeIndex];

	//<可能因为firstBrotherNodePtr同时被读写导致firstBrotherNodeVolumeId拷贝错误
	firstBrotherNodePtr->indexLock.lock();
	const Eigen::Vector3i firstBrotherNodeVolumeId = firstBrotherNodePtr->leafCoor.template cast<int>();
	firstBrotherNodePtr->indexLock.unlock();
	for (i = 0; i < 2; ++i) for (j = 0; j < 2; ++j) for (k = 0; k < 2; ++k)
	{
		neighbor3NodePtr[x2 + i][y2 + j][z2 + k] = firstBrotherNodePtr + (i + (j << 1) + (k << 2));
		set_node_coord(*neighbor3NodePtr[x2 + i][y2 + j][z2 + k], firstBrotherNodeVolumeId + Eigen::Vector3i(i, j, k), firstBrotherNodeIndex);

		neighbor3MiddleNodePtr[x2 + i][y2 + j][z2 + k] = middleNodeNeighbor.currentNode;
	}

	//通过面连接设置邻域
	//X方向的面
	i = x1 << 1;
	MiddleTree::middleTreeNode* neighborMiddleNodePtr = i ? middleNodeNeighbor.upperNeighbotPtr[0] : middleNodeNeighbor.lowerNeighborPtr[0];

	if (!neighborMiddleNodePtr)
	{
		if (i)
			get_neighbor_leafData_by_octreeMiddleNodesNeighbors(middleNodeNeighbor, firstBrotherNodeVolumeId, Eigen::Vector3i(2, 0, 0), &neighborMiddleNodePtr);
		else
			get_neighbor_leafData_by_octreeMiddleNodesNeighbors(middleNodeNeighbor, firstBrotherNodeVolumeId, Eigen::Vector3i(-2, 0, 0), &neighborMiddleNodePtr);
	}
	if (neighborMiddleNodePtr->index < 0)
	{
		if (i)
			create_leafNode_for_midtree_node(neighborMiddleNodePtr, firstBrotherNodeVolumeId + Eigen::Vector3i(2, 0, 0));
		else
			create_leafNode_for_midtree_node(neighborMiddleNodePtr, firstBrotherNodeVolumeId + Eigen::Vector3i(-2, 0, 0));
	}

	typename Leaf<LeafData>::LeafNode* tempFirstBrotherNodePtr = &_LeafObject.leaf[neighborMiddleNodePtr->index];
	const Eigen::Vector3i tempFirstBrotherNodeVolumeId_0 = tempFirstBrotherNodePtr->leafCoor.template cast<int>();//可能因为leafCoor同时被读写导致tempFirstBrotherNodeVolumeId_0拷贝错误
	if (tempFirstBrotherNodeVolumeId_0(0) < 0 || tempFirstBrotherNodeVolumeId_0(1) < 0 || tempFirstBrotherNodeVolumeId_0(2) < 0)
	{
		tempFirstBrotherNodeVolumeId_0.const_cast_derived() = i ? firstBrotherNodeVolumeId + Eigen::Vector3i(2, 0, 0)
			: firstBrotherNodeVolumeId + Eigen::Vector3i(-2, 0, 0);
		set_node_coord(*tempFirstBrotherNodePtr, tempFirstBrotherNodeVolumeId_0, neighborMiddleNodePtr->index);
	}
	for (j = 0; j < 2; j++) for (k = 0; k < 2; k++)
	{
		neighbor3NodePtr[i][j + y2][k + z2] = tempFirstBrotherNodePtr + (x2 + (j << 1) + (k << 2));
		set_node_coord(*neighbor3NodePtr[i][j + y2][k + z2], tempFirstBrotherNodeVolumeId_0 + Eigen::Vector3i(x2, j, k), neighborMiddleNodePtr->index);
		neighbor3MiddleNodePtr[i][j + y2][k + z2] = neighborMiddleNodePtr;
	}

	//Y方向的面
	j = y1 << 1;
	neighborMiddleNodePtr = j ? middleNodeNeighbor.upperNeighbotPtr[1] : middleNodeNeighbor.lowerNeighborPtr[1];
	if (!neighborMiddleNodePtr)
	{
		if (j)
			get_neighbor_leafData_by_octreeMiddleNodesNeighbors(middleNodeNeighbor, firstBrotherNodeVolumeId, Eigen::Vector3i(0, 2, 0), &neighborMiddleNodePtr);
		else
			get_neighbor_leafData_by_octreeMiddleNodesNeighbors(middleNodeNeighbor, firstBrotherNodeVolumeId, Eigen::Vector3i(0, -2, 0), &neighborMiddleNodePtr);
	}
	else if (neighborMiddleNodePtr->index < 0)
	{
		if (j)
			create_leafNode_for_midtree_node(neighborMiddleNodePtr, firstBrotherNodeVolumeId + Eigen::Vector3i(0, 2, 0));
		else
			create_leafNode_for_midtree_node(neighborMiddleNodePtr, firstBrotherNodeVolumeId + Eigen::Vector3i(0, -2, 0));
	}
	tempFirstBrotherNodePtr = &_LeafObject.leaf[neighborMiddleNodePtr->index];
	const Eigen::Vector3i tempFirstBrotherNodeVolumeId_1 = tempFirstBrotherNodePtr->leafCoor.template cast<int>();
	if (tempFirstBrotherNodeVolumeId_1(0) < 0 || tempFirstBrotherNodeVolumeId_1(1) < 0 || tempFirstBrotherNodeVolumeId_1(2) < 0)
	{
		tempFirstBrotherNodeVolumeId_1.const_cast_derived() = j ? firstBrotherNodeVolumeId + Eigen::Vector3i(0, 2, 0)
			: firstBrotherNodeVolumeId + Eigen::Vector3i(0, -2, 0);
		set_node_coord(*tempFirstBrotherNodePtr, tempFirstBrotherNodeVolumeId_1, neighborMiddleNodePtr->index);
	}
	for (i = 0; i < 2; i++) for (k = 0; k < 2; k++)
	{
		neighbor3NodePtr[i + x2][j][k + z2] = tempFirstBrotherNodePtr + (i + (y2 << 1) + (k << 2));
		set_node_coord(*neighbor3NodePtr[i + x2][j][k + z2], tempFirstBrotherNodeVolumeId_1 + Eigen::Vector3i(i, y2, k), neighborMiddleNodePtr->index);
		neighbor3MiddleNodePtr[i + x2][j][k + z2] = neighborMiddleNodePtr;
	}

	//Z方向的面
	k = z1 << 1;
	neighborMiddleNodePtr = k ? middleNodeNeighbor.upperNeighbotPtr[2] : middleNodeNeighbor.lowerNeighborPtr[2];
	if (!neighborMiddleNodePtr)
	{
		if (k)
			get_neighbor_leafData_by_octreeMiddleNodesNeighbors(middleNodeNeighbor, firstBrotherNodeVolumeId, Eigen::Vector3i(0, 0, 2), &neighborMiddleNodePtr);
		else
			get_neighbor_leafData_by_octreeMiddleNodesNeighbors(middleNodeNeighbor, firstBrotherNodeVolumeId, Eigen::Vector3i(0, 0, -2), &neighborMiddleNodePtr);
	}
	else if (neighborMiddleNodePtr->index < 0)
	{
		if (k)
			create_leafNode_for_midtree_node(neighborMiddleNodePtr, firstBrotherNodeVolumeId + Eigen::Vector3i(0, 0, 2));
		else
			create_leafNode_for_midtree_node(neighborMiddleNodePtr, firstBrotherNodeVolumeId + Eigen::Vector3i(0, 0, -2));
	}
	tempFirstBrotherNodePtr = &_LeafObject.leaf[neighborMiddleNodePtr->index];
	const Eigen::Vector3i tempFirstBrotherNodeVolumeId_2 = tempFirstBrotherNodePtr->leafCoor.template cast<int>();//可能因为leafCoor同时被读写导致tempFirstBrotherNodeVolumeId_2拷贝错误
	if (tempFirstBrotherNodeVolumeId_2(0) < 0 || tempFirstBrotherNodeVolumeId_2(1) < 0 || tempFirstBrotherNodeVolumeId_2(2) < 0)
	{
		tempFirstBrotherNodeVolumeId_2.const_cast_derived() = k ? firstBrotherNodeVolumeId + Eigen::Vector3i(0, 0, 2)
			: firstBrotherNodeVolumeId + Eigen::Vector3i(0, 0, -2);
		set_node_coord(*tempFirstBrotherNodePtr, tempFirstBrotherNodeVolumeId_2, neighborMiddleNodePtr->index);
	}
	for (i = 0; i < 2; i++) for (j = 0; j < 2; j++)
	{
		neighbor3NodePtr[i + x2][j + y2][k] = tempFirstBrotherNodePtr + (i + (j << 1) + (z2 << 2));
		set_node_coord(*neighbor3NodePtr[i + x2][j + y2][k], tempFirstBrotherNodeVolumeId_2 + Eigen::Vector3i(i, j, z2), neighborMiddleNodePtr->index);
		neighbor3MiddleNodePtr[i + x2][j + y2][k] = neighborMiddleNodePtr;
	}

	//通过边连接设置邻域
	int shiftX, shiftY, shiftZ;
	shiftX = (x1 << 1) ? 2 : -2;
	shiftY = (y1 << 1) ? 2 : -2;
	shiftZ = (z1 << 1) ? 2 : -2;
	bool isCreate; int leafId;

	i = x1 << 1;	j = y1 << 1;
	tempFirstBrotherNodePtr = get_node_and_midtree_parallel(firstBrotherNodeVolumeId + Eigen::Vector3i(shiftX, shiftY, 0), isCreate, leafId, &neighborMiddleNodePtr);
	get_MiddleNodeNeighbors_of_middleNode(neighborMiddleNodePtr);
	tempFirstBrotherNodePtr->indexLock.lock();
	const Eigen::Vector3i tempFirstBrotherNodeVolumeId_3 = tempFirstBrotherNodePtr->leafCoor.template cast<int>();
	tempFirstBrotherNodePtr->indexLock.unlock();
	for (k = 0; k < 2; ++k)
	{
		neighbor3NodePtr[i][j][k + z2] = tempFirstBrotherNodePtr + (x2 + (y2 << 1) + (k << 2));
		set_node_coord(*neighbor3NodePtr[i][j][k + z2], tempFirstBrotherNodeVolumeId_3 + Eigen::Vector3i(x2, y2, k), neighborMiddleNodePtr->index);

		neighbor3MiddleNodePtr[i][j][k + z2] = neighborMiddleNodePtr;
	}

	i = x1 << 1; k = z1 << 1;
	tempFirstBrotherNodePtr = get_node_and_midtree_parallel(firstBrotherNodeVolumeId + Eigen::Vector3i(shiftX, 0, shiftZ), isCreate, leafId, &neighborMiddleNodePtr);
	get_MiddleNodeNeighbors_of_middleNode(neighborMiddleNodePtr);
	tempFirstBrotherNodePtr->indexLock.lock();
	const Eigen::Vector3i tempFirstBrotherNodeVolumeId_4 = tempFirstBrotherNodePtr->leafCoor.template cast<int>();
	tempFirstBrotherNodePtr->indexLock.unlock();
	for (j = 0; j < 2; ++j)
	{
		neighbor3NodePtr[i][j + y2][k] = tempFirstBrotherNodePtr + (x2 + (j << 1) + (z2 << 2));
		set_node_coord(*neighbor3NodePtr[i][j + y2][k], tempFirstBrotherNodeVolumeId_4 + Eigen::Vector3i(x2, j, z2), neighborMiddleNodePtr->index);

		neighbor3MiddleNodePtr[i][j + y2][k] = neighborMiddleNodePtr;
	}

	j = y1 << 1; k = z1 << 1;
	tempFirstBrotherNodePtr = get_node_and_midtree_parallel(firstBrotherNodeVolumeId + Eigen::Vector3i(0, shiftY, shiftZ), isCreate, leafId, &neighborMiddleNodePtr);
	get_MiddleNodeNeighbors_of_middleNode(neighborMiddleNodePtr);
	tempFirstBrotherNodePtr->indexLock.lock();
	const Eigen::Vector3i tempFirstBrotherNodeVolumeId_5 = tempFirstBrotherNodePtr->leafCoor.template cast<int>();
	tempFirstBrotherNodePtr->indexLock.unlock();
	for (i = 0; i < 2; ++i)
	{
		neighbor3NodePtr[i + x2][j][k] = tempFirstBrotherNodePtr + (i + (y2 << 1) + (z2 << 2));
		set_node_coord(*neighbor3NodePtr[i + x2][j][k], tempFirstBrotherNodeVolumeId_5 + Eigen::Vector3i(i, y2, z2), neighborMiddleNodePtr->index);

		neighbor3MiddleNodePtr[i + x2][j][k] = neighborMiddleNodePtr;
	}

	//通过角点连接设置邻域
	i = x1 << 1;	j = y1 << 1;	k = z1 << 1;
	shiftX = i ? 1 : -1;
	shiftY = j ? 1 : -1;
	shiftZ = k ? 1 : -1;
	neighbor3NodePtr[i][j][k] = get_node_and_midtree_parallel(currentNodeVolumeId + Eigen::Vector3i(shiftX, shiftY, shiftZ), isCreate, leafId, &neighborMiddleNodePtr);
	get_MiddleNodeNeighbors_of_middleNode(neighborMiddleNodePtr);
	neighbor3MiddleNodePtr[i][j][k] = neighborMiddleNodePtr;
}

template<class LeafData>
inline void Octree<LeafData>::get_leafData_of_neighbors3(MiddleNodeNeighbors& middleNodeNeighbor, const Eigen::Vector3i& currentNodeVolumeId, LeafData* neighbor3LeafDataPtr[][3][3], MiddleTree::middleTreeNode* neighbor3MiddleNodePtr[][3][3])
{
	typename Leaf<LeafData>::LeafNode* neighbor3NodePtr[3][3][3];
	get_neighbors3_of_currentNode_by_octreeMiddleNodesNeighbors(middleNodeNeighbor, currentNodeVolumeId, neighbor3NodePtr, neighbor3MiddleNodePtr);

	for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j)for (int k = 0; k < 3; ++k)
	{
		neighbor3LeafDataPtr[i][j][k] = &neighbor3NodePtr[i][j][k]->leafData;
	}
}

template<class LeafData>
inline void Octree<LeafData>::add_neighbors_for_middleNodeNeighbor(MiddleNodeNeighbors& middleNodeNeighbor)
{
	if (middleNodeNeighbor.currentNode->index < 0)
		return;
	Eigen::Vector3i	thisMiddleNodeCoord = _LeafObject.leaf[middleNodeNeighbor.currentNode->index].leafCoor.template cast<int>();
	thisMiddleNodeCoord(0) >>= 1;
	thisMiddleNodeCoord(1) >>= 1;
	thisMiddleNodeCoord(2) >>= 1;

	MiddleTree::middleTreeNode* middleNodeTemp;
	Eigen::Vector3i middleNodeCoordTemp;
	if (!middleNodeNeighbor.upperNeighbotPtr[0])
	{
		if (!(thisMiddleNodeCoord(0) & 1))
		{
			middleNodeTemp = middleNodeNeighbor.currentNode + 1;
		}
		else
		{
			middleNodeCoordTemp = thisMiddleNodeCoord;
			++middleNodeCoordTemp(0);
			get_midtree_without_create_parallel(middleNodeCoordTemp, &middleNodeTemp);
		}
		if (middleNodeTemp)
		{
			middleNodeNeighbor.upperNeighbotPtr[0] = middleNodeTemp;
			MiddleNodeNeighbors& middleNodeNeighborTemp = get_MiddleNodeNeighbors_of_middleNode(middleNodeTemp);
			middleNodeNeighborTemp.lowerNeighborPtr[0] = middleNodeNeighbor.currentNode;
		}
	}
	if (!middleNodeNeighbor.upperNeighbotPtr[1])
	{
		if (!(thisMiddleNodeCoord(1) & 1))
		{
			middleNodeTemp = middleNodeNeighbor.currentNode + 2;
		}
		else
		{
			middleNodeCoordTemp = thisMiddleNodeCoord;
			++middleNodeCoordTemp(1);
			get_midtree_without_create_parallel(middleNodeCoordTemp, &middleNodeTemp);
		}
		if (middleNodeTemp)
		{
			middleNodeNeighbor.upperNeighbotPtr[1] = middleNodeTemp;
			MiddleNodeNeighbors& middleNodeNeighborTemp = get_MiddleNodeNeighbors_of_middleNode(middleNodeTemp);
			middleNodeNeighborTemp.lowerNeighborPtr[1] = middleNodeNeighbor.currentNode;
		}
	}
	if (!middleNodeNeighbor.upperNeighbotPtr[2])
	{
		if (!(thisMiddleNodeCoord(2) & 1))
		{
			middleNodeTemp = middleNodeNeighbor.currentNode + 4;
		}
		else
		{
			middleNodeCoordTemp = thisMiddleNodeCoord;
			++middleNodeCoordTemp(2);
			get_midtree_without_create_parallel(middleNodeCoordTemp, &middleNodeTemp);
		}
		if (middleNodeTemp)
		{
			middleNodeNeighbor.upperNeighbotPtr[2] = middleNodeTemp;
			MiddleNodeNeighbors& middleNodeNeighborTemp = get_MiddleNodeNeighbors_of_middleNode(middleNodeTemp);
			middleNodeNeighborTemp.lowerNeighborPtr[2] = middleNodeNeighbor.currentNode;
		}
	}
	if (!middleNodeNeighbor.lowerNeighborPtr[0])
	{
		if (thisMiddleNodeCoord(0) & 1)
		{
			middleNodeTemp = middleNodeNeighbor.currentNode - 1;
		}
		else
		{
			middleNodeCoordTemp = thisMiddleNodeCoord;
			--middleNodeCoordTemp(0);
			get_midtree_without_create_parallel(middleNodeCoordTemp, &middleNodeTemp);
		}
		if (middleNodeTemp)
		{
			middleNodeNeighbor.lowerNeighborPtr[0] = middleNodeTemp;
			MiddleNodeNeighbors& middleNodeNeighborTemp = get_MiddleNodeNeighbors_of_middleNode(middleNodeTemp);
			middleNodeNeighborTemp.upperNeighbotPtr[0] = middleNodeNeighbor.currentNode;
		}
	}
	if (!middleNodeNeighbor.lowerNeighborPtr[1])
	{
		if (thisMiddleNodeCoord(1) & 1)
		{
			middleNodeTemp = middleNodeNeighbor.currentNode - 2;
		}
		else
		{
			middleNodeCoordTemp = thisMiddleNodeCoord;
			--middleNodeCoordTemp(1);
			get_midtree_without_create_parallel(middleNodeCoordTemp, &middleNodeTemp);
		}
		if (middleNodeTemp)
		{
			middleNodeNeighbor.lowerNeighborPtr[1] = middleNodeTemp;
			MiddleNodeNeighbors& middleNodeNeighborTemp = get_MiddleNodeNeighbors_of_middleNode(middleNodeTemp);
			middleNodeNeighborTemp.upperNeighbotPtr[1] = middleNodeNeighbor.currentNode;
		}
	}
	if (!middleNodeNeighbor.lowerNeighborPtr[2])
	{
		if (thisMiddleNodeCoord(2) & 1)
		{
			middleNodeTemp = middleNodeNeighbor.currentNode - 4;
		}
		else
		{
			middleNodeCoordTemp = thisMiddleNodeCoord;
			--middleNodeCoordTemp(2);
			get_midtree_without_create_parallel(middleNodeCoordTemp, &middleNodeTemp);
		}
		if (middleNodeTemp)
		{
			middleNodeNeighbor.lowerNeighborPtr[2] = middleNodeTemp;
			MiddleNodeNeighbors& middleNodeNeighborTemp = get_MiddleNodeNeighbors_of_middleNode(middleNodeTemp);
			middleNodeNeighborTemp.upperNeighbotPtr[2] = middleNodeNeighbor.currentNode;
		}
	}
}

template<class LeafData>
inline MiddleNodeNeighbors& Octree<LeafData>::get_MiddleNodeNeighbors_of_middleNode(MiddleTree::middleTreeNode* middleNode)
{
	int& indexInMiddleNodesNeighbor = middleNode->_idInChangeVect;
	if (indexInMiddleNodesNeighbor < 0)
	{
		middleNode->indexLock.lock();
		if (middleNode->_idInChangeVect < 0)
		{
			int index = _middleNodesNeighborsCounter++;
			middleNode->_idInChangeVect = index;
			_octreeMiddleNodesNeighbors[indexInMiddleNodesNeighbor].currentNode = middleNode;
		}
		middleNode->indexLock.unlock();
	}
	return _octreeMiddleNodesNeighbors[indexInMiddleNodesNeighbor];
}

template<class LeafData>
inline const MiddleNodeNeighbors* Octree<LeafData>::get_MiddleNodeNeighbors_of_middleNode(const MiddleTree::middleTreeNode* middleNode) const
{
	if (!middleNode)
		return NULL;
	int indexInMiddleNodesNeighbor = middleNode->_idInChangeVect;
	if (indexInMiddleNodesNeighbor < 0)
		return NULL;
	return &_octreeMiddleNodesNeighbors[indexInMiddleNodesNeighbor];
}






