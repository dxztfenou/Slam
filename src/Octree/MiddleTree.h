#pragma once
#include <tbb/spin_mutex.h>
#include <tbb/concurrent_queue.h>
#include <string>
#include <fstream>

#include "leafPool.hpp"

class MiddleTree
{
public:
	struct middleTreeNode
	{
		middleTreeNode();
		middleTreeNode(const middleTreeNode& from);
		middleTreeNode& operator=(const middleTreeNode& from);

		bool set_update();
		bool set_update_without_lock();

		bool need_update();
		bool isNeed_updata_and_reset_updata();

		void reset_update();
		void set_idInChangeVect(int id);

		int index;
		tbb::spin_mutex indexLock;
		bool _isupdate;
		int _idInChangeVect;//记录其邻域信息在_octreeMiddleNodesNeighbors中的位置
	};

public:
	///构造函数
	MiddleTree();
	MiddleTree(const MiddleTree& from);
	MiddleTree& operator= (const MiddleTree& from);

	//初始化初始分配节点的个数，oriNodeNumExpontial为以2为底的指数,默认为20
	void init(unsigned oriNodeNumExponential = 20);

	///清洗中间树内存
	void reset_mem();

	/**  \brief 用于写出该层数，名字默认
	*   \param[in] path                               输出路径，文件名字默认为middle%d.txt
	*   \param[in] treeId                             该层树的id
	*/
	bool save_tree(const std::string& path, const int treeId) const;

	/**  \brief 用于读入该层树，名字默认
	*   \param[in] path                               读入路径，文件名字默认为middle%d.txt
	*   \param[in] treeId                             该层树的id
	*/
	bool read_tree(const std::string& path, const int treeId);

	/**  \brief 用于二进制保存这层树
	*   \param[in] output                             输出对象
	*/
	bool save_tree_binary(std::ofstream& output);

	/**  \brief 用于二进制保存这层树
	*   \param[in] input                              读入对象
	*/
	bool read_tree_binary(std::ifstream& input);

	/**  \brief 输出中间树节点
   *   \param[in] path                               输出路径
   *   \param[in] if_intensive                       true则只输出有效节点false则输出所有节点
   */
	const void printf_out(const std::string& path, bool ifIntensive) const;

	/**  \brief 手动释放树中分配的内存
	 */
	void clear();

public:
	int middleOriNodeNum;///<中间数原始个数为1<<20个
	leafPool<middleTreeNode> index;
	std::atomic<int> treeCountatomic;///<下层数计数用于tbb并行
	tbb::concurrent_queue<int> recQueue; ///< 回收队列
};
