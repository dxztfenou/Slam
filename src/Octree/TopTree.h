#pragma once
#include <vector>
#include <tbb/spin_mutex.h>
#include <atomic>

class TopTree
{
public:
	TopTree& operator=(const TopTree& originTopTree);
	~TopTree();

	void init(int topTreeDepth = 8);
	void reset_mem(); ///<清理顶层数内存
	/**  \brief 用于写出该层数，名字默认
	*   \param[in] path                               输出路径，文件名字默认为toptree.txt
	*/
	bool save_tree(const std::string& path);

	/**  \brief 用于读入该层树，名字默认
	*   \param[in] path                               读入路径，文件名字默认为toptree.txt
	*/
	bool read_tree(const std::string& path);

	/**  \brief 用于而进制保存这层树
	*   \param[in] output                             输出对象
	*/
	bool save_tree_binary(std::ofstream& output);

	/**  \brief 用于二进制读取树
	*   \param[in] input                              读取对象
	*/
	bool read_tree_binary(std::ifstream& input);
	/**  \brief 输出顶层数节点
	*   \param[in] path                               输出路径
	*   \param[in] if_intensive                       true则只输出有效节点false则输出所有节点
	*/
	const void printf_out(const std::string& path, bool ifIntensive) const; ///<输出顶层树

	/**  \brief 手动释放顶层树中的分配的内存
	 */
	void clear();

public:
	std::vector<int>index; ///<下一层树索引
	int _topTreeDepth = 8; ///<顶层数深度
	tbb::spin_mutex* indexLock = NULL;
	std::atomic<int>treeCountatomic; ///<下层数计数原子函数
};