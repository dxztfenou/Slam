#include "MiddleTree.h"
#include <iostream>

MiddleTree::middleTreeNode::middleTreeNode()
{
	index = -1;
	_isupdate = false;
	_idInChangeVect = -1;
}

MiddleTree::middleTreeNode::middleTreeNode(const middleTreeNode& from)
{
	index = from.index;
	_isupdate = from._isupdate;
}

MiddleTree::middleTreeNode& MiddleTree::middleTreeNode::operator=(const middleTreeNode& from)///<赋值构造函数
{
	if (this != &from)
	{
		index = from.index;
		_isupdate = from._isupdate;
		//每棵树中间层节点的邻域是独立的_octreeMiddleNodesNeighbors
		//_idInChangeVect = from._idInChangeVect;
	}
	return *this;
}

bool MiddleTree::middleTreeNode::set_update()
{
	bool result = false;
	indexLock.lock();
	if (_isupdate == false)
	{
		_isupdate = true;
		result = true;
	}
	indexLock.unlock();
	return result;
}

bool MiddleTree::middleTreeNode::set_update_without_lock()
{
	if (_isupdate == false)
	{
		_isupdate = true;
		return true;
	}
	return false;
}

bool MiddleTree::middleTreeNode::need_update()
{
	bool result = false;
	indexLock.lock();
	if (_isupdate == true)
	{
		result = true;
	}
	indexLock.unlock();
	return result;
}

bool MiddleTree::middleTreeNode::isNeed_updata_and_reset_updata()
{
	bool result = false;
	indexLock.lock();
	if (_isupdate)
	{
		_isupdate = false;
		result = true;
	}
	indexLock.unlock();
	return result;
}

void MiddleTree::middleTreeNode::reset_update()
{
	indexLock.lock();
	_isupdate = false;
	indexLock.unlock();
}

void MiddleTree::middleTreeNode::set_idInChangeVect(int id)
{
	_idInChangeVect = id;
}

MiddleTree::MiddleTree() : treeCountatomic(0), middleOriNodeNum(0) {}

MiddleTree::MiddleTree(const MiddleTree& from)
{
	int tmp = from.treeCountatomic;
	treeCountatomic = tmp;
	index = from.index;
}

MiddleTree& MiddleTree::operator= (const MiddleTree& from)
{
	if (this != &from)
	{
		int tmp = from.treeCountatomic;
		treeCountatomic = tmp;
		index = from.index;
	}
	return *this;
}

void MiddleTree::init(unsigned oriNodeNumExponential)
{
	middleOriNodeNum = 1 << oriNodeNumExponential;
	index.init(oriNodeNumExponential, oriNodeNumExponential);
	index.clear();
	index.resize(middleOriNodeNum);
	treeCountatomic = 0;
}

void MiddleTree::reset_mem()
{
	index.clear();
	index.resize(middleOriNodeNum);
	treeCountatomic = 0;
}

bool MiddleTree::save_tree(const std::string& path, const int treeId) const {
    std::string filename = path + "/middle" + std::to_string(treeId) + ".txt";
    std::ofstream output(filename);
    if (!output.is_open()) {
        std::cerr << "Failed to open file: " << filename << std::endl;
        return false;
    }
    for (uint64_t i = 0; i < index.size(); ++i) {
        const auto& node = index[i];
        output << node.index << " " << node._isupdate << " " << node._idInChangeVect << std::endl;
    }
    output.close();
    return true;
}

bool MiddleTree::read_tree(const std::string& path, const int treeId) {
    std::string filename = path + "/middle" + std::to_string(treeId) + ".txt";
    std::ifstream input(filename);
    if (!input.is_open()) {
        std::cerr << "Failed to open file: " << filename << std::endl;
        return false;
    }
    index.resize(middleOriNodeNum);
    for (uint64_t i = 0; i < index.size(); ++i) {
        auto& node = index[i];
        input >> node.index >> node._isupdate >> node._idInChangeVect;
    }
    input.close();
    return true;
}

bool MiddleTree::save_tree_binary(std::ofstream& output) {
    if (!output.is_open()) {
        std::cerr << "Failed to open output stream for binary save" << std::endl;
        return false;
    }
    uint64_t size = index.size();
    output.write((char*)&size, sizeof(uint64_t));
    for (uint64_t i = 0; i < size; ++i) {
        const auto& node = index[i];
        output.write((char*)&node.index, sizeof(int));
        output.write((char*)&node._isupdate, sizeof(bool));
        output.write((char*)&node._idInChangeVect, sizeof(int));
    }
    return !output.fail();
}

bool MiddleTree::read_tree_binary(std::ifstream& input) {
    if (!input.is_open()) {
        std::cerr << "Failed to open input stream for binary read" << std::endl;
        return false;
    }
    uint64_t size;
    input.read((char*)&size, sizeof(uint64_t));
    index.resize(size);
    int validNodeCount = 0;
    for (uint64_t i = 0; i < size; ++i) {
        auto& node = index[i];
        input.read((char*)&node.index, sizeof(int));
        input.read((char*)&node._isupdate, sizeof(bool));
        input.read((char*)&node._idInChangeVect, sizeof(int));
        if (node.index >= 0) {
            ++validNodeCount;
        }
    }
    treeCountatomic = validNodeCount;
    return !input.fail();
}

const void MiddleTree::printf_out(const std::string& path, bool ifIntensive) const {
    std::ofstream output(path + "/middle_out.txt");
    if (!output.is_open()) {
        std::cerr << "Failed to open file: " << path + "/middle_out.txt" << std::endl;
        return;
    }
    for (uint64_t i = 0; i < index.size(); ++i) {
        const auto& node = index[i];
        if (ifIntensive && node.index == -1) {
            continue;
        }
        output << "Node " << i << ": index=" << node.index
            << ", isupdate=" << node._isupdate
            << ", idInChangeVect=" << node._idInChangeVect << std::endl;
    }
    output.close();
}

void MiddleTree::clear() {
    index.clear();
    treeCountatomic = 0;
}
