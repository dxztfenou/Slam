#include "TopTree.h"
#include <fstream>
#include <iostream>
TopTree::~TopTree()
{
    std::vector<int>tmp = std::vector<int>();
    index.swap(tmp);
    if (indexLock != NULL)
    {
        delete[]indexLock; indexLock = NULL;
    }
}

TopTree& TopTree::operator=(const TopTree& originTopTree) {
    if (this != &originTopTree) {
        index = originTopTree.index;
        _topTreeDepth = originTopTree._topTreeDepth;
        if (indexLock != nullptr) {
            delete[] indexLock;
            indexLock = nullptr;
        }
        if (!originTopTree.index.empty()) {
            indexLock = new tbb::spin_mutex[originTopTree.index.size()];
        }
        treeCountatomic = originTopTree.treeCountatomic.load();
    }
    return *this;
}

void TopTree::init(int topTreeDepth) {
    _topTreeDepth = topTreeDepth;
    int size = 1 << (3 * topTreeDepth); // 8^depth 个节点
    index.resize(size, -1);
    if (indexLock != nullptr) {
        delete[] indexLock;
    }
    indexLock = new tbb::spin_mutex[size];
    treeCountatomic = 0;
}

void TopTree::reset_mem() {
    int size = 1 << (3 * _topTreeDepth);
    index.assign(size, -1);
    if (indexLock != nullptr) {
        delete[] indexLock;
    }
    indexLock = new tbb::spin_mutex[size];
    treeCountatomic = 0;
}

bool TopTree::save_tree(const std::string& path) {
    std::ofstream output(path + "/toptree.txt");
    if (!output.is_open()) {
        std::cerr << "Failed to open file: " << path + "/toptree.txt" << std::endl;
        return false;
    }
    output << _topTreeDepth << std::endl;
    for (int i : index) {
        output << i << " ";
    }
    output << std::endl;
    output.close();
    return true;
}

bool TopTree::read_tree(const std::string& path) {
    std::ifstream input(path + "/toptree.txt");
    if (!input.is_open()) {
        std::cerr << "Failed to open file: " << path + "/toptree.txt" << std::endl;
        return false;
    }
    input >> _topTreeDepth;
    int size = 1 << (3 * _topTreeDepth);
    index.resize(size);
    if (indexLock != nullptr) {
        delete[] indexLock;
    }
    indexLock = new tbb::spin_mutex[size];
    for (int i = 0; i < size; ++i) {
        input >> index[i];
    }
    input.close();
    return true;
}

bool TopTree::save_tree_binary(std::ofstream& output) {
    if (!output.is_open()) {
        std::cerr << "Failed to open output stream for binary save" << std::endl;
        return false;
    }
    output.write((char*)&_topTreeDepth, sizeof(int));
    int size = index.size();
    output.write((char*)&size, sizeof(int));
    output.write((char*)index.data(), sizeof(int) * size);
    return true;
}

bool TopTree::read_tree_binary(std::ifstream& input) {
    if (!input.is_open()) {
        std::cerr << "Failed to open input stream for binary read" << std::endl;
        return false;
    }
    input.read((char*)&_topTreeDepth, sizeof(int));
    int size;
    input.read((char*)&size, sizeof(int));
    index.resize(size);
    if (indexLock != nullptr) {
        delete[] indexLock;
    }
    indexLock = new tbb::spin_mutex[size];
    input.read((char*)index.data(), sizeof(int) * size);
    int validNodeCount = 0;
    for (int i = 0; i < size; ++i) {
        if (index[i] >= 0) {
            ++validNodeCount;
        }
    }
    treeCountatomic = validNodeCount;
    return !input.fail();
}

const void TopTree::printf_out(const std::string& path, bool ifIntensive) const {
    std::ofstream output(path + "/toptree_out.txt");
    if (!output.is_open()) {
        std::cerr << "Failed to open file: " << path + "/toptree_out.txt" << std::endl;
        return;
    }
    for (size_t i = 0; i < index.size(); ++i) {
        if (ifIntensive && index[i] == -1) {
            continue;
        }
        output << "Index " << i << ": " << index[i] << std::endl;
    }
    output.close();
}

void TopTree::clear() {
    index.clear();
    if (indexLock != nullptr) {
        delete[] indexLock;
        indexLock = nullptr;
    }
    treeCountatomic = 0;
}
