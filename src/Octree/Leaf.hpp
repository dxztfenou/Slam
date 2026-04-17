#pragma once
#include "leafPool.hpp"
#include <Eigen/Core>
#include <tbb/spin_mutex.h>
#include <cstdint>
#include <iostream>
#include <string>

template <class LeafData>
class Leaf
{
public:
	///叶子节点数据结构，包含叶子头以及叶子节点的内容
	struct LeafNode
	{
		LeafData leafData;
		tbb::spin_mutex indexLock;
		Eigen::Vector3<int16_t> leafCoor;
		int _parentId;

		LeafNode()
		{
			leafCoor(0) = leafCoor(1) = leafCoor(2) = (short int)-1;
			_parentId = 0;
		}

		LeafNode(const LeafNode& from)
		{
			leafCoor = from.leafCoor;
			leafData = from.leafData;
			_parentId = from._parentId;
		}

		LeafNode& operator=(const LeafNode& from)///<赋值构造函数
		{
			if (this != &from)
			{
				leafCoor = from.leafCoor;
				leafData = from.leafData;
				_parentId = from._parentId;
			}
			return *this;
		}
	};

public:
	Leaf<LeafData>& operator= (const Leaf<LeafData>& originLeaf);
	void init(unsigned oriNodeNumExponential = 20);
	void re_malloc();
	void reset_mem();
	void clear();

	uint64_t get_leaf_alloc_size() { return sizeof(LeafNode) * leaf.get_leaf_Num_alloc(); }
	void set_leafpool_resize_threshold(const int resizeThreshold) { leaf.set_resize_threshold(resizeThreshold); }

	bool save_leaf_binary(std::ofstream& output);
	bool read_leaf_binary(std::ifstream& intput);
	void printf_out(const std::string& path, bool ifIntensive) const;
	void printf_out(const std::string& path, bool ifIntensive, const Eigen::Vector3f& octreeShift,
		const float& ptDis, const int leafSize) const;

public:
	int leafOriNodeNum;  ///<叶子层初始化叶子节点的个数
	leafPool<LeafNode> leaf;
};

template <class LeafData>
Leaf<LeafData>& Leaf<LeafData>::operator=(const Leaf<LeafData>& originLeaf)
{
	leafOriNodeNum = originLeaf.leafOriNodeNum;
	leaf = originLeaf.leaf;
	return *this;
}

template <class LeafData>
void Leaf<LeafData>::init(unsigned oriNodeNumExponential)
{
	leafOriNodeNum = 1 << oriNodeNumExponential;
	leaf.init(oriNodeNumExponential, oriNodeNumExponential);
	leaf.clear();
	leaf.resize(leafOriNodeNum);
}

template <class LeafData>
void Leaf<LeafData>::re_malloc()
{
	uint64_t newSize = leaf.size() + (leaf.size() >> 1); // 增加 50% 的容量
	leaf.resize(newSize);
}

template <class LeafData>
void Leaf<LeafData>::reset_mem()
{
	leaf.clear();
	leaf.resize(leafOriNodeNum);
}

template <class LeafData>
void Leaf<LeafData>::clear()
{
	leaf.clear();
}

template <class LeafData>
bool Leaf<LeafData>::save_leaf_binary(std::ofstream& output)
{
	std::cout << "save leaf data" << std::endl;
	///输出所有的叶子，并以-100作为标志位，表示叶子读取已经完成
	if (output.fail())
	{
		std::cout << "open leaf Path Fail , save fail" << std::endl;
		return false;
	}
	if (!leaf.size())
	{
		std::cout << "leaf tree  has been destory ,save fail." << std::endl;
		return false;
	}
	int temp = leaf.size();
	std::cout << "leaf.size() " << temp << std::endl;
	output.write((char*)(&temp), sizeof(int));
	std::vector<LeafNode>vaildLeaf;
	std::vector<int>vaildIndex;
	for (int tempId = 0; tempId < temp; ++tempId)
	{
		const LeafNode& nodeTemp = leaf[tempId];
		if ((int)nodeTemp.leafCoor(0) < 0)
		{
			continue;
		}
		vaildLeaf.push_back(nodeTemp);
		vaildIndex.push_back(tempId);
	}
	int vaildSize = int(vaildLeaf.size());
	std::cout << "vaildSize = " << vaildSize << std::endl;
	output.write((char*)&vaildSize, sizeof(int));
	output.write((char*)(&vaildLeaf[0]), sizeof(LeafNode) * vaildSize);
	output.write((char*)(&vaildIndex[0]), sizeof(int) * vaildSize);
	return true;
}

template <class LeafData>
bool Leaf<LeafData>::read_leaf_binary(std::ifstream& input)
{
	std::cout << "read leaf " << std::endl;
	if (input.fail())
	{
		std::cout << "Invalid path , top tree read fail." << std::endl;
		return false;
	}

	///<读取树大小
	int temp = 0;
	input.read((char*)(&temp), sizeof(int));
	std::cout << "leaf size = " << temp << std::endl;
	leaf.clear();
	leaf.resize(temp);
	int vaildLeaf(0);
	input.read((char*)&vaildLeaf, sizeof(int));
	std::cout << "vaildLeaf size = " << vaildLeaf << std::endl;
	std::vector<LeafNode>vaildNode;
	std::vector<int>vaildIndex;
	vaildNode.resize(vaildLeaf); vaildIndex.resize(vaildLeaf);
	input.read((char*)(&vaildNode[0]), sizeof(LeafNode) * vaildLeaf);
	input.read((char*)(&vaildIndex[0]), sizeof(int) * vaildLeaf);
	for (int tempId = 0; tempId < vaildLeaf; ++tempId)
	{
		// LeafNode is persisted as raw bytes, but LeafTSDFTeeth contains
		// a runtime-only CubeInfo pointer. Clear the stale pointer after
		// deserialization so cross-process TSDF loads do not dereference it.
		vaildNode[tempId].leafData.clear_deserialized_runtime_state();
	}
	int vaildTemp = 0;
	for (int tempId = 0; tempId < vaildLeaf; ++tempId)
	{
		vaildTemp = vaildIndex[tempId];
		leaf[vaildTemp] = vaildNode[tempId];
	}

	return true;
}

template <class LeafData>
void Leaf<LeafData>::printf_out(const std::string& path, bool ifIntensive) const
{
	Eigen::Vector3<int16_t> VolumeId;
	std::ofstream printfout;
	printfout.open(path.c_str());

	if (printfout.fail())
	{
		return;
	}

	for (int i = 0; i < leaf.size(); i++)
	{
		VolumeId = leaf[i].leafCoor;
		LeafData temp = leaf[i].leafData;
		if (VolumeId(0) < 0 && ifIntensive)
		{
			continue;
		}

		printfout << VolumeId(0) << "\t" << VolumeId(1) << "\t" << VolumeId(2) << "\t";
		leaf[i].leafData.printf_out(printfout);
	}

	printfout.close();
}

template<class LeafData>
void Leaf<LeafData>::printf_out(const std::string& path, bool ifIntensive, const Eigen::Vector3f& octreeShift, const float& ptDis, const int leafSize) const
{
	Eigen::Vector3<int16_t> VolumeId;
	std::ofstream printfout;
	printfout.open(path.c_str());
	if (printfout.fail())
	{
		return;
	}

	for (int i = 0; i < leafSize; i++)
	{
		VolumeId = leaf[i].leafCoor;
		const auto& temp = leaf[i].leafData;
		if (VolumeId(0) < 0 && ifIntensive)
		{
			continue;
		}
		Eigen::Vector3f VolumeFloat = (VolumeId.cast<float>() + Eigen::Vector3f(0.5, 0.5, 0.5)) * ptDis + octreeShift;
		printfout << VolumeFloat(0) << "\t" << VolumeFloat(1) << "\t" << VolumeFloat(2) << "\t";
		printfout << VolumeId(0) << "\t" << VolumeId(1) << "\t" << VolumeId(2) << "\t";
		leaf[i].leafData.printf_out(printfout);
	}

	printfout.close();
}
