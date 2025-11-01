#pragma once
#include "MiddleTree.h"
//中间层树底层结点的x+1/y+1/z+1,x-1/y-1/z-1的邻域结点
struct MiddleNodeNeighbors
{
	MiddleTree::middleTreeNode* currentNode;
	//x-1、y-1、z-1 方向的三个邻域结点
	MiddleTree::middleTreeNode* lowerNeighborPtr[3];
	//x+1、y+1、z+1 方向的三个邻域结点
	MiddleTree::middleTreeNode* upperNeighbotPtr[3];

	MiddleNodeNeighbors()
	{
		currentNode = NULL;
		for (int i = 0; i < 3; ++i)
		{
			lowerNeighborPtr[i] = NULL;
			upperNeighbotPtr[i] = NULL;
		}
	}
};