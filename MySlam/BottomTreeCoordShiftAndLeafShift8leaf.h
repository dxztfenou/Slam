#pragma once
#include <Eigen/Core>
#include <vector>
#include <utility>

struct BottomTreeCoordShiftAndLeafShift8leaf
{
public:
    BottomTreeCoordShiftAndLeafShift8leaf() { ini(); };
    ~BottomTreeCoordShiftAndLeafShift8leaf() {};

    void ini()
    {
        _eachLeafParent.resize(8);
        //! 记录当前坐标临近的8个叶子所在的所有node的偏移量
        _eachLeafParent[0].push_back(Eigen::Vector3i(0, 0, 0));
        // 例如当前坐标在一个node中的(0,0,1)位置，则它在x方向的叶子跑到了另一个node，所以总共2个node
        _eachLeafParent[1].push_back(Eigen::Vector3i(0, 0, 0));
        _eachLeafParent[1].push_back(Eigen::Vector3i(1, 0, 0));

        _eachLeafParent[2].push_back(Eigen::Vector3i(0, 0, 0));
        _eachLeafParent[2].push_back(Eigen::Vector3i(0, 1, 0));

        _eachLeafParent[3].push_back(Eigen::Vector3i(0, 0, 0));
        _eachLeafParent[3].push_back(Eigen::Vector3i(1, 0, 0));
        _eachLeafParent[3].push_back(Eigen::Vector3i(0, 1, 0));
        _eachLeafParent[3].push_back(Eigen::Vector3i(1, 1, 0));

        _eachLeafParent[4].push_back(Eigen::Vector3i(0, 0, 0));
        _eachLeafParent[4].push_back(Eigen::Vector3i(0, 0, 1));

        _eachLeafParent[5].push_back(Eigen::Vector3i(0, 0, 0));
        _eachLeafParent[5].push_back(Eigen::Vector3i(1, 0, 0));
        _eachLeafParent[5].push_back(Eigen::Vector3i(0, 0, 1));
        _eachLeafParent[5].push_back(Eigen::Vector3i(1, 0, 1));

        _eachLeafParent[6].push_back(Eigen::Vector3i(0, 0, 0));
        _eachLeafParent[6].push_back(Eigen::Vector3i(0, 1, 0));
        _eachLeafParent[6].push_back(Eigen::Vector3i(0, 0, 1));
        _eachLeafParent[6].push_back(Eigen::Vector3i(0, 1, 1));

        _eachLeafParent[7].push_back(Eigen::Vector3i(0, 0, 0));
        _eachLeafParent[7].push_back(Eigen::Vector3i(1, 0, 0));
        _eachLeafParent[7].push_back(Eigen::Vector3i(0, 1, 0));
        _eachLeafParent[7].push_back(Eigen::Vector3i(0, 0, 1));
        _eachLeafParent[7].push_back(Eigen::Vector3i(1, 1, 0));
        _eachLeafParent[7].push_back(Eigen::Vector3i(1, 0, 1));
        _eachLeafParent[7].push_back(Eigen::Vector3i(0, 1, 1));
        _eachLeafParent[7].push_back(Eigen::Vector3i(1, 1, 1));

        _eachLeafShiftAndCoorParent.resize(8);
        for (auto& data : _eachLeafShiftAndCoorParent)
            _eachLeafShiftAndCoorParent.resize(8);
        //! 记录上面找到的每个node中的哪几个叶子属于 想找到的8个临近叶子
        _eachLeafShiftAndCoorParent[0].push_back(std::make_pair(0, 0));
        _eachLeafShiftAndCoorParent[0].push_back(std::make_pair(0, 4));
        _eachLeafShiftAndCoorParent[0].push_back(std::make_pair(0, 2));
        _eachLeafShiftAndCoorParent[0].push_back(std::make_pair(0, 6));
        _eachLeafShiftAndCoorParent[0].push_back(std::make_pair(0, 1));
        _eachLeafShiftAndCoorParent[0].push_back(std::make_pair(0, 5));
        _eachLeafShiftAndCoorParent[0].push_back(std::make_pair(0, 3));
        _eachLeafShiftAndCoorParent[0].push_back(std::make_pair(0, 7));
        // 例如当前坐标在一个node中的(0,0,1)位置，则第0个node（即当前坐标所在node）中的1、3、5、7号叶子（因为叶子是一维存储）是所需的，第1个node中的0、2、4、6号叶子是所需的
        _eachLeafShiftAndCoorParent[1].push_back(std::make_pair(0, 1));
        _eachLeafShiftAndCoorParent[1].push_back(std::make_pair(0, 5));
        _eachLeafShiftAndCoorParent[1].push_back(std::make_pair(0, 3));
        _eachLeafShiftAndCoorParent[1].push_back(std::make_pair(0, 7));
        _eachLeafShiftAndCoorParent[1].push_back(std::make_pair(1, 0));
        _eachLeafShiftAndCoorParent[1].push_back(std::make_pair(1, 4));
        _eachLeafShiftAndCoorParent[1].push_back(std::make_pair(1, 2));
        _eachLeafShiftAndCoorParent[1].push_back(std::make_pair(1, 6));

        _eachLeafShiftAndCoorParent[2].push_back(std::make_pair(0, 2));
        _eachLeafShiftAndCoorParent[2].push_back(std::make_pair(0, 6));
        _eachLeafShiftAndCoorParent[2].push_back(std::make_pair(1, 0));
        _eachLeafShiftAndCoorParent[2].push_back(std::make_pair(1, 4));
        _eachLeafShiftAndCoorParent[2].push_back(std::make_pair(0, 3));
        _eachLeafShiftAndCoorParent[2].push_back(std::make_pair(0, 7));
        _eachLeafShiftAndCoorParent[2].push_back(std::make_pair(1, 1));
        _eachLeafShiftAndCoorParent[2].push_back(std::make_pair(1, 5));

        _eachLeafShiftAndCoorParent[3].push_back(std::make_pair(0, 3));
        _eachLeafShiftAndCoorParent[3].push_back(std::make_pair(0, 7));
        _eachLeafShiftAndCoorParent[3].push_back(std::make_pair(2, 1));
        _eachLeafShiftAndCoorParent[3].push_back(std::make_pair(2, 5));
        _eachLeafShiftAndCoorParent[3].push_back(std::make_pair(1, 2));
        _eachLeafShiftAndCoorParent[3].push_back(std::make_pair(1, 6));
        _eachLeafShiftAndCoorParent[3].push_back(std::make_pair(3, 0));
        _eachLeafShiftAndCoorParent[3].push_back(std::make_pair(3, 4));

        _eachLeafShiftAndCoorParent[4].push_back(std::make_pair(0, 4));
        _eachLeafShiftAndCoorParent[4].push_back(std::make_pair(1, 0));
        _eachLeafShiftAndCoorParent[4].push_back(std::make_pair(0, 6));
        _eachLeafShiftAndCoorParent[4].push_back(std::make_pair(1, 2));
        _eachLeafShiftAndCoorParent[4].push_back(std::make_pair(0, 5));
        _eachLeafShiftAndCoorParent[4].push_back(std::make_pair(1, 1));
        _eachLeafShiftAndCoorParent[4].push_back(std::make_pair(0, 7));
        _eachLeafShiftAndCoorParent[4].push_back(std::make_pair(1, 3));

        _eachLeafShiftAndCoorParent[5].push_back(std::make_pair(0, 5));
        _eachLeafShiftAndCoorParent[5].push_back(std::make_pair(2, 1));
        _eachLeafShiftAndCoorParent[5].push_back(std::make_pair(0, 7));
        _eachLeafShiftAndCoorParent[5].push_back(std::make_pair(2, 3));
        _eachLeafShiftAndCoorParent[5].push_back(std::make_pair(1, 4));
        _eachLeafShiftAndCoorParent[5].push_back(std::make_pair(3, 0));
        _eachLeafShiftAndCoorParent[5].push_back(std::make_pair(1, 6));
        _eachLeafShiftAndCoorParent[5].push_back(std::make_pair(3, 2));

        _eachLeafShiftAndCoorParent[6].push_back(std::make_pair(0, 6));
        _eachLeafShiftAndCoorParent[6].push_back(std::make_pair(2, 2));
        _eachLeafShiftAndCoorParent[6].push_back(std::make_pair(1, 4));
        _eachLeafShiftAndCoorParent[6].push_back(std::make_pair(3, 0));
        _eachLeafShiftAndCoorParent[6].push_back(std::make_pair(0, 7));
        _eachLeafShiftAndCoorParent[6].push_back(std::make_pair(2, 3));
        _eachLeafShiftAndCoorParent[6].push_back(std::make_pair(1, 5));
        _eachLeafShiftAndCoorParent[6].push_back(std::make_pair(3, 1));

        _eachLeafShiftAndCoorParent[7].push_back(std::make_pair(0, 7));
        _eachLeafShiftAndCoorParent[7].push_back(std::make_pair(3, 3));
        _eachLeafShiftAndCoorParent[7].push_back(std::make_pair(2, 5));
        _eachLeafShiftAndCoorParent[7].push_back(std::make_pair(6, 1));
        _eachLeafShiftAndCoorParent[7].push_back(std::make_pair(1, 6));
        _eachLeafShiftAndCoorParent[7].push_back(std::make_pair(5, 2));
        _eachLeafShiftAndCoorParent[7].push_back(std::make_pair(4, 4));
        _eachLeafShiftAndCoorParent[7].push_back(std::make_pair(7, 0));
    }

public:
    std::vector<std::vector<Eigen::Vector3i>> _eachLeafParent;	// 记录当前坐标临近的8个叶子所在的所有node的偏移量
    std::vector<std::vector<std::pair<int, int>>> _eachLeafShiftAndCoorParent;	// 记录上面找到的每个node中的哪几个叶子属于 想找到的8个临近叶子

};
