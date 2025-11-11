#pragma once
#include <vector>
#include <cmath>
#include <Eigen/Core>

struct BottomTreeCoordShiftAndLeafShift
{
public:
	BottomTreeCoordShiftAndLeafShift() {};

	void ini(int T, float ptDis)
	{
		int lenght = T;

		if (lenght < 1)
			lenght = 1;

		if (!(lenght % 2))
			lenght += 1;

		///T必须为奇数
		int limit = std::ceil((lenght - 1) * 0.5 * 0.5);
		int downlimit = -1 * limit;
		int uplimit = limit + 1;

		for (int z = downlimit; z < uplimit; ++z)
		{
			for (int y = downlimit; y < uplimit; ++y)
			{
				for (int x = downlimit; x < uplimit; ++x)
				{

					_parentShift.push_back(Eigen::Vector3i(2 * x,
						2 * y,
						2 * z));
				}
			}
		}

		_eachLeafParentShift.resize(8);
		for (size_t leafId = 0; leafId < 8; ++leafId)
		{
			int bitZ = (leafId >> 2) & 1;
			int bitY = (leafId >> 1) & 1;
			int bitX = leafId & 1;
			auto& leafParentShift = _eachLeafParentShift[leafId];
			for (int z = downlimit; z < uplimit; ++z)
			{
				for (int y = downlimit; y < uplimit; ++y)
				{
					for (int x = downlimit; x < uplimit; ++x)
					{

						leafParentShift.push_back(Eigen::Vector3f((2 * x - bitX) * ptDis,
							(2 * y - bitY) * ptDis,
							(2 * z - bitZ) * ptDis));
					}
				}
			}

		}


		_lookupTalbe.resize(8);///总计八种情况

		uplimit = int(lenght * 0.5) + 1;
		downlimit = -1 * int(lenght * 0.5);
		for (size_t leafId = 0; leafId < 8; ++leafId)
		{
			int bitZ = (leafId >> 2) & 1;
			int bitY = (leafId >> 1) & 1;
			int bitX = leafId & 1;
			auto& currentTable = _lookupTalbe[leafId];
			currentTable.resize(_parentShift.size());
			for (int z = downlimit; z < uplimit; ++z)
			{
				int parentShiftZ = int((bitZ + z) * 0.5);
				if ((bitZ + z) < 0)
					parentShiftZ = -1;
				for (int y = downlimit; y < uplimit; ++y)
				{
					int parentShiftY = int((bitY + y) * 0.5);
					if ((bitY + y) < 0)
						parentShiftY = -1;
					for (int x = downlimit; x < uplimit; ++x)
					{

						int parentShiftX = int((bitX + x) * 0.5);
						if ((bitX + x) < 0)
							parentShiftX = -1;

						int shift = abs(bitX + x) % 2 +
							((abs(bitY + y) % 2) << 1) +
							((abs(bitZ + z) % 2) << 2);
						currentTable[parentShiftX + parentShiftY * 3 + parentShiftZ * 9 + 13].push_back(std::make_tuple(Eigen::Vector3i(x, y, z),
							Eigen::Vector3f(float(x * ptDis), float(y * ptDis), float(z * ptDis)),
							shift));
					}
				}
			}
		}

	}

	void reset(int length, float ptDis)
	{
		std::vector<Eigen::Vector3i>().swap(_parentShift);
		std::vector<std::vector<std::vector<std::tuple<Eigen::Vector3i, Eigen::Vector3f, int>>>>().swap(_lookupTalbe);
		std::vector<std::vector<Eigen::Vector3f>>().swap(_eachLeafParentShift);
		ini(length, ptDis);
	}

public:
	std::vector<Eigen::Vector3i> _parentShift;///父节点坐标偏移
	std::vector<std::vector<std::vector<std::tuple<Eigen::Vector3i, Eigen::Vector3f, int>>>> _lookupTalbe;///第1个vector对应leafId 0-7； 第二个vector对应_parentShift父节点偏移；第三个vector对应叶子偏移
	std::vector<std::vector<Eigen::Vector3f>> _eachLeafParentShift;
};