#include "CloudForParallel.h"

#include <thread>
#include <chrono>
#include <iostream>

CloudForParallel::CloudForParallel(const int toleranceValue, const int iniSize, const int addSize)
{
	ini(toleranceValue, iniSize, addSize);
}

void CloudForParallel::ini(const int toleranceValue, const int iniSize, const int addSize)
{
	_cloudCountatomic = 0;
	_cloudValidatomic = _validReturn = 0;
	_cloud.enable_vNormal();
	_cloud.enable_vColor();
	_cloud.resize_vn(iniSize);
	for (int pointNum = 0; pointNum < _cloud.get_vn(); ++pointNum)
	{
		_cloud.get_vCoord(pointNum).setZero();
		if (_cloud.is_enable_vNormal())
		{
			_cloud.get_vNrv(pointNum).setZero();
		}
		if (_cloud.is_enable_vColor())
		{
			_cloud.get_vColor(pointNum).setZero();
		}
	}
	_colorWeight.resize(iniSize, 0);
	_pointWeight.resize(iniSize, 0);
	_addSize = addSize;
	_toleranceValue = toleranceValue;
	_iniSize = iniSize;
	isSetSafe = true;
	_isRecycles = 0;
	_recycleCount = 0;
	_recycleId.clear();
}

void CloudForParallel::ini_resize_show_pointnum(const int pointNum)
{
	_cloud.resize_vn(pointNum);
	_colorWeight.assign(pointNum, 0);
	_pointWeight.assign(pointNum, 0);
}

const int CloudForParallel::add_and_getnum()
{
	if (_isRecycles > 0)
	{
		int recycleId = _recycleCount.fetch_sub(1);
		if (recycleId < 0 || recycleId >= _recycleId.size())
			_isRecycles = 0;
		else
		{
			return _recycleId[recycleId];
		}
	}

	int localCount = _cloudCountatomic.fetch_add(1);
	if (localCount >= _cloud.get_vn())
	{
		_poolLock.lock();
		isSetSafe = false;
		while (localCount >= _cloud.get_vn())
		{
			_cloud.resize_vn(_cloud.get_vn() + _addSize);
			_colorWeight.resize(_colorWeight.size() + _addSize);
			_pointWeight.resize(_pointWeight.size() + _addSize);
		}
		isSetSafe = true;
		_poolLock.unlock();
	}
	return localCount;
}

void CloudForParallel::remalloc_cloud()
{
	if ((int(_cloud.get_vn()) - _cloudCountatomic) > _toleranceValue)
	{
		return;
	}
	_cloud.resize_vn(_cloud.get_vn() + _addSize);
	_colorWeight.resize(_colorWeight.size() + _addSize);
	_pointWeight.resize(_pointWeight.size() + _addSize);
}

void CloudForParallel::set_cloud_point(int id, const Eigen::Vector3f& point)
{
	if (id >= _cloud.get_vn() || id < 0)
	{
		return;
	}

	int loopcount = 0;
	while (!isSetSafe)
	{
		//Sleep(1);
		std::this_thread::sleep_for(std::chrono::milliseconds(1));
		if (loopcount++ > 5)
			return;
	}
	_cloud.set_vCoord(id, point);
}

void CloudForParallel::set_cloud_normal(int id, const Eigen::Vector3f& normal)
{
	if (id >= _cloud.get_vn() || id < 0)
	{
		return;
	}

	int loopcount = 0;
	while (!isSetSafe)
	{
		//Sleep(1);
		std::this_thread::sleep_for(std::chrono::milliseconds(1));
		if (loopcount++ > 5)
			return;
	}

	_cloud.set_vNrv(id, normal);
}

void CloudForParallel::set_cloud_color(int id, const Eigen::Vector3f& color, float colorWeight)
{
	if (id >= _cloud.get_vn() || id < 0)
	{
		return;
	}

	int loopcount = 0;
	while (!isSetSafe)
	{
		//Sleep(1);
		std::this_thread::sleep_for(std::chrono::milliseconds(1));
		if (loopcount++ > 5)
			return;
	}

	_cloud.set_vColor(id, color);
	_colorWeight[id] = colorWeight;
}

void CloudForParallel::cloud_count_setzero()
{
	_cloudCountatomic = 0;
	_cloudValidatomic = 0;
	_validReturn = 0;
	_isRecycles = 0;
	_recycleCount = 0;
	_recycleId.clear();
}

void CloudForParallel::cloud_reset()
{
	_cloudCountatomic = 0;
	_cloudValidatomic = 0;
	_validReturn = 0;
	_cloud.clear();
	_cloud.enable_vNormal();
	_cloud.enable_vColor();
	_cloud.resize_vn(_iniSize);
	for (int pointNum = 0; pointNum < _iniSize; ++pointNum)
	{
		_cloud.get_vCoord(pointNum).setZero();
		if (_cloud.is_enable_vNormal())
		{
			_cloud.get_vNrv(pointNum).setZero();
		}
		if (_cloud.is_enable_vColor())
		{
			_cloud.get_vColor(pointNum).setZero();
		}
	}
	std::vector<float>().swap(_colorWeight);
	std::vector<float>().swap(_pointWeight);
	_colorWeight.resize(_iniSize, false);
	_pointWeight.resize(_iniSize, 0);
	std::vector<int>().swap(_changePointNoColorId);
	std::vector<bool>().swap(_cloudPointIsNew);
	_isRecycles = 0;
	_recycleCount = 0;
	_recycleId.clear();
}

void CloudForParallel::color_run(const float thisColorWeight, const Eigen::Vector3f& thisColor, const int resultId)
{
	if (thisColorWeight < 1e-6)
	{
		return;
	}
	float& colorWeight = _colorWeight[resultId];
	Eigen::Vector3f& pointColor = _cloud.get_vColor(resultId);
	pointColor = (thisColor * thisColorWeight + pointColor * colorWeight) / (colorWeight + thisColorWeight);
	colorWeight += thisColorWeight;
}

void CloudForParallel::clear()
{
	_cloudCountatomic = 0;
	_cloudValidatomic = 0;
	_validReturn = 0;
	_cloud.clear();
	std::vector<float>().swap(_colorWeight);
	std::vector<float>().swap(_pointWeight);
	std::vector<int>().swap(_changePointNoColorId);
}

void CloudForParallel::set_cloud_zero(const int pointId)
{
	if (!isSetSafe || pointId >= _cloudCountatomic || pointId < 0)
	{
		return;
	}
	_cloud.get_vCoord(pointId).setZero();
	if (_cloud.is_enable_vNormal())
	{
		_cloud.get_vNrv(pointId).setZero();
	}

	_pointWeight[pointId] = 0;
}

void CloudForParallel::set_cloud_color_zero(const int pointId)
{
	if (!isSetSafe || pointId >= _cloudCountatomic || pointId < 0)
	{
		return;
	}
	_cloud.set_vColor(pointId, Eigen::Vector3f::Zero());
	_colorWeight[pointId] = 0;
}

bool CloudForParallel::output_result(std::ofstream& output)
{
	{
		std::cout << "output all cloudShow " << std::endl;
		///输出当前扫描的结果（1）输出当前扫描的数据的点数（2）输出有效点的的id（3）输出有效点的点云和法向
		if (output.fail())
		{
			std::cout << "result data open Path Fail , save fail" << std::endl;
			return false;
		}
		if (!_cloud.get_vn())
		{
			std::cout << "Result data has been destory , save fail" << std::endl;
			return false;
		}
		//输出有效点数
		_cloud.enable_vNormal(); _cloud.enable_vColor();
		int resultSize = _cloud.get_vn();
		std::cout << "show cloud = " << resultSize << std::endl;
		int vaildSize = _cloudCountatomic;
		std::cout << "vaildSize = " << vaildSize << std::endl;
		output.write((char*)(&resultSize), sizeof(int));
		output.write((char*)(&vaildSize), sizeof(int));
		if (vaildSize == 0)
		{
			return true;
		}
		output.write((char*)(&_colorWeight[0]), sizeof(float) * vaildSize);
		output.write((char*)(&_cloud.get_vCoord(0)), sizeof(Eigen::Vector3f) * vaildSize);
		output.write((char*)(&_cloud.get_vNrv(0)), sizeof(Eigen::Vector3f) * vaildSize);
		output.write((char*)(&_cloud.get_vColor(0)), sizeof(Eigen::Vector3f) * vaildSize);
		output.write((char*)(&_pointWeight[0]), sizeof(float) * vaildSize);
		return true;
	}
}

bool CloudForParallel::input_result(std::ifstream& input)
{
	///输出当前扫描的结果（1）输出当前扫描的数据的点数（2）输出有效点的的id（3）输出有效点的点云和法向
	if (input.fail())
	{
		std::cout << "result data open Path Fail , save fail" << std::endl;
		return false;
	}
	int resultSize = 0;
	int vaildSize = 0;
	_cloud.clear();
	std::vector<float>().swap(_colorWeight);
	//输出有效点数
	input.read((char*)(&resultSize), sizeof(int));
	_cloud.resize_vn(resultSize);
	_cloud.enable_vNormal(); _cloud.enable_vColor();
	_colorWeight.resize(resultSize);

	input.read((char*)(&vaildSize), sizeof(int));
	std::vector<Eigen::Vector3f>resultTemp; resultTemp.resize(vaildSize);
	_cloudCountatomic = vaildSize;
	if (vaildSize == 0)
	{
		return true;
	}
	input.read((char*)(&_colorWeight[0]), sizeof(float) * vaildSize);
	input.read((char*)(&_cloud.get_vCoord(0)), sizeof(Eigen::Vector3f) * vaildSize);
	input.read((char*)(&_cloud.get_vNrv(0)), sizeof(Eigen::Vector3f) * vaildSize);
	input.read((char*)(&_cloud.get_vColor(0)), sizeof(Eigen::Vector3f) * vaildSize);
	input.read((char*)(&_pointWeight[0]), sizeof(float) * vaildSize);
	return true;
}

void CloudForParallel::resize_newptmaker(const int size)
{
	int oriSize = _cloudPointIsNew.size();
	if (size < oriSize)
	{
		_cloudPointIsNew.resize(size);
		return;
	}
	//初值赋0
	std::vector<bool> temp(size - oriSize, false);
	_cloudPointIsNew.insert(_cloudPointIsNew.end(), temp.begin(), temp.end());
}

void CloudForParallel::set_cloud_weight(int id, const float weight)
{
	if (id >= _pointWeight.size() || id < 0 || !isSetSafe)
	{
		return;
	}
	_pointWeight[id] = weight;
}

float CloudForParallel::get_cloud_weight(int id)
{
	if (id >= _pointWeight.size() || id < 0 || !isSetSafe)
	{
		return -1;
	}
	return _pointWeight[id];
}


