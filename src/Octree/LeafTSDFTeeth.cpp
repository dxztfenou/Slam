#include "LeafTSDFTeeth.h"

LeafTSDFTeeth::CubeInfo::CubeInfo()
{
	_resultId = -1;
	_gridPointsId = Eigen::Vector3i(-1, -1, -1);//新增 最多会有三个交点 
	_triangularId[0] = -1;///<面片在面表中的ID
	_triangularId[1] = -1;
	_triangularId[2] = -1;
	_triangularId[3] = -1;
	_triangularId[4] = -1;
}

LeafTSDFTeeth::CubeInfo& LeafTSDFTeeth::CubeInfo::operator=(const CubeInfo& from)
{
	_resultId = from._resultId;
	_gridPointsId = from._gridPointsId;
	_triangularId[0] = from._triangularId[0];
	_triangularId[1] = from._triangularId[1];
	_triangularId[2] = from._triangularId[2];
	_triangularId[3] = from._triangularId[3];
	_triangularId[4] = from._triangularId[4];

	return *this;
}

bool LeafTSDFTeeth::_isNonRigid = false; // 必须初始化（可以是默认值）
leafPool<LeafTSDFTeeth::CubeInfo> LeafTSDFTeeth::_cubeInfoPool = leafPool<LeafTSDFTeeth::CubeInfo>();
std::atomic<int> LeafTSDFTeeth::_cubeInfoCounter;

LeafTSDFTeeth::LeafTSDFTeeth()
{
	_scanTime = 0;
	_weight = 0;
	_TSDF = 0;
	_leafFlag._isUpdata = 0;
	_colorWeight = 0;
	_color.setZero();
	_leafFlag._isTeeth = 0;
	_cubeInfo = nullptr;


	_AIFlag.flag_int = 0;
	_leafFlag._isLock = false;
	_leafFlag._isValid = true;
}

void LeafTSDFTeeth::reset_ini()
{
	delete_leaf();
	if (_cubeInfo)
	{
		_cubeInfo->_resultId = -1;
		_cubeInfo->_gridPointsId = Eigen::Vector3i(-1, -1, -1);//新增 最多会有三个交点 
		_cubeInfo->_triangularId[0] = -1;
		_cubeInfo->_triangularId[1] = -1;
		_cubeInfo->_triangularId[2] = -1;
		_cubeInfo->_triangularId[3] = -1;
		_cubeInfo->_triangularId[4] = -1;
	}
	_AIFlag.flag_int = 0;
	_leafFlag._isValid = true;
}

void LeafTSDFTeeth::delete_leaf_without_lock()
{
	if (_leafFlag._isLock)
	{
		_leafFlag._isUpdata = 0;
		return;
	}
	//delete_leaf(); //不删除_cubeInfo的信息会导致切换场有洞，具体原因未查
	reset_ini();
}

void LeafTSDFTeeth::printf_out(std::ofstream& output)
{
	float tsdf = get_tsdf();
	int isUpdataInt = _leafFlag._isUpdata;
	int isLock = int(_leafFlag._isLock);
	int isTeeth = _leafFlag._isTeeth;
	Eigen::Vector3f color = _color.cast<float>();
	output << color(0) << "\t" << color(1) << "\t" << color(2) << "\t";
	output << isUpdataInt << "\t" << tsdf << "\t" << _weight << "\t" << isLock << "\t" << isTeeth << std::endl;
}

void LeafTSDFTeeth::set_isLock(const bool isLock)
{
	_forPara.lock();
	_leafFlag._isLock = isLock;
	_forPara.unlock();
}

void LeafTSDFTeeth::set_scantime(const int newScanTime)
{
	if (_leafFlag._isLock)
	{
		return;
	}
	_scanTime = newScanTime;
}

bool LeafTSDFTeeth::for_updata_expand()
{
	_forPara.lock();
	bool result(0);
	if (_leafFlag._isUpdata == 1)
	{
		result = false;///<说明已经跟新过不需要再更新了
	}
	else
	{
		_leafFlag._isUpdata = 1;
		result = true;///<说明没有被记录跟新需要被更新
	}
	_forPara.unlock();
	return result;
}

bool LeafTSDFTeeth::for_updata_expand_without_lock()
{
	bool result(0);
	if (_leafFlag._isUpdata == 1)
	{
		result = false;///<说明已经跟新过不需要再更新了
	}
	else
	{
		_leafFlag._isUpdata = 1;
		result = true;///<说明没有被记录跟新需要被更新
	}
	return result;
}

bool LeafTSDFTeeth::get_isupdata()
{
	_forPara.lock();
	bool temp = _leafFlag._isUpdata;
	_forPara.unlock();
	return temp;
}

void LeafTSDFTeeth::set_isupdata(int b)
{
	_forPara.lock();
	_leafFlag._isUpdata = b;
	_forPara.unlock();
}

void LeafTSDFTeeth::set_point_id(int idx, int vid)
{
	if (idx >= 3 || idx < 0)
	{
		return;
	}
	if (!_cubeInfo)
		_cubeInfo = &(_cubeInfoPool[_cubeInfoCounter.fetch_add(1)]);
	_cubeInfo->_gridPointsId[idx] = vid;
}

int LeafTSDFTeeth::get_point_id(const int id) const
{
	if (id >= 3 || id < 0)
	{
		return -1;
	}
	if (_cubeInfo)
		return _cubeInfo->_gridPointsId[id];
	return -1;
}

void LeafTSDFTeeth::set_triangular_id(const int idx, const int triangular_id)
{
	if (idx >= 5 || idx < 0)
	{
		return;
	}
	if (!_cubeInfo)
		_cubeInfo = &(_cubeInfoPool[_cubeInfoCounter.fetch_add(1)]);
	_cubeInfo->_triangularId[idx] = triangular_id;
}

int LeafTSDFTeeth::get_triangular_id(const int idx) const
{
	if (idx >= 5 || idx < 0)
	{
		return -1;
	}
	if (_cubeInfo)
		return _cubeInfo->_triangularId[idx];
	return -1;
}

void LeafTSDFTeeth::set_resultId(const int resId)
{
	if (!_cubeInfo)
		_cubeInfo = &(_cubeInfoPool[_cubeInfoCounter.fetch_add(1)]);
	_cubeInfo->_resultId = resId;
}

void LeafTSDFTeeth::color_run(const Eigen::Vector3f& pointRGB, const float colorWeightNow)
{
	_forPara.lock();
	if (colorWeightNow < 1e-5 || (pointRGB(0) < 1e-6 && pointRGB(1) < 1e-6 && pointRGB(2) < 1e-6))
	{
		_forPara.unlock();
		return;
	}
	const Eigen::Vector3f& colorTemp = _color.cast<float>();
	const Eigen::Vector3f& result = (pointRGB * colorWeightNow + colorTemp * _colorWeight) / (_colorWeight + colorWeightNow);
	///处理颜色3通道值在0-1之间的数,被转为0导致网格有洞
	{
		_color(0) = (result(0) > 0 && result(0) < 1) ? 1 : result.cast<unsigned char>()(0);
		//_color(1) = (result(1) > 0 && result(1) < 1) ? 1 : result.cast<unsigned char>()(1);
		//_color(2) = (result(2) > 0 && result(2) < 1) ? 1 : result.cast<unsigned char>()(2);
		_color(1) = result.cast<unsigned char>()(1);
		_color(2) = result.cast<unsigned char>()(2);
	}
	//_color = result.cast<unsigned char>();
	_colorWeight += colorWeightNow;
	if (_colorWeight > 20)
	{
		_colorWeight = 20;
	}
	_forPara.unlock();
}

void LeafTSDFTeeth::color_run(const Eigen::Vector3f& pointRGB, const float colorWeightNow, bool isTeethFrame)
{
	_forPara.lock();
	if (colorWeightNow < 1e-5 || (pointRGB(0) < 1e-6 && pointRGB(1) < 1e-6 && pointRGB(2) < 1e-6))
	{
		_forPara.unlock();
		return;
	}
	if (_leafFlag._isTeeth == 1 && (!isTeethFrame))
	{// 已有齿色，进来的印模颜色不做融合
		_forPara.unlock();
		return;
	}
	else if (_leafFlag._isTeeth == 0 && (!isTeethFrame))
	{// 无齿色，进来的印模直接赋值
		_color(0) = (pointRGB(0) > 0 && pointRGB(0) < 1) ? 1 : pointRGB.cast<unsigned char>()(0);
		_color(1) = pointRGB.cast<unsigned char>()(1);
		_color(2) = pointRGB.cast<unsigned char>()(2);
	}
	else if (_leafFlag._isTeeth == 0 && isTeethFrame)
	{// 无齿色，进来的齿色、权重直接赋值，齿色判断置为1
		_leafFlag._isTeeth = 1;
		_color(0) = (pointRGB(0) > 0 && pointRGB(0) < 1) ? 1 : pointRGB.cast<unsigned char>()(0);
		_color(1) = pointRGB.cast<unsigned char>()(1);
		_color(2) = pointRGB.cast<unsigned char>()(2);
		_colorWeight = colorWeightNow;
	}
	else
	{// 有齿色，进来齿色，加权平均
		const Eigen::Vector3f& colorTemp = _color.cast<float>();
		const Eigen::Vector3f& result = (pointRGB * colorWeightNow + colorTemp * _colorWeight) / (_colorWeight + colorWeightNow);
		///处理颜色3通道值在0-1之间的数,被转为0导致网格有洞
		{
			_color(0) = (result(0) > 0 && result(0) < 1) ? 1 : result.cast<unsigned char>()(0);
			//_color(1) = (result(1) > 0 && result(1) < 1) ? 1 : result.cast<unsigned char>()(1);
			//_color(2) = (result(2) > 0 && result(2) < 1) ? 1 : result.cast<unsigned char>()(2);
			_color(1) = result.cast<unsigned char>()(1);
			_color(2) = result.cast<unsigned char>()(2);
		}
		//_color = result.cast<unsigned char>();
		_colorWeight += colorWeightNow;
		if (_colorWeight > 20)
		{
			_colorWeight = 20;
		}
	}
	_forPara.unlock();
}

void LeafTSDFTeeth::color_run_without_lock(const Eigen::Vector3f& pointRGB, const float colorWeightNow)
{
	if (colorWeightNow < 1e-5 || (pointRGB(0) < 1e-6 && pointRGB(1) < 1e-6 && pointRGB(2) < 1e-6))
	{
		return;
	}
	const Eigen::Vector3f& colorTemp = _color.cast<float>();
	const Eigen::Vector3f& result = (pointRGB * colorWeightNow + colorTemp * _colorWeight) / (_colorWeight + colorWeightNow);
	///处理颜色3通道值在0-1之间的数,被转为0导致网格有洞
	//{
	//	_color(0) = (result(0) > 0 && result(0) < 1) ? 1 : result.cast<unsigned char>()(0);
	//	//_color(1) = (result(1) > 0 && result(1) < 1) ? 1 : result.cast<unsigned char>()(1);
	//	//_color(2) = (result(2) > 0 && result(2) < 1) ? 1 : result.cast<unsigned char>()(2);
	//	_color(1) = result.cast<unsigned char>()(1);
	//	_color(2) = result.cast<unsigned char>()(2);
	//}
	_color = result.cast<unsigned char>();
	_colorWeight += colorWeightNow;
	if (_colorWeight > 20)
	{
		_colorWeight = 20;
	}
}

void LeafTSDFTeeth::run_add_data(const float addTSDF, const float addWeight, const int addScanTime)
{
	if (_leafFlag._isLock)
	{
		return;
	}
	_TSDF += addTSDF;
	_weight += addWeight;
	_scanTime += addScanTime;
}

void LeafTSDFTeeth::run_deintegrate(const float& TSDFInput, const float weightInput)
{
	_forPara.lock();
	if (_leafFlag._isLock)
	{
		_forPara.unlock();
		return;
	}
	--_scanTime;
	if (_scanTime <= 0 || _weight - weightInput <= 0)
	{
		_TSDF = 0;
		_weight = 0;
		_scanTime = 0;
		_color.setZero();
		_colorWeight = 0;
	}
	else
	{
		if (!_leafFlag._isNonRigid)
			_TSDF -= TSDFInput * weightInput;
		else
			_TSDF = (_TSDF * _weight - TSDFInput * weightInput) / (_weight - weightInput);
		_weight -= weightInput;
	}
	_forPara.unlock();
}

void LeafTSDFTeeth::set_weight(const float weight)
{
	_forPara.lock();
	if (_leafFlag._isLock || !_scanTime)
	{
		_forPara.unlock();
		return;
	}
	if (weight <= 0)
	{
		_TSDF = 0;
		_weight = 0;
		_scanTime = 0;
		_color.setZero();
		_colorWeight = 0;
	}
	else
	{
		if (!_leafFlag._isNonRigid)
		{
			_TSDF = _TSDF / _weight;
			_TSDF *= weight;
			_weight = weight;
		}
		else
			_weight = weight;
	}
	_forPara.unlock();
}

float LeafTSDFTeeth::get_tsdf() const
{
	if (_weight > 1e-5)
	{
		if (!_leafFlag._isNonRigid)
			return _TSDF / _weight;
		else
			return _TSDF;
	}
	else
	{
		return 0;
	}
}

void LeafTSDFTeeth::delete_leaf()
{
	_scanTime = 0;
	_TSDF = 0;
	_weight = 0;
	_leafFlag._isUpdata = 0;
	_leafFlag._isLock = 0;
	_colorWeight = 0;
	//不应该清除该叶子影响的网格中点的Id
	//_gridPointsId = Eigen::Vector3i(-1, -1, -1);//新增 最多会有三个交点 
	//_triangularId[0] = -1;
	//_triangularId[1] = -1;
	//_triangularId[2] = -1;
	//_triangularId[3] = -1;
	//_triangularId[4] = -1;
	_color.setZero();
	_leafFlag._isTeeth = 0;

	_AIFlag.flag_int = 0;
	_leafFlag._isValid = true;
}

void LeafTSDFTeeth::upData_AI_flag(const int info)
{
	_forPara.lock();
	int d = info - 1;
	if (d < 0 || d > 3)
	{
		_forPara.unlock();
		return;
	}
	if (_AIFlag.flag_c[d] < 255)
		_AIFlag.flag_c[d]++;
	_forPara.unlock();
}

void LeafTSDFTeeth::upData_AI_flag_without_lock(const int info)
{
	int d = info - 1;
	if (d < 0 || d > 3)
	{
		return;
	}
	if (_AIFlag.flag_c[d] < 255)
		_AIFlag.flag_c[d]++;
}

void LeafTSDFTeeth::upData_AI_flag_deintegrate(const int info)
{
	_forPara.lock();
	int d = info - 1;
	if (d < 0 || d > 3)
	{
		_forPara.unlock();
		return;
	}
	if (_AIFlag.flag_c[d] > 0)
		_AIFlag.flag_c[d]--;
	_forPara.unlock();
}

void LeafTSDFTeeth::run_without_lock(const float& TSDFInput, const float& weightInput)
{
	if (_leafFlag._isLock)
	{
		return;
	}
	_TSDF += TSDFInput * weightInput;
	_weight += weightInput;
	++_scanTime;
}

void LeafTSDFTeeth::run(const float& TSDFInput, const float& weightInput, bool isTeethFrame)
{
	_forPara.lock();
	if (_leafFlag._isLock)
	{
		_forPara.unlock();
		return;
	}

	//<note 印模数据不融合会导致数据不连续，所以印模参与所有数据融合
	//_leafFlag._isNonRigid == true,则当前体块是非刚体；
	//_isNonRigid是true，如果_scanTime == 0 则把该体块当非刚融合；
	//_isNonRigid是false 则新的体块当刚体融合
	if (_leafFlag._isNonRigid || (_isNonRigid && !_scanTime))
	{
		//依据TSDF一致性调整权重
		float flag = 1.f;
		if ((fabs(_TSDF) > 0.1 && TSDFInput * _TSDF < 0) || fabs(TSDFInput - _TSDF) > 0.3)
			flag = -1.f;
		_TSDF = (_TSDF * _weight + TSDFInput * weightInput) / (_weight + weightInput);

		_weight += flag * weightInput;
		if (_weight < 1e-5)
		{
			_TSDF = 0;
			_weight = 0;
		}
		_leafFlag._isNonRigid = true;
	}
	else
	{
		_TSDF += TSDFInput * weightInput;
		_weight += weightInput;
	}
	++_scanTime;
	_forPara.unlock();
}

void LeafTSDFTeeth::color_run(const Eigen::Matrix<unsigned char, 3, 1>& pointRGB, const float colorWeightNow)
{
	_forPara.lock();
	if (colorWeightNow < 1e-5 || (pointRGB(0) < 1e-6 && pointRGB(1) < 1e-6 && pointRGB(2) < 1e-6))
	{
		_forPara.unlock();
		return;
	}
	const Eigen::Vector3f& colorTemp = _color.cast<float>();
	const Eigen::Vector3f& PointRGBTemp = pointRGB.cast<float>();
	const Eigen::Vector3f& result = (PointRGBTemp * colorWeightNow + colorTemp * _colorWeight) / (_colorWeight + colorWeightNow);
	///处理颜色3通道值在0-1之间的数,被转为0导致网格有洞
	{
		_color(0) = (result(0) > 0 && result(0) < 1) ? 1 : result.cast<unsigned char>()(0);
		//_color(1) = (result(1) > 0 && result(1) < 1) ? 1 : result.cast<unsigned char>()(1);
		//_color(2) = (result(2) > 0 && result(2) < 1) ? 1 : result.cast<unsigned char>()(2);
		_color(1) = result.cast<unsigned char>()(1);
		_color(2) = result.cast<unsigned char>()(2);
	}
	//_color = result.cast<unsigned char>();
	_colorWeight += colorWeightNow;
	if (_colorWeight > 20)
	{
		_colorWeight = 20;
	}
	_forPara.unlock();
}

LeafTSDFTeeth::LeafTSDFTeeth(const LeafTSDFTeeth& from)
{
	_scanTime = from._scanTime;
	_weight = from._weight;
	_TSDF = from._TSDF;
	_colorWeight = from._colorWeight;
	_leafFlag._isUpdata = from._leafFlag._isUpdata;
	_color = from._color;
	_leafFlag._isLock = from._leafFlag._isLock;
	_leafFlag._isValid = from._leafFlag._isValid;
	if (from._cubeInfo)
	{
		if (!_cubeInfo)
			_cubeInfo = &(_cubeInfoPool[_cubeInfoCounter.fetch_add(1)]);
		*_cubeInfo = *from._cubeInfo;
	}

	_AIFlag = from._AIFlag;
}

LeafTSDFTeeth& LeafTSDFTeeth::operator=(const LeafTSDFTeeth& from)
{
	{
		if (this != &from)
		{
			_scanTime = from._scanTime;
			_weight = from._weight;
			_TSDF = from._TSDF;
			_colorWeight = from._colorWeight;
			_leafFlag._isUpdata = from._leafFlag._isUpdata;
			_color = from._color;
			_leafFlag._isLock = from._leafFlag._isLock;
			_leafFlag._isValid = from._leafFlag._isValid;
			if (from._cubeInfo)
			{
				if (!_cubeInfo)
					_cubeInfo = &(_cubeInfoPool[_cubeInfoCounter.fetch_add(1)]);
				*_cubeInfo = *from._cubeInfo;
			}
			else
				if (_cubeInfo)
				{
					_cubeInfo->_resultId = -1;
					_cubeInfo->_gridPointsId = Eigen::Vector3i(-1, -1, -1);
					_cubeInfo->_triangularId[0] = -1;
					_cubeInfo->_triangularId[1] = -1;
					_cubeInfo->_triangularId[2] = -1;
					_cubeInfo->_triangularId[3] = -1;
					_cubeInfo->_triangularId[4] = -1;
				}

			_AIFlag = from._AIFlag;
			//_isValid = true;
		}
		return *this;
	}
}

void LeafTSDFTeeth::initCubeInfoPool()
{
	_cubeInfoPool.init(18, 18); ///<申请1<<18大小的空间
	_cubeInfoPool.resize(1 << 19);
	_cubeInfoCounter = 0;
}

void LeafTSDFTeeth::set_isNonRigid(bool isnonRigid)
{
	_isNonRigid = isnonRigid;
}

void LeafTSDFTeeth::reset_mem()
{
	_cubeInfoPool.clear();
	initCubeInfoPool();
}



