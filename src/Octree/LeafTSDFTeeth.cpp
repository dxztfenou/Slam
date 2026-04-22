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

void LeafTSDFTeeth::clear_deserialized_runtime_state()
{
	_cubeInfo = nullptr;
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

void LeafTSDFTeeth::convert_rgb_hsv(const Eigen::Vector3f& rgb, Hsv& hsv)
{
	float r = rgb(0);
	float g = rgb(1);
	float b = rgb(2);

	float maxc = std::max({ r, g, b });
	float minc = std::min({ r, g, b });
	float delta = maxc - minc;

	// Value
	hsv.v = maxc;

	// Saturation
	hsv.s = (maxc <= 0.0f) ? 0.0f : (delta / maxc);

	// Hue
	if (delta < 1e-6f) {
		hsv.h = 0.0f;
	}
	else if (maxc == r) {
		hsv.h = 60.0f * fmodf((g - b) / delta, 6.0f);
	}
	else if (maxc == g) {
		hsv.h = 60.0f * ((b - r) / delta + 2.0f);
	}
	else {
		hsv.h = 60.0f * ((r - g) / delta + 4.0f);
	}

	if (hsv.h < 0.0f || !std::isfinite(hsv.h))
		hsv.h = fmodf(hsv.h + 360.0f, 360.0f);
}

void LeafTSDFTeeth::convert_hsv_rgb(const Hsv& hsv, Eigen::Vector3f& rgb)
{
	float h = hsv.h;
	float s = hsv.s;
	float v = hsv.v;

	float c = v * s; // chroma
	float x = c * (1.0f - fabsf(fmodf(h / 60.0f, 2.0f) - 1.0f));
	float m = v - c;

	float r1, g1, b1;
	if (h < 60.0f) { r1 = c; g1 = x; b1 = 0.0f; }
	else if (h < 120.0f) { r1 = x; g1 = c; b1 = 0.0f; }
	else if (h < 180.0f) { r1 = 0.0f; g1 = c; b1 = x; }
	else if (h < 240.0f) { r1 = 0.0f; g1 = x; b1 = c; }
	else if (h < 300.0f) { r1 = x; g1 = 0.0f; b1 = c; }
	else { r1 = c; g1 = 0.0f; b1 = x; }

	rgb(0) = std::clamp(r1 + m, 0.0f, 1.0f);
	rgb(1) = std::clamp(g1 + m, 0.0f, 1.0f);
	rgb(2) = std::clamp(b1 + m, 0.0f, 1.0f);
}

float LeafTSDFTeeth::lerp_f(float a, float b, float t) {
	return a + t * (b - a);
}

Eigen::Vector3f LeafTSDFTeeth::prepare_color_sample(const Eigen::Vector3f& pointRGB, float normalZ)
{
	Eigen::Vector3f pointNewRGB = pointRGB;
	Hsv hsv;
	convert_rgb_hsv(pointNewRGB, hsv);

	float cosine = std::max(0.0f, std::min(1.0f, -normalZ));
	float amplitude = 0.45f;
	float gcor1 = (1.0f - amplitude) + amplitude * cosine;
	float gcor2 = 0.65f;
	hsv.v = pow(hsv.v, gcor1 * gcor2);

	auto toneMapACES = [](float x) {
		return (x * (2.51f * x + 0.03f)) / (x * (2.43f * x + 0.59f) + 0.14f);
	};

	if (hsv.v > 0.85f)
	{
		float tone = toneMapACES(hsv.v);
		float mixRatio = 0.6f;
		hsv.v = lerp_f(hsv.v, tone, mixRatio);
	}

	hsv.v = std::clamp(hsv.v, 0.0f, 1.0f);
	convert_hsv_rgb(hsv, pointNewRGB);
	return pointNewRGB;
}

void LeafTSDFTeeth::color_run(const Eigen::Vector3f& pointRGB, const float colorWeightNow, bool isTeethFrame, float normalZ)
{
	_forPara.lock();

	Eigen::Vector3f pointNewRGB = prepare_color_sample(pointRGB, normalZ);
	auto newColorWeight = colorWeightNow;

	if (colorWeightNow < (1e-5) || (pointNewRGB(0) < 1e-6 && pointNewRGB(1) < 1e-6 && pointNewRGB(2) < 1e-6))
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
		_color(0) = static_cast<unsigned char>(std::lround(std::clamp(pointNewRGB(0), 0.f, 1.f) * 255.f));
		_color(1) = static_cast<unsigned char>(std::lround(std::clamp(pointNewRGB(1), 0.f, 1.f) * 255.f));
		_color(2) = static_cast<unsigned char>(std::lround(std::clamp(pointNewRGB(2), 0.f, 1.f) * 255.f));
	}
	else if (_leafFlag._isTeeth == 0 && isTeethFrame)
	{// 无齿色，进来的齿色、权重直接赋值，齿色判断置为1
		_leafFlag._isTeeth = 1;

		_color(0) = static_cast<unsigned char>(std::lround(std::clamp(pointNewRGB(0), 0.f, 1.f) * 255.f));
		_color(1) = static_cast<unsigned char>(std::lround(std::clamp(pointNewRGB(1), 0.f, 1.f) * 255.f));
		_color(2) = static_cast<unsigned char>(std::lround(std::clamp(pointNewRGB(2), 0.f, 1.f) * 255.f));

		_colorWeight = newColorWeight;
	}
	else
	{// 有齿色，进来齿色，加权平均

		Eigen::Vector3f colorTemp = _color.cast<float>() / 255.0f;

		float denom = _colorWeight + newColorWeight;
		if (denom < 1e-6f) denom = 1.0f;
		Eigen::Vector3f result = (pointNewRGB * newColorWeight + colorTemp * _colorWeight) / denom;

		_color(0) = static_cast<unsigned char>(std::lround(std::clamp(result(0), 0.f, 1.f) * 255.f));
		_color(1) = static_cast<unsigned char>(std::lround(std::clamp(result(1), 0.f, 1.f) * 255.f));
		_color(2) = static_cast<unsigned char>(std::lround(std::clamp(result(2), 0.f, 1.f) * 255.f));

		_colorWeight = std::min(_colorWeight + newColorWeight, 20.0f);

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

void LeafTSDFTeeth::run_with_color_and_update(
	const float& TSDFInput,
	const float& weightInput,
	const Eigen::Vector3f& pointRGB,
	const float colorWeightNow,
	bool isTeethFrame,
	float normalZ,
	int isUpdataValue)
{
	run_with_prepared_color_and_update(
		TSDFInput,
		weightInput,
		prepare_color_sample(pointRGB, normalZ),
		colorWeightNow,
		isTeethFrame,
		isUpdataValue);
}

void LeafTSDFTeeth::run_with_prepared_color_and_update(
	const float& TSDFInput,
	const float& weightInput,
	const Eigen::Vector3f& preparedColor,
	const float colorWeightNow,
	bool isTeethFrame,
	int isUpdataValue)
{
	tbb::spin_mutex::scoped_lock guard(_forPara);

	if (_leafFlag._isLock)
	{
		return;
	}

	//<note 印模数据不融合会导致数据不连续，所以印模参与所有数据融合
	//_leafFlag._isNonRigid == true,则当前体块是非刚体；
	//_isNonRigid是true，如果_scanTime == 0 则把该体块当非刚融合；
	//_isNonRigid是false 则新的体块当刚体融合
	if (_leafFlag._isNonRigid || (_isNonRigid && !_scanTime))
	{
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

	const bool hasValidColor =
		colorWeightNow >= 1e-5f &&
		(preparedColor(0) >= 1e-6f || preparedColor(1) >= 1e-6f || preparedColor(2) >= 1e-6f);

	if (hasValidColor)
	{
		if (!(_leafFlag._isTeeth == 1 && (!isTeethFrame)))
		{
			if (_leafFlag._isTeeth == 0 && (!isTeethFrame))
			{
				_color(0) = static_cast<unsigned char>(std::lround(std::clamp(preparedColor(0), 0.f, 1.f) * 255.f));
				_color(1) = static_cast<unsigned char>(std::lround(std::clamp(preparedColor(1), 0.f, 1.f) * 255.f));
				_color(2) = static_cast<unsigned char>(std::lround(std::clamp(preparedColor(2), 0.f, 1.f) * 255.f));
			}
			else if (_leafFlag._isTeeth == 0 && isTeethFrame)
			{
				_leafFlag._isTeeth = 1;

				_color(0) = static_cast<unsigned char>(std::lround(std::clamp(preparedColor(0), 0.f, 1.f) * 255.f));
				_color(1) = static_cast<unsigned char>(std::lround(std::clamp(preparedColor(1), 0.f, 1.f) * 255.f));
				_color(2) = static_cast<unsigned char>(std::lround(std::clamp(preparedColor(2), 0.f, 1.f) * 255.f));

				_colorWeight = colorWeightNow;
			}
			else
			{
				Eigen::Vector3f colorTemp = _color.cast<float>() / 255.0f;

				float denom = _colorWeight + colorWeightNow;
				if (denom < 1e-6f) denom = 1.0f;
				Eigen::Vector3f result = (preparedColor * colorWeightNow + colorTemp * _colorWeight) / denom;

				_color(0) = static_cast<unsigned char>(std::lround(std::clamp(result(0), 0.f, 1.f) * 255.f));
				_color(1) = static_cast<unsigned char>(std::lround(std::clamp(result(1), 0.f, 1.f) * 255.f));
				_color(2) = static_cast<unsigned char>(std::lround(std::clamp(result(2), 0.f, 1.f) * 255.f));

				_colorWeight = std::min(_colorWeight + colorWeightNow, 20.0f);
			}
		}
	}

	_leafFlag._isUpdata = isUpdataValue;
}

void LeafTSDFTeeth::run_accumulated_prepared_color_and_update(
	float accumulatedTsdfWeighted,
	float accumulatedWeight,
	const Eigen::Vector3f& accumulatedPreparedColorWeighted,
	float accumulatedColorWeight,
	bool isTeethFrame,
	int isUpdataValue,
	int sampleCount)
{
	tbb::spin_mutex::scoped_lock guard(_forPara);

	if (_leafFlag._isLock)
	{
		return;
	}

	if (_leafFlag._isNonRigid || (_isNonRigid && !_scanTime))
	{
		float averageTsdfInput = accumulatedWeight > 1e-6f ? (accumulatedTsdfWeighted / accumulatedWeight) : 0.0f;
		float flag = 1.f;
		if ((fabs(_TSDF) > 0.1f && averageTsdfInput * _TSDF < 0.0f) || fabs(averageTsdfInput - _TSDF) > 0.3f)
			flag = -1.f;

		float denom = _weight + accumulatedWeight;
		if (denom > 1e-6f)
			_TSDF = (_TSDF * _weight + accumulatedTsdfWeighted) / denom;
		else
			_TSDF = 0.0f;

		_weight += flag * accumulatedWeight;
		if (_weight < 1e-5f)
		{
			_TSDF = 0.0f;
			_weight = 0.0f;
		}
		_leafFlag._isNonRigid = true;
	}
	else
	{
		_TSDF += accumulatedTsdfWeighted;
		_weight += accumulatedWeight;
	}
	_scanTime += sampleCount;

	const bool hasValidColor =
		accumulatedColorWeight >= 1e-5f &&
		(accumulatedPreparedColorWeighted(0) >= 1e-6f ||
		 accumulatedPreparedColorWeighted(1) >= 1e-6f ||
		 accumulatedPreparedColorWeighted(2) >= 1e-6f);

	if (hasValidColor)
	{
		const Eigen::Vector3f preparedColor = accumulatedPreparedColorWeighted / accumulatedColorWeight;
		if (!(_leafFlag._isTeeth == 1 && (!isTeethFrame)))
		{
			if (_leafFlag._isTeeth == 0 && (!isTeethFrame))
			{
				_color(0) = static_cast<unsigned char>(std::lround(std::clamp(preparedColor(0), 0.f, 1.f) * 255.f));
				_color(1) = static_cast<unsigned char>(std::lround(std::clamp(preparedColor(1), 0.f, 1.f) * 255.f));
				_color(2) = static_cast<unsigned char>(std::lround(std::clamp(preparedColor(2), 0.f, 1.f) * 255.f));
			}
			else if (_leafFlag._isTeeth == 0 && isTeethFrame)
			{
				_leafFlag._isTeeth = 1;
				_color(0) = static_cast<unsigned char>(std::lround(std::clamp(preparedColor(0), 0.f, 1.f) * 255.f));
				_color(1) = static_cast<unsigned char>(std::lround(std::clamp(preparedColor(1), 0.f, 1.f) * 255.f));
				_color(2) = static_cast<unsigned char>(std::lround(std::clamp(preparedColor(2), 0.f, 1.f) * 255.f));
				_colorWeight = accumulatedColorWeight;
			}
			else
			{
				Eigen::Vector3f colorTemp = _color.cast<float>() / 255.0f;
				float denom = _colorWeight + accumulatedColorWeight;
				if (denom < 1e-6f) denom = 1.0f;
				Eigen::Vector3f result = (preparedColor * accumulatedColorWeight + colorTemp * _colorWeight) / denom;

				_color(0) = static_cast<unsigned char>(std::lround(std::clamp(result(0), 0.f, 1.f) * 255.f));
				_color(1) = static_cast<unsigned char>(std::lround(std::clamp(result(1), 0.f, 1.f) * 255.f));
				_color(2) = static_cast<unsigned char>(std::lround(std::clamp(result(2), 0.f, 1.f) * 255.f));
				_colorWeight = std::min(_colorWeight + accumulatedColorWeight, 20.0f);
			}
		}
	}

	_leafFlag._isUpdata = isUpdataValue;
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
	//保留原有内存地址，仅将内容重置为初始状态，
	//从而避免悬空指针并解决在切换/重置场景下的崩溃
	if (_cubeInfoPool.size() == 0)
	{
		initCubeInfoPool();
		return;
	}
	_cubeInfoPool.reset_contents();
	_cubeInfoCounter = 0;
}



