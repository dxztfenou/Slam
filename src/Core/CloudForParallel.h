#pragma once
#include "Cloud.h"

#include <tbb\spin_mutex.h>
#include <fstream>
#include <vector>
#include <atomic>

class CloudForParallel
{
public:
	CloudForParallel() = default;
	CloudForParallel(const int toleranceValue, const int iniSize, const int addSize);

	virtual void ini(const int toleranceValue, const int iniSize, const int addSize);
	void ini_resize_show_pointnum(const int pointNum);

	const Cloud& get_cloud() const { return _cloud; }
	Cloud& get_cloudP() { return _cloud; }
	int get_vaild_cloudnum() const { return _cloudCountatomic; }
	int get_vaild_real_time() const { return _cloudValidatomic; }

	virtual const int add_and_getnum();

	void set_valid(const int validcount) { _cloudValidatomic = validcount; }
	void increase_valid() { _cloudValidatomic.fetch_add(1); }
	void decrease_valid() { _cloudValidatomic.fetch_sub(1); }

	virtual void remalloc_cloud();

	void set_cloud_point(int id, const Eigen::Vector3f& point);
	void set_cloud_normal(int id, const Eigen::Vector3f& normal);
	void set_cloud_color(int id, const Eigen::Vector3f& color, float colorWeight);

	void cloud_count_setzero();
	virtual void cloud_reset();

	void color_run(const float thisColorWeight, const Eigen::Vector3f& thisColor, const int resultId);

	void clear();

	virtual void set_cloud_zero(const int pointId);
	void set_cloud_color_zero(const int pointId);

	bool output_result(std::ofstream& output);
	bool input_result(std::ifstream& input);

	void resize_newptmaker(const int size);

	bool get_newptmarker(const int piId) { return (_cloudPointIsNew[piId]); }
	void set_newptmarker(const int piId, const bool isnew) { _cloudPointIsNew[piId] = isnew; }
	int get_stored_valid() { return _validReturn; }
	void set_stored_valid(const int validnum) { _validReturn = validnum; }

	void add_no_color_point_id(const int pointId) { _changePointNoColorId.push_back(pointId); }
	void reseve_no_color_vec(const int vecsize) { _changePointNoColorId.reserve(vecsize); }
	int get_no_color_vec_size() { return _changePointNoColorId.size(); }
	int get_no_color_Id(const int vecId) { return vecId < _changePointNoColorId.size() ? _changePointNoColorId[vecId] : -1; }
	std::vector<int>& get_no_color_pt_set() { return _changePointNoColorId; }
	void reset_no_color_vec() { std::vector<int>().swap(_changePointNoColorId); }

	void set_color_weight(const std::vector<float>& allcolorWeight) { _colorWeight = allcolorWeight; }
	float get_color_weight(int cldId) { return _colorWeight[cldId]; }

	const std::vector<float>& get_cloud_weights() { return _pointWeight; }
	float get_cloud_weight(int id);
	void set_cloud_weight(int id, const float weight);

protected:
	Cloud _cloud;///<存放结果的点云
	std::vector<float>_colorWeight;///<该变量记录了和这个变量id号相同的那个点是否已经达到稳定，如果稳定设置为true。
	std::atomic<int>_cloudCountatomic;///<用于在并行中统计有效点云个数
	std::atomic<char>_isRecycles;///<用于在并行中统计有效点云个数
	std::atomic<int>_recycleCount;///<用于在并行中统计有效点云个数
	std::vector<int>_recycleId;///<用于在并行中统计有效点云个数

	int _toleranceValue;///<容忍值，当点云的有效值和容器大小差值小于这个值时，重新分配容器大小
	int _addSize;///<给容器分配大小时增加的容量
	int _iniSize;///<客户在预分配点云个数时，点云的数量
	tbb::spin_mutex _poolLock;
	std::atomic<int>_cloudValidatomic;///<用于在并行中统计删减后的有效点计数
	std::vector<bool> _cloudPointIsNew;//用于确认该点是否为新增点，该变量用于实时删除显示杂点
	int _validReturn;//实时扫描中返回的有效点数，该值用于保证实时显示时显示点数不会减少
	std::vector<int> _changePointNoColorId;//纹理扫描中保存纹理图来之前新增的没有着色的点ID
	std::vector<float> _pointWeight;///<该变量记录该点对应权重
	bool isSetSafe; //用于防止多线程访问时resize和set冲突
};