#pragma once
#include "leafPool.hpp"
#include <Eigen/Core>
#include <fstream>
#include <tbb/spin_mutex.h>

class LeafTSDFTeeth
{
public:
	//该叶子相关的cube中网格顶点，面片，cloud point id等信息
	class CubeInfo
	{
	public:
		CubeInfo();
		CubeInfo& operator= (const CubeInfo& from);

	public:
		int             _resultId;///<该叶子对应的在cloud中点的Id
		Eigen::Vector3i _gridPointsId;///<每个体块点上临近的三个交点ID
		int             _triangularId[5];///<Mc算法三角面片ID 对每个体块来说最多五个
	};

	struct Hsv
	{
		float h; // Hue [0, 360)
		float s; // Saturation [0, 1]
		float v; // Value (brightness) [0, 1]
	};

public:
	static void initCubeInfoPool();
	static void set_isNonRigid(bool isnonRigid);
	static bool can_batch_refusion_accumulate() { return !_isNonRigid; }
	static void reset_mem();

	LeafTSDFTeeth();
	LeafTSDFTeeth(const LeafTSDFTeeth& from);
	LeafTSDFTeeth& operator=(const LeafTSDFTeeth& from);

	void reset_ini();

	void delete_leaf_without_lock();

	void printf_out(std::ofstream& output);

	void set_isLock(const bool isLock);
	void set_scantime(const int newScanTime);

	bool get_isLock() const { return _leafFlag._isLock; }
	int get_scantime() const { return _scanTime; }
	float get_weight() const { return _weight; }
	const Eigen::Matrix<unsigned char, 3, 1>& get_color() const { return _color; }

	bool for_updata_expand();
	bool for_updata_expand_without_lock();
	
	bool get_isupdata();
	void set_isupdata(int b);
	void set_isupdata_without_lock(int b) { _leafFlag._isUpdata = b; }

	int get_resultId() const { return _cubeInfo ? _cubeInfo->_resultId : -1; }

	void set_point_id(int idx, int vid);
	int get_point_id(const int id) const;

	void set_triangular_id(const int idx, const int triangular_id);
	int get_triangular_id(const int idx) const;

	void set_color(const Eigen::Matrix<unsigned char, 3, 1>& colorSet) { _color = colorSet; }

	void set_resultId(const int resId);
	void clear_deserialized_runtime_state();

	void invaild_isupdata() { _leafFlag._isUpdata = 0; }

	void run(const float& TSDFInput, const float& weightInput, bool isTeethFrame = 1);
	void run(const float& TSDFInput, const float& weightInput,
		const Eigen::Vector3f& pointRGB, const float colorWeightNow, const int isUpdataValue) { }
	static Eigen::Vector3f prepare_color_sample(const Eigen::Vector3f& pointRGB, float normalZ);
	void run_with_color_and_update(
		const float& TSDFInput,
		const float& weightInput,
		const Eigen::Vector3f& pointRGB,
		const float colorWeightNow,
		bool isTeethFrame,
		float normalZ,
		int isUpdataValue);
	void run_with_prepared_color_and_update(
		const float& TSDFInput,
		const float& weightInput,
		const Eigen::Vector3f& preparedColor,
		const float colorWeightNow,
		bool isTeethFrame,
		int isUpdataValue);
	void run_accumulated_prepared_color_and_update(
		float accumulatedTsdfWeighted,
		float accumulatedWeight,
		const Eigen::Vector3f& accumulatedPreparedColorWeighted,
		float accumulatedColorWeight,
		bool isTeethFrame,
		int isUpdataValue,
		int sampleCount);
	void run_without_lock(const float& TSDFInput, const float& weightInput);

	void color_run(const Eigen::Vector3f& pointRGB, const float colorWeightNow);
	void color_run(const Eigen::Vector3f& pointRGB, const float colorWeightNow, bool isTeethFrame, float normalZ);
	void color_run(const Eigen::Matrix<unsigned char, 3, 1>& pointRGB, const float colorWeightNow);
	void color_run_without_lock(const Eigen::Vector3f& pointRGB, const float colorWeightNow);

	void run_add_data(const float addTSDF, const float addWeight, const int addScanTime);
	void run_deintegrate(const float& TSDFInput, const float weightInput);

	void set_weight(const float weight);

	float get_tsdf() const;

	void delete_leaf();

	void upData_AI_flag(const int info);

	void upData_AI_flag_without_lock(const int info);

	void upData_AI_flag_deintegrate(const int info);

	void add_ai_flag(const int flag) { _AIFlag.flag_int += flag; }
	int get_AI_flag() const { return _AIFlag.flag_int; }

	bool get_isValid() const { return _leafFlag._isValid; }
	void set_isValid(bool isValid) { _leafFlag._isValid = isValid; }

	bool get_isTeeth() const { return _leafFlag._isTeeth; }

	static void convert_rgb_hsv(const Eigen::Vector3f& rgb, Hsv& hsv);
	static void convert_hsv_rgb(const Hsv& hsv, Eigen::Vector3f& rgb);
	static float lerp_f(float a, float b, float t);

private:
	union LeafFlag
	{
		struct
		{
			bool _isLock : 1;			///<该叶子是否被锁定
			bool _isUpdata : 1;			///<该叶子是否被更新
			bool _isValid : 1;			///<当前体块是否有效，被当作是软组织删除后认为是无效的。
			bool _isTeeth : 1;			///<该叶子上的数据是否为牙齿数据（用以区分印模）
			bool _isNonRigid : 1;		///<当前叶子是否是非刚体融合
			bool _Reserve_1 : 1;
			bool _Reserve_2 : 1;
			bool _Reserve_3 : 1;
		};
		char flags;

		LeafFlag() :flags(0) {}
	};

	union AIFlag
	{
		int flag_int;
		char flag_c[4];
	};

public:
	static bool _isNonRigid;					///<是否是非刚体融合
	static leafPool<CubeInfo> _cubeInfoPool;		///<Mc算法三角面片ID 对每个体块来说最多五个
	static std::atomic<int> _cubeInfoCounter;						///<_cubeInfo已使用的数量

private:
	tbb::spin_mutex		_forPara;				///<并行时锁  //<next lock开销挺大的，可以考虑测试以结点并行优化

	CubeInfo* _cubeInfo;				///<每个体块点上临近的三个交点ID

	LeafFlag			_leafFlag;				///<叶子上的flag
	Eigen::Matrix<unsigned char, 3, 1>		_color;					///<代表了这个体块的颜色

	int					_scanTime;				///<某个叶子被影响到的次数
	float				_TSDF;					///<TSDF值,_isNonRigid == false时，_TSDF值为乘了_weight的值；_isNonRigid == true时，_TSDF值为真实值
	float				_weight;				///<叶子TSDF权重
	float				_colorWeight;			///<叶子的颜色权重
	AIFlag				_AIFlag;				///标记AI分类信息 第0子节标记牙齿，第1子节标记牙龈,第2个子节标记备牙
};
