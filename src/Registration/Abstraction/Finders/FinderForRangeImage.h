#ifndef ALGORITHM_FINDER_FOR_RANGE_IMAGE
#define ALGORITHM_FINDER_FOR_RANGE_IMAGE

#include "../InterFaces/IFinder.h"
#include "../InterFaces/ICloud.h"
#include "../RegistrationObject.h"
#include <Eigen/Core>
#include <BoundingBox.h>
#include <memory>
#include <vector>
#include "../Buffer.h"

class IGrouper;
class RangeImage;
class BoundingBox;

// 对RangeImage找点的封装（不使用AVX版本）
class FinderForRangeImage : public RegistrationObject, public IFinder, public RegistrationTest::ICloud
{
public:
	struct Option
	{
		int simpleRate = 4;			// 找点间隔
		double maxRadius = 2.0;		// 搜索半径
		double dotThre = 0.8;		// 法向阈值
		double percentage = 90;		// 删除点
		int minCorrPointNum = 10;	// 至少多少点对
		bool useCamPos = false;
		double specialRadius = 0.5;	// 仅用于后台拼接作为小半径使用
		bool useAIWeight = false;	// 是否启用AI信息（如果有）
		bool refineRt = false;		// 是否优化RT
	};
	struct ImageExtraInfo
	{
		ImageExtraInfo() {}
		ImageExtraInfo(int simpleRate);
		void reserve_frames(size_t n);
		void add_frame(const RangeImage* img);
		void add_frame(const RangeImage* img, double timeStamp, double receiveTime);
		void add_frame(const RangeImage* img, double& mapMs, double& gbufMs, double& boxMs, double& centerMs, double& radiusMs, double& camdirMs);
		void update_frame(int id, const RangeImage* img);
		void update_frame(int id, const RangeImage* img, double timeStamp, double receiveTime);
		void update_frame(int id, const RangeImage* img, double& mapMs, double& gbufMs, double& boxMs, double& centerMs, double& radiusMs, double& camdirMs);
		FinderForRangeImage::ImageExtraInfo clone();


		static ImageExtraInfo combine(const ImageExtraInfo& v1, const ImageExtraInfo& v2);

	public:
		int simpleRate = 1;
		std::shared_ptr<std::vector<std::shared_ptr<Eigen::MatrixXi>>> m_indexMaps;				// map信息
		std::shared_ptr<std::vector<BoundingBox>> m_localBoxs;				// 包络盒，全局坐标系，不含m_prigids
		std::shared_ptr<std::vector<Eigen::Vector3d>> m_centers;			// 重心点，全局坐标系，含m_prigids
		std::shared_ptr<std::vector<double>> m_radius;						// 帧半径
		std::shared_ptr<std::vector<Eigen::Vector3d>> m_camDir;				// 相机朝向
		std::shared_ptr<std::vector<std::vector<Eigen::Vector3i>>> m_gBuf; // 采样点集合
	};

	//考虑到RangeImage含有带id标志点成员，useRefPoint默认开启
	FinderForRangeImage(RegistrationObject* parent = nullptr, bool useRefPoint = true, bool useRefPointNoId = false, bool useCloud = true);

	/**	@brief			设置数据
	*	@param[in]		datas				主要数据，其中可含有带id标志点
	*	@param[in]		refPointsNoID		不带id标志点，可以为空，如果不为空，则必须与datas大小一致
	*   @oaram[in]		rejected			禁止寻找的点对
	*   @oaram[in/out]	rigids				deltaRt，大小必须与datas一致
	*   @oaram[in]		opt					找点参数
	*	@return			bool
	*/
	int set_data(const std::vector<const RangeImage*>& datas,
		const std::vector<std::vector<Eigen::Vector3d>>& refPointsNoID,
		const std::vector<std::pair<int, int>>* rejected,
		std::vector<RigidMatrix>& rigids,
		Option opt);
	// 重载版本，带缓存
	int set_data(const std::vector<const RangeImage*>& datas,
		const std::vector<std::vector<Eigen::Vector3d>>& refPointsNoID,
		const std::vector<std::pair<int, int>>* rejected,
		std::vector<RigidMatrix>& rigids,
		Option opt,
		FinderForRangeImage::ImageExtraInfo
	);

	void set_use_cam_pos(bool b) { opt.useCamPos = b; }

	inline Option get_opt() { return opt; }
	inline void set_opt(Option opt) { this->opt = opt; };
	void set_name(std::string n) { m_name = n; }
	std::string get_name() { return m_name; }
	//必须再set_data之后调用
	void set_special_flag(const Eigen::MatrixXi& gFlag, IGrouper* grouper);

protected:
	std::string m_name = "";

public:
	/*---------------------implement of IFinder-------------------------*/
	std::set<CorrPointType> support_types() override;
	bool has_connection(int site1, int site2) override;
	bool need_buffer() override;
	int get_corr_points_d(int siteid1, int siteid2, CorrPointType t, Output& datas, FinderBuffer& pbuffer) override;
	double cal_error_value_d(const Output& datas, CorrPointErrorType_e t, const std::vector<double>& weights) override;
	int update_delta_rt(int frameid, const RigidMatrix& deltaRt) override;
	int set_rt(int frameid, const RigidMatrix& rt) override;
	int update_search_radius(double radius) override;
	int update_percentage(double percentage) override;
	RigidMatrix get_delta_rt(int frameid) override;
	Eigen::Vector3d center(int site) override;
	int frame_size() override;
	double frame_radiaus(int site) override;
	RegistrationTest::ICloud* to_cloud() override { return this; }
	/*---------------------end implement of IFinder-------------------------*/

	/*---------------------implement of ICloud-------------------------*/
	int get_cloud(int imageId, std::vector<float>& buf, bool needNormal, bool needColor) override;
	int get_mesh(int imageId, std::vector<float>& buf, bool needNormal) override;
	int cloud_sz() override;
	bool has_normal() override { return true; }
	bool has_color() override;
	/*---------------------end implement of ICloud-------------------------*/
	const std::vector<const RangeImage*>* imgs() { return &m_imgs; }

	void copy(FinderForRangeImage& other);
	void use_point_dis(bool b);

public:
	static void calculate_buffer(const RangeImage* img, Eigen::MatrixXi& map,
		BoundingBox& box,
		Eigen::Vector3d& center,
		double& radius,
		Eigen::Vector3d& camDir,
		std::vector<Eigen::Vector3i>& gBuf,
		int sampleRate,
		double& mapMs,
		double& gbufMs,
		double& boxMs,
		double& centerMs,
		double& radiusMs,
		double& camdirMs);

private:
	int init(const std::vector<const RangeImage*>& datas,
		const std::vector<std::vector<Eigen::Vector3d>>& refPointsNoID,
		const std::vector<std::pair<int, int>>* rejected,
		std::vector<RigidMatrix>& rigids,
		Option opt);
	void init_buf();
	bool has_connection_n(int site1, int site2);
	bool has_connection_f(int site1, int site2);

protected:
	Option opt;
	std::vector<const RangeImage*> m_imgs;			// 数据源
	std::vector<std::vector<Eigen::Vector3d>> m_refNoId;			// 无id标志点，局部坐标系
	std::vector<RigidMatrix> m_prigids;				// 实时变化的rt
	std::shared_ptr<std::vector<std::shared_ptr<Eigen::MatrixXi>> > m_maps;		// map信息
	std::shared_ptr<std::vector<BoundingBox>> m_localBoxs;		// 包络盒，全局坐标系，不含m_prigids
	std::shared_ptr<std::vector<Eigen::Vector3d>> m_centers;	// 重心点，全局坐标系，含m_prigids
	std::shared_ptr<std::vector<double>> m_radius;				// 帧半径
	std::shared_ptr<std::vector<std::vector<bool>>> m_rejected;	// 没有链接的帧对
	std::shared_ptr<std::vector<Eigen::Vector3d>> m_camDir;		// 相机朝向
	std::shared_ptr<std::vector<std::vector<Eigen::Vector3i>>> m_gBuf; // 采样点集合
	std::shared_ptr<std::vector<std::vector<bool>>> m_specialRF;// 使用大半径
	bool hasRefPoint = false;									// 是否有带id标志点
	bool hasRefPointNoId = false;								// 是否有不带id标志点
	bool useRefPoint;											// 是否启用带id标志点
	bool useRefPointNoId;										// 是否启用不带id标志点
	bool useCloud;												// 是否启用点云
	std::set<CorrPointType> m_support;							// 支持的类型
	float m_meanDis = 0, m_meanThre = 0;						// 模型平均点距
};

#endif
