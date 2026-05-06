#include "FinderForRangeImage.h"
#include <RangeImage.h>
#include "FinderBaseImp.h"
#include "../RegistrationHelper.h"
#include <unordered_map>
#include <chrono>
#include <algorithm>
#include <DebugHelper.h>
using namespace Registration;
using namespace std;
using namespace Eigen;

namespace {
inline double elapsed_ms(const std::chrono::steady_clock::time_point& start)
{
	return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
}

inline bool perf_watch_calculate_buffer_frame(int frameId)
{
	return frameId == 590 || frameId == 598 || frameId == 608 || frameId == 615
		|| frameId == 623 || frameId == 624 || frameId == 626 || frameId == 628 || frameId == 640;
}

struct Reg6FrameSample
{
	int idx = -1;
	int frameId = -1;
	int vn = 0;
	double mapMs = 0.0;
	double gbufMs = 0.0;
	double boxMs = 0.0;
	double centerMs = 0.0;
	double radiusMs = 0.0;
	double camdirMs = 0.0;
	double dx = 0.0;
	double dy = 0.0;
	double dz = 0.0;
	double volume = 0.0;
	int gbufSize = 0;
	int mapRows = 0;
	int mapCols = 0;
	int refPts = 0;
};

inline double percentile_sorted_copy(std::vector<double> values, double ratio)
{
	if (values.empty())
	{
		return 0.0;
	}
	std::sort(values.begin(), values.end());
	const double clamped = std::max(0.0, std::min(1.0, ratio));
	const size_t idx = static_cast<size_t>(clamped * static_cast<double>(values.size() - 1));
	return values[idx];
}
}

#define LOCAL_MAX 32767

void FinderForRangeImage::ImageExtraInfo::add_frame(const RangeImage* img, double& mapMs, double& gbufMs, double& boxMs, double& centerMs, double& radiusMs, double& camdirMs)
{
	auto sz = m_indexMaps->size();
	m_indexMaps->push_back(std::shared_ptr<Eigen::MatrixXi>(new Eigen::MatrixXi()));
	m_localBoxs->resize(sz + 1);
	m_centers->resize(sz + 1);
	m_radius->resize(sz + 1);
	m_camDir->resize(sz + 1);
	m_gBuf->resize(sz + 1);
	if (img)
		FinderForRangeImage::calculate_buffer(img, *m_indexMaps->back(), m_localBoxs->back(), m_centers->back(), m_radius->back(), m_camDir->back(), m_gBuf->back(), simpleRate, mapMs, gbufMs, boxMs, centerMs, radiusMs, camdirMs);
}

void FinderForRangeImage::ImageExtraInfo::add_frame(const RangeImage* img)
{
	double mapMs = 0.0, gbufMs = 0.0, boxMs = 0.0, centerMs = 0.0, radiusMs = 0.0, camdirMs = 0.0;
	add_frame(img, mapMs, gbufMs, boxMs, centerMs, radiusMs, camdirMs);
}

void FinderForRangeImage::ImageExtraInfo::add_frame(const RangeImage* img, double timeStamp, double receiveTime)
{
	(void)timeStamp;
	(void)receiveTime;
	add_frame(img);
}

void FinderForRangeImage::ImageExtraInfo::update_frame(int id, const RangeImage* img, double& mapMs, double& gbufMs, double& boxMs, double& centerMs, double& radiusMs, double& camdirMs)
{
	if (img)
		FinderForRangeImage::calculate_buffer(img, *m_indexMaps->at(id), m_localBoxs->at(id), m_centers->at(id), m_radius->at(id), m_camDir->at(id), m_gBuf->at(id), simpleRate, mapMs, gbufMs, boxMs, centerMs, radiusMs, camdirMs);
}

void FinderForRangeImage::ImageExtraInfo::update_frame(int id, const RangeImage* img)
{
	double mapMs = 0.0, gbufMs = 0.0, boxMs = 0.0, centerMs = 0.0, radiusMs = 0.0, camdirMs = 0.0;
	update_frame(id, img, mapMs, gbufMs, boxMs, centerMs, radiusMs, camdirMs);
}

void FinderForRangeImage::ImageExtraInfo::update_frame(int id, const RangeImage* img, double timeStamp, double receiveTime)
{
	(void)timeStamp;
	(void)receiveTime;
	update_frame(id, img);
}

template<typename T>
std::shared_ptr<T> copy_data(const std::shared_ptr<T>& d)
{
	return std::shared_ptr<T>(new T(*d));
}
FinderForRangeImage::ImageExtraInfo FinderForRangeImage::ImageExtraInfo::clone()
{
	FinderForRangeImage::ImageExtraInfo ret;
	ret.m_indexMaps = std::make_shared<std::vector<std::shared_ptr<Eigen::MatrixXi>>>();
	for (auto& t : *m_indexMaps)
		ret.m_indexMaps->push_back(copy_data(t));
	ret.m_indexMaps = copy_data(m_indexMaps);
	ret.m_localBoxs = copy_data(m_localBoxs);
	ret.m_centers = copy_data(m_centers);
	ret.m_radius = copy_data(m_radius);
	ret.m_camDir = copy_data(m_camDir);
	ret.m_gBuf = copy_data(m_gBuf);
	ret.simpleRate = simpleRate;
	return ret;
}

FinderForRangeImage::ImageExtraInfo FinderForRangeImage::ImageExtraInfo::combine(const FinderForRangeImage::ImageExtraInfo& v1, const FinderForRangeImage::ImageExtraInfo& v2)
{
	FinderForRangeImage::ImageExtraInfo ret(v1.simpleRate);
	for (auto& t : *v1.m_indexMaps)
		ret.m_indexMaps->push_back(t);
	for (auto& t : *v2.m_indexMaps)
		ret.m_indexMaps->push_back(t);

	for (auto& t : *v1.m_localBoxs)
		ret.m_localBoxs->push_back(t);
	for (auto& t : *v2.m_localBoxs)
		ret.m_localBoxs->push_back(t);

	for (auto& t : *v1.m_centers)
		ret.m_centers->push_back(t);
	for (auto& t : *v2.m_centers)
		ret.m_centers->push_back(t);

	for (auto& t : *v1.m_radius)
		ret.m_radius->push_back(t);
	for (auto& t : *v2.m_radius)
		ret.m_radius->push_back(t);

	for (auto& t : *v1.m_camDir)
		ret.m_camDir->push_back(t);
	for (auto& t : *v2.m_camDir)
		ret.m_camDir->push_back(t);

	for (auto& t : *v1.m_gBuf)
		ret.m_gBuf->push_back(t);
	for (auto& t : *v2.m_gBuf)
		ret.m_gBuf->push_back(t);

	return ret;
}

FinderForRangeImage::ImageExtraInfo::ImageExtraInfo(int simpleRate)
{
	this->simpleRate = simpleRate;
	m_indexMaps = std::make_shared<std::vector<std::shared_ptr<Eigen::MatrixXi>>>();
	m_localBoxs = std::make_shared<std::vector<BoundingBox>>();
	m_centers = std::make_shared<std::vector<Eigen::Vector3d>>();
	m_radius = std::make_shared<std::vector<double>>();
	m_camDir = std::make_shared<std::vector<Eigen::Vector3d>>();
	m_gBuf = std::make_shared<std::vector<std::vector<Eigen::Vector3i>>>();
}

FinderForRangeImage::FinderForRangeImage(RegistrationObject* parent, bool useRefPoint, bool useRefPointNoId, bool useCloud)
	:RegistrationObject(parent),
	useRefPoint(useRefPoint),
	useRefPointNoId(useRefPointNoId),
	useCloud(useCloud)
{
	// 不使用AVX，无需初始化
}

int FinderForRangeImage::set_data(const std::vector<const RangeImage*>& datas,
	const std::vector<std::vector<Eigen::Vector3d>>& refPointsNoID,
	const std::vector<std::pair<int, int>>* rejected,
	std::vector<RigidMatrix>& rigids,
	Option opt)
{
	auto totalTimer = std::chrono::steady_clock::now();
	auto initTimer = std::chrono::steady_clock::now();
	auto ret = init(datas, refPointsNoID, rejected, rigids, opt);
	double initMs = elapsed_ms(initTimer);
	if (ret != 0)
	{
		LogInfo("[PERF][REG5] finder_set_data_total_ms={} init_ms={} ret={} frame_count={}",
			elapsed_ms(totalTimer),
			initMs,
			ret,
			static_cast<int>(datas.size()));
		return ret;
	}
	//// 计算缓存
	//init_buf();

	//测试代码，主动add_frame
	auto extraInfoTimer = std::chrono::steady_clock::now();
	ImageExtraInfo info(opt.simpleRate);
	double extraInfoCtorMs = elapsed_ms(extraInfoTimer);
	auto addFrameLoopTimer = std::chrono::steady_clock::now();
	double totalMapMs = 0.0, totalGbufMs = 0.0, totalBoxMs = 0.0, totalCenterMs = 0.0, totalRadiusMs = 0.0, totalCamdirMs = 0.0;
	std::vector<Reg6FrameSample> reg6Samples;
	reg6Samples.reserve(datas.size());
	int frameIdx = 0;
	for (const auto* img : datas)
	{
		double mapMs = 0.0, gbufMs = 0.0, boxMs = 0.0, centerMs = 0.0, radiusMs = 0.0, camdirMs = 0.0;
		info.add_frame(img, mapMs, gbufMs, boxMs, centerMs, radiusMs, camdirMs);
		totalMapMs += mapMs;
		totalGbufMs += gbufMs;
		totalBoxMs += boxMs;
		totalCenterMs += centerMs;
		totalRadiusMs += radiusMs;
		totalCamdirMs += camdirMs;

		Reg6FrameSample sample;
		sample.idx = frameIdx;
		if (img)
		{
			sample.frameId = img->get_id();
			sample.vn = static_cast<int>(img->get_vn());
			sample.refPts = static_cast<int>(img->get_refPts().size());
		}
		sample.mapMs = mapMs;
		sample.gbufMs = gbufMs;
		sample.boxMs = boxMs;
		sample.centerMs = centerMs;
		sample.radiusMs = radiusMs;
		sample.camdirMs = camdirMs;
		if (img)
		{
			Eigen::Vector3f minBox, maxBox;
			sample.gbufSize = static_cast<int>(info.m_gBuf->back().size());
			sample.mapRows = info.m_indexMaps->back()->rows();
			sample.mapCols = info.m_indexMaps->back()->cols();
			info.m_localBoxs->back().get_bounding_box(minBox, maxBox);
			sample.dx = static_cast<double>(maxBox.x() - minBox.x());
			sample.dy = static_cast<double>(maxBox.y() - minBox.y());
			sample.dz = static_cast<double>(maxBox.z() - minBox.z());
			sample.volume = sample.dx * sample.dy * sample.dz;
		}
		reg6Samples.push_back(sample);
		++frameIdx;
	}
	double addFrameLoopMs = elapsed_ms(addFrameLoopTimer);
	if (!reg6Samples.empty())
	{
		std::vector<double> boxValues;
		std::vector<double> mapValues;
		boxValues.reserve(reg6Samples.size());
		mapValues.reserve(reg6Samples.size());
		for (const auto& sample : reg6Samples)
		{
			boxValues.push_back(sample.boxMs);
			mapValues.push_back(sample.mapMs);
		}

		auto boxTop = reg6Samples;
		std::sort(boxTop.begin(), boxTop.end(), [](const Reg6FrameSample& a, const Reg6FrameSample& b) { return a.boxMs > b.boxMs; });
		auto mapTop = reg6Samples;
		std::sort(mapTop.begin(), mapTop.end(), [](const Reg6FrameSample& a, const Reg6FrameSample& b) { return a.mapMs > b.mapMs; });

		double top3Box = 0.0, top5Box = 0.0, top3Map = 0.0, top5Map = 0.0;
		for (size_t i = 0; i < boxTop.size() && i < 5; ++i)
		{
			top5Box += boxTop[i].boxMs;
			if (i < 3) top3Box += boxTop[i].boxMs;
		}
		for (size_t i = 0; i < mapTop.size() && i < 5; ++i)
		{
			top5Map += mapTop[i].mapMs;
			if (i < 3) top3Map += mapTop[i].mapMs;
		}

		LogInfo("[PERF][REG7] add_frame_summary avg_box={:.3f} p95_box={:.3f} max_box={:.3f} top3_box_share={:.3f} top5_box_share={:.3f} avg_map={:.3f} p95_map={:.3f} max_map={:.3f} top3_map_share={:.3f} top5_map_share={:.3f} frame_count={}",
			totalBoxMs / reg6Samples.size(),
			percentile_sorted_copy(boxValues, 0.95),
			boxTop.front().boxMs,
			totalBoxMs > 0.0 ? top3Box / totalBoxMs : 0.0,
			totalBoxMs > 0.0 ? top5Box / totalBoxMs : 0.0,
			totalMapMs / reg6Samples.size(),
			percentile_sorted_copy(mapValues, 0.95),
			mapTop.front().mapMs,
			totalMapMs > 0.0 ? top3Map / totalMapMs : 0.0,
			totalMapMs > 0.0 ? top5Map / totalMapMs : 0.0,
			static_cast<int>(reg6Samples.size()));

		for (size_t i = 0; i < boxTop.size() && i < 5; ++i)
		{
			const auto& sample = boxTop[i];
			LogInfo("[PERF][REG7] top_box rank={} idx={} frameId={} vn={} gbufSize={} mapRows={} mapCols={} refPts={} box={:.3f} map={:.3f} gbuf={:.3f} bbox_vol={:.3f} bbox_dx={:.3f} bbox_dy={:.3f} bbox_dz={:.3f}",
				static_cast<int>(i + 1), sample.idx, sample.frameId, sample.vn, sample.gbufSize, sample.mapRows, sample.mapCols, sample.refPts, sample.boxMs, sample.mapMs, sample.gbufMs, sample.volume, sample.dx, sample.dy, sample.dz);
		}
		for (size_t i = 0; i < mapTop.size() && i < 5; ++i)
		{
			const auto& sample = mapTop[i];
			LogInfo("[PERF][REG7] top_map rank={} idx={} frameId={} vn={} gbufSize={} mapRows={} mapCols={} refPts={} map={:.3f} box={:.3f} gbuf={:.3f} bbox_vol={:.3f} bbox_dx={:.3f} bbox_dy={:.3f} bbox_dz={:.3f}",
				static_cast<int>(i + 1), sample.idx, sample.frameId, sample.vn, sample.gbufSize, sample.mapRows, sample.mapCols, sample.refPts, sample.mapMs, sample.boxMs, sample.gbufMs, sample.volume, sample.dx, sample.dy, sample.dz);
		}
	}
	LogInfo("[PERF][REG6] add_frame_breakdown_ms map={:.3f} gbuf={:.3f} box={:.3f} center={:.3f} radius={:.3f} camdir={:.3f} frame_count={}",
		totalMapMs, totalGbufMs, totalBoxMs, totalCenterMs, totalRadiusMs, totalCamdirMs, static_cast<int>(datas.size()));

	//将计算好的缓存赋值给成员变量
	auto assignTimer = std::chrono::steady_clock::now();
	m_maps = info.m_indexMaps;
	m_localBoxs = info.m_localBoxs;
	m_centers = info.m_centers;
	m_radius = info.m_radius;
	m_camDir = info.m_camDir;
	m_gBuf = info.m_gBuf;
	double assignMs = elapsed_ms(assignTimer);

	//注意, 如果是 set data, 通常需要将 center 转换到当前世界坐标系
	auto centerTransformTimer = std::chrono::steady_clock::now();
	for (int i = 0; i < m_centers->size(); ++i)
	{
		m_centers->at(i) = m_prigids.at(i) * m_centers->at(i);
	}
	double centerTransformMs = elapsed_ms(centerTransformTimer);
	LogInfo("[PERF][REG5] finder_set_data_total_ms={} init_ms={} extra_info_ctor_ms={} add_frame_loop_ms={} assign_ms={} center_transform_ms={} frame_count={} simpleRate={} refNoId_groups={}",
		elapsed_ms(totalTimer),
		initMs,
		extraInfoCtorMs,
		addFrameLoopMs,
		assignMs,
		centerTransformMs,
		static_cast<int>(datas.size()),
		opt.simpleRate,
		static_cast<int>(refPointsNoID.size()));

	return 0;
}

int FinderForRangeImage::set_data(const std::vector<const RangeImage*>& datas,
	const std::vector<std::vector<Eigen::Vector3d>>& refPointsNoID,
	const std::vector<std::pair<int, int>>* rejected,
	std::vector<RigidMatrix>& rigids,
	Option opt,
	FinderForRangeImage::ImageExtraInfo info)
{
	auto sz = datas.size();
	if (!info.m_indexMaps || !info.m_localBoxs || !info.m_centers || !info.m_radius || !info.m_camDir || !info.m_gBuf)
	{
		return -1;
	}
	if (info.m_indexMaps->size() != sz || info.m_localBoxs->size() != sz || info.m_centers->size() != sz ||
		info.m_radius->size() != sz || info.m_camDir->size() != sz || info.m_gBuf->size() != sz)
	{
		return -2;
	}
	LogDebug("set_data(info): this={}, info.m_localBoxs ptr={}", fmt::ptr(this), fmt::ptr(info.m_localBoxs.get()));

	m_maps = info.m_indexMaps;
	auto ret = init(datas, refPointsNoID, rejected, rigids, opt);
	if (ret != 0) return ret;
	m_localBoxs = info.m_localBoxs;
	m_centers = std::make_shared<std::vector<Eigen::Vector3d>>();
	*m_centers = *info.m_centers;
	for (int i = 0; i < sz; ++i)
	{
		m_centers->at(i) = m_prigids.at(i) * m_centers->at(i);
	}
	m_radius = info.m_radius;
	m_camDir = info.m_camDir;
	m_gBuf = info.m_gBuf;

	return ret;
}

void FinderForRangeImage::set_special_flag(const Eigen::MatrixXi& gFlag, IGrouper* grouper)
{
	if (!m_specialRF.get())
		m_specialRF = std::make_shared<std::vector<std::vector<bool>>>();
	m_specialRF->resize(frame_size());
	for (auto& t : *m_specialRF)
		t.assign(frame_size(), false);
	std::vector<int> sToG;
	sToG.resize(frame_size(), -1);
	auto& gInfo = grouper->group_info();
	for (int i = 0; i < gInfo.size(); ++i)
		for (auto& s : gInfo[i])
			sToG[s] = i;
	for (int id1 = 0; id1 < frame_size(); ++id1)
	{
		for (int id2 = 0; id2 < frame_size(); ++id2)
		{
			auto g1 = sToG[id1];
			auto g2 = sToG[id2];
			if (g1 < 0 || g2 < 0)
				continue;
			if (g1 == g2)
				continue;
			if (gFlag(g1, g2) <= 3)
				continue;
			(*m_specialRF)[id1][id2] = true;
		}
	}
	return;
}

std::set<CorrPointType> FinderForRangeImage::support_types()
{
	return m_support;
}

bool FinderForRangeImage::has_connection(int siteid1, int siteid2)
{
	if (!m_imgs.at(siteid1) || !m_imgs.at(siteid2))
		return false;
	// 不使用AVX，直接使用非AVX路径
	if (opt.useCamPos)
		return has_connection_n(siteid1, siteid2);
	else {
		// LogInfo("[DEBUG_CONN] calling has_connection_f({}, {})", siteid1, siteid2);
		return has_connection_f(siteid1, siteid2);
	}
}

bool FinderForRangeImage::need_buffer()
{
	return true;
}

int FinderForRangeImage::get_corr_points_d(int siteid1, int siteid2, CorrPointType t, Output& datas, FinderBuffer& buffer)
{
	datas.clear();
	if (m_rejected->at(siteid1)[siteid2]) {
		LogInfo("get_corr_points_d: Rejected pair {} - {}", siteid1, siteid2);
		return 0;
	}
	if (!m_imgs.at(siteid1) || !m_imgs.at(siteid2)) {
		LogInfo("get_corr_points_d: Null image for pair {} - {}", siteid1, siteid2);
		return 0;
	}
	if (t.classType == CorrPointClass_e::CLASS_CLOUD && useCloud)
	{
		auto radius = opt.maxRadius;
		if (m_specialRF)
		{
			if (!m_specialRF->at(siteid1)[siteid2])
				radius = opt.specialRadius;// 相邻的使用小半径
		}
		auto ptr = &datas.weights;
		if (!opt.useAIWeight)
			ptr = nullptr;
		// 不使用AVX，直接使用非AVX路径
		//if (opt.useCamPos)
		//{
		//	RangeImagePairFind::compute_points(
		//		*m_imgs.at(siteid1), m_prigids.at(siteid1), *m_maps->at(siteid1), m_localBoxs->at(siteid1),
		//		*m_imgs.at(siteid2), m_prigids.at(siteid2), *m_maps->at(siteid2), m_localBoxs->at(siteid2),
		//		opt.simpleRate, radius, opt.dotThre, opt.percentage, datas[0], datas[1], datas[2], ptr, false);
		//}
		//else
		//{
	// Validation and Repair logic for invalid bounding boxes
	if (m_localBoxs && siteid1 < m_localBoxs->size()) {
		Vector3f minBox, maxBox;
		auto& box = m_localBoxs->at(siteid1);
		box.get_bounding_box(minBox, maxBox);
		// Check for invalid box (min > max indicates uninitialized or corrupted)
		if (minBox[0] > maxBox[0]) {
			LogWarn("get_corr_points_d: Invalid BoundingBox detected for site {}, repairing from source", siteid1);
			Vector3f newMin, newMax;
			m_imgs[siteid1]->get_boundBox(newMin, newMax);
			box.set_bounding_box(newMin, newMax);
		}
	}

	FinderBaseImp::compute_points_fine(
				*m_imgs.at(siteid1), m_prigids.at(siteid1), *m_maps->at(siteid1), m_localBoxs->at(siteid1), m_gBuf->at(siteid1),
				*m_imgs.at(siteid2), m_prigids.at(siteid2), *m_maps->at(siteid2), m_localBoxs->at(siteid2),
				opt.simpleRate, radius, opt.dotThre, opt.percentage, datas[0], datas[1], datas[2], ptr, false, m_meanThre);
		//}
		if (t.errorType == CorrPointErrorType_e::TYPE_DIS || t.errorType == CorrPointErrorType_e::TYPE_MIX_DIS)
		{
			for (int i = 0; i < datas[0].size(); ++i)
			{
				auto& sp = datas[0][i];
				auto& dp = datas[1][i];
				auto& dn = datas[2][i];
				double d = (sp - dp).dot(dn);
				dp = sp - d * dn;
			}
		}
	}
	else if (t.classType == CorrPointClass_e::CLASS_REF && hasRefPointNoId && useRefPointNoId)
	{
		auto& sPts = datas[0];
		auto& dPts = datas[1];
		auto& _datas = m_imgs;
		auto& deltaRigids = m_prigids;

		//if (!RegistrationHelper::corr_point_of_ref_without_id(m_refNoId.at(siteid1), m_refNoId.at(siteid2),
		//	deltaRigids[siteid1] * _datas[siteid1]->get_rigidMatrix(), deltaRigids[siteid2] * _datas[siteid2]->get_rigidMatrix(), opt.maxRadius, sPts, dPts))
		//{
		//	sPts.clear();
		//	dPts.clear();
		//}
	}
	return 0;
}

double FinderForRangeImage::cal_error_value_d(const Output& datas, CorrPointErrorType_e t, const std::vector<double>& weights)
{
	return FinderBaseImp::cal_error_value_d(datas, t, weights);
}

static void refine(RigidMatrix& ret, Eigen::Vector3d p)
{
	auto v = ret * p;
	auto& r = ret.get_rotation();
	r.col(0).normalize();
	r.col(1) = r.col(1) - r.col(1).dot(r.col(0)) * r.col(0);
	r.col(1).normalize();
	r.col(2) = r.col(0).cross(r.col(1));
	r.col(2).normalize();
	ret.get_translation() = v - r * p;
}

int FinderForRangeImage::update_delta_rt(int frameid, const RigidMatrix& deltaRt)
{
	if (frameid < 0 || frameid >= frame_size() || frameid >= m_prigids.size() || !m_centers || frameid >= m_centers->size())
		return -1;
	if (opt.refineRt)
	{
		auto& rt = m_prigids.at(frameid);
		auto center0 = rt.accurate_inverse() * m_centers->at(frameid);
		rt = deltaRt * rt;
		refine(rt, center0);
		auto& center = m_centers->at(frameid);
		center = rt * center0;
	}
	else
	{
		auto& rt = m_prigids.at(frameid);
		rt = deltaRt * rt;
		auto& center = m_centers->at(frameid);
		center = deltaRt * center;
	}
	// m_localBoxs无需更新，在调用时会和deltaRt一起使用。参考RangeImagePairFind::compute_surface
	return 0;
}

int FinderForRangeImage::set_rt(int frameid, const RigidMatrix& rt)
{
	if (frameid < 0 || frameid >= frame_size() || frameid >= m_prigids.size() || !m_centers || frameid >= m_centers->size())
		return -1;
	auto& drt = m_prigids.at(frameid);
	auto& center = m_centers->at(frameid);
	center = rt * drt.accurate_inverse() * center;
	drt = rt;
	// m_localBoxs无需更新，在调用时会和deltaRt一起使用。参考RangeImagePairFind::compute_surface
	return 0;
}

int FinderForRangeImage::update_search_radius(double radius)
{
	if (radius < 0)
		return -1;
	opt.maxRadius = radius;
	// LogInfo("[DEBUG_UPDATE] FinderForRangeImage::update_search_radius: radius={}", radius);
	return 0;
}

int FinderForRangeImage::update_percentage(double percentage)
{
	if (percentage < 50.0 || percentage > 100.0)
		return -1;
	opt.percentage = percentage;
	return 0;
}

RigidMatrix FinderForRangeImage::get_delta_rt(int frameid)
{
	if (frameid < 0 || frameid >= frame_size() || frameid >= m_prigids.size())
		return RigidMatrix();
	return m_prigids.at(frameid);
}

Eigen::Vector3d FinderForRangeImage::center(int site)
{
	Eigen::Vector3d ret;
	if (!m_centers.get() || site < 0 || site >= m_centers->size())
	{
		log("center(int): input not illigal");
		return ret;
	}
	return m_centers->at(site);
}

int FinderForRangeImage::frame_size()
{
	return m_imgs.size();
}

int FinderForRangeImage::get_cloud(int imageId, std::vector<float>& buf, bool needNormal, bool needColor)
{
	buf.clear();
	if (imageId < 0 || imageId > frame_size())
		return -1;
	auto pdata = m_imgs.at(imageId);
	if (!pdata)
		return 0;
	auto& data = *pdata;
	if (needNormal && !data.is_enable_vNormal())
	{
		log("no normals!!!");
		return -1;
	}

	auto& rt = data.get_rigidMatrix();
	Eigen::Vector3f tmp, n;
	auto b = regDebug.get_property_b("FinderForRangeImage::DumpAIColor");
	for (auto& v : data.get_vCoords())
	{
		tmp = rt * v;
		for (int i = 0; i < 3; ++i)
			buf.push_back(tmp[i]);
		if (needNormal)
		{
			n = rt.transform_normal(data.get_vNrvs()[&v - &data.get_vCoords().front()]);
			for (int i = 0; i < 3; ++i)
				buf.push_back(n[i]);
		}
		if (needColor)
		{
			if (b)
			{
				//typedef unsigned char AIFlagType;// 当前版本 0表示无效点、1表示牙齿点、2表示牙龈点、3表示其他点
				auto idx = &v - &data.get_vCoords().front();
				Eigen::Vector3f c(1, 0, 0);
				if (idx < data.get_ai_info().size())
				{
					auto info = data.get_ai_info()[idx];
					if (info == 0)
						c << 0.2, 0.2, 0.2;
					if (info == 1)
						c << 1, 1, 1;
					if (info == 2)
						c << 1, 1, 0;
					if (info == 3)
						c << 1, 0, 1;
				}
				for (int i = 0; i < 3; ++i)
					buf.push_back(c[i]);
			}
			else {
				auto idx = &v - &data.get_vCoords().front();
				Eigen::Vector3f c(1, 0, 0);
				if (idx < data.get_vColors().size())
				{
					c = data.get_vColors()[&v - &data.get_vCoords().front()];
				}
				for (int i = 0; i < 3; ++i)
					buf.push_back(c[i]);
			}
		}
	}

	return 0;
}

int FinderForRangeImage::get_mesh(int imageId, std::vector<float>& buf, bool needNormal)
{
	//需要的时候再实现
	buf.clear();
	return -1;
}

int FinderForRangeImage::cloud_sz()
{
	return FinderForRangeImage::frame_size();
}

bool FinderForRangeImage::has_color()
{
	auto b = regDebug.get_property_b("FinderForRangeImage::DumpAIColor");
	int hasNum = 0;
	if (b)
	{
		for (auto& img : m_imgs)
		{
			if (!img)
				continue;
			if (img->get_vn() == 0)
				continue;
			if (img->get_ai_info().size() == 0)
				continue;
			++hasNum;
		}
		if (hasNum > 0)
			return true;
	}
	for (auto& img : m_imgs)
	{
		if (!img)
			continue;
		if (img->get_vn() == 0)
			continue;
		if (!img->is_enable_vColor())
			return false;
		++hasNum;
	}
	return hasNum > 0;
}

template<typename T>
std::shared_ptr<T> deepCopy(const std::shared_ptr<T>& in)
{
	std::shared_ptr<T> ret;
	if (in)
		ret = std::shared_ptr<T>(new T(*in));
	return ret;
}
void FinderForRangeImage::copy(FinderForRangeImage& other)
{
	LogInfo("copy: this={}, other={}, m_localBoxs ptr={}", fmt::ptr(this), fmt::ptr(&other), fmt::ptr(m_localBoxs.get()));
	other.opt = opt;
	other.m_imgs = m_imgs;
	other.m_refNoId = m_refNoId;

	other.m_prigids.resize(m_prigids.size());
	for (int i = 0; i < m_prigids.size(); ++i)
		other.m_prigids[i] = m_prigids[i];

	other.m_maps = deepCopy(m_maps);
	other.m_localBoxs = deepCopy(m_localBoxs);
	other.m_centers = deepCopy(m_centers);
	other.m_radius = deepCopy(m_radius);
	other.m_rejected = deepCopy(m_rejected);
	other.m_camDir = deepCopy(m_camDir);
	other.m_gBuf = deepCopy(m_gBuf);
	other.m_specialRF = deepCopy(m_specialRF);

	other.hasRefPoint = hasRefPoint;
	other.hasRefPointNoId = hasRefPointNoId;
	other.useRefPoint = useRefPoint;
	other.useRefPointNoId = useRefPointNoId;
	other.useCloud = useCloud;
	other.m_support = m_support;
	other.m_meanDis = m_meanDis;
	other.m_meanThre = m_meanThre;
}

void FinderForRangeImage::use_point_dis(bool b)
{
	for (auto& t : m_support)
	{
		if (t.classType == CorrPointClass_e::CLASS_CLOUD)
		{
			auto local = t;
			m_support.erase(t);
			local.errorType =
				b ? CorrPointErrorType_e::TYPE_DIS : CorrPointErrorType_e::TYPE_NORMAL_DIS;
			m_support.insert(local);
			return;
		}
	}
	return;
}

void FinderForRangeImage::calculate_buffer(const RangeImage* img, Eigen::MatrixXi& map, BoundingBox& box, Eigen::Vector3d& center, double& radius, Eigen::Vector3d& camDir, std::vector<Eigen::Vector3i>& gBuf, int simpleRate, double& mapMs, double& gbufMs, double& boxMs, double& centerMs, double& radiusMs, double& camdirMs)
{
	mapMs = gbufMs = boxMs = centerMs = radiusMs = camdirMs = 0.0;
	if (!img)
	{
		map.resize(0, 0);
		box.set_bounding_box(Eigen::Vector3f(1, 1, 1), Eigen::Vector3f(0, 0, 0));
		center.setZero();
		radius = 0;
		camDir.setZero();
		gBuf.clear();
		return;
	}
	// build_index_map
	auto mapTimer = std::chrono::steady_clock::now();
	gBuf.clear();
	map.resize(img->get_height(), img->get_width());
	map.setConstant(-1);
	for (int i1 = 0; i1 < (int)img->get_vn(); ++i1)
	{
		int u = img->get_vUVs()[i1].u;
		int v = img->get_vUVs()[i1].v;
		if (u >= 0 && u < img->get_height() && v >= 0 && v < img->get_width())
		{
			map(u, v) = i1;
		}
	}
	mapMs = elapsed_ms(mapTimer);

	// build_gBuf
	auto gbufTimer = std::chrono::steady_clock::now();
	for (int row = 0; row < img->get_height(); row += simpleRate)
	{
		for (int j = 0; j < img->get_width(); j += simpleRate)
		{
			if (map(row, j) < 0)
				continue;
			gBuf.push_back(Eigen::Vector3i(row, j, map(row, j)));
		}
	}
	gbufMs = elapsed_ms(gbufTimer);

	// get_boundBox
	auto boxTimer = std::chrono::steady_clock::now();
	Vector3f minBox, maxBox;
	img->get_boundBox(minBox, maxBox);
	box.set_bounding_box(minBox, maxBox);
	boxMs = elapsed_ms(boxTimer);

	// compute_center
	auto centerTimer = std::chrono::steady_clock::now();
	auto& data = *img;
	center.setZero();
	for (int j = 0; j < data.get_vn(); ++j)
	{
		center += data.get_vCoord(j).cast<double>();
	}
	center /= data.get_vn();
	centerMs = elapsed_ms(centerTimer);

	// compute_radius
	auto radiusTimer = std::chrono::steady_clock::now();
	auto& r = radius;
	r = 0;
	for (int j = 0; j < data.get_vn(); ++j)
	{
		auto t = (data.get_vCoord(j).cast<double>() - center).squaredNorm();
		r = std::max(r, t);
	}
	center = data.get_rigidMatrix() * center;
	r = std::sqrt(r);
	radiusMs = elapsed_ms(radiusTimer);

	// compute_camDir
	auto camdirTimer = std::chrono::steady_clock::now();
	auto rtInverse = data.get_rigidMatrix().inverse();
	auto camInfo = data.get_modified_camera_in_param();
	Eigen::Vector3d p1(-camInfo.get_cx() / camInfo.get_fx(), -camInfo.get_cy() / camInfo.get_fy(), 1);
	Eigen::Vector3d p2 = p1 * 2.0f;
	p1 = rtInverse * p1;
	p2 = rtInverse * p2;
	auto& dir = camDir;
	dir = p2 - p1;
	dir.normalize();
	camdirMs = elapsed_ms(camdirTimer);
	if (perf_watch_calculate_buffer_frame(img->get_id()))
	{
		LogInfo(
			"[PERF][BUFSTEP] frameId={} mapMs={:.4f} gbufMs={:.4f} boxMs={:.4f} centerMs={:.4f} radiusMs={:.4f} camdirMs={:.4f} gbufSize={} vn={}",
			img->get_id(),
			mapMs,
			gbufMs,
			boxMs,
			centerMs,
			radiusMs,
			camdirMs,
			static_cast<int>(gBuf.size()),
			img->get_vn());
	}
	return;
}

int FinderForRangeImage::init(const std::vector<const RangeImage*>& datas, const std::vector<std::vector<Eigen::Vector3d>>& refPointsNoID, const std::vector<std::pair<int, int>>* rejected, std::vector<RigidMatrix>& rigids, Option opt)
{
	auto initTotalTimer = std::chrono::steady_clock::now();
	if (datas.empty())
	{
		log("empty data!!");
		return -1;
	}
	auto allocTimer = std::chrono::steady_clock::now();
	// LogInfo("init: this={}, m_localBoxs ptr before={}", fmt::ptr(this), fmt::ptr(m_localBoxs.get()));
	// printf("INIT CALL: name=%s, this=%p\n", m_name.c_str(), this);
	bool hasMap = m_maps.get();
	if (!m_maps.get())
		m_maps = std::make_shared<std::vector<std::shared_ptr<Eigen::MatrixXi>>>();
	if (!m_localBoxs.get())
		m_localBoxs = std::make_shared<std::vector<BoundingBox>>();
	if (!m_centers.get())
		m_centers = std::make_shared<std::vector<Eigen::Vector3d>>();
	// LogInfo("init: this={}, m_localBoxs ptr after={}", fmt::ptr(this), fmt::ptr(m_localBoxs.get()));
	if (!m_radius.get())
		m_radius = std::make_shared<std::vector<double>>();
	if (!m_rejected.get())
		m_rejected = std::make_shared<std::vector<std::vector<bool>>>();
	if (!m_camDir.get())
		m_camDir = std::make_shared<std::vector<Eigen::Vector3d>>();
	if (!m_gBuf.get())
		m_gBuf = std::make_shared<std::vector<std::vector<Eigen::Vector3i>>>();
	double allocMs = elapsed_ms(allocTimer);
	m_specialRF = nullptr;
	hasRefPoint = false;
	hasRefPointNoId = false;
	//check data
	if (datas.size() <= 1 ||
		refPointsNoID.size() > 0 && refPointsNoID.size() != datas.size() ||
		rigids.size() != datas.size())
	{
		log("illegal input");
		return -1;
	}
	m_support.clear();

	std::vector<Eigen::MatrixXi> _maps;
	_maps.reserve(datas.size());
	std::vector<const Eigen::MatrixXi*> pmaps;
	auto mapBuildTimer = std::chrono::steady_clock::now();
	int mapBuildCount = 0;
	for (auto& t : datas)
	{
		int idx = &t - &datas.front();
		if (hasMap && idx < m_maps->size())
		{
			pmaps.push_back(m_maps->at(idx).get());
			continue;
		}
		Eigen::MatrixXi tmp;
		if (t)
		{
			t->create_vertices_index_map(tmp);
			++mapBuildCount;
		}
		_maps.push_back(tmp);
		pmaps.push_back(&_maps.back());
	}
	double mapBuildMs = elapsed_ms(mapBuildTimer);

	auto meanTimer = std::chrono::steady_clock::now();
	m_meanDis = RegistrationHelper::calc_models_average_distance(datas, pmaps);
	double meanMs = elapsed_ms(meanTimer);
	m_meanThre = m_meanDis * m_meanDis;
	m_prigids = rigids;
	m_imgs = datas;
	m_refNoId = refPointsNoID;
	auto rejectedTimer = std::chrono::steady_clock::now();
	m_rejected->resize(datas.size());
	for (auto& t : *m_rejected)
		t.assign(datas.size(), false);
	if (rejected)
	{
		for (auto& t : *rejected)
		{
			if (t.first < 0 || t.second < 0 || t.first >= datas.size() || t.second >= datas.size())
			{
				log("rejected is not right");
				return -1;
			}
			m_rejected->at(t.first)[t.second] = true;
			m_rejected->at(t.second)[t.first] = true;
		}
	}
	double rejectedMs = elapsed_ms(rejectedTimer);
	this->opt = opt;
	if (!this->opt.useCamPos)
	{
		log("accurate method is used.");
	}

	//ref check
	if (useCloud)
		m_support.insert(CorrPointType(CorrPointClass_e::CLASS_CLOUD, CorrPointErrorType_e::TYPE_NORMAL_DIS));
	//带id的标志点，采用更严格的标准
	unordered_map<int, Eigen::Vector3d> idToPos;
	unordered_map<int, int> idNum;
	hasRefPoint = true;
	int has = false;
	auto refWithIdTimer = std::chrono::steady_clock::now();
	int totalRefPts = 0;
	for (auto& data : datas)
	{
		if (!hasRefPoint)
			break;
		if (!data)
			continue;
		if (data->get_refPts().size() > 0)
		{
			has = true;
			totalRefPts += static_cast<int>(data->get_refPts().size());
			auto& rt = data->get_rigidMatrix();
			for (auto& t : data->get_refPts())
			{
				if (idToPos.find(t.corrId) == idToPos.end())
				{
					idToPos[t.corrId] = rt * t.coord;
					idNum[t.corrId] = 1;
					continue;
				}
				idNum[t.corrId]++;
				auto& v = idToPos[t.corrId];
				Vector3d dv = v - rt * t.coord;
				if (dv.squaredNorm() < 10000.0)
					continue;
				hasRefPoint = false;
				break;
			}
		}
	}
	for (auto& t : idNum)
		if (t.second > datas.size())
		{
			hasRefPoint = false;
			break;
		}
	if (!has) hasRefPoint = false;
	if (useRefPoint && hasRefPoint)
		m_support.insert(CorrPointType(CorrPointClass_e::CLASS_REF_WITH_ID, CorrPointErrorType_e::TYPE_DIS));
	double refWithIdMs = elapsed_ms(refWithIdTimer);

	//不带id标志点
	auto refNoIdTimer = std::chrono::steady_clock::now();
	int totalRefNoId = 0;
	if (refPointsNoID.size() == datas.size())
	{
		hasRefPointNoId = false;
		for (auto& t : refPointsNoID)
		{
			totalRefNoId += static_cast<int>(t.size());
			if (t.size() > 0)
			{
				hasRefPointNoId = true;
				break;
			}
		}
	}
	if (hasRefPointNoId && useRefPointNoId)
		m_support.insert(CorrPointType(CorrPointClass_e::CLASS_REF, CorrPointErrorType_e::TYPE_DIS));
	double refNoIdMs = elapsed_ms(refNoIdTimer);

	log("hasRefPoint: " + to_string(hasRefPoint));
	log("hasRefPointNoId: " + to_string(hasRefPointNoId));
	LogInfo("[PERF][REG9] init_breakdown total_ms={:.3f} alloc_ms={:.3f} map_build_ms={:.3f} mean_distance_ms={:.3f} rejected_ms={:.3f} ref_with_id_ms={:.3f} ref_no_id_ms={:.3f} frame_count={} hasMap={} mapBuildCount={} totalRefPts={} totalRefNoId={} meanDis={:.6f}",
		elapsed_ms(initTotalTimer), allocMs, mapBuildMs, meanMs, rejectedMs, refWithIdMs, refNoIdMs,
		static_cast<int>(datas.size()), hasMap, mapBuildCount, totalRefPts, totalRefNoId, m_meanDis);

	return 0;
}

double FinderForRangeImage::frame_radiaus(int site)
{
	if (!m_radius)
		return 0;
	return m_radius->at(site);
}

void FinderForRangeImage::init_buf()
{
	log("FinderForRangeImage init_buf starting...");
	auto& m_datas = m_imgs;
	size_t sz = m_datas.size();

	// 1. 预先分配所有空间，避免并行过程中 vector 扩容导致的内存迁移
	m_maps->assign(sz, nullptr);
	for (size_t i = 0; i < sz; ++i)
		m_maps->at(i) = std::make_shared<Eigen::MatrixXi>();

	m_localBoxs->assign(sz, BoundingBox());
	m_centers->assign(sz, Eigen::Vector3d::Zero());
	m_radius->assign(sz, 0.0);
	m_camDir->assign(sz, Eigen::Vector3d::Zero());
	m_gBuf->assign(sz, std::vector<Eigen::Vector3i>());

	// 2. 局部变量捕获，减少对 this 的重复寻址
	auto& prigids = m_prigids;
	auto& maps = *m_maps;
	auto& boxs = *m_localBoxs;
	auto& centers = *m_centers;
	auto& radius = *m_radius;
	auto& dirs = *m_camDir;
	auto& gbufs = *m_gBuf;
	int simpleRate = opt.simpleRate;

	auto calc_center_Body = [&](uint64_t s, uint64_t e) -> void
		{
			for (size_t i = s; i != e; ++i)
			{
				if (!m_datas[i]) continue;

				// 调用核心计算函数
				double mapMs = 0.0, gbufMs = 0.0, boxMs = 0.0, centerMs = 0.0, radiusMs = 0.0, camdirMs = 0.0;
				calculate_buffer(m_datas[i], *maps[i], boxs[i], centers[i],
					radius[i], dirs[i], gbufs[i], simpleRate, mapMs, gbufMs, boxMs, centerMs, radiusMs, camdirMs);

				// 关键：确保 prigids[i] 已经被 init() 函数正确赋值
				// prigids 是在此函数之前的 init() 中完成赋值的，只读访问是线程安全的
				centers[i] = prigids[i] * centers[i];
			}
		};

	// 3. 执行 TBB 并行
	if (_threadN > 1)
		RegistrationHelper::tbb_run(0, sz, calc_center_Body, _threadN);
	else
		calc_center_Body(0, sz);


	return;
}

bool FinderForRangeImage::has_connection_n(int siteid1, int siteid2)
{
	if (m_rejected->at(siteid1)[siteid2])
		return false;
	//相机夹角

	auto& direct1 = m_camDir->at(siteid1);
	auto& direct2 = m_camDir->at(siteid2);
	if (direct1.dot(direct2) < 0)
		return false;

	auto& srcStep = opt.simpleRate;
	auto& maxDis = opt.maxRadius;
	auto& normThre = opt.dotThre;
	auto& percentage = opt.percentage;
	if (srcStep <= 0 || maxDis <= 0 || normThre <= 0 || percentage <= 0 || percentage > 100)
		return false;
	auto& srcImage = *m_imgs.at(siteid1);
	auto& destImage = *m_imgs.at(siteid2);
	auto& srcLocalBox = m_localBoxs->at(siteid1);
	auto& destLocalBox = m_localBoxs->at(siteid2);
	auto& srcMap = *m_maps->at(siteid1);
	auto& destMap = *m_maps->at(siteid2);

	RigidMatrix srcRT = m_prigids.at(siteid1) * srcImage.get_rigidMatrix();
	RigidMatrix destRT = m_prigids.at(siteid2) * destImage.get_rigidMatrix();

	BoundingBox intersectBox;
	auto dstCam = destImage.get_modified_camera_in_param();
	if (!FinderBaseImp::compute_surface(srcRT, srcLocalBox, dstCam,
		destImage.get_width(), destImage.get_height(), destRT, destLocalBox, maxDis, intersectBox)) return false;

	RigidMatrix src2destRigid = destRT.inverse() * srcRT;

	Vector3f srcPoint, srcNormal;
	Vector2f imagesCoord;
	int num = 0;
	for (auto& t : m_gBuf->at(siteid1))
	{
		auto& idx = t[2];
		if (idx < 0) continue;
		const Vector3f& point = srcImage.get_vCoord(idx);
		if (!intersectBox.is_in_box(point)) continue;
		srcPoint = src2destRigid * point;

		dstCam.point_to_image(srcPoint, imagesCoord);
		int xIdx = static_cast<int>(imagesCoord.x());
		int yIdx = static_cast<int>(imagesCoord.y());

		if (xIdx < 0 || xIdx >= destImage.get_width()) continue;
		if (yIdx < 0 || yIdx >= destImage.get_height()) continue;
		if (destMap(yIdx, xIdx) < 0) continue;
		const Vector3f& destPoint = destImage.get_vCoord(destMap(yIdx, xIdx));
		if (std::abs(destPoint.z() - srcPoint.z()) > maxDis) continue;
		srcNormal = src2destRigid.transform_normal(srcImage.get_vNrv(idx));
		const Vector3f& destNormal = destImage.get_vNrv(destMap(yIdx, xIdx));
		if (srcNormal.dot(destNormal) < normThre) continue;

		++num;
		if (num >= opt.minCorrPointNum)
			return true;
	}

	return false;
}

bool FinderForRangeImage::has_connection_f(int siteid1, int siteid2)
{
	if (m_rejected->at(siteid1)[siteid2]) {
		// LogInfo("[DEBUG_CONN] Rejected pair {} - {} (m_rejected)", siteid1, siteid2);
		return false;
	}

	auto& srcStep = opt.simpleRate;
	auto& maxDis = opt.maxRadius;
	auto& normThre = opt.dotThre;
	auto& percentage = opt.percentage;
	if (srcStep <= 0 || maxDis <= 0 || normThre <= 0 || percentage <= 0 || percentage > 100)
		return false;
	auto& srcImage = *m_imgs.at(siteid1);
	auto& destImage = *m_imgs.at(siteid2);
	auto& srcLocalBox = m_localBoxs->at(siteid1);
	auto& destLocalBox = m_localBoxs->at(siteid2);
	auto& srcMap = *m_maps->at(siteid1);
	auto& destMap = *m_maps->at(siteid2);

	RigidMatrix srcRT = m_prigids.at(siteid1) * srcImage.get_rigidMatrix();
	RigidMatrix destRT = m_prigids.at(siteid2) * destImage.get_rigidMatrix();

	BoundingBox intersectBox;
	auto dstCam = destImage.get_modified_camera_in_param();

	// static int log_limit = 0;
	bool do_log = false;
	// if (maxDis > 1.0 || log_limit < 5) 
	// {
	// 	if (maxDis <= 1.0) log_limit++;
	// 	do_log = true;
	// 	LogInfo("[DEBUG_CONN] Check {}->{}, maxDis={}", siteid1, siteid2, maxDis);
	// }

	if (!FinderBaseImp::compute_surface(srcRT, srcLocalBox, dstCam,
		destImage.get_width(), destImage.get_height(), destRT, destLocalBox, maxDis, intersectBox)) 
	{
		// if (do_log) LogInfo("[DEBUG_CONN] compute_surface failed");
		return false;
	}

	RigidMatrix src2destRigid = destRT.inverse() * srcRT;

	Vector3f srcPoint, srcNormal, finalDNorm, finalDpt, buf;
	Vector2f imagesCoord;

	int num = 0;
	for (auto& t : m_gBuf->at(siteid1))
	{
		auto& idx = t[2];
		if (idx < 0) continue;
		const Vector3f& point = srcImage.get_vCoord(idx);
		if (!intersectBox.is_in_box(point)) continue;
		auto& spt = srcPoint;
		spt = src2destRigid * point;
		buf = spt;

		bool found = false;
		bool fine = false;
		int ijLast[2];
		for (int k = 0;; ++k)
		{
			// 对Destination找对应点,目标点不存在
			dstCam.point_to_image(buf, imagesCoord);
			int xIdx = static_cast<int>(imagesCoord.x());
			int yIdx = static_cast<int>(imagesCoord.y());
			if (k >= 1 && xIdx == ijLast[0] && yIdx == ijLast[1])
			{
				//fine = true;
				break;
			}
			ijLast[0] = xIdx;
			ijLast[1] = yIdx;
			if (xIdx < 0 || xIdx >= destImage.get_width()) break;
			if (yIdx < 0 || yIdx >= destImage.get_height()) break;
			// srcImage中顶点法向转到destImage的法向
			Eigen::Vector3f s2dNorm = src2destRigid.transform_normal(srcImage.get_vNrv(idx));

			if (destMap(yIdx, xIdx) < 0)
				break;
			//2 寻找对应点(destImage点), 用直接投影，判断他们距离是接近阈值。
			Vector3f dpt = destImage.get_vCoord(destMap(yIdx, xIdx));
			float  distance = dpt[2] - spt[2];                    ///<转换深度值与destImage深度值
			if (std::fabs(distance) > maxDis)
			{
				break;
			}

			// 两个模型法向夹角，N1 * N2>0.7
			Vector3f dnorm = destImage.get_vNrv(destMap(yIdx, xIdx));
			auto v = s2dNorm.dot(dnorm);
			if (v < normThre)
			{
				break;
			}
			auto dp = dpt - spt;
			found = true;
			finalDpt = dpt;
			finalDNorm = dnorm;
			if (std::abs(dp.dot(dnorm)) > 0.86 * dp.norm() && std::abs(dp.dot(s2dNorm)) > 0.86 * dp.norm())
			{
				fine = true;
				break;
			}
			if ((finalDpt - spt).squaredNorm() <= m_meanThre)
			{
				fine = true;
				break;
			}
			if (k == 5)
			{
				// if (do_log) LogInfo("[DEBUG_CONN] Point {} iter limit reached", idx);
				break;
			}
			// 下一轮的起点
			buf = spt + dp.dot(dnorm) / v * s2dNorm;
			//验证
			auto v1 = (buf - spt).cross(s2dNorm).norm();
			auto v2 = (buf - dpt).dot(dnorm);
			int ks = 0;
		}
		if (!found || !fine)
		{
			continue;
		}

		//保存对应点

		++num;
		if (num >= opt.minCorrPointNum)
		{
			// if (do_log) LogInfo("[DEBUG_CONN] Connection FOUND with {} points", num);
			return true;
		}
	}
	
	// if (do_log) LogInfo("[DEBUG_CONN] Connection FAILED. Found {} points (required {})", num, opt.minCorrPointNum);
	return false;
}
