#include "ContinuousRegistration.h"
#include "ContinuousRegistrationWithKeyframe.h"
#include "Abstraction/Groupers/TeethScanGrouper.h"
#include <Abstraction/AllHeader.h>
#include <commonTool.h>
#include <fstream>
#include <iomanip>
#include "SimpleArchiveConfig.h"
#include "Abstraction/DebugHelper/DumpDataStructure.h"
#include "DebugHelper.h"
#include <chrono>
#include "ContinousSelectKeyFrame.h"
#include <RangeData.h>
#include <nearestSearch.h>
#include <Abstraction/Finders/FinderBaseImp.h>

#include <float.h>
#include <set>
// 使用精简版 Pipeline（只支持 RangeImage）
//#include "../../RegistrationPipeline_RangeImageOnly.h"
// 如果需要使用完整版，取消下面的注释并注释掉上面的行
#include "RegistrationPipeline.h"

#include <Abstraction/Groupers/ExpandGrouper.h>
#include "Viewer/viewer.h"

using namespace std;

// 开关：配准各阶段耗时量测。注释掉此行可禁用所有 [TIMING] 日志。
#define DEBUG_TIME_CONSUME
//// 开关：配准结果文本输出。注释掉此行可禁用所有 [DUMP_RT] 日志和TXT输出。
//#define DEBUG_DUMP_RT_TXT

static const double FINE_DIS = 0.3;
static int testV1 = 0;


using namespace RegistrationTest;

#define NOT_INIT 3
#define SOLVED 1
#define HALF_SOLVED 2

static uint64_t microseconds_time_since_epoch()
{
	using namespace std::chrono;
	auto tNow = high_resolution_clock::now();
	auto c = tNow.time_since_epoch();
	auto c2 = duration_cast<microseconds>(c);
	auto ret = c2.count();
	if (ret < 0)
		return 0;
	return ret;
}

	static void check_rt(const RigidMatrix& rt)
	{
		return;
	}

	static RigidMatrix inverseRT(const RigidMatrix& t)
	{
		RigidMatrix mat;
		mat.set_rotation(t.get_rotation().inverse());
		mat.set_translation(-mat.get_rotation() * t.get_translation());
		return mat;
	}
	static Eigen::MatrixXi gen_graph(const std::vector<std::vector<bool>>& gflags, IGrouper* grouper)
	{
		Eigen::MatrixXi mm, ml;
		mm.resize(gflags.size(), gflags.size());
		mm.setConstant(999);

		for (int i = 0; i < gflags.size(); ++i)
		{
			for (int j = 0; j < gflags[i].size(); ++j)
			{
				if (i == j)
					mm(i, j) = 0;
				else if (gflags[i][j])
					mm(i, j) = 1;
			}
		}
		ml = mm;
		int maxNum = 1;
		while (true)
		{
			int num = 0;
			if (maxNum >= 4)
				break;
			maxNum *= 2;
			mm = ml;
			for (int row = 0; row < ml.rows(); ++row)
			{
				for (int col = 0; col < ml.cols(); ++col)
				{
					if (ml(row, col) < 999)
						continue;
					for (int k = 0; k < ml.rows(); ++k)
					{
						if (k == row || k == col)
							continue;
						if (mm(k, col) < 999 && mm(k, row) < 999)
						{
							++num;
							ml(row, col) = std::min(ml(row, col), mm(k, col) + mm(k, row));
						}
					}
				}
			}
			if (num == 0)
				break;
		}

		return ml;
		//dump
		std::map<int, std::vector<Eigen::Vector3f>> dd;
		std::vector<Eigen::Vector3f> cc;
		for (int row = 0; row < ml.rows(); ++row)
		{
			cc.push_back(grouper->centers()[row].cast<float>());
		}
		for (int row = 0; row < ml.rows(); ++row)
		{
			for (int col = 0; col < ml.cols(); ++col)
			{
				auto v = ml(row, col);
				if (v <= 0 || v >= 999)
					continue;
				dd[v].push_back(cc[row]);
				dd[v].push_back(cc[col]);
			}
		}

		auto dump_line = [](std::vector<Eigen::Vector3f>& counter, std::vector<Eigen::Vector3f>& colors, const char* file)
		{
			return;
			if (colors.size() != counter.size())
				return;
			std::vector<float> buf;
			uint64_t sz = counter.size();
			for (int i = 0; i < sz; ++i)
			{
				auto p = counter[i];
				auto c = colors[i];
				for (int j = 0; j < 3; ++j)
					buf.push_back(p[j]);
				for (int j = 0; j < 3; ++j)
					buf.push_back(c[j]);
			}
			std::fstream fs;
			fs.open(file, std::ios_base::out | std::ios_base::binary);
			fs.write((char*)&sz, sizeof(int64_t));
			fs.write((char*)&buf.front(), buf.size() * sizeof(float));
			fs.close();

			return;
		};
		for (auto& tt : dd)
		{
			auto& t = tt.second;
			std::vector<Eigen::Vector3f> colors;
			colors.assign(t.size(), Eigen::Vector3f(0.0, 0.2, 0.8));
			string file = "D:/temp/" + to_string(tt.first) + ".ldat";
			dump_line(t, colors, file.c_str());
		}

		int j = 0;
		return ml;
	}

	static std::vector<int> gen_neighbors(IFinder* finder, int id, KdTree<Eigen::Vector3d>& tree)
	{
		std::vector<int> nbs;
		std::vector<pair<int, double>> buf;

		auto r1 = finder->frame_radiaus(id);
		std::vector<int> pId; std::vector<KdTree<Eigen::Vector3d>::DistanceType> dis2;
		tree.knnSearch(finder->center(id), 10, pId, dis2);
		return pId;
	}

	class FinderForRangeImageWithFlag: public FinderForRangeImage
	{
	public:
		// 精简版：不支持标志点，useRefPoint = false
		FinderForRangeImageWithFlag(RegistrationObject* parent = nullptr, bool useRefPoint = false, bool useRefPointNoId = false, bool useCloud = true)
			:FinderForRangeImage(parent, useRefPoint, useRefPointNoId, useCloud)
		{
			
		}

		// 重载版本，带缓存（精简版：不支持标志点）
		int set_data(const std::vector<const RangeImage*>& datas,
			const std::vector<std::vector<Eigen::Vector3d>>& refPointsNoID,  // 精简版：此参数被忽略
			const std::vector<std::pair<int, int>>* rejected,
			std::vector<RigidMatrix>& rigids,
			Option opt,
			FinderForRangeImage::ImageExtraInfo info,
			std::vector<bool> deleted
			)
		{
			// 精简版：传入空的 refPointsNoID（不使用标志点）
			std::vector<std::vector<Eigen::Vector3d>> emptyRefPoints;
			auto ret = FinderForRangeImage::set_data(datas, emptyRefPoints, rejected, rigids, opt, info);
			if (0 != ret)
				return ret;
			m_deleted = deleted;
			return 0;
		}

		/*---------------------implement of IFinder-------------------------*/
		bool has_connection(int site1, int site2) override
		{
			if (m_deleted[site1] || m_deleted[site2])
				return false;
			return FinderForRangeImage::has_connection(site1, site2);
		}
		int get_corr_points_d(int siteid1, int siteid2, CorrPointType t, IFinder::Output& datas, FinderBuffer& pbuffer) override
		{
			datas.clear();
			if (m_deleted[siteid1] || m_deleted[siteid2])
				return 0;
			return FinderForRangeImage::get_corr_points_d(siteid1, siteid2, t, datas, pbuffer);
		}
		RegistrationTest::ICloud* to_cloud() override { return this; }
		/*---------------------end implement of IFinder-------------------------*/

		/*---------------------implement of ICloud-------------------------*/
		int get_cloud(int imageId, std::vector<float>& buf, bool needNormal, bool needColor) override
		{
			return -1;
		}
		int get_mesh(int imageId, std::vector<float>& buf, bool needNormal) override
		{
			return -1;
		}
		int cloud_sz() override
		{
			return 0;
		}
		/*---------------------end implement of ICloud-------------------------*/

	private:
		std::vector<bool> m_deleted;
	};

	static string path = "D:/RegContinuousTest/";
	static RigidMatrix inverse(const RigidMatrix& rt)
	{
		RigidMatrix ret;
		ret.get_rotation() = rt.get_rotation().inverse();
		ret.get_translation() = -ret.get_rotation() * rt.get_translation();
		return ret;
	}

	RegContinousWithKeyFrame::RegContinousWithKeyFrame(CallBackEx callBack, Option opt)
		:m_useLock(opt.combineDistance)
	{
		m_dump = new RegContinousDump("ContinuousRegistration");
		m_dump->start_flag("header");
		string str;
		str += "threadSave: " + to_string(opt.threadSafe) + "\n";
		str += "adjDis: " + to_string(opt.combineDistance) + "\n";
		str += "updateDis: " + to_string(opt.updateDis) + "\n";
		str += "simpleRate: " + to_string(opt.simpleRate) + "\n";
		str += "version: " + to_string(1) + "\n";
		str += "reduceShift: " + to_string(opt.reduceShift) + "\n";
		str += "useGInfo: " + to_string(opt.useGInfo) + "\n";
		str += "leastUpdateThre: " + to_string(opt.leastUpdateThre) + "\n";
		str += "maxUpdateThre: " + to_string(opt.maxUpdateThre) + "\n";
		str += "isIntraoral: " + to_string(opt.isIntraoral) + "\n";
		str += "selectFirstIfFramesTooMuch: " + to_string(opt.selectFirstIfFramesTooMuch) + "\n";
		m_dump->write_data(str.c_str(), str.length() + 1);
		m_dump->end_flag();

		m_pWorker = new RegContinousWithKeyframeWorker(&m_parallelAccess, callBack, opt, m_dump, [this](bool b)
		{
			this->set_update(b);
		}, nullptr);
	}

	RegContinousWithKeyFrame::RegContinousWithKeyFrame(CallBackEx callBack, Option opt,
		const std::vector<const RangeImage*>& fixFrames)
	{
		m_dump = new RegContinousDump("ContinuousRegistration");
		m_dump->start_flag("header");
		string str;
		str += "threadSave: " + to_string(opt.threadSafe) + "\n";
		str += "adjDis: " + to_string(opt.combineDistance) + "\n";
		str += "updateDis: " + to_string(opt.updateDis) + "\n";
		str += "reduceShift: " + to_string(opt.reduceShift) + "\n";
		str += "useGInfo: " + to_string(opt.useGInfo) + "\n";
		str += "simpleRate: " + to_string(opt.simpleRate) + "\n";
		str += "version: " + to_string(1) + "\n";
		str += "leastUpdateThre: " + to_string(opt.leastUpdateThre) + "\n";
		str += "maxUpdateThre: " + to_string(opt.maxUpdateThre) + "\n";
		str += "isIntraoral: " + to_string(opt.isIntraoral) + "\n";
		m_dump->write_data(str.c_str(), str.length() + 1);
		m_dump->end_flag();
		m_dump->_fixImages = fixFrames;

		m_pWorker = new RegContinousWithKeyframeWorker(&m_parallelAccess, callBack, opt, m_dump, [this](bool b)
		{
			this->set_update(b);
		}, &fixFrames);
	}

	RegContinousWithKeyFrame::~RegContinousWithKeyFrame()
	{
		lock();
		m_pWorker->stop();
		delete m_pWorker;
		unlock();
		if (m_dump)
			m_dump->flush();
		delete m_dump;
	}

	ContinuousRegistration::FastRegObject RegContinousWithKeyFrame::create_fast_reg_object(int idx0)
	{
		if (!is_alive())
			return nullptr;
		shared_ptr<lock_guard<std::mutex>> _locker;
		if (m_useLock) _locker = shared_ptr<lock_guard<std::mutex>>(new lock_guard<std::mutex>(mtx));
		if (idx0 > imgs.size() || idx0 > correspondings.size())
			return nullptr;
		auto tmp = imgs;
		auto corrs = correspondings;
		tmp.resize(idx0);
		corrs.resize(idx0);
		_locker = nullptr;

		return m_pWorker->create_fast_reg_object(std::move(tmp), std::move(corrs));
	}
	
	RetVal RegContinousWithKeyFrame::init_frames(const std::vector<const RangeImage*>& datas, const std::vector<int>& correspondingIds, CallBackEx initCB)
	{
		if (!is_alive())
			return RetVal_FATAL_ERROR;
		for (auto& data : datas)
		{
			if (!check_data(data))
			{
				lock();
				m_alive = false;
				unlock();
				return RetVal_ILLEGAL_INPUT;
			}
		}

		lock();
		if (imgs.size() > 0)
		{
			unlock();
			return RetVal_FATAL_ERROR;
		}
		auto tCur = microseconds_time_since_epoch();
		std::vector<const RegContinuousS::DataCap*> pDataCaps;
		std::vector<RegContinuousS::DataCap> dataCaps;
		for (int i = 0; i < datas.size(); ++i)
		{
			RegContinuousS::DataCap cap;
			std::shared_ptr<RangeImage> pData;
			if (datas[i] && datas[i]->get_vCoords().size() > 20)
				pData = std::shared_ptr<RangeImage>(new RangeImage(*datas[i]));
			cap.data = pData;
			cap.correspondingId = correspondingIds[i];
			cap.currentId = m_idx++;
			cap.intime = tCur;
			dataCaps.push_back(cap);
			if ((correspondingIds[i] >= imgs.size() || correspondingIds[i] < 0) && imgs.size() > 0)
			{
				m_alive = false;
			}
			imgs.push_back(pData);
			correspondings.push_back(correspondingIds[i]);
		}

		CallBackInfo infos;
		
		if (m_alive)
		{
			for (auto& t : dataCaps)
				pDataCaps.push_back(&t);
			auto ret = m_pWorker->init_frames(pDataCaps, infos);
			if (ret != RetVal_OK)
				m_alive = false;
		}
		unlock();
		if (!is_alive())
			return RetVal_FATAL_ERROR;
		if (initCB)
			initCB(infos);

		return RetVal_OK;
	}

	RetVal RegContinousWithKeyFrame::add_frame(const RangeImage* data, int correspondingId)
	{
		if (!is_alive())
			return RetVal_FATAL_ERROR;
		if (!check_data(data))
		{
			lock();
			m_alive = false;
			unlock();
			return RetVal_ILLEGAL_INPUT;
		}
		//finish
		lock();
		RegContinuousS::DataCap cap;
		std::shared_ptr<RangeImage> pData;
		if(data && data->get_vCoords().size() > 20)
			pData = std::shared_ptr<RangeImage>(new RangeImage(*data));
		cap.data = pData;
		cap.correspondingId = correspondingId;
		cap.currentId = m_idx++;
		cap.intime = microseconds_time_since_epoch();
		m_parallelAccess.push(&cap);
		// Log correspondingId validation
		bool invalidCorrespondingId = (correspondingId >= (int)imgs.size() || correspondingId < 0) && imgs.size() > 0;
		if (invalidCorrespondingId)
		{
			// [FIX] Don't kill the instance for this - it's normal for new frames to have correspondingId pointing to non-existent frames
			// Just log a warning instead of setting m_alive = false
			LogWarn("RegContinousWithKeyFrame::add_frame: correspondingId={} out of range (imgs.size()={}), but continuing.", correspondingId, imgs.size());
		}
		imgs.push_back(pData);
		correspondings.push_back(correspondingId);
		unlock();
		if (!is_alive())
			return RetVal_FATAL_ERROR;
		// LogInfo("RegContinousWithKeyFrame::add_frame: correspondingId={}, m_idx={}, imgs.size()={}", correspondingId, m_idx, imgs.size());
		return RetVal_OK;
	}

	RetVal RegContinousWithKeyFrame::add_frames(const std::vector<const RangeImage*>& datas, const std::vector<int>& correspondingIds)
	{
		if (!is_alive())
			return RetVal_FATAL_ERROR;
		//finish
		if (datas.size() != correspondingIds.size())
			return RetVal_ILLEGAL_INPUT;
		for (auto& data : datas)
			if (!check_data(data))
			{
				lock();
				m_alive = false;
				unlock();
				return RetVal_ILLEGAL_INPUT;
			}

		lock();
		auto tCur = microseconds_time_since_epoch();
		std::vector<const RegContinuousS::DataCap*> pDataCaps;
		std::vector<RegContinuousS::DataCap> dataCaps;
		for (int i = 0; i < datas.size(); ++i)
		{
			RegContinuousS::DataCap cap;
			std::shared_ptr<RangeImage> pData;
			if (datas[i] && datas[i]->get_vCoords().size() > 20)
				pData = std::shared_ptr<RangeImage>(new RangeImage(*datas[i]));
			cap.data = pData;
			cap.correspondingId = correspondingIds[i];
			cap.currentId = m_idx++;
			cap.intime = tCur;
			dataCaps.push_back(cap);
			if ((correspondingIds[i] >= imgs.size() || correspondingIds[i] < 0) && imgs.size() > 0)
			{
				m_alive = false;
			}
			imgs.push_back(pData);
			correspondings.push_back(correspondingIds[i]);
		}
		if (m_alive)
		{
			for (auto& t : dataCaps)
				pDataCaps.push_back(&t);
			m_parallelAccess.push(pDataCaps);
		}
		unlock();
		if (!is_alive())
			return RetVal_FATAL_ERROR;
		return RetVal_OK;
	}

	RetVal RegContinousWithKeyFrame::update_frame(int frameId, const RangeImage* data)
	{
		if (!is_alive())
			return RetVal_FATAL_ERROR;
		if (frameId < 0 || frameId >= imgs.size())
			return RetVal_ILLEGAL_INPUT;

		if (!check_data(data))
		{
			lock();
			m_alive = false;
			unlock();
			return RetVal_ILLEGAL_INPUT;
		}

		//finish
		lock();

		RegContinuousS::DataCap cap;
		std::shared_ptr<RangeImage> pData;
		if (data && data->get_vCoords().size() > 20)
			pData = std::shared_ptr<RangeImage>(new RangeImage(*data));
		imgs[frameId] = pData;
		cap.data = pData;
		cap.correspondingId = frameId;
		cap.currentId = frameId;
		cap.bReplace = true;
		cap.intime = microseconds_time_since_epoch();
		m_parallelAccess.push(&cap);

		unlock();
		if (!is_alive())
			return RetVal_FATAL_ERROR;
		return RetVal_OK;
	}

	bool RegContinousWithKeyFrame::need_update()
	{
		bool ret = false;
		update_mtx.lock();
		ret = m_needUpdate;
		if (ret)
			m_needUpdate = false;
		update_mtx.unlock();
		return ret;
	}

	void RegContinousWithKeyFrame::done_update(const std::vector<RigidMatrix>& rts, const std::vector<bool>& isDel)
	{
		m_pWorker->done_update(rts, isDel);
	}

	bool RegContinousWithKeyFrame::is_alive()
	{
		return m_alive;
	}

	void RegContinousWithKeyFrame::stop()
	{
		lock();
		m_pWorker->stop();
		unlock();
	}

	std::vector<int> RegContinousWithKeyFrame::key_frames()
	{
		std::vector<int> ret;

		lock();
		ret = m_pWorker->key_frames();
		unlock();

		return ret;
	}

	bool RegContinousWithKeyFrame::get_interal_frames(
		std::vector<RangeImage*>& images,
		std::vector<FrameInfo_t>& imageInfo)
	{
		auto ret = m_pWorker->get_interal_frames(images, imageInfo);

		return ret;
	}

	void RegContinousWithKeyFrame::set_update(bool b)
	{
		if (!b)
			return;
		// LogInfo("RegContinousWithKeyFrame::set_update called (needs global opt)");
		update_mtx.lock();
		m_needUpdate = true;
		update_mtx.unlock();
		// Also notify worker to wake up and run
		m_pWorker->force_run();
	}

	void RegContinousWithKeyFrame::lock()
	{
		//可选实现
		if (m_useLock)
			mtx.lock();
	}

	void RegContinousWithKeyFrame::unlock()
	{
		//可选实现
		if (m_useLock)
			mtx.unlock();
	}

	bool RegContinousWithKeyFrame::check_data(const RangeImage* img	)
	{
		if (!img)
		{
			return true;
		}
		if (img->get_vCoords().size() != img->get_vNrvs().size())
		{
			return false;
		}
		return true;
	}

	bool RegContinousWithKeyframeWorker::CorrPointCallBack::cap::operator<(const cap& other) const
	{
		double v1 = maxNum * maxV;
		double v2 = other.maxNum * other.maxV;
		if (v1 != v2)
			return v1 < v2;
		return minNum > other.minNum;
	}

	bool RegContinousWithKeyframeWorker::CorrPointCallBack::buffer::need_continue(double dis)
	{
		if (!visited)
			return false;
		if (worst.maxNum <= 1)
		{
			if (best.avg < worst.avg * 0.4 && worst.avg > dis * 0.2 && best.minNum > 50)
				return true;
			return false;
		}
		if (best.id <= worst.id)
			return false;
		if (best.maxNum < worst.maxNum * 0.5 && worst.maxV > dis * 1.1)
		{
			if (worst.maxNum < 20)
			{
				//再比较下较少值有没有明显改变
				return best.avg < worst.avg * 0.6;
			}
			if (best.avg > worst.avg)
				return false;
			return true;
		}
		if (worst.maxNum > 20)
		{
			if (best.maxV < worst.maxV * 0.9)
				return true;
		}
		//没有足够的数据证明有效性，比较小段
		if (best.avg < worst.avg * 0.4 && worst.avg > dis * 0.2&& best.minNum > 50)
			return true;
		return false;
	}

	void RegContinousWithKeyframeWorker::CorrPointCallBack::deal_with_corr_point(int sId, int dId, int bufferId,
		int iterTime,
		const AlignedVecForAvx<Eigen::Vector4d>& sp,
		const AlignedVecForAvx<Eigen::Vector4d>& dp,
		const AlignedVecForAvx<Eigen::Vector4d>& dn)
	{
		if (bufferId >= buf.size())
		{
			return;
		}
		std::vector<double> vals;
		vals.reserve(sp.size());
		for (int i = 0; i < sp.size(); ++i)
		{
			auto p = sp[i];
			p -= dp[i];
			auto v = p.dot(dn[i]);
			v = std::abs(v);
			vals.push_back(v);
		}
		auto& d = buf[bufferId];
		if (d.visited)
		{
			if (d.sId != sId || d.dId != dId)
			{
				return;
			}
		}
		bool bFirst = !d.lastValid;
		d.visited = true;
		d.lastValid = true;
		d.sId = sId;
		d.dId = dId;
		const double minVal = disThre * 1.2;
		d.last = cap();
		d.last.totalNum = sp.size();
		for (auto& v : vals)
		{
			if (v < minVal)
				++d.last.minNum,
				d.last.avg += v;
			if (v < disThre)
				++d.last.fineNum;
		}
		if (d.last.minNum > 0)
			d.last.avg /= d.last.minNum;
		for (auto& v : vals)
		{
			if (v >= minVal && v < std::max(1.5, minVal * 2.0))
			{
				d.last.maxV += v;
				d.last.maxNum++;
			}
		}
		d.last.id = iterTime;
		if (d.last.maxNum > 0)
			d.last.maxV /= d.last.maxNum;
		if (bFirst)
		{
			d.best = d.last;
			d.worst = d.last;
		}
		else
		{
			d.best = std::min(d.best, d.last);
			d.worst = std::max(d.worst, d.last);
		}
	}

	void RegContinousWithKeyframeWorker::CorrPointCallBack::set_buffer_size(int size, bool reset)
	{
		buf.resize(size);
		if (reset)
			memset(&buf.front(), 0, buf.size() * sizeof(buffer));
	}

	void RegContinousWithKeyframeWorker::CorrPointCallBack::start_next()
	{
		//统计

		return; 
	}

	RegContinousWithKeyframeWorker::RegContinousWithKeyframeWorker(ParallelContainer<RegContinuousS::DataCap>* pParallelAccess, ContinuousRegistration::CallBackEx callBack, ContinuousRegistration::Option opt, RegContinousDump* dumpPointer, std::function<void(bool)> setUpdate, const std::vector<const RangeImage*>* fixFrames)
		:m_adjDis(opt.combineDistance),
		dumpPointer(dumpPointer)
	{
		m_upConsole.set_thre(opt.leastUpdateThre);
		m_upConsole.set_max_thre(opt.maxUpdateThre);
		m_opt = opt;
		this->setUpdate = setUpdate;
		m_pParallelAccess = pParallelAccess;
		m_callBack = callBack;
		m_thread = new thread(func, this);
		m_checker.set_thre(1.0);
		m_extInfo = FinderForRangeImage::ImageExtraInfo(opt.simpleRate);
		m_fixFrames.clear();
		m_fixFramesEx = FinderForRangeImage::ImageExtraInfo(opt.simpleRate);
		if (fixFrames)
		{
			m_fixFrames = *fixFrames;
			double _dummy_timingA = 0.0, _dummy_recvA = 0.0;
			for (auto& t : m_fixFrames)
				m_fixFramesEx.add_frame(t, _dummy_timingA, _dummy_recvA);
		}
	}

	RegContinousWithKeyframeWorker::~RegContinousWithKeyframeWorker()
	{
		delete m_thread;
	}

	void RegContinousWithKeyframeWorker::stop()
	{
		m_requestMutex.lock();
		m_requestStop = true;
		m_requestMutex.unlock();
		if (m_thread->joinable())
			m_thread->join();
	}

	void RegContinousWithKeyFrame::pause_worker()
	{
		if (m_pWorker) {
			m_pWorker->set_pause(true);
		}
	}

	void RegContinousWithKeyFrame::resume_worker()
	{
		if (m_pWorker) {
			m_pWorker->set_pause(false);
		}
	}

	std::vector<int> RegContinousWithKeyframeWorker::key_frames()
	{
		std::vector<int> ret;
		std::unique_lock<std::mutex> lck2(m_deltaRTsMtx);
		for(auto& t : m_keyFrameFlag)
			if (t.isKeyframe)
			{
				ret.push_back(&t - m_keyFrameFlag.data());
			}
		return ret;
	}
	bool RegContinousWithKeyframeWorker::get_interal_frames(
		std::vector<RangeImage*>& images,
		std::vector<ContinuousRegistration::FrameInfo_t>& imageInfo)
	{
		if (!m_bInCallBack)
		{
			return false;
		}
		images.resize(m_buf.size());
		imageInfo.resize(m_buf.size());
		for (int i = 0; i < m_buf.size(); ++i)
		{
			auto& dstInfo = imageInfo[i];
			dstInfo.rt.set_identity();
			dstInfo.dstKeyFrameid = -1;
			dstInfo.isDel = false;
			dstInfo.needKeep = false;
			dstInfo.isKey = false;
			dstInfo.isNormal = false;
			dstInfo.unDealed = false;

			auto ptr = m_buf[i].data.get();
			images[i] = ptr;
			if (!ptr)
				continue;
			if (i < m_keyFrameFlag.size() && m_keyFrameFlag[i].isKeyframe)
				dstInfo.isKey = true;
			else
				dstInfo.unDealed = true;
		}
		return true;
	}
	ContinuousRegistration::FastRegObject RegContinousWithKeyframeWorker::create_fast_reg_object(std::vector<std::shared_ptr<RangeImage>> imgs,
		std::vector<int> corrs)
	{
		auto p = new FastRegObject();
		ContinuousRegistration::FastRegObject ret(p);

		auto& ext = p->ext;
		std::unique_lock<std::mutex> lck(m_extInfoMtx);
		ext = m_extInfo.clone();
		lck.unlock();
		p->_fixEx = nullptr;
		p->_fixFrames = nullptr;
		if (m_fixFrames.size() > 0)
		{
			p->_fixEx = &m_fixFramesEx;
			p->_fixFrames = &m_fixFrames;
		}

		if (ext.m_radius->size() >= imgs.size())
		{
			ext.m_indexMaps->resize(imgs.size());
			ext.m_localBoxs->resize(imgs.size());
			ext.m_centers->resize(imgs.size());
			ext.m_radius->resize(imgs.size());
			ext.m_camDir->resize(imgs.size());
			ext.m_gBuf->resize(imgs.size());
		}
		else
			return nullptr;
		double _dummy_timingB = 0.0, _dummy_recvB = 0.0;
		for (int i = ext.m_centers->size(); i < imgs.size(); ++i)
			ext.add_frame(imgs[i].get(), _dummy_timingB, _dummy_recvB);

		std::unique_lock<std::mutex> lck2(m_deltaRTsMtx);
		p->_isDel = m_isDel;
		p->_lastRt = m_lastRT;
		p->_keyFrame = m_keyFrameFlag;
		lck2.unlock();
		p->rawImgs = imgs;
		p->corrs = corrs;
		if (p->_isDel.size() >= imgs.size())
			p->_isDel.resize(imgs.size());
		else
			return nullptr;
		if (p->_lastRt.size() >= imgs.size())
			p->_lastRt.resize(imgs.size());

		if (p->_keyFrame.size() >= imgs.size())
			p->_keyFrame.resize(imgs.size());

		return ret;
	}

	static void set_unvalid(ContinuousRegistration::FrameInfo_t& info)
	{
		memset(&info, 0, sizeof(ContinuousRegistration::FrameInfo_t));
		info.isDel = true;
		info.dstKeyFrameid = -999;
		info.rt.set_identity();
		return;
	}
	
	
	RetVal RegContinousWithKeyframeWorker::init_frames(std::vector<const RegContinuousS::DataCap*> frames, ContinuousRegistration::CallBackInfo& infos)
	{		
		infos = ContinuousRegistration::CallBackInfo();
		lock_guard<mutex> lck(m_initMtx);
		m_pParallelAccess->push(frames);
		if (m_fixFrames.size() > 0)
		{
			return RetVal_OK;
		}

		// 获取数据->之前的关键帧、非关键帧和现在的数据进行混合拼接->选关键帧（少于某些量时不进行）->获取数据->快速拼接->end one iteration
		if (!pull_data(m_keyFrameFlag))
		{
			return RetVal_ILLEGAL_INPUT;
		}
		std::vector<RigidMatrix> rts;
		m_deltaRTsMtx.lock();
		rts = m_deltaRTs;
		auto del = m_isDel;
		auto changed = m_lastChanged;
		m_lastChanged = false;
		auto lastRT = m_lastRT;
		auto keyFrameFlagLocal = m_keyFrameFlag;
		m_deltaRTsMtx.unlock();

		auto startReg = microseconds_time_since_epoch();
		// do the registration
		{
			std::vector<const RangeImage*> imgs;
			std::vector<int> remap;
			for (auto& t : m_buf)
				if (t.data)
				{
					imgs.push_back(t.data.get());
					remap.push_back(&t - &m_buf.front());
				}
			
			RegistrationPipeline pipe(imgs);
			RegSearchOpt search_opt;
			search_opt.simplification = m_opt.simpleRate;
			RegGraphCut reg_grapgh_cut;
			reg_grapgh_cut.type = RegGraphCut::CutOneEveryFourDenseConnection;
			RegGroupOpt group_opt;
			group_opt.type = group_opt.Extreme;
			group_opt.adjMeanDisThr = m_adjDis;
			group_opt.centerDiffThr = 10.0;
			RegIterationOpt ret_iteration_opt;
			ret_iteration_opt.loopTime = 7;

			pipe.set_group_info_opt(group_opt);
			pipe.set_graph_cut_opt(reg_grapgh_cut);
			pipe.set_seach_opt(search_opt);
			pipe.set_iteration_opt(ret_iteration_opt);

			std::vector<RigidMatrix> tmpPos;
			std::vector<bool> isDel;
			double err;
			auto ret = pipe.run(tmpPos, err, isDel);
			if (ret != RetVal_OK)
				return ret;
			del.assign(imgs.size(), true);
			rts.assign(imgs.size(), RigidMatrix());
			for (int i = 0; i < remap.size(); ++i)
			{
				auto b = isDel[i];
				del[remap[i]] = b;
				rts[remap[i]] = tmpPos[i];
			}
			//end registration
		}
		dumpPointer->registration_point(rts, del, startReg, microseconds_time_since_epoch(), m_ginfo);

		int addedNum = 0;
		select_key_frame(rts, addedNum, keyFrameFlagLocal, del);

		if (rts.size() != del.size())
		{
			//should not happen
		}
		string c4;
		m_upConsole.force_update();
		auto needUpdate = m_upConsole.need_update(c4);
		if (needUpdate)
		{
			std::cout << "-----------------updateneeded----------------" << c4 << endl;
			m_checker.reset();
		}

		//update rt
		m_deltaRTsMtx.lock();
		std::swap(rts, m_deltaRTs);
		std::swap(m_isDel, del);
		m_keyFrameFlag = keyFrameFlagLocal;
		m_deltaRTsMtx.unlock();

		if (m_deltaRTs.size() > 0)
		{
			if (m_deltaRTs.size() != m_isDel.size())
			{
				return RetVal_RUNNING_ERROR;
			}
			auto& frameInfos = infos.frameInfo;
			frameInfos.resize(m_deltaRTs.size());
			for (int i = 0; i < keyFrameFlagLocal.size(); ++i)
			{
				auto& dst = frameInfos[i];
				const auto& src = keyFrameFlagLocal[i];
				set_unvalid(dst);
				dst.isDel = m_isDel[i];
				dst.isKey = src.isKeyframe;
				if (!dst.isKey && !m_isDel[i])
				{
					if (src.correspondingKeyFrame >= 0)
					{
						dst.isNormal = true;
						dst.dstKeyFrameid = src.correspondingKeyFrame;
					}
					else
					{
						dst.unDealed = true;
					}
				}
				dst.rt = m_deltaRTs[i];
				if(dst.isKey || dst.unDealed)
					dst.needKeep = true;
			}
			infos.cal_sum();
		}

		return RetVal_OK;
	}

	RetVal RegContinousWithKeyframeWorker::fast_reg_imp(
		const std::vector<const RangeImage*>& datas,
		FinderForRangeImage::ImageExtraInfo& extra,
		std::vector<RigidMatrix>& deltaRTs,
		const std::vector<int>& correspondingId,
		std::vector<RegContinuousS::KeyFrameFlag> m_keyFrameFlag,
		int simpleRate,
		bool isIntraoral,
		std::vector<RigidMatrix> rts,
		std::vector<RigidMatrix> last,
		std::vector<bool> del,
		std::vector<bool>& outDel,
		bool fine,
		bool parallel,
		const std::vector<const RangeImage*>& m_fixFrames,
		const FinderForRangeImage::ImageExtraInfo& m_fixFramesEx)
	{
		CQueryPerformance q;
		auto timeStr = gDAConfig().get_current_ts_string();
		auto path = gDAConfig().get_store_path();
		//auto f1 = path + "/fast_reg." + timeStr + ".bin";
		//auto f2 = path + "/fast_reg." + timeStr + ".rt";
		auto f3 = path + "/fast_reg." + timeStr + ".dat";
		deltaRTs.clear();
		bool _spass = !gDAConfig().is_select_mode() || gDAConfig().is_selected("fast_reg");


		for (int i = 0; i < correspondingId.size(); ++i)
		{
			if (correspondingId[i] > i)
				return RetVal_ILLEGAL_INPUT;
		}
		if (datas.size() != correspondingId.size())
			return RetVal_ILLEGAL_INPUT;
		std::vector<RegContinuousS::DataCap2> local;
		local.reserve(datas.size());
		for (int i = 0; i < datas.size(); ++i)
		{
			RegContinuousS::DataCap2 c;
			c.currentId = i;
			c.correspondingId = correspondingId[i];
			c.data = datas[i];
			local.push_back(c);
		}
		if (local.size() <= rts.size())
		{
			deltaRTs = rts;
			deltaRTs.resize(local.size());
			return RetVal_OK;
		}
		auto t1 = q.microsecond(true);
		auto t2 = t1, t3 = t1;
		q.reset();
		outDel = del;
		if (fine || m_fixFrames.size() > 0)
		{
			fast_aligin(local, rts, last, outDel, extra, m_keyFrameFlag, isIntraoral, parallel, m_fixFrames, m_fixFramesEx, true);
			t3 = q.microsecond();
			q.reset();
		}
		else
			fast_aligin_f(local, rts, last, del, nullptr, isIntraoral);

		// LogInfo("t1: %fms, t2: %fms, t3: %fms", t1 / 1000.0, t2 / 1000.0, t3 / 1000.0);

		deltaRTs = rts;

		return RetVal_OK;
	}

	void RegContinousWithKeyframeWorker::done_update(const std::vector<RigidMatrix>& rts, const std::vector<bool>& isDel)
	{
		m_upConsole.updated();
		m_deltaRTsMtx.lock();
		m_lastRT = rts;
		m_lastChanged = true;
		m_deltaRTsMtx.unlock();
	}

	void RegContinousWithKeyframeWorker::deal_next()
	{
		// LogInfo("RegContinousWithKeyframeWorker::deal_next called");
		lock_guard<mutex> lck(m_initMtx);
		//cout<< "deal: pulling";
		// 获取数据->之前的关键帧、非关键帧和现在的数据进行混合拼接->选关键帧（少于某些量时不进行）->获取数据->快速拼接->end one iteration
		if (!pull_data(m_keyFrameFlag))
		{
			// If not forcing run, and state is stable, return
			bool force = m_forceRun.exchange(false);
			if (!force && m_buf.size() == m_deltaRTs.size())
			{
				return;  // 没有新数据且状态稳定，直接返回
			}
			if (force) {
				LogInfo("RegContinousWithKeyframeWorker::deal_next called with FORCE RUN");
			}
		}
		// LogTrace("deal_next: m_buf.size()={}, m_deltaRTs.size()={}", m_buf.size(), m_deltaRTs.size());
		if(m_buf.size() < 30) {
			// Only log periodically to avoid log spam
			static int skipCounter = 0;
			if (skipCounter++ % 10 == 0) {
				LogInfo("deal_next: m_buf.size()={} < 30, returning early (no optimization)", m_buf.size());
			}
			return;
		}

		std::vector<RigidMatrix> rts;
		m_deltaRTsMtx.lock();
		rts = m_deltaRTs;                  
		auto del = m_isDel;                			
		auto changed = m_lastChanged;
		m_lastChanged = false;
		auto lastRT = m_lastRT;
		auto keyFrameFlagLocal = m_keyFrameFlag;
		m_deltaRTsMtx.unlock();

		cout<< "deal: keyframe";
		//修正关键帧被删除带来的删除链
		for (int i = 0; i < keyFrameFlagLocal.size(); ++i)
		{
			if (!keyFrameFlagLocal[i].isKeyframe)
				continue;
			if (m_buf[i].data)
				continue;
			if (del.size() > i)
				del[i] = true;
			keyFrameFlagLocal[i].isKeyframe = false;
			keyFrameFlagLocal[i].correspondingKeyFrame = -7;
		}
		for (int i = 0; i < keyFrameFlagLocal.size(); ++i)
		{
			if (keyFrameFlagLocal[i].isKeyframe)
				continue;
			if (keyFrameFlagLocal[i].correspondingKeyFrame < 0)
				continue;
			if (keyFrameFlagLocal[keyFrameFlagLocal[i].correspondingKeyFrame].isKeyframe)
				continue;
			if (del.size() > i)
				del[i] = true;
			keyFrameFlagLocal[i].correspondingKeyFrame = -8;
		}

		if (changed)
			dumpPointer->record_last_rts(lastRT);

		string str;
		bool b2 = false,/*定位误差*/ b3 = false;//未使用
		unsigned char b1 = 0;	// 点对质量变化程度
		double max1 = 0, max2 = 0;
		string c1, c2;
		auto diffSz = 0;
		// 统计新添加的帧数量（correspondingId <= 0 表示新帧）
		for (int i = lastRT.size(); i < m_buf.size(); ++i)
		{
			if (m_buf[i].correspondingId > 0)
				continue;
			++diffSz;
		}
		LogInfo("deal_next: diffSz={}, selectFirstIfFramesTooMuch={}", diffSz, m_opt.selectFirstIfFramesTooMuch);
		// 如果新帧太多（>=500），跳过全局配准
		if (diffSz >= 500 && m_opt.selectFirstIfFramesTooMuch)
		{
			LogInfo("deal_next: diffSz >= 500 && selectFirstIfFramesTooMuch is TRUE. SKIPPING REGISTRATION.");
			while (rts.size() < m_buf.size())
				rts.push_back(RigidMatrix());
			while (del.size() < m_buf.size())
				del.push_back(false);		
		}
		else
		{   
			// 全局配准
			auto startReg = microseconds_time_since_epoch();
			LogDebug("RegContinousWithKeyframeWorker::deal_next calling registration()...");
			// 传入代表帧信息，接收新的代表帧
			std::vector<int> newRepresentatives;
			registration(rts, lastRT, del, m_buf, m_extInfo, m_adjDis, b1, keyFrameFlagLocal, &m_corrPointCallBack, m_opt.isIntraoral, m_opt.updateDis, m_fixFrames, m_fixFramesEx, m_opt.reduceShift, m_opt.useGInfo, m_opt.grouping, m_ginfo, 
				m_lastRepresentatives, m_lastOptimizedMaxFrame, newRepresentatives);
			LogDebug("RegContinousWithKeyframeWorker::deal_next registration() finished, needUpdate(b1)={}", (int)b1);

			// 更新代表帧记录
			if (!newRepresentatives.empty()) {
				m_lastRepresentatives = newRepresentatives;
				m_lastOptimizedMaxFrame = (int)m_buf.size() - 1;
				LogInfo("Updated representatives: count={}, maxFrame={}", 
					(int)m_lastRepresentatives.size(), m_lastOptimizedMaxFrame);
			}
			str += "needUpdate: " + to_string(b1) + "\n";

			// 更新普通帧的变换矩阵（基于关键帧）
			for (int i = 0; i < keyFrameFlagLocal.size(); ++i)
			{
				if (keyFrameFlagLocal[i].isKeyframe || keyFrameFlagLocal[i].correspondingKeyFrame < 0)
					continue;
				// 普通帧的变换 = 相对于关键帧的变换 * 关键帧的变换
				rts[i] = keyFrameFlagLocal[i].deltaRtFromKeyFrame * rts[keyFrameFlagLocal[i].correspondingKeyFrame];
			}
			b2 = m_checker.need_update(c2);

			for (auto& t : rts) check_rt(t);
			dumpPointer->registration_point(rts, del, startReg, microseconds_time_since_epoch(), m_ginfo);
		}

		int addedNum = 0;

		// 根据空间分布、重叠度等选择关键帧
		select_key_frame(rts, addedNum, keyFrameFlagLocal, del);
		str += "addedNum: " + to_string(addedNum) + "\n";

		//m_bFastAlign = false;
		// 再次拉取数据，对新增帧执行快速对齐。
		// LogInfo("fastAligning");
		if (pull_data(keyFrameFlagLocal))
		{
			//修正关键帧被删除带来的删除链
			for (int i = 0; i < keyFrameFlagLocal.size(); ++i)
			{
				if (!keyFrameFlagLocal[i].isKeyframe)
					continue;
				if (m_buf[i].data)
					continue;
				if (del.size() > i)
					del[i] = true;
				keyFrameFlagLocal[i].isKeyframe = false;
				keyFrameFlagLocal[i].correspondingKeyFrame = -9;
			}
			for (int i = 0; i < keyFrameFlagLocal.size(); ++i)
			{
				if (keyFrameFlagLocal[i].isKeyframe)
					continue;
				if (keyFrameFlagLocal[i].correspondingKeyFrame < 0)
					continue;
				if (keyFrameFlagLocal[keyFrameFlagLocal[i].correspondingKeyFrame].isKeyframe)
					continue;
				if (del.size() > i)
					del[i] = true;
				keyFrameFlagLocal[i].correspondingKeyFrame = -10;
			}
           
			// 执行快速对齐
			vector<RegContinuousS::DataCap2> data;
			for (auto& t : m_buf)
				data.push_back(t);
			auto startFast = microseconds_time_since_epoch();
			bool needReReg = false;
			if (m_buf.size() - rts.size() > 30)
				needReReg = true;
			fast_aligin(data, rts, lastRT, del, m_extInfo, keyFrameFlagLocal, m_opt.isIntraoral, false, m_fixFrames, m_fixFramesEx);
			if (needReReg)
			{
				rts.pop_back();    // 移除最后一个（可能配准失败）
				del.pop_back();    // 移除对应的删除标记
			}
			dumpPointer->fast_align_point(rts, del, startFast, microseconds_time_since_epoch());
		}
		
		/*配准完成
				↓
			[1] 检查移动距离 (max1, max2) → 判断是否超过阈值
				↓
			[2] 验证数据一致性 (rts.size() == del.size())
				↓
			[3] 根据配准质量 (b1) 决定更新策略
				├─ b1 < 128 → 正常，记录结果
				└─ b1 >= 128 → 质量差，强制更新
				↓
			[4] 判断是否需要通知前台更新
				├─ 需要 → 打印信息 + 重置检查器
				└─ 不需要 → 继续
				↓
			[5] 记录调试信息到 dump 文件
				├─ c1 (注释1)
				├─ c2 (注释2)
				├─ c4 (更新原因)
				└─ str (统计信息)
				↓
			完成
		*/
		
		b2 = max1 > m_opt.updateDis || max2 > m_opt.updateDis;
		str += "move dis check: " + to_string(b2) + "\n";
		if (rts.size() != del.size())
		{
			//cout << "fatal Error!";
		}
		string c4;
		if (b1 < 128)
			m_upConsole.add_round_result(b1, addedNum, rts.size() - m_deltaRTs.size());
		else if (b1 >= 128)
			m_upConsole.force_update();    // 配准质量差，强制更新
		auto needUpdate = m_upConsole.need_update(c4);
		c4 += "\t [b1]: " + to_string((int)b1);
		//log(c4 + "(" + to_string((int)b1) + ")" + "\t(" + to_string(testV1) + ")");
		if (needUpdate)
		{
			cout << "-----------------needupdate!!!----------------" << c4 << endl;
			m_checker.reset();    // 重置定位误差检查器
		}
		if (c1.length() > 1)
		{
			dumpPointer->start_flag("comment");
			dumpPointer->write_data(c1.c_str(), c1.length() + 1);
			dumpPointer->end_flag();
		}
		if (c2.length() > 1)
		{
			dumpPointer->start_flag("comment");
			dumpPointer->write_data(c2.c_str(), c2.length() + 1);
			dumpPointer->end_flag();
		}
		if (c4.length() > 1)
		{
			dumpPointer->start_flag("comment");
			dumpPointer->write_data(c4.c_str(), c4.length() + 1);
			dumpPointer->end_flag();
		}
		dumpPointer->start_flag("needUpdateInfo");
		dumpPointer->write_data(str.c_str(), str.length() + 1);
		dumpPointer->end_flag();

		if (rts.size() != del.size())
		{
			cout<< "fatal Error!";
		}

		//update rt
		m_deltaRTsMtx.lock();
		std::swap(rts, m_deltaRTs);
		std::swap(m_isDel, del);
		m_keyFrameFlag = keyFrameFlagLocal;
		m_deltaRTsMtx.unlock();
		cout << "deal: fastAlign finish\n";
		if (m_requestStop)
			return;
		if (m_deltaRTs.size() > 0)
		{
			if (m_deltaRTs.size() != m_isDel.size())
			{
				//cout << "fatal Error!";
			}
			cout << "deal: notify...\n";
			if (setUpdate)
				setUpdate(needUpdate);
			//the call back time
			CQueryPerformance q;
			if (!m_callBack)
			{
				if (Viewer::get_debug_property_b("ContinuousRegistration_innter_cb"))
				{
					m_callBack = [this](const ContinuousRegistration::CallBackInfo& infos)
					{
						if (true)
						{
							for (auto& t : infos.keyFrameGroup)
								for (auto& s : t)
									if (!infos.frameInfo[s].isKey)
									{
										// LogInfo("1111111111111");
									}
							std::vector<int> keyToG(infos.frameInfo.size(), -1);
							for (auto& t : infos.keyFrameGroup)
								for (auto& s : t)
									keyToG[s] = &t - infos.keyFrameGroup.data();
							for (auto& t : m_test)
							{
								for (auto& a : t)
								{
									if (keyToG[a] != keyToG[t[0]])
									{
										// LogInfo("22222222222222");
									}
								}
							}
							for (int i = 0; i < infos.frameInfo.size(); ++i)
							{
								if (!infos.frameInfo[i].isKey)
									continue;
								if (keyToG[i] >= 0)
									continue;
								// LogInfo("333333333333333");
							}
							m_test = infos.keyFrameGroup;
							return;
						}
						if (m_buf.size() > 30)
						{
							std::vector<RangeImage*> images;
							std::vector<ContinuousRegistration::FrameInfo_t> imageInfo;
							auto ret = this->get_interal_frames(images, imageInfo);
							//if (ret)
							//{
							//	images[0]->enable_vFlag();
							//	for (int i = 0; i < images[0]->get_vn() / 2; ++i)
							//		images[0]->set_vDeleted(i, true);
							//}
						}
					};
				}
			}
			if (m_callBack)
			{
				auto& frameInfos = m_cbCahe.frameInfo;
				frameInfos.resize(m_deltaRTs.size());
				for (int i = 0; i < frameInfos.size(); ++i)
				{
					auto& dst = frameInfos[i];
					set_unvalid(dst);
					dst.rt = m_deltaRTs[i];
					if (i >= keyFrameFlagLocal.size())
					{
						dst.unDealed = true;
						dst.needKeep = true;
						continue;
					}
					const auto& src = keyFrameFlagLocal[i];
					dst.isDel = m_isDel[i];
					dst.isKey = src.isKeyframe;
					if (!dst.isKey && !m_isDel[i])
					{
						if (src.correspondingKeyFrame >= 0)
						{
							dst.isNormal = true;
							dst.dstKeyFrameid = src.correspondingKeyFrame;
						}
						else
						{
							dst.unDealed = true;
						}
					}
					if (dst.isKey || dst.unDealed)
						dst.needKeep = true;
				}
				auto& groupInfo = m_cbCahe.keyFrameGroup;
				{
					if (m_opt.useGInfo)
					{
						groupInfo.resize(m_ginfo.size());
						for (auto& v : groupInfo)
							v.clear();
						for (auto& t : m_ginfo)
						{
							for (auto& v : t)
							{
								if (v >= frameInfos.size())
								{
									//LogInfo("v >= frameInfos.size(), %i, %i", v, frameInfos.size());
									continue;
								}
								if (frameInfos[v].isKey)
								{
									groupInfo[&t - m_ginfo.data()].push_back(v);
								}
							}
						}
						groupInfo.resize(std::remove_if(groupInfo.begin(), groupInfo.end(), [](std::vector<int>& v)
						{
							return v.empty();
						}) - groupInfo.begin());
						int j = 0;
					}
					else
					{
						groupInfo.clear();
						for (int i = 0; i < frameInfos.size(); ++i)
							if (frameInfos[i].isKey)
								groupInfo.push_back(std::vector<int>(1, i));
					}
				}
				m_cbCahe.cal_sum();
				m_bInCallBack = true;
				// LogInfo("RegContinousWithKeyframeWorker::deal_next invoking callback (completion signal)");
				m_callBack(m_cbCahe);
				m_bInCallBack = false;
				//TODO do with flag
				std::vector<RegContinuousS::DataCap> _hasDelete;
				for (auto& t : m_buf)
				{
					bool edited = false;
					if (!t.data)
						continue;
					if (!t.data->is_enable_vFlag())
						continue;
					int deleteN = 0;
					for (auto& v : t.data->get_vFlags())
						if (v.Deleted)
							++deleteN;
					if (deleteN <= 0)
						continue;
					std::shared_ptr<RangeImage> pData;
					if (deleteN + 1000 > t.data->get_vn())
					{
						//LogInfo("deleteN + 1000 > t.data->get_vn()");
					}
					else
					{
						pData.reset(new RangeImage(*t.data));
						pData->squeeze(false);
					}
					RegContinuousS::DataCap cap;
					cap.data = pData;
					cap.correspondingId = t.correspondingId;
					cap.currentId = t.currentId;
					cap.bReplace = true;
					cap.intime = microseconds_time_since_epoch();
					m_pParallelAccess->push(&cap);
				}
			}
			auto t = q.microsecond() / 1000.0;
			std::string str = "update cost: " + to_string(t) + "ms";
			cout<< "deal: notify done  " + str + "\n";
			if (needUpdate)
			{
				dumpPointer->start_flag("comment");
				dumpPointer->write_data(str.c_str(), str.length() + 1);
				dumpPointer->end_flag();
			}
		}

		return;
	}

	void RegContinousWithKeyframeWorker::force_run()
	{
		m_forceRun = true;
	}

	void RegContinousWithKeyframeWorker::set_pause(bool pause)
	{
		std::lock_guard<std::mutex> lck(m_requestMutex);
		m_requestPause = pause;
		if (pause) {
			// 暂停时清掉已置位的 force_run，避免在 Pause 完成后又被残余请求拉起多轮 deal_next。
			m_forceRun = false;
		}
	}

	bool RegContinousWithKeyframeWorker::pull_data(const std::vector<RegContinuousS::KeyFrameFlag>& m_keyFrameFlag)
	{
		std::lock_guard<std::mutex> lck(m_extInfoMtx);
		auto lastSize = m_buf.size();
		while (true)
		{
			auto p = m_pParallelAccess->pop();
			if (!p)
				break;
			if (p->data)
			{
				if (!p->data->is_enable_vFlag())
					p->data->enable_vFlag();
			}
			if (p->bReplace)
			{
				//禁止从没有点又变成有点
				if (m_buf[p->currentId].data)
				{
					////禁止删除关键帧
					//if (p->currentId < m_keyFrameFlag.size() && !p->data)
					//{
					//	LogInfo("You are deleting keyframe!!\n");
					//	if (m_keyFrameFlag[p->currentId].isKeyframe)
					//		continue;
					//}
					m_buf[p->currentId].data = p->data;
					m_buf[p->currentId].updated = true;
					m_extInfo.update_frame(p->currentId, p->data.get(), (double)p->intime, (double)microseconds_time_since_epoch());
					dumpPointer->update_frame(p->data, p->currentId, p->intime, microseconds_time_since_epoch());
				}
				else
				{
					dumpPointer->update_frame(p->data, p->currentId, p->intime, microseconds_time_since_epoch());
				}
				continue;
			}
			dumpPointer->add_frame(p->data, p->correspondingId, p->intime, microseconds_time_since_epoch());
			m_buf.push_back(*p);
			m_extInfo.add_frame(p->data.get(), (double)p->intime, (double)microseconds_time_since_epoch());
			if (p->data.get())
				m_checker.add_frame(m_extInfo.m_centers->back(), 1);
			else
				m_checker.add_frame(Eigen::Vector3d(0, 0, 0), 0);
			m_frameFlag.push_back(NOT_INIT);
		}
		if (m_buf.size() == lastSize)
		{
			return false;
		}
		return true;
	}

	void RegContinousWithKeyframeWorker::select_key_frame(const std::vector<RigidMatrix>& rts, int& addedNum, std::vector<RegContinuousS::KeyFrameFlag>& m_keyFrameFlag, std::vector<bool>& del)
	{
		auto selectorSize = m_selector.data_size();
		auto validSize = m_buf.size();
		for (int i = selectorSize; i < validSize; ++i)
		{
			m_selector.set_frame(i, m_buf[i].data, *m_extInfo.m_indexMaps->at(i), m_extInfo.m_centers->at(i), m_extInfo.m_radius->at(i));
			m_buf[i].updated = false;
		}
		for (int i = 0; i < selectorSize; ++i)
		{
			if (m_buf[i].updated)
			{
				m_buf[i].updated = false;
				m_selector.set_frame(i, m_buf[i].data, *m_extInfo.m_indexMaps->at(i), m_extInfo.m_centers->at(i), m_extInfo.m_radius->at(i));
			}
		}
		{
			auto tmp = m_selector.cal_frame_contribute();
			int total = 0;
			int added = 0;
			for (int i = 0; i < tmp.size(); ++i)
			{
				total += tmp[i];
				if (i >= selectorSize)
					added += tmp[i];
			}
			addedNum = added;
		}


		if (validSize < 30) {
			if (validSize % 10 == 0) {
				LogInfo("[KEYFRAME_S] Skip keyframe selection: validSize {} < 30", validSize);
			}
			return;
		}

		if (validSize - m_lastSelectorSize < 10)
			return;

		LogInfo("[KEYFRAME_S] Starting keyframe selection: validSize {}, lastSelectorSize {}", validSize, m_lastSelectorSize);

		m_lastSelectorSize = validSize;
		RegistrationObject silience;
		silience.set_silience(true);
		silience.set_use_tbb(false);
		FinderForRangeImageWithFlag finder(&silience, false);
		std::vector<const RangeImage*> datas;
		std::vector<bool> deleted;
		for (auto& t : m_buf)
		{
			if (del[&t - &m_buf.front()])
			{
				deleted.push_back(true);
				datas.push_back(nullptr);
				continue;
			}
			if (t.data && t.data->get_vCoords().size() < 20)
			{
				deleted.push_back(true);
				datas.push_back(nullptr);
				continue;
			}
			deleted.push_back(!t.data);
			datas.push_back(t.data.get());
		}
		// 精简版：不支持标志点，使用空的 refPointsNoID
		std::vector<std::vector<Eigen::Vector3d>> refPointsNoID;  // 空向量，不使用标志点
		FinderForRangeImage::Option opt;
		opt.maxRadius = 0.08;
		opt.minCorrPointNum = 6; 
		opt.refineRt = true;
		auto tmp = rts;
		finder.set_data(datas, refPointsNoID, nullptr, tmp, opt, m_extInfo, deleted);
		auto isConnect = [&](int s1, int s2)->bool
		{
			return finder.has_connection(s1, s2);
		};
		m_selector.select(isConnect);
		auto keys = m_selector.keyframes();
		auto lastSize = m_keyFrameFlag.size();
		while (m_keyFrameFlag.size() < validSize)
			m_keyFrameFlag.push_back(RegContinuousS::KeyFrameFlag());

		cout << validSize << ": " << keys.size() << endl;


		// [FIXED] Strategy C: Enforce minimum interval between keyframes (e.g., 10 frames)
		// Find the last known keyframe index
		int lastKeyFrameIdx = -1;
		for (int i = (int)m_keyFrameFlag.size() - 1; i >= 0; --i) {
			if (m_keyFrameFlag[i].isKeyframe) {
				lastKeyFrameIdx = i;
				break;
			}
		}

		LogInfo("[KEYFRAME_S] Candidates: {}, LastKeyFrame: {}", keys.size(), lastKeyFrameIdx);
		
		int addedCount = 0;
		for (auto& k : keys)
		{
			// Verify bounds just in case
			if (k >= m_keyFrameFlag.size()) continue;

			// Check distance
			if (lastKeyFrameIdx != -1 && (k - lastKeyFrameIdx < 10)) {
				// Too close to previous keyframe, skip
				continue;
			}
			
			m_keyFrameFlag[k].isKeyframe = true;
			lastKeyFrameIdx = k; // Update last keyframe
			addedCount++;
		}
		LogInfo("[KEYFRAME_S] Added {} new keyframes after filtering.", addedCount);

		for (int i = lastSize; i < m_keyFrameFlag.size(); ++i)
		{
			auto& flag = m_keyFrameFlag[i];
			flag.correspondingKeyFrame = m_selector.corresponding_keyframe(i);
			if (del[i])
			{
				flag.correspondingKeyFrame = -11;
				continue;
			}
			if (flag.correspondingKeyFrame < 0)
			{
				if (!flag.isKeyframe)
					del[i] = true;
				continue;
			}
			flag.deltaRtFromKeyFrame = rts[i] * rts[flag.correspondingKeyFrame].inverse();
		}
		dumpPointer->record_keyframes(m_keyFrameFlag);

		return;
	}
	
	// Helper function for Representative Frame Strategy (A: Group Tail + Keyframe Weighted)
	static int select_representative(const std::vector<int>& group,
		const std::vector<RegContinuousS::KeyFrameFlag>& keyFlags)
	{
		// 1. Priority: Last Keyframe in the group (to maximize overlap with next group)
		for (int i = group.size() - 1; i >= 0; --i)
		{
			// [FIXED] Bounds check to prevent crash (0xC0000005)
			int idx = group[i];
			if (idx >= 0 && idx < keyFlags.size()) {
				if (keyFlags[idx].isKeyframe)
					return idx;
			}
		}
		// 2. Fallback: Last frame in the group
		return group.back();
	}

	// Helper function for Group Member Update Strategy (B: Relative Pose Following)
	static void apply_group_update(
		const std::vector<int>& group,
		int repFrame,
		const RigidMatrix& rep_delta,
		const std::vector<RigidMatrix>& original_rts,
		std::vector<RigidMatrix>& delta_rts)
	{
		// Strategy B: member_new = rep_new * inv(rep_old) * member_old
		// Since rep_new = rep_delta * rep_old
		// member_new = (rep_delta * rep_old) * inv(rep_old) * member_old
		//            = rep_delta * member_old
		// So the delta for all members is practically the same as rep_delta.
		
		for (int fid : group)
		{
			delta_rts[fid] = rep_delta;
		}
	}

	void RegContinousWithKeyframeWorker::solve_init_mat(
		int cur, 
		int corresPond,
		int corresPond2,// this may be nagtive
		IFinder* finder,
		std::vector<RigidMatrix>& candicate,
		bool isIntraoral)
	{
		if (corresPond >= finder->frame_size())
			return;
		auto last = finder->get_delta_rt(cur);
		auto setToLast = [&]()
		{
			finder->set_rt(cur, last);
		};
		CorrPointType t;
		t.classType = CorrPointClass_e::CLASS_CLOUD;
		t.errorType = CorrPointErrorType_e::TYPE_NORMAL_DIS;
		IFinder::Output tmp1, tmp2;
		FinderBuffer buf;

		std::vector<double> vals(candicate.size(), DBL_MAX);
		for (int i = 0; i < candicate.size(); ++i)
		{
			finder->set_rt(cur, candicate[i]);
			if (corresPond2 >= 0)
			{
				finder->get_corr_points_d(cur, corresPond2, t, tmp2, buf);
			}
			if (corresPond >= 0)
			{
				finder->get_corr_points_d(cur, corresPond, t, tmp1, buf);
			}
			if (tmp1[0].size() < 20 && tmp2[0].size() < 20)
				continue;
			auto& tmp = tmp1[0].size() > tmp2[0].size() ? tmp1 : tmp2;
			auto& sPts = tmp[0];
			auto& dPts = tmp[1];
			auto& dNorm = tmp[2];
			bool doNotReg = true;
			double val = 0;
			do{
				Eigen::Vector4d avgDir(0, 0, 0, 0);
				for (auto& t1 : dNorm)
					avgDir += t1;
				if (avgDir.squaredNorm() <= 1.0e-3)
				{
					//说明法向分布较好
					doNotReg = false;
					break;
				}
				avgDir.normalize();
				double minV = 1.0;
				for (auto& t1 : dNorm)
				{
					minV = std::min(minV, t1.dot(avgDir));
					if (minV < 0.9)//to do : make it as one parameter
						break;
				}
				if (minV >= 0.9)
				{
					// 意味着所有对应点可能的方向一致性过高，可能导致帧帧拼接不稳定
					doNotReg = true;
					break;
				}
				doNotReg = false;
			} while (0);

			if (doNotReg)
				continue;
			std::vector<double> w(tmp[0].size(), 1.0 / tmp[0].size());
			auto error = FinderBaseImp::cal_error_value_d(tmp, t.errorType, w);
			vals[i] = error;
		}

		int bestIdx = -1;
		double minV = DBL_MAX;
		for (int i = 0; i < vals.size(); ++i)
		{
			if (vals[i] < minV)
			{
				minV = vals[i];
				bestIdx = i;
			}
		}
		if (bestIdx < 0)
		{
			setToLast();
			return;
		}
		finder->set_rt(cur, candicate[bestIdx]);

		{
			RegistrationObject siliece;
			siliece.set_silience(true);
			siliece.set_use_tbb(false);
			//帧帧拼接
			DefaultGrouper::Option optG;
			std::vector<std::vector<int>> gInfo;
			gInfo.push_back(std::vector<int>(1, corresPond));
			if (corresPond2 >= 0)
				gInfo[0].push_back(corresPond2);
			gInfo.push_back(std::vector<int>(1, cur));
			DefaultGrouper grouper(finder, gInfo, optG, &siliece);

			std::shared_ptr<std::vector<DefaultRunningPairs::PairInfo>> pInfos(new std::vector<DefaultRunningPairs::PairInfo>());
			std::set<CorrPointType> types;
			types.insert(CorrPointType(CorrPointClass_e::CLASS_CLOUD, CorrPointErrorType_e::TYPE_NORMAL_DIS));
			DefaultRunningPairs::PairInfo pInfo;
			pInfo.site1 = cur;
			pInfo.add_type(CorrPointType(CorrPointClass_e::CLASS_CLOUD, CorrPointErrorType_e::TYPE_NORMAL_DIS));
			if (corresPond >= 0)
			{
				pInfo.site2 = corresPond;
				pInfos->push_back(pInfo);
			}
			if (corresPond2 >= 0)
			{
				pInfo.site2 = corresPond2;
				pInfos->push_back(pInfo);
			}
			DefaultRunningPairs pairs(pInfos, &siliece);

			NullGroupCut cut(&siliece);

			SparseSolver solver(&siliece);

			DefaultIConverge con(1.0e-5, 5, &siliece);

			ElementBasedRegistration::Option optGen;
			if (/*isIntraoral*/true)
			{
				optGen.useLenWeight = true;
				optGen.lenThre = 0.01;
			}
			//optGen.dump = true;
			optGen.dumpPath = "D:/ViewerBuf";
			optGen.dumpCorrPoint = true;
			ElementBasedRegistration gen(optGen, &siliece);

			double err = 0;

			RegProcessCallBack s;
			s.set_callback([](int)->int
			{
				return 0;
			});

			auto ret1 = RegistrationHelper::exec(&gen, &grouper, finder, &pairs, &cut, &solver, &con,
				RegistrationHelper::ExecOption(2.0, 2.0, &s, &siliece),
				&err);
			if (ret1 != 0)
			{
				//LogInfo("ret is %i\n", ret1);
				setToLast();
				return;
			}
		}
		return;
	}

	void RegContinousWithKeyframeWorker::registration(std::vector<RigidMatrix>& rts,
		const std::vector<RigidMatrix>& rtsBackups,
		std::vector<bool>& isDel,
		const std::vector<RegContinuousS::DataCap>& m_buf,
		FinderForRangeImage::ImageExtraInfo& extraInfo,
		double m_adjDis,
		unsigned char& needUpdate,
		std::vector<RegContinuousS::KeyFrameFlag> m_keyFrameFlag,
		CorrPointCallBack* pCPCB,
		bool isIntraoral,
		double updateDisThre,
		const std::vector<const RangeImage*>& m_fixFrames,
		FinderForRangeImage::ImageExtraInfo& m_fixFramesEx,
		bool reduceShift,
		bool useGInfo,
		const GroupingOption& groupingOpt,
		std::vector<std::vector<int>>& ginfos,
		const std::vector<int>& lastRepresentatives,
		int lastOptimizedMaxFrame,
		std::vector<int>& outRepresentatives)
	{
		std::vector<RegContinuousS::DataCap> local_buf = m_buf;
		LogInfo("RegContinousWithKeyframeWorker::registration entry. m_fixFrames.size()={}, rts.size()={}", m_fixFrames.size(), rts.size());
		{
			pCPCB->set_dis_thre(updateDisThre);
		}
		//std::shared_ptr<CQPMethod> p;
		//if (regDebug.get_property_b("RegContinousWorker::registration"))
		//	p = std::shared_ptr<CQPMethod>(new CQPMethod(__FUNCTION__));
		//regDebug.set_property("RegContinousWorker::registration", "false");
		for (auto& t : rts) check_rt(t);
		testV1 = 0;
		needUpdate = 0;
		int validSize = 0;
		// auto m_buf = m_buf; // Moved to top
		for (int i = 0; i < m_keyFrameFlag.size(); ++i)
		{
			if (!m_keyFrameFlag[i].isKeyframe)
				local_buf[i].data = nullptr;
		}
		for (auto& t : local_buf)
			if (t.data)
				++validSize;
		if (validSize < 15)
		{
			LogInfo("registration(): validSize={} < 15, returning early (no optimization)", validSize);
			rts.assign(local_buf.size(), RigidMatrix());
			isDel.assign(local_buf.size(), false);
			return;
		}
		CQueryPerformance q;
		// rts是最后一次拼接结果，对应的flags是Solved；rtsBackups的存在是担心新添加的帧找不到对应点
		auto lastNum = rts.size();
		// 使用fast_aligin计算初始deltaRT	
		if (m_fixFrames.size() == 0)
		{
			std::vector<RegContinuousS::DataCap2> fBuf;
			for (auto& t : local_buf)
			{
				RegContinuousS::DataCap2 buf;
				buf.data = t.data.get();
				buf.currentId = t.currentId;
				buf.correspondingId = t.correspondingId;
				fBuf.push_back(buf);
			}
			fast_aligin(fBuf, rts, rtsBackups, isDel, extraInfo, m_keyFrameFlag, isIntraoral, false, m_fixFrames, m_fixFramesEx);
			for (auto& t : rts) check_rt(t);
		}
		else
		{
			while (rts.size() < local_buf.size())
				rts.push_back(RigidMatrix());
		}
		std::vector<std::pair<int, int>> chains;
		std::vector<bool> chainsFlag;
		chainsFlag.assign(local_buf.size() *local_buf.size(), false);
		if (true)
		{
			for (int i = 0; i < local_buf.size(); ++i)
			{
				auto s = i;
				auto e = local_buf[i].correspondingId;
				if (e < 0)
					continue;
				chains.push_back(std::pair<int, int>(s, e));
			}
			auto found = [&](int a)
			{
				while (true)
				{
					if (a < 0)
						return -999;
					if (m_keyFrameFlag[a].isKeyframe)
						return a;
					a = local_buf[a].correspondingId;
					continue;
				}
				return -999;
			};
			for (auto& t : chains)
			{
				auto& s = t.first;
				auto& e = t.second;
				if (s < m_keyFrameFlag.size())
				{
					if (!m_keyFrameFlag[s].isKeyframe)
					{
						s = -1;
						continue;
					}
					//resolve e
					e = found(e);
					continue;
				}
				if (e >= m_keyFrameFlag.size())
					continue;
				e = found(e);
				continue;
			}
			for (auto& t : chains)
			{
				if (t.first < 0 || t.second < 0)
					continue;
				chainsFlag[t.first * local_buf.size() + t.second] = true;
				chainsFlag[t.second * local_buf.size() + t.first] = true;
			}

		}

		auto fastAlignTime = q.microsecond(true);
#ifdef DEBUG_TIME_CONSUME
		LogInfo("[TIMING] registration: STAGE1_fast_align = {:.1f} ms", fastAlignTime / 1000.0);
#endif
		while (isDel.size() < local_buf.size())
		{
			isDel.push_back(false);
		}
		std::vector<RigidMatrix> rts_full(m_fixFrames.size(), RigidMatrix());
		for (auto& t : rts)
			rts_full.push_back(t);
		std::vector<bool> isDel_full(m_fixFrames.size(), false);
		for (auto t : isDel)
			isDel_full.push_back(t);

		std::vector<RigidMatrix> rtTmp;
		rtTmp = rts;
		//全局拼接
		RegistrationObject topObj;
		topObj.set_silience(false); // ENABLED LOGGING
		topObj.set_use_tbb(false);

		if (regDebug.get_property_b("RegContinousWorker::registration"))
		{
			topObj.set_silience(false);
			topObj.set_use_tbb(false);
		}
		FinderForRangeImageG* finder = new FinderForRangeImageG(&topObj, false);
		finder->set_name("ContFinder");
		finder->use_global_point(false);
		finder->use_radius_filter(true);
		finder->set_init_radius(6.0);
		// 代表帧增量优化：构建 datas 数组
		std::vector<const RangeImage*> datas = m_fixFrames;
		int num = 0;
		// 预构建代表帧查找集合，加速查询
		std::set<int> repSet(lastRepresentatives.begin(), lastRepresentatives.end());
		bool useIncrementalMode = (lastOptimizedMaxFrame >= 0 && !repSet.empty());
		if (useIncrementalMode) {
			LogInfo("Incremental mode enabled: lastOptimizedMaxFrame={}, repCount={}", 
				lastOptimizedMaxFrame, (int)repSet.size());
		}

		for (auto& t : local_buf)
		{
			int id = (int)(&t - &local_buf.front());
			// 基本过滤：非关键帧 → nullptr
			if (id < (int)m_keyFrameFlag.size())
				if (!m_keyFrameFlag[id].isKeyframe || isDel[id])
				{
					datas.push_back(nullptr);
					continue;
				}
			// 数据质量过滤
			if (t.data.get())
			{
				if (t.data->get_vCoords().size() < 20)
				{
					datas.push_back(nullptr);
					continue;
				}
			}
			
			// 增量模式：对已优化过的历史帧，仅保留代表帧参与本次优化
			if (useIncrementalMode && id <= lastOptimizedMaxFrame)
			{
				if (id < (int)m_keyFrameFlag.size() && m_keyFrameFlag[id].isKeyframe)
				{
				}
				else if (repSet.find(id) == repSet.end())
				{
					datas.push_back(nullptr);
					continue;
				}
			}
			datas.push_back(t.data.get());
			++num;
		}
		LogInfo("Datas built for incremental opt: total_slots={}, active_frames={}", (int)datas.size(), num);
		//cout << "frame num: " << num << endl;
		// 精简版：不支持标志点，使用空的 refPointsNoID
		std::vector<std::vector<Eigen::Vector3d>> refPointsNoID;  // 空向量，不使用标志点
		FinderForRangeImage::Option opt;
		opt.maxRadius = 5.0;     // 牙齿宽度 8mm 的 ~60%，覆盖帧间漂移
		opt.specialRadius = 2.0;  // 相邻帧用更小半径（帧间仅 ~1mm）
		opt.refineRt = true;
		
		FinderForRangeImage::ImageExtraInfo* _localEx = &extraInfo;
		FinderForRangeImage::ImageExtraInfo _localData;
		if (m_fixFrames.size() != 0)
		{
			_localEx = &_localData;
			_localData = FinderForRangeImage::ImageExtraInfo::combine(m_fixFramesEx, extraInfo);
		}
		finder->set_data(datas, refPointsNoID, nullptr, rtTmp, opt, *_localEx);
		finder->init_corr_points();
		//if(reduceShift)
		//	finder->use_point_dis(true); //点距离虽然稳定，但是非常难收敛（优化不动）！
		auto finderTime = q.microsecond(true);
#ifdef DEBUG_TIME_CONSUME
		LogInfo("[TIMING] registration: STAGE2_finder_init = {:.1f} ms, datas={}", finderTime / 1000.0, datas.size());
#endif

		// Migrated to TeethScanGrouper for better grouping quality
		TeethScanGrouper::Option optG;
		// optG.maxDistance = m_adjDis; // maxDistance
		optG.maxDistance = groupingOpt.maxDistance;
		optG.adjPairNumThr = groupingOpt.adjPairNumThr;     // 默认值: 10
		optG.adjMeanDisThr = groupingOpt.adjMeanDisThr;     // 默认值: 0.5 (可由 algPara.json 覆写)
		optG.centerDiffThr = groupingOpt.centerDiffThr;     // 恢复合理子图尺寸 (使用 JSON 配置)
		optG.angleDiffThr = groupingOpt.angleDiffThr;       // 恢复配置 (使用 JSON 配置)
		optG.defaultOption.supportMultiRegion = true;
		// optG.defaultOption.silence = true; // DefaultGrouper has no silence option
		
		// 精简版：不支持标志点，使用空的 refs
		std::vector<std::vector<RefPtsData>> refs;
		refs.resize(datas.size());  // 空向量，不使用标志点
		std::vector<RigidMatrix> RTs0;
		RTs0.resize(datas.size());
		for (int i = 0; i < datas.size(); ++i)
		{
			if (!datas[i])
				continue;
			RTs0[i] = datas[i]->get_rigidMatrix();
		}
		std::vector<CameraInParam> cams;
		for (auto& t : datas)
			if (t)
				cams.push_back(t->get_modified_camera_in_param());
			else
				cams.push_back(CameraInParam());
		std::vector<bool> validFlag;
		for (int i = 0; i < datas.size(); ++i)
			validFlag.push_back(datas[i]);
		finder->update_percentage(100.0); 
		std::vector<int> _fixGroup;
		for (int i = 0; i < m_fixFrames.size(); ++i)
			_fixGroup.push_back(i);
		auto tmpGinfos = ginfos;
		// 精简版：不支持标志点，useRefWithId = false（默认值）
		IGrouper* grouper = new TeethScanGrouper(RTs0, finder, validFlag, optG, &topObj,
			useGInfo ? &tmpGinfos : nullptr);  // useRefWithId = false
		finder->update_percentage(90.0);
		auto grouperTime = q.microsecond(true);
#ifdef DEBUG_TIME_CONSUME
		LogInfo("[TIMING] registration: STAGE3_grouper = {:.1f} ms, groups={}", grouperTime / 1000.0, grouper->group_info().size());
#endif
		if(useGInfo){
			auto& info = grouper->group_info();
			auto startid = 0;
			if (m_fixFrames.size() > 0) startid = 1;
			ginfos.clear();
			for (auto k = startid; k < info.size(); ++k)
				ginfos.push_back(info[k]);
			double total = 0;
			for(auto& t : ginfos)
				for (auto& v : t)
				{
					total += 1.0;
				}
			// LogInfo("%f, %i, %i\n", total / ginfos.size(), ginfos.size(), finder->frame_size());
		}

		//update rt
		grouper->update_center(finder);
		// Log grouping info
		// LogInfo("registration() STAGE3.5: Grouping done. Total groups: {}. First group size: {}", 
		//	grouper->group_info().size(), 
		//	grouper->group_info().empty() ? 0 : grouper->group_info().front(),
		//	grouper->group_info().empty() ? 0 : grouper->group_info().back(),
		//	grouper->group_info().empty() ? 0 : grouper->group_info()[0].size());
		
		// Store grouping info for UI/visualization
		// Note: We need to access the member 'm_groupInfo' which belongs to the worker.
		// However, 'registration' is a static function. We cannot access 'this->m_groupInfo' directly.
		// The original design passes necessary data via arguments.
		// To properly store m_groupInfo, we might need to pass it as an argument or handle it outside.
		// For now, let's skip storing it in 'm_groupInfo' inside this static function 
		// and focus on file output if needed, or rely on the return values.
		// Checking arguments: std::vector<std::vector<int>>& regions (L251) matches the purpose?
		// regions passed to ExecOption is for multi-region support, not exactly grouping.
		// Conclusion: Storing to m_groupInfo is hard in static context without interface change. 
		// We will rely on log output for verification for now.
		//cout << "grouper size: " << grouper->group_info().size() << endl;
		
		// pairs
		DynamicAppendPairs::Option optPairs;
		optPairs.searchRadius = groupingOpt.searchRadius;  // 从 JSON 配置读取 (取代硬编码 10.0)
		if(m_fixFrames.size() > 0)
			optPairs.skipZeroGroup = true;
		finder->update_search_radius(groupingOpt.searchRadius); // Unlock radius for pair generation
		LogDebug("Creating DynamicAppendPairs with searchRadius={}", optPairs.searchRadius);
		IRunningPairs* pairs = new DynamicAppendPairs(finder, grouper, optPairs, &topObj);
		auto pairsTime = q.microsecond(true);
#ifdef DEBUG_TIME_CONSUME
		LogInfo("[TIMING] registration: STAGE4_pairs = {:.1f} ms, pairs_size={}", pairsTime / 1000.0, pairs->pairs_size());
#endif

		// gourp cut
		IGroupCut* groupCut = nullptr;
		{
			finder->update_search_radius(0.04);
			finder->update_min_corr_num(40);
			auto p = new CutNeighborsForDental(finder, &topObj);
			groupCut = p;
			groupCut->update(grouper, pairs);
			if (pairs->pairs_size() >= 8000)
			{
				// LogInfo(" CuttingNeighbors\n");
			}
			else
				groupCut = new NullGroupCut(&topObj);
			bool graphTest = true;
			//test graph
			if (graphTest)
			{
				auto gflags = p->gflags();
				auto ml = gen_graph(gflags, grouper);
				finder->set_special_flag(ml, grouper);
			}
			finder->set_opt(opt);  // 恢复 opt（此时 opt.maxRadius=5.0）
			finder->update_search_radius(opt.maxRadius);  // 确保一致性
			finder->update_min_corr_num(10);
		}
		if (grouper->group_info().size() == 1)
		{
			return;
		}
		auto cutTime = q.microsecond(true);
#ifdef DEBUG_TIME_CONSUME
		LogInfo("[TIMING] registration: STAGE5_groupCut = {:.1f} ms", cutTime / 1000.0);
#endif

		// solver
		IMatSolver* solver = new SparseSolver(&topObj);

		// matGen
		ElementBasedRegistration::Option optGen;
		optGen.boost = false;
		optGen.useLenWeight = true;
		optGen.lenThre = 0.75;// TODO diff2
		optGen.dampingCoef = 0.0;
		//等测试后再发布
		// optGen.bDentalScanning = true;
		optGen.bDentalScanning = true;
		if (regDebug.get_property_b("RegContinousWorker::registration"))
		{
			optGen.dump = true;
			optGen.dumpPath = regDebug.get_property("RegContinousWorker::registration::dumpPath");
			optGen.dumpCorrPoint = regDebug.get_property_b("RegContinousWorker::registration::dumpCorrPoint");
		}
		ElementBasedRegistration* matGen = new ElementBasedRegistration(optGen, &topObj);
		matGen->set_corr_point_call_back(pCPCB);
		matGen->set_chain_flag([&](int s , int e)->bool
		{
			if (s < m_fixFrames.size() || e < m_fixFrames.size())
				return false;
			s -= m_fixFrames.size();
			e -= m_fixFrames.size();
			if (s < 0 || e < 0 || s >= local_buf.size() || e >= local_buf.size())
				return false;
			return chainsFlag[s * local_buf.size() + e];
		});
		//matGen->set_update_quest_func([&](bool b)
		//{
		//	if (b)
		//		needUpdate = b;
		//});

		// con
		IConverge* con = new DefaultIConverge(1.0e-5, 3, &topObj);
		if (regDebug.get_property_b("RegContinousWorker::registration"))
		{
			con = new DefaultIConverge(1.0e-5, 50, &topObj);
			((DefaultIConverge*)con)->set_leastNum(20);
		}

		// proc
		double err = 0;
		RegProcessCallBack callBack;
		callBack.set_callback([](int)->int
		{
			return 0;
		});
		auto t1 = q.microsecond();
		q.reset();

#ifdef DEBUG_DUMP_RT_TXT
		// Dump RTs before optimization (world coordinate poses)
		{
			std::ofstream ofs("rts_before_opt.txt");
			if (ofs.is_open())
			{
				auto found_kf = [&](int a) {
					while (a >= 0) {
						if (a < m_keyFrameFlag.size() && m_keyFrameFlag[a].isKeyframe)
							return a;
						if (a < m_buf.size())
							a = m_buf[a].correspondingId;
						else
							break;
					}
					return -1;
				};

				ofs << std::fixed << std::setprecision(6);
				for (size_t i = 0; i < rts.size(); ++i)
				{
					RigidMatrix print_rt = rts[i];
					int buf_idx = (int)i - (int)m_fixFrames.size();

					if (buf_idx >= 0 && buf_idx < m_keyFrameFlag.size() && !m_keyFrameFlag[buf_idx].isKeyframe) {
						int kf_idx = found_kf(buf_idx);
						if (kf_idx >= 0 && kf_idx + m_fixFrames.size() < rts.size()) {
							print_rt = rts[kf_idx + m_fixFrames.size()];
						}
					}

					RigidMatrix originalPose;
					if (i < m_buf.size() && m_buf[i].data)
					{
						originalPose = m_buf[i].data->get_rigidMatrix();
					}
					RigidMatrix worldPose = print_rt * originalPose;

					ofs << "Frame " << i << ":\n"
						<< worldPose.get_rotation() << "\n"
						<< worldPose.get_translation().transpose() << "\n";
				}
				ofs.close();
				std::cerr << ">>> [PROVE] Dumped rts_before_opt.txt (world poses)" << std::endl;
			}
		}
#endif

		// LogInfo("registration() STAGE6: Starting RegistrationHelper::exec (main solver)...");
		std::vector<std::vector<int>> regions;
		//finder->use_radius_filter(false);
		auto ret = RegistrationHelper::exec(matGen, grouper, finder, pairs, groupCut, solver, con,
			RegistrationHelper::ExecOption(8.0, 1.0, &callBack, &topObj, &regions, nullptr, 
				reduceShift),
			&err);
		
		// [ADDED] Representative Frame Selection and Update
		std::vector<int> representatives;
		auto groups = grouper->group_info();
		for (const auto& group : groups)
		{
			int repId = select_representative(group, m_keyFrameFlag);
			representatives.push_back(repId);
			// [ADDED] Log Representative
			size_t groupIdx = &group - &groups.front(); // Calculate index
			LogInfo("Group [{}]: Start={}, End={}, Size={}, Representative Frame={}", 
				groupIdx, 
				group.empty() ? -1 : group.front(),
				group.empty() ? -1 : group.back(),
				group.size(),
				repId);
		}
		
		// 输出本轮代表帧给调用者，供下次增量优化使用
		outRepresentatives = representatives;
		
		LogInfo("RegistrationHelper::exec returned {}", (int)ret);
		if (ret == RetVal_OK)
		{
			// 1. Get optimization result (delta from finder)
			for (size_t i = 0; i < rts.size(); ++i)
				rts[i] = finder->get_delta_rt((int)i);
				
			if (rts.size() > 0) {
				LogInfo("registration(): First optimized RT translation norm: {}", rts[0].get_translation().norm());
			}

			// 2. Apply Group Synchronization
			// For each group, use the representative's delta to update all members
			for (size_t i = 0; i < groups.size(); ++i)
			{
				const auto& group = groups[i];
				int repId = representatives[i];
				RigidMatrix repDelta = rts[repId]; // Using the optimized delta of the representative
				
				// Using original RTs (rtsBackups) to calculate relative updates if needed (Strategy B simplified)
				// Here we directly apply repDelta as per Strategy B implementation in apply_group_update
				// Note: rtsBackups contains original RTs before this optimization round
				apply_group_update(group, repId, repDelta, rtsBackups, rts);
				
				// Sync back to Finder for consistency? 
				// Finder stores the state for next iteration or checks. 
				// If we modify rts here, we should ideally update finder too, but let's check finder usage.
				// Finder's delta is updated by solver. We are overriding it here for non-rep frames.
				for(int fid : group) {
					if(fid != repId) {
						finder->set_rt(fid, rts[fid]); 
					}
				}
			}
		}

		LogInfo("registration() STAGE6: Exec done. reduceShift={}, err={}", reduceShift, err);
#ifdef DEBUG_TIME_CONSUME
		{
			auto stage6Time = q.microsecond(false);
			LogInfo("[TIMING] registration: STAGE6_exec = {:.1f} ms, ret={}", stage6Time / 1000.0, (int)ret);
			LogInfo("[TIMING] registration: TOTAL = {:.1f} ms (S1={:.0f} S2={:.0f} S3={:.0f} S4={:.0f} S5={:.0f} S6={:.0f})",
				(fastAlignTime + finderTime + grouperTime + pairsTime + cutTime + stage6Time) / 1000.0,
				fastAlignTime / 1000.0, finderTime / 1000.0, grouperTime / 1000.0,
				pairsTime / 1000.0, cutTime / 1000.0, stage6Time / 1000.0);
		}
#endif

		// Sync back to caller's 'rts'
		if (rts.size() + m_fixFrames.size() == rts.size()) {
			for (size_t i = 0; i < rts.size(); ++i) {
				rts[i] = rts[i + m_fixFrames.size()];
			}
		}
		else {
			std::cerr << ">>> [ERROR] Size mismatch during RT sync: rts=" << rts.size()
				<< ", m_fix=" << m_fixFrames.size() << ", rts=" << rts.size() << std::endl;
		}

#ifdef DEBUG_DUMP_RT_TXT
		// [DEBUG] Dump RTs after optimization (world coordinate poses)
		{
			std::ofstream ofs("rts_after_opt.txt");
			if (ofs.is_open())
			{
				auto found_kf = [&](int a) {
					while (a >= 0) {
						if (a < m_keyFrameFlag.size() && m_keyFrameFlag[a].isKeyframe)
							return a;
						if (a < m_buf.size())
							a = m_buf[a].correspondingId;
						else
							break;
					}
					return -1;
				};

				ofs << std::fixed << std::setprecision(6);
				for (size_t i = 0; i < rts.size(); ++i)
				{
					RigidMatrix print_rt = rts[i];
					int buf_idx = (int)i - (int)m_fixFrames.size();

					if (buf_idx >= 0 && buf_idx < m_keyFrameFlag.size() && !m_keyFrameFlag[buf_idx].isKeyframe) {
						int kf_idx = found_kf(buf_idx);
						if (kf_idx >= 0 && kf_idx + m_fixFrames.size() < rts.size()) {
							print_rt = rts[kf_idx + m_fixFrames.size()];
						}
					}

					RigidMatrix originalPose;
					if (i < m_buf.size() && m_buf[i].data)
					{
						originalPose = m_buf[i].data->get_rigidMatrix();
					}
					RigidMatrix worldPose = print_rt * originalPose;

					ofs << "Frame " << i << ":\n"
						<< worldPose.get_rotation() << "\n"
						<< worldPose.get_translation().transpose() << "\n";
				}
				ofs.close();
				std::cerr << ">>> [PROVE] Dumped rts_after_opt.txt (world poses)" << std::endl;
			}
		}
#endif

		auto execTime = q.microsecond(true);
			// LogInfo("registration() STAGE6: exec done, ret={}, execTime={:.1f} ms", (int)ret, execTime / 1000.0);
		if (ret == 0)
		{
			CorrPointCallBack* p = dynamic_cast<CorrPointCallBack*>(pCPCB);
			/*-begin 解决累计误差被逐渐修复的问题-*/
			{
				FinderForRangeImageG* finder2 = new FinderForRangeImageG(&topObj, false);
				finder2->use_global_point(false);
				finder2->use_radius_filter(true);
				finder2->set_init_radius(6.0);
				std::vector<RigidMatrix> lastPos;
				lastPos.assign(m_fixFrames.size(), RigidMatrix());
				for (auto& t : rtsBackups)
					lastPos.push_back(t);
				//cout << "last size: " << lastPos.size() << "\t current size: " << datas.size() << endl;
				while (lastPos.size() < datas.size())
					lastPos.push_back(RigidMatrix());
				if (lastPos.size() > datas.size())
					lastPos.resize(datas.size());
				auto tmpOpt = opt;
				tmpOpt.maxRadius = 3.0;
				// 精简版：不支持标志点，使用空的 refPointsNoID
				std::vector<std::vector<Eigen::Vector3d>> emptyRefPoints;
				finder2->set_data(datas, emptyRefPoints, nullptr, lastPos, tmpOpt, *_localEx);
				finder2->init_corr_points();
				FinderBuffer finderBuf;
				IFinder::Output tmp;
				auto& sPts = tmp[0];
				auto& dPts = tmp[1];
				auto& dNorm = tmp[2];
				FinderBuffer buf;
				int smallNum = 0, bigNum = 0;
				std::vector<bool> bigFlag(datas.size(), false);
				std::vector<unsigned char> smallFlag(datas.size(), 0);
				static bool bbb = false;
				if (bbb)
				{
					for (int i = 0; i < datas.size(); ++i)
					{
						if (!datas[i])
							continue;
						RigidMatrix rt;
						if (i < lastPos.size())
							rt = lastPos[i];
						rt = rt * datas[i]->get_rigidMatrix();
						//write_asc("D:/tmp/test_" + to_string(i) + ".asc", *datas[i], rt);
					}
				}
				for (int i = 0; i < p->buf.size(); ++i)
				{
					auto& b = p->buf[i];
					auto fineNum = b.best.fineNum;
					if (fineNum <= 0)
						continue;
					auto percentage1 = b.best.fineNum / (double)b.best.totalNum;
					if (percentage1 < 0.3 || b.best.fineNum < 30)//filter1
						continue;//不足30%或者重叠率不够
					finder2->get_corr_points_d(b.sId, b.dId, CorrPointType(CorrPointClass_e::CLASS_CLOUD, CorrPointErrorType_e::TYPE_NORMAL_DIS), tmp, finderBuf);
					int lastFineNum = 0;
					for (int j = 0; j < sPts.size(); ++j)
					{
						auto err = std::abs((sPts[j] - dPts[j]).dot(dNorm[j]));
						if (err < updateDisThre)
							++lastFineNum;
					}
					auto percentage2 = 0.0;
					if (sPts.size() != 0)
						percentage2 = lastFineNum / (double)sPts.size();
					static bool bb = false;
					if (fineNum > lastFineNum * 2 && fineNum > 10)
					{
						if (bb && sPts.size() != lastFineNum)
						{
							printf("fineNum: %i / %i \t lastFineNum: %i / %i,  [id]%i, %i\n", fineNum, b.best.maxNum + b.best.minNum, lastFineNum, (int)sPts.size(),
								b.sId, b.dId);
						}
					}
					auto addBig = [&]()
					{
						if (!bigFlag[b.sId])
						{
							++bigNum;
							bigFlag[b.sId] = true;
						}
						if (!bigFlag[b.dId])
						{
							++bigNum;
							bigFlag[b.dId] = true;
						}
					};
					auto addSmall = [&](unsigned char n)
					{
						if (smallFlag[b.sId] < n)
						{
							auto dif = n - smallFlag[b.sId];
							smallFlag[b.sId] = n;
							smallNum += dif;
						}
						if (smallFlag[b.dId] < n)
						{
							auto dif = n - smallFlag[b.dId];
							smallFlag[b.dId] = n;
							smallNum += dif;
						}
					};
					//确定accumulateErrorLevel
					if (percentage1 > 0.9 && percentage2 < 0.1)
					{
						addBig();
						continue;
					}
					if (percentage1 > 0.9 && percentage2 > 0.9 && sPts.size() >= 100)
						continue;//足够理由说明没有改进
					if (sPts.size() < 10)
					{
						addBig();
						continue;//从无到有，且质量不错
					}
					if (percentage1 > percentage2 + 0.7)
					{
						addSmall(3);
						continue;
					}
					if (percentage1 > percentage2 + 0.3)
					{
						addSmall(1);
						continue;
					}
					//percentage相差不超过0.3，sPts > 10，也不能足够说明没有改进。ADD some further check
					continue;
				}
				if (bigNum > 2)
				{
					printf("accumate update big\n");
					needUpdate = 254;
				}
				else if (smallNum > 10)
				{
					printf("accumate update small\n");
					needUpdate = 1;
				}
			}
			/*-end 解决累计误差被逐渐修复的问题-*/
			int num = 0;
			bool great = false;
			for (auto& t : p->buf)
			{
				if (t.need_continue(updateDisThre))
				{
					if (t.worst.maxV > updateDisThre / 3.0 * 4.0)
						great = true;
					++num;
				}
			}
			matGen->set_corr_point_call_back(nullptr);
			if (num >= 2)
			{
				cout << "[num]: " << num << endl;
				if (great)
					needUpdate = 255;
				else
					needUpdate = std::max(2, (int)needUpdate);
				string s = "need update";
				//log(s);

				ret = RegistrationHelper::exec(matGen, grouper, finder, pairs, groupCut, solver, con, 
					RegistrationHelper::ExecOption(3.0, 3.0, &callBack, &topObj, &regions, nullptr, reduceShift),
					&err);
			}
			else
			{
#ifdef ZBT_TEST
				std::vector<double> dis;
				auto& buf = p->buf;
				std::sort(buf.begin(), buf.end(), [](const CorrPointCallBack::buffer& b1, const CorrPointCallBack::buffer& b2)
				{
					return b1.worst.avg > b2.worst.avg;
				});
				for (auto& t : buf)
				{
					if (!t.visited)
						continue;
					if (t.best.id == t.worst.id)
						continue;
					if (t.worst.avg < 0.05)
						continue;
					dis.push_back(t.worst.avg/t.best.avg);
				}
				if (!dis.empty())
				{
					std::sort(dis.begin(), dis.end());
					string s = "score: " + to_string(dis.back());
					//log(s);
				}
#endif
			}
		}
		int deletedNum = 0;
		if (regions.size() > 1)
		{
			//LogInfo("multi region\n");
			//for (int i = 1; i < regions.size(); ++i)
			//{
			//	for (auto& gId : regions[i])
			//	{
			//		for (auto& sId : grouper->group_info()[gId])
			//		{
			//			++deletedNum;
			//			isDel[sId] = true;
			//		}
			//	}
			//}
		}		
		auto secondRoundTime = q.microsecond(true);

		if(false)
			LogInfo(" fastAlignTime cost: %f \n finderTime cost: %f \n\
 grouperTime cost: %f \n pairsTime cost: %f \n\
 cutTime cost: %f \n execTime cost: %f \n\
 secondRoundTime cost: %f\n",
				fastAlignTime / 1000.0f, finderTime / 1000.0f,
				grouperTime / 1000.0f, pairsTime / 1000.0f,
				cutTime / 1000.0f, execTime / 1000.0f,
				secondRoundTime / 1000.0f);
		// proc
		auto deleted = grouper->deleted_frames();
		for (auto& t : deleted)
			isDel[t] = true;
		// rts = (rtTmp);  // REMOVED: rts 已在 exec 后同步，无需恢复初始值
		for (int i = m_fixFrames.size(); i < rts.size(); ++i)
		{
			rts[i - m_fixFrames.size()] = rts[i];
			isDel[i - m_fixFrames.size()] = isDel[i];
		}
		//std::swap(rtTmp, rts);
		for (auto& t : rts) check_rt(t);

		//修改非关键帧的rt
		for (int i = 0; i < m_keyFrameFlag.size(); ++i)
		{
			if (m_keyFrameFlag[i].isKeyframe)
				continue;
			if (isDel[i])
				continue;
			if (m_keyFrameFlag[i].correspondingKeyFrame < 0 || isDel[m_keyFrameFlag[i].correspondingKeyFrame])
			{
				isDel[i] = true;
				continue;
			}
			rts[i] = m_keyFrameFlag[i].deltaRtFromKeyFrame * rts[m_keyFrameFlag[i].correspondingKeyFrame];
		}
		for (auto& t : rts) check_rt(t);

		return;
	}

	void RegContinousWithKeyframeWorker::fast_aligin(
		const std::vector<RegContinuousS::DataCap2>& data, 
		std::vector<RigidMatrix>& rts, 
		const std::vector<RigidMatrix>& lastRt, 
		std::vector<bool>& isDel, 
		const FinderForRangeImage::ImageExtraInfo& extraInfo,
		const std::vector<RegContinuousS::KeyFrameFlag> m_keyFrameFlag,
		bool isIntraoral, bool parallel,
		const std::vector<const RangeImage*>& m_fixFrames,
		const FinderForRangeImage::ImageExtraInfo& m_fixFramesEx,
		bool timeLog)
	{
		CQueryPerformance _timer;
		std::stringstream ss;
		auto timer = [&]()
		{
			if (!timeLog)
				return;
			ss << _timer.microsecond(true) / 1000.0 << ",";
		};
		//RAIIHelper __timerRAII([&]()
		//{
		//	if (!timeLog)
		//		return;
		//	if (ss.str().empty())
		//		return;
		//	//LogInfo("%s", ss.str().c_str());
		//});
		RegistrationObject siliece;
		siliece.set_silience(true);
		siliece.set_use_tbb(parallel);
		auto lastNum = rts.size();
		if (lastNum == 0)
		{
			cout << "initial one" << endl;
			rts.assign(data.size(), RigidMatrix());
			isDel.assign(data.size(), false);
			return;
		}
		while (isDel.size() != data.size())
			isDel.push_back(false);

		auto lastSize = rts.size();
		for (int i = rts.size(); i < data.size(); ++i)
		{
			isDel[i] = false;
			rts.push_back(RigidMatrix());
		}

		std::vector<RigidMatrix> lrts(m_fixFrames.size(), RigidMatrix());
		for (auto& t : rts)
			lrts.push_back(t);
		std::vector<bool> lIsDel(m_fixFrames.size(), false);
		for (auto t : isDel)
			lIsDel.push_back(t);
		timer();
		FinderForRangeImage::ImageExtraInfo lextra = extraInfo;
		if (m_fixFrames.size() > 0)
			lextra = FinderForRangeImage::ImageExtraInfo::combine(m_fixFramesEx, extraInfo);
		timer();

		// dump
		if (regDebug.get_property_b("ContinuousRegistration::redofast"))
		{
			siliece.set_silience(false);
			FinderForRangeImage finder(nullptr, false, false, true);
			std::vector<const RangeImage*> datas = m_fixFrames;
			for (auto& t : data)
			{
				if (&t - &data.front() < m_keyFrameFlag.size())
				{
					if (!m_keyFrameFlag[&t - &data.front()].isKeyframe)
					{
						datas.push_back(nullptr);
						continue;
					}
				}
				if (t.data)
				{
					if (t.data->get_vCoords().size() < 20)
					{
						datas.push_back(nullptr);
						continue;
					}
				}
				datas.push_back(t.data);
			}
			// 精简版：不支持标志点，使用空的 refPointsNoID
			std::vector<std::vector<Eigen::Vector3d>> refPointsNoID;  // 空向量，不使用标志点
			FinderForRangeImage::Option opt;
			auto rtTmp = (lrts);
			while (rtTmp.size() < datas.size())
				rtTmp.push_back(RigidMatrix());
			finder.set_data(datas, refPointsNoID, nullptr, rtTmp, opt, lextra);
			Scnene sc;
			std::string folder = regDebug.get_property("ContinuousRegistration::redofast::dumpPath");
			sc.reset_folder(folder);
			sc.set_folder(folder);
			sc.set_cloud(&finder);
			sc.write_cloud();
		}

		std::vector<RigidMatrix> lrtsBackup = (lrts);// debug use
		timer();
		{
			std::vector<pair<string,long long>> times;
			CQueryPerformance q;
			auto recordTime = [&](string str)
			{
				times.push_back(pair<string, long long>(str, q.microsecond()));
				q.reset();
			};

			//prepare data
			std::vector<const RangeImage*> datas;
			std::vector<int> idTrans, idTransFrom;
			std::vector<RigidMatrix> drt;
			FinderForRangeImage::ImageExtraInfo tInfo = ((FinderForRangeImage::ImageExtraInfo&)m_fixFramesEx).clone();
			datas.reserve(data.size() + m_fixFrames.size());
			idTrans.reserve(data.size() + m_fixFrames.size());
			idTransFrom.reserve(data.size() + m_fixFrames.size());
			drt.reserve(data.size() + m_fixFrames.size());
			tInfo.m_indexMaps->reserve(data.size() + m_fixFrames.size());
			tInfo.m_localBoxs->reserve(data.size() + m_fixFrames.size());
			tInfo.m_centers->reserve(data.size() + m_fixFrames.size());
			tInfo.m_radius->reserve(data.size() + m_fixFrames.size());
			tInfo.m_camDir->reserve(data.size() + m_fixFrames.size());
			tInfo.m_gBuf->reserve(data.size() + m_fixFrames.size());
			for (int i = 0; i < m_fixFrames.size(); ++i)
			{
				idTransFrom.push_back(i);
				idTrans.push_back(i);
				drt.push_back(RigidMatrix());
				datas.push_back(m_fixFrames[i]);
			}
			for (int i = 0; i < data.size(); ++i)
			{
				if (i < m_keyFrameFlag.size())
				{
					if (!m_keyFrameFlag[i].isKeyframe)
					{
						idTransFrom.push_back(-1);
						continue;
					}
				}
				if (!isDel[i] && data[i].data)
				{
					if (data[i].data->get_vCoords().size() < 20)
					{
						idTransFrom.push_back(-1);
						continue;
					}

					datas.push_back(data[i].data);
					drt.push_back(rts[i]);
					tInfo.m_indexMaps->push_back(extraInfo.m_indexMaps->at(i));
					tInfo.m_localBoxs->push_back(extraInfo.m_localBoxs->at(i));
					tInfo.m_centers->push_back(extraInfo.m_centers->at(i));
					tInfo.m_radius->push_back(extraInfo.m_radius->at(i));
					tInfo.m_camDir->push_back(extraInfo.m_camDir->at(i));
					tInfo.m_gBuf->push_back(extraInfo.m_gBuf->at(i));
					idTransFrom.push_back(idTrans.size());
					idTrans.push_back(i + m_fixFrames.size());
				}
				else
					idTransFrom.push_back(-1);
			}
			if (datas.size() <= m_fixFrames.size())
				return;

			//finder
			// 精简版：不支持标志点，使用空的 refPointsNoID
			std::vector<std::vector<Eigen::Vector3d>> refPointsNoID;  // 空向量，不使用标志点
			FinderForRangeImage::Option opt;
			opt.refineRt = true;
			FinderForRangeImage finder(&siliece, false, false, true);  // useRefPoint=false, useRefPointNoId=false, useCloud=true
			if (0 != finder.set_data(datas, refPointsNoID, nullptr, drt, opt, tInfo))
				return;
			timer();

			//grouper
			std::vector<std::vector<int>> groupInfo, groupInfo2;
			std::vector<int> fixGroup;
			for (int i = 0; i < lastSize + m_fixFrames.size(); ++i)
			{
				if (idTransFrom[i] < 0)
					continue;
				fixGroup.push_back(idTransFrom[i]);
			}
			groupInfo.push_back(fixGroup);
			groupInfo.push_back(std::vector<int>());
			groupInfo2.push_back(fixGroup);
			for (int i = lastSize; i < data.size(); ++i)
			{
				if (idTransFrom[i + m_fixFrames.size()] < 0)
					continue;
				groupInfo.back().push_back(idTransFrom[i + m_fixFrames.size()]);
				groupInfo2.push_back(std::vector<int>());
				groupInfo2.back().push_back(idTransFrom[i + m_fixFrames.size()]);
			}
			recordTime("init finder and grouper");
			timer();

			bool resolveInitPos = true;
			if (m_fixFrames.size() > 0)
				resolveInitPos = false;
			if (resolveInitPos)
			{
				KdTree<Eigen::Vector3d> tree;
				std::vector<Eigen::Vector3d> cs;
				std::vector<RigidMatrix> candicate;
				candicate.reserve(3);
				for (int i = 0; i < lastSize + m_fixFrames.size(); ++i)
				{
					if (idTransFrom[i] < 0)
						continue;
					cs.push_back(finder.center(idTransFrom[i]));
				}
				tree.set_input_cloud(cs);
				for (int i = lastSize + m_fixFrames.size(); i < data.size() + m_fixFrames.size(); ++i)
				{
					if (idTransFrom[i] < 0)
						continue;
					auto nbs = gen_neighbors(&finder, idTransFrom[i], tree);
					if (nbs.empty())
						continue;
					if (nbs[0] < 0 || nbs[0] >= idTrans.size())
					{
						//LogInfo("nbs[0] err: %i, %i", nbs[0], (int)idTrans.size());
						continue;
					}
					//想办法获取较好的初始位置
					candicate.clear();
					candicate.push_back(RigidMatrix());
					auto& tmp = data[i - m_fixFrames.size()];
					auto& corrIdGlobal = tmp.correspondingId;
					if (corrIdGlobal < 0)
						continue;
					if (corrIdGlobal < lastSize)
						candicate.push_back(rts[corrIdGlobal]);
					else
						candicate.push_back(lrts[corrIdGlobal]);
					if (corrIdGlobal < lastRt.size())
					{
						auto inv = inverse(lastRt[corrIdGlobal]);
						candicate.back() = candicate.back() * inv;
						candicate.push_back(rts[corrIdGlobal]);
					}
					finder.update_delta_rt(idTransFrom[i], candicate[1]);
					//resolve	
					auto corrId = idTrans[nbs[0]];
					auto corr2 = idTransFrom[corrIdGlobal + m_fixFrames.size()];
					if (corr2 < 0)
					{
						if (corrIdGlobal < (int)m_keyFrameFlag.size())
						{
							int keyId = m_keyFrameFlag[corrIdGlobal].correspondingKeyFrame;
							if (keyId >= 0)
								corr2 = idTransFrom[keyId + m_fixFrames.size()];
						}
					}
					solve_init_mat(idTransFrom[i], idTransFrom[corrId], corr2, &finder, candicate, isIntraoral);
					lrts[i] = drt[idTransFrom[i]];
				}
				recordTime("resolve init rt");
				//rtsBackup = rts;
			}
			timer();
			//拼接
			DefaultGrouper::Option optG;
			optG.supportMultiRegion = false;

			DefaultGrouper grouper1(&finder, groupInfo, optG, &siliece);
			DefaultGrouper grouper2(&finder, groupInfo2, optG, &siliece);
			DynamicAppendPairs::Option optDyn;
			optDyn.skipZeroGroup = true;
			std::shared_ptr<std::vector<IRunningPairs::PairInfo>> fixPairs(new std::vector<IRunningPairs::PairInfo>());
			auto optTmp = finder.get_opt();
			optTmp.minCorrPointNum = 30;
			finder.set_opt(optTmp);
			DynamicAppendPairs pairs1(&finder, &grouper1, optDyn, &siliece);
			pairs1.reset();
			IRunningPairs::PairInfo* pInfo;
			auto num = pairs1.next_buf(&pInfo, -1);
			for (int i = 0; i < num; ++i)
			{
				auto& info = pInfo[i];
				fixPairs->push_back(info);
			}
			std::set<CorrPointType> types;
			types.insert(CorrPointType(CorrPointClass_e::CLASS_CLOUD, CorrPointErrorType_e::TYPE_NORMAL_DIS));
			for (int i = lastSize; i < data.size(); ++i)
			{
				if (data[i].correspondingId < lastSize)
					continue;
				if (!data[i].data || !data[data[i].correspondingId].data)
					continue;
				if (isDel[i])
					continue;
				IRunningPairs::PairInfo pair;
				pair.add_type(CorrPointType(CorrPointClass_e::CLASS_CLOUD, CorrPointErrorType_e::TYPE_MIX_DIS));
				pair.site1 = idTransFrom[i + m_fixFrames.size()];
				pair.site2 = idTransFrom[data[i].correspondingId + m_fixFrames.size()];
				if (pair.site1 < 0 || pair.site2 < 0)
					continue;
				fixPairs->push_back(pair);
			}
			recordTime("calculate pairs");

			DefaultRunningPairs pairs(fixPairs, &siliece);
			timer();

			NullGroupCut cut(&siliece);

			SparseSolver solver(&siliece);

			DefaultIConverge con(1.0e-5, 5, &siliece);

			ElementBasedRegistration::Option optR;
			if (/*isIntraoral*/true)
			{
				optR.useLenWeight = true;
				optR.lenThre = 0.01;
			}
			optR.dump = regDebug.get_property_b("ContinuousRegistration::redofast");
			if (optR.dump)
			{
				optR.dumpCorrPoint = true;
				optR.dumpPath = regDebug.get_property("ContinuousRegistration::redofast::dumpPath") + "/fast_sub";
			}
			ElementBasedRegistration gen(optR, &siliece);

			double err = 0;

			RegProcessCallBack s;
			s.set_callback([](int)->int
			{
				return 0;
			});
			recordTime("other");
			if (grouper2.group_info().size() >= 2 && pairs.pairs_size() > 0)
			{
				auto ret = RegistrationHelper::exec(&gen, &grouper2, &finder, &pairs, &cut, &solver, &con,
					RegistrationHelper::ExecOption(2.0, 2.0, &s, &siliece),
					&err);
				if (ret != 0)
				{
					//LogInfo("ret is %i\n", ret);
				}
				else
				{
					for (int i = 0; i < drt.size(); ++i)
					{
						lrts[idTrans[i]] = drt[i];
					}
				}
			}
			else
			{
				//LogInfo("All is deleted.\n");
			}
			recordTime("registration");
			if (regDebug.get_property_b("ContinuousRegistration::redofast"))
			{
				cout << "/*----------------------------------*/" << endl;
				for (auto& t : times)
					cout << t.first << ": " << t.second << endl;
				cout << "/*----------------------------------*/" << endl;
			}
			for (int i = lastSize; i < data.size(); ++i)
			{
				if (idTransFrom[i + m_fixFrames.size()] >= 0)
					continue;
				if (i + m_fixFrames.size() < lIsDel.size())
					lIsDel[i] = true;
			}
			timer();
		}
		//output
		{
			for (int i = m_fixFrames.size(); i < lrts.size(); ++i)
			{
				rts[i - m_fixFrames.size()] = lrts[i];
			}
			for (int i = m_fixFrames.size(); i < lIsDel.size(); ++i)
			{
				isDel[i - m_fixFrames.size()] = lIsDel[i];
			}
		}
		timer();

		//dump
		if (regDebug.get_property_b("ContinuousRegistration::redofast"))
		{
			FinderForRangeImage finder(nullptr, false, false, true);
			std::vector<const RangeImage*> datas = m_fixFrames;
			for (auto& t : data)
			{
				if (&t - &data.front() < m_keyFrameFlag.size())
				{
					if (!m_keyFrameFlag[&t - &data.front()].isKeyframe)
					{
						datas.push_back(nullptr);
						continue;
					}
				}
				datas.push_back(t.data);
			}
			// 精简版：不支持标志点，使用空的 refPointsNoID
			std::vector<std::vector<Eigen::Vector3d>> refPointsNoID;  // 空向量，不使用标志点
			FinderForRangeImage::Option opt;
			opt.refineRt = true;

			while (lrtsBackup.size() < datas.size())
				lrtsBackup.push_back(RigidMatrix());
			finder.set_data(datas, refPointsNoID, nullptr, lrtsBackup, opt, lextra);

			auto m_finder = &finder;
			std::vector<float> rts1;
			for (int i = 0; i < m_finder->frame_size(); ++i)
			{
				auto rt = m_finder->get_delta_rt(i);
				for (int row = 0; row < 3; row++)
					for (int col = 0; col < 3; ++col)
					{
						rts1.push_back(rt.get_rotation()(row, col));
					}
				for (int row = 0; row < 3; row++)
					rts1.push_back(rt.get_translation()[row]);
			}

			Scnene sc;
			sc.set_id(0);
			sc.set_rts_init(rts1);
			std::vector<std::vector<int>> groupInfo;
			for (int i = 0; i < datas.size(); ++i)
			{
				groupInfo.push_back(vector<int>());
				groupInfo.back().push_back(i);
			}
			sc.set_groupinfo(groupInfo);
			sc.set_folder(regDebug.get_property("ContinuousRegistration::redofast::dumpPath"));

			rts1.clear();
			for (int i = 0; i < m_finder->frame_size(); ++i)
			{
				auto rt = lrts[i];
				for (int row = 0; row < 3; row++)
					for (int col = 0; col < 3; ++col)
					{
						rts1.push_back(rt.get_rotation()(row, col));
					}
				for (int row = 0; row < 3; row++)
					rts1.push_back(rt.get_translation()[row]);
			}
			sc.set_rts_delta(rts1);
			sc.write_corrpoint();
		}
		timer();
	}

	void RegContinousWithKeyframeWorker::fast_aligin_f(const std::vector<RegContinuousS::DataCap2>& data, std::vector<RigidMatrix>& rts, const std::vector<RigidMatrix>& rtsBackups, std::vector<bool>& isDel, FinderForRangeImage::ImageExtraInfo* extraInfo,
		bool isIntraoral)
	{
		RegistrationObject siliece;
		siliece.set_silience(true);
		siliece.set_use_tbb(false);
		while (isDel.size() != data.size())
			isDel.push_back(false);
		std::vector<RigidMatrix> rtsBackup = rts;

		if (regDebug.get_property_b("ContinuousRegistration::redofast"))
		{
			// 精简版：不支持标志点，useRefPoint=false, useRefPointNoId=false, useCloud=true
			FinderForRangeImage finder(nullptr, false, false, true);
			std::vector<const RangeImage*> datas;
			for (auto& t : data)
				datas.push_back(t.data);
			// 精简版：不支持标志点，使用空的 refPointsNoID
			std::vector<std::vector<Eigen::Vector3d>> refPointsNoID;  // 空向量，不使用标志点
			FinderForRangeImage::Option opt;
			std::vector<RigidMatrix> rtTmp = rts;
			while (rtTmp.size() < datas.size())
				rtTmp.push_back(RigidMatrix());
			finder.set_data(datas, refPointsNoID, nullptr, rtTmp, opt);
			Scnene sc;
			std::string folder = regDebug.get_property("ContinuousRegistration::redofast::dumpPath");
			sc.reset_folder(folder);
			sc.set_folder(folder);
			sc.set_cloud(&finder);
			sc.write_cloud();
		}

		for (int i = rts.size(); i < data.size(); ++i)
		{
			auto& d = data[i];
			if (isDel[d.correspondingId])
			{
				isDel[i] = true;
				rts.push_back(RigidMatrix());
				continue;
			}
			auto rt0 = rts[d.correspondingId];
			if (d.correspondingId < rtsBackups.size())
			{
				auto inv = inverse(rtsBackups[d.correspondingId]);
				rt0 = rt0 * inv;
			}
			if (!data[d.correspondingId].data)
				continue;

			//帧帧拼接
			std::vector<const RangeImage*> datas;
			auto backup = rts[d.correspondingId];
			datas.push_back(data[d.correspondingId].data);
			datas.push_back(data[d.currentId].data);
			// 精简版：不支持标志点，使用空的 refPointsNoID
			std::vector<std::vector<Eigen::Vector3d>> refPointsNoID;  // 空向量，不使用标志点
			FinderForRangeImage::Option opt;
			opt.refineRt = true;
			std::vector<RigidMatrix> drt;
			drt.push_back(rts[d.correspondingId]);
			drt.push_back(rt0);
			// 精简版：不支持标志点，useRefPoint=false, useRefPointNoId=false, useCloud=true
			FinderForRangeImage finder(&siliece, false, false, true);
			finder.set_data(datas, refPointsNoID, nullptr, drt, opt);

			DefaultGrouper::Option optG;
			optG.supportMultiRegion = true;
			DefaultGrouper grouper(&finder, optG, &siliece);

			std::set<CorrPointType> types;
			types.insert(CorrPointType(CorrPointClass_e::CLASS_CLOUD, CorrPointErrorType_e::TYPE_NORMAL_DIS));
			DefaultRunningPairs pairs(2, types, &siliece);

			NullGroupCut cut(&siliece);

			SparseSolver solver(&siliece);

			DefaultIConverge con(1.0e-5, 5, &siliece);

			ElementBasedRegistration::Option optR;
			if (isIntraoral)
			{
				optR.useLenWeight = true;
				optR.lenThre = 0.01;
			}
			optR.boost = false;
			ElementBasedRegistration gen(optR, &siliece);

			double err = 0;

			RegProcessCallBack s;
			s.set_callback([](int)->int
			{
				return 0;
			});

			auto ret = RegistrationHelper::exec(&gen, &grouper, &finder, &pairs, &cut, &solver, &con,
				RegistrationHelper::ExecOption(2.0, 2.0, &s, &siliece),
				&err);
		if (ret != 0)
		{
			//LogInfo("ret is %i\n", ret);
		}

			rts.push_back(drt[1]);
		}


		if (regDebug.get_property_b("ContinuousRegistration::redofast"))
		{
			// 精简版：不支持标志点，useRefPoint=false, useRefPointNoId=false, useCloud=true
			FinderForRangeImage finder(nullptr, false, false, true);
			std::vector<const RangeImage*> datas;
			for (auto& t : data)
				datas.push_back(t.data);
			// 精简版：不支持标志点，使用空的 refPointsNoID
			std::vector<std::vector<Eigen::Vector3d>> refPointsNoID;  // 空向量，不使用标志点
			FinderForRangeImage::Option opt;

			while (rtsBackup.size() < datas.size())
				rtsBackup.push_back(RigidMatrix());
			finder.set_data(datas, refPointsNoID, nullptr, rtsBackup, opt);

			auto m_finder = &finder;
			std::vector<float> rts1;
			for (int i = 0; i < m_finder->frame_size(); ++i)
			{
				auto rt = m_finder->get_delta_rt(i);
				for (int row = 0; row < 3; row++)
					for (int col = 0; col < 3; ++col)
					{
						rts1.push_back(rt.get_rotation()(row, col));
					}
				for (int row = 0; row < 3; row++)
					rts1.push_back(rt.get_translation()[row]);
			}

			Scnene sc;
			sc.set_id(0);
			sc.set_rts_init(rts1);
			std::vector<std::vector<int>> groupInfo;
			for (int i = 0; i < datas.size(); ++i)
			{
				groupInfo.push_back(vector<int>());
				groupInfo.back().push_back(i);
			}
			sc.set_groupinfo(groupInfo);
			sc.set_folder(regDebug.get_property("ContinuousRegistration::redofast::dumpPath"));

			rts1.clear();
			for (int i = 0; i < m_finder->frame_size(); ++i)
			{
				auto rt = rts[i];
				for (int row = 0; row < 3; row++)
					for (int col = 0; col < 3; ++col)
					{
						rts1.push_back(rt.get_rotation()(row, col));
					}
				for (int row = 0; row < 3; row++)
					rts1.push_back(rt.get_translation()[row]);
			}
			sc.set_rts_delta(rts1);
			sc.write_corrpoint();
		}

	}

	void RegContinousWithKeyframeWorker::func(RegContinousWithKeyframeWorker* worker)
	{
		while (true)
		{
			// LogInfo("RegWorker func loop...");
			//
			worker->m_requestMutex.lock();
			if (worker->m_requestStop)
			{
				worker->m_requestMutex.unlock();
				cout << "RegWorker exit";
				break;
			}
			bool paused = worker->m_requestPause;
			worker->m_requestMutex.unlock();

			if (paused) {
				this_thread::sleep_for(std::chrono::milliseconds(50));
				continue;
			}
			//
			worker->deal_next();
			//

			this_thread::sleep_for(std::chrono::milliseconds(1));
		}
	}


	RetVal RegContinousWithKeyframeWorker::FastRegObject::fast_reg(
		const std::vector<const RangeImage*>& datas,
		std::vector<RigidMatrix>& deltaRTs,
		const std::vector<RigidMatrix>& lastDeltaRts,
		const std::vector<int>& correspondingId,
		bool parallel)
	{
		CQueryPerformance q;
		deltaRTs.assign(datas.size(), RigidMatrix());
		if (datas.size() <= 0)
			return RetVal_ILLEGAL_INPUT;
		if (lastDeltaRts.size() < frame_size())
			return RetVal_ILLEGAL_INPUT;
		if (datas.size() != correspondingId.size())
			return RetVal_ILLEGAL_INPUT;
		auto t1 = q.microsecond(true) / 1000.0;
		
		auto lastSize = rawImgs.size();
		std::vector<const RangeImage*> d;
		for (auto& t : rawImgs)
			d.push_back(t.get());

		for (auto& t : datas)
			if (t->get_vCoords().size() > 20)
			{
				d.push_back(t);
				rawImgs.push_back(std::shared_ptr<RangeImage>(new RangeImage(*t)));
			}else{
				d.push_back(nullptr);
				rawImgs.push_back(nullptr);
			}
		for (auto& t : correspondingId)
			corrs.push_back(t);
		auto c = corrs;

		auto t2 = q.microsecond(true) / 1000.0;
		std::vector<RigidMatrix> tt;
		auto tmp = lastDeltaRts;
		if (parallel)
		{
			double _dummy_timingC = 0.0, _dummy_recvC = 0.0;
			for (auto& t : datas)
				ext.add_frame(nullptr, _dummy_timingC, _dummy_recvC);
			auto body = [&](uint64_t s, uint64_t e) ->void
			{
				for (size_t i = s; i != e; ++i)
				{
					ext.update_frame(i + lastSize, datas[i], _dummy_timingC, _dummy_recvC);
				}
			};
			RegistrationHelper::tbb_run(0, datas.size(), body);
		}
		else
		{
			double _dummy_timingD = 0.0, _dummy_recvD = 0.0;
			for (auto& t : datas)
				if (t->get_vCoords().size() > 0)
					ext.add_frame(t, _dummy_timingD, _dummy_recvD);
		}
		auto t3 = q.microsecond(true) / 1000.0;
			
		std::vector<bool> newDel;

		auto p1 = _fixFrames;
		auto p2 = _fixEx;
		std::vector<const RangeImage*> d1;
		FinderForRangeImage::ImageExtraInfo d2(4);
		if (!p1)
			p1 = &d1;
		if (!p2)
			p2 = &d2;
		auto t4 = q.microsecond(true) / 1000.0;
		auto ret = RegContinousWithKeyframeWorker::fast_reg_imp(d, ext, tt, c,
			_keyFrame, ext.simpleRate, true, tmp, _lastRt, _isDel, newDel, true, parallel,
			*p1, *p2
		);
		_isDel = newDel;
		auto t5 = q.microsecond(true) / 1000.0;
		std::stringstream ss;
		ss << t1 << "," << t2 << "," << t3 << "," << t4 << "," << t5;
		//LogInfo("%s", ss.str().c_str());
		//_keyFrame 无须更新

		deltaRTs.clear();
		for (int i = lastSize; i < tt.size(); ++i)
			deltaRTs.push_back(tt[i]);
		return RetVal_OK;
	}

	int RegContinousWithKeyframeWorker::FastRegObject::frame_size()
	{
		return rawImgs.size();
	}

