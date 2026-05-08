#include "RegistrationHelper.h"
#include "commonTool.h"
#include <float.h>
#include <math.h>
#include <thread>
#include <chrono>
#include <globalCallBack.h>


#include "Parallel.h"
#include "DebugHelper.h"
#include "Converge/DefaultConverge.h"
#include "Groupers/DefaultGrouper.h"
#include "RunningPairs/DefaultRunningPairs.h"
#include "GroupCuts/NullGroupCut.h"
#include "Registrations/ElementBasedRegistration.h"
#include "Solvers/SparseSolver.h"
#include "Finders/FinderBaseImp.h"

using namespace std;

namespace {
inline double elapsed_ms(const std::chrono::steady_clock::time_point& start)
{
	return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
}
}


static string to_string_d(double v)
{
	char buf[120];
	sprintf(buf, "%.10f", v);
	return buf;
}
#define LOCAL_MAX 32767

namespace RegistrationHelperCpp
{
	class FinderRtRemove : public RegistrationHelper::Deletable
	{
	public:
		FinderRtRemove(IFinder* finder)
		{
			m_finder = finder;
			for (int i = 0; i < finder->frame_size(); ++i)
			{
				m_rt.push_back(finder->get_delta_rt(i));
				finder->set_rt(i, RigidMatrix());
			}
			finder->init_corr_points();
		}
		~FinderRtRemove()
		{
			for (int i = 0; i < m_finder->frame_size(); ++i)
			{
				m_finder->set_rt(i, m_rt[i]);
			}
			m_finder->init_corr_points();
		}
		std::vector<RigidMatrix> m_rt;
		IFinder* m_finder;
	};
}

/// 计算采样点之间的平均距离
static int RangeData_compute_mean_distance(const RangeData& range, const Eigen::MatrixXi& mapInfo, double& meanDist, int sampleNum)
{
	if (range.get_vn() == 0) return 1;

	int temp = (int)(sampleNum*1.1);
	if (temp > range.get_vn()) temp = range.get_vn();

	std::vector<int> picked;
	int k = temp;
	int num = range.get_vn();
	picked.resize(k);
	for (size_t i = 0; i < k; ++i)
	{
		int i1 = rand() & LOCAL_MAX;
		int i2 = rand() & LOCAL_MAX;
		picked[i] = (i1*(LOCAL_MAX + 1) + i2) % num;
	}

	// 计算距离,横向和纵向都计算
	double  sumDis = 0.0;
	num = 0;

	for (int i = 0; i<picked.size(); i++)
	{
		if (range.get_cellFlag(picked[i]) == 0) continue;
		int u = range.get_vUV(picked[i]).u;
		int v = range.get_vUV(picked[i]).v;

		if (u >= mapInfo.rows() - 1 || v >= mapInfo.cols() - 1)
		{
			continue;
		}

		int id0 = mapInfo(u, v);
		int idU = mapInfo(u + 1, v);
		int idV = mapInfo(u, v + 1);

		if (id0 < 0 || idU < 0 || idV < 0)
		{
			continue;
		}

		double disU = (range.get_vCoord(idU) - range.get_vCoord(id0)).norm();
		double disV = (range.get_vCoord(idV) - range.get_vCoord(id0)).norm();
		sumDis += disU + disV;
		++num;
	}

	if (num == 0) return 1;
	meanDist = sumDis / (2 * num);
	return 0;
}
	RetVal RegistrationHelper::exec(IRegistration* matGen,
		IGrouper* grouper,
		IFinder* finder,
		IRunningPairs* pairs,
		IGroupCut* groupCut,
		IMatSolver* solver,
		IConverge* con,
		ExecOption opt,
		double* err)
	{
		RetVal ret = RetVal_OK;
		// check
		if (!matGen || !grouper || !finder || !pairs || !solver || !con || con->loop_times() < 1)
			return RetVal_FATAL_ERROR;
		if (opt.maxRadius <= 0)
			return RetVal_ILLEGAL_INPUT;
		if (opt.minRadius <= 0 || opt.minRadius > opt.maxRadius)
			opt.minRadius = opt.maxRadius;
		// 进度重置到0.0-1.0
		auto interrupt = opt.interrup;
		if (!interrupt) interrupt = []() {return false; };
		RegProcessCallBack callBack;
		if (opt.callBack)
			callBack.set_parent(opt.callBack, opt.callBack->current(), 1.0);
		RegistrationObject localLog;
		if (!opt.logObj)
		{
			opt.logObj = &localLog;
		}
		double _err, *_perr;
		if (err)
			_perr = err;
		else
			_perr = &_err;
		auto& error = *_perr;
		try
		{
			std::vector<Eigen::Vector3d> pos1;
			for (int i = 0; i < grouper->group_info().size(); ++i)
				pos1.push_back(grouper->centers()[i]);
			callBack.notify(0);
			if (matGen->reg_type_name() == std::string("ElementBasedRegistration"))
			{
				ElementBasedRegistration* _matGen = static_cast<ElementBasedRegistration*>(matGen);
				if (0 != _matGen->set_data(grouper, pairs, groupCut, finder, 0))                                           //??数据应该是在这里设置了
				{
					opt.logObj->log("set_data failed.");
					return RetVal_RUNNING_ERROR;
				}
			}
			matGen->dump_cloud();

			error = 0;				// 输出误差
			double lastError = 0;	// 最后一次error
			std::vector<std::vector<int>> regionsTmp;//buf
			if (!opt.pRegion)
				opt.pRegion = &regionsTmp;
			auto& regions = *opt.pRegion;
			string buf;				// 打印用
			cout << buf;
			auto iterTime = con->loop_times();
			con->reset();
			// 搜索半径逐渐缩小功能
			auto diff = (opt.maxRadius - opt.minRadius) / opt.decreaseTime;
			auto radius = opt.maxRadius + diff;
			bool printTime = false;
			int finishHit = 0;
			for (int i = 0; i < iterTime; ++i)
			{
				auto iterTimer = std::chrono::steady_clock::now();
				RegProcessCallBack sub;
				if (con->nearly_converge()) finishHit++;
				auto add = RegProcessCallBack::predict(i, iterTime, con->nearly_converge(), finishHit, callBack.current());
				sub.set_parent(&callBack, callBack.current(), callBack.current() + add);

				CQueryPerformance q;
				auto radiusUpdateTimer = std::chrono::steady_clock::now();
				radius = std::max(opt.minRadius, radius - diff);
				finder->update_search_radius(radius);
				double radiusUpdateMs = elapsed_ms(radiusUpdateTimer);
				auto initCorr1Timer = std::chrono::steady_clock::now();
				if (0 != finder->init_corr_points())                                //这里是找点
					return RetVal_RUNNING_ERROR;
				double initCorr1Ms = elapsed_ms(initCorr1Timer);
				if (interrupt()) return RetVal_CANCELLED;

				//找点、计算误差
				RegProcessCallBack sub21, sub22;
				sub21.set_parent(&sub, 0, 0.5);
				sub22.set_parent(&sub, 0.5, 1.0);
				matGen->set_process_callback(&sub21);
				double time0 = q.microsecond(true);
				if (0 != matGen->calculate_error(error))
				{
					opt.logObj->log("calculate_error failed.");
					return RetVal_RUNNING_ERROR;
				}
				if (interrupt()) return RetVal_CANCELLED;
				double calculateCost = q.microsecond(true);
				//求解矩阵
				matGen->set_process_callback(&sub22);
				auto solveTimer = std::chrono::steady_clock::now();
				if (0 != matGen->solve_once(error, solver, regions))
				{
					opt.logObj->log("solve_once failed.");
					if (regions.size() <= 1)
						return RetVal_RUNNING_ERROR;
					else
						return RetVal_MULTIPLY_REGIONS;
				}
				double solveMs = elapsed_ms(solveTimer);
				if (interrupt()) return RetVal_CANCELLED;
				double timeSolve = q.microsecond(true);
				matGen->set_process_callback(nullptr);
				if (timeSolve + calculateCost > 1e6 && i == 0)
				{
					printTime = true;
				}
				printTime = true;
				q.reset();
				buf = "iter " + to_string(i) + ": \t";
				buf += "error: " + to_string_d(error) + "\t";
				if (i > 0)
				{
					buf += "diff: " + to_string_d(error - lastError) + "\t";
				}
				lastError = error;
				if (printTime) buf += string("calculate cost ") + to_string(calculateCost / 1.0e6) + "s\t";
				if (printTime) buf += string("solve cost ") + to_string(timeSolve / 1.0e6) + "s\t";
				bool convergedNow = false;
				
				auto convergeTimer = std::chrono::steady_clock::now();
				convergedNow = con->is_converge(error);
				double convergeMs = elapsed_ms(convergeTimer);
				if (i == iterTime - 1 || convergedNow)
				{
					if (printTime && time0 > 1.0e4) buf += "init cost " + to_string_d(time0 / 1.0e6) + "s\t";
					LogInfo("[PERF] component=registration event=solver_iter iter={} radius={:.6f} radius_update_ms={} init_corr_1_ms={} calculate_ms={} solve_wall_ms={} solve_perf_ms={} converge_ms={} update_ms={} total_iter_ms={} converged={} finishHit={} regions={} error={:.9f}",
						i,
						radius,
						radiusUpdateMs,
						initCorr1Ms,
						calculateCost / 1000.0,
						solveMs,
						timeSolve / 1000.0,
						convergeMs,
						0.0,
						elapsed_ms(iterTimer),
						convergedNow,
						finishHit,
						static_cast<int>(regions.size()),
						error);
					opt.logObj->log(buf);
					break;
				}
				/*------------------ update -----------------*/
				//there is no need update at last time
				if (regions.size() > 1)                                                  //false
				{
					//update 之后可能会删组，需要重新获取region和group info
					if (!grouper->update_groups(regions))
					{
						opt.logObj->log("logic error in update_grounps.");
						return RetVal_RUNNING_ERROR;
					}
					regions.clear();
				}
				if (interrupt()) return RetVal_CANCELLED;
				auto initCorr2Timer = std::chrono::steady_clock::now();
				if (0 != finder->init_corr_points())
					return RetVal_RUNNING_ERROR;
				double initCorr2Ms = elapsed_ms(initCorr2Timer);
				if (interrupt()) return RetVal_CANCELLED;
				auto time00 = q.microsecond(true);
				if (printTime && time0 + time00 > 1.0e4) buf += "init cost " + to_string_d((time0 + time00) / 1.0e6) + "(" + to_string_d(time00 / 1.0e6) + ")s\t";
				auto pairsUpdateTimer = std::chrono::steady_clock::now();
				if (!pairs->update(finder, grouper))
				{
					opt.logObj->log("update failed.");
					return RetVal_RUNNING_ERROR;//RT变化后，运行对可能发生改变
				}
				double pairsUpdateMs = elapsed_ms(pairsUpdateTimer);
				if (interrupt()) return RetVal_CANCELLED;
				double time2 = q.microsecond();
				if (printTime) buf += string("update cost ") + to_string(time2 / 1.0e6) + "s\t";
				LogInfo("[PERF] component=registration event=solver_iter iter={} radius={:.6f} radius_update_ms={} init_corr_1_ms={} calculate_ms={} solve_wall_ms={} solve_perf_ms={} converge_ms={} init_corr_2_ms={} pairs_update_ms={} update_perf_ms={} total_iter_ms={} converged={} finishHit={} regions={} error={:.9f}",
					i,
					radius,
					radiusUpdateMs,
					initCorr1Ms,
					calculateCost / 1000.0,
					solveMs,
					timeSolve / 1000.0,
					convergeMs,
					initCorr2Ms,
					pairsUpdateMs,
					time2 / 1000.0,
					elapsed_ms(iterTimer),
					convergedNow,
					finishHit,
					static_cast<int>(regions.size()),
					error);
				opt.logObj->log(buf);
				/*------------------ update end -----------------*/
			}
			if (regions.size() > 1)
			{
				opt.logObj->log(to_string(regions.size()) + " regions.");
			}
			callBack.notify(1.0);

			std::vector<Eigen::Vector3d> pos2;
			for (int i = 0; i < grouper->group_info().size(); ++i)
				pos2.push_back(grouper->centers()[i]);
			//from pos2 -> pos1, calculate a rt
			if(opt.reduceGlobalSift){
				bool status;
				double pv;
				auto posRt = RegistrationHelper::point_to_matrix(pos2, pos1, status, RigidMatrix(), 5, &pv);
				if (pv >= opt.maxRadius)
					posRt = RigidMatrix();
				for (auto& fs : grouper->group_info())
					for (auto& f : fs)
						finder->update_delta_rt(f, posRt);
			}
		}
		catch (RetVal r)
		{
			return r;
		}
		catch (...)
		{
			return RetVal_FATAL_ERROR;
		}
		if (interrupt()) return RetVal_CANCELLED;

		return ret;
	}

	int RegistrationHelper::tbb_run(uint64_t start, uint64_t end, std::function<void(uint64_t, uint64_t)> func, int k)
	{
		// zhou_Dev_260226: 将原产生死锁的多线程改成现代 C++11 并发逻辑↓
		if (start >= end) return 0;

		// 1. 获取硬件支持的并发核心数（如果没指定 k）
		int num = k > 0 ? k : std::thread::hardware_concurrency();
		if (num <= 0) num = 1;
		
		// 2. 避免线程数多于任务数
		uint64_t total = end - start;
		if (total < num) num = total;

		// 3. 计算每个线程需处理的任务步长
		std::vector<std::thread> threads;
		uint64_t step = total / num;
		uint64_t rem = total % num;

		// 4. 划分任务区间并启动子线程并发处理
		uint64_t cur = start;
		for (int i = 0; i < num; ++i) {
			uint64_t next = cur + step + (i < rem ? 1 : 0);
			threads.emplace_back(func, cur, next);
			cur = next;
		}

		// 5. Join: 主线程阻塞等待所有子线程汇合，确保不会发生提前返回问题
		for (auto& t : threads) {
			if (t.joinable()) t.join();
		}

		return 0;
	}

	unsigned int RegistrationHelper::gen_seed(uint64_t input)
	{
		std::hash<uint64_t> ihash;
		auto h = ihash(input);
		unsigned int seed = h % (1U << 31);
		return seed;
	}


	/// 计算采样点之间的平均距离
	static int RangeData_compute_mean_distance(const RangeImage& range, const Eigen::MatrixXi& mapInfo, double& meanDist, int sampleNum)
	{
		if (range.get_vn() == 0) return 1;

		int temp = (int)(sampleNum*1.1);
		if (temp > range.get_vn()) temp = range.get_vn();

		std::vector<int> picked;
		int k = temp;
		int num = range.get_vn();
		picked.resize(k);
		for (size_t i = 0; i < k; ++i)
		{
			int i1 = rand() & LOCAL_MAX;
			int i2 = rand() & LOCAL_MAX;
			picked[i] = (i1*(LOCAL_MAX + 1) + i2) % num;
		}

		// 计算距离,横向和纵向都计算
		double  sumDis = 0.0;
		num = 0;

		for (int i = 0; i<picked.size(); i++)
		{
			int u = range.get_vUV(picked[i]).u;
			int v = range.get_vUV(picked[i]).v;

			if (u >= mapInfo.rows() - 1 || v >= mapInfo.cols() - 1)
			{
				continue;
			}

			int id0 = mapInfo(u, v);
			int idU = mapInfo(u + 1, v);
			int idV = mapInfo(u, v + 1);

			if (id0 < 0 || idU < 0 || idV < 0)
			{
				continue;
			}

			double disU = (range.get_vCoord(idU) - range.get_vCoord(id0)).norm();
			double disV = (range.get_vCoord(idV) - range.get_vCoord(id0)).norm();
			sumDis += disU + disV;
			++num;
		}

		if (num == 0) return 1;
		meanDist = sumDis / (2 * num);
		return 0;
	}

	/// 计算模型点距平均值
	float RegistrationHelper::calc_models_average_distance(const std::vector<const RangeImage *>& rangeModels, const std::vector<const Eigen::MatrixXi*>& maps)
	{
		float avergeDis = 0.0f;
		if (rangeModels.empty())
		{
			return avergeDis;
		}

		// 计算点间距，使用的采样数量, 最多5个模型
		const int MaxCount = 5;
		int     modelCount = int(rangeModels.size());
		int     sampleCount = 1000;
		int     validModel = 0;
		double  sumDistance = 0.0;

		uint64_t feature = 0;
		for (auto& t : rangeModels)
			if (t)
				feature += t->get_vn();
		srand(RegistrationHelper::gen_seed(feature));
		for (int i = 0; i<modelCount && validModel<MaxCount; i++)
		{
			if (!rangeModels[i])
				continue;
			auto& map = *maps[i];
			double dis = 0.0;
			if (0 == RangeData_compute_mean_distance(*(rangeModels[i]), map, dis, sampleCount))
			{
				sumDistance += dis;
				validModel++;
			}
		}
		if (validModel >= 1)
			avergeDis = (float)(sumDistance / validModel);
		return avergeDis;
	}

	RigidMatrix RegistrationHelper::point_to_matrix(
		const std::vector<Eigen::Vector3d>& p1s, const std::vector<Eigen::Vector3d>& r1s,
		bool & status, RigidMatrix initPos, int num, double * pV)
	{
		status = false;
		if (p1s.size() < 3 || p1s.size() != r1s.size())
			return initPos;
		RigidMatrix mat = initPos;
		for (int round = 0; round < num; ++round)
		{
			Eigen::MatrixXd P;
			P.resize(p1s.size() * 3, 6);
			P.setZero();
			Eigen::VectorXd dP;
			dP.resize(p1s.size() * 3);
			for (int i = 0; i < p1s.size(); ++i)
			{
				Eigen::Vector3d p1 = mat * p1s[i];
				P(i * 3, 1) = p1[2];
				P(i * 3, 2) = -p1[1];
				P(i * 3 + 1, 0) = -p1[2];
				P(i * 3 + 1, 2) = p1[0];
				P(i * 3 + 2, 0) = p1[1];
				P(i * 3 + 2, 1) = -p1[0];
				P.block(i * 3, 3, 3, 3).setIdentity();
				for (int j = 0; j < 3; ++j)
					dP[i * 3 + j] = p1[j] - r1s[i][j];
			}
			Eigen::MatrixXd A = P.transpose() * P;
			Eigen::VectorXd B = -P.transpose() * dP;
			Eigen::VectorXd X = A.inverse() * B;
			RigidMatrix tmat;
			auto& t = tmat.get_translation();
			for (int i = 0; i < 3; ++i)
				t[i] = X[i + 3];
			Eigen::Matrix3d m1, m2, m3;
			m1.setZero();
			m1(0, 0) = 1;
			m1(1, 1) = m1(2, 2) = std::cos(X[0]);
			m1(1, 2) = m1(2, 1) = std::sin(X[0]);
			m1(1, 2) *= -1.0;
			m2.setZero();
			m2(1, 1) = 1;
			m2(0, 0) = m2(2, 2) = std::cos(X[1]);
			m2(0, 2) = m2(2, 0) = std::sin(X[1]);
			m2(2, 0) *= -1.0;
			m3.setZero();
			m3(2, 2) = 1;
			m3(0, 0) = m3(1, 1) = std::cos(X[2]);
			m3(0, 1) = m3(1, 0) = std::sin(X[2]);
			m3(0, 1) *= -1.0;
			tmat.get_rotation() = m1 * m2 * m3;

			mat = tmat * mat;
		}
		status = true;
		if (pV)
			*pV = 0;
		for (int i = 0; i < p1s.size(); ++i)
		{
			Eigen::Vector3d diff = mat * p1s[i] - r1s[i];
			auto norm = diff.norm();
			if (pV)
				*pV += norm;
			if (norm > 1.0)
			{
				status = false;
			}
		}
		if (pV)
			*pV /= p1s.size() + 1.0e-7;

		return mat;
	}

	std::shared_ptr<RegistrationHelper::Deletable> RegistrationHelper::remove_finder_delta_rt(IFinder* finder)
	{
		return std::shared_ptr<RegistrationHelper::Deletable>(new RegistrationHelperCpp::FinderRtRemove(finder));
	}
