#include "RegistrationHelper_精简版.h"
#include <globalDef.h>
#include <commonTool.h>
#include <float.h>
#include <math.h>
#include <thread>
#include <common/test/globalCallBack.h>

#include "Parallel.h"
#include "Component/DebugHelper.h"
#include "Converge/DefaultConverge.h"
#include "Groupers/DefaultGrouper.h"
#include "RunningPairs/DefaultRunningPairs.h"
#include "GroupCuts/NullGroupCut.h"
#include "Registrations/ElementBasedRegistration.h"
#include "Solvers/SparseSolver.h"
#include "Finders/FinderBaseImp.h"

using namespace std;

static string to_string_d(double v)
{
	char buf[120];
	sprintf(buf, "%.10f", v);
	return buf;
}
	// ========== 必须保留：exec() 核心配准流程 ==========
	// ContinuousReg 中多处调用（第1798, 2155, 2324, 2757, 2973行）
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
				if (0 != _matGen->set_data(grouper, pairs, groupCut, finder, 0))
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
				RegProcessCallBack sub;
				if (con->nearly_converge()) finishHit++;
				auto add = RegProcessCallBack::predict(i, iterTime, con->nearly_converge(), finishHit, callBack.current());
				sub.set_parent(&callBack, callBack.current(), callBack.current() + add);

				CQueryPerformance q;
				radius = std::max(opt.minRadius, radius - diff);
				finder->update_search_radius(radius);
				if (0 != finder->init_corr_points())
					return RetVal_RUNNING_ERROR;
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
				if (0 != matGen->solve_once(error, solver, regions))
				{
					opt.logObj->log("solve_once failed.");
					if (regions.size() <= 1)
						return RetVal_RUNNING_ERROR;
					else
						return RetVal_MULTIPLY_REGIONS;
				}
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
				
				if (i == iterTime - 1 || con->is_converge(error))
				{
					if (printTime && time0 > 1.0e4) buf += "init cost " + to_string_d(time0 / 1.0e6) + "s\t";
					opt.logObj->log(buf);
					break;
				}
				/*------------------ update -----------------*/
				//there is no need update at last time
				if (regions.size() > 1)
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
				if (0 != finder->init_corr_points())
					return RetVal_RUNNING_ERROR;
				if (interrupt()) return RetVal_CANCELLED;
				auto time00 = q.microsecond(true);
				if (printTime && time0 + time00 > 1.0e4) buf += "init cost " + to_string_d((time0 + time00) / 1.0e6) + "(" + to_string_d(time00 / 1.0e6) + ")s\t";
				if (!pairs->update(finder, grouper))
				{
					opt.logObj->log("update failed.");
					return RetVal_RUNNING_ERROR;//RT变化后，运行对可能发生改变
				}
				if (interrupt()) return RetVal_CANCELLED;
				double time2 = q.microsecond();
				if (printTime) buf += string("update cost ") + to_string(time2 / 1.0e6) + "s\t";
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
			// ========== 注意：reduceGlobalSift 功能 ==========
			// ContinuousReg 中可能使用 reduceShift（第2325行），对应 reduceGlobalSift
			// 如果使用，需要保留 point_to_matrix()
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

	// ========== 必须保留：tbb_run() 并行执行工具 ==========
	extern int parallelCoreNumForRegistration;
	int RegistrationHelper::default_thread_num()
	{
		auto d1= (int)std::thread::hardware_concurrency() - 2;
#ifdef IOS
		d1 += 2;
#endif
		d1 = std::max(d1, 1);
		auto num = 1;
		if (parallelCoreNumForRegistration >= 0)
		{
			num = parallelCoreNumForRegistration;
			if (num == 0)
				num = d1;
		}
		else
			num = d1;
		return num;
	}
	int RegistrationHelper::tbb_run(uint64_t start, uint64_t end, std::function<void(uint64_t, uint64_t)> func, int k)
	{
		int num = default_thread_num();
		if (k > 0)
			num = k;

		Parallel parallel(num);
		parallel.process(func, start, end);
		
		return 0;
	}
	
	int RegistrationHelper::tbb_run_with_buf(uint64_t start, uint64_t end, std::function<void(uint64_t, uint64_t, int)> func, int k)
	{
		int num = default_thread_num();
		if (k > 0)
			num = k;

		Parallel parallel(num);
		parallel.process_with_buffer_id(func, start, end);

		return 0;
	}

	int RegistrationHelper::tbb_run(int dim, uint64_t start, uint64_t end, std::function<void(uint64_t, uint64_t)> func, int k)
	{
		int num = default_thread_num();
		if (k > 0)
			num = k;
		if (dim <= 1)
			num = 1, dim = 1;

		Parallel parallel(num);
		parallel.process(func, start, end, dim);
		
		return 0;
	}

	// ========== 内部使用：gen_seed() ==========
	// 虽然当前 exec() 中未直接使用，但保留以防未来需要
	unsigned int RegistrationHelper::gen_seed(uint64_t input)
	{
		std::hash<uint64_t> ihash;
		auto h = ihash(input);
		unsigned int seed = h % (1 << 31);
		return seed;
	}

	// ========== 内部使用：point_to_matrix() ==========
	// 只在 exec() 内部使用（reduceGlobalSift 功能）
	// ContinuousReg 中可能使用 reduceShift（第2325行），对应 reduceGlobalSift
	// 如果确认不使用 reduceGlobalSift，可以删除此函数和 exec() 中的相关代码
	RigidMatrix RegistrationHelper::point_to_matrix(
		const VectorRef<Eigen::Vector3d> p1s, 
		const VectorRef<Eigen::Vector3d> r1s,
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

	// ========== 必须保留：calc_models_average_distance() ==========
	// 虽然不在 ContinuousReg 中直接调用，但被 FinderForRangeImage 使用
	// FinderForRangeImage::init() 中调用（第733行），用于计算 m_meanDis 和 m_meanThre
	// m_meanThre 用于找对应点时的距离阈值判断（第1032行）
	// 
	// 注意：需要保留 RangeData_compute_mean_distance() 辅助函数（RangeImage 版本）
	#define LOCAL_MAX 32767
	/// 计算采样点之间的平均距离（RangeImage 版本）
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

	/// 计算模型点距平均值（RangeImage 版本）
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

	// ========== 已删除的功能 ==========
	// 以下功能 ContinuousReg 未使用，已删除：
	// - convert_range_data_to_images() - RangeData 转 3DImage
	// - create_finder_for_rangedata() - 创建 RangeData Finder
	// - corr_point_of_ref_without_id() - 参考点对应点查找
	// - dump_rt_to_vec() - 调试用 RT 转 vector
	// - calc_models_average_distance() 的 AlignedCloud 版本 - 未使用
	// - remove_finder_delta_rt() - 移除 Finder delta RT
	// - simple_pair_ref_reg() - 简单配对配准
	// - simple_pair_ref_reg_ordered() - 有序简单配对配准
	// - FinderRtRemove 类 - 只在 remove_finder_delta_rt 中使用
	// - simple_pair_ref_regFinder 类 - 只在 simple_pair_ref_reg 中使用
	// - convert_models_to_images() - 只在 convert_range_data_to_images 中使用
	// - RangeData_compute_mean_distance() 的 AlignedCloud 版本 - 未使用
