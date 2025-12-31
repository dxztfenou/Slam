/***************************************************
 * 定义些常用的功能函数 - 实现文件
 ***************************************************/

#include "commonTool.h"
#include <random>
#include <algorithm>
#include <numeric>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <cmath>
#include <cstring>
#include <set>
#include "Log.h"
#ifdef _WIN32
#include <codecvt>
#include <locale>
#include <io.h>
#else
#include <sys/time.h>
#include <unistd.h>
#endif

#ifdef _OPENMP
#include <omp.h>
#endif

#ifdef USE_TBB
#include <tbb/task_scheduler_init.h>
#endif



	// ============================================================================
	// 随机数生成相关
	// ============================================================================

	// 随机数引擎实现类
	class SimpleEngine : public RandEngine::IEngine
	{
	private:
		std::mt19937 gen;
		std::uniform_real_distribution<double> dis;

	public:
		SimpleEngine(int seed) : gen(seed), dis(0.0, 1.0) {}
		
		double next() override
		{
			return dis(gen);
		}
	};

	class NormalEngine : public RandEngine::IEngine
	{
	private:
		std::mt19937 gen;
		std::normal_distribution<double> dis;

	public:
		NormalEngine(int seed, double mean, double sigma) 
			: gen(seed), dis(mean, sigma) {}
		
		double next() override
		{
			return dis(gen);
		}
	};

	RandEngine::RandEngine(int seed)
	{
		_engine = std::make_shared<SimpleEngine>(seed);
	}

	RandEngine::RandEngine(int seed, double _Mean0, double _Sigma0)
	{
		_engine = std::make_shared<NormalEngine>(seed, _Mean0, _Sigma0);
	}

	int RandEngine::next()
	{
		return static_cast<int>(_engine->next());
	}

	double RandEngine::next_d()
	{
		return _engine->next();
	}

	// 获取范围内的随机数（不设置srand）
	int range_rand_i(int iMin, int iMax)
	{
		static std::random_device rd;
		static std::mt19937 gen(rd());
		std::uniform_int_distribution<int> dis(iMin, iMax);
		return dis(gen);
	}

	// 在0到num-1中选择k个数，k相对于num比较大
	void randomly_select_more(int num, int k, std::vector<int>& picked)
	{
		picked.clear();
		if (k <= 0 || num <= 0 || k > num)
		{
			return;
		}

		std::vector<int> indices(num);
		std::iota(indices.begin(), indices.end(), 0);
		
		std::random_device rd;
		std::mt19937 gen(rd());
		std::shuffle(indices.begin(), indices.end(), gen);
		
		picked.assign(indices.begin(), indices.begin() + k);
	}

	// 在0到num-1中选择k个数，k相对于num比较小
	void randomly_select_less(int num, int k, std::vector<int>& picked)
	{
		picked.clear();
		if (k <= 0 || num <= 0 || k > num)
		{
			return;
		}

		std::random_device rd;
		std::mt19937 gen(rd());
		std::uniform_int_distribution<int> dis(0, num - 1);
		
		std::set<int> selected;
		while (selected.size() < static_cast<size_t>(k))
		{
			selected.insert(dis(gen));
		}
		
		picked.assign(selected.begin(), selected.end());
	}

	// 在0到num-1中选择k个数，可以有重复
	void multi_randomly_select(int num, int k, std::vector<int>& picked)
	{
		picked.clear();
		if (k <= 0 || num <= 0)
		{
			return;
		}

		std::random_device rd;
		std::mt19937 gen(rd());
		std::uniform_int_distribution<int> dis(0, num - 1);
		
		picked.resize(k);
		for (int i = 0; i < k; ++i)
		{
			picked[i] = dis(gen);
		}
	}

	// 在0到num-1中选择k个数，k相对于num比较大，没有srand
	void randomly_select_more_no_srand(int num, int k, std::vector<int>& picked)
	{
		picked.clear();
		if (k <= 0 || num <= 0 || k > num)
		{
			return;
		}

		std::vector<int> indices(num);
		std::iota(indices.begin(), indices.end(), 0);
		
		static std::random_device rd;
		static std::mt19937 gen(rd());
		std::shuffle(indices.begin(), indices.end(), gen);
		
		picked.assign(indices.begin(), indices.begin() + k);
	}

	// 生成随机顺序
	std::vector<int> gen_random_order(RandEngine& engine, int sz)
	{
		std::vector<int> result(sz);
		std::iota(result.begin(), result.end(), 0);
		
		// 使用Fisher-Yates洗牌算法
		for (int i = sz - 1; i > 0; --i)
		{
			int j = static_cast<int>(engine.next_d() * (i + 1));
			std::swap(result[i], result[j]);
		}
		
		return result;
	}

	// ============================================================================
	// 时间相关函数
	// ============================================================================

	unsigned long long microseconds_since_epoch()
	{
		auto now = std::chrono::system_clock::now().time_since_epoch();
		return std::chrono::duration_cast<std::chrono::microseconds>(now).count();
	}

	// CQueryPerformance 类实现
	CQueryPerformance::CQueryPerformance()
	{
		reset();
	}

	void CQueryPerformance::reset()
	{
		current = std::chrono::high_resolution_clock::now();
		_lastTime = 0;
	}

	long long CQueryPerformance::microsecond()
	{
		auto now = std::chrono::high_resolution_clock::now();
		auto duration = std::chrono::duration_cast<std::chrono::microseconds>(now - current);
		_lastTime = duration.count();
		return _lastTime;
	}

	long long CQueryPerformance::microsecond(bool reset)
	{
		long long result = microsecond();
		if (reset)
		{
			this->reset();
		}
		return result;
	}

	void CQueryPerformance::print_spend_time(const char *info)
	{
		long long time = microsecond();
		LogInfo("%s spend time: %lld microseconds (%.3f ms)\n", 
			info ? info : "", time, time / 1000.0);
	}

	// 全局时间统计变量
	static CQueryPerformance g_timeCounter;

	void count_time_begin()
	{
		g_timeCounter.reset();
	}

	void count_time_end(const std::string& costName)
	{
		long long time = g_timeCounter.microsecond();
		LogInfo("%s spend time: %lld microseconds (%.3f ms)\n", 
			costName.c_str(), time, time / 1000.0);
	}

	void count_time_end(const std::string& costName, float& timeCost)
	{
		long long time = g_timeCounter.microsecond();
		timeCost = static_cast<float>(time) / 1000.0f; // 转换为毫秒
		LogInfo("%s spend time: %lld microseconds (%.3f ms)\n", 
			costName.c_str(), time, timeCost);
	}

	void count_time_end_wm(const std::string& costName)
	{
		count_time_end(costName);
	}

	void count_time_end_wm(float& timeCount)
	{
		long long time = g_timeCounter.microsecond();
		timeCount = static_cast<float>(time) / 1000.0f;
	}

	void count_time_end_wm(const std::string& costName, float& timeCost)
	{
		count_time_end(costName, timeCost);
	}

	// ============================================================================
	// 全局变量
	// ============================================================================

	bool g_useOpenmpParallel = true;
	// ============================================================================
	// 线程相关函数
	// ============================================================================

	void set_omp_num_threads(const int numThreads)
	{
#ifdef _OPENMP
		if (numThreads > 0)
		{
			omp_set_num_threads(numThreads);
		}
		else
		{
			omp_set_num_threads(omp_get_num_procs());
		}
#endif
	}

	int get_omp_num_procs()
	{
#ifdef _OPENMP
		return omp_get_num_procs();
#else
		return std::thread::hardware_concurrency();
#endif
	}

	int get_omp_max_num_threads()
	{
#ifdef _OPENMP
		return omp_get_max_threads();
#else
		return std::thread::hardware_concurrency();
#endif
	}

	void set_tbb_num_threads(const int numThreads)
	{
#ifdef USE_TBB
		static tbb::task_scheduler_init* init = nullptr;
		if (init)
		{
			delete init;
		}
		if (numThreads > 0)
		{
			init = new tbb::task_scheduler_init(numThreads);
		}
		else
		{
			init = new tbb::task_scheduler_init();
		}
#endif
	}

