/***************************************************
 * 定义些常用的功能函数
 ***************************************************/

#ifndef ALGORITHM_COMMON_TOOL_H
#define ALGORITHM_COMMON_TOOL_H

#include <sstream>
//#include <sys/timeb.h>
//#include "ctime"
#ifdef _WIN32
	//#define NOGDI
	#include <windows.h>
	#include <psapi.h>
#endif
#include <vector>
#include <chrono>
#include <thread>
#include <iostream>
#include "Traits.h"
#include <atomic>
#include <memory>


#ifdef min
#undef min
#endif

#ifdef max
#undef max
#endif

#ifndef _OPENMP
#define omp_get_num_procs() 1
#define omp_get_max_threads() 1
#define omp_get_thread_num() 0
inline void omp_set_num_threads(int numThreads) {}
#define omp_get_num_threads() 1
#endif

	///得到系统时间，返回的是以毫秒为单位的整数
	inline long long get_system_time()
	{
		auto now = std::chrono::system_clock::now().time_since_epoch();
		return std::chrono::duration_cast<std::chrono::milliseconds>(now).count();
		//timeb t;
		//ftime(&t);
		//return 1000*t.time + t.millitm;
	}


	///在0到num-1中选择k个数。k相对于num是比较大的
	void randomly_select_more(int num, int k, std::vector<int>& picked);
	///在0到num-1中选择k个数。k相对于num是比较小的
	void randomly_select_less(int num, int k, std::vector<int>& picked);
	///在0到num-1中选择k个数。k个数中可以有重复的。
	void multi_randomly_select(int num, int k, std::vector<int>& picked);
	///在0到num-1中选择k个数。k相对于num是比较大的，没有srand
	void randomly_select_more_no_srand(int num, int k, std::vector<int>& picked);

	///获取范围内的一个随机数，注意API不设置srand
	int range_rand_i(int iMin, int iMax);
	///生成一个与种子有关的固定随机顺序随机顺序
	class RandEngine
	{
	public:
		class IEngine
		{
		public:
			virtual ~IEngine(){}
			virtual double next() = 0;
		};
		RandEngine(int seed);
		RandEngine(int seed, double _Mean0/* = 0.0*/, double _Sigma0 /*= 1.0*/);
		int next();
		double next_d();
	private:
		std::shared_ptr<IEngine> _engine;
	};
	
	std::vector<int> gen_random_order(RandEngine& engine, int sz);

	/// 获取从1970年到现在经过的微秒数
	unsigned long long microseconds_since_epoch();

    ///统计执行时间, 计算代码段的执行时间
    ///call: rest(), code, microsecond()
    class CQueryPerformance
    {
    public:
        CQueryPerformance();
        ~CQueryPerformance(){}
        ///重新计时
        void   reset();
        ///获取从计时到当前执行时间(微秒)
		long long  microsecond();
		long long  microsecond(bool reset);
        ///打印执行时间,info为函数、代码段提示信息。
        void   print_spend_time(const char *info);

    private:
		std::chrono::high_resolution_clock::time_point current;
		long long _lastTime;
    };    


	void count_time_begin();
	void count_time_end(const std::string&costName);
	void count_time_end(const std::string&costName, float&timeCost);
	void count_time_end_wm(const std::string&costName);
	void count_time_end_wm(float&timeCount);
	void count_time_end_wm(const std::string&costName, float&timeCost);
	

	///<为了得到奇数
	inline int get_odd(const int input)
	{
		return(input | 1);
	}

	///<该函数用于计算以某个体块为中心，range为半径每个体块的偏移量,确保输入的range是个奇数
	inline void get_shift(std::vector<Eigen::Vector3i>&shiftXYZ, const int range)
	{
		if (range < 1)
		{
			std::cout << "get_shift fail because range < 1" << std::endl;
			shiftXYZ.clear();
			return;
		}
		int rangeCopy = get_odd(range);
		shiftXYZ.resize(rangeCopy*rangeCopy*rangeCopy, Eigen::Vector3i(0, 0, 0));
		for (int vId = 0; vId < shiftXYZ.size(); vId++)
		{
			shiftXYZ[vId](2) = (vId / (rangeCopy*rangeCopy)) - (rangeCopy >> 1);
			int zY = vId % (rangeCopy*rangeCopy);
			shiftXYZ[vId](1) = zY / rangeCopy - (rangeCopy >> 1);
			shiftXYZ[vId](0) = zY % rangeCopy - (rangeCopy >> 1);
		}
	}



	///判断a是否是合法值,即a不能等于QNAN,INF,IND
	inline bool is_value_legal(double a)
	{
		return (a >= -std::numeric_limits<double>::max()) && (a <= std::numeric_limits<double>::max());
	}
	///判断a是否是合法值,即a不能等于QNAN,INF,IND
	inline bool is_value_legal(float a)
	{
		return (a >= -std::numeric_limits<float>::max()) && (a <= std::numeric_limits<float>::max());
	}
	///判断normal是否是合法值, normal的长度要等于1
	inline bool is_normal_legal(const Eigen::Vector3d& normal)
	{
		for(int i = 0; i < 3; ++i)
		{
			if(!is_value_legal(normal[i])) return false;
		}
		if(std::fabs(normal.norm() - 1.0) < Ad_F_EPS || normal.norm() < Ad_F_EPS) return true;
		return false;
	}
	///判断normal是否是合法值, normal的长度要等于1或者0
	inline bool is_normal_legal(const Eigen::Vector3f& normal)
	{
		for(int i = 0; i < 3; ++i)
		{
			if(!is_value_legal(normal[i])) return false;
		}
		if(std::fabs(normal.norm() - 1.0) < Ad_F_EPS || normal.norm() < Ad_F_EPS) return true;
		return false;
	}
	///判断坐标是否是合法值
	inline bool is_coord_legal(const Eigen::Vector3d& coord)
	{
		for(int i = 0; i < 3; ++i)
		{
			if(!is_value_legal(coord[i])) return false;
		}
		return true;
	}
	///判断坐标是否是合法值
	inline bool is_coord_legal(const Eigen::Vector3f& coord)
	{
		for(int i = 0; i < 3; ++i)
		{
			if(!is_value_legal(coord[i])) return false;
		}
		return true;
	}
	///判断颜色是否是合法值, 颜色的取值范围是[0,1]
	inline bool is_color_legal(const Eigen::Vector3d& color)
	{
		for(int i = 0; i < 3; ++i)
		{
			if((color[i] < 0.0) || (color[i] > 1.0)) return false;
		}
		return true;
	}
	///判断颜色是否是合法值, 颜色的取值范围是[0,1]
	inline bool is_color_legal(const Eigen::Vector3f& color)
	{
		for(int i = 0; i < 3; ++i)
		{
			if((color[i] < 0.0) || (color[i] > 1.0)) return false;
		}
		return true;
	}


    ///true:OpenMP并行，false:TBB并行
    extern bool g_useOpenmpParallel;

     
    ///当编译器不支持OpenMP时，不使用

	//! @{
	//! @name 线程相关
		/*!
	 * @fn	void set_omp_num_threads(const int numThreads);
	 * @brief	设置CPU并行执行线程数目
	 * @param [in]	numThreads	线程数目。 如果输入为非正,最大线程数目为处理器数目。.
	 */
	void set_omp_num_threads(const int numThreads);

	/*!
	 * @fn	int get_omp_num_procs();
	 * @brief	获取CPU处理器数量
	 * 			 @return,  当前可用CPU处理器数量
	 * @return	The omp number procs.
	 */
	int  get_omp_num_procs();

	/*!
	 * @fn	int get_omp_max_num_threads();
	 * @brief	获取CPU并行执行线程数目
	 * 			 @return,  当前CPU并行执行线程数目
	 * @return	The omp maximum number threads.
	 */
	int get_omp_max_num_threads();

	/*!
	 * @fn	void set_tbb_num_threads(const int numThreads);
	 * @brief	设置TBB并行执行线程数目
	 * @param [in]	numThreads	线程数目。
	 * 							@note 此设置为全局设置。如果需要局部控制TBB线程数目,请用tbb::task_scheduler_init进行设置。.
	 */
	void set_tbb_num_threads(const int numThreads);

	
#endif 
