
//! @file AlgorithmBase.h
//! @breaf 定义tbb包含宏
//! 
#pragma once

#include <tbb/tbb.h>
#include <tbb/task_arena.h>
#include <tbb/blocked_range.h>
#include <tbb/parallel_for.h>
#include <tbb/parallel_reduce.h>
#include <tbb/concurrent_vector.h>


//! @brief 指定lambda参数为循环index: [&](size_t i){}
//! @note 推荐使用cycle_auto_block，并行优化效率更高
#define cycle(s, e, step, lam)\
tbb::parallel_for(size_t((s)), size_t(e), size_t(step), (lam));


//! @brief 指定lambda参数为blocked_range: [&](const tbb::blocked_range<size_t>& br){}
#define cycle_block(s, e, lam)\
tbb::parallel_for(tbb::blocked_range<size_t>(size_t((s)), size_t((e))), (lam), tbb::auto_partitioner());

//! @brief 指定lambda参数为循环index：[&](size_t i){}，宏内部创建block_range
#define cycle_auto_block(s, e, lam)\
auto helper_##lam = [&](const tbb::blocked_range<size_t>& br){\
	for (size_t i = br.begin(); i < br.end(); ++i) (lam)(i);};\
tbb::parallel_for(tbb::blocked_range<size_t>(size_t((s)), size_t((e))), helper_##lam, tbb::auto_partitioner());

//! @brief 指定lambda参数为循环index，带最大编程数约束
//! @note 推荐使用cycle_auto_block_max_thread，并行优化效率更高
#define cycle_max_thread(s, e, step, max_thread, lam)\
tbb::task_arena(max_thread).execute([&]{\
tbb::parallel_for(size_t((s)), size_t(e), size_t(step), (lam));});


//! @brief 带线程数约束，指定lambda参数为循环index：[&](size_t i){}，宏内部创建block_range
#define cycle_auto_block_max_thread(s, e, max_thread, lam)\
auto helper_##lam = [&](const tbb::blocked_range<size_t>& br){\
	for (size_t i = br.begin(); i < br.end(); ++i) (lam)(i);};\
tbb::task_arena(max_thread).execute([&]{\
tbb::parallel_for(tbb::blocked_range<size_t>(size_t((s)), size_t((e))), helper_##lam, tbb::auto_partitioner());});
