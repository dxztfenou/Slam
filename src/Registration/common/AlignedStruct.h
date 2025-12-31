#pragma once

#include <vector>
#include <Eigen/Core>

	/**
	 * @brief AlignedVecForAvx - 对齐向量类型
	 * 
	 * 用于存储需要内存对齐的数据（如 Eigen::Vector4d），以便后续使用 SIMD 优化。
	 * 
	 * 当前实现：
	 * - 方案1（默认）：使用标准 std::vector（简单，兼容性好）
	 * - 方案2（可选）：使用 Eigen::aligned_allocator（更好的 SIMD 兼容性）
	 * 
	 * 如果不需要 AVX/SIMD 优化，直接使用 std::vector 即可。
	 * 如果需要 SIMD 优化，建议使用 Eigen::aligned_allocator 版本。
	 */
	
	// 方案1：直接使用 std::vector（当前实现）
	// template<typename T>
	// using AlignedVecForAvx = std::vector<T>;
	
	// 方案2：使用 Eigen 对齐分配器（可选，取消注释以启用）
	template<typename T>
	using AlignedVecForAvx = std::vector<T, Eigen::aligned_allocator<T>>;










