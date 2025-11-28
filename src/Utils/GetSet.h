//! @file GetSet.h
//! @brief 定义用于类成员变量的 get / set 宏（现代C++版本）

#ifndef ALGORITHM_COMMON_GETSET_H
#define ALGORITHM_COMMON_GETSET_H

#include <vector>
#include <cstddef>
#include <type_traits>
#include <utility>

// 前置声明：Ad_Ensure 应该在 Traits.h 中定义
// 如果 Traits.h 未包含，这里提供一个默认实现
#ifndef Ad_Ensure
#include <cassert>
#define Ad_Ensure(st) assert(st)
#endif

// 辅助宏：字符串连接
#define AD_ADDS(A, B) A ## B
#define AD_ADD(A, B) AD_ADDS(A, B)

// 标量成员变量的 get/set 宏（现代C++版本）
// 使用 [[nodiscard]] 标记 getter，使用 noexcept 优化性能
#define adGetSetMacro(name,type) \
[[nodiscard]] inline const type& get##name () const noexcept { return this->name; }\
[[nodiscard]] inline type& get##name () noexcept { return this->name; }\
inline void set##name (const type& _arg) noexcept(std::is_nothrow_copy_assignable_v<type>) { this->name = _arg; }\
inline void set##name (type&& _arg) noexcept(std::is_nothrow_move_assignable_v<type>) { this->name = std::move(_arg); }\
inline void get##name(type& _arg) const noexcept { _arg = this->name; }


//共定义8个函数 (例：成员变量名为 _vCoords, 传入 #name 应为 _vCoord)
//get单个元素： get_name（返回引用+返回常引用）
//get整个数组： get_names（返回引用+返回常引用+参数引用）
//set单个元素： set_name（参数常引用）
//set整个数组： set_names（参数常引用+右值引用）
// 现代C++版本：使用 [[nodiscard]]、noexcept、边界检查优化
#define adVectorGetSetMacro(name,type) \
[[nodiscard]] inline type& get##name (std::size_t idx) { \
    Ad_Ensure(this->AD_ADDS(name, s).size() > idx); \
    return this->AD_ADDS(name, s)[idx]; \
}\
[[nodiscard]] inline const type& get##name (std::size_t idx) const { \
    Ad_Ensure(this->AD_ADDS(name, s).size() > idx); \
    return this->AD_ADDS(name, s)[idx]; \
}\
[[nodiscard]] inline const std::vector<type>& AD_ADD(get, AD_ADDS(name, s)) () const noexcept { \
    return this->AD_ADDS(name, s); \
}\
[[nodiscard]] inline std::vector<type>& AD_ADD(get, AD_ADDS(name, s)) () noexcept { \
    return this->AD_ADDS(name, s); \
}\
inline void AD_ADD(get, AD_ADDS(name, s)) (std::vector<type>& _arg) const noexcept { \
    _arg = this->AD_ADDS(name, s); \
}\
inline void set##name (std::size_t idx, const type& _arg) { \
    Ad_Ensure(this->AD_ADDS(name, s).size() > idx); \
    this->AD_ADDS(name, s)[idx] = _arg; \
}\
inline void AD_ADD(set, AD_ADDS(name, s)) (const std::vector<type>& _arg) { \
    this->AD_ADDS(name, s) = _arg; \
}\
inline void AD_ADD(set, AD_ADDS(name, s)) (std::vector<type>&& _arg) noexcept { \
    this->AD_ADDS(name, s) = std::move(_arg); \
}



//共定义5个函数
//get单个元素： get_name（返回引用+返回常引用）
//get整个数组： get_names（返回引用+返回常引用+参数引用）
// 现代C++版本：只读访问，使用 [[nodiscard]] 和 noexcept
#define adVectorGetMacro(name,type) \
[[nodiscard]] inline type& get##name (std::size_t idx) { \
    Ad_Ensure(this->AD_ADDS(name, s).size() > idx); \
    return this->AD_ADDS(name, s)[idx]; \
}\
[[nodiscard]] inline const type& get##name(std::size_t idx) const { \
    Ad_Ensure(this->AD_ADDS(name, s).size() > idx); \
    return this->AD_ADDS(name, s)[idx]; \
}\
[[nodiscard]] inline const std::vector<type>& AD_ADD(get, AD_ADDS(name, s)) () const noexcept { \
    return this->AD_ADDS(name, s); \
}\
[[nodiscard]] inline std::vector<type>& AD_ADD(get, AD_ADDS(name, s)) () noexcept { \
    return this->AD_ADDS(name, s); \
}\
inline void AD_ADD(get, AD_ADDS(name, s)) (std::vector<type>& _arg) const noexcept { \
    _arg = this->AD_ADDS(name, s); \
}

//共定义3个函数
//set单个元素： set_name（参数常引用）
//set整个数组： set_names（参数常引用+右值引用）
// 现代C++版本：使用 noexcept 优化性能
#define adVectorSetMacro(name,type) \
inline void AD_ADD(set, AD_ADDS(name, s)) (const std::vector<type>& _arg) { \
    this->AD_ADDS(name, s) = _arg; \
}\
inline void AD_ADD(set, AD_ADDS(name, s)) (std::vector<type>&& _arg) noexcept { \
    this->AD_ADDS(name, s) = std::move(_arg); \
}\
inline void set##name (std::size_t idx, const type& _arg) { \
    Ad_Ensure(this->AD_ADDS(name, s).size() > idx); \
    this->AD_ADDS(name, s)[idx] = _arg; \
}


// 带标志位的vector成员变量get/set
// 定义同 adVectorGetSetMacro，区别是set_names时设置 flag = true
// 现代C++版本：使用 [[nodiscard]]、noexcept、条件 noexcept
#define adVectorGetSetMacroWithFlag(name,type, flag) \
[[nodiscard]] inline type& get##name (std::size_t idx) { \
    Ad_Ensure(this->AD_ADDS(name, s).size() > idx); \
    return this->AD_ADDS(name, s)[idx]; \
}\
[[nodiscard]] inline const type& get##name (std::size_t idx) const { \
    Ad_Ensure(this->AD_ADDS(name, s).size() > idx); \
    return this->AD_ADDS(name, s)[idx]; \
}\
[[nodiscard]] inline const std::vector<type>& AD_ADD(get, AD_ADDS(name, s)) () const noexcept { \
    return this->AD_ADDS(name, s); \
}\
[[nodiscard]] inline std::vector<type>& AD_ADD(get, AD_ADDS(name, s)) () noexcept { \
    return this->AD_ADDS(name, s); \
}\
inline void AD_ADD(get, AD_ADDS(name, s)) (std::vector<type>& _arg) const noexcept { \
    _arg = this->AD_ADDS(name, s); \
}\
inline void set##name (std::size_t idx, const type& _arg) { \
    Ad_Ensure(this->AD_ADDS(name, s).size() > idx); \
    this->AD_ADDS(name, s)[idx] = _arg; \
}\
inline void AD_ADD(set, AD_ADDS(name, s)) (const std::vector<type>& _arg) { \
    flag = true; \
    this->AD_ADDS(name, s) = _arg; \
}\
inline void AD_ADD(set, AD_ADDS(name, s)) (std::vector<type>&& _arg) noexcept { \
    flag = true; \
    this->AD_ADDS(name, s) = std::move(_arg); \
}



#endif // ALGORITHM_COMMON_GETSET_H
