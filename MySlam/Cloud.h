#pragma once
#include "RigidMatrix.h"
#include <Eigen/Core>
#include <vector>

union VertexFlag
{
    struct
    {
        bool Deleted : 1;
        bool Selected : 1;
        bool Visisted : 1;
        bool Modified : 1;
        bool Boundary : 1;
    };
    char flags;
    VertexFlag() :flags(0) {}

};

union FaceFlag
{
    struct
    {
        bool Deleted : 1;
        bool Selected : 1;
        bool Visisted : 1;
        bool Modified : 1;
        bool Boundary : 1;
    };
    char flags;
    FaceFlag() :flags(0) {}
};

class Cloud
{
public:
    Cloud();
    explicit Cloud(const std::vector<Eigen::Vector3f>& vCoords);
    Cloud(const Cloud& from) = default;
    virtual ~Cloud();

    //assignment operator
    Cloud& operator=(const Cloud& from) = default;

    /////////////////////////////////////////////////////////access and modify
    size_t get_vn() const;
    const std::vector<Eigen::Vector3f>& get_vCoords() const;
    void get_vCoords(std::vector<Eigen::Vector3f>& vCoords) const;
    const Eigen::Vector3f& get_vCoord(size_t id) const;
    Eigen::Vector3f& get_vCoord(size_t id);
    void set_vCoord(size_t id, const Eigen::Vector3f& vCoord);

    /////////////////////////////////////////////////////////add and delete
    virtual void reserve_vn(size_t num);
    virtual void resize_vn(size_t num);
    //virtual void shrink_to_fit_vn();

    ///调用该函数，顶点的备选状态会全部关闭
    virtual void set_vCoords(const std::vector<Eigen::Vector3f>& vCoords);
    virtual void set_vCoords(std::vector<Eigen::Vector3f>&& vCoords);
    virtual size_t add_vCoord(const Eigen::Vector3f& vCoord);

    //////////////////////////////////////////////////////////可选组件
    void enable_vColor();
    void disable_vColor();
    bool is_enable_vColor() const;
    const std::vector<Eigen::Vector3f>& get_vColors() const;
    void get_vColors(std::vector<Eigen::Vector3f>& vColors) const;
    const Eigen::Vector3f& get_vColor(size_t id) const;
    Eigen::Vector3f& get_vColor(size_t id);
    void set_vColor(size_t id, const Eigen::Vector3f& vColor);
    int set_vColors(const std::vector<Eigen::Vector3f>& vColors);
    int set_vColors(std::vector<Eigen::Vector3f>&& vColors);

    void enable_vNormal();
    void disable_vNormal();
    bool is_enable_vNormal() const;
    const std::vector<Eigen::Vector3f>& get_vNrvs() const;
    std::vector<Eigen::Vector3f>& get_vNrvs();
    void get_vNrvs(std::vector<Eigen::Vector3f>& vNrvs) const;
    const Eigen::Vector3f& get_vNrv(size_t id) const;
    Eigen::Vector3f& get_vNrv(size_t id);
    void set_vNrv(size_t id, const Eigen::Vector3f& vNrv);
    int set_vNrvs(const std::vector<Eigen::Vector3f>& vNrvs);
    int set_vNrvs(std::vector<Eigen::Vector3f>&& vNrvs);

    void enable_vFlag();
    void disable_vFlag();
    bool is_enable_vFlag() const;
    const std::vector<VertexFlag>& get_vFlags() const;
    void get_vFlags(std::vector<VertexFlag>& vFlags) const;
    const VertexFlag& get_vFlag(size_t id) const;
    VertexFlag& get_vFlag(size_t id);
    void set_vFlag(size_t id, const VertexFlag& vFlag);
    int set_vFlags(const std::vector<VertexFlag>& vFlags);
    int set_vFlags(std::vector<VertexFlag>&& vFlags);

    ///enable_vFlag后vDeleted才有效. 如果disable_vFlag,则返回false
    bool get_vDeleted(size_t id) const;
    ///enable_vFlag后vDeleted才有效
    void set_vDeleted(size_t id, bool flag);

    ///////////////////////////////////////////////////////////////////内存管理
    ///清空内存
    virtual void clear();
    ///把删除的数据空间释放出来
    virtual void squeeze(bool disable_flag = true);      //待定义
    // 根据当前点删除状态紧缩 *点*ID对应vector，需要在squeeze前调用
    // 如果cloud没有vFlag，则不会对vector做任何操作
    template<typename T>
    void squeeze_vector(std::vector<T>& vec) const;

    ////////////////////////////////////////////////////////////////////operator
    ///模型经过一个刚体变换
    virtual void rigid_transformation(const RigidMatrix& mat);

    //virtual std::string print_self(char line_end = '\n') const;

protected:
    std::vector<Eigen::Vector3f> _vCoords; ///< 顶点的坐标
    //可选组件
    bool _hasVNrv;
    std::vector<Eigen::Vector3f> _vNrvs;   ///< 顶点的法向量
    bool _hasVColor;
    std::vector<Eigen::Vector3f> _vColors;  ///< 顶点的颜色, 取值范围：0--1.0
    bool _hasVFlag;
    std::vector<VertexFlag> _vFlags;        ///< 顶点标志位

    //std::map<std::string, BaseTypeAttribute> _attribs;
    //std::map<std::string, Property> _props;
};