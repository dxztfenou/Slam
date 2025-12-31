#pragma once
#include "Cloud.h"

    class CloudWithWeight : public Cloud
    {
    public:
        ///////////////////////////////////////////////////////构造函数和析构函数 
        inline CloudWithWeight();
        inline explicit CloudWithWeight(const std::vector<Eigen::Vector3f>& vCoords);
        inline virtual ~CloudWithWeight() = default;

        //assignment operator
        inline CloudWithWeight(const Cloud& base);
        inline CloudWithWeight(const CloudWithWeight& other) = default;
        inline CloudWithWeight(CloudWithWeight&& other) noexcept;
        inline CloudWithWeight& operator=(const CloudWithWeight& from) = default;
        //CloudWithWeight& operator=(CloudWithWeight&& from); //! @todo 

        /////////////////////////////////////////////////////////add and delete
        inline virtual void reserve_vn(size_t num);
        inline virtual void resize_vn(size_t num);

        ///调用该函数，顶点的备选状态会全部关闭
        inline virtual void set_vCoords(const std::vector<Eigen::Vector3f>& vCoords);
        inline virtual void set_vCoords(std::vector<Eigen::Vector3f>&& vCoords);
        inline virtual size_t add_vCoord(const Eigen::Vector3f& vCoord);

        //////////////////////////////////////////////////////////可选组件
        inline void enable_vWeight();
        inline void disable_vWeight();
        inline bool is_enable_vWeight() const;
        inline const std::vector<float>& get_vWeights() const;
        inline void get_vWeights(std::vector<float>& vWegihts) const;
        inline const float& get_vWeight(size_t id) const;
        inline float& get_vWeight(size_t id);
        inline void set_vWeight(size_t id, const float& vWeight);
        inline void set_vWeights(const std::vector<float>& vWeights);


        ///////////////////////////////////////////////////////////////////内存管理
        ///清空内存
        inline virtual void clear() { assert(false); };
        ///把删除的数据空间释放出来
        inline virtual void squeeze(bool disable_flag = true) { assert(false); };



    protected:
        //可选组件
        bool _hasVWeight;
        std::vector<float> _vWeights;   //顶点的权重
    };

    inline CloudWithWeight::CloudWithWeight()
    {
        _vCoords.clear();
        _hasVNrv = false;
        _vNrvs.clear();
        _hasVColor = false;
        _vColors.clear();
        _hasVFlag = false;
        _vFlags.clear();
        _hasVWeight = false;
        _vWeights.clear();
    }

    inline CloudWithWeight::CloudWithWeight(const std::vector<Eigen::Vector3f>& vCoords)
    {
        _vCoords = vCoords;
        _hasVWeight = false;
    }


    inline CloudWithWeight::CloudWithWeight(const Cloud& base)
    {
        _hasVWeight = false;
    }
    inline CloudWithWeight::CloudWithWeight(CloudWithWeight&& other) noexcept
    {
        _vCoords = std::move(other._vCoords);
        _hasVWeight = false;
    }
    /////////////////////////////////////////////////////////access and modify
    inline void CloudWithWeight::enable_vWeight()
    {
        if (!is_enable_vWeight())
        {
            _hasVWeight = true;
            _vWeights.resize(get_vn());
        }
    }
    inline void CloudWithWeight::disable_vWeight()
    {
        if (is_enable_vWeight())
        {
            _hasVWeight = false;
            std::vector<float>().swap(_vWeights);
        }
    }
    inline bool CloudWithWeight::is_enable_vWeight() const
    {
        return _hasVWeight;
    }
    inline const std::vector<float>& CloudWithWeight::get_vWeights() const
    {
        return _vWeights;
    }
    inline void CloudWithWeight::get_vWeights(std::vector<float>& vWegihts) const
    {
        vWegihts = _vWeights;
    }
    inline const float& CloudWithWeight::get_vWeight(size_t id) const
    {
        if (_vWeights.size() > id)
            return _vWeights[id];
        return 0;

    }
    inline float& CloudWithWeight::get_vWeight(size_t id)
    {
        if (_vWeights.size() > id)
            return _vWeights[id];
        static float result = 0;
        return result;
    }
    inline void CloudWithWeight::set_vWeight(size_t id, const float& vWeight)
    {
        if (_vWeights.size() > id)
            _vWeights[id] = vWeight;
    }

    inline void CloudWithWeight::set_vWeights(const std::vector<float>& vWeights)
    {
        if (_vWeights.size() == vWeights.size())
        {
            _vWeights = vWeights;
        }
    }

    /////////////////////////////////////////////////////////add and delete
    inline void CloudWithWeight::reserve_vn(size_t num)
    {
        _vCoords.reserve(num);
        if (is_enable_vNormal()) _vNrvs.reserve(num);
        if (is_enable_vColor()) _vColors.reserve(num);
        if (is_enable_vFlag()) _vFlags.reserve(num);
        if (is_enable_vWeight()) _vWeights.reserve(num);
    }
    inline void CloudWithWeight::resize_vn(size_t num)
    {
        _vCoords.resize(num);
        if (is_enable_vNormal()) _vNrvs.resize(num);
        if (is_enable_vColor()) _vColors.resize(num);
        if (is_enable_vFlag()) _vFlags.resize(num);
        if (is_enable_vWeight()) _vWeights.resize(num);
    }

    inline void CloudWithWeight::set_vCoords(const std::vector<Eigen::Vector3f>& vCoords)
    {
        _vCoords = vCoords;
        disable_vNormal();
        disable_vColor();
        disable_vFlag();
        disable_vWeight();
    }
    inline void CloudWithWeight::set_vCoords(std::vector<Eigen::Vector3f>&& vCoords)
    {
        _vCoords = std::move(vCoords);
        disable_vNormal();
        disable_vColor();
        disable_vFlag();
        disable_vWeight();
    }
    inline size_t CloudWithWeight::add_vCoord(const Eigen::Vector3f& vCoord)
    {
        _vCoords.push_back(vCoord);
        if (is_enable_vNormal()) _vNrvs.push_back(Eigen::Vector3f(0, 0, -1));
        if (is_enable_vColor()) _vColors.push_back(Eigen::Vector3f(0, 0, 0));
        if (is_enable_vFlag()) _vFlags.push_back(VertexFlag());
        if (is_enable_vWeight()) _vWeights.push_back(0);
        return _vCoords.size() - 1;
    }