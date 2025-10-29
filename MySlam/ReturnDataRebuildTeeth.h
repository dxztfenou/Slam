#pragma once
#include "ReturnDataRebuild.h"
#include "PointImage.hpp"
#include "CloudWithWeight.hpp"

#include <vector>

class ReturnDataRebuildTeeth : public ReturnDataRebuild
{
public:
    ReturnDataRebuildTeeth();
    virtual ~ReturnDataRebuildTeeth() override;

    bool is_leagal() const override;
    void release() override;
    void clean_before_restock() override {};

    PointImage* get_PointImage_ptr() { return _p3dFusion; };
    CloudWithWeight* get_CloudWithWeight_ptr() { return _p3d; }
    int& get_time_cost() { return _timeCost; }

    bool set_current_frame(PointImage* p3dFusion, CloudWithWeight* p3d, const int& picId = 0);
    bool get_current_frame(PointImage* p3dFusion, CloudWithWeight* p3d, int& picId);

    Eigen::Vector4i& get_image_range() { return _imageRange; };
    const Eigen::Vector4i& get_image_range() const { return _imageRange; };
    void set_image_range(const Eigen::Vector4i& imageRange) { _imageRange = imageRange; };

    const int& get_picture_id() const { return _picId; }
    void set_picture_id(const int& picId) { _picId = picId; }
    const int& get_last_err_msg() const { return _lastErrMsg; }
    void set_last_err_msg(const int& lastErrMsg) { _lastErrMsg = lastErrMsg; }

    const unsigned char* get_tex_image() const { return _texImage; }
    unsigned char* get_tex_image() { return _texImage; }
    void set_tex_image(unsigned char* texImage) { _texImage = texImage; }

    const std::vector<unsigned char>* get_ai_mask() const { return (_aiMask.size() != 0) ? &_aiMask : nullptr; }
    std::vector<unsigned char>* get_ai_mask() { return &_aiMask; }
    void set_ai_mask(const std::vector<unsigned char>& aiMask) { _aiMask = aiMask; }

private:
    PointImage* _p3dFusion;///<当前帧均匀插值数据，用于跟踪
    CloudWithWeight* _p3d;///<当前帧线数据，用于最终融合
    int _timeCost;    ///<当前帧重建耗时    
    Eigen::Vector4i _imageRange; ///<图像裁剪边框和图像坐标系统一之后求交之后的有效区域
    int _picId;///<图片ID        
    int _lastErrMsg;    ///<重建错误类型
    unsigned char* _texImage;///<按照三通道（bgr）组合成一张图
    std::vector<unsigned char> _aiMask;///<AI识别的有效区域
};
