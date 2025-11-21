#pragma once

#include "Cloud.h"
#include "CameraInParam.h"
#include <vector>
#include <Eigen/Eigenvalues>
#include <iostream>
#include <fstream>
#include <execution>
class PointImage : public Cloud
{
public:
    PointImage() : _imageHeight(0), _imageWidth(0)
    {
        _rtGlobal.set_identity();
        _hasWeight = false;
        std::vector<float>().swap(_weight);
        _sampleX = _sampleY = 0;
        _cameraInParam.set_param(0, 0, 0, 0);
    }

    // 权重属性管理
    inline bool is_enable_vWeight() const { return _hasWeight; }

    void enable_vWeight() {
        if (!is_enable_vWeight()) {
            _hasWeight = true;
            _weight.resize(get_vn(), 0.0f);
        }
    }

    void disable_vWeight() {
        if (is_enable_vWeight()) {
            _hasWeight = false;
            std::vector<float>().swap(_weight);
        }
    }

    int count_vaildNum() const {
        int count = 0;
        for (size_t i = 0; i < get_vn(); ++i) {
            if (get_vCoord(i).norm() > 1e-5) ++count;
        }
        return count;
    }

    void count_focuse(Eigen::Vector3f& cloudFocuse) const {
        if (get_vn() == 0) {
            cloudFocuse.setZero();
            return;
        }

        cloudFocuse.setZero();
        for (size_t i = 0; i < get_vn(); ++i) {
            cloudFocuse += get_vCoord(i);
        }
        cloudFocuse /= static_cast<float>(get_vn());
    }

    void count_focuse_vaildNum(int& validNum, Eigen::Vector3f& cloudFocuse) const {
        validNum = 0;
        cloudFocuse.setZero();
        for (size_t i = 0; i < get_vn(); ++i) {
            if (get_vCoord(i).norm() > 1e-5) {
                cloudFocuse += get_vCoord(i);
                ++validNum;
            }
        }
        if (validNum > 0) {
            cloudFocuse /= static_cast<float>(validNum);
        }
    }

    void ini(const int x, const int y, const CameraInParam& camParInput, const int sample, const Eigen::Vector2f& leftUpCoor = Eigen::Vector2f(-0.5, -0.5)) {
        _imageWidth = x;
        _imageHeight = y;
        _vCoords.resize(x * y);
        _vNrvs.resize(x * y);
        _vColors.resize(x * y);
        _cameraInParam = camParInput;
        _sampleX = _sampleY = sample;
        _leftUpCoor = leftUpCoor;
    }

    void ini(const int x, const int y, const CameraInParam& camParInput, const int sampleX, const int sampleY, const Eigen::Vector2f& leftUpCoor = Eigen::Vector2f(-0.5, -0.5)) {
        _imageWidth = x;
        _imageHeight = y;
        _vCoords.resize(x * y);
        _vNrvs.resize(x * y);
        _vColors.resize(x * y);
        _cameraInParam = camParInput;
        _sampleX = sampleX;
        _sampleY = sampleY;
        _leftUpCoor = leftUpCoor;
    }

    void ini(const int x, const int y) {
        _imageWidth = x;
        _imageHeight = y;
        _vCoords.resize(x * y);
        _vNrvs.resize(x * y);
        _vColors.resize(x * y);
    }

    void setZero() {
        std::fill(_vCoords.begin(), _vCoords.end(), Eigen::Vector3f(0, 0, 0));
        std::fill(_vNrvs.begin(), _vNrvs.end(), Eigen::Vector3f(0, 0, 0));
        std::fill(_vColors.begin(), _vColors.end(), Eigen::Vector3f(0, 0, 0));
        if (_hasWeight) std::fill(_weight.begin(), _weight.end(), 0.01f);
    }

    void delete_point_without_normal() {
        for (size_t i = 0; i < get_vn(); ++i) {
            if (get_vNrv(i).norm() < 1e-5) {
                set_vCoord(i, Eigen::Vector3f(0, 0, 0));
            }
        }
    }

    void to_ori_coor() {
        //for (auto& coord : _vCoords) {
        //    _rtGlobal.inverse().transform(coord);
        //}
        RigidMatrix invRt = _rtGlobal.inverse(); // 求逆变换
        rigid_transformation(invRt);             // 应用逆变换
    }

    void reset_resolution_only(const int width, const int height) {
        _imageWidth = width;
        _imageHeight = height;
    }

    void update_VNrv(const int range, const int validThread, const float depthDiff) {
        // 实现法向量更新逻辑
        for (int y = 0; y < _imageHeight; ++y) {
            for (int x = 0; x < _imageWidth; ++x) {
                int id = y * _imageWidth + x;
                Eigen::Vector3f& coord = _vCoords[id];
                if (coord.norm() < 1e-5) continue; // 跳过无效点

                // 收集邻域点
                std::vector<Eigen::Vector3f> neighbors;
                for (int dy = -range; dy <= range; ++dy) {
                    for (int dx = -range; dx <= range; ++dx) {
                        if (dx == 0 && dy == 0) continue;
                        int nx = x + dx, ny = y + dy;
                        if (nx < 0 || ny < 0 || nx >= _imageWidth || ny >= _imageHeight) continue;
                        int nid = ny * _imageWidth + nx;
                        const Eigen::Vector3f& ncoord = _vCoords[nid];
                        if (ncoord.norm() < 1e-5 || fabs(coord[2] - ncoord[2]) > depthDiff) continue;
                        neighbors.push_back(ncoord);
                    }
                }

                // 计算法向量
                if (neighbors.size() < validThread) {
                    _vNrvs[id].setZero();
                    continue;
                }

                Eigen::Vector3f mean = Eigen::Vector3f::Zero();
                for (const auto& p : neighbors) mean += p;
                mean /= (float)neighbors.size();

                Eigen::Matrix3f cov = Eigen::Matrix3f::Zero();
                for (const auto& p : neighbors) {
                    Eigen::Vector3f d = p - mean;
                    cov += d * d.transpose();
                }
                cov /= (float)neighbors.size();

                Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f> solver(cov);
                Eigen::Vector3f normal = solver.eigenvectors().col(0).normalized();
                _vNrvs[id] = normal.cast<float>();
            }
        }
    }

    virtual void rigid_transformation(const RigidMatrix& rt) {
        //for (auto& coord : _vCoords) {
        //    coord = rt * coord;
        //}
        //for (auto& nrv : _vNrvs) {
        //    nrv = rt.transform_normal(nrv);
        //}
        // 并行处理坐标变换
        std::for_each(std::execution::par_unseq,
            _vCoords.begin(), _vCoords.end(),
            [&rt](auto& coord) {
                coord = rt * coord;
            });

        // 并行处理法向量变换
        std::for_each(std::execution::par_unseq,
            _vNrvs.begin(), _vNrvs.end(),
            [&rt](auto& nrv) {
                nrv = rt.transform_normal(nrv);
            });
    }

    inline const RigidMatrix& get_rt() const { return _rtGlobal; }

    void find_egde_point(const int range, const float disThread, const int pointNumThread) {
        // 实现边缘点查找逻辑 这个必须实现
    }

    inline const int get_image_width() const { return _imageWidth; }
    inline const int get_image_height() const { return _imageHeight; }

    void set_rt(const RigidMatrix& rt) { _rtGlobal = rt; }

    inline const Eigen::Vector3f& get_point(const int x, const int y) const {
        int id = y * _imageWidth + x;
        return get_vCoord(id);
    }

    inline Eigen::Vector3f& get_point(const int x, const int y) {
        int id = y * _imageWidth + x;
        return get_vCoord(id);
    }

    inline const Eigen::Vector3f& get_normal(const int x, const int y) const {
        int id = y * _imageWidth + x;
        return get_vNrv(id);
    }

    inline Eigen::Vector3f& get_normal(const int x, const int y) {
        int id = y * _imageWidth + x;
        return get_vNrv(id);
    }

    inline const Eigen::Vector3f& get_color(const int x, const int y) const {
        int id = y * _imageWidth + x;
        return get_vColor(id);
    }

    inline Eigen::Vector3f& get_color(const int x, const int y) {
        int id = y * _imageWidth + x;
        return get_vColor(id);
    }

    inline float get_vWeight(const int x, const int y) const {
        int id = y * _imageWidth + x;
        return _weight[id];
    }

    inline float get_vWeight(const int id) const {
        return _weight[id];
    }

    inline std::vector<float>& get_vWeights() {
        return _weight;
    }

    inline const std::vector<float>& get_vWeights() const {
        return _weight;
    }

    inline void set_vWeight(const int x, const int y, const float value) {
        int id = y * _imageWidth + x;
        _weight[id] = value;
    }

    inline void set_vWeight(const int id, const float value) {
        _weight[id] = value;
    }

    inline void set_vWeights(const std::vector<float>& sourceData) {
        enable_vWeight();
        if (sourceData.size() != static_cast<size_t>(_imageWidth * _imageHeight)) {
            std::cout << "输入数据大小与图像尺寸不匹配" << std::endl;
            return;
        }
        _weight = sourceData;
    }

    inline const CameraInParam& get_camPar() const { return _cameraInParam; }

    void set_camPar(const CameraInParam& cameraInPar) {
        _cameraInParam = cameraInPar;
    }

    inline Eigen::Vector3f get_ray_direct(const int x, const int y) const {
        float _viewRadialX = get_viewRadialX();
        float _viewRadialY = get_viewRadialY();
        return Eigen::Vector3f(
            (x + _viewRadialX - (float)_cameraInParam.get_cx()) / (float)_cameraInParam.get_fx(),
            (y + _viewRadialY - (float)_cameraInParam.get_cy()) / (float)_cameraInParam.get_fy(),
            1.0f
        );
    }

    inline Eigen::Vector3f get_ray_direct(const int pointId) const {
        int y = pointId / _imageWidth;
        int x = pointId - y * _imageWidth;
        float _viewRadialX = get_viewRadialX();
        float _viewRadialY = get_viewRadialY();
        return Eigen::Vector3f(
            (x + _viewRadialX - (float)_cameraInParam.get_cx()) / (float)_cameraInParam.get_fx(),
            (y + _viewRadialY - (float)_cameraInParam.get_cy()) / (float)_cameraInParam.get_fy(),
            1.0f
        );
    }

    inline int get_sampleX() const { return _sampleX; }
    inline int get_sampleY() const { return _sampleY; }

    void delete_island(const int findRange, const float disThread, const int numThread) {
        // 实现孤岛删除逻辑
        /*std::vector<bool> visited(_imageWidth * _imageHeight, false);
        std::vector<std::vector<int>> islands;

        for (int id = 0; id < _imageWidth * _imageHeight; ++id) {
            if (visited[id] || _vCoords[id].norm() < 1e-5) continue;

            std::vector<int> island;
            std::queue<int> q;
            q.push(id);
            visited[id] = true;

            while (!q.empty()) {
                int curr = q.front(); q.pop();
                island.push_back(curr);

                int x = curr % _imageWidth, y = curr / _imageWidth;
                for (int dy = -findRange; dy <= findRange; ++dy) {
                    for (int dx = -findRange; dx <= findRange; ++dx) {
                        int nx = x + dx, ny = y + dy;
                        if (nx < 0 || ny < 0 || nx >= _imageWidth || ny >= _imageHeight) continue;
                        int nid = ny * _imageWidth + nx;
                        if (!visited[nid] && _vCoords[nid].norm() > 1e-5 &&
                            (_vCoords[curr] - _vCoords[nid]).norm() < disThread) {
                            visited[nid] = true;
                            q.push(nid);
                        }
                    }
                }
            }

            if (island.size() < numThread) {
                for (int pid : island) _vCoords[pid].setZero();
            }
        }*/
    }

    void delete_island_through_depth(const int findRange, const float disThread, const int numThread, Eigen::Vector3f deleteResult = Eigen::Vector3f(0, 0, 0)) {
        // 实现基于深度的孤岛删除逻辑
    }

    void delete_point_flaged(const Eigen::Vector3f deleteResult = Eigen::Vector3f(0, 0, 0)) {
        // 实现标记点删除逻辑
    }

    inline float get_viewRadialX() const { return float((0.5 + _leftUpCoor(0)) / _sampleX); }
    inline float get_viewRadialY() const { return float((0.5 + _leftUpCoor(1)) / _sampleY); }

    void count_point_normal(const int imageX, const int imageY, const int range, const int validThread, const float depthDiff) {
        // 实现单点法向量计算逻辑
    }

    inline void set_sampleX(const int sampleX) { _sampleX = sampleX; }
    inline void set_sampleY(const int sampleY) { _sampleY = sampleY; }

    void draw_pointImage_on_pic(const float* sourceImage, const std::string& outputpath) {
        // 实现点图像绘制逻辑
    }

    void plane_detect(float& planeRata, const float planeThreshold, const int sampleRataInput = 16) const {
        // 实现平面检测逻辑
        //const int maxIter = 100;
        //int bestInliers = 0;
        //Eigen::Vector4d bestPlane;

        //std::vector<int> validPoints;
        //for (int i = 0; i < _vCoords.size(); ++i) {
        //    if (_vCoords[i].norm() > 1e-5) validPoints.push_back(i);
        //}
        //if (validPoints.empty()) return;

        //for (int iter = 0; iter < maxIter; ++iter) {
        //    // 随机采样三个点
        //    int i1 = rand() % validPoints.size();
        //    int i2 = rand() % validPoints.size();
        //    int i3 = rand() % validPoints.size();
        //    const Eigen::Vector3f& p1 = _vCoords[validPoints[i1]];
        //    const Eigen::Vector3f& p2 = _vCoords[validPoints[i2]];
        //    const Eigen::Vector3f& p3 = _vCoords[validPoints[i3]];

        //    // 计算平面方程
        //    Eigen::Vector3f v1 = p2 - p1, v2 = p3 - p1;
        //    Eigen::Vector3f normal = v1.cross(v2).normalized();
        //    if (normal.norm() < 1e-5) continue;
        //    double d = -normal.dot(p1);

        //    // 统计内点
        //    int inliers = 0;
        //    for (int id : validPoints) {
        //        double dist = fabs(normal.dot(_vCoords[id]) + d);
        //        if (dist < planeThreshold) inliers++;
        //    }

        //    if (inliers > bestInliers) {
        //        bestInliers = inliers;
        //        bestPlane << normal, d;
        //    }
        //}

        //planeRata = static_cast<float>(bestInliers) / validPoints.size();
    }

    void plane_detect(int sampleNum, float planeDisThreshold, float nrvAngleThreshold, const int inlinersNum, std::vector<int>& pointIdOfPlane, int codeNum = 1) {
        // 实现平面检测逻辑
    }

    const Eigen::Vector2f& get_leftupcoor() const { return _leftUpCoor; }


    void gaussian_smooth(const int smoothWinSize, const float depthThreadHole, const float coreValue) {
        // 实现高斯平滑逻辑
        //std::vector<float> smoothedDepth(_vCoords.size(), 0);
        //int radius = smoothWinSize / 2;

        //for (int y = 0; y < _imageHeight; ++y) {
        //    for (int x = 0; x < _imageWidth; ++x) {
        //        int id = y * _imageWidth + x;
        //        if (_vCoords[id].norm() < 1e-5) continue;

        //        float sum = 0, weightSum = 0;
        //        for (int dy = -radius; dy <= radius; ++dy) {
        //            for (int dx = -radius; dx <= radius; ++dx) {
        //                int nx = x + dx, ny = y + dy;
        //                if (nx < 0 || ny < 0 || nx >= _imageWidth || ny >= _imageHeight) continue;
        //                int nid = ny * _imageWidth + nx;
        //                if (_vCoords[nid][2] < depthThreadHole) continue;

        //                float w = exp(-(dx * dx + dy * dy) / (2 * coreValue * coreValue));
        //                sum += _vCoords[nid][2] * w;
        //                weightSum += w;
        //            }
        //        }
        //        if (weightSum > 0) smoothedDepth[id] = sum / weightSum;
        //    }
        //}

        //// 更新深度值
        //for (int id = 0; id < _vCoords.size(); ++id) {
        //    if (_vCoords[id].norm() > 1e-5) _vCoords[id][2] = smoothedDepth[id];
        //}
    }

    PointImage& operator=(const PointImage& other) = default;
    PointImage(const PointImage& other) = default;

    //void read_archive(ReadAble& is) {
    //    // 实现读档逻辑
    //}

    // void write_archive(WriteAble& os) const {
        //实现写档逻辑
    // }

    // bool read_packed_data(void* pdata, uint32_t sz) {
        //实现读取打包数据逻辑
        // return true;
    // }

    bool write_packed_data(void** ppdata, uint32_t& sz) {
        // 实现写入打包数据逻辑
        return true;
    }

    std::string print_self(char line_end = '\n') const {
        std::string result = "PointImage: width=" + std::to_string(_imageWidth) + ", height=" + std::to_string(_imageHeight);
        return result;
    }

    void set_leftupcoor(const Eigen::Vector2f& lefupcoor) { _leftUpCoor = lefupcoor; }

    void savePointImageToPly(const std::string& ply_path) {


        std::ofstream file(ply_path);
        if (!file.is_open()) {
            std::cerr << "Error: Cannot open file " << ply_path << " for writing." << std::endl;
            return;
        }

        int width = get_image_width();
        int height = get_image_height();

        int valid_point_count = 0;

        for (int v = 0; v < height; ++v) {
            for (int u = 0; u < width; ++u) {
                int index = v * width + u;
                if (get_vCoord(index).norm() > 1e-5)
                {
                    valid_point_count++;

                    Eigen::Vector3f vCoord = get_vCoord(index);
                    Eigen::Vector3f vNrvs = get_vNrv(index);


                    file << vCoord(0) << " " << vCoord(1) << " " << vCoord(2) << " "
                        << vNrvs(0) << " " << vNrvs(1) << " " << vNrvs(2) << " "
                        << u << " " << v << "\n";
                }
            }
        }

        file.close();
        std::cout << "PointCloud saved to PLY: " << ply_path << " (Points: " << valid_point_count << ")" << std::endl;
    }

private:
    void delete_core_function(const int findRange, const float disThread, const int numThread, const bool isDepth, const Eigen::Vector3f& deleteresult) {
        // 实现删除核心功能逻辑
    }

    void get_point_around(std::vector<int>& pointIdSet, const int imageId, const int windowRange, const float disThread, const bool isDepth) {
        // 实现获取周围点逻辑
    }

    void save_max_island(const std::vector<std::vector<int>>& islandRecord) {
        // 实现保存最大岛逻辑
    }

    bool is_edge(const Eigen::Vector3f& pointCenter, const int idX, const int idY, const float disThread) {
        // 实现边缘判断逻辑
        return true;
    }

    void get_edge_around(std::vector<int>& idRecord, const int pointId) {
        // 实现获取周围边缘点逻辑
    }



    int _imageWidth; ///< 图像宽度
    int _imageHeight; ///< 图像高度
    RigidMatrix _rtGlobal; ///< 当前点云到新的坐标系的RT
    CameraInParam _cameraInParam; ///< 相机内参
    int _sampleX; ///< X方向采样率
    int _sampleY; ///< Y方向采样率
    bool _hasWeight; ///< 是否启用权重属性
    std::vector<float> _weight; ///< 权重值
    Eigen::Vector2f _leftUpCoor; ///< 左上角坐标
};