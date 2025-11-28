#include "PointImage.h"
#include "Traits.h"
#include <algorithm>
#include <cmath>
#include <sstream>
#include <limits>
#include <iostream>
#include <queue>
#include <set>

	// 序列化相关函数（已排除）
	// void PointImage::read_archive(ReadAble& is)
	// {
	//     // 从序列化流读取 PointImage 数据
	//     // 读取顺序：
	//     //   1. BaseData 成员（通过 read_basedata）
	//     //   2. Cloud 成员（顶点坐标、法向量、颜色、标志位等）
	//     //   3. PointImage 特有成员：
	//     //      - _imageWidth, _imageHeight
	//     //      - _rtGlobal
	//     //      - _cameraInParam
	//     //      - _sampleX, _sampleY
	//     //      - _hasWeight, _weight
	//     //      - _leftUpCoor
	//     // 使用 StreamOption 命名空间进行跨平台序列化
	//     (void)is; // 避免未使用参数警告
	// }
	// 
	// void PointImage::write_archive(WriteAble& os) const
	// {
	//     // 向序列化流写入 PointImage 数据
	//     // 写入顺序：
	//     //   1. BaseData 成员（通过 write_basedata）
	//     //   2. Cloud 成员（顶点坐标、法向量、颜色、标志位等）
	//     //   3. PointImage 特有成员：
	//     //      - _imageWidth, _imageHeight
	//     //      - _rtGlobal
	//     //      - _cameraInParam
	//     //      - _sampleX, _sampleY
	//     //      - _hasWeight, _weight
	//     //      - _leftUpCoor
	//     // 使用 StreamOption 命名空间进行跨平台序列化
	//     (void)os; // 避免未使用参数警告
	// }
	//
	// // 打包数据相关函数（已排除）
	// bool PointImage::read_packed_data(void *pdata, uint32_t sz)
	// {
	//     // 从打包数据读取 PointImage
	//     // 打包数据是一种压缩格式，用于网络传输或存储优化
	//     (void)pdata; (void)sz;
	//     return false;
	// }
	// 
	// bool PointImage::write_packed_data(void **ppdata, uint32_t& sz)
	// {
	//     // 向打包数据写入 PointImage
	//     // 打包数据是一种压缩格式，用于网络传输或存储优化
	//     (void)ppdata; (void)sz;
	//     return false;
	// }

	// 权重管理
	void PointImage::enable_vWeight()
	{
		if (!is_enable_vWeight()) {
			_hasWeight = true;
			_weight.resize(get_vn(), 0.0f);
		}
	}

	void PointImage::disable_vWeight()
	{
		if (is_enable_vWeight()) {
			_hasWeight = false;
			std::vector<float>().swap(_weight);
		}
	}

	// 统计有效点数量
	int PointImage::count_vaildNum() const
	{
		int count = 0;
		for (size_t i = 0; i < get_vn(); ++i) {
			if (get_vCoord(i).norm() > 1e-5) ++count;
		}
		return count;
	}

	// 计算重心
	void PointImage::count_focuse(Eigen::Vector3f& cloudFocuse) const
	{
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

	// 计算有效点数量和重心
	void PointImage::count_focuse_vaildNum(int& validNum, Eigen::Vector3f& cloudFocuse) const
	{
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

	// 初始化（带相机参数和采样率）
	void PointImage::ini(const int x, const int y, const CameraInParam& camParInput, const int sample, const Eigen::Vector2f& leftUpCoor)
	{
        _imageWidth = x;
        _imageHeight = y;
        _vCoords.resize(x * y);
        _vNrvs.resize(x * y);
        _vColors.resize(x * y);
        _cameraInParam = camParInput;
        _sampleX = _sampleY = sample;
        _leftUpCoor = leftUpCoor;
	}

	// 初始化（带独立X/Y采样率）
	void PointImage::ini(const int x, const int y, const CameraInParam& camParInput, const int sampleX, const int sampleY, const Eigen::Vector2f& leftUpCoor)
	{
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

	// 初始化（只设置大小）
	void PointImage::ini(const int x, const int y)
	{
		_imageWidth = x;
		_imageHeight = y;
		_vCoords.resize(x * y);
		_vNrvs.resize(x * y);
		_vColors.resize(x * y);
	}

	// 重置分辨率
	void PointImage::reset_resolution_only(const int width, const int height)
	{
		_imageWidth = width;
		_imageHeight = height;
	}

	// 设置为零
	void PointImage::setZero()
	{
		std::fill(_vCoords.begin(), _vCoords.end(), Eigen::Vector3f(0, 0, 0));
		std::fill(_vNrvs.begin(), _vNrvs.end(), Eigen::Vector3f(0, 0, 0));
		std::fill(_vColors.begin(), _vColors.end(), Eigen::Vector3f(0, 0, 0));
		if (_hasWeight) std::fill(_weight.begin(), _weight.end(), 0.01f);
	}

	// 删除无法计算法线的点
	void PointImage::delete_point_without_normal()
	{
		if (!is_enable_vNormal())
		{
			return;
		}
		for (size_t i = 0; i < get_vn(); ++i) {
			if (get_vNrv(i).norm() < 1e-5) {
				set_vCoord(i, Eigen::Vector3f(0, 0, 0));
			}
		}
	}

	// 变换回原始相机坐标系
	void PointImage::to_ori_coor()
	{
        //for (auto& coord : _vCoords) {
        //    _rtGlobal.inverse().transform(coord);
        //}
        RigidMatrix invRt = _rtGlobal.inverse(); // 求逆变换
        rigid_transformation(invRt);             // 应用逆变换
	}

	// 更新法向量（简化实现，完整实现需要TBB并行和Eigen SVD）
	void PointImage::update_VNrv(const int range, const int validThread, const float depthDiff)
	{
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

	// 刚体变换（重写基类函数）
	void PointImage::rigid_transformation(const RigidMatrix& rt)
	{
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

	// 查找边缘点（简化实现）
	void PointImage::find_egde_point(const int range, const float disThread, const int pointNumThread)
	{
		enable_vFlag();
		const int width = _imageWidth;
		const int height = _imageHeight;
		
		// 遍历所有点
		for (int y = 0; y < height; ++y)
		{
			for (int x = 0; x < width; ++x)
			{
				int id = y * width + x;
				const Eigen::Vector3f& pt = get_vCoord(id);
				// 跳过无效点
				if (std::abs(pt[0]) < 1e-5 && std::abs(pt[1]) < 1e-5 && std::abs(pt[2]) < 1e-5)
				{
					continue;
				}
				
				// 检查是否为边缘点
				if (is_edge(pt, x, y, disThread))
				{
					std::vector<int> edgeSet;
					get_edge_around(edgeSet, id);
					if (static_cast<int>(edgeSet.size()) >= pointNumThread)
					{
						VertexFlag& flag = get_vFlag(id);
						flag.Boundary = true;
					}
				}
			}
		}
	}

	// 计算单个点的法向
	//void PointImage::count_point_normal(const int imageX, const int imageY, const int range, const int vaildThread, const float depthDiff)
	//{
	//	const int width = _imageWidth;
	//	const int height = _imageHeight;
	//	int id = imageY * width + imageX;
	//	const Eigen::Vector3f& centerPt = get_vCoord(id);
	//	
	//	// 检查中心点是否有效
	//	if (std::abs(centerPt[0]) < 1e-5 && std::abs(centerPt[1]) < 1e-5 && std::abs(centerPt[2]) < 1e-5)
	//	{
	//		return;
	//	}
	//	
	//	// 收集邻域有效点
	//	std::vector<Eigen::Vector3f> neighbors;
	//	for (int dy = -range; dy <= range; ++dy)
	//	{
	//		for (int dx = -range; dx <= range; ++dx)
	//		{
	//			int nx = imageX + dx;
	//			int ny = imageY + dy;
	//			if (nx < 0 || nx >= width || ny < 0 || ny >= height)
	//			{
	//				continue;
	//			}
	//			int nid = ny * width + nx;
	//			const Eigen::Vector3f& npt = get_vCoord(nid);
	//			if (std::abs(npt[0]) < 1e-5 && std::abs(npt[1]) < 1e-5 && std::abs(npt[2]) < 1e-5)
	//			{
	//				continue;
	//			}
	//			// 检查深度差
	//			if (std::abs(npt[2] - centerPt[2]) > depthDiff)
	//			{
	//				continue;
	//			}
	//			neighbors.push_back(npt);
	//		}
	//	}
	//	
	//	// 如果有效点数量不足，不计算法向
	//	if (static_cast<int>(neighbors.size()) < vaildThread)
	//	{
	//		return;
	//	}
	//	
	//	// 使用PCA方法计算法向量（简化实现）
	//	// 计算重心
	//	Eigen::Vector3f mean = Eigen::Vector3f::Zero();
	//	for (const auto& pt : neighbors)
	//	{
	//		mean += pt;
	//	}
	//	mean /= static_cast<float>(neighbors.size());
	//	
	//	// 计算协方差矩阵
	//	Eigen::Matrix3f cov = Eigen::Matrix3f::Zero();
	//	for (const auto& pt : neighbors)
	//	{
	//		Eigen::Vector3f diff = (pt - mean).cast<float>();
	//		cov += diff * diff.transpose();
	//	}
	//	cov /= static_cast<float>(neighbors.size());
	//	
	//	// 计算最小特征值对应的特征向量（法向量）
	//	Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f> solver(cov);
	//	Eigen::Vector3f normal = solver.eigenvectors().col(0);
	//	
	//	// 确保法向量指向相机（Z方向为正）
	//	if (normal[2] < 0)
	//	{
	//		normal = -normal;
	//	}
	//	
	//	set_vNrv(id, normal.cast<Algorithm::Scalar>());
	//}

	// TBB接口（简化实现）
	void PointImage::countNormal_eigen_tbb(const int range, const int pN, const float depthDiff, const int vaildThread, const std::vector<int>& vaildPointSet)
	{
		// 这是一个内部函数，用于TBB并行计算法向量
		// 完整实现需要使用TBB并行库
		(void)range; (void)pN; (void)depthDiff; (void)vaildThread; (void)vaildPointSet;
		// 实际实现中，这里会使用TBB并行处理多个点
	}

	// 删除孤岛（基于距离）
	void PointImage::delete_island(const int findRange, const float disThread, const int numThread)
	{
		delete_core_function(findRange, disThread, numThread, false, Eigen::Vector3f(0, 0, 0));
	}

	// 删除孤岛（基于深度）
	void PointImage::delete_island_through_depth(const int findRange, const float disThread, const int numThread, Eigen::Vector3f deleteResult)
	{
		delete_core_function(findRange, disThread, numThread, true, deleteResult);
	}

	// 删除标记的点
	void PointImage::delete_point_flaged(const Eigen::Vector3f deleteResult)
	{
		if (!is_enable_vFlag())
		{
			return;
		}
		const size_t vn = get_vn();
		for (size_t i = 0; i < vn; ++i)
		{
			const VertexFlag& flag = get_vFlag(i);
			if (flag.Deleted || flag.Boundary)  // 根据实际需求调整标志位
			{
				set_vCoord(i, deleteResult);
			}
		}
	}

	// 高斯平滑（简化实现）
	void PointImage::gaussian_smooth(const int smoothWinSize, const float depthThreadHole, const float coreValue)
	{
		if (smoothWinSize <= 0)
		{
			return;
		}
		
		const int width = _imageWidth;
		const int height = _imageHeight;
		std::vector<Eigen::Vector3f> smoothed(width * height);
		
		int halfWin = smoothWinSize / 2;
		float sigma = coreValue;
		float sigma2 = sigma * sigma;
		
		// 生成高斯核（简化，实际应该预计算）
		for (int y = 0; y < height; ++y)
		{
			for (int x = 0; x < width; ++x)
			{
				int id = y * width + x;
				const Eigen::Vector3f& centerPt = get_vCoord(id);
				
				if (std::abs(centerPt[0]) < 1e-5 && std::abs(centerPt[1]) < 1e-5 && std::abs(centerPt[2]) < 1e-5)
				{
					smoothed[id] = centerPt;
					continue;
				}
				
				Eigen::Vector3f sum = Eigen::Vector3f::Zero();
				float weightSum = 0.0f;
				
				for (int dy = -halfWin; dy <= halfWin; ++dy)
				{
					for (int dx = -halfWin; dx <= halfWin; ++dx)
					{
						int nx = x + dx;
						int ny = y + dy;
						if (nx < 0 || nx >= width || ny < 0 || ny >= height)
						{
							continue;
						}
						int nid = ny * width + nx;
						const Eigen::Vector3f& npt = get_vCoord(nid);
						
						if (std::abs(npt[0]) < 1e-5 && std::abs(npt[1]) < 1e-5 && std::abs(npt[2]) < 1e-5)
						{
							continue;
						}
						
						// 检查深度差
						if (std::abs(npt[2] - centerPt[2]) > depthThreadHole)
						{
							continue;
						}
						
						// 高斯权重
						float dist2 = static_cast<float>(dx * dx + dy * dy);
						float weight = std::exp(-dist2 / (2.0f * sigma2));
						sum += npt * weight;
						weightSum += weight;
					}
				}
				
				if (weightSum > 1e-5f)
				{
					smoothed[id] = sum / weightSum;
				}
				else
				{
					smoothed[id] = centerPt;
				}
			}
		}
		
		 //更新点坐标
		for (size_t i = 0; i < smoothed.size(); ++i)
		{
			set_vCoord(i, smoothed[i]);
		}
	}

	// 平面检测（简化实现）
	void PointImage::plane_detect(float& planeRata, const float planeThreshold, const int sampleRataInput) const
	{
		planeRata = 0.0f;
		const size_t vn = get_vn();
		if (vn == 0)
		{
			return;
		}
		
		// 采样点进行平面检测
		int sampleCount = 0;
		int inPlaneCount = 0;
		
		for (size_t i = 0; i < vn; i += sampleRataInput)
		{
			const Eigen::Vector3f& pt = get_vCoord(i);
			if (std::abs(pt[0]) < 1e-5 && std::abs(pt[1]) < 1e-5 && std::abs(pt[2]) < 1e-5)
			{
				continue;
			}
			++sampleCount;
			// 简化：假设Z=0为平面（实际应该使用RANSAC等方法）
			if (std::abs(pt[2]) < planeThreshold)
			{
				++inPlaneCount;
			}
		}
		
		if (sampleCount > 0)
		{
			planeRata = static_cast<float>(inPlaneCount) / static_cast<float>(sampleCount);
		}
	}

	// 平面检测（详细版本）
	void PointImage::plane_detect(int sampleNum, float planeDisThreshold, float nrvAngleThreshold, const int inlinersNum, std::vector<int>& pointIdOfPlane, int codeNum)
	{
		pointIdOfPlane.clear();
		// 这是一个复杂的平面检测算法，需要使用RANSAC等方法
		// 这里提供简化实现框架
		(void)sampleNum; (void)planeDisThreshold; (void)nrvAngleThreshold; (void)inlinersNum; (void)codeNum;
		// 实际实现需要使用RANSAC算法检测最大平面
	}

	// 查找AI分割边界
	bool PointImage::find_boundary_of_AI_segmented(const Eigen::Vector4i& roi, std::vector<Eigen::Vector2i>& edgeIndexUV, const int codeNum, char flag, bool isDebug)
	{
		edgeIndexUV.clear();
		// 这是一个复杂的边界查找算法
		// 需要检查AI标志位（存储在VertexFlag中）
		(void)roi; (void)codeNum; (void)flag; (void)isDebug;
		// 实际实现需要遍历像素，查找AI分割边界
		return false;
	}

	// 删除AI分割后的孤岛
	void PointImage::delete_island_after_AI_segmented(const Eigen::Vector4i& roi, const int deleteThreshold, int codeNum)
	{
		// 基于AI分割结果删除孤岛
		(void)roi; (void)deleteThreshold; (void)codeNum;
		// 实际实现需要结合AI标志位进行孤岛删除
	}

	// 降低AI分割边界邻域权重
	void PointImage::reduce_weight_of_AI_segmented_boundary_neight_points(const Eigen::Vector4i& roi, const int codeNum, int ring, char flag)
	{
		if (!_hasWeight)
		{
			enable_vWeight();
		}
		// 降低边界邻域点的权重
		(void)roi; (void)codeNum; (void)ring; (void)flag;
		// 实际实现需要找到边界点，然后降低其邻域权重
	}

	// 绘制点图到图片（简化实现）
	void PointImage::draw_pointImage_on_pic(const float* sourceImage, const std::string& outputpath)
	{
		// 将点图结果绘制到原始图片上
		(void)sourceImage; (void)outputpath;
		// 实际实现需要使用图像处理库（如OpenCV）进行绘制
	}

	// 内存管理：清空
	void PointImage::clear()
	{
		Cloud::clear();
		_imageWidth = 0;
		_imageHeight = 0;
		_rtGlobal.set_identity();
		_cameraInParam.set_param(0, 0, 0, 0);
		_sampleX = 0;
		_sampleY = 0;
		_hasWeight = false;
		_weight.clear();
		_leftUpCoor = Eigen::Vector2f(-0.5, -0.5);
	}

	// 内存管理：压缩
	void PointImage::squeeze(bool disable_flag)
	{
		// 调用基类的压缩函数
		Cloud::squeeze(disable_flag);
		// 压缩权重数组
		if (_hasWeight && !_weight.empty())
		{
			squeeze_vector(_weight);
		}
	}

	// 获取包围盒
	void PointImage::get_boundBox(Eigen::Vector3f& boxMin, Eigen::Vector3f& boxMax) const
	{
		Cloud::get_boundBox(boxMin, boxMax);
	}

	// 数据验证
	bool PointImage::is_legal() const
	{
		if (!Cloud::is_legal())
		{
			return false;
		}
		
		// 检查PointImage特有成员
		if (_imageWidth <= 0 || _imageHeight <= 0)
		{
			return false;
		}
		
		if (get_vn() != static_cast<size_t>(_imageWidth * _imageHeight))
		{
			return false;
		}
		
		if (_hasWeight && _weight.size() != get_vn())
		{
			return false;
		}
		
		return true;
	}

	// 修复不合法数据
	void PointImage::repair_illegal()
	{
		Cloud::repair_illegal();
		
		// 修复PointImage特有成员
		if (_imageWidth <= 0 || _imageHeight <= 0)
		{
			_imageWidth = 0;
			_imageHeight = 0;
		}
		
		// 确保点数量匹配
		size_t expectedSize = static_cast<size_t>(_imageWidth * _imageHeight);
		if (get_vn() != expectedSize)
		{
			resize_vn(expectedSize);
		}
		
		// 修复权重数组
		if (_hasWeight && _weight.size() != get_vn())
		{
			_weight.resize(get_vn(), 0.0f);
		}
	}

	// 打印自身信息
	std::string PointImage::print_self(char line_end) const
	{
		std::ostringstream oss;
		oss << "PointImage:" << line_end;
		oss << "  Image Size: " << _imageWidth << " x " << _imageHeight << line_end;
		oss << "  Sample Rate: " << _sampleX << " x " << _sampleY << line_end;
		oss << "  Has Weight: " << (_hasWeight ? "Yes" : "No") << line_end;
		oss << "  Valid Points: " << count_vaildNum() << line_end;
		oss << Cloud::print_self(line_end);
		return oss.str();
	}

	// 私有辅助函数：删除孤岛核心函数
	void PointImage::delete_core_function(const int findRange, const float disThread, const int numThread, const bool isDepth, const Eigen::Vector3f& deleteresult)
	{
		const int width = _imageWidth;
		const int height = _imageHeight;
		std::vector<bool> visited(width * height, false);
		std::vector<std::vector<int>> islandRecord;
		
		// 遍历所有点，查找孤岛
		for (int y = 0; y < height; ++y)
		{
			for (int x = 0; x < width; ++x)
			{
				int id = y * width + x;
				if (visited[id])
				{
					continue;
				}
				
				const Eigen::Vector3f& pt = get_vCoord(id);
				if (std::abs(pt[0]) < 1e-5 && std::abs(pt[1]) < 1e-5 && std::abs(pt[2]) < 1e-5)
				{
					continue;
				}
				
				// 使用BFS查找连通区域
				std::vector<int> island;
				std::queue<int> q;
				q.push(id);
				visited[id] = true;
				
				while (!q.empty())
				{
					int currId = q.front();
					q.pop();
					island.push_back(currId);
					
					std::vector<int> neighbors;
					get_point_around(neighbors, currId, findRange, disThread, isDepth);
					
					for (int nid : neighbors)
					{
						if (!visited[nid])
						{
							visited[nid] = true;
							q.push(nid);
						}
					}
				}
				
				if (!island.empty())
				{
					islandRecord.push_back(island);
				}
			}
		}
		
		// 处理孤岛
		if (numThread == 0)
		{
			// 只保留最大的岛
			save_max_island(islandRecord);
		}
		else
		{
			// 删除小于阈值的岛
			for (const auto& island : islandRecord)
			{
				if (static_cast<int>(island.size()) < numThread)
				{
					for (int pid : island)
					{
						set_vCoord(pid, deleteresult);
					}
				}
			}
		}
	}

	// 获取邻域点
	void PointImage::get_point_around(std::vector<int>& pointIdSet, const int imageId, const int windowRange, const float disThread, const bool isDepth)
	{
		pointIdSet.clear();
		const int width = _imageWidth;
		const int height = _imageHeight;
		
		int y = imageId / width;
		int x = imageId - y * width;
		const Eigen::Vector3f& centerPt = get_vCoord(imageId);
		
		if (std::abs(centerPt[0]) < 1e-5 && std::abs(centerPt[1]) < 1e-5 && std::abs(centerPt[2]) < 1e-5)
		{
			return;
		}
		
		for (int dy = -windowRange; dy <= windowRange; ++dy)
		{
			for (int dx = -windowRange; dx <= windowRange; ++dx)
			{
				if (dx == 0 && dy == 0)
				{
					continue;
				}
				
				int nx = x + dx;
				int ny = y + dy;
				if (nx < 0 || nx >= width || ny < 0 || ny >= height)
				{
					continue;
				}
				
				int nid = ny * width + nx;
				const Eigen::Vector3f& npt = get_vCoord(nid);
				if (std::abs(npt[0]) < 1e-5 && std::abs(npt[1]) < 1e-5 && std::abs(npt[2]) < 1e-5)
				{
					continue;
				}
				
				float dist;
				if (isDepth)
				{
					dist = std::abs(npt[2] - centerPt[2]);
				}
				else
				{
					dist = (npt - centerPt).norm();
				}
				
				if (dist < disThread)
				{
					pointIdSet.push_back(nid);
				}
			}
		}
	}

	// 保存最大岛
	void PointImage::save_max_island(const std::vector<std::vector<int>>& islandRecord)
	{
		if (islandRecord.empty())
		{
			return;
		}
		
		// 找到最大的岛
		size_t maxSize = 0;
		size_t maxIdx = 0;
		for (size_t i = 0; i < islandRecord.size(); ++i)
		{
			if (islandRecord[i].size() > maxSize)
			{
				maxSize = islandRecord[i].size();
				maxIdx = i;
			}
		}
		
		// 删除其他岛
		for (size_t i = 0; i < islandRecord.size(); ++i)
		{
			if (i != maxIdx)
			{
				for (int pid : islandRecord[i])
				{
					set_vCoord(pid, Eigen::Vector3f::Zero());
				}
			}
		}
	}

	// 判断是否为边缘
	bool PointImage::is_edge(const Eigen::Vector3f& pointCenter, const int idX, const int idY, const float disThread)
	{
		const int width = _imageWidth;
		const int height = _imageHeight;
		
		// 检查邻域点
		int neighborCount = 0;
		for (int dy = -1; dy <= 1; ++dy)
		{
			for (int dx = -1; dx <= 1; ++dx)
			{
				if (dx == 0 && dy == 0)
				{
					continue;
				}
				
				int nx = idX + dx;
				int ny = idY + dy;
				if (nx < 0 || nx >= width || ny < 0 || ny >= height)
				{
					continue;
				}
				
				int nid = ny * width + nx;
				const Eigen::Vector3f& npt = get_vCoord(nid);
				if (std::abs(npt[0]) < 1e-5 && std::abs(npt[1]) < 1e-5 && std::abs(npt[2]) < 1e-5)
				{
					continue;
				}
				
				float dist = (npt - pointCenter).norm();
				if (dist < disThread)
				{
					++neighborCount;
				}
			}
		}
		
		// 如果邻域点数量少，认为是边缘
		return neighborCount < 8;
		//return false;
	}

	// 获取边缘邻域
	void PointImage::get_edge_around(std::vector<int>& idRecord, const int pointId)
	{
		idRecord.clear();
		const int width = _imageWidth;
		const int height = _imageHeight;
		
		int y = pointId / width;
		int x = pointId - y * width;
		const Eigen::Vector3f& centerPt = get_vCoord(pointId);
		
		// 检查8邻域
		for (int dy = -1; dy <= 1; ++dy)
		{
			for (int dx = -1; dx <= 1; ++dx)
			{
				if (dx == 0 && dy == 0)
				{
					continue;
				}
				
				int nx = x + dx;
				int ny = y + dy;
				if (nx < 0 || nx >= width || ny < 0 || ny >= height)
				{
					continue;
				}
				
				int nid = ny * width + nx;
				const Eigen::Vector3f& npt = get_vCoord(nid);
				if (std::abs(npt[0]) < 1e-5 && std::abs(npt[1]) < 1e-5 && std::abs(npt[2]) < 1e-5)
				{
					continue;
				}
				
				// 如果距离较远，认为是边缘点
				float dist = (npt - centerPt).norm();
				if (dist > 1e-3f)  // 阈值可调
				{
					idRecord.push_back(nid);
				}
			}
		}
	}

