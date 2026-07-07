/*************************************************
* \brief 该文件定义该工程的所有算法接口
* \note  该工程主要是用于记录相机重建得到的点，用于坐标转换和求法向
**************************************************/


#ifndef ALGORITHM_COMMON_BASE_POINTIMAGE_H
#define ALGORITHM_COMMON_BASE_POINTIMAGE_H

#include "Cloud.h"
//#include "Image.h"
#include "CameraInParam.h"
#include "CloudWithWeight.h"
#include <sstream>
#include <fstream>
#include <limits>
#include <iostream>
#include <execution>

	// 序列化和数据读取相关前向声明（已排除，但保留注释）
	// ReadAble 和 WriteAble 用于序列化/反序列化操作
	// class ReadAble;   // 序列化读取接口的前向声明
	// class WriteAble;  // 序列化写入接口的前向声明
	class DepthImage;  // 前向声明，用于函数声明
	/** \brief 深度图类
	 *  \note  不存在的点，法向量，颜色用(0,0,0)来表示
	 */
	class PointImage : public Cloud
	{
	public:
		PointImage() :_imageHeight(0), _imageWidth(0)
		{
			_rtGlobal.set_identity();
			_hasWeight = false;
            std::vector<float>().swap(_weight);
            _sampleX = _sampleY = 0;
			_cameraInParam.set_param(0, 0, 0, 0);
			_type = ObjectType_POINTIMAGE;
		}
		



		inline void reset_type() override { _type = ObjectType_POINTIMAGE; }

		//assignment operator		
		/**  \brief 返回点图是否带有权重属性
		*/
		inline bool is_enable_vWeight() const
		{ return _hasWeight;} 

		/**  \brief 使该点图带上各点权重的属性,并且将该属性之前所有的值清空，用之前一定看清楚，否则之前已经算好的值会被清空
		*/
		void enable_vWeight();

		/**  \brief 关闭该点图各点权重的属性
		*/
		void disable_vWeight();

		/**  \brief 计算这张点图中的有效点数
		*/
		int count_vaildNum() const;

		/** \brief 计算这张点图的重心
		*   \param[out] cloudFocuse                   点图的重心
		*/
		void count_focuse(Eigen::Vector3f&cloudFocuse) const;


		/**  \brief 计算单片点有效点个数以及该片点的重心
		*   \param[out] cloudFocuse                   点图的重心
		*   \param[out] vaildNum                      点图的有效点个数
		*/
		void count_focuse_vaildNum(int&vaildNum, Eigen::Vector3f&cloudFocuse) const;

		/**  \brief 必须初始化对象，只分配空间。但不赋值
		*   \param[in] x                             点图的宽
		*   \param[in] y                             点图的高
		*   \param[in] camParInput                   重建这张点图相机的内参数
		*   \param[in] sample                        点图的采样率，默认X和Y方向的采样率是相同的
		*   \param[in] leftUpCoor                      当前系统中，图像左上角在像平面坐标系中的坐标值。目前标定默认为（-0.5 ， -0.5）
		*/
		void ini(const int x, const int y, const CameraInParam&camParInput, const int sample , const Eigen::Vector2f& leftUpCoor = Eigen::Vector2f(-0.5 , -0.5));


		/**  \brief 必须初始化对象，只分配空间。但不赋值
		*   \param[in] x                             点图的宽
		*   \param[in] y                             点图的高
		*   \param[in] camParInput                   重建这张点图相机的内参数
		*   \param[in] sampleX                       点图的采样率，点图在X方向上的采样率
		*   \param[in] sampleY                       点图的采样率，点图在Y方向上的采样率
		*   \param[in] leftUpCoor                      当前系统中，图像左上角在像平面坐标系中的坐标值。目前标定默认为（-0.5 ， -0.5）
		*/
		void ini(const int x, const int y, const CameraInParam&camParInput, const int sampleX, const int sampleY, const Eigen::Vector2f&leftUpCoor = Eigen::Vector2f(-0.5, -0.5));

		/**  \brief 只初始化点图大小，采样率和相机参数可以后续赋值
		*   \param[in] x                             点图的宽
		*   \param[in] y                             点图的高
		*/
		void ini(const int x, const int y);

		/**  \brief 将类的点和法向都置为0
		*/
		void setZero();

		/**  \brief 将无法计算法线的点全部置0
		*/
		void delete_point_without_normal();

		/**  \brief 将点图变换回原始相机坐标系
		*/
		void to_ori_coor();


		/**  \brief 仅对深度图长宽以及相应的元素进行初始化
        *   \param[in] width                                鏂拌缃殑鍥剧墖鐨勫搴?
        *   \param[in] height                               鏂拌缃殑鍥剧墖鐨勯珮搴?
        */
		void reset_resolution_only(const int width, const int height);


		/**  \brief 更新点的法向量使用计算Eigen的方式，使用tbb并行,为保证法向朝向的正确，必须保证当前相机的坐标系是正确的set_rt（）
		*   \param[in] range                                求法向时拟合平面的邻域大小
		*   \param[in] vaildThread                          求法向时临域内部有效点个数大于该阈值才可计算
		*   \param[in] depthDiff                            该参数意为在拟合平面求取法向时，中心点和领域点Z方向的差距应该小于depthDiff，才能参与拟合
		*/
		void update_VNrv(const int range, const int vaildThread , const float depthDiff);


		/**  \brief 用于对当前点进行刚体变换，只对有效点进行。所谓无效点（abs(point（0))<1e-5 && abs(point(1)) < 1e-5 && abs(point(2) , 1e-5）
		*   \param[in] rt                            对点云做刚体变换时的rt
		*/
		virtual void rigid_transformation(const RigidMatrix& rt);

		///////////////////////////////////////////////////////////////////内存管理
		///清空内存
		virtual void clear() override;
		///把删除的数据空间释放出来
		virtual void squeeze(bool disable_flag = true) override;

		////////////////////////////////////////////////////////////////////operator
		///获取模型包围盒
		virtual void get_boundBox(Eigen::Vector3f& boxMin, Eigen::Vector3f& boxMax) const override;

		///验证数据是否合法
		virtual bool is_legal() const override;
		///修补不合法数据
		virtual void repair_illegal() override;


		/**  \brief 获取当前点云所在的坐标系
		*/
		inline const RigidMatrix&get_rt() const{ return _rtGlobal;}


		/**  \brief 找到点图上的边缘点，并且将这些边缘点flag标记为true，这些边缘点不是严格意义上的边缘点，对于图形内部的小孔有免疫性
		*   \param[in] range                        表示找到这些点的range环临域
		*   \param[in] disThread                    判断是否临域的距离阈值。
		*   \param[in] pointNumThread               边缘长度阈值，边缘长度大于这个值才被判定为边缘点
		*/
		void find_egde_point(const int range, const float disThread , const int pointNumThread);

		/**  \brief 获取这张点图的宽度
		*/
		inline const int get_image_width() const { return _imageWidth; }

		/**  \brief 获取这张点图的高度
		*/
		inline const int get_image_height() const{ return _imageHeight; }

		/**  \brief 当输入的点图不是在原始相机坐标系之下时，需要从外部输入当前点所在的rt
		*   \param[in] rt                            当前点所在的坐标系相对于全局坐标系的rt
		*/
		void set_rt(const RigidMatrix& rt){ _rtGlobal = rt; }

		/**  \brief 获取id = Y*_imageWidth + X的点
		*   \param[in] x                             该点在图片上X轴的位置
		*   \param[in] y                             该点在图片上Y轴的位置
		*/
		inline const Eigen::Vector3f&get_point(const int x, const int y) const
		{
			int id = y*_imageWidth + x;
			return(get_vCoord(id));
		}

		/**  \brief 获取id = Y*_imageWidth + X的点
		*   \param[in] x                             该点在图片上X轴的位置
		*   \param[in] y                             该点在图片上Y轴的位置
		*/
		inline Eigen::Vector3f&get_point(const int x, const int y)
		{
			int id = y*_imageWidth + x;
			return(get_vCoord(id));
		}


		/**  \brief 获取id = Y*_imageWidth + X的法向
		*   \param[in] x                             该点在图片上X轴的位置
		*   \param[in] y                             该点在图片上Y轴的位置
		*/
		inline const Eigen::Vector3f&get_normal(const int x, const int y) const
		{
			int id = y*_imageWidth + x;
			return(get_vNrv(id));
		}

		/**  \brief 获取id = Y*_imageWidth + X的法向
		*   \param[in] x                             该点在图片上X轴的位置
		*   \param[in] y                             该点在图片上Y轴的位置
		*/
		inline Eigen::Vector3f&get_normal(const int x, const int y)
		{
			int id = y*_imageWidth + x;
			return(get_vNrv(id));
		}

		/**  \brief 获取id = Y*_imageWidth + X的颜色
		*   \param[in] x                             该点在图片上X轴的位置
		*   \param[in] y                             该点在图片上Y轴的位置
		*/
		inline const Eigen::Vector3f&get_color(const int x, const int y) const
		{
			int id = y*_imageWidth + x;
			return get_vColor(id);
		}
		
		inline Eigen::Vector3f& get_color(const int x, const int y) {
			int id = y * _imageWidth + x;
			return get_vColor(id);
		}

		/**  \brief 获取id = Y*_imageWidth + X的点的权重
		*   \param[in] x                             该点在图片上X轴的位置
		*   \param[in] y                             该点在图片上Y轴的位置
		*/
		inline float get_vWeight(const int x , const int y) const
		{
			int id = y*_imageWidth + x;
			return _weight[id];
		}

		inline float get_vWeight(const int id) const
		{
			return _weight[id];
		}

		/**  \brief 拷贝一份的vWeight
		*/
		inline std::vector<float>&get_vWeights()
		{
			return _weight;
		}

		inline const std::vector<float>& get_vWeights() const
		{
			return _weight;
		}

		/**  \brief 设置id = Y*_imageWidth + X的点的权重
		*   \param[in] x                             该点在图片上X轴的位置
		*   \param[in] y                             该点在图片上Y轴的位置
		*/
		inline void set_vWeight(const int x , const int y , const float value)
		{
			int id = y*_imageWidth + x;
			_weight[id] = value;
		}

		inline void set_vWeight(const int id , const float value)
		{
			_weight[id] = value;
		}

		/**  \brief 一次性批量设置点图权重
		*/
		inline void set_vWeights(const std::vector<float>&sourceData)
		{
			enable_vWeight();
			if (sourceData.size() != static_cast<size_t>(_imageWidth * _imageHeight)) {
				std::cout << "输入数据大小与图像尺寸不匹配" << std::endl;
				return;
			}
			_weight = sourceData;
		}


		/**  \brief 设置id = Y*_imageWidth + X的点
		*   \param[in] x                             该点在图片上X轴的位置
		*   \param[in] y                             该点在图片上Y轴的位置
		*   \param[in] point                         输入的点
		*/
		inline void set_point(const int x, const int y, const Eigen::Vector3f&point)
		{
			int id = y*_imageWidth + x;
			set_vCoord(id, point);
		}

		/**  \brief 设置id = Y*_imageWidth + X的法向
		*   \param[in] x                             该点在图片上X轴的位置
		*   \param[in] y                             该点在图片上Y轴的位置
		*   \param[in] normal                        输入的法向
		*/
		inline void set_normal(const int x, const int y, const Eigen::Vector3f&normal)
		{
			int id = y*_imageWidth + x;
			set_vNrv(id, normal);
		}

		/**  \brief 设置id = Y*_imageWidth + X的颜色
		*   \param[in] x                             该点在图片上X轴的位置
		*   \param[in] y                             该点在图片上Y轴的位置
		*   \param[in] color                         输入的颜色
		*/
		inline void set_color(const int x, const int y, const Eigen::Vector3f&color)
		{
			int id = y*_imageWidth + x;
			set_vColor(id, color);
		}

		/**  \brief 计算法相的tbb接口，不可调用
		*   \param[in] range                                求取法向时，拟合平面领域大小
		*   \param[in] pN                                   点在线性位置上的id
		*   \param[in] vaildThread                          求法向时临域内部有效点个数大于该阈值才可计算
		*   \param[in] depthDiff                            该参数意为在拟合平面求取法向时，中心点和领域点Z方向的差距应该小于depthDiff，才能参与拟合
		*/
		void countNormal_eigen_tbb(const int range, const int pN, const float depthDiff, const int vaildThread , const std::vector<int>&vaildPointSet);

		/**  \brief 获取当前点图设备内参
		*/
		inline const CameraInParam&get_camPar() const{ return _cameraInParam;}

		/**  \brief 设置当前点图设备内参
		*   \param[in] camearInPar                          重新设置当前点图的相机内参
		*/
		void set_camPar(const CameraInParam camearInPar)
		{
			_cameraInParam = camearInPar;
		}

		/**  \brief 获取过x，y这个像素和光线的线的方向，该向量未归一化，其中Z方向为1。
		*   \param[in] x                                     像素x方向坐标
		*   \param[in] y                                     像素y方向坐标
		*/
		inline Eigen::Vector3f get_ray_direct(const int x, const int y) const
		{
			float _viewRadialX = get_viewRadialX();
			float _viewRadialY = get_viewRadialY();
			return Eigen::Vector3f(
				(x + _viewRadialX - (float)_cameraInParam.get_cx()) / (float)_cameraInParam.get_fx(),
				(y + _viewRadialY - (float)_cameraInParam.get_cy()) / (float)_cameraInParam.get_fy(),
				1.0f
			);
		}

		/**  \brief 获取过x，y这个像素和光线的线的方向，该向量未归一化，其中Z方向为1。
		*   \param[in] pointId                               该点的在整个数组中的Id
		*/
		inline Eigen::Vector3f get_ray_direct(const int pointId) const
		{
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
		inline int get_sampleX() const 
		{
			return _sampleX;
		}

		inline int get_sampleY() const
		{
			return _sampleY;
		}
		
		/**  \brief 以距离为原则，删除单幅面数据中的孤岛
		*   \param[in] findRange                               查找临域的大小
		*   \param[in] disThread                               距离阈值
		*   \param[in] numThread                               判断孤岛的阈值，孤岛中点个数小于该值则认为是孤岛
		*   \                                                  如果该值为0则表示只保留最大的那个岛。
		*/
		void delete_island(const int findRange , const float disThread , const int numThread);


		/**  \brief 以深度为原则，删除单幅面数据中的孤岛
		*   \param[in] findRange                               查找临域的大小
		*   \param[in] disThread                               深度距离阈值
		*   \param[in] numThread                               判断孤岛的阈值，孤岛中点个数小于该值则认为是孤岛
		*   \                                                  如果该值为0则表示只保留最大的那个岛。
		*/
		void delete_island_through_depth(const int findRange, const float disThread, const int numThread , Eigen::Vector3f deleteResult = Eigen::Vector3f(0 ,0 ,0));

		/**  \brief 将被标记的点置为0
		*/
		void delete_point_flaged(const Eigen::Vector3f deleteResult = Eigen::Vector3f(0, 0, 0));
		

		inline float get_viewRadialX() const{ return float((0.5 + _leftUpCoor(0))/ _sampleX); }///<_leftUpCoor(0)/sample + 1/(2*sample)
		inline float get_viewRadialY() const{ return float((0.5 + _leftUpCoor(1))/ _sampleY); }///<_righeUpCoor(1)/sample + 1/(2*sample)

		/**  \brief 计算某个指定点的法向
		*   \param[in] imageX                                   某个点的X坐标
		*   \param[in] imageY                                   某个点的Y坐标
		*   \param[in] vaildThread                              邻域内有效点个数，如果点个数小于该值则不计算其法向
		*   \param[in] depthDiff                                邻域内有效点之间的深度差，如果大于该值则认为该点非邻域
		*   \param[in] range                                    拟合法向的窗口半径
		*/
		void count_point_normal(const int imageX, const int imageY, const int range, const int vaildThread, const float depthDiff);

		inline void set_sampleX(const int sampleX)
		{
			_sampleX = sampleX;
		}

		inline void set_sampleY(const int sampleY)
		{
			_sampleY = sampleY;
		}

		
		/**  \brief 把pointImage计算得到的结果在一张图片上展示出来，这张图片必须是用于计算这张点图的图片,图片必须是float类型
		*   \param[in] Image                                    计算点图的原始图片
		*/
		void draw_pointImage_on_pic(const float*sourceImage , const std::string&outputpath);


		/**  \brief 判断这片点云上有多少百分比的点属于一个最大的平面
		*   \param[in] planeRata                                   某个平面上点云的百分比占比
		*   \param[in] planeThreshold                              判定一个点是否在一个平面上的距离阈值
		*/
		void plane_detect(float&planeRata , const float planeThreshold , const int sampleRataInput = 16) const;

		/**	\brief 检测点云中最大平面，给出最大平面内点的索引
		*	\param[in] sampleNum								采样作为检测点的数量，从这些点开始检测平面
		*	\param[in] planeDisThreshold						点到平面的距离阈值，小于该距离被认为是平面内的点
		*	\param[in] nrvAngleThreshold						点法向和平面法向的夹角阈值，小于该角度被认为是平面内的点
		*	\param[in] inlinersNum								平面内点数大于该点数的认为是平面
		*	\param[out] pointIdOfPlane							最大平面内点的索引
		*	\param[in] pointIdOfPlane							并行核数
		*/
		void plane_detect(int sampleNum, float planeDisThreshold, float nrvAngleThreshold, const int inlinersNum, std::vector<int>& pointIdOfPlane, int codeNum = 1);

		const Eigen::Vector2f& get_leftupcoor() const
		{
			return _leftUpCoor;
		}

		/** \brief 查找AI分割产生的数据边缘
			\param[in]	roi					图像原始边框, wMin,wMax,hMin,hMax
			\param[out] edgeIndex			找到的边界像素索引，Vector2i 为u v
			\param[in]	codeNum				并行的核数
			\param[in]	flag				要查找的边缘标记，1：牙齿；2：牙龈；0：所有分割边缘
		*/
		bool find_boundary_of_AI_segmented(const Eigen::Vector4i& roi, std::vector<Eigen::Vector2i>& edgeIndexUV, 
			const int codeNum, char flag = 0, bool isDebug = false);

		/** \brief 删除AI分割后边界不干净的孤岛
			\note 依据ROI只处理AI分割数据新产生的边缘
			\param[in] roi					图像原始边框, wMin,wMax,hMin,hMax
			\param[in] deleteThreshold		删除的阈值
			\param[in] codeNum				并行的核数
		*/
		void delete_island_after_AI_segmented(const Eigen::Vector4i& roi, const int deleteThreshold, int codeNum);

		/** \brief 降低AI分割后的边界邻域数据的权重
			\param[in]	roi					图像原始边框, wMin,wMax,hMin,hMax
			\param[in]	codeNum				并行的核数
			\param[in]	ring				降低邻域权重的环数
			\param[in]	flag				要查找的边缘标记，1：牙齿；2：牙龈；0：所有分割边缘
		*/
		void reduce_weight_of_AI_segmented_boundary_neight_points(const Eigen::Vector4i& roi, const int codeNum, int ring, char flag = 0);

		/** \brief 对深度图进行高斯平滑
		*   \param[in] smoothWin                       高斯傳窗口
		*   \param[in] depthThreadHole                 判斷是否臨近域的距離與之
		*   \param[in] coreValue                       高斯標準差
		*/
		void gaussian_smooth(const int smoothWinSize, const float depthThreadHole, const float coreValue);

		PointImage& operator=(const PointImage& other) = default;

		PointImage(const PointImage& other) = default;
		PointImage(PointImage&& other) NOEXCEPT;
		PointImage& operator=(PointImage&& other);
		
		//////////////////////////////////////////////////////序列化相关（已排除）
		// 以下函数用于序列化/反序列化 PointImage 对象
		// 序列化：将对象转换为字节流，用于数据持久化、网络传输等
		// 
		// void read_archive(ReadAble& is);   // 从序列化流读取 PointImage 数据
		// void write_archive(WriteAble& os) const;  // 向序列化流写入 PointImage 数据
		//
		// 序列化内容包括：
		//   - BaseData 成员（_type, _id, _isInMemory, _isEncryption）
		//   - Cloud 成员（顶点坐标、法向量、颜色、标志位等）
		//   - PointImage 特有成员（_imageWidth, _imageHeight, _rtGlobal, _cameraInParam, _sampleX, _sampleY, _hasWeight, _weight, _leftUpCoor）
		//
		// // added for packed data（打包数据相关，已排除）
		// bool read_packed_data(void *pdata, uint32_t sz);   // 从打包数据读取
		// bool write_packed_data(void **ppdata, uint32_t& sz);  // 向打包数据写入

		std::string print_self(char line_end = '\n') const;

		void set_leftupcoor(const Eigen::Vector2f& lefupcoor) 
		{
			_leftUpCoor = lefupcoor;
		}

 	private:

		/**  \brief 以深度为原则，删除单幅面数据中的孤岛
		*   \param[in] findRange                               查找临域的大小
		*   \param[in] disThread                               深度距离阈值
		*   \param[in] numThread                               判断孤岛的阈值，孤岛中点个数小于该值则认为是孤岛
		*   \                                                  如果该值为0则表示只保留最大的那个岛。
		*   \param[in] isDepth                                 是否通过深度的差值来判断这个点是否为一个团的
		*/
		void delete_core_function(const int findRange, const float disThread, const int numThread, const bool isDepth , const Eigen::Vector3f&deleteresult);


		/**  \brief 删除孤岛配套函数
		*   \param[in] pointIdSet                              该变量记录了将被删除的点的id
		*   \param[in] imageId                                 当前点id
		*   \param[in] windowRange                             查找临域点的半径 在像素上N*N的窗口
		*   \param[in] disThread                               判断点是否为临域的距离阈值
		*   \param[in] isDepth                                 是否通过深度的差值来判断这个点是否为一个团的，如果不用深度则直接用点之间的距离作为判断阈值
		*/
		void get_point_around(std::vector<int>&pointIdSet, const int imageId, const int windowRange, const float disThread , const bool isDepth);

		/**  \brief 用于找出最大的那个岛，并且将其他的岛的点都删除的函数
		*   \param[in] islandRecord                            用于记录的变量
		*/
		void save_max_island(const std::vector<std::vector<int> >&islandRecord);

		/**  \brief 确定该边缘是否为最大边缘
		*   \param[in] idX                                     当前点的X坐标
		*   \param[in] idY                                     当前点的Y坐标
		*   \param[in] disThread                               判断是否为邻域的距离阈值
		*/
		bool is_edge(const Eigen::Vector3f&pointCenter , const int idX, const int idY, const float disThread);


		/**  \brief 用于查找边缘的点个数统计的函数
		*   \param[in] idRecord                                记录了着一团边缘点id的vector
		*   \param[in] pointId                                 当前收索点的ID
		*/
		void get_edge_around(std::vector<int>&idRecord , const int pointId);

 		int _imageWidth;///< 深度图的宽度
 		int _imageHeight;///< 深度图的高度
 		RigidMatrix _rtGlobal;///< 当前点云到新的坐标系的RT。局部坐标系到全局坐标系的RT
		CameraInParam _cameraInParam;///< 重建当前片点的相机的内参数
		int _sampleX;///<这张点图在X方向上的采样率
		int _sampleY;///<这张点图在Y方向上的采样率
		bool _hasWeight;///<点图是否带有权重属性的标致量
		std::vector<float>_weight;///<单个点对应的权重
		Eigen::Vector2f _leftUpCoor;///<在当前坐标系下左相机左上角的坐标值
	};

#endif//ALGORITHM_COMMON_BASE_DEPTH
