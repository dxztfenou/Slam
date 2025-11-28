/***********************************************
 * 定义图片类
 ***********************************************/

#ifndef ALGORITHM_COMMON_IMAGE_H
#define ALGORITHM_COMMON_IMAGE_H

#include "Traits.h"
// 元数据相关头文件（已排除，但保留注释）
// Property 用于存储图片的额外元数据（可选功能）
// #include "Property.h"
// 序列化相关头文件（已排除，但保留注释）
// ArchiveCrossPlatform 用于跨平台序列化
// #include "../DataArchive/ArchiveCrossPlatform.h"

namespace Algorithm
{
	// 序列化和数据读取相关前向声明（已排除，但保留注释）
	// ReadAble 和 WriteAble 用于序列化/反序列化操作
	// class ReadAble;   // 序列化读取接口的前向声明
	// class WriteAble;  // 序列化写入接口的前向声明
	///图片类型
	enum ImageType
	{
		ImageType_Grey = 1, ///< 灰度图
		ImageType_RGB = 3   ///< RGB三通道图
	};

	/** \brief pixel类型的Traits
	 *  Type表示图片的类型,可以选择ImageType_Grey或者ImageType_RGB。
	 *  T表示存储图片的数据类型,可以选择float或者uchar。如果是float，范围[0,1)。如果是uchar，范围[0,255)
	 */
	template<int Type, typename T>
	class PixelTraits 
	{
	public:
		typedef Eigen::Matrix<T, Type, 1> PixelType;
	};

	template<typename T>
	class PixelTraits<ImageType_Grey, T> 
	{
	public:
		typedef T PixelType;
	};

	/** \brief 图片类
	 *  Type表示图片的类型,可以选择ImageType_Grey或者ImageType_RGB。
	 *  T表示存储图片的数据类型,可以选择float或者uchar。如果是float，范围[0,1)。如果是uchar，范围[0,255)
	 */
	template<int Type, typename T>
	class Image
	{
	public:
		typedef typename PixelTraits<Type, T>::PixelType PixelType;
		typedef Eigen::Matrix<PixelType, Eigen::Dynamic, Eigen::Dynamic> ImageData;

		////////////////////////////////////////////////////////构造函数和析构函数
		Image() {}
		Image(int h, int w) { set_size(h, w); }
		explicit Image(const ImageData& data): _data(data) {}
		Image(const Image&) = default;
		Image(Image&& other)
		{
			_data = std::move(other._data);
			// 元数据相关成员（已排除）
			// _property = std::move(other._property);
		}
		Image& operator=(const Image&) = default;
		Image& operator=(Image&& other)
		{
			_data = std::move(other._data);
			// 元数据相关成员（已排除）
			// _property = std::move(other._property);
			return *this;
		}
		//////////////////////////////////////////////////////序列化相关（已排除）
		// 以下函数用于序列化/反序列化 Image 对象
		// 序列化：将对象转换为字节流，用于数据持久化、网络传输等
		// 
		// inline void read_archive(ReadAble& is);   // 从序列化流读取 Image 数据
		// inline void write_archive(WriteAble& os) const;  // 向序列化流写入 Image 数据

		////////////////////////////////////////////////////////height width channel
		void set_size(int h, int w) { _data.resize(h, w); }
		void set_constant(const PixelType& px) {
			int	nW	= get_width();
			int	nH	= get_height();
			for (int v = 0; v < nH; ++v) {
				for (int u = 0; u < nW; ++u)
					_data(v, u)	= px;
			}
		}
		int get_height() const { return (int)_data.rows(); }
		int get_width() const { return (int)_data.cols(); }

		///获得图片通道数目
		static int get_channel_num() { return Type; }

		///////////////////////////////////////////////////////access and modify
		const ImageData& get_data() const { return _data; }
		ImageData& get_data() { return _data; }
		///i代表高，j代表宽
		const PixelType& get_pixel(int i, int j) const { return _data(i, j); }
		PixelType& get_pixel(int i, int j) { return _data(i, j); }
		void set_pixel(int i, int j, const PixelType& p) {  _data(i, j) = p; }
		const PixelType& operator()(int i, int j) const { return _data(i, j); }
		PixelType& operator()(int i, int j) { return _data(i, j); }

		//////////////////////////////////////////////////////Property（元数据功能，已排除）
		// Property 用于存储图片的额外元数据（如字符串、数值等）
		// 使用示例：
		//   image.get_property().set_data(std::string("图片名称"));
		//   image.get_property().set_data(1234567890.0);
		//
		// Property& get_property();  // 获取属性（可写）
		// const Property& get_property() const;  // 获取属性（只读）

	protected:
		ImageData _data;  ///< 图片的像素数据
		// 元数据相关成员变量（已排除，但保留注释）
		// Property _property;	///< 属性，存储图片的额外元数据
	};

	// 序列化相关函数实现（已排除）
	// 以下函数用于序列化/反序列化 Image 对象
	// 序列化：将对象转换为字节流，用于数据持久化、网络传输等
	//
	// template <int Type, typename T>
	// void Image<Type, T>::read_archive(ReadAble& is)
	// {
	//     // 从序列化流读取 Image 数据
	//     // 读取顺序：
	//     //   1. 版本标志（用于兼容旧版本）
	//     //   2. 版本号
	//     //   3. 图片数据（_data）
	//     //   4. 属性数据（_property，如果版本 >= 1）
	//     // 使用 StreamOptionCrossPlatform 进行跨平台序列化
	//     auto pos = is.tellg();
	//
	//     int32_t flag = -1;
	//     uint64_t version = 1;
	//     StreamOptionCrossPlatform::operator>>(is, flag);
	//     if (flag >= 0)
	//     {
	//         version = 0; // 旧版本
	//         is.seekg(pos);
	//     }
	//     else
	//     {
	//         StreamOptionCrossPlatform::operator>>(is, version);
	//     }
	//     if (version > 1)
	//         return; // 目前Image没有大于1的版本号
	//
	//     StreamOptionCrossPlatform::operator>>(is, _data);
	//     if (version == 1)
	//         _property.read_archive(is);
	// }
	//
	// template <int Type, typename T>
	// void Image<Type, T>::write_archive(WriteAble& os) const
	// {
	//     // 向序列化流写入 Image 数据
	//     // 写入顺序：
	//     //   1. 版本标志（-1）
	//     //   2. 版本号（1）
	//     //   3. 图片数据（_data）
	//     //   4. 属性数据（_property）
	//     // 使用 StreamOptionCrossPlatform 进行跨平台序列化
	//     int32_t flag = -1;
	//     uint64_t version = 1;
	//     StreamOptionCrossPlatform::operator<<(os, flag);
	//     StreamOptionCrossPlatform::operator<<(os, version);
	//     StreamOptionCrossPlatform::operator<<(os, _data);
	//     _property.write_archive(os);
	// }

	typedef Image<ImageType_Grey, unsigned char> ImageGreyb;
	typedef Image<ImageType_Grey, float> ImageGreyf;
	typedef Image<ImageType_RGB, unsigned char> ImageRGBb;  ///< 三个通道分别是BGR
	typedef Image<ImageType_RGB, float> ImageRGBf;  ///< 三个通道分别是BGR

	//算法内部临时变量
	typedef Image<ImageType_Grey, double> ImageGreyd;
	typedef Image<ImageType_RGB, double> ImageRGBd;  ///< 三个通道分别是BGR

	/// 相机无畸变内参
	class COMMON_API CameraInParam
	{
	public:
		//////////////////////////////////////////////////////序列化相关（已排除）
		// 以下函数用于序列化/反序列化 CameraInParam 对象
		// 
		// inline void read_archive(ReadAble& is);   // 从序列化流读取相机内参
		// inline void write_archive(WriteAble& os) const;  // 向序列化流写入相机内参
		void set_param(double fx, double fy, double cx, double cy) {
			_fx = fx;  _fy = fy; _cx = cx; _cy = cy;
		}
		double get_fx() const { return _fx; }
		double get_fy() const { return _fy; }
		double get_cx() const { return _cx; }
		double get_cy() const { return _cy; }

		///空间坐标转化为图像坐标
		inline void point_to_image(const Eigen::Vector3f& coord, Eigen::Vector2& imageCoord) const;
		inline void point_to_image(const Eigen::Vector3d& coord, Eigen::Vector2d& imageCoord) const;
		///图像坐标转化为空间坐标
		inline void image_to_point(const Eigen::Vector2& imageCoord, Scalar z, Eigen::Vector3f& coord) const;
		inline void image_to_point(const Eigen::Vector2d& imageCoord, double z, Eigen::Vector3d& coord) const;

		///图像深度转化为三维点
		inline void depth_to_point(const float depth, const Eigen::Vector2& pixId, Eigen::Vector3f&point) const;
		inline void depth_to_point(const double depth, const Eigen::Vector2d& pixId, Eigen::Vector3d&point) const;

	protected:
		double _fx, _fy, _cx, _cy;
	};
	
	// 序列化相关函数实现（已排除）
	// inline void CameraInParam::read_archive(ReadAble& is)
	// {
	//     // 从序列化流读取相机内参
	//     // 读取顺序：_fx, _fy, _cx, _cy
	//     // 使用 StreamOptionCrossPlatform 进行跨平台序列化
	//     using StreamOptionCrossPlatform::operator>>;
	//     is >> _fx >> _fy >> _cx >> _cy;
	// }
	// 
	// inline void CameraInParam::write_archive(WriteAble& os) const
	// {
	//     // 向序列化流写入相机内参
	//     // 写入顺序：_fx, _fy, _cx, _cy
	//     // 使用 StreamOptionCrossPlatform 进行跨平台序列化
	//     using StreamOptionCrossPlatform::operator<<;
	//     os << _fx << _fy << _cx << _cy;
	// }

	inline void CameraInParam::point_to_image(const Eigen::Vector3f& coord, Eigen::Vector2& imageCoord) const
	{
		imageCoord[0] = Algorithm::Scalar(coord[0]/coord[2]*_fx + _cx);
		imageCoord[1] = Algorithm::Scalar(coord[1]/coord[2]*_fy + _cy);
	}

	inline void CameraInParam::point_to_image(const Eigen::Vector3d& coord, Eigen::Vector2d& imageCoord) const
	{
		imageCoord[0] = Algorithm::Scalar(coord[0] / coord[2] * double(_fx) + double(_cx));
		imageCoord[1] = Algorithm::Scalar(coord[1] / coord[2] * double(_fy) + double(_cy));
	}


	inline void CameraInParam::image_to_point(const Eigen::Vector2& imageCoord, Scalar z, Eigen::Vector3f& coord) const
	{
		coord[2] = z;
		coord[0] = Algorithm::Scalar((imageCoord[0] - _cx) / _fx * z);
		coord[1] = Algorithm::Scalar((imageCoord[1] - _cy) / _fy * z);
	}

	inline void CameraInParam::image_to_point(const Eigen::Vector2d& imageCoord, double z, Eigen::Vector3d& coord) const
	{
		coord[2] = z;
		coord[0] = Algorithm::Scalar((imageCoord[0] - double(_cx)) / double(_fx) * z);
		coord[1] = Algorithm::Scalar((imageCoord[1] - double(_cy)) / double(_fy) * z);
	}


	inline void CameraInParam::depth_to_point(const float depth, const Eigen::Vector2& pixId, Eigen::Vector3f&point) const
	{
		point(0) = Algorithm::Scalar(depth * (pixId(0) - _cx)/_fx);
		point(1) = Algorithm::Scalar(depth * (pixId(1) - _cy)/_fy);
		point(2) = Algorithm::Scalar(depth);
	}

	inline void CameraInParam::depth_to_point(const double depth, const Eigen::Vector2d& pixId, Eigen::Vector3d&point) const
	{
		point(0) = Algorithm::Scalar(depth * (pixId(0) - double(_cx)) / double(_fx));
		point(1) = Algorithm::Scalar(depth * (pixId(1) - double(_cy)) / double(_fy));
		point(2) = Algorithm::Scalar(depth);
	}

}//namespace

#endif //ALGORITHM_COMMON_IMAGE_H