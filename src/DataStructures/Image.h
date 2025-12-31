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



#endif //ALGORITHM_COMMON_IMAGE_H