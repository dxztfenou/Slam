#ifndef ICLOUD_H
#define ICLOUD_H


namespace RegistrationTest
{
	//只作内部调试使用(因此对效率无要求)。用来输出点云、stl数据
	class ICloud
	{
	public:
		virtual ~ICloud(){}
		/**	@brief			获取原始点云数据
		*	@param[in]		frameId				帧号
		*	@param[out]		buf					数据输出，3个float一组表示一个点，如果needNormal为true，则按照p1-n1-p2-n2-p3-n3...-pm-nm排列
		*   @oaram[in]		needNormal			是否含有法向
		*	@return			int
		*/
		virtual int get_cloud(int frameId, std::vector<float>& buf, bool needNormal, bool needColor) = 0;
		/**	@brief			格式与stl文件类似;带normal时，每一个点都有对应法向
		*	@param[in]		frameId				帧号
		*	@param[out]		buf					数据输出，3个float一组表示一个点，如果needNormal为true，则按照p1-n1-p2-n2-p3-n3...-pm-nm排列，三个点表示一个三角形
		*   @oaram[in]		needNormal			是否含有法向
		*	@return			int
		*/
		virtual int get_mesh(int frameId, std::vector<float>& buf, bool needNormal) = 0;
		//总帧数
		/**	@brief			总帧数
		*	@return			int
		*/
		virtual int cloud_sz() = 0;

		//是否有额外通道
		virtual bool has_normal() = 0;
		virtual bool has_color() = 0;
	};

}



#endif
