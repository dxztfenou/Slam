#pragma once

#include <common/test/globalCallBack.h>
#include <common/baseType/Image.h>
#include <common/baseType/RangeImage.h>
#include <map>
#include <string>
#include <mutex>
#include <common/commonTool.h>
#include <memory>

// NO_SN_VIEWER is used for other platform

namespace Sn3DAlgorithm
{
namespace Viewer
{
	typedef struct
	{
		bool has;
		std::map<std::string, bool>* map;
		std::mutex* mtx;
	}ViewerCbInfo;
	struct ViewerWnd
	{
		std::shared_ptr<void> handle;
		std::function<void(void*, void*)> linkFunc;
	};

	static const char* viewerEnableStr = "sn_view_has_enable";
	static ViewerCbInfo _get_viewer_cb_info()
	{
		ViewerCbInfo ret;
		memset(&ret, 0, sizeof(ret));
#ifdef NO_SN_VIEWER
		return ret;
#else
		auto p1 = Sn3DAlgorithm::GlobalCallBacks::get_cb<ViewerCbInfo>(viewerEnableStr);
		if (!p1)
			return ret;
		auto info = p1();
		if (!info.has || !info.map || !info.map)
			return ret;
		return info;
#endif
	}
	static bool has_viewer_cb()
	{
#ifdef NO_SN_VIEWER
		return false;
#else
		auto info = _get_viewer_cb_info();
		return info.has;
#endif
	}

	static bool* __get(ViewerCbInfo info, const char* key)
	{
#ifdef NO_SN_VIEWER
		return nullptr;
#else
		if (!info.has)
			return nullptr;
		auto map = info.map;
		if (map->find(std::string(key)) == map->end())
		{
			(*map)[std::string(key)] = false;
		}
		return &map->at(std::string(key));
#endif
	}
	
	static bool key_get(const char* key)
	{
#ifdef NO_SN_VIEWER
		return false;
#else
		auto info = _get_viewer_cb_info();
		std::lock_guard<std::mutex> lck(*info.mtx);

		auto ptr = __get(info, key);
		if (!ptr)
		{
			return false;
		}
		if (!(*ptr))
		{
			Sn_Printf("[[<%s>]] is blocked.\n", key);
			return false;
		}
		return *ptr;
#endif
	}

	static bool key_set(const char* key, bool v)
	{
#ifdef NO_SN_VIEWER
		return false;
#else
		auto info = _get_viewer_cb_info();
		if (!info.has)
			return false;
		std::lock_guard<std::mutex> lck(*info.mtx);

		auto ptr = __get(info, key);
		if (!ptr)
			return false;
		*ptr = v;
		return true;
#endif
	}

	static const char* cloudCheckStr = "Viewer_CloudsEx";
	static const char* imageCheckStr = "Viewer_Images";
	static const char* staticCheckStr = "Viewer_Static";//this type has no create cmd

	//option
	static bool is_show_clouds_enable()
	{
#ifdef NO_SN_VIEWER
		return false;
#else
		if (!has_viewer_cb())
			return false;
		if (!key_get(cloudCheckStr))
			return false;
		return true;
#endif
	}
	static void enable_clouds_cb(bool v = true)
	{
#ifdef NO_SN_VIEWER
		return;
#else
		key_set(cloudCheckStr, v);
#endif
	}
	static bool is_show_images_enable()
	{
#ifdef NO_SN_VIEWER
		return false;
#else
		if (!has_viewer_cb())
			return false;
		if (!key_get(imageCheckStr))
			return false;
		return true;
#endif
	}
	static void enable_images_cb(bool v = true)
	{
#ifdef NO_SN_VIEWER
		return;
#else
		key_set(imageCheckStr, v);
#endif
	}
	static bool is_static_enable()
	{
#ifdef NO_SN_VIEWER
		return false;
#else
		if (!has_viewer_cb())
			return false;
		if (!key_get(staticCheckStr))
			return false;
		return true;
#endif
	}
	static void enable_static_cb(bool v = true)
	{
#ifdef NO_SN_VIEWER
		return;
#else
		key_set(staticCheckStr, v);
#endif
	}

	// loop func set
	static const char* loopFuncStr = "Viewer_loop";
	static void set_loop_func(std::function<void(std::vector<ViewerWnd> wnds)> func)
	{
#ifdef NO_SN_VIEWER
		return;
#else
		GlobalCallBacks::add_cb(Viewer::loopFuncStr, func);
#endif
	}
	static bool loop(std::vector<ViewerWnd> wnds)
	{
#ifdef NO_SN_VIEWER
		return false;
#else
		if (wnds.empty())
			return true;
		for (auto& t : wnds)
		{
			if (!t.handle)
			{
				printf("???????????????Some wnd is nullptr!\n");
				return false;
			}
		}
		if (!has_viewer_cb())
			return false;

		auto p1 = Sn3DAlgorithm::GlobalCallBacks::get_cb<void, std::vector<ViewerWnd>>(loopFuncStr);
		if (!p1)
			return false;
		p1(wnds);
		return true;
#endif
	}

	//function set
	static void set_show_clouds_cb(std::function<ViewerWnd(
		std::vector<const Cloud*> data,
		std::vector<RigidMatrix> rts,
		float r)> func)
	{
#ifdef NO_SN_VIEWER
		return;
#else 
		GlobalCallBacks::add_cb(Viewer::cloudCheckStr, func);
#endif
	}
	typedef std::function<void(int id, const void*& ptr, int& w, int& h, int& stride, int& channelNum)>
		ImageGetFunc;
	typedef std::function<void(int id, const void* ptr)> ImageFreeFunc;
	static void set_show_images_cb(std::function<ViewerWnd(
		int, ImageGetFunc, ImageFreeFunc, std::string)> func)
	{
#ifdef NO_SN_VIEWER
		return;
#else
		GlobalCallBacks::add_cb(Viewer::imageCheckStr, func);
#endif
	}
	typedef std::function<void(
		std::vector<const std::vector<double>*> err,
		std::vector<std::string> strs,
		std::string outputFile,
		std::string title,
		int w,
		int h,
		bool show)> ErrStaticCB;
	static void set_static_cb(ErrStaticCB func)
	{
#ifdef NO_SN_VIEWER
		return;
#else 
		GlobalCallBacks::add_cb(Viewer::staticCheckStr, func);
#endif
	}
	
	//wnd creater
	static ViewerWnd create_from_clouds(std::vector<const Cloud*> clouds, std::vector<RigidMatrix> rts, float r)
	{
#ifdef NO_SN_VIEWER
		return ViewerWnd();
#else
		if (!has_viewer_cb())
			return ViewerWnd();
		if (!key_get(cloudCheckStr))
			return ViewerWnd();

		auto p1 = Sn3DAlgorithm::GlobalCallBacks::get_cb<ViewerWnd, std::vector<const Cloud*>,
			std::vector<RigidMatrix>, float>(cloudCheckStr);
		if (!p1)
			return ViewerWnd();
		return p1(clouds, rts, r);
#endif
	}
	static ViewerWnd create_from_images(int size,ImageGetFunc gets,ImageFreeFunc frees,std::string v)
	{
#ifdef NO_SN_VIEWER
		return ViewerWnd();
#else
		if (!has_viewer_cb())
			return ViewerWnd();
		if (!key_get(imageCheckStr))
			return ViewerWnd();

		auto p1 = Sn3DAlgorithm::GlobalCallBacks::get_cb<ViewerWnd, int, ImageGetFunc, ImageFreeFunc, 
			std::string>(imageCheckStr);
		if (!p1)
			return ViewerWnd();
		return p1(size, gets, frees, v);
#endif
	}

	//////helpers
	//Cloud viewer
	static bool show_clouds(
		std::vector<const Cloud*> clouds, std::vector<RigidMatrix> rts, float r)
	{
#ifdef NO_SN_VIEWER
		return false;
#else
		return loop({ create_from_clouds(clouds, rts, r) });
#endif
	}
	static bool show_clouds(
		const std::vector<const RangeImage*>& imgs, std::vector<RigidMatrix>& drts, float r)
	{
#ifdef NO_SN_VIEWER
		return false;
#else

		std::vector<const Cloud*> cs;
		std::vector<RigidMatrix> _drts;
		for (auto& t : imgs)
			cs.push_back(t);
		for (int i = 0; i < imgs.size(); ++i)
		{
			RigidMatrix rt;
			if (drts.size() == imgs.size())
				rt = drts[i];
			_drts.push_back(rt * imgs[i]->get_rigidMatrix());
		}
		return show_clouds(cs, _drts, r);
#endif
	}
	

	//ImageViewer
	static void show_images(
		int size,
		std::vector<ImageGetFunc> gets,
		std::vector<ImageFreeFunc> frees,
		std::vector<std::string> v)
	{
#ifdef NO_SN_VIEWER
		return;
#else
		std::vector<ViewerWnd> wnds;
		for (int i = 0; i < gets.size(); ++i)
		{
			std::string tip = "";
			if (i < v.size())
				tip = v[i];
			wnds.push_back(create_from_images(size, gets[i], frees[i], tip));
			if (i >= 1)
				wnds[0].linkFunc(wnds[0].handle.get(), wnds[i].handle.get());
		}
		loop(wnds);
#endif
	}
	static void show_images(
		const std::vector<std::vector<Sn3DAlgorithm::ImageRGBb*>>& imgs,
		std::vector<std::string> v)
	{
#ifdef NO_SN_VIEWER
		return;
#else
		if (imgs.empty())
			return;
		int size = INT_MAX;
		for (auto& t : imgs)
			size = std::min((int)t.size(), size);
		if (size <= 0)
			return;
		std::vector<ImageGetFunc> gs;
		std::vector<ImageFreeFunc> frees;
		for (auto& t : imgs)
		{
			ImageGetFunc g = [t](int id, const void*& ptr, int& w, int& h, int& stride, int& channelNum)
			{
				auto& im = t[id];

				const auto& data = im->get_data();
				ptr = malloc(data.size() * 4);
				unsigned char* ds = (unsigned char*)(ptr);
				for (int r = 0; r < data.rows(); ++r)
					for (int c = 0; c < data.cols(); ++c)
					{
						auto i = r * data.cols() + c;
						ds[i * 4 + 0] = data(r, c)[2];
						ds[i * 4 + 1] = data(r, c)[1];
						ds[i * 4 + 2] = data(r, c)[0];
						ds[i * 4 + 3] = 255;
					}
				w = im->get_width();
				h = im->get_height();
				stride = 0;
				channelNum = 4;
			};
			ImageFreeFunc f = [](int id, const void* ptr)
			{
				free((void*)ptr);
			};
			gs.push_back(g);
			frees.push_back(f);
		}
		return Viewer::show_images(size, gs, frees, v);
#endif
	}
	
	//static
	static void show_static(const std::vector<double>& err, std::string label = "", std::string title = "", bool show = true,
		std::string save = "")
	{
#ifdef NO_SN_VIEWER
		return false;
#else
		if (!has_viewer_cb())
			return;
		if (!key_get(staticCheckStr))
			return;
		auto p1 = Sn3DAlgorithm::GlobalCallBacks::get_cb<void,
			std::vector<const std::vector<double>*>,
			std::vector<std::string> ,
			std::string,
			std::string,
			int,
			int,
			bool>(staticCheckStr);
		if (!p1)
			return;
		return p1({ &err }, { label }, save, title, -1, -1, show);
#endif
	}

	static void show_statics(std::vector<const std::vector<double>*> errs, 
		std::vector<std::string> labels, 
		std::string title = "",
		bool show = true,
		std::string save = "")
	{
#ifdef NO_SN_VIEWER
		return false;
#else
		if (!has_viewer_cb())
			return;
		if (!key_get(staticCheckStr))
			return;
		auto p1 = Sn3DAlgorithm::GlobalCallBacks::get_cb<void,
			std::vector<const std::vector<double>*>,
			std::vector<std::string>,
			std::string,
			std::string,
			int,
			int,
			bool>(staticCheckStr);
		if (!p1)
			return;
		return p1(errs, labels, save, title, -1, -1, show);
#endif
	}

	//debug
	static void set_debug_property(std::string s, std::string v)
	{
		auto func = GlobalCallBacks::get_cb<void, std::string, std::string>("viewer_set_string_value");
		if (!func)
			return;
		func(s, v);
	}

	static std::string get_debug_property(std::string ss)
	{
		auto func = GlobalCallBacks::get_cb<std::string, std::string>("viewer_get_string_value");
		if (!func)
			return "";
		return func(ss);
	}

	static bool get_debug_property_b(std::string key)
	{
		auto str = get_debug_property(key);
		return str == std::string("true");
	}
	static int get_debug_property_i(std::string key)
	{
		auto str = get_debug_property(key);
		if (str.empty())
			return -9999;
		return atof(str.c_str());
	}
	static double get_debug_property_d(std::string key)
	{
		auto str = get_debug_property(key);
		if (str.empty())
			return HUGE_VAL;
		return atof(str.c_str());
	}

}
}