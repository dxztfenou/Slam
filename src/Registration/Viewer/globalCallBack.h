#ifndef GLOBAL_CALL_BACK_H
#define GLOBAL_CALL_BACK_H

#include "../baseType/Traits.h"
#include <string>
#include <unordered_map>
#include <functional>
#include <memory>

	class GlobalCallBacks
	{
	public:
		typedef enum
		{
			SUCCESS = 0
			,EXISTS 			
			,NOT_EXISTS			
			,DYNAMIC_CHECK_ERR	
			,UNKNOWN_ERR
		}Err;

		template<typename RETVAL, typename ...ARGS>
		static Err add_cb(std::string key, std::function<RETVAL(ARGS...)> func);

		template<typename RETVAL, typename ...ARGS>
		static std::function<RETVAL(ARGS...)> get_cb(std::string key, Err* err = nullptr);
		

		static Err remove_cb(std::string);

		static std::vector<std::string> cb_name_list();

		//internal use. 
		class _holder
		{
		public:
			virtual ~_holder() {}
		};
		template<typename RETVAL, typename ...ARGS>
		class _helper: public _holder
		{
		public:
			std::string key;
			std::function<RETVAL(ARGS...)> func;
		};
		static Err _add_cb(std::string, std::shared_ptr<_holder>);
		static Err _get_cb(std::string, std::shared_ptr<_holder>&);
	};


	template <typename RETVAL, typename ...ARGS>
	GlobalCallBacks::Err GlobalCallBacks::add_cb(std::string key, std::function<RETVAL(ARGS...)> func)
	{
		_helper<RETVAL, ARGS...>* v = new _helper<RETVAL, ARGS...>();
		v->func = func;
		v->key = key;
		auto err = _add_cb(v->key, std::shared_ptr<_holder>(v));
		return err;
	}

	template <typename RETVAL, typename ...ARGS>
	std::function<RETVAL(ARGS...)> GlobalCallBacks::get_cb(std::string key, Err* err)
	{
		typedef _helper<RETVAL, ARGS...> A;
		std::shared_ptr<_holder> tmp;
		auto terr = _get_cb(key, tmp);
		if (err)
			*err = terr;
		if (terr != SUCCESS)
			return nullptr;
		A* v = dynamic_cast<A*>(tmp.get());
		if(!v)
		{
			if (err)
				*err = DYNAMIC_CHECK_ERR;
			return nullptr;
		}
		return v->func;
	}


#endif 