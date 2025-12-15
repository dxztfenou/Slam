#ifndef DUMP_DATA_STRUCTURE_H
#define DUMP_DATA_STRUCTURE_H

#include <string>
#include <map>
#include <stdint.h>
#include <array>
#include <vector>
#include "src/Parameters/GlobalRegistration/GlobalRegistPar.h"
#include <memory>

	class IRunningPairs;

namespace RegistrationTest
{
	class ICloud;
	typedef uint32_t IdxType;
	typedef std::map<std::string, std::string> PropertyType;

	struct CorrPoint
	{
		float src[3];
		float dst[3];
		float dstNormal[3];
	};

	struct CorrPoints
	{
		int srcImageId;
		int dstImageId;
		std::vector<CorrPoint> points;
		PropertyType property;
	};

	class Scnene
	{
	public:
		//set
		void set_rts_init(const std::vector<float>& init);
		void set_rts_delta(const std::vector<float>& delta);
		void set_property(std::string, std::string);
		void set_groupinfo(const std::vector<std::vector<int>>& groupInfo);
		void set_cloud(ICloud*);
		void set_cloud(const std::vector<std::vector<float>>& cloud, bool has);
		void set_id(int id);
		void set_folder(std::string folder);
		std::vector<CorrPoints>& get_corrpoints();
		//write
		int write_cloud();
		int write_cloud(const std::vector<int>&);
		int write_stl(bool normal);
		int write_corrpoint();

		const std::vector<float>& init_mat();
		const std::vector<float>& delta_mat();
	public:
		static void reset_folder(std::string folder, bool keepCloud = false);

	private:
		int _id = -1;
		PropertyType _property;
		std::vector<std::vector<int>> _groupInfo;
		ICloud* _cloud = 0;
		std::shared_ptr<ICloud> _internal = 0;
		std::vector<float> _rtsInit, _rtsDelta;
		std::vector<CorrPoints> _corrPoints;
		std::string _folder;
	};

}

#endif //DUMP_DATA_STRUCTURE_H
