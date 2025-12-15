#ifndef REGCONTINUOUSDUMP_H
#define REGCONTINUOUSDUMP_H

#include "../../RegistrationDefines.h"
#include <string>
#include <fstream>
#include <vector>
#include <baseType/RigidMatrix.h>
#include <memory>
#include <baseType/RangeImage.h>
#include "CommonStructure.h"

	class RangeImage;
	class RegContinousDump
	{
		struct Writer
		{
			void start_flag(std::string flag);
			void end_flag();
			bool isValid;
			std::ofstream fileAccess;
			std::string file;
			std::string flagBuf;
			std::streampos posBuf;
		};
		struct Data
		{
			virtual ~Data(){}
			virtual void write(Writer& writer) = 0;
		};
		struct AddFrame: public Data
		{
			void write(Writer& writer) override;
			std::shared_ptr<RangeImage> data;
			int corrId;
			uint64_t intime;
			uint64_t recieveTime;
		};
		struct UpdateFrame : public Data
		{
			void write(Writer& writer) override;
			std::shared_ptr<RangeImage> data;
			int id;
			uint64_t intime;
			uint64_t recieveTime;
		};
		struct Reg : public Data
		{
			void write(Writer& writer) override;
			std::vector<RigidMatrix> rts;
			std::vector<bool> isDel; 
			std::vector<std::vector<int>> groups;
			uint64_t startTime;
			uint64_t endTime;
		};
		struct Fast : public Data
		{
			void write(Writer& writer) override;
			std::vector<RigidMatrix> rts;
			std::vector<bool> isDel;
			uint64_t startTime;
			uint64_t endTime;
		};
		struct KeyFrames: public Data
		{
			void write(Writer& writer) override;
			std::vector<RegContinuousS::KeyFrameFlag> flags;
		};
		struct LastRTs: public Data
		{
			void write(Writer& writer) override;
			std::vector<RigidMatrix> rts;
		};
		struct General : public Data
		{
			void write(Writer& writer) override;
			std::string flag;
			std::vector<char> data;
		};
	public:
		RegContinousDump(std::string file);

		void record_last_rts(const std::vector<RigidMatrix>& rts);
		void add_frame(std::shared_ptr<RangeImage> data, int corrId, uint64_t intime, uint64_t recieveTime);
		void update_frame(std::shared_ptr<RangeImage> data, int id, uint64_t intime, uint64_t recieveTime);
		void registration_point(const std::vector<RigidMatrix>& rts, const std::vector<bool>& isDel, uint64_t startTime, uint64_t endTime, const std::vector<std::vector<int>>& groups);
		void fast_align_point(const std::vector<RigidMatrix>& rts, const std::vector<bool>& isDel, uint64_t startTime, uint64_t endTime);
		void record_keyframes(const std::vector<RegContinuousS::KeyFrameFlag>&);
		void start_flag(std::string flag);
		void write_data(const char* data, int sz);
		void end_flag();
		
		void flush();

		std::vector<const RangeImage*> _fixImages;
	private:
		Writer m_writer;
		std::vector<std::shared_ptr<Data>> m_data;
	};

	class RegContinosReader
	{
	public:
		class IAction
		{
		public:
			virtual ~IAction(){}
			virtual std::string flag() = 0;
			virtual void parser(uint64_t size, std::ifstream& ifs) = 0;
		};
		class add_frame : public IAction
		{
		public:
			virtual std::string flag();
			virtual void parser(uint64_t size, std::ifstream& ifs);

			RangeImage data;
			int corrId;
			uint64_t intime, recievetime;
		};
		class update_frame : public IAction
		{
		public:
			virtual std::string flag();
			virtual void parser(uint64_t size, std::ifstream& ifs);

			RangeImage data;
			int id;
			uint64_t intime, recievetime;
		};
		class registration_point: public IAction
		{
		public:
			virtual std::string flag();
			virtual void parser(uint64_t size, std::ifstream& ifs);
			std::vector<RigidMatrix> deltaRTs;
			std::vector<bool> isDel;
			uint64_t startTime, endTime;
			std::vector<std::vector<int>> groups;
		};
		class fast_align_point : public IAction
		{
		public:
			virtual std::string flag();
			virtual void parser(uint64_t size, std::ifstream& ifs);
			std::vector<RigidMatrix> deltaRTs;
			std::vector<bool> isDel;
			uint64_t startTime, endTime;
		};
		class general_action : public IAction
		{
		public:
			virtual std::string flag();
			virtual void parser(uint64_t size, std::ifstream& ifs);

			std::string m_flag;
			std::vector<char> data;
		};
		class need_update : public IAction
		{
		public:
			virtual std::string flag();
			virtual void parser(uint64_t size, std::ifstream& ifs);

			int c1, c2, c3;
		};
		class keyframe_point: public IAction
		{
		public:
			virtual std::string flag();
			virtual void parser(uint64_t size, std::ifstream& ifs);
			std::vector<RegContinuousS::KeyFrameFlag> flags;
		};
		class last_rt : public IAction
		{
		public:
			virtual std::string flag();
			virtual void parser(uint64_t size, std::ifstream& ifs);
			std::vector<RigidMatrix> rts;
		};

		int readFile(std::string file);
		void redofast(int id);
		void redoreg(int);
		IAction* fromStrToObj(std::string str);

		std::vector<std::shared_ptr<IAction>> Actions;
		std::vector<RangeImage> _fixImages;
	};

	class FastRegTbHelper
	{
	public:
		static void add(std::string file, std::vector<unsigned char>&& buf);
		static void add(std::string file, std::function<void(std::vector<unsigned char>&)> func);
	};

#endif // REGCONTINUOUSDUMP_H

