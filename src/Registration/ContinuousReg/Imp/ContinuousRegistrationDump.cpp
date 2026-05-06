#include "ContinuousRegistrationDump.h"
#include <stdint.h>
#include <Abstraction/Finders/FinderForRangeImage.h>
#include <regex>
#include "ContinuousRegistrationWithKeyframe.h"
#include <condition_variable>
#include <cstring>
#include "SimpleArchiveConfig.h"

using namespace std;

	// 简单的序列化辅助函数
	namespace SerializationHelper
	{
		// 基本类型序列化
		template<typename T>
		void write_basic(std::ofstream& os, const T& value)
		{
			os.write(reinterpret_cast<const char*>(&value), sizeof(T));
		}

		template<typename T>
		void read_basic(std::ifstream& is, T& value)
		{
			is.read(reinterpret_cast<char*>(&value), sizeof(T));
		}

		// vector 序列化（通用类型）
		template<typename T>
		void write_vector(std::ofstream& os, const std::vector<T>& vec)
		{
			uint64_t sz = vec.size();
			os.write(reinterpret_cast<const char*>(&sz), sizeof(uint64_t));
			if (sz > 0)
			{
				os.write(reinterpret_cast<const char*>(vec.data()), sz * sizeof(T));
			}
		}

		template<typename T>
		void read_vector(std::ifstream& is, std::vector<T>& vec)
		{
			uint64_t sz = 0;
			is.read(reinterpret_cast<char*>(&sz), sizeof(uint64_t));
			vec.clear();
			if (sz > 0)
			{
				vec.resize(sz);
				is.read(reinterpret_cast<char*>(vec.data()), sz * sizeof(T));
			}
		}

		// vector<bool> 特殊处理
		template<>
		void write_vector<bool>(std::ofstream& os, const std::vector<bool>& vec)
		{
			uint64_t sz = vec.size();
			os.write(reinterpret_cast<const char*>(&sz), sizeof(uint64_t));
			if (sz > 0)
			{
				std::vector<char> buf;
				buf.reserve(sz);
				for (bool b : vec)
					buf.push_back(b ? 1 : 0);
				os.write(buf.data(), sz);
			}
		}

		template<>
		void read_vector<bool>(std::ifstream& is, std::vector<bool>& vec)
		{
			uint64_t sz = 0;
			is.read(reinterpret_cast<char*>(&sz), sizeof(uint64_t));
			vec.clear();
			if (sz > 0)
			{
				std::vector<char> buf(sz);
				is.read(buf.data(), sz);
				vec.reserve(sz);
				for (char c : buf)
					vec.push_back(c != 0);
			}
		}

		// RigidMatrix 序列化
		void write_rigid_matrix(std::ofstream& os, const RigidMatrix& mat)
		{
			const auto& rot = mat.get_rotation();
			const auto& trans = mat.get_translation();
			os.write(reinterpret_cast<const char*>(rot.data()), 9 * sizeof(double));
			os.write(reinterpret_cast<const char*>(trans.data()), 3 * sizeof(double));
		}

		void read_rigid_matrix(std::ifstream& is, RigidMatrix& mat)
		{
			auto& rot = mat.get_rotation();
			auto& trans = mat.get_translation();
			is.read(reinterpret_cast<char*>(rot.data()), 9 * sizeof(double));
			is.read(reinterpret_cast<char*>(trans.data()), 3 * sizeof(double));
		}

		// vector<RigidMatrix> 序列化
		void write_vector_rigid_matrix(std::ofstream& os, const std::vector<RigidMatrix>& vec)
		{
			uint64_t sz = vec.size();
			os.write(reinterpret_cast<const char*>(&sz), sizeof(uint64_t));
			for (const auto& mat : vec)
			{
				write_rigid_matrix(os, mat);
			}
		}

		void read_vector_rigid_matrix(std::ifstream& is, std::vector<RigidMatrix>& vec)
		{
			uint64_t sz = 0;
			is.read(reinterpret_cast<char*>(&sz), sizeof(uint64_t));
			vec.clear();
			vec.resize(sz);
			for (auto& mat : vec)
			{
				read_rigid_matrix(is, mat);
			}
		}

		// KeyFrameFlag 序列化
		void write_keyframe_flag(std::ofstream& os, const RegContinuousS::KeyFrameFlag& flag)
		{
			char isKeyframe = flag.isKeyframe ? 1 : 0;
			os.write(&isKeyframe, sizeof(char));
			write_basic<int>(os, flag.correspondingKeyFrame);
			write_rigid_matrix(os, flag.deltaRtFromKeyFrame);
		}

		void read_keyframe_flag(std::ifstream& is, RegContinuousS::KeyFrameFlag& flag)
		{
			char isKeyframe = 0;
			is.read(&isKeyframe, sizeof(char));
			flag.isKeyframe = (isKeyframe != 0);
			read_basic<int>(is, flag.correspondingKeyFrame);
			read_rigid_matrix(is, flag.deltaRtFromKeyFrame);
		}

		// vector<KeyFrameFlag> 序列化
		void write_vector_keyframe_flag(std::ofstream& os, const std::vector<RegContinuousS::KeyFrameFlag>& vec)
		{
			uint64_t sz = vec.size();
			os.write(reinterpret_cast<const char*>(&sz), sizeof(uint64_t));
			for (const auto& flag : vec)
			{
				write_keyframe_flag(os, flag);
			}
		}

		void read_vector_keyframe_flag(std::ifstream& is, std::vector<RegContinuousS::KeyFrameFlag>& vec)
		{
			uint64_t sz = 0;
			is.read(reinterpret_cast<char*>(&sz), sizeof(uint64_t));
			vec.clear();
			vec.resize(sz);
			for (auto& flag : vec)
			{
				read_keyframe_flag(is, flag);
			}
		}

		// vector<vector<int>> 序列化
		void write_vector_vector_int(std::ofstream& os, const std::vector<std::vector<int>>& vec)
		{
			uint64_t sz = vec.size();
			os.write(reinterpret_cast<const char*>(&sz), sizeof(uint64_t));
			for (const auto& inner : vec)
			{
				write_vector<int>(os, inner);
			}
		}

		void read_vector_vector_int(std::ifstream& is, std::vector<std::vector<int>>& vec)
		{
			uint64_t sz = 0;
			is.read(reinterpret_cast<char*>(&sz), sizeof(uint64_t));
			vec.clear();
			vec.resize(sz);
			for (auto& inner : vec)
			{
				read_vector<int>(is, inner);
			}
		}

		// 简单的内存缓冲区写入类
		class SimpleWriteBuffer
		{
		public:
			SimpleWriteBuffer(std::vector<unsigned char>& buf) : m_buf(buf) {}
			
			template<typename T>
			SimpleWriteBuffer& operator<<(const T& value)
			{
				size_t oldSize = m_buf.size();
				m_buf.resize(oldSize + sizeof(T));
				std::memcpy(m_buf.data() + oldSize, &value, sizeof(T));
				return *this;
			}

			// 对于 vector<const RangeImage*>，暂时跳过（不序列化）
			SimpleWriteBuffer& operator<<(const std::vector<const RangeImage*>&)
			{
				// 跳过 RangeImage 序列化
				return *this;
			}

		private:
			std::vector<unsigned char>& m_buf;
		};

		// 简单的内存缓冲区读取类
		class SimpleReadBuffer
		{
		public:
			SimpleReadBuffer(const unsigned char* data, size_t size) 
				: m_data(data), m_size(size), m_pos(0) {}
			
			SimpleReadBuffer(std::ifstream& is) : m_data(nullptr), m_size(0), m_pos(0)
			{
				// 从文件流读取时，直接使用文件流
				m_stream = &is;
			}

			std::streampos tellg()
			{
				if (m_stream)
					return m_stream->tellg();
				return m_pos;
			}

			void seekg(std::streampos pos)
			{
				if (m_stream)
					m_stream->seekg(pos);
				else
					m_pos = pos;
			}

			void read(void* buffer, size_t size)
			{
				if (m_stream)
				{
					m_stream->read(reinterpret_cast<char*>(buffer), size);
				}
				else
				{
					if (m_pos + size > m_size)
						return;
					std::memcpy(buffer, m_data + m_pos, size);
					m_pos += size;
				}
			}

			template<typename T>
			SimpleReadBuffer& operator>>(T& value)
			{
				read(&value, sizeof(T));
				return *this;
			}

			// 对于 vector<RangeImage>，暂时跳过（不反序列化）
			SimpleReadBuffer& operator>>(std::vector<RangeImage>&)
			{
				// 跳过 RangeImage 反序列化
				return *this;
			}

		private:
			const unsigned char* m_data;
			size_t m_size;
			size_t m_pos;
			std::ifstream* m_stream = nullptr;
		};
	}
	//template<typename T>
	//static void write(const std::vector<T>& data, ofstream& ofs)
	//{
	//	uint64_t sz = data.size();
	//	ofs.write((const char*)&sz, sizeof(uint64_t));
	//	ofs.write((const char*)&data[0], sz * sizeof(T));
	//}
	//template<>
	//static void write(const std::vector<bool>& data, ofstream& ofs)
	//{
	//	std::vector<char> buf;
	//	for (int i = 0; i < data.size(); ++i)
	//		buf.push_back(data[i]);
	//	uint64_t sz = buf.size();
	//	ofs.write((const char*)&sz, sizeof(uint64_t));
	//	ofs.write(&buf[0], sz);
	//}

	//template<typename T>
	//static void read(std::vector<T>& data, ifstream& ifs)
	//{
	//	uint64_t sz = 0;
	//	ifs.read((char*)&sz, sizeof(uint64_t));
	//	data.clear();
	//	if (sz == 0)
	//		return;
	//	data.resize(sz);
	//	ifs.read((char*)&data[0], sz * sizeof(T));
	//}
	//template<>
	//static void read(std::vector<bool>& data, ifstream& ifs)
	//{
	//	std::vector<char> buf;
	//	uint64_t sz = 0;
	//	ifs.read((char*)&sz, sizeof(uint64_t));
	//	data.clear();
	//	if (sz == 0)
	//		return;
	//	buf.resize(sz);
	//	ifs.read((char*)&buf[0], sz);
	//	for (auto& c : buf)
	//		data.push_back(c);
	//}

	void RegContinousDump::Writer::start_flag(std::string flag)
	{
		if (!isValid)
			return;
		if (!fileAccess.is_open())
		{

			return;
		}
		flagBuf = flag;
		//fileAccess.open(file, ios_base::binary | ios_base::out | ios_base::in | ios_base::ate);
		flag = "begin " + flag;
		fileAccess.write(flag.c_str(), flag.length() + 1);
		uint64_t sz = 0;
		posBuf = fileAccess.tellp();
		fileAccess.write((const char*)&sz, sizeof(uint64_t));
	}

	void RegContinousDump::Writer::end_flag()
	{
		if (!isValid)
			return;
		if (!fileAccess.is_open())
		{

			return;
		}

		auto cur = fileAccess.tellp();
		fileAccess.seekp(posBuf);
		uint64_t sz = cur - posBuf - sizeof(uint64_t);
		fileAccess.write((const char*)&sz, sizeof(uint64_t));
		fileAccess.seekp(cur);

		flagBuf = "end " + flagBuf;
		fileAccess.write(flagBuf.c_str(), flagBuf.length() + 1);
		//fileAccess.close();
	}

	void RegContinousDump::AddFrame::write(Writer& writer)
	{
		if (!writer.isValid)
			return;
		writer.start_flag("add frame");
		auto& fs = writer.fileAccess;
		// 跳过 RangeImage 序列化
		// if (data)
		//     ArchiveItem<RangeImage>::Write(fs, *data);
		// else
		//     ArchiveItem<RangeImage>::Write(fs, RangeImage());
		using SerializationHelper::write_basic;
		write_basic<int>(fs, corrId);
		write_basic<uint64_t>(fs, intime);
		write_basic<uint64_t>(fs, recieveTime);
		writer.end_flag();
	}

	void RegContinousDump::UpdateFrame::write(Writer& writer)
	{
		if (!writer.isValid)
			return;
		writer.start_flag("update frame");
		auto& fs = writer.fileAccess;
		int32_t tid = id;
		fs.write((const char*)&tid, sizeof(int32_t));
		// 跳过 RangeImage 序列化
		// if (data)
		//     ArchiveItem<RangeImage>::Write(fs, *data);
		// else
		//     ArchiveItem<RangeImage>::Write(fs, RangeImage());
		using SerializationHelper::write_basic;
		write_basic<uint64_t>(fs, intime);
		write_basic<uint64_t>(fs, recieveTime);
		writer.end_flag();
	}

	void RegContinousDump::Reg::write(Writer& writer)
	{
		if (!writer.isValid)
			return;
		writer.start_flag("registration_point");
		auto& fs = writer.fileAccess;
		using SerializationHelper::write_basic;
		using SerializationHelper::write_vector_rigid_matrix;
		using SerializationHelper::write_vector;
		using SerializationHelper::write_vector_vector_int;
		int32_t flag = -1;
		write_basic<int32_t>(fs, flag);
		write_vector_rigid_matrix(fs, rts);
		write_vector<bool>(fs, isDel);
		write_basic<uint64_t>(fs, startTime);
		write_basic<uint64_t>(fs, endTime);
		write_vector_vector_int(fs, groups);
		writer.end_flag();
	}

	void RegContinousDump::Fast::write(Writer& writer)
	{
		if (!writer.isValid)
			return;
		writer.start_flag("fast_align_point");
		auto& fs = writer.fileAccess;
		using SerializationHelper::write_vector_rigid_matrix;
		using SerializationHelper::write_vector;
		using SerializationHelper::write_basic;
		write_vector_rigid_matrix(fs, rts);
		write_vector<bool>(fs, isDel);
		write_basic<uint64_t>(fs, startTime);
		write_basic<uint64_t>(fs, endTime);
		writer.end_flag();
	}

	void RegContinousDump::KeyFrames::write(Writer& writer)
	{
		auto& fs = writer.fileAccess;
		writer.start_flag("key_frames");
		using SerializationHelper::write_vector_keyframe_flag;
		write_vector_keyframe_flag(fs, flags);
		writer.end_flag();
	}

	void RegContinousDump::LastRTs::write(Writer& writer)
	{
		auto& fs = writer.fileAccess;
		writer.start_flag("last_rt");
		using SerializationHelper::write_vector_rigid_matrix;
		write_vector_rigid_matrix(fs, rts);
		writer.end_flag();
	}

	void RegContinousDump::General::write(Writer& writer)
	{
		writer.start_flag(this->flag);
		writer.fileAccess.write(&data[0], data.size());
		writer.end_flag();
	}

	RegContinousDump::RegContinousDump(std::string file)
	{
		m_writer.isValid = false;
		if (gDAConfig().is_enabled() && gDAConfig().is_write_mode() && gDAConfig().is_selected(file))
		{
			m_writer.isValid = true;
		}

		auto path = gDAConfig().get_store_path();
		file = path + "/" + file;
		if (m_writer.isValid)
		{
			auto s = gDAConfig().get_current_ts_string();
			if (!s.empty())
				file += "." + s;

			fstream fs;
			fs.open(file, ios_base::out);
			if (!fs.is_open())
				m_writer.isValid = false;
			else
				m_writer.isValid = true;
		}
		m_writer.file = file;
	}

	void RegContinousDump::record_last_rts(const std::vector<RigidMatrix>& rts)
	{
		if (!m_writer.isValid)
			return;
		LastRTs* p = new LastRTs;
		p->rts = rts;
		m_data.push_back(std::shared_ptr<Data>(p));
	}

	void RegContinousDump::add_frame(std::shared_ptr<RangeImage> data, int corrId, uint64_t intime, uint64_t recieveTime)
	{
		if (!m_writer.isValid)
			return;
		AddFrame* p = new AddFrame;
		p->data = data;
		p->corrId = corrId;
		p->intime = intime;
		p->recieveTime = recieveTime;
		m_data.push_back(std::shared_ptr<Data>(p));
	}

	void RegContinousDump::update_frame(std::shared_ptr<RangeImage> data, int id, uint64_t intime, uint64_t recieveTime)
	{
		if (!m_writer.isValid)
			return;
		UpdateFrame* p = new UpdateFrame;
		p->data = data;
		p->id = id;
		p->intime = intime;
		p->recieveTime = recieveTime;
		m_data.push_back(std::shared_ptr<Data>(p));
	}

	void RegContinousDump::registration_point(
		const std::vector<RigidMatrix>& rts, const std::vector<bool>& isDel, uint64_t startTime, uint64_t endTime,
		const std::vector<std::vector<int>>& groups)
	{
		if (!m_writer.isValid)
			return;
		Reg* p = new Reg;
		p->rts = rts;
		p->isDel = isDel;
		p->startTime = startTime;
		p->endTime = endTime;
		p->groups = groups;
		m_data.push_back(std::shared_ptr<Data>(p));
	}

	void RegContinousDump::fast_align_point(const std::vector<RigidMatrix>& rts, const std::vector<bool>& isDel, uint64_t startTime, uint64_t endTime)
	{
		if (!m_writer.isValid)
			return;
		Fast* p = new Fast;
		p->rts = rts;
		p->isDel = isDel;
		p->startTime = startTime;
		p->endTime = endTime;
		m_data.push_back(std::shared_ptr<Data>(p));
	}

	void RegContinousDump::record_keyframes(const std::vector<RegContinuousS::KeyFrameFlag>& flags)
	{
		if (!m_writer.isValid)
			return;
		KeyFrames* p = new KeyFrames;
		p->flags = flags;
		m_data.push_back(std::shared_ptr<Data>(p));
	}

	void RegContinousDump::start_flag(std::string flag)
	{
		if (!m_writer.isValid)
			return;
		General* p =  new General;
		p->flag = flag;
		m_data.push_back(std::shared_ptr<Data>(p));
	}

	void RegContinousDump::write_data(const char* data, int sz)
	{
		if (!m_writer.isValid)
			return;
		if (m_data.empty())
			return;
		auto p = m_data.back().get();
		General* p1 = dynamic_cast<General*>(p);
		if (!p1)
			return;
		p1->data.resize(sz);
		memcpy(&p1->data[0], data, sz);
	}

	void RegContinousDump::end_flag()
	{
		if (!m_writer.isValid)
			return;
	}

	void RegContinousDump::flush()
	{
		if (!m_writer.isValid)
			return;
		std::cout << "writing to: " << m_writer.file << endl;
		fstream fs;
		fs.open(m_writer.file, ios_base::out | ios_base::binary);
		if (!fs.is_open())
			return;
		fs.close();
		m_writer.fileAccess.open(m_writer.file, ios_base::out | ios_base::binary);
		std::vector<unsigned char> buf;
		SerializationHelper::SimpleWriteBuffer os(buf);
		// 跳过 RangeImage 序列化
		// os << _fixImages;
		uint64_t len = buf.size();
		m_writer.fileAccess.write((char*)&len, sizeof(uint64_t));
		if (len > 0)
			m_writer.fileAccess.write((char*)buf.data(), buf.size());
		for (int i = 0; i < m_data.size(); ++i)
			m_data[i]->write(m_writer);
		m_writer.fileAccess.close();
		std::cout << "finished." << endl;
	}
//#pragma optimize("", on)

	std::string RegContinosReader::add_frame::flag()
	{
		return "add frame";
	}

	void RegContinosReader::add_frame::parser(uint64_t size, std::ifstream& ifs)
	{
		// 跳过 RangeImage 反序列化
		// ArchiveItem<RangeImage>::Read(ifs, data);
		using SerializationHelper::read_basic;
		read_basic<int>(ifs, corrId);
		read_basic<uint64_t>(ifs, intime);
		read_basic<uint64_t>(ifs, recievetime);
	}

	std::string RegContinosReader::update_frame::flag()
	{
		return "update frame";
	}

	void RegContinosReader::update_frame::parser(uint64_t size, std::ifstream& ifs)
	{
		int32_t tid;
		ifs.read((char*)&tid, sizeof(int32_t));
		id = tid;
		// 跳过 RangeImage 反序列化
		// ArchiveItem<RangeImage>::Read(ifs, data);
		using SerializationHelper::read_basic;
		read_basic<uint64_t>(ifs, intime);
		read_basic<uint64_t>(ifs, recievetime);
	}

	std::string RegContinosReader::registration_point::flag()
	{
		return "registration_point";
	}

	void RegContinosReader::registration_point::parser(uint64_t size, std::ifstream& ifs)
	{
		auto pos = ifs.tellg();
		int32_t flag = 0;
		ifs.read(reinterpret_cast<char*>(&flag), 4);
		if (flag >= 0)
		{
			ifs.seekg(pos);
		}
		using SerializationHelper::read_vector_rigid_matrix;
		using SerializationHelper::read_vector;
		using SerializationHelper::read_basic;
		using SerializationHelper::read_vector_vector_int;
		read_vector_rigid_matrix(ifs, deltaRTs);
		read_vector<bool>(ifs, isDel);
		read_basic<uint64_t>(ifs, startTime);
		read_basic<uint64_t>(ifs, endTime);
		if (flag >= 0)
		{
			groups.clear();
			return;
		}
		read_vector_vector_int(ifs, groups);
		if (flag >= -1)
			return;
	}

	std::string RegContinosReader::fast_align_point::flag()
	{
		return "fast_align_point";
	}

	void RegContinosReader::fast_align_point::parser(uint64_t size, std::ifstream& ifs)
	{
		using SerializationHelper::read_vector_rigid_matrix;
		using SerializationHelper::read_vector;
		using SerializationHelper::read_basic;
		read_vector_rigid_matrix(ifs, deltaRTs);
		read_vector<bool>(ifs, isDel);
		read_basic<uint64_t>(ifs, startTime);
		read_basic<uint64_t>(ifs, endTime);
	}

	std::string RegContinosReader::general_action::flag()
	{
		return m_flag;
	}

	void RegContinosReader::general_action::parser(uint64_t size, std::ifstream& ifs)
	{
		data.resize(size);
		ifs.read(&data[0], size);
	}

	std::string RegContinosReader::need_update::flag()
	{
		return "needUpdateInfo";
	}

	void RegContinosReader::need_update::parser(uint64_t size, std::ifstream& ifs)
	{
		std::vector<char> data;
		data.resize(size);
		ifs.read(&data[0], size);
		for (auto& t : data)
			if (t == '\r' || t == '\n')
				t = ' ';
		int idx = 0;
		regex reg("[0-9]{1,3}");
		cmatch cm1, cm2, cm3;
		auto d = data.data();
		auto b = regex_search(&data[0], cm1, reg);
		regex_search(cm1[0].second, cm2, reg);
		regex_search(cm2[0].second, cm3, reg);
		string s1 = cm1[0];
		string s2 = cm2[0];
		string s3 = cm3[0];
		c1 = atoi(s1.c_str());
		c2 = atoi(s2.c_str());
		c3 = atoi(s3.c_str());
		return;
	}

	std::string RegContinosReader::keyframe_point::flag()
	{
		return "key_frames";
	}

	void RegContinosReader::keyframe_point::parser(uint64_t size, std::ifstream& ifs)
	{
		using SerializationHelper::read_vector_keyframe_flag;
		read_vector_keyframe_flag(ifs, flags);
	}

	std::string RegContinosReader::last_rt::flag()
	{
		return "last_rt";
	}

	void RegContinosReader::last_rt::parser(uint64_t size, std::ifstream& ifs)
	{
		using SerializationHelper::read_vector_rigid_matrix;
		read_vector_rigid_matrix(ifs, rts);
	}

	static std::string read_string(ifstream& ifs, bool& success)
	{
		success = true;
		std::vector<char> buf;
		buf.reserve(100);
		char c;
		while (ifs.read(&c, 1))
		{
			buf.push_back(c);
			if (c == 0)
				break;
		}
		if (buf.back() != 0)
		{
			success = false;
			buf.push_back(0);
		}
		return &buf[0];
	}


	template<typename T2, typename T1>
	T2* is_type(T1* p){
		T2* p2 = dynamic_cast<T2*>(p);
		return p2;
	}
	int RegContinosReader::readFile(std::string file)
	{
		ifstream fs;
		fs.open(file, ios_base::in | ios_base::binary);
		if (!fs.is_open())
			return -1;
		uint64_t len;
		fs.read((char*)&len, sizeof(uint64_t));
		if (len < 99999 ||true)
		{
			std::vector<unsigned char> buf;
			buf.resize(len);
			fs.read((char*)buf.data(), len);
			if (buf.size() > 0)
			{
				// 跳过 RangeImage 反序列化
				// SerializationHelper::SimpleReadBuffer is(buf.data(), buf.size());
				// is >> _fixImages;
				buf.clear();
			}
		}
		else
			fs.seekg(0, fs.beg);
		Actions.clear();
		while (true)
		{
			bool success = true;
			auto header = read_string(fs, success);
			if (!success) break;

			std::shared_ptr<IAction> action(fromStrToObj(header));
			uint64_t sz = 0;
			fs.read((char*)&sz, sizeof(uint64_t));
			if (sz > 1e10)
			{
				
				break;
			}
			action->parser(sz, fs);
			
			auto endHeader = read_string(fs, success);
			if (!success) break;
			Actions.push_back(action);
		}

		return 0;
	}

	void RegContinosReader::redoreg(int id)
	{
		if (id < 0 || id >= Actions.size())
		{
			
			return;
		}
		int version = 0;
		{
			auto t = is_type<general_action>(Actions[0].get());
			auto  cc = &t->data[0];
			regex reg(".*version: ([0|1]).*");
			cmatch cm;
			auto b = regex_search(cc, cm, reg);
			if (b)
			{
				string s = cm[1];
				version = atoi(s.c_str());
			}
		}
		auto p = Actions[id].get();

		if(!is_type<registration_point>(p))
		{
			
			return;
		}
		std::vector<RegContinuousS::DataCap> data;
		std::vector<RigidMatrix> rts;
		std::vector<RigidMatrix> lastRT;
		std::vector<bool> isDel;
		float adj = 0.5;
		bool isIntraoral = true;
		double dis = 0.3;
		bool reduceShift = false;
		bool useGInfo = false;
		GroupingOption groupingOpt;
		for (int i = 0; i < id; ++i)
		{
			auto act = Actions[i].get();
			if (is_type<add_frame>(act))
			{
				auto add = is_type<add_frame>(act);
				RegContinuousS::DataCap cap;
				cap.currentId = data.size();
				cap.correspondingId = add->corrId;
				cap.data = std::shared_ptr<RangeImage>(new RangeImage(add->data));
				cap.bReplace = false;
				if (data.size() == is_type<registration_point>(p)->deltaRTs.size())
					break;
				data.push_back(cap);
			}
			else if (is_type<update_frame>(act))
			{
				auto up = is_type<update_frame>(act);
				*data[up->id].data = up->data;
			}
			else if (is_type<registration_point>(act))
			{
				auto reg = is_type<registration_point>(act);
				rts = reg->deltaRTs;
				isDel = reg->isDel;
			}
			else if (is_type<fast_align_point>(act))
			{
				auto fast = is_type<fast_align_point>(act);
				rts = fast->deltaRTs;
				isDel = fast->isDel;
			}
			else if (is_type<last_rt>(act))
			{
				auto last = is_type<last_rt>(act);
				lastRT = last->rts;
			}
			else if (is_type<general_action>(act))
			{
				auto header = is_type<general_action>(act);
				if (i == 0)
				{
					auto d = header->data;
					for (auto& c : d)
					{
						if (c == '\n' || c == '\r')
							c = 0;
					}
					auto match = [&](const char* s)->const char*
					{
						const char* data = &d[0];
						bool found = false;
						while (data != &d.back())
						{
							auto p1 = s;
							auto p2 = data;
							while (true)
							{
								if (*p1 != *p2)
									break;
								++p1;
								++p2;
								if (!*p1)
								{
									found = true;
									break;
								}
								if (!*p2)
									break;
							}
							if (found)
							{
								data = p2;
								break;
							}
							++data;
						}
						if (found)
							return data;
						return nullptr;
					};
					auto p1 = match("adjDis:");
					if (p1)
						adj = atof(string(p1).c_str());
					p1 = match("isIntraoral:");
					if (p1)
						isIntraoral = atoi(string(p1).c_str());
					p1 = match("updateDis:");
					if (p1)
						dis = atof(string(p1).c_str());
					p1 = match("reduceShift:");
					if (p1)
						reduceShift = atoi(string(p1).c_str());
					p1 = match("useGInfo:");
					if(p1)
						useGInfo = atoi(string(p1).c_str());
					//header->data();
				}
			}
			continue;
		}
		std::vector<RegContinuousS::KeyFrameFlag> m_keyFrameFlag;
		string comment;
		double maxDis = 0;
		for (int i = id - 1; i >= 0; --i)
		{
			auto pp = is_type<keyframe_point>(Actions[i].get());
			if (!pp)
				continue;
			m_keyFrameFlag = pp->flags;
			break;
		}
		
		FinderForRangeImage::ImageExtraInfo ext(4);
		FinderForRangeImage::ImageExtraInfo ex2(4);
		double _dummy_timing1 = 0.0, _dummy_recv1 = 0.0;
		for (auto& t : _fixImages)
			ex2.add_frame(&t, _dummy_timing1, _dummy_recv1);
		for (auto& t : data)
			ext.add_frame(t.data.get(), _dummy_timing1, _dummy_recv1);
		unsigned char needUpdate = false;
		bool bNeddUpdate = false;
		RegContinousWithKeyframeWorker::CorrPointCallBack cc;
		if (version == 0)
			;
		else
		{
			for (int i = 0; i < m_keyFrameFlag.size(); ++i)
			{
				if (!m_keyFrameFlag[i].isKeyframe)
					continue;
				if (data[i].data)
					continue;
				if (isDel.size() > i)
					isDel[i] = true;
				m_keyFrameFlag[i].isKeyframe = false;
				m_keyFrameFlag[i].correspondingKeyFrame = -7;
			}
			for (int i = 0; i < m_keyFrameFlag.size(); ++i)
			{
				if (m_keyFrameFlag[i].isKeyframe)
					continue;
				if (m_keyFrameFlag[i].correspondingKeyFrame < 0)
					continue;
				if (m_keyFrameFlag[m_keyFrameFlag[i].correspondingKeyFrame].isKeyframe)
					continue;
				if (isDel.size() > i)
					isDel[i] = true;
				m_keyFrameFlag[i].correspondingKeyFrame = -8;
			}

			std::vector<const RangeImage*> m_fixFrames;
			for (auto& t : _fixImages)
				m_fixFrames.push_back(&t);

			auto tmp = is_type<registration_point>(p);
			auto local1 = tmp->groups;
			// [FIX] Update for incremental optimization signature
			// Using dummy values to disable incremental mode during dump replay
			std::vector<int> dummyLastReps;
			int dummyMaxFrame = -1;
			std::vector<int> dummyOutReps;
			RegContinousWithKeyframeWorker::registration(rts, lastRT, isDel, data, ext, adj, needUpdate, m_keyFrameFlag, &cc, isIntraoral, dis, m_fixFrames, ex2, reduceShift,
				useGInfo, groupingOpt, local1, dummyLastReps, dummyMaxFrame, dummyOutReps);
		}
		std::cout << "needUpdate: " << (int)needUpdate << endl;

		auto tmp = is_type<registration_point>(p);
		if (false)
		{
			for (int i = 0; i < data.size(); ++i)
			{
				auto rt2 = rts[i] * data[i].data->get_rigidMatrix();
				auto rt1 = tmp->deltaRTs[i] * data[i].data->get_rigidMatrix();

				//write_asc("D:/tmp/infile" + to_string(i) + ".asc", *data[i].data, rt1);
				//write_asc("D:/tmp/redo" + to_string(i) + ".asc", *data[i].data, rt2);
			}
		}

		return;
	}

	void RegContinosReader::redofast(int id)
	{
		if (id < 0 || id >= Actions.size())
		{
			
			return;
		}
		auto p = Actions[id].get();
		if(!is_type<fast_align_point>(p))
		{
			
			return;
		}
		std::vector<RegContinuousS::DataCap2> data;
		std::vector<RigidMatrix> rts;
		std::vector<RigidMatrix> lastRT;
		std::vector<bool> isDel;
		std::vector<RegContinuousS::KeyFrameFlag> m_keyFrameFlag;
		bool isIntraoral = true;
		for (int i = 0; i < id; ++i)
		{
			auto act = Actions[i].get();
			if (is_type<add_frame>(act))
			{
				auto add = is_type<add_frame>(act);
				RegContinuousS::DataCap2 cap;
				cap.currentId = data.size();
				cap.correspondingId = add->corrId;
				//cap.correspondingId = cap.currentId - 1;
				cap.data = &add->data;
				data.push_back(cap);
			}
			else if (is_type<update_frame>(act))
			{
				auto up = is_type<update_frame>(act);
				data[up->id].data = &up->data;
			}
			else if (is_type<registration_point>(act))
			{
				auto reg = is_type<registration_point>(act);
				rts = reg->deltaRTs;
				isDel = reg->isDel;
			}
			else if (is_type<fast_align_point>(act))
			{
				auto fast = is_type<fast_align_point>(act);
				rts = fast->deltaRTs;
				isDel = fast->isDel;
			}
			else if (is_type<keyframe_point>(act))
			{
				auto key = is_type<keyframe_point>(act);
				m_keyFrameFlag = key->flags;
			}
			else if (is_type<last_rt>(act))
			{
				auto last = is_type<last_rt>(act);
				lastRT = last->rts;
			}
			else if (is_type<general_action>(act))
			{
				auto header = is_type<general_action>(act);
				if (i == 0)
				{
					auto d = header->data;
					for (auto& c : d)
					{
						if (c == '\n' || c == '\r')
							c = 0;
					}
					auto match = [&](const char* s)->const char*
					{
						const char* data = &d[0];
						bool found = false;
						while (data != &d.back())
						{
							auto p1 = s;
							auto p2 = data;
							while (true)
							{
								if (*p1 != *p2)
									break;
								++p1;
								++p2;
								if (!*p1)
								{
									found = true;
									break;
								}
								if (!*p2)
									break;
							}
							if (found)
							{
								data = p2;
								break;
							}
							++data;
						}
						if (found)
							return data;
						return nullptr;
					};
					auto p1 = match("isIntraoral:");
					if (p1)
						isIntraoral = atoi(string(p1).c_str());
					//header->data();
				}
				// nothing
			}
			continue;
		}
		while (isDel.size() < rts.size())
			isDel.push_back(false);

		FinderForRangeImage::ImageExtraInfo ext(4);
		double _dummy_timing2 = 0.0, _dummy_recv2 = 0.0;
		for (auto& t : data)
			ext.add_frame(t.data, _dummy_timing2, _dummy_recv2);
		std::vector<const RangeImage*> m_fixFrames;
		FinderForRangeImage::ImageExtraInfo ex2(4);
		for (auto& t : _fixImages)
			ex2.add_frame(&t, _dummy_timing2, _dummy_recv2);
		for (auto& t : _fixImages)
			m_fixFrames.push_back(&t);
		RegContinousWithKeyframeWorker::fast_aligin(data, rts, lastRT, isDel, ext, m_keyFrameFlag, isIntraoral, false, m_fixFrames, ex2);

		auto tmp = is_type<fast_align_point>(p);
		bool bbb = false;
		if (bbb)
		{
			for (int i = 0; i < data.size(); ++i)
			{
				auto rt2 = rts[i] * data[i].data->get_rigidMatrix();
				auto rt1 = tmp->deltaRTs[i] * data[i].data->get_rigidMatrix();

				//write_asc("D:/tmp/infile" + to_string(i) + ".asc", *data[i].data, rt1);
				//write_asc("D:/tmp/redo" + to_string(i) + ".asc", *data[i].data, rt2);
			}
		}

		return;
	}

	RegContinosReader::IAction* RegContinosReader::fromStrToObj(std::string str)
	{
		if (str.length() <= 6)
		{
			
			return nullptr;
		}
		const char* p = str.c_str();
		p += 6;
		string sub = p;
		if (sub == std::string("add frame"))
		{
			return new add_frame();
		}
		if (sub == std::string("update frame"))
		{
			return new update_frame();
		}
		if (sub == std::string("registration_point"))
		{
			return new registration_point();
		}
		if (sub == std::string("fast_align_point"))
		{
			return new fast_align_point();
		}
		if (sub == std::string("key_frames"))
		{
			return new keyframe_point();
		}
		if (sub == std::string("last_rt"))
		{
			return new last_rt();
		}
		if (sub == std::string("needUpdateInfo"))
		{
			return new need_update();
		}
		general_action* g = new general_action;
		g->m_flag = sub;
		return g;
	}

	namespace FastRegTbHelper_RC
	{
		typedef std::function<void(std::vector<unsigned char>&)> FUNC;

		static bool stop = false;
		static std::condition_variable cv;
		static std::mutex FastRegTbHelper_RC_MTX;
		typedef struct
		{
			std::vector<
				std::pair<std::string, FUNC>> bufs;
			std::shared_ptr<std::thread> thread;
		}RC;
		static RC* instance = nullptr;
		static void loopFunc()
		{
			std::unique_lock<std::mutex> lck(FastRegTbHelper_RC_MTX);
			while (true)
			{
				if (stop)
				{
					//write last ??
					//auto local = std::move(instance->bufs);
					//std::fstream fs;
					//for (auto& t : local)
					//{
					//	fs.open(t.first, fs.binary);
					//	fs.write((char*)t.second.data(), t.second.size());
					//	fs.close();
					//}
					break;
				}
				if (instance->bufs.empty())
				{
					cv.wait(lck);
					continue;
				}
				auto local = std::move(instance->bufs);
				lck.unlock();
				//write
				std::ofstream fs;
				std::vector<unsigned char> buf;
				for (auto& t : local)
				{
					fs.open(t.first, fs.binary);
					t.second(buf);
					fs.write((char*)buf.data(), buf.size());
					fs.close();
				}
				lck.lock();
			}
			return;
		}
	}
	void FastRegTbHelper::add(std::string file, FastRegTbHelper_RC::FUNC func)
	{
		using namespace FastRegTbHelper_RC;
		std::unique_lock<std::mutex> lck(FastRegTbHelper_RC_MTX);
		if (!instance)
		{
			instance = new RC();
			instance->thread.reset(new std::thread(loopFunc),
				[](std::thread* pThread)
			{
				std::unique_lock<std::mutex> lck(FastRegTbHelper_RC_MTX);
				stop = true;
				cv.notify_all();
				pThread->join();
				delete pThread;
			});
		}
		instance->bufs.push_back(std::pair<std::string, FUNC>(
			file, func));
		cv.notify_all();
		return;
	}
	void FastRegTbHelper::add(std::string file, std::vector<unsigned char>&& buf)
	{
		return FastRegTbHelper::add(file,
			FastRegTbHelper_RC::FUNC(
				[buf](std::vector<unsigned char>& dst)
		{
			dst = std::move(buf);
		}));
		return;
	}
