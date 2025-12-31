#include "InGroupRegistration.h"
#include "AllHeader.h"
#include <Eigen/Core>
#include <Eigen/Dense>
#include "DebugHelper.h"

using namespace std;
using namespace Eigen;
using Eigen::Matrix;

static bool fff(const AlignedVecForAvx<Eigen::Vector4d>& p, const AlignedVecForAvx<Eigen::Vector4d>& n, double thre)
{
	if (p.size() < 10)
	{
		//("point less than 10!\n");
		return false;
	}
	Eigen::Vector4d c;
	c.setZero();
	for (auto& t : p)
		c += t;
	c /= (double)p.size();
	double r2 = 0;
	for (auto& t : p)
		r2 = std::max(r2, (t - c).squaredNorm());
	double rr = 1.0 / sqrt(r2);

	Eigen::Matrix<double, 6, 6> m;
	Eigen::Matrix<double, 3, 6> m1;
	Eigen::Matrix<double, 1, 3> nn;
	m1.setZero();
	m.setZero();
	Eigen::Matrix<double, 1, 6> tmp;
	for (int i = 0; i < p.size(); ++i)
	{
		Eigen::Vector4d tp = (p[i] - c)*rr * 1.0;
		m1(0, 1) = -tp.z();
		m1(0, 2) = tp.y();

		m1(1, 0) = tp.z();
		m1(1, 2) = -tp.x();

		m1(2, 0) = -tp.y();
		m1(2, 1) = tp.x();

		m1.block(0, 3, 3, 3).setIdentity();

		for (int j = 0; j < 3; ++j)
			nn(0, j) = n[i][j];
		tmp = nn * m1;
		m += tmp.transpose() * tmp;
	}

	Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> solver(m);
	Eigen::VectorXd vs = solver.eigenvalues();
	//for (int i = 0; i < vs.rows(); ++i)
	//{
	//	LogInfo("%i: %f\n", i, vs[i]);
	//}

	for (int i = 0; i < vs.rows(); ++i)
		if (std::isnan(vs[i]))
		{
			//("nan eigen value!\n");
			return false;
		}

	if (vs[5] / vs[0] > 300)
	{
		//fstream fs;
		//fs.open("D:/1.asc", fs.out);
		//for (int i = 0; i < p.size(); ++i)
		//{
		//	fs << p[i].x() << " " << p[i].y() << " " << p[i].z() << " ";
		//	fs << n[i].x() << " " << n[i].y() << " " << n[i].z() << "\n";
		//}
		//fs.close();

		return false;
	}
	return true;
}


static Eigen::Vector3d sub_p(const Eigen::Vector4d& p1, const Eigen::Vector4d& p2)
{
	Eigen::Vector4d buf = p1 - p2;
	return Vector3d(buf.data());
}

//构造系数矩阵(点对带法向)
static inline void generate_coefs_normal(const Vector4d& sp, const Vector4d& dp, const Vector4d& dn, 
	const double weight, int _srcId, int _dstId,
	Eigen::MatrixXd& AMat, Eigen::VectorXd& BMat,
	array<Matrix<double, 6, 1>, 2> &buffer61, array<double, 2>& dBuffer, array<Vector3d, 2>& vecBuffer, int fixIdx)
{
	auto srcPos = _srcId * 6;
	if (_srcId > fixIdx)
		srcPos -= 6;
	auto dstPos = _dstId * 6;
	if (_dstId > fixIdx)
		dstPos -= 6;
	Matrix<double, 6, 1>& Asrc = buffer61[0], &Ades = buffer61[1];
	double& Bsrc = dBuffer[0], &Bdes = dBuffer[1];
	Bsrc = 0; Bdes = 0;
	Vector3d& dsp = vecBuffer[0];
	Vector3d& sdp = vecBuffer[1];

	if (_srcId != fixIdx)
	{
		Asrc[0] = -sp[1] * dn[0] + sp[0] * dn[1];
		Asrc[1] = sp[2] * dn[0] - sp[0] * dn[2];
		Asrc[2] = -sp[2] * dn[1] + sp[1] * dn[2];
		Asrc[3] = dn[0];
		Asrc[4] = dn[1];
		Asrc[5] = dn[2];

		dsp = sub_p(dp, sp);
		Bsrc = Eigen::Vector3d(dn.data()).dot(dsp) * weight;

		//只计算下三角，节约计算时间
		for (int i = 0; i < 6; ++i)
			for (int j = 0; j <= i; ++j)
				AMat(srcPos + i, srcPos + j) += Asrc[i] * Asrc[j] * weight;
		for (int i = 0; i < 6; ++i)
			BMat[srcPos + i] += Asrc[i] * Bsrc;
	}

	if (_dstId != fixIdx)
	{
		Ades[0] = -dp[1] * dn[0] + dp[0] * dn[1];
		Ades[1] = dp[2] * dn[0] - dp[0] * dn[2];
		Ades[2] = -dp[2] * dn[1] + dp[1] * dn[2];
		Ades[3] = dn[0];
		Ades[4] = dn[1];
		Ades[5] = dn[2];

		sdp = sub_p(sp, dp);
		Bdes = Eigen::Vector3d(dn.data()).dot(sdp) * weight;

		//只计算下三角，节约计算时间
		for (int i = 0; i < 6; ++i)
			for (int j = 0; j <= i; ++j)
				AMat(dstPos + i, dstPos + j) += Ades[i] * Ades[j] * weight;

		for (int i = 0; i < 6; ++i)
			BMat[dstPos + i] += Ades[i] * Bdes;
	}
	if (_dstId == fixIdx || _srcId == fixIdx)
		return;

	if (srcPos > dstPos)
	{
		for (int i = 0; i < 6; ++i)
			for (int j = 0; j < 6; ++j)
				AMat(srcPos + i, dstPos + j) -= Asrc[i] * Ades[j] * weight;
	}
	else
	{
		for (int i = 0; i < 6; ++i)
			for (int j = 0; j < 6; ++j)
				AMat(dstPos + j, srcPos + i) -= Asrc[i] * Ades[j] * weight;
	}
	return;
}

// 根据点对构造系数矩阵
static inline void generate_coefs(const Vector4d& sp, const Vector4d& dp, const double weight, int _srcId, int _dstId,
	Eigen::MatrixXd& AMat, Eigen::VectorXd& BMat,
	array<Matrix<double, 3, 6>, 2> &buffer36, array<double, 2>& dBuffer, array<Vector3d, 2>& vecBuffer, int fixIdx)
{
	auto srcPos = _srcId * 6;
	if (_srcId > fixIdx)
		srcPos -= 6;
	auto dstPos = _dstId * 6;
	if (_dstId > fixIdx)
		dstPos -= 6;

	Vector3d& dsp = vecBuffer[0];
	Vector3d& sdp = vecBuffer[1];

	Matrix<double, 3, 6>& Gsrc = buffer36[0], &Gdes = buffer36[1];
	Gsrc.setZero();
	Gsrc.block(0, 3, 3, 3).setIdentity();
	Gdes.setZero();
	Gdes.block(0, 3, 3, 3).setIdentity();

	if (_srcId != fixIdx)
	{
		Gsrc(0, 0) = -sp[1];
		Gsrc(0, 1) = sp[2];
		Gsrc(1, 0) = sp[0];
		Gsrc(1, 2) = -sp[2];
		Gsrc(2, 1) = -sp[0];
		Gsrc(2, 2) = sp[1];

		//只计算下三角，节约计算时间
		for (int i = 0; i < 6; ++i)
			for (int j = 0; j <= i; ++j)
				AMat(i + srcPos, j + srcPos) += (Gsrc(0, i) * Gsrc(0, j) + Gsrc(1, i) * Gsrc(1, j) + Gsrc(2, i) * Gsrc(2, j))* weight;
		dsp = sub_p(dp, sp);
		for (int i = 0; i < 6; ++i)
			BMat[srcPos + i] += (Gsrc(0, i) * dsp[0] + Gsrc(1, i) * dsp[1] + Gsrc(2, i) * dsp[2])  * weight;
	}

	if (_dstId != fixIdx)
	{
		Gdes(0, 0) = -dp[1];
		Gdes(0, 1) = dp[2];
		Gdes(1, 0) = dp[0];
		Gdes(1, 2) = -dp[2];
		Gdes(2, 1) = -dp[0];
		Gdes(2, 2) = dp[1];

		//只计算下三角，节约计算时间
		for (int i = 0; i < 6; ++i)
			for (int j = 0; j <= i; ++j)
				AMat(i + dstPos, j + dstPos) += (Gdes(0, i) * Gdes(0, j) + Gdes(1, i) * Gdes(1, j) + Gdes(2, i) * Gdes(2, j))* weight;

		sdp = sub_p(sp, dp);
		for (int i = 0; i < 6; ++i)
			BMat[i + dstPos] += (Gdes(0, i) * sdp[0] + Gdes(1, i) * sdp[1] + Gdes(2, i) * sdp[2])  * weight;
	}
	if (_dstId == fixIdx || _srcId == fixIdx)
		return;

	if (srcPos > dstPos)
	{
		for (int i = 0; i < 6; ++i)
			for (int j = 0; j < 6; ++j)
				AMat(i + srcPos, j + dstPos) -= (Gsrc(0, i) * Gdes(0, j) + Gsrc(1, i) * Gdes(1, j) + Gsrc(2, i) * Gdes(2, j))* weight;
	}
	else
	{
		for (int i = 0; i < 6; ++i)
			for (int j = 0; j < 6; ++j)
				AMat(j + dstPos, i + srcPos) -= (Gsrc(0, i) * Gdes(0, j) + Gsrc(1, i) * Gdes(1, j) + Gsrc(2, i) * Gdes(2, j))* weight;
	}

}

	static void flush(Eigen::MatrixXd& AMat, Eigen::VectorXd& BMat, IFinder::Output& ddd, int dst, int src, const Eigen::Vector3d& srcC, const Eigen::Vector3d& dstC, int fixIdx, bool slide)
	{
		array<Matrix<double, 6, 1>, 2> buffer61; array<double, 2> dBuffer; array<Vector3d, 2> vecBuffer;
		array<Matrix<double, 3, 6>, 2> buffer36;
		for (int i = 0; i < ddd[0].size(); ++i)
		{
			for (int j = 0; j < 3; ++j)
			{
				ddd[0][i][j] -= srcC[j];
				ddd[1][i][j] -= dstC[j];
			}
			if(!slide)
				generate_coefs_normal(ddd[0][i], ddd[1][i], ddd[2][i], 1.0, src, dst, AMat, BMat, buffer61, dBuffer, vecBuffer, fixIdx);
			else
				generate_coefs(ddd[0][i], ddd[1][i], 1.0, src, dst, AMat, BMat, buffer36, dBuffer, vecBuffer, fixIdx);

		}
		return;
	}

	static int get_rigid(const Eigen::MatrixXd& XMat, std::vector<RigidMatrix>& rigids, const std::vector<int>& group, int fixedIdx, IFinder* finder)
	{
		if (XMat.rows() <= 0 || XMat.rows() % 6 != 0)
			return -2;
		int regionSz = XMat.rows() / 6 + 1;
		if (regionSz != group.size())
			return -1;

		for (int i = 0; i < (int)XMat.rows(); i += 6) {
			double ca = std::cos(XMat(i, 0));
			double cb = std::cos(XMat(i + 1, 0));
			double cr = std::cos(XMat(i + 2, 0));
			double sa = std::sin(XMat(i, 0));
			double sb = std::sin(XMat(i + 1, 0));
			double sr = std::sin(XMat(i + 2, 0));

			// 得到是第一个模型的刚体变换
			size_t _id = i / 6;

			if (_id >= fixedIdx) ++_id;

			auto& dstRt = rigids[group[_id]];
			auto fixedCenter = finder->center(group[fixedIdx]);
			auto center = finder->center(group[_id]);
			dstRt.get_translation() << XMat(i + 3, 0), XMat(i + 4, 0), XMat(i + 5, 0);
			dstRt.get_rotation() << ca*cb, ca*sb*sr - sa*cr, ca*sb*cr + sa*sr,
				sa*cb, sa*sb*sr + ca*cr, sa*sb*cr - ca*sr,
				-sb, cb*sr, cb*cr;


			//去除T中,中心点的影响
			dstRt.get_translation() += fixedCenter - dstRt.get_rotation() * center;
		}

		return 0;
	}


	InGroupRegistration::InGroupRegistration(IFinder* finder, IGrouper* grouper)
		:finder(finder), grouper(grouper)
	{

	}

	void InGroupRegistration::process_ingroup(bool useTbb, bool slideCheck, bool useRef, double refWeight, int iterNum, int dumpStartId, bool dumpOnce)
	{
		this->useTbb = useTbb;
		this->slideCheck = slideCheck;
		this->refWeight = refWeight;
		auto& gs = grouper->group_info();
		std::vector<bool> slideFlag(gs.size(), false);
		if (slideCheck)
		{
			IFinder::Output datas;
			FinderBuffer pbuffer;
			for (int i = 0; i < gs.size(); ++i)
			{
				if (gs[i].size() <= 1)
					continue;
				for (int j = 1; j < gs[i].size(); ++j)
				{
					auto id1 = gs[i][0];
					auto id2 = gs[i][j];
					finder->get_corr_points_d(id2, id1, CorrPointType(CorrPointClass_e::CLASS_CLOUD, CorrPointErrorType_e::TYPE_NORMAL_DIS), datas, pbuffer);
					auto& dps = datas[1];
					auto& dns = datas[2];
					bool notSlide = fff(dps, dns, 1.0);
					if (notSlide)
						continue;
					slideFlag[i] = true;
					break;
				}
			}
		}

		bool dump = regDebug.get_property_b("ElementBasedRegistration::Option::dump");

		std::vector<std::vector<RigidMatrix>> rts;
		std::vector<std::vector<float>> errss;
		for (int i = 0; i <= iterNum; ++i)
		{
			if(dump)
			{
				std::vector<RigidMatrix> rt0;
				rt0.clear();
				for (int k = 0; k < finder->frame_size(); ++k)
					rt0.push_back(finder->get_delta_rt(k));
				rts.push_back(rt0);
				if (i == iterNum)
					break;
			}
			//("ingroup registration %i...\n", i + 1);
			process_once(slideFlag, useRef);
			errss.push_back(errs);
		}
		
		if (dump)
		{
			auto dumpPath = regDebug.get_property("ElementBasedRegistration::Option::dumpPath");
			//重写scene
			RegistrationTest::Scnene sc;
			{
				RegistrationTest::Scnene::reset_folder(dumpPath);
				sc.set_cloud(finder->to_cloud());
				sc.set_folder(dumpPath);
				std::vector<int> frames;
				std::set<int> _ss;
				for (auto& t : grouper->group_info())
				{
					for (auto& s : t)
						_ss.insert(s);
				}
				for (auto& s : _ss)
					frames.push_back(s);
				sc.write_cloud(frames);
			}
			dumpId = rts.size() - 1;
			for (int i = 0; i < rts.size() - 1; ++i)
			{
				auto& rt0 = rts[i];
				auto& rt1 = rts[i];
				std::vector<float> rts;
				for (int i = 0; i < finder->frame_size(); ++i)
				{
					auto rt = rt0[i];
					for (int row = 0; row < 3; row++)
						for (int col = 0; col < 3; ++col)
						{
							rts.push_back(rt.get_rotation()(row, col));
						}
					for (int row = 0; row < 3; row++)
						rts.push_back(rt.get_translation()[row]);
				}
				sc.set_id(i);
				sc.set_rts_init(rts);
				sc.set_groupinfo(grouper->group_info());
				sc.set_folder(dumpPath);
				rts.clear();
				for (int i = 0; i < finder->frame_size(); ++i)
				{
					auto rt = rt1[i];
					for (int row = 0; row < 3; row++)
						for (int col = 0; col < 3; ++col)
						{
							rts.push_back(rt.get_rotation()(row, col));
						}
					for (int row = 0; row < 3; row++)
						rts.push_back(rt.get_translation()[row]);
				}
				sc.set_rts_delta(rts);
				sc.write_corrpoint();
			}
		}//dump

		return;
	}

	void InGroupRegistration::process_ingroup(int cloudConnectedSize, bool useTbb, double refWeight, int iterNum, int dumpStartId)
	{
		this->useTbb = useTbb;
		this->slideCheck = false;
		this->refWeight = refWeight;
		this->cloudConnectedSize = cloudConnectedSize;
		auto& gs = grouper->group_info();
		std::vector<bool> slideFlag(gs.size(), false);

		for (int i = 0; i < iterNum; ++i)
		{
			std::vector<RigidMatrix> rt0;
			for (int i = 0; i < finder->frame_size(); ++i)
				rt0.push_back(finder->get_delta_rt(i));
			//("ingroup registration %i...\n", i + 1);
			process_once(slideFlag, true);
			if(dumpStartId > 0)
			{
				auto dumpPath = regDebug.get_property("ElementBasedRegistration::Option::dumpPath");
				//重写scene
				RegistrationTest::Scnene sc;

				std::vector<float> rts;
				for (int i = 0; i < finder->frame_size(); ++i)
				{
					auto rt = rt0[i];
					for (int row = 0; row < 3; row++)
						for (int col = 0; col < 3; ++col)
						{
							rts.push_back(rt.get_rotation()(row, col));
						}
					for (int row = 0; row < 3; row++)
						rts.push_back(rt.get_translation()[row]);
				}
				sc.set_id(dumpStartId + i);
				sc.set_rts_init(rts);
				sc.set_groupinfo(grouper->group_info());
				sc.set_folder(dumpPath);
				rts.clear();
				for (int i = 0; i < finder->frame_size(); ++i)
				{
					auto rt = finder->get_delta_rt(i);
					for (int row = 0; row < 3; row++)
						for (int col = 0; col < 3; ++col)
						{
							rts.push_back(rt.get_rotation()(row, col));
						}
					for (int row = 0; row < 3; row++)
						rts.push_back(rt.get_translation()[row]);
				}
				sc.set_rts_delta(rts);
				sc.write_corrpoint();
			}//dump
		}//for
	}
	
	int InGroupRegistration::dump_id()
	{
		return dumpId;
	}
	void InGroupRegistration::process_once(const std::vector<bool>& slideFlag, bool useRef)
	{
		auto& gs = grouper->group_info();
		auto& gcs = grouper->centers();
		std::vector<int> runningGroups;
		for (int i = 0; i < gs.size(); ++i)
			if (gs[i].size() > 1)
			{
				runningGroups.push_back(i);
			}
		CorrPointType t(CorrPointClass_e::CLASS_CLOUD, CorrPointErrorType_e::TYPE_NORMAL_DIS);
		CorrPointType t2(CorrPointClass_e::CLASS_CLOUD, CorrPointErrorType_e::TYPE_DIS);
		std::vector<CorrPointClass_e> refClasses;
		auto types = finder->support_types();
		if(useRef)
		{
			for (auto& t : types)
				if (t.classType == CorrPointClass_e::CLASS_REF_WITH_ID || t.classType == CorrPointClass_e::CLASS_REF)
					refClasses.push_back(t.classType);
			auto newSz = std::unique(refClasses.begin(), refClasses.end()) - refClasses.begin();
			refClasses.resize(newSz);
		}
		std::vector<RigidMatrix> allDeltaRt(finder->frame_size());
		auto cloudConnectedSize = this->cloudConnectedSize;
		errs.resize(runningGroups.size());
		auto tbb_func = [&](uint64_t s, uint64_t e) ->void
		{
			Eigen::MatrixXd AMat;
			Eigen::VectorXd BMat;
			FinderBuffer buffer;
			IFinder::Output ddd, ddd2[2];
			for (size_t i = s; i != e; ++i)
			{
				errs[i] = 0;
				int errsN = 0;
				auto& gg = gs[runningGroups[i]];
				auto g = gg;
				AMat.resize(g.size() * 6 - 6, g.size() * 6 - 6);
				AMat.setZero();
				BMat.resize(AMat.rows());
				BMat.setZero();
				for (int idx1 = 0; idx1 < g.size(); ++idx1)
				{
					for (int idx2 = idx1 + 1; idx2 < g.size(); ++idx2)
					{
						auto& sId = g[idx2];
						auto& dId = g[idx1];
						auto srcC = finder->center(sId);
						auto dstC = finder->center(dId);
						if (cloudConnectedSize < 0 || runningGroups[i] < cloudConnectedSize)
						{
							if (!slideFlag[runningGroups[i]])
								finder->get_corr_points_d(sId, dId, t, ddd, buffer);
							else
								finder->get_corr_points_d(sId, dId, t2, ddd, buffer);
						}
						else
						{
							int j = 0;
						}
						std::vector<double> w(ddd[0].size(), 1.0);
						auto err = finder->cal_error_value_d(ddd, t.errorType, w);
						errs[i] += err;
						errsN += ddd[0].size();
						flush(AMat, BMat, ddd, idx1, idx2, srcC, dstC, 0, slideFlag[runningGroups[i]]);
						if (useRef)
						{
							std::vector<double> w2;
							for(int k = 0; k < 2; ++k)
								finder->get_corr_points_d(sId, dId, CorrPointType(refClasses[k], CorrPointErrorType_e::TYPE_DIS), ddd2[k], buffer);
							double wT = ddd[0].size() * refWeight;
							int sz1 = ddd2[0][0].size();
							int sz2 = ddd2[1][0].size();
							w2.assign(sz1, wT / (sz1 + sz2));
							flush(AMat, BMat, ddd2[0], idx1, idx2, srcC, dstC, 0, true);
							if(sz2 > 0)
							{
								w2.assign(sz2, wT / (sz1 + sz2));
								flush(AMat, BMat, ddd2[1], idx1, idx2, srcC, dstC, 0, true);
							}
						}
					}
				}
				errs[i] /= (double)errsN + 1.0e-10;
				for (int r = 0; r < AMat.rows(); ++r)
					for (int c = r + 1; c < AMat.cols(); ++c)
						AMat(r, c) = AMat(c, r);
				Eigen::VectorXd XMat = AMat.ldlt().solve(BMat);
				//XMat->deltaRTs
				get_rigid(XMat, allDeltaRt, g, 0, finder);
			}
		};
		if (useTbb)
			RegistrationHelper::tbb_run(0, runningGroups.size(), tbb_func);
		else
			tbb_func(0, runningGroups.size());

		for (int i = 0; i < finder->frame_size(); ++i)
		{
			finder->update_delta_rt(i, allDeltaRt[i]);
		}
		grouper->update_center(finder);
		finder->init_corr_points();

		return;
	}

