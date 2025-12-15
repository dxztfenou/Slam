#include "RegistrationPipeline.h"
#include "Abstraction/RegistrationObject.h"
#include "Abstraction/RegistrationPipelineImp.h"
#include "Abstraction/Buffer.h"

namespace Algorithm
{
	class RegistrationBufferImp : public RegistrationBuffer
	{
	public:
		void clear() override
		{
			buf.clear();
		}
		bool clear(int id) override
		{
			return buf.clear(id);
		}
		Registration::Buffer buf;
	};
	std::shared_ptr<RegistrationBuffer> CreateRegistrationBufferImp(Registration::Buffer& buf)
	{
		RegistrationBufferImp* p = new RegistrationBufferImp();
		p->buf = buf;
		return std::shared_ptr<RegistrationBuffer>(p);
	}

	RegistrationPipeline::RegistrationPipeline(const std::vector<const Pointimage*>& frameList, float resampleRate)
	{
		m_type = Type_Pointimage;
		m_data = (void*)(&frameList);
		m_resampleRate = resampleRate;
		m_buffer = std::shared_ptr<RegistrationBuffer>(new RegistrationBufferImp());
	}
	RegistrationPipeline::RegistrationPipeline(const std::vector<3DImage* >& frameList)
	{
		m_type = Type_3DImage;
		m_data = (void*)(&frameList);
		m_buffer = std::shared_ptr<RegistrationBuffer>(new RegistrationBufferImp());
	}

	void RegistrationPipeline::set_group_info_opt(RegGroupOpt regGroupOpt)
	{
		m_groupOpt = regGroupOpt;
	}

	void RegistrationPipeline::set_graph_cut_opt(RegGraphCut regGraphCutOpt)
	{
		m_graphCutOpt = regGraphCutOpt;
	}

	void RegistrationPipeline::set_iteration_opt(RegIterationOpt regIterOpt)
	{
		m_iterOpt = regIterOpt;
	}

	void RegistrationPipeline::set_seach_opt(RegSearchOpt searchOpt)
	{
		m_searchOpt = searchOpt;
	}

	void RegistrationPipeline::set_reg_advance_opt(RegAdvancedOpt regAdvOpt)
	{
		m_regAdvOpt = regAdvOpt;
	}

	RetVal RegistrationPipeline::run(std::vector<RigidMatrix>& deltaRigids, double& errorValue, std::vector<bool>& isDel, CallbackProcFun func)
	{

		RegistrationObject top;
		RegistrationPipelineImp imp;
		RetVal ret;
		Registration::Buffer* pBuffer;
		pBuffer = &(dynamic_cast<RegistrationBufferImp*>(m_buffer.get())->buf);
		if (!pBuffer)
			return RetVal_RUNNING_ERROR;

		std::vector<RigidMatrix> localRt;
		std::vector<bool> localIsDel;

		ret = imp.process(localRt, errorValue, localIsDel,
			m_data, m_type, 
			m_groupOpt, m_graphCutOpt, m_iterOpt, m_searchOpt, m_regAdvOpt,
			m_resampleRate, &top, false, *pBuffer, func, m_optionEx);

		deltaRigids = localRt;
		isDel = localIsDel;

		return ret;
	}

	RetVal RegistrationPipeline::run_with_init_pos(std::vector<RigidMatrix>& deltaRigids, double& errorValue, std::vector<bool>& isDel, CallbackProcFun func)
	{
		RegistrationObject top;
		RegistrationPipelineImp imp;
		RetVal ret;
		Registration::Buffer* pBuffer;
		pBuffer = &(dynamic_cast<RegistrationBufferImp*>(m_buffer.get())->buf);
		if (!pBuffer)
			return RetVal_RUNNING_ERROR;


		std::vector<RigidMatrix> localRt = deltaRigids;  
		std::vector<bool> localIsDel;

		ret = imp.process(localRt, errorValue, localIsDel,
			m_data, m_type,
			m_groupOpt, m_graphCutOpt, m_iterOpt, m_searchOpt,  m_regAdvOpt,
			m_resampleRate, &top, true, *pBuffer, func, m_optionEx);

		deltaRigids = localRt;
		isDel = localIsDel;
		return ret;
	}

}
