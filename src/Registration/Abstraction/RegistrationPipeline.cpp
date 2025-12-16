#include "RegistrationPipeline.h"
#include "Abstraction/RegistrationObject.h"
#include "Abstraction/RegistrationPipelineImp.h"
#include "Abstraction/Buffer.h"
#include <common/commonTool.h>

	// ========== 精简版独立实现（与完整版隔离） ==========
	
	// RegistrationBuffer 实现类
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

	RegistrationPipeline::RegistrationPipeline(const std::vector<const RangeImage*>& frameList)
	{
		m_data = &frameList;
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

	void RegistrationPipeline::set_support_multi_region(RegMultiRegionOpt multiRegionOpt)
	{
		m_multiRegionOpt = multiRegionOpt;
	}

	void RegistrationPipeline::set_reg_advance_opt(RegAdvancedOpt regAdvOpt)
	{
		m_regAdvOpt = regAdvOpt;
	}

	// 标志点功能已移除（精简版不支持标志点）

	RetVal RegistrationPipeline::run(std::vector<RigidMatrix>& deltaRigids, double& errorValue, std::vector<bool>& isDel, CallbackProcFun func)
	{
		RegistrationObject top;
		RegistrationPipelineImp_RangeImageOnly imp;
		RetVal ret;
		Registration::Buffer* pBuffer;
		pBuffer = &(dynamic_cast<RegistrationBufferImp*>(m_buffer.get())->buf);
		if (!pBuffer)
			return RetVal_RUNNING_ERROR;

		// 标志点功能已移除，始终传入 nullptr
		ret = imp.process(deltaRigids, errorValue, isDel,
			m_data, nullptr, nullptr, 
			m_groupOpt, m_graphCutOpt, m_iterOpt, m_searchOpt, m_multiRegionOpt, m_regAdvOpt,
			&top, false, *pBuffer, func, m_optionEx);

		return ret;
	}

	RetVal RegistrationPipeline::run_with_init_pos(std::vector<RigidMatrix>& deltaRigids, double& errorValue, std::vector<bool>& isDel, CallbackProcFun func)
	{
		RegistrationObject top;
		RegistrationPipelineImp_RangeImageOnly imp;
		RetVal ret;
		Registration::Buffer* pBuffer;
		pBuffer = &(dynamic_cast<RegistrationBufferImp*>(m_buffer.get())->buf);
		if (!pBuffer)
			return RetVal_RUNNING_ERROR;

		// 标志点功能已移除，始终传入 nullptr
		ret = imp.process(deltaRigids, errorValue, isDel,
			m_data, nullptr, nullptr,
			m_groupOpt, m_graphCutOpt, m_iterOpt, m_searchOpt, m_multiRegionOpt, m_regAdvOpt,
			&top, true, *pBuffer, func, m_optionEx);

		return ret;
	}

