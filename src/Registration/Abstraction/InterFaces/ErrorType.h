#ifndef ALGORITHM_ERRORTYPE_H
#define ALGORITHM_ERRORTYPE_H


	// 误差模型
	enum class CorrPointErrorType_e
	{
		TYPE_UNKNOWN = 0,
		TYPE_DIS,				// 普通点，会返回对应点
		TYPE_NORMAL_DIS,		// 法向对应点，会返回对应点以及ref的法向;注意：可向下兼容 TYPE_DIS
		TYPE_MIX_DIS
	};

	// 对应点类型
	enum class CorrPointClass_e
	{
		CLASS_UNKNOWN = 0,
		CLASS_CLOUD,			// 点云
		CLASS_REF,				// 标志点
		CLASS_REF_WITH_ID,		// 带id的标志点
	};

	// 误差模型、对应点类型共同构成一种查找
	struct CorrPointType
	{
		CorrPointErrorType_e errorType = CorrPointErrorType_e::TYPE_UNKNOWN;
		CorrPointClass_e classType = CorrPointClass_e::CLASS_UNKNOWN;

		CorrPointType() {}
		CorrPointType(CorrPointClass_e classType, CorrPointErrorType_e errorType);
		//方便排序
		bool operator<(const CorrPointType& p) const;
	};


	inline CorrPointType::CorrPointType(CorrPointClass_e classType, CorrPointErrorType_e errorType)
		: classType(classType), errorType(errorType)
	{

	}

	inline bool CorrPointType::operator<(const CorrPointType& p) const
	{
		if (p.classType != classType) return classType < p.classType;
		return errorType < p.errorType;
	}


#endif
