#include "DefaultConverge.h"

	DefaultIConverge::DefaultIConverge(double convergence, int iterTime, RegistrationObject* parent)
		:RegistrationObject(parent), m_iterTime(iterTime), m_convergence(convergence)
	{

	}

	bool DefaultIConverge::is_converge(double err)
	{
		int cur = m_curIter;
		++m_curIter;
		if (cur == 0)
		{
			m_errLast = err;
			m_minIter = cur;
			return false;
		}
		if (err + m_convergence <= m_errLast)
		{
			m_errLast = err;
			m_minIter = cur;
			return false;
		}
		m_bnearlyConverge = true;
		if (cur < m_leastNum)
			return false;
		return cur - 5 >= m_minIter;
	}

	bool DefaultIConverge::nearly_converge()
	{
		if (m_leastNum - m_curIter > 7)
			return false;
		return m_bnearlyConverge;
	}

	void DefaultIConverge::reset()
	{
		m_curIter = 0;
		m_errLast = -1;
		m_minIter = -1;
		m_bnearlyConverge = false;
	}

	int DefaultIConverge::loop_times()
	{
		return m_iterTime;
	}
