////////////////////////////////////////////////////////////////////
// UtilDevice.cpp
//
// Copyright 2007 cDc@seacave
// Distributed under the Boost Software License, Version 1.0
// (See http://www.boost.org/LICENSE_1_0.txt)

#include "Common.h"
#include "UtilDevice.h"

namespace SEACAVE {

// S T R U C T S ///////////////////////////////////////////////////

GENERAL_API DeviceSelection deviceSelection;

LPCTSTR GetDeviceName(DeviceType type)
{
	switch (type) {
	#ifdef _USE_HIP
	case DeviceType::CUDA: return _T("HIP");
	#else
	case DeviceType::CUDA: return _T("CUDA");
	#endif
	case DeviceType::METAL: return _T("Metal");
	case DeviceType::OPENCL: return _T("OpenCL");
	case DeviceType::CPU: return _T("CPU");
	default: return _T("auto");
	}
}

bool DeviceSelection::Set(const String& text)
{
	const String lower(text.ToLower());
	const size_t separator(lower.find(_T(':')));
	const String name(lower.substr(0, separator));
	DeviceSelection selection;
	if (name == _T("cuda") || name == _T("hip"))
		selection.type = DeviceType::CUDA;
	else if (name == _T("metal"))
		selection.type = DeviceType::METAL;
	else if (name == _T("opencl"))
		selection.type = DeviceType::OPENCL;
	else if (name == _T("cpu"))
		selection.type = DeviceType::CPU;
	else if (name != _T("auto"))
		return false;
	if (separator != String::npos) {
		const String digits(lower.substr(separator+1));
		if ((selection.type != DeviceType::CUDA && selection.type != DeviceType::OPENCL) ||
			digits.empty() || digits.size() > 3 || digits.find_first_not_of(_T("0123456789")) != String::npos)
			return false;
		selection.index = std::atoi(digits.c_str());
	}
	*this = selection;
	return true;
}

String DeviceSelection::ToString() const
{
	const String name(String(GetDeviceName(type)).ToLower());
	return index < 0 ? name : name + String::FormatString(_T(":%d"), index);
}

std::istream& operator >> (std::istream& st, DeviceSelection& selection)
{
	std::string text;
	if (st >> text && !selection.Set(text))
		st.setstate(std::ios::failbit);
	return st;
}

std::ostream& operator << (std::ostream& st, const DeviceSelection& selection)
{
	return st << selection.ToString().c_str();
}
/*----------------------------------------------------------------*/

} // namespace SEACAVE
