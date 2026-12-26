////////////////////////////////////////////////////////////////////
// UtilDevice.h
//
// Copyright 2007 cDc@seacave
// Distributed under the Boost Software License, Version 1.0
// (See http://www.boost.org/LICENSE_1_0.txt)

#ifndef  __SEACAVE_DEVICE_H__
#define  __SEACAVE_DEVICE_H__


// I N C L U D E S /////////////////////////////////////////////////


// D E F I N E S ///////////////////////////////////////////////////

// the description of the --device parameter, the same in all the apps
#define DEVICE_HELP \
	"device to compute on: 'auto' uses the first one available of CUDA (HIP in an AMD build), Metal, OpenCL and CPU; 'cuda', 'metal', 'opencl' or 'cpu' " \
	"use only the named one (the CPU if it is not available); with several CUDA or OpenCL GPUs the fastest is used, " \
	"or the one whose index is appended, ex. 'cuda:1'"


// S T R U C T S ///////////////////////////////////////////////////

namespace SEACAVE {

// in the order AUTO tries them; CUDA stands for HIP in a HIP build
enum class DeviceType { AUTO, CUDA, METAL, OPENCL, CPU };

// the name of the device type in the log
GENERAL_API LPCTSTR GetDeviceName(DeviceType);

// the device the user asks for: as text "<type>[:<index>]" (case-insensitive, see DEVICE_HELP)
struct GENERAL_API DeviceSelection {
	DeviceType type = DeviceType::AUTO;
	int index = -1; // among the CUDA or OpenCL GPUs, negative for the fastest

	// whether the given type of device may be used
	bool Allows(DeviceType _type) const { return type == DeviceType::AUTO || type == _type; }

	// returns false, leaving the selection unchanged, if the text is not valid
	bool Set(const String& text);
	String ToString() const;
};
// parse and print it as a command line parameter
GENERAL_API std::istream& operator >> (std::istream&, DeviceSelection&);
GENERAL_API std::ostream& operator << (std::ostream&, const DeviceSelection&);

// the selection of the application, set by --device
extern GENERAL_API DeviceSelection deviceSelection;
/*----------------------------------------------------------------*/

} // namespace SEACAVE

#endif // __SEACAVE_DEVICE_H__
