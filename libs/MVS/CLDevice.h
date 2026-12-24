/*
* CLDevice.h
*
* Copyright (c) 2014-2026 SEACAVE
*
* Author(s):
*
*      cDc <cdc.seacave@gmail.com>
*
*
* This program is free software: you can redistribute it and/or modify
* it under the terms of the GNU Affero General Public License as published by
* the Free Software Foundation, either version 3 of the License, or
* (at your option) any later version.
*
* This program is distributed in the hope that it will be useful,
* but WITHOUT ANY WARRANTY; without even the implied warranty of
* MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
* GNU Affero General Public License for more details.
*
* You should have received a copy of the GNU Affero General Public License
* along with this program.  If not, see <http://www.gnu.org/licenses/>.
*
*
* Additional Terms:
*
*      You are required to preserve legal notices and author attributions in
*      that material or in the Appropriate Legal Notices displayed by works
*      containing it.
*/

/*
* The OpenCL device of the OpenCL compute backend (PatchMatchCL):
* the choice of the device (--gpu-device), its context and limits, its free memory, building the
* embedded kernels and the error check of the OpenCL calls.
* Internal to the library: unlike the public backend headers it includes the OpenCL headers.
*/

#ifndef _MVS_CLDEVICE_H_
#define _MVS_CLDEVICE_H_

#ifdef _USE_OPENCL

// the host API of OpenCL 1.2, the version of the kernel language too
#define CL_TARGET_OPENCL_VERSION 120
#include <CL/cl.h>
#if defined(__linux__)
#include <CL/cl_ext.h> // cl_khr_pci_bus_info
#endif

#include <atomic>
#include <memory>

// log a failed OpenCL call (err != CL_SUCCESS) and return false so callers can fall back cleanly
#define CL_TRY(call) do { if (!::MVS::CL::ReportError((call), #call, __FILE__, __LINE__)) return false; } while (0)

namespace MVS {

namespace CL {

// reports a failed OpenCL call (err != CL_SUCCESS) and returns false; returns true on CL_SUCCESS
bool ReportError(cl_int err, const char* call, const char* file, int line);

// a string property of the device (trailing blanks removed), empty if it cannot be read
String DeviceInfoString(cl_device_id device, cl_device_info param);

// a scalar property of the device, zero if it cannot be read
template <typename T>
T DeviceInfo(cl_device_id device, cl_device_info param)
{
	T value{};
	clGetDeviceInfo(device, param, sizeof(T), &value, NULL);
	return value;
}

// the device requested by SEACAVE::CUDA::desiredDeviceIDs (shared by all GPU backends, set by --gpu-device):
// -1 the GPU with the most compute units times clock (as CUDA picks its best device), >=0 the first
// listed index among the GPUs of all platforms, a CPU sentinel none; NULL if there is no such device
cl_device_id SelectDevice();

// reports that no device was found (with a hint how to enable Mesa rusticl), unless the CPU was requested
void LogNoDevice();

// the free and the total memory of the device in bytes (free: from the amdgpu counters in sysfs when the
// device reports its PCI address, else all of it)
void DeviceMemory(cl_device_id device, size_t& freeMemory, size_t& totalMemory);

// a device with its context and limits, shared by the backend instances alive at a time; each instance
// owns its queues, programs, kernel objects and buffers (see PatchMatchCL.cpp why programs are not shared)
struct Device {
	cl_device_id device = NULL;
	cl_context context = NULL;
	bool valid = false; // the context exists and the device supports images
	// device limits
	cl_ulong maxAlloc = 0;
	size_t maxImageWidth = 0, maxImageHeight = 0, maxImageLayers = 0;

	explicit Device(cl_device_id);
	~Device();

	// builds embedded kernels (src) after the camera models (CameraModelsCL.cl) with the given options; the build
	// log is reported on failure (name: what the kernels are), the device at the first build; NULL on failure
	cl_program BuildProgram(const std::string& options, const char* src, const char* name);

private:
	std::atomic<bool> built{false}; // a program was built (the device is reported once)
};

// the shared device of the requested GPU, created by the first caller and released with the last holder;
// nullptr if there is no such device (reported), else check Device::valid
std::shared_ptr<Device> AcquireDevice();

} // namespace CL

} // namespace MVS

#endif // _USE_OPENCL

#endif // _MVS_CLDEVICE_H_
