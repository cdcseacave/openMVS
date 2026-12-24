/*
* CLDevice.cpp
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

#include "Common.h"
#include "CLDevice.h"

#ifdef _USE_OPENCL

#include <fstream>
#include <mutex>

#include "CameraModelsCL_cl.h" // kCameraModelsCL: the embedded CameraModelsCL.cl

using namespace MVS;


// D E F I N E S ///////////////////////////////////////////////////

#pragma push_macro("VERBOSE")
#undef VERBOSE
#define VERBOSE(...) LOG(lt, __VA_ARGS__)
DEFINE_LOG_NAME(lt, _T("CLDevice"));


// S T R U C T S ///////////////////////////////////////////////////

namespace {

// the GPU devices of all platforms, in platform order; only the devices that can build programs
std::vector<cl_device_id> ListGPUDevices()
{
	std::vector<cl_device_id> devices;
	cl_uint numPlatforms = 0;
	// no platform at all is an error code (CL_PLATFORM_NOT_FOUND_KHR) of the ICD loader, not an empty list
	if (clGetPlatformIDs(0, NULL, &numPlatforms) != CL_SUCCESS || numPlatforms == 0)
		return devices;
	std::vector<cl_platform_id> platforms(numPlatforms);
	if (clGetPlatformIDs(numPlatforms, platforms.data(), NULL) != CL_SUCCESS)
		return devices;
	for (cl_platform_id platform: platforms) {
		cl_uint numDevices = 0;
		if (clGetDeviceIDs(platform, CL_DEVICE_TYPE_GPU, 0, NULL, &numDevices) != CL_SUCCESS || numDevices == 0)
			continue;
		std::vector<cl_device_id> platformDevices(numDevices);
		if (clGetDeviceIDs(platform, CL_DEVICE_TYPE_GPU, numDevices, platformDevices.data(), NULL) != CL_SUCCESS)
			continue;
		for (cl_device_id device: platformDevices)
			if (CL::DeviceInfo<cl_bool>(device, CL_DEVICE_AVAILABLE) && CL::DeviceInfo<cl_bool>(device, CL_DEVICE_COMPILER_AVAILABLE))
				devices.push_back(device);
	}
	return devices;
}

} // namespace

bool CL::ReportError(cl_int err, const char* call, const char* file, int line)
{
	if (err == CL_SUCCESS)
		return true;
	VERBOSE("error: OpenCL %s:%d: %s (code %d)", file, line, call, err);
	return false;
}

String CL::DeviceInfoString(cl_device_id device, cl_device_info param)
{
	size_t len = 0;
	if (clGetDeviceInfo(device, param, 0, NULL, &len) != CL_SUCCESS || len == 0)
		return String();
	std::string value(len, '\0');
	if (clGetDeviceInfo(device, param, len, &value[0], NULL) != CL_SUCCESS)
		return String();
	value.resize(strlen(value.c_str()));
	value.erase(value.find_last_not_of(' ') + 1); // ex. "OpenCL 3.1 "
	return String(value);
}

cl_device_id CL::SelectDevice()
{
	const String& deviceIDs = SEACAVE::CUDA::desiredDeviceIDs;
	if (SEACAVE::CUDA::isCpuRequested(deviceIDs))
		return NULL;
	const std::vector<cl_device_id> devices(ListGPUDevices());
	if (devices.empty())
		return NULL;
	const int deviceID = std::atoi(deviceIDs.c_str());
	if (deviceID >= 0) {
		if (deviceIDs.find(',') != String::npos)
			DEBUG("OpenCL: only the first of the GPU devices '%s' is used", deviceIDs.c_str());
		if ((size_t)deviceID >= devices.size()) {
			VERBOSE("error: OpenCL GPU device %d requested, but only %u found", deviceID, (unsigned)devices.size());
			return NULL;
		}
		return devices[deviceID];
	}
	cl_device_id best = NULL;
	uint64_t bestScore = 0;
	for (cl_device_id device: devices) {
		const uint64_t score = (uint64_t)DeviceInfo<cl_uint>(device, CL_DEVICE_MAX_COMPUTE_UNITS) *
			std::max(DeviceInfo<cl_uint>(device, CL_DEVICE_MAX_CLOCK_FREQUENCY), 1u);
		if (best == NULL || score > bestScore) {
			best = device;
			bestScore = score;
		}
	}
	return best;
}

void CL::LogNoDevice()
{
	if (SEACAVE::CUDA::isCpuRequested(SEACAVE::CUDA::desiredDeviceIDs))
		return;
	#if defined(__linux__)
	VERBOSE("OpenCL: no GPU device found; with Mesa rusticl enable the driver, ex. RUSTICL_ENABLE=radeonsi");
	#else
	VERBOSE("OpenCL: no GPU device found; verify that an OpenCL 1.2+ GPU driver is installed");
	#endif
}

void CL::DeviceMemory(cl_device_id device, size_t& freeMemory, size_t& totalMemory)
{
	ASSERT(device != NULL);
	totalMemory = (size_t)DeviceInfo<cl_ulong>(device, CL_DEVICE_GLOBAL_MEM_SIZE);
	freeMemory = totalMemory;
	#if defined(__linux__) && defined(CL_DEVICE_PCI_BUS_INFO_KHR)
	// On Linux amdgpu drivers, query exact free VRAM from sysfs; OpenCL itself reports only total size.
	if (DeviceInfoString(device, CL_DEVICE_EXTENSIONS).find("cl_khr_pci_bus_info") == String::npos)
		return;
	cl_device_pci_bus_info_khr bus;
	if (clGetDeviceInfo(device, CL_DEVICE_PCI_BUS_INFO_KHR, sizeof(bus), &bus, NULL) != CL_SUCCESS)
		return;
	const String dir(String::FormatString("/sys/bus/pci/devices/%04x:%02x:%02x.%x/", bus.pci_domain, bus.pci_bus, bus.pci_device, bus.pci_function));
	unsigned long long total = 0, used = 0;
	std::ifstream fTotal(dir + "mem_info_vram_total"), fUsed(dir + "mem_info_vram_used");
	if (!(fTotal >> total) || !(fUsed >> used) || total == 0 || used > total)
		return;
	totalMemory = (size_t)total;
	freeMemory = (size_t)(total - used);
	#endif
}

CL::Device::Device(cl_device_id _device)
	:
	device(_device)
{
	ASSERT(device != NULL);
	cl_int err;
	context = clCreateContext(NULL, 1, &device, NULL, NULL, &err);
	if (err != CL_SUCCESS) {
		VERBOSE("error: OpenCL context not created (%d)", err);
		return;
	}
	maxAlloc = DeviceInfo<cl_ulong>(device, CL_DEVICE_MAX_MEM_ALLOC_SIZE);
	maxImageWidth = DeviceInfo<size_t>(device, CL_DEVICE_IMAGE2D_MAX_WIDTH);
	maxImageHeight = DeviceInfo<size_t>(device, CL_DEVICE_IMAGE2D_MAX_HEIGHT);
	maxImageLayers = DeviceInfo<size_t>(device, CL_DEVICE_IMAGE_MAX_ARRAY_SIZE);
	if (!DeviceInfo<cl_bool>(device, CL_DEVICE_IMAGE_SUPPORT)) {
		VERBOSE("error: the OpenCL device has no image support");
		return;
	}
	valid = true;
}

CL::Device::~Device()
{
	if (context)
		clReleaseContext(context);
}

cl_program CL::Device::BuildProgram(const std::string& options, const char* src, const char* name)
{
	TIMER_START();
	const bool first = !built.exchange(true);
	// the camera models in front of the kernels, whose lines are then counted from 1 again (build log)
	const char* sources[3] = {kCameraModelsCL, "\n#line 1\n", src};
	cl_int err;
	cl_program prog = clCreateProgramWithSource(context, 3, sources, NULL, &err);
	if (err != CL_SUCCESS) {
		VERBOSE("error: OpenCL program not created (%d)", err);
		return NULL;
	}
	err = clBuildProgram(prog, 1, &device, options.c_str(), NULL, NULL);
	if (err != CL_SUCCESS) {
		size_t len = 0;
		clGetProgramBuildInfo(prog, device, CL_PROGRAM_BUILD_LOG, 0, NULL, &len);
		std::string log(len, '\0');
		if (len)
			clGetProgramBuildInfo(prog, device, CL_PROGRAM_BUILD_LOG, len, &log[0], NULL);
		VERBOSE("error: the OpenCL %s kernels do not build (%d, options '%s'):\n%s", name, err, options.c_str(), log.c_str());
		clReleaseProgram(prog);
		return NULL;
	}
	if (first) // the first program: report the device
		VERBOSE("OpenCL device: %s (%s, %u compute units, %u MiB); kernels built in %.0f ms",
			DeviceInfoString(device, CL_DEVICE_NAME).c_str(), DeviceInfoString(device, CL_DEVICE_VERSION).c_str(),
			DeviceInfo<cl_uint>(device, CL_DEVICE_MAX_COMPUTE_UNITS),
			(unsigned)(DeviceInfo<cl_ulong>(device, CL_DEVICE_GLOBAL_MEM_SIZE) >> 20),
			(double)TIMER_GET());
	return prog;
}

std::shared_ptr<CL::Device> CL::AcquireDevice()
{
	static std::mutex mutex;
	static std::weak_ptr<Device> current;
	const cl_device_id device = SelectDevice();
	if (device == NULL) {
		LogNoDevice();
		return nullptr;
	}
	std::lock_guard<std::mutex> l(mutex);
	std::shared_ptr<Device> shared(current.lock());
	if (shared && shared->device == device)
		return shared;
	shared = std::make_shared<Device>(device);
	if (shared->valid)
		current = shared;
	return shared;
}

#pragma pop_macro("VERBOSE")

#endif // _USE_OPENCL
