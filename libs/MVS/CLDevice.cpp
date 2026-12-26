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
#include "PatchMatchCL.h"

#ifdef _USE_OPENCL

#include "CLDevice.h"
#include "CameraModelsCL_cl.h" // kCameraModelsCL: the embedded CameraModelsCL.cl

#include <fstream>

using namespace MVS;


// D E F I N E S ///////////////////////////////////////////////////

#pragma push_macro("VERBOSE")
#undef VERBOSE
#define VERBOSE(...) LOG(lt, __VA_ARGS__)
DEFINE_LOG_NAME(lt, _T("CLDevice"));


// S T R U C T S ///////////////////////////////////////////////////

namespace {

// a scalar property of the device, zero if it cannot be read
template <typename T>
T DeviceInfo(cl_device_id device, cl_device_info param)
{
	T value{};
	clGetDeviceInfo(device, param, sizeof(T), &value, NULL);
	return value;
}

// a string property of the device, empty if it cannot be read
std::string DeviceInfoString(cl_device_id device, cl_device_info param)
{
	size_t len(0);
	clGetDeviceInfo(device, param, 0, NULL, &len);
	std::string value(len, '\0');
	if (len == 0 || clGetDeviceInfo(device, param, len, &value[0], NULL) != CL_SUCCESS)
		return std::string();
	return value.c_str(); // without the terminator
}

// the GPUs of all platforms, in platform order; only the ones that can build programs
std::vector<cl_device_id> ListGPUDevices()
{
	std::vector<cl_device_id> devices;
	// no platform at all is an error code of the ICD loader, not an empty list
	cl_uint numPlatforms(0);
	if (clGetPlatformIDs(0, NULL, &numPlatforms) != CL_SUCCESS || numPlatforms == 0)
		return devices;
	std::vector<cl_platform_id> platforms(numPlatforms);
	clGetPlatformIDs(numPlatforms, platforms.data(), NULL);
	for (cl_platform_id platform: platforms) {
		cl_uint numDevices(0);
		if (clGetDeviceIDs(platform, CL_DEVICE_TYPE_GPU, 0, NULL, &numDevices) != CL_SUCCESS || numDevices == 0)
			continue;
		std::vector<cl_device_id> platformDevices(numDevices);
		clGetDeviceIDs(platform, CL_DEVICE_TYPE_GPU, numDevices, platformDevices.data(), NULL);
		for (cl_device_id device: platformDevices)
			if (DeviceInfo<cl_bool>(device, CL_DEVICE_AVAILABLE) && DeviceInfo<cl_bool>(device, CL_DEVICE_COMPILER_AVAILABLE))
				devices.push_back(device);
	}
	return devices;
}

// the requested device (AcquireDevice), NULL if there is none
cl_device_id SelectDevice()
{
	const String& deviceIDs(SEACAVE::CUDA::desiredDeviceIDs);
	if (SEACAVE::CUDA::isCpuRequested(deviceIDs))
		return NULL;
	const std::vector<cl_device_id> devices(ListGPUDevices());
	const int deviceID(std::atoi(deviceIDs.c_str()));
	if (deviceID >= 0)
		return deviceID < (int)devices.size() ? devices[deviceID] : NULL;
	const auto speed([](cl_device_id device) {
		return (uint64_t)DeviceInfo<cl_uint>(device, CL_DEVICE_MAX_COMPUTE_UNITS) * DeviceInfo<cl_uint>(device, CL_DEVICE_MAX_CLOCK_FREQUENCY);
	});
	const auto best(std::max_element(devices.begin(), devices.end(), [&speed](cl_device_id a, cl_device_id b) { return speed(a) < speed(b); }));
	return best != devices.end() ? *best : NULL;
}

} // namespace

bool CL::ReportError(cl_int err, const char* call, const char* file, int line)
{
	if (err == CL_SUCCESS)
		return true;
	VERBOSE("error: OpenCL %s:%d: %s (code %d)", file, line, call, err);
	return false;
}

bool CL::IsDeviceAvailable()
{
	return SelectDevice() != NULL;
}

bool CL::DeviceMemory(size_t& freeMemory, size_t& totalMemory)
{
	const cl_device_id device(SelectDevice());
	if (device == NULL)
		return false;
	freeMemory = totalMemory = (size_t)DeviceInfo<cl_ulong>(device, CL_DEVICE_GLOBAL_MEM_SIZE);
	#if defined(__linux__) && defined(CL_DEVICE_PCI_BUS_INFO_KHR)
	// OpenCL reports only the total memory; the amdgpu driver counts the used one in sysfs
	cl_device_pci_bus_info_khr bus;
	if (clGetDeviceInfo(device, CL_DEVICE_PCI_BUS_INFO_KHR, sizeof(bus), &bus, NULL) != CL_SUCCESS)
		return true;
	const String dir(String::FormatString("/sys/bus/pci/devices/%04x:%02x:%02x.%x/", bus.pci_domain, bus.pci_bus, bus.pci_device, bus.pci_function));
	size_t total, used;
	if ((std::ifstream(dir + "mem_info_vram_total") >> total) && (std::ifstream(dir + "mem_info_vram_used") >> used) && used < total) {
		totalMemory = total;
		freeMemory = total - used;
	}
	#endif
	return true;
}

CL::Device::Device(cl_device_id _device)
	:
	device(_device)
{
	cl_int err;
	context.reset(clCreateContext(NULL, 1, &device, NULL, NULL, &err));
	if (!ReportError(err, "clCreateContext", __FILE__, __LINE__))
		return;
	VERBOSE("OpenCL device: %s (%s, %u compute units, %u MiB)",
		DeviceInfoString(device, CL_DEVICE_NAME).c_str(), DeviceInfoString(device, CL_DEVICE_VERSION).c_str(),
		DeviceInfo<cl_uint>(device, CL_DEVICE_MAX_COMPUTE_UNITS), (unsigned)(DeviceInfo<cl_ulong>(device, CL_DEVICE_GLOBAL_MEM_SIZE) >> 20));
	if (!DeviceInfo<cl_bool>(device, CL_DEVICE_IMAGE_SUPPORT)) {
		VERBOSE("error: the OpenCL device has no image support");
		return;
	}
	maxAlloc = DeviceInfo<cl_ulong>(device, CL_DEVICE_MAX_MEM_ALLOC_SIZE);
	maxImageWidth = DeviceInfo<size_t>(device, CL_DEVICE_IMAGE2D_MAX_WIDTH);
	maxImageHeight = DeviceInfo<size_t>(device, CL_DEVICE_IMAGE2D_MAX_HEIGHT);
	maxImageLayers = DeviceInfo<size_t>(device, CL_DEVICE_IMAGE_MAX_ARRAY_SIZE);
	valid = true;
}

CL::Queue CL::Device::CreateQueue(cl_command_queue_properties properties) const
{
	cl_int err;
	Queue queue(clCreateCommandQueue(context.get(), device, properties, &err));
	ReportError(err, "clCreateCommandQueue", __FILE__, __LINE__);
	return queue;
}

CL::Mem CL::Device::CreateBuffer(cl_mem_flags flags, size_t size) const
{
	cl_int err;
	Mem mem(clCreateBuffer(context.get(), flags, size, NULL, &err));
	ReportError(err, "clCreateBuffer", __FILE__, __LINE__);
	return mem;
}

CL::Mem CL::Device::CreateImageArray(const cv::Size& size, int layers) const
{
	const cl_image_format format = {CL_R, CL_FLOAT};
	cl_image_desc desc = {};
	desc.image_type = CL_MEM_OBJECT_IMAGE2D_ARRAY;
	desc.image_width = (size_t)size.width;
	desc.image_height = (size_t)size.height;
	desc.image_array_size = (size_t)layers;
	cl_int err;
	Mem mem(clCreateImage(context.get(), CL_MEM_READ_ONLY, &format, &desc, NULL, &err));
	ReportError(err, "clCreateImage", __FILE__, __LINE__);
	return mem;
}

CL::Program CL::Device::BuildProgram(const std::string& options, const char* src) const
{
	TD_TIMER_STARTD();
	// the lines of the kernels are counted from 1 again after the camera models (build log)
	const char* sources[] = {kCameraModelsCL, "\n#line 1\n", src};
	cl_int err;
	Program program(clCreateProgramWithSource(context.get(), 3, sources, NULL, &err));
	if (!ReportError(err, "clCreateProgramWithSource", __FILE__, __LINE__))
		return Program();
	if (!ReportError(clBuildProgram(program.get(), 1, &device, ("-cl-std=CL1.2 " + options).c_str(), NULL, NULL), "clBuildProgram", __FILE__, __LINE__)) {
		size_t len(0);
		clGetProgramBuildInfo(program.get(), device, CL_PROGRAM_BUILD_LOG, 0, NULL, &len);
		std::string log(len, '\0');
		clGetProgramBuildInfo(program.get(), device, CL_PROGRAM_BUILD_LOG, len, &log[0], NULL);
		VERBOSE("error: the OpenCL kernels do not build (options '%s'):\n%s", options.c_str(), log.c_str());
		return Program();
	}
	DEBUG_EXTRA("OpenCL kernels built with '%s' (%s)", options.c_str(), TD_TIMER_GET_FMT().c_str());
	return program;
}

CL::Kernel CL::Device::CreateKernel(const Program& program, const char* name)
{
	cl_int err;
	Kernel kernel(clCreateKernel(program.get(), name, &err));
	ReportError(err, name, __FILE__, __LINE__);
	return kernel;
}

std::shared_ptr<CL::Device> CL::AcquireDevice()
{
	static std::mutex mutex;
	static std::weak_ptr<Device> current;
	const cl_device_id device(SelectDevice());
	if (device == NULL) {
		if (!SEACAVE::CUDA::isCpuRequested(SEACAVE::CUDA::desiredDeviceIDs))
			VERBOSE("WARNING: OpenCL GPU device '%s' not found (Mesa rusticl needs its driver enabled, ex. RUSTICL_ENABLE=radeonsi)", SEACAVE::CUDA::desiredDeviceIDs.c_str());
		return nullptr;
	}
	const std::lock_guard<std::mutex> lock(mutex);
	std::shared_ptr<Device> shared(current.lock());
	if (!shared || shared->device != device) {
		shared = std::make_shared<Device>(device);
		if (!shared->valid)
			return nullptr;
		current = shared;
	}
	return shared;
}
/*----------------------------------------------------------------*/

#pragma pop_macro("VERBOSE")

#endif // _USE_OPENCL
