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
* The OpenCL device of the OpenCL compute backend (PatchMatchCL): its choice (--gpu-device), context,
* limits and free memory, the build of the embedded kernels, and the wrappers of the OpenCL objects.
* Internal to the library: unlike the public backend headers it includes the OpenCL headers.
*/

#ifndef _MVS_CLDEVICE_H_
#define _MVS_CLDEVICE_H_

#ifdef _USE_OPENCL


// I N C L U D E S /////////////////////////////////////////////////

// the host API of OpenCL 1.2, the version of the kernel language too
#define CL_TARGET_OPENCL_VERSION 120
#include <CL/cl.h>
#if defined(__linux__)
#include <CL/cl_ext.h> // cl_khr_pci_bus_info
#endif

#include <map>
#include <memory>
#include <mutex>


// D E F I N E S ///////////////////////////////////////////////////

// make the caller return false if an OpenCL call fails, reporting it
#define CL_TRY(call) do { if (!MVS::CL::ReportError((call), #call, __FILE__, __LINE__)) return false; } while (0)


// S T R U C T S ///////////////////////////////////////////////////

namespace MVS {

namespace CL {

// reports a failed OpenCL call; returns true on CL_SUCCESS
bool ReportError(cl_int err, const char* call, const char* file, int line);

// the OpenCL objects, released with their holder
struct Releaser {
	void operator()(cl_context h) const { clReleaseContext(h); }
	void operator()(cl_command_queue h) const { clReleaseCommandQueue(h); }
	void operator()(cl_program h) const { clReleaseProgram(h); }
	void operator()(cl_kernel h) const { clReleaseKernel(h); }
	void operator()(cl_mem h) const { clReleaseMemObject(h); }
	void operator()(cl_event h) const { clReleaseEvent(h); }
};
typedef std::unique_ptr<_cl_context, Releaser> Context;
typedef std::unique_ptr<_cl_command_queue, Releaser> Queue;
typedef std::unique_ptr<_cl_program, Releaser> Program;
typedef std::unique_ptr<_cl_kernel, Releaser> Kernel;
typedef std::unique_ptr<_cl_mem, Releaser> Mem;
typedef std::unique_ptr<_cl_event, Releaser> Event;

// set the consecutive arguments of a kernel, starting with the given index
inline cl_int SetArg(cl_kernel kernel, cl_uint index, const Mem& mem) {
	const cl_mem h(mem.get());
	return clSetKernelArg(kernel, index, sizeof(cl_mem), &h);
}
template <typename T>
inline cl_int SetArg(cl_kernel kernel, cl_uint index, const T& value) {
	return clSetKernelArg(kernel, index, sizeof(T), &value);
}
template <typename... ARGS>
bool SetArgs(const Kernel& kernel, cl_uint index, const ARGS&... args) {
	cl_int err(CL_SUCCESS);
	((err = (err == CL_SUCCESS ? SetArg(kernel.get(), index++, args) : err)), ...);
	return ReportError(err, "clSetKernelArg", __FILE__, __LINE__);
}

// a device with its context and limits, shared by the backend instances alive at a time; each instance
// owns its queue, programs, kernels and buffers
struct Device {
	const cl_device_id device;
	Context context;
	bool valid = false; // the context exists and the device supports images
	// device limits
	cl_ulong maxAlloc = 0;
	size_t maxImageWidth = 0, maxImageHeight = 0, maxImageLayers = 0;
	// the row bands of the PatchMatch kernels, see PatchMatchCL.cpp: by reference width, the largest ratio
	// of the time of the first half-iteration of a level to that of its initialization
	std::mutex mutex;
	std::map<int, double> firstPerInit;

	explicit Device(cl_device_id);

	// all of these report a failure and return an empty object
	Queue CreateQueue(cl_command_queue_properties) const;
	Mem CreateBuffer(cl_mem_flags, size_t size) const;
	Mem CreateImageArray(const cv::Size&, int layers) const; // single-channel float images
	// builds kernels (src) after the camera models (CameraModelsCL.cl)
	Program BuildProgram(const std::string& options, const char* src) const;
	static Kernel CreateKernel(const Program&, const char* name);
};

// the shared device requested by SEACAVE::CUDA::desiredDeviceIDs (common to all GPU backends, set by
// --gpu-device): -1 the GPU with the most compute units times clock, >=0 the first listed index among the
// GPUs of all platforms, a CPU sentinel none; created by the first caller and released with the last
// holder; nullptr (reported) if there is no usable device
std::shared_ptr<Device> AcquireDevice();

} // namespace CL

} // namespace MVS

#endif // _USE_OPENCL

#endif // _MVS_CLDEVICE_H_
