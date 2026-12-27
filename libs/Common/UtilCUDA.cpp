////////////////////////////////////////////////////////////////////
// UtilCUDA.cpp
//
// Copyright 2007 cDc@seacave
// Distributed under the Boost Software License, Version 1.0
// (See http://www.boost.org/LICENSE_1_0.txt)

#include "Common.h"
#include "UtilCUDA.h"

#ifdef _USE_CUDA


// D E F I N E S ///////////////////////////////////////////////////


namespace SEACAVE {

namespace CUDA {

// S T R U C T S ///////////////////////////////////////////////////

GENERAL_API Device device;

bool reportCudaCall(cudaError_t error, const char* call, const char* file, int line)
{
	if (error == cudaSuccess)
		return true;
	VERBOSE("error: CUDA %s:%d: %s (%s (code %d) - %s)", file, line, call, cudaGetErrorName(error), static_cast<int>(error), cudaGetErrorString(error));
	cudaGetLastError();
	return false;
}
/*----------------------------------------------------------------*/


#ifdef _USE_HIP
// the architectures the HIP code is compiled for, see CMAKE_HIP_ARCHITECTURES:
// comma-separated target IDs, ex. "gfx1100,gfx1201" or "gfx90a:xnack-"
static constexpr const char* hipArchs(_HIP_ARCHS);

// the processor of a target ID: the gfx name without the target features (ex. ":sramecc+:xnack-")
static String _archProcessor(const String& targetID)
{
	return targetID.substr(0, targetID.find(':'));
}

// the HIP code runs on a device only if it holds code for its processor
static bool _isArchSupported(const String& processor)
{
	ASSERT(!processor.empty());
	CLISTDEF2(String) archs;
	Util::strSplit(String(hipArchs), _T(','), archs);
	for (const String& arch: archs)
		if (_archProcessor(arch) == processor)
			return true;
	return false;
}
#else
// the compute capabilities (major*10+minor) the CUDA code is compiled for,
// see CMAKE_CUDA_ARCHITECTURES: native code (SASS), architecture-specific
// native code and the lowest PTX (0 if none)
static constexpr int cudaArchsSASS[] = {0, _CUDA_ARCHS_SASS};
static constexpr int cudaArchsSASSExact[] = {0, _CUDA_ARCHS_SASS_EXACT};
static constexpr int cudaArchPTX(_CUDA_ARCH_PTX);

// the CUDA code runs on a device if it holds native code of the same major
// and an equal or lower minor version, architecture-specific native code
// (ex. sm_90a) of the exact version, or PTX of an equal or lower version
// that the driver can compile for it
static bool _isComputeCapabilitySupported(int major, int minor)
{
	ASSERT(major > 0 && minor >= 0 && minor < 10);
	const int cc(major*10+minor);
	for (int arch: cudaArchsSASS)
		if (arch > 0 && arch/10 == major && arch%10 <= minor)
			return true;
	for (int arch: cudaArchsSASSExact)
		if (arch == cc)
			return true;
	return cudaArchPTX > 0 && cudaArchPTX <= cc;
}

static String _formatComputeCapabilities()
{
	String archs;
	for (int arch: cudaArchsSASS)
		if (arch > 0)
			archs += String::FormatString("sm_%d ", arch);
	for (int arch: cudaArchsSASSExact)
		if (arch > 0)
			archs += String::FormatString("sm_%da ", arch);
	if (cudaArchPTX > 0)
		archs += String::FormatString("compute_%d (PTX) ", cudaArchPTX);
	ASSERT(!archs.empty());
	archs.pop_back();
	return archs;
}
#endif

// fill the Device struct if the device can run the CUDA code
static bool _queryDevice(int devID, Device& candidate)
{
	cudaDeviceProp props;
	int computeMode;
	if (cudaGetDeviceProperties(&props, devID) != cudaSuccess ||
		cudaDeviceGetAttribute(&computeMode, cudaDevAttrComputeMode, devID) != cudaSuccess) {
		VERBOSE("CUDA device %d: failed to query its properties", devID);
		return false;
	}
	if (computeMode == cudaComputeModeProhibited) {
		VERBOSE("CUDA device %d (%s) is running in compute mode prohibited", devID, props.name);
		return false;
	}
	#ifdef _USE_HIP
	const String processor(_archProcessor(props.gcnArchName));
	if (!_isArchSupported(processor)) {
		VERBOSE("HIP device %d (%s) has architecture %s, but this build contains HIP code only for %s; "
			"rebuild with -DCMAKE_HIP_ARCHITECTURES=%s to use it",
			devID, props.name, props.gcnArchName, hipArchs, processor.c_str());
		return false;
	}
	#else
	if (!_isComputeCapabilitySupported(props.major, props.minor)) {
		VERBOSE("CUDA device %d (%s) has compute capability %d.%d, but this build contains CUDA code only for %s; "
			"rebuild with -DCMAKE_CUDA_ARCHITECTURES=%d%d (or all-major) to use it",
			devID, props.name, props.major, props.minor, _formatComputeCapabilities().c_str(), props.major, props.minor);
		return false;
	}
	#endif
	candidate.ID = devID;
	candidate.major = props.major;
	candidate.minor = props.minor;
	candidate.warpSize = props.warpSize;
	return true;
}

// the usable device with the highest compute capability, then performance (ID negative if none)
static Device _findFastestDevice(int deviceCount)
{
	Device best;
	size_t maxPerf(0);
	for (int devID = 0; devID < deviceCount; ++devID) {
		Device candidate;
		int multiProcessorCount, clockRate;
		if (!_queryDevice(devID, candidate) ||
			cudaDeviceGetAttribute(&multiProcessorCount, cudaDevAttrMultiProcessorCount, devID) != cudaSuccess ||
			cudaDeviceGetAttribute(&clockRate, cudaDevAttrClockRate, devID) != cudaSuccess)
			continue;
		const size_t perf((size_t)multiProcessorCount * (size_t)clockRate);
		if (std::tie(candidate.major, candidate.minor, perf) > std::tie(best.major, best.minor, maxPerf)) {
			best = candidate;
			maxPerf = perf;
		}
	}
	return best;
}

bool initDevice(int index)
{
	if (isEnabled() && (index < 0 || index == device.ID))
		return activateDevice();

	// no driver, no device or a driver too old for the CUDA runtime: expected on
	// machines without an NVIDIA GPU, so not an error
	int deviceCount;
	if (cudaGetDeviceCount(&deviceCount) != cudaSuccess || deviceCount == 0) {
		VERBOSE("No CUDA device available");
		return false;
	}
	Device selected;
	if (index < 0)
		selected = _findFastestDevice(deviceCount);
	else if (index < deviceCount)
		_queryDevice(index, selected);
	else
		VERBOSE("CUDA device %d does not exist (%d detected)", index, deviceCount);
	if (selected.ID < 0) {
		VERBOSE("No usable CUDA device");
		return false;
	}
	device = selected;
	if (!activateDevice()) {
		device = Device();
		return false;
	}
	#if TD_VERBOSE != TD_VERBOSE_OFF
	cudaDeviceProp props;
	if (cudaGetDeviceProperties(&props, device.ID) == cudaSuccess)
		DEBUG("CUDA device %d initialized: %s (compute capability %d.%d; memory %s)",
			device.ID, props.name, device.major, device.minor, Util::formatBytes(props.totalGlobalMem).c_str());
	#endif
	return true;
}

bool activateDevice()
{
	ASSERT(isEnabled());
	return reportCudaCall(cudaSetDevice(device.ID), "cudaSetDevice", __FILE__, __LINE__);
}
/*----------------------------------------------------------------*/


void MemDevice::Release() {
	if (pData) {
		reportCudaError(cuMemFree(pData));
		pData = 0;
	}
}
CUresult MemDevice::Reset(size_t size) {
	if (pData) {
		if (nSize == size)
			return CUDA_SUCCESS;
		Release();
	}
	if (cuMemAlloc(&pData, size) != CUDA_SUCCESS) {
		pData = 0;
		return CUDA_ERROR_OUT_OF_MEMORY;
	}
	nSize = size;
	return CUDA_SUCCESS;
}
CUresult MemDevice::Reset(const void* pDataHost, size_t size) {
	if (pData && nSize != size)
		Release();
	if (!pData && cuMemAlloc(&pData, size) != CUDA_SUCCESS) {
		pData = 0;
		return CUDA_ERROR_OUT_OF_MEMORY;
	}
	nSize = size;
	return cuMemcpyHtoD(pData, pDataHost, size);
}

CUresult MemDevice::SetData(const void* pDataHost, size_t size) {
	ASSERT(IsValid());
	return cuMemcpyHtoD(pData, pDataHost, size);
}

CUresult MemDevice::GetData(void* pDataHost, size_t size) const {
	ASSERT(IsValid());
	return cuMemcpyDtoH(pDataHost, pData, size);
}
/*----------------------------------------------------------------*/

} // namespace CUDA

} // namespace SEACAVE

#endif // _USE_CUDA
