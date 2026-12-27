////////////////////////////////////////////////////////////////////
// UtilCUDADevice.h
//
// Copyright 2024 cDc@seacave
// Distributed under the Boost Software License, Version 1.0
// (See http://www.boost.org/LICENSE_1_0.txt)

#ifndef  __SEACAVE_CUDA_DEVICE_H__
#define  __SEACAVE_CUDA_DEVICE_H__


// I N C L U D E S /////////////////////////////////////////////////

#include "Config.h"
#include "UtilCUDARuntime.h"


// D E F I N E S ///////////////////////////////////////////////////

// make the caller return false if the given CUDA call fails, reporting it
#define CUDA_TRY(call) do { if (!SEACAVE::CUDA::reportCudaCall((call), #call, __FILE__, __LINE__)) return false; } while (0)


// S T R U C T S ///////////////////////////////////////////////////

namespace SEACAVE {

namespace CUDA {

// log a failed CUDA call (in the log file, also from .cu translation units) and clear its error; returns true on success
GENERAL_API bool reportCudaCall(cudaError_t error, const char* call, const char* file, int line);
/*----------------------------------------------------------------*/

} // namespace CUDA

} // namespace SEACAVE

#endif // __SEACAVE_CUDA_DEVICE_H__
