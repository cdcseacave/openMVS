/*
* PatchMatchCL.h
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
* OpenCL compute backend for PatchMatch dense densification, for GPUs without CUDA
* (ex. AMD on Linux through Mesa rusticl: RUSTICL_ENABLE=radeonsi).
* Mirrors the public interface of MVS::CUDA::PatchMatch and MVS::METAL::PatchMatch,
* so SceneDensify can drive it through the same call shape.
*
* Several instances (workers) share the device and its context (CLDevice.h); each has its own
* command queue, programs, kernel objects and buffers.
* Pure-C++ PIMPL header: no OpenCL types leak here. The kernels live in PatchMatchCL.cl,
* embedded into the library at configure time and compiled at runtime by the driver.
*/

#ifndef _MVS_PATCHMATCHCL_H_
#define _MVS_PATCHMATCHCL_H_

#ifdef _USE_OPENCL

#include "SceneDensify.h"
#include "ConfidenceGPU.h"

namespace MVS {

namespace CL {

// returns true if an OpenCL GPU device matches the requested device (SEACAVE::CUDA::desiredDeviceIDs:
// -1 the best GPU, >=0 its index among the GPUs of all platforms, -2/cpu none)
MVS_API bool IsDeviceAvailable();

// the free and the total memory of that device in bytes (free: from the amdgpu counters in sysfs when the
// device reports its PCI address, else all of it); false if there is no device
MVS_API bool DeviceMemory(size_t& freeMemory, size_t& totalMemory);

// the device memory the buffers of one PatchMatch instance take for depth-maps of at most numImages views
// of at most layerSize, the references at most refSize, with the buffers of the confidence recalibration
// if bConfidence (Reserve)
MVS_API size_t WorkerDeviceMemory(const cv::Size& layerSize, int numImages, const cv::Size& refSize, bool bGeomConsistency, bool bConfidence);

// how many depth-maps and confidence-maps all the instances estimated and recalibrated on the device since
// the process started (what the callers declined or could not run, and so went to the CPU, is not counted)
struct Counters {
	size_t numDepthMaps = 0;
	size_t numConfidenceMaps = 0;
};
MVS_API Counters GetCounters();

// the inputs and outputs of the kernels' hand mirror of CameraModels.h and DepthGeometry.h (CameraModelsCL.cl)
// evaluated on the device (EvaluateModelMath); CameraModelsCL.cl holds the same struct
struct ModelMathSample {
	// inputs
	float pinhole[4];         // Pinhole fx, fy, cx, cy
	float X[3];               // a camera-frame point
	float pixel[2];           // a pixel
	float h[3];               // a column the pixel homography maps
	float normal[3];          // a plane normal
	float nDepth, dMin, dMax;
	float depth, gradient[2];
	int ipixel[2], npixel[2]; // a pixel and a neighbor of it
	// outputs
	float ray[3];             // Ray(pixel)
	float frame[9];           // RayFrame(pixel), row-major
	float projected[2];       // Project(X)
	float visible;            // its return value (0 or 1)
	float homography[3];      // PixelHomography(ray)*h
	float normalOut[3];       // NormalFromDepthGradient(pinhole, ipixel, depth, gradient)
	float interpolated;       // InterpolatePlaneDepth(pinhole, ipixel, npixel, nDepth, normal, dMin, dMax)
};
static_assert(sizeof(ModelMathSample) == 47*sizeof(float), "ModelMathSample must match the layout of CameraModelsCL.cl");

// evaluates the camera models of the kernels on the samples' inputs (test kernel TestModelMath of
// CameraModelsCL.cl) on the requested device; false if there is no device or the kernel does not build or run
MVS_API bool EvaluateModelMath(std::vector<ModelMathSample>& samples);

class MVS_API PatchMatch {
public:
	struct Params {
		int   nNumViews = 5;
		int   nEstimationIters = 3;
		float fDepthMin = 0.f;
		float fDepthMax = 100.f;
		int   nInitTopK = 3;
		bool  bGeomConsistency = false;
		bool  bLowResProcessed = false;
		float fThresholdKeepCost = 0;
	};

	PatchMatch();
	~PatchMatch();

	// returns true if an OpenCL device was found and the kernels were built
	bool IsValid() const;

	void Init(bool bGeomConsistency);
	// end of a pass: reports the bands; the device buffers stay until destruction
	void Release();

	// allocate the device buffers once for the largest depth-map (numImages views of at most layerSize as
	// the image arrays hold them, the reference at most refSize, the neighbor depth-maps too if
	// bGeomConsistency, and those of the confidence recalibration if bConfidence); the driver frees released
	// buffers lazily, so buffers re-created per pass or grown later would stay resident beside the new ones
	void Reserve(const cv::Size& layerSize, int numImages, const cv::Size& refSize, bool bGeomConsistency, bool bConfidence);

	// estimates the depth-map of the reference (the first view) as the CUDA backend does (pyramid of
	// nSubResolutionLevels, InitializeScore, nEstimationIters red-black iterations, FilterPlanes);
	// returns false, before touching depthData, if this backend cannot estimate it (a spherical view,
	// images beyond the device limits), so the caller estimates it on the CPU; with a request (the last
	// geometric-consistency iteration) it also recalibrates the confidence from the buffers still on the
	// device (request->done; else the caller's epilogue does, see AdjustConfidence)
	bool EstimateDepthMap(const PlatformArr&, DepthData&, ConfAdjustRequest* pConfRequest = NULL);

	// recalibrates the confidence of an estimated depth-map on the device (the epilogue of the last
	// geometric-consistency iteration, as METAL::PatchMatch::AdjustConfidence) from its depth, normal and
	// confidence maps and the neighbor maps of the request, with the buffers reserved for it; returns false,
	// before touching depthData, if this instance cannot (a spherical view, no or too small reserved
	// buffers, the instance busy with an estimation), so the caller recalibrates it on the CPU
	bool AdjustConfidence(DepthData&, const ConfAdjustRequest&);

	Params params;

private:
	struct Impl;
	Impl* impl;
};

} // namespace CL

} // namespace MVS

#endif // _USE_OPENCL

#endif // _MVS_PATCHMATCHCL_H_
