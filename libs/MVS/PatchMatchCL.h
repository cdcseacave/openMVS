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
* OpenCL compute backend of the PatchMatch depth-map estimation, for GPUs without CUDA (ex. AMD on Linux
* through Mesa rusticl: RUSTICL_ENABLE=radeonsi); the public interface of MVS::CUDA::PatchMatch and
* MVS::METAL::PatchMatch.
*
* Several instances (workers) share the device and its context (CLDevice.h).
* Pure-C++ PIMPL header: no OpenCL types leak here. The kernels live in PatchMatchCL.cl and
* ConfidenceCL.cl, embedded into the library at configure time and compiled at runtime by the driver.
*/

#ifndef _MVS_PATCHMATCHCL_H_
#define _MVS_PATCHMATCHCL_H_

#ifdef _USE_OPENCL


// I N C L U D E S /////////////////////////////////////////////////

#include "SceneDensify.h"
#include "ConfidenceGPU.h"


// S T R U C T S ///////////////////////////////////////////////////

namespace MVS {

namespace CL {

// returns true if an OpenCL GPU matches the requested device (SEACAVE::CUDA::desiredDeviceIDs)
MVS_API bool IsDeviceAvailable();

// the free and the total memory of that device in bytes (all of it free if the driver does not tell);
// false if there is no device
MVS_API bool DeviceMemory(size_t& freeMemory, size_t& totalMemory);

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

// evaluates the camera models of the kernels on the samples' inputs (kernel TestModelMath), for the unit
// test against CameraModels.h; false if there is no device or the kernel does not run
MVS_API bool EvaluateModelMath(std::vector<ModelMathSample>& samples);

// the depth-maps the device buffers of an instance hold
struct MVS_API Capacity {
	cv::Size layer; // the largest view
	cv::Size ref; // the largest reference
	int numImages = 0; // the reference and its neighbors
	bool bGeomConsistency = false; // with the depth-maps of the neighbors
	bool bConfidence = false; // with the buffers of the confidence recalibration

	// extend it to the given depth-maps too; returns false if it holds them already
	bool Extend(const Capacity&);
	// the device memory taken, in bytes
	size_t DeviceMemory() const;
};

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

	// returns true if an OpenCL device was found and the kernels build
	bool IsValid() const;

	void Init(bool bGeomConsistency);
	// the end of a pass; the device buffers stay until destruction
	void Release();

	// allocate the device buffers for all the depth-maps to come: the driver may free the released buffers
	// late, so buffers grown one depth-map at a time would stay resident beside the new ones
	void Reserve(const Capacity&);

	// estimate the depth-map; given a confidence request (the last geometric-consistency iteration),
	// also recalibrate its confidence-map from the estimates still on the device (pConfRequest->done).
	// returns false on device failure or if it can not be estimated here (a spherical view, images beyond the
	// device limits), leaving depthData unchanged for CPU fallback
	bool EstimateDepthMap(const PlatformArr&, DepthData&, ConfAdjustRequest* pConfRequest=NULL);

	// recalibrate the confidence-map of a reference from its host maps and the request's neighbors
	// (the epilogue when the fused recalibration did not run); false, leaving depthData unchanged, on
	// device failure or if a view is spherical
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
