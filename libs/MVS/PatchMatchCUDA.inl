/*
* PatchMatchCUDA.inl
*
* Copyright (c) 2014-2021 SEACAVE
*
* Author(s):
*
*	  cDc <cdc.seacave@gmail.com>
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
*	  You are required to preserve legal notices and author attributions in
*	  that material or in the Appropriate Legal Notices displayed by works
*	  containing it.
*/

#ifndef _MVS_PATCHMATCHCUDA_INL_
#define _MVS_PATCHMATCHCUDA_INL_


// I N C L U D E S /////////////////////////////////////////////////

#include "CUDA/Camera.h"

// OpenCV
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>


// D E F I N E S ///////////////////////////////////////////////////


// S T R U C T S ///////////////////////////////////////////////////

// the nvcc translation unit sees no MVS headers: PlatformArr is declared as in Platform.h, which the
// host translation unit (PatchMatchCUDA.cpp) checks, as it sees both declarations
namespace SEACAVE {
template <typename TYPE, typename ARG_TYPE, int useConstruct, int grow, typename IDX_TYPE> class cList;
} // namespace SEACAVE

namespace MVS {

class Platform;
typedef SEACAVE::cList<Platform, const Platform&, 1, 16, uint32_t> PlatformArr;
struct DepthData;
struct ConfAdjustRequest; // ConfidenceGPU.h (fused confidence recalibration)

namespace CUDA {

class PatchMatch {
public:
	struct Params {
		int nNumViews = 5;
		int nEstimationIters = 3;
		float fDepthMin = 0.f;
		float fDepthMax = 100.f;
		int nInitTopK = 3;
		bool bGeomConsistency = false;
		bool bLowResProcessed = false;
		float fThresholdKeepCost = 0;
		uint64_t sphericalViews = 0; // bit i set: view i (0 the reference) is equirectangular; up to MAX_VIEWS+1 views
		float fSinSqWarpMaxElevation = 0; // squared sine of the target elevation above which the exact warp replaces the tangent-plane one
		const float2* refTrig = NULL; // equirectangular reference: (sin,cos) of each column's longitude, then of each row's elevation
		float fCosMinViewAngle = 0; // the view gate of the kernels with a spherical view: cos(OPTDENSE::fMinAngle)
	};

public:
	PatchMatch();
	~PatchMatch();

	void Init(bool bGeomConsistency);
	void Release();
	bool IsValid() const { return cudaStream != 0; }

	// pConfRequest (optional): on the last geometric-consistency iteration, run the fused GPU
	// confidence recalibration right after the estimation kernels, reusing the device-resident
	// reference buffers (see ConfidenceCUDA.h ConfAdjustRequest); its done flag reports back.
	// Returns false on CUDA/HIP allocation or execution failure, leaving depthData unchanged for CPU fallback.
	bool EstimateDepthMap(const PlatformArr&, DepthData&, ConfAdjustRequest* pConfRequest = NULL);

	// recalibrate the confidence-map of a reference from its host maps and the request's neighbors
	// (the epilogue when the fused recalibration did not run); false, leaving depthData unchanged, on failure
	bool AdjustConfidence(DepthData&, const ConfAdjustRequest&) const;

	float4 GetPlaneHypothesis(const int index);
	float GetCost(const int index);

private:
	// all of these return false on CUDA failure, after which only Release() may be called
	bool RunEstimation(const PlatformArr&, DepthData&, ConfAdjustRequest*);
	void ReleaseCUDA();
	bool AllocatePatchMatchCUDA(const cv::Mat1f& image);
	// an equirectangular view's textures take normalized coordinates, wrapping the columns
	bool AllocateImageCUDA(size_t i, const cv::Mat1f& image, bool bInitImage, bool bInitDepthMap, bool bSpherical);
	bool RunCUDA(float* ptrCostMap=NULL, uint32_t* ptrViewsMap=NULL);
	bool UploadCameras(); // upload host cameras into __constant__ g_cameras (and g_views if a view is spherical)
	bool UploadParams();  // upload host params into __constant__ g_params
	// For images large enough that the per-call driver-staging stall dominates
	// (default threshold ~1.5 MP), copy a pageable cv::Mat1f into a per-instance
	// pinned slot then enqueue a truly-async H->D DMA on cudaStream. For smaller
	// mats falls back to a direct pageable DMA (the driver's internal chunked
	// staging is cheap enough that the explicit memcpy + cudaHostAlloc overhead
	// would otherwise be a net loss).
	bool StagedUploadCvMat(cudaArray_t dst, const cv::Mat1f& src,
		std::vector<float*>& slots, std::vector<size_t>& areas, size_t slotIdx);

public:
	Params params;

	std::vector<cv::Mat1f> images;
	std::vector<Camera> cameras;
	std::vector<cudaTextureObject_t> textureImages;
	std::vector<cudaTextureObject_t> textureDepths;
	Point4* depthNormalEstimates = NULL;

	std::vector<cudaArray_t> cudaImageArrays;
	std::vector<cudaArray_t> cudaDepthArrays;
	cudaTextureObject_t* cudaTextureImages = NULL;
	cudaTextureObject_t* cudaTextureDepths = NULL;
	Point4* cudaDepthNormalEstimates = NULL;
	float* cudaLowDepths = NULL;
	float* cudaDepthNormalCosts = NULL;
	curandState* cudaRandStates = NULL;
	uint32_t* cudaSelectedViews = NULL;
	// per-instance stream: scopes kernel launches and syncs to this PatchMatch
	// instead of fencing the whole device, and enables async H<->D transfers
	cudaStream_t cudaStream = 0;
	// pinned host staging slots, indexed by view (image upload) or by neighbor
	// (depth-prior upload). Grown on demand by StagedUploadCvMat above the area
	// threshold; freed in Release(). Empty for workloads with small images.
	std::vector<float*> hostImageStaging;
	std::vector<size_t> hostImageStagingArea;
	std::vector<float*> hostDepthPriorStaging;
	std::vector<size_t> hostDepthPriorStagingArea;
};
/*----------------------------------------------------------------*/

} // namespace CUDA

} // namespace MVS

#endif // _MVS_PATCHMATCHCUDA_INL_
