/*
* PatchMatchCUDA.cpp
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

#include "Common.h"
#include "PatchMatchCUDA.h"
#include "DepthMap.h"
#include "ConfidenceCUDA.h"

#ifdef _USE_CUDA


// D E F I N E S ///////////////////////////////////////////////////

#pragma push_macro("VERBOSE")
#undef VERBOSE
#define VERBOSE(...) LOG(lt, __VA_ARGS__)


// S T R U C T S ///////////////////////////////////////////////////

DEFINE_LOG_NAME(lt, _T("PtchMtch"));

namespace MVS {

namespace CUDA {

// Kernel-launch serializer for the CUDA backend. The kernels read cameras/params
// from module-global __constant__ memory (g_cameras / g_params, see
// PatchMatchCUDA.cu), which is shared by every PatchMatch instance on the
// device. Concurrent overlap would race the __constant__ writes against an
// in-flight kernel's reads.
//
// Strategy: a global cudaEvent_t chains worker N+1's kernels behind worker N's
// kernels on the GPU side. A tiny host mutex covers only the queueing sequence
// {wait-event, upload-cameras, queue-kernels, record-event} so the host releases
// after queueing (~1ms) rather than after kernel execution (~80-400ms). Each
// worker then cudaStreamSynchronize's its own stream outside the mutex before
// reading results into its per-instance pinned buffer.
namespace {
std::mutex g_patchMatchCudaMutex;
cudaEvent_t g_constMemReady = nullptr; // created on the device g_constMemDevice
int g_constMemDevice = -1;

// destroy the texture object and free its CUDA array; a slot is left unallocated
// when its view has no depth-map, and destroying a null texture object is an error
void FreeTextureArray(cudaArray_t& array, cudaTextureObject_t& texture)
{
	if (array == NULL)
		return;
	if (texture)
		cudaDestroyTextureObject(texture);
	cudaFreeArray(array);
	array = NULL;
	texture = 0;
}

// waits for the stream at the end of the scope, so that the host maps declared before it outlive the
// copies queued on them, on the failure paths too
struct StreamFinisher {
	const cudaStream_t stream;
	~StreamFinisher() { cudaStreamSynchronize(stream); }
};
} // anonymous namespace

PatchMatch::PatchMatch()
{
	ASSERT(SEACAVE::CUDA::isEnabled());
	if (!SEACAVE::CUDA::reportCudaCall(cudaStreamCreate(&cudaStream), "cudaStreamCreate", __FILE__, __LINE__))
		cudaStream = 0;
}

PatchMatch::~PatchMatch()
{
	Release();
	if (cudaStream)
		cudaStreamDestroy(cudaStream);
}

void PatchMatch::Release()
{
	FOREACH(i, cudaImageArrays)
		FreeTextureArray(cudaImageArrays[i], textureImages[i]);
	cudaImageArrays.clear();
	textureImages.clear();

	FOREACH(i, cudaDepthArrays)
		FreeTextureArray(cudaDepthArrays[i], textureDepths[i]);
	cudaDepthArrays.clear();
	textureDepths.clear();

	images.clear();
	cameras.clear();

	for (float*& p : hostImageStaging) if (p) cudaFreeHost(p);
	hostImageStaging.clear();
	hostImageStagingArea.clear();
	for (float*& p : hostDepthPriorStaging) if (p) cudaFreeHost(p);
	hostDepthPriorStaging.clear();
	hostDepthPriorStagingArea.clear();

	cudaFree(cudaLowDepths);
	cudaLowDepths = NULL;
	cudaFree((void*)params.refTrig);
	params.refTrig = NULL;

	ReleaseCUDA();
}

// pinned staging wins on large images (driver-internal staging stall scales with
// area) but loses on small ones (cudaHostAlloc + explicit memcpy overhead is fixed)
bool PatchMatch::StagedUploadCvMat(cudaArray_t dst, const cv::Mat1f& src,
	std::vector<float*>& slots, std::vector<size_t>& areas, size_t slotIdx)
{
	ASSERT(src.type() == CV_32FC1);
	const size_t area = (size_t)src.rows * (size_t)src.cols;
	const size_t rowBytes = (size_t)src.cols * sizeof(float);
	constexpr size_t kPinnedStagingThresholdArea = 1500000;
	if (area < kPinnedStagingThresholdArea) {
		CUDA_TRY(cudaMemcpy2DToArrayAsync(dst, 0, 0, src.ptr<float>(), src.step[0],
			rowBytes, src.rows, cudaMemcpyHostToDevice, cudaStream));
		return true;
	}
	if (slots.size() <= slotIdx) slots.resize(slotIdx + 1, nullptr);
	if (areas.size() <= slotIdx) areas.resize(slotIdx + 1, 0);
	if (slots[slotIdx] == nullptr || areas[slotIdx] < area) {
		if (slots[slotIdx]) {
			cudaFreeHost(slots[slotIdx]);
			slots[slotIdx] = nullptr;
			areas[slotIdx] = 0;
		}
		CUDA_TRY(cudaHostAlloc((void**)&slots[slotIdx], area * sizeof(float), cudaHostAllocDefault));
		areas[slotIdx] = area;
	}
	float* dstPinned = slots[slotIdx];
	if (src.isContinuous() && src.step[0] == rowBytes) {
		memcpy(dstPinned, src.ptr<float>(), area * sizeof(float));
	} else {
		for (int r = 0; r < src.rows; ++r)
			memcpy(dstPinned + (size_t)r * src.cols, src.ptr<float>(r), rowBytes);
	}
	CUDA_TRY(cudaMemcpy2DToArrayAsync(dst, 0, 0, dstPinned, rowBytes,
		rowBytes, src.rows, cudaMemcpyHostToDevice, cudaStream));
	return true;
}

void PatchMatch::ReleaseCUDA()
{
	for (void** buffer: {(void**)&cudaTextureImages, (void**)&cudaTextureDepths, (void**)&cudaDepthNormalEstimates,
			(void**)&cudaDepthNormalCosts, (void**)&cudaRandStates, (void**)&cudaSelectedViews}) {
		cudaFree(*buffer); // nothing if NULL
		*buffer = NULL;
	}
	if (depthNormalEstimates) {
		cudaFreeHost(depthNormalEstimates);
		depthNormalEstimates = NULL;
	}
}

void PatchMatch::Init(bool bGeomConsistency)
{
	params.bGeomConsistency = bGeomConsistency;
	params.nEstimationIters = bGeomConsistency ? 1 : OPTDENSE::nEstimationIters;
}

bool PatchMatch::AllocatePatchMatchCUDA(const cv::Mat1f& image)
{
	const size_t num_images = images.size();
	CUDA_TRY(cudaMalloc((void**)&cudaTextureImages, sizeof(cudaTextureObject_t) * num_images));
	if (params.bGeomConsistency)
		CUDA_TRY(cudaMalloc((void**)&cudaTextureDepths, sizeof(cudaTextureObject_t) * (num_images-1)));

	const size_t size = image.size().area();
	// pin estimates buffer so the H<->D copies on cudaStream run as true DMA-async without driver staging
	CUDA_TRY(cudaHostAlloc((void**)&depthNormalEstimates, sizeof(Point4) * size, cudaHostAllocDefault));
	CUDA_TRY(cudaMalloc((void**)&cudaDepthNormalEstimates, sizeof(Point4) * size));

	CUDA_TRY(cudaMalloc((void**)&cudaDepthNormalCosts, sizeof(float) * size));
	CUDA_TRY(cudaMalloc((void**)&cudaSelectedViews, sizeof(unsigned) * size));
	CUDA_TRY(cudaMalloc((void**)&cudaRandStates, sizeof(curandState) * size));
	return true;
}

bool PatchMatch::AllocateImageCUDA(size_t i, const cv::Mat1f& image, bool bInitImage, bool bInitDepthMap, bool bSpherical)
{
	const cudaChannelFormatDesc channelDesc = cudaCreateChannelDesc(32, 0, 0, 0, cudaChannelFormatKindFloat);
	// bilinear filtering; a pinhole view clamps at the borders, an equirectangular view takes
	// normalized coordinates, the only ones CUDA wraps, to sample across its seam (the rows clamp);
	// the clamp is explicit: CUDA clamps unnormalized coordinates whatever their mode, HIP need not
	const auto SetAddressing = [bSpherical](cudaTextureDesc& texDesc) {
		texDesc.addressMode[0] = bSpherical ? cudaAddressModeWrap : cudaAddressModeClamp;
		texDesc.addressMode[1] = cudaAddressModeClamp;
		texDesc.normalizedCoords = bSpherical ? 1 : 0;
	};

	if (bInitImage) {
		CUDA_TRY(cudaMallocArray(&cudaImageArrays[i], &channelDesc, image.cols, image.rows));

		cudaResourceDesc resDesc;
		memset(&resDesc, 0, sizeof(cudaResourceDesc));
		resDesc.resType = cudaResourceTypeArray;
		resDesc.res.array.array = cudaImageArrays[i];

		cudaTextureDesc texDesc;
		memset(&texDesc, 0, sizeof(cudaTextureDesc));
		SetAddressing(texDesc);
		texDesc.filterMode = cudaFilterModeLinear;
		texDesc.readMode  = cudaReadModeElementType;

		CUDA_TRY(cudaCreateTextureObject(&textureImages[i], &resDesc, &texDesc, NULL));
	}

	if (params.bGeomConsistency && i > 0) {
		if (!bInitDepthMap) {
			textureDepths[i-1] = 0;
			cudaDepthArrays[i-1] = NULL;
			return true;
		}

		CUDA_TRY(cudaMallocArray(&cudaDepthArrays[i-1], &channelDesc, image.cols, image.rows));

		cudaResourceDesc resDesc;
		memset(&resDesc, 0, sizeof(cudaResourceDesc));
		resDesc.resType = cudaResourceTypeArray;
		resDesc.res.array.array = cudaDepthArrays[i-1];

		cudaTextureDesc texDesc;
		memset(&texDesc, 0, sizeof(cudaTextureDesc));
		SetAddressing(texDesc);
		texDesc.filterMode = cudaFilterModeLinear;
		texDesc.readMode  = cudaReadModeElementType;

		CUDA_TRY(cudaCreateTextureObject(&textureDepths[i-1], &resDesc, &texDesc, NULL));
	}
	return true;
}

bool PatchMatch::EstimateDepthMap(const PlatformArr& platforms, DepthData& depthData, ConfAdjustRequest* pConfRequest)
{
	ASSERT(IsValid());
	if (SEACAVE::CUDA::activateDevice() && RunEstimation(platforms, depthData, pConfRequest))
		return true;
	// start clean at the next depth-map
	Release();
	cudaGetLastError();
	return false;
}

bool PatchMatch::RunEstimation(const PlatformArr& platforms, DepthData& depthData, ConfAdjustRequest* pConfRequest)
{
	TD_TIMER_STARTD();

	ASSERT(depthData.images.size() > 1);

	// multi-resolution
	DepthData& fullResDepthData(depthData);
	const unsigned totalScaleNumber(params.bGeomConsistency ? 0u : OPTDENSE::nSubResolutionLevels);
	DepthMap lowResDepthMap;
	NormalMap lowResNormalMap;
	IIndex prevNumImages = (IIndex)images.size();
	const IIndex numImages = depthData.images.size();
	// the kernels hold the reference and up to MAX_VIEWS (32) neighbors; SelectViews keeps at most
	// OPTDENSE::MAX_ESTIMATION_NEIGHBORS of them
	ASSERT(numImages - 1 <= OPTDENSE::MAX_ESTIMATION_NEIGHBORS);
	// the camera models, one bit per view: a slot whose model changes gets textures of the new addressing
	const uint64_t prevSphericalViews = params.sphericalViews;
	params.sphericalViews = 0;
	for (IIndex i = 0; i < numImages; ++i)
		if (depthData.images[i].IsSpherical())
			params.sphericalViews |= uint64_t(1) << i;
	params.fSinSqWarpMaxElevation = SQUARE(SIN(D2R(DepthEstimatorBase::fSphericalWarpMaxElevation)));
	params.fCosMinViewAngle = COS(D2R(OPTDENSE::fMinAngle));
	ASSERT(!pConfRequest || pConfRequest->spherical == ((params.sphericalViews & 1u) != 0));
	ASSERT(params.refTrig == NULL);
	params.nNumViews = (int)numImages-1;
	params.nInitTopK = MINF(Params().nInitTopK, params.nNumViews); // from the default each time: the object is reused
	params.fDepthMin = depthData.dMin;
	params.fDepthMax = depthData.dMax;
	if (prevNumImages < numImages) {
		images.resize(numImages);
		cameras.resize(numImages);
		cudaImageArrays.resize(numImages, NULL);
		textureImages.resize(numImages, 0);
	}
	if (params.bGeomConsistency && cudaDepthArrays.size() < (size_t)params.nNumViews) {
		cudaDepthArrays.resize(params.nNumViews, NULL);
		textureDepths.resize(params.nNumViews, 0);
	}
	const int maxPixelViews(MINF(params.nNumViews, 4));
	// the ignore mask of the reference (with the validity mask of an image undistorted on read), at the
	// resolution of the estimate: applied to it at the end, and before the fused confidence recalibration
	BitMatrix mask;
	const bool bMasked(DepthEstimator::ImportIgnoreMask(*depthData.GetView().pImageData, platforms, depthData.images.front().image.size(), OPTDENSE::nIgnoreMaskLabel, mask));
	for (unsigned scaleNumber = totalScaleNumber+1; scaleNumber-- > 0; ) {
		// initialize
		const float scale = 1.f / POWI(2, scaleNumber);
		DepthData currentDepthData(DepthMapsData::ScaleDepthData(fullResDepthData, scale));
		DepthData& depthData(scaleNumber==0 ? fullResDepthData : currentDepthData);
		const Image8U::Size size(depthData.images.front().image.size());
		params.bLowResProcessed = false;
		// Keep fullResDepthData untouched until scale 0 succeeds on the GPU so a CPU
		// fallback still sees the original seed maps at every scale.
		DepthMap seedDepthMap;
		NormalMap seedNormalMap;
		// Stage scale-0 outputs locally so fullResDepthData stays untouched on failure.
		ConfidenceMap outConf;
		ViewsMap outViews;
		// the sines and cosines of the longitude of every column and of the elevation of every row of an
		// equirectangular reference, its rays and ray frames being built from them
		cList<float2, const float2&, 0> refTrig;
		const StreamFinisher finisher{cudaStream};
		const DepthMap* pSeedDepth = &depthData.depthMap;
		const NormalMap* pSeedNormal = &depthData.normalMap;
		if (scaleNumber != totalScaleNumber) {
			// all resolutions, but the smallest one, if multi-resolution is enabled
			params.bLowResProcessed = true;
			// INTER_NEAREST preserves [dMin, dMax] / normalized-normals
			cv::resize(lowResDepthMap, seedDepthMap, size, 0, 0, cv::INTER_NEAREST);
			cv::resize(lowResNormalMap, seedNormalMap, size, 0, 0, cv::INTER_NEAREST);
			pSeedDepth = &seedDepthMap;
			pSeedNormal = &seedNormalMap;
		}

		params.fThresholdKeepCost = DepthEstimator::GetThresholdKeepCost(scaleNumber, totalScaleNumber, params.bGeomConsistency);

		// the kernels only relate the views to each other: every center is taken from the reference
		// center in double precision before the conversion to single precision, which would round the
		// centers of a scene far from its origin (geo-referenced coordinates) to the float spacing at
		// that distance, and with them the baselines and the points of the geometric consistency
		const SEACAVE::Point3& centerRef = depthData.images[0].camera.C;
		for (IIndex i = 0; i < numImages; ++i) {
			const DepthData::ViewData& view = depthData.images[i];
			const Image32F image = view.image;
			const bool bSpherical = view.IsSpherical();
			// an equirectangular camera keeps its angular K on the grid of every level (fx=W/2pi, fy=H/pi)
			ASSERT(!bSpherical || (ISEQUAL(view.camera.K(0,0)*REAL(TWO_PI), REAL(image.cols)) && ISEQUAL(view.camera.K(1,1)*REAL(PI), REAL(image.rows))));
			const Camera camera(
				SEACAVE::Matrix3x3f(view.camera.K),
				SEACAVE::Matrix3x3f(view.camera.R),
				SEACAVE::Point3f(view.camera.C - centerRef),
				image.cols, image.rows);
			// store camera and image
			if (i == 0 && (prevNumImages < numImages || images[0].size() != image.size())) {
				// allocate/reallocate PatchMatch CUDA memory
				if (prevNumImages > 0)
					ReleaseCUDA();
				if (!AllocatePatchMatchCUDA(image))
					return false;
			}
			if (i >= prevNumImages) {
				// allocate image CUDA memory
				if (!AllocateImageCUDA(i, image, true, !view.depthMap.empty(), bSpherical))
					return false;
			} else
			if (images[i].size() != image.size() || bSpherical != (((prevSphericalViews >> i) & 1u) != 0)) {
				// reallocate image CUDA memory
				FreeTextureArray(cudaImageArrays[i], textureImages[i]);
				if (params.bGeomConsistency && i > 0)
					FreeTextureArray(cudaDepthArrays[i-1], textureDepths[i-1]);
				if (!AllocateImageCUDA(i, image, true, !view.depthMap.empty(), bSpherical))
					return false;
			} else
			if (params.bGeomConsistency && i > 0 && (view.depthMap.empty() != (cudaDepthArrays[i-1] == NULL))) {
				// reallocate depth CUDA memory
				FreeTextureArray(cudaDepthArrays[i-1], textureDepths[i-1]);
				if (!AllocateImageCUDA(i, image, false, !view.depthMap.empty(), bSpherical))
					return false;
			}
			// large images stage through per-instance pinned slot for a truly-async
			// H->D DMA on cudaStream; small images fall through to direct pageable
			// DMA inside StagedUploadCvMat (driver-internal staging is cheaper)
			if (!StagedUploadCvMat(cudaImageArrays[i], image, hostImageStaging, hostImageStagingArea, (size_t)i))
				return false;
			if (params.bGeomConsistency && i > 0 && !view.depthMap.empty()) {
				// set previously computed depth-map
				DepthMap depthMap(view.depthMap);
				if (depthMap.size() != image.size()) // a neighbor image scaled onto its uniform grid
					MVS::Image::ResizeUniform(depthMap, depthMap, image.size(), cv::INTER_LINEAR);
				if (!StagedUploadCvMat(cudaDepthArrays[i-1], depthMap, hostDepthPriorStaging, hostDepthPriorStagingArea, (size_t)(i-1)))
					return false;
			}
			images[i] = std::move(image);
			cameras[i] = std::move(camera);
		}
		if (params.bGeomConsistency && cudaDepthArrays.size() > numImages - 1) {
			// free depth CUDA memory
			for (IIndex i = numImages; i < prevNumImages; ++i)
				FreeTextureArray(cudaDepthArrays[i-1], textureDepths[i-1]);
			cudaDepthArrays.resize(params.nNumViews);
			textureDepths.resize(params.nNumViews);
		}
		if (prevNumImages > numImages) {
			// free image CUDA memory
			for (IIndex i = numImages; i < prevNumImages; ++i)
				FreeTextureArray(cudaImageArrays[i], textureImages[i]);
			images.resize(numImages);
			cameras.resize(numImages);
			cudaImageArrays.resize(numImages);
			textureImages.resize(numImages);
		}
		prevNumImages = numImages;

		// setup CUDA memory (queued on cudaStream)
		CUDA_TRY(cudaMemcpyAsync(cudaTextureImages, textureImages.data(), sizeof(cudaTextureObject_t) * numImages, cudaMemcpyHostToDevice, cudaStream));
		if (params.bGeomConsistency) {
			// set previously computed depth-maps
			CUDA_TRY(cudaMemcpyAsync(cudaTextureDepths, textureDepths.data(), sizeof(cudaTextureObject_t) * params.nNumViews, cudaMemcpyHostToDevice, cudaStream));
		}

		// load depth-map and normal-map into CUDA memory
		const bool haveDepth = !pSeedDepth->empty();
		const bool haveNormal = !pSeedNormal->empty();
		for (int r = 0; r < size.height; ++r) {
			const int baseIndex = r * size.width;
			for (int c = 0; c < size.width; ++c) {
				Point4& depthNormal = depthNormalEstimates[baseIndex + c];
				depthNormal.topLeftCorner<3, 1>() = haveNormal ?
					Eigen::Vector3f(static_cast<Normal::CEVecMap>((*pSeedNormal)(r, c))) : Eigen::Vector3f(Eigen::Vector3f::Zero());
				depthNormal.w() = haveDepth ? (*pSeedDepth)(r, c) : 0.f;
			}
		}
		// pinned host buffer => DMA-async on cudaStream
		CUDA_TRY(cudaMemcpyAsync(cudaDepthNormalEstimates, depthNormalEstimates, sizeof(Point4) * size.area(), cudaMemcpyHostToDevice, cudaStream));

		if (params.sphericalViews & 1u) {
			refTrig.resize(size.width + size.height);
			ComputeSphericalTrig(depthData.images.front().camera.Model<Spherical<double>>(), size, refTrig.data(), refTrig.data() + size.width);
			CUDA_TRY(cudaMallocAsync((void**)&params.refTrig, sizeof(float2) * refTrig.size(), cudaStream));
			CUDA_TRY(cudaMemcpyAsync((void*)params.refTrig, refTrig.data(), sizeof(float2) * refTrig.size(), cudaMemcpyHostToDevice, cudaStream));
		}

		// load low resolution depth-map into CUDA memory (allocated after the image loop so
		// ReleaseCUDA() on a scale transition never frees it before the upload)
		if (params.bLowResProcessed) {
			ASSERT(haveDepth && pSeedDepth->isContinuous());
			CUDA_TRY(cudaMallocAsync((void**)&cudaLowDepths, sizeof(float) * size.area(), cudaStream));
			CUDA_TRY(cudaMemcpyAsync(cudaLowDepths, pSeedDepth->ptr<float>(), sizeof(float) * size.area(), cudaMemcpyHostToDevice, cudaStream));
		}

		if (scaleNumber == 0) {
			outConf.create(size);
			outViews.create(size);
		}

		// run CUDA patch-match: GPU-side event chains successive workers'
		// kernel sequences so the next worker's __constant__ writes wait for
		// the previous worker's kernels to finish reading them. Host mutex
		// covers only the queueing window, not kernel execution.
		bool bLaunched = false;
		{
			std::lock_guard<std::mutex> queueLock(g_patchMatchCudaMutex);
			if (g_constMemDevice != SEACAVE::CUDA::device.ID) {
				if (g_constMemReady)
					cudaEventDestroy(g_constMemReady);
				g_constMemReady = nullptr;
				g_constMemDevice = -1;
				CUDA_TRY(cudaEventCreateWithFlags(&g_constMemReady, cudaEventDisableTiming));
				g_constMemDevice = SEACAVE::CUDA::device.ID;
			}
			CUDA_TRY(cudaStreamWaitEvent(cudaStream, g_constMemReady, 0));
			bLaunched = UploadCameras() && RunCUDA(
				scaleNumber == 0 ? outConf.getData() : NULL,
				scaleNumber == 0 ? (uint32_t*)outViews.getData() : NULL);
			// Always record so sibling workers never stall on an unrecorded event.
			cudaEventRecord(g_constMemReady, cudaStream);
		}
		if (!bLaunched)
			return false;
		// wait for our own kernels + D2H copies to finish before the unpack loop
		// reads from the pinned host buffer
		CUDA_TRY(cudaStreamSynchronize(cudaStream));
		CUDA_TRY(cudaGetLastError());
		if (params.bLowResProcessed) {
			cudaFreeAsync(cudaLowDepths, cudaStream);
			cudaLowDepths = NULL;
		}

		// resident-buffer reuse: recalibrate the confidence as a true extension of the last
		// geometric-consistency iteration, reading the final reference depth+normal
		// (cudaDepthNormalEstimates) and raw NCC cost (cudaDepthNormalCosts) still resident on the
		// device from the kernels above; only the neighbors' raw previous-iteration
		// depth/conf/normal snapshots (host, loaded by InitViews -- the raw-neighbor-conf
		// invariant) are uploaded. The adjusted confidence is downloaded straight into
		// outConf, overwriting the raw cost RunCUDA already downloaded there (that D2H
		// is kept: it is the conversion input the unpack loop below needs if this launch fails);
		// only the cost->conf conversion is skipped. The kernels use no __constant__ state, so no
		// serialization with other workers' PatchMatch kernels is needed beyond this instance's
		// own stream order.
		// On any CUDA error done stays false, the conversion below runs as usual and the caller
		// falls back to the epilogue (re-upload) path.
		bool bFusedConfDone(false);
		if (pConfRequest && scaleNumber == 0) {
			ASSERT(params.bGeomConsistency && outConf.isContinuous() && outConf.size() == size);
			// the ignore mask applied below discards its depths: the recalibration reads them as missing
			ASSERT(!bMasked || mask.size() == size);
			// neighbor-depth texture reuse: the geometric-consistency pass already holds every
			// neighbor's raw previous-iteration depth in cudaDepthArrays/textureDepths, so point
			// the launcher at the resident texture instead of re-uploading the same map -- but only
			// when the upload above did NOT resize it (view.depthMap.size() == image.size()),
			// otherwise the texture holds an INTER_LINEAR-resized copy while the host pointer (and
			// the CPU path) sample the native map; mismatched neighbors keep the linear upload, as do
			// spherical ones, whose texture takes normalized coordinates.
			for (ConfNeighborHost& n : pConfRequest->neighbors) {
				n.texDepth = 0;
				if (!n.spherical && n.srcImage >= 1 && (size_t)n.srcImage < depthData.images.size() &&
					(size_t)(n.srcImage-1) < textureDepths.size() && textureDepths[n.srcImage-1] != 0 &&
					depthData.images[n.srcImage].depthMap.size() == images[n.srcImage].size() &&
					n.width == images[n.srcImage].cols && n.height == images[n.srcImage].rows)
					n.texDepth = (unsigned long long)textureDepths[n.srcImage-1];
			}
			bFusedConfDone = RunConfidenceFusedCUDA(size.width, size.height,
				cudaDepthNormalEstimates, cudaDepthNormalCosts, bMasked ? reinterpret_cast<const uint32_t*>(mask.data) : NULL,
				pConfRequest->fx, pConfRequest->fy, pConfRequest->cx, pConfRequest->cy, reinterpret_cast<const float*>(params.refTrig),
				pConfRequest->neighbors.data(), (int)pConfRequest->neighbors.size(),
				pConfRequest->params,
				(void*)cudaStream, outConf.ptr<float>());
			pConfRequest->done = bFusedConfDone;
		}
		// the sine/cosine table of a spherical reference, read by the estimation and the recalibration
		if (params.refTrig) {
			cudaFreeAsync((void*)params.refTrig, cudaStream);
			params.refTrig = NULL;
		}

		// GPU pass succeeded: materialize destination maps before readback
		depthData.depthMap.create(size);
		depthData.normalMap.create(size);

		// load depth-map, normal-map and confidence-map from CUDA memory
		for (int r = 0; r < size.height; ++r) {
			for (int c = 0; c < size.width; ++c) {
				const int index = r * size.width + c;
				const Point4& depthNormal = depthNormalEstimates[index];
				const Depth depth = depthNormal.w();
				ASSERT(ISFINITE(depth));
				depthData.depthMap(r, c) = depth;
				depthData.normalMap(r, c) = depthNormal.topLeftCorner<3, 1>();
				if (scaleNumber == 0) {
					if (!bFusedConfDone) {
						// converted ZNCC [0-2] score, where 0 is best, to [0-1] confidence, where 1 is
						// best (skipped when the fused recalibration above already replaced outConf
						// with the adjusted confidence, which is no longer a cost)
						float& conf = outConf(r, c);
						conf = conf >= 1.f ? 0.f : 1.f - conf;
					}
					ViewsID& views = outViews(r, c);
					views = DepthEstimator::UnpackViews(depth > 0 ? *reinterpret_cast<const uint32_t*>(views.val) : 0u, maxPixelViews);
				}
			}
		}

		if (scaleNumber == 0) {
			depthData.confMap = std::move(outConf);
			depthData.viewsMap = std::move(outViews);
		} else {
			lowResDepthMap = depthData.depthMap;
			lowResNormalMap = depthData.normalMap;
		}
	}

	// apply ignore mask
	if (bMasked)
		depthData.ApplyIgnoreMask(mask);

	DEBUG_EXTRA("Depth-map for image %3u %s: %dx%d (%s)", depthData.images.front().GetID(),
		depthData.images.GetSize() > 2 ?
		String::FormatString("estimated using %2u images", depthData.images.size()-1).c_str() :
		String::FormatString("with image %3u estimated", depthData.images[1].GetID()).c_str(),
		images.front().cols, images.front().rows, TD_TIMER_GET_FMT().c_str());
	return true;
}

bool PatchMatch::AdjustConfidence(DepthData& depthData, const ConfAdjustRequest& request)
{
	ASSERT(IsValid());
	if (!SEACAVE::CUDA::activateDevice())
		return false;
	const DepthMap& depthMap = depthData.depthMap;
	const NormalMap& normalMap = depthData.normalMap;
	ASSERT(!depthMap.empty() && depthMap.isContinuous() && depthData.confMap.size() == depthMap.size() && depthData.confMap.isContinuous());
	ASSERT(normalMap.empty() || (normalMap.size() == depthMap.size() && normalMap.isContinuous()));
	ASSERT(request.spherical == depthData.GetView().IsSpherical());
	ConfidenceMap confMap(depthMap.size());
	if (!RunConfidenceCUDA(depthMap.cols, depthMap.rows,
			depthMap.ptr<float>(), normalMap.empty() ? NULL : normalMap.ptr<float>(), depthData.confMap.ptr<float>(),
			request.fx, request.fy, request.cx, request.cy, request.refTrig.empty() ? NULL : request.refTrig.front().data(),
			request.neighbors.data(), (int)request.neighbors.size(), request.params,
			confMap.ptr<float>()))
		return false;
	depthData.confMap = std::move(confMap);
	return true;
}
/*----------------------------------------------------------------*/

} // namespace CUDA

} // namespace MVS

#pragma pop_macro("VERBOSE")

#endif // _USE_CUDA
