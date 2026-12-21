/*
* SceneDensify.cpp
*
* Copyright (c) 2014-2015 SEACAVE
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
#include "Scene.h"
#include "SceneDensify.h"
#include "PatchMatchCUDA.h"
#include "PatchMatchMetal.h"
#include "PatchMatchCL.h"
#include "DMapCache.h"
#include "ConfidenceRefine.h"
#include "ConfidenceGPU.h"
#include "ConfidenceCUDA.h"

using namespace MVS;


// D E F I N E S ///////////////////////////////////////////////////

// uncomment to enable multi-threading based on OpenMP
#ifdef _USE_OPENMP
#define DENSE_USE_OPENMP
#endif

#pragma push_macro("VERBOSE")
#undef VERBOSE
#define VERBOSE(...) LOG(lt, __VA_ARGS__)


// S T R U C T S ///////////////////////////////////////////////////

DEFINE_LOG_NAME(lt, _T("ScnDense"));

// Dense3D data.events
enum EVENT_TYPE {
	EVT_FAIL = 0,
	EVT_CLOSE,

	EVT_PROCESSIMAGE,

	EVT_ESTIMATEDEPTHMAP,
	EVT_OPTIMIZEDEPTHMAP,
	EVT_SAVEDEPTHMAP,

	EVT_FILTERDEPTHMAP,
	EVT_ADJUSTDEPTHMAP,
};

class EVTFail : public Event
{
public:
	EVTFail() : Event(EVT_FAIL) {}
};
class EVTClose : public Event
{
public:
	EVTClose() : Event(EVT_CLOSE) {}
};

class EVTProcessImage : public Event
{
public:
	IIndex idxImage;
	EVTProcessImage(IIndex _idxImage) : Event(EVT_PROCESSIMAGE), idxImage(_idxImage) {}
};

class EVTEstimateDepthMap : public Event
{
public:
	IIndex idxImage;
	EVTEstimateDepthMap(IIndex _idxImage) : Event(EVT_ESTIMATEDEPTHMAP), idxImage(_idxImage) {}
};
class EVTOptimizeDepthMap : public Event
{
public:
	IIndex idxImage;
	EVTOptimizeDepthMap(IIndex _idxImage) : Event(EVT_OPTIMIZEDEPTHMAP), idxImage(_idxImage) {}
};
class EVTSaveDepthMap : public Event
{
public:
	IIndex idxImage;
	EVTSaveDepthMap(IIndex _idxImage) : Event(EVT_SAVEDEPTHMAP), idxImage(_idxImage) {}
};

class EVTFilterDepthMap : public Event
{
public:
	IIndex idxImage;
	EVTFilterDepthMap(IIndex _idxImage) : Event(EVT_FILTERDEPTHMAP), idxImage(_idxImage) {}
};
class EVTAdjustDepthMap : public Event
{
public:
	IIndex idxImage;
	EVTAdjustDepthMap(IIndex _idxImage) : Event(EVT_ADJUSTDEPTHMAP), idxImage(_idxImage) {}
};
/*----------------------------------------------------------------*/


// convert the confidence score to a weight used to average the fused points: the 1/depth^2 factor
// is a triangulation-precision proxy (nearer observations localize better) and is safe here only
// because averaging is invariant to the weights' absolute scale; do NOT persist these values --
// pointWeights stores the plain [0,1] per-view confidence, which is dimensionless and calibrated
inline float Conf2Weight(float conf, Depth depth) {
	return 1.f/(MAXF(1.f-conf,0.03f)*depth*depth);
}
/*----------------------------------------------------------------*/

// bytes the image cache needs to hold the intensities of the given image
static size_t ComputeImageGrayMemorySize(const Image& imageData) {
	ASSERT(imageData.HasResolution());
	return (size_t)imageData.GetSize().area() * sizeof(float);
}
// bytes the image cache needs to hold the intensities of all the given images
static size_t ComputeImagesGrayMemorySize(const ImageArr& images, const IIndexArr& idxImages) {
	size_t memory(0);
	for (IIndex idxImage: idxImages)
		memory += ComputeImageGrayMemorySize(images[idxImage]);
	return memory;
}

// decode the image file and convert it to the intensities the estimator consumes,
// at the resolution the depth-maps are estimated at
static bool DecodeImageGray(const Image& imageData, const PlatformArr& platforms, cv::Mat& image) {
	ASSERT(imageData.HasResolution());
	Image32F imageGray;
	if (!imageData.image.empty()) {
		// the color pixels are resident, as the SGM fusion modes keep them
		ASSERT(imageData.image.size() == imageData.GetSize());
		imageData.image.toGray(imageGray, cv::COLOR_BGR2GRAY, true);
		image = imageGray;
		return true;
	}
	Image8U3 imageColor;
	const auto pImage(imageData.ReadPixels(platforms, imageColor));
	if (pImage == NULL) {
		LOG("error: failed decoding image '%s'", imageData.name.c_str());
		return false;
	}
	// bring the image to the resolution the depth-maps are estimated at;
	// Image::GetSize() is the size ReloadImage() resolved when it read the header
	if (imageColor.size() != imageData.GetSize())
		Image::ResizeUniform(imageColor, imageColor, imageData.GetSize(), cv::INTER_AREA);
	imageColor.toGray(imageGray, cv::COLOR_BGR2GRAY, true);
	image = imageGray;
	return true;
}
/*----------------------------------------------------------------*/

// S T R U C T S ///////////////////////////////////////////////////


DepthMapsData::DepthMapsData(Scene& _scene)
	:
	scene(_scene),
	arrDepthData(_scene.images.GetSize()),
	imageCache([&images = _scene.images, &platforms = _scene.platforms](IIndex idxImage, cv::Mat& image) { return DecodeImageGray(images[idxImage], platforms, image); })
	#ifdef _USE_CUDA
	, pmCUDANextIdx((Thread::safe_t)-1)
	, pmCUDAEpoch(0)
	#endif // _USE_CUDA
	#ifdef _USE_METAL
	, pmMetalNextIdx((Thread::safe_t)-1)
	, pmMetalEpoch(0)
	#endif // _USE_METAL
{
} // constructor

DepthMapsData::~DepthMapsData()
{
} // destructor

// bytes the image cache may keep for the whole depth-map estimation: the whole
// set of images when it fits in three quarters of what is free above the same
// safety margin the depth-map cache keeps, and that three quarters otherwise.
//
// Holding all of them is worth reaching for, because landing just short is the
// worst place to be: the references sweep the scene in order, so a capacity a
// few images below the set makes LRU evict exactly what the next reference is
// about to ask for. Measured on a 683-image scene, a budget 2% short of the set
// turned the per-view fetch from 0.4ms into 18ms and cost 150 decodes a pass.
//
// Below a handful of images a cache would only thrash, so disable it there and
// let the images be decoded for each use.
size_t DepthMapsData::ComputeImageCacheMemory(const IIndexArr& images) const
{
	if (images.empty())
		return 0;
	const size_t allImages(ComputeImagesGrayMemorySize(scene.images, images));
	const Util::MemoryInfo memInfo(Util::GetMemoryInfo());
	const size_t safetyMemory(ComputeSafetyMemory(memInfo));
	if (memInfo.freePhysical <= safetyMemory)
		return 0;
	const size_t maxMemory(MINF((memInfo.freePhysical - safetyMemory) / 4 * 3, allImages));
	// require room for at least 8 average images, or the whole (small) set:
	// nothing can thrash when every image fits
	return maxMemory >= MINF(allImages, allImages / images.size() * 8) ? maxMemory : 0;
} // ComputeImageCacheMemory

#ifdef _USE_CUDA
bool DepthMapsData::AllocateCudaPool(unsigned poolSize)
{
	ASSERT(pmCUDAPool.empty());
	if (poolSize == 0)
		poolSize = 1;
	if (!SEACAVE::CUDA::isEnabled() && SEACAVE::CUDA::initDevices(SEACAVE::CUDA::desiredDeviceIDs) != CUDA_SUCCESS)
		return false;
	pmCUDAPool.reserve(poolSize);
	for (unsigned k = 0; k < poolSize; ++k) {
		auto pm = std::make_unique<MVS::CUDA::PatchMatch>();
		pm->Init(false);
		pmCUDAPool.emplace_back(std::move(pm));
	}
	pmCUDANextIdx = (Thread::safe_t)-1;
	return true;
}

void DepthMapsData::ReinitCudaPoolForGeom()
{
	for (auto& pm : pmCUDAPool) {
		pm->Release();
		pm->Init(true);
	}
	pmCUDANextIdx = (Thread::safe_t)-1;
	Thread::safeInc(pmCUDAEpoch);
}
#endif // _USE_CUDA

#ifdef _USE_METAL
bool DepthMapsData::AllocateMetalPool(unsigned poolSize)
{
	ASSERT(pmMetalPool.empty());
	if (poolSize == 0)
		poolSize = 1;
	auto probe = std::make_unique<MVS::METAL::PatchMatch>();
	if (!probe->IsValid())
		return false;
	probe->Init(false);
	pmMetalPool.reserve(poolSize);
	pmMetalPool.emplace_back(std::move(probe));
	for (unsigned k = 1; k < poolSize; ++k) {
		auto pm = std::make_unique<MVS::METAL::PatchMatch>();
		// the probe proved the device + pipelines build; an additional instance
		// failing is unexpected (e.g. resource exhaustion), so stop growing rather
		// than add an invalid worker that would silently produce empty depth-maps
		if (!pm->IsValid())
			break;
		pm->Init(false);
		pmMetalPool.emplace_back(std::move(pm));
	}
	pmMetalNextIdx = (Thread::safe_t)-1;
	return true;
}

void DepthMapsData::ReinitMetalPoolForGeom()
{
	for (auto& pm : pmMetalPool) {
		pm->Release();
		pm->Init(true);
	}
	pmMetalNextIdx = (Thread::safe_t)-1;
	Thread::safeInc(pmMetalEpoch);
}
#endif // _USE_METAL

#ifdef _USE_OPENCL
bool DepthMapsData::AllocateCLPool(unsigned poolSize, const cv::Size& maxLayer, IIndex maxViews, const cv::Size& maxRef)
{
	ASSERT(pmCLPool.empty());
	if (poolSize == 0)
		poolSize = 1;
	// the first instance proves that a device is there and the kernels build; the others share its
	// device, context and programs
	auto probe = std::make_unique<MVS::CL::PatchMatch>();
	if (!probe->IsValid())
		return false;
	pmCLPool.reserve(poolSize);
	pmCLPool.emplace_back(std::move(probe));
	for (unsigned k = 1; k < poolSize; ++k) {
		auto pm = std::make_unique<MVS::CL::PatchMatch>();
		// an additional instance failing is unexpected (resource exhaustion): stop growing
		if (!pm->IsValid())
			break;
		pmCLPool.emplace_back(std::move(pm));
	}
	// the device buffers of the largest depth-map, allocated once for all the passes
	if (maxViews > 1)
		VERBOSE("OpenCL PatchMatch: device buffers reserved for %u views of up to %dx%d, references up to %dx%d (%.0f MiB per worker)",
			maxViews, maxLayer.width, maxLayer.height, maxRef.width, maxRef.height,
			(double)MVS::CL::WorkerDeviceMemory(maxLayer, (int)maxViews, maxRef, OPTDENSE::nEstimationGeometricIters > 0)/(1024*1024));
	for (auto& pm : pmCLPool) {
		pm->Init(false);
		if (maxViews > 1)
			pm->Reserve(maxLayer, (int)maxViews, maxRef, OPTDENSE::nEstimationGeometricIters > 0);
	}
	pmCLFree.resize(pmCLPool.size());
	for (unsigned k = 0; k < (unsigned)pmCLFree.size(); ++k)
		pmCLFree[k] = (unsigned)pmCLFree.size()-1-k; // slot 0 taken first
	return true;
}

void DepthMapsData::ReinitCLPoolForGeom()
{
	ASSERT(pmCLFree.size() == pmCLPool.size());
	for (auto& pm : pmCLPool) {
		pm->Release();
		pm->Init(true);
	}
}

unsigned DepthMapsData::AcquireCLWorker()
{
	ASSERT(!pmCLPool.empty());
	std::unique_lock<std::mutex> lock(pmCLFreeMutex);
	pmCLFreeCond.wait(lock, [this]() { return !pmCLFree.empty(); });
	const unsigned slot(pmCLFree.back());
	pmCLFree.pop_back();
	return slot;
}

void DepthMapsData::ReleaseCLWorker(unsigned slot)
{
	{
		const std::lock_guard<std::mutex> lock(pmCLFreeMutex);
		ASSERT(slot < pmCLPool.size() && pmCLFree.size() < pmCLPool.size());
		pmCLFree.push_back(slot);
	}
	pmCLFreeCond.notify_one();
}

namespace {
// a slot of the OpenCL pool, held for the lifetime of this object
class CLWorkerLease {
public:
	explicit CLWorkerLease(DepthMapsData& _maps) : maps(_maps), slot(_maps.AcquireCLWorker()) {}
	~CLWorkerLease() { maps.ReleaseCLWorker(slot); }
	CLWorkerLease(const CLWorkerLease&) = delete;
	CLWorkerLease& operator=(const CLWorkerLease&) = delete;
	MVS::CL::PatchMatch* operator->() const { return maps.pmCLPool[slot].get(); }
private:
	DepthMapsData& maps;
	const unsigned slot;
};
} // namespace
#endif // _USE_OPENCL
/*----------------------------------------------------------------*/

// compute visibility for the reference image (the first image in "images")
// and select the best views for reconstructing the depth-map;
// extract also all 3D points seen by the reference image
bool DepthMapsData::SelectViews(DepthData& depthData)
{
	// find and sort valid neighbor views
	const IIndex idxImage((IIndex)(&depthData-arrDepthData.Begin()));
	ASSERT(depthData.neighbors.IsEmpty());
	if (scene.images[idxImage].neighbors.empty() &&
		!scene.SelectNeighborViews(idxImage, depthData.points, OPTDENSE::nMinViews, OPTDENSE::nMinViewsTrustPoint>1?OPTDENSE::nMinViewsTrustPoint:2, D2R(OPTDENSE::fOptimAngle), OPTDENSE::fWeightPointInsideROI))
		return false;
	depthData.neighbors.CopyOf(scene.images[idxImage].neighbors);

	// remove invalid neighbor views
	const float fMinArea(OPTDENSE::fMinArea);
	const float fMinScale(0.2f), fMaxScale(3.2f);
	const float fMinAngle(D2R(OPTDENSE::fMinAngle));
	const float fMaxAngle(D2R(OPTDENSE::fMaxAngle));
	const unsigned nMaxViews(MINF(MAXF(OPTDENSE::nMaxViews, OPTDENSE::nNumViews), OPTDENSE::MAX_ESTIMATION_NEIGHBORS));
	if (!Scene::FilterNeighborViews(depthData.neighbors, fMinArea, fMinScale, fMaxScale, fMinAngle, fMaxAngle, nMaxViews)) {
		DEBUG_EXTRA("error: reference image %3u has no good images in view", idxImage);
		return false;
	}
	return true;
} // SelectViews
/*----------------------------------------------------------------*/

// fetch the intensities of the given view, from the image cache when possible;
// the cached image is shared with every other view using it, so scaling it for
// this view has to write to a buffer of its own
bool DepthMapsData::FetchViewImage(DepthData::ViewData& view)
{
	Image32F imageGray;
	if (!imageCache.UseImage(view.GetLocalID(scene.images), imageGray))
		return false;
	if (!DepthData::ViewData::ScaleImage(imageGray, view.image, view.scale, view.IsSpherical()))
		view.image = imageGray;
	return true;
} // FetchViewImage
/*----------------------------------------------------------------*/

// select target image for the reference image (the first image in "images"),
// initialize images data, and initialize depth-map and normal-map;
// if idxNeighbor is not NO_ID, only the reference image and the given neighbor are initialized;
// if numNeighbors is not 0, only the first numNeighbors neighbors are initialized;
// otherwise all are initialized;
// if loadImages, the image data is also setup
// if loadDepthMaps is 1, the depth-maps are loaded from disk (neighbors: depth only),
// if 2, same as 1 but neighbors' normal-map and confidence-map are ALSO loaded (only used
// for the last geometric-consistency iteration when the integrated confidence runs, so the
// integrated DepthMapsData::AdjustConfidence(DepthData&) overload can read them from
// depthData.images[] -- no extra disk open, same neighbor "dmap" file already being read for depth),
// if 0, the reference depth-map is initialized from sparse point-cloud,
// and if -1, the depth-maps are not initialized
// returns false if there are no good neighbors to estimate the depth-map
bool DepthMapsData::InitViews(DepthData& depthData, IIndex idxNeighbor, IIndex numNeighbors, bool loadImages, int loadDepthMaps)
{
	const IIndex idxImage((IIndex)(&depthData-arrDepthData.Begin()));
	ASSERT(!depthData.neighbors.IsEmpty());

	// set this image the first image in the array
	depthData.images.Empty();
	depthData.images.Reserve(depthData.neighbors.GetSize()+1);
	depthData.images.AddEmpty();

	if (idxNeighbor != NO_ID) {
		// set target image as the given neighbor
		const ViewScore& neighbor = depthData.neighbors[idxNeighbor];
		DepthData::ViewData& viewTrg = depthData.images.AddEmpty();
		viewTrg.pImageData = &scene.images[neighbor.ID];
		viewTrg.scale = neighbor.scale;
		viewTrg.camera = viewTrg.pImageData->camera;
		if (loadImages) {
			if (!FetchViewImage(viewTrg)) {
				depthData.images.Release();
				return false;
			}
			if (DepthData::ViewData::NeedScaleImage(viewTrg.scale))
				viewTrg.camera = viewTrg.pImageData->GetCamera(scene.platforms, viewTrg.image.size());
		} else {
			if (DepthData::ViewData::NeedScaleImage(viewTrg.scale))
				viewTrg.camera = viewTrg.pImageData->GetCamera(scene.platforms, Image::ComputeResize(viewTrg.pImageData->GetSize(), viewTrg.scale, viewTrg.IsSpherical()));
		}
		DEBUG_EXTRA("Reference image %3u paired with image %3u", idxImage, neighbor.ID);
	} else {
		// initialize all neighbor views too (global reconstruction is used)
		const float fMinScore(MAXF(depthData.neighbors.First().score*OPTDENSE::fViewMinScoreRatio, OPTDENSE::fViewMinScore));
		for (const ViewScore& neighbor: depthData.neighbors) {
			if ((numNeighbors && depthData.images.GetSize() > numNeighbors) ||
				(neighbor.score < fMinScore))
				break;
			DepthData::ViewData& viewTrg = depthData.images.AddEmpty();
			viewTrg.pImageData = &scene.images[neighbor.ID];
			viewTrg.scale = neighbor.scale;
			viewTrg.camera = viewTrg.pImageData->camera;
			if (loadImages) {
				if (!FetchViewImage(viewTrg)) {
					// the image cannot be decoded any more; drop this neighbor, the
					// same way a neighbor with no depth-map is dropped below
					VERBOSE("warning: skipping neighbor view %u (%s): cannot load image",
						neighbor.ID, Util::getFileNameExt(viewTrg.pImageData->name).c_str());
					depthData.images.RemoveLast();
					continue;
				}
				if (DepthData::ViewData::NeedScaleImage(viewTrg.scale))
					viewTrg.camera = viewTrg.pImageData->GetCamera(scene.platforms, viewTrg.image.size());
			} else {
				if (DepthData::ViewData::NeedScaleImage(viewTrg.scale))
					viewTrg.camera = viewTrg.pImageData->GetCamera(scene.platforms, Image::ComputeResize(viewTrg.pImageData->GetSize(), viewTrg.scale, viewTrg.IsSpherical()));
			}
		}
		#if TD_VERBOSE != TD_VERBOSE_OFF
		// print selected views
		if (VERBOSITY_LEVEL > 2) {
			String msg;
			for (IIndex i=1; i<depthData.images.size(); ++i)
				msg += String::FormatString(" %3u(%.2fscl)", depthData.images[i].GetID(), depthData.images[i].scale);
			VERBOSE("Reference image %3u paired with %u views:%s (%u shared points)", idxImage, depthData.images.size()-1, msg.c_str(), depthData.points.GetSize());
		} else
		DEBUG_EXTRA("Reference image %3u paired with %u views", idxImage, depthData.images.size()-1);
		#endif
	}
	if (depthData.images.size() < 2) {
		depthData.images.Release();
		return false;
	}

	// initialize reference image as well
	DepthData::ViewData& viewRef = depthData.images.front();
	viewRef.scale = 1;
	viewRef.pImageData = &scene.images[idxImage];
	viewRef.camera = viewRef.pImageData->camera;
	if (loadImages) {
		if (!FetchViewImage(viewRef)) {
			VERBOSE("error: cannot load image '%s'", viewRef.pImageData->name.c_str());
			depthData.images.Release();
			return false;
		}
	}
	depthData.size = viewRef.pImageData->GetSize();
	if (loadImages && viewRef.IsSpherical()) {
		// the seam-wrapped propagation and patches of the estimator must reach less than one turn around the
		// panorama at its coarsest level: the photometric pass starts at the last sub-resolution level, the
		// geometric passes run at full resolution
		const unsigned nLevels(loadDepthMaps == 0 ? OPTDENSE::nSubResolutionLevels : 0u);
		if ((depthData.size.width >> nLevels) < DepthData::MIN_SPHERICAL_WIDTH) {
			VERBOSE("error: panorama '%s' is %d pixels wide at the coarsest of the %u sub-resolution levels, less than the %d needed; use fewer levels or a higher resolution",
				viewRef.pImageData->name.c_str(), depthData.size.width >> nLevels, nLevels, (int)DepthData::MIN_SPHERICAL_WIDTH);
			depthData.images.Release();
			return false;
		}
	}

	// initialize views
	for (IIndex i=1; i<depthData.images.size(); ) {
		DepthData::ViewData& view = depthData.images[i];
		if (loadDepthMaps > 0) {
			// load known depth-map;
			// when loadDepthMaps==2 (last geometric-consistency iteration with
			// integrated confidence recalibration), also decode this neighbor's normal-map and
			// confidence-map from the SAME file/read (ImportDepthDataRaw just skips those bytes
			// via fseek otherwise -- no extra disk open either way) directly into view.normalMap /
			// view.confMap, so the integrated AdjustConfidence(DepthData&) overload below can use
			// them without any additional neighbor load
			String imageFileName;
			IIndexArr IDs;
			cv::Size imageSize;
			Depth dMin, dMax;
			NormalMap normalMap;
			ConfidenceMap confMap;
			ViewsMap viewsMap;
			const bool bLoadNeighborConf(loadDepthMaps >= 2);
			const unsigned nLoadFlags(bLoadNeighborConf ?
				(HeaderDepthDataRaw::HAS_DEPTH|HeaderDepthDataRaw::HAS_NORMAL|HeaderDepthDataRaw::HAS_CONF) :
				HeaderDepthDataRaw::HAS_DEPTH);
			bool bConfAdjustedN(false), bSphericalN(false);
			if (!ImportDepthDataRaw(ComposeDepthFilePath(view.GetID(), "dmap"),
				imageFileName, IDs, imageSize, view.cameraDepthMap.K, view.cameraDepthMap.R, view.cameraDepthMap.C,
				dMin, dMax, view.depthMap, normalMap, confMap, viewsMap, nLoadFlags, &bConfAdjustedN, &bSphericalN) ||
				bSphericalN != view.IsSpherical())
			{
				// neighbor depth-maps are needed during geometric-consistency iterations;
				// some views may have failed depth estimation, so their depth-map is missing
				VERBOSE("warning: skipping neighbor view %u (%s): cannot load depth-map '%s'",
					view.GetID(), Util::getFileNameExt(view.pImageData->name).c_str(), ComposeDepthFilePath(view.GetID(), "dmap").c_str());
				view.depthMap.release();
				depthData.images.RemoveAtMove(i);
				continue;
			}
			// the depth-map belongs to this neighbor, so it matches its own prepared image size,
			// which can differ from the reference image (ex: a rotated view) and from view.image
			// (resampled by the neighbor scale)
			ASSERT(view.depthMap.size() == view.pImageData->GetSize());
			view.cameraDepthMap.model = view.camera.model; // the depth-map file holds the model as its spherical flag
			if (bLoadNeighborConf) {
				view.normalMap = std::move(normalMap);
				// the confirmation sweep's gates are calibrated for the RAW photometric neighbor
				// confidence; a dmap re-used from a previous run may already carry the recalibrated
				// one (CONF_ADJUSTED) -- drop it so that neighbor gates as "no confidence" (neutral)
				// instead of feeding an already-adjusted value into the calibration
				if (!bConfAdjustedN)
					view.confMap = std::move(confMap);
			}
		}
		view.Init(viewRef.camera);
		++i;
	}
	if (depthData.images.size() < 2) {
		depthData.images.Release();
		return false;
 	}

	// initialize depth-map and normal-map for the reference image
	if (loadDepthMaps > 0) {
		// load known depth-map and normal-map
		String imageFileName;
		IIndexArr IDs;
		cv::Size imageSize;
		Camera camera;
		ConfidenceMap confMap;
		ViewsMap viewsMap;
		bool bSpherical;
		if (!ImportDepthDataRaw(ComposeDepthFilePath(viewRef.GetID(), "dmap"),
				imageFileName, IDs, imageSize, camera.K, camera.R, camera.C, depthData.dMin, depthData.dMax,
				depthData.depthMap, depthData.normalMap, confMap, viewsMap,
				HeaderDepthDataRaw::HAS_DEPTH|HeaderDepthDataRaw::HAS_NORMAL, NULL, &bSpherical) ||
				bSpherical != viewRef.IsSpherical())
			return false;
		ASSERT(viewRef.image.size() == depthData.depthMap.size());
		ASSERT(depthData.normalMap.empty() || viewRef.image.size() == depthData.normalMap.size());
		if (depthData.normalMap.empty()) {
			// estimate normal map
			EstimateNormalMap(viewRef.camera, depthData.depthMap, depthData.normalMap);
		}
	} else if (loadDepthMaps == 0) {
		// initialize depth and normal maps (the sparse triangulation of InitDepthMap is pinhole only)
		if (viewRef.IsSpherical() || OPTDENSE::nMinViewsTrustPoint < 2 || depthData.points.empty()) {
			// compute depth range and initialize known depths, else random: the sparse points as squares
			// of known depth around their pixels (the columns of a spherical image wrapping)
			const Image8U::Size size(viewRef.image.size());
			depthData.depthMap.create(size); depthData.depthMap.memset(0);
			depthData.normalMap.create(size);
			if (depthData.points.empty()) {
				// all values will be initialized randomly
				depthData.dMin = 1e-1f;
				depthData.dMax = 1e+2f;
			} else {
				// initialize with the sparse point-cloud
				const Camera& camera(viewRef.camera);
				const int nPixelArea(2); // half windows size around a pixel to be initialize with the known depth
				depthData.dMin = FLT_MAX;
				depthData.dMax = 0;
				for (const auto idxPoint: depthData.points) {
					const auto [px, depth] = camera.ProjectPointC(viewRef.camera.TransformPointW2C(Cast<REAL>(scene.pointcloud.points[idxPoint])));
					if (depth <= 0)
						continue;
					const ImageRef x(ROUND2INT(px));
					const float d((float)depth);
					for (int y=MAXF(x.y-nPixelArea,0); y<=MINF(x.y+nPixelArea,size.height-1); ++y) {
						for (int c=x.x-nPixelArea; c<=x.x+nPixelArea; ++c) {
							ImageRef ir;
							if (!camera.GetPixel(Point2f((float)c, (float)y), size, ir))
								continue;
							depthData.depthMap(ir) = d;
							depthData.normalMap(ir) = Normal::ZERO;
						}
					}
					if (depthData.dMin > d)
						depthData.dMin = d;
					if (depthData.dMax < d)
						depthData.dMax = d;
				}
				depthData.dMin *= 0.9f;
				depthData.dMax *= 1.1f;
			}
		} else {
			ASSERT(!depthData.points.empty());
			// compute rough estimates using the sparse point-cloud
			InitDepthMap(depthData);
		}
	}
	return true;
} // InitViews
/*----------------------------------------------------------------*/

// roughly estimate depth and normal maps by triangulating the sparse point-cloud
// and interpolating normal and depth for all pixels
bool DepthMapsData::InitDepthMap(DepthData& depthData)
{
	TD_TIMER_STARTD();

	ASSERT(depthData.images.GetSize() > 1 && !depthData.points.IsEmpty());
	const DepthData::ViewData& image(depthData.GetView());
	TriangulatePoints2DepthMap(image.camera, image.image.size(), scene.pointcloud, depthData.points,
		depthData.depthMap, depthData.normalMap, depthData.dMin, depthData.dMax,
		OPTDENSE::bAddCorners && image.pImageData->avgDepth > 0 ? image.pImageData->avgDepth : 0.f, OPTDENSE::bInitSparse);
	depthData.dMin *= 0.9f;
	depthData.dMax *= 1.1f;

	#if TD_VERBOSE != TD_VERBOSE_OFF
	// save rough depth map as image
	if (VERBOSITY_LEVEL > 4) {
		ExportDepthMap(ComposeDepthFilePath(image.GetID(), "init.png"), depthData.depthMap);
		ExportNormalMap(ComposeDepthFilePath(image.GetID(), "init.normal.png"), depthData.normalMap);
		ExportPointCloud(ComposeDepthFilePath(image.GetID(), "init.ply"), *depthData.images.First().pImageData, depthData.depthMap, depthData.normalMap);
	}
	#endif

	DEBUG_ULTIMATE("Depth-map %3u roughly estimated from %u sparse points: %dx%d (%s)", image.GetID(), depthData.points.size(), image.image.width(), image.image.height(), TD_TIMER_GET_FMT().c_str());
	return true;
} // InitDepthMap
/*----------------------------------------------------------------*/


// initialize the confidence map (NCC score map) with the score of the current estimates
template<typename ESTIMATOR>
void* STCALL DepthMapsData::ScoreDepthMapTmp(void* arg)
{
	ESTIMATOR& estimator = *((ESTIMATOR*)arg);
	IDX idx;
	while ((idx=(IDX)Thread::safeInc(estimator.idxPixel)) < estimator.coords.GetSize()) {
		const ImageRef& x = estimator.coords[idx];
		if (!estimator.PreparePixelPatch(x) || !estimator.FillPixelPatch()) {
			estimator.depthMap0(x) = 0;
			estimator.normalMap0(x) = Normal::ZERO;
			estimator.confMap0(x) = 2.f;
			continue;
		}
		Depth& depth = estimator.depthMap0(x);
		Normal& normal = estimator.normalMap0(x);
		const Normal viewDir(Cast<float>(static_cast<const Point3&>(estimator.X0)));
		if (!ISINSIDE(depth, estimator.dMin, estimator.dMax)) {
			// init with random values
			depth = estimator.RandomDepth(estimator.dMinSqr, estimator.dMaxSqr);
			normal = estimator.RandomNormal(viewDir);
		} else if (normal.dot(viewDir) >= 0) {
			// replace invalid normal with random values
			normal = estimator.RandomNormal(viewDir);
		}
		ASSERT(ISEQUAL(norm(normal), 1.f), "Norm = ", norm(normal));
		estimator.confMap0(x) = estimator.ScorePixel(depth, normal);
	}
	return NULL;
}
// run propagation and random refinement cycles
template<typename ESTIMATOR>
void* STCALL DepthMapsData::EstimateDepthMapTmp(void* arg)
{
	ESTIMATOR& estimator = *((ESTIMATOR*)arg);
	IDX idx;
	while ((idx=(IDX)Thread::safeInc(estimator.idxPixel)) < estimator.coords.GetSize())
		estimator.ProcessPixel(idx);
	return NULL;
}
// remove all estimates with too big score and invert confidence map
template<typename ESTIMATOR>
void* STCALL DepthMapsData::EndDepthMapTmp(void* arg)
{
	ESTIMATOR& estimator = *((ESTIMATOR*)arg);
	IDX idx;
	[[maybe_unused]] const float fOptimAngle(D2R(OPTDENSE::fOptimAngle));
	while ((idx=(IDX)Thread::safeInc(estimator.idxPixel)) < estimator.coords.GetSize()) {
		const ImageRef& x = estimator.coords[idx];
		ASSERT(estimator.depthMap0(x) >= 0);
		Depth& depth = estimator.depthMap0(x);
		float& conf = estimator.confMap0(x);
		// check if the score is good enough
		// and that the cross-estimates is close enough to the current estimate
		if (depth <= 0 || conf >= OPTDENSE::fNCCThresholdKeep) {
			conf = 0;
			depth = 0;
			estimator.normalMap0(x) = Normal::ZERO;
		} else {
			#if 1
			// converted ZNCC [0-2] score, where 0 is best, to [0-1] confidence, where 1 is best
			conf = conf>=1.f ? 0.f : 1.f-conf;
			#else
			#if 1
			FOREACH(i, estimator.images)
				estimator.scores[i] = ComputeAngle<REAL,float>(estimator.image0.camera.TransformPointI2W(Point3(x,depth)).ptr(), estimator.image0.camera.C.ptr(), estimator.images[i].view.camera.C.ptr());
			#if DENSE_AGGNCC == DENSE_AGGNCC_NTH
			const float fCosAngle(estimator.scores.GetNth(estimator.idxScore));
			#elif DENSE_AGGNCC == DENSE_AGGNCC_MEAN
			const float fCosAngle(estimator.scores.mean());
			#elif DENSE_AGGNCC == DENSE_AGGNCC_MIN
			const float fCosAngle(estimator.scores.minCoeff());
			#else
			const float fCosAngle(estimator.idxScore ?
				std::accumulate(estimator.scores.begin(), &estimator.scores.PartialSort(estimator.idxScore), 0.f) / estimator.idxScore :
				*std::min_element(estimator.scores.cbegin(), estimator.scores.cend()));
			#endif
			const float wAngle(MINF(POW(ACOS(fCosAngle)/fOptimAngle,1.5f),1.f));
			#else
			const float wAngle(1.f);
			#endif
			#if 1
			conf = wAngle/MAXF(conf,1e-2f);
			#else
			conf = wAngle/(depth*SQUARE(MAXF(conf,1e-2f)));
			#endif
			#endif
		}
	}
	return NULL;
}

DepthData DepthMapsData::ScaleDepthData(const DepthData& inputDeptData, float scale) {
	ASSERT(scale <= 1);
	if (scale == 1)
		return inputDeptData;
	DepthData rescaledDepthData(inputDeptData);
	FOREACH (idxView, rescaledDepthData.images) {
		DepthData::ViewData& viewData = rescaledDepthData.images[idxView];
		ASSERT(viewData.depthMap.empty() || viewData.image.size() == viewData.depthMap.size());
		// the pyramid scales K per axis (GetScaledK(size, newSize)), as its estimates are upsampled
		// back to explicit sizes: resize to an explicit size too, so OpenCV maps each axis by
		// newSize/size, and scale this view's own camera, the one of its (possibly neighbor-scaled)
		// input image
		const cv::Size size(viewData.image.size());
		const cv::Size scaledSize(Image::ComputeResize(size, scale, viewData.IsSpherical()));
		cv::resize(viewData.image, viewData.image, scaledSize, 0, 0, cv::INTER_AREA);
		viewData.camera = viewData.camera.GetScaled(size, scaledSize);
		if (!viewData.depthMap.empty()) {
			cv::resize(viewData.depthMap, viewData.depthMap, scaledSize, 0, 0, cv::INTER_AREA);
			viewData.cameraDepthMap = viewData.cameraDepthMap.GetScaled(size, scaledSize);
		}
		viewData.Init(rescaledDepthData.images[0].camera);
	}
	// the reference maps are on the grid of the reference image
	if (!rescaledDepthData.depthMap.empty())
		cv::resize(rescaledDepthData.depthMap, rescaledDepthData.depthMap, rescaledDepthData.images.front().image.size(), 0, 0, cv::INTER_NEAREST);
	if (!rescaledDepthData.normalMap.empty())
		cv::resize(rescaledDepthData.normalMap, rescaledDepthData.normalMap, rescaledDepthData.images.front().image.size(), 0, 0, cv::INTER_NEAREST);
	return rescaledDepthData;
}

// estimate depth-map using propagation and random refinement with NCC score
// as in: "Accurate Multiple View 3D Reconstruction Using Patch-Based Stereo for Large-Scale Scenes", S. Shen, 2013
// The implementations follows closely the paper, although there are some changes/additions.
// Given two views of the same scene, we note as the "reference image" the view for which a depth-map is reconstructed, and the "target image" the other view.
// As a first step, the whole depth-map is approximated by interpolating between the available sparse points.
// Next, the depth-map is passed from top/left to bottom/right corner and the opposite sens for each of the next steps.
// For each pixel, first the current depth estimate is replaced with its neighbor estimates if the NCC score is better.
// Second, the estimate is refined by trying random estimates around the current depth and normal values, keeping the one with the best score.
// The estimation can be stopped at any point, and usually 2-3 iterations are enough for convergence.
// For each pixel, the depth and normal are scored by computing the NCC score between the patch in the reference image and the wrapped patch in the target image, as dictated by the homography matrix defined by the current values to be estimate.
// In order to ensure some smoothness while locally estimating each pixel, a bonus is added to the NCC score if the estimate for this pixel is close to the estimates for the neighbor pixels.
// Optionally, the occluded pixels can be detected by extending the described iterations to the target image and removing the estimates that do not have similar values in both views.
// - nGeometricIter: current geometric-consistent estimation iteration (-1 - normal patch-match)
// single-precision parameter snapshot, shared by the CPU sweep and the CUDA kernel; epsConf is the
// half-width of the soft GATE-4 smoothstep around minConfidence (MAXF guards fNCCThresholdKeep==1)
static ConfRefine::Params MakeConfRefineParams()
{
	ConfRefine::Params p;
	p.minConfidence = 1.f - OPTDENSE::fNCCThresholdKeep;
	ConfRefine::InitParamsShape(p);
	p.epsConf = MAXF(0.5f*p.minConfidence, 1e-6f);
	return p;
}
#if defined(_USE_CUDA) || defined(_USE_METAL)
// defined alongside AdjustConfidenceGPU below
static bool MakeConfAdjustRequest(const DepthData& depthDataRef, ConfAdjustRequest& request);

// whether the GPU estimation of this geometric-consistency iteration recalibrates the confidence
// fused into it (resident-buffer reuse): the last iteration, unless the postprocess speckle/gap
// filters are enabled -- the adjust must then run AFTER them, in the EVT_SAVEDEPTHMAP epilogue
static bool IsFusedConfidenceIteration(int nGeometricIter)
{
	return nGeometricIter >= 0 && nGeometricIter+1 == (int)OPTDENSE::nEstimationGeometricIters &&
		(OPTDENSE::nOptimize & OPTDENSE::ADJUST_CONFIDENCE) != 0 &&
		(OPTDENSE::nOptimize & OPTDENSE::OPTIMIZE) == 0 &&
		OPTDENSE::bEstimateConfidenceGPU;
}
#endif // _USE_CUDA || _USE_METAL

bool DepthMapsData::HasGPUConfidence() const
{
	if (!OPTDENSE::bEstimateConfidenceGPU)
		return false;
	#ifdef _USE_CUDA
	if (!pmCUDAPool.empty())
		return true;
	#endif
	#ifdef _USE_METAL
	if (!pmMetalPool.empty())
		return true;
	#endif
	return false;
}

bool DepthMapsData::EstimateDepthMap(IIndex idxImage, int nGeometricIter)
{
	#ifdef _USE_CUDA
	if (!pmCUDAPool.empty()) {
		// claim a pool slot for this worker thread; epoch invalidates the claim
		// across phase boundaries so re-used OS threads pick a fresh slot. also
		// re-claim when a thread reused across DepthMapsData instances holds a slot
		// now out of range for a smaller pool (epochs can collide at the value 0)
		static thread_local int s_slot = -1;
		static thread_local Thread::safe_t s_epoch = (Thread::safe_t)-1;
		if (!ISINSIDE(s_slot, 0, (int)pmCUDAPool.size()) || s_epoch != pmCUDAEpoch) {
			s_slot = (int)(Thread::safeInc(pmCUDANextIdx) % (Thread::safe_t)pmCUDAPool.size());
			s_epoch = pmCUDAEpoch;
		}
		DepthData& depthData(arrDepthData[idxImage]);
		// resident-buffer reuse: on the last geometric-consistency iteration run the
		// confidence recalibration fused into the estimation itself, reusing the device-resident
		// reference buffers; the request carries the neighbor raw previous-iteration snapshots
		// (loaded by InitViews, loadDepthMaps==2) and the parameter set. Skipped when the
		// neighbor maps are unusable; a failed fused launch (done=false) falls back to the
		// epilogue GPU (re-upload) path and its CPU fallback.
		ConfAdjustRequest confRequest;
		ConfAdjustRequest* const pConfRequest(IsFusedConfidenceIteration(nGeometricIter) &&
			MakeConfAdjustRequest(depthData, confRequest) ? &confRequest : NULL);
		pmCUDAPool[s_slot]->EstimateDepthMap(scene.platforms, depthData, pConfRequest);
		if (pConfRequest)
			depthData.bConfAdjusted = confRequest.done;
		return true;
	}
	#endif // _USE_CUDA

	#ifdef _USE_METAL
	if (!pmMetalPool.empty()) {
		// runs both photometric (nGeometricIter < 0) and geometric-consistency passes;
		// the pool's bGeomConsistency state (Init/ReinitMetalPoolForGeom) selects the mode
		static thread_local int s_slotM = -1;
		static thread_local Thread::safe_t s_epochM = (Thread::safe_t)-1;
		// re-claim a slot when uninitialized, after a phase boundary (epoch bump), or
		// when a thread reused across DepthMapsData instances holds a slot that is now
		// out of range for a smaller pool (epochs can collide at the initial value 0)
		if (!ISINSIDE(s_slotM, 0, (int)pmMetalPool.size()) || s_epochM != pmMetalEpoch) {
			s_slotM = (int)(Thread::safeInc(pmMetalNextIdx) % (Thread::safe_t)pmMetalPool.size());
			s_epochM = pmMetalEpoch;
		}
		// the fused confidence recalibration, as for CUDA above
		DepthData& depthData(arrDepthData[idxImage]);
		ConfAdjustRequest confRequest;
		ConfAdjustRequest* const pConfRequest(IsFusedConfidenceIteration(nGeometricIter) &&
			MakeConfAdjustRequest(depthData, confRequest) ? &confRequest : NULL);
		pmMetalPool[s_slotM]->EstimateDepthMap(scene.platforms, depthData, pConfRequest);
		if (pConfRequest)
			depthData.bConfAdjusted = confRequest.done;
		return true;
	}
	#endif // _USE_METAL

	#ifdef _USE_OPENCL
	if (!pmCLPool.empty()) {
		// a depth-map the backend cannot estimate (spherical views, images beyond the device limits)
		// falls through to the CPU
		bool bEstimated;
		{
			// the slot is given back before a CPU fallback below
			const CLWorkerLease worker(*this);
			bEstimated = worker->EstimateDepthMap(scene.platforms, arrDepthData[idxImage]);
		}
		if (bEstimated)
			return true;
		// the CPU estimation of such a depth-map uses all the threads itself: the pool workers falling
		// back to it take turns (several at once under a pool of 4 workers ran for minutes instead of
		// seconds on 16 threads, while the 2 workers of the CPU path do not; the cause is not known)
		static std::mutex cpuFallbackMutex;
		const std::lock_guard<std::mutex> lock(cpuFallbackMutex);
		if (arrDepthData[idxImage].GetView().IsSpherical())
			return EstimateDepthMapCPU<Spherical>(idxImage, nGeometricIter);
		return EstimateDepthMapCPU<Pinhole>(idxImage, nGeometricIter);
	}
	#endif // _USE_OPENCL

	if (arrDepthData[idxImage].GetView().IsSpherical())
		return EstimateDepthMapCPU<Spherical>(idxImage, nGeometricIter);
	return EstimateDepthMapCPU<Pinhole>(idxImage, nGeometricIter);
} // EstimateDepthMap

template<template<typename> class MODEL>
bool DepthMapsData::EstimateDepthMapCPU(IIndex idxImage, int nGeometricIter)
{
	typedef DepthEstimatorT<MODEL> DepthEstimator;
	TD_TIMER_STARTD();

	const unsigned nMaxThreads(scene.nMaxThreads);
	const unsigned iterBegin(nGeometricIter < 0 ? 0u : OPTDENSE::nEstimationIters+(unsigned)nGeometricIter);
	const unsigned iterEnd(nGeometricIter < 0 ? OPTDENSE::nEstimationIters : iterBegin+1);

	// init threads
	ASSERT(nMaxThreads > 0);
	cList<DepthEstimator> estimators;
	estimators.reserve(nMaxThreads);
	cList<SEACAVE::Thread> threads;
	if (nMaxThreads > 1)
		threads.resize(nMaxThreads-1); // current thread is also used
	volatile Thread::safe_t idxPixel;
	std::unique_ptr<DepthEstimatorBase::PixelPending[]> pending; // per pixel of the current scale

	// Multi-Resolution :
	DepthData& fullResDepthData(arrDepthData[idxImage]);
	const unsigned totalScaleNumber(nGeometricIter < 0 ? OPTDENSE::nSubResolutionLevels : 0u);
	DepthMap lowResDepthMap;
	NormalMap lowResNormalMap;
	#if DENSE_NCC == DENSE_NCC_WEIGHTED
	DepthEstimatorBase::WeightMap weightMap0;
	#else
	Image64F imageSum0;
	#endif
	DepthMap currentSizeResDepthMap;
	for (unsigned scaleNumber = totalScaleNumber+1; scaleNumber-- > 0; ) {
		// initialize
		float scale = 1.f / POWI(2, scaleNumber);
		DepthData currentDepthData(ScaleDepthData(fullResDepthData, scale));
		DepthData& depthData(scaleNumber==0 ? fullResDepthData : currentDepthData);
		ASSERT(depthData.images.size() > 1);
		const DepthData::ViewData& image(depthData.images.front());
		ASSERT(!image.image.empty() && !depthData.images[1].image.empty());
		const Image8U::Size size(image.image.size());
		if (scaleNumber != totalScaleNumber) {
			cv::resize(lowResDepthMap, depthData.depthMap, size, 0, 0, OPTDENSE::nIgnoreMaskLabel >= 0 ? cv::INTER_NEAREST : cv::INTER_LINEAR);
			cv::resize(lowResNormalMap, depthData.normalMap, size, 0, 0, cv::INTER_NEAREST);
			depthData.depthMap.copyTo(currentSizeResDepthMap);
		}
		else if (totalScaleNumber > 0) {
			fullResDepthData.depthMap.release();
			fullResDepthData.normalMap.release();
			fullResDepthData.confMap.release();
		}
		depthData.confMap.create(size);
		pending.reset(new DepthEstimatorBase::PixelPending[size.area()]);

		// init integral images and index to image-ref map for the reference data
		#if DENSE_NCC == DENSE_NCC_WEIGHTED
		weightMap0.clear();
		weightMap0.resize(size.area());
		#else
		cv::integral(image.image, imageSum0, CV_64F);
		#endif
		if (prevDepthMapSize != size || OPTDENSE::nIgnoreMaskLabel >= 0 || image.pImageData->IsUndistortedOnRead()) {
			BitMatrix mask;
			const bool bMasked(DepthEstimatorBase::ImportIgnoreMask(*image.pImageData, scene.platforms, depthData.depthMap.size(), OPTDENSE::nIgnoreMaskLabel, mask));
			if (bMasked)
				depthData.ApplyIgnoreMask(mask);
			DepthEstimatorBase::MapMatrix2ZigzagIdx(size, coords, mask, MAXF((int)DepthEstimatorBase::nZigzagMinStride,(int)nMaxThreads*8));
			// the pixel order of a masked image is not reused by the next image
			prevDepthMapSize = bMasked ? cv::Size() : size;
		}

		// initialize the reference confidence map (NCC score map) with the score of the current estimates
		{
			// create working threads
			idxPixel = -1;
			ASSERT(estimators.empty());
			while (estimators.size() < nMaxThreads) {
				estimators.emplace_back(iterBegin, depthData, idxPixel, pending.get(),
					#if DENSE_NCC == DENSE_NCC_WEIGHTED
					weightMap0,
					#else
					imageSum0,
					#endif
					coords);
				estimators.Last().lowResDepthMap = currentSizeResDepthMap;
			}
			ASSERT(estimators.size() == threads.size()+1);
			FOREACH(i, threads)
				threads[i].start(ScoreDepthMapTmp<DepthEstimator>, &estimators[i]);
			ScoreDepthMapTmp<DepthEstimator>(&estimators.back());
			// wait for the working threads to close
			FOREACHPTR(pThread, threads)
				pThread->join();
			estimators.clear();
			#if TD_VERBOSE != TD_VERBOSE_OFF
			// save rough depth map as image
			if (VERBOSITY_LEVEL > 4 && nGeometricIter < 0) {
				ExportDepthMap(ComposeDepthFilePath(image.GetID(), "rough.png"), depthData.depthMap);
				ExportNormalMap(ComposeDepthFilePath(image.GetID(), "rough.normal.png"), depthData.normalMap);
				ExportPointCloud(ComposeDepthFilePath(image.GetID(), "rough.ply"), *depthData.images.First().pImageData, depthData.depthMap, depthData.normalMap);
			}
			#endif
		}

		// run propagation and random refinement cycles on the reference data
		for (unsigned iter=iterBegin; iter<iterEnd; ++iter) {
			// mark the pixels this pass estimates
			for (int i=0; i<size.area(); ++i)
				pending[i].store(DepthEstimatorBase::COMPLETE, std::memory_order_relaxed);
			for (const DepthEstimatorBase::MapRef& x: coords)
				pending[x.y*size.width+x.x].store(DepthEstimatorBase::PENDING, std::memory_order_relaxed);
			// create working threads
			idxPixel = -1;
			ASSERT(estimators.empty());
			while (estimators.size() < nMaxThreads) {
				estimators.emplace_back(iter, depthData, idxPixel, pending.get(),
					#if DENSE_NCC == DENSE_NCC_WEIGHTED
					weightMap0,
					#else
					imageSum0,
					#endif
					coords);
				estimators.Last().lowResDepthMap = currentSizeResDepthMap;
			}
			ASSERT(estimators.size() == threads.size()+1);
			FOREACH(i, threads)
				threads[i].start(EstimateDepthMapTmp<DepthEstimator>, &estimators[i]);
			EstimateDepthMapTmp<DepthEstimator>(&estimators.back());
			// wait for the working threads to close
			FOREACHPTR(pThread, threads)
				pThread->join();
			estimators.clear();
			#if 1 && TD_VERBOSE != TD_VERBOSE_OFF
			// save intermediate depth map as image
			if (VERBOSITY_LEVEL > 4) {
				String path(ComposeDepthFilePath(image.GetID(), "iter")+String::ToString(iter));
				if (nGeometricIter >= 0)
					path += String::FormatString(".geo%d", nGeometricIter);
				ExportDepthMap(path+".png", depthData.depthMap);
				ExportNormalMap(path+".normal.png", depthData.normalMap);
				ExportPointCloud(path+".ply", *depthData.images.First().pImageData, depthData.depthMap, depthData.normalMap);
			}
			#endif
		}

		// remember sub-resolution estimates for next iteration
		if (scaleNumber > 0) {
			lowResDepthMap = depthData.depthMap;
			lowResNormalMap = depthData.normalMap;
		}
	}

	DepthData& depthData(fullResDepthData);
	// remove all estimates with too big score and invert confidence map
	{
		const float fNCCThresholdKeep(OPTDENSE::fNCCThresholdKeep);
		if (nGeometricIter < 0 && OPTDENSE::nEstimationGeometricIters)
			OPTDENSE::fNCCThresholdKeep *= 1.2f;
		// create working threads
		idxPixel = -1;
		ASSERT(estimators.empty());
		while (estimators.size() < nMaxThreads)
			estimators.emplace_back(0, depthData, idxPixel, pending.get(),
				#if DENSE_NCC == DENSE_NCC_WEIGHTED
				weightMap0,
				#else
				imageSum0,
				#endif
				coords);
		ASSERT(estimators.size() == threads.size()+1);
		FOREACH(i, threads)
			threads[i].start(EndDepthMapTmp<DepthEstimator>, &estimators[i]);
		EndDepthMapTmp<DepthEstimator>(&estimators.back());
		// wait for the working threads to close
		FOREACHPTR(pThread, threads)
			pThread->join();
		estimators.clear();
		OPTDENSE::fNCCThresholdKeep = fNCCThresholdKeep;
	}

	DEBUG_EXTRA("Depth-map for image %3u %s: %dx%d (%s)", depthData.images.front().GetID(),
		depthData.images.size() > 2 ?
			String::FormatString("estimated using %2u images", depthData.images.size()-1).c_str() :
			String::FormatString("with image %3u estimated", depthData.images[1].GetID()).c_str(),
		depthData.depthMap.cols, depthData.depthMap.rows, TD_TIMER_GET_FMT().c_str());
	return true;
} // EstimateDepthMapCPU
/*----------------------------------------------------------------*/


// filter out small depth segments from the given depth map
bool DepthMapsData::RemoveSmallSegments(DepthData& depthData)
{
	const float fDepthDiffThreshold(OPTDENSE::fDepthDiffThreshold*0.7f);
	unsigned speckle_size = OPTDENSE::nSpeckleSize;
	DepthMap& depthMap = depthData.depthMap;
	NormalMap& normalMap = depthData.normalMap;
	ConfidenceMap& confMap = depthData.confMap;
	ASSERT(!depthMap.empty());
	const ImageRef size(depthMap.size());
	// the segments of an equirectangular map continue across the seam
	const bool bSpherical(depthData.GetView().IsSpherical());

	// allocate memory on heap for dynamic programming arrays
	TImage<bool> done_map(size, false);
	CAutoPtrArr<ImageRef> seg_list(new ImageRef[size.x*size.y]);
	unsigned seg_list_count;
	unsigned seg_list_curr;
	ImageRef neighbor[4];

	// for all pixels do
	for (int u=0; u<size.x; ++u) {
		for (int v=0; v<size.y; ++v) {
			// if the first pixel in this segment has been already processed => skip
			if (done_map(v,u))
				continue;

			// init segment list (add first element
			// and set it to be the next element to check)
			seg_list[0] = ImageRef(u,v);
			seg_list_count = 1;
			seg_list_curr  = 0;

			// add neighboring segments as long as there
			// are none-processed pixels in the seg_list;
			// none-processed means: seg_list_curr<seg_list_count
			while (seg_list_curr < seg_list_count) {
				// get address of current pixel in this segment
				const ImageRef addr_curr(seg_list[seg_list_curr]);
				const Depth& depth_curr = depthMap(addr_curr);

				if (depth_curr>0) {
					// fill list with neighbor positions
					neighbor[0] = ImageRef(addr_curr.x-1, addr_curr.y  );
					neighbor[1] = ImageRef(addr_curr.x+1, addr_curr.y  );
					neighbor[2] = ImageRef(addr_curr.x  , addr_curr.y-1);
					neighbor[3] = ImageRef(addr_curr.x  , addr_curr.y+1);
					if (bSpherical) {
						neighbor[0].x = WrapColumn(neighbor[0].x, size.x);
						neighbor[1].x = WrapColumn(neighbor[1].x, size.x);
					}

					// for all neighbors do
					for (int i=0; i<4; ++i) {
						// get neighbor pixel address
						const ImageRef& addr_neighbor(neighbor[i]);
						// check if neighbor is inside image
						if (addr_neighbor.x>=0 && addr_neighbor.y>=0 && addr_neighbor.x<size.x && addr_neighbor.y<size.y) {
							// check if neighbor has not been added yet
							bool& done = done_map(addr_neighbor);
							if (!done) {
								// check if the neighbor is valid and similar to the current pixel
								// (belonging to the current segment)
								const Depth& depth_neighbor = depthMap(addr_neighbor);
								if (depth_neighbor>0 && IsDepthSimilar(depth_curr, depth_neighbor, fDepthDiffThreshold)) {
									// add neighbor coordinates to segment list
									seg_list[seg_list_count++] = addr_neighbor;
									// set neighbor pixel in done_map to "done"
									// (otherwise a pixel may be added 2 times to the list, as
									// neighbor of one pixel and as neighbor of another pixel)
									done = true;
								}
							}
						}
					}
				}

				// set current pixel in seg_list to "done"
				++seg_list_curr;

				// set current pixel in done_map to "done"
				done_map(addr_curr) = true;
			} // end: while (seg_list_curr < seg_list_count)

			// if segment NOT large enough => invalidate pixels
			if (seg_list_count < speckle_size) {
				// for all pixels in current segment invalidate pixels
				for (unsigned i=0; i<seg_list_count; ++i) {
					depthMap(seg_list[i]) = 0;
					if (!normalMap.empty()) normalMap(seg_list[i]) = Normal::ZERO;
					if (!confMap.empty()) confMap(seg_list[i]) = 0;
				}
			}
		}
	}

	return true;
} // RemoveSmallSegments
/*----------------------------------------------------------------*/

// try to fill small gaps in the depth map
bool DepthMapsData::GapInterpolation(DepthData& depthData)
{
	const float fDepthDiffThreshold(OPTDENSE::fDepthDiffThreshold*2.5f);
	unsigned nIpolGapSize = OPTDENSE::nIpolGapSize;
	DepthMap& depthMap = depthData.depthMap;
	NormalMap& normalMap = depthData.normalMap;
	ConfidenceMap& confMap = depthData.confMap;
	ASSERT(!depthMap.empty());
	const ImageRef size(depthMap.size());

	// interpolate the count pixels Pixel(1..count) of a gap between the valid pixels xFirst and xLast,
	// if their depths are similar
	const auto InterpolateGap = [&](const ImageRef& xFirst, const ImageRef& xLast, unsigned count, const auto& Pixel) {
		const Depth& depthFirst = depthMap(xFirst);
		const Depth& depth = depthMap(xLast);
		if (!IsDepthSimilar(depthFirst, depth, fDepthDiffThreshold))
			return;
		const Depth diff((depth-depthFirst)/(count+1));
		Depth d(depthFirst);
		const float c(confMap.empty() ? 0.f : MINF(confMap(xFirst), confMap(xLast)));
		if (normalMap.empty()) {
			for (unsigned i=1; i<=count; ++i) {
				const ImageRef x(Pixel(i));
				depthMap(x) = (d+=diff);
				if (!confMap.empty()) confMap(x) = c;
			}
		} else {
			// the two normals face the camera along rays a few pixels apart, so no point between them vanishes
			const Normal nDiff((normalMap(xLast)-normalMap(xFirst))/float(count+1));
			Normal n(normalMap(xFirst));
			for (unsigned i=1; i<=count; ++i) {
				const ImageRef x(Pixel(i));
				depthMap(x) = (d+=diff);
				n += nDiff;
				ASSERT(norm(n) > 0);
				normalMap(x) = normalized(n);
				if (!confMap.empty()) confMap(x) = c;
			}
		}
	};

	// 1. Row-wise:
	if (depthData.GetView().IsSpherical()) {
		// the rows of an equirectangular map are circles: each is walked once around from its first
		// valid pixel, so a gap across the seam is filled like any other
		for (int v=0; v<size.y; ++v) {
			int u0(0);
			while (u0 < size.x && depthMap(v,u0) <= 0)
				++u0;
			if (u0 == size.x)
				continue;
			unsigned count = 0;
			for (int k=1; k<=size.x; ++k) {
				const int u((u0+k) % size.x);
				if (depthMap(v,u) <= 0) {
					++count;
					continue;
				}
				if (count > 0 && count <= nIpolGapSize) {
					const int u_first((u+size.x-(int)count-1) % size.x);
					InterpolateGap(ImageRef(u_first,v), ImageRef(u,v), count, [&](unsigned i) { return ImageRef((u_first+(int)i) % size.x, v); });
				}
				count = 0;
			}
		}
	} else {
		// for each row do
		for (int v=0; v<size.y; ++v) {
			// init counter
			unsigned count = 0;
			// for each element of the row do
			for (int u=0; u<size.x; ++u) {
				// if depth not valid => count and skip it
				if (depthMap(v,u) <= 0) {
					++count;
					continue;
				}
				if (count == 0)
					continue;
				// check if speckle is small enough
				// and value in range
				if (count <= nIpolGapSize && (unsigned)u > count) {
					const int u_first(u-(int)count-1);
					InterpolateGap(ImageRef(u_first,v), ImageRef(u,v), count, [&](unsigned i) { return ImageRef(u_first+(int)i, v); });
				}
				// reset counter
				count = 0;
			}
		}
	}

	// 2. Column-wise:
	// for each column do
	for (int u=0; u<size.x; ++u) {
		// init counter
		unsigned count = 0;
		// for each element of the column do
		for (int v=0; v<size.y; ++v) {
			// if depth not valid => count and skip it
			if (depthMap(v,u) <= 0) {
				++count;
				continue;
			}
			if (count == 0)
				continue;
			// check if gap is small enough
			// and value in range
			if (count <= nIpolGapSize && (unsigned)v > count) {
				const int v_first(v-(int)count-1);
				InterpolateGap(ImageRef(u,v_first), ImageRef(u,v), count, [&](unsigned i) { return ImageRef(u, v_first+(int)i); });
			}
			// reset counter
			count = 0;
		}
	}
	return true;
} // GapInterpolation
/*----------------------------------------------------------------*/


// compute a cheap intra-map geometric prior in [0,1] from local depth (and normal) coherence;
// high where the local surface is smooth and the normals are consistent, computed once per map with no
// neighbor views; used as a Bayesian prior during confidence adjustment to keep coherent but weakly-confirmed
// estimates alive (recovering fusion's few-view false-negatives)
// bParallel: enable the inner "#pragma omp parallel for" -- false when called from a context that is
// already parallelized by some OTHER mechanism, per this codebase's no-per-view-threading policy (see
// GetIntraMapPrior's declaration comment in SceneDensify.h)
void DepthMapsData::ComputeIntraMapPrior(const DepthData& depthData, ConfidenceMap& priorMap, bool bParallel) const
{
	const DepthMap& depthMap = depthData.depthMap;
	const NormalMap& normalMap = depthData.normalMap;
	const bool bHasNormal(!normalMap.empty());
	// an equirectangular map wraps its columns
	const bool bSpherical(depthData.GetView().IsSpherical());
	const Pinhole<float> camera(bSpherical ? Pinhole<float>{} : depthData.GetView().camera.Model<Pinhole<float>>());
	const Spherical<float> sphere(bSpherical ? depthData.GetView().camera.Model<Spherical<float>>() : Spherical<float>{});
	// the ray frames of a spherical map from its sine/cosine table, as in the GPU kernels
	std::vector<Eigen::Vector2f> trig;
	if (bSpherical) {
		trig.resize(depthMap.cols + depthMap.rows);
		ComputeSphericalTrig(depthData.GetView().camera.Model<Spherical<double>>(), depthMap.size(), trig.data(), trig.data() + depthMap.cols);
	}
	// relative planarity band, in units of the calibrated depth noise (the GPU PriorKernel derives
	// the same band from Params::thDepth == CONFIRM_DEPTH)
	const float band(ConfRefine::CONFIRM_DEPTH * 3.f);
	const float invKmin(1.f / 4.f);                                // soft planar quorum (~4 inliers)
	priorMap.create(depthMap.size());
	priorMap.memset(0);
	#ifdef DENSE_USE_OPENMP
	#pragma omp parallel for if(bParallel)
	#endif
	for (int r=0; r<depthMap.rows; ++r) {
		for (int c=0; c<depthMap.cols; ++c) {
			// fit a slope-aware local depth plane using only depth-similar neighbors
			const ImageRef pos(c,r);
			Depth w;
			Eigen::Vector2f gradient;
			if (!FitDepthGradient(depthMap, pos, w, gradient, bSpherical))
				continue;                                          // no depth, or not on a locally coherent surface
			const float wx(gradient.x()), wy(gradient.y());
			// slope-aware planarity + inlier quorum over the 3x3 window:
			// count neighbors whose depth matches the fitted plane prediction (not just the center depth)
			int nInl(0);
			float sumE2(0);
			for (int y=-1; y<=1; ++y) {
				const int rr(r+y);
				if (rr<0 || rr>=depthMap.rows) continue;
				for (int x=-1; x<=1; ++x) {
					if (x==0 && y==0) continue;
					const int cc(bSpherical ? WrapColumn(c+x, depthMap.cols) : c+x);
					if (cc<0 || cc>=depthMap.cols) continue;
					const Depth dN(depthMap(rr,cc));
					if (dN <= 0) continue;
					const float dpred(w + wx*x + wy*y);
					const float e(ABS(dN-dpred)/w);
					if (e < band) { ++nInl; sumE2 += SQUARE(e/band); }
				}
			}
			if (nInl < 3)
				continue;
			const float Pplane(EXP(-sumE2/nInl));
			const float gate(1.f - EXP(-(float)nInl*invKmin));
			// normal agreement: depth-gradient normal vs stored (photometric) normal = burst discriminator.
			// On a real surface the two coincide; on a textureless/repetitive burst the photometric normal
			// is unconstrained and disagrees with the geometry-implied gradient normal => Pnorm collapses.
			float Pnorm(1.f);
			if (bHasNormal) {
				const Normal nGrad(bSpherical ?
					NormalFromDepthGradient(sphere.RayFrame(trig[c].x(), trig[c].y(), trig[depthMap.cols+r].x(), trig[depthMap.cols+r].y()), w, gradient) :
					NormalFromDepthGradient(camera, pos, w, gradient));
				Pnorm = MAXF(0.f, nGrad.dot(normalMap(r,c)));
			}
			priorMap(r,c) = CLAMP(Pplane*Pnorm*gate, 0.f, 1.f);
		}
	}
} // ComputeIntraMapPrior
/*----------------------------------------------------------------*/

// compute-if-absent accessor for the intra-map prior, shared by AdjustConfidence and
// DenseFuseDepthMaps. The cache only helps within the lifetime of one loaded DepthData: both the
// adjust and the fusion phase Release() every touched image when they finish, which clears
// priorMap too (see the DepthData::priorMap comment in DepthMap.h), so across phases the prior is
// recomputed. Kept as the single shared entry point for the prior, ready for any future pipeline
// restructuring that keeps DepthData resident across phases.
const ConfidenceMap& DepthMapsData::GetIntraMapPrior(DepthData& depthData, bool bParallel) const
{
	if (depthData.priorMap.empty())
		ComputeIntraMapPrior(depthData, depthData.priorMap, bParallel);
	return depthData.priorMap;
}
/*----------------------------------------------------------------*/

// ----------------------------------------------------------------------------
// AdjustConfidence -- recalibrate the per-pixel confidence-map so that it predicts
// "will this depth survive DenseFuseDepthMaps" instead of mere photometric NCC.
//
// WHY: the confMap produced by depth estimation is photometric only (conf = 1 - score,
// score = 1 - NCC). NCC is high wherever a patch correlates -- including repetitive
// texture, specular highlights and occlusion edges where a WRONG depth still matches well
// -- and low on correct but textureless surfaces. So the raw confidence is a poor predictor
// of what actually matters downstream: whether a depth is kept by fusion. DenseFuseDepthMaps
// is the gold standard for that (a depth survives only if other views geometrically confirm
// its 3D point), but its global flood-fill cannot be cheaply evaluated per pixel. This routine
// reproduces fusion's keep/drop decision LOCALLY and cheaply, for every pixel.
//
// Two independent, complementary sources of evidence are combined per reference pixel:
//
// (A) MULTI-VIEW confirmation count K  -- one-hop, O(neighbors), the inter-map evidence:
//     back-project the pixel to its 3D point X, project X into each neighbor depth-map and
//     weigh the neighbor's own estimate as evidence that the depth is correct --
//       G1 depth agreement at the estimation noise (ConfRefine::CONFIRM_DEPTH), G2 independence
//       of the vote from the triangulation angle, G3 normal agreement, G4 neighbor
//       min-confidence (the estimation's photometric floor). Each neighbor adds the product of these
//       weights to K and its weighted confidence to Pconf. The tolerances are the depth noise's,
//       not fusion's clustering thresholds: a pixel that does not join one cluster can still seed
//       its own, so gating confirmations at fusion's join tolerance would only shrink the
//       confidence scale under fusion's fixed floor (see CONFIRM_DEPTH).
//
// (B) INTRA-MAP geometric prior pGeo (ComputeIntraMapPrior, once per map, O(pixels)):
//     how well the pixel fits the local surface defined by its own 3x3 neighborhood (small
//     relative depth differences + coherent normals). A pixel on a smooth, self-consistent
//     surface scores high even with NO neighbor confirmation; an isolated depth spike (the
//     typical outlier) breaks local depth/normal coherence and scores ~0.
//
// The two are merged into a calibrated confidence in [0,1] with NO hard cliff (a confirmed or
// locally-coherent pixel is never zeroed):
//     gate        = 1 - exp(-(K + kPrior*pGeo)/tau)   soft analogue of "nMinViewsFuse>=2";
//                                                      pGeo acts as a fractional virtual view
//     posterior   = (s*pGeo + Pconf)/(s + Pconf + lambda*V)  Beta posterior mean, prior = s
//                                                      pseudo-obs; V  is a count of
//                                                      free-space-violation neighbors -- G1
//                                                      failures where the neighbor's OWN depth is
//                                                      well BEHIND ours, i.e. its ray passes
//                                                      through our point -- diluting the posterior
//                                                      (lambda=0 disables the free-space term exactly)
//     photoFactor = w0 + (1-w0)*confPhoto             retain a photometric floor
//     conf        = clamp(posterior * gate * photoFactor, 0, 1)
//     if K>=1:  conf = max(conf, CONF_FLOOR*confPhoto) anti-cascade floor (see below)
//
// SHIPPED OPERATING POINT: the confirmation count K is the fractional sum of continuous gate
// weights (with edge-aware bilinear neighbor sampling), the free-space-violation term is active,
// and the shape constants live in ConfidenceRefine.h (PRIOR_STRENGTH s=2, CONFIRM_TAU tau=1.5,
// PRIOR_GATE kPrior=0.3, PHOTO_FLOOR w0=0.7, CONF_FLOOR 0.03, VIOLATION_W lambda=2) -- one
// jointly ground-truth-calibrated point, deliberately not exposed as knobs (see the note there);
// the GT benchmark itself is documented in docs/wiki/Modules.md.
//
// HOW THIS KEEPS INLIERS AND DROPS OUTLIERS:
// * Inlier seen by MANY views: K large -> gate->1 and posterior->~1 -> high confidence.
// * Inlier seen by FEW views (precisely fusion's false-negatives): even K=1 gives gate~=0.49,
//   and the anti-cascade floor keeps conf >= CONF_FLOOR*confPhoto, so it is NOT zeroed away.
// * Inlier seen by NO view but lying on a coherent surface (K=0, pGeo high): gate~=0.18 keeps
//   it ALIVE just around the fusion gate (judged in the LENIENT regime) rather than zeroing it.
//   This is the "valid even without much neighbor evidence, because it continues the local
//   surface" case -- especially valuable on thin / grazing / scene-boundary geometry, and on
//   mono-like smooth surfaces that lack texture for strong NCC.
// * Photometric floater (high NCC, geometrically wrong): no view confirms it (K=0) AND it does
//   not fit any local surface (pGeo~0), so BOTH gate and posterior collapse; the high NCC alone
//   (photoFactor) cannot rescue it -> confidence -> ~0. Geometry, not photometry, decides.
//
// ANTI-CASCADE: the subsequent REAL fusion also gates neighbors on min-confidence (its G4), so
// zeroing a confirmed pixel here would remove it as a confirming neighbor for other pixels and
// erode the cloud. The K>=1 floor keeps any genuinely confirmed pixel at a calibrated fraction
// (CONF_FLOOR) of its photometric confidence instead of zero, limiting that erosion.
//
// COST: O(pixels x neighbors), a single lookup per neighbor -- no full neighbor-map reprojection
// and no extra full-resolution maps in RAM (unlike the removed Merrell-style implementation).
//
// HOW IT RUNS (resolved in Scene::ComputeDepthMaps, see ADJUST_CONFIDENCE_AUTO):
// * FUSED (the default whenever CUDA estimates the depth-maps): the recalibration runs on the GPU
//   inside the last geometric-consistency iteration itself, off the already-resident device
//   buffers (~3ms/map, see ConfidenceCUDA.cu); the EVT_SAVEDEPTHMAP epilogue (GPU re-upload,
//   then this CPU sweep) is only its error fallback.
// * STANDALONE (--postprocess-dmaps 8): this sweep runs as its own phase over up to nMaxThreads
//   CPU workers -- the path for CPU estimation, where an in-estimation epilogue would bottleneck
//   on the few GPU-dispatch workers; a separate full-resolution pass costing roughly as much as a
//   fusion pass, which is why it is off by default on the CPU.
// ----------------------------------------------------------------------------

// phase-lifetime depth-map cache for the adjust-confidence phase: the phase runs one worker per
// reference image, each pulling up to 8 neighbors, so a naive per-reference IncRef/DecRef would
// re-read any shared neighbor from disk up to ~9x. A single DMapCache instance (mirroring
// FuseDepthMaps' usage) shared across the whole phase lets a neighbor loaded for one reference
// stay resident for the next. DMapCache::UseImage briefly releases its own internal lock while
// performing the (potentially slow) disk Load(), so two worker threads racing to cache the SAME
// not-yet-loaded image could both pass the "is it empty" check and both call Load() on the same
// DepthData. A single global mutex around every UseImage() call would close that race but
// measurably slows the phase down: most calls are cheap cache-hits needing no extra locking, and
// serializing them just adds scheduler overhead across many threads. Reusing each DepthData's own
// CriticalSection (unused in this phase now that IncRef/DecRef is gone) as a PER-IMAGE lock gives
// the same correctness -- only two threads racing to load the SAME still-empty image ever
// contend -- with no false contention between threads touching different images.
static DMapCache* g_pAdjustDMapCache(NULL);

// AdjustConfidence's multi-view confirmation loop projects every reference pixel into every selected
// neighbor depth-map using a FIXED pair of cameras (ref, neighbor) -- only the per-pixel depth
// changes. Precomputing the composed single-precision linear map below ONCE PER NEIGHBOR (not per
// pixel) turns each projection into a single 3x3 float matrix-vector product. With u the reference
// pixel (c,r) at depth d in the reference's own form -- (c*d,r*d,d) for a pinhole reference, its
// camera-frame point Ray(c,r)*d for a spherical one -- and Kn (Kr) the neighbor (reference) K of a
// pinhole camera or the identity for a spherical one (K's third row is always (0,0,1)):
//  camX = Rn*(Xworld-Cn), Xworld = Rr^T*Kr^-1*u+Cr  =>  q = Kn*camX = A*u + b
// q is the neighbor's homogeneous pixel (q.z its depth) for a pinhole neighbor and its camera-frame
// point (projected by its spherical model, |q| its depth) for a spherical one.
struct NeighborProj {
	Matrix3x3f A;    // Kn*Rn*Rr^T*Kr^-1 : ref u -> nbr q
	Point3f    b;    // Kn*Rn*(Cr-Cn)
	Matrix3x3f Rrel; // Rn*Rr^T : rotates a ref-camera-space normal directly into the nbr camera space
	Point3f    cn;   // Rr*(Cn-Cr) : nbr centre in the ref camera frame (triangulation angle, GATE 2)
	bool bSpherical; // the neighbor is equirectangular (its columns wrap)
	Spherical<float> sphere; // its model at the resolution of its maps, if spherical
	const DepthMap* depthMap = NULL;
	const ConfidenceMap* confMap = NULL;
	const NormalMap* normalMap = NULL;

	// compose the transforms of the pair in double precision; cameraN is the neighbor's camera at the
	// resolution of its maps
	void Init(const Camera& cameraRef, const Camera& cameraN) {
		const bool bSphericalN(cameraN.IsSpherical());
		const Matrix3x3 Rrel_(cameraN.R*cameraRef.R.t()); // ref-cam -> nbr-cam rotation
		const Matrix3x3 Kn(bSphericalN ? Matrix3x3::IDENTITY : cameraN.K);
		const Matrix3x3 invKr(cameraRef.IsSpherical() ? Matrix3x3::IDENTITY : cameraRef.GetInvK());
		A = Matrix3x3f(Kn*Rrel_*invKr);
		b = Point3f(Kn*cameraN.R*(cameraRef.C-cameraN.C));
		Rrel = Matrix3x3f(Rrel_);
		cn = Point3f(cameraRef.R*(cameraN.C-cameraRef.C));
		bSpherical = bSphericalN;
		sphere = bSphericalN ? cameraN.Model<Spherical<float>>() : Spherical<float>{};
	}
	// the neighbor pixel and depth of q (A*u + b); false if q is behind a pinhole neighbor
	bool Project(const Point3f& q, float& px, float& py, float& depth) const {
		if (!bSpherical) {
			if (q.z <= 0)
				return false;
			px = q.x/q.z; py = q.y/q.z;
			depth = q.z;
			return true;
		}
		depth = norm(q);
		if (depth <= 0)
			return false;
		Eigen::Vector2f x;
		sphere.ProjectFast(q, x);
		px = x.x(); py = x.y();
		return true;
	}
	// the neighbor-map pixel nearest to (px,py), the columns of a spherical neighbor wrapping;
	// false if outside the map
	bool NearestPixel(float px, float py, ImageRef& x) const {
		x = ImageRef(ROUND2INT(px), ROUND2INT(py));
		if (bSpherical)
			x.x = WrapColumn(x.x, depthMap->cols);
		return depthMap->isInside(x);
	}
};

// forward decl -- shared tail of both AdjustConfidence overloads below, defined after them
static bool AdjustConfidenceSweep(DepthMapsData& depthMapsData, DepthData& depthDataRef,
	CLISTDEF0(NeighborProj)& neighborProjs, size_t nRequestedNeighbors, bool bDeferSwap);

// validity-aware bilinear neighbor-depth sample used by AdjustConfidenceSweep's soft gates in
// place of a nearest-neighbor ROUND2INT lookup; the columns of an equirectangular map wrap (bWrapCols).
// Returns false (caller falls back to the nearest sample) when any of the 4 taps is
// outside the map / invalid, OR when the 4 taps are not mutually depth-similar -- i.e. NEVER
// interpolates across a depth discontinuity (a foreground/background edge), which would otherwise
// synthesize a fictitious in-between depth at exactly the pixels where soft gating matters most.
static inline bool SampleDepthBilinear(const DepthMap& dm, float px, float py,
                                       float thDepthDiff, Depth& d, bool bWrapCols=false) {
	const int x0=FLOOR2INT(px), y0=FLOOR2INT(py);
	if (y0 < 0 || y0+1 >= dm.height()) return false;
	int c0(x0), c1(x0+1);
	if (bWrapCols) {
		c0 = WrapColumn(c0, dm.width());
		c1 = WrapColumn(c1, dm.width());
	} else if (c0 < 0 || c1 >= dm.width()) return false;
	const Depth d00=dm(y0,c0), d01=dm(y0,c1), d10=dm(y0+1,c0), d11=dm(y0+1,c1);
	if (d00<=0 || d01<=0 || d10<=0 || d11<=0) return false;   // caller falls back to nearest
	const Depth dmin(MINF(MINF(d00,d01),MINF(d10,d11))), dmax(MAXF(MAXF(d00,d01),MAXF(d10,d11)));
	if (!IsDepthSimilar(dmin, dmax, thDepthDiff)) return false; // never interpolate across an edge
	const float wx=px-(float)x0, wy=py-(float)y0;
	d = (d00*(1.f-wx)+d01*wx)*(1.f-wy) + (d10*(1.f-wx)+d11*wx)*wy;
	return true;
}

bool DepthMapsData::AdjustConfidence(DepthData& depthDataRef, const IIndexArr& idxNeighbors)
{
	ASSERT(depthDataRef.IsValid() && !depthDataRef.IsEmpty() && !idxNeighbors.empty());
	// cross-process double-adjust guard: the dmap this confidence was loaded from already carries
	// the CONF_ADJUSTED flag (e.g. a previous DensifyPointCloud run recalibrated it during its
	// last geometric-consistency iteration) -- recalibrating again would compound the
	// posterior/gate/floor formula on its own output, so warn and leave the file untouched
	if (depthDataRef.bConfAdjusted) {
		VERBOSE("warning: view %u confidence is already recalibrated (dmap CONF_ADJUSTED flag), skipping the standalone adjust", depthDataRef.GetView().GetID());
		return false;
	}
	const DepthData::ViewData& viewRef = depthDataRef.GetView();

	// precompute the fused single-precision ref->neighbor projection for every valid
	// neighbor once per reference map (see NeighborProj); the double-precision composition (K/R/C)
	// happens here only, O(neighbors), not O(pixels x neighbors); neighbor data comes from the
	// shared arrDepthData[] (this is the standalone --postprocess-dmaps 8 phase's phase-lifetime
	// DMapCache -- see AdjustConfidenceSweep below for why that forces the deferred confMapAdjusted
	// swap instead of writing confMap directly)
	CLISTDEF0(NeighborProj) neighborProjs(0, idxNeighbors.size());
	for (IIndex idxN: idxNeighbors) {
		const DepthData& depthDataN = arrDepthData[idxN];
		if (depthDataN.IsEmpty())
			continue;
		const DepthData::ViewData& viewN = depthDataN.GetView();
		NeighborProj& np = neighborProjs.AddEmpty();
		np.Init(viewRef.camera, viewN.camera);
		np.depthMap = &depthDataN.depthMap;
		np.confMap = &depthDataN.confMap;
		np.normalMap = &depthDataN.normalMap;
	}
	return AdjustConfidenceSweep(*this, depthDataRef, neighborProjs, idxNeighbors.size(), /*bDeferSwap=*/true);
} // AdjustConfidence
/*----------------------------------------------------------------*/

// integrated fusion-faithful confidence -- epilogue of the LAST geometric-consistency
// iteration (see the EVT_SAVEDEPTHMAP call site in DenseReconstructionEstimate), reusing THIS
// reference's own depthDataRef.images[] (index 0 is the reference itself, skipped below) instead of
// indexing the shared arrDepthData[] the standalone overload above uses. Each neighbor ViewData's
// normalMap/confMap was populated by InitViews ONLY when loadDepthMaps==2 (last geometric-
// consistency iteration, see InitViews and its call site) -- the
// SAME disk read already needed for this iteration's geometric-consistency depth scoring, just
// decoding a few more fields from it, so this costs no extra neighbor load. A neighbor whose
// depth-map failed to load this iteration (view.depthMap empty) is skipped, exactly like an
// IsEmpty() neighbor is skipped in the standalone overload.
//
// cameraDepthMap (not camera) is used for each neighbor's pose: camera is the (possibly rescaled)
// photometric-matching camera, while cameraDepthMap is the pose at the RESOLUTION the neighbor's
// depth/normal/conf arrays were actually loaded at (see ViewData::Init, which builds the
// geometric-consistency Tl/Tm/Tr/Tn transforms from cameraDepthMap for exactly this reason).
bool DepthMapsData::AdjustConfidence(DepthData& depthDataRef)
{
	ASSERT(depthDataRef.IsValid() && !depthDataRef.IsEmpty());
	const DepthData::ViewData& viewRef = depthDataRef.GetView();

	CLISTDEF0(NeighborProj) neighborProjs(0, depthDataRef.images.empty() ? 0 : depthDataRef.images.size()-1);
	for (IIndex i=1; i<depthDataRef.images.size(); ++i) {
		const DepthData::ViewData& viewN = depthDataRef.images[i];
		if (viewN.depthMap.empty())
			continue; // this neighbor's depth failed to load this iteration (see InitViews)
		NeighborProj& np = neighborProjs.AddEmpty();
		np.Init(viewRef.camera, viewN.cameraDepthMap);
		np.depthMap = &viewN.depthMap;
		np.confMap = &viewN.confMap;
		np.normalMap = &viewN.normalMap;
	}
	// bDeferSwap=false: neighbor data above is a private, disk-snapshotted copy loaded just for
	// this reference's own iteration -- never the shared, live arrDepthData[] state another
	// concurrently-estimating view could be reading -- so confMap can be written immediately
	return AdjustConfidenceSweep(*this, depthDataRef, neighborProjs, neighborProjs.size(), /*bDeferSwap=*/false);
} // AdjustConfidence (integrated)
/*----------------------------------------------------------------*/

#if defined(_USE_CUDA) || defined(_USE_METAL)
// Build the per-neighbor fused projection transforms + host map pointers consumed by the GPU
// confidence launchers, from this reference's private depthDataRef.images[] (the raw
// previous-iteration snapshots loaded by InitViews' loadDepthMaps==2 -- the raw-neighbor-conf
// invariant). Returns false when any neighbor map is non-contiguous (the launchers index them as
// flat row-major buffers); neighbors whose depth failed to load are skipped, matching the CPU.
static bool BuildConfNeighborHosts(const DepthData& depthDataRef, std::vector<ConfNeighborHost>& hn)
{
	const DepthData::ViewData& viewRef = depthDataRef.GetView();
	hn.clear();
	hn.reserve(depthDataRef.images.empty() ? 0 : depthDataRef.images.size()-1);
	for (IIndex i=1; i<depthDataRef.images.size(); ++i) {
		const DepthData::ViewData& viewN = depthDataRef.images[i];
		if (viewN.depthMap.empty())
			continue; // this neighbor's depth failed to load this iteration (see InitViews)
		if (!viewN.depthMap.isContinuous() ||
			(!viewN.confMap.empty() && !viewN.confMap.isContinuous()) ||
			(!viewN.normalMap.empty() && !viewN.normalMap.isContinuous()))
			return false;
		NeighborProj np;
		np.Init(viewRef.camera, viewN.cameraDepthMap);
		ConfNeighborHost d;
		for (int r=0;r<3;++r) for (int c=0;c<3;++c) { d.A[r*3+c]=np.A(r,c); d.Rrel[r*3+c]=np.Rrel(r,c); }
		d.b[0]=np.b.x; d.b[1]=np.b.y; d.b[2]=np.b.z;
		d.cn[0]=np.cn.x; d.cn[1]=np.cn.y; d.cn[2]=np.cn.z;
		d.K[0]=np.sphere.fx; d.K[1]=np.sphere.fy; d.K[2]=np.sphere.cx; d.K[3]=np.sphere.cy;
		d.spherical = np.bSpherical ? 1 : 0;
		// the kernels project into a spherical neighbor through K, the angular camera of its map
		ASSERT(!np.bSpherical || (ISEQUAL(viewN.cameraDepthMap.K(0,0)*REAL(TWO_PI), REAL(viewN.depthMap.cols)) && ISEQUAL(viewN.cameraDepthMap.K(1,1)*REAL(PI), REAL(viewN.depthMap.rows))));
		d.depth = viewN.depthMap.ptr<float>();
		d.conf = viewN.confMap.empty() ? NULL : viewN.confMap.ptr<float>();
		d.normal = viewN.normalMap.empty() ? NULL : viewN.normalMap.ptr<float>();
		d.width = viewN.depthMap.cols; d.height = viewN.depthMap.rows;
		d.srcImage = (int)i;
		d.texDepth = 0;
		hn.push_back(d);
	}
	return true;
}

// the GPU confidence request of a reference: its neighbors (BuildConfNeighborHosts), its intrinsics
// and the parameter snapshot of the CPU sweep; false if a neighbor map is not contiguous
static bool MakeConfAdjustRequest(const DepthData& depthDataRef, ConfAdjustRequest& request)
{
	if (!BuildConfNeighborHosts(depthDataRef, request.neighbors))
		return false;
	const DepthData::ViewData& viewRef = depthDataRef.GetView();
	const Matrix3x3f Kf(viewRef.camera.K);
	request.fx = Kf(0,0); request.fy = Kf(1,1);
	request.cx = Kf(0,2); request.cy = Kf(1,2);
	request.spherical = viewRef.IsSpherical();
	request.params = MakeConfRefineParams();
	return true;
}
#endif // _USE_CUDA || _USE_METAL

// GPU counterpart of the integrated AdjustConfidence(DepthData&) above -- the SAME neighbor
// build (this reference's private depthDataRef.images[] loaded by InitViews' loadDepthMaps==2), but
// the per-pixel intra-map prior + one-hop confirmation sweep run on the estimating GPU (CUDA:
// ConfidenceCUDA.cu's RunConfidenceCUDA, Metal: ConfidenceMetal.metal) instead of the CPU
// AdjustConfidenceSweep. The neighbor depth/normal/conf are already resident in host memory from
// this iteration's geometric-consistency scoring, so this costs no extra disk read; the launcher
// uploads them, runs the two kernels, and returns the recalibrated confidence, written to
// depthDataRef.confMap in place (private copies -> no deferred swap). Returns false on any GPU error
// (contiguity/allocation/launch) so the caller falls back to the CPU sweep.
// NOTE: this is the standalone/epilogue variant that re-uploads the reference maps; the fused
// in-estimation variant (resident-buffer reuse) lives in the GPU PatchMatch's EstimateDepthMap.
bool DepthMapsData::AdjustConfidenceGPU(DepthData& depthDataRef)
{
	ASSERT(HasGPUConfidence());
	ASSERT(depthDataRef.IsValid() && !depthDataRef.IsEmpty());
	#if defined(_USE_CUDA) || defined(_USE_METAL)
	const DepthMap& depthMapRef = depthDataRef.depthMap;
	const NormalMap& normalMapRef = depthDataRef.normalMap;
	const ConfidenceMap& confMapRef = depthDataRef.confMap;
	const int W(depthMapRef.cols), H(depthMapRef.rows);
	if (W <= 0 || H <= 0 || confMapRef.size() != depthMapRef.size())
		return false;
	// the launchers index maps as contiguous row-major float buffers; bail to the CPU sweep otherwise
	if (!depthMapRef.isContinuous() || !confMapRef.isContinuous() ||
		(!normalMapRef.empty() && !normalMapRef.isContinuous()))
		return false;
	ConfAdjustRequest request;
	if (!MakeConfAdjustRequest(depthDataRef, request))
		return false;
	if (request.spherical) {
		request.refTrig.resize(W + H);
		ComputeSphericalTrig(depthDataRef.GetView().camera.Model<Spherical<double>>(), depthMapRef.size(), request.refTrig.data(), request.refTrig.data() + W);
	}
	#ifdef _USE_CUDA
	if (!pmCUDAPool.empty()) {
		ConfidenceMap newConfMap(depthMapRef.size());
		if (!MVS::CUDA::RunConfidenceCUDA(W, H,
				depthMapRef.ptr<float>(), normalMapRef.empty() ? NULL : normalMapRef.ptr<float>(), confMapRef.ptr<float>(),
				request.fx, request.fy, request.cx, request.cy, request.refTrig.empty() ? NULL : request.refTrig.front().data(),
				request.neighbors.data(), (int)request.neighbors.size(), request.params,
				newConfMap.ptr<float>()))
			return false;
		depthDataRef.confMap = std::move(newConfMap);
		return true;
	}
	#endif
	#ifdef _USE_METAL
	// any instance of the pool: the kernels share nothing with the estimations it runs meanwhile
	if (!pmMetalPool.empty())
		return pmMetalPool.front()->AdjustConfidence(depthDataRef, request);
	#endif
	#endif // _USE_CUDA || _USE_METAL
	return false;
} // AdjustConfidenceGPU
/*----------------------------------------------------------------*/

// core confidence-recalibration sweep shared by both AdjustConfidence overloads above (the standalone
// postprocess phase and the integrated last-geometric-iteration epilogue); identical
// math either way -- the callers differ only in how neighborProjs is built (see above) and in
// bDeferSwap:
// - bDeferSwap=true (standalone): neighbor confMaps read by neighborProjs are the LIVE, shared
//   arrDepthData[] confMap of other references, which other concurrently-adjusting references may
//   still be reading as one of THEIR neighbors -- so the recalibrated map is parked in
//   confMapAdjusted and only swapped into confMap by the EVT_ADJUSTDEPTHMAP handler once the
//   whole-phase semaphore barrier confirms every reference has finished reading (see
//   DenseReconstructionFilter)
// - bDeferSwap=false (integrated): neighbor data is a private, disk-snapshotted copy loaded just
//   for this reference's own geometric-consistency iteration -- it is never the shared, live
//   arrDepthData[] state another concurrently-estimating view could be reading, so there is
//   nothing to protect against and the recalibrated map is written into confMap immediately
static bool AdjustConfidenceSweep(DepthMapsData& depthMapsData, DepthData& depthDataRef,
	CLISTDEF0(NeighborProj)& neighborProjs, size_t nRequestedNeighbors, bool bDeferSwap)
{
	TD_TIMER_STARTD();

	ASSERT(depthDataRef.IsValid() && !depthDataRef.IsEmpty());
	ASSERT(depthDataRef.confMap.size() == depthDataRef.depthMap.size());
	const DepthData::ViewData& imageRef = depthDataRef.GetView();
	const DepthMap& depthMapRef = depthDataRef.depthMap;
	const NormalMap& normalMapRef = depthDataRef.normalMap;
	const ConfidenceMap& confMapRef = depthDataRef.confMap;
	const bool bHasRefNormal(!normalMapRef.empty());

	// the parameter snapshot the CUDA kernel receives, and the same gate/posterior helpers, so CPU and
	// GPU evaluate the identical closed form; the confirmation tolerances are the calibrated
	// ConfRefine constants (see CONFIRM_DEPTH), NOT fusion's clustering thresholds
	const ConfRefine::Params crp(MakeConfRefineParams());
	const float minConfidence(crp.minConfidence), epsConf(crp.epsConf), violMargin(crp.violMargin);
	const Depth thDepth(crp.thDepth);
	// the reference camera model: a pinhole reference feeds the fused transforms its pixels in the
	// homogeneous form (c*d,r*d,d), a spherical one its camera-frame points Ray(c,r)*d, the rays built
	// from the sines and cosines of the longitude of every column and of the elevation of every row
	const bool bSphericalRef(imageRef.IsSpherical());
	const Matrix3x3f Kref(imageRef.camera.K);
	const float invFx(1.f/Kref(0,0)), invFy(1.f/Kref(1,1)), cx(Kref(0,2)), cy(Kref(1,2));
	std::vector<Eigen::Vector2f> refTrig;
	if (bSphericalRef) {
		refTrig.resize(depthMapRef.cols + depthMapRef.rows);
		ComputeSphericalTrig(imageRef.camera.Model<Spherical<double>>(), depthMapRef.size(), refTrig.data(), refTrig.data() + depthMapRef.cols);
	}
	// the reference camera-frame point of pixel (c,r) at the given depth
	const auto RefPoint = [&](int c, int r, Depth depth) -> Point3f {
		if (!bSphericalRef)
			return Point3f(((float)c-cx)*invFx*depth, ((float)r-cy)*invFy*depth, depth);
		const Eigen::Vector2f& lon(refTrig[c]);
		const Eigen::Vector2f& el(refTrig[depthMapRef.cols + r]);
		const Eigen::Vector3f ray(Spherical<float>::Ray(lon.x(), lon.y(), el.x(), el.y()));
		return Point3f(ray.x()*depth, ray.y()*depth, ray.z()*depth);
	};

	// intra-map geometric prior (once per map); bParallel=false -- this call runs inside one of
	// nMaxThreads already-parallel pool-worker threads (see GetIntraMapPrior's declaration comment)
	const ConfidenceMap& priorMap = depthMapsData.GetIntraMapPrior(depthDataRef, false);

	ConfidenceMap newConfMap(depthMapRef.size());

	// one-hop multi-view confirmation, swept NEIGHBOR-OUTER / pixel-inner: the sweep is memory-
	// latency-bound (per confirmation it randomly samples the neighbor's depth/conf/normal maps),
	// so visiting one neighbor at a time keeps a single neighbor's maps hot in cache and lets the
	// smooth ref->neighbor warp drive the hardware prefetcher, instead of interleaving up to 8
	// neighbor working sets per pixel. Per pixel the neighbors are still accumulated in the exact
	// neighborProjs order (pass k adds neighbor k for every pixel), so K and the float Pconf sum
	// are BIT-IDENTICAL to the pixel-outer/neighbor-inner order.
	// K is a FRACTIONAL confirmation weight: each neighbor contributes the product of its continuous
	// gate weights rather than a hard 0/1 vote.
	ConfidenceMap countMap(depthMapRef.size());
	countMap.memset(0);
	ConfidenceMap pconfMap(depthMapRef.size());
	pconfMap.memset(0);
	// per-pixel free-space-violation count V, accumulated the same neighbor-outer/pixel-inner
	// way as countMap/pconfMap above (so it stays bit-identical regardless of neighbor visiting order)
	TImage<uint16_t> violMap(depthMapRef.size());
	violMap.memset(0);
	// per-row projection buffers shared by every neighbor pass (see stage A below)
	std::vector<int> xRow, yRow;
	std::vector<float> zRow;
	for (const NeighborProj& np: neighborProjs) {
		const bool bNormalGate(bHasRefNormal && !np.normalMap->empty());
		const bool bHasConf(!np.confMap->empty());
		const DepthMap& depthMapN(*np.depthMap);
		// unpack the fused transforms into scalar locals: the generic cv::Matx operator* spills
		// temporaries to the stack in this hot loop, while plain float locals stay enregistered;
		// the accumulation order below matches cv::Matx (left-to-right dot product) so the
		// results are bit-identical
		const float A00(np.A(0,0)), A01(np.A(0,1)), A02(np.A(0,2));
		const float A10(np.A(1,0)), A11(np.A(1,1)), A12(np.A(1,2));
		const float A20(np.A(2,0)), A21(np.A(2,1)), A22(np.A(2,2));
		const float b0(np.b.x), b1(np.b.y), b2(np.b.z);
		// the gates of reference pixel (r,c) projected into this neighbor: x its nearest neighbor-map
		// pixel, qz its depth there, (px,py) its continuous neighbor pixel and pX its point in the
		// reference camera frame if the projection already built it (a spherical reference), else NULL:
		// RefPoint then builds it once the depth gate passed.
		// The confirmation gates G1/G2/G3 are continuous weights wD/wR/wN in [0,1] (wR: the vote's
		// triangulation-angle independence); their product w
		// contributes a FRACTIONAL confirmation (K += w) and a w-weighted confidence (Pconf += w*cN).
		// Free-space-violation bookkeeping stays HARD and is evaluated on the nearest sample: V counts
		// discrete violating views, so softening it would blur the occluded/violating distinction.
		const auto Confirm = [&](int r, int c, const ImageRef& x, float qz, float px, float py, const Point3f* pX) {
			ASSERT(qz > 0 && depthMapN.isInside(x));
			const Depth dNNearest(depthMapN(x));
			if (dNNearest <= 0)
				return;
			// free-space-violation test, on the nearest sample: the neighbor's own measured depth
			// lies on the SAME ray as our point, so dN well BEHIND our depth (past the margin) means
			// its ray passes THROUGH us to a real surface further away -- negative evidence. dN much
			// CLOSER only means we are occluded in that view, which is neutral.
			const bool gDepthNearest(IsDepthSimilar(dNNearest, (Depth)qz, thDepth));
			if (!gDepthNearest && dNNearest > qz*(1.f + violMargin*thDepth))
				++violMap(r,c);
			// bilinear (edge-aware) neighbor-depth sample at the continuous projected location
			Depth dN;
			if (!SampleDepthBilinear(depthMapN, px, py, thDepth, dN, np.bSpherical))
				dN = dNNearest; // straddles a depth edge, or out of bounds: fall back to nearest
			// GATE 1: Gaussian depth agreement, same relative-depth convention as IsDepthSimilar;
			// every other weight is <= 1, so a negligible wD already decides the vote
			const float wD(ConfRefine::SoftDepthW(qz, (float)dN, thDepth));
			if (wD <= 0.05f)
				return;
			// GATE 2: independence of the confirmation, from the triangulation angle at the point
			const Point3f X(pX ? *pX : RefPoint(c, r, depthMapRef(r,c)));
			const float wR(ConfRefine::AngleW(X.x, X.y, X.z, np.cn.x, np.cn.y, np.cn.z));
			// GATE 3: normal agreement cosine; neutral (1) when no normal maps are available
			float wN(1.f);
			if (bNormalGate) {
				const Point3f nRefN(np.Rrel*normalMapRef(r,c));
				wN = MAXF(0.f, nRefN.dot((*np.normalMap)(x)));
			}
			// GATE 4: smoothstep(cN; minConfidence-epsConf, minConfidence+epsConf). Folding wC into w
			// makes a low-confidence neighbor down-weight BOTH K and Pconf, so a geometrically-strong
			// but low-confidence neighbor cannot push K>=1 and trip the anti-cascade floor, which is
			// reserved for genuinely min-confidence-passing pixels. cN==1 when no conf map => wC==1.
			const float cN(bHasConf ? (*np.confMap)(x) : 1.f);
			const float w(wD*wR*wN*ConfRefine::SoftConfW(cN, minConfidence, epsConf));
			if (w <= 0.05f)
				return; // negligible joint agreement: does not contribute
			countMap(r,c) += w;
			pconfMap(r,c) += w*cN;
		};
		if (bSphericalRef || np.bSpherical) {
			// a spherical camera in the pair: each pixel projected through the camera models
			for (int r=0; r<depthMapRef.rows; ++r) {
				const Depth* const rowD(depthMapRef.ptr<const Depth>(r));
				for (int c=0; c<depthMapRef.cols; ++c) {
					const Depth depthRef(rowD[c]);
					if (depthRef <= 0)
						continue;
					const Point3f u(bSphericalRef ? RefPoint(c, r, depthRef) : Point3f((float)c*depthRef, (float)r*depthRef, depthRef));
					Point3f q(np.A*u);
					q += np.b;
					float px, py, qz;
					ImageRef x;
					if (np.Project(q, px, py, qz) && np.NearestPixel(px, py, x))
						Confirm(r, c, x, qz, px, py, bSphericalRef ? &u : NULL);
				}
			}
			continue;
		}
		// two pinhole cameras: the sweep is bound by the projection stage (transform+divide+round+bounds, executed for
		// EVERY pixel x neighbor candidate, hits and misses alike -- measured at ~80% of the sweep):
		// stage A projects a WHOLE ROW into flat buffers, 4 columns per iteration with SSE where
		// available (the ops are IEEE-identical per lane and in the same order as the scalar code,
		// and ROUND2INT(float) == (int)floor(x+.5f) is reproduced exactly by FloorToInt, so the
		// buffered results are bit-identical to the scalar path), prefetching the neighbor-depth
		// (and normal) cache lines of surviving lanes; stage B then walks the row applying the
		// gates. zRow[c] <= 0 marks "skip column c" (invalid depth / behind camera / outside map).
		const int cols(depthMapRef.cols);
		xRow.resize(cols); yRow.resize(cols); zRow.resize(cols);
		for (int r=0; r<depthMapRef.rows; ++r) {
			const float rd((float)r);
			const Depth* const rowD(depthMapRef.ptr<const Depth>(r));
			// ---- stage A: project the row ----
			const auto Project = [&](int c) { // scalar fallback/tail
				float& z(zRow[c]);
				const Depth depthRef(rowD[c]);
				if (depthRef <= 0) {
					z = 0;
					return;
				}
				// ref pixel in homogeneous (u*d,v*d,d) form
				const float ud((float)c*depthRef), vd(rd*depthRef);
				const float qz(A20*ud + A21*vd + A22*depthRef + b2);
				if (qz <= 0) {
					z = 0; // point behind the neighbor camera (guard before homogeneous divide)
					return;
				}
				const float qx(A00*ud + A01*vd + A02*depthRef + b0);
				const float qy(A10*ud + A11*vd + A12*depthRef + b1);
				const ImageRef x(ROUND2INT(qx/qz), ROUND2INT(qy/qz));
				if (!depthMapN.isInside(x)) {
					z = 0;
					return;
				}
				#ifdef _USE_SSE
				_mm_prefetch((const char*)&depthMapN(x), _MM_HINT_T0);
				if (bNormalGate)
					_mm_prefetch((const char*)&(*np.normalMap)(x), _MM_HINT_T0);
				#endif
				xRow[c] = x.x; yRow[c] = x.y;
				z = qz;
			};
			int c = 0;
			#ifdef _USE_SSE
			{
			const __m128 vZero(_mm_setzero_ps()), vHalf(_mm_set1_ps(.5f)), vRd(_mm_set1_ps(rd));
			const __m128 vA00(_mm_set1_ps(A00)), vA01(_mm_set1_ps(A01)), vA02(_mm_set1_ps(A02)), vB0(_mm_set1_ps(b0));
			const __m128 vA10(_mm_set1_ps(A10)), vA11(_mm_set1_ps(A11)), vA12(_mm_set1_ps(A12)), vB1(_mm_set1_ps(b1));
			const __m128 vA20(_mm_set1_ps(A20)), vA21(_mm_set1_ps(A21)), vA22(_mm_set1_ps(A22)), vB2(_mm_set1_ps(b2));
			const __m128i vNegOne(_mm_set1_epi32(-1));
			const __m128i vW(_mm_set1_epi32(depthMapN.cols)), vH(_mm_set1_epi32(depthMapN.rows));
			const __m128 vRamp(_mm_setr_ps(0.f, 1.f, 2.f, 3.f));
			// ROUND2INT(float) == (int)floor(x+.5f), computed with SSE2 only (the baseline the
			// generic _USE_SSE guarantees): truncate toward zero, then subtract 1 on the lanes
			// where truncation rounded UP (negative fractional values) -- exact floor for every
			// in-range value, bit-identical to the scalar path
			const auto FloorToInt = [](const __m128 v) -> __m128i {
				const __m128i ti(_mm_cvttps_epi32(v));
				return _mm_add_epi32(ti, _mm_castps_si128(_mm_cmpgt_ps(_mm_cvtepi32_ps(ti), v)));
			};
			for (; c+4<=cols; c+=4) {
				const __m128 d4(_mm_loadu_ps(rowD+c));
				// (float)(c+k) computed as (float)c + k: exact for any image-sized c
				const __m128 c4(_mm_add_ps(_mm_set1_ps((float)c), vRamp));
				const __m128 ud(_mm_mul_ps(c4, d4)), vd(_mm_mul_ps(vRd, d4));
				// same evaluation tree as the scalar path: ((A*ud + A*vd) + A*d) + b
				const __m128 qz4(_mm_add_ps(_mm_add_ps(_mm_add_ps(_mm_mul_ps(vA20, ud), _mm_mul_ps(vA21, vd)), _mm_mul_ps(vA22, d4)), vB2));
				const __m128 qx4(_mm_add_ps(_mm_add_ps(_mm_add_ps(_mm_mul_ps(vA00, ud), _mm_mul_ps(vA01, vd)), _mm_mul_ps(vA02, d4)), vB0));
				const __m128 qy4(_mm_add_ps(_mm_add_ps(_mm_add_ps(_mm_mul_ps(vA10, ud), _mm_mul_ps(vA11, vd)), _mm_mul_ps(vA12, d4)), vB1));
				// garbage lanes (d<=0/qz<=0) produce harmless garbage ints (cvtt of NaN/Inf ->
				// INT_MIN) that the bounds test rejects
				const __m128i xi(FloorToInt(_mm_add_ps(_mm_div_ps(qx4, qz4), vHalf)));
				const __m128i yi(FloorToInt(_mm_add_ps(_mm_div_ps(qy4, qz4), vHalf)));
				const __m128i inX(_mm_and_si128(_mm_cmpgt_epi32(xi, vNegOne), _mm_cmpgt_epi32(vW, xi)));
				const __m128i inY(_mm_and_si128(_mm_cmpgt_epi32(yi, vNegOne), _mm_cmpgt_epi32(vH, yi)));
				const __m128 okF(_mm_and_ps(_mm_cmpgt_ps(d4, vZero), _mm_cmpgt_ps(qz4, vZero)));
				const __m128i ok(_mm_and_si128(_mm_castps_si128(okF), _mm_and_si128(inX, inY)));
				_mm_storeu_si128((__m128i*)&xRow[c], xi);
				_mm_storeu_si128((__m128i*)&yRow[c], yi);
				// masked-out lanes store +0.0 == the "skip" sentinel
				_mm_storeu_ps(&zRow[c], _mm_and_ps(qz4, _mm_castsi128_ps(ok)));
				const int m(_mm_movemask_ps(_mm_castsi128_ps(ok)));
				for (int k=0; k<4; ++k) { // prefetch the neighbor-map lines of surviving lanes
					if ((m&(1<<k)) == 0)
						continue;
					const ImageRef x(xRow[c+k], yRow[c+k]);
					_mm_prefetch((const char*)&depthMapN(x), _MM_HINT_T0);
					if (bNormalGate)
						_mm_prefetch((const char*)&(*np.normalMap)(x), _MM_HINT_T0);
				}
			}
			}
			#endif
			for (; c<cols; ++c)
				Project(c);
			// ---- stage B: gates ----
			for (int c=0; c<cols; ++c) {
				const float qz(zRow[c]);
				if (qz <= 0)
					continue; // invalid ref depth / behind camera / outside neighbor map
				// recompute the continuous (px,py) here -- stage A only kept the rounded xRow/yRow
				const Depth depthRef(rowD[c]);
				const float ud((float)c*depthRef), vd(rd*depthRef);
				const float qx(A00*ud + A01*vd + A02*depthRef + b0);
				const float qy(A10*ud + A11*vd + A12*depthRef + b1);
				Confirm(r, c, ImageRef(xRow[c], yRow[c]), qz, qx/qz, qy/qz, NULL);
			}
		}
	}
	#if TD_VERBOSE != TD_VERBOSE_OFF
	unsigned nProcessed(0), nDiscarded(0);
	#endif
	for (int r=0; r<depthMapRef.rows; ++r) {
		for (int c=0; c<depthMapRef.cols; ++c) {
			const Depth depthRef(depthMapRef(r,c));
			if (depthRef <= 0) {
				newConfMap(r,c) = 0;
				continue;
			}
			#if TD_VERBOSE != TD_VERBOSE_OFF
			++nProcessed;
			#endif
			const float confPhoto(confMapRef(r,c));
			const float pGeo(priorMap(r,c));
			const float Kf(countMap(r,c));
			const float Pconf(pconfMap(r,c));
			const unsigned V(violMap(r,c));
			// map (prior, confirmation weight, photometric conf) to a calibrated [0,1] confidence with no
			// hard cliff -- the gate (soft nMinViews), Beta posterior mean with FSV dilution, photometric
			// floor, and anti-cascade floor all live in ConfRefine::Posterior (shared with the GPU kernel)
			const float conf(ConfRefine::Posterior(confPhoto, pGeo, Kf, Pconf, (float)V, crp));
			newConfMap(r,c) = conf;
			#if TD_VERBOSE != TD_VERBOSE_OFF
			if (conf < minConfidence)
				++nDiscarded;
			#endif
		}
	}
	if (bDeferSwap) {
		// store the recalibrated confidence-map in memory; the EVT_ADJUSTDEPTHMAP handler swaps it
		// into confMap only after every reference using this image as a neighbor has finished
		// reading the PRE-adjustment confMap (guaranteed by the data.sem barrier -- see
		// DenseReconstructionFilter)
		depthDataRef.confMapAdjusted = std::move(newConfMap);
	} else {
		// integrated path: no concurrent reader of this reference's PRE-adjustment confMap to
		// protect (see the bDeferSwap comment above AdjustConfidenceSweep) -- swap in directly
		depthDataRef.confMap = std::move(newConfMap);
	}

	DEBUG("Confidence-map %3u adjusted using %u other images: %u/%u depths below fusion confidence (%s)",
		imageRef.GetID(), (unsigned)nRequestedNeighbors, nDiscarded, nProcessed, TD_TIMER_GET_FMT().c_str());
	return true;
} // AdjustConfidenceSweep
/*----------------------------------------------------------------*/


// estimate normal-maps based on the depth-maps;
// loads and saves the depth-data from/to disk
void DepthMapsData::EstimateNormalMaps()
{
	#ifdef DENSE_USE_OPENMP
	bool bAbort(false);
	#pragma omp parallel for shared(bAbort)
	for (int64_t i=0; i<(int64_t)scene.images.size(); ++i) {
		#pragma omp flush (bAbort)
		if (bAbort)
			continue;
		const IIndex idxImage((IIndex)i);
	#else
	FOREACH(idxImage, scene.images) {
	#endif
		DepthData& depthData = arrDepthData[idxImage];
		if (!depthData.IsValid())
			continue;
		const String fileName(ComposeDepthFilePath(depthData.GetView().GetID(), "dmap"));
		const bool bEmpty(depthData.IsEmpty());
		if (bEmpty && !depthData.Load(fileName)) {
			depthData.Release(); // unreadable file: skipped here as it is by the fusion
			continue;
		}
		ASSERT(!depthData.IsEmpty());
		ASSERT(!scene.images[idxImage].neighbors.empty());
		if (depthData.normalMap.empty()) {
			EstimateNormalMap(depthData.GetView().camera, depthData.depthMap, depthData.normalMap);
			if (!depthData.Save(fileName)) {
				#ifdef DENSE_USE_OPENMP
				bAbort = true;
				#pragma omp flush (bAbort)
				continue;
				#else
				return;
				#endif
			}
		}
		if (bEmpty)
			depthData.Release();
	}
	#ifdef DENSE_USE_OPENMP
	if (bAbort)
		return;
	#endif
} // EstimateNormalMaps


// fuse all depth-maps by simply projecting them in a 3D point-cloud
// in the world coordinate space
void DepthMapsData::MergeDepthMaps(PointCloud& pointcloud, bool bEstimateColor, bool bEstimateNormal)
{
	TD_TIMER_STARTD();

	// estimate total number of 3D points that will be generated
	size_t nPointsEstimate(0);
	for (const DepthData& depthData: arrDepthData)
		if (depthData.IsValid())
			nPointsEstimate += (size_t)depthData.depthMap.size().area()*7/10;

	// fuse all depth-maps
	size_t nDepthMaps(0), nDepths(0);
	pointcloud.points.reserve(nPointsEstimate);
	pointcloud.pointViews.reserve(nPointsEstimate);
	if (bEstimateColor)
		pointcloud.colors.reserve(nPointsEstimate);
	if (bEstimateNormal)
		pointcloud.normals.reserve(nPointsEstimate);
	Util::Progress progress(_T("Merged depth-maps"), arrDepthData.size());
	GET_LOGCONSOLE().Pause();
	FOREACH(idxImage, arrDepthData) {
		TD_TIMER_STARTD();
		DepthData& depthData = arrDepthData[idxImage];
		ASSERT(depthData.GetView().GetLocalID(scene.images) == idxImage);
		if (!depthData.IsValid())
			continue;
		if (depthData.IncRef(ComposeDepthFilePath(depthData.GetView().GetID(), "dmap")) == 0)
			return;
		ASSERT(!depthData.IsEmpty());
		if (bEstimateNormal && depthData.normalMap.empty())
			EstimateNormalMaps();
		const DepthData::ViewData& image = depthData.GetView();
		// the colors come from the image of this depth-map only, so decode it here
		// and release it below instead of keeping every image of the scene resident
		Image& imageData = *image.pImageData;
		if (bEstimateColor && imageData.image.empty() &&
			!imageData.ReloadImageAtPreparedResolution(scene.platforms))
			DEBUG("warning: image %u could not be decoded; its points stay uncolored", imageData.ID);
		const size_t nNumPointsPrev(pointcloud.points.size());
		const Camera& camera(image.camera);
		for (int i=0; i<depthData.depthMap.rows; ++i) {
			for (int j=0; j<depthData.depthMap.cols; ++j) {
				// ignore invalid depth
				const ImageRef x(j,i);
				const Depth depth(depthData.depthMap(x));
				if (depth == 0)
					continue;
				ASSERT(ISINSIDE(depth, depthData.dMin, depthData.dMax));
				// create the corresponding 3D point
				pointcloud.points.emplace_back(camera.TransformPointI2W(Point2(Cast<float>(x)), depth));
				pointcloud.pointViews.emplace_back().push_back(idxImage);
				if (bEstimateColor)
					pointcloud.colors.emplace_back(imageData.image.empty() ?
						PointCloud::Color(Pixel8U::BLACK) : PointCloud::Color(imageData.image(x)));
				if (bEstimateNormal)
					depthData.GetNormal(x, pointcloud.normals.emplace_back());
				++nDepths;
			}
		}
		depthData.DecRef();
		if (bEstimateColor)
			imageData.ReleaseImage();
		++nDepthMaps;
		ASSERT(pointcloud.points.size() == pointcloud.pointViews.size());
		DEBUG_ULTIMATE("Depth-map for reference image %3u merged using %u depth-maps: %u new points (%s)",
			idxImage, depthData.images.size()-1, pointcloud.points.size()-nNumPointsPrev, TD_TIMER_GET_FMT().c_str());
		progress.display(idxImage+1);
	}
	GET_LOGCONSOLE().Play();
	progress.close();

	DEBUG_EXTRA("Depth-maps merged: %u depth-maps, %u depths, %u points (%d%%) (%s)",
		nDepthMaps, nDepths, pointcloud.points.size(), ROUND2INT(100.f*pointcloud.points.size()/nDepths), TD_TIMER_GET_FMT().c_str());
} // MergeDepthMaps
/*----------------------------------------------------------------*/


// bytes one point takes in the point-cloud's per-point arrays
size_t PointArraysBytes(const PointCloud& pointcloud)
{
	return sizeof(PointCloud::Point) + sizeof(PointCloud::ViewArr) + sizeof(PointCloud::WeightArr) +
		(pointcloud.normals.capacity() ? sizeof(PointCloud::Normal) : 0) +
		(pointcloud.colors.capacity() ? sizeof(PointCloud::Color) : 0);
}

// what the point-cloud may grow by while the next depth-map is fused: twice what the points the last
// one added occupy (array elements plus the heap blocks of their view and weight lists), plus the
// peak of the per-point arrays' reallocations that many points trigger: a cList grows by half per
// step and frees the old storage only once copied, so the peak is the last two buffers of the chain
size_t FusionMemoryReserve(const PointCloud& pointcloud, PointCloud::Index firstNewPoint)
{
	constexpr size_t heapBlock(16); // header of a small heap allocation
	const size_t numNew(pointcloud.points.size() - firstNewPoint);
	size_t added(numNew * (PointArraysBytes(pointcloud) + 2*heapBlock));
	for (PointCloud::Index i=firstNewPoint; i<pointcloud.points.size(); ++i)
		added += pointcloud.pointViews[i].size() * (sizeof(PointCloud::View) + sizeof(PointCloud::Weight));
	size_t reserve(2*added);
	const size_t capacity(pointcloud.points.capacity()), needed(pointcloud.points.size() + 2*numNew);
	if (needed > capacity) {
		size_t prevCapacity(capacity), newCapacity(capacity);
		while (newCapacity < needed) {
			prevCapacity = newCapacity;
			newCapacity += MAXF(newCapacity/2, (size_t)1);
		}
		// the current storage is already allocated, so only what the chain adds on top of it
		reserve += (newCapacity + prevCapacity - capacity) * PointArraysBytes(pointcloud);
	}
	return reserve;
} // FusionMemoryReserve

// decode the pixels of every image with a depth-map to fuse, for the steps that
// need all of them at once instead of the few a cache can hold; the images without
// one are never sampled, so decoding them would only exceed the budget the caller
// validated over exactly this set
bool LoadAllImages(ImageArr& images, const PlatformArr& platforms, const DepthDataArr& arrDepthData)
{
	ASSERT(images.size() == arrDepthData.size());
	bool bSuccess(true);
	#ifdef DENSE_USE_OPENMP
	#pragma omp parallel for shared(bSuccess)
	for (int_t ID=0; ID<(int_t)images.GetSize(); ++ID) {
		Image& imageData = images[(IIndex)ID];
		if (!arrDepthData[(IIndex)ID].IsValid())
			continue;
	#else
	FOREACH(idxImage, images) {
		Image& imageData = images[idxImage];
		if (!arrDepthData[idxImage].IsValid())
			continue;
	#endif
		if (imageData.IsValid() && imageData.image.empty() &&
			!imageData.ReloadImageAtPreparedResolution(platforms))
			bSuccess = false;
	}
	return bSuccess;
} // LoadAllImages

// the memory the fusion cache needs at once: the depth-map being fused and its neighbors
size_t FusionWorkingSet(const DepthDataArr& arrDepthData)
{
	size_t resolution(0);
	IIndex numDMaps(0);
	for (const DepthData& depthData: arrDepthData) {
		if (!depthData.IsValid())
			continue;
		resolution += (size_t)depthData.size.area();
		++numDMaps;
	}
	if (numDMaps == 0)
		return 0;
	return resolution / numDMaps * (MINF(OPTDENSE::nMaxViewsFuse, numDMaps) + 1) *
		(1/*depth*/ + 3/*normal*/ + 1/*confidence*/) * 4/*bytes*/;
}

// decide how the fused colors reach the image pixels, which the depth-map
// estimation no longer leaves resident:
// - when the pixels of every image fit next to the depth-maps the cache has to
//   hold anyway, decode them all once here and leave them resident, so a scene
//   that was never memory bound does not pay a decode every time a depth-map
//   re-enters the cache (whole images are re-read, and they are the largest
//   files in play);
// - otherwise hand the images to the cache, which loads and releases them
//   together with the depth-data, bounding what a scene with far more images
//   than fit can use.
// Returns the images for the cache to manage, or NULL once they are resident.
ImageArr* PrepareFusionImages(const DepthDataArr& arrDepthData, ImageArr& images, const PlatformArr& platforms, size_t cacheMemory, size_t workingSet)
{
	size_t allColors(0);
	FOREACH(idxImage, arrDepthData)
		if (arrDepthData[idxImage].IsValid())
			allColors += (size_t)images[idxImage].GetSize().area() * sizeof(Pixel8U);
	if (allColors == 0)
		return NULL;
	// the cache still has to hold the depth-map being fused and its neighbors
	if (allColors + workingSet > cacheMemory) {
		VERBOSE("Fused colors sampled through the depth-map cache: %luMB of images do not fit in %luMB",
			allColors/1024/1024, cacheMemory/1024/1024);
		return &images;
	}
	if (!LoadAllImages(images, platforms, arrDepthData))
		VERBOSE("warning: some images could not be decoded; the points they see stay uncolored");
	return NULL;
} // PrepareFusionImages

// budget the memory a fusion pass may use and decide where the fused colors come
// from: images left resident (pCachedImages NULL) or managed by the depth-map cache
struct FusionCacheSetup {
	const size_t minMemory; // the working set: the depth-map being fused and its neighbors
	const size_t maxMemory; // past a few working sets a larger cache saves no reads, it only takes
	                        // the memory other processes and the point-cloud need
	mutable bool bLowMemoryReported{false};
	ImageArr* const pCachedImages;
	const size_t cacheMemory; // the initial budget, taken once the colors are resident
	FusionCacheSetup(const DepthDataArr& arrDepthData, ImageArr& images, const PlatformArr& platforms, bool bEstimateColor)
		:
		minMemory(FusionWorkingSet(arrDepthData)),
		maxMemory(minMemory * 4),
		// the colors stay resident when they fit in the memory free now, not only under the cap
		pCachedImages(bEstimateColor ? PrepareFusionImages(arrDepthData, images, platforms, Available(0, 0), minMemory) : NULL),
		cacheMemory(Budget(0, 0))
	{
	}
	// the memory the cache may take now, from what is free (the cache's own `usedMemory` included):
	// `reserve`, what the point-cloud may still grow by before the next re-evaluation, and the safety
	// margin stay free; never less than the working set. The reserve is a generous estimate, so a
	// tight budget only costs re-reads: it is reported once, not failed
	size_t Available(size_t usedMemory, size_t reserve) const {
		const Util::MemoryInfo memInfo(Util::GetMemoryInfo());
		const size_t freeMemory(usedMemory + memInfo.freePhysical);
		const size_t keepMemory(reserve + ComputeSafetyMemory(memInfo));
		if (freeMemory >= keepMemory + minMemory)
			return freeMemory - keepMemory;
		if (!bLowMemoryReported) {
			VERBOSE("warning: low memory, the depth-map cache is reduced to one working set (%luMB needed, %luMB available)",
				(keepMemory + minMemory)>>20, freeMemory>>20);
			bLowMemoryReported = true;
		}
		return minMemory;
	}
	// the cache budget for the memory free now, capped at a few working sets
	size_t Budget(size_t usedMemory, size_t reserve) const {
		return MINF(Available(usedMemory, reserve), maxMemory);
	}
};

// finds the best depth-map to fuse next that maximizes the number of neighbors already in cache
std::tuple<unsigned, unsigned, unsigned> FetchBestNextDMapIndex(const DepthDataArr& arrDepthData, const DMapCache& cacheDMaps, const BoolArr& fusedDMaps) {
	const IIndexArr cachedImages = cacheDMaps.GetCachedImageIndices(true);
	IIndex bestImageIdx = NO_ID;
	unsigned bestImageScore = 0, bestImageSize = std::numeric_limits<unsigned>::max();
	FOREACH(idxImage, arrDepthData) {
		const DepthData& depthData = arrDepthData[idxImage];
		if (!depthData.IsValid())
			continue;
		if (fusedDMaps[idxImage])
			continue;
		ASSERT(!depthData.neighbors.empty());
		IIndexArr cachedNeighbors;
		if (!cachedImages.empty()) {
			IIndexArr neighbors(0, depthData.neighbors.size());
			for (ViewScore& neighbor: depthData.neighbors)
				neighbors.push_back(neighbor.ID);
			neighbors.Sort();
			std::set_intersection(neighbors.begin(), neighbors.end(),
				cachedImages.begin(), cachedImages.end(),
				std::back_inserter(cachedNeighbors));
		}
		if (bestImageScore < cachedNeighbors.size() ||
			(bestImageScore == cachedNeighbors.size() && bestImageSize > depthData.neighbors.size())) {
			bestImageScore = cachedNeighbors.size();
			bestImageSize = depthData.neighbors.size();
			bestImageIdx = idxImage;
		}
	}
	return std::make_tuple(bestImageIdx, bestImageScore, static_cast<unsigned>(cachedImages.size()));
} // FetchBestNextDMapIndex

// fuse all valid depth-maps in the same 3D point-cloud;
// join points very likely to represent the same 3D point and
// filter out points blocking the view
void DepthMapsData::FuseDepthMaps(PointCloud& pointcloud, bool bEstimateColor, bool bEstimateNormal)
{
	TD_TIMER_STARTD();

	struct Proj {
		union {
			uint32_t idxPixel;
			struct {
				uint16_t x, y; // image pixel coordinates
			};
		};
		Proj() = default;
		inline Proj(uint32_t _idxPixel) : idxPixel(_idxPixel) {}
		inline Proj(const ImageRef& ir) : x(ir.x), y(ir.y) {}
		inline ImageRef GetCoord() const { return ImageRef(x,y); }
	};
	typedef SEACAVE::cList<Proj,const Proj&,0,4,uint32_t> ProjArr;
	typedef SEACAVE::cList<ProjArr,const ProjArr&,1,65536> ProjsArr;

	// fuse all depth-maps, processing the best connected images first
	const unsigned nMinViewsFuse(MINF(OPTDENSE::nMinViewsFuse, arrDepthData.size()));
	const float normalError(COS(D2R(OPTDENSE::fNormalDiffThreshold)));
	CLISTDEF0(Depth*) invalidDepths(0, 32);
	size_t nDepths(0);
	typedef TImage<cuint32_t> DepthIndex;
	typedef cList<DepthIndex> DepthIndexArr;
	DepthIndexArr arrDepthIdx(arrDepthData.size());
	const size_t nPointsEstimate(arrDepthData.size() * 9000); //TODO: better estimate number of points
	ProjsArr projs(0, nPointsEstimate);
	pointcloud.points.reserve(nPointsEstimate);
	pointcloud.pointViews.reserve(nPointsEstimate);
	pointcloud.pointWeights.reserve(nPointsEstimate);
	unsigned depthDataLoadFlags(HeaderDepthDataRaw::HAS_DEPTH | HeaderDepthDataRaw::HAS_CONF);
	if (bEstimateColor)
		pointcloud.colors.reserve(nPointsEstimate);
	if (bEstimateNormal) {
		pointcloud.normals.reserve(nPointsEstimate);
		depthDataLoadFlags |= HeaderDepthDataRaw::HAS_NORMAL;
	}
	Util::Progress progress(_T("Fused depth-maps"), arrDepthData.size());
	GET_LOGCONSOLE().Pause();
	BoolArr fusedDMaps(arrDepthData.size());
	fusedDMaps.Memset(0);
	const FusionCacheSetup cacheSetup(arrDepthData, scene.images, scene.platforms, bEstimateColor);
	DMapCache cacheDMaps(arrDepthData, depthDataLoadFlags, cacheSetup.cacheMemory, cacheSetup.pCachedImages, &scene.platforms);
	unsigned totalNumImageNeighborsInCache = 0, totalNumImagesInCache = 0;
	IIndex numDMapsFused = 0;
	for (; numDMapsFused < arrDepthData.size(); ++numDMapsFused) {
		TD_TIMER_STARTD();
		// find the best depth-map to fuse next as the one with the most neighbors already in cache
		const auto [idxImage, numImageNeighborsInCache, numImagesInCache] = FetchBestNextDMapIndex(arrDepthData, cacheDMaps, fusedDMaps);
		if (idxImage == NO_ID)
			break; // no more depth-maps to fuse (only invalid depth-maps left)
		totalNumImageNeighborsInCache += numImageNeighborsInCache;
		totalNumImagesInCache += numImagesInCache;
		// fuse depth-map
		cacheDMaps.UseImage(idxImage);
		const DepthData& depthData(arrDepthData[idxImage]);
		ASSERT(depthData.GetView().GetLocalID(scene.images) == idxImage);
		if (depthData.IsEmpty()) {
			fusedDMaps[idxImage] = true; // unreadable depth-map file (logged by the cache): nothing to fuse
			continue;
		}
		cacheDMaps.SkipMemoryCheckIdxImage(idxImage);
		if (bEstimateNormal && depthData.normalMap.empty())
			EstimateNormalMaps();
		ASSERT(!depthData.images.empty() && !depthData.neighbors.empty());
		IIndex numNeighbors(0);
		#ifdef DENSE_USE_OPENMP
		#pragma omp parallel for
		for (int64_t i=0; i<(int64_t)depthData.neighbors.size(); ++i) {
			const ViewScore& neighbor = depthData.neighbors[(IIndex)i];
		#else
		for (const ViewScore& neighbor: depthData.neighbors) {
		#endif
			const DepthData& depthDataB(arrDepthData[neighbor.ID]);
			if (!depthDataB.IsValid())
				continue;
			cacheDMaps.UseImage(neighbor.ID);
			if (depthDataB.IsEmpty())
				continue;
			if (++numNeighbors >= OPTDENSE::nMaxViewsFuse)
				#ifdef DENSE_USE_OPENMP
				continue;
				#else
				break;
				#endif
			DepthIndex& depthIdxs = arrDepthIdx[neighbor.ID];
			if (!depthIdxs.empty())
				continue;
			depthIdxs.create(depthDataB.depthMap.size());
			depthIdxs.memset((uint8_t)NO_ID);
		}
		ASSERT(!depthData.IsEmpty());
		const Image& imageData = *depthData.images.front().pImageData;
		ASSERT(&imageData-scene.images.data() == idxImage);
		ASSERT(depthData.depthMap.size() == depthData.size && imageData.GetSize() == depthData.size);
		DepthIndex& depthIdxs = arrDepthIdx[idxImage];
		if (depthIdxs.empty()) {
			depthIdxs.create(depthData.size);
			depthIdxs.memset((uint8_t)NO_ID);
		}
		const size_t nNumPointsPrev(pointcloud.points.size());
		const Camera& camera(imageData.camera);
		for (int i=0; i<depthData.size.height; ++i) {
			for (int j=0; j<depthData.size.width; ++j) {
				const ImageRef x(j,i);
				const Depth depth(depthData.depthMap(x));
				if (depth == 0)
					continue;
				++nDepths;
				ASSERT(ISINSIDE(depth, depthData.dMin, depthData.dMax));
				uint32_t& idxPoint = depthIdxs(x);
				if (idxPoint != NO_ID)
					continue;
				// create the corresponding 3D point
				idxPoint = (uint32_t)pointcloud.points.size();
				PointCloud::Point& point = pointcloud.points.emplace_back();
				point = camera.TransformPointI2W(Point2(Point2f(x)), depth);
				PointCloud::ViewArr& views = pointcloud.pointViews.emplace_back();
				views.emplace_back(idxImage);
				PointCloud::WeightArr& weights = pointcloud.pointWeights.emplace_back();
				const float conf(depthData.confMap.empty() ? 1.f : depthData.confMap(x));
				weights.emplace_back(conf);
				REAL confidence(Conf2Weight(conf,depth));
				ProjArr& pointProjs = projs.emplace_back();
				pointProjs.emplace_back(Proj(x));
				const bool bNormals(!depthData.normalMap.empty());
				ASSERT(bNormals || !bEstimateNormal); // EstimateNormalMaps() above supplies them when normals are fused
				const PointCloud::Normal normal(bNormals ? PointCloud::Normal(Cast<Normal::Type>(imageData.camera.R.t() * Cast<REAL>(depthData.normalMap(x)))) : PointCloud::Normal::ZERO);
				ASSERT(!bNormals || ISEQUAL(norm(normal), 1.f, 1e-2f), "Norm = ", norm(normal));
				// check the projection in the neighbor depth-maps
				Point3 X(point*confidence);
				// the pixels are resident only when colors are fused, and an image whose
				// decode failed stays empty: its points stay uncolored
				Pixel32F C(bEstimateColor && !imageData.image.empty() ?
					Pixel32F(Cast<float>(imageData.image(x))*confidence) : Pixel32F::BLACK);
				PointCloud::Normal N(normal*confidence);
				invalidDepths.clear();
				for (const ViewScore& neighbor: depthData.neighbors) {
					const IIndex idxImageB(neighbor.ID);
					DepthData& depthDataB = arrDepthData[idxImageB];
					if (depthDataB.IsEmpty())
						continue;
					const Image& imageDataB = scene.images[idxImageB];
					const Camera& cameraB(imageDataB.camera);
					const auto [pt, depthProjB] = cameraB.ProjectPointP(point);
					if (depthProjB <= 0)
						continue;
					DepthMap& depthMapB = depthDataB.depthMap;
					ImageRef xB;
					if (!cameraB.GetPixel(pt, depthMapB.size(), xB))
						continue;
					Depth& depthB = depthMapB(xB);
					if (depthB == 0)
						continue;
					uint32_t& idxPointB = arrDepthIdx[idxImageB](xB);
					if (idxPointB != NO_ID)
						continue;
					if (IsDepthSimilar(depthProjB, depthB, OPTDENSE::fDepthDiffThreshold)) {
						// check if normals agree
						// the normals are compared only when both depth-maps carry them
						const bool bNormalsB(bNormals && !depthDataB.normalMap.empty());
						const PointCloud::Normal normalB(bNormalsB ? PointCloud::Normal(Cast<Normal::Type>(imageDataB.camera.R.t() * Cast<REAL>(depthDataB.normalMap(xB)))) : PointCloud::Normal::ZERO);
						ASSERT(!bNormalsB || ISEQUAL(norm(normalB), 1.f, 1e-2f), "Norm = ", norm(normalB));
						if (!bNormalsB || normal.dot(normalB) > normalError) {
							// add view to the 3D point
							ASSERT(views.FindFirst(idxImageB) == PointCloud::ViewArr::NO_INDEX);
							const float confB(depthDataB.confMap.empty() ? 1.f : depthDataB.confMap(xB));
							const float confidenceB(Conf2Weight(confB,depthB));
							const IIndex idx(views.InsertSort(idxImageB));
							weights.InsertAt(idx, confB);
							pointProjs.InsertAt(idx, Proj(xB));
							idxPointB = idxPoint;
							X += cameraB.TransformPointI2W(Point2(Point2f(xB)), depthB)*REAL(confidenceB);
							if (bEstimateColor && !imageDataB.image.empty())
								C += Cast<float>(imageDataB.image(xB))*confidenceB;
							if (bEstimateNormal)
								N += normalB*confidenceB;
							confidence += confidenceB;
							continue;
						}
					}
					if (depthProjB < depthB) {
						// discard depth
						invalidDepths.emplace_back(&depthB);
					}
				}
				if (views.size() < nMinViewsFuse) {
					// remove point
					FOREACH(v, views) {
						const IIndex idxImageB(views[v]);
						const ImageRef x(pointProjs[v].GetCoord());
						ASSERT(arrDepthIdx[idxImageB].isInside(x) && arrDepthIdx[idxImageB](x).idx != NO_ID);
						arrDepthIdx[idxImageB](x).idx = NO_ID;
					}
					projs.pop_back();
					pointcloud.pointWeights.pop_back();
					pointcloud.pointViews.pop_back();
					pointcloud.points.pop_back();
				} else {
					// this point is valid, store it
					const REAL nrm(REAL(1)/confidence);
					point = X*nrm;
					ASSERT(ISFINITE(point));
					if (bEstimateColor)
						pointcloud.colors.emplace_back((C*(float)nrm).cast<uint8_t>());
					if (bEstimateNormal)
						pointcloud.normals.emplace_back(normalized(N*(float)nrm));
					// invalidate all neighbor depths that do not agree with it
					for (Depth* pDepth: invalidDepths)
						*pDepth = 0;
				}
			}
		}
		fusedDMaps[idxImage] = true;
		ASSERT(pointcloud.points.size() == pointcloud.pointViews.size() && pointcloud.points.size() == pointcloud.pointWeights.size() && pointcloud.points.size() == projs.size());
		DEBUG_ULTIMATE("Depth-map for reference image %3u fused using %u depth-maps: %u new points, %u/%u cached images (%s)",
			idxImage, depthData.images.size()-1, pointcloud.points.size()-nNumPointsPrev, numImageNeighborsInCache, numImagesInCache, TD_TIMER_GET_FMT().c_str());
		progress.display(numDMapsFused);
		// shrink the cache as the point-cloud grows, so it never takes the memory the next points need
		cacheDMaps.SkipMemoryCheckIdxImage();
		cacheDMaps.SetMaxMemory(cacheSetup.Budget(cacheDMaps.GetUsedMemory(), FusionMemoryReserve(pointcloud, nNumPointsPrev)));
	}
	GET_LOGCONSOLE().Play();
	progress.close();
	arrDepthIdx.Release();
	cacheDMaps.ClearCache();

	DEBUG_EXTRA("Depth-maps fused and filtered: %u depth-maps, %u depths, %u points (%d%%), %.2f hits in %.2f cached (%s)",
		numDMapsFused, nDepths, pointcloud.points.size(), ROUND2INT((100.f*pointcloud.points.size())/nDepths),
		static_cast<double>(totalNumImageNeighborsInCache) / numDMapsFused,
		static_cast<double>(totalNumImagesInCache) / numDMapsFused, TD_TIMER_GET_FMT().c_str());

	if (bEstimateNormal && !pointcloud.points.empty() && pointcloud.normals.empty()) {
		// estimate normal also if requested (quite expensive if normal-maps not available)
		TD_TIMER_STARTD();
		pointcloud.normals.resize(pointcloud.points.size());
		const int64_t nPoints((int64_t)pointcloud.points.size());
		#ifdef DENSE_USE_OPENMP
		#pragma omp parallel for
		#endif
		for (int64_t i=0; i<nPoints; ++i) {
			PointCloud::WeightArr& weights = pointcloud.pointWeights[i];
			ASSERT(!weights.empty());
			IIndex idxView(0);
			float bestWeight = weights.front();
			for (IIndex idx=1; idx<weights.size(); ++idx) {
				const PointCloud::Weight& weight = weights[idx];
				if (bestWeight < weight) {
					bestWeight = weight;
					idxView = idx;
				}
			}
			const DepthData& depthData(arrDepthData[pointcloud.pointViews[i][idxView]]);
			ASSERT(depthData.IsValid() && !depthData.IsEmpty());
			depthData.GetNormal(projs[i][idxView].GetCoord(), pointcloud.normals[i]);
		}
		DEBUG_EXTRA("Normals estimated for the dense point-cloud: %u normals (%s)", pointcloud.GetSize(), TD_TIMER_GET_FMT().c_str());
	}
} // FuseDepthMaps


// fuse all valid depth-maps in the same 3D point-cloud;
// join points very likely to represent the same 3D point and
// filter out points blocking the view
void DepthMapsData::DenseFuseDepthMaps(PointCloud& pointcloud, bool bEstimateColor, bool _bEstimateNormal)
{
	TD_TIMER_STARTD();

	typedef SEACAVE::BitMatrix UseMask;
	typedef CLISTDEFIDX(UseMask,IIndex) UseMaskArr;

	// fuse all depth-maps, processing the best connected images first
	const unsigned nMinViewsFuse(MINF(OPTDENSE::nMinViewsFuse, arrDepthData.size()));
	const float normalError(COS(D2R(OPTDENSE::fNormalDiffThreshold)));
	// seed/join confidence floor, on the scale the map's confidence is expressed in: a raw
	// photometric confidence (1 - matching cost) is cut where the estimation cuts the cost itself,
	// while a recalibrated one (fusion-survival evidence, see AdjustConfidence) has its own floor
	const float minConfidenceRaw(1.f - OPTDENSE::fNCCThresholdKeep);
	const float maxReprojErrorSq(SQUARE(OPTDENSE::fDepthReprojectionErrorThreshold));
	const bool bEstimateNormal(true); // always estimate normals as they are needed for the fusion
	size_t nDepths(0);
	UseMaskArr arrUseMask(arrDepthData.size());
	// read once: hand the pixels of a cluster the keep-rule drops back to the pool, so that a later
	// seed or probe can use what a doomed cluster would otherwise lock away for good; with it off
	// no member is recorded and every site below is dead
	const bool bRecycleDropped(OPTDENSE::bFuseRecycleDropped);
	const size_t nPointsEstimate(arrDepthData.size() * 9000); //TODO: better estimate number of points
	pointcloud.points.reserve(nPointsEstimate);
	pointcloud.pointViews.reserve(nPointsEstimate);
	pointcloud.pointWeights.reserve(nPointsEstimate);
	unsigned depthDataLoadFlags(HeaderDepthDataRaw::HAS_DEPTH | HeaderDepthDataRaw::HAS_CONF);
	if (bEstimateColor)
		pointcloud.colors.reserve(nPointsEstimate);
	if (bEstimateNormal) {
		pointcloud.normals.reserve(nPointsEstimate);
		depthDataLoadFlags |= HeaderDepthDataRaw::HAS_NORMAL;
	}
	Util::Progress progress(_T("Dense fused depth-maps"), arrDepthData.size());
	GET_LOGCONSOLE().Pause();
	BoolArr fusedDMaps(arrDepthData.size());
	fusedDMaps.Memset(0);
	const FusionCacheSetup cacheSetup(arrDepthData, scene.images, scene.platforms, bEstimateColor);
	DMapCache cacheDMaps(arrDepthData, depthDataLoadFlags, cacheSetup.cacheMemory, cacheSetup.pCachedImages, &scene.platforms);
	unsigned totalNumImageNeighborsInCache = 0, totalNumImagesInCache = 0;
	BoolArr neighbors(arrDepthData.size());
	PointCloud::Point refPoint;
	PointCloud::Normal refNormal;
	CLISTDEF0IDX(float, unsigned) fusedPoints[3];
	PointCloud::ViewArr fusedViews;
	FloatArr fusedWeights;
	Point3d fusedNormal;
	Pixel32F fusedColor;
	// contradiction guard of the keep-rule (see OPTDENSE::nFuseViolationMax): the DISTINCT views that
	// contradict the point being accumulated -- fusedContraViews see a surface well behind it
	// (free-space violation) or agree with its depth and reprojection but dispute its normal, the
	// latter also listed in fusedNormViews. Unlike a view with no usable pixel (out of frame, empty,
	// low confidence, consumed), both are evidence against the point. Deduplicated because the
	// flood-fill can re-reach a view through several parents before its useMask is set, and one view
	// can contradict in both ways through different probes; reset alongside fusedViews
	PointCloud::ViewArr fusedContraViews, fusedNormViews;
	// the pixels the cluster currently being accumulated consumed, one entry per join: the list a
	// DROPPED cluster walks to hand them back (bFuseRecycleDropped). In lockstep with fusedPoints,
	// hence bounded by nMaxPointsFuse too, and reset alongside fusedViews et al.
	struct MapPixel { IIndex ID; ImageRef x; };
	CLISTDEFIDX(MapPixel,IIndex) clusterMembers;
	const auto FusePoint = [&](IIndex ID, const ImageRef& x, unsigned fuseDepth) -> void {
		const auto lambda = [&](IIndex ID, const ImageRef& x, unsigned fuseDepth, const auto& FusePointImpl) -> void {
			const DepthData& depthData = arrDepthData[ID];
			if (!Image8U::isInside(x, depthData.size))
				return;
			// ignore pixel if not estimated
			ASSERT(depthData.depthMap.size() == depthData.size);
			const Depth depth = depthData.depthMap(x);
			if (depth <= Depth(0))
				return;
			ASSERT(ISINSIDE(depth, depthData.dMin * 0.95f, depthData.dMax * 1.05f));
			// ignore pixel if already fused
			UseMask& useMask = arrUseMask[ID];
			if (useMask(x))
				return;
			// ignore pixel if not confident
			const float conf(depthData.confMap.empty() ? 1.f : depthData.confMap(x));
			if (conf < (depthData.bConfAdjusted ? ConfRefine::FUSE_MIN_CONF : minConfidenceRaw))
				return;
			const DepthData::ViewData& image = depthData.GetView();
			const Camera& camera(image.camera);
			// if the fusion depth is greater than zero, the initial reference pixel
			// has already been added and we need to check for consistency
			PointCloud::Normal normal;
			if (fuseDepth > 0) {
				// project reference point into current view
				const auto [pt, depthProj] = camera.ProjectPointP(refPoint);
				// check if depth agrees with current depth
				ASSERT(depthProj > Depth(0) || !IsDepthSimilar(depth, depthProj, OPTDENSE::fDepthDiffThreshold));
				if (!IsDepthSimilar(depth, depthProj, OPTDENSE::fDepthDiffThreshold)) {
					// free-space violation: this view's OWN depth at x lies well BEHIND the point
					// (depthProj>0: the point is in front of the view), so its ray passes through it;
					// same test as the recalibration's, at fusion's own depth tolerance
					if (depthProj > Depth(0) && depth > depthProj * (1.f + ConfRefine::VIOLATION_MARGIN * OPTDENSE::fDepthDiffThreshold))
						fusedContraViews.InsertSortUnique(ID);
					return;
				}
				// check reprojection error of the reference point in the current view
				const Point2f diff(camera.ColumnOffset(pt.x, float(x.x), depthData.size.width), pt.y - float(x.y));
				if (normSq(diff) > maxReprojErrorSq)
					return;
				// check if normals agree
				normal = image.camera.R.t() * Cast<REAL>(depthData.normalMap(x));
				ASSERT(ISEQUAL(norm(normal), 1.f, 1e-2f), "Norm = ", norm(normal));
				if (refNormal.dot(normal) < normalError) {
					fusedNormViews.InsertSortUnique(ID);
					fusedContraViews.InsertSortUnique(ID);
					return;
				}
			} else {
				normal = image.camera.R.t() * Cast<REAL>(depthData.normalMap(x));
				ASSERT(ISEQUAL(norm(normal), 1.f, 1e-2f), "Norm = ", norm(normal));
			}
			// set the current pixel as visited
			useMask.set(x);
			if (bRecycleDropped)
				clusterMembers.push_back(MapPixel{ID, x});
			// compute 3D location of the current depth
			const PointCloud::Point X(camera.TransformPointI2W(Point2(REAL(x.x), REAL(x.y)), REAL(depth)));
			// accumulate statistics for fused point
			{
				fusedPoints[0].push_back(X(0));
				fusedPoints[1].push_back(X(1));
				fusedPoints[2].push_back(X(2));
				// persist the plain [0,1] confidence as this view's weight: point positions are medians
				// (weights are never used to average here), so the stored weight only serves downstream
				// consumers (Interface Vertex::View::confidence, ReconstructMesh weighted visibility)
				// which expect a dimensionless, calibrated value at the constant-weight scale (<=1);
				// pixels merged from the same view are correlated observations of the same surface,
				// so combine them with max, not a sum (a sum is unbounded and unit-dependent)
				const auto it(fusedViews.InsertSortUnique(ID));
				if (it.second)
					fusedWeights[it.first] = MAXF(fusedWeights[it.first], conf);
				else
					fusedWeights.InsertAt(it.first, conf);
				if (bEstimateNormal)
					fusedNormal += Cast<double>(normal);
				if (bEstimateColor && !image.pImageData->image.empty())
					fusedColor += Cast<float>(image.pImageData->image(x));
			}
			// remember the first pixel as the reference.
			if (fuseDepth == 0) {
				refPoint = X;
				refNormal = normal;
			}
			// do not traverse the graph infinitely in one branch and
			// limit the maximum number of pixels fused in one point
			// to avoid stack overflow
			if (++fuseDepth >= OPTDENSE::nMaxFuseDepth || fusedPoints[0].size() >= OPTDENSE::nMaxPointsFuse)
				return;
			// traverse the neighbors graph by projecting the point into other views
			for (const ViewScore& neighbor : image.pImageData->neighbors) {
				const IIndex nextID(neighbor.ID);
				ASSERT(nextID != ID);
				if (!neighbors[nextID])
					continue;
				const DepthData& nextDepthData = arrDepthData[nextID];
				const Camera& nextCamera(nextDepthData.GetView().camera);
				ImageRef nextx;
				if (!nextCamera.GetPixel(std::get<0>(nextCamera.ProjectPointP(X)), nextDepthData.size, nextx))
					continue;
				FusePointImpl(nextID, nextx, fuseDepth, FusePointImpl);
			}
		};
		lambda(ID, x, fuseDepth, lambda);
	};
	// optional intra-map geometric prior of the reference depth-map (recomputed per image): it grants
	// fractional "virtual" view/pixel support so that an inlier lying on a locally coherent surface but
	// confirmed by too few views/pixels is still kept (same prior used by AdjustConfidence); empty when off
	const bool bUsePrior(OPTDENSE::fFusePriorWeight > 0);
	// loop over each depth-map
	IIndex numDMapsFused = 0;
	while (true) {
		TD_TIMER_STARTD();
		// find the best depth-map to fuse next as the one with the most neighbors already in cache
		const auto [idxImage, numImageNeighborsInCache, numImagesInCache] = FetchBestNextDMapIndex(arrDepthData, cacheDMaps, fusedDMaps);
		if (idxImage == NO_ID)
			break; // no more depth-maps to fuse (only invalid depth-maps left)
		totalNumImageNeighborsInCache += numImageNeighborsInCache;
		totalNumImagesInCache += numImagesInCache;
		++numDMapsFused;
		// fuse depth-map
		cacheDMaps.UseImage(idxImage);
		DepthData& depthData(arrDepthData[idxImage]); // non-const: GetIntraMapPrior caches into depthData.priorMap
		ASSERT(depthData.GetView().GetLocalID(scene.images) == idxImage);
		if (depthData.IsEmpty()) {
			fusedDMaps[idxImage] = true; // unreadable depth-map file (logged by the cache): nothing to fuse
			continue;
		}
		cacheDMaps.SkipMemoryCheckIdxImage(idxImage);
		if (bEstimateNormal && depthData.normalMap.empty())
			EstimateNormalMaps();
		if (bUsePrior)
			GetIntraMapPrior(depthData, true); // depth+normal coherence of every seed pixel, O(pixels); bParallel=true (serial caller, idle cores)
		// make sure all neighbors are cached
		neighbors.Memset(0);
		neighbors[idxImage] = true;
		IIndex numNeighbors(0);
		ASSERT(!depthData.images.empty() && !depthData.neighbors.empty());
		#ifdef DENSE_USE_OPENMP
		bool bAbort(false);
		#pragma omp parallel for
		for (int64_t i=0; i<(int64_t)depthData.neighbors.size(); ++i) {
			#pragma omp flush (bAbort)
			if (bAbort)
				continue;
			const ViewScore& neighbor = depthData.neighbors[(IIndex)i];
		#else
		for (const ViewScore& neighbor: depthData.neighbors) {
		#endif
			const DepthData& depthDataB(arrDepthData[neighbor.ID]);
			if (!depthDataB.IsValid())
				continue;
			cacheDMaps.UseImage(neighbor.ID);
			if (depthDataB.IsEmpty())
				continue;
			neighbors[neighbor.ID] = true;
			UseMask& useMask = arrUseMask[neighbor.ID];
			if (!useMask.empty())
				continue;
			useMask.create(depthDataB.depthMap.size());
			useMask.memset(0);
			if (++numNeighbors >= OPTDENSE::nMaxViewsFuse) {
				#ifdef DENSE_USE_OPENMP
				bAbort = true;
				#pragma omp flush (bAbort)
				#else
				break;
				#endif
			}
		}
		ASSERT(!depthData.IsEmpty());
		[[maybe_unused]] const Image& imageData = *depthData.images.front().pImageData;
		ASSERT(&imageData-scene.images.data() == idxImage);
		ASSERT(depthData.depthMap.size() == depthData.size && imageData.GetSize() == depthData.size);
		UseMask& useMask = arrUseMask[idxImage];
		if (useMask.empty()) {
			useMask.create(depthData.size);
			useMask.memset(0);
		}
		// try to fuse each depth estimate
		const size_t nNumPointsPrev(pointcloud.points.size());
		for (int i=0; i<depthData.size.height; ++i) {
			for (int j=0; j<depthData.size.width; ++j) {
				FusePoint(idxImage, ImageRef(j,i), 0);
				// the intra-map prior of the seed pixel (j,i) contributes fractional virtual support: a seed
				// lying on a locally coherent surface partially satisfies the view and pixel minimums, so an
				// inlier that fusion would otherwise drop for want of cross-view confirmation is recovered.
				// the prior measures agreement with same-depth-map neighbors, which nMinPixelsFuse explicitly
				// counts; the !fusedViews.empty() guard ensures at least the real seed exists so the prior can
				// never fabricate a point out of nothing (when disabled, virtualSupport==0 => identical output)
				const float virtualSupport(bUsePrior ? OPTDENSE::fFusePriorWeight * depthData.priorMap(i,j) : 0.f);
				bool bClusterKept(false);
				if (!fusedViews.empty() &&
					(float)fusedPoints[0].size() + virtualSupport >= (float)OPTDENSE::nMinPixelsFuse &&
					(float)fusedViews.size() + virtualSupport >= (float)nMinViewsFuse) {
					// contradiction guard (nFuseViolationMax<0 disables it): a point kept ONLY thanks to
					// virtualSupport is "rescued", worth keeping only when its missing support is a lack of
					// evidence, so at most nFuseViolationMax views may contradict it; a point kept on real
					// support is dropped only when the views disputing its normal outnumber its own views
					const bool rescued = fusedPoints[0].size() < OPTDENSE::nMinPixelsFuse ||
										  fusedViews.size() < nMinViewsFuse;
					if (OPTDENSE::nFuseViolationMax < 0 || (rescued ?
						fusedContraViews.size() <= (unsigned)OPTDENSE::nFuseViolationMax :
						fusedNormViews.size() <= fusedViews.size())) {
						bClusterKept = true;
						// create the corresponding 3D point
						pointcloud.points.emplace_back(
							fusedPoints[0].GetMedian(),
							fusedPoints[1].GetMedian(),
							fusedPoints[2].GetMedian()
						);
						ASSERT(fusedViews.size() == fusedWeights.size());
						PointCloud::WeightArr& weights = pointcloud.pointWeights.AddEmpty();
						for (float weight: fusedWeights)
							weights.push_back(weight);
						pointcloud.pointViews.emplace_back(fusedViews);
						if (bEstimateNormal)
							pointcloud.normals.emplace_back(normalized(fusedNormal));
						if (bEstimateColor)
							pointcloud.colors.emplace_back((fusedColor/static_cast<float>(fusedPoints[0].size())).cast<uint8_t>());
					}
				}
				if (bRecycleDropped) {
					// a DROPPED cluster hands its pixels back to the pool, so that a later cluster can
					// use what this one would otherwise have locked away for good. A recycled pixel of
					// this map that lies later in the seed order is seed-visited again -- intended: it
					// then joins a different cluster or re-forms one, deterministically either way.
					// A pixel can therefore be consumed more than once, so the fused-depth count
					// reported below counts consumptions, not distinct depths
					if (!bClusterKept)
						for (const MapPixel& member: clusterMembers)
							arrUseMask[member.ID].unset(member.x);
					clusterMembers.clear();
				}
				if (!fusedViews.empty()) {
					nDepths += fusedViews.size();
					fusedPoints[0].clear();
					fusedPoints[1].clear();
					fusedPoints[2].clear();
					fusedViews.clear();
					fusedWeights.clear();
					fusedNormal = Point3d::ZERO;
					fusedColor = Pixel32F::BLACK;
					fusedContraViews.clear();
					fusedNormViews.clear();
				}
			}
		}
		fusedDMaps[idxImage] = true;
		ASSERT(pointcloud.points.size() == pointcloud.pointViews.size() && pointcloud.points.size() == pointcloud.pointWeights.size());
		DEBUG_ULTIMATE("Depth-map for reference image %3u fused using %u depth-maps: %u new points, %u/%u cached images (%s)",
			idxImage, depthData.images.size() - 1, pointcloud.points.size() - nNumPointsPrev, numImageNeighborsInCache, numImagesInCache, TD_TIMER_GET_FMT().c_str());
		progress.display(numDMapsFused);
		// shrink the cache as the point-cloud grows, so it never takes the memory the next points need
		cacheDMaps.SkipMemoryCheckIdxImage();
		cacheDMaps.SetMaxMemory(cacheSetup.Budget(cacheDMaps.GetUsedMemory(), FusionMemoryReserve(pointcloud, nNumPointsPrev)));
	}
	GET_LOGCONSOLE().Play();
	progress.close();
	arrUseMask.Release();
	cacheDMaps.ClearCache();
	if (!_bEstimateNormal)
		pointcloud.normals.Release();

	DEBUG_EXTRA("Depth-maps dense fused and filtered: %u depth-maps, %u depths, %u points (%d%%), %.2f hits in %.2f cached (%s)",
		numDMapsFused, nDepths, pointcloud.points.size(), ROUND2INT((100.f*pointcloud.points.size())/nDepths),
		static_cast<double>(totalNumImageNeighborsInCache) / numDMapsFused,
		static_cast<double>(totalNumImagesInCache) / numDMapsFused, TD_TIMER_GET_FMT().c_str());
} // DenseFuseDepthMaps
/*----------------------------------------------------------------*/



// S T R U C T S ///////////////////////////////////////////////////

DenseDepthMapData::DenseDepthMapData(Scene& _scene, int _nFusionMode, float _fSampleMeshNeighbors) :
	scene(_scene), depthMaps(_scene), idxImage(0), sem(1), nEstimationGeometricIter(-1),
	nFusionMode(_nFusionMode), fSampleMeshNeighbors(_fSampleMeshNeighbors), nClosing(0),
	nConfAdjustedGPU(0), nConfAdjustedCPU(0), nConfAdjustFailed(0), nDenseWorkers(2u)
{
	if (nFusionMode < 0) {
		STEREO::SemiGlobalMatcher::CreateThreads(scene.nMaxThreads);
		if (nFusionMode == -1)
			OPTDENSE::nOptimize = 0;
	}
}
DenseDepthMapData::~DenseDepthMapData()
{
	if (nFusionMode < 0)
		STEREO::SemiGlobalMatcher::DestroyThreads();
}

void DenseDepthMapData::SignalCompleteDepthmapFilter()
{
	ASSERT(idxImage > 0);
	if (Thread::safeDec(idxImage) == 0)
		sem.Signal((unsigned)images.GetSize()*2);
}
/*----------------------------------------------------------------*/



// S T R U C T S ///////////////////////////////////////////////////

static void* DenseReconstructionEstimateTmp(void*);
static void* DenseReconstructionFilterTmp(void*);

// the depth-maps of equirectangular images are estimated by the CPU, CUDA or Metal PatchMatch, with the
// photometric confidence
bool Scene::DenseReconstruction(int nFusionMode, bool bCrop2ROI, float fBorderROI, float fSampleMeshNeighbors)
{
	if (HasSphericalImages()) {
		if (nFusionMode < 0) {
			VERBOSE("error: the scene has spherical images: the semi-global matcher supports pinhole cameras only; use PatchMatch (--fusion-mode 0 or 1)");
			return false;
		}
		// the neighbor views selected from a mesh (SampleMeshWithVisibility in ComputeDepthMaps)
		if (!mesh.IsEmpty() && !ImagesHaveNeighbors() && !CheckPinholeOnly(_T("the neighbor view selection from a mesh")))
			return false;
	}
	DenseDepthMapData data(*this, nFusionMode, fSampleMeshNeighbors);

	// estimate depth-maps
	if (!ComputeDepthMaps(data))
		return false;

	if (ABS(nFusionMode) == 1)
		return true;


	// fuse all depth-maps
	pointcloud.Release();
	switch (OPTDENSE::nFuseFilter) {
	case OPTDENSE::FUSE_NOFILTER:
		// merge depth-maps
		data.depthMaps.MergeDepthMaps(pointcloud, OPTDENSE::nEstimateColors == 2, OPTDENSE::nEstimateNormals == 2);
		break;
	case OPTDENSE::FUSE_FILTER:
		// fuse depth-maps
		data.depthMaps.FuseDepthMaps(pointcloud, OPTDENSE::nEstimateColors == 2, OPTDENSE::nEstimateNormals == 2);
		break;
	case OPTDENSE::FUSE_DENSEFILTER:
		// dense fuse depth-maps
		data.depthMaps.DenseFuseDepthMaps(pointcloud, OPTDENSE::nEstimateColors == 2, OPTDENSE::nEstimateNormals == 2);
	}
	#if TD_VERBOSE != TD_VERBOSE_OFF
	if (VERBOSITY_LEVEL > 2) {
		// print number of points with 3+ views
		size_t nPoints1m(0), nPoints2(0), nPoints3p(0);
		FOREACHPTR(pViews, pointcloud.pointViews) {
			switch (pViews->GetSize())
			{
			case 0:
			case 1:
				++nPoints1m;
				break;
			case 2:
				++nPoints2;
				break;
			default:
				++nPoints3p;
			}
		}
		VERBOSE("Dense point-cloud composed of:\n\t%u points with 1- views\n\t%u points with 2 views\n\t%u points with 3+ views", nPoints1m, nPoints2, nPoints3p);
	}
	#endif

	if (!pointcloud.IsEmpty()) {
		if (bCrop2ROI && IsBounded()) {
			TD_TIMER_START();
			const size_t numPoints = pointcloud.GetSize();
			const OBB3f ROI(fBorderROI == 0 ? obb : (fBorderROI > 0 ? OBB3f(obb).EnlargePercent(fBorderROI) : OBB3f(obb).Enlarge(-fBorderROI)));
			pointcloud.RemovePointsOutside(ROI);
			VERBOSE("Point-cloud trimmed to ROI: %u points removed (%s)",
				numPoints-pointcloud.GetSize(), TD_TIMER_GET_FMT().c_str());
		}
		if (pointcloud.colors.IsEmpty() && OPTDENSE::nEstimateColors == 1)
			EstimatePointColors(images, platforms, pointcloud);
		if (pointcloud.normals.IsEmpty() && OPTDENSE::nEstimateNormals == 1)
			EstimatePointNormals(images, pointcloud);
	}

	if (OPTDENSE::bRemoveDmaps) {
		// delete all depth-map files
		FOREACH(i, images) {
			const DepthData& depthData = data.depthMaps.arrDepthData[i];
			if (!depthData.IsValid())
				continue;
			File::deleteFile(ComposeDepthFilePath(depthData.GetView().GetID(), "dmap"));
		}
	}
	return true;
} // DenseReconstruction
/*----------------------------------------------------------------*/

#ifdef _USE_OPENCL
// the largest views a pinhole depth-map of the given images is estimated from, as InitViews selects and
// scales them: the widest and highest layer (the reference, or a neighbor at its scale), the widest and
// highest reference, and the most views; spherical references are estimated on the CPU
static void MaxPinholeDepthMapViews(const ImageArr& sceneImages, const IIndexArr& images, const DepthDataArr& arrDepthData,
	cv::Size& maxLayer, cv::Size& maxRef, IIndex& maxViews)
{
	maxLayer = maxRef = cv::Size(0, 0);
	maxViews = 0;
	for (IIndex idxImage: images) {
		const DepthData& depthData = arrDepthData[idxImage];
		const Image& imageRef = sceneImages[idxImage];
		if (depthData.neighbors.IsEmpty() || imageRef.IsSpherical())
			continue;
		maxRef.width = MAXF(maxRef.width, (int)imageRef.width);
		maxRef.height = MAXF(maxRef.height, (int)imageRef.height);
		// the neighbor selection of InitViews (all neighbor views)
		const float fMinScore(MAXF(depthData.neighbors.First().score*OPTDENSE::fViewMinScoreRatio, OPTDENSE::fViewMinScore));
		IIndex numViews(1);
		for (const ViewScore& neighbor: depthData.neighbors) {
			if ((OPTDENSE::nNumViews && numViews > OPTDENSE::nNumViews) || neighbor.score < fMinScore)
				break;
			++numViews;
			const Image& imageTrg = sceneImages[neighbor.ID];
			const cv::Size size(DepthData::ViewData::NeedScaleImage(neighbor.scale) ?
				Image::ComputeResize(imageTrg.GetSize(), neighbor.scale, imageTrg.IsSpherical()) : imageTrg.GetSize());
			maxLayer.width = MAXF(maxLayer.width, size.width);
			maxLayer.height = MAXF(maxLayer.height, size.height);
		}
		maxViews = MAXF(maxViews, numViews);
	}
	maxLayer.width = MAXF(maxLayer.width, maxRef.width);
	maxLayer.height = MAXF(maxLayer.height, maxRef.height);
}
#endif // _USE_OPENCL

// number of depth-map estimation workers that fit in the memory left after the
// images were loaded; every worker keeps a whole DepthData alive while its
// depth-map is estimated, so the requested pool size is only an upper bound
//
// a worker accounts for two initialized DepthData, not one: each of them queues
// the next image before estimating its own, so the depth-data being prepared and
// the one being estimated are alive at the same time (a thread holds one DepthData at
// a time, so the extra host thread of the OpenCL pool, see ComputeDepthMaps, stays
// within this account: poolSize+1 <= 2*poolSize). Per DepthData:
// - the gray image of the reference and of each of its neighbors
// - the neighbor depth-maps, loaded during the geometric-consistency passes
// - the reference depth, normal, confidence and views maps
// and, once per worker, the backend staging buffers mirroring the images, the
// neighbor depth-maps and the packed depth+normal estimates
unsigned DenseWorkerPoolSize(unsigned requested, unsigned maxWorkers,
	const ImageArr& sceneImages, const IIndexArr& images, const DepthDataArr& arrDepthData,
	size_t reservedMemory)
{
	ASSERT(requested > 0 && maxWorkers > 0);
	size_t area(0);
	IIndex numViews(0);
	for (IIndex idxImage: images) {
		const DepthData& depthData = arrDepthData[idxImage];
		if (depthData.neighbors.IsEmpty())
			continue;
		area = MAXF(area, (size_t)sceneImages[idxImage].GetSize().area());
		// nNumViews is 0 when all the neighbor views are to be used
		numViews = MAXF(numViews, (OPTDENSE::nNumViews ?
			MINF(depthData.neighbors.GetSize(), OPTDENSE::nNumViews) :
			depthData.neighbors.GetSize()) + 1);
	}
	if (area == 0 || numViews < 2)
		return MINF(requested, maxWorkers);
	const size_t sizeEstimate(4*sizeof(float)); // packed depth+normal, as the backends stage it
	const size_t hostImages(numViews * area * sizeof(float));
	const size_t hostDepthMaps((numViews - 1) * area * sizeof(float));
	const size_t hostRefMaps(area * (sizeof(Depth) + sizeof(Normal) + sizeof(float) + sizeof(ViewsID)));
	const size_t hostStaging(area * sizeEstimate + hostImages + hostDepthMaps);
	const size_t hostWorker(2 * (hostImages + hostDepthMaps + hostRefMaps) + hostStaging);
	// what is free now, minus what the image cache may still fill with the images
	// it has not decoded yet, is what the workers may share; leave the same
	// safety margin the depth-map cache uses, both for the fusion that follows
	// and for the file cache absorbing the depth-map traffic the estimation generates
	const Util::MemoryInfo memInfo(Util::GetMemoryInfo());
	const size_t safetyMemory(ComputeSafetyMemory(memInfo) + reservedMemory);
	const size_t freeMemory(memInfo.freePhysical > safetyMemory ? memInfo.freePhysical - safetyMemory : 0);
	unsigned poolSize(MINF(requested, maxWorkers));
	const unsigned hostWorkers(MAXF((unsigned)(freeMemory / hostWorker), 1u));
	if (hostWorkers < poolSize) {
		VERBOSE("Depth-map estimation limited to %u workers (%u requested): %.1fGB free, %.1fGB needed per worker",
			hostWorkers, poolSize, (double)freeMemory/(1024*1024*1024), (double)hostWorker/(1024*1024*1024));
		poolSize = hostWorkers;
	}
	#ifdef _USE_CUDA
	// same for the device: each worker owns the image and depth textures, the
	// depth+normal estimates, their costs, the selected views and the RNG states
	size_t freeDevice(0), totalDevice(0);
	if (cudaMemGetInfo(&freeDevice, &totalDevice) == cudaSuccess) {
		const size_t deviceWorker(area * (
			numViews * sizeof(float)/*image arrays*/ +
			(numViews - 1) * sizeof(float)/*depth arrays*/ +
			sizeEstimate/*estimates*/ + sizeof(float)/*costs*/ +
			sizeof(unsigned)/*selected views*/ + sizeof(curandState)));
		const unsigned deviceWorkers(MAXF((unsigned)(freeDevice * 4 / 5 / deviceWorker), 1u));
		if (deviceWorkers < poolSize) {
			VERBOSE("Depth-map estimation limited to %u workers (%u requested): %.1fGB free on device, %.1fGB needed per worker",
				deviceWorkers, poolSize, (double)freeDevice/(1024*1024*1024), (double)deviceWorker/(1024*1024*1024));
			poolSize = deviceWorkers;
		}
	}
	#elif defined(_USE_OPENCL)
	// same for the OpenCL device: each worker reserves its buffers for the largest depth-map once
	// (CL::PatchMatch::Reserve), estimated with some margin (WorkerDeviceMemory); a twentieth of the
	// device stays unused, and 64MB cover the context, the programs and the kernels' scratch shared by
	// all workers (measured ~34MB on radeonsi/Polaris)
	size_t freeDevice(0), totalDevice(0);
	cv::Size maxLayer, maxRef;
	IIndex maxViews;
	MaxPinholeDepthMapViews(sceneImages, images, arrDepthData, maxLayer, maxRef, maxViews);
	if (maxViews > 1 && CL::DeviceMemory(freeDevice, totalDevice)) {
		const size_t deviceWorker(CL::WorkerDeviceMemory(maxLayer, (int)maxViews, maxRef, OPTDENSE::nEstimationGeometricIters > 0));
		const size_t deviceShared(totalDevice / 20 + ((size_t)64 << 20));
		const size_t deviceBudget(freeDevice > deviceShared ? freeDevice - deviceShared : 0);
		const unsigned deviceWorkers(MAXF((unsigned)(deviceBudget / deviceWorker), 1u));
		if (deviceWorkers < poolSize) {
			VERBOSE("Depth-map estimation limited to %u workers (%u requested): %.1fGB free on device, %.1fGB needed per worker",
				deviceWorkers, poolSize, (double)freeDevice/(1024*1024*1024), (double)deviceWorker/(1024*1024*1024));
			poolSize = deviceWorkers;
		}
	}
	#endif // _USE_CUDA
	return poolSize;
} // DenseWorkerPoolSize
/*----------------------------------------------------------------*/

// order the images so that the depth-maps estimated one after the other are
// computed from as many common views as possible
//
// Estimating a depth-map reads the intensities of its reference image and of each of
// its neighbor views, which the image cache keeps for as long as its budget allows,
// so how many images have to be decoded again is decided entirely by the order the
// references come in. The order they are stored in carries no such property: even a
// sequential capture pairs an image with views far from it in the file order (an
// orbit closing on itself, a flight passing over the same ground again), and an
// unordered collection has no meaningful order at all. Walk the view graph greedily
// instead, always taking next the image sharing the most views with the one just
// taken, so an image decoded once serves as many consecutive depth-maps as it can
// before it ages out of the cache.
//
// Scenes whose images all fit in the cache are unaffected, nothing being ever
// ejected, and the estimation result does not depend on the order: a depth-map is
// computed from the images and, in the geometric passes, from the depth-maps the
// previous pass wrote, never from a depth-map of the pass it belongs to.
void SortImagesByViewLocality(const DepthDataArr& arrDepthData, IIndexArr& images)
{
	const IIndex numImages(images.size());
	if (numImages < 3)
		return;
	// the views each depth-map is estimated from: the image itself and the neighbors
	// InitViews keeps of it
	CLISTDEF2IDX(IIndexArr,IIndex) views(numImages);
	CLISTDEF2IDX(IIndexArr,IIndex) usedBy(arrDepthData.size());
	FOREACH(i, images) {
		const IIndex idxImage(images[i]);
		const ViewScoreArr& neighbors = arrDepthData[idxImage].neighbors;
		ASSERT(!neighbors.empty());
		IIndexArr& viewsImage = views[i];
		viewsImage.push_back(idxImage);
		usedBy[idxImage].push_back(i);
		const float fMinScore(MAXF(neighbors.First().score*OPTDENSE::fViewMinScoreRatio, OPTDENSE::fViewMinScore));
		for (const ViewScore& neighbor: neighbors) {
			if ((OPTDENSE::nNumViews && viewsImage.size() > OPTDENSE::nNumViews) ||
				neighbor.score < fMinScore)
				break;
			viewsImage.push_back(neighbor.ID);
			usedBy[neighbor.ID].push_back(i);
		}
	}
	// walk the graph, scoring the images left by the number of views they share with
	// the one just taken
	BoolArr scheduled(numImages);
	scheduled.Memset(0);
	IIndexArr scores(numImages);
	scores.Memset(0);
	IIndexArr order(0, numImages), touched;
	IIndex idxNext(0), idxFirstLeft(0);
	for (IIndex n=0; n<numImages; ++n) {
		scheduled[idxNext] = true;
		order.push_back(images[idxNext]);
		if (n+1 == numImages)
			break;
		touched.Empty();
		for (IIndex idxView: views[idxNext]) {
			for (IIndex i: usedBy[idxView]) {
				if (scheduled[i])
					continue;
				if (scores[i]++ == 0)
					touched.push_back(i);
			}
		}
		IIndex idxBest(NO_ID), bestScore(0);
		for (IIndex i: touched) {
			if (bestScore < scores[i] || (bestScore == scores[i] && idxBest > i)) {
				bestScore = scores[i];
				idxBest = i;
			}
			scores[i] = 0;
		}
		if (idxBest == NO_ID) {
			// every image sharing a view with this one is estimated already;
			// continue with the first image left, starting the walk over in whatever
			// part of the scene it belongs to
			while (scheduled[idxFirstLeft])
				++idxFirstLeft;
			idxBest = idxFirstLeft;
		}
		idxNext = idxBest;
	}
	ASSERT(order.size() == numImages);
	images = std::move(order);
} // SortImagesByViewLocality
/*----------------------------------------------------------------*/

// do first half of dense reconstruction: depth map computation
// results are saved to "data"
bool Scene::ComputeDepthMaps(DenseDepthMapData& data)
{
	// compute point-cloud from the existing mesh
	if (!mesh.IsEmpty() && !ImagesHaveNeighbors()) {
		SampleMeshWithVisibility(static_cast<REAL>(data.fSampleMeshNeighbors));
		mesh.Release();
	}

	// if no geometry available, estimate neighbor views based on image pairs baseline
	if (IsEmpty() && !ImagesHaveNeighbors()) {
		VERBOSE("warning: empty point-cloud, rough neighbor views selection based on image pairs baseline");
		EstimateNeighborViewsPointCloud();
	}

	{
	// maps global view indices to our list of views to be processed
	IIndexArr imagesMap;

	// prepare images for dense reconstruction (load if needed)
	{
		TD_TIMER_START();
		data.images.Reserve(images.GetSize());
		imagesMap.Resize(images.GetSize());
		imagesMap.MemsetValue(NO_ID);
		#ifdef DENSE_USE_OPENMP
		bool bAbort(false);
		#pragma omp parallel for shared(data, bAbort)
		for (int_t ID=0; ID<(int_t)images.GetSize(); ++ID) {
			#pragma omp flush (bAbort)
			if (bAbort)
				continue;
			const IIndex idxImage((IIndex)ID);
		#else
		FOREACH(idxImage, images) {
		#endif
			// skip invalid, uncalibrated or discarded images
			Image& imageData = images[idxImage];
			if (!imageData.IsValid())
				continue;
			// reload image at the appropriate resolution; the depth-map estimation
			// reads the images through the image cache, which decodes them on demand,
			// so only their resolution is resolved here and the pixels are left for
			// later -- the SGM fusion modes instead work directly on the color images
			unsigned nResolutionLevel(OPTDENSE::nResolutionLevel);
			const unsigned nMaxResolution(imageData.RecomputeMaxResolution(nResolutionLevel, OPTDENSE::nMinResolution, OPTDENSE::nMaxResolution));
			if (!imageData.ReloadImage(platforms, nMaxResolution, data.nFusionMode < 0)) {
				#ifdef DENSE_USE_OPENMP
				bAbort = true;
				#pragma omp flush (bAbort)
				continue;
				#else
				return false;
				#endif
			}
			imageData.UpdateCamera(platforms);
			// print image camera
			DEBUG_ULTIMATE("K%d = \n%s", idxImage, cvMat2String(imageData.camera.K).c_str());
			DEBUG_LEVEL(3, "R%d = \n%s", idxImage, cvMat2String(imageData.camera.R).c_str());
			DEBUG_LEVEL(3, "C%d = \n%s", idxImage, cvMat2String(imageData.camera.C).c_str());
		}
		#ifdef DENSE_USE_OPENMP
		if (bAbort) {
			VERBOSE("error: preparing images for dense reconstruction failed (errors loading images)");
			return false;
		}
		#endif
		// collect the images to be processed; the loop above cannot do it as the
		// order it completes its iterations in is arbitrary, while the estimation
		// walks this list in order
		FOREACH(idxImage, images) {
			if (!images[idxImage].IsValid())
				continue;
			imagesMap[idxImage] = data.images.GetSize();
			data.images.Insert(idxImage);
		}
		if (data.images.IsEmpty()) {
			VERBOSE("error: preparing images for dense reconstruction failed (no valid image)");
			return false;
		}
		VERBOSE("Preparing images for dense reconstruction completed: %d images (%s)", images.GetSize(), TD_TIMER_GET_FMT().c_str());
	}

	// select images to be used for dense reconstruction
	{
		#if TD_VERBOSE != TD_VERBOSE_OFF
		if (OPTDENSE::fWeightPointInsideROI > 0 && IsBounded()) {
			VERBOSE("Select neighbor views by weighting inside ROI points with %.2f", OPTDENSE::fWeightPointInsideROI);
		}
		#endif
		TD_TIMER_START();
		// for each image, find all useful neighbor views
		IIndexArr invalidIDs;
		#ifdef DENSE_USE_OPENMP
		#pragma omp parallel for shared(data, invalidIDs)
		for (int_t ID=0; ID<(int_t)data.images.GetSize(); ++ID) {
			const IIndex idx((IIndex)ID);
		#else
		FOREACH(idx, data.images) {
		#endif
			const IIndex idxImage(data.images[idx]);
			ASSERT(imagesMap[idxImage] != NO_ID);
			DepthData& depthData(data.depthMaps.arrDepthData[idxImage]);
			if (!data.depthMaps.SelectViews(depthData)) {
				#ifdef DENSE_USE_OPENMP
				#pragma omp critical
				#endif
				invalidIDs.InsertSort(idx);
			}
		}
		RFOREACH(i, invalidIDs) {
			const IIndex idx(invalidIDs[i]);
			imagesMap[data.images.Last()] = idx;
			imagesMap[data.images[idx]] = NO_ID;
			data.images.RemoveAt(idx);
		}
		ASSERT(!data.images.IsEmpty());
		VERBOSE("Selecting images for dense reconstruction completed: %d images (%s)", data.images.GetSize(), TD_TIMER_GET_FMT().c_str());
	}
	}

	// estimate the depth-maps in the order reusing the decoded images best
	SortImagesByViewLocality(data.depthMaps.arrDepthData, data.images);

	// size the cache decoding the images on demand and fill it with the images the
	// estimation starts on; the SGM fusion modes keep working on the color images
	// loaded above and never ask it for anything
	if (data.nFusionMode >= 0) {
		TD_TIMER_START();
		ImageCache& imageCache = data.depthMaps.imageCache;
		imageCache.Reset(data.depthMaps.ComputeImageCacheMemory(data.images));
		if (!imageCache.Prefetch(data.images, [this](IIndex idxImage) { return ComputeImageGrayMemorySize(images[idxImage]); })) {
			VERBOSE("error: preparing images for dense reconstruction failed (errors decoding images)");
			return false;
		}
		const size_t allImagesMemory(ComputeImagesGrayMemorySize(images, data.images));
		if (imageCache.GetMaxMemory() == 0)
			VERBOSE("warning: not enough memory to cache the images (%luMB needed); each use decodes them again",
				allImagesMemory/1024/1024);
		else
			VERBOSE("Image cache filled with %u of %u images: %luMB budget, %luMB to hold them all (%s)",
				imageCache.GetNumImageReads(), data.images.GetSize(),
				imageCache.GetMaxMemory()/1024/1024, allImagesMemory/1024/1024, TD_TIMER_GET_FMT().c_str());
	}

	#if defined(_USE_CUDA) || defined(_USE_METAL) || defined(_USE_OPENCL)
	// One PatchMatch instance per worker thread; host-side prep (image upload,
	// depth-prior packing, result unpack) parallelizes across the worker pool while
	// the backend serializes the kernel launches as needed (CUDA via the cudaEvent_t
	// chain). The GPU backend (CUDA on Windows/Linux, Metal on Apple) is selected by
	// the shared --gpu-device param (-1 GPU, -2/cpu/empty CPU).
	if (!SEACAVE::CUDA::isCpuRequested(SEACAVE::CUDA::desiredDeviceIDs) && data.nFusionMode >= 0) {
		const unsigned poolSize = (nMaxThreads > 1)
			? DenseWorkerPoolSize(MAXF(OPTDENSE::nPatchMatchCUDAInstances, 1u), nMaxThreads, images, data.images, data.depthMaps.arrDepthData, data.depthMaps.imageCache.GetFreeMemory())
			: 1u;
		#ifdef _USE_CUDA
		const bool bAllocatedPool = data.depthMaps.AllocateCudaPool(poolSize);
		if (!bAllocatedPool)
			VERBOSE("WARNING: no usable CUDA device; using CPU depth-map estimation");
		#elif defined(_USE_OPENCL)
		cv::Size maxLayer, maxRef;
		IIndex maxViews;
		MaxPinholeDepthMapViews(images, data.images, data.depthMaps.arrDepthData, maxLayer, maxRef, maxViews);
		const bool bAllocatedPool = data.depthMaps.AllocateCLPool(poolSize, maxLayer, maxViews, maxRef);
		if (!bAllocatedPool)
			VERBOSE("WARNING: no usable OpenCL device; using CPU depth-map estimation");
		#else
		const bool bAllocatedPool = SEACAVE::METAL::isRuntimeAvailable() && data.depthMaps.AllocateMetalPool(poolSize);
		if (!bAllocatedPool)
			VERBOSE("WARNING: Metal runtime health check failed; using CPU depth-map estimation");
		#endif
		if (bAllocatedPool) {
			// raise the in-flight semaphore so all pool workers can run
			// EstimateDepthMap concurrently
			data.sem.Clear(poolSize);
			data.nDenseWorkers = poolSize;
			#ifdef _USE_CUDA
			VERBOSE("Using CUDA compute backend for depth-map estimation (%u workers)", poolSize);
			#elif defined(_USE_OPENCL)
			// one host thread more than GPU slots: while every slot computes, it loads the views of
			// the next depth-map, and it starts that estimation as soon as a worker leaves its slot to
			// save a depth-map and load the next views (otherwise the GPU idles whenever all the
			// workers do host work at once); data.sem still admits poolSize estimations at a time
			if (nMaxThreads > 1)
				data.nDenseWorkers = poolSize+1;
			VERBOSE("Using OpenCL compute backend for depth-map estimation (%u workers, %u host threads)", poolSize, data.nDenseWorkers);
			#else
			VERBOSE("Using Metal compute backend for depth-map estimation (%u workers)", poolSize);
			#endif
		}
	}
	#endif // _USE_CUDA || _USE_METAL || _USE_OPENCL

	// resolve the ADJUST_CONFIDENCE_AUTO default now that the estimation backend is known: the
	// confidence recalibration is enabled by default only when it is nearly free, i.e. when a GPU
	// (CUDA or Metal) estimates the depth-maps and the sweep runs fused into the last geometric-
	// consistency iteration off the already-resident device buffers. Anywhere else (CPU estimation,
	// GPU build without a usable device, geometric iterations disabled, or bEstimateConfidenceGPU forced off)
	// it would cost a separate full-resolution sweep, so the default is OFF and the user opts in with
	// --postprocess-dmaps 8. The resolution is scoped to this call: OPTDENSE::nOptimize is restored
	// on return, so a later DenseReconstruction in the same process re-resolves AUTO for its own
	// backend instead of inheriting this call's decision.
	const struct NOptimizeRestorer {
		const unsigned nOptimizeUser;
		~NOptimizeRestorer() { OPTDENSE::nOptimize = nOptimizeUser; }
	} nOptimizeRestorer{OPTDENSE::nOptimize};
	if (OPTDENSE::nOptimize & OPTDENSE::ADJUST_CONFIDENCE_AUTO) {
		const bool bCheapConfidence(data.depthMaps.HasGPUConfidence() &&
			data.nFusionMode >= 0 && OPTDENSE::nEstimationGeometricIters > 0);
		OPTDENSE::nOptimize &= ~OPTDENSE::ADJUST_CONFIDENCE_AUTO;
		if (bCheapConfidence)
			OPTDENSE::nOptimize |= OPTDENSE::ADJUST_CONFIDENCE;
		DEBUG("Adaptive confidence %s (auto: %s depth-map estimation)",
			bCheapConfidence ? "enabled" : "disabled", bCheapConfidence ? "GPU" : "CPU");
	}

	// initialize the queue of images to be processed
	const int nOptimize(OPTDENSE::nOptimize);
	if (OPTDENSE::nEstimationGeometricIters && data.nFusionMode >= 0)
		OPTDENSE::nOptimize = 0;
	data.idxImage = 0;
	data.nClosing = 0;
	ASSERT(data.events.IsEmpty());
	data.events.AddEvent(new EVTProcessImage(0));
	// start working threads
	data.progress = new Util::Progress("Estimated depth-maps", data.images.GetSize());
	GET_LOGCONSOLE().Pause();
	if (nMaxThreads > 1) {
		// data.nDenseWorkers is set to the CUDA pool size (or kept at the
		// constructor default of 2 for the CPU path) before we get here.
		cList<SEACAVE::Thread> threads(data.nDenseWorkers);
		FOREACHPTR(pThread, threads)
			pThread->start(DenseReconstructionEstimateTmp, (void*)&data);
		FOREACHPTR(pThread, threads)
			pThread->join();
	} else {
		// single-thread execution
		DenseReconstructionEstimate((void*)&data);
	}
	GET_LOGCONSOLE().Play();
	// the balanced shutdown leaves the queue empty on success; anything left is a
	// genuine worker failure (e.g. a propagated EVTFail)
	if (!data.events.IsEmpty())
		return false;
	data.progress.Release();

	if (data.nFusionMode >= 0) {
		#ifdef _USE_CUDA
		if (!data.depthMaps.pmCUDAPool.empty() && OPTDENSE::nEstimationGeometricIters)
			data.depthMaps.ReinitCudaPoolForGeom();
		#endif // _USE_CUDA
		#ifdef _USE_METAL
		if (!data.depthMaps.pmMetalPool.empty() && OPTDENSE::nEstimationGeometricIters)
			data.depthMaps.ReinitMetalPoolForGeom();
		#endif // _USE_METAL
		#ifdef _USE_OPENCL
		if (!data.depthMaps.pmCLPool.empty() && OPTDENSE::nEstimationGeometricIters)
			data.depthMaps.ReinitCLPoolForGeom();
		#endif // _USE_OPENCL
		while (++data.nEstimationGeometricIter < (int)OPTDENSE::nEstimationGeometricIters) {
			// initialize the queue of images to be geometric processed
			if (data.nEstimationGeometricIter+1 == (int)OPTDENSE::nEstimationGeometricIters)
				OPTDENSE::nOptimize = nOptimize;
			data.idxImage = 0;
			data.nClosing = 0;
			ASSERT(data.events.IsEmpty());
			data.events.AddEvent(new EVTProcessImage(0));
			// start working threads
			data.progress = new Util::Progress("Geometric-consistent estimated depth-maps", data.images.GetSize());
			GET_LOGCONSOLE().Pause();
			if (nMaxThreads > 1) {
				// same worker count as the depth-map phase
				cList<SEACAVE::Thread> threads(data.nDenseWorkers);
				FOREACHPTR(pThread, threads)
					pThread->start(DenseReconstructionEstimateTmp, (void*)&data);
				FOREACHPTR(pThread, threads)
					pThread->join();
			} else {
				// single-thread execution
				DenseReconstructionEstimate((void*)&data);
			}
			GET_LOGCONSOLE().Play();
			if (!data.events.IsEmpty())
				return false;
			data.progress.Release();
			// replace raw depth-maps with the geometric-consistent ones
			for (IIndex idx: data.images) {
				const DepthData& depthData(data.depthMaps.arrDepthData[idx]);
				if (!depthData.IsValid())
					continue;
				const String rawName(ComposeDepthFilePath(depthData.GetView().GetID(), "dmap"));
				File::deleteFile(rawName);
				File::renameFile(ComposeDepthFilePath(depthData.GetView().GetID(), "geo.dmap"), rawName);
			}
		}
		data.nEstimationGeometricIter = -1;
	}
	// nothing reads the images any more, so give the memory they occupy back to
	// the depth-map caches of the filtering and the fusion that follow
	data.depthMaps.imageCache.Reset(0);

	// double-adjust guard: skip the standalone postprocess adjust phase when the integrated
	// confidence recalibration already ran as the last-geometric-iteration epilogue (GPU
	// estimation + bEstimateConfidenceGPU, see EVT_SAVEDEPTHMAP above) -- running both would
	// recalibrate an already-recalibrated confMap, compounding the posterior/gate/floor formula
	// on its own output. When estimation is on the CPU, the epilogue does nothing and this
	// standalone phase is the confidence path.
	const bool bIntegratedConfRan((OPTDENSE::nOptimize & OPTDENSE::ADJUST_CONFIDENCE) != 0 &&
		data.nFusionMode >= 0 && OPTDENSE::nEstimationGeometricIters > 0 && data.depthMaps.HasGPUConfidence());
	if (bIntegratedConfRan) {
		if (data.nConfAdjustedCPU)
			VERBOSE("Confidence-maps adjusted: %u depth-maps (%u on GPU, %u on CPU)",
				(unsigned)(data.nConfAdjustedGPU+data.nConfAdjustedCPU), (unsigned)data.nConfAdjustedGPU, (unsigned)data.nConfAdjustedCPU);
		else
			VERBOSE("Confidence-maps adjusted: %u depth-maps (GPU)", (unsigned)data.nConfAdjustedGPU);
		if (data.nConfAdjustFailed)
			VERBOSE("warning: confidence adjustment failed for %u depth-maps; they keep the photometric confidence",
				(unsigned)data.nConfAdjustFailed);
	} else
	if ((OPTDENSE::nOptimize & OPTDENSE::ADJUST_CONFIDENCE) != 0) {
		TD_TIMER_STARTD();
		// initialize the queue of depth-maps to be filtered
		data.sem.Clear();
		data.idxImage = data.images.GetSize();
		ASSERT(data.events.IsEmpty());
		FOREACH(i, data.images)
			data.events.AddEvent(new EVTFilterDepthMap(i));
		// phase-lifetime depth-map cache : every image is read from disk at most once for
		// the whole phase instead of once per reference that uses it as a neighbor. The budget is
		// deliberately UNLIMITED (maxMemory=0, no eviction ever): full-scene residency is this
		// phase's design premise, and -- crucially -- DMapCache::EjectOldest() Release()s the LRU
		// image with no pin/in-use awareness, while a concurrent worker's confirmation sweep holds
		// raw pointers into its neighbors' depth/normal/conf maps (NeighborProj in AdjustConfidence)
		// for the whole sweep; a bounded budget under memory pressure would therefore be a
		// use-after-free, not a graceful degradation. Unlimited turns memory exhaustion into an
		// honest allocation failure instead of a silent UAF. The cost is made visible: estimated
		// peak logged right below (incl. the per-image in-memory adjusted-confidence side buffers,
		// which live outside the cache's accounting), actual disk reads + resident cache bytes
		// logged at phase end; in practice even scenes of several hundred views peak at a few GB.
		// Full load flags (15/all) are used so the EVT_ADJUSTDEPTHMAP re-save below round-trips
		// depthMap/normalMap/confMap/viewsMap exactly like the old per-reference IncRef(fileName) did.
		DMapCache cacheDMaps(data.depthMaps.arrDepthData, 15u/*all*/, 0/*unlimited -- see above*/);
		g_pAdjustDMapCache = &cacheDMaps;
		#if TD_VERBOSE != TD_VERBOSE_OFF
		{
			// estimated peak memory: per pixel 4B depth + 12B normal + 4B conf + 4B views (upper
			// bound; normal/views may be absent) resident in the cache, plus 4B for the
			// confMapAdjusted side buffer and 4B for the cached intra-map priorMap
			// (GetIntraMapPrior) -- at the semaphore barrier every image's side buffers are live
			// simultaneously, so both belong in the estimate even though the cache can't see them
			size_t estPeakMemory(0);
			for (const DepthData& depthData: data.depthMaps.arrDepthData)
				if (depthData.IsValid())
					estPeakMemory += (size_t)depthData.size.area() * ((1/*depth*/+3/*normal*/+1/*conf*/+1/*confMapAdjusted*/+1/*priorMap*/)*4 + 4/*views*/);
			VERBOSE("Adjust-confidence phase: caching all %u depth-maps in memory, estimated peak %lluMB (incl. in-memory adjusted confidence + prior)",
				data.images.size(), (unsigned long long)(estPeakMemory>>20));
		}
		#endif
		// start working threads
		data.progress = new Util::Progress("Filtered depth-maps", data.images.GetSize());
		GET_LOGCONSOLE().Pause();
		if (nMaxThreads > 1) {
			// multi-thread execution
			cList<SEACAVE::Thread> threads(MINF(nMaxThreads, (unsigned)data.images.GetSize()));
			FOREACHPTR(pThread, threads)
				pThread->start(DenseReconstructionFilterTmp, (void*)&data);
			FOREACHPTR(pThread, threads)
				pThread->join();
		} else {
			// single-thread execution
			DenseReconstructionFilter((void*)&data);
		}
		GET_LOGCONSOLE().Play();
		cacheDMaps.ClearCache();
		g_pAdjustDMapCache = NULL;
		if (!data.events.IsEmpty())
			return false;
		data.progress.Release();
		VERBOSE("Confidence-maps adjusted: %u depth-maps (%s)", data.images.GetSize(), TD_TIMER_GET_FMT().c_str());
	}
	// the estimation is done: hand the GPU pools' pinned staging and device buffers back before the
	// fusion budgets its depth-map cache from the free memory
	#ifdef _USE_CUDA
	data.depthMaps.pmCUDAPool.clear();
	#endif
	#ifdef _USE_METAL
	data.depthMaps.pmMetalPool.clear();
	#endif
	#ifdef _USE_OPENCL
	data.depthMaps.pmCLPool.clear();
	data.depthMaps.pmCLFree.clear();
	#endif
	return true;
} // ComputeDepthMaps
/*----------------------------------------------------------------*/

void* DenseReconstructionEstimateTmp(void* arg) {
	const DenseDepthMapData& dataThreads = *((const DenseDepthMapData*)arg);
	dataThreads.scene.DenseReconstructionEstimate(arg);
	return NULL;
}

// initialize the dense reconstruction with the sparse point-cloud
void Scene::DenseReconstructionEstimate(void* pData)
{
	DenseDepthMapData& data = *((DenseDepthMapData*)pData);
	while (true) {
		CAutoPtr<Event> evt(data.events.GetEvent());
		switch (evt->GetID()) {
		case EVT_PROCESSIMAGE: {
			const EVTProcessImage& evtImage = *((EVTProcessImage*)(Event*)evt);
			if (evtImage.idxImage >= data.images.size()) {
				if (nMaxThreads > 1) {
					// Work is exhausted. More than one worker can reach this branch
					// (each pulls a distinct safeInc'd index past the end), so don't
					// let every one of them broadcast: the first worker here (latch
					// 0->1) enqueues exactly one EVT_CLOSE per worker -- itself
					// included -- and every worker, including the ones in this branch,
					// then exits by consuming exactly one. The counts stay balanced,
					// so no orphaned EVT_CLOSE is left behind and a non-empty queue
					// after the join remains a reliable failure signal.
					if (Thread::safeInc(data.nClosing) == 1)
						for (unsigned k = 0; k < data.nDenseWorkers; ++k)
							data.events.AddEvent(new EVTClose);
					break; // loop back to consume our own EVT_CLOSE
				}
				return;
			}
			// select views to reconstruct the depth-map for this image
			const IIndex idx = data.images[evtImage.idxImage];
			DepthData& depthData(data.depthMaps.arrDepthData[idx]);
			// cached .dmap is only reusable if it was written at the current
			// image resolution; a .dmap from a previous run at a different
			// resolution-level would propagate its (stale) size through
			// InitViews and violate the image/depthMap size invariant that
			// PatchMatch::EstimateDepthMap relies on. Peek the header (flags=0
			// reads only the metadata) and treat a size mismatch as if the
			// cache were missing so the image gets re-estimated cleanly.
			const auto isCachedDmapUsable = [&](IIndex idxImg) {
				const String path(ComposeDepthFilePath(data.scene.images[idxImg].ID, "dmap"));
				if (!File::access(path))
					return false;
				String storedImageFileName;
				IIndexArr storedIDs;
				cv::Size storedImageSize;
				KMatrix K; RMatrix R; CMatrix C;
				Depth dMin, dMax;
				DepthMap _d; NormalMap _n; ConfidenceMap _c; ViewsMap _v;
				if (!ImportDepthDataRaw(path, storedImageFileName, storedIDs, storedImageSize,
						K, R, C, dMin, dMax, _d, _n, _c, _v, 0))
					return false;
				return data.scene.images[idxImg].GetSize() == storedImageSize;
			};
			const bool depthmapComputed(data.nFusionMode < 0 || (data.nFusionMode >= 0 && data.nEstimationGeometricIter < 0 && isCachedDmapUsable(idx)));
			// on the LAST geometric-consistency iteration, ask InitViews to also load
			// neighbors' normal-map and confidence-map (loadDepthMaps==2) alongside their depth-map,
			// so the integrated confidence adjustment (EVT_SAVEDEPTHMAP below) can run from data
			// that's already being read for geometric-consistency scoring -- no extra neighbor load
			const bool bLastGeometricIter(data.nEstimationGeometricIter >= 0 &&
				data.nEstimationGeometricIter+1 == (int)OPTDENSE::nEstimationGeometricIters);
			// load neighbor normal+conf (==2) on the last geometric iteration when the integrated GPU
			// confidence recalibration will run there (GPU estimation + bEstimateConfidenceGPU).
			// nOptimize is already restored to its ADJUST_CONFIDENCE bit on the last iteration (see
			// the geometric loop above).
			const bool bWillAdjustConf(bLastGeometricIter && (OPTDENSE::nOptimize & OPTDENSE::ADJUST_CONFIDENCE) &&
				data.depthMaps.HasGPUConfidence());
			const int nLoadDepthMaps(depthmapComputed ? -1 : (data.nEstimationGeometricIter >= 0 ?
				(bWillAdjustConf ? 2 : 1) : 0));
			// initialize images pair: reference image and the best neighbor view
			ASSERT(data.neighborsMap.IsEmpty() || data.neighborsMap[evtImage.idxImage] != NO_ID);
			if (!data.depthMaps.InitViews(depthData, data.neighborsMap.IsEmpty()?NO_ID:data.neighborsMap[evtImage.idxImage], OPTDENSE::nNumViews, !depthmapComputed, nLoadDepthMaps)) {
				// process next image
				data.events.AddEvent(new EVTProcessImage((IIndex)Thread::safeInc(data.idxImage)));
				break;
			}
			// try to load already compute depth-map for this image
			if (depthmapComputed && data.nFusionMode >= 0) {
				if (OPTDENSE::nOptimize & OPTDENSE::OPTIMIZE) {
					if (!depthData.Load(ComposeDepthFilePath(depthData.GetView().GetID(), "dmap"))) {
						VERBOSE("error: invalid depth-map '%s'", ComposeDepthFilePath(depthData.GetView().GetID(), "dmap").c_str());
						exit(EXIT_FAILURE);
					}
					// optimize depth-map
					data.events.AddEventFirst(new EVTOptimizeDepthMap(evtImage.idxImage));
				}
				// process next image
				data.events.AddEvent(new EVTProcessImage((uint32_t)Thread::safeInc(data.idxImage)));
			} else {
				// estimate depth-map
				data.events.AddEventFirst(new EVTEstimateDepthMap(evtImage.idxImage));
			}
			break; }

		case EVT_ESTIMATEDEPTHMAP: {
			const EVTEstimateDepthMap& evtImage = *((EVTEstimateDepthMap*)(Event*)evt);
			// request next image initialization to be performed while computing this depth-map
			data.events.AddEvent(new EVTProcessImage((uint32_t)Thread::safeInc(data.idxImage)));
			// extract depth map
			data.sem.Wait();
			if (data.nFusionMode >= 0) {
				// extract depth-map using Patch-Match algorithm
				data.depthMaps.EstimateDepthMap(data.images[evtImage.idxImage], data.nEstimationGeometricIter);
			} else if (data.nFusionMode == -2) {
				// extract the depth-map by matching the image against all its neighbor views at once using the SGM algorithm
				const IIndex idx(data.images[evtImage.idxImage]);
				DepthData& depthData(data.depthMaps.arrDepthData[idx]);
				data.sgm.MatchMultiView(*this, idx, OPTDENSE::nNumViews, depthData);
				if (OPTDENSE::nEstimateNormals == 2)
					EstimateNormalMap(depthData.GetView().camera, depthData.depthMap, depthData.normalMap);
				depthData.dMin = ZEROTOLERANCE<float>(); depthData.dMax = FLT_MAX;
			} else {
				// export the disparity-maps of the pairs this image forms with its neighbors using the SGM algorithm,
				// skipping the pairs already estimated (from an image processed earlier or a previous run)
				data.sgm.Match(*this, data.images[evtImage.idxImage], OPTDENSE::nNumViews);
			}
			data.sem.Signal();
			if (OPTDENSE::nOptimize & OPTDENSE::OPTIMIZE) {
				// optimize depth-map
				data.events.AddEventFirst(new EVTOptimizeDepthMap(evtImage.idxImage));
			} else {
				// save depth-map
				data.events.AddEventFirst(new EVTSaveDepthMap(evtImage.idxImage));
			}
			break; }

		case EVT_OPTIMIZEDEPTHMAP: {
			const EVTOptimizeDepthMap& evtImage = *((EVTOptimizeDepthMap*)(Event*)evt);
			const IIndex idx = data.images[evtImage.idxImage];
			DepthData& depthData(data.depthMaps.arrDepthData[idx]);
			#if TD_VERBOSE != TD_VERBOSE_OFF
			// save depth map as image
			if (VERBOSITY_LEVEL > 3)
				ExportDepthMap(ComposeDepthFilePath(depthData.GetView().GetID(), "raw.png"), depthData.depthMap);
			#endif
			// apply filters
			if (OPTDENSE::nOptimize & (OPTDENSE::REMOVE_SPECKLES)) {
				TD_TIMER_START();
				if (data.depthMaps.RemoveSmallSegments(depthData)) {
					DEBUG_ULTIMATE("Depth-map %3u filtered: remove small segments (%s)", depthData.GetView().GetID(), TD_TIMER_GET_FMT().c_str());
				}
			}
			if (OPTDENSE::nOptimize & (OPTDENSE::FILL_GAPS)) {
				TD_TIMER_START();
				if (data.depthMaps.GapInterpolation(depthData)) {
					DEBUG_ULTIMATE("Depth-map %3u filtered: gap interpolation (%s)", depthData.GetView().GetID(), TD_TIMER_GET_FMT().c_str());
				}
			}
			// save depth-map
			data.events.AddEventFirst(new EVTSaveDepthMap(evtImage.idxImage));
			break; }

		case EVT_SAVEDEPTHMAP: {
			TD_TIMER_STARTD();
			const EVTSaveDepthMap& evtImage = *((EVTSaveDepthMap*)(Event*)evt);
			const IIndex idx = data.images[evtImage.idxImage];
			DepthData& depthData(data.depthMaps.arrDepthData[idx]);
			// integrated fusion-faithful confidence -- epilogue of the LAST geometric-
			// consistency iteration, using neighbor depth/normal/conf already loaded into
			// depthData.images[] by InitViews (loadDepthMaps==2, see its call site above) for THIS
			// iteration's geometric-consistency scoring; depthData.images[] is still resident here
			// (ReleaseImages() below hasn't run yet), so this costs no extra neighbor load and
			// writes depthData.confMap in place before it is serialized to disk a few lines down.
			// See the DepthMapsData::AdjustConfidence(DepthData&) overload above for the full
			// rationale and why no deferred confMapAdjusted swap is needed here.
			// skipped when the fused in-estimation recalibration (resident-buffer reuse, see
			// DepthMapsData::EstimateDepthMap) already adjusted this view's confMap -- running this
			// epilogue too would recalibrate an already-recalibrated confidence a second time
			if ((OPTDENSE::nOptimize & OPTDENSE::ADJUST_CONFIDENCE) && data.nEstimationGeometricIter >= 0 &&
				data.nEstimationGeometricIter+1 == (int)OPTDENSE::nEstimationGeometricIters &&
				!depthData.depthMap.empty()) {
				if (depthData.bConfAdjusted) {
					// already recalibrated by the fused in-estimation GPU sweep
					Thread::safeInc(data.nConfAdjustedGPU);
				} else {
					bool bDoneGPU(false), bDoneCPU(false);
					// GPU is the default when a GPU did the estimation (bEstimateConfidenceGPU); on any GPU
					// error AdjustConfidenceGPU returns false and we fall back to the CPU sweep below
					const bool bTryGPU(data.depthMaps.HasGPUConfidence());
					if (bTryGPU)
						bDoneGPU = data.depthMaps.AdjustConfidenceGPU(depthData);
					// CPU integrated sweep, used here only as the GPU-error fallback
					if (!bDoneGPU && bTryGPU)
						bDoneCPU = data.depthMaps.AdjustConfidence(depthData);
					// the saved dmap then carries the CONF_ADJUSTED flag (cross-process double-adjust guard)
					if (bDoneGPU || bDoneCPU)
						depthData.bConfAdjusted = true;
					if (bDoneGPU)
						Thread::safeInc(data.nConfAdjustedGPU);
					else if (bDoneCPU)
						Thread::safeInc(data.nConfAdjustedCPU);
					else if (bTryGPU)
						Thread::safeInc(data.nConfAdjustFailed);
				}
			}
			#if TD_VERBOSE != TD_VERBOSE_OFF
			// save depth map as image
			if (VERBOSITY_LEVEL > 2) {
				ExportDepthMap(ComposeDepthFilePath(depthData.GetView().GetID(), "png"), depthData.depthMap);
				ExportConfidenceMap(ComposeDepthFilePath(depthData.GetView().GetID(), "conf.png"), depthData.confMap);
				// the exported cloud is colored from the pixels, which the estimation
				// itself does not keep resident any more; decode them into a copy, as
				// other estimation workers read the shared image concurrently
				Image imageData(*depthData.images.First().pImageData);
				if (imageData.image.empty())
					imageData.ReloadImageAtPreparedResolution(platforms);
				ExportPointCloud(ComposeDepthFilePath(depthData.GetView().GetID(), "ply"), imageData, depthData.depthMap, depthData.normalMap);
				if (VERBOSITY_LEVEL > 4) {
					ExportNormalMap(ComposeDepthFilePath(depthData.GetView().GetID(), "normal.png"), depthData.normalMap);
					depthData.confMap.Save(ComposeDepthFilePath(depthData.GetView().GetID(), "conf.pfm"));
				}
			}
			#endif
			// capture identifiers before Release wipes depthData state
			const IIndex viewID = depthData.GetView().GetID();
			const int dmRows = depthData.depthMap.rows;
			const int dmCols = depthData.depthMap.cols;
			// save compute depth-map for this image
			if (!depthData.depthMap.empty()) {
				if (!depthData.Save(ComposeDepthFilePath(viewID, data.nEstimationGeometricIter < 0 ? "dmap" : "geo.dmap")))
					exit(EXIT_FAILURE);
			}
			depthData.ReleaseImages();
			depthData.Release();
			data.progress->operator++();
			// per-image save timing (gated at -v 2 so the default-verbose run
			// is not dragged down by per-image logging when pool-size grows)
			DEBUG_ULTIMATE("Depth-map %3u saved: %dx%d (%s)", viewID,
				dmCols, dmRows, TD_TIMER_GET_FMT().c_str());
			break; }

		case EVT_CLOSE: {
			return; }

		default:
			ASSERT("Should not happen!" == NULL);
		}
	}
} // DenseReconstructionEstimate
/*----------------------------------------------------------------*/

void* DenseReconstructionFilterTmp(void* arg) {
	DenseDepthMapData& dataThreads = *((DenseDepthMapData*)arg);
	dataThreads.scene.DenseReconstructionFilter(arg);
	return NULL;
}

// filter estimated depth-maps
void Scene::DenseReconstructionFilter(void* pData)
{
	DenseDepthMapData& data = *((DenseDepthMapData*)pData);
	CAutoPtr<Event> evt;
	while ((evt=data.events.GetEvent(0)) != NULL) {
		switch (evt->GetID()) {
		case EVT_FILTERDEPTHMAP: {
			const EVTFilterDepthMap& evtImage = *((EVTFilterDepthMap*)(Event*)evt);
			const IIndex idx = data.images[evtImage.idxImage];
			DepthData& depthData(data.depthMaps.arrDepthData[idx]);
			if (!depthData.IsValid()) {
				data.SignalCompleteDepthmapFilter();
				break;
			}
			// make sure this image and its neighbors are loaded, via the phase-lifetime cache so a
			// neighbor shared by several references is read from disk at most once for the phase
			// (was up to ~9x via per-reference IncRef/DecRef); each DepthData's own CriticalSection
			// (unused in this phase now that IncRef/DecRef is gone) serializes only same-image cache
			// accesses, not unrelated ones -- see the g_pAdjustDMapCache comment above.
			// The estimation phase has already written every dmap, so a missing or unreadable file
			// is a genuine error: fail the phase cleanly. The existence pre-check matters because
			// DMapCache::UseImage waits for a missing file to appear (fusion pipelining), which
			// here would wait forever; the IsEmpty() post-check catches a corrupt file whose Load
			// failed.
			ASSERT(g_pAdjustDMapCache != NULL);
			const auto UseDepthMap = [](DepthData& depthData, IIndex idxImage) -> bool {
				if (depthData.IsEmpty() &&
					!File::access(ComposeDepthFilePath(depthData.GetView().GetID(), "dmap")))
					return false;
				{
					Lock l(depthData.cs);
					g_pAdjustDMapCache->UseImage(idxImage);
				}
				return !depthData.IsEmpty();
			};
			if (!UseDepthMap(depthData, idx)) {
				// signal error and terminate
				data.events.AddEventFirst(new EVTFail);
				return;
			}
			const unsigned numMaxNeighbors(8);
			IIndexArr idxNeighbors(0, depthData.neighbors.GetSize());
			for (const ViewScore& neighbor: depthData.neighbors) {
				DepthData& depthDataPair = data.depthMaps.arrDepthData[neighbor.ID];
				if (!depthDataPair.IsValid())
					continue;
				if (!UseDepthMap(depthDataPair, neighbor.ID)) {
					// signal error and terminate
					data.events.AddEventFirst(new EVTFail);
					return;
				}
				idxNeighbors.push_back(neighbor.ID);
				if (idxNeighbors.size() == numMaxNeighbors)
					break;
			}
			// filter the depth-map for this image
			if ((OPTDENSE::nOptimize & OPTDENSE::ADJUST_CONFIDENCE) != 0 && data.depthMaps.AdjustConfidence(depthData, idxNeighbors)) {
				// load the filtered map after all depth-maps were filtered
				data.events.AddEvent(new EVTAdjustDepthMap(evtImage.idxImage));
			}
			data.SignalCompleteDepthmapFilter();
			break; }

		case EVT_ADJUSTDEPTHMAP: {
			const EVTAdjustDepthMap& evtImage = *((EVTAdjustDepthMap*)(Event*)evt);
			const IIndex idx = data.images[evtImage.idxImage];
			DepthData& depthData(data.depthMaps.arrDepthData[idx]);
			ASSERT(depthData.IsValid());
			// blocks until every EVT_FILTERDEPTHMAP has finished (SignalCompleteDepthmapFilter only
			// signals sem once idxImage reaches 0 -- see ComputeDepthMaps); this is what makes the
			// deferred swap below safe: all neighbor reads of this image's PRE-adjustment confMap
			// (from other references' AdjustConfidence calls) have completed by the time we get here
			data.sem.Wait();
			// ensure the depth-map is resident before swapping in the recalibrated conf-map computed
			// in memory by AdjustConfidence (no more adjusted.cmap disk round-trip); with the
			// phase's unlimited cache budget nothing is ever ejected, so this is a guaranteed cache
			// hit -- kept for uniformity and as defense should the budget policy ever change
			ASSERT(g_pAdjustDMapCache != NULL);
			{
				Lock l(depthData.cs);
				g_pAdjustDMapCache->UseImage(idx);
			}
			ASSERT(!depthData.IsEmpty() && !depthData.confMapAdjusted.empty());
			depthData.confMap = std::move(depthData.confMapAdjusted);
			depthData.confMapAdjusted.release();
			#if TD_VERBOSE != TD_VERBOSE_OFF
			// save depth map as image
			if (VERBOSITY_LEVEL > 2) {
				DepthMap depthMap(depthData.depthMap.clone());
				NormalMap normalMap(depthData.normalMap.clone());
				FilterDepthMap(depthMap, normalMap, depthData.confMap);
				ExportDepthMap(ComposeDepthFilePath(depthData.GetView().GetID(), "filtered.png"), depthMap);
				ExportPointCloud(ComposeDepthFilePath(depthData.GetView().GetID(), "filtered.ply"), *depthData.images.First().pImageData, depthMap, normalMap);
			}
			#endif
			// save filtered depth-map for this image; it now holds the recalibrated confidence, so
			// the re-saved dmap carries the CONF_ADJUSTED flag (cross-process double-adjust guard)
			depthData.bConfAdjusted = true;
			if (!depthData.Save(ComposeDepthFilePath(depthData.GetView().GetID(), "dmap")))
				exit(EXIT_FAILURE);
			data.progress->operator++();
			break; }

		case EVT_FAIL: {
			data.events.AddEventFirst(new EVTFail);
			return; }

		default:
			ASSERT("Should not happen!" == NULL);
		}
	}
} // DenseReconstructionFilter
/*----------------------------------------------------------------*/

// filter point-cloud based on camera-point visibility intersections
void Scene::PointCloudFilter(int thRemove)
{
	TD_TIMER_STARTD();
	ASSERT(pointcloud.IsValid());
	// the normals let the visibility checks skip grazing views and back-facing occluders
	if (pointcloud.normals.empty())
		EstimatePointNormals(images, pointcloud);

	typedef TOctree<PointCloud::PointArr,PointCloud::Point::Type,3,uint32_t> Octree;
	struct Collector {
		typedef Octree::IDX_TYPE IDX;
		typedef PointCloud::Point::Type Real;
		typedef TCone<Real,3> Cone;
		typedef TSphere<Real,3> Sphere;
		typedef TConeIntersect<Real,3> ConeIntersect;

		Cone cone;
		const ConeIntersect coneIntersect;
		const PointCloud& pointcloud;
		IntArr& visibility;
		PointCloud::Index idxPoint = 0;
		Real distance = 0;
		int weight = 0;
		#ifdef DENSE_USE_OPENMP
		uint8_t pcs[sizeof(CriticalSection)];
		#endif

		Collector(const Cone::RAY& ray, Real angle, const PointCloud& _pointcloud, IntArr& _visibility)
			: cone(ray, angle), coneIntersect(cone), pointcloud(_pointcloud), visibility(_visibility)
		#ifdef DENSE_USE_OPENMP
		{ new(pcs) CriticalSection; }
		~Collector() { reinterpret_cast<CriticalSection*>(pcs)->~CriticalSection(); }
		inline CriticalSection& GetCS() { return *reinterpret_cast<CriticalSection*>(pcs); }
		#else
		{}
		#endif
		inline void Init(PointCloud::Index _idxPoint, const PointCloud::Point& X, int _weight) {
			const Real thMaxDepth(1.02f);
			idxPoint =_idxPoint;
			const PointCloud::Point::EVec D((PointCloud::Point::EVec&)X-cone.ray.m_pOrig);
			distance = D.norm();
			cone.ray.m_vDir = D/distance;
			cone.maxHeight = MaxDepthDifference(distance, thMaxDepth);
			weight = _weight;
		}
		inline bool Intersects(const Octree::POINT_TYPE& center, Octree::Type radius) const {
			return coneIntersect(Sphere(center, radius*Real(SQRT_3)));
		}
		inline void operator() (const IDX* idices, IDX size) {
			const Real thSimilar(0.01f);
			Real dist;
			FOREACHRAWPTR(pIdx, idices, size) {
				const PointCloud::Index idx(*pIdx);
				if (coneIntersect.Classify(pointcloud.points[idx], dist) != VISIBLE || IsDepthSimilar(distance, dist, thSimilar))
					continue;
				int delta;
				if (dist > distance)
					delta = (int)pointcloud.pointViews[idx].size();
				else if (cone.ray.m_vDir.dot((const PointCloud::Normal::EVec&)pointcloud.normals[idx]) <= 0)
					delta = -weight; // only a surface facing the camera occludes the point
				else
					continue;
				// the caller locks only this view's collector, other views update the same points
				#ifdef DENSE_USE_OPENMP
				#pragma omp atomic
				#endif
				visibility[idx] += delta;
			}
		}
	};
	typedef CLISTDEF2(Collector) Collectors;

	// create octree to speed-up search
	Octree octree(pointcloud.points, [](Octree::IDX_TYPE size, Octree::Type /*radius*/) {
		return size > 128;
	});
	IntArr visibility(pointcloud.GetSize()); visibility.Memset(0);
	Collectors collectors; collectors.reserve(images.size());
	FOREACH(idxView, images) {
		const Image& image = images[idxView];
		// the cone of each point is the ray from the camera center to it (Collector::Init), its aperture
		// the angle a pixel spans (on the equator of a panorama)
		const Ray3f ray(Cast<float>(image.camera.C), Cast<float>(image.camera.Direction()));
		const float angle(float(image.ComputeFOV(0)/image.width));
		collectors.emplace_back(ray, angle, pointcloud, visibility);
	}

	// run all camera-point visibility intersections
	Util::Progress progress(_T("Point visibility checks"), pointcloud.GetSize());
	#ifdef DENSE_USE_OPENMP
	#pragma omp parallel for //schedule(dynamic)
	for (int64_t i=0; i<(int64_t)pointcloud.GetSize(); ++i) {
		const PointCloud::Index idxPoint((PointCloud::Index)i);
	#else
	FOREACH(idxPoint, pointcloud.points) {
	#endif
		const PointCloud::Point& X = pointcloud.points[idxPoint];
		const PointCloud::ViewArr& views = pointcloud.pointViews[idxPoint];
		const PointCloud::Normal::EVec& N = (const PointCloud::Normal::EVec&)pointcloud.normals[idxPoint];
		for (PointCloud::View idxView: views) {
			Collector& collector = collectors[idxView];
			#ifdef DENSE_USE_OPENMP
			Lock l(collector.GetCS());
			#endif
			collector.Init(idxPoint, X, (int)views.size());
			// skip the views seeing the point from behind or at a grazing angle (over 80 deg off its normal)
			if (collector.cone.ray.m_vDir.dot(N) > -0.173648f)
				continue;
			octree.Collect(collector, collector);
		}
		++progress;
	}
	progress.close();

	#if TD_VERBOSE != TD_VERBOSE_OFF
	if (VERBOSITY_LEVEL > 2) {
		// print visibility stats
		UnsignedArr counts(0, 64);
		for (int views: visibility) {
			if (views > 0)
				continue;
			while (counts.size() <= IDX(-views))
				counts.push_back(0);
			++counts[-views];
		}
		String msg;
		msg.reserve(64*counts.size());
		FOREACH(c, counts)
			if (counts[c])
				msg += String::FormatString("\n\t% 3u - % 9u", c, counts[c]);
		VERBOSE("Visibility lengths (%u points):%s", pointcloud.GetSize(), msg.c_str());
		// save outlier points
		PointCloud pc;
		RFOREACH(idxPoint, pointcloud.points) {
			if (visibility[idxPoint] <= thRemove) {
				pc.points.push_back(pointcloud.points[idxPoint]);
				pc.colors.push_back(pointcloud.colors[idxPoint]);
			}
		}
		pc.Save(MAKE_PATH("scene_dense_outliers.ply"));
	}
	#endif

	// filter points
	const size_t numInitPoints(pointcloud.GetSize());
	RFOREACH(idxPoint, pointcloud.points) {
		if (visibility[idxPoint] <= thRemove)
			pointcloud.RemovePoint(idxPoint);
	}

	DEBUG_EXTRA("Point-cloud filtered: %u/%u points (%d%%) (%s)", pointcloud.points.size(), numInitPoints, ROUND2INT((100.f*pointcloud.points.GetSize())/numInitPoints), TD_TIMER_GET_FMT().c_str());
} // PointCloudFilter
/*----------------------------------------------------------------*/

#pragma pop_macro("VERBOSE")
