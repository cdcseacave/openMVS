/*
* SceneDensify.h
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

#ifndef _MVS_SCENEDENSIFY_H_
#define _MVS_SCENEDENSIFY_H_


// I N C L U D E S /////////////////////////////////////////////////

#include "SemiGlobalMatcher.h"
#include "ImageCache.h"
#include "PatchMatchGPU.h"
#include <atomic>
#include <condition_variable>
#include <mutex>


// D E F I N E S ///////////////////////////////////////////////////


// S T R U C T S ///////////////////////////////////////////////////

namespace MVS {

// Forward declarations
class MVS_API Scene;

// whether this build runs on the given type of device and there is one, the one deviceSelection asks for if it
// names its index; a CUDA device becomes the one in use
MVS_API bool IsDeviceAvailable(DeviceType);
// the device to estimate the depth-maps on: the first one available of those deviceSelection allows, or the
// CPU (reported if the user asked for a GPU)
MVS_API DeviceType SelectDevice();
// the default number of views and of PatchMatch iterations of a depth-map: the CPU affords fewer than a GPU
inline unsigned DefaultNumViews(DeviceType device) { return device == DeviceType::CPU ? 5 : 8; }
inline unsigned DefaultEstimationIters(DeviceType device) { return device == DeviceType::CPU ? 3 : 4; }

// the GPU PatchMatch instances, each leased to one estimation at a time
class GPUWorkerPool
{
public:
	// gives the instance back at the end of its lease
	struct Return {
		GPUWorkerPool* pool;
		void operator()(GPUPatchMatch* instance) const {
			{
				const std::lock_guard<std::mutex> lock(pool->mutex);
				pool->idle.push_back(instance);
			}
			pool->available.notify_one();
		}
	};
	typedef std::unique_ptr<GPUPatchMatch,Return> Lease;

	bool Empty() const { return instances.empty(); }
	unsigned Size() const { return (unsigned)instances.size(); }
	void Add(std::unique_ptr<GPUPatchMatch>&& instance) {
		idle.push_back(instance.get());
		instances.push_back(std::move(instance));
	}
	void Clear() {
		ASSERT(idle.size() == instances.size());
		idle.clear();
		instances.clear();
	}
	// lease an instance, waiting for one to be idle
	Lease Acquire() {
		std::unique_lock<std::mutex> lock(mutex);
		available.wait(lock, [this]() { return !idle.empty(); });
		GPUPatchMatch* const instance(idle.back());
		idle.pop_back();
		return Lease(instance, Return{this});
	}
	// all the instances, none of them leased
	const std::vector<std::unique_ptr<GPUPatchMatch>>& GetInstances() const {
		ASSERT(idle.size() == instances.size());
		return instances;
	}

private:
	std::vector<std::unique_ptr<GPUPatchMatch>> instances;
	std::vector<GPUPatchMatch*> idle;
	std::mutex mutex;
	std::condition_variable available;
};

// structure used to compute all depth-maps
class MVS_API DepthMapsData
{
public:
	DepthMapsData(Scene& _scene);
	~DepthMapsData();

	// gpuPool holds move-only std::unique_ptrs; explicitly forbid copy so the
	// MSVC dllexport instantiator does not try to synthesize a copy constructor.
	DepthMapsData(const DepthMapsData&) = delete;
	DepthMapsData& operator=(const DepthMapsData&) = delete;

	bool SelectViews(DepthData& depthData);
	bool InitViews(DepthData& depthData, IIndex idxNeighbor, IIndex numNeighbors, bool loadImages, int loadDepthMaps);
	bool FetchViewImage(DepthData::ViewData& view);
	bool InitDepthMap(DepthData& depthData);
	bool EstimateDepthMap(IIndex idxImage, int nGeometricIter);
	// the CPU PatchMatch estimation, for a reference of camera model MODEL
	template<template<typename> class MODEL>
	bool EstimateDepthMapCPU(IIndex idxImage, int nGeometricIter);

	// create the GPU PatchMatch instances on the selected device, as many as fit in memory for the given images
	// but at most maxWorkers, ready for the photometric estimation; returns false if the CPU estimates instead
	bool AllocateGPUPool(const IIndexArr& images, unsigned maxWorkers);
	// prepare the instances for the geometric-consistency estimation
	void ReinitGPUPoolForGeom();

	bool RemoveSmallSegments(DepthData& depthData);
	bool GapInterpolation(DepthData& depthData);

	void EstimateNormalMaps();

	void ComputeIntraMapPrior(const DepthData& depthData, ConfidenceMap& priorMap, bool bParallel) const;
	// compute-if-absent accessor: returns depthData.priorMap, computing (and caching) it only if not
	// already present. bParallel selects ComputeIntraMapPrior's inner OpenMP loop: AdjustConfidence
	// passes false -- it runs inside one of nMaxThreads already-parallel pool-worker threads, where
	// an inner "#pragma omp parallel for" would spawn a fresh OMP team PER worker (the pthread is
	// not an OMP thread, so nesting rules do not gate it), violating this codebase's
	// no-per-view-threading rule. DenseFuseDepthMaps passes true -- single serial caller, idle cores.
	const ConfidenceMap& GetIntraMapPrior(DepthData& depthData, bool bParallel) const;
	bool AdjustConfidence(DepthData& depthDataRef, const IIndexArr& idxNeighbors);
	// integrated fusion-faithful confidence -- epilogue of the LAST geometric-consistency
	// iteration, run from the CALLER (DenseReconstructionEstimate's EVT_SAVEDEPTHMAP handler) while
	// depthDataRef.images[] (this reference's own already-loaded neighbor depth/normal/conf, see
	// InitViews' loadDepthMaps==2 path) is still resident, before ReleaseImages()/Release()/Save().
	// No idxNeighbors argument -- the neighbor set and its data come entirely from depthDataRef.images
	// (index 0 is the reference itself), not from the shared arrDepthData[] the standalone overload
	// above indexes into. Writes depthDataRef.confMap directly (no confMapAdjusted deferred swap: see
	// the .cpp comment for why the standalone phase's race does not apply here).
	bool AdjustConfidence(DepthData& depthDataRef);
	// whether the GPU estimating the depth-maps also recalibrates their confidence:
	// a GPU PatchMatch pool exists and bEstimateConfidenceGPU is set
	bool HasGPUConfidence() const;
	// GPU counterpart of AdjustConfidence(DepthData&) -- same neighbor build, the prior +
	// confirmation sweep run on the estimating GPU (ConfidenceCUDA.cu, ConfidenceMetal.metal or ConfidenceCL.cl);
	// requires HasGPUConfidence(). Returns false on any GPU error (CPU fallback).
	bool AdjustConfidenceGPU(DepthData& depthDataRef);
	void MergeDepthMaps(PointCloud& pointcloud, bool bEstimateColor, bool bEstimateNormal);
	void FuseDepthMaps(PointCloud& pointcloud, bool bEstimateColor, bool bEstimateNormal);
	void DenseFuseDepthMaps(PointCloud& pointcloud, bool bEstimateColor, bool bEstimateNormal);

	static DepthData ScaleDepthData(const DepthData& inputDeptData, float scale);

	// Bytes the image cache may hold for the whole depth-map estimation.
	size_t ComputeImageCacheMemory(const IIndexArr& images) const;

protected:
	template<typename ESTIMATOR> static void* STCALL ScoreDepthMapTmp(void*);
	template<typename ESTIMATOR> static void* STCALL EstimateDepthMapTmp(void*);
	template<typename ESTIMATOR> static void* STCALL EndDepthMapTmp(void*);

public:
	Scene& scene;

	DepthDataArr arrDepthData;

	// Images decoded on demand by InitViews, so a large scene does not have to
	// hold every one of them for the whole reconstruction. Sized once for the
	// whole estimation, and left disabled for the SGM fusion modes, which work
	// directly on the color images.
	ImageCache imageCache;

	// used internally to estimate the depth-maps
	Image8U::Size prevDepthMapSize; // remember the size of the last estimated depth-map
	Image8U::Size prevDepthMapSizeTrg; // ... same for target image
	DepthEstimator::MapRefArr coords; // map pixel index to zigzag matrix coordinates
	DepthEstimator::MapRefArr coordsTrg; // ... same for target image

	// the device estimating the depth-maps, set by AllocateGPUPool
	DeviceType device = DeviceType::CPU;
	// the host preparation and unpacking of the depth-maps run in parallel; the backend orders the kernels
	// of its instances if they share state (the __constant__ memory of CUDA)
	GPUWorkerPool gpuPool;
	std::mutex mtxCPUFallback; // one CPU estimation at a time: it uses all threads, coords and prevDepthMapSize
	std::atomic<unsigned> numCPUFallbacks{0}; // depth-map estimations the GPU failed or can not do
};
/*----------------------------------------------------------------*/

struct MVS_API DenseDepthMapData {
	Scene& scene;
	IIndexArr images;
	IIndexArr neighborsMap;
	DepthMapsData depthMaps;
	volatile Thread::safe_t idxImage;
	SEACAVE::EventQueue events; // internal events queue (processed by the working threads)
	Semaphore sem;
	CAutoPtr<Util::Progress> progress;
	int nEstimationGeometricIter;
	int nFusionMode;
	float fSampleMeshNeighbors;
	// atomic shutdown latch for an estimate phase, reset to 0 before each phase:
	// the first worker to reach the end-of-work branch increments it from 0 to 1
	// and enqueues exactly one EVT_CLOSE per worker. Keeps the EVT_CLOSE count
	// balanced so the queue ends empty (see DenseReconstructionEstimate), which is
	// what lets a non-empty queue stay a reliable failure signal.
	volatile Thread::safe_t nClosing;
	// outcome of the confidence recalibration integrated into the last geometric-consistency
	// iteration, counted per depth-map: done on the GPU, done on the CPU (GPU-error fallback), failed
	volatile Thread::safe_t nConfAdjustedGPU, nConfAdjustedCPU, nConfAdjustFailed;
	STEREO::SemiGlobalMatcher sgm;
	// number of workers in the dense-reconstruction ThreadPool, set by Scene::ComputeDepthMaps once the size of
	// the GPU pool is known; the first one to run out of work sends EVT_CLOSE to each of them
	unsigned nDenseWorkers;

	DenseDepthMapData(Scene& _scene, int _nFusionMode=0, float _fSampleMeshNeighbors=0);
	~DenseDepthMapData();

	void SignalCompleteDepthmapFilter();
};
/*----------------------------------------------------------------*/

} // namespace MVS

#endif
