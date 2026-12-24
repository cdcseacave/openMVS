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
#if defined(_USE_CUDA) || defined(_USE_METAL) || defined(_USE_OPENCL)
#include <condition_variable>
#include <mutex>
#endif


// S T R U C T S ///////////////////////////////////////////////////

namespace MVS {

// Forward declarations
class MVS_API Scene;
#ifdef _USE_CUDA
namespace CUDA {
class PatchMatch;
} // namespace CUDA
#endif // _USE_CUDA
#ifdef _USE_METAL
namespace METAL {
class PatchMatch;
} // namespace METAL
#endif // _USE_METAL
#ifdef _USE_OPENCL
namespace CL {
class PatchMatch;
} // namespace CL
#endif // _USE_OPENCL

#if defined(_USE_CUDA) || defined(_USE_METAL) || defined(_USE_OPENCL)
// Slot-leased pool of GPU PatchMatch instances shared across host workers.
// Releasing a lease before a CPU fallback lets sibling workers keep the GPU busy,
// and running poolSize + 1 host threads overlaps view I/O with kernel execution.
template <typename T>
class GPUWorkerPool
{
public:
	class Lease {
	public:
		Lease(GPUWorkerPool& pool, unsigned slot) : pPool(&pool), nSlot(slot) {}
		~Lease() { Release(); }
		Lease(const Lease&) = delete;
		Lease& operator=(const Lease&) = delete;
		Lease(Lease&& other) noexcept : pPool(other.pPool), nSlot(other.nSlot) { other.pPool = nullptr; }
		Lease& operator=(Lease&& other) noexcept {
			if (this != &other) {
				Release();
				pPool = other.pPool;
				nSlot = other.nSlot;
				other.pPool = nullptr;
			}
			return *this;
		}
		T* operator->() const { ASSERT(pPool); return pPool->instances[nSlot].get(); }
		T& operator*() const { ASSERT(pPool); return *pPool->instances[nSlot]; }
		void Release() {
			if (pPool) {
				pPool->ReleaseSlot(nSlot);
				pPool = nullptr;
			}
		}
	private:
		GPUWorkerPool* pPool;
		unsigned nSlot;
	};

	GPUWorkerPool() = default;
	GPUWorkerPool(const GPUWorkerPool&) = delete;
	GPUWorkerPool& operator=(const GPUWorkerPool&) = delete;

	bool Empty() const { return instances.empty(); }
	size_t Size() const { return instances.size(); }
	void Reserve(size_t n) { instances.reserve(n); }
	void Add(std::unique_ptr<T> pInstance) {
		ASSERT(pInstance);
		const unsigned slot((unsigned)instances.size());
		instances.emplace_back(std::move(pInstance));
		freeSlots.push_back(slot);
	}
	void Clear() {
		ASSERT(freeSlots.size() == instances.size());
		instances.clear();
		freeSlots.clear();
	}
	Lease Acquire() {
		ASSERT(!instances.empty());
		std::unique_lock<std::mutex> lock(mutex);
		cv.wait(lock, [this]() { return !freeSlots.empty(); });
		const unsigned slot(freeSlots.back());
		freeSlots.pop_back();
		return Lease(*this, slot);
	}
	template <typename Fn>
	void ForEach(Fn&& fn) {
		ASSERT(freeSlots.size() == instances.size());
		for (auto& pInstance : instances)
			fn(*pInstance);
	}

private:
	void ReleaseSlot(unsigned slot) {
		{
			const std::lock_guard<std::mutex> lock(mutex);
			ASSERT(slot < instances.size() && freeSlots.size() < instances.size());
			freeSlots.push_back(slot);
		}
		cv.notify_one();
	}

	std::vector<std::unique_ptr<T>> instances;
	std::vector<unsigned> freeSlots;
	std::mutex mutex;
	std::condition_variable cv;
};
#endif // _USE_CUDA || _USE_METAL || _USE_OPENCL

// structure used to compute all depth-maps
class MVS_API DepthMapsData
{
public:
	DepthMapsData(Scene& _scene);
	~DepthMapsData();

	// pmCUDAPool holds move-only std::unique_ptrs; explicitly forbid copy so the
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
	#if defined(_USE_CUDA) || defined(_USE_METAL) || defined(_USE_OPENCL)
	// Per-image CPU fallback after a GPU failure or unsupported view; serialized because
	// EstimateDepthMapCPU shares coords and prevDepthMapSize, and counted per pass.
	bool EstimateDepthMapCPUFallback(IIndex idxImage, int nGeometricIter);
	#endif

	#ifdef _USE_CUDA
	// Construct poolSize PatchMatch instances ready for the depth-map phase;
	// returns false if no CUDA device can be used (caller falls back to CPU).
	bool AllocateCudaPool(unsigned poolSize);
	// Tear down per-instance state and re-init for the geometric-consistency phase.
	void ReinitCudaPoolForGeom();
	#endif // _USE_CUDA

	#ifdef _USE_METAL
	// Construct poolSize Metal PatchMatch instances; returns false if no Metal
	// device is available (caller falls back to CPU).
	bool AllocateMetalPool(unsigned poolSize);
	// Re-init each instance for the geometric-consistency phase.
	void ReinitMetalPoolForGeom();
	#endif // _USE_METAL

	#ifdef _USE_OPENCL
	// Construct poolSize OpenCL PatchMatch instances sharing the device, each with its device
	// buffers reserved for depth-maps of at most maxViews views of at most maxLayer (references
	// of at most maxRef), and confidence buffers when bConfidence is true.
	bool AllocateCLPool(unsigned poolSize, const cv::Size& maxLayer, IIndex maxViews, const cv::Size& maxRef, bool bConfidence);
	// Re-init each instance for the geometric-consistency phase.
	void ReinitCLPoolForGeom();
	#endif // _USE_OPENCL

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
	// whether the GPU estimating the depth-maps (CUDA, Metal or OpenCL) also recalibrates their confidence:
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

	#ifdef _USE_CUDA
	// Slot-leased CUDA/HIP PatchMatch pool; host prep and result unpack run in
	// parallel while the global event chain orders __constant__ memory accesses.
	GPUWorkerPool<MVS::CUDA::PatchMatch> pmCUDAPool;
	#endif // _USE_CUDA

	#ifdef _USE_METAL
	// Slot-leased Metal PatchMatch pool; no global serialization needed.
	GPUWorkerPool<MVS::METAL::PatchMatch> pmMetalPool;
	#endif // _USE_METAL

	#ifdef _USE_OPENCL
	// Slot-leased OpenCL PatchMatch pool; each instance owns its queue, programs and buffers.
	GPUWorkerPool<MVS::CL::PatchMatch> pmCLPool;
	#endif // _USE_OPENCL

	#if defined(_USE_CUDA) || defined(_USE_METAL) || defined(_USE_OPENCL)
	// Serializes per-image CPU fallbacks across concurrent GPU workers and counts them per pass.
	mutable std::mutex mtxCPUFallback;
	volatile Thread::safe_t nGPUFallback;
	#endif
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
	// number of workers in the dense-reconstruction ThreadPool; set by
	// DenseReconstruction once the CUDA pool size is known. Used by the worker
	// EVT_PROCESSIMAGE handler to broadcast EVT_CLOSE to all sibling workers
	// (the old single-EVT_CLOSE pattern hung when nWorkers > 2).
	unsigned nDenseWorkers;

	DenseDepthMapData(Scene& _scene, int _nFusionMode=0, float _fSampleMeshNeighbors=0);
	~DenseDepthMapData();

	void SignalCompleteDepthmapFilter();
};
/*----------------------------------------------------------------*/

} // namespace MVS

#endif
