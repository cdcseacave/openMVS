/*
* PatchMatchCL.cpp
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

#include "Common.h"
#include "PatchMatchCL.h"
#include "DepthMap.h"

#ifdef _USE_OPENCL

#include "CLDevice.h"
#include "PatchMatchCL_cl.h" // kPatchMatchCL: the embedded PatchMatchCL.cl
#include "ConfidenceCL_cl.h" // kConfidenceCL: the embedded ConfidenceCL.cl

#include <deque>
#include <numeric>

using namespace MVS;


// D E F I N E S ///////////////////////////////////////////////////

// the work-group of every kernel, 8x8 pixels: a square block reads a smaller area of the neighbor images
// than a row of 64 (ProcessPixel on a Radeon 550X: -20%)
#define CL_GROUP 8

// The estimation kernels run in bands of rows, each its own submission of about BAND_TARGET_MS, as the
// GPU watchdog kills longer ones (2 s on amdgpu). The cost of a row varies with the image content:
//  - from the second half-iteration of a pyramid level on, the time of each block of rows in the previous
//    half-iteration sizes the bands;
//  - in the first one, the bands follow the cost per pixel of the last measured band, starting from the
//    time InitializeScore took on this image times the largest ratio between the two seen by any worker at
//    this width (Device::firstPerInit);
//  - the first band of all covers BAND_FIRST_PIXELS*5/NUM_VIEWS pixels (~200 ms on a Radeon 550X).
#define BAND_TARGET_MS 200.0
#define BAND_FIRST_PIXELS (128*2560)
#define BAND_GROWTH 1.25 // the largest growth between two bands
#define BAND_MIN_BLOCKS 2 // the smallest band, in blocks of CL_GROUP rows

#pragma push_macro("VERBOSE")
#undef VERBOSE
#define VERBOSE(...) LOG(lt, __VA_ARGS__)
DEFINE_LOG_NAME(lt, _T("PtchMtch"));


// S T R U C T S ///////////////////////////////////////////////////

namespace {

// the kernels' View (PatchMatchCL.cl): a view relative to the reference
struct ClView {
	float fx, fy, cx, cy;
	float R[9], t[3], C[3];
	int32_t width, height;
	uint32_t imageLayer, depthLayer;
};
static_assert(sizeof(ClView) == 92, "layout of the View of PatchMatchCL.cl");
constexpr uint32_t NO_LAYER(0xffffffffu); // a view without depth-map

// the kernels' Params (PatchMatchCL.cl)
struct ClParams {
	float fDepthMin, fDepthMax;
	int32_t nInitTopK, bLowResProcessed;
	float fThresholdKeepCost;
};
static_assert(sizeof(ClParams) == 20, "layout of the Params of PatchMatchCL.cl");

// the kernels' ConfParams (ConfidenceCL.cl)
struct ClConfParams {
	float fx, fy, cx, cy;
	float invFx, invFy;
	int32_t width, height;
	int32_t hasNormal, confFromCost, hasKeep;
	float s, tau, kPrior, w0, confFloor;
	float minConfidence, thDepth;
	float lambdaViol, violMargin;
	float epsConf;
};
static_assert(sizeof(ClConfParams) == 84, "layout of the ConfParams of ConfidenceCL.cl");

// the kernels' ConfNeighbor (ConfidenceCL.cl)
struct ClConfNeighbor {
	float A[9], b[3], Rrel[9], cn[3];
	int32_t width, height;
	int32_t hasConf, hasNormal;
};
static_assert(sizeof(ClConfNeighbor) == 112, "layout of the ConfNeighbor of ConfidenceCL.cl");

inline int NumBlocks(int rows) { return (rows + CL_GROUP - 1) / CL_GROUP; }
inline size_t RoundToGroup(int items) { return (size_t)NumBlocks(items) * CL_GROUP; }

// waits for the commands in flight before the host memory they read and write goes away
struct QueueFinisher {
	const cl_command_queue queue;
	~QueueFinisher() { clFinish(queue); }
};

} // namespace


bool CL::Capacity::Extend(const Capacity& other)
{
	const Capacity old(*this);
	layer = cv::Size(MAXF(layer.width, other.layer.width), MAXF(layer.height, other.layer.height));
	ref = cv::Size(MAXF(ref.width, other.ref.width), MAXF(ref.height, other.ref.height));
	numImages = MAXF(numImages, other.numImages);
	bGeomConsistency |= other.bGeomConsistency;
	bConfidence |= other.bConfidence;
	return layer != old.layer || ref != old.ref || numImages != old.numImages ||
		bGeomConsistency != old.bGeomConsistency || bConfidence != old.bConfidence;
}

size_t CL::Capacity::DeviceMemory() const
{
	// the image arrays, an eighth more than their texels for the tiling (6% on radeonsi/Polaris)
	const size_t numLayers(bGeomConsistency ? 2*numImages - 1 : numImages);
	size_t bytes(numLayers * layer.area() * sizeof(float) * 9 / 8);
	// per pixel of the reference: the planes, the costs, RNG states, selected views and low-resolution depths
	const size_t area(ref.area());
	bytes += area * (sizeof(cl_float4) + 4*sizeof(float));
	// the state, the depth, normal and confidence of a neighbor, and a bit of the ignore mask
	if (bConfidence)
		bytes += area * (2*sizeof(cl_float4) + sizeof(float)) + area/8;
	return bytes;
}


struct CL::PatchMatch::Impl {
	// The kernels are not shared between the workers: on GPUs before GFX11 radeonsi (Mesa 26.2) patches the
	// scratch address of the queue into the shader binary, so a program used by several queues is uploaded
	// again at every switch between them, outside of any lock (a rare crash in si_launch_grid).
	struct Kernels {
		Program program;
		Kernel initializeScore, processPixel, filterPlanes, upscalePlanes;
		std::map<int,double> bandPixels; // by reference width: the pixels of the next band
	};

	// the device buffers, as large as the capacity
	struct Buffers {
		Mem images, depths; // image arrays: one layer per view, one per neighbor depth-map
		Mem views, params;
		// one value per pixel of the reference; the costs also hold the planes of a sub-resolution
		Mem planes, costs, randStates, selectedViews, lowDepths;
		Mem indexMaps; // UpscalePlanes: the source column of each column, then the source row of each row
		// ConfidenceCL.cl: K, Pconf, V and the prior of each reference pixel, the ignore mask of the reference, and
		// the depths and the normals followed by the confidences of one neighbor at a time
		Mem confState, confKeep, confNbDepths, confNbNormalsConfs;
	};

	const std::shared_ptr<Device> dev;
	Queue queue;
	std::map<std::pair<int,bool>, Kernels> kernels; // by number of neighbor views and geometric consistency
	Program confProgram;
	Kernel confPrior, confSweep, confPosterior;
	Capacity capacity;
	Buffers buffers;
	std::vector<cl_float4> hostPlanes; // staging of the planes: the normal and the depth of each pixel
	double longestBandMs = 0; // of the current pass

	bool valid = false;

	Impl() : dev(AcquireDevice()) {
		if (!dev)
			return;
		// the band heights follow the measured time
		queue = dev->CreateQueue(CL_QUEUE_PROFILING_ENABLE);
		confProgram = dev->BuildProgram(std::string(), kConfidenceCL);
		// the smallest estimation kernels tell if the device can build them
		valid = queue && confProgram &&
			(confPrior = Device::CreateKernel(confProgram, "ConfidencePrior")) &&
			(confSweep = Device::CreateKernel(confProgram, "ConfidenceSweep")) &&
			(confPosterior = Device::CreateKernel(confProgram, "ConfidencePosterior")) &&
			GetKernels(1, true) != NULL;
	}

	// the kernels for the given number of neighbor views, built at the first use; NULL on failure
	Kernels* GetKernels(int numViews, bool bGeomConsistency) {
		Kernels& k(kernels[std::make_pair(numViews, bGeomConsistency)]);
		if (k.program)
			return &k;
		// the constants shared by all the estimators reach the kernels as build options
		Program program(dev->BuildProgram(String::FormatString("-DNUM_VIEWS=%d -DGEOM=%d "
			"-DfMinRefVariance=%.9ef -DfMinVarianceProduct=%.9ef -DfDepthPriorMaxVar=%.9ef -DfDepthPriorSigma=%.9ef -DfEstimationGeometricWeight=%.9ef",
			numViews, bGeomConsistency ? 1 : 0, PatchMatchConstants::fMinRefVariance, PatchMatchConstants::fMinVarianceProduct,
			PatchMatchConstants::fDepthPriorMaxVar, PatchMatchConstants::fDepthPriorSigma, PatchMatchConstants::fEstimationGeometricWeight), kPatchMatchCL));
		if (!program ||
			!(k.initializeScore = Device::CreateKernel(program, "InitializeScore")) ||
			!(k.processPixel = Device::CreateKernel(program, "ProcessPixel")) ||
			!(k.filterPlanes = Device::CreateKernel(program, "FilterPlanes")) ||
			!(k.upscalePlanes = Device::CreateKernel(program, "UpscalePlanes")))
			return NULL;
		k.program = std::move(program);
		return &k;
	}


	// whether the buffers of these depth-maps are within the limits of the device (one allocation each)
	bool Fits(const Capacity& c) const {
		return (size_t)c.layer.width <= dev->maxImageWidth && (size_t)c.layer.height <= dev->maxImageHeight && (size_t)c.numImages <= dev->maxImageLayers &&
			(cl_ulong)c.layer.area() * c.numImages * sizeof(float) <= dev->maxAlloc && (cl_ulong)c.ref.area() * sizeof(cl_float4) <= dev->maxAlloc;
	}

	// make the buffers hold also the given depth-maps
	bool Reserve(const Capacity& need) {
		Capacity c(capacity);
		if (!c.Extend(need))
			return true;
		if (!Fits(c))
			c = need;
		ReleaseBuffers();
		const size_t area(c.ref.area());
		// the planes of the largest sub-resolution, of at most (w/2+1)*(h/2+1) pixels
		const size_t costsSize(MAXF(sizeof(float)*area, sizeof(cl_float4)*(size_t)(c.ref.width/2 + 1)*(size_t)(c.ref.height/2 + 1)));
		// the photometric kernels take an array of a single texel for the depth-maps they never read
		Buffers& b(buffers);
		if (!(b.images = dev->CreateImageArray(c.layer, c.numImages)) ||
			!(b.depths = c.bGeomConsistency ? dev->CreateImageArray(c.layer, c.numImages - 1) : dev->CreateImageArray(cv::Size(1,1), 1)) ||
			!(b.views = dev->CreateBuffer(CL_MEM_READ_ONLY, sizeof(ClView)*c.numImages)) ||
			!(b.params = dev->CreateBuffer(CL_MEM_READ_ONLY, sizeof(ClParams))) ||
			!(b.planes = dev->CreateBuffer(CL_MEM_READ_WRITE, sizeof(cl_float4)*area)) ||
			!(b.costs = dev->CreateBuffer(CL_MEM_READ_WRITE, costsSize)) ||
			!(b.randStates = dev->CreateBuffer(CL_MEM_READ_WRITE, sizeof(uint32_t)*area)) ||
			!(b.selectedViews = dev->CreateBuffer(CL_MEM_READ_WRITE, sizeof(uint32_t)*area)) ||
			!(b.lowDepths = dev->CreateBuffer(CL_MEM_READ_WRITE, sizeof(float)*area)) ||
			!(b.indexMaps = dev->CreateBuffer(CL_MEM_READ_ONLY, sizeof(cl_int)*(c.ref.width + c.ref.height))) ||
			(c.bConfidence && (
				!(b.confState = dev->CreateBuffer(CL_MEM_READ_WRITE, sizeof(cl_float4)*area)) ||
				!(b.confKeep = dev->CreateBuffer(CL_MEM_READ_ONLY, sizeof(uint32_t)*((area + 31)/32))) ||
				!(b.confNbDepths = dev->CreateBuffer(CL_MEM_READ_ONLY, sizeof(float)*area)) ||
				!(b.confNbNormalsConfs = dev->CreateBuffer(CL_MEM_READ_ONLY, 4*sizeof(float)*area))))) {
			ReleaseBuffers();
			return false;
		}
		hostPlanes.resize(area);
		capacity = c;
		DEBUG_EXTRA("OpenCL PatchMatch: device buffers for %d views of up to %dx%d, references up to %dx%d%s (%.0f MiB)",
			c.numImages, c.layer.width, c.layer.height, c.ref.width, c.ref.height, c.bConfidence ? ", with the confidence recalibration" : "",
			(double)c.DeviceMemory()/(1024*1024));
		return true;
	}

	void ReleaseBuffers() {
		buffers = Buffers();
		capacity = Capacity();
	}

	bool Write(const Mem& buffer, const void* data, size_t size, cl_bool blocking = CL_TRUE, size_t offset = 0) const {
		CL_TRY(clEnqueueWriteBuffer(queue.get(), buffer.get(), blocking, offset, size, data, 0, NULL, NULL));
		return true;
	}
	bool WriteLayer(const Mem& array, uint32_t layer, const cv::Mat1f& image) const {
		const size_t origin[] = {0, 0, layer}, region[] = {(size_t)image.cols, (size_t)image.rows, 1};
		CL_TRY(clEnqueueWriteImage(queue.get(), array.get(), CL_TRUE, origin, region, image.step[0], 0, image.data, 0, NULL, NULL));
		return true;
	}
	// start reading a buffer, to be waited for by Wait()
	bool Read(const Mem& buffer, void* data, size_t size, Event& done) const {
		cl_event event;
		CL_TRY(clEnqueueReadBuffer(queue.get(), buffer.get(), CL_FALSE, 0, size, data, 0, NULL, &event));
		done.reset(event);
		CL_TRY(clFlush(queue.get()));
		return true;
	}
	static bool Wait(const Event& done) {
		const cl_event event(done.get());
		CL_TRY(clWaitForEvents(1, &event));
		return true;
	}
	// start a kernel over the given pixels, rounded up to whole work-groups (the kernels skip the excess)
	bool Launch(const Kernel& kernel, int cols, int rows, Event* done = NULL) const {
		const size_t local[] = {CL_GROUP, CL_GROUP}, global[] = {RoundToGroup(cols), RoundToGroup(rows)};
		cl_event event;
		CL_TRY(clEnqueueNDRangeKernel(queue.get(), kernel.get(), 2, NULL, global, local, 0, NULL, done ? &event : NULL));
		if (done)
			done->reset(event);
		CL_TRY(clFlush(queue.get()));
		return true;
	}

	// upload the views of a pyramid level: the cameras relative to the reference, their centers subtracted in
	// double precision, the images and the neighbor depth-maps
	bool UploadViews(const DepthData& depthData, bool bGeomConsistency) const {
		const Camera& cameraRef(depthData.GetView().camera);
		const SEACAVE::Matrix3x3f RrefT(SEACAVE::Matrix3x3f(cameraRef.R).t());
		std::vector<ClView> views(depthData.images.size());
		uint32_t numDepthLayers(0);
		FOREACH(i, depthData.images) {
			const DepthData::ViewData& view(depthData.images[i]);
			const SEACAVE::Matrix3x3f K(view.camera.K), Rview(view.camera.R);
			const SEACAVE::Matrix3x3f R(Rview * RrefT);
			const SEACAVE::Point3f t(Rview * SEACAVE::Point3f(cameraRef.C - view.camera.C));
			// the geometric consistency of the kernels relies on the center matching the rounded R and t
			const SEACAVE::Point3f C(-(SEACAVE::Matrix3x3(R).t() * SEACAVE::Point3(t)));
			ClView& v(views[i]);
			v.fx = K(0,0); v.fy = K(1,1); v.cx = K(0,2); v.cy = K(1,2);
			std::copy_n(R.val, 9, v.R);
			std::copy_n(t.ptr(), 3, v.t);
			std::copy_n(C.ptr(), 3, v.C);
			v.width = view.image.cols;
			v.height = view.image.rows;
			v.imageLayer = i;
			v.depthLayer = NO_LAYER;
			if (!WriteLayer(buffers.images, i, view.image))
				return false;
			if (bGeomConsistency && i > 0 && !view.depthMap.empty()) {
				DepthMap depthMap(view.depthMap);
				if (depthMap.size() != view.image.size()) // a neighbor image scaled onto its uniform grid
					Image::ResizeUniform(depthMap, depthMap, view.image.size(), cv::INTER_LINEAR);
				v.depthLayer = numDepthLayers++;
				if (!WriteLayer(buffers.depths, v.depthLayer, depthMap))
					return false;
			}
		}
		return Write(buffers.views, views.data(), sizeof(ClView)*views.size());
	}

	bool UploadParams(const Params& params) const {
		const ClParams p = {params.fDepthMin, params.fDepthMax, params.nInitTopK, params.bLowResProcessed ? 1 : 0, params.fThresholdKeepCost};
		return Write(buffers.params, &p, sizeof(p));
	}

	// upload the depth and normal maps (each may be empty) as planes
	bool UploadPlanes(const DepthMap& depthMap, const NormalMap& normalMap, const cv::Size& size) {
		cl_float4* plane(hostPlanes.data());
		for (int r = 0; r < size.height; ++r) {
			for (int c = 0; c < size.width; ++c) {
				const Normal n(normalMap.empty() ? Normal::ZERO : normalMap(r,c));
				*plane++ = cl_float4{{n.x, n.y, n.z, depthMap.empty() ? 0.f : depthMap(r,c)}};
			}
		}
		return Write(buffers.planes, hostPlanes.data(), sizeof(cl_float4)*size.area());
	}

	// scale the planes of the previous pyramid level to the next one on the device, their depths being its
	// prior; the index maps come from cv::resize, which scales the planes of the other backends
	bool UpscalePlanes(const Kernels& k, const cv::Size& prevSize, const cv::Size& size) const {
		const auto scaleIndices([](int prevLength, int length, cl_int* map) {
			cv::Mat1i indices(1, prevLength);
			std::iota(indices.begin(), indices.end(), 0);
			cv::Mat1i scaled(1, length, map);
			cv::resize(indices, scaled, scaled.size(), 0, 0, cv::INTER_NEAREST);
		});
		std::vector<cl_int> maps(size.width + size.height);
		scaleIndices(prevSize.width, size.width, maps.data());
		scaleIndices(prevSize.height, size.height, maps.data() + size.width);
		if (!Write(buffers.indexMaps, maps.data(), sizeof(cl_int)*maps.size()))
			return false;
		CL_TRY(clEnqueueCopyBuffer(queue.get(), buffers.planes.get(), buffers.costs.get(), 0, 0, sizeof(cl_float4)*prevSize.area(), 0, NULL, NULL));
		return SetArgs(k.upscalePlanes, 0, buffers.costs, prevSize.width, buffers.indexMaps, size.width, size.height, buffers.planes, buffers.lowDepths) &&
			Launch(k.upscalePlanes, size.width, size.height);
	}

	// run a kernel, whose argument argRow is the first row to process, over the reference in bands of rows
	// (see BAND_TARGET_MS), two of them queued at a time; cols are the work-items of a row
	//  - bandPixels: the pixels of the next band
	//  - blockMs: if given, the measured bands update bandPixels, and the times of the blocks of rows, those of
	//    the previous pass if not empty, are replaced with the ones of this pass
	// totalMs receives the time of the kernel
	bool RunBands(const Kernel& kernel, cl_uint argRow, int cols, const cv::Size& size, double& bandPixels, double& totalMs, std::vector<double>* blockMs = NULL) {
		struct Band { int block, numBlocks; Event done; };
		std::deque<Band> bands;
		const int numBlocks(NumBlocks(size.height));
		std::vector<double> prevMs;
		if (blockMs) {
			prevMs.swap(*blockMs);
			blockMs->resize(numBlocks);
		}
		totalMs = 0;
		const auto finishBand([&]() {
			const Band band(std::move(bands.front()));
			bands.pop_front();
			if (!Wait(band.done))
				return false;
			cl_ulong start, end;
			CL_TRY(clGetEventProfilingInfo(band.done.get(), CL_PROFILING_COMMAND_START, sizeof(start), &start, NULL));
			CL_TRY(clGetEventProfilingInfo(band.done.get(), CL_PROFILING_COMMAND_END, sizeof(end), &end, NULL));
			const double ms(MAXF((double)(end - start)*1e-6, 1e-3)); // at least a tick of the timer
			totalMs += ms;
			longestBandMs = MAXF(longestBandMs, ms);
			if (blockMs) {
				const double pixels((double)MINF(band.numBlocks*CL_GROUP, size.height - band.block*CL_GROUP) * size.width);
				bandPixels = MINF(pixels*BAND_TARGET_MS/ms, MAXF(bandPixels, pixels*BAND_GROWTH));
				std::fill_n(blockMs->begin() + band.block, band.numBlocks, ms/band.numBlocks);
			}
			return true;
		});
		for (int block = 0; block < numBlocks; ) {
			int num;
			if (prevMs.empty()) {
				num = MAXF((int)(bandPixels/size.width)/CL_GROUP, BAND_MIN_BLOCKS);
			} else {
				num = 0;
				for (double ms = 0; block+num < numBlocks && (num < BAND_MIN_BLOCKS || ms+prevMs[block+num] <= BAND_TARGET_MS); ++num)
					ms += prevMs[block+num];
			}
			num = MINF(num, numBlocks - block);
			bands.push_back(Band{block, num, Event()});
			if (!SetArgs(kernel, argRow, (cl_int)(block*CL_GROUP)) || !Launch(kernel, cols, num*CL_GROUP, &bands.back().done))
				return false;
			if (bands.size() == 2 && !finishBand())
				return false;
			block += num;
		}
		return finishBand();
	}

	// estimate a pyramid level: InitializeScore, the red-black iterations, FilterPlanes
	bool RunLevel(Kernels& k, const Params& params, const cv::Size& size) {
		const Buffers& b(buffers);
		if (!SetArgs(k.initializeScore, 0, b.views, b.params, b.images, b.depths, b.planes, b.lowDepths, b.costs, b.randStates, b.selectedViews) ||
			!SetArgs(k.processPixel, 0, b.views, b.params, b.images, b.depths, b.planes, b.lowDepths, b.costs, b.randStates, b.selectedViews) ||
			!SetArgs(k.filterPlanes, 0, b.views, b.params, b.planes, b.costs, b.selectedViews))
			return false;
		double& bandPixels(k.bandPixels.emplace(size.width, (double)BAND_FIRST_PIXELS*5/params.nNumViews).first->second);
		double initMs, ms;
		if (!RunBands(k.initializeScore, 9, size.width, size, bandPixels, initMs))
			return false;
		{
			const std::lock_guard<std::mutex> lock(dev->mutex);
			const auto ratio(dev->firstPerInit.find(size.width));
			if (ratio != dev->firstPerInit.end())
				bandPixels = BAND_TARGET_MS * size.area() / (ratio->second * initMs);
		}
		std::vector<double> blockMs;
		for (cl_int iter = 0; iter < params.nEstimationIters; ++iter) {
			for (cl_int parity = 0; parity < 2; ++parity) { // black, then red
				if (!SetArgs(k.processPixel, 9, iter, parity) ||
					!RunBands(k.processPixel, 11, (size.width + 1)/2, size, bandPixels, ms, &blockMs))
					return false;
				if (iter == 0 && parity == 0) {
					const std::lock_guard<std::mutex> lock(dev->mutex);
					double& ratio(dev->firstPerInit[size.width]);
					ratio = MAXF(ratio, ms/initMs);
				}
			}
		}
		return params.fThresholdKeepCost <= 0 || RunBands(k.filterPlanes, 5, size.width, size, bandPixels, ms);
	}

	// start the confidence recalibration (ConfidenceCL.cl) of the reference in the planes and costs buffers
	// (its costs, or its confidences if !confFromCost) and the read-back of the result; the maps of the
	// request, the ignore mask keep (NULL if none) and confOut are in use until done
	bool StartConfidence(const cv::Size& size, bool hasNormal, bool confFromCost, const BitMatrix* keep, const ConfAdjustRequest& request, float* confOut, Event& done) const {
		const ConfRefine::Params& rp(request.params);
		const ClConfParams p = {
			request.fx, request.fy, request.cx, request.cy,
			1.f/request.fx, 1.f/request.fy,
			size.width, size.height,
			hasNormal ? 1 : 0, confFromCost ? 1 : 0, keep ? 1 : 0,
			rp.s, rp.tau, rp.kPrior, rp.w0, rp.confFloor,
			rp.minConfidence, rp.thDepth,
			rp.lambdaViol, rp.violMargin,
			rp.epsConf
		};
		const Buffers& b(buffers);
		// the bits of the mask in row-major order, read as 32-bit words (as the cells of a little-endian host)
		if (keep && !Write(b.confKeep, keep->data, sizeof(uint32_t)*(((size_t)size.area() + 31)/32), CL_FALSE))
			return false;
		if (!SetArgs(confPrior, 0, b.planes, b.confKeep, p, b.confState) || !Launch(confPrior, size.width, size.height))
			return false;
		for (const ConfNeighborHost& nb: request.neighbors) {
			ClConfNeighbor n;
			std::copy_n(nb.A, 9, n.A);
			std::copy_n(nb.b, 3, n.b);
			std::copy_n(nb.Rrel, 9, n.Rrel);
			std::copy_n(nb.cn, 3, n.cn);
			n.width = nb.width;
			n.height = nb.height;
			n.hasConf = nb.conf ? 1 : 0;
			n.hasNormal = nb.normal ? 1 : 0;
			// the queue runs in order: the sweep of the previous neighbor is done with the buffers
			const size_t mapSize(sizeof(float)*nb.width*nb.height);
			if (!Write(b.confNbDepths, nb.depth, mapSize, CL_FALSE) ||
				(nb.normal && !Write(b.confNbNormalsConfs, nb.normal, 3*mapSize, CL_FALSE)) ||
				(nb.conf && !Write(b.confNbNormalsConfs, nb.conf, mapSize, CL_FALSE, 3*mapSize)) ||
				!SetArgs(confSweep, 0, b.planes, b.confKeep, p, n, b.confNbDepths, b.confNbNormalsConfs, b.confState) ||
				!Launch(confSweep, size.width, size.height))
				return false;
		}
		return SetArgs(confPosterior, 0, b.planes, b.confKeep, p, b.confState, b.costs) &&
			Launch(confPosterior, size.width, size.height) &&
			Read(b.costs, confOut, sizeof(float)*size.area(), done);
	}

	bool EstimateDepthMap(Params& params, const PlatformArr& platforms, DepthData& depthData, const ConfAdjustRequest* pConfRequest);
	bool AdjustConfidence(DepthData& depthData, const ConfAdjustRequest& request);
};
/*----------------------------------------------------------------*/

// the flow of CUDA::PatchMatch::EstimateDepthMap for pinhole views
bool CL::PatchMatch::Impl::EstimateDepthMap(Params& params, const PlatformArr& platforms, DepthData& depthData, const ConfAdjustRequest* pConfRequest)
{
	Kernels* const pKernels(GetKernels(params.nNumViews, params.bGeomConsistency));
	if (pKernels == NULL)
		return false;
	// multi-resolution: the planes stay on the device between the levels
	const unsigned totalScaleNumber(params.bGeomConsistency ? 0u : OPTDENSE::nSubResolutionLevels);
	cv::Size size;
	for (unsigned scaleNumber = totalScaleNumber+1; scaleNumber-- > 0; ) {
		const DepthData scaledDepthData(DepthMapsData::ScaleDepthData(depthData, 1.f/POWI(2, scaleNumber)));
		const cv::Size prevSize(size);
		size = scaledDepthData.GetView().image.size();
		params.bLowResProcessed = scaleNumber < totalScaleNumber;
		params.fThresholdKeepCost = DepthEstimatorBase::GetThresholdKeepCost(scaleNumber, totalScaleNumber, params.bGeomConsistency);
		if (!UploadViews(scaledDepthData, params.bGeomConsistency) || !UploadParams(params) ||
			!(params.bLowResProcessed ? UpscalePlanes(*pKernels, prevSize, size) : UploadPlanes(scaledDepthData.depthMap, scaledDepthData.normalMap, size)) ||
			!RunLevel(*pKernels, params, size))
			return false;
	}

	// read the estimates; the confidence is recalibrated on the device while the maps read before it are unpacked
	BitMatrix mask;
	const bool bMasked(DepthEstimatorBase::ImportIgnoreMask(*depthData.GetView().pImageData, platforms, size, OPTDENSE::nIgnoreMaskLabel, mask));
	DepthMap depthMap(size);
	NormalMap normalMap(size);
	ConfidenceMap confMap(size);
	ViewsMap viewsMap(size);
	const QueueFinisher finisher{queue.get()};
	Event planesRead, viewsRead, confRead;
	if (!Read(buffers.planes, hostPlanes.data(), sizeof(cl_float4)*size.area(), planesRead) ||
		!Read(buffers.selectedViews, viewsMap.getData(), sizeof(uint32_t)*size.area(), viewsRead) ||
		!(pConfRequest ?
			StartConfidence(size, true, true, bMasked ? &mask : NULL, *pConfRequest, confMap.ptr<float>(), confRead) :
			Read(buffers.costs, confMap.ptr<float>(), sizeof(float)*size.area(), confRead)) ||
		!Wait(planesRead) || !Wait(viewsRead))
		return false;
	const int maxPixelViews(MINF(params.nNumViews, 4));
	const cl_float4* plane(hostPlanes.data());
	for (int r = 0; r < size.height; ++r) {
		for (int c = 0; c < size.width; ++c, ++plane) {
			const Depth depth(plane->s[3]);
			ASSERT(ISFINITE(depth));
			depthMap(r,c) = depth;
			normalMap(r,c) = Normal(plane->s[0], plane->s[1], plane->s[2]);
			ViewsID& views(viewsMap(r,c));
			views = DepthEstimatorBase::UnpackViews(depth > 0 ? *reinterpret_cast<const uint32_t*>(views.val) : 0u, maxPixelViews);
		}
	}
	if (!Wait(confRead))
		return false;
	if (!pConfRequest) {
		// the ZNCC cost in [0,2], 0 the best, to a confidence in [0,1], 1 the best
		for (float& conf: confMap)
			conf = conf >= 1.f ? 0.f : 1.f - conf;
	}

	depthData.depthMap = std::move(depthMap);
	depthData.normalMap = std::move(normalMap);
	depthData.confMap = std::move(confMap);
	depthData.viewsMap = std::move(viewsMap);
	if (bMasked)
		depthData.ApplyIgnoreMask(mask);
	return true;
}

bool CL::PatchMatch::Impl::AdjustConfidence(DepthData& depthData, const ConfAdjustRequest& request)
{
	const cv::Size size(depthData.depthMap.size());
	ConfidenceMap confMap(size);
	const QueueFinisher finisher{queue.get()};
	Event confRead;
	if (!UploadPlanes(depthData.depthMap, depthData.normalMap, size) ||
		!Write(buffers.costs, depthData.confMap.ptr<float>(), sizeof(float)*size.area()) ||
		!StartConfidence(size, !depthData.normalMap.empty(), false, NULL, request, confMap.ptr<float>(), confRead) ||
		!Wait(confRead))
		return false;
	depthData.confMap = std::move(confMap);
	return true;
}
/*----------------------------------------------------------------*/


CL::PatchMatch::PatchMatch()
	:
	impl(new Impl)
{
}

CL::PatchMatch::~PatchMatch()
{
	Release();
	delete impl;
}

bool CL::PatchMatch::IsValid() const
{
	return impl->valid;
}

void CL::PatchMatch::Init(bool bGeomConsistency)
{
	params.bGeomConsistency = bGeomConsistency;
	params.nEstimationIters = bGeomConsistency ? 1 : OPTDENSE::nEstimationIters;
}

void CL::PatchMatch::Release()
{
	if (impl->longestBandMs > 0)
		DEBUG_EXTRA("OpenCL PatchMatch: longest kernel band %.0f ms (target %.0f ms)", impl->longestBandMs, BAND_TARGET_MS);
	impl->longestBandMs = 0;
}

void CL::PatchMatch::Reserve(const Capacity& capacity)
{
	// if it fails, the buffers are allocated for each depth-map
	if (impl->Fits(capacity))
		impl->Reserve(capacity);
}

bool CL::PatchMatch::EstimateDepthMap(const PlatformArr& platforms, DepthData& depthData, ConfAdjustRequest* pConfRequest)
{
	TD_TIMER_STARTD();
	ASSERT(depthData.images.size() > 1 && depthData.images.size()-1 <= OPTDENSE::MAX_ESTIMATION_NEIGHBORS);
	ASSERT(!pConfRequest || params.bGeomConsistency);
	// what this device can not estimate is left to the CPU
	Capacity need;
	for (const DepthData::ViewData& view: depthData.images) {
		if (view.IsSpherical())
			return false;
		need.Extend(Capacity{view.image.size()});
	}
	need.ref = depthData.GetView().image.size();
	need.numImages = (int)depthData.images.size();
	need.bGeomConsistency = params.bGeomConsistency;
	if (pConfRequest) {
		need.bConfidence = true;
		for (const ConfNeighborHost& nb: pConfRequest->neighbors)
			need.Extend(Capacity{cv::Size(), cv::Size(nb.width, nb.height)});
	}
	if (!impl->Fits(need)) {
		DEBUG("OpenCL PatchMatch: the %d views of up to %dx%d of image %u exceed the limits of the device",
			need.numImages, need.layer.width, need.layer.height, depthData.GetView().GetID());
		return false;
	}
	params.nNumViews = need.numImages-1;
	params.nInitTopK = MINF(Params().nInitTopK, params.nNumViews); // from the default each time: the object is reused
	params.fDepthMin = depthData.dMin;
	params.fDepthMax = depthData.dMax;
	if (!impl->Reserve(need) || !impl->EstimateDepthMap(params, platforms, depthData, pConfRequest)) {
		impl->ReleaseBuffers();
		return false;
	}
	if (pConfRequest)
		pConfRequest->done = true;
	DEBUG_EXTRA("Depth-map for image %3u %s: %dx%d (%s)", depthData.images.front().GetID(),
		depthData.images.size() > 2 ?
			String::FormatString("estimated using %2u images", depthData.images.size()-1).c_str() :
			String::FormatString("with image %3u estimated", depthData.images[1].GetID()).c_str(),
		depthData.depthMap.cols, depthData.depthMap.rows, TD_TIMER_GET_FMT().c_str());
	return true;
}

bool CL::PatchMatch::AdjustConfidence(DepthData& depthData, const ConfAdjustRequest& request)
{
	ASSERT(!depthData.depthMap.empty() && depthData.confMap.size() == depthData.depthMap.size() && depthData.confMap.isContinuous());
	ASSERT(depthData.normalMap.empty() || depthData.normalMap.size() == depthData.depthMap.size());
	ASSERT(request.spherical == depthData.GetView().IsSpherical());
	if (request.spherical)
		return false;
	Capacity need{cv::Size(1,1), depthData.depthMap.size(), 2, false, true};
	for (const ConfNeighborHost& nb: request.neighbors) {
		if (nb.spherical)
			return false;
		need.Extend(Capacity{cv::Size(), cv::Size(nb.width, nb.height)});
	}
	return impl->Fits(need) && impl->Reserve(need) && impl->AdjustConfidence(depthData, request);
}
/*----------------------------------------------------------------*/

bool CL::EvaluateModelMath(std::vector<ModelMathSample>& samples)
{
	const std::shared_ptr<Device> dev(AcquireDevice());
	if (!dev)
		return false;
	const Program program(dev->BuildProgram("-DMODEL_MATH_TEST", ""));
	const Queue queue(dev->CreateQueue(0));
	const size_t size(sizeof(ModelMathSample)*samples.size()), numSamples(samples.size());
	const Mem buffer(dev->CreateBuffer(CL_MEM_READ_WRITE, size));
	if (!program || !queue || !buffer)
		return false;
	const Kernel kernel(Device::CreateKernel(program, "TestModelMath"));
	if (!kernel || !SetArgs(kernel, 0, buffer))
		return false;
	CL_TRY(clEnqueueWriteBuffer(queue.get(), buffer.get(), CL_TRUE, 0, size, samples.data(), 0, NULL, NULL));
	CL_TRY(clEnqueueNDRangeKernel(queue.get(), kernel.get(), 1, NULL, &numSamples, NULL, 0, NULL, NULL));
	CL_TRY(clEnqueueReadBuffer(queue.get(), buffer.get(), CL_TRUE, 0, size, samples.data(), 0, NULL, NULL));
	return true;
}
/*----------------------------------------------------------------*/

#pragma pop_macro("VERBOSE")

#endif // _USE_OPENCL
