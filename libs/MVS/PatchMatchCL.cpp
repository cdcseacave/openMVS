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

#include <atomic>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <tuple>

using namespace MVS;

// the maps all the instances have run on the device (CL::GetCounters)
static std::atomic<size_t> g_numDepthMaps(0), g_numConfidenceMaps(0);


// D E F I N E S ///////////////////////////////////////////////////

// options every program of PatchMatchCL.cl is built with
#define PATCHMATCHCL_BUILD_OPTIONS "-cl-std=CL1.2"

// the work-group of every kernel: 8x8 work-items (one wavefront on AMD GCN); a square block of pixels
// reads a smaller area of the neighbor images than a row of 64 (ProcessPixel on a Radeon 550X: -18..-22%
// against 64x1); the bands are a multiple of its height, except the last one
#define PATCHMATCHCL_GROUP_X 8
#define PATCHMATCHCL_GROUP_Y 8

// the row bands of a pass: each band is its own submission, so that no submission
// comes near the GPU watchdog (2 s on amdgpu); the band height follows the measured time of the
// ProcessPixel bands towards the target. The cost of a row varies with the image content (on pipes
// up to 2.5x between the top and the bottom rows), so from the second half-iteration of a pyramid
// level on, the measured cost per block of rows of the previous half-iteration predicts the bands
// (on pipes within 6% for 99% of the bands); in the first half-iteration the band follows the cost
// per pixel of the last measured band (two bands back, as two are queued), per program (the cost
// grows with the views) and reference width (the cost per pixel grows with the image size: caches),
// shrinking at once and growing by at most a quarter per band; half the target there cost 0.6% on
// pipes (not at the band ends on the GPU: ~0.06 ms each, the bands of the workers do not overlap,
// so a larger target would not pay either). The first bands of a level would so follow the cost of the
// previous image, while a whole half-iteration now takes only one or two bands (pipes: up to 280 ms);
// instead they follow the time InitializeScore took on this image, times the largest ratio of the
// first half-iteration to it seen so far at this reference width by any worker (pipes: 6.4..8.9, the
// same for the photometric and the geometric pass). The first band of a program covers
// PATCHMATCHCL_BAND_FIRST_PIXELS*5/NUM_VIEWS pixels of the reference (~200 ms for 5 views with
// geometric consistency at a width of 2560 on a Radeon 550X at 25 W, before the hardware filtering)
#define PATCHMATCHCL_BAND_TARGET_MS 200.0
#define PATCHMATCHCL_BAND_FIRST_PIXELS (128*2560)
#define PATCHMATCHCL_BAND_GROWTH 1.25
#define PATCHMATCHCL_BAND_MIN_ROWS 16 // a multiple of PATCHMATCHCL_GROUP_Y

#pragma push_macro("VERBOSE")
#undef VERBOSE
#define VERBOSE(...) LOG(lt, __VA_ARGS__)
DEFINE_LOG_NAME(lt, _T("PtchMtch"));


// S T R U C T S ///////////////////////////////////////////////////

namespace {

// the kernels' View (PatchMatchCL.cl): a view relative to the reference
struct ClView {
	float fx, fy, cx, cy;
	float R[9];
	float t[3];
	float C[3];
	int32_t width, height;
	uint32_t imageLayer, depthLayer;
};
static_assert(sizeof(ClView) == 92, "layout of the View of PatchMatchCL.cl");
#define NO_LAYER 0xffffffffu

// the kernels' Params (PatchMatchCL.cl)
struct ClParams {
	float fDepthMin, fDepthMax;
	int32_t nInitTopK, bLowResProcessed;
	float fThresholdKeepCost;
};
static_assert(sizeof(ClParams) == 20, "layout of the Params of PatchMatchCL.cl");

// the kernels' ConfParams (ConfidenceCL.cl), passed by value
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
#if defined(__BYTE_ORDER__) && __BYTE_ORDER__ == __ORDER_BIG_ENDIAN__
#error "the ignore mask (BitMatrix) is uploaded as the 32-bit words of a little-endian host"
#endif

// the kernels' ConfNeighbor (ConfidenceCL.cl), passed by value
struct ClConfNeighbor {
	float A[9], b[3], Rrel[9], cn[3];
	int32_t width, height;
	int32_t hasConf, hasNormal;
};
static_assert(sizeof(ClConfNeighbor) == 112, "layout of the ConfNeighbor of ConfidenceCL.cl");

// the camera models a PatchMatch program serves (its MODEL, see CameraModelsCL.cl): only pinhole views so far,
// a depth-map with a spherical view is estimated on the CPU
enum KernelModel { MODEL_PINHOLE };

// the state the PatchMatch instances (the workers) alive at a time share: the device with its context
// (CLDevice.h), the check that the kernels build, and the band statistics, while each worker owns its queue,
// its programs and kernel objects and its buffers.
// Programs are not shared between workers: rusticl shares the compute state of a kernel build (a program) between
// all queues, each queue has its own radeonsi context with its own scratch buffer, and on GPUs before GFX11
// (Polaris) radeonsi patches the scratch address into the shader binary. A kernel with scratch (ProcessPixel) used
// by several queues is then re-uploaded at every switch between them, and si_launch_grid reads the shader buffer
// outside the lock of that re-upload: a rare SIGSEGV in si_launch_grid (Mesa 26.2; a small stand-alone program
// reproduces it: threads with a queue of their own alternate kernels with and without scratch on one shared program).
// With one program per worker each compute state is bound by one queue only and uploaded once; the builds come
// from the shader cache (~50 ms each).
struct SharedDevice {
	std::shared_ptr<CL::Device> dev;
	bool valid = false;
	std::mutex mutex;
	// the row bands (under mutex): by reference width, the largest ratio of the time of the first
	// half-iteration of a level to that of its InitializeScore seen by any worker
	std::map<int, double> firstPerInit;

	explicit SharedDevice(const std::shared_ptr<CL::Device>& _dev) : dev(_dev) {
		ASSERT(dev && dev->valid);
		// the check that the kernels build on this device, with the smallest configuration (one neighbor view, with
		// the geometric consistency): a failure leaves the instances invalid, so that the CPU takes over; worker
		// program/runtime failures return false and fall back to the CPU per image
		if (const cl_program check = BuildProgram(1, true, MODEL_PINHOLE)) {
			clReleaseProgram(check);
			valid = true;
		}
	}

	// the program of the kernels for numViews neighbor views and a camera model, NULL if it does not build
	cl_program BuildProgram(int numViews, bool bGeom, KernelModel model) {
		const std::string options = String::FormatString("%s -DNUM_VIEWS=%d -DGEOM=%d -DMODEL=%d", PATCHMATCHCL_BUILD_OPTIONS, numViews, bGeom ? 1 : 0, (int)model);
		return dev->BuildProgram(options, kPatchMatchCL, "PatchMatch");
	}
	// a worker's program of the kernels for numViews neighbor views and a camera model (see above why per worker)
	cl_program BuildPatchMatchProgram(int numViews, bool bGeom, KernelModel model) {
		TIMER_START();
		const cl_program prog = BuildProgram(numViews, bGeom, model);
		if (prog == NULL)
			return NULL;
		VERBOSE("OpenCL PatchMatch program for %d views%s built in %.0f ms",
			numViews, bGeom ? " with geometric consistency" : "", (double)TIMER_GET());
		return prog;
	}
	// a worker's program of the confidence kernels
	cl_program BuildConfidenceProgram() {
		TIMER_START();
		const cl_program prog = dev->BuildProgram(PATCHMATCHCL_BUILD_OPTIONS, kConfidenceCL, "confidence");
		if (prog == NULL)
			return NULL;
		VERBOSE("OpenCL confidence program built in %.0f ms", (double)TIMER_GET());
		return prog;
	}
	typedef std::lock_guard<std::mutex> Lock;
};

// the shared state of the requested GPU, created by the first instance and released with the last one
std::shared_ptr<SharedDevice> AcquireSharedDevice()
{
	static std::mutex mutex;
	static std::weak_ptr<SharedDevice> current;
	const std::shared_ptr<CL::Device> dev(CL::AcquireDevice());
	if (!dev || !dev->valid)
		return nullptr;
	std::lock_guard<std::mutex> l(mutex);
	std::shared_ptr<SharedDevice> shared(current.lock());
	if (shared && shared->dev == dev)
		return shared;
	shared = std::make_shared<SharedDevice>(dev);
	if (shared->valid)
		current = shared;
	return shared;
}

} // namespace

struct CL::PatchMatch::Impl {
	// this worker's program and its kernels, for a number of neighbor views, the geometric consistency and a
	// camera model
	struct Program {
		cl_program program = NULL;
		cl_kernel initializeScore = NULL, processPixel = NULL, filterPlanes = NULL, upscalePlanes = NULL;
		bool firstLaunch[3] = {true, true, true}; // the first launch of each kernel is timed (lazy compilation)
		std::map<int, double> bandPixels; // by reference width: pixels of the reference per band
		int numViews = 0;
		// the band state of a reference width
		double& BandPixels(int width) {
			const auto it = bandPixels.find(width);
			if (it != bandPixels.end())
				return it->second;
			return bandPixels.emplace(width, (double)PATCHMATCHCL_BAND_FIRST_PIXELS * 5 / numViews).first->second;
		}
	};

	std::shared_ptr<SharedDevice> shared;
	cl_command_queue queue = NULL;
	std::map<std::tuple<int,int,int>, Program> programs; // by (NUM_VIEWS, GEOM, MODEL)
	bool valid = false;

	// the device buffers, reserved for the largest depth-map and kept until destruction: rusticl/radeonsi
	// return the memory of released buffers only lazily, so re-creating them per pass or growing them
	// leaves the old ones resident
	cl_mem images = NULL, depths = NULL; // image2d_array_t: one layer per view, per neighbor depth-map
	int imagesW = 0, imagesH = 0, imagesLayers = 0;
	int depthsW = 0, depthsH = 0, depthsLayers = 0;
	cl_mem views = NULL, kernelParams = NULL;
	cl_mem planes = NULL, costs = NULL, randStates = NULL, selectedViews = NULL, lowDepths = NULL;
	size_t area = 0; // the pixels the per-pixel buffers hold
	size_t costsBytes = 0; // the size of the costs buffer: it also holds the planes of a sub-resolution (UpscalePlanes)
	cl_mem indexMaps = NULL; // UpscalePlanes: the source column of each column, then the source row of each row
	size_t indexMapsSize = 0; // the indices it holds
	std::vector<cl_float4> hostPlanes;
	bool reserved = false; // Reserve() was called: growing beyond it is reported
	// the confidence recalibration (ConfidenceCL.cl): its kernels, and its buffers reserved with the others:
	// K, Pconf, V and the prior of each reference pixel, the ignore mask of the reference (a bit per pixel),
	// and the depth and the normals (x,y,z per pixel) followed by the confidences of one neighbor at a time (at
	// most as large as the largest reference), written straight from its maps
	cl_program confProgram = NULL;
	cl_kernel confPrior = NULL, confSweep = NULL, confPosterior = NULL;
	cl_mem confState = NULL, confKeep = NULL, confNbDepths = NULL, confNbNormalsConfs = NULL;
	size_t confArea = 0; // the pixels these buffers hold
	std::vector<cl_event> confEvents; // the kernels of the recalibration in flight
	cl_event confRead = NULL; // its read-back
	double longestConfKernelMs = 0; // since the last Release()
	unsigned numConfMaps = 0;
	// held by an estimation; the recalibration only runs on an idle instance
	std::mutex busy;

	// the row bands
	double longestBandMs = 0; // since the last Release()
	double longestBandMsDepthMap = 0;
	unsigned numDepthMaps = 0;

	Impl() {
		shared = AcquireSharedDevice();
		if (!shared || !shared->valid)
			return;
		// profiling: the band heights follow the measured kernel time
		cl_int err;
		queue = clCreateCommandQueue(shared->dev->context, shared->dev->device, CL_QUEUE_PROFILING_ENABLE, &err);
		if (err != CL_SUCCESS) {
			VERBOSE("error: OpenCL command queue not created (%d)", err);
			return;
		}
		valid = true;
	}
	~Impl() {
		ReleaseBuffers();
		for (auto& p: programs) {
			for (cl_kernel k: {p.second.initializeScore, p.second.processPixel, p.second.filterPlanes, p.second.upscalePlanes})
				if (k)
					clReleaseKernel(k);
			if (p.second.program)
				clReleaseProgram(p.second.program);
		}
		for (cl_kernel k: {confPrior, confSweep, confPosterior})
			if (k)
				clReleaseKernel(k);
		if (confProgram)
			clReleaseProgram(confProgram);
		if (queue)
			clReleaseCommandQueue(queue);
	}

	// this worker's kernels of the program for numViews neighbor views and a camera model; nullptr on failure
	Program* GetProgram(int numViews, bool bGeom, KernelModel model) {
		const auto key = std::make_tuple(numViews, bGeom ? 1 : 0, (int)model);
		auto it = programs.find(key);
		if (it != programs.end())
			return &it->second;
		Program p;
		p.program = shared->BuildPatchMatchProgram(numViews, bGeom, model);
		if (p.program == NULL)
			return nullptr;
		const cl_program program = p.program;
		p.numViews = numViews;
		cl_int err;
		p.initializeScore = clCreateKernel(program, "InitializeScore", &err);
		bool ok = CL::ReportError(err, "clCreateKernel(InitializeScore)", __FILE__, __LINE__);
		if (ok) {
			p.processPixel = clCreateKernel(program, "ProcessPixel", &err);
			ok = CL::ReportError(err, "clCreateKernel(ProcessPixel)", __FILE__, __LINE__);
		}
		if (ok) {
			p.filterPlanes = clCreateKernel(program, "FilterPlanes", &err);
			ok = CL::ReportError(err, "clCreateKernel(FilterPlanes)", __FILE__, __LINE__);
		}
		if (ok) {
			p.upscalePlanes = clCreateKernel(program, "UpscalePlanes", &err);
			ok = CL::ReportError(err, "clCreateKernel(UpscalePlanes)", __FILE__, __LINE__);
		}
		if (!ok) {
			for (cl_kernel k: {p.initializeScore, p.processPixel, p.filterPlanes, p.upscalePlanes})
				if (k)
					clReleaseKernel(k);
			clReleaseProgram(program);
			return nullptr;
		}
		return &programs.emplace(key, p).first->second;
	}

	void DrainConfidenceEvents(bool bWaitQueue = false) {
		if (confRead) {
			clWaitForEvents(1, &confRead);
			clReleaseEvent(confRead);
			confRead = NULL;
		} else if (bWaitQueue && queue) {
			clFinish(queue);
		}
		for (cl_event ev: confEvents)
			if (ev)
				clReleaseEvent(ev);
		confEvents.clear();
	}

	void ReleaseBuffers() {
		DrainConfidenceEvents();
		for (cl_mem* m: {&images, &depths, &views, &kernelParams, &planes, &costs, &randStates, &selectedViews, &lowDepths, &indexMaps,
				&confState, &confKeep, &confNbDepths, &confNbNormalsConfs}) {
			if (*m)
				clReleaseMemObject(*m);
			*m = NULL;
		}
		imagesW = imagesH = imagesLayers = 0;
		depthsW = depthsH = depthsLayers = 0;
		area = costsBytes = confArea = 0;
		indexMapsSize = 0;
		hostPlanes = std::vector<cl_float4>();
	}

	cl_mem CreateImageArray(int width, int height, int layers) {
		const cl_image_format format = {CL_R, CL_FLOAT};
		cl_image_desc desc;
		memset(&desc, 0, sizeof(desc));
		desc.image_type = CL_MEM_OBJECT_IMAGE2D_ARRAY;
		desc.image_width = (size_t)width;
		desc.image_height = (size_t)height;
		desc.image_array_size = (size_t)layers;
		cl_int err;
		cl_mem m = clCreateImage(shared->dev->context, CL_MEM_READ_ONLY, &format, &desc, NULL, &err);
		if (!CL::ReportError(err, "clCreateImage", __FILE__, __LINE__))
			return NULL;
		return m;
	}
	cl_mem CreateBuffer(cl_mem_flags flags, size_t size) {
		cl_int err;
		cl_mem m = clCreateBuffer(shared->dev->context, flags, size, NULL, &err);
		if (!CL::ReportError(err, "clCreateBuffer", __FILE__, __LINE__))
			return NULL;
		return m;
	}

	// whether an image array of the given size fits the device limits (one allocation each)
	bool FitsImageArray(int width, int height, int layers) const {
		return (size_t)width <= shared->dev->maxImageWidth && (size_t)height <= shared->dev->maxImageHeight && (size_t)layers <= shared->dev->maxImageLayers &&
			(cl_ulong)width * (cl_ulong)height * (cl_ulong)layers * sizeof(float) <= shared->dev->maxAlloc;
	}

	// whether the per-pixel buffers of a reference of the given size fit the device limit (one allocation
	// each): the planes (16 B a pixel) are the largest, the costs buffer is at most as large (costsBytes)
	bool FitsReference(const cv::Size& size) const {
		return (cl_ulong)size.width * (cl_ulong)size.height * sizeof(cl_float4) <= shared->dev->maxAlloc;
	}

	// grow the device buffers to hold the views of a level: every layer as large as the largest view,
	// the per-pixel buffers as large as the reference; returns false on allocation failure after
	// releasing all buffers so the next attempt starts clean
	bool Reserve(int layerW, int layerH, int numImages, bool bGeom, const cv::Size& sizeRef, bool bConfidence = false) {
		bool bGrown = false;
		if (images == NULL || layerW > imagesW || layerH > imagesH || numImages > imagesLayers) {
			if (images) {
				clReleaseMemObject(images);
				images = NULL;
				bGrown = true;
			}
			imagesW = MAXF(layerW, imagesW); imagesH = MAXF(layerH, imagesH); imagesLayers = MAXF(numImages, imagesLayers);
			images = CreateImageArray(imagesW, imagesH, imagesLayers);
			if (!images) { ReleaseBuffers(); return false; }
		}
		// without geometric consistency a single texel stands for the never read depth-maps
		const int dW = bGeom ? layerW : 1, dH = bGeom ? layerH : 1, dLayers = bGeom ? MAXF(numImages - 1, 1) : 1;
		if (depths == NULL || dW > depthsW || dH > depthsH || dLayers > depthsLayers) {
			if (depths) {
				clReleaseMemObject(depths);
				depths = NULL;
				bGrown = bGrown || depthsW > 1; // the single texel of the photometric passes is no reservation
			}
			depthsW = MAXF(dW, depthsW); depthsH = MAXF(dH, depthsH); depthsLayers = MAXF(dLayers, depthsLayers);
			depths = CreateImageArray(depthsW, depthsH, depthsLayers);
			if (!depths) { ReleaseBuffers(); return false; }
		}
		if (views == NULL) {
			views = CreateBuffer(CL_MEM_READ_ONLY, sizeof(ClView) * (OPTDENSE::MAX_ESTIMATION_NEIGHBORS + 1));
			kernelParams = CreateBuffer(CL_MEM_READ_ONLY, sizeof(ClParams));
			if (!views || !kernelParams) { ReleaseBuffers(); return false; }
		}
		const size_t areaRef = (size_t)sizeRef.area();
		if (areaRef > area) {
			for (cl_mem* m: {&planes, &costs, &randStates, &selectedViews, &lowDepths})
				if (*m) {
					clReleaseMemObject(*m);
					*m = NULL;
					bGrown = true;
				}
			area = areaRef;
			planes = CreateBuffer(CL_MEM_READ_WRITE, sizeof(cl_float4) * area);
			// the planes of the half resolution, the largest sub-resolution, need a little more than a quarter of
			// the costs buffer when a side of the reference is odd: (w/2+1)*(h/2+1) bounds the rounded size
			costsBytes = MAXF(sizeof(float) * area, sizeof(cl_float4) * (size_t)(sizeRef.width/2 + 1) * (size_t)(sizeRef.height/2 + 1));
			costs = CreateBuffer(CL_MEM_READ_WRITE, costsBytes);
			randStates = CreateBuffer(CL_MEM_READ_WRITE, sizeof(uint32_t) * area);
			selectedViews = CreateBuffer(CL_MEM_READ_WRITE, sizeof(uint32_t) * area);
			lowDepths = CreateBuffer(CL_MEM_READ_WRITE, sizeof(float) * area); // UpscalePlanes writes it
			if (!planes || !costs || !randStates || !selectedViews || !lowDepths) { ReleaseBuffers(); return false; }
			hostPlanes.resize(area);
		}
		if (bConfidence && areaRef > confArea) {
			for (cl_mem* m: {&confState, &confKeep, &confNbDepths, &confNbNormalsConfs})
				if (*m) {
					clReleaseMemObject(*m);
					*m = NULL;
					bGrown = true;
				}
			confArea = areaRef;
			confState = CreateBuffer(CL_MEM_READ_WRITE, sizeof(cl_float4) * confArea);
			confKeep = CreateBuffer(CL_MEM_READ_ONLY, sizeof(uint32_t) * ((confArea + 31) / 32));
			confNbDepths = CreateBuffer(CL_MEM_READ_ONLY, sizeof(float) * confArea);
			confNbNormalsConfs = CreateBuffer(CL_MEM_READ_ONLY, 4 * sizeof(float) * confArea);
			if (!confState || !confKeep || !confNbDepths || !confNbNormalsConfs) { ReleaseBuffers(); return false; }
		}
		if (bGrown && reserved)
			VERBOSE("warning: OpenCL PatchMatch: device buffers grown beyond the reserved size (%dx%d, %d images, reference %dx%d)",
				layerW, layerH, numImages, sizeRef.width, sizeRef.height);
		return true;
	}

	// write a float image into a layer of an image array (blocking: the source may be a temporary)
	bool WriteLayer(cl_mem array, int layer, const cv::Mat1f& src) {
		ASSERT(src.type() == CV_32FC1);
		const size_t origin[3] = {0, 0, (size_t)layer};
		const size_t region[3] = {(size_t)src.cols, (size_t)src.rows, 1};
		CL_TRY(clEnqueueWriteImage(queue, array, CL_TRUE, origin, region, src.step[0], 0, src.ptr<float>(), 0, NULL, NULL));
		return true;
	}

	// the duration of a finished command in ms (profiling); 0 if profiling query fails
	static double EventMs(cl_event ev) {
		cl_ulong t0 = 0, t1 = 0;
		if (!CL::ReportError(clGetEventProfilingInfo(ev, CL_PROFILING_COMMAND_START, sizeof(t0), &t0, NULL), "clGetEventProfilingInfo(START)", __FILE__, __LINE__) ||
			!CL::ReportError(clGetEventProfilingInfo(ev, CL_PROFILING_COMMAND_END, sizeof(t1), &t1, NULL), "clGetEventProfilingInfo(END)", __FILE__, __LINE__))
			return 0.0;
		return (double)(t1 - t0) * 1e-6;
	}

	// run a kernel over the rows of the reference in bands; returns false on OpenCL error
	bool RunBands(cl_kernel kernel, cl_uint argY0, size_t rowItems, int width, int height, double& bandPixels, bool& firstLaunch, const char* name, double& outTotalMs, std::vector<float>* rowCost = NULL) {
		const size_t local[2] = {PATCHMATCHCL_GROUP_X, PATCHMATCHCL_GROUP_Y};
		const size_t globalX = (rowItems + PATCHMATCHCL_GROUP_X - 1) / PATCHMATCHCL_GROUP_X * PATCHMATCHCL_GROUP_X;
		struct Band { cl_event ev; int rows; int y0; };
		std::deque<Band> inFlight;
		const auto drainBands = [&]() {
			while (!inFlight.empty()) {
				const cl_event ev = inFlight.front().ev;
				inFlight.pop_front();
				clWaitForEvents(1, &ev);
				clReleaseEvent(ev);
			}
		};
		outTotalMs = 0;
		const int numBlocks = (height + PATCHMATCHCL_GROUP_Y - 1) / PATCHMATCHCL_GROUP_Y;
		const std::vector<float> prevCost(rowCost && (int)rowCost->size() == numBlocks ? std::move(*rowCost) : std::vector<float>());
		if (rowCost)
			rowCost->assign(numBlocks, 0.f);
		const auto Finish = [&]() {
			const Band band = inFlight.front();
			inFlight.pop_front();
			const bool ok = CL::ReportError(clWaitForEvents(1, &band.ev), "clWaitForEvents(band)", __FILE__, __LINE__);
			const double ms = ok ? EventMs(band.ev) : 0.0;
			clReleaseEvent(band.ev);
			if (!ok) {
				drainBands();
				return false;
			}
			outTotalMs += ms;
			longestBandMsDepthMap = MAXF(longestBandMsDepthMap, ms);
			if (rowCost && ms > 0) {
				// the pixels of a band of the target time, growing by at most PATCHMATCHCL_BAND_GROWTH beyond
				// the measured band (a band cut short by the image end does not shrink it)
				const double pixels = (double)band.rows * width;
				bandPixels = MINF(pixels * PATCHMATCHCL_BAND_TARGET_MS / ms, MAXF(bandPixels, PATCHMATCHCL_BAND_GROWTH * pixels));
				// the band time spread evenly over its blocks of rows
				const int b0 = band.y0 / PATCHMATCHCL_GROUP_Y, b1 = (band.y0 + band.rows + PATCHMATCHCL_GROUP_Y - 1) / PATCHMATCHCL_GROUP_Y;
				for (int b = b0; b < b1; ++b)
					(*rowCost)[b] = (float)(ms / (b1 - b0));
			}
			return true;
		};
		int rows = 0;
		for (int y0 = 0; y0 < height; y0 += rows) {
			if (!prevCost.empty()) {
				// the blocks of rows whose cost in the previous pass adds up to the target
				const int b0 = y0 / PATCHMATCHCL_GROUP_Y;
				int b = b0;
				for (double ms = 0; b < numBlocks && (b - b0 < PATCHMATCHCL_BAND_MIN_ROWS / PATCHMATCHCL_GROUP_Y || ms + prevCost[b] <= PATCHMATCHCL_BAND_TARGET_MS); ++b)
					ms += prevCost[b];
				rows = MINF((b - b0) * PATCHMATCHCL_GROUP_Y, height - y0);
			} else {
				rows = MINF(MAXF((int)(bandPixels / width) / PATCHMATCHCL_GROUP_Y * PATCHMATCHCL_GROUP_Y, PATCHMATCHCL_BAND_MIN_ROWS), height - y0);
			}
			// the last band rounded up to whole work-groups: the kernels skip the rows beyond the image
			const size_t global[2] = {globalX, ((size_t)rows + PATCHMATCHCL_GROUP_Y - 1) / PATCHMATCHCL_GROUP_Y * PATCHMATCHCL_GROUP_Y};
			if (!CL::ReportError(clSetKernelArg(kernel, argY0, sizeof(cl_int), &y0), "clSetKernelArg(y0)", __FILE__, __LINE__)) {
				drainBands();
				return false;
			}
			Band band{NULL, rows, y0};
			Timer::SysType tLaunch = 0;
			if (firstLaunch)
				tLaunch = Timer::GetSysTime();
			if (!CL::ReportError(clEnqueueNDRangeKernel(queue, kernel, 2, NULL, global, local, 0, NULL, &band.ev), "clEnqueueNDRangeKernel(band)", __FILE__, __LINE__)) {
				drainBands();
				return false;
			}
			if (!CL::ReportError(clFlush(queue), "clFlush(band)", __FILE__, __LINE__)) {
				clReleaseEvent(band.ev);
				drainBands();
				return false;
			}
			if (firstLaunch) {
				// the driver may compile the kernel only now: the wall time of the first band beyond its run
				if (!CL::ReportError(clWaitForEvents(1, &band.ev), "clWaitForEvents(firstBand)", __FILE__, __LINE__)) {
					clReleaseEvent(band.ev);
					drainBands();
					return false;
				}
				const double wallMs = Timer::SysTime2TimeMs(Timer::GetSysTime() - tLaunch);
				VERBOSE("OpenCL kernel %s: first band %.0f ms until done, %.1f ms of it on the GPU", name, wallMs, EventMs(band.ev));
				firstLaunch = false;
			}
			inFlight.push_back(band);
			if (inFlight.size() >= 2 && !Finish())
				return false;
		}
		while (!inFlight.empty())
			if (!Finish())
				return false;
		return true;
	}

	// whether the planes of a level of the given size can stay on the device for the next one: the costs
	// buffer holds them meanwhile (InitializeScore overwrites every cost of the next level)
	bool CanUpscalePlanes(const cv::Size& size) const {
		return sizeof(cl_float4) * (size_t)size.area() <= costsBytes;
	}
	// the planes of the previous level (prevSize, in the planes buffer) scaled to the next level (size) on
	// the device as cv::resize INTER_NEAREST does on the host, their depths as the prior (lowDepths); the
	// index tables come from cv::resize itself (applied to the indices), so that the planes are the same
	bool UpscalePlanes(Program& prog, const cv::Size& prevSize, const cv::Size& size) {
		ASSERT(CanUpscalePlanes(prevSize) && (size_t)size.area() <= area);
		cv::Mat1i cols(1, prevSize.width), rows(prevSize.height, 1), xmap, ymap;
		for (int i = 0; i < prevSize.width; ++i)
			cols(0, i) = i;
		for (int i = 0; i < prevSize.height; ++i)
			rows(i, 0) = i;
		cv::resize(cols, xmap, cv::Size(size.width, 1), 0, 0, cv::INTER_NEAREST);
		cv::resize(rows, ymap, cv::Size(1, size.height), 0, 0, cv::INTER_NEAREST);
		std::vector<cl_int> maps(xmap.begin(), xmap.end());
		maps.insert(maps.end(), ymap.begin(), ymap.end());
		if (maps.size() > indexMapsSize) {
			if (indexMaps) {
				clReleaseMemObject(indexMaps);
				indexMaps = NULL;
			}
			indexMapsSize = maps.size();
			indexMaps = CreateBuffer(CL_MEM_READ_ONLY, sizeof(cl_int) * indexMapsSize);
			if (!indexMaps) { indexMapsSize = 0; return false; }
		}
		CL_TRY(clEnqueueWriteBuffer(queue, indexMaps, CL_TRUE, 0, sizeof(cl_int) * maps.size(), maps.data(), 0, NULL, NULL));
		CL_TRY(clEnqueueCopyBuffer(queue, planes, costs, 0, 0, sizeof(cl_float4) * (size_t)prevSize.area(), 0, NULL, NULL));
		const cl_int srcWidth = prevSize.width, width = size.width, height = size.height;
		CL_TRY(clSetKernelArg(prog.upscalePlanes, 0, sizeof(cl_mem), &costs));
		CL_TRY(clSetKernelArg(prog.upscalePlanes, 1, sizeof(cl_int), &srcWidth));
		CL_TRY(clSetKernelArg(prog.upscalePlanes, 2, sizeof(cl_mem), &indexMaps));
		CL_TRY(clSetKernelArg(prog.upscalePlanes, 3, sizeof(cl_int), &width));
		CL_TRY(clSetKernelArg(prog.upscalePlanes, 4, sizeof(cl_int), &height));
		CL_TRY(clSetKernelArg(prog.upscalePlanes, 5, sizeof(cl_mem), &planes));
		CL_TRY(clSetKernelArg(prog.upscalePlanes, 6, sizeof(cl_mem), &lowDepths));
		const size_t local[2] = {PATCHMATCHCL_GROUP_X, PATCHMATCHCL_GROUP_Y};
		const size_t global[2] = {(size_t)(width + PATCHMATCHCL_GROUP_X - 1) / PATCHMATCHCL_GROUP_X * PATCHMATCHCL_GROUP_X,
			(size_t)(height + PATCHMATCHCL_GROUP_Y - 1) / PATCHMATCHCL_GROUP_Y * PATCHMATCHCL_GROUP_Y};
		CL_TRY(clEnqueueNDRangeKernel(queue, prog.upscalePlanes, 2, NULL, global, local, 0, NULL, NULL));
		return true;
	}

	// one pyramid level on the device: InitializeScore, the red-black iterations, FilterPlanes
	bool Run(Program& prog, const PatchMatch::Params& params, int width, int height) {
		double& bandPixels = prog.BandPixels(width);
		cl_mem buffers[] = {views, kernelParams, images, depths, planes, lowDepths, costs, randStates, selectedViews};
		for (cl_uint a = 0; a < 9; ++a)
			CL_TRY(clSetKernelArg(prog.initializeScore, a, sizeof(cl_mem), &buffers[a]));
		double initMs = 0;
		if (!RunBands(prog.initializeScore, 9, (size_t)width, width, height, bandPixels, prog.firstLaunch[0], "InitializeScore", initMs))
			return false;
		// the first bands of ProcessPixel from the time of InitializeScore on this image
		if (initMs > 0) {
			const SharedDevice::Lock lock(shared->mutex);
			const auto ratio = shared->firstPerInit.find(width);
			if (ratio != shared->firstPerInit.end())
				bandPixels = PATCHMATCHCL_BAND_TARGET_MS * width * height / (ratio->second * initMs);
		}
		for (cl_uint a = 0; a < 9; ++a)
			CL_TRY(clSetKernelArg(prog.processPixel, a, sizeof(cl_mem), &buffers[a]));
		std::vector<float> rowCost; // of the last half-iteration of this level
		for (cl_int iter = 0; iter < params.nEstimationIters; ++iter) {
			CL_TRY(clSetKernelArg(prog.processPixel, 9, sizeof(cl_int), &iter));
			for (cl_int parity = 0; parity < 2; ++parity) { // black, then red
				CL_TRY(clSetKernelArg(prog.processPixel, 10, sizeof(cl_int), &parity));
				double ms = 0;
				if (!RunBands(prog.processPixel, 11, (size_t)(width + 1) / 2, width, height, bandPixels, prog.firstLaunch[1], "ProcessPixel", ms, &rowCost))
					return false;
				if (iter == 0 && parity == 0 && initMs > 0) {
					const SharedDevice::Lock lock(shared->mutex);
					double& r = shared->firstPerInit[width];
					r = MAXF(r, ms / initMs);
				}
			}
		}
		if (params.fThresholdKeepCost > 0) {
			cl_mem filterBuffers[] = {views, kernelParams, planes, costs, selectedViews};
			for (cl_uint a = 0; a < 5; ++a)
				CL_TRY(clSetKernelArg(prog.filterPlanes, a, sizeof(cl_mem), &filterBuffers[a]));
			double filterMs = 0;
			if (!RunBands(prog.filterPlanes, 5, (size_t)width, width, height, bandPixels, prog.firstLaunch[2], "FilterPlanes", filterMs))
				return false;
		}
		return true;
	}

	// the confidence kernels of this worker, created at the first use
	bool CreateConfidenceKernels() {
		if (confPrior)
			return true;
		confProgram = shared->BuildConfidenceProgram();
		if (confProgram == NULL)
			return false;
		cl_int err;
		confPrior = clCreateKernel(confProgram, "ConfidencePrior", &err);
		bool ok = CL::ReportError(err, "clCreateKernel(ConfidencePrior)", __FILE__, __LINE__);
		if (ok) {
			confSweep = clCreateKernel(confProgram, "ConfidenceSweep", &err);
			ok = CL::ReportError(err, "clCreateKernel(ConfidenceSweep)", __FILE__, __LINE__);
		}
		if (ok) {
			confPosterior = clCreateKernel(confProgram, "ConfidencePosterior", &err);
			ok = CL::ReportError(err, "clCreateKernel(ConfidencePosterior)", __FILE__, __LINE__);
		}
		if (!ok) {
			for (cl_kernel* k: {&confPrior, &confSweep, &confPosterior})
				if (*k) { clReleaseKernel(*k); *k = NULL; }
			clReleaseProgram(confProgram);
			confProgram = NULL;
			return false;
		}
		return true;
	}

	// whether the reserved buffers hold the confidence recalibration of a reference of the given size and
	// the neighbors of the request, all of them pinhole cameras
	bool FitsConfidence(const cv::Size& size, const ConfAdjustRequest& request) const {
		if (request.spherical || confState == NULL || (size_t)size.area() > MINF(area, confArea))
			return false;
		for (const ConfNeighborHost& nb: request.neighbors)
			if (nb.spherical || (size_t)nb.width * (size_t)nb.height > confArea)
				return false;
		return true;
	}

	// the confidence recalibration (ConfidenceCL.cl); returns false on OpenCL error after draining events
	bool EnqueueConfidence(int width, int height, bool hasNormal, bool confFromCost, const BitMatrix* keep,
		const ConfAdjustRequest& request, float* confOut) {
		ASSERT(confPrior && FitsConfidence(cv::Size(width, height), request) && confRead == NULL && confEvents.empty());
		const ConfRefine::Params& rp = request.params;
		ClConfParams p;
		p.fx = request.fx; p.fy = request.fy; p.cx = request.cx; p.cy = request.cy;
		p.invFx = 1.f/request.fx; p.invFy = 1.f/request.fy; // as the CPU sweep rounds them
		p.width = width; p.height = height;
		p.hasNormal = hasNormal ? 1 : 0;
		p.confFromCost = confFromCost ? 1 : 0;
		p.hasKeep = keep != NULL ? 1 : 0;
		p.s = rp.s; p.tau = rp.tau; p.kPrior = rp.kPrior; p.w0 = rp.w0; p.confFloor = rp.confFloor;
		p.minConfidence = rp.minConfidence; p.thDepth = rp.thDepth;
		p.lambdaViol = rp.lambdaViol; p.violMargin = rp.violMargin;
		p.epsConf = rp.epsConf;
		const size_t local[2] = {PATCHMATCHCL_GROUP_X, PATCHMATCHCL_GROUP_Y};
		const size_t global[2] = {(size_t)(width + PATCHMATCHCL_GROUP_X - 1) / PATCHMATCHCL_GROUP_X * PATCHMATCHCL_GROUP_X,
			(size_t)(height + PATCHMATCHCL_GROUP_Y - 1) / PATCHMATCHCL_GROUP_Y * PATCHMATCHCL_GROUP_Y};
		confEvents.reserve(request.neighbors.size() + 2);
		const auto Launch = [&](cl_kernel kernel) {
			cl_event ev = NULL;
			CL_TRY(clEnqueueNDRangeKernel(queue, kernel, 2, NULL, global, local, 0, NULL, &ev));
			confEvents.push_back(ev);
			CL_TRY(clFlush(queue));
			return true;
		};
		const auto failConf = [&]() {
			DrainConfidenceEvents(true);
			return false;
		};
		// the writes do not block: the in-order queue runs each after the commands before it (the sweep of
		// the previous neighbor reads the same buffers), and their sources outlive FinishConfidence()
		if (keep) {
			// the bits of the mask, row-major from bit 0 of its first cell: its cells of 64 bits read as
			// pairs of 32 bits on a little-endian host
			static_assert(sizeof(BitMatrix::Type) % sizeof(uint32_t) == 0, "cells of the ignore mask");
			ASSERT(keep->size() == cv::Size(width, height));
			if (!CL::ReportError(clEnqueueWriteBuffer(queue, confKeep, CL_FALSE, 0, sizeof(uint32_t) * (((size_t)width * (size_t)height + 31) / 32), keep->data, 0, NULL, NULL),
					"clEnqueueWriteBuffer(confKeep)", __FILE__, __LINE__))
				return failConf();
		}
		if (!CL::ReportError(clSetKernelArg(confPrior, 0, sizeof(cl_mem), &planes), "clSetKernelArg(confPrior)", __FILE__, __LINE__) ||
			!CL::ReportError(clSetKernelArg(confPrior, 1, sizeof(cl_mem), &confKeep), "clSetKernelArg(confPrior)", __FILE__, __LINE__) ||
			!CL::ReportError(clSetKernelArg(confPrior, 2, sizeof(ClConfParams), &p), "clSetKernelArg(confPrior)", __FILE__, __LINE__) ||
			!CL::ReportError(clSetKernelArg(confPrior, 3, sizeof(cl_mem), &confState), "clSetKernelArg(confPrior)", __FILE__, __LINE__) ||
			!Launch(confPrior))
			return failConf();
		if (!CL::ReportError(clSetKernelArg(confSweep, 0, sizeof(cl_mem), &planes), "clSetKernelArg(confSweep)", __FILE__, __LINE__) ||
			!CL::ReportError(clSetKernelArg(confSweep, 1, sizeof(cl_mem), &confKeep), "clSetKernelArg(confSweep)", __FILE__, __LINE__) ||
			!CL::ReportError(clSetKernelArg(confSweep, 2, sizeof(ClConfParams), &p), "clSetKernelArg(confSweep)", __FILE__, __LINE__) ||
			!CL::ReportError(clSetKernelArg(confSweep, 4, sizeof(cl_mem), &confNbDepths), "clSetKernelArg(confSweep)", __FILE__, __LINE__) ||
			!CL::ReportError(clSetKernelArg(confSweep, 5, sizeof(cl_mem), &confNbNormalsConfs), "clSetKernelArg(confSweep)", __FILE__, __LINE__) ||
			!CL::ReportError(clSetKernelArg(confSweep, 6, sizeof(cl_mem), &confState), "clSetKernelArg(confSweep)", __FILE__, __LINE__))
			return failConf();
		for (const ConfNeighborHost& nb: request.neighbors) {
			ClConfNeighbor n;
			for (int i = 0; i < 9; ++i) { n.A[i] = nb.A[i]; n.Rrel[i] = nb.Rrel[i]; }
			for (int i = 0; i < 3; ++i) { n.b[i] = nb.b[i]; n.cn[i] = nb.cn[i]; }
			n.width = nb.width; n.height = nb.height;
			n.hasConf = nb.conf != NULL ? 1 : 0;
			n.hasNormal = nb.normal != NULL ? 1 : 0;
			// straight from the maps of the neighbor: its depths, then its normals followed by its confidences
			const size_t nbArea = (size_t)nb.width * (size_t)nb.height;
			if (!CL::ReportError(clEnqueueWriteBuffer(queue, confNbDepths, CL_FALSE, 0, sizeof(float) * nbArea, nb.depth, 0, NULL, NULL),
					"clEnqueueWriteBuffer(confNbDepths)", __FILE__, __LINE__))
				return failConf();
			if (n.hasNormal && !CL::ReportError(clEnqueueWriteBuffer(queue, confNbNormalsConfs, CL_FALSE, 0, 3 * sizeof(float) * nbArea, nb.normal, 0, NULL, NULL),
					"clEnqueueWriteBuffer(confNbNormals)", __FILE__, __LINE__))
				return failConf();
			if (n.hasConf && !CL::ReportError(clEnqueueWriteBuffer(queue, confNbNormalsConfs, CL_FALSE, 3 * sizeof(float) * nbArea, sizeof(float) * nbArea, nb.conf, 0, NULL, NULL),
					"clEnqueueWriteBuffer(confNbConfs)", __FILE__, __LINE__))
				return failConf();
			if (!CL::ReportError(clSetKernelArg(confSweep, 3, sizeof(ClConfNeighbor), &n), "clSetKernelArg(confSweep,nb)", __FILE__, __LINE__) ||
				!Launch(confSweep))
				return failConf();
		}
		if (!CL::ReportError(clSetKernelArg(confPosterior, 0, sizeof(cl_mem), &planes), "clSetKernelArg(confPosterior)", __FILE__, __LINE__) ||
			!CL::ReportError(clSetKernelArg(confPosterior, 1, sizeof(cl_mem), &confKeep), "clSetKernelArg(confPosterior)", __FILE__, __LINE__) ||
			!CL::ReportError(clSetKernelArg(confPosterior, 2, sizeof(ClConfParams), &p), "clSetKernelArg(confPosterior)", __FILE__, __LINE__) ||
			!CL::ReportError(clSetKernelArg(confPosterior, 3, sizeof(cl_mem), &confState), "clSetKernelArg(confPosterior)", __FILE__, __LINE__) ||
			!CL::ReportError(clSetKernelArg(confPosterior, 4, sizeof(cl_mem), &costs), "clSetKernelArg(confPosterior)", __FILE__, __LINE__) ||
			!Launch(confPosterior))
			return failConf();
		if (!CL::ReportError(clEnqueueReadBuffer(queue, costs, CL_FALSE, 0, sizeof(float) * (size_t)width * (size_t)height, confOut, 0, NULL, &confRead),
				"clEnqueueReadBuffer(confOut)", __FILE__, __LINE__) ||
			!CL::ReportError(clFlush(queue), "clFlush(conf)", __FILE__, __LINE__))
			return failConf();
		return true;
	}

	// waits for the recalibration of EnqueueConfidence(); outputs total and longest kernel time in ms
	bool FinishConfidence(std::pair<double,double>& outMs) {
		ASSERT(confRead != NULL);
		const bool ok = CL::ReportError(clWaitForEvents(1, &confRead), "clWaitForEvents(confRead)", __FILE__, __LINE__);
		double totalMs = 0, longestMs = 0;
		if (ok) {
			for (cl_event ev: confEvents) {
				const double ms = EventMs(ev);
				totalMs += ms;
				longestMs = MAXF(longestMs, ms);
			}
			longestConfKernelMs = MAXF(longestConfKernelMs, longestMs);
			outMs = std::make_pair(totalMs, longestMs);
		}
		DrainConfidenceEvents();
		return ok;
	}

	bool RunConfidence(int width, int height, bool hasNormal, bool confFromCost, const BitMatrix* keep,
		const ConfAdjustRequest& request, float* confOut, std::pair<double,double>& outMs) {
		return EnqueueConfidence(width, height, hasNormal, confFromCost, keep, request, confOut) &&
			FinishConfidence(outMs);
	}
};


CL::Counters CL::GetCounters()
{
	Counters counters;
	counters.numDepthMaps = g_numDepthMaps;
	counters.numConfidenceMaps = g_numConfidenceMaps;
	return counters;
}

bool CL::EvaluateModelMath(std::vector<ModelMathSample>& samples)
{
	ASSERT(!samples.empty());
	const std::shared_ptr<Device> dev(AcquireDevice());
	if (!dev || !dev->valid)
		return false;
	const cl_program prog = dev->BuildProgram(PATCHMATCHCL_BUILD_OPTIONS " -DMODEL_MATH_TEST", "", "camera-model test");
	if (prog == NULL)
		return false;
	cl_kernel kernel = NULL;
	cl_command_queue queue = NULL;
	cl_mem buffer = NULL;
	const auto cleanup = [&]() {
		if (buffer) clReleaseMemObject(buffer);
		if (queue) clReleaseCommandQueue(queue);
		if (kernel) clReleaseKernel(kernel);
		clReleaseProgram(prog);
	};
	cl_int err;
	kernel = clCreateKernel(prog, "TestModelMath", &err);
	if (!ReportError(err, "clCreateKernel(TestModelMath)", __FILE__, __LINE__)) { cleanup(); return false; }
	queue = clCreateCommandQueue(dev->context, dev->device, 0, &err);
	if (!ReportError(err, "clCreateCommandQueue(TestModelMath)", __FILE__, __LINE__)) { cleanup(); return false; }
	const size_t size(sizeof(ModelMathSample)*samples.size());
	buffer = clCreateBuffer(dev->context, CL_MEM_READ_WRITE | CL_MEM_COPY_HOST_PTR, size, samples.data(), &err);
	if (!ReportError(err, "clCreateBuffer(TestModelMath)", __FILE__, __LINE__)) { cleanup(); return false; }
	const cl_int numSamples((cl_int)samples.size());
	const size_t local(64), global((samples.size() + local - 1) / local * local);
	const bool ok =
		ReportError(clSetKernelArg(kernel, 0, sizeof(cl_mem), &buffer), "clSetKernelArg(0)", __FILE__, __LINE__) &&
		ReportError(clSetKernelArg(kernel, 1, sizeof(cl_int), &numSamples), "clSetKernelArg(1)", __FILE__, __LINE__) &&
		ReportError(clEnqueueNDRangeKernel(queue, kernel, 1, NULL, &global, &local, 0, NULL, NULL), "clEnqueueNDRangeKernel", __FILE__, __LINE__) &&
		ReportError(clEnqueueReadBuffer(queue, buffer, CL_TRUE, 0, size, samples.data(), 0, NULL, NULL), "clEnqueueReadBuffer", __FILE__, __LINE__);
	cleanup();
	return ok;
}

bool CL::IsDeviceAvailable()
{
	return SelectDevice() != NULL;
}

bool CL::DeviceMemory(size_t& freeMemory, size_t& totalMemory)
{
	const cl_device_id device = SelectDevice();
	if (device == NULL)
		return false;
	DeviceMemory(device, freeMemory, totalMemory);
	return true;
}

size_t CL::WorkerDeviceMemory(const cv::Size& layerSize, int numImages, const cv::Size& refSize, bool bGeomConsistency, bool bConfidence)
{
	ASSERT(layerSize.area() > 0 && refSize.area() > 0 && numImages > 1);
	// the image arrays occupy ~6% more than their texels on radeonsi/Polaris (tiling; measured 1.06 at 2560x1704
	// and 3000x2000): an eighth is reserved; per pixel of the reference the planes (float4), costs, RNG states,
	// selected views and the low-resolution depths
	const size_t layers = (size_t)numImages + (bGeomConsistency ? (size_t)numImages - 1 : 0);
	// the confidence recalibration adds the state (float4) and a neighbor's depth and normal+confidence (float,
	// float4) per pixel of the reference, and a bit of the ignore mask
	return (size_t)layerSize.area() * layers * sizeof(float) * 9 / 8 +
		(size_t)refSize.area() * (sizeof(cl_float4) + 4 * sizeof(float)) +
		(bConfidence ? (size_t)refSize.area() * (2 * sizeof(cl_float4) + sizeof(float)) + (size_t)refSize.area() / 8 : 0);
}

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
	if (bGeomConsistency) {
		params.bGeomConsistency = true;
		params.nEstimationIters = 1;
	} else {
		params.bGeomConsistency = false;
		params.nEstimationIters = OPTDENSE::nEstimationIters;
	}
}

void CL::PatchMatch::Reserve(const cv::Size& layerSize, int numImages, const cv::Size& refSize, bool bGeomConsistency, bool bConfidence)
{
	ASSERT(impl->valid && layerSize.area() > 0 && refSize.area() > 0 && numImages > 1);
	if (!impl->FitsImageArray(layerSize.width, layerSize.height, numImages) || !impl->FitsReference(refSize))
		return; // such depth-maps go to the CPU (EstimateDepthMap)
	impl->Reserve(layerSize.width, layerSize.height, numImages, bGeomConsistency, refSize, bConfidence);
	impl->reserved = true;
}

void CL::PatchMatch::Release()
{
	if (impl->numDepthMaps)
		VERBOSE("OpenCL PatchMatch: %u depth-maps%s, longest band %.0f ms (target %.0f ms)", impl->numDepthMaps,
			params.bGeomConsistency ? " with geometric consistency" : "", impl->longestBandMs, PATCHMATCHCL_BAND_TARGET_MS);
	if (impl->numConfMaps)
		VERBOSE("OpenCL PatchMatch: %u confidence-maps recalibrated, longest kernel %.1f ms", impl->numConfMaps, impl->longestConfKernelMs);
	impl->numDepthMaps = 0;
	impl->longestBandMs = 0;
	impl->numConfMaps = 0;
	impl->longestConfKernelMs = 0;
}

// the flow of MVS::CUDA::PatchMatch::EstimateDepthMap (PatchMatchCUDA.cpp) for pinhole views
bool CL::PatchMatch::EstimateDepthMap(const PlatformArr& platforms, DepthData& depthData, ConfAdjustRequest* pConfRequest)
{
	TD_TIMER_STARTD();
	ASSERT(impl->valid);
	const std::unique_lock<std::mutex> busy(impl->busy, std::try_to_lock);
	ASSERT(busy.owns_lock());
	ASSERT(depthData.images.size() > 1);
	const IIndex numImages = depthData.images.size();
	ASSERT(numImages - 1 <= OPTDENSE::MAX_ESTIMATION_NEIGHBORS);

	// what this backend cannot estimate goes to the CPU, decided before anything is changed: spherical
	// views, and images whose arrays or per-pixel buffers exceed the device limits at full resolution (the
	// largest level)
	int layerW = 0, layerH = 0;
	for (const DepthData::ViewData& view: depthData.images) {
		if (view.IsSpherical()) {
			VERBOSE("OpenCL: spherical views are not supported; depth-map %u estimated on the CPU", depthData.GetView().GetID());
			return false;
		}
		layerW = MAXF(layerW, view.image.cols);
		layerH = MAXF(layerH, view.image.rows);
	}
	if (!impl->FitsImageArray(layerW, layerH, (int)numImages) || !impl->FitsReference(depthData.images.front().image.size()) ||
		(params.bGeomConsistency && !impl->FitsImageArray(layerW, layerH, (int)numImages - 1))) {
		VERBOSE("OpenCL: the %u images of %dx%d exceed the device limits; depth-map %u estimated on the CPU",
			numImages, layerW, layerH, depthData.GetView().GetID());
		return false;
	}
	const auto fail = [&]() {
		impl->DrainConfidenceEvents();
		if (impl->queue)
			clFinish(impl->queue);
		impl->ReleaseBuffers();
		if (pConfRequest)
			pConfRequest->done = false;
		return false;
	};
	impl->longestBandMsDepthMap = 0;

	// multi-resolution
	DepthData& fullResDepthData(depthData);
	const unsigned totalScaleNumber(params.bGeomConsistency ? 0u : OPTDENSE::nSubResolutionLevels);
	DepthMap lowResDepthMap;
	NormalMap lowResNormalMap;
	params.nNumViews = (int)numImages-1;
	params.nInitTopK = MINF(Params().nInitTopK, params.nNumViews); // from the default each time: the object is reused
	params.fDepthMin = depthData.dMin;
	params.fDepthMax = depthData.dMax;
	Impl::Program* const pProg = impl->GetProgram(params.nNumViews, params.bGeomConsistency, MODEL_PINHOLE); // no spherical view (above)
	if (!pProg)
		return fail();
	Impl::Program& prog = *pProg;
	const int maxPixelViews(MINF(params.nNumViews, 4));
	// the ignore mask of the reference, at the resolution of the estimate, applied at the end
	BitMatrix mask;
	const bool bMasked(DepthEstimator::ImportIgnoreMask(*depthData.GetView().pImageData, platforms, depthData.images.front().image.size(), OPTDENSE::nIgnoreMaskLabel, mask));
	// the confidence recalibration fused into this estimation (see below), and when it was enqueued
	bool bFusedConf = false;
	SEACAVE::Timer::SysType confStart = 0;
	std::vector<ClView> clViews(numImages);
	size_t numNonFinite = 0;
	// Reserve device buffers once for full resolution so intermediate levels stay on device via UpscalePlanes.
	if (!impl->Reserve(layerW, layerH, (int)numImages, params.bGeomConsistency, depthData.images.front().image.size()))
		return fail();
	cv::Size prevSize; // the size of the previous level, if its planes stayed on the device
	DepthMap outDepth;
	NormalMap outNormal;
	ConfidenceMap outConf;
	ViewsMap outViews;
	for (unsigned scaleNumber = totalScaleNumber+1; scaleNumber-- > 0; ) {
		// initialize
		const float scale = 1.f / POWI(2, scaleNumber);
		DepthData currentDepthData(DepthMapsData::ScaleDepthData(fullResDepthData, scale));
		DepthData& levelData(scaleNumber==0 ? fullResDepthData : currentDepthData);
		const Image8U::Size size(levelData.images.front().image.size());
		params.bLowResProcessed = false;
		// Keep fullResDepthData untouched until the scale-0 GPU pass completes so a CPU fallback
		// still sees the original seed maps.
		DepthMap seedDepthMap;
		NormalMap seedNormalMap;
		const DepthMap* pSeedDepth = &levelData.depthMap;
		const NormalMap* pSeedNormal = &levelData.normalMap;
		if (scaleNumber != totalScaleNumber) {
			params.bLowResProcessed = true;
			if (prevSize.area() == 0) {
				cv::resize(lowResDepthMap, seedDepthMap, size, 0, 0, cv::INTER_NEAREST);
				cv::resize(lowResNormalMap, seedNormalMap, size, 0, 0, cv::INTER_NEAREST);
				pSeedDepth = &seedDepthMap;
				pSeedNormal = &seedNormalMap;
			}
		}

		// set keep threshold to:
		params.fThresholdKeepCost = OPTDENSE::fNCCThresholdKeep;
		if (totalScaleNumber) {
			if (scaleNumber > 0 && scaleNumber != totalScaleNumber) {
				params.fThresholdKeepCost = 0.f; // disable filtering
			} else if (scaleNumber == totalScaleNumber || (!params.bGeomConsistency && OPTDENSE::nEstimationGeometricIters)) {
				params.fThresholdKeepCost = OPTDENSE::fNCCThresholdKeep*1.2f;
			}
		} else if (!params.bGeomConsistency && OPTDENSE::nEstimationGeometricIters) {
			params.fThresholdKeepCost = OPTDENSE::fNCCThresholdKeep*1.2f;
		}

		// the device buffers, then the views: cameras relative to the reference (centers subtracted in
		// double before conversion to float, as the CUDA backend does), images and neighbor depth-maps
		int levelW = 0, levelH = 0;
		for (const DepthData::ViewData& view: levelData.images) {
			levelW = MAXF(levelW, view.image.cols);
			levelH = MAXF(levelH, view.image.rows);
		}
		if (!impl->Reserve(levelW, levelH, (int)numImages, params.bGeomConsistency, size))
			return fail();
		const SEACAVE::Point3& centerRef = levelData.images[0].camera.C;
		const SEACAVE::Matrix3x3f Rref(levelData.images[0].camera.R);
		uint32_t numDepthLayers = 0;
		for (IIndex i = 0; i < numImages; ++i) {
			const DepthData::ViewData& view = levelData.images[i];
			const Image32F& image = view.image;
			const SEACAVE::Matrix3x3f K(view.camera.K), R(view.camera.R);
			const SEACAVE::Point3f C(view.camera.C - centerRef); // the reference center is (0,0,0)
			ClView& v = clViews[i];
			v.fx = K(0,0); v.fy = K(1,1); v.cx = K(0,2); v.cy = K(1,2);
			// UploadCameras (PatchMatchCUDA.cu): R*Rref^T, t = R*(Cref - C), in float
			for (int r = 0; r < 3; ++r) {
				for (int k = 0; k < 3; ++k)
					v.R[r*3+k] = R(r,0)*Rref(k,0) + R(r,1)*Rref(k,1) + R(r,2)*Rref(k,2);
				v.t[r] = R(r,0)*(-C.x) + R(r,1)*(-C.y) + R(r,2)*(-C.z);
			}
			// the view center -R^T*t in double (the geometric consistency of the kernels relies on it)
			for (int k = 0; k < 3; ++k)
				v.C[k] = (float)-((double)v.R[0*3+k]*v.t[0] + (double)v.R[1*3+k]*v.t[1] + (double)v.R[2*3+k]*v.t[2]);
			v.width = image.cols;
			v.height = image.rows;
			v.imageLayer = (uint32_t)i;
			v.depthLayer = NO_LAYER;
			if (!impl->WriteLayer(impl->images, (int)i, image))
				return fail();
			if (params.bGeomConsistency && i > 0 && !view.depthMap.empty()) {
				DepthMap depthMap(view.depthMap);
				if (depthMap.size() != image.size())
					MVS::Image::ResizeUniform(depthMap, depthMap, image.size(), cv::INTER_LINEAR);
				v.depthLayer = numDepthLayers;
				if (!impl->WriteLayer(impl->depths, (int)numDepthLayers++, depthMap))
					return fail();
			}
		}
		if (!CL::ReportError(clEnqueueWriteBuffer(impl->queue, impl->views, CL_TRUE, 0, sizeof(ClView) * numImages, clViews.data(), 0, NULL, NULL),
				"clEnqueueWriteBuffer(views)", __FILE__, __LINE__))
			return fail();
		const ClParams clParams = {params.fDepthMin, params.fDepthMax, params.nInitTopK, params.bLowResProcessed ? 1 : 0, params.fThresholdKeepCost};
		if (!CL::ReportError(clEnqueueWriteBuffer(impl->queue, impl->kernelParams, CL_TRUE, 0, sizeof(ClParams), &clParams, 0, NULL, NULL),
				"clEnqueueWriteBuffer(params)", __FILE__, __LINE__))
			return fail();

		// load depth-map and normal-map into device memory, or scale the planes of the previous level there
		const size_t area = (size_t)size.area();
		cl_float4* const estimates = impl->hostPlanes.data();
		if (prevSize.area() > 0) {
			ASSERT(params.bLowResProcessed);
			if (!impl->UpscalePlanes(prog, prevSize, size))
				return fail();
		} else {
			const bool haveDepth = !pSeedDepth->empty();
			const bool haveNormal = !pSeedNormal->empty();
			for (int r = 0; r < size.height; ++r) {
				const int baseIndex = r * size.width;
				for (int c = 0; c < size.width; ++c) {
					cl_float4& depthNormal = estimates[baseIndex + c];
					if (haveNormal) {
						const Normal& n = (*pSeedNormal)(r, c);
						depthNormal.s[0] = n.x; depthNormal.s[1] = n.y; depthNormal.s[2] = n.z;
					} else {
						depthNormal.s[0] = depthNormal.s[1] = depthNormal.s[2] = 0.f;
					}
					depthNormal.s[3] = haveDepth ? (*pSeedDepth)(r, c) : 0.f;
				}
			}
			if (!CL::ReportError(clEnqueueWriteBuffer(impl->queue, impl->planes, CL_TRUE, 0, sizeof(cl_float4) * area, estimates, 0, NULL, NULL),
					"clEnqueueWriteBuffer(planes)", __FILE__, __LINE__))
				return fail();
			if (params.bLowResProcessed && haveDepth) {
				ASSERT(pSeedDepth->isContinuous());
				if (!CL::ReportError(clEnqueueWriteBuffer(impl->queue, impl->lowDepths, CL_TRUE, 0, sizeof(float) * area, pSeedDepth->ptr<float>(), 0, NULL, NULL),
						"clEnqueueWriteBuffer(lowDepths)", __FILE__, __LINE__))
					return fail();
			}
		}

		// run the kernels; keep sub-resolution planes on the device when they fit in the costs buffer
		if (!impl->Run(prog, params, size.width, size.height))
			return fail();
		if (scaleNumber > 0 && impl->CanUpscalePlanes(size)) {
			prevSize = size;
			continue;
		}
		prevSize = cv::Size();
		DepthMap levelDepth(size);
		NormalMap levelNormal(size);
		ViewsMap levelViews(size);
		ConfidenceMap levelConf;
		if (scaleNumber == 0)
			levelConf.create(size);
		ASSERT(levelViews.isContinuous());
		if (scaleNumber == 0 && pConfRequest && params.bGeomConsistency) {
			ASSERT(!pConfRequest->spherical);
			ASSERT(levelConf.isContinuous() && levelConf.size() == size);
			bFusedConf = impl->FitsConfidence(size, *pConfRequest) && impl->CreateConfidenceKernels();
		}
		if (!CL::ReportError(clEnqueueReadBuffer(impl->queue, impl->planes, CL_FALSE, 0, sizeof(cl_float4) * area, estimates, 0, NULL, NULL),
				"clEnqueueReadBuffer(planes)", __FILE__, __LINE__))
			return fail();
		if (scaleNumber == 0 && !bFusedConf) {
			if (!CL::ReportError(clEnqueueReadBuffer(impl->queue, impl->costs, CL_FALSE, 0, sizeof(float) * area, levelConf.ptr<float>(), 0, NULL, NULL),
					"clEnqueueReadBuffer(costs)", __FILE__, __LINE__))
				return fail();
		}
		if (bFusedConf) {
			// Overlap the confidence recalibration on the device with unpacking the maps read before it.
			cl_event viewsRead = NULL;
			if (!CL::ReportError(clEnqueueReadBuffer(impl->queue, impl->selectedViews, CL_FALSE, 0, sizeof(uint32_t) * area, levelViews.getData(), 0, NULL, &viewsRead),
					"clEnqueueReadBuffer(views)", __FILE__, __LINE__))
				return fail();
			confStart = SEACAVE::Timer::GetSysTime();
			const bool bEnqueued = impl->EnqueueConfidence(size.width, size.height, true, true, bMasked ? &mask : NULL, *pConfRequest, levelConf.ptr<float>());
			const bool bViewsOk = CL::ReportError(clWaitForEvents(1, &viewsRead), "clWaitForEvents(viewsRead)", __FILE__, __LINE__);
			clReleaseEvent(viewsRead);
			if (!bEnqueued || !bViewsOk)
				return fail();
		} else if (!CL::ReportError(clEnqueueReadBuffer(impl->queue, impl->selectedViews, CL_TRUE, 0, sizeof(uint32_t) * area, levelViews.getData(), 0, NULL, NULL),
				"clEnqueueReadBuffer(views)", __FILE__, __LINE__)) {
			return fail();
		}

		// unpack device buffers
		for (int r = 0; r < size.height; ++r) {
			for (int c = 0; c < size.width; ++c) {
				const int index = r * size.width + c;
				const cl_float4& depthNormal = estimates[index];
				const Depth depth = depthNormal.s[3];
				if (!ISFINITE(depth) || !ISFINITE(depthNormal.s[0]) || !ISFINITE(depthNormal.s[1]) || !ISFINITE(depthNormal.s[2]))
					++numNonFinite;
				ASSERT(ISFINITE(depth));
				levelDepth(r, c) = depth;
				levelNormal(r, c) = Normal(depthNormal.s[0], depthNormal.s[1], depthNormal.s[2]);
				if (scaleNumber == 0) {
					if (!bFusedConf) {
						float& conf = levelConf(r, c);
						if (!ISFINITE(conf))
							++numNonFinite;
						conf = conf >= 1.f ? 0.f : 1.f - conf;
					}
					ViewsID& views = levelViews(r, c);
					if (depth > 0) {
						const uint32_t bitviews(*reinterpret_cast<const uint32_t*>(views.val));
						int j = 0;
						for (int i = 0; i < 32; ++i) {
							if (bitviews & (1u << i)) {
								views[j] = (uint8_t)i;
								if (++j == maxPixelViews)
									break;
							}
						}
						while (j < 4)
							views[j++] = 255;
					} else
						views = ViewsID(255, 255, 255, 255);
				}
			}
		}

		if (scaleNumber == 0) {
			outDepth = std::move(levelDepth);
			outNormal = std::move(levelNormal);
			outConf = std::move(levelConf);
			outViews = std::move(levelViews);
		} else {
			lowResDepthMap = std::move(levelDepth);
			lowResNormalMap = std::move(levelNormal);
		}
	}
	if (numNonFinite)
		VERBOSE("error: OpenCL PatchMatch: %u non-finite values in depth-map %u", (unsigned)numNonFinite, depthData.GetView().GetID());

	if (bFusedConf) {
		std::pair<double,double> ms(0.0, 0.0);
		if (!impl->FinishConfidence(ms))
			return fail();
		size_t numNonFiniteConf = 0;
		const size_t area = (size_t)outConf.total();
		for (size_t i = 0; i < area; ++i)
			if (!ISFINITE(outConf.ptr<float>()[i]))
				++numNonFiniteConf;
		if (numNonFiniteConf)
			VERBOSE("error: OpenCL confidence: %u non-finite values in depth-map %u", (unsigned)numNonFiniteConf, depthData.GetView().GetID());
		pConfRequest->done = true;
		++impl->numConfMaps;
		++g_numConfidenceMaps;
		DEBUG_EXTRA("Confidence-map %3u adjusted on the GPU using %u other images (fused): kernels %.1f ms, longest %.1f ms (%.1f ms)",
			depthData.GetView().GetID(), (unsigned)pConfRequest->neighbors.size(), ms.first, ms.second,
			SEACAVE::Timer::SysTime2TimeMs(SEACAVE::Timer::GetSysTime() - confStart));
	}

	// Commit outputs only after every OpenCL pass succeeded.
	fullResDepthData.depthMap = std::move(outDepth);
	fullResDepthData.normalMap = std::move(outNormal);
	fullResDepthData.confMap = std::move(outConf);
	fullResDepthData.viewsMap = std::move(outViews);

	// apply ignore mask
	if (bMasked)
		fullResDepthData.ApplyIgnoreMask(mask);

	++impl->numDepthMaps;
	++g_numDepthMaps;
	impl->longestBandMs = MAXF(impl->longestBandMs, impl->longestBandMsDepthMap);
	DEBUG_EXTRA("Depth-map for image %3u %s: %dx%d, longest band %.0f ms (%s)", depthData.images.front().GetID(),
		depthData.images.GetSize() > 2 ?
		String::FormatString("estimated using %2u images", depthData.images.size()-1).c_str() :
		String::FormatString("with image %3u estimated", depthData.images[1].GetID()).c_str(),
		depthData.depthMap.cols, depthData.depthMap.rows, impl->longestBandMsDepthMap, TD_TIMER_GET_FMT().c_str());
	return true;
}
/*----------------------------------------------------------------*/

// the recalibration of METAL::PatchMatch::AdjustConfidence (the epilogue of SceneDensify) with the kernels of
// ConfidenceCL.cl: the reference maps are uploaded into the planes and costs buffers of this instance
bool CL::PatchMatch::AdjustConfidence(DepthData& depthData, const ConfAdjustRequest& request)
{
	TD_TIMER_STARTD();
	ASSERT(impl->valid);
	const DepthMap& depthMap = depthData.depthMap;
	const NormalMap& normalMap = depthData.normalMap;
	ConfidenceMap& confMap = depthData.confMap;
	ASSERT(request.spherical == depthData.GetView().IsSpherical());
	ASSERT(!depthMap.empty() && confMap.size() == depthMap.size() && confMap.isContinuous());
	ASSERT(normalMap.empty() || normalMap.size() == depthMap.size());
	if (!impl->FitsConfidence(depthMap.size(), request))
		return false;
	const std::unique_lock<std::mutex> busy(impl->busy, std::try_to_lock);
	ASSERT(busy.owns_lock());
	if (!impl->CreateConfidenceKernels())
		return false;
	const int width(depthMap.cols), height(depthMap.rows);
	const size_t area = (size_t)width * (size_t)height;
	cl_float4* const planes = impl->hostPlanes.data();
	for (int r = 0; r < height; ++r) {
		for (int c = 0; c < width; ++c) {
			const Normal n(normalMap.empty() ? Normal::ZERO : normalMap(r,c));
			cl_float4& v = planes[r*width + c];
			v.s[0] = n.x; v.s[1] = n.y; v.s[2] = n.z;
			v.s[3] = depthMap(r,c);
		}
	}
	ConfidenceMap outConf(depthMap.size());
	std::pair<double,double> ms(0.0, 0.0);
	if (!CL::ReportError(clEnqueueWriteBuffer(impl->queue, impl->planes, CL_TRUE, 0, sizeof(cl_float4) * area, planes, 0, NULL, NULL),
			"clEnqueueWriteBuffer(planes)", __FILE__, __LINE__) ||
		!CL::ReportError(clEnqueueWriteBuffer(impl->queue, impl->costs, CL_TRUE, 0, sizeof(float) * area, confMap.ptr<float>(), 0, NULL, NULL),
			"clEnqueueWriteBuffer(costs)", __FILE__, __LINE__) ||
		!impl->RunConfidence(width, height, !normalMap.empty(), false, NULL, request, outConf.ptr<float>(), ms))
		return false;
	size_t numNonFinite = 0;
	for (size_t i = 0; i < area; ++i)
		if (!ISFINITE(outConf.ptr<float>()[i]))
			++numNonFinite;
	if (numNonFinite)
		VERBOSE("error: OpenCL confidence: %u non-finite values in depth-map %u", (unsigned)numNonFinite, depthData.GetView().GetID());
	confMap = std::move(outConf);
	++impl->numConfMaps;
	++g_numConfidenceMaps;
	DEBUG_EXTRA("Confidence-map %3u adjusted on the GPU using %u other images: kernels %.1f ms, longest %.1f ms (%s)",
		depthData.GetView().GetID(), (unsigned)request.neighbors.size(), ms.first, ms.second, TD_TIMER_GET_FMT().c_str());
	return true;
}
/*----------------------------------------------------------------*/

#pragma pop_macro("VERBOSE")

#endif // _USE_OPENCL
