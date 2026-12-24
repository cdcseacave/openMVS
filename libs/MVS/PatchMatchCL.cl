/*
* PatchMatchCL.cl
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


// OpenCL C 1.2 kernels of the OpenCL PatchMatch backend (PatchMatchCL.cpp), embedded into the
// library at configure time (PatchMatchCL_cl.h) and compiled at runtime by the driver, after the camera
// models of CameraModelsCL.cl (pinhole only; div_cr and sqrt_cr are there too).
//
// The scoring is the one of PatchMatchCUDA.cu (pinhole views), with two numerically stable but
// mathematically identical rewrites, so that the result agrees with a float reference on (almost)
// every hypothesis instead of only up to the cancellation noise of the original formulas:
//  - photometric: the NCC sums are shifted, the reference patch by its center pixel and the target
//    patch by its first sample (25 fetches, zero extra texture fetch; variance and covariance do not
//    change under a shift);
//  - geometric: the reprojection offset is computed directly from the relative depth error and the
//    view center instead of as the difference of two absolute pixel positions; the first stage (up
//    to the sampled depth) is never contracted and uses correctly rounded divisions.
// Images and depth-maps are image2d_array_t (CL_R/CL_FLOAT, one layer per view, the size of the largest
// view), with the clamping of each view's own size. The neighbor images are interpolated by the texture
// unit (BilinearImage below), the depth-maps bilinearly in software (their errors grow with the distance).
//
// Random numbers: a 32-bit PCG per pixel as in PatchMatchMetal.metal (seeded x*1973 + y*9277 + 1234,
// uniform in [0,1) on a 2^-24 grid) instead of curand; the helpers drawing from it are never contracted
// and take correctly rounded square roots, so a host reference draws the same numbers.
//
// Build options of the PatchMatch kernels (InitializeScore, ProcessPixel, FilterPlanes; one program per pair):
//   -DNUM_VIEWS=n  the number of neighbor views (required)
//   -DGEOM=0|1     add the geometric consistency of the neighbor depth-maps to the costs

#ifndef NUM_VIEWS
#error "NUM_VIEWS (the number of neighbor views) must be defined"
#endif
#ifndef GEOM
#define GEOM 0
#endif


// D E F I N E S ///////////////////////////////////////////////////

#define fBadCost 1.2f
#define nSizeHalfWindow 4
#define nSizeStep 2
#define N_PATCH_SAMPLES 25 // ((2*nSizeHalfWindow)/nSizeStep+1)^2
#define maxDist 4.f // the largest geometric weight (reprojection error in pixels, saturated)
#define NO_LAYER 0xffffffffu // a view without depth-map

// Mirrored from libs/MVS/PatchMatchConstants.h
#define fMinRefVariance 1e-8f
#define fMinVarianceProduct 1e-16f
#define fDepthPriorMaxVar 0.0025f
#define fDepthPriorSigma (-1.f / (1.f * 0.02f))
#define fEstimationGeometricWeight 0.1f

#define sigmaColor (-1.f / (2.f * 25.f/255.f * 25.f/255.f))

// texel (i, j) of layer l; i and j are already clamped to the view (sampler-less read, like texelFetch)
#define TEXEL(img, l, i, j) read_imagef(img, (int4)((i), (j), (int)(l), 0)).x


// S T R U C T S ///////////////////////////////////////////////////

// a view relative to the reference (PatchMatchCUDA ModelView and Camera): X_view = R*X_ref + t,
// R row-major, C = -R^T*t (computed in double on the host); imageLayer/depthLayer index the layers
// of the image and depth-map arrays (depthLayer NO_LAYER: no depth-map)
typedef struct {
	float fx, fy, cx, cy;
	float R[9];
	float t[3];
	float C[3];
	int width, height;
	uint imageLayer, depthLayer;
} View;

// the cached weights and sums of the reference patch around a pixel
typedef struct {
	float weight[N_PATCH_SAMPLES];
	float weightRefPix[N_PATCH_SAMPLES];
	float sumRef, bilateralWeightSum, varRef;
} RefPatchCache;


// F U N C T I O N S ///////////////////////////////////////////////

// the pinhole model of a view (as CUDA's camera.Model<PinholeModel>())
inline PinholeModel ViewPinhole(__constant const View* view)
{
	PinholeModel m;
	m.fx = view->fx; m.fy = view->fy; m.cx = view->cx; m.cy = view->cy;
	return m;
}

// bilinear interpolation with texel centers at i+0.5, the coordinates clamped to [-1, size] (NaN -> -1),
// the texel indices to the view; never contracted, so the weights are the same on every device
float Bilinear(__read_only image2d_array_t img, const uint layer, const int w, const int h, const float x, const float y)
{
	#pragma OPENCL FP_CONTRACT OFF
	float xb = x - 0.5f, yb = y - 0.5f;
	xb = xb > -1.f ? (xb < (float)w ? xb : (float)w) : -1.f;
	yb = yb > -1.f ? (yb < (float)h ? yb : (float)h) : -1.f;
	const float x0f = floor(xb), y0f = floor(yb);
	const float a = xb - x0f, b = yb - y0f;
	const int x0 = (int)x0f, y0 = (int)y0f;
	const int i0 = clamp(x0, 0, w - 1), i1 = clamp(x0 + 1, 0, w - 1);
	const int j0 = clamp(y0, 0, h - 1), j1 = clamp(y0 + 1, 0, h - 1);
	const float t00 = TEXEL(img, layer, i0, j0), t10 = TEXEL(img, layer, i1, j0);
	const float t01 = TEXEL(img, layer, i0, j1), t11 = TEXEL(img, layer, i1, j1);
	const float top = (1.f - a) * t00 + a * t10;
	const float bottom = (1.f - a) * t01 + a * t11;
	return (1.f - b) * top + b * bottom;
}

// the same for the neighbor images in ScorePlane, with the hardware filter (texel centers at i+0.5 as well);
// clamping the coordinates to the centers of the border texels equals clamping the texel indices to the
// view; the filter weights have only 8 bits on AMD GCN, so the costs differ slightly from the software
// interpolation (depth-map stage ~1.8x faster)
__constant sampler_t linearSampler = CLK_NORMALIZED_COORDS_FALSE | CLK_ADDRESS_CLAMP_TO_EDGE | CLK_FILTER_LINEAR;
float BilinearImage(__read_only image2d_array_t img, const uint layer, const int w, const int h, const float x, const float y)
{
	const float xc = fmax(fmin(x, (float)w - 0.5f), 0.5f), yc = fmax(fmin(y, (float)h - 0.5f), 0.5f);
	return read_imagef(img, linearSampler, (float4)(xc, yc, (float)layer, 0.f)).x;
}

// the spatial part of ComputeBilateralWeight (PatchMatchCUDA.cu), row-major over the 5x5 patch samples
__constant float spatialLUT[N_PATCH_SAMPLES] = {
	0.169013f, 0.329193f, 0.411112f, 0.329193f, 0.169013f,
	0.329193f, 0.641180f, 0.800737f, 0.641180f, 0.329193f,
	0.411112f, 0.800737f, 1.000000f, 0.800737f, 0.411112f,
	0.329193f, 0.641180f, 0.800737f, 0.641180f, 0.329193f,
	0.169013f, 0.329193f, 0.411112f, 0.329193f, 0.169013f,
};

// ComputeRefPatchCache: bilateral weights and sums of the reference patch, centered on its center pixel; the
// samples lie on texel centers, where Bilinear returns the (clamped) texel itself, so they are read directly
void ComputeRefPatchCache(__read_only image2d_array_t images, const uint layer, const int w, const int h,
	const int px, const int py, RefPatchCache* cache)
{
	const float refCenterPix = TEXEL(images, layer, clamp(px, 0, w - 1), clamp(py, 0, h - 1));
	float sumRef = 0.f, sumRefRef = 0.f, bws = 0.f;
	int idx = 0;
	for (int i = -nSizeHalfWindow; i <= nSizeHalfWindow; i += nSizeStep) {
		for (int j = -nSizeHalfWindow; j <= nSizeHalfWindow; j += nSizeStep) {
			const float refPix = TEXEL(images, layer, clamp(px + j, 0, w - 1), clamp(py + i, 0, h - 1));
			const float diff = refPix - refCenterPix;
			const float wgt = spatialLUT[idx] * exp(diff * diff * sigmaColor);
			const float wRef = wgt * diff;
			cache->weight[idx] = wgt;
			cache->weightRefPix[idx] = wRef;
			sumRef += wRef;
			sumRefRef += wRef * diff;
			bws += wgt;
			++idx;
		}
	}
	cache->sumRef = sumRef;
	cache->bilateralWeightSum = bws;
	cache->varRef = sumRefRef * bws - sumRef * sumRef;
}

// ScoreNCC: 1 - NCC in [0, 2], blended with the depth prior on low-textured patches
float ScoreNCC(const RefPatchCache* cache, const float sumTrg, const float sumTrgTrg, const float sumRefTrg,
	const float depth, const float lowDepth)
{
	if (cache->varRef <= 0.f || (lowDepth <= 0 && cache->varRef < fMinRefVariance))
		return fBadCost;
	const float varTrg = sumTrgTrg * cache->bilateralWeightSum - sumTrg * sumTrg;
	const float varRefTrg = cache->varRef * varTrg;
	if (varTrg <= 0.f || varRefTrg < fMinVarianceProduct)
		return fBadCost;
	const float covarTrgRef = sumRefTrg * cache->bilateralWeightSum - cache->sumRef * sumTrg;
	float ncc = 1.f - covarTrgRef * rsqrt(varRefTrg);
	if (lowDepth > 0 && cache->varRef < fDepthPriorMaxVar) {
		const float dd = fabs(lowDepth - depth) / lowDepth;
		const float deltaDepth = dd < 0.5f ? dd : 0.5f;
		const float factorDeltaDepth = exp(cache->varRef * fDepthPriorSigma);
		ncc = (1.f - factorDeltaDepth) * ncc + factorDeltaDepth * deltaDepth;
	}
	// min/max as a < b ? a : b, so a NaN stays NaN (and shows up) as in CUDA
	const float c2 = 2.f < ncc ? 2.f : ncc;
	return 0.f > c2 ? 0.f : c2;
}

// ScorePlane, pinhole: the homography of the plane (normal, depth at p) maps the reference ray frame
// F = [1/fx 0 u; 0 1/fy v; 0 0 1] of p into the view, HF = R*F + t*(n^T*F)/(n^T*X), M = K_view*HF
// (K_view the view's PixelHomography);
// the target patch sums are shifted by the first sample (25 fetches, zero extra texture fetch)
float ScorePlane(const RefPatchCache* cache, const float ifx, const float ify, const float u, const float v,
	__constant const View* view, __read_only image2d_array_t images, const float4 plane, const float lowDepth)
{
	const float n0 = plane.x, n1 = plane.y, n2 = plane.z;
	const float nX = plane.w * (n0 * u + (n1 * v + n2)); // n^T*X of the plane point at p
	if (nX >= 0.f)
		return fBadCost;
	const float a0 = (n0 * ifx) / nX, a1 = (n1 * ify) / nX, a2 = (n0 * u + (n1 * v + n2)) / nX; // (n^T*F)/nX
	float HF[9]; // row-major
	for (int r = 0; r < 3; ++r) {
		const float r0 = view->R[r * 3], r1 = view->R[r * 3 + 1], r2 = view->R[r * 3 + 2], tr = view->t[r];
		HF[r * 3 + 0] = r0 * ifx + tr * a0;
		HF[r * 3 + 1] = r1 * ify + tr * a1;
		HF[r * 3 + 2] = (r0 * u + (r1 * v + r2)) + tr * a2;
	}
	if (HF[8] <= 0.f)
		return fBadCost; // the patch center behind the view
	const PinholeModel K = ViewPinhole(view);
	float M[9];
	for (int c = 0; c < 3; ++c) {
		const float3 col = PinholePixelHomographyMul(K, (float3)(HF[c], HF[3 + c], HF[6 + c]));
		M[c] = col.x;
		M[3 + c] = col.y;
		M[6 + c] = col.z;
	}
	const float invZc = 1.f / M[8];
	const float ptX = M[2] * invZc, ptY = M[5] * invZc;
	if (ptX >= (float)view->width || ptX < 0.f || ptY >= (float)view->height || ptY < 0.f)
		return fBadCost;
	// the top-left patch sample and the steps along a patch row and down a patch column
	float3 X = (float3)(M[0] * -4.f + (M[1] * -4.f + M[2]), M[3] * -4.f + (M[4] * -4.f + M[5]), M[6] * -4.f + (M[7] * -4.f + M[8]));
	const float3 dx = (float3)(M[0], M[3], M[6]) * 2.f, dy = (float3)(M[1], M[4], M[7]) * 2.f;
	const uint layer = view->imageLayer;
	const int w = view->width, h = view->height;
	// Shift target intensities by the first sample so constant target patches yield exact 0.f
	// variance and low-contrast patches avoid cancellation, with 25 fetches instead of 26.
	float firstTrg = 0.f;
	float sumTrg = 0.f, sumTrgTrg = 0.f, sumRefTrg = 0.f;
	float3 baseX = X;
	int idx = 0;
	for (int i = 0; i < 5; ++i) {
		for (int j = 0; j < 5; ++j) {
			const float invZ = 1.f / X.z;
			const float rawTrg = BilinearImage(images, layer, w, h, X.x * invZ + 0.5f, X.y * invZ + 0.5f);
			if (idx == 0)
				firstTrg = rawTrg;
			const float trgPix = rawTrg - firstTrg;
			const float wgt = cache->weight[idx];
			const float wTrg = wgt * trgPix;
			sumTrg += wTrg;
			sumTrgTrg += wTrg * trgPix;
			sumRefTrg += cache->weightRefPix[idx] * trgPix;
			++idx;
			X += dx;
		}
		baseX += dy;
		X = baseX;
	}
	return ScoreNCC(cache, sumTrg, sumTrgTrg, sumRefTrg, plane.w, lowDepth);
}

// GeometricConsistencyWeight: the forward-backward reprojection error of p through the view's depth-map,
// sqrt(d^2 + 2d) saturated at maxDist; the backprojected offset follows directly from the relative depth
// error e and the view center C, which avoids the cancellation of two absolute pixel positions
// (through the pinhole reference, focal lengths fx0, fy0)
float GeometricConsistencyWeight(const float fx0, const float fy0, const float u, const float v,
	__constant const View* view, __read_only image2d_array_t depths, const float depth)
{
	if (view->depthLayer == NO_LAYER)
		return 0.f;
	float3 X1;
	float depth1;
	{
		// first stage, up to the sampled depth: exact as the host reference (a rounding difference in
		// x1 moves the bilinear depth at depth edges)
		#pragma OPENCL FP_CONTRACT OFF
		const float X0x = u * depth, X0y = v * depth, X0z = 1.f * depth;
		X1 = (float3)(
			(view->R[0] * X0x + (view->R[1] * X0y + view->R[2] * X0z)) + view->t[0],
			(view->R[3] * X0x + (view->R[4] * X0y + view->R[5] * X0z)) + view->t[1],
			(view->R[6] * X0x + (view->R[7] * X0y + view->R[8] * X0z)) + view->t[2]);
		float2 x1;
		if (!PinholeProject(ViewPinhole(view), X1, &x1))
			return maxDist;
		depth1 = Bilinear(depths, view->depthLayer, view->width, view->height, x1.x + 0.5f, x1.y + 0.5f);
	}
	if (depth1 == 0.f)
		return maxDist;
	const float e = (depth1 - PinholeDepth(X1)) / depth1;
	const float zb = depth - e * view->C[2];
	if (!(zb > 0.f))
		return maxDist;
	const float k = e / zb;
	const float ddx = fx0 * k * (view->C[2] * u - view->C[0]);
	const float ddy = fy0 * k * (view->C[2] * v - view->C[1]);
	const float distSq = ddx * ddx + ddy * ddy;
	const float r = sqrt(distSq + sqrt(distSq) * 2.f);
	return r < maxDist ? r : maxDist;
}

// the reference ray frame at pixel (x, y) (Pinhole::RayFrame): the ray (u, v, 1) and 1/fx, 1/fy
void RefRayFrame(__constant const View* ref, const int x, const int y, float* u, float* v, float* ifx, float* ify)
{
	const Matrix3 F = PinholeRayFrame(ViewPinhole(ref), (float2)((float)x, (float)y));
	*u = F.col[2].x;
	*v = F.col[2].y;
	*ifx = F.col[0].x;
	*ify = F.col[1].y;
}


// P A T C H M A T C H /////////////////////////////////////////////

// the parameters of a pyramid level (PatchMatchCUDA Params; the image size is the reference view's)
typedef struct {
	float fDepthMin, fDepthMax;
	int nInitTopK; // the number of best views averaged by InitializeScore, in [1, NUM_VIEWS]
	int bLowResProcessed; // lowDepths holds the depths of the previous level (the prior)
	float fThresholdKeepCost; // FilterPlanes: planes with a cost from here up are dropped
} Params;

// the random state of a pixel, as curand_init(1234, y, x) of the CUDA kernel is seeded in the Metal one
inline uint RandInit(const int x, const int y)
{
	return (uint)x * 1973u + (uint)y * 9277u + 1234u;
}

// the next uniform number in [0,1) (curand_uniform: (0,1]), 24 bits, so exact in float
inline float RandUniform(uint* state)
{
	const uint s = *state * 747796405u + 2891336453u;
	*state = s;
	const uint w = ((s >> ((s >> 28u) + 4u)) ^ s) * 277803737u;
	return (float)(((w >> 22u) ^ w) & 0x00FFFFFFu) * 5.9604644775390625e-8f; // 2^-24
}

// n^T*ray of a normal and the viewing ray (u, v, 1) of the pixel, summed as the host's Eigen dot product
inline float DotRay(const float3 n, const float u, const float v)
{
	#pragma OPENCL FP_CONTRACT OFF
	return n.x * u + (n.y * v + n.z);
}

// GenerateRandomUnitVector: Marsaglia's method on the unit sphere
float3 RandomUnitVector(uint* rs)
{
	#pragma OPENCL FP_CONTRACT OFF
	float q1, q2, s;
	do {
		q1 = 2.f * RandUniform(rs) - 1.f;
		q2 = 2.f * RandUniform(rs) - 1.f;
		s = q1 * q1 + q2 * q2;
	} while (s >= 1.f);
	const float sq = sqrt_cr(1.f - s);
	return (float3)(2.f * q1 * sq, 2.f * q2 * sq, 1.f - 2.f * s);
}

// GenerateRandomNormal: a random normal facing the camera along the viewing ray (u, v, 1)
float3 RandomNormal(const float u, const float v, uint* rs)
{
	const float3 n = RandomUnitVector(rs);
	return DotRay(n, u, v) > 0.f ? -n : n;
}

// MultiViewScorePlane (pinhole views): the cost of the plane against every neighbor view, plus 0.1 times
// the geometric consistency weight if GEOM
void MultiViewScorePlane(const RefPatchCache* cache, const float ifx, const float ify, const float u, const float v,
	__constant const View* views, __read_only image2d_array_t images, __read_only image2d_array_t depths,
	const float4 plane, const float lowDepth, float* costVector)
{
	#pragma OPENCL FP_CONTRACT OFF
	for (int i = 0; i < NUM_VIEWS; ++i)
		costVector[i] = ScorePlane(cache, ifx, ify, u, v, views + 1 + i, images, plane, lowDepth);
	#if GEOM
	for (int i = 0; i < NUM_VIEWS; ++i)
		costVector[i] += fEstimationGeometricWeight * GeometricConsistencyWeight(views->fx, views->fy, u, v, views + 1 + i, depths, plane.w);
	#endif
}


// K E R N E L S ///////////////////////////////////////////////////

// InitializeScore: one work-item per pixel of the rows y0 + get_global_id(1); a plane without depth gets a
// random one (depth uniform in the depth range), a plane facing away from the camera a random normal; the
// cost is the mean of the nInitTopK best views, selectedViews the views not worse than the nInitTopK-th
__kernel void InitializeScore(__constant const View* views, __constant const Params* params,
	__read_only image2d_array_t images, __read_only image2d_array_t depths, __global float4* planes,
	__global const float* lowDepths, __global float* costs, __global uint* randStates, __global uint* selectedViews,
	const int y0)
{
	#pragma OPENCL FP_CONTRACT OFF
	__constant const View* ref = views;
	const int x = get_global_id(0), y = y0 + (int)get_global_id(1);
	if (x >= ref->width || y >= ref->height)
		return;
	const int idx = y * ref->width + x;
	const float lowDepth = params->bLowResProcessed ? lowDepths[idx] : 0.f;
	RefPatchCache cache;
	ComputeRefPatchCache(images, ref->imageLayer, ref->width, ref->height, x, y, &cache);
	float u, v, ifx, ify;
	RefRayFrame(ref, x, y, &u, &v, &ifx, &ify);
	uint rs = RandInit(x, y);
	float4 plane = planes[idx];
	if (plane.w <= 0.f) {
		plane.xyz = RandomNormal(u, v, &rs);
		plane.w = RandUniform(&rs) * (params->fDepthMax - params->fDepthMin) + params->fDepthMin;
	} else if (DotRay(plane.xyz, u, v) >= 0.f) {
		plane.xyz = RandomNormal(u, v, &rs);
	}
	float costVector[NUM_VIEWS];
	MultiViewScorePlane(&cache, ifx, ify, u, v, views, images, depths, plane, lowDepth, costVector);
	// the costs in ascending order (a bubble sort of fixed length, so that every index is a constant)
	float sorted[NUM_VIEWS];
	for (int i = 0; i < NUM_VIEWS; ++i)
		sorted[i] = costVector[i];
	for (int n = NUM_VIEWS - 1; n > 0; --n) {
		for (int i = 0; i < n; ++i) {
			const float a = sorted[i], b = sorted[i + 1];
			sorted[i] = a > b ? b : a;
			sorted[i + 1] = a > b ? a : b;
		}
	}
	const int nInitTopK = params->nInitTopK;
	float cost = 0.f, costThreshold = 0.f;
	for (int i = 0; i < NUM_VIEWS; ++i) {
		if (i < nInitTopK)
			cost += sorted[i];
		if (i == nInitTopK - 1)
			costThreshold = sorted[i];
	}
	uint selectedView = 0;
	for (int i = 0; i < NUM_VIEWS; ++i)
		if (costVector[i] <= costThreshold)
			selectedView |= 1u << i;
	planes[idx] = plane;
	costs[idx] = div_cr(cost, (float)nInitTopK);
	randStates[idx] = rs;
	selectedViews[idx] = selectedView;
}

// FilterPlanes: one work-item per pixel of the rows y0 + get_global_id(1); drops the planes without depth
// or with a cost from fThresholdKeepCost up (the cost itself stays, as in CUDA)
__kernel void FilterPlanes(__constant const View* views, __constant const Params* params, __global float4* planes,
	__global const float* costs, __global uint* selectedViews, const int y0)
{
	const int x = get_global_id(0), y = y0 + (int)get_global_id(1);
	if (x >= views->width || y >= views->height)
		return;
	const int idx = y * views->width + x;
	if (planes[idx].w <= 0.f || costs[idx] >= params->fThresholdKeepCost) {
		planes[idx] = (float4)(0.f);
		selectedViews[idx] = 0;
	}
}

// UpscalePlanes: one work-item per pixel of the next pyramid level; the planes of the previous level
// (src, srcWidth per row) scaled to it by nearest neighbor through the index tables of cv::resize
// (INTER_NEAREST: source column maps[x], source row maps[width + y]), and their depths as the prior of
// the level, so that the planes stay on the device between the levels instead of the host's read-back,
// resize and upload
__kernel void UpscalePlanes(__global const float4* src, const int srcWidth, __global const int* maps,
	const int width, const int height, __global float4* planes, __global float* lowDepths)
{
	const int x = get_global_id(0), y = get_global_id(1);
	if (x >= width || y >= height)
		return;
	const float4 plane = src[maps[width + y] * srcWidth + maps[x]];
	const int idx = y * width + x;
	planes[idx] = plane;
	lowDepths[idx] = plane.w;
}

// P R O C E S S   P I X E L ///////////////////////////////////////

#define NUM_SAMPLES 32 // the Monte-Carlo draws of the view selection

// the smoothness coupling of ProcessPixel (PatchMatchCUDA.cu, docs/design/PatchMatchSmoothness.md)
#define smoothBonus 0.2f // the cost reduction of a hypothesis on the smoothed plane
#define smoothSigmaDepth (-1.f / (2.f * 0.02f * 0.02f)) // distance to the smoothed plane relative to the depth
#define smoothAngleNormal (13.f * M_PI_F / 180.f) // normal sigma 13 deg
#define smoothSigmaNormal (2.f * (-1.f / (2.f * smoothAngleNormal * smoothAngleNormal))) // applied to 1-cos
#define smoothSigmaTexture (-1.f / fDepthPriorMaxVar) // weight of the normal agreement by the texture of the reference patch
#define smoothSigmaConf (-1.f / (2.f * 0.3f * 0.3f)) // neighbor weight: confidence from its cost

inline float Dot3(const float3 a, const float3 b)
{
	#pragma OPENCL FP_CONTRACT OFF
	return a.x * b.x + (a.y * b.y + a.z * b.z); // the host's Eigen order
}

// componentwise a/b, correctly rounded
inline float3 Div3(const float3 a, const float b)
{
	return (float3)(div_cr(a.x, b), div_cr(a.y, b), div_cr(a.z, b));
}

// AggregateMultiViewScores: the mean cost over the NUM_SAMPLES view draws
inline float AggregateMultiViewScores(const uint* viewWeights, const float* costVector)
{
	#pragma OPENCL FP_CONTRACT OFF
	float cost = 0.f;
	for (int i = 0; i < NUM_VIEWS; ++i)
		if (viewWeights[i])
			cost += (float)viewWeights[i] * costVector[i];
	return cost * (1.f / NUM_SAMPLES); // a power of 2: the same as the division
}

// AggregateMultiViewScores of a plane scored only against the views drawn at least once (the others do not
// count): the same as MultiViewScorePlane followed by AggregateMultiViewScores
float AggregatedPlaneCost(const RefPatchCache* cache, const float ifx, const float ify, const float u, const float v,
	__constant const View* views, __read_only image2d_array_t images, __read_only image2d_array_t depths,
	const float4 plane, const float lowDepth, const uint* viewWeights)
{
	#pragma OPENCL FP_CONTRACT OFF
	float cost = 0.f;
	for (int i = 0; i < NUM_VIEWS; ++i) {
		if (viewWeights[i]) {
			float c = ScorePlane(cache, ifx, ify, u, v, views + 1 + i, images, plane, lowDepth);
			#if GEOM
			c += fEstimationGeometricWeight * GeometricConsistencyWeight(views->fx, views->fy, u, v, views + 1 + i, depths, plane.w);
			#endif
			cost += (float)viewWeights[i] * c;
		}
	}
	return cost * (1.f / NUM_SAMPLES);
}

// SmoothnessFactor: the factor scaling the aggregated cost of a plane by its agreement with the smoothed plane
// of the pixel (its point Xs on the pixel ray (u, v, 1), its normal ns, the pixel's normal sigma)
inline float SmoothnessFactor(const float u, const float v, const float3 Xs, const float3 ns, const float sigmaNormal, const float4 plane)
{
	#pragma OPENCL FP_CONTRACT OFF
	const float depth = plane.w;
	const float d = div_cr(Dot3(ns, (float3)(u * depth, v * depth, depth) - Xs), depth);
	return 1.f - smoothBonus * exp(d * d * smoothSigmaDepth + (1.f - Dot3(ns, plane.xyz)) * sigmaNormal);
}

// GeneratePerturbedDepth: uniform in the intersection of [(1-p)d, (1+p)d] with the depth range
inline float PerturbedDepth(const float depth, __constant const Params* params, uint* rs)
{
	#pragma OPENCL FP_CONTRACT OFF
	const float perturbation = 0.005f;
	const float lo = fmax((1.f - perturbation) * depth, params->fDepthMin);
	const float hi = fmin((1.f + perturbation) * depth, params->fDepthMax);
	return lo + RandUniform(rs) * (hi - lo);
}

// GeneratePerturbedNormal: Rodrigues rotation of the normal around a random axis by a random angle in
// [-0.005*pi, 0.005*pi]; the normal itself if the rotated one does not face the camera
float3 PerturbedNormal(const float u, const float v, const float3 n, uint* rs)
{
	#pragma OPENCL FP_CONTRACT OFF
	const float theta = (RandUniform(rs) - 0.5f) * (0.01f * M_PI_F);
	// sin and cos as Taylor polynomials: |theta| <= 0.005*pi, where the next terms (theta^7/5040, theta^8/40320)
	// are below 1e-16, so both are (almost always) correctly rounded; the device's sin/cos do not link under
	// rusticl with an unpatched libclc ("nir_shader not fully linked", Mesa 26.2)
	const float t2 = theta * theta;
	const float sinT = theta + theta * t2 * (-1.f / 6.f + t2 * (1.f / 120.f));
	const float cosT = 1.f + t2 * (-0.5f + t2 * (1.f / 24.f - t2 * (1.f / 720.f)));
	const float3 a = RandomUnitVector(rs);
	const float aDotN = Dot3(a, n);
	const float3 axn = (float3)(a.y * n.z - a.z * n.y, a.z * n.x - a.x * n.z, a.x * n.y - a.y * n.x);
	const float k = aDotN * (1.f - cosT);
	const float3 np = (n * cosT + axn * sinT) + a * k;
	return DotRay(np, u, v) >= 0.f ? n : np;
}

// ProcessPixel (PatchMatchCUDA.cu, ACMH): one work-item per pixel of the given color ((x + y + parity) even,
// parity 0 = black) of the rows y0 + get_global_id(1); reads planes, costs and selectedViews of the other
// color only, so the result depends neither on the bands nor on their order
__kernel void ProcessPixel(__constant const View* views, __constant const Params* params,
	__read_only image2d_array_t images, __read_only image2d_array_t depths, __global float4* planes,
	__global const float* lowDepths, __global float* costs, __global uint* randStates, __global uint* selectedViews,
	const int iter, const int parity, const int y0)
{
	#pragma OPENCL FP_CONTRACT OFF
	__constant const View* ref = views;
	const int width = ref->width, height = ref->height;
	const int y = y0 + (int)get_global_id(1);
	const int x = 2 * (int)get_global_id(0) + ((y + parity) & 1);
	if (x >= width || y >= height)
		return;
	const int idx = y * width + x;
	uint rs = randStates[idx];
	const float lowDepth = params->bLowResProcessed ? lowDepths[idx] : 0.f;
	RefPatchCache cache;
	ComputeRefPatchCache(images, ref->imageLayer, width, height, x, y, &cache);
	float u, v, ifx, ify;
	RefRayFrame(ref, x, y, &u, &v, &ifx, &ify);

	// adaptive sampling: per direction (0 up, 1 down, 2 left, 3 right: near, 7 samples in a widening wedge;
	// 4..7 the same far, 11 samples on the axis at 3, 5, .., 23) the neighbor of the lowest cost; its plane,
	// moved to this pixel, scored against every view
	const int neighborPositions[4] = {idx - width, idx + width, idx - 1, idx + 1};
	bool valid[8];
	int positions[8];
	float neighborDepths[8];
	float costArray[8][NUM_VIEWS];
	for (int posId = 0; posId < 8; ++posId) {
		const int axis = posId & 3;
		const int ax = axis == 2 ? -1 : axis == 3 ? 1 : 0, ay = axis == 0 ? -1 : axis == 1 ? 1 : 0;
		const int numSamples = posId < 4 ? 7 : 11;
		int bestX = 0, bestY = 0;
		float bestConf = FLT_MAX;
		for (int k = 0; k < numSamples; ++k) {
			// the CUDA table dirs: near (lateral 0, -1, 1, -2, 2, -3, 3 at distance 1, 2, 2, 3, 3, 4, 4), far
			const int m = (k + 1) >> 1;
			const int along = posId < 4 ? m + 1 : 3 + 2 * k;
			const int lateral = posId < 4 ? ((k & 1) ? -m : m) : 0;
			const int nx = x + ax * along + (ax == 0 ? lateral : 0);
			const int ny = y + ay * along + (ay == 0 ? lateral : 0);
			if (!(nx >= 0 && ny >= 0 && nx < width && ny < height))
				continue;
			const float nconf = costs[ny * width + nx];
			if (bestConf > nconf) {
				bestX = nx;
				bestY = ny;
				bestConf = nconf;
			}
		}
		valid[posId] = bestConf < FLT_MAX;
		if (valid[posId]) {
			positions[posId] = bestY * width + bestX;
			float4 plane = planes[positions[posId]];
			plane.w = PinholeInterpolatePlaneDepth(ViewPinhole(ref), (int2)(x, y), (int2)(bestX, bestY), plane.w, plane.xyz, params->fDepthMin, params->fDepthMax);
			neighborDepths[posId] = plane.w;
			MultiViewScorePlane(&cache, ifx, ify, u, v, views, images, depths, plane, lowDepth, costArray[posId]);
		}
	}

	// multi-hypothesis view selection
	float viewSelectionPriors[NUM_VIEWS];
	for (int i = 0; i < NUM_VIEWS; ++i)
		viewSelectionPriors[i] = 0.f;
	for (int posId = 0; posId < 4; ++posId) {
		if (valid[posId]) {
			const uint selectedView = selectedViews[neighborPositions[posId]];
			for (int i = 0; i < NUM_VIEWS; ++i)
				viewSelectionPriors[i] += (selectedView >> i) & 1u ? 0.9f : 0.1f;
		}
	}
	float samplingProbs[NUM_VIEWS];
	const float thCost = 0.8f * exp(((float)iter * (float)iter) * (1.f / (-2.f * 4.f * 4.f))); // a power of 2
	for (int i = 0; i < NUM_VIEWS; ++i) {
		float sumW = 0.f;
		uint count = 0, countBad = 0;
		for (int posId = 0; posId < 8; ++posId) {
			if (valid[posId]) {
				const float c = costArray[posId][i];
				if (c < thCost) {
					sumW += exp(div_cr(c * c, -2.f * 0.3f * 0.3f));
					++count;
				} else if (c >= fBadCost) {
					++countBad;
				}
			}
		}
		if (count > 2 && countBad < 3)
			samplingProbs[i] = div_cr(viewSelectionPriors[i] * sumW, (float)count);
		else if (countBad < 3)
			samplingProbs[i] = viewSelectionPriors[i] * exp(div_cr(thCost * thCost, -2.f * 0.4f * 0.4f));
		else
			samplingProbs[i] = 0.f;
	}
	{
		// PDF2CDF
		float probSum = 0.f;
		for (int i = 0; i < NUM_VIEWS; ++i)
			probSum += samplingProbs[i];
		const float invProbSum = probSum == 0.f ? INFINITY : div_cr(1.f, probSum); // 1/0 as on the host
		float sumProb = 0.f;
		for (int i = 0; i < NUM_VIEWS - 1; ++i) {
			sumProb += samplingProbs[i] * invProbSum;
			samplingProbs[i] = sumProb;
		}
		samplingProbs[NUM_VIEWS - 1] = 1.f;
	}
	uint viewWeights[NUM_VIEWS];
	for (int i = 0; i < NUM_VIEWS; ++i)
		viewWeights[i] = 0;
	for (int sample = 0; sample < NUM_SAMPLES; ++sample) {
		const float randProb = RandUniform(&rs);
		bool found = false; // the first view of the CDF above the draw (a selection chain instead of a break)
		for (int i = 0; i < NUM_VIEWS; ++i) {
			const bool hit = !found && samplingProbs[i] > randProb;
			viewWeights[i] += hit ? 1u : 0u;
			found = found || hit;
		}
	}

	// the smoothed plane of the pixel from its 4 adjacent neighbors (other color), if it has one
	bool bSmooth = false;
	float3 smoothX = (float3)(0.f), smoothNormal = (float3)(0.f);
	float smoothSigmaN = 0.f;
	{
		const float refPix = TEXEL(images, ref->imageLayer, x, y);
		float3 sumN = (float3)(0.f), sumX = (float3)(0.f);
		float sumW = 0.f;
		for (int posId = 0; posId < 4; ++posId) {
			if (!valid[posId])
				continue;
			const float4 nbPlane = planes[neighborPositions[posId]];
			if (nbPlane.w <= 0.f)
				continue;
			const int nc = x + (posId == 2 ? -1 : posId == 3 ? 1 : 0), nr = y + (posId == 0 ? -1 : posId == 1 ? 1 : 0);
			const float dc = TEXEL(images, ref->imageLayer, nc, nr) - refPix;
			const float nCost = costs[neighborPositions[posId]];
			const float w = exp(dc * dc * sigmaColor + nCost * nCost * smoothSigmaConf);
			sumW += w;
			sumN += nbPlane.xyz * w;
			const float dw = nbPlane.w * w;
			sumX += PinholeRay(ViewPinhole(ref), (float2)((float)nc, (float)nr)) * dw;
		}
		const float normN = sqrt_cr(Dot3(sumN, sumN));
		if (sumW > 1e-4f && normN > 1e-3f * sumW) {
			smoothNormal = Div3(sumN, normN);
			const float nRay = DotRay(smoothNormal, u, v);
			if (nRay < -1e-2f) {
				const float depthSmooth = div_cr(Dot3(smoothNormal, Div3(sumX, sumW)), nRay);
				smoothX = (float3)(u * depthSmooth, v * depthSmooth, depthSmooth);
				smoothSigmaN = smoothSigmaNormal * exp(cache.varRef * smoothSigmaTexture);
				bSmooth = depthSmooth > 0.f;
			}
		}
	}

	// propagate the best neighbor plane
	float4 plane = planes[idx];
	uint newSelectedViews = 0;
	for (int i = 0; i < NUM_VIEWS; ++i)
		if (viewWeights[i])
			newSelectedViews |= 1u << i;
	float minCost = FLT_MAX;
	int minCostIdx = 0;
	for (int posId = 0; posId < 8; ++posId) {
		float finalCost = FLT_MAX;
		if (valid[posId]) {
			finalCost = AggregateMultiViewScores(viewWeights, costArray[posId]);
			if (bSmooth) {
				float4 nbPlane = planes[positions[posId]];
				nbPlane.w = neighborDepths[posId];
				finalCost *= SmoothnessFactor(u, v, smoothX, smoothNormal, smoothSigmaN, nbPlane);
			}
		}
		// FindMinIndex: the first minimum (posId 0 starts as the minimum, even if invalid)
		if (posId == 0 || minCost > finalCost) {
			minCost = finalCost;
			minCostIdx = posId;
		}
	}
	float cost = AggregatedPlaneCost(&cache, ifx, ify, u, v, views, images, depths, plane, lowDepth, viewWeights);
	if (bSmooth)
		cost *= SmoothnessFactor(u, v, smoothX, smoothNormal, smoothSigmaN, plane);
	if (minCost < cost) {
		plane = planes[positions[minCostIdx]];
		plane.w = neighborDepths[minCostIdx];
		cost = minCost;
		selectedViews[idx] = newSelectedViews;
	}
	const float depth = plane.w;

	// refine the estimate: perturbed depth, perturbed normal, random normal and, with all 4 adjacent neighbors,
	// the normal of the depth plane through them
	const float depthPerturbed = PerturbedDepth(depth, params, &rs);
	const float3 normal = plane.xyz;
	const float3 perturbedNormal = PerturbedNormal(u, v, normal, &rs);
	const float3 normalRand = RandomNormal(u, v, &rs);
	int numValidPlanes = 3;
	float3 surfaceNormal = (float3)(0.f);
	if (valid[0] && valid[1] && valid[2] && valid[3]) {
		// DepthPlaneFit over the offsets (0,-1), (0,1), (-1,0), (1,0): the gradient is half the central difference
		const float d0 = planes[neighborPositions[0]].w - depth, d1 = planes[neighborPositions[1]].w - depth;
		const float d2 = planes[neighborPositions[2]].w - depth, d3 = planes[neighborPositions[3]].w - depth;
		surfaceNormal = PinholeNormalFromDepthGradient(ViewPinhole(ref), (int2)(x, y), depth, (float2)((d3 - d2) * 0.5f, (d1 - d0) * 0.5f));
		numValidPlanes = 4;
	}
	for (int i = 0; i < numValidPlanes; ++i) {
		const float4 newPlane = i == 0 ? (float4)(normal, depthPerturbed) : (float4)(i == 1 ? perturbedNormal : i == 2 ? normalRand : surfaceNormal, depth);
		float costPlane = AggregatedPlaneCost(&cache, ifx, ify, u, v, views, images, depths, newPlane, lowDepth, viewWeights);
		if (bSmooth)
			costPlane *= SmoothnessFactor(u, v, smoothX, smoothNormal, smoothSigmaN, newPlane);
		if (cost > costPlane) {
			cost = costPlane;
			plane = newPlane;
		}
	}
	planes[idx] = plane;
	costs[idx] = cost;
	randStates[idx] = rs;
}
