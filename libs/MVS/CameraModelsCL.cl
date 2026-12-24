/*
* CameraModelsCL.cl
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


// the camera models of the OpenCL kernels: one hand mirror of libs/Math/Camera/CameraModels.h and
// libs/Common/DepthGeometry.h (OpenCL C has no Eigen), function by function; keep it in step with them.
// Embedded at configure time (CameraModelsCL_cl.h); CL::Device::BuildProgram puts it in front of every
// program (PatchMatchCL.cl). Only the pinhole model: a depth-map with a spherical view is estimated on the
// CPU.
//
// Numerics: the divisions are correctly rounded (div_cr), as the host's are; the programs differ in
// their file-wide contraction, so every function here states its own (FP_CONTRACT in its body) and gives
// the same bits in each of them. A matrix is passed as its columns (Matrix3: OpenCL C has no 3x3 type);
// the Eigen comma initializers there list the rows.
// With -DMODEL_MATH_TEST the block alone builds the test kernel TestModelMath (CL::EvaluateModelMath,
// OpenCLModelMathTest), which evaluates it on samples the test compares against the C++ models.


// quotient a/b correctly rounded on a device without CL_FP_CORRECTLY_ROUNDED_DIVIDE_SQRT: the default
// quotient (up to 2.5 ulp in OpenCL C 1.2) corrected with its exact remainder and the reciprocal;
// normal range only (denormals are flushed anyway)
inline float div_cr(const float a, const float b)
{
	const float q = a / b;
	const float r = fma(-q, b, a);
	return fma(r, 1.f / b, q);
}

// sqrt(x) correctly rounded for x > 0 (the device's sqrt may be 1 ulp off): one Newton step on the exact
// residual
inline float sqrt_cr(const float x)
{
	const float s = sqrt(x);
	const float r = fma(-s, s, x);
	return fma(r, 0.5f / s, s);
}

// the camera model of a program's views (-DMODEL, a part of the program key next to NUM_VIEWS and GEOM in
// PatchMatchCL.cpp; the programs built without it take the default): only the pinhole model so far
#define MODEL_PINHOLE 0
#ifndef MODEL
#define MODEL MODEL_PINHOLE
#endif
#if MODEL != MODEL_PINHOLE
#error "the OpenCL kernels implement the pinhole camera model only"
#endif

// a 3x3 matrix by its columns
typedef struct {
	float3 col[3];
} Matrix3;

// CameraModels.h Pinhole: focal lengths and principal point in pixels
typedef struct {
	float fx, fy, cx, cy;
} PinholeModel;

// Pinhole::Ray: PixelToNormalized, on the z=1 plane
inline float3 PinholeRay(const PinholeModel m, const float2 x)
{
	#pragma OPENCL FP_CONTRACT OFF
	return (float3)(div_cr(x.x - m.cx, m.fx), div_cr(x.y - m.cy, m.fy), 1.f);
}

// Pinhole::Depth: the depth of a camera-frame point; also that of its homogeneous pixel K*X, as the last
// row of K is (0,0,1)
inline float PinholeDepth(const float3 X)
{
	return X.z;
}

// Pinhole::Project: Perspective, then NormalizedToPixel (Pinhole::ProjectFast is the same); true iff X is
// in front of the camera, the pixel is computed anyway
inline bool PinholeProject(const PinholeModel m, const float3 X, float2* x)
{
	#pragma OPENCL FP_CONTRACT OFF
	const float z = PinholeDepth(X);
	const float invZ = div_cr(1.f, z);
	*x = (float2)(m.fx * (X.x * invZ) + m.cx, m.fy * (X.y * invZ) + m.cy);
	return z > 0.f;
}

// Pinhole::RayFrame: rows (1/fx,0,r.x), (0,1/fy,r.y), (0,0,1), r = Ray(x)
inline Matrix3 PinholeRayFrame(const PinholeModel m, const float2 x)
{
	#pragma OPENCL FP_CONTRACT OFF
	Matrix3 F;
	F.col[0] = (float3)(div_cr(1.f, m.fx), 0.f, 0.f);
	F.col[1] = (float3)(0.f, div_cr(1.f, m.fy), 0.f);
	F.col[2] = PinholeRay(m, x);
	return F;
}

// Pinhole::PixelHomography (K, the same for every ray) times h, without the products by the zeros of K;
// contracted, as the PatchMatch scoring that maps its homography through it
inline float3 PinholePixelHomographyMul(const PinholeModel m, const float3 h)
{
	#pragma OPENCL FP_CONTRACT ON
	return (float3)(m.fx * h.x + m.cx * h.z, m.fy * h.y + m.cy * h.z, h.z);
}

// DepthGeometry.h NormalFromDepthGradient(Pinhole, x, depth, gradient): the normal of the depth plane
// through pixel x in closed form, normalized as Eigen does (the dot product summed as x + (y + z))
inline float3 PinholeNormalFromDepthGradient(const PinholeModel m, const int2 x, const float depth, const float2 gradient)
{
	#pragma OPENCL FP_CONTRACT OFF
	const float3 n = (float3)(m.fx * gradient.x, m.fy * gradient.y, ((m.cx - (float)x.x) * gradient.x + (m.cy - (float)x.y) * gradient.y) - depth);
	const float sq = n.x * n.x + (n.y * n.y + n.z * n.z);
	if (!(sq > 0.f))
		return n;
	const float norm = sqrt_cr(sq);
	return (float3)(div_cr(n.x, norm), div_cr(n.y, norm), div_cr(n.z, norm));
}

// DepthGeometry.h InterpolatePlaneDepth(Pinhole, x, nx, nDepth, normal, dMin, dMax): the depth at pixel x
// of the plane through the neighbor pixel nx at depth nDepth with the given normal; a neighbor on the same
// column or row is intersected in that slice, any other one along the ray through x; nDepth if the plane
// is parallel to the ray or the depth falls outside [dMin, dMax]
inline float PinholeInterpolatePlaneDepth(const PinholeModel m, const int2 x, const int2 nx, const float nDepth, const float3 n,
	const float dMin, const float dMax)
{
	#pragma OPENCL FP_CONTRACT OFF
	float num, denom;
	if (x.x == nx.x) {
		const float rayY = div_cr((float)x.y - m.cy, m.fy);
		const float nRayY = div_cr((float)nx.y - m.cy, m.fy);
		denom = n.z + rayY * n.y;
		num = nDepth * (n.z + nRayY * n.y);
	} else if (x.y == nx.y) {
		const float rayX = div_cr((float)x.x - m.cx, m.fx);
		const float nRayX = div_cr((float)nx.x - m.cx, m.fx);
		denom = n.z + rayX * n.x;
		num = nDepth * (n.z + nRayX * n.x);
	} else {
		const float3 nX = (float3)(div_cr(nDepth * ((float)nx.x - m.cx), m.fx), div_cr(nDepth * ((float)nx.y - m.cy), m.fy), nDepth);
		const float3 r = (float3)(div_cr((float)x.x - m.cx, m.fx), div_cr((float)x.y - m.cy, m.fy), 1.f);
		num = n.x * nX.x + (n.y * nX.y + n.z * nX.z);
		denom = n.x * r.x + (n.y * r.y + n.z * r.z);
	}
	if (fabs(denom) < FLT_EPSILON)
		return nDepth;
	const float depth = div_cr(num, denom);
	return depth >= dMin && depth <= dMax ? depth : nDepth;
}


#ifdef MODEL_MATH_TEST

// the inputs and outputs of TestModelMath; CLDevice.h holds the same struct
typedef struct {
	// inputs
	float pinhole[4];      // Pinhole fx, fy, cx, cy
	float X[3];            // a camera-frame point
	float pixel[2];        // a pixel
	float h[3];            // a column the pixel homography maps
	float normal[3];       // a plane normal
	float nDepth, dMin, dMax;
	float depth, gradient[2];
	int ipixel[2], npixel[2]; // a pixel and a neighbor of it
	// outputs
	float ray[3];          // Ray(pixel)
	float frame[9];        // RayFrame(pixel), row-major
	float projected[2];    // Project(X)
	float visible;         // its return value (0 or 1)
	float homography[3];   // PixelHomography(ray)*h
	float normalOut[3];    // NormalFromDepthGradient(pinhole, ipixel, depth, gradient)
	float interpolated;    // InterpolatePlaneDepth(pinhole, ipixel, npixel, nDepth, normal, dMin, dMax)
} ModelMathSample;

__kernel void TestModelMath(__global ModelMathSample* samples, const int numSamples)
{
	const int i = get_global_id(0);
	if (i >= numSamples)
		return;
	__global ModelMathSample* s = samples + i;
	PinholeModel m;
	m.fx = s->pinhole[0]; m.fy = s->pinhole[1]; m.cx = s->pinhole[2]; m.cy = s->pinhole[3];
	const float2 pixel = (float2)(s->pixel[0], s->pixel[1]);
	const float3 r = PinholeRay(m, pixel);
	s->ray[0] = r.x; s->ray[1] = r.y; s->ray[2] = r.z;
	const Matrix3 F = PinholeRayFrame(m, pixel);
	for (int c = 0; c < 3; ++c) {
		s->frame[c] = F.col[c].x;
		s->frame[3 + c] = F.col[c].y;
		s->frame[6 + c] = F.col[c].z;
	}
	float2 x;
	s->visible = PinholeProject(m, (float3)(s->X[0], s->X[1], s->X[2]), &x) ? 1.f : 0.f;
	s->projected[0] = x.x; s->projected[1] = x.y;
	const float3 hx = PinholePixelHomographyMul(m, (float3)(s->h[0], s->h[1], s->h[2]));
	s->homography[0] = hx.x; s->homography[1] = hx.y; s->homography[2] = hx.z;
	const int2 ix = (int2)(s->ipixel[0], s->ipixel[1]), nx = (int2)(s->npixel[0], s->npixel[1]);
	const float3 n = PinholeNormalFromDepthGradient(m, ix, s->depth, (float2)(s->gradient[0], s->gradient[1]));
	s->normalOut[0] = n.x; s->normalOut[1] = n.y; s->normalOut[2] = n.z;
	s->interpolated = PinholeInterpolatePlaneDepth(m, ix, nx, s->nDepth, (float3)(s->normal[0], s->normal[1], s->normal[2]), s->dMin, s->dMax);
}

#endif // MODEL_MATH_TEST
