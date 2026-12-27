/*
* ConfidenceCL.cl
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


// OpenCL C 1.2 kernels of the confidence recalibration of the OpenCL backend (PatchMatchCL.cpp), embedded
// into the library at configure time (ConfidenceCL_cl.h) and compiled at runtime by the driver: a port of
// ConfidenceCUDA.cu (PriorKernel, SweepKernel) with the formulas of ConfidenceRefine.h, for pinhole
// cameras only (a spherical reference or neighbor stays on the CPU sweep). One work-item per reference
// pixel. Unlike CUDA the neighbors are visited one per launch (ConfidenceSweep), so that the device holds
// the maps of a single neighbor at a time; K, Pconf and V are carried between the launches in a float4
// per pixel, accumulated in the neighbor order of CUDA and of the CPU sweep (AdjustConfidenceSweep, which
// also visits one neighbor at a time), and ConfidencePosterior evaluates the final formula.
//
// The reference is read from the PatchMatch buffers: planes (normal xyz, depth w) and the confidence,
// either the raw ZNCC cost of the estimation (confFromCost: conf = cost >= 1 ? 0 : 1 - cost, the
// conversion of the host) or a confidence uploaded from the host. ConfidencePosterior writes the
// recalibrated confidence over that input in place. A pixel the ignore mask of the reference discards
// (hasKeep, its bit in keep clear) has no depth, as after the host's ApplyIgnoreMask (CUDA RefPackedAcc).
//
// Nothing here is contracted into fused multiply-adds, as on the CPU; exp and sqrt are single precision
// (the CPU sweep evaluates exp in double), so the result differs from the CPU sweep by rounding only. The
// normal of the depth plane comes from the camera-model block (CameraModelsCL.cl, built in front of this
// file), as the CPU's from DepthGeometry.h.

#pragma OPENCL FP_CONTRACT OFF

#define CONFIRM_SIN_ANGLE 0.34202014f // sin(20 deg): triangulation angle of a full vote (ConfidenceRefine.h)

// the parameters of a reference (ConfParams of PatchMatchCL.cpp), passed by value
typedef struct {
	float fx, fy, cx, cy;      // reference pinhole intrinsics
	float invFx, invFy;        // 1/fx, 1/fy as the CPU sweep rounds them
	int width, height;         // reference size
	int hasNormal;             // the reference planes carry valid normals
	int confFromCost;          // the confidence input holds the ZNCC cost
	int hasKeep;               // keep holds the ignore mask: a bit per pixel, row-major, set = kept
	// ConfRefine::Params
	float s, tau, kPrior, w0, confFloor;
	float minConfidence, thDepth;
	float lambdaViol, violMargin;
	float epsConf;
} ConfParams;

// one neighbor (ConfNeighbor of PatchMatchCL.cpp), passed by value: the fused transforms of
// ConfNeighborHost (ConfidenceGPU.h) and its map flags
typedef struct {
	float A[9], b[3], Rrel[9], cn[3];
	int width, height;
	int hasConf;               // its confidences follow its normals in nbNormalsConfs (else cN = 1)
	int hasNormal;             // nbNormalsConfs starts with its normals, x,y,z per pixel (else no normal gate)
} ConfNeighbor;

// the pinhole model of the reference (CameraModelsCL.cl)
inline PinholeModel RefPinhole(const ConfParams* p)
{
	PinholeModel m;
	m.fx = p->fx; m.fy = p->fy; m.cx = p->cx; m.cy = p->cy;
	return m;
}

inline float Clamp01(float v) { return v < 0.f ? 0.f : (v > 1.f ? 1.f : v); }

// relative depth agreement (DepthGeometry.h IsDepthSimilar)
inline bool IsDepthSimilar(float d0, float d1, float threshold)
{
	return fabs(d0 - d1) / d0 < threshold;
}

// ConfRefine::Posterior
inline float Posterior(float confPhoto, float pGeo, float Kf, float Pconf, float V, const ConfParams* p)
{
	const float gate = 1.f - exp(-(Kf + p->kPrior * pGeo) / p->tau);
	const float posterior = (p->s * pGeo + Pconf) / (p->s + Pconf + p->lambdaViol * V);
	const float photoFactor = p->w0 + (1.f - p->w0) * confPhoto;
	float conf = Clamp01(posterior * gate * photoFactor);
	if (Kf >= 1.f) { // anti-cascade floor
		const float fl = p->confFloor * confPhoto;
		conf = conf > fl ? conf : fl;
	}
	return conf;
}
// ConfRefine::SoftDepthW (GATE 1)
inline float SoftDepthW(float qz, float dN, float thDepth)
{
	const float t = (qz - dN) / (0.5f * thDepth * qz);
	return exp(-t * t);
}
// ConfRefine::AngleW (GATE 2)
inline float AngleW(float x, float y, float z, float cx, float cy, float cz)
{
	const float ax = y*cz - z*cy, ay = z*cx - x*cz, az = x*cy - y*cx;
	const float dx = x - cx, dy = y - cy, dz = z - cz;
	const float den2 = (x*x + y*y + z*z) * (dx*dx + dy*dy + dz*dz);
	const float w = sqrt((ax*ax + ay*ay + az*az) / den2) * (1.f / CONFIRM_SIN_ANGLE);
	return w < 1.f ? w : 1.f;
}
// ConfRefine::SoftConfW (GATE 4)
inline float SoftConfW(float cN, float minConfidence, float epsConf)
{
	float t = (cN - (minConfidence - epsConf)) * (0.5f / epsConf);
	t = Clamp01(t);
	return t * t * (3.f - 2.f * t);
}

// SEACAVE::Round2Int(float)
inline int Round2Int(float x) { return (int)floor(x + 0.5f); }

// the depth of a reference pixel; none where the ignore mask discards it
inline float RefDepth(__global const float4* planes, __global const uint* keep, const ConfParams* p, int idx)
{
	return p->hasKeep && ((keep[idx >> 5] >> (idx & 31)) & 1u) == 0 ? 0.f : planes[idx].w;
}

// the depth plane around a pixel (DepthGeometry.h FitDepthGradient, DepthPlaneFit)
bool FitDepthGradient(__global const float4* planes, __global const uint* keep, const ConfParams* p, int c, int r, float* depth, float2* gradient)
{
	const int width = p->width, height = p->height;
	const float d0 = RefDepth(planes, keep, p, r*width + c);
	*depth = d0;
	if (d0 <= 0.f)
		return false;
	int hxx = 0, hxy = 0, hyy = 0, n = 0;
	float gx = 0.f, gy = 0.f;
	for (int j = -1; j <= 1; ++j) {
		const int rr = r + j;
		if (rr < 0 || rr >= height)
			continue;
		for (int i = -1; i <= 1; ++i) {
			const int cc = c + i;
			if ((i == 0 && j == 0) || cc < 0 || cc >= width)
				continue;
			const float d = RefDepth(planes, keep, p, rr*width + cc);
			if (d > 0.f && IsDepthSimilar(d0, d, 0.03f)) {
				const float depthDiff = d - d0;
				hxx += i*i; hxy += i*j; hyy += j*j;
				gx += depthDiff*(float)i; gy += depthDiff*(float)j;
				++n;
			}
		}
	}
	if (n < 3 || hxx*hyy == hxy*hxy)
		return false;
	const float invDet = 1.f/(float)(hxx*hyy - hxy*hxy);
	*gradient = (float2)(((float)hyy*gx - (float)hxy*gy)*invDet, ((float)-hxy*gx + (float)hxx*gy)*invDet);
	return true;
}

// the intra-map geometric prior (ConfidenceCUDA.cu PriorKernel, SceneDensify.cpp ComputeIntraMapPrior) into
// the w of the state; K, Pconf and V start at 0
__kernel __attribute__((reqd_work_group_size(8, 8, 1)))
void ConfidencePrior(__global const float4* planes, __global const uint* keep, const ConfParams p, __global float4* state)
{
	const int c = get_global_id(0), r = get_global_id(1);
	if (c >= p.width || r >= p.height)
		return;
	const int idx = r*p.width + c;
	float prior = 0.f;
	float w; float2 grad;
	if (FitDepthGradient(planes, keep, &p, c, r, &w, &grad)) {
		const float band = p.thDepth * 3.f;
		const float invKmin = 1.f/4.f;
		int nInl = 0; float sumE2 = 0.f;
		for (int y = -1; y <= 1; ++y) {
			const int rr = r + y;
			if (rr < 0 || rr >= p.height) continue;
			for (int x = -1; x <= 1; ++x) {
				if (x == 0 && y == 0) continue;
				const int cc = c + x;
				if (cc < 0 || cc >= p.width) continue;
				const float dN = RefDepth(planes, keep, &p, rr*p.width + cc);
				if (dN <= 0.f) continue;
				const float dpred = w + grad.x*(float)x + grad.y*(float)y;
				const float e = fabs(dN - dpred) / w;
				if (e < band) { ++nInl; const float en = e/band; sumE2 += en*en; }
			}
		}
		if (nInl >= 3) {
			const float Pplane = exp(-sumE2 / (float)nInl);
			const float gate = 1.f - exp(-(float)nInl * invKmin);
			float Pnorm = 1.f;
			if (p.hasNormal) {
				// the normal of the depth plane
				const float3 nGrad = PinholeNormalFromDepthGradient(RefPinhole(&p), (int2)(c, r), w, grad);
				Pnorm = fmax(0.f, dot(nGrad, planes[idx].xyz));
			}
			prior = Clamp01(Pplane * Pnorm * gate);
		}
	}
	state[idx] = (float4)(0.f, 0.f, 0.f, prior);
}

// SceneDensify.cpp SampleDepthBilinear (edge-aware; false: the caller takes the nearest sample)
bool SampleDepthBilinear(__global const float* depths, const ConfNeighbor* nb, float px, float py, float thDepth, float* d)
{
	const int x0 = (int)floor(px), y0 = (int)floor(py);
	if (y0 < 0 || y0 + 1 >= nb->height)
		return false;
	const int c0 = x0, c1 = x0 + 1;
	if (c0 < 0 || c1 >= nb->width)
		return false;
	const float d00 = depths[y0*nb->width + c0], d01 = depths[y0*nb->width + c1];
	const float d10 = depths[(y0+1)*nb->width + c0], d11 = depths[(y0+1)*nb->width + c1];
	if (d00 <= 0.f || d01 <= 0.f || d10 <= 0.f || d11 <= 0.f)
		return false;
	const float dmin = fmin(fmin(d00, d01), fmin(d10, d11));
	const float dmax = fmax(fmax(d00, d01), fmax(d10, d11));
	if (!IsDepthSimilar(dmin, dmax, thDepth))
		return false;
	const float wx = px - (float)x0, wy = py - (float)y0;
	*d = (d00*(1.f-wx) + d01*wx)*(1.f-wy) + (d10*(1.f-wx) + d11*wx)*wy;
	return true;
}

// the confirmation of the reference pixels by one neighbor (ConfidenceCUDA.cu SweepKernel, the body of
// its neighbor loop): adds to K (x), Pconf (y) and V (z) of the state
__kernel __attribute__((reqd_work_group_size(8, 8, 1)))
void ConfidenceSweep(__global const float4* planes, __global const uint* keep, const ConfParams p, const ConfNeighbor nb,
	__global const float* nbDepths, __global const float* nbNormalsConfs, __global float4* state)
{
	const int c = get_global_id(0), r = get_global_id(1);
	if (c >= p.width || r >= p.height)
		return;
	const int idx = r*p.width + c;
	const float depthRef = RefDepth(planes, keep, &p, idx);
	if (depthRef <= 0.f)
		return;
	// u: the reference pixel as the fused transforms take it, (c*d, r*d, d); q = A*u + b: the homogeneous pixel
	// K*X of the reference point X in the neighbor camera, so its depth there is the pinhole depth of q
	const float ud = (float)c * depthRef, vd = (float)r * depthRef, wd = depthRef;
	const float3 q = (float3)(
		nb.A[0]*ud + nb.A[1]*vd + nb.A[2]*wd + nb.b[0],
		nb.A[3]*ud + nb.A[4]*vd + nb.A[5]*wd + nb.b[1],
		nb.A[6]*ud + nb.A[7]*vd + nb.A[8]*wd + nb.b[2]);
	const float qz = PinholeDepth(q);
	if (qz <= 0.f)
		return;
	const float px = q.x/qz, py = q.y/qz;
	const int xN = Round2Int(px), yN = Round2Int(py);
	if (xN < 0 || xN >= nb.width || yN < 0 || yN >= nb.height)
		return;
	const int idxN = yN*nb.width + xN;
	const float dNn = nbDepths[idxN];
	if (dNn <= 0.f)
		return;
	float4 s = state[idx];
	// free-space violation, on the nearest sample
	if (!IsDepthSimilar(dNn, qz, p.thDepth) && dNn > qz*(1.f + p.violMargin*p.thDepth))
		s.z += 1.f;
	float dN;
	if (!SampleDepthBilinear(nbDepths, &nb, px, py, p.thDepth, &dN))
		dN = dNn;
	const float wD = SoftDepthW(qz, dN, p.thDepth);
	if (wD > 0.05f) { // else every other weight is <= 1: the vote is already negligible
		// the point in the reference camera frame, as the CPU sweep forms it (its RefPoint, with 1/fx and 1/fy
		// instead of the divisions of Pinhole::Ray)
		const float X = ((float)c - p.cx)*p.invFx*depthRef, Y = ((float)r - p.cy)*p.invFy*depthRef;
		const float wR = AngleW(X, Y, depthRef, nb.cn[0], nb.cn[1], nb.cn[2]);
		float wN = 1.f;
		if (p.hasNormal && nb.hasNormal) {
			// the reference normal rotated into the neighbor camera, against the neighbor's own normal
			const float3 rn = planes[idx].xyz;
			const float3 rnN = (float3)(
				nb.Rrel[0]*rn.x + nb.Rrel[1]*rn.y + nb.Rrel[2]*rn.z,
				nb.Rrel[3]*rn.x + nb.Rrel[4]*rn.y + nb.Rrel[5]*rn.z,
				nb.Rrel[6]*rn.x + nb.Rrel[7]*rn.y + nb.Rrel[8]*rn.z);
			const float3 nN = vload3(idxN, nbNormalsConfs);
			wN = fmax(0.f, rnN.x*nN.x + rnN.y*nN.y + rnN.z*nN.z);
		}
		const float cN = nb.hasConf ? nbNormalsConfs[3*nb.width*nb.height + idxN] : 1.f;
		const float w = wD*wR*wN*SoftConfW(cN, p.minConfidence, p.epsConf);
		if (w > 0.05f) {
			s.x += w;
			s.y += w*cN;
		}
	}
	state[idx] = s;
}

// the recalibrated confidence from the state (ConfRefine::Posterior), over the confidence input
__kernel __attribute__((reqd_work_group_size(8, 8, 1)))
void ConfidencePosterior(__global const float4* planes, __global const uint* keep, const ConfParams p, __global const float4* state, __global float* conf)
{
	const int c = get_global_id(0), r = get_global_id(1);
	if (c >= p.width || r >= p.height)
		return;
	const int idx = r*p.width + c;
	if (RefDepth(planes, keep, &p, idx) <= 0.f) {
		conf[idx] = 0.f;
		return;
	}
	const float v = conf[idx];
	const float confPhoto = p.confFromCost ? (v >= 1.f ? 0.f : 1.f - v) : v;
	const float4 s = state[idx];
	conf[idx] = Posterior(confPhoto, s.w, s.x, s.y, s.z, &p);
}
