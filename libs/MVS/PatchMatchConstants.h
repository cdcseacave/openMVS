/*
* PatchMatchConstants.h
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

/*
* Single source of truth for the weighted-ZNCC, coarse depth-prior, and geometric-consistency
* constants shared by the CPU (DepthMap.cpp) and CUDA/HIP (PatchMatchCUDA.cu) PatchMatch
* estimators.
*
* The OpenCL kernels (PatchMatchCL.cl) receive them as build options; Metal (PatchMatchMetal.metal)
* mirrors these exact values in its embedded shader source.
*/

#ifndef _MVS_PATCHMATCH_CONSTANTS_H_
#define _MVS_PATCHMATCH_CONSTANTS_H_

namespace MVS {

namespace PatchMatchConstants {

// Minimum bilaterally weighted reference-patch variance (varRef = sumRefRef * bws - sumRef^2)
// accepted when no coarse-level depth prior exists.
static constexpr float fMinRefVariance = 1e-8f;

// Minimum variance product (varRef * varTrg) accepted by weighted ZNCC.
static constexpr float fMinVarianceProduct = 1e-16f;

// Upper bound on varRef for blending the coarse-level depth prior into NCC (and the texture-less
// scale of the GPU smoothness coupling). Applied to varRef directly (not divided by bws) so
// coarse depths do not pull well-textured fine-resolution matches.
static constexpr float fDepthPriorMaxVar = 0.0025f;

// Exponential decay of the coarse-level depth-prior weight as a function of varRef.
static constexpr float fDepthPriorSigma = -1.f / (1.f * 0.02f);

// Weight of the geometric-consistency reprojection cost added to the photometric cost.
static constexpr float fEstimationGeometricWeight = 0.1f;

} // namespace PatchMatchConstants

} // namespace MVS

#endif // _MVS_PATCHMATCH_CONSTANTS_H_
