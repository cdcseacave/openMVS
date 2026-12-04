////////////////////////////////////////////////////////////////////
// ViewGraphCalibrator.h
//
// Copyright 2007 cDc@seacave
// Distributed under the Boost Software License, Version 1.0
// (See http://www.boost.org/LICENSE_1_0.txt)

#ifndef _SFM_VIEWGRAPHCALIBRATOR_H_
#define _SFM_VIEWGRAPHCALIBRATOR_H_


// I N C L U D E S /////////////////////////////////////////////////

#include "Camera.h"


// S T R U C T S ///////////////////////////////////////////////////

namespace SFM {

// Forward declaration
class SFM_API Scene;

/*
 * The focal of a camera from the fundamental matrices of its pairs
 * =================================================================
 *
 * The right focals turn a pair's fundamental matrix into an essential one, A = K2^T F K1 with two equal
 * singular values: every pair is one constraint on the focals of its two cameras, and the view graph holds
 * them all (Larsson and Schoenberger, "Smooth Essential-Manifold Residuals for View-Graph Calibration").
 *
 * The start: each pair's closed-form focals (Bougnoux) are votes for its two cameras; a camera whose votes
 * agree starts from their median, any other from its own focal scaled by the median vote of the scene.
 * The fit: the focals (their logarithms) minimize every pair's distance to the essential manifold,
 * (s1 - s2)^2 / (2 (s1^2 + s2^2)) of the singular values of A, as a smooth residual of two components;
 * under a Cauchy loss first, which reaches the right basin from a poor start, then under a Tukey loss,
 * which gives a pair far from the manifold (a wrong F, a degenerate one) no say at all.
 * The verdict: a camera whose pairs do not determine its focal keeps its own. Pairs of a planar scene, of a static
 * background, or without parallax lie close to the manifold at every focal; the residuals of the pairs within the
 * loss scale are then insensitive to the focal, and their scatter over that sensitivity, the standard error of the
 * estimate, is large; or only a small share of the camera's pairs is within the loss scale at all.
 * The principal points are held, and so is the focal of every camera that trusts its intrinsics, unless the view
 * graph contradicts it (a wrong calibration, an EXIF focal of a cropped frame): fitted with all the others first,
 * a trusted camera with enough votes is held where the estimate confirms its focal within a ratio, and estimated
 * where it does not.
 */
struct SFM_API ViewGraphCalibratorConfig
{
	// An estimate, and a pair's vote, outside this range of the camera's starting focal is rejected
	double minFocalRatio = 0.1;
	double maxFocalRatio = 10.0;
	// A pair of the scene gives a residual from this composite weight (docs/design/PairWeight.md) and this many
	// weighted inliers on (CalibrateFocalsFromViewGraph)
	float minPairWeight = 0.9f;
	float minInliers = 15.f;
	// A camera starts from the median of its votes when it has this many and their quartiles are within this ratio
	unsigned minVotes = 3;
	double maxVoteSpread = 1.2;
	// A trusted focal with this many votes is contradicted when its estimate, all cameras fitted, is farther from it than this ratio
	unsigned minTrustedVotes = 10;
	double maxTrustedFocalRatio = 1.1;
	// An estimate is rejected with a larger standard error of its log focal, or with fewer than this share of the camera's
	// pairs within the loss scale at it: the pairs do not determine the focal, or do not agree on one. A trusted focal
	// yields only to an estimate far more certain than a guess needs to be replaced
	double maxFocalStdError = 0.05;
	double maxTrustedFocalStdError = 0.01;
	double minSupport = 0.2;
	// The scale of the Cauchy loss of the first solve and of the Tukey loss of the second, in the residual's unit
	// (the distance to the essential manifold relative to the norm of A, at most 1/sqrt(2))
	double warmupLossScale = 1e-3;
	double lossScale = 1e-2;
};

// One pair's fundamental matrix between two cameras, on pixels about each camera's principal point: x2^T F x1 = 0
struct SFM_API FocalEdge {
	unsigned camera1, camera2; // indices of the pair's cameras
	Matrix3x3 F;
};

// The focals of the cameras the edges join, from `focals` (each camera's own, the start): of every camera that is
// not `trusted`, and of every trusted one the view graph contradicts. Returns each camera's focal: its own where it
// is held, has no edge, or its estimate is not determined by its pairs or leaves the range.
SFM_API std::vector<double> EstimateFocals(const std::vector<FocalEdge>& edges, const std::vector<double>& focals, const std::vector<bool>& trusted,
	const ViewGraphCalibratorConfig& config = ViewGraphCalibratorConfig(), unsigned numThreads = 1);

// Estimate the focals of the scene's pinhole cameras from the fundamental matrices of its pairs (EstimateFocals:
// those that do not trust their intrinsics, the others held): set each (fx = fy) and trust the camera. Returns the
// cameras estimated.
SFM_API std::unordered_set<CameraPtr> CalibrateFocalsFromViewGraph(Scene& scene, const ViewGraphCalibratorConfig& config = ViewGraphCalibratorConfig());
/*----------------------------------------------------------------*/

} // namespace SFM

#endif // _SFM_VIEWGRAPHCALIBRATOR_H_
