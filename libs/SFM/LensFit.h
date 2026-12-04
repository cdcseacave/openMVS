/*
 * LensFit.h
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
 */

#ifndef _SFM_LENSFIT_H_
#define _SFM_LENSFIT_H_

// I N C L U D E S /////////////////////////////////////////////////

#include "Camera.h"


// S T R U C T S ///////////////////////////////////////////////////

namespace SFM {

// Forward declarations
class SFM_API PairsMatcher;
struct SFM_API ViewGraphCalibratorConfig;

/*
 * The focal and the radial lens of the cameras, estimated from their pairs
 * =========================================================================
 *
 * Every pair is verified through its cameras as they are: at a focal that may be a guess, through a pinhole
 * without a lens when none is given. Where the focal is wrong or the lens strong, the pairs come out with wrong
 * poses and every reader of the pairs' geometry inherits that. Once all pairs are matched, this stage estimates
 * what the cameras lack and verifies their pairs again:
 * the focal of every pinhole camera that does not trust its own, or trusts one its pairs contradict, and
 * the radial lens of every pinhole camera that has none -- k1, k2 of the forward model PinholeCamera, OpenCV and
 * COLMAP's OPENCV share, x_d = x_u (1 + k1 r^2 + k2 r^4) on coordinates normalized by the focal around the
 * principal point. The principal point is held.
 *
 * Which pairs: those between two pinhole cameras, one at least to calibrate, that hold
 * MatchConfig::lensFitMatchesPerPair matches (verified or not), heaviest first by composite weight until every
 * camera to calibrate has lensFitMaxPairs. A camera with a lens given takes part with its matches undistorted
 * through it.
 * In order:
 * 1. The lens across the view graph. A pair's matches give its fundamental matrix together with a one-coefficient
 *    (division) lens of each of its cameras, by RANSAC; a camera's lens is the median over its pairs. Every
 *    pair's fundamental matrix is then estimated on its matches undistorted through those lenses: free of the
 *    lens, which a pinhole fundamental matrix reads as a wrong focal.
 * 2. The focal across the view graph (ViewGraphCalibrator.h), from those fundamental matrices: of the cameras that
 *    do not trust theirs, and of those whose pairs contradict the one they trust. A camera whose pairs do not
 *    determine its focal (a planar scene, a static background, no parallax) keeps its own, and trusts it from
 *    here: such pairs verify through it as well as through any other.
 * 3. The lens on the matches themselves. Every pair is posed from its fundamental matrix at its cameras' focals,
 *    and those that turn lensFitMinRotation to lensFitMaxRotation give lensFitMatchesPerPair of their inliers
 *    (drawn by a generator seeded from the pair, the same on every platform) to one joint fit: the lens of every
 *    camera with lensFitMinPairs such pairs, from the lens of step 1, with the focal of those step 2 estimated
 *    (the two trade against each other) and each pair's relative pose (its 5 unknowns eliminated first). The loss is the first-order
 *    distance of each match's two measured, distorted pixels to the pair's epipolar constraint, each side
 *    through its own lens and focal, under soft L1 at lensFitLossScale pixels.
 * 4. The check of the trusted focals: the fit again with them free; a camera takes its focal free where its
 *    median error falls lensFitFocalMinErrorDrop below the fit that held it.
 * 5. The verdict, against what the pairs' poses alone explain: a lens is kept, with the focal fitted beside it,
 *    when it stays one to one past the image corner, the focal stays within 1.3 times its start (within 5%
 *    unless the lens halves the error), and it lowers the camera's median error lensFitMinErrorDrop below no
 *    lens at the same focal (an error under 0.01 px leaves nothing for a lens to explain). Beside a lens the matches do not need, a fitted focal follows the lens'
 *    noise: a camera whose lens is not kept keeps the focal of step 2, which read every match of its pairs (the
 *    fit reads a draw of them), and a trusted focal the check freed is fitted again without the lens.
 * Every pair of a camera whose focal or lens changed is then verified again through them.
 */

// The undistortion displacement of a radial lens (k1, k2 on coordinates normalized by `focal`) at the
// distorted image radius `radius`, both in pixels: radius minus the undistorted radius. Negative for
// a barrel lens (undistortion moves the point outward), positive for a pincushion.
SFM_API REAL LensDisplacement(REAL focal, REAL k1, REAL k2, REAL radius);

// Whether the forward radial map r (1 + k1 r^2 + k2 r^4) rises from the centre until it passes
// `radius` (normalized, > 0): the lens is one to one out to there and its undistortion has one answer
SFM_API bool IsLensOneToOne(REAL k1, REAL k2, REAL radius);

// What the stage decided for one camera
struct SFM_API LensFitOutcome {
	enum Status : uint8_t {
		EXCLUDED = 0,  // no lens to fit: spherical, a lens given, or the lens fit off
		TOO_FEW_PAIRS, // not fitted: fewer pairs than MatchConfig::lensFitMinPairs
		FOLDS,         // refused: the fitted lens is not one to one out to the image corner
		NO_ERROR_DROP, // refused: its median error fell less than MatchConfig::lensFitMinErrorDrop, the focal ran away beside it, or the solver failed
		FITTED         // the lens was kept and set on the camera
	};
	CameraPtr pCamera = NULL;
	Status status = EXCLUDED;
	REAL focalBefore = 0, focal = 0; // the focal it had and the one it has now, pixels (the mean of fx, fy; fx and fy scale alike); 0 for a spherical camera
	bool trustGained = false;        // it did not trust its focal and now does: its estimate, or its own where its pairs do not determine one
	REAL k1 = 0, k2 = 0;             // the lens fitted (FITTED, FOLDS, NO_ERROR_DROP)
	unsigned numPairs = 0;           // its pairs in the joint fit
	double medianBefore = 0;         // median Sampson error without lens at the fitted focal, the poses refined, pixels
	double medianAfter = 0;          // the same of the joint fit
	double cornerDisplacement = 0;   // LensDisplacement of the fitted lens at the image corner, pixels; 0 for a lens that folds before it
};

// What the stage did
struct SFM_API LensFitReport {
	std::vector<LensFitOutcome> cameras; // one per scene camera, in scene.cameras order
	double seconds = 0;                  // without the verification of the pairs

	// the cameras whose focal, lens or trust the stage changed: their pairs were verified again
	std::unordered_set<CameraPtr> ChangedCameras() const;
};

// The focal and lens stage of the matching, once every pair is verified (MatchConfig::viewGraphCalibrationEnabled
// for the focals, MatchConfig::lensFitEnabled for the lenses): sets every focal estimated and every lens kept on its
// camera (with the focals on, every camera of a pair that gave a fundamental matrix then trusts its focal), and
// verifies again every pair of a camera it changed
// (PairsMatcher::ComputeRelativePoses, which also recomputes the pair weights)
SFM_API LensFitReport CalibrateFocalsAndFitLenses(PairsMatcher& pairsMatcher, const ViewGraphCalibratorConfig& vgConfig);

} // namespace SFM

#endif // _SFM_LENSFIT_H_
