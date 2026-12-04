# Two-View Verification, Lens Fit and Focal Calibration

## Purpose and scope

Every candidate pair of images (`PairSelection.md`) is matched and then verified geometrically: a robust estimate of
the relative pose (or fundamental matrix) separates inlier matches from outliers, and the surviving matches become the
pair's evidence for everything downstream. That verification depends on the cameras. A camera whose focal is a guess or
wrong, or whose lens is unmodelled, makes every pair it belongs to come out with a wrong pose, so after all pairs are
verified one stage estimates what the cameras lack and verifies again the pairs it changed:

1. `GeometricFilter`: the per-pair verification (RANSAC, the E-or-F choice, the strict match filter).
2. `CalibrateFocalsAndFitLenses` (`LensFit.h/cpp`): the focal of every pinhole camera that does not trust its own or
   trusts one its pairs contradict, and the radial lens (k1, k2) of every pinhole camera that has none. It reads the
   lens and the focal off the view graph first (`ViewGraphCalibrator.h/cpp` for the focal), then refines both on the
   matches.

The stage runs in `Scene::MatchPairs` after matching, before the planar twin switch (`DenseMatching.md`), the pairs
export, the triplet scores (`TripletScores.md`) and every reconstruction stage. Spherical cameras take part only in the
first step (see Spherical branch). Where the intrinsics come from (EXIF, forced values, trusted or not) is in
`ImportAndCameras.md`.

## Per-pair verification (`PairsMatcher::GeometricFilter`)

A pair needs at least 8 matches. The estimator is chosen once per pair by `SelectGeometryBranch`:

| branch | chosen when | estimator | result |
|---|---|---|---|
| ESSENTIAL | both cameras trust their intrinsics (and `forceFundamental` is off) | `poselib::estimate_relative_pose_bearings` on unit bearings (5-point RANSAC with cheirality) | relative pose, E, and F when both cameras are pinhole |
| FUNDAMENTAL | anything else | `poselib::estimate_fundamental` (7-point RANSAC) | F; the pose only if both cameras trust their intrinsics or `forceFundamentalDecomposition` is set |
| SHARED_FOCAL | `forceFundamentalWithFocal` and one shared pinhole camera | `poselib::estimate_shared_focal_relative_pose` with the real-focal check | pose at the estimated focal |

`forceFundamental`, `forceFundamentalWithFocal` and `forceFundamentalDecomposition` are `MatchConfig` fields with no
command-line option; the default flow uses ESSENTIAL for trusted cameras and FUNDAMENTAL for the rest.

- **RANSAC**: 100 to 10000 iterations; `max_error` is `MatchConfig::maxEpipolarError` (4 px, 0 turns verification off
  and every match is an inlier). The ESSENTIAL branch converts the pixel bar to an angle per camera
  (`Camera::PixelErrorToAngular`) and averages the two, the unit of the unit-norm Sampson residual on the sphere. A pair
  that already carries a pose or an F seeds RANSAC with it.
- **Acceptance**: the number of inliers must reach `minMatches` (50 for AKAZE/ORB, 15 for SIFT and SIFTGPU, from
  `DefaultsForFeatureType`); otherwise the pair's matches are invalidated.
- **FUNDAMENTAL to pose** (`DecomposeFundamentalToPose`): E = K2^T F K1, then `ImagePair::RecoverPose` takes, of the four
  factorizations of E, the one that puts the most correspondences in front of both cameras (the correspondences are
  unit bearings, each unprojected by its own camera). Fewer than `minMatches` in front invalidates the pair. If the
  intrinsics are inaccurate the decomposition keeps very few inliers.
- **Strict filter** (`ImagePair::FilterMatches`, on when `IsMatchesFilterOn()`): drops inliers by cheirality, by
  triangulation angle (`minTriangulationAngle`, 0.5 deg), by reprojection error (`reprojThreshold`, 6 px) and by
  epipole proximity (`epipoleFilterThreshold`, 0 = off), and measures the pair's median ray angle. Fewer than
  `minMatches` survivors invalidate the pair. The survivors are the sparse (descriptor) segment of `matches`.
- **F is composed** from E and the two K only when both cameras are pinhole; consumers branch on `pair.F.has_value()`
  and otherwise use E on bearings.
- `RefineRelativePose` polishes a calibrated pose over weighted matches with the estimator's own bearing refinement
  (used by the dense pair assembly, `DenseMatching.md`); it acts only on the ESSENTIAL branch.

`PairsMatcher::ComputeRelativePoses` verifies pairs again after a camera changes: all pairs, or those of a given set of
cameras, optionally only those whose cameras trust their intrinsics or only those missing a pose. A pair from the dense
one-pass flow is re-verified by `ReverifyPairDense` (sparse and dense segments kept apart), every other pair by
`GeometricFilter` with its outliers rejoining the candidates. The pair weights are recomputed afterwards.

## Focal and lens stage (`CalibrateFocalsAndFitLenses`)

Before this stage, a camera whose focal is an estimate (an EXIF 35 mm-equivalent focal or the default ratio of the
long side) does not trust its intrinsics, so its pairs were verified through F; a camera that trusts a wrong focal had
its pairs verified through E at it, which keeps few of their matches. The stage therefore reads the matches, not the
verified geometry.

**Which cameras.** Every pinhole camera that has no lens (its lens is fitted) or does not trust its focal (its focal
is estimated). A camera with a lens given (forced `--k1`/`--k2`, imported, or fitted by an earlier run of a resumed
scene) keeps it, and its matches are read undistorted through it; with a trusted focal as well it only informs the
cameras it pairs with. `MatchConfig::lensFitEnabled` and `MatchConfig::viewGraphCalibrationEnabled` (both on, no
command-line flag) turn the lenses and the focals off separately.

**Which pairs** (`MakePairs`). The pairs between two pinhole cameras, one at least to calibrate, that hold
`lensFitMatchesPerPair` (200) matches, verified or not; heaviest first by composite weight (`PairWeight.md`), the pairs
without a weight after them by their number of matches, until every camera to calibrate has `lensFitMaxPairs` (150).
A pair gives its first 2000 matches (the verified sparse ones lead).

**1. The lens across the view graph** (`EstimateFundamentals`). A pinhole fundamental matrix of a camera with a strong
lens is biased, and the focal it gives with it: on the barrel test captures its focal votes spread over a factor of
three. So each pair's matches first give a fundamental matrix together with a one-coefficient lens of the division
model, `x_u = x_d / (1 + k r_d^2)`, by RANSAC (`poselib::estimate_shared_rd_fundamental`, one coefficient for the two
images of one camera; one match in four, at most 1000 iterations). That coefficient is the pair's vote, and a
camera's lens is the median of its votes (3 at least). A camera votes with the pairs of its own images; only one with
fewer than 3 of them votes with its pairs with other cameras (`poselib::estimate_rd_fundamental`, two coefficients:
slower, and less well posed). Every pair's fundamental matrix is then estimated by RANSAC on its matches undistorted
through its cameras' lenses, and a pair left with fewer than 100 inliers is dropped.

**2. The focal across the view graph** (`EstimateFocals`, `ViewGraphCalibrator.cpp`). The right focals turn a pair's
fundamental matrix into an essential one, `A = K2^T F K1` with two equal singular values, so every pair is a
constraint on the focals of its two cameras.
- *Votes*: each pair's closed-form focals (Bougnoux), as ratios of the cameras' own; a vote outside `minFocalRatio`
  (0.1) to `maxFocalRatio` (10) is dropped.
- *Start*: the median of a camera's votes when it has `minVotes` (3) and their quartiles are within `maxVoteSpread`
  (1.2) of each other; else its own focal scaled by the median vote of the scene.
- *Fit*: the logarithms of the focals minimize every pair's distance to the essential manifold relative to the norm of
  `A`, `(s1 - s2)^2 / (2 (s1^2 + s2^2))`, written as a smooth residual of two components (Larsson and Schoenberger,
  "Smooth Essential-Manifold Residuals for View-Graph Calibration": between the complements of the two null spaces of
  `A` the constraint is linear, and the Gauss-Newton model has full rank); under a Cauchy loss first
  (`warmupLossScale` 1e-3), then under a Tukey loss (`lossScale` 1e-2), which gives a pair far from the manifold no
  say. The principal points are held.
- *Which focals*: those of the cameras that do not trust theirs, and of those whose trusted focal the view graph
  contradicts. A trusted camera with `minTrustedVotes` (10) votes is first fitted with all the others; where its
  estimate is within `maxTrustedFocalRatio` (1.1) of its focal it is confirmed, and the fit runs again with the
  confirmed cameras held. The votes themselves do not decide it: on a scene of weak geometry their median sits
  10% off while the fit is within 1.5%. A trusted camera with fewer votes is held.

- *Verdict*: an estimate is kept when `minSupport` (a fifth) of the camera's pairs are within the loss scale at it,
  and its standard error is at most `maxFocalStdError` (5% of the focal; `maxTrustedFocalStdError`, 1%, for a
  camera that trusts its focal): over those pairs, the scatter of their residuals over their sensitivity to its log
  focal. Accurate fits hold 38% of their pairs and more (one of four on a
  camera of four pairs); a fit 85% short on a BlendedMVS object scene held 14 of about 150 at a standard error of 3.9%. The
  pairs of a planar scene, of a static background (a turntable), of a small object under a long lens or without
  parallax lie near the essential manifold at every focal, their residuals do not react to it, and the fit lands
  anywhere (34 to 112% off on five scenes of BlendedMVS, four small objects and an aerial view, at standard errors of
  5.6 to 33%; accurate fits reach 4.1%). Such a camera keeps its own focal, and never has a trusted one contradicted.

Every camera of a pair that gave a fundamental matrix trusts its focal from here (`fx = fy` scaled alike): its
estimate, or its own where its pairs do not determine one. Such pairs verify through the camera's own focal as well as through any
other, and an untrusted camera's pairs would carry no pose for the reconstruction to use.

**3. The lens and the focal on the matches** (`PosePairs`, `FitLenses`). Every pair is posed from its fundamental
matrix at its cameras' focals (`E = K2^T F K1`, the factorization that puts the most inliers in front of both views);
those that turn `lensFitMinRotation` (5 deg) to `lensFitMaxRotation` (45 deg) and hold 200 inliers give 200 of them,
drawn by a generator seeded from the pair's images, to one joint fit. A camera with fewer than `lensFitMinPairs` (6)
such pairs is not fitted. The unknowns are the lens of every camera that has none, from the Brown lens closest to the
one of step 1, beside it the focal of the cameras step 2 estimated (the two trade against each other), and each pair's
relative pose (5 unknowns, eliminated first). The loss is the first-order distance of each match's two measured, distorted pixels to the pair's epipolar
constraint, each side through its own lens and focal, under a soft L1 at `lensFitLossScale` (1 px).

**4. The check of the trusted focals.** The fit runs again with the focal of every fitted camera free; a camera that
trusts its focal takes the free one where its median error falls `lensFitFocalMinErrorDrop` (10%) below the fit that
held it (where only some cameras do, the fit runs once more with those free).

**5. The verdict.** A lens is kept, with the focal fitted beside it, when it stays one to one past the image corner
(with a 5% margin), the focal stays within reach of its start, and it lowers the camera's median error
`lensFitMinErrorDrop` (10%) below what the pairs' poses alone explain without a lens at the same focal; a median
error under 0.01 px means there is nothing for a lens to explain. The reach of the focal: 1.3 times beside a lens
that halves the median error, 5% beside any other. Beside the strong synthetic lenses the focal moves up to 1.22
times, and those lenses lower the error by 73% and more; on lens-free images it moves 1 to 3% beside a lens that
lowers the error 11 to 20%. Past its reach the focal ran away along the valley it shares with a mild lens and the
pairs' poses: 715 to 848 px on a Polycam capture and 884 to 1121 px on a Hypersim scene, the error 20% lower, and
577 to 3112 px on seven pairs of a BlendedMVS scene.
Beside a lens the matches do not need, a fitted focal follows the lens' noise, so a camera whose lens is not kept keeps
the focal of step 2 (it read every match of the camera's pairs, the fit a draw of 200 per pair), and a trusted focal the
check freed is fitted once more without the lens, the other cameras held. The outcome per camera is one of EXCLUDED (no lens to
fit), TOO_FEW_PAIRS, FOLDS, NO_ERROR_DROP, FITTED.

The pairs of every camera whose focal or lens changed are then verified again through them
(`PairsMatcher::ComputeRelativePoses`).

`CalibrateFocalsFromViewGraph` (`ViewGraphCalibrator.h`) runs step 2 alone on the fundamental matrices a scene's pairs
already hold (between two pinhole cameras, one at least not trusting its focal, above `minPairWeight` 0.9 with 15 weighted
inliers); the keyframe extractor uses it.

## Spherical branch

Spherical cameras (`SphericalCameras.md`) always trust their intrinsics, so their pairs take the ESSENTIAL branch on unit
bearings, with `F` absent. They take no part in the focal and lens stage (they have no radial lens model, and no focal); a pair that mixes a spherical and a pinhole
camera is verified on bearings (ESSENTIAL branch, when the pinhole camera trusts its intrinsics) and its F is not composed.

## Parameters and defaults

| parameter | default | where |
|---|---|---|
| `maxEpipolarError` | 4 px | `MatchConfig`; 0 = no verification |
| `minMatches` | 50 AKAZE/ORB, 15 SIFT/SIFTGPU | `MatchConfig::DefaultsForFeatureType` |
| `minTriangulationAngle`, `reprojThreshold`, `epipoleFilterThreshold` | 0.5 deg, 6 px, 0 | `MatchConfig` strict filter |
| `viewGraphCalibrationEnabled`, `lensFitEnabled` | true, true | `MatchConfig`: the focals and the lenses of the stage |
| `lensFitMaxPairs`, `lensFitMinPairs`, `lensFitMatchesPerPair` | 150, 6, 200 | constants of `MatchConfig` |
| `lensFitMinRotation`, `lensFitMaxRotation` | 5 deg, 45 deg | constants |
| `lensFitLossScale` | 1 px | constant |
| `lensFitMinErrorDrop`, `lensFitFocalMinErrorDrop` | 0.10, 0.10 | constants |
| lens votes: matches read, RANSAC iterations, votes for a median | one in 4 of 2000 at most, 1000 at most, 3 | `LensFit.cpp` (`LENS_VOTE_STRIDE`, `LENS_MAX_MATCHES`, `LENS_VOTE_MAX_ITERATIONS`, `LENS_MIN_VOTES`) |
| focal votes: range, agreement | 0.1 to 10 times the camera's focal; 3 votes with quartiles within 1.2 | `ViewGraphCalibratorConfig` (`minFocalRatio`, `maxFocalRatio`, `minVotes`, `maxVoteSpread`) |
| an estimate kept | a fifth of the camera's pairs within the loss scale; standard error of the log focal at most 0.05, 0.01 against a trusted focal | `ViewGraphCalibratorConfig` (`minSupport`, `maxFocalStdError`, `maxTrustedFocalStdError`) |
| a trusted focal contradicted | its estimate, all cameras fitted, beyond 1.1 times it; 10 votes at least | `ViewGraphCalibratorConfig` (`minTrustedVotes`, `maxTrustedFocalRatio`) |
| focal fit losses | Cauchy 1e-3, then Tukey 1e-2 | `ViewGraphCalibratorConfig` (`warmupLossScale`, `lossScale`) |
| focal moved by the joint fit | at most 1.3 times its start beside a lens that halves the median error, 1.05 times beside any other | `LensFit.cpp` (`LENS_MAX_FOCAL_CHANGE`, `LENS_MILD_MAX_FOCAL_CHANGE`, `LENS_STRONG_ERROR_DROP`) |

## Invariants

- Each pair is verified with the cameras as they are at that moment; after a camera changes, every pair of that camera is
  verified again before anything reads the poses.
- After the stage, its focals on (`viewGraphCalibrationEnabled`), every pinhole camera of a pair that gave a fundamental
  matrix (200 matches, 100 inliers) trusts its focal: the one measured or forced, the one estimated, or its own where its
  pairs do not determine one. A camera without such a pair stays as it was, and so does every untrusted camera with the
  focals off.
- The stage reads the pairs' matches and writes only the cameras; the pairs change through the verification that follows.
- Lens coefficients are kept only while the lens is one to one out to the image corner; its undistortion has one answer.
- A given lens (forced `--k1`/`--k2`, imported, or fitted by the run that saved the scene) is never fitted again.
- A focal that is right and trusted, on a camera whose lens is not kept, is left bit for bit.

## Validation

Measured 2026-12-01/02 against reference intrinsics and poses. Each scene is matched once with the stage off, then the stage
runs from several starts: the reference focal, the import default (1.2 times the long side), two random focals 0.5 to 2 times
the reference, and every camera jittered on its own; each untrusted and trusted (a trusted start other than the reference is a
wrong trusted focal). The ETH3D lens sets are ETH3D images warped through a known lens (mild, strong barrel, action-camera
barrel, pincushion, strong pincushion, mustache, and one with tangential and k3 terms the model lacks). Benchmark driver,
scene registry and every run: `~/virginia/datasets/openmvs-release-20260908-tools/records-2026-12-01-calib/`.

Focal error, median / worst over the runs (the previous stage in brackets where it was measured):

| set | untrusted start | wrong trusted start | lens error at the corner region |
|---|---|---|---|
| ETH3D (6 scenes) | 0.13 / 0.40% (0.26 / 47.9%) | 0.08 / 1.99% (24.7 / 118.5%) | - |
| ETH3D, 7 lens sets (4-6 scenes each) | 0.19-0.41 / 0.42-1.85% (0.36-3.70 / 2.3-88%) | 0.18-0.48 / 0.39-3.08% (0.67-22.8 / 70-257%); 117% and 107% on two runs, see below | 0.16-0.88 px (4.4-15 px); 13 px on the lens the model lacks |
| Strecha (6) | 0.56 / 2.49% (0.38 / 17.6%) | 0.39 / 2.75% (1.21 / 97.6%) | - |
| Tanks and Temples, undistorted (14) | 0.37 / 0.98% | 0.35 / 1.36% | - |
| Tanks and Temples, raw frames (8) | 0.70 / 2.74% (0.63 / 2.03%) | 0.55 / 2.51% (0.71 / 2.81%) | 4.3 px against a self-calibrated reference |
| Replica (8), TartanAir (3), Hypersim (10) | 0.04-0.23 / 0.11-0.67% | 0.05-0.27 / 0.67-4.25% | - |
| Polycam (12), LaMAR (10) | 0.66-1.36 / 2.30-2.69% | 0.66-0.92 / 6.82-7.51% | - |
| raw frames of Gaussian-splatting captures (17) | 0.52 / 25.1% | 0.41 / 87.3% | 3.8 px against a self-calibrated reference |
| BlendedMVS, single focal (103) | 0.42 / 105% | 0.32 / 107% | - |

- A right trusted focal is never moved, on any set (the start at the reference focal, trusted: 0.00% median on every set).
- Every wrong trusted focal the fit contradicts comes with a standard error of at most 1.0% outside BlendedMVS, median
  0.1-0.4%; the eight runs (five BlendedMVS scenes) where a fit overturned a right trusted focal had 1.3-4.4%, hence
  `maxTrustedFocalStdError` 1%. Its cost: on two lens scenes (pipes with the mustache lens, facade with the strong
  pincushion) a trusted focal twice too long is corrected at 1.0-1.1% no more, and stays.
- BlendedMVS: 27 of 103 scenes have a run over 5%: small objects under a long lens, turntables and aerial views, whose
  pairs determine the focal poorly; the estimate is then declined (standard error over 5%, or under a fifth of the pairs
  in agreement) and the start kept, which is as good as the start.
- End to end (the default pipeline from the images, the focal from EXIF or the import default), against the previous stage:
  every image registered on ETH3D (213 of 213, against 207), the lens sets register 1,271 images against 1,234 and one
  more scene, Strecha 103 of 103 (102); the final focal within 0.7% on every scene of both, the median relative rotation
  within 0.6 deg but on the lens the model lacks (1.2 deg on one scene, both).
- Synthetic captures (`CalibrationSyntheticTest`, 19 cases): every camera within 0.21% of its focal and 0.8 px of its lens.
- The stage takes about 20 s on a 300-image scene against 13-73 s for the previous one (the verification of the pairs after
  it included), on a quiet machine.

## Rejected alternatives

- A fixed focal from the EXIF 35 mm-equivalent: the tag describes the lens on the full sensor, which a cropped video
  frame does not use; such a camera does not trust its focal, and the stage estimates it.
- The focal votes of pinhole fundamental matrices under a lens: on the strong-barrel captures they are biased up
  to 36% long. The lens is read off the pairs first (step 1).
- The two-coefficient radial fundamental matrix for every pair: several times the cost of the one-coefficient one
  and less well posed; it votes only for a camera with fewer than 3 pairs of its own images.
- The median of a trusted camera's votes as the test of its focal: on a scene of weak geometry (Strecha entry-P10,
  a focal 14% short) the median sits at 1.04 of the wrong focal and confirms it, while the fit is within 1.5% of the
  truth.
- Leaving a camera whose pairs do not determine its focal untrusted: its pairs then carry no relative pose, and the
  reconstruction registers none of its images.
- The share of a camera's pairs within the loss scale as the only test of its estimate: the pairs of a static background
  are essential at every focal and support any estimate (0.69 to 0.89 of the pairs on four of the five BlendedMVS
  scenes above, the range of the accurate ones).
- A trusted focal contradicted only where few of its pairs fit it (at most half as many within the loss scale as at
  the estimate): on BlendedMVS the pairs still fit a trusted focal 60% long (0.5 to 0.9 as many), and 9 of 22 wrong
  trusted focals stayed.
- The estimated focal refined on the matches without a lens (the joint fit of step 3 with the lens held at zero): on
  five Strecha scenes it changes the focal error by under 1% (better on four), and on the sixth, of weak geometry,
  the focal trades against the pairs' poses (entry-P10: 1.2% to 7.7% from the right start, to 37% from the import
  default). Beside a lens the matches need, the focal is fitted; without one the view graph's stands.
- The focal fitted beside a lens that is not kept: it follows that lens' noise, worst on a camera of few pairs.
- Rounds of pair re-estimation through the lens fitted so far, with a restart from the doubled lens: the lens the
  pairs agree on (step 1) starts the joint fit within its basin, so one fit suffices.

## Open items

- A camera that trusts a wrong focal and has fewer than 10 votes (one to three images) keeps it.
- Pairs that do not determine the focal can still agree on a wrong one: one object scene of BlendedMVS (5a969eea)
  gives a focal 66% short at a standard error of 1.6% from the import default, and it is kept; on another
  (5a8aa0fa, a turntable) they overturn the right trusted focal, 670 px, for 377 px at a standard error of 1.3%.
- A camera whose pairs do not determine its focal keeps its start, whatever that is worth (the import default is
  40% short on one of those scenes, 105% long on another); only the bundle adjustment refines it.
- A trusted focal wrong by less than 10% is corrected only where freeing it beside its lens lowers the median error
  10% (step 4).
- A camera with three or more pairs of its own images votes for its lens with those alone: where fewer than three of
  them give a vote it fits no lens, though its pairs with other cameras could have voted.
- The principal point is held at its given value (the image centre for an imported camera).
- The lens is radial with two coefficients: a tangential or higher-order part stays in the residual (13 px on the
  synthetic lens with both), though the focal still lands within 1%.
- Images of different focals at one image size and without EXIF are one camera to the import, and to this stage.
- The keyframe extractor's own two-view and three-view calibration modes (`KeyframeConfig::TWO_VIEW`,
  `THREE_VIEW`) do not use this stage.
