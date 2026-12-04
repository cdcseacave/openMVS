# SFM Library

Structure from Motion pipeline that reconstructs 3D scenes from multiple images. Converts feature matches into calibrated camera poses and sparse 3D point clouds. Supports incremental, global, and hierarchical reconstruction strategies.

## Core Data Structures

### Scene (`Scene.h`)
Central container for all SFM data:
```cpp
class Scene {
    CameraArr cameras;        // Shared camera models (polymorphic)
    ImageArr images;          // Per-image features, descriptors, poses
    ImagePairArr pairs;       // Pairwise matches and geometry
    TrackArr tracks;          // 3D points with multi-view observations
    ColorArr colors;          // Per-track RGB colors
    PoseUncertaintyArr poseUncertainty; // Optional per-image pose covariance from the last global BA
    Transform transform;      // Similarity transform (GPS alignment)
    OBB3f obb;               // Scene bounding box
    Status status;            // Pipeline state tracking
    BS::light_thread_pool threadPool;
};
```
`poseUncertainty` is filled during `Scene::Reconstruct` when `ReconstructionConfig::estimatePoseUncertainty`
is set, serialized with the scene, and kept consistent with the world frame by `Scene::Transform`
(position covariance maps as `scale^2 * R * Cov * R^T`; rotation variance is about the camera axes,
untouched). Exported as a per-image CSV quality report by `ExportPoseUncertaintyCSV`.

`priorPoses` (`std::unordered_map<IIndex, Pose3D>`, keyed by image ID) snapshots the poses as imported,
before any refinement, and is consumed by `Scene::AlignToPriorPoses`. It is **transient**: deliberately
not serialized, but preserved by regular `Scene` copies and moves.

### Camera Hierarchy (`Camera.h`) - Polymorphic
- **Camera** (abstract base): Virtual `Project()`, `Unproject()`, `GetK()`, `AccumulateIntrinsics()`, `ScaleIntrinsics()`
- **PinholeCamera**: `fx, fy, cx, cy` + Brown-Conrady distortion `k1-k6, p1, p2`. Flag `useAdditionalDistortion` for k4-k6
- **SphericalCamera**: Equirectangular 360 projection, no distortion params
- Both are thin wrappers over `libs/Math/Camera/CameraModels.h` (`GetModel()`, `GetDistortion()`)

### Image / View (`Image.h`, `View.h`)
```cpp
class Image : public View {
    KeypointArr keypoints;    // cv::KeyPoint features
    cv::Mat descriptors;      // CV_8U or CV_32F descriptors
    String fileName;
    Metadata metadata;        // EXIF, GPS, timestamp
};
class View : public Pose3D {
    uint32_t cameraID;
    CameraPtr pCamera;        // Shared camera pointer
};
```

### Pose3D (`Pose.h`)
```cpp
class Pose3D {
    RMatrix R;   // 3x3 rotation (world-to-camera)
    CMatrix C;   // 3D camera center (world coordinates)
    // Operators: * (compose), / (relative pose)
    // TransformPointW2C(), TransformPointC2W()
};
```

### Track (`Track.h`)
3D point with multi-view observations:
```cpp
class Track {
    Point3 position;
    ObservationArr observations;  // (imageID, featureID) pairs
    uint8_t numInliers;           // First N observations are inliers (max 255)
};
```
`BuildTracks` unions the track-forming matches of every pair above `minPairWeight` plainly, then
settles each component holding one image twice on its own links (`TrackConflictConfig`,
`ReconstructionConfig::trackConflictCfg`, mirrored in `ClusterConfig`): the least-supported link
(fewest triangles, then the lighter pair) on the path between the two keypoints is cut until every
piece is a track (`cut`, default), or the union is vetoed in pair order (`cut` false, and always for
a component above `maxComponentSize`, 5000); two keypoints of one image within `mergeDistance`
(3 px) are one feature, the one with more links stands for the image.

### ImagePair (`ImagePair.h`)
```cpp
class ImagePair {
    MatchArr matches;              // Inlier feature matches
    MatchArr outlierMatches;
    std::optional<Matrix3> F, E, H; // Fundamental/Essential/Homography
    Pose3D relativePose;
    float weightSpatial, weightConnectivity, weightTriplet;
    float overlapRatio, meanRayAngle;
};
```

## Pipeline Workflows

### Incremental Reconstruction (`Scene::Reconstruct`)
```
Extract features (AKAZE/ORB/SIFT/SIFTGPU) -> Match pairs (VOCABULARY/EXHAUSTIVE/SEQUENTIAL/KNOWN_POSES)
-> Geometric verification (E/F/H + RANSAC) -> Focal and lens stage (the focal of every camera that does not trust its own or trusts one its pairs contradict, k1, k2 of every camera with none; their pairs verified again through them)
-> Build tracks (union-find) -> Filter tracks + weak images
-> Star initialization (reference view) -> Resect remaining images (incremental)
-> Bundle adjustment (global + local)
-> Optional GPS alignment (Sim(3) to the metric `LocalENU` frame at the median GPS position, its
   ECEF -> ENU transform stored in Scene::transform and exported to the .mvs), or, in known-poses mode, Sim(3)
   re-alignment back to the imported pose frame (AlignToPriorPoses; no GEO_ALIGN)
-> Optional GPS-prior BA (BAConfig::gpsPositionWeight/Z > 0; must run post-alignment:
   the residuals are gated on GEO_ALIGN and their meters-vs-pixels weighting assumes ENU)
-> Optional pose-uncertainty recording (estimatePoseUncertainty): covariance read off the
   last global BA (final BA, superseded by the GPS-prior BA when it runs) BEFORE FilterTracks
   invalidates the parameter blocks the solved ceres problem references
```

### Hierarchical Reconstruction (`Scene::ReconstructHierarchical`)
```
[Pipeline up to track building]
-> Cluster scene (aggregative partitioning)
-> For each cluster: extract sub-scene -> full pipeline
-> Global alignment (block-graph averaging + merge + loose-bar adjustment) -> Final BA
```

### Global Reconstruction (`Scene::ReconstructGlobal`)
```
[Match + build tracks] -> Compute relative poses
-> Global rotation averaging -> Global positioning (translations + points)
```
Design: `docs/design/GlobalSolver.md`.

### Star-Merge Reconstruction (`Scene::ReconstructStarMerge`, `StarMergeConfig::enabled`)
```
[Match]
-> One STAR per image, itself and its best matched neighbours (BuildSceneStars, StarMerge.h)
-> Local reconstruction of every STAR by the star initializer around its centre, no resection (ReconstructStar)
-> Merge on the image graph: rotation, scale, translation averaging, joint refinement (StarMergeGraph.h)
-> Scene::ReconstructFromPoses on the merged poses -> shared tail (final BA, weak-image filter, resection)
```
- Design and rules: `docs/design/StarMergeSFM.md`. Tests: `apps/Tests/TestsSFMStarMerge.cpp`, run by `Tests 1`.

### Known-Poses / Finetune Reconstruction (`Scene::ReconstructKnownPoses`)
Selected by `ReconstructionConfig::HasKnownPoses()` (a poses file is configured with
`PoseImportMode::POSES_INTRINSICS` or `POSES`); the imported poses are initialization only.
```
[Match + build tracks] -> Validate >=20% of the images got a pose (fail loudly, listing the
   unmatched names - never silently fall back to standard SfM; the gate catches a file-name
   mismatch, partially covered captures are legitimate)
-> Resolve the frames.json camera-axes convention (ResolveFramesConvention, only when AUTO)
-> Snapshot the imported poses into Scene::priorPoses
-> BuildTracks -> TriangulateTracks with 4x maxReprojError -> FilterTracks
-> RecomputeCalibratedImages + set CALIBRATED
-> Finetune BA (forces RefineMainIntrinsics when any camera has !TrustIntrinsics)
-> Re-triangulate outliers + FilterTracks -> second BA
```
Then falls through to the shared tail of `Scene::Reconstruct` (pre-final BA,
filtering, final BA, `FilterWeaklyConnectedImages`, resection of the images missing from the
poses file, which closes with a full bundle adjustment either way, alignment, colors). A failed
final similarity alignment back to the imported frame is reported as a warning and leaves the scene
in the refined (arbitrary-gauge) frame; when prior poses exist the alignment takes precedence over
GPS. Clustering is never involved.

## Key Algorithms

### Feature Extraction (`FeaturesExtractor.h`)
- Detectors: **AKAZE**, **ORB**, **SIFT**, **SiftGPU** (optional); the default (`FeatureType::DEFAULT`, also the default of `MatchConfig`'s thresholds) is SiftGPU where built in, SIFT otherwise
- 3x3 spatial grid for even distribution: `maxFeaturesPerCell` (default 3000, ~27k total)
- SiftGPU (local vcpkg port `ports/siftgpu`, CUDA and GLSL kept equivalent): peak threshold 0.001, curvature
  floor `-cmin` 0.001, edge 12.5, moment orientation, `-da` off by default; backend `useCUDA`
  (`--siftgpu-cuda`, 0 = GLSL), passed explicitly with `-da` as SiftGPU's options are process-global
  (`docs/design/SiftGPUFeatureExtraction.md`); adaptive ~256 px grid selection of the `GetMaxNumFeatures()` budget
  (equal per-cell quota, unused quota redistributed); bulk path decodes images ahead on the scene
  thread pool (bounded look-ahead, one decode task and future per image)
- Keypoint weighting: `ComputeKeypointWeight()`, `ComputeKeypointPrecision()`

### Feature Matching (`PairsMatcher.h`, `MatchGeometric.h`)
- **Matching modes**: `EXHAUSTIVE` (all pairs), `VOCABULARY` (reciprocal-rank-fused retrieval,
  mutual top-K + connectivity bridges), `SEQUENTIAL` (video),
  `KNOWN_POSES` (pose-guided: `CollectKnownPosePairs` scores baseline - normalized by the median
  nearest-neighbor camera distance - times viewing-direction agreement, rejects optical-axis angles
  > 75 deg, keeps the pairs present in the candidate lists of BOTH endpoints, plus each image's
  2 nearest cameras ungated (occlusion safeguard) and max-score component bridges; incomplete
  pose sets use vocabulary retrieval for pairs touching unposed images; falls back to exhaustive
  if fewer than two poses are usable or their camera centers are degenerate.
  No camera-center cheirality test: orbit and nadir captures put the neighbor centers tangential /
  perpendicular to the view direction, so the strongest pairs would fail it)
- **Verification feedback** (`CollectVerificationFeedbackPairs`, on by default for
  VOCABULARY/KNOWN_POSES with `maxPairsPerImage >= 10`): matching runs in two rounds - the first
  collects from uninflated per-image lists at 80% of the target, then the remaining budget (up to
  `maxPairsPerImage*N/2` total pairs) goes to pairs suggested by the geometrically verified matches: KNOWN_POSES closes
  the triangles of the verified pair graph (ranked by common verified neighbors), VOCABULARY
  propagates each verified pair to its endpoints' top-5 retrieval candidates; the images with the
  weakest verified connectivity refill any leftover budget (2 pairs/image) from their next
  best-ranked first-round candidates
- **Image sequence** (`MatchConfig::IsImageSequence()`: `--image-sequence` or the SEQUENTIAL mode):
  `SequenceNeighbours::FromConfig` (`SequenceNeighbours.h`) gives the neighbours to the matcher, which
  adds their pairs to every mode (`AddNeighbourPairs`, kept by `PreMatch`), and to `FilterViewGraph`; the
  cut (`FilterPairsByContradiction`, `GlobalRotationAveraging.h`) runs `ApplySequenceChain`
  (`SequenceChain.h`: `SolveSequenceChain`, `ChainVetoes`), which vetoes the pairs that contradict
  their chain and protects its links; the cut's internal shared declarations (`PairState`,
  `ComputeWorldBaselines`, `SolveScaleComponents`) are in `ContradictionCut.h`, outside `libs/SFM.h`.
  Rules, constants and log lines: `docs/design/PairSelection.md`, `docs/design/ContradictionCut.md`
- Lowe's ratio test, cross-check, FLANN (LSH/KDTree)
- **Dense one-pass matching** (`MatchDense.h`, `DenseWarp.h`, `DenseMatcher.h`, `RoMa2Matcher.h`, `FlexGlueMatcher.h`, `--dense-matcher roma2|flexglue`, `--dense-match`): the
  bidirectional dense warps are computed in-process via ONNX Runtime and, when enabled, ARE the
  matching round - `JudgePairDense` admits a pair on the smaller of the two inlier areas one fitted
  geometry explains (`--dense-min-overlap`), `TrackKeypointsByWarp` + `MatchFeaturesGuided` select
  its sparse matches in an epipolar band centred on each warp prediction, `AssemblePairDense` fills the rest
  of the overlap densely and fits the pair's geometry, `StorePairDense` stores it. A rejected pair
  is dropped, never descriptor-matched
- **Geometric verification**: RANSAC for E (calibrated) or F (uncalibrated), optional H; an F is posed
  (`DecomposeFundamentalToPose`, the focal and lens stage's `PosePairs`) through E = K2^T F K1 and `ImagePair::RecoverPose`
  on bearings (`ImagePair::GetMatchedBearings`, each keypoint through its own camera): any two cameras
- Threshold: `maxEpipolarError` (pixels), min inliers (default 50)

### Pair Weighting (`PairsWeighting.h`)
Composite weight = `min(WI, 1000) x coverage x cbrt(angle x connectivity) x (0.25 + triplet)` (`docs/design/PairWeight.md`); bars: tracks and the contradiction cut 1.22, clustering and view-graph calibration 0.9
- **Spatial**: Grid-based feature coverage across image
- **Connectivity**: Relative importance in local graph
- **Triplet**: 3-view loop consistency (most reliable)

### Triangulation (`Triangulation.h`)
- **DLT** (Direct Linear Transform): Fast, linear, assumes inliers
- **Skew-Symmetric LLS**: More robust, returns inlier count
- Filters: reprojection error, triangulation angle, depth bounds
- A triangulation that fails returns 0 and leaves the track with no inliers (`numInliers` 0), the position it wrote staying

### Bundle Adjustment (`BundleAdjustment.h`, `BundleAdjustmentCostFunctions.h`)
Ceres Solver-based non-linear optimization.
- Refines: poses (R, C), points, intrinsics (focal, principal point, distortion k1-k6, p1-p2)
- Parameterization: angle-axis or quaternion for rotation
- Robust loss: Huber with configurable threshold
- Variants: Global BA, Local BA (windowed)
- Solver: DENSE_SCHUR under 500000 reprojection residuals, SPARSE_SCHUR with inner iterations past it;
  the inner iterations get their block order from `ComputeInnerIterationOrdering` (Ceres's own
  rounds of independent sets, ties broken by the order the residuals name the blocks), since Ceres
  left to itself breaks those ties by the heap addresses of its block records and the same scene
  then solves differently from one run to the next
- Optional GPS position constraints (`GPSPositionError`: camera center vs GPS in ENU, weighted by
  per-image accuracy metadata with 10 m / 20 m fallbacks; gated on the GEO_ALIGN scene state; when
  present the gauge is anchored, so no reference pose is held fixed)
- **Pose covariance** (`ComputePoseUncertainty`, call on the instance after `Adjust`): Schur-eliminates
  the 3D points, reads the per-pose 6x6 marginal blocks off a sparse selected inverse (Takahashi).
  `PoseUncertainty` = rotation variance about the camera axes (rad^2) + full 3x3 world-frame
  camera-center covariance (diag + off-diag; the position tangent is the plain world camera center).
  Gauge semantics: with GPS priors the covariance is absolute (ENU); otherwise it is relative to a
  datum image (reported as exactly 0) and the global SCALE gauge stays unanchored, so magnitudes
  saturate at the damping ceiling along the scale mode — treat non-GPS values as relative trust only.

### Star Initializer (`StarInitializer.h`)
Reference view selection (highest connectivity) + star configuration initialization.
Config: `minViews` (4), `maxViews` (36).

### Incremental Resection (`Resection.h`)
Register images one at a time via 2D-3D PnP + RANSAC. Periodic local/global BA. Every resection closes with a full BA, also one with no image left to try (`Scene::Reconstruct`'s whole-scene pass always runs).

### Links and 2D-3D correspondences (`PoseLink.h`, `Link2D3D.h`)
One definition each, shared by every caller:
- `ForEachLink(pairs, isRegistered, fn)` / `CollectPoseLinks`: every verified pair (composite weight > 0) with a registered side that carries a relative pose (`IsPoseLinkPair`), seen from the other side, an image's links; the evidence the resection gates and orders its candidates by, the pool chooses a block by and the resection's pose checks read
- `CameraCorrespondences` (one camera's bearings, points, dense flags), `CollectTrackCorrespondences` (the resection's PnP input), `CountTrackObservations` (candidate and pool counts), `AngularError` (pixel bar to angle at the camera's noise scale): the resection's PnP, the merge's generalized PnP (one `CameraCorrespondences` per rig camera)

### Scene Clustering (`SceneCluster.h`)
Aggregative clustering on covisibility graph for hierarchical reconstruction.
- Bottom-up: merge highest-weight edges, aiming for `targetViewsPerCluster` (default 133, two thirds of `maxViewsPerCluster`, default 200), never past the ceiling itself
- `maxOverCapacity` (20): extra images allowed over the ceiling when absorbing a small cluster
- Refinement (six passes): local search, merge small clusters, balance load across clusters, split disconnected components, split thin-waisted clusters, merge away any cluster the merge could not register against (`IsStrongSeam`); a cluster still under the floor (not a standalone community) goes to the pool
- `Partition()` returns a `ScenePartition`: the clusters that become blocks and the pool (images in no block)

### Blocks and the pool (`SceneBlocks.h`)
Owns the blocks (one `Scene` each, local IDs sorted by global ID so every pair keeps ID1 < ID2), `localToGlobal`, `blockOf` (NO_ID = pool) and the global scene (pool images' features, every pair with a pool or cross endpoint).
- `Extract(partition)`: keypoints/descriptors and intra-block pairs MOVED (not copied) into the blocks, cameras cloned, the scene's threads split over the blocks
- `Release(block, images)` / `Insert(block, images, config, resectionCfg)`: move unposed images between a block and the pool through one remap; Insert rebuilds the block's tracks (`RebuildTracks`: `BuildTracks` over the block's pairs, unchanged tracks kept as they were, new or changed ones triangulated and filtered as after a registration); a refused image leaves with its observations (Release), what it joined of the tracks stays
- `ResectPool(resectionCfg, config)`: after the blocks' reconstruction, every block hands its unregistered images to the pool (a block whose star failed hands all and is dropped); passes send each pool image to its best untried block by the composite weight of its links (`ForEachLink`, PoseLink.h, the same sum `SelectNextImages` orders by), blocks run `Resection::RegisterImages(false)` in parallel, refused images return to the pool; rounds until one registers nothing
- `MergeInRounds(resectionCfg, config)`: the merge as rounds of `GlobalAlignment::MergeScenes` + `AdjustMergedScene`; the model merged is the largest in round 1 and the one holding block 0 after it; an unplaced block is kept whole, `RegroupAfterMerge` makes the merged model block 0, the whole-scene resection of the pool runs between rounds, and at the fixed point (no image entered, no block placed) the next round releases the blocks left to the final pass; before every round but the releasing one `FilterWeakImages` runs `FilterWeaklyConnectedImages` on every block, the merged model (block 0) among them: an image it removes stays in its block without a pose until the block is merged in (one taken from the merged model loses its pose in the global scene and does not count as entered when the pool step registers it again), a block left without a posed image goes to the pool whole (`RemoveEmptyBlocks`)

### Global Alignment (`GlobalAlignment.h`)
Places the independently reconstructed blocks ("sub-scenes") in one frame by one robust averaging of the block graph, the view-graph filter's pattern over blocks:
1. **Readings** (`EstimateSeamCandidates`/`EstimateSeamPair`): every block pair the cross pairs join, all its cross pairs read together, read once per direction by generalized-camera PnP with scale of one block's cameras against the other's tracks, refined over its inliers (`ALIGN_CAMERAS`, default; a direction of one camera gives no reading), or by one 3D-3D similarity (`ALIGN_POINTS`, `--cluster-alignment 0`); the two directions stay two readings. Each scored on every correspondence of the pair (the supporting cameras of its weaker side, `minCameraInliers` 10) and read against the verified pairs across it, together (nothing under `minPairInliers` 30 in total; `maxPairRotationResidual` 5 deg); a reading enters the block graph only with `minSeamWeight` (2) supporting cameras on its weaker side, an observed scale and its pairs not against it (`RefusedReading`), weighing its weaker side's supporting cameras times the pairs' share (`ReadingWeight`); a block no reading places waits for the next round
2. **Selection** (`SelectSeamGraph` / `AverageBlockPoses`): every component of the kept readings averaged (rotations by `GlobalRotationEstimator`, log-scales, and translations tied at the centroid of each reading's own seam cameras, every reading reweighted by the inverse of its error as the estimators' row scale -- its square in their normal equations, so it settles on one reading), every reading judged against its component's poses at 5 deg / 1.20 / 0.20 of the spread of its seam cameras (`SeamCandidate::centre`, `extent`), repeated until the kept set settles (`kRobustRounds`); each component left is a model
3. **Merge** (`MergeScenes`, reading `SceneBlocks::blocks` and `localToGlobal`; a single block is merged in its own frame through the same path; run in rounds by `SceneBlocks::MergeInRounds`): apply the poses of the model holding the most images (from round 2, the model holding block 0, the merged model), average shared camera intrinsics, union-find the tracks (every correspondence of the heavy cross pairs of every placed block pair within the loose bar, 3 x 4 px, first, then every cross match, on the duplicate-image and length guards and, for a cross match, the reprojection guard `maxJoinReprojError` 48 px); every other block is kept whole for the next round or, when released, merged without a pose for the resection to recover its images; then `AdjustMergedScene` (Scene.h) filters at the loose bar and adjusts once
Known limits: a non-rigid block can be placed wrong; a heavy wrong chord with no verified pairs, a wrong reading on a block pair no cycle tests, and a light false pair lending a reading a camera are not caught (`docs/design/HierarchicalSFM.md`)

### Rotation Averaging (`GlobalRotationAveraging.h`)
- MST initialization (weighted by match counts)
- Weights scaled to a median of `weightMedian` (10) inside the estimator: only their ratios count
- L1 minimization (tangent space, angle-axis)
- IRLS refinement (Geman-McClure or Half-Norm loss)
- Options: `maxRelativeRotationAngle`, `skipInitialization` (warm-start)

### View Graph Calibration (`ViewGraphCalibrator.h`)
`EstimateFocals`: the focals of the cameras a set of fundamental matrices joins, of those that do not trust theirs and of
those whose trusted focal the fit contradicts (fitted with all the others, a trusted camera with 10 votes comes out
more than 10% from its focal; the others are held and the fit runs again). Each camera starts from the median of its
pairs' closed-form (Bougnoux) focals where they agree (else from its own focal scaled by the scene's median vote) and the
logarithms of the focals minimize every pair's distance to the
essential manifold, as a smooth residual of two components (Larsson and Schoenberger, "Smooth Essential-Manifold
Residuals for View-Graph Calibration"), under a Cauchy loss, then a Tukey loss. An estimate whose standard error exceeds
5% (1% against a trusted focal), or that fewer than a fifth of the camera's pairs agree with, is not kept: the pairs do not determine the focal (a
planar scene, a static background, a long lens), and the camera keeps its own. `CalibrateFocalsFromViewGraph` runs it on the fundamental matrices a scene's pairs hold (the keyframe
extractor's use).

### Focal and Lens Stage (`LensFit.h`)
Once the pairs are verified, `CalibrateFocalsAndFitLenses` estimates the focal of every pinhole camera that does not
trust its own, or trusts one its pairs contradict, and the radial lens (k1, k2) of every pinhole camera that has none,
from the matches (verified or not) of each camera's heaviest `MatchConfig::lensFitMaxPairs` (150) pairs that hold 200
(these settings are `static constexpr` members of `MatchConfig`):
1. the lens across the view graph: each pair's fundamental matrix estimated together with a one-coefficient (division)
   lens by RANSAC, a camera's lens the median over its pairs; every pair's fundamental matrix then estimated on its
   matches undistorted through those lenses (a pinhole fundamental matrix reads a lens as a wrong focal);
2. the focal across the view graph, from those fundamental matrices (`EstimateFocals`);
3. one joint fit on the matches: the pairs posed from their fundamental matrices, those that turn 5-45 deg giving 200
   inliers each, the Sampson error in measured pixels under soft L1 at 1 px, each pair's 5-dof pose eliminated; the
   unknowns are the lens of every camera with `lensFitMinPairs` (6) such pairs, from the lens of step 1, and the focal
   of every camera step 2 estimated;
4. the check of the trusted focals: the fit again with them free, a camera taking its focal free where its median error
   falls 10% (`lensFitFocalMinErrorDrop`) below the fit that held it;
5. the verdict: a lens is kept, with the focal fitted beside it, when it is one to one past the image corner (1.05x),
   the focal stays within 1.3 times its start (5% unless the lens halves the error) and the lens lowers the median error 10% below what the poses alone
   explain without it; a camera whose lens is not kept keeps the focal of step 2 (a trusted focal the check freed is
   fitted again without the lens).
With the focals on, every camera of a pair the stage estimated a fundamental matrix for then trusts its focal: the
estimate, or its own where its pairs do not determine one.
A camera with a lens given (`--k1/--k2`, imported, or fitted by the run that saved a resumed scene) keeps it and is read
through it; spherical cameras take no part. Every pair of a camera whose focal or lens changed
(`LensFitReport::ChangedCameras`) is then verified again through `PairsMatcher::ComputeRelativePoses` (a RoMa2 pair
through `ReverifyPairDense`). The bundle adjustments refine the focal and k1, k2 from there. No command-line flag;
`MatchConfig::viewGraphCalibrationEnabled` turns the focals off and `MatchConfig::lensFitEnabled` the lenses.
`docs/design/TwoViewVerificationAndLens.md` has the design and its validation.

### Planar Twin Switch (`MatchDense.h`)
Right after the focal and lens stage, in `Scene::MatchPairs` (fresh run and reload of a scene not yet at `PAIRS_FILTERED`), `SwitchPlanarTwinsDense`: a posed
RoMa2 pair whose track-forming matches a homography explains at >= `DenseMatchConfig::twinMinPlaneShare` (0.75,
4 px on the normalized planes) gets its planar twin (`PlanarTwinDense`: the other valid decomposition,
polished as the union fit is; one within 0.5 deg / 10 deg of the stored pose is no twin). Triangles through
the candidates close within `twinMaxLoopAngle` (3 deg); best gain first, each gain counted with every other
pair at its current state, a switch when >= `twinMinLoopGain` (3), the gains of the candidates sharing a
triangle updated, until none reaches it (a pair may switch back; termination asserted in Debug). A switched
pair takes the twin's pose, E, F and re-classifies against them (`ReverifyPairDense(..., bRefit = false)`).
No command-line flag; `twinMinLoopGain` 0 turns it off.

### Relative Pose Refinement (`RelativePoseRefine.h`)
Joint refinement of focal length + distortion (k1, k2) with relative pose via Ceres.

## External Format Support
- **frames.json import** (`PoseIO.h`): Polycam-style array of `{name, transform[16], params?}`;
  `transform` is a column-major 4x4 camera-to-world matrix, `params` an optional OPENCV intrinsics block
  (`w,h,fx,fy,cx,cy,k1,k2,p1,p2`) declared for its own resolution and rescaled to the image.
  Entries are matched to images by file name (full name, then stem, both case-insensitive).
  Runs before the camera de-duplication in `Scene::Import`, so identical per-frame intrinsics collapse
  into one shared `Camera`. Two gotchas it handles: the file does not declare its camera-axes
  convention (`FramesConvention::ARKIT|OPENCV`, differing by a pi rotation about X - see
  `DetectFramesConvention` / `FlipFramesConvention`), and EXIF-portrait images are rotated 90 deg
  clockwise on load, so both `R` (composed with `Rz(+90 deg)`, the inverse of `View::RevertRotation`)
  and the imported intrinsics are rotated to match, while the camera center is unchanged
- **Pose CSV import/export** (`PoseIO.h`: `ImportPosesCSV` / `ExportPosesCSV`): `PoseImportMode`
  = `NONE` / `POSES_INTRINSICS` (intrinsics when the row has them, plus R + C, marks
  `trustIntrinsics`) / `POSES` (R + C) / `POSITIONS` (C only). Rows match by file-name stem
  (case-insensitive, ambiguous stems rejected) and `score <= 0` invalidates the pose.
  `ImportPoses` (`PoseIO.h`) dispatches on extension: `.csv` here, `.json` to `ImportFramesJSON`
- **MVS export** (`InterfaceMVS.h`): Conversion to MVS binary format (Interface v8). Distorted
  pinhole cameras are written as `BROWN` cameras of the original images (MVS undistorts on load)
  unless `undistortImageDir` asks for undistorted files; spherical cameras are written natively
  unless `sphericalExport` is `CUBEMAP`; observations only with `includeObservations`. One platform per
  camera and file orientation: the portrait files rotated on load share the camera with the landscape
  ones and get its rotated-back copy. The design
  is in `docs/design/SphericalCameras.md`. The SFM image ID is written
  into `Interface::Image::ID` (the external/global-ID field) so per-image data keyed by SFM ID —
  e.g. the pose-quality CSV — correlates after import; `Vertex::View::imageID` stays the
  images-ARRAY-POSITION (hard invariant), tracked separately from the IDs. Spherical cube-map faces
  get fresh unique IDs past the largest SFM ID (depth-map file names are derived from the ID and
  must not collide)
- **PLY export**: Tracks as 3D points with optional colors

## Memory Management
- Camera models shared via `CameraPtr` (reference counted)
- Keypoints/descriptors MOVED between global and sub-scenes during split/merge
- Lazy pixel loading: `LoadPixels()` / `ReleasePixels()`
- `Scene::Release()` for manual cleanup

## Build & Dependencies
- **Required**: Common, Math, IO, Ceres Solver, PoseLib, TinyEXIF
- **Optional**: SiftGPU (CUDA/OpenGL), ONNX Runtime (in-process RoMa v2 / FlexGlue dense matchers)
- **Inherited**: Eigen3, OpenCV, Boost
- **Precompiled header**: `Common.h`

## Debugging / fast iteration
When iterating on the reconstruction stages (clustering, sub-scene recon, global
alignment/merge, BA, weak-image filtering), **skip feature extraction + matching** by
resuming from the post-matching scene — **pass the matched `.sfm` as the input source
instead of the images folder**. No code change needed:

- A normal `-v 3` run writes `scene_pre_reconstruction.sfm` to the working folder (the
  matched and filtered scene, carrying the `FEATURES_EXTRACTED` + `MATCHED` + `PAIRS_FILTERED`
  state flags); a `--match-images-only` run saves the same scene as its output.
- A `-v 4` run that matched also writes `scene_matched.sfm`, the scene before the view-graph filters
  (`MATCHED` without `PAIRS_FILTERED`): the one to give back to filter with other options
  (`docs/design/SfMPipeline.md`).
- **Rename it first** (e.g. to `matches.sfm`) so the new run cannot overwrite it.
- Feed it as the source: `CreateStructure matches.sfm -o scene.sfm -v 3`. `Scene::Import`
  detects the single `.sfm` and `Load`s it; on the `PAIRS_FILTERED` flag `Reconstruct` skips
  feature extraction, matching and the view-graph filters (the pairs are only weighed with the
  run's configuration), so reconstruction starts immediately. The view-graph options
  (`--filter-triplets`, `--max-pair-direction-residual`, ...) therefore do not act on such a scene.
- For pure reconstruction debugging, omit `--export-mvs` and `--extract-colors` to skip
  the slow undistortion / MVS export / color-sampling tail.
- This turns a ~full pipeline run into just the reconstruction (e.g. on Tanks&Temples
  Courthouse, 1106 imgs: skips ~33s features + several min matching).
- To capture extra debug state mid-pipeline, temporarily add a `Save(MAKE_PATH("dbg.sfm"))`
  and feed `dbg.sfm` back in the same way.
