# SFM Library

The SFM (Structure from Motion) library provides complete photogrammetric reconstruction from images or video. It takes a collection of images, finds feature correspondences, estimates camera poses, and produces a sparse 3D point cloud -- the input that the MVS library needs for dense reconstruction.

The stage-by-stage reference (order, options, option combinations, saved-scene resume) is `docs/design/SfMPipeline.md`.

## What You Need to Know First

### SFM vs MVS: two halves of a pipeline

The SFM library operates **before** the MVS library in the photogrammetry pipeline. SFM answers: "Where was each camera, and where are the sparse 3D points?" MVS then answers: "What does the dense surface look like?"

```
Images → [SFM: poses + sparse points] → [MVS: dense mesh + texture]
```

### SFM::Scene vs MVS::Scene

These are **different classes in different namespaces**. `SFM::Scene` stores feature descriptors, image pairs, and tracks. `MVS::Scene` stores depth maps, meshes, and textures. At the handoff point, `SFM::Scene` is converted to `MVS::Scene` via the export functions in `InterfaceMVS.h`.

### Four solvers

`Scene::Reconstruct` is the entry point: it imports, extracts features, matches, filters the view graph, then calls one of four solvers and runs the shared tail. There is no stand-alone incremental solver; incremental registration runs inside each block of the hierarchical one.

1. **Hierarchical** (`Scene::ReconstructHierarchical`, the default): Splits into clusters, reconstructs each independently by star initialization and incremental resection, then merges. Handles small scenes (one cluster) and large ones (1000+ images).
2. **Global** (`Scene::ReconstructGlobal`): Solves all rotations and translations simultaneously. Fastest when it works, but less robust to outliers (design: `docs/design/GlobalSolver.md`).
3. **Known-poses finetune** (`Scene::ReconstructKnownPoses`): Starts from camera poses that are already known (AR capture, drone flight log, another SfM), triangulates with them and refines. Not a way to reconstruct an unknown scene -- it *requires* the poses.
4. **Star merge** (`Scene::ReconstructStarMerge`, `--star-merge 1`): Reconstructs one small "STAR" per image (the image and its best matched neighbours), merges all of them by one solve over the image graph, then builds the structure on the merged poses as the known-poses solver does on imported ones. Opt-in; see [Star-Merge Workflow](#star-merge-workflow-scenereconstructstarmerge).

## Architecture

### Camera System (`Camera.h`)

The camera model is **polymorphic** -- an abstract `Camera` base class with two implementations:

**PinholeCamera** (most common):
- Intrinsics: focal lengths (fx, fy), principal point (cx, cy)
- Brown-Conrady distortion: radial (k1-k6) and tangential (p1, p2)
- `useAdditionalDistortion` flag enables k4-k6 (off by default)
- `trustIntrinsics` flag indicates calibration reliability (affects matching strategy)

**SphericalCamera** (360 imagery):
- Equirectangular projection
- No distortion parameters

Cameras can be **shared** between images (same physical camera). During bundle adjustment, shared cameras are optimized once and the result applies to all images using that camera.

### Pose Convention (`Pose.h`)

```cpp
class Pose3D {
    RMatrix R;   // 3x3 rotation: world → camera coordinates
    CMatrix C;   // 3D camera center in world coordinates
};
```

This follows the OpenMVS convention: `P = KR[I|-C]`. The camera "looks down" the Z axis. Operators allow composition (`A * B`) and relative pose computation (`A / B`).

### Image and Features (`Image.h`)

Each Image stores:
- **Keypoints**: Detected feature locations (`cv::KeyPoint` array)
- **Descriptors**: Feature vectors (`cv::Mat`, either `CV_8U` binary or `CV_32F` float)
- **Metadata**: EXIF data (focal length, GPS, timestamp, sensor size)
- **View**: Camera model reference + pose

Features are extracted with a **3x3 spatial grid** to ensure even distribution across the image. Each cell targets up to 3000 features, giving ~27k features per image.

### Tracks (`Track.h`)

A track is a 3D point observed in multiple images:

```cpp
class Track {
    Point3 position;              // 3D world coordinates
    ObservationArr observations;  // [(imageID, featureID), ...]
    uint32_t numInliers;          // First N observations are inliers
};
```

Tracks are built using **union-find** (disjoint sets): if feature A in image 1 matches feature B in image 2, and feature B matches feature C in image 3, then A, B, C all belong to the same track.

### Image Pairs (`ImagePair.h`)

Stores the geometric relationship between two images:

```cpp
class ImagePair {
    MatchArr matches;              // Inlier feature correspondences
    std::optional<Matrix3> F, E, H; // Estimated geometry matrices
    Pose3D relativePose;           // Relative camera pose
    float overlapArea;             // Share of the frame its track-forming matches cover (10x10 grid)
    float weightSpatial;           // How well features cover the image
    float weightConnectivity;      // Importance in the view graph
    float weightTriplet;           // 3-view consistency score
};
```

The **composite weight** (capped weighted inliers × coverage × ∛(angle × connectivity) × (0.25 + triplet), `docs/design/PairWeight.md`) ranks pairs by reliability. Triplet weight is the strongest quality signal -- it measures consistency across three-view loops.

A **near-duplicate** pair -- two frames from almost the same spot, covering nearly the same view -- gets the most matches of any pair yet fixes no distance. `ImagePair::IsNearDuplicate` flags it when its overlap (`overlapArea`, rewritten by every weighting pass) is above `PairsWeightingConfig::maxDuplicateOverlap` (0.75) and its measured ray angle is under `maxDuplicateRayAngle` (1.5 degrees); such a pair is never the yardstick of an image's connectivity (`Yardstick`: the image's strongest pair that is not one, or its strongest pair when every pair is one) -- not in the connectivity weight, the star's reference view, floor and scale gauge, nor the triplet yield's capacity. The pair itself stays: it makes tracks and links like any other.

## The Reconstruction Pipeline

All reconstruction workflows share a common front-end that extracts features, matches images, verifies the pairs and filters the view graph. They diverge after that: the **hierarchical** workflow clusters the scene and uses incremental reconstruction per cluster, the **global** workflow solves all poses simultaneously, and the **known-poses** workflow skips pose estimation entirely and refines the poses it was given.

```
Input: Images (or video keyframes)          [+ optional poses file]
  │
  ▼
┌─────────────────────────────────────────────────────────┐
│                    COMMON FRONT-END                      │
│                                                          │
│  1. Feature Extraction (SiftGPU default; AKAZE/ORB/SIFT)│
│  2. Feature Matching (Vocabulary/Exhaustive/             │
│                       Sequential/Known-Poses)            │
│  3. Geometric Verification (RANSAC: E/F/H matrices)      │
│  4. Focal and lens stage (focal and k1, k2 per camera,   │
│     from the view graph, then on the matches)            │
│  4c. Planar twin switch (RoMa2 pairs on one plane)      │
│  5. Pair weighting, camera-triplet scoring, and the      │
│     contradiction cut (view-graph filtering)             │
│                                                          │
└──────────────────────┬──────────────────────────────────┘
                       │
      ┌────────────────┼────────────────────┐
      ▼                ▼                    ▼
┌───────────────┐ ┌──────────────┐ ┌──────────────────────┐
│ HIERARCHICAL  │ │   GLOBAL     │ │     KNOWN POSES      │
│(robust,slower)│ │(fast,simpler)│ │      (finetune)      │
│               │ │              │ │                      │
│Scene          │ │Rotation      │ │Validate pose         │
│  Clustering   │ │  Averaging   │ │  coverage (>=20%)    │
│      │        │ │      │       │ │      │               │
│      ▼        │ │      ▼       │ │      ▼               │
│Per-cluster:   │ │Global        │ │Resolve camera-axes   │
│ Star Init     │ │  Positioning │ │  convention          │
│ Resection+BA  │ │(translations │ │      │               │
│      │        │ │ + points,    │ │      ▼               │
│      ▼        │ │ rotations    │ │Triangulate with the  │
│Global         │ │ held fixed)  │ │  imported poses      │
│  Alignment    │ │      │       │ │      │               │
│(seams, merge) │ │      ▼       │ │      ▼               │
│      │        │ │Optional      │ │Finetune BA ->        │
│      ▼        │ │  final BA    │ │ re-triangulate -> BA │
│  Final BA     │ │              │ │                      │
└───────┬───────┘ └──────┬───────┘ └──────────┬───────────┘
        │                │                    │
        └────────────────┼────────────────────┘
                         ▼
         Shared tail: pre-final BA, filtering, final BA,
         weak-image filtering, resection of unposed images
         (closing with a full bundle adjustment either way),
         GPS alignment *or* re-alignment to the prior poses
                         │
                         ▼
              Export to MVS::Scene
              (dense reconstruction)
```

---

### Common Front-End

These steps are shared by all reconstruction workflows.

#### 1. Feature Extraction (`FeaturesExtractor.h`)

Supported detectors:
- **AKAZE**: Fast binary descriptors
- **ORB**: Lighter weight, binary descriptors
- **SIFT**: Highest quality, float descriptors (slower)
- **SiftGPU**: CUDA-accelerated SIFT (optional; the `CreateStructure --detector-type` default)

The 3x3 grid extraction ensures features aren't concentrated in textured areas while ignoring featureless regions. Each cell targets up to 3000 features, giving ~27k features per image.

SiftGPU uses a very low DoG peak threshold (0.001) together with a minimum scale-normalized curvature of the DoG extrema (0.001) and the edge ratio 12.5, so it also detects features in weakly textured areas while rejecting flat and edge-like extrema; orientations come from the circular moments of the gradient directions instead of a 36-bin histogram, and darkness adaptation is optional (`siftgpuDarknessAdaptivity`, off). It selects at most `GetMaxNumFeatures()` (~27k) per image on an adaptive grid of ~256 px cells: every cell gets the same quota and the quota unused by sparse cells goes to the dense ones, so no feature is dropped while the image is under budget. Images are decoded (and converted to SiftGPU's float input) ahead of the GPU on the scene thread pool. Design, validation and rejected alternatives: [docs/design/SiftGPUFeatureExtraction.md](../../docs/design/SiftGPUFeatureExtraction.md).

#### 2. Feature Matching (`PairsMatcher.h`, `MatchGeometric.h`)

Five matching strategies:
- **VOCABULARY** (recommended): Build a visual vocabulary tree and query each image's ranked similar-image list. The two directed rankings are fused with symmetric reciprocal-rank fusion (each direction contributes `1/(k0+rank)`, so a pair both images retrieve early outranks a pair only one image scores high, and the rank-based fusion is immune to per-query score-scale drift), then only the pairs present in the fused top-K lists of *both* endpoints are kept — mutual agreement suppresses the one-sided, mostly false tail of each retrieval list that wastes matching budget at small `maxPairsPerImage`. Finally the connected components of the selected pair graph are bridged with the best-scoring cross-component pairs, so a sparse selection cannot silently split the view graph. O(N log N) instead of O(N²).
- **EXHAUSTIVE**: Match all pairs. Only practical for small datasets (<100 images).
- **SEQUENTIAL**: Match consecutive frames only, `--match-sequence-overlap` (default 3) images ahead of each. For ordered video sequences.
- **KNOWN_POSES**: Pick the pairs geometrically, from poses that were imported rather than estimated. Each pair is scored by baseline (normalized by the median nearest-neighbor camera distance, so the score is independent of the units the poses came in) times viewing-direction agreement; pairs whose optical axes diverge by more than 75° are rejected outright. Selection mirrors VOCABULARY: a pair is kept only if each image ranks the other within its own top candidates (mutual agreement), every posed image additionally keeps its 2 nearest posed cameras with *no* angle gating (under occlusion — e.g. an indoor camera turning back at the end of a corridor — all top covisible partners can exceed the gate), and remaining components are bridged by the best-scoring cross pairs. Pair selection itself needs no descriptors and therefore builds no vocabulary tree when every image is posed. If the poses file is incomplete, the vocabulary tree adds pairs touching the unposed images so the reconstruction tail can resect them — **always the vocabulary tree**, even in a `--dense-matcher roma2` or `flexglue` run that already carries global descriptors (it used to be able to use those instead; no longer, per the no-crossover rule above). Auto-selected when poses were imported and `--match-mode` was not passed explicitly; falls back to exhaustive if fewer than two images are posed.
- **RETRIEVAL**: Rank candidate pairs by the RoMa v2 DINOv3+GeM(p=3) global descriptors instead of the vocabulary tree, with the same reciprocal-rank fusion, mutual-agreement and component-bridging selection as VOCABULARY. See RoMa v2 below.

  VOCABULARY and RETRIEVAL also get a sequential prior on top of whatever they rank: the visual ranking alone leaves out a share of the truly overlapping consecutive pairs, exactly the ones that hold a video or hand-held interior's matched graph together end to end, so every image's next `--match-sequence-overlap` (default 3) neighbours in import order are proposed unconditionally alongside its ranked candidates (`PairsMatcher::AddSequentialPairs`; 0 turns it off).

  Note that the score deliberately has **no** camera-center cheirality (mutual-frustum) test: in an orbit capture the neighboring camera centers lie tangentially to the view direction, and in a nadir aerial capture perpendicularly to it, so the strongest overlapping pairs are exactly the ones such a test would discard. Baseline is a ranking preference, not a rejection criterion -- the distance at which two views still overlap varies by orders of magnitude between close-range and aerial captures.

  **Image sequence** (`--image-sequence 1`, or the SEQUENTIAL mode): the images, in import order, are frames of a possibly interrupted sequence, and the pairs of neighbours (at most `--match-sequence-overlap` apart, no file-name break between) are matched in every mode, in place of the sequential prior. The contradiction cut then removes the pairs that contradict the camera path the neighbour pairs form and keeps the neighbour pairs it rests on. See [docs/design/PairSelection.md](../../docs/design/PairSelection.md#sequence-neighbours) and [docs/design/ContradictionCut.md](../../docs/design/ContradictionCut.md#the-chain-of-an-image-sequence).

**Verification feedback** (VOCABULARY, RETRIEVAL and KNOWN_POSES, on by default when `maxPairsPerImage >= 10`, disable with `--match-verification-feedback 0`): matching runs in two rounds. The first round collects and matches candidates from *uninflated* per-image lists at 80% of the target (single-round matching inflates the lists to compensate the strictness of mutual agreement; here the second round does that job instead); the remaining budget — everything up to `maxPairsPerImage*N/2` total attempted pairs, including the part the strict mutual-agreement rule leaves unspent — is then re-invested in pairs suggested by the geometrically *verified* matches of the first round: KNOWN_POSES closes the triangles of the verified pair graph (two images sharing verified neighbors most likely overlap too, ranked by the number of common neighbors — this recovers true pairs the view-angle gate or the baseline preference mis-ranked), while VOCABULARY and RETRIEVAL propagate each verified pair to the top-5 retrieval candidates of its endpoints (the retrieval analogue of triangle closing). Images left with the weakest verified connectivity refill any leftover budget from their next best-ranked first-round candidates (2 pairs per image).

The matching pipeline:
1. **Descriptor matching**: FLANN (LSH for binary, KDTree for float) or brute-force
2. **Lowe's ratio test**: Keep match only if best/second-best distance ratio below `matchRatio` (0.9 for AKAZE/ORB, 0.8 for SIFT and SiftGPU)
3. **Cross-check** (optional): Both images must agree on the match
4. **Geometric verification**: RANSAC to estimate E (calibrated) or F (uncalibrated) matrix
5. **Cheirality check**: Points must be in front of both cameras

**RoMa v2 (optional, `CreateStructure --dense-matcher roma2`)**: an in-process ONNX Runtime deployment of RoMa v2 (a DINOv3 descriptor graph + a bidirectional coarse-match graph, no refiner) offers two independent passes over the classical matching above. Pair-selection ranking is a property of `--match-mode` alone, with no crossover between the two backends:

| `--match-mode` | ranking backend | model needed |
|---|---|---|
| `1` VOCABULARY | the SIFT/AKAZE vocabulary tree, **always** | no |
| `4` RETRIEVAL | the DINOv3+GeM(p=3) 2048-D global descriptors, **always** | only to compute them |

RETRIEVAL ranks candidate pairs using the descriptor graph's own on-device pooling of its output as the global descriptor per image (`RoMa2Onnx::Describe`'s `retrieval` output, read by `GlobalDescriptors.h`); `--dense-matcher` only needs to compute those descriptors when the scene does not already carry them, and RETRIEVAL runs with `--dense-match false` (the default) — robust DINOv3 pair selection feeding the ordinary SIFT/AKAZE/ORB matching, no dense matching required. `--dense-match` (**default off**) replaces the descriptor matching round outright with one dense pass per candidate pair (A, B): the coarse-match graph returns both warps from a single call; the pair is admitted only if the smaller of the two inlier areas one fitted geometry explains — measured on A's confident cells and, through the B→A warp, on B's — reaches `--dense-min-overlap` (0.10, about 0.15–0.17 of true overlap); the described keypoints of A are then tracked into B through the warp and matched inside a disc of two warp cells, each winner having to beat the best keypoint OUTSIDE the disc by the matcher's ratio; the rest of the confident overlap is filled at `--dense-matches` (2000) correspondences per FULL FRAME of overlap — a density, not a per-pair count — drawn from the part of the verdict's confident overlap the guided matches did not already cover, and capped by that same density over the smaller of the two inlier areas so the draw stays bounded in both images; and one geometry is fitted on the union. A pair the verdict rejects is dropped — there is no fallback to descriptor matching for it, and no union of SIFT-verified and warp-verified pairs. Needs an exported model (`--roma2-model DIR`, default `$OPENMVS_ROMA2_MODEL_PATH`, see `docs/DenseMatcherModels.md` for how to obtain it; `--dense-matcher flexglue` with `--flexglue-model DIR` selects the FlexGlue bundle instead) and a build with `-DOpenMVS_USE_ONNXRUNTIME=ON`. Flags: `--dense-matcher none|roma2|flexglue`, `--roma2-model`, `--dense-match`, `--dense-slots N`, `--dense-min-confidence F`, `--dense-min-overlap F`, `--dense-matches N`, `--dense-provider auto|cuda|coreml|dml|cpu`. See `docs/design/DenseMatching.md` for the full design.

**Triplet view-graph disambiguation** (on by default, `CreateStructure --filter-triplets`, `ViewGraphTriplets.h`): reimplements Manam & Govindu (CVPR 2024): each pair is scored by its coverage-discounted inlier count relative to the strongest edge of every triangle it belongs to, and the threshold is `tau(m)=m(1-r)+r` (default `m` 0.3). By default the scores remove nothing: they weigh the **contradiction cut** (`FilterPairsByContradiction`, `GlobalRotationAveraging.h`) that follows, whose rotation stage removes every pair more than 12 degrees from the global rotations a robust averaging of the usable pairs gives (each weighted by its composite weight times its score), and whose translation stage removes every pair whose baseline direction is more than `--max-pair-direction-residual` degrees (default 45; 0 = the rotation stage alone) from the camera centres the pairs place (pair scales by `ComputePairScales` and `GlobalScaleEstimator`, centres by `GlobalTranslationEstimator`); `--triplet-cut` is the paper's own rule, every scored pair below the threshold goes, which unfolds a symmetric building at an interior's expense. Complementary to `ImagePair::weightTriplet`. Flags: `--filter-triplets B`, `--triplet-cut B`, `--triplet-min-score F`, `--triplet-second-face-score F`, `--max-pair-direction-residual F`, `--repair-contradicted-pairs B` (default true; does not act with `--max-pair-direction-residual 0`: a pair the cut removes comes back when its matches, the centres and a neighbouring spot agree on a refitted baseline direction). See `docs/design/TripletScores.md` and `docs/design/ContradictionCut.md`.

#### 3. Focal and lens stage (`LensFit.h`, `ViewGraphCalibrator.h`)

Once the pairs are verified, `CalibrateFocalsAndFitLenses` estimates the focal of every pinhole camera that does not trust its own (an EXIF 35 mm-equivalent focal, the default ratio of the long side) or trusts one its pairs contradict, and the radial lens (k1, k2) of every pinhole camera that has none. It reads the matches of each camera's heaviest pairs (up to 150 holding 200 matches): each pair's fundamental matrix is estimated together with a one-coefficient lens, a camera's lens being the median over its pairs; the fundamental matrices of the matches undistorted through those lenses then give the focals across the view graph (`EstimateFocals`: closed-form votes per pair, then the distance of every pair to the essential manifold as a smooth two-component residual, under a Cauchy and then a Tukey loss); and one joint fit on the matches refines the lens and the estimated focal of every camera with 6 pairs that turn 5-45 deg, the Sampson error under soft L1 with each pair's pose eliminated. A focal the pairs do not determine (a planar scene, a static background, a long lens: the standard error of its estimate over 5%, or fewer than a fifth of the pairs in agreement) is not estimated: the camera keeps its own and trusts it, as every camera of a pair that gave a fundamental matrix does from here. A trusted focal moves only where the view graph puts it more than 10% away, or where freeing it lowers the camera's median error 10%; a lens is kept only when it stays one to one past the image corner and lowers the median error 10% below what the poses alone explain. Every pair of a camera whose focal or lens changed is then verified again through them. No command-line flag; `MatchConfig::viewGraphCalibrationEnabled` and `MatchConfig::lensFitEnabled` (both on by default) turn the focals and the lenses off, and a camera's given or already-fitted lens is held as is. See `docs/design/TwoViewVerificationAndLens.md`.

#### 3c. Planar twin switch (`MatchDense.h`, `SwitchPlanarTwinsDense`)

Right after the focal and lens stage, before anything reads the pairs' poses (on a fresh run and on a reload of a matched scene not yet at `PAIRS_FILTERED` alike): a RoMa2 pair whose track-forming matches lie mostly on one plane (a homography fitted on the cameras' normalized planes at the 4 px classification bar explains at least `DenseMatchConfig::twinMinPlaneShare`, 0.75, of them) admits two relative poses that explain its matches equally well, the stored one and its planar twin (the other physically valid decomposition of the homography, polished as the union fit polishes a pair; a twin within 0.5 deg rotation and 10 deg direction of the stored pose is the same pose). The matches cannot tell them apart, so the rotation loops decide: a triangle is the pair and an image both its images are posed with, and it closes when its loop rotation is within `twinMaxLoopAngle` (3 deg). A candidate's gain is the number of its triangles that close with the twin minus with its current pose, every other pair at its current pose, so a twin whose loops run through other candidates is judged with their current choices. The largest gain switches when it is at least `twinMinLoopGain` (3), the gains of the candidates that share a triangle with it are counted again, and this repeats until no gain is that large (a pair may switch back; ties by more sparse inliers, then the larger pair key); each switch closes at least that many more triangles in all, so it ends. A pair that ends at its twin takes the twin's pose, E and F and re-classifies its matches against them (`ReverifyPairDense` without the refit); its weight is recomputed with every other pair's before the pairs are exported. One log line per switched pair and a summary (plane-dominated pairs, candidates, switches and switches back, triangles, pairs switched). No command-line flag; `twinMinLoopGain` 0 turns it off.

#### 4. Track Building & Filtering (`Track.h`)

Union-find merges matched features across all image pairs into tracks. Filtering removes:
- Tracks with too few observations
- Images with spatially clustered tracks (likely degenerate geometry)
- Images with small triangulation angles
- Images outside the largest covisibility component, or peeled off it for too few independent covisibility neighbours (`FilterWeaklyConnectedImages`, `Track.h`)

See `docs/design/IncrementalReconstruction.md` for the full design of pair selection, the star initializer, the resection and its bundle adjustments, and this filter.

---

### Hierarchical Workflow (`Scene::ReconstructHierarchical`)

The hierarchical workflow is the **recommended default**. It splits the scene into manageable clusters, reconstructs each independently using incremental SFM, and then stitches them together with global alignment. When the dataset is small enough to fit in a single cluster, it degrades gracefully to a pure incremental reconstruction -- so it works well for any scene size.

```
Input: Images + matched pairs (from common front-end)
  │
  ▼
┌─────────────────────────────────────────────────────────┐
│ 1. Scene Clustering                                      │
│    SceneCluster.h/cpp, SceneBlocks.h/cpp                 │
│    Aggregative clustering on covisibility graph          │
│    Partition into clusters of ≤200 images (default),     │
│    images no cluster holds well left in the pool         │
│    (if scene ≤ maxViewsPerCluster → 1 cluster = pure    │
│     incremental reconstruction, no alignment needed)     │
└─────────────────────────────────────────────────────────┘
  │
  ▼
┌─────────────────────────────────────────────────────────┐
│ 2. Per-Cluster Incremental Reconstruction                │
│    (each cluster runs independently, can be parallelized)│
│                                                          │
│    ┌───────────────────────────────────────────────┐     │
│    │ a. Star Initialization (StarInitializer.h)    │     │
│    │    Select most-connected reference view       │     │
│    │    Register multiple views simultaneously     │     │
│    │    Triangulate initial points                 │     │
│    │    Estimate global scale from pair scales        │     │
│    └───────────────────┬───────────────────────────┘     │
│                        ▼                                 │
│    ┌───────────────────────────────────────────────┐     │
│    │ b. Incremental Resection (Resection.h)        │     │
│    │    For each unregistered image:               │     │
│    │      Find 2D-3D correspondences with tracks   │     │
│    │      Solve PnP + RANSAC (PoseLib)             │     │
│    │      Triangulate new points                   │     │
│    │      Local BA on nearby cameras               │     │
│    │      Periodic global BA to correct drift      │     │
│    └───────────────────┬───────────────────────────┘     │
│                        ▼                                 │
│    ┌───────────────────────────────────────────────┐     │
│    │ c. Bundle Adjustment (BundleAdjustment.h)     │     │
│    │    Final global BA with Ceres Solver           │     │
│    │    Refine: poses + points + intrinsics         │     │
│    │    Optional GPS position constraints           │     │
│    └───────────────────────────────────────────────┘     │
│                                                          │
└─────────────────────────────────────────────────────────┘
  │
  │  (skip if only 1 cluster)
  ▼
┌─────────────────────────────────────────────────────────┐
│ 3. Global Alignment                                       │
│    GlobalAlignment.h/cpp                                 │
│                                                          │
│    a. Read every block pair once per direction:          │
│       generalized-camera PnP with scale (or one 3D-3D    │
│       similarity), weighed by the cameras of its weaker  │
│       side x the verified pairs' share                   │
│                        ▼                                 │
│    b. Average every component of the kept readings       │
│       (rotation, log-scale, translation), cut every      │
│       reading past 5 deg / 1.20 / 0.20, repeat           │
│                        ▼                                 │
│    c. Merge one model (the most images; from round 2     │
│       the one holding the merged model): apply its       │
│       block poses, average shared camera intrinsics,     │
│       merge tracks via union-find (duplicate-image and   │
│       length guards; seam-consistent matches first);     │
│       every other block is kept whole for the next       │
│       round, released to the resection at the end        │
│                        ▼                                 │
│    d. AdjustMergedScene: filter at the loose bar, one BA │
│                                                          │
└─────────────────────────────────────────────────────────┘
  │
  ▼
┌─────────────────────────────────────────────────────────┐
│ 4. Shared tail of Scene::Reconstruct (always runs)       │
│    Track filter, one global BA on the merged scene,      │
│    weak-image filter, resection of leftover images       │
│    Optional GPS alignment (SimilarityTransform.h)        │
└─────────────────────────────────────────────────────────┘
  │
  ▼
Output: Calibrated poses + sparse point cloud
```

**Key implementation details**:

- **Scene Clustering** (`SceneCluster.h`): Builds a covisibility graph (nodes = images, edges = inlier match counts), then uses bottom-up aggregative clustering. It merges the highest-weight edge at each step, aiming for `targetViewsPerCluster` (two thirds of `maxViewsPerCluster`, default 133) and never crossing the ceiling itself. Six refinement passes then merge small clusters, move boundary images for better modularity and balance, split disconnected or thin-waisted components, and merge away any cluster the merge could not otherwise register against; a cluster still under the floor (not a standalone community) goes to the pool.

- **Pool resection** (`SceneBlocks.h`): after the blocks are reconstructed and before the merge, every image a block could not register goes to a common pool with the images the clustering left in no block; each pool image is tried by the block its links (verified pairs with a relative pose) to registered images weigh most on (the sum the resection orders its candidates by), with that block's ordinary resection, in passes and rounds until a round registers nothing.

- **Data protocol**: Keypoints and descriptors are **moved** (not copied) from the global scene into sub-scenes to save memory, and between a block and the pool when the pool resection moves an image. Cross-cluster image pairs and the pool's pairs remain in the global scene for use during alignment. After merge, data is moved back.

- **Star Initialization** (`StarInitializer.h`): Instead of the classic two-view initialization (sensitive to baseline selection), OpenMVS uses a star configuration: the most-connected image (by inlier count) becomes the reference, and its neighbours are registered simultaneously, each listed by the inliers that fix its distance -- those whose ray angle at the pair's pose reaches the reconstruction's `minAngleThreshold` (`StarInitConfig::evidenceMinAngle`) -- so that a far view sharing only far points with the reference, whose unit baseline guesses a distance no match backs, is left to the resection, however many inliers it has; a neighbour is kept when its evidence reaches a share (`StarInitConfig::ratioInliersFilter`, 0.2) of the mean evidence of the three strongest. Near-duplicate pairs (see Image Pairs) count toward neither the reference's choice, nor that floor, nor the pair the scale is fixed on. The star refines the focal length alone (a star this small cannot also constrain distortion) -- a focal forced with `--focal-length` is left untouched here and refined by the global bundle adjustments instead.

- **Resection** (`Resection.h`, `PoseLink.h`): tries next the image whose links to registered images weigh most, among every image holding `minCorrespondences` (15) 2D-3D correspondences and at least one link (a verified pair with a relative pose to a registered image; an image without one waits), one registration per round (the list is read again after each), and at a stall runs the full bundle adjustment and tries again when images were registered since the last one or removed by the weak-image filter right before the resection; accepts a pose only when its inliers are a large share of the correspondences (or reach an absolute count regardless of share), its rotation agrees with the quorum of the image's verified pairs to already-registered neighbours, not just the single strongest one, and the quorum links that contradict its baseline direction do not outweigh the ones that agree: each link held to `atan(tan(5°)/a)`, `a` the larger of the pair's ray angle and the model's parallax of the two cameras, a link both see under 2 degrees agreeing and one only one of them does abstaining (`--max-link-direction-error`, 5; 0 = no direction check); and the mean angle between its rotation and the rotations EVERY link to a registered image predicts, weighted by the pair weights, does not exceed `maxLinkRotationDisagreement` (8 degrees, no flag; 0 = off; also when the quorum is contested, an image with no link not judged).

- **Global Alignment** (`GlobalAlignment.h`): the blocks are the nodes of a graph and every block pair the cross pairs join (all its cross pairs read together) an edge holding its readings, one per direction (`--cluster-alignment 1`, generalized-camera PnP with scale over all the cameras of the direction; a direction of one camera gives no reading) or one 3D-3D similarity (`--cluster-alignment 0`). A reading enters the block graph only with two supporting cameras on its weaker side, an observed scale and the verified image pairs across it not against it, and weighs those cameras times the share of the pairs' inlier weight it reproduces. Every component of the kept readings is averaged robustly and every reading the averaged poses leave past 5 degrees, a scale ratio of 1.20 or 0.20 of the pair's camera footprint is cut, until the kept set settles. The component of the most images is the model (from the second round on, the one holding the merged model); the correspondences of its heavy cross pairs within 12 px join their tracks first, every other cross match then on the duplicate-image and length guards and, for a match of a connecting pair, a reprojection guard (`maxJoinReprojError`, 48 px), and `AdjustMergedScene` filters at that loose bar and adjusts once. The merge runs in rounds (`SceneBlocks::MergeInRounds`): an unplaced block is kept whole and read again against the merged model after a pool step, until nothing changes, then released to the final pass's resection. See `docs/design/HierarchicalSFM.md`.

- **Bundle Adjustment** (`BundleAdjustment.h`, `BundleAdjustmentCostFunctions.h`): Uses Ceres Solver. **Local BA** optimizes a window of cameras + their points with fixed intrinsics (fast, used during resection). **Full/Global BA** refines the main-set intrinsics (focal, k1, k2) by default, `--refine-intrinsics 2` and `minRefineExtIntrs` opening the rest, and adds a robustified relative-pose residual per verified pair (`--ba-pair-sigma`, default 1°) that holds a joint straight where the tracks joining it are few or two-view only. GPS constraints can be added when EXIF GPS data is available.

---

### Global Workflow (`Scene::ReconstructGlobal`)

The global workflow bypasses incremental reconstruction entirely. Instead of registering images one by one, it solves for all camera rotations and translations simultaneously using averaging algorithms. This is fundamentally different from the incremental approach.

```
Input: Images + matched pairs (from common front-end)
  │
  ▼
┌─────────────────────────────────────────────────────────┐
│ 1. Compute Relative Poses                                │
│    Extract relative rotations and translation directions │
│    from E/F matrices in all verified image pairs         │
└─────────────────────────────────────────────────────────┘
  │
  ▼
┌─────────────────────────────────────────────────────────┐
│ 2. Global Rotation Averaging                             │
│    GlobalRotationAveraging.h/cpp                         │
│                                                          │
│    Input: pairwise relative rotations R_ij               │
│    Solve: find global R_i for each image such that       │
│           R_ij ≈ R_j × R_i^T for all pairs              │
│                                                          │
│    Algorithm:                                            │
│      a. MST initialization (propagate from root)         │
│      b. L1 minimization (tangent space, angle-axis)      │
│      c. IRLS refinement (Geman-McClure robust loss)      │
│                                                          │
│    Output: global rotations for all images               │
└─────────────────────────────────────────────────────────┘
  │
  ▼
┌─────────────────────────────────────────────────────────┐
│ 3. Global Positioning                                    │
│    GlobalPositioning.h/cpp                               │
│                                                          │
│    Rotations are now FIXED.                              │
│    Solve for translations + 3D points simultaneously     │
│    using point-to-camera reprojection constraints        │
│                                                          │
│    Uses Ceres Solver with optional GPU acceleration      │
└─────────────────────────────────────────────────────────┘
  │
  ▼
┌─────────────────────────────────────────────────────────┐
│ 4. Two Bundle Adjustments (always run)                   │
│    12 iterations with rotations fixed, then 25 with      │
│    poses + points free; intrinsics per --refine-intrinsics│
│    Optional GPS alignment                                │
└─────────────────────────────────────────────────────────┘
  │
  ▼
Output: Calibrated poses + sparse point cloud
```

**Key implementation details**:

- **Rotation averaging** operates on the SO(3) manifold. It parameterizes rotations in tangent space (angle-axis vectors) and solves a linear system. The IRLS refinement uses robust loss functions (Geman-McClure or Half-Norm) to downweight inconsistent pairs that are likely wrong matches.

- **Global positioning** treats rotations as fixed and solves only for translations and 3D point positions. This makes the problem linear (or nearly so), which is what gives the global approach its speed advantage. The downside is that any errors in the rotation averaging stage are baked in and cannot be corrected.

- **No incremental registration**: Images are not added one at a time. All poses are estimated in one shot. This means there's no opportunity for the system to detect and reject problematic images during reconstruction.

---

### Known-Poses Workflow (`Scene::ReconstructKnownPoses`)

Sometimes the poses are not the unknown. An AR capture (ARKit/ARCore, Polycam), a drone flight log, or a previous reconstruction already knows where every camera was; what is missing is an accurate, densification-ready sparse reconstruction in *that* coordinate frame. This workflow treats the given poses as the initialization and spends all its effort on refinement -- a "finetune" rather than a reconstruction.

It is selected by `ReconstructionConfig::HasKnownPoses()`, which is true when a poses file is configured with a mode that brings in extrinsics (`PoseImportMode::POSES_INTRINSICS` or `POSES`).

```
Input: Images + matched pairs (from common front-end)
       + poses imported during Scene::Import
  │
  ▼
┌─────────────────────────────────────────────────────────┐
│ 1. Validate Pose Coverage                                │
│    At least 20% of the images must have received a pose  │
│    Otherwise: fail loudly, listing the unmatched names   │
│    (never silently fall back to standard SfM -- that     │
│     would mask a file-name mismatch in the poses file)   │
└─────────────────────────────────────────────────────────┘
  │
  ▼
┌─────────────────────────────────────────────────────────┐
│ 2. Resolve the Camera-Axes Convention (frames.json only) │
│    PoseIO.h::ResolveFramesConvention                     │
│    Compare imported vs match-verified relative rotations │
│    Inconclusive -> fail, ask for an explicit convention  │
└─────────────────────────────────────────────────────────┘
  │
  ▼
┌─────────────────────────────────────────────────────────┐
│ 3. Snapshot the Imported Poses                           │
│    Scene::priorPoses (transient, keyed by image ID)      │
│    The BA below refines freely; this is what the final   │
│    re-alignment brings the result back to                │
└─────────────────────────────────────────────────────────┘
  │
  ▼
┌─────────────────────────────────────────────────────────┐
│ 4. Triangulate with the Imported Poses                   │
│    BuildTracks -> TriangulateTracks -> FilterTracks      │
│    Permissive threshold (4x maxReprojError): the poses   │
│    are approximate and the intrinsics may be EXIF-only,  │
│    so the strict threshold would reject correct tracks   │
│    before BA ever gets to fix the geometry               │
└─────────────────────────────────────────────────────────┘
  │
  ▼
┌─────────────────────────────────────────────────────────┐
│ 5. Finetune Bundle Adjustment                            │
│    BA -> re-triangulate outliers -> filter -> BA         │
│    (same convergence pattern the star initializer uses)  │
└─────────────────────────────────────────────────────────┘
  │
  ▼
Output: Refined poses + sparse point cloud, handed to the
        shared tail of Scene::Reconstruct
```

**Key implementation details**:

- **The poses are initialization only**. There are no soft or hard pose priors in the bundle adjustment -- BA refines the poses as freely as it would in any other workflow. The input frame is restored afterwards by `Scene::AlignToPriorPoses`, not by constraining the optimizer.

- **Intrinsics are refined even when you asked for no refinement**, but only if some camera reports `!TrustIntrinsics()`. A poses-only import leaves the focal length coming from EXIF, which is by far the weakest prior in play; known poses make the bundle adjustment over focal length well conditioned, so it is worth solving for.

- **The front-end still verifies image evidence.** Features are extracted and every selected pair is descriptor-matched and geometrically verified; only candidate selection changes to use the imported poses (plus visual retrieval for unposed images). This is deliberate: the E-decomposed relative poses are what convention auto-detection compares the imported poses against, so they must stay independent of them.

- **Clustering never runs.** This path does not go through `ReconstructHierarchical`; `Scene::priorPoses` is transient (not serialized) but is preserved by regular scene copies and moves.

- **The shared tail still runs.** After this method returns, `Scene::Reconstruct` continues through final bundle adjustment, filtering, and `Resection::RegisterImages()`, which registers images that had no entry in the poses file and always closes with a full bundle adjustment, whether or not an image is left for it.

#### The frames.json format (`PoseIO.h`)

A JSON array of frames, the format Polycam-style AR captures export:

```json
[
  {
    "name": "frame_00001.jpg",
    "transform": [ /* 16 numbers: column-major 4x4 camera-to-world */ ],
    "params": { "camera_model": "OPENCV",
                "w": 2048, "h": 1534,
                "fx": 1600.0, "fy": 1600.0, "cx": 1024.0, "cy": 767.0,
                "k1": 0.0, "k2": 0.0, "p1": 0.0, "p2": 0.0 }
  }
]
```

- **Matching to images** is by file name: full name first, then stem, both case-insensitive. Entries with no matching image are reported; images with no entry stay unposed and are picked up by the tail's resection.
- **`params` is optional** and only read in `POSES_INTRINSICS` mode. It may be declared for a different resolution than the images on disk (a downscaled preview, typically); `fx, fy, cx, cy` are rescaled by the width ratio, and the height ratio must agree within 0.1% or the entry is rejected. `OPENCV` is the only accepted `camera_model`; its `k1, k2, p1, p2` map directly onto `PinholeCamera`'s Brown-Conrady subset. Without `params`, the EXIF-derived intrinsics from `Image::LoadMetadata` are kept.
- **The import runs before camera de-duplication** in `Scene::Import`, so a capture whose frames all declare identical intrinsics collapses into a single shared `Camera`.
- **Rotations are sanitized, not trusted**: the 4x4 must have a `(0,0,0,1)` last row, and a rotation block within 1e-3 of orthonormal is re-orthonormalized via SVD. Anything outside that is rejected with the frame name.

**Two things the format does not tell you**, both handled by the importer:

1. **Camera-axes convention.** The `transform` is camera-to-world, but whether its camera axes are ARKit/OpenGL (X right, Y up, Z backward) or OpenCV (X right, Y down, Z forward) is not declared, and the two differ by a π rotation about the camera X axis. Choosing wrong reverses every optical axis and triangulation collapses. `DetectFramesConvention` decides after matching: it compares the imported relative rotations `R_j · R_iᵀ` against the match-verified ones under both hypotheses and takes the lower median angular error, requiring the winner to be 3× better. If no pair carries a verified relative pose (an F-only, uncalibrated scene) or the rotation margin is ambiguous (a low-rotation forward walk barely changes under conjugation), it falls back to two-view triangulating the highest-weighted pairs under both hypotheses and counting cheirality-positive, low-reprojection inliers. A genuinely ambiguous scene returns `AUTO`, and the caller fails asking for an explicit convention rather than guessing. `FlipFramesConvention` applies the flip as `img.R ← diag(1,-1,-1) · img.R` — or `diag(-1,1,-1)` for EXIF-rotated images, whose stored pose composes the in-plane rotation — leaving the camera centers alone.

2. **EXIF portrait rotation.** OpenMVS rotates EXIF-portrait images 90° clockwise on load (`View::ToWorkingOrientation`), but the imported pose describes the camera of the image *as stored on disk*. The importer composes the same in-plane rotation into the pose (`R ← Rz(+90°) · R`, the inverse of what `View::RevertRotation` undoes on export) and rotates the imported intrinsics to match (`fx ↔ fy`, `cx, cy` remapped, `p1, p2` rotated; the radial coefficients are invariant). The camera center is unchanged.

#### Re-aligning to the input frame (`Scene::AlignToPriorPoses`)

Bundle adjustment leaves the gauge free, so the refined reconstruction drifts off the input frame -- and, without GPS priors, its scale is unanchored entirely. `AlignToPriorPoses` estimates a similarity transform from the refined camera centers to their `priorPoses` counterparts (`EstimateSimilarityTransformWithRotations`, which falls back to rotation averaging plus a least-squares scale/translation when the centers are near-collinear -- a straight-line capture leaves the roll unconstrained by centers alone) and applies it with `Scene::Transform`, which also re-maps the track positions and the pose covariances. Images resected along the way have no prior and simply ride along with the transform. Prior-pose alignment takes precedence over GPS: preserving the input frame is the point of this workflow.

The RANSAC threshold is expressed as a *fraction* of the median distance between neighboring prior camera centers (default 0.5) rather than in absolute units, because the prior frame may be in any units at all. If this final similarity cannot be estimated, the failure is reported as a warning and the finished reconstruction is kept in the refined (arbitrary-gauge) frame rather than discarded.

Unlike `AlignToGPS`, this does not touch `Scene::transform` and does not set the `GEO_ALIGN` state: the prior frame is the dataset's own frame, not a geo-referenced one. It runs as the `else` branch of the GPS-alignment block, so a scene with both GPS metadata and known poses still prefers GPS when the user asks for it.

The log line it emits -- median and maximum camera-center delta, median and maximum rotation delta against the priors -- is the headline diagnostic for this workflow: it answers "how much did the finetune actually move the poses".

---

### Star-Merge Workflow (`Scene::ReconstructStarMerge`)

The star merge combines local solutions differently from the hierarchical solver: instead of disjoint clusters grown and placed through seams, every image is the centre of a **STAR** (itself plus up to 25 neighbours), each STAR is reconstructed on its own by the star initializer a hierarchical block starts from, around its centre and without resection, and the overlapping local reconstructions are merged by one solve over the image graph.

```
matching (the one every method uses)
  -> one STAR per image from the matched pairs                     (BuildSceneStars, StarMerge.h)
  -> local reconstruction of every STAR around its centre          (ReconstructStar, StarMerge.h)
  -> merge: rotation, scale and translation averaging,
     joint refinement                                              (StarMergeGraph.h)
  -> structure and bundle adjustment on the merged poses           (Scene::ReconstructFromPoses)
  -> shared tail: final BA, weak-image filter, resection, alignment
```

| Option (`CreateStructure`) | Config | Default | Meaning |
|---|---|---|---|
| `--star-merge` | `starMergeCfg.enabled` | 0 | select the solver |
| `--star-max-neighbours` | `starMergeCfg.maxNeighbours` | 25 | neighbours per STAR |

```bash
CreateStructure images/ -o scene.sfm --dense-matcher roma2 --match-mode 4 --star-merge 1
```

Design, thresholds, tests and open items: [`docs/design/StarMergeSFM.md`](../../docs/design/StarMergeSFM.md).

---

### Choosing Between Workflows

| Aspect | Hierarchical | Global |
|--------|-------------|--------|
| **Speed** | Slower -- runs full incremental SFM per cluster, plus alignment | Faster -- solves rotations and translations in closed form |
| **Robustness** | More robust -- incremental registration can detect and reject bad images; BA continuously corrects drift | Less robust -- relies on pairwise relative poses being correct; a few bad pairs can corrupt the entire solution |
| **Difficult scenes** | Handles well -- star initialization and incremental resection adapt to varying baselines, repeated structures, and challenging geometry | Can fail -- rotation averaging may not converge if many pairs have wrong relative poses (e.g., repetitive textures, symmetric structures) |
| **Completeness** | Higher -- incremental approach tries hard to register every image, running BA after each addition | Lower -- images that don't fit the global solution are simply lost; no mechanism to retry or adjust |
| **Scalability** | Excellent -- clustering + parallel reconstruction handles 1000+ images; memory bounded by cluster size | Good for medium scenes -- the global solve is O(N) but can struggle numerically with very large systems |
| **Small scenes** | Works well -- with 1 cluster, degrades to pure incremental reconstruction | Works well -- fastest option for well-connected small datasets |
| **Drift** | Controlled -- periodic global BA during resection prevents drift accumulation | No drift -- all poses solved simultaneously (but errors are global rather than local) |

**Practical guidance**:

- **Start with hierarchical** (`Scene::ReconstructHierarchical`). It's the safer default. For small scenes (< 200 images) it automatically runs as a single incremental reconstruction with no clustering overhead.
- **Try global** (`Scene::ReconstructGlobal`) when you need speed and your dataset is well-connected with reliable matches (e.g., drone surveys with good overlap, indoor scans with distinctive features). If the global result has missing or misaligned cameras, fall back to hierarchical.
- **Global is not "better hierarchical"**. The two approaches have fundamentally different failure modes. Hierarchical fails gracefully (some images may not register, but the rest are correct). Global can fail catastrophically (a few bad rotations corrupt the entire solution).
- **Known-poses is not a competitor to either** -- it is the answer to a different question. Use it only when you already have the poses and want them refined in their own frame; it cannot reconstruct a scene whose poses are unknown. It avoids the incremental/global pose solver, and bad or badly named poses stop the run instead of silently selecting a different reconstruction strategy.

## External Format Integration

| Module | Format | Direction |
|--------|--------|-----------|
| `PoseIO.h` | OpenMVS pose CSV and Polycam-style frames.json | Import/export per-image intrinsics and poses |
| `InterfaceMVS.h` | OpenMVS .mvs | Export to MVS pipeline |
| Scene::ExportPLY | PLY | Export sparse point cloud |

The pose CSV schema is `filename,fx,fy,cx,cy,qx,qy,qz,qw,Cx,Cy,Cz,score` per row. Both pose importers share the `PoseImportMode` selector: `POSES_INTRINSICS` applies the intrinsics (when the row/entry carries them, marking them trusted) *and* the rotation + camera center, `POSES` applies only the rotation + center, `POSITIONS` only the center. `ImportConfig::importPosesFile` dispatches on the file extension -- `.csv` to `ImportPosesCSV`, `.json` to `ImportFramesJSON`.

RoMa v2 correspondences are not an external format: the descriptor and coarse-match ONNX graphs run in-process through `OnnxRuntime.h` (the ONNX Runtime session/tensor wrapper, CUDA/CoreML/DirectML/CPU) and `RoMa2Matcher.h` (the two RoMa v2 sessions); the graph-pooled global retrieval descriptors are read through `GlobalDescriptors.h` and the dense warps through `DenseWarp.h` (the warp coordinate conventions, all align_corners=false -- `PixelToCell`, `CellToPixel`, `DenormCoord`, `NormCoord` -- `WarpTolerance`, keypoint tracking, the coverage-uniform and complementary warp draws, `AppendDenseMatches`), configured and orchestrated by `MatchDense.h`: the one pass that judges a candidate pair on its bidirectional warp, matches it guided, fills it densely, fits the union and stores it once. See `docs/design/DenseMatching.md` for the full design.

### Scene-file compatibility (`.sfm`)

The SFM project stream carries a layout version (`SFM_PROJECT_VERSION`, `Scene.cpp`) and
`Scene::Load` accepts **that exact version only**, so a `.sfm` written by any other layout is refused
with `error: unsupported SFM project version N (this build reads only version M) in '<file>'`. This
branch's stream layout is **version 2**: a pair carries its repair mark, covisibility score and pose prior, the scene its
seed views, so a scene saved after the view-graph filters (`PAIRS_FILTERED`, every `--match-images-only` output) is
where a reconstruction that loads it starts, without matching or filtering again. There is no converter and none is planned: a file written by
another layout is regenerated by re-running the matching stage from the images
(`CreateStructure -s <images> -o scene.sfm ...`), never converted. `.mvs` files are unaffected.

## Usage Examples

### Keyframe Extraction from Video

```cpp
KeyframeConfig config;
config.detectorType = FeatureType::AKAZE; // the default is FeatureType::DEFAULT (SiftGPU, or SIFT without it)
config.overlapThreshold = 0.8f;     // 80% overlap between keyframes

Scene scene;
KeyframeExtractor::ExtractFromVideo("video.mp4", config, scene);
```

### Full Reconstruction

```cpp
// One call runs import, features, matching, view-graph filtering, the solver and the tail
ReconstructionConfig config;           // defaults: hierarchical solver, vocabulary matching
Scene scene;
scene.Reconstruct("images_folder", config);

// Export to MVS format
SFM::ExportMVS("scene.mvs", scene);
```

### Finetune from Known Poses

```cpp
ReconstructionConfig config;
config.importCfg.importPosesFile = "frames.json";              // or a pose .csv
config.importCfg.importPosesMode = PoseImportMode::POSES;      // POSES_INTRINSICS to also take params
config.importCfg.framesConvention = FramesConvention::AUTO;    // resolved after matching
config.matchCfg.mode = MatchConfig::KNOWN_POSES;               // pose-guided pair selection
config.thAlignGPS = 0.f;                                       // keep the imported frame, not ENU

// HasKnownPoses() is now true, so Reconstruct() dispatches to ReconstructKnownPoses()
// and finishes by re-aligning the result to the imported poses
Scene scene;
scene.Reconstruct("images_folder", config);
```

## Performance Considerations

| Strategy | Complexity | Best for |
|----------|-----------|----------|
| Vocabulary matching | O(N log N) | Default for most datasets |
| Exhaustive matching | O(N²) | Small datasets (<100 images) |
| Sequential matching | O(N) | Ordered video frames |
| Pose-guided matching | O(N²) scoring, O(N·K) pairs matched | Datasets with known camera poses |
| Scene clustering | Enables parallel reconstruction | 200+ images |
| Local BA | O(window size) | During incremental registration |
| Global BA | O(all cameras + points) | Final refinement |

**Memory**: Lazy image loading (`LoadPixels()` / `ReleasePixels()`) and feature data movement (not copy) during clustering keep memory usage bounded.

## File Organization

```
libs/SFM/
├── Common.h/cpp                        # Library init
│
│ # Core data structures
├── Camera.h/cpp                        # Pinhole + Spherical camera models
├── Pose.h/cpp                          # 3D pose (R, C)
├── View.h/cpp                          # Pose + Camera reference
├── Image.h/cpp                         # Features, descriptors, metadata
├── ImagePair.h/cpp                     # Pairwise matches and geometry
├── Track.h/cpp                         # 3D tracks + union-find builder
├── Scene.h/cpp                         # Central container
│
│ # Feature pipeline
├── FeaturesExtractor.h/cpp             # AKAZE/ORB/SIFT/SiftGPU extraction
├── VocabularyTree.h/cpp                # Visual vocabulary for retrieval
├── GlobalDescriptors.h/cpp             # Cosine retrieval index over global descriptors
├── SequenceNeighbours.h/cpp            # Ordered-sequence neighbour rules and name breaks
├── SequenceChain.h/cpp                 # Sequence camera chain and look-alike veto
├── PairsMatcher.h/cpp                  # Matching strategies
├── MatchGeometric.h/cpp                # RANSAC geometric verification
├── OnnxRuntime.h/cpp                   # ONNX Runtime session/tensor wrapper (CUDA/CoreML/DML/CPU)
├── RoMa2Matcher.h/cpp                  # RoMa v2 ONNX graphs: describe + coarse-match sessions
├── DenseMatcher.h/cpp                  # Dense matcher interface (RoMa v2 or FlexGlue)
├── FlexGlueMatcher.h/cpp               # FlexGlue ONNX graphs: describe + match sessions
├── MatchDense.h/cpp                    # Dense describe pass, one-pass dense matching, planar twin switch
├── DenseWarp.h/cpp                     # Warp coordinates, keypoint tracking, warp draws, dense append
├── PairsWeighting.h/cpp                # Composite pair quality scores
├── ViewGraphTriplets.h/cpp             # Camera-triplet view-graph scoring (removes nothing by default, --triplet-cut cuts)
│
│ # Reconstruction
├── StarInitializer.h/cpp               # Star-config initialization
├── Resection.h/cpp                     # Incremental PnP registration
├── PoseLink.h                          # An image's links to a model (ForEachLink, CollectPoseLinks) and their quorum
├── Link2D3D.h/cpp                      # One camera's 2D-3D correspondences, shared by the resection's PnP and the merge's gPnP
├── Triangulation.h/cpp                 # Multi-view triangulation
├── BundleAdjustment.h/cpp              # Ceres-based optimization
├── BundleAdjustmentCostFunctions.h     # Reprojection error residuals
├── ViewGraphCalibrator.h/cpp           # Focals from the fundamental matrices of the view graph
├── LensFit.h/cpp                       # Focal and radial lens of each camera from its pairs (the stage after matching)
├── RelativePoseRefine.h/cpp            # Two-view calibration refinement
│
│ # Hierarchical / Global reconstruction
├── SceneCluster.h/cpp                  # Aggregative scene clustering (the partition)
├── SceneBlocks.h/cpp                   # The blocks and the pool: extraction, pool resection
├── GlobalAlignment.h/cpp               # Block pair readings, block-graph averaging, merging
├── GlobalRotationAveraging.h/cpp       # SO(3) rotation averaging
├── ContradictionCut.h/cpp              # View-graph contradiction cut and pair repair
├── RobustAveraging.h                   # Robust (Geman-McClure) averaging shared by the global estimators
├── GlobalScaleAveraging.h/cpp          # Log-space scale averaging
├── GlobalTranslationAveraging.h/cpp    # Linear translation solving
├── GlobalPositioning.h/cpp             # Translation refinement
├── SimilarityTransform.h/cpp           # 7-DOF transform + GPS / prior-pose alignment
│
│ # Star merge
├── StarMerge.h/cpp                     # One STAR per image, its local reconstruction, the solver on a matched scene
├── StarMergeGraph.h/cpp                # Merge on the image graph: averaging, joint refinement
│
│ # Video support
├── KeyframeExtractor.h/cpp             # Keyframe selection from video
│
│ # External format support
├── PoseIO.h/cpp                        # CSV/frames.json pose I/O + convention detection
└── InterfaceMVS.h/cpp                  # MVS format export
```

The camera models the SfM cameras wrap (`Pinhole`, `BrownDistortion`, `Spherical`) and the `SphereCubeMap` namespace
(equirectangular to tangent cube-map faces) live in `libs/Math/Camera/` (`CameraModels.h`, `CameraUndistort.h/cpp`).

## Conventions

- **Namespace**: `SFM` (separate from `MVS`)
- **Coordinate system**: Right-handed, X right, Y down, Z forward
- **Pose**: `P = KR[I|-C]`, R is world-to-camera, C is camera center in world
- **Pixel origin**: Integer coordinates at pixel center, (-0.5, -0.5) at top-left corner
- **Thread pool**: `Scene::threadPool` (`BS::light_thread_pool`) for parallel algorithms

## Dependencies

- **Common, Math, IO** (required): OpenMVS internal libraries
- **Ceres Solver** (required): Bundle adjustment
- **PoseLib** (required): Pose estimation (E/F/H matrices, PnP)
- **TinyEXIF** (required): EXIF metadata parsing
- **OpenCV** (inherited): Feature detection, matching, image I/O
- **Eigen3** (inherited): Linear algebra
- **Boost** (inherited): Serialization
- **SiftGPU** (optional): GPU-accelerated SIFT
- **ONNX Runtime** (optional): In-process RoMa v2 and FlexGlue dense matching and retrieval
