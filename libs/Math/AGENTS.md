# Math Library

Mathematical algorithms and utilities for photogrammetry and 3D computer vision. Provides robust statistics, non-linear optimization, geometric transformations, graph algorithms, and geodetic coordinate conversions.

## Robust Norms (`RobustNorms.h`)
M-estimator functors for reducing outlier influence during optimization. Each implements `operator()(residual)` to transform residuals.

| Norm | Description | Use Case |
|------|-------------|----------|
| `RobustNorm::Identity` | No weighting (standard L2) | Clean data |
| `RobustNorm::L1` | Sum of absolute values | General robustness |
| `RobustNorm::Huber` | Smooth L1/L2 transition | Bundle adjustment |
| `RobustNorm::PseudoHuber` | Smooth approximation to Huber | Differentiable variant |
| `RobustNorm::Cauchy` | Heavy-tailed distribution | Large outliers |
| `RobustNorm::GemanMcClure` | Bounded influence | Rotation averaging (IRLS) |
| `RobustNorm::Tukey` | Biweight (zero beyond threshold) | Hard outlier rejection |
| `RobustNorm::BlakeZisserman` | Graduated non-convexity | Multi-view geometry |
| `RobustNorm::Exp` | Exponential downweighting | Soft rejection |

## Confidence Intervals (`ConfidenceInterval.h`)
- `ComputeTCriticalValue<T>()` - Student's t-distribution critical values
- `ComputeConfidenceIntervalTCritical<T>()` - Classical confidence intervals
- `ComputeConfidenceIntervalX84<T>()` - Robust X84 method (median absolute deviation)
- `Median<T>()` - Robust median computation
- `TConfidenceInterval<T>` - Struct holding bounds + mean + t-critical

## Disjoint Set / Union-Find (`DisjointSet.h`)
```cpp
DisjointSet<T> ds(size);
ds.Find(x);                    // Find representative (path compression)
ds.Union(x, y);                // Merge by rank
ds.UnionIf(x, y, guardMerge);  // Conditional merge with callback
ds.GetComponentSizes();         // Connected component enumeration
ds.GetComponents();             // Assign component IDs
```
Used for: track building, camera clustering, mesh connectivity analysis.

## Similarity Transform (`SimilarityTransform.h/cpp`)
7-DOF transformation (rotation + translation + uniform scale).

```cpp
struct Transform {
    RMatrix R;    // 3x3 rotation
    Point3 t;     // 3x1 translation
    REAL scale;   // Uniform scale
    Transform Invert() const;
    Transform operator*(const Transform&) const;  // Composition
    Point3 operator*(const Point3&) const;        // Transform point
};
```

**Key functions:**
- `SimilarityTransform(points, pointsRef)` - Closed-form via Umeyama's algorithm
- `DecomposeSimilarityTransform(T4x4, R, t, s)` - Extract R, t, scale from 4x4 matrix
- `EstimateRotationAlignment(srcRots, dstRots, alignR, threshold, maxIters)` - Robust IRLS rotation averaging with Tukey weighting

**Projection matrix utilities:**
- `DecomposeProjectionMatrix(P, K, R, C)` - RQ decomposition of P=K[R|-RC]
- `AssembleProjectionMatrix(K, R, C, P)` - Construct P from components

## Camera Models (`Camera/CameraModels.h`, `Camera/CameraUndistort.h/cpp`)
- `CameraModels.h`: header-only, `HOST_DEVICE`, Eigen, templated on the scalar (host, CUDA, Ceres Jets):
  `Pinhole<T>{fx,fy,cx,cy}`, `BrownDistortion<T>{k1,k2,p1,p2,k3,k4,k5,k6}` (OpenCV order, rational
  k4..k6; Newton `Undistort`), `Spherical<T>{fx=W/2pi,fy=H/pi,cx=(W-1)/2,cy=(H-1)/2}` (equirect),
  each with `Ray(x)` / `Project(X,x)` / `Depth(X)`; `CameraModelType` ids. One convention for all:
  pixel centers at integer coordinates, camera frame x-right/y-down/z-forward. SFM cameras and the
  BA cost functors are thin wrappers over these; never re-derive the formulas elsewhere.
- `CameraUndistort.h/cpp`: resampling between models: `UndistortedK` (the one rule for the
  undistorted camera K' of a Brown camera: `getOptimalNewCameraMatrix`, same size, `UNDISTORT_ALPHA`
  = 0.6 unless an exporter writes undistorted files with its own alpha), `UndistortMaps` (OpenCV remap
  tables + new K, image and depth-aware depth-map remap), `GetCameraUndistortMaps` (process-wide,
  thread-safe cache of the maps plus their validity mask per lens and size, used by the MVS image
  loader) and `SphereCubeMap` (equirect -> N tangent pinhole faces). `UndistortMaps::RemapFile` reads,
  undistorts and writes one image file (portrait files turned to the working orientation first): every
  writer of undistorted images goes through it (SFM MVS export, `MVS::Scene::UndistortImages` used by the
  importers' `--undistort-extension`); hence Math links IO.

## Geodetic Transforms (`GeodeticTransforms.h/cpp`)
WGS84 coordinate conversions for GPS integration.

- `WGS84ToECEF()` / `ECEFToWGS84()` - Geodetic <-> geocentric
- `ECEFToENU()` / `ENUToECEF()` - Geocentric <-> local East-North-Up
- `WGS84ToENU()` / `ENUToWGS84()` - Direct geodetic <-> ENU
- `ECEFToENURotation()` - rotation ECEF -> ENU tangent at a geodetic position
- `LocalENU` - the local frame of every geo-referenced scene: ENU axes at an ECEF origin (`FromMedian` of the
  positions, as the SfM GPS alignment and the BlocksExchange importer use); `Transform()` is the scene
  transform (absolute ECEF -> local ENU, `Scene::transform` in SFM and MVS), `FromTransform` recovers the
  frame from it and `IsECEFTransform` tells such a transform apart; `LocalToENUAt` / `LocalToECEF` re-express
  camera rotations given w.r.t. the ENU frame at the camera or w.r.t. ECEF

## Least Absolute Deviation Solver (`LeastAbsoluteDeviationSolver.h/cpp`)
ADMM-based L1 norm minimization: `min ||Ax - b||_1`.

**Options:** `rho` (augmented Lagrangian), `alpha` (over-relaxation), tolerances, max iterations.
**Linear solvers:** `SimplicialLLTLinearSolver` (Eigen), `SupernodalCholmodLLTLinearSolver` (SuiteSparse, optional).

## Levenberg-Marquardt Fitting (`LMFit/lmmin.h/cpp`)
Non-linear least-squares optimization with callback-based residual evaluation. Used in bundle adjustment, camera pose refinement, and model fitting.

## Graph Algorithms

### Max-Flow / Min-Cut (`TetraFlow.h`)
`TetraFlow`: header-only Incremental Breadth-First Search max-flow (Goldberg et al., ESA 2011) specialized for graphs with exactly four arcs per node (the Delaunay cell graph of the mesh reconstruction): one 64-byte node per cell, 32-bit ids, batched source-side augmentation. API: `AddNode(n, capSource, capSink)`, `AddEdge(u, v, capUV, capVU)`, or the slot-addressed construction `EdgeCapacity(n, slot)` / `SourceCapacity(n)` / `SinkCapacity(n)` accumulators plus `LinkEdge(u, slotU, v, slotV)` (the mesh reconstruction accumulates its weights directly in the nodes); `ComputeMaxFlow()`, `IsNodeOnSrcSide(n)`, `Release()`; `CheckMaxFlow()` for tests. Boost license, no third-party code.

### Loopy Belief Propagation (`LBP.h`)
Message-passing inference on graphical models for energy minimization over discrete labels. Supports OpenMP parallelization (`LBP_USE_OPENMP`).

## Build & Dependencies
- **Required**: Common library, Eigen3 (inherited)
- **Optional**: SuiteSparse/CHOLMOD (`_USE_SUITESPARSE`) for faster sparse solvers
- **Precompiled header**: `Common.h`
