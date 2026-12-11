# OpenMVS Improvement Suggestions

> Analysis date: 2026-03-24

This document provides a comprehensive set of improvement suggestions for OpenMVS, organized into two parts: missing functionality compared to the state of the art, and improvements to existing components.

---

## Table of Contents

1. [Executive Summary](#executive-summary)
2. [Part A: Missing Functionality vs. State-of-the-Art](#part-a-missing-functionality-vs-state-of-the-art)
   - [A1. Learned Feature Extractors](#a1-learned-feature-extractors-superpoint-aliked-disk-dedode)
   - [A2. Learned Feature Matchers](#a2-learned-feature-matchers-lightglue-loftr-mast3r)
   - [A3. Learned Monocular Depth Priors](#a3-learned-monocular-depth-priors-depthanything-v2-metric3d-moge)
   - [A4. Fisheye/Omnidirectional Camera Models](#a4-fisheyeomnidirectional-camera-models)
   - [A5. Rolling Shutter Compensation](#a5-rolling-shutter-compensation)
   - [A6. IMU Preintegration and Visual-Inertial Fusion](#a6-imu-preintegration-and-visual-inertial-fusion)
   - [A7. LiDAR-Camera Fusion](#a7-lidar-camera-fusion)
   - [A8. Neural Surface Reconstruction](#a8-neural-surface-reconstruction-3dgs-neus)
   - [A9. Multi-Band Blending for Texturing](#a9-multi-band-blending-for-texturing)
   - [A10. Exposure Compensation for Texturing](#a10-exposure-compensation-for-texturing)
   - [A11. Semantic Segmentation-Aware Reconstruction](#a11-semantic-segmentation-aware-reconstruction)
   - [A12. Uncertainty/Confidence Propagation](#a12-uncertaintyconfidence-propagation)
   - [A13. Distributed/Out-of-Core Processing](#a13-distributedout-of-core-processing)
   - [A14. Ground-Truth Comparison and Evaluation Tools](#a14-ground-truth-comparison-and-evaluation-tools)
   - [A15. Progressive Meshes / LOD for Meshes](#a15-progressive-meshes--lod-for-meshes)
3. [Part B: Improvements to Existing Components](#part-b-improvements-to-existing-components)
   - [B16. Dense Depth Estimation](#b16-dense-depth-estimation-libsmvsdepthmaph-scenedensifycpp)
   - [B17. Depth Fusion](#b17-depth-fusion)
   - [B18. Mesh Reconstruction](#b18-mesh-reconstruction-libsmvsscenereconstructcpp-meshh)
   - [B19. Mesh Refinement](#b19-mesh-refinement-libsmvsscenerefinecpp)
   - [B20. Texture Mapping](#b20-texture-mapping-libsmvsscenetexturecpp)
   - [B21. Atlas Packing](#b21-atlas-packing-libsmvsatlaspackerhcpp)
   - [B22. Point Cloud](#b22-point-cloud-libsmvspointcloudhcpp)
   - [B23. Quality Assessment](#b23-quality-assessment-libsmvsscenequalitycpp)
   - [B27. Import/Export](#b27-importexport)
   - [B28. Code Quality and Testing](#b28-code-quality-and-testing)
4. [Top 10 Highest-Impact Improvements](#top-10-highest-impact-improvements)

---

## Executive Summary

The following five suggestions offer the highest impact relative to implementation effort:

1. **Per-Image Exposure Compensation for Texturing** (B20.1) — Low effort, eliminates the most visible artifact in outdoor reconstructions (brightness discontinuities at texture seams).
2. **Learned Feature Extractors Integration** (A1) — Medium effort, transformative quality gain for challenging scenes (indoor, low-texture, varying illumination).
3. **Fisheye Camera Models** (A4) — Medium effort, unblocks major use cases (GoPro/drone/robotic platforms) currently producing incorrect results.
4. **Multi-Band Blending for Texturing** (A9/B20.2) — Medium effort, the gold standard for texture compositing; handles both exposure and detail discontinuities.
5. **DEGENSAC/MAGSAC++ for Geometric Verification** (B2.1) — Medium effort, major robustness improvement for planar or near-planar scenes (architectural, aerial).

---

## Part A: Missing Functionality vs. State-of-the-Art

### A1. Learned Feature Extractors (SuperPoint, ALIKED, DISK, DeDoDe)

- **Why it matters:** SuperPoint + LightGlue combinations consistently outperform classical features on benchmarks (HPatches, MegaDepth, ScanNet). For challenging reconstruction scenarios (indoor, low-texture, varying illumination), learned features can double the number of registered images. ALIKED (2023, CVPR) provides real-time performance competitive with SuperPoint. DeDoDe v2 (2024) provides state-of-the-art descriptor quality.
- **State-of-the-art references:** SuperPoint (DeTone et al., 2018); ALIKED (Zhao et al., 2023, CVPR); DeDoDe v2 (Edstedt et al., 2024)
- **Complexity:** Medium
- **Priority:** High

### A2. Learned Feature Matchers (LightGlue, LoFTR, MASt3R)

- **Why it matters:** LightGlue (Lindenberger et al., 2023) achieves 2–3x more correct matches than ratio-test matching on wide-baseline pairs. LoFTR enables detector-free matching for textureless regions. MASt3R (Leroy et al., 2024) directly predicts 3D point maps.
- **State-of-the-art references:** LightGlue (2023, ICCV); LoFTR (Sun et al., 2021, CVPR); MASt3R (Leroy et al., 2024, ECCV)
- **Complexity:** Medium-High
- **Priority:** High

### A3. Learned Monocular Depth Priors (DepthAnything V2, Metric3D, MoGe)

- **What is missing:** Dense depth estimation uses only multi-view photometric matching (NCC/WZNCC). No monocular depth priors exist for textureless or reflective regions.
- **Why it matters:** DepthAnything V2 (Yang et al., 2024) provides robust relative depth as initialization or regularization for PatchMatch. The existing `PatchMatchCUDA` already has a `lowDepths` prior mechanism (blends depth-prior cost in textureless regions) — monocular depth would be a vastly better prior than sparse point interpolation.
- **State-of-the-art references:** DepthAnything V2 (2024); Metric3D v2 (Hu et al., 2024); MoGe (Wang et al., 2024)
- **Integration point:** Feed as `lowResDepthMap` in `DepthEstimator` or `lowDepths` in `PatchMatchCUDA.inl`. Align scale using sparse SFM points. The existing `ViewData::depthMap` field in `DepthData` can store the prior.
- **Complexity:** Medium
- **Priority:** High

### A4. Fisheye/Omnidirectional Camera Models

- **Why it matters:** Action cameras (GoPro), drones, and robotic platforms use fisheye lenses (FOV >120 degrees). Brown-Conrady diverges badly beyond ~100 degrees. COLMAP added fisheye support years ago.
- **State-of-the-art references:** Kannala-Brandt (2006, TPAMI); Double Sphere (Usenko et al., 2018, 3DV)
- **Complexity:** Medium
- **Priority:** High

### A5. Rolling Shutter Compensation

- **What is missing:** All camera models assume global shutter. No compensation for rolling shutter readout.
- **Integration point:** Extend `Pose3D` with velocity/angular velocity. Modify BA cost functions for per-scanline pose interpolation.
- **Complexity:** High
- **Priority:** Medium

### A6. IMU Preintegration and Visual-Inertial Fusion

- **What is missing:** GPS is handled post-hoc via `AlignToGPS()`. No tight IMU integration, no preintegration factors in BA.
- **Why it matters:** IMU constrains scale, provides gravity direction, enables robust tracking during fast motion.
- **State-of-the-art references:** Forster et al. (2017, TRO); ORB-SLAM3 (Campos et al., 2021)
- **Complexity:** High
- **Priority:** Medium

### A7. LiDAR-Camera Fusion

- **What is missing:** No ability to incorporate LiDAR point clouds as depth constraints.
- **Why it matters:** Many platforms (drones, autonomous vehicles) provide sparse but metric depth from LiDAR.
- **Integration point:** Use LiDAR points as prior in `PatchMatchCUDA`'s existing `lowDepths` mechanism.
- **Complexity:** Medium
- **Priority:** Medium

### A8. Neural Surface Reconstruction (3DGS, NeuS)

- **What is missing:** No 3D Gaussian Splatting or neural surface reconstruction integration.
- **Why it matters:** 3DGS (Kerbl et al., 2023) achieves real-time rendering quality superior to mesh-based approaches for novel view synthesis.
- **Complexity:** High
- **Priority:** Medium

### A9. Multi-Band Blending for Texturing

- **What is missing:** `SceneTexture.cpp` uses global seam leveling + local Poisson blending. No Burt-Adelson Laplacian pyramid blending (the gold standard for compositing).
- **Why it matters:** Multi-band blending handles both low-frequency (exposure) and high-frequency (detail) discontinuities better than Poisson. Used by all major photogrammetry tools.
- **State-of-the-art references:** Waechter et al. (2014, ECCV) — MVS-Texturing
- **Integration point:** Replace or augment `LocalSeamBlending` in `SceneTexture.cpp`.
- **Complexity:** Medium
- **Priority:** High

### A10. Exposure Compensation for Texturing

- **What is missing:** No per-image exposure/white-balance compensation before texture mapping.
- **Why it matters:** Outdoor datasets have significant exposure variation causing visible brightness discontinuities at texture patch seams.
- **State-of-the-art references:** Waechter et al. (2014, ECCV)
- **Integration point:** Estimate per-image affine color transform from overlapping faces. Apply before atlas generation in `SceneTexture.cpp`.
- **Complexity:** Low-Medium
- **Priority:** High

### A11. Semantic Segmentation-Aware Reconstruction

- **What is missing:** No semantic understanding. Transient objects (people, cars), sky, and reflective surfaces are not masked.
- **Why it matters:** Transient objects corrupt camera poses and depth maps. The existing `BitMatrix` mask in `DepthData` and `nIgnoreMaskLabel` in `SceneTexture.cpp` already support pixel masks — a segmentation model can feed directly into these mechanisms.
- **State-of-the-art references:** Segment Anything (Kirillov et al., 2023)
- **Complexity:** Medium
- **Priority:** Medium

### A12. Uncertainty/Confidence Propagation

- **What is missing:** No systematic uncertainty propagation through the pipeline. The BA Hessian (inverse covariance) is not exposed.
- **Why it matters:** Downstream consumers (inspection, QA, simulation) need uncertainty estimates. Mesh refinement could weight vertex updates by confidence.
- **Complexity:** Medium
- **Priority:** Medium

### A13. Distributed/Out-of-Core Processing

- **What is missing:** No multi-machine distributed processing. `DMapCache` handles depth map disk caching but the mesh pipeline loads everything into RAM.
- **Complexity:** High
- **Priority:** Low

### A14. Ground-Truth Comparison and Evaluation Tools

- **What is missing:** `SceneQuality.cpp` only computes render-based SSIM/PSNR. No ATE/RPE metrics for poses, no Chamfer distance/F-score for meshes.
- **Why it matters:** Essential for benchmarking against ETH3D, Tanks & Temples, and DTU datasets.
- **Complexity:** Low-Medium
- **Priority:** Medium

### A15. Progressive Meshes / LOD for Meshes

- **What is missing:** `TOctreeLOD` exists for point clouds but no mesh LOD system exists.
- **Why it matters:** Large meshes (50M+ faces) need LOD for interactive rendering in the Viewer and for streaming to web viewers.
- **Complexity:** Medium-High
- **Priority:** Low

---

## Part B: Improvements to Existing Components

### B4. Geometric Verification

1. **Gravity-Aware Essential Matrix** (Priority: Medium | Complexity: Medium)
   - **What:** When gravity direction is known (from IMU or GPS), use a 3-point gravity-aligned solver instead of the 5-point algorithm.
   - **Why:** Dramatically improves RANSAC efficiency and robustness when gravity is available.
   - **Risk:** Medium — requires IMU/gravity pipeline integration.

### B16. Dense Depth Estimation (`libs/MVS/DepthMap.h`, `SceneDensify.cpp`)

**Current Implementation:** CPU PatchMatch with NCC/WZNCC, zigzag scan. GPU AMHMVS (red-black, multi-hypothesis). SGM alternative.

1. **Plane-Prior PatchMatch Initialization** (Priority: High | Complexity: Medium)
   - **What:** Initialize depth map planes from RANSAC-detected planes in the sparse SFM point cloud before PatchMatch iterations.
   - **Why:** Addresses slow convergence in planar regions. Architectural scenes (floors, walls, ceilings) benefit greatly.
   - **Reference:** Xu & Tao (2019, CVPR) — Planar Prior Assisted PatchMatch.
   - **Risk:** Medium.

2. **SGM Depth-Map Refinement and Speed** (Priority: Medium | Complexity: Medium)
   - **What:** Seed a few PatchMatch iterations (with per-pixel view selection and geometric consistency against the neighbors' depth-maps) from the multi-view SGM depth and normals (`--fusion-mode -2`); port the cost, aggregation and refinement to CUDA.
   - **Why:** SGM's precision is close to PatchMatch's but its recall is lower and the gap widens with the number of views (F-score 0.372/0.259/0.503 vs PatchMatch's 0.40/0.27/0.61 on Herz-Jesu-P8/fountain-P11/Herz-Jesu-P25); it is CPU-only and already faster than PatchMatch there. Per-pixel view selection inside SGM itself was measured and rejected (design record §6).
   - **Risk:** Low — the SGM mode is opt-in.

3. **Confidence-Guided Iteration Count** (Priority: Medium | Complexity: Low)
   - **What:** Allocate more PatchMatch iterations to low-confidence pixels instead of uniform counts for all pixels.
   - **Why:** Uniform iteration wastes compute on well-converged pixels and under-invests in difficult regions.
   - **Risk:** Low.

4. **Adaptive Depth Consistency Threshold** (Priority: Medium | Complexity: Low)
   - **What:** Make `fDepthDiffThreshold` relative: `max(threshold, depth × 0.01)`.
   - **Why:** Absolute depth threshold is too strict at close range and too loose at long range.
   - **Risk:** Minimal.

### B17. Depth Fusion

**Current Implementation:** Three modes: Merge, Fuse, DenseFuse. Depth diff, normal diff, min-views thresholds.

1. **TSDF-Based Fusion** (Priority: Medium | Complexity: High)
   - **What:** Add volumetric Truncated Signed Distance Function (TSDF) integration as an alternative fusion mode.
   - **Why:** TSDF naturally handles multi-view consistency, fills gaps in depth maps, and produces a watertight surface directly without a separate mesh reconstruction step.
   - **Reference:** Curless & Levoy (1996).
   - **Risk:** High complexity; significant memory footprint for large scenes.

2. **Relative Depth Consistency** (Priority: Medium | Complexity: Low)
   - **What:** Use relative threshold `max(fDepthDiffThreshold, depth × 0.01)` in the fusion consistency check.
   - **Why:** Same motivation as B16.4 — absolute threshold inappropriate across depth ranges.
   - **Risk:** Minimal.

### B18. Mesh Reconstruction (`libs/MVS/SceneReconstruct.cpp`, `Mesh.h`)

**Current Implementation:** CGAL Delaunay tetrahedralization + graph-cut surface. CGAL cleaning.

1. **Screened Poisson Option** (Priority: Medium | Complexity: Medium)
   - **What:** Add Screened Poisson Surface Reconstruction as an alternative to the Delaunay/graph-cut approach.
   - **Why:** Smoother surfaces, better noise handling, and watertight output. Better suited for organic shapes.
   - **Reference:** Kazhdan & Hoppe (2013, TOG).
   - **Risk:** Medium — adds a second reconstruction code path to maintain.

2. **QEM Decimation** (Priority: Medium | Complexity: Medium)
   - **What:** Replace or supplement the current edge-collapse decimation with Quadric Error Metric (QEM) decimation.
   - **Why:** QEM better preserves sharp features (edges, corners) during decimation.
   - **Reference:** Garland & Heckbert (1997, SIGGRAPH).
   - **Risk:** Medium.

### B19. Mesh Refinement (`libs/MVS/SceneRefine.cpp`)

**Current Implementation:** Multi-resolution coarse-to-fine. Image gradient vertex deformation. Laplacian regularization. CPU + CUDA.

1. **Normal-Weighted Gradient Descent** (Priority: Medium | Complexity: Low)
   - **What:** Weight gradient descent step by surface normal confidence.
   - **Why:** Prevents vertices with unreliable normals (e.g., in textureless regions or grazing angles) from moving incorrectly. Improves stability.
   - **Risk:** Low.

2. **Multi-View Photo-Consistency Term** (Priority: Medium | Complexity: Medium)
   - **What:** Add ZNCC/NCC consistency across multiple views as an additional regularization term alongside the existing per-pair photometric error.
   - **Why:** Current scoring is pair-wise. Multi-view consistency as an explicit term improves accuracy on surfaces visible from many cameras.
   - **Risk:** Medium — adds computational cost proportional to number of neighbors.

### B20. Texture Mapping (`libs/MVS/SceneTexture.cpp`)

**Current Implementation:** LBP face-view selection. Skyline atlas packing. Global seam leveling + local Poisson blending. Spatial atlas partitioning.

1. **Per-Image Exposure Compensation** (Priority: High | Complexity: Low)
   - **What:** Estimate per-image affine color transform (gain + bias) from overlapping face regions. Apply before atlas generation.
   - **Why:** The most common and visually obvious artifact in textured photogrammetry models. Low implementation effort, high visual impact.
   - **Reference:** Waechter et al. (2014, ECCV).
   - **Risk:** Low.

2. **Multi-Band Blending** (Priority: High | Complexity: Medium)
   - **What:** Add Laplacian pyramid blending as an alternative to or augmentation of the Poisson local seam leveling.
   - **Why:** Handles both low-frequency (exposure) and high-frequency (detail) discontinuities in a single pass.
   - **Risk:** Medium.

3. **Fix Face Outlier Detection** (Priority: Medium | Complexity: Medium)
   - **What:** Fix the `TEXOPT_FACEOUTLIER` face outlier detection path.
   - **Why:** The code comment explicitly states this is "not working." Fix using MAD/median robust statistics for outlier detection.
   - **Risk:** Medium — requires understanding and fixing existing broken code.

4. **Adaptive Texture Resolution** (Priority: Medium | Complexity: Medium)
   - **What:** Scale UV coordinates by surface-to-camera distance to achieve uniform texel density across the atlas.
   - **Why:** Currently all faces get the same UV resolution regardless of their distance from the camera. Close-up faces are under-sampled; far faces are over-sampled.
   - **Risk:** Medium.

### B21. Atlas Packing (`halfmesh/RectPacking.h`)

**Current Implementation:** Two-tier skyline (min-waste scan for large rects, height-sorted shelves for tiny ones) with 90-degree rotation. 85–95% occupancy.

1. **MaxRects Hybrid for Small Patches** (Priority: Low | Complexity: Medium)
   - **What:** Use the MaxRects algorithm for small texture patches (< 32×32 pixels) where the skyline algorithm wastes space.
   - **Why:** Provides 1–3% better occupancy for certain patch size distributions at the cost of added complexity.
   - **Risk:** Low.

### B22. Point Cloud (`libs/MVS/PointCloud.h`)

**Current Implementation:** Positions, normals, colors, labels, views, weights. nanoflann KD-tree K=16. Octree.

1. **Statistical Outlier Removal** (Priority: Medium | Complexity: Low)
   - **What:** Add a `RemoveOutliers()` method that removes points with mean KNN distance > mean + 2×stddev.
   - **Why:** Isolated noisy points corrupt mesh reconstruction and inflate bounding boxes.
   - **Risk:** Minimal.

2. **Weighted PCA for Normal Estimation** (Priority: Medium | Complexity: Low)
   - **What:** Weight the PCA covariance matrix by `1/distance` for each neighbor.
   - **Why:** Closer neighbors are more reliable for tangent plane estimation. Current unweighted PCA treats all K neighbors equally.
   - **Risk:** Minimal.

### B23. Quality Assessment (`libs/MVS/SceneQuality.cpp`)

**Current Implementation:** Render-based SSIM, PSNR, completeness.

1. **Per-Region Quality Breakdown** (Priority: Medium | Complexity: Low)
   - **What:** Divide each image into a 4×4 grid and compute quality metrics per cell.
   - **Why:** The current single per-image score hides spatially localized quality problems. Grid-based analysis identifies which parts of the model are problematic.
   - **Risk:** Low.

2. **Geometric Quality Metrics** (Priority: Medium | Complexity: Medium)
   - **What:** Add mesh-based quality metrics: smoothness, triangle quality (aspect ratio), normal consistency across adjacent faces, and watertight check.
   - **Why:** Photometric metrics (SSIM, PSNR) do not capture geometric quality. A visually good texture on a geometrically poor mesh gets a high score under the current system.
   - **Risk:** Low.

### B27. Import/Export

**Current Implementation:** 14 interface modules. PLY/OBJ/glTF output.

1. **COLMAP Sparse Model Export** (Priority: Medium | Complexity: Low)
   - **Risk:** Low.

### B28. Code Quality and Testing

1. **Linear `FindPair` Lookup** (Priority: Medium | Complexity: Low)
   - **What:** Add an `unordered_map` index to `Scene::FindPair()` for O(1) lookup.
   - **Risk:** Minimal — straightforward performance fix.

2. **Missing Unit Tests** (Priority: High | Complexity: Medium)
   - **Risk:** None — purely additive.

---

## Top 10 Highest-Impact Improvements

Ranked by impact-to-effort ratio:

| Rank | Suggestion | Ref | Priority | Complexity | Justification |
|------|-----------|-----|----------|------------|---------------|
| 1 | Per-Image Exposure Compensation | B20.1 | High | Low | Low effort, eliminates most visible outdoor artifact |
| 2 | Multi-Band Blending for Texturing | A9/B20.2 | High | Medium | Gold standard compositing, handles both frequency bands |
| 3 | Learned Feature Extractors Integration | A1 | High | Medium | Transformative quality for challenging reconstructions |
| 4 | Fisheye Camera Models | A4 | High | Medium | Unblocks GoPro/drone/robotics use cases entirely |
| 5 | Monocular Depth Priors for MVS | A3 | High | Medium | Significant quality gain in textureless/reflective regions |
| 6 | SGM Depth-Map Refinement and Speed | B16.2 | Medium | Medium | Closes part of the SGM gap to PatchMatch |
| 7 | `FindPair` O(1) Lookup | B28.1 | Medium | Low | Performance improvement, minimal risk |

---

## Summary Statistics

- **Total suggestions:** 43 (15 in Part A + 28 subsections in Part B containing 48 individual items)
- **By priority:** High (13), Medium (25), Low (5)
- **By type:**
  - Algorithm upgrade: 18
  - Performance improvement: 7
  - Robustness improvement: 10
  - Code quality / testing: 4
  - New modality support: 4

---

*Generated by automated codebase analysis — 2026-03-24*
