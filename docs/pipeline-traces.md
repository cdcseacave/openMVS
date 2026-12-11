# OpenMVS Pipeline Traces

This document traces every major data-flow pipeline in the OpenMVS MVS codebase.
All function references are to real code read from the source.

---

## Table of Contents

5. [MVS Dense Reconstruction Pipeline](#5-mvs-dense-reconstruction-pipeline)
6. [MVS Mesh Reconstruction Pipeline](#6-mvs-mesh-reconstruction-pipeline)
7. [MVS Mesh Refinement Pipeline](#7-mvs-mesh-refinement-pipeline)
8. [MVS Texture Mapping Pipeline](#8-mvs-texture-mapping-pipeline)
9. [MVS Quality Assessment](#9-mvs-quality-assessment)
10. [Import/Export Pipelines](#10-importexport-pipelines)

---

## 5. MVS Dense Reconstruction Pipeline

### Entry Point
`MVS::Scene::DenseReconstruction()` — `libs/MVS/SceneDensify.cpp:1908`

Called from: `DensifyPointCloud` app (`apps/DensifyPointCloud/DensifyPointCloud.cpp`)

### A. Mermaid Flow Diagram

```mermaid
graph TD
    A[Scene::DenseReconstruction<br/>SceneDensify.cpp:1908] --> B[Scene::ComputeDepthMaps<br/>SceneDensify.cpp:1985]
    B --> B1{Mesh + no neighbors?}
    B1 -->|yes| B2[SampleMeshWithVisibility]
    B1 -->|no| B3
    B2 --> B3{Empty scene?}
    B3 -->|yes| B4[EstimateNeighborViewsPointCloud<br/>baseline-based selection]
    B3 -->|no| B5
    B4 --> B5[Load and validate images<br/>OpenMP parallel]
    B5 --> B6[SelectNeighborViews per image<br/>DepthMapsData::SelectViews]
    B6 --> B7{CUDA available?}
    B7 -->|yes| B8[PatchMatchCUDA::Init]
    B7 -->|no| B9[CPU PatchMatch]
    B8 --> B10[Event queue: 2 worker threads]
    B9 --> B10
    B10 --> B11[EVTProcessImage -> InitViews]
    B11 --> B12[EVTEstimateDepthMap<br/>DepthMapsData::EstimateDepthMap]
    B12 --> B13[PatchMatch: random init + propagation<br/>+ sub-pixel refinement]
    B13 --> B14{nEstimationGeometricIters > 0?}
    B14 -->|yes| B15[Geometric iteration:<br/>use neighbor depths to refine]
    B15 --> B16
    B14 -->|no| B16[EVTOptimizeDepthMap<br/>RemoveSmallSegments + GapInterpolation]
    B16 --> B17[Optional: SGM refinement<br/>SemiGlobalMatcher]
    B17 --> B18[EVTSaveDepthMap -> .dmap file]
    B18 --> C{nFusionMode}
    C -->|ABS==1| D[Return depth maps only]
    C -->|FUSE_NOFILTER| E[MergeDepthMaps<br/>simple merge, no consistency]
    C -->|FUSE_FILTER default| F[FuseDepthMaps<br/>multi-view consistency filter]
    C -->|FUSE_DENSEFILTER| G[DenseFuseDepthMaps<br/>denser fusion]
    E --> H[Optional ROI crop]
    F --> H
    G --> H
    H --> I[EstimatePointColors if nEstimateColors==1]
    I --> J[EstimatePointNormals if nEstimateNormals==1]
    J --> K[Optional: delete .dmap files]
    K --> L[scene.pointcloud populated]
```

### B. Step-by-Step Narrative

**Step 1: View Selection**
- Function: `DepthMapsData::SelectViews()` — `libs/MVS/SceneDensify.cpp:150`
- Input: `scene.images`, `scene.pointcloud` for geometric scoring
- Processing: for each reference image, scores candidate neighbor views by viewing angle, scale ratio, and number of shared visible points; filters by `FilterNeighborViews()` (min area 0.1, scale 0.2–2.4, angle 3–45 degrees); keeps up to 12 neighbors
- Output: `DepthData::images[]` — reference image + sorted neighbors

**Step 2: Depth Map Estimation**
- Function: `DepthMapsData::EstimateDepthMap()` — `libs/MVS/SceneDensify.cpp`
- Input: `DepthData` with reference + neighbor images
- Processing:
  - CPU: `DepthEstimator` iterates pixels in zigzag scan order; for each pixel: random depth/normal initialization; propagation from neighbors; NCC/ZNCC photo-consistency score; sub-pixel refinement
  - CUDA: `PatchMatchCUDA` runs GPU-parallel random init + checkerboard propagation
  - `InitDepthMap()`: projects sparse point cloud to initialize depth from SFM points
  - `nEstimationGeometricIters` (default 1): geometry-consistent iteration uses neighbor depth maps to constrain
- Output: `DepthData::depthMap`, `normalMap`, `confMap`
- Config: `OPTDENSE::nResolutionLevel`, `nMinResolution`, `OPTDENSE::nEstimationGeometricIters`
- Parallelism: 2 worker threads via event queue; CUDA GPU when available

**Step 3: Depth Map Filtering**
- `RemoveSmallSegments()`: removes isolated depth regions
- `GapInterpolation()`: fills small holes in depth maps
- `EVTFilterDepthMap`/`EVTAdjustDepthMap`: `AdjustConfidence()` multi-view consistency check — compares each depth to projections from neighbors; marks inconsistent depths

**Step 4: Depth Map Fusion**
- `FuseDepthMaps()` (default): for each pixel, projects through all neighbor depth maps; keeps points visible and consistent in at least 2 views; ZNCC confidence-weighted averaging
- `MergeDepthMaps()`: simpler merge without cross-view consistency
- `DenseFuseDepthMaps()`: denser variant
- Output: `scene.pointcloud` with positions, optional colors/normals, and `pointViews` (which images see each point)

### C. Data Flow

| Stage | Input | Output | Parallelism |
|-------|-------|--------|-------------|
| View Selection | Pointcloud + cameras | DepthData view lists | OpenMP |
| InitViews | DepthData | Warped neighbor images at ref scale | Single thread |
| Depth Estimation | Warped images | DepthMap + NormalMap + ConfMap | CUDA GPU or 2 CPU threads |
| Geometric Refine | Depth maps from neighbors | Improved depth maps | Same threads |
| Fusion | All depth maps | Dense point cloud | Single thread |

---

## 6. MVS Mesh Reconstruction Pipeline

### Entry Point
`MVS::Scene::ReconstructMesh()` — `libs/MVS/SceneReconstruct.cpp:773`

Called from: `ReconstructMesh` app (`apps/ReconstructMesh/ReconstructMesh.cpp`)

### A. Mermaid Flow Diagram

```mermaid
graph TD
    A[Scene::ReconstructMesh<br/>SceneReconstruct.cpp:773] --> B[CGAL spatial_sort points]
    B --> C[Insert points into Delaunay<br/>3D tetrahedralization]
    C --> C1{distInsert > 0?}
    C1 -->|yes| C2[Check nearest vertex distance<br/>skip if too close in any view]
    C1 -->|no| C3[Insert all]
    C2 --> D
    C3 --> D[Init cell weights, hull facets, camera cells]
    D --> E[For each point-camera ray:<br/>trace through tetrahedra]
    E --> E1[Add alpha_vis to directed edge weights<br/>free-space support]
    E1 --> F{bUseFreeSpaceSupport?}
    F -->|yes| G[Score edges: t-edge camera->hull kInf<br/>n-edge data terms kf/kRel/kAbs/kOutl]
    F -->|no| H[Score edges quality only]
    G --> I[CGAL min-cut graph-cut<br/>source=free-space, sink=matter]
    H --> I
    I --> J[Extract surface from cut facets]
    J --> K[Fix non-manifold: nItersFixNonManifold passes]
    K --> L[Mesh::Clean: CGAL decimation<br/>spurious removal, hole closing, smoothing]
    L --> M[scene.mesh populated]
```

### B. Step-by-Step Narrative

**Step 1: Delaunay Tetrahedralization**
- Uses CGAL `Delaunay_triangulation_3` with spatial sort for cache-friendly insertion
- `distInsert` (default 2 pixels): point skipped if it projects within this distance of an already-inserted point in any of its views — avoids redundant tetrahedra
- Stores per-vertex view information (`InsertViews()`)
- `kSigma` (2): controls sigma for Gaussian weighting of edge distances

**Step 2: Free-Space Graph Scoring**
- For each point-camera ray, marches through tetrahedra using CGAL `locate()` chain
- Adds `alpha_vis` (visibility confidence) to directed edges separating free-space cells from matter cells
- Camera cells linked to source with weight `kInf`; hull facets represent surface candidates
- Edge weights: `kf` (quality), `kRel`/`kAbs` (relative/absolute outlier penalties), `kQual` (quality score)

**Step 3: Graph-Cut**
- CGAL `Alpha_shape` min-cut solver separates free-space (source) from matter (sink) tetrahedra
- Cut facets form the extracted surface triangles
- `nItersFixNonManifold` (4): iterative passes to fix non-manifold vertices/edges

**Step 4: Mesh Cleaning**
- `Mesh::Clean()` — `libs/MVS/Mesh.cpp`
- CGAL-based: decimation (fDecimate), spurious component removal (fSpurious), spike removal (bRemoveSpikes), hole closing (nCloseHoles), Laplacian smoothing (nSmoothMesh), edge-length enforcement (fEdgeLength)

---

## 7. MVS Mesh Refinement Pipeline

### Entry Point
`MVS::Scene::RefineMesh()` — `libs/MVS/SceneRefine.cpp:1285`
`MVS::Scene::RefineMeshCUDA()` — `libs/MVS/SceneRefineCUDA.cpp` (CUDA build only)

Called from: `RefineMesh` app (`apps/RefineMesh/RefineMesh.cpp`)

### A. Mermaid Flow Diagram

```mermaid
graph TD
    A[Scene::RefineMesh<br/>SceneRefine.cpp:1285] --> B[MeshRefine constructor<br/>load images, compute neighbors]
    B --> C[Multi-scale loop: nScales coarse-to-fine]
    C --> D[refine.InitImages at scale = fScaleStep^nScales-i-1]
    D --> E[ListVertexFacesPre: adjacency structures]
    E --> F[SubdivideMesh<br/>nMaxFaceArea, fDecimateMesh, nCloseHoles, nEnsureEdgeSize]
    F --> G[ListVertexFacesPost: normals]
    G --> H{Solver}
    H -->|fGradientStep>0| I[Gradient descent: 75 iterations]
    H -->|MESHOPT_CERES| J[Ceres GradientProblemSolver]
    I --> I1[ScoreMesh: photo-consistency cost<br/>+ regularization]
    I1 --> I2[Apply gradient step to vertices]
    I2 --> I3{bAdaptMesh & iter >= iterStart}
    I3 -->|yes| I4[Remove planar vertices<br/>small gradient + near center of patch]
    I3 -->|no| I5
    I4 --> I5{iter < iters?}
    I5 -->|yes| I1
    I5 -->|no| C
    J --> C
    C --> K{More scales?}
    K -->|yes, finer| D
    K -->|no| L[Final mesh in scene.mesh]
```

### B. Step-by-Step Narrative

**Multi-resolution structure**
- `nScales` (3) coarse-to-fine levels; scale factor `fScaleStep` (0.5) per level
- Coarsest scale: images at `fScaleStep^(nScales-1)` resolution; allows large moves
- Finest scale: full resolution; fine detail recovery

**Subdivision (`SubdivideMesh()`)**
- `nMaxFaceArea`: subdivides faces larger than threshold
- `fDecimateMesh`: decimates at first scale only
- `nCloseHoles`: closes open boundaries
- `nEnsureEdgeSize`: ensures edges within min/max length bounds

**Photo-consistency scoring (`ScoreMesh()`)**
- Projects each face into all views that can see it (based on normal)
- Computes ZNCC (zero-normalized cross-correlation) photometric error between rendered patches
- Regularization term weighted by `fRegularityWeight`: penalizes deviation from smooth surface
- `fRatioRigidityElasticity`: ratio between rigid and elastic deformation energy (high in early iters, 1.0 near end)
- `nAlternatePair`: alternate between using one or both views per pair

**Vertex update**
- `grad * gstep` applied to each vertex position; `gstep = 0.4` (or from `fGradientStep`)
- `fThPlanarVertex`: removes nearly-planar low-gradient vertices after `iterStart` = 40% of total iters

**CUDA variant (`RefineMeshCUDA`)**
- Same algorithm but GPU-parallelized projection and gradient computation
- Requires `_USE_CUDA` compile flag

---

## 8. MVS Texture Mapping Pipeline

### Entry Point
`MVS::Scene::TextureMesh()` — `libs/MVS/SceneTexture.cpp:2405`

Called from: `TextureMesh` app (`apps/TextureMesh/TextureMesh.cpp`)

### A. Mermaid Flow Diagram

```mermaid
graph TD
    A[Scene::TextureMesh<br/>SceneTexture.cpp:2405] --> B[MeshTexture constructor<br/>scale images to nResolutionLevel]
    B --> C[texture.FaceViewSelection<br/>SceneTexture.cpp]
    C --> C1[For each face: project to all images<br/>compute blending weight angle+resolution]
    C1 --> C2[MRF/graph optimization: assign best view per face]
    C2 --> C3[Spatial patch grouping:<br/>connected faces with same view = patch]
    C3 --> C4[Optional: virtual faces from minCommonCameras]
    C4 --> D[texture.GenerateTexture]
    D --> D1[AtlasPacker: skyline bin-packing<br/>optional rotation for better fit]
    D1 --> D2[Rasterize face UVs into atlas]
    D2 --> D3{bGlobalSeamLeveling?}
    D3 -->|yes| D4[Global seam leveling:<br/>solve linear system for mean color correction]
    D3 -->|no| D5
    D4 --> D5{bLocalSeamLeveling?}
    D5 -->|yes| D6[Local seam leveling:<br/>Poisson blending along patch boundaries]
    D5 -->|no| D7
    D6 --> D7[Optional: fSharpnessWeight unsharp mask]
    D7 --> D8[mesh.texturesDiffuse filled<br/>mesh.faceTexcoords set]
```

### B. Step-by-Step Narrative

**Step 1: Face-View Selection**
- `MeshTexture::FaceViewSelection()` — `libs/MVS/SceneTexture.cpp`
- Each face scored per visible image by: viewing angle (normal vs camera direction), resolution (projected face area vs image resolution)
- `fOutlierThreshold`: removes faces with insufficient image coverage
- `fRatioDataSmoothness` (0.3): MRF smoothness vs data weight for spatially coherent view assignment
- `nIgnoreMaskLabel`: excludes masked regions (lens distortion mask or user-specified label)
- Output: `texturePatches` — groups of faces sharing a view assignment

**Step 2: Atlas Packing**
- `AtlasPacker` — `libs/MVS/AtlasPacker.cpp`
- Skyline bin-packing algorithm with optional 90-degree rotation for better area utilization
- `nTextureSizeMultiple`: forces atlas dimensions to multiple of this value
- `maxTextureSize`: splits into multiple atlases if needed
- Output: UV coordinates `mesh.faceTexcoords[]`, atlas size

**Step 3: Global Seam Leveling**
- Solves linear system to equalize mean intensity across patches at seam boundaries
- Applies per-patch gain/bias correction to minimize visible color discontinuities
- `bGlobalSeamLeveling = true` by default

**Step 4: Local Seam Blending**
- Poisson blending along patch boundary strips
- `bLocalSeamLeveling = true` by default
- Produces smooth gradient transitions at atlas seams

**Step 5: Sharpness Enhancement**
- `fSharpnessWeight` (0.5): unsharp masking applied to final texture atlas
- `colEmpty`: fill color for untextured regions (default orange RGB 255,127,39)

---

## 9. MVS Quality Assessment

### Entry Point
`MVS::Scene::ComputeReconstructionQuality()` — `libs/MVS/SceneQuality.cpp:51`

### A. Mermaid Flow Diagram

```mermaid
graph TD
    A[ComputeReconstructionQuality<br/>SceneQuality.cpp:51] --> B{mesh.HasTexture and images?}
    B -->|no| C[Return empty quality]
    B -->|yes| D[For each calibrated image]
    D --> E[Render textured mesh from camera viewpoint<br/>rasterize mesh.faceTexcoords to off-screen buffer]
    E --> F[Load original photograph]
    F --> G[Compute completeness:<br/>fraction of pixels covered by mesh]
    G --> H[Compute SSIM in covered region]
    H --> I[Compute PSNR in covered region]
    I --> J[ImageScore: completeness * SSIM]
    J --> K[Aggregate: mean completeness, SSIM, PSNR]
    K --> L[Return ReconstructionQuality:<br/>score = 100 * completeness * SSIM]
```

### B. Scoring

- `completeness`: fraction of image pixels where mesh projects (0–1)
- `ssim`: SSIM of rendered vs original in covered region (0–1)
- `psnr`: PSNR in dB (diagnostic)
- `score()`: `100 * completeness * ssim` (composite 0–100)
- `nMaxResolution`: downscale images before comparison (0 = full resolution)

---

## 10. Import/Export Pipelines

### 10.1 COLMAP Import/Export

**App**: `InterfaceCOLMAP` — `apps/InterfaceCOLMAP/InterfaceCOLMAP.cpp`

**Import direction** (COLMAP -> OpenMVS):
1. `ImportScene()` (line 722): reads `sparse/cameras.{txt,bin}` → `Interface::Platform/Camera` (PINHOLE model; pixel center shift -0.5)
2. Reads `sparse/images.{txt,bin}` → `Interface::Image` with `platformID`, `cameraID`, `poseID`, quaternion+translation pose
3. Reads `sparse/points3D.{txt,bin}` → `Interface::Vertex` (3D points with track observations)
4. Optionally reads `stereo/fusion.cfg` → dense depth map paths
5. Writes `.mvs` via `MVS::Scene::Save()`

**Export direction** (OpenMVS -> COLMAP):
1. `ExportScene()` (line 1007): writes `sparse/cameras.{txt,bin}` (PINHOLE model; adds +0.5 pixel center)
2. Writes `sparse/images.{txt,bin}` (world-to-camera R, t)
3. Writes `sparse/points3D.{txt,bin}` with track observations
4. Optional: writes dense stereo configuration files

**Key conventions**:
- COLMAP pixel center at (0.5, 0.5); OpenMVS at (0, 0) → `cx -= 0.5`, `cy -= 0.5` on import
- Normalized intrinsics: optional `bNormalizeIntrinsics` flag
- Binary vs text: auto-detected on import; configurable on export

### 10.2 OpenMVG Import

**App**: `InterfaceOpenMVG` — `apps/InterfaceOpenMVG/InterfaceOpenMVG.cpp`

1. `ImportScene()` (line 106): reads OpenMVG SfM_Data binary format (`sfm_data.bin`)
2. Converts `Views` → `Interface::Image`, `Intrinsics` → `Interface::Platform::Camera`, `Extrinsics` → poses
3. Converts `Structure` (3D landmarks) → `Interface::Vertex` with track observations
4. Writes `.mvs` via `MVS::Interface` serialization

### 10.3 Metashape Import

**App**: `InterfaceMetashape` — `apps/InterfaceMetashape/InterfaceMetashape.cpp`

1. Reads Metashape XML project file (`.xml`)
2. Parses `<chunk>/<sensors>` → camera intrinsics; `<cameras>` → image poses; `<markers>` → optional GCPs; `<point_cloud>` or `<dense_cloud>` → 3D points
3. Converts coordinate system if reference frame specified
4. Writes `.mvs` via `MVS::Scene::Save()`

### 10.4 MVSNet Import

**App**: `InterfaceMVSNet` — `apps/InterfaceMVSNet/InterfaceMVSNet.cpp`

1. Reads MVSNet camera parameter files (`*.txt`) and image list
2. Constructs `MVS::Scene` with camera intrinsics and poses
3. Optional: reads per-image depth maps (`.pfm` format) into `DepthData`
4. Writes `.mvs` via `scene.Save()` (line 699)

### 10.5 Polycam Import

**App**: `InterfacePolycam` — `apps/InterfacePolycam/InterfacePolycam.cpp`

1. Reads Polycam export directory (JSON metadata + images)
2. Parses per-frame JSON camera parameters (intrinsics + ARKit poses)
3. Constructs `MVS::Scene` with one platform per session
4. Writes `.mvs` via `scene.Save()` (line 357)

## Key Data Structures

### MVS::Scene (`libs/MVS/Scene.h`)
```
platforms: PlatformArr      — camera rigs with mounted cameras and pose trajectories
images: ImageArr            — per-image: camera (K, R, C), pixels (lazy), neighbor views
pointcloud: PointCloud      — 3D points with pointViews, normals, colors, octree
mesh: Mesh                  — vertices, faces, normals, UV coords, texture atlases
obb: OBB3f                  — optional region-of-interest bounding box
transform: Matrix4x4        — coordinate system transform
```

### DepthData (`libs/MVS/DepthMap.h`)
```
images: ViewDataArr         — reference + neighbor warped images
depthMap: DepthMap          — per-pixel depth (float)
normalMap: NormalMap        — per-pixel surface normal
confMap: ConfidenceMap      — ZNCC confidence
dMin, dMax: float           — depth range from SFM sparse points
```

---

## Algorithm Algorithm Choices and Feature Flags

| Feature | Flag | Default | Effect |
|---------|------|---------|--------|
| CUDA PatchMatch | `_USE_CUDA` + `desiredDeviceID >= 0` | disabled | GPU depth estimation |
| CUDA Mesh Refine | `_USE_CUDA` | disabled | GPU gradient computation |
| Ceres BA | `_USE_CERES` | enabled | Non-linear optimization |
| OpenMP | `_USE_OPENMP` | enabled | Multi-threaded image loops |
| SGM refinement | `OPTDENSE::nEstimationGeometricIters > 0` | 1 | Geometry-consistent depth |
