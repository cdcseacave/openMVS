## Dense Point-Cloud Reconstruction

The goal of this module is to provide the functionality of obtaining a complete and accurate as possible point-cloud at reasonable speeds. Since the final goal is to obtain a mesh representation, and since there is a module to refine the mesh, the completeness and speed of estimating the dense point-cloud is more important than the accuracy. Therefore, the current implementation is based on the Patch-Match algorithm: *PatchMatch: A Randomized Correspondence Algorithm for Structural Image Editing* C. Barnes et al. 2009.

A second option for estimating the dense point-cloud is a hierarchical Semi-Global Matching algorithm (tSGM) on the CPU, combining *Memory Efficient Semi-Global Matching* H. Hirschmüller et al. 2012 for the cost aggregation with *SURE: Photogrammetric surface reconstruction from imagery* M. Rothermel et al. 2012 for the coarse-to-fine scheme: each image is matched against all its neighbor views at once, with uniform inverse-depth samples in the role of disparity and a weighted zero-mean NCC cost aggregated along 8 paths, to estimate its depth-map directly, and the standard depth-map fusion produces the point-cloud. On the EPFL ground-truth scenes its precision is close to the Patch-Match approach's while its recall is lower and the gap widens with the number of views (F-score 0.373/0.260/0.503 vs 0.40/0.27/0.61 on Herz-Jesu-P8/fountain-P11/Herz-Jesu-P25), and on the CPU it is faster than Patch-Match. The algorithm as implemented, the measurements behind the defaults and the planned improvements are recorded in [design/SemiGlobalMatching.md](https://github.com/cdcseacave/openMVS/blob/master/docs/design/SemiGlobalMatching.md).

### Depth-Map Confidence

Every depth estimate carries a confidence in `[0,1]`, stored in the `.dmap` files next to the depth and used to weight fusion, to order points, and to drive the visibility weights of the mesh step. By default this starts as a photometric score (`1 - NCC`), which answers *"how well does this patch match?"* — a question that is only loosely related to the one that actually matters downstream, *"is this depth correct?"*. A patch on a repetitive facade or in a textureless region can match beautifully and still be wrong.

The optional recalibration replaces that photometric score with a posterior that predicts **whether a depth will survive fusion as an inlier**, combining three sources of evidence per pixel:

- **an intra-map geometric prior** — a local plane is fitted to the depth-map around the pixel, and the pixel is scored by how well its neighbourhood agrees with that plane and by whether the plane's implied normal agrees with the estimated normal. A correct surface is locally coherent in both; a photometric mismatch usually is not;
- **multi-view confirmation** — the pixel is projected into each neighbouring view and compared against that view's own depth estimate, through continuous (rather than pass/fail) agreement weights on depth, forward-backward reprojection, surface normal and the neighbour's own confidence. Every neighbour contributes a fractional vote, so agreement degrades smoothly instead of falling off a threshold;
- **free-space violations** — when a neighbour's own measured depth lies well *behind* our point along the same ray, that neighbour's line of sight passes *through* where we claim a surface is. This is direct negative evidence, and is counted separately from mere occlusion (a neighbour seeing something closer says nothing about our point).

These are combined in a closed form (see [libs/MVS/ConfidenceRefine.h](https://github.com/cdcseacave/openMVS/blob/master/libs/MVS/ConfidenceRefine.h)): a Beta-style posterior mean whose evidence is diluted by the violation count, gated by the total confirmation weight and scaled by the photometric term. Its shape constants are not exposed as options — they are a single operating point calibrated jointly against ground truth, and moving one without re-deriving the others degrades the result.

**Expected accuracy.** Measured against ground-truth depth on 28 scene-levels of BlendedMVS and ETH3D, the recalibration raises the pooled inlier/outlier ROC-AUC from **0.844 to 0.926**, improving every scene-level tested. The practical consequence is on the completeness/contamination trade-off: thresholding confidence to admit at most 1% contaminated points retains **57.9%** of the depths versus **31.5%** with the raw photometric score — close to twice the usable surface at the same error budget.

**Cost and defaults.** When CUDA estimates the depth-maps, the recalibration runs fused into the last geometric-consistency iteration, reading the depth, normal and cost buffers already resident on the device — about 3 ms per depth-map, which is why it is **enabled by default on GPU**. On the CPU there is no such free ride: it costs a separate full-resolution sweep comparable to a fusion pass, so it is **off by default** and enabled explicitly with `--postprocess-dmaps 8`. Recalibrated depth-maps are flagged in the `.dmap` header so a second pass never adjusts an already-adjusted map.

The full design, the ground-truth evaluation behind these numbers, the alternatives that were measured and rejected, and how to continue the work are recorded in [design/DepthMapConfidence.md](https://github.com/cdcseacave/openMVS/blob/master/docs/design/DepthMapConfidence.md).

## Mesh Reconstruction

This module aims at estimating a mesh surface that explains the best the input point-cloud, and to be robust to outliers. The input point-cloud could be dense or sparse, and hence the algorithm used should be able to perform well in both cases. For these reasons, the algorithm currently implemented is based on the paper: *Exploiting Visibility Information in Surface Reconstruction to Preserve Weakly Supported Surfaces* M. Jancosek et al. 2014.

## Mesh Refinement

Rough meshes obtained by the previous module are in general a good enough starting point for a variational refinement step. Such algorithms are relatively fast and able to recover the true surface even in cases when only a coarse input mesh is provided (as in the case of meshes estimated from a sparse point-cloud, or texture-less scenes). The algorithm employed for solving this task is based on the paper: *High Accuracy and Visibility-Consistent Dense Multiview Stereo* HH. Vu et al. 2012.

## Mesh Texturing

In the case of having a perfect mesh reconstruction and ground-truth camera poses, obtaining the texture is relatively a straight-forward step. In reality however both the mesh and the camera poses contain slight variations/errors at best, and hence the mesh texturing module should be able to cope with them. A very good paper describing such an algorithm, implemented in *OpenMVS*, is: *Let There Be Color! - Large-Scale Texturing of 3D Reconstructions* M. Waechter et al. 2014.
