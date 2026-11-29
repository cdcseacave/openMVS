# Star-Merge Reconstruction

## Purpose and scope

`Scene::ReconstructStarMerge` is a reconstruction method of its own, next to the hierarchical one, the global solver and the known-poses one. Every image is the centre of a **STAR**: itself and its best matched neighbours (25 at the most). Each STAR is reconstructed on its own, and the local reconstructions are merged by one solve over the image graph instead of being grown into each other. The merged poses are then the initialization of the stages every method shares.

```
Scene::Reconstruct
  ExtractFeatures, MatchPairs      matching (unchanged)
  view-graph filters               triplet scores, contradiction cut (unchanged)
  Scene::ReconstructStarMerge
    1. BuildSceneStars             one STAR per image                                   StarMerge.h
    2. MergeStars
         ReconstructStar           every STAR on its own: the star initializer
                                   around its centre                                    StarMerge.h
         StarMergeGraph::Solve     rotations, scales, translations,
                                   joint refinement, prune                              StarMergeGraph.h
    3. ReconstructFromPoses        structure and bundle adjustment on the merged poses  Scene.cpp
  tail of Scene::Reconstruct       final BA, weak-image filter, resection, GPS alignment
```

The method is opt-in: `ReconstructionConfig::starMergeCfg.enabled`, `CreateStructure --star-merge 1`. Imported poses take the known-poses method before it; `CreateStructure` refuses it together with the global solver, imported poses or the clustering options.

**Relation to GLUEMAP** (Pan, Schönberger, Pollefeys, CVPR 2026; `github.com/colmap/gluemap`), whose structure the method follows:

| Step | GLUEMAP | Here |
|---|---|---|
| STARs | an image and its 25 best neighbours of the retrieval graph, by pair score; the pairs the caps dropped are put back while they join components | the same rule, on the verified pairs of the matching, scored by inliers times coverage |
| A STAR's poses | a feed-forward model (Pi3, VGGT, MapAnything) gives every member a pose in the centre's frame, with a covisibility score | the star initializer: the relative poses of the centre's pairs, scaled against each other on the centre's tracks, two small bundle adjustments; the edge weight is the member's support |
| Tracks of a STAR | from keypoints of the centre image only | the tracks the centre observes |
| Extra matching | none | none |
| Two-way check | 10 degrees of rotation, 30 of baseline direction | the same |
| Rotations | rotation averaging, edges over 5 degrees dropped, solved again | the same |
| Centres and scales | a spanning tree seeds them, then one robust solve of `s (C_member - C_centre) = offset` (Huber 1e-2, 200 iterations) | scale averaging and translation averaging seed them (two linear solves, robustly reweighted), then the same solve |
| After the merge | global bundle adjustment on the STARs' tracks, then SIFT tracks | tracks of the whole scene, bundle adjustment, and the tail every method shares |

## Code

| File | Content |
|---|---|
| `StarMerge.h/.cpp` | the STARs (`BuildStarMembership`, `ScoreScenePairs`, `BuildSceneStars`), `StarMergeConfig`, the local reconstruction of a STAR (`ReconstructStar`) and the method on a matched scene (`MergeStars`) |
| `StarMergeGraph.h/.cpp` | the merge: `StarMergeGraphConfig` and `StarMergeGraph` (edges, rotation, scale and translation stages, joint refinement, prune) |

What the method shares with the others:

| Shared code | Use |
|---|---|
| `StarInitializer::Initialize` | the reconstruction of a STAR: the star a block of the hierarchical method starts from, here with the STAR's centre as its reference view |
| `ReconstructionConfig::MakeStarInitConfig` | the star initializer's configuration as the reconstruction derives it, for a block and for a STAR |
| `BAConfig::maxObservationsPerImage`, `minObservationsForCap` | the observation budget of the bundle adjustments, which a STAR sets to 200 per image, always applied. Its tie-break is drawn from the observation counts of the scene and of the solve, so a solve does not depend on the solves other threads ran before it |
| `Scene::ReconstructFromPoses` | the structure and the bundle adjustments on posed images; `ReconstructKnownPoses` is the import checks followed by it |
| `StarInitConfig::referenceView` | the reference view given instead of chosen (a STAR's centre) |
| `StarInitConfig::evidenceMinAngle` 0 | every inlier of a pair counts as star evidence |
| `WeakImageFilterConfig::maxCorroborationAngle` (`Track.cpp`: `CorroborateImages`) | the two-view corroboration of the weak-image filter |
| `RobustAverageScales` (`GlobalScaleAveraging.h`), `RobustAverage` (`RobustAveraging.h`) | the robust averaging of the scale and translation stages |
| `GlobalRotationEstimator`, `GlobalScaleEstimator`, `GlobalTranslationEstimator` | the three solves of the merge |
| `DisjointSet::GetLargestComponentRoot` | the largest component, in the merge and in the weak-image filter |

## 1. The STARs

`BuildSceneStars` applies the membership rule (`BuildStarMembership`) to the scores of the scene's pairs:

| Step | Rule |
|---|---|
| Score | of a pair: its verified descriptor inliers times the coverage of its track-forming matches (`ScoreScenePairs`) |
| Cap | the neighbours of an image are its `maxNeighbours` (25) best by score, ties to the lower image |
| Repair | the pairs no image kept, best first, are put back, a neighbour to both their images, while they join two components: the kept graph has the components of the whole one |
| STAR | the centre, then its neighbours by image ID ascending; an image without a pair has none |
| Order | STARs by size descending, equal sizes by centre descending: the order the merge accumulates in |

The STARs are built once, from the pairs the scene holds when the reconstruction starts, after the view-graph filters: a pair the contradiction cut removed joins no STAR. A run from images and a run from a saved matched scene build the same STARs.

## 2. The local reconstructions

`ReconstructStar` cuts a STAR out of the matched scene as a scene of its own: its images (features shared with the source, which is not changed) and the pairs between them, the local images by scene ID ascending. The star initializer alone reconstructs it: the neighbours are placed by their relative poses with the centre, scaled against each other and bundle adjusted. No image is added by resection, so a STAR holds the centre and images matched with it, nothing else.

| Setting | Value | Why |
|---|---|---|
| Tracks | the ones the centre observes, built from every pair between the STAR's images | the points the neighbours' poses are measured on. A track of neighbours only says nothing about the centre and costs as much. The pairs between neighbours stay: they complete the centre's tracks, which is what fixes the neighbours' scales against each other |
| Reference view | the centre (`StarInitConfig::referenceView`) | a STAR whose centre cannot carry the star fails and takes no part in the merge |
| Evidence | every inlier of a pair (`evidenceMinAngle` 0) | the ray-angle discount of a block's star refuses the short-baseline neighbours, whose rotations the merge needs |
| Bundle adjustments | 200 observations per image (`kStarObservationsPerImage`) | a STAR is the start of the merge, which the reconstruction's own adjustments refine |

`MergeStars` runs the STARs as tasks of the scene's thread pool, each single-threaded. A reconstructed STAR is reduced at once to its record of the merge (`StarMergeGraph::Star`) and freed, so memory does not grow with the number of STARs. The record holds, per posed image, its pose in the STAR's frame, its support (inlier observations) and its ray angle: the median, over the STAR's points that project inside the centre image (4096 at the most, evenly thinned), of the angle between the image's ray and the centre's. A STAR is unusable when its reconstruction failed, when it did not pose its centre and one more image, or when no point projects inside the centre image.

## 3. The merge

`StarMergeGraph::Solve` works on a graph with one node per image. Every usable STAR adds a directed edge centre -> member per posed member, carrying their relative pose in the STAR's frame and a weight (the member's support over that of the STAR's best supported member).

1. **Two-way check.** An image pair seen from both sides (A's STAR holds B and B's holds A) is dropped when the two views disagree by more than 10 degrees in rotation or 30 degrees in the direction of the baseline.
2. **Rotations.** One relative rotation per image pair (its edge of larger weight), solved by `GlobalRotationEstimator`, unweighted. The edges more than 5 degrees off the solution are dropped and the rotations solved once more.
3. **Scales.** One scale per STAR. An image pair two STARs hold from both sides gives the ratio of their scales; the ratios are averaged by `RobustAverageScales` (sigma: a ratio of 1.05) over their largest component. The scales the inlier ratios connect are known; the edges of an outlier ratio are dropped.
4. **Translations.** Every edge of a STAR of known scale gives the offset of its two centres; the offsets are averaged by `RobustAverage` around `GlobalTranslationEstimator` (sigma: 0.1 of the edge's baseline) over their largest component. The images the inlier offsets connect are placed. Edges under 1 degree of ray angle carry neither scale nor translation evidence.
5. **Joint refinement.** A deterministic walk first gives a scale to the STARs with placed images and places the images the two solves left out. Then one Ceres problem refines every centre and STAR scale over the edges the rotation stage left (residual `offset - s (C_member - C_centre)`, Huber 1e-2 scaled by the edge weight, 200 iterations, one thread).
6. **Prune.** Two STARs are tied when they share at least `pruneSharedCameras` (3) posed registered cameras. The STARs outside the largest component of that tie graph rest on too few cameras: their centres, and their members no other STAR holds, are left unregistered.

Wherever a stage keeps one connected part, it keeps the largest one. Every other image stays unregistered with a recorded reason (`StarMergeGraph::Unregistered`); none gets a default pose.

## 4. Reconstruction from the merged poses and the tail

`MergeStars` gives the merged rotations and centres to the scene's images (intrinsics untouched). A merge that poses fewer than 20% of the images fails the method. `ReconstructFromPoses` then builds the tracks, triangulates them at a permissive bar and runs two bundle adjustments, as for imported poses. The tail of `Scene::Reconstruct` follows as for every method: final bundle adjustment, weak-image filter, resection of the unregistered images, GPS alignment when the images carry it. The frame of the merged poses is the merge's own, so the result is not aligned back to them.

One setting of the tail is the method's (`StarMergeConfig::corroborationAngle`, 5 degrees): the weak-image filter keeps an image that two verified pairs to settled images agree with (`WeakImageFilterConfig::maxCorroborationAngle`). A merged pose can be right while its tracks only have two views, which the filter otherwise reads as no structure. Settled are the images the filter keeps on their own structure. An image kept this way vouches for no other.

## Parameters

| `CreateStructure` option | Field | Default |
|---|---|---|
| `--star-merge` | `starMergeCfg.enabled` | 0 |
| `--star-max-neighbours` | `starMergeCfg.maxNeighbours` | 25 |
| `--star-merge-prune` | `starMergeCfg.merge.prune` | 1 |

The thresholds of the merge are the fields of `StarMergeGraphConfig` (`starMergeCfg.merge`); `starMergeCfg.corroborationAngle` is the tail's. None of them is on the command line.

```bash
CreateStructure images/ -o scene.sfm --dense-matcher roma2 --match-mode 4 --star-merge 1
```

## Invariants

- The STARs come by size descending, equal sizes by centre descending, one per centre (`StarMergeGraph` asserts it). Every stage accumulates over them in that order, so the merge of given local reconstructions is deterministic: the same records give bit-identical poses (ordered maps, single-thread Ceres).
- A local reconstruction never changes the scene it was cut from.
- An image is registered by the merge only with a rotation and a centre.
- Matching on GPU is not bit-reproducible, and the bundle adjustments after the merge carry run-to-run noise: compare final models with tolerances.

## Diagnostics

The log reports the membership (STARs, mean size, images over the cap, pairs put back), how many local reconstructions are usable, and how many images the merge registered and pruned. At debug verbosity it adds the counts of unusable STARs and of unregistered images by reason, and at `-v 2` one line per STAR. The local reconstructions run with their debug lines off, since hundreds of them run in parallel.

## Validation

Twelve captures, matched once from images with RoMa v2 (`--match-mode 4 --dense-matcher roma2`); the hierarchical method and the star merge each reload that matched scene with the same build, 8 threads, on a machine shared with other jobs (times are indicative). Pose F1, the trusted images registered, and the wall and processor time of the reconstruction:

| Capture | Images | Hierarchical: F1, registered | Star merge: F1, registered | Hierarchical: wall, CPU (s) | Star merge: wall, CPU (s) |
|---|---|---|---|---|---|
| b68e320e (interior) | 269 | 0.9984, 269/269 | 0.9987, 269/269 | 454, 921 | 123, 456 |
| 935c0f53 (interior) | 330 | 0.9918, 324/324 | 0.9915, 324/324 | 310, 665 | 84, 268 |
| dd20ce7c (interior) | 597 | 0.9968, 597/597 | 0.9968, 597/597 | 527, 1245 | 202, 620 |
| 1c65aab4 (multi-room) | 517 | 0.9856, 512/517 | 0.9869, 515/517 | 452, 1134 | 296, 853 |
| 5936fac3 (interior) | 468 | 0.9841, 462/466 | 0.9779, 466/466 | 905, 2400 | 197, 668 |
| Truck (TnT) | 251 | 0.9945, 250/250 | 0.9930, 250/250 | 351, 773 | 170, 582 |
| Playground (TnT) | 307 | 0.9648, 307/307 | 0.9616, 307/307 | 394, 882 | 134, 368 |
| 5992d620 (lidar walk) | 223 | 0.9626, 197/199 | 0.9702, 199/199 | 448, 819 | 118, 408 |
| 8d2f4877 (lidar walk) | 225 | 0.9297, 201/201 | 0.9306, 201/201 | 258, 640 | 96, 288 |
| 2678a364 (lidar walk) | 165 | 0.8056, 101/131 | 0.8054, 101/131 | 122, 339 | 69, 202 |
| bf5c10c9 (EXIF focal) | 276 | 0.9609, 271/272 | 0.9630, 272/272 | 247, 593 | 116, 374 |
| 4e5c6f6d (EXIF focal, look-alike places) | 302 | 0.9148, 279/292 | see below, 285/292 | 761, 1890 | 163, 431 |

- The star merge registers as many trusted images as the hierarchical method or more on every capture, at 1.5 to 4.7 times less wall time.
- On Truck, Playground and 5936fac3 its accuracy term is lower by 0.003 to 0.02: the poses come out of the same final bundle adjustment, but on the tracks `ReconstructFromPoses` builds over the whole scene (Truck: 1.22 million tracks of 6.3 views against 1.06 million of 4.3).
- 4e5c6f6d holds a group of about 40 look-alike frames every method misplaces in part: against ARKit the hierarchical method registers 255 right and 30 wrong images, the star merge 254 and 40. Repeats of the star merge on this capture differ by some 15 images of that group, and the pose score's rotation-fitted alignment fails on some of them (F1 0), so the counts are the reading.

On Windows (MSVC, ONNX Runtime 1.23 on an RTX 4070), House, 96 images: matched once with RoMa v2 in 5 minutes, the hierarchical method reloads the matched scene in 1m23s and the star merge in 55 s (the 96 STARs in 2 s; 83 images merged, the other 13 resected by the tail), both with 96/96 images registered, rotations 0.004 degrees apart on average (0.022 at the most). From images with FlexGlue the star merge registers 96/96 in 5m00s.

The synthetic cases (`apps/Tests/TestsSFMStarMerge.cpp`, run by `Tests 1`):

| Case | Result |
|---|---|
| `StarMergeGraphTest`: 36 images, STARs in random similarity frames, planted outliers | rotations within 1e-3 degrees, centres within 1e-4 of the extent, STAR scales within 1e-6; joint refinement from a state 2% off recovers centres within 1e-6; the prune removes exactly a planted pan |
| `StarMergePipelineTest`: 10 images | given STARs: the main group merged, the weakly tied images pruned, bit for bit twice; from the matched pairs: 10/10 registered, rotations within 1 degree |

## Rejected alternatives

Each measured on reloads of one matched scene per capture; F1 is the pose F1 above.

- **The resection inside a STAR** (a STAR reconstructed as a block of the hierarchical method): the same registered images and F1 within 0.001 on b68e320e, dd20ce7c, 5992d620, bf5c10c9 and 2678a364 (0.9833 against 0.9804 on 5936fac3), at 7 to 12 times the processor time of the reconstruction.
- **A closing round of the matching**, which matches every pair inside the STARs that the candidate rounds did not propose: no gain (with it against without: b68e320e 0.9985 against 0.9987, Truck 0.9930 against 0.9926, 935c0f53 0.9923 against 0.9915, dd20ce7c 0.9969 against 0.9968; from images on 5992d620 0.9634 against 0.9708, on 8d2f4877 0.9270 against 0.9307), and the matching of dd20ce7c took 64 minutes with it.
- **The merge without the scale and translation averaging** (a gauge STAR, a walk along the heaviest edges, then the joint refinement, as GLUEMAP seeds it from a spanning tree): equal on six captures, but on 4e5c6f6d it ends with 213 of the 292 trusted images registered against 286; the joint refinement starts at a cost of 14.6 instead of 3.2. The two averaging stages are linear solves that need no start.
- **A graduated sigma in the two averaging stages** (from a wide sigma down to the target): F1 within 0.002 of the plain averaging on seven captures, and on 4e5c6f6d 252 right and 34 wrong images against 246 and 24, for one more function and two more thresholds.
- **The bundle adjustments of a STAR over all its observations**: 6.5 times the time of 200 per image on b68e320e, and the same F1 there and on 4e5c6f6d, bf5c10c9 and 5992d620.
- **All the tracks of a STAR**, not only the centre's: F1 within 0.001 on bf5c10c9, 5992d620 and 8d2f4877, a quarter more time in the local stage.
- **Only the pairs of the centre in a STAR**: three times faster again, but the scales of a STAR's neighbours then disagree across STARs (2024 of 2311 scale equations inliers on b68e320e against 2376 of 2378).
- **No floor on a neighbour's evidence** (`StarInitConfig::ratioInliersFilter` 0 instead of its 0.2): a STAR then poses nearly all its members instead of 55 to 80% of them, for the same F1 within 0.002 on eight captures and a quarter to a half more time in the local stage.
- **40 neighbours per STAR**: equal on three hard captures, but 4e5c6f6d folds (123 wrong images against 40): more neighbours let more look-alike pairs in. 12 neighbours score as 25 on the four hard captures measured.
- **A STAR that keeps the scene's focal** (no focal refinement in its bundle adjustment) on the two captures that start from the EXIF focal: the same result. The lens fit of the view-graph stage has calibrated the camera before any STAR runs (4e5c6f6d: 1229 to 857 px, 847 after the final adjustment), so the STARs share one calibration either way.
- **The corroboration following chains** (an image kept by it vouching for the next): the same images kept where they are right (5992d620, bf5c10c9), 6 more wrong ones on 4e5c6f6d.
- **The gauge of the solves and the main component of the prune tied to one fixed image**: a weakly tied first image would prune everything else.
- **A separate camera projection in the merge for the ray angles**: the block's own cameras are used, so every camera model works.

## Open items

- **The two-view corroboration of the tail.** It keeps 5 right images on 5992d620 and 3 on bf5c10c9 that the weak-image filter otherwise drops, 4 poorly posed ones on 5936fac3 (accuracy term 0.96 with it, 0.97 without) and about 13 wrong ones on 4e5c6f6d (34 wrong against 21 without). `StarMergeConfig::corroborationAngle` 0 turns it off.
- **The prune.** It changed no final result on the twelve captures. On 2678a364 it leaves 46 weakly tied images out of the merge, which the tail then fails to register either way, and the run takes half the processor time.
- **Look-alike places.** Two frames of different places that share a distinctive structure pass the two-view verification; in one STAR they give a consistent local reconstruction and the merge folds the two places together (4e5c6f6d). The prune does not catch a well tied wrong STAR.
- **Accuracy on Truck, Playground and 5936fac3**, a little under the hierarchical method's (see Validation): the tracks of `ReconstructFromPoses` are the place to look.
- **Neighbour cap by score only.** A sequence gets no preference for neighbours close in capture order.
- **Unknown focal without a lens fit.** A STAR refines its own focal like any star; with the lens fit off and a focal far from the truth, the STARs would each calibrate differently. Not measured.
