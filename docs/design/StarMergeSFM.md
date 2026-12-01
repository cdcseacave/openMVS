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
                                   joint refinement                                     StarMergeGraph.h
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
| `StarMergeGraph.h/.cpp` | the merge: `StarMergeGraphConfig` and `StarMergeGraph` (edges, rotation, scale and translation stages, joint refinement) |

What the method shares with the others:

| Shared code | Use |
|---|---|
| `StarInitializer::Initialize` | the reconstruction of a STAR: the star a block of the hierarchical method starts from, here with the STAR's centre as its reference view |
| `ReconstructionConfig::MakeStarInitConfig` | the star initializer's configuration as the reconstruction derives it, for a block and for a STAR |
| `BAConfig::maxObservationsPerImage`, `minObservationsForCap` | the observation budget of the bundle adjustments, which a STAR sets to 200 per image, always applied. Its tie-break is drawn from the observation counts of the scene and of the solve, so a solve does not depend on the solves other threads ran before it |
| `Scene::ReconstructFromPoses` | the structure and the bundle adjustments on posed images; `ReconstructKnownPoses` is the import checks followed by it |
| `StarInitConfig::referenceView` | the reference view given instead of chosen (a STAR's centre) |
| `StarInitConfig::evidenceMinAngle` 0 | every inlier of a pair counts as star evidence |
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
| Intrinsics | a copy of the scene's cameras per STAR, kept as the matching stage calibrated them (`fixIntrinsics`): both adjustments of the star initializer hold them | every STAR measures its poses with the one calibration the scene's own adjustments start from; a STAR of a few views does not improve it (below) |

With `--star-fix-intrinsics 0` the second adjustment of a STAR (25 iterations) refines the focal of its copy, unless `--focal-length` forced one; the copy goes with the STAR. Measured on the fifteen captures that start from the EXIF focal (the others force theirs): F1 within 0.001 of the default on eleven of them and the registered images within two on all; 5ada248e 0.9475 against 0.9589, 4e5c6f6d 0.9448 against 0.9234, 17ac94cc 0.6421 against 0.5447 at the same right and wrong counts, 6DCA1E8E 0.4525 against 0.3156. The focals the STARs refine scatter around their start without approaching the final value (6DCA1E8E: 868 STARs between 766 and 804 px from the 5th to the 95th percentile around the 784.5 px the lens fit gave, 773 after the final adjustment).

`MergeStars` runs the STARs as tasks of the scene's thread pool, each single-threaded. A reconstructed STAR is reduced at once to its record of the merge (`StarMergeGraph::Star`) and freed, so memory does not grow with the number of STARs. The record holds, per posed image, its pose in the STAR's frame, its support (inlier observations) and its ray angle: the median, over the STAR's points that project inside the centre image (4096 at the most, evenly thinned), of the angle between the image's ray and the centre's. A STAR is unusable when its reconstruction failed, when it did not pose its centre and one more image, or when no point projects inside the centre image.

## 3. The merge

`StarMergeGraph::Solve` works on a graph with one node per image. Every usable STAR adds a directed edge centre -> member per posed member, carrying their relative pose in the STAR's frame and a weight (the member's support over that of the STAR's best supported member).

1. **Two-way check.** An image pair seen from both sides (A's STAR holds B and B's holds A) is dropped when the two views disagree by more than 10 degrees in rotation or 30 degrees in the direction of the baseline.
2. **Rotations.** One relative rotation per image pair (its edge of larger weight), solved by `GlobalRotationEstimator`, unweighted. The edges more than 5 degrees off the solution are dropped and the rotations solved once more.
3. **Scales.** One scale per STAR. An image pair two STARs hold from both sides gives the ratio of their scales; the ratios are averaged by `RobustAverageScales` (sigma: a ratio of 1.05) over their largest component. The scales the inlier ratios connect are known; the edges of an outlier ratio are dropped.
4. **Translations.** Every edge of a STAR of known scale gives the offset of its two centres; the offsets are averaged by `RobustAverage` around `GlobalTranslationEstimator` (sigma: 0.1 of the edge's baseline) over their largest component. The images the inlier offsets connect are placed. Edges under 1 degree of ray angle carry neither scale nor translation evidence.
5. **Joint refinement.** A deterministic walk first gives a scale to the STARs with placed images and places the images the two solves left out. Then one Ceres problem refines every centre and STAR scale over the edges the rotation stage left (residual `offset - s (C_member - C_centre)`, Huber 1e-2 scaled by the edge weight, 200 iterations, one thread).

Wherever a stage keeps one connected part, it keeps the largest one. Every other image stays unregistered with a recorded reason (`StarMergeGraph::Unregistered`); none gets a default pose.

## 4. Reconstruction from the merged poses and the tail

`MergeStars` gives the merged rotations and centres to the scene's images (intrinsics untouched). A merge that poses fewer than 20% of the images fails the method. `ReconstructFromPoses` then builds the tracks, triangulates them at a permissive bar and runs two bundle adjustments, as for imported poses. The tail of `Scene::Reconstruct` follows as for every method: final bundle adjustment, weak-image filter, resection of the unregistered images, GPS alignment when the images carry it. The frame of the merged poses is the merge's own, so the result is not aligned back to them.

## Parameters

| `CreateStructure` option | Field | Default |
|---|---|---|
| `--star-merge` | `starMergeCfg.enabled` | 0 |
| `--star-max-neighbours` | `starMergeCfg.maxNeighbours` | 25 |
| `--star-fix-intrinsics` | `starMergeCfg.fixIntrinsics` | 1 |

The thresholds of the merge are the fields of `StarMergeGraphConfig` (`starMergeCfg.merge`). None of them is on the command line.

```bash
CreateStructure images/ -o scene.sfm --dense-matcher roma2 --match-mode 4 --star-merge 1
```

## Invariants

- The STARs come by size descending, equal sizes by centre descending, one per centre (`StarMergeGraph` asserts it). Every stage accumulates over them in that order, so the merge of given local reconstructions is deterministic: the same records give bit-identical poses (ordered maps, single-thread Ceres).
- A local reconstruction never changes the scene it was cut from.
- An image is registered by the merge only with a rotation and a centre.
- Matching on GPU is not bit-reproducible, and the bundle adjustments after the merge carry run-to-run noise: compare final models with tolerances.

## Diagnostics

The log reports the membership (STARs, mean size, images over the cap, pairs put back), how many local reconstructions are usable, and how many images the merge registered. At debug verbosity it adds the counts of unusable STARs and of unregistered images by reason, and at `-v 2` one line per STAR. The local reconstructions run with their debug lines off, since hundreds of them run in parallel.

## Validation

Thirty-three captures, each matched once from images (RoMa v2, `--match-mode 4 --dense-matcher roma2`; the two spherical captures with the default matcher); the hierarchical method and the star merge each reload that matched scene with the same build, 8 threads. The fifteen captures marked EXIF focal start from the focal of the image metadata, the others from the capture's own. Pose F1, the trusted images registered and the processor time of the reconstruction; the machine was shared, so the wall times are left out (alone on the machine the star merge takes 203 s on dd20ce7c, 438 s on 26ccbd51 and 489 s on Eliot407E):

| Capture | Images | Hierarchical: F1, registered | Star merge: F1, registered | Hierarchical: CPU (s) | Star merge: CPU (s) |
|---|---|---|---|---|---|
| 5828945d (EXIF focal) | 238 | 0.9765, 225/228 | 0.9786, 224/228 | 1051 | 935 |
| 16d09ada (EXIF focal) | 251 | 0.9934, 240/240 | 0.9937, 240/240 | 578 | 392 |
| bf5c10c9 (EXIF focal) | 276 | 0.9609, 271/272 | 0.9583, 269/272 | 593 | 336 |
| 4f6511ef (EXIF focal) | 282 | 0.9916, 273/273 | 0.9906, 273/273 | 1056 | 498 |
| 4e5c6f6d (look-alike places, EXIF focal) | 302 | 0.9148, 279/292 | 0.9234, 270/292 | 1890 | 775 |
| 6251c9d4 (EXIF focal) | 308 | 0.9890, 299/299 | 0.9900, 299/299 | 857 | 278 |
| 436c0903 (EXIF focal) | 321 | 0.9951, 321/321 | 0.9957, 321/321 | 742 | 303 |
| 28618cde (EXIF focal) | 328 | 0.9982, 327/328 | 0.9864, 322/328 | 578 | 655 |
| f7dbf861 (EXIF focal) | 345 | 0.9975, 343/344 | 0.9990, 344/344 | 520 | 282 |
| 514c1ce6 (EXIF focal) | 364 | 0.9851, 342/342 | 0.9853, 342/342 | 656 | 344 |
| 562a749e (EXIF focal) | 465 | 0.9830, 440/441 | 0.9821, 440/441 | 1287 | 802 |
| 5ada248e (EXIF focal) | 540 | 0.8608, 519/535 | 0.9589, 532/535 | 2363 | 1245 |
| 17ac94cc (EXIF focal) | 554 | 0.6191, 527/529 | 0.5447, 525/529 | 3467 | 639 |
| Eliot407E (EXIF focal) | 844 | 0.9931, 844/844 | 0.9929, 844/844 | 1509 | 1219 |
| 6DCA1E8E (EXIF focal) | 872 | 0.6267, 475/475 | 0.3156, 469/475 | 5689 | 1992 |
| Truck (TnT) | 251 | 0.9945, 250/250 | 0.9930, 250/250 | 773 | 585 |
| alameda | 1734 | 0.9970, 1731/1731 | 0.9974, 1731/1731 | 3604 | 1547 |
| Playground (TnT) | 307 | 0.9648, 307/307 | 0.9616, 307/307 | 882 | 351 |
| 2678a364 (lidar walk) | 165 | 0.8056, 101/131 | 0.8054, 101/131 | 339 | 341 |
| 5992d620 (lidar walk) | 223 | 0.9626, 197/199 | 0.9574, 194/199 | 819 | 458 |
| 8d2f4877 (lidar walk) | 225 | 0.9297, 201/201 | 0.9306, 201/201 | 640 | 276 |
| b68e320e (interior) | 269 | 0.9984, 269/269 | 0.9987, 269/269 | 921 | 455 |
| 1ea1bc0e | 375 | 0.9860, 367/367 | 0.9854, 367/367 | 906 | 360 |
| 5936fac3 (interior) | 468 | 0.9841, 462/466 | 0.9811, 464/466 | 2400 | 825 |
| dd20ce7c (interior) | 597 | 0.9968, 597/597 | 0.9968, 597/597 | 1245 | 628 |
| 26ccbd51 | 730 | 0.9764, 721/723 | 0.9707, 712/723 | 2973 | 1671 |
| Palace | 509 | 0.8197, 497/504 | 0.7920, 488/504 | 2110 | 1912 |
| Outdoor_004 (spherical) | 824 | 0.8008, 824/824 | 0.8049, 824/824 | 1400 | 1009 |
| Indoor_044 (spherical) | 1087 | 0.7165, 1087/1087 | 0.7189, 1087/1087 | 1439 | 1415 |
| 935c0f53 (interior) | 330 | 0.9918, 324/324 | 0.9915, 324/324 | 665 | 266 |
| 6685ec71 | 492 | 0.9970, 492/492 | 0.9971, 492/492 | 931 | 480 |
| 5e65b613 | 571 | 0.9874, 571/571 | 0.9878, 571/571 | 1138 | 531 |
| 1c65aab4 (multi-room) | 517 | 0.9856, 512/517 | 0.9869, 515/517 | 1134 | 786 |

- Over the 33 captures the mean F1 is 0.9327 for the hierarchical method and 0.9228 for the star merge (0.9423 and 0.9418 without 6DCA1E8E), with 15235 and 15208 of the 15323 trusted images registered, at 1.9 times less processor time for the star merge (47155 s against 24591 s; per capture from 0.88 on 28618cde to 5.4 on 17ac94cc).
- The F1 of the two methods is within 0.005 on 25 captures and the registered trusted images within 3 on 27. The star merge is ahead on 5ada248e (0.9589 against 0.8608, 13 more images) and 4e5c6f6d, and behind on 6DCA1E8E, 17ac94cc (0.5447 against 0.6191), Palace (0.7920 against 0.8197, 9 fewer images), 26ccbd51 (9 fewer images) and 28618cde (5 fewer images).
- 6DCA1E8E is the one capture the star merge gets wrong (see Open items): against the capture's two GLUEMAP references (which disagree with each other) it registers 91 right and 494 wrong images, and 228 and 357, where the hierarchical method registers 465 and 111, and 522 and 54.
- 4e5c6f6d holds a group of about 40 look-alike frames: against ARKit the hierarchical method registers 255 right and 30 wrong images, the star merge 272 and 3, leaving 9 more trusted images unregistered.
- On Truck, Playground and 5936fac3 the accuracy term of the star merge is lower by 0.002 to 0.003: the poses come out of the same final bundle adjustment, but on the tracks `ReconstructFromPoses` builds over the whole scene (Truck: 1.22 million tracks of 6.3 views against 1.06 million of 4.3).
- The runs repeat: two more runs of the star merge (focal refined in the STARs) on six captures give the registered, right and wrong counts within one image and F1 within 0.0003.

On Windows (MSVC, ONNX Runtime 1.23 on an RTX 4070), House, 96 images: matched once with RoMa v2 in 5 minutes, the hierarchical method reloads the matched scene in 1m23s and the star merge in 55 s (the 96 STARs in 2 s; 83 images merged, the other 13 resected by the tail), both with 96/96 images registered, rotations 0.004 degrees apart on average (0.022 at the most). From images with FlexGlue the star merge registers 96/96 in 5m00s.

The synthetic cases (`apps/Tests/TestsSFMStarMerge.cpp`, run by `Tests 1`):

| Case | Result |
|---|---|
| `StarMergeGraphTest`: 36 images, STARs in random similarity frames, planted outliers | rotations within 1e-3 degrees, centres within 1e-4 of the extent, STAR scales within 1e-6; joint refinement from a state 2% off recovers centres within 1e-6 |
| `StarMergePipelineTest`: 8 images | a STAR starts at its centre and fails when the centre cannot carry it; the scene's STARs merged to the true poses, bit for bit twice; from the matched pairs: 8/8 registered, rotations within 1 degree |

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
- **A prune of the weakly tied STARs** after the joint refinement (two STARs tied when they share 3 posed registered cameras; the STARs outside the largest component of the ties unregister their centre and the cameras they alone hold): it acts on 10 of the 33 captures (300 images: 179 on 514c1ce6, 46 on 2678a364, 41 on alameda, 19 on Palace). With it the 33 captures end with 15195 trusted images registered against 15211, 12827 right and 709 wrong against 12840 and 719, and a mean F1 of 0.9296 against 0.9303: it removes 2 wrong images on 5828945d and 8 on Palace, and costs 12 right ones on 4e5c6f6d and 1 on 5e65b613, at the same processor time in total.
- **A joint adjustment of all the STARs** before the merge (one bundle adjustment over every STAR's poses and points, the STARs tied only by the intrinsics they share, each centre held fixed): 0.37 to 6.7 million residuals, 4 to 26 iterations, 7 to 133 s (alameda, alone on the machine: 124 s against 78 s for all its 1733 STARs). Over the 33 captures the mean F1 is the same with it and without, within 0.002 on 29 captures, the final focal within 0.4 px of the one without on every capture, for 18% more processor time. With the wider set of intrinsics (`--refine-intrinsics 2`) the result is the final adjustment's, with or without the joint one: 0.983 against 0.962 on Playground and 0.831 against 0.791 on Palace, but 0.863 against 0.997 on alameda, 0.964 against 0.993 on Truck and 0.911 against 0.957 on 5992d620.
- **The parts the scale and translation averaging leave out, averaged on their own and joined** (the two stages run again over the STARs left out, each part brought to the merged frame by the weighted median scale and offset of the centres it shares with it, before the walk): on 6DCA1E8E the joint refinement then starts at a cost of 8.8 instead of 71 and the result is no better (98 right and 484 wrong images against 165 and 420); 4e5c6f6d ends with 254 right and 22 wrong images against 273 and 3; 28618cde, 5ada248e, 2678a364, 5992d620 and Palace are unchanged.
- **A two-view corroboration in the final weak-image filter** (an image kept, whatever its structure, when two verified pairs to settled images agree with its pose within 5 degrees): it keeps 5 right images on 5992d620 and 3 on bf5c10c9 that the filter otherwise drops, but also 4 poorly posed ones on 5936fac3 and about 13 wrong ones on 4e5c6f6d (34 wrong against 21 without); following chains of such images adds 6 more wrong ones there.
- **The gauge of the solves tied to one fixed image**: a weakly tied first image would leave everything else out.
- **A separate camera projection in the merge for the ray angles**: the block's own cameras are used, so every camera model works.

## Open items

- **Scale along a walk (6DCA1E8E, 872 images).** The scale of a STAR reaches its neighbours only through the baselines of the image pairs two STARs hold from both sides. Where the camera turns on the spot those baselines are too short to measure (frames 213 to 217: the pair 214-216 is 1.01 units long in the STAR of 214 and 0.06 in the STAR of 216), few STARs hold images of both sides, and the equations across the spot are dropped as outliers of the scale or of the translation averaging. The averaging stages then keep one side (632 of 868 STAR scales, 514 of 853 centres) and the walk places the other through single edges; the merged poses come out as rigid pieces of a few hundred frames at scales up to 4.7 times apart, measured against the hierarchical result (1.4 inside the averaged part), and the reconstruction from them cannot bring the pieces to one scale: half of the observations fail the reprojection bar after the first adjustment. The hierarchical method passes such a spot by resection on the points triangulated before it. GLUEMAP shows the same jump on this capture (its reference models are cut at frame 614 for a scale jump at 619).
- **The largest component only at the rotation stage.** Palace: the rotations of 369 of 509 images are solved and the merge registers 365; the tail's resection registers the rest.
- **Look-alike places.** Two frames of different places that share a distinctive structure pass the two-view verification; in one STAR they give a consistent local reconstruction and the merge folds the two places together (4e5c6f6d).
- **Accuracy on Truck, Playground and 5936fac3**, a little under the hierarchical method's (see Validation): the tracks of `ReconstructFromPoses` are the place to look.
- **Neighbour cap by score only.** A sequence gets no preference for neighbours close in capture order.
