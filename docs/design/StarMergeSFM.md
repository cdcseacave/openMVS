# Star-Merge Reconstruction

## Purpose and scope

`Scene::ReconstructStarMerge` is a reconstruction method of its own, next to the hierarchical one, the global solver and the known-poses one. Every image is the centre of a **STAR**: itself and its best matched neighbours (25 at the most). Each STAR is reconstructed on its own, and the local reconstructions are merged by one solve over the image graph instead of being grown into each other. The merged poses are then the initialization of the stages every method shares.

```
Scene::Reconstruct
  ExtractFeatures, MatchPairs      matching; its closing round matches the pairs inside the STARs
  view-graph filters               triplet scores, contradiction cut (unchanged)
  Scene::ReconstructStarMerge
    1. BuildSceneStars             one STAR per image                                   StarMerge.h
    2. MergeStars
         ReconstructStar           every STAR on its own: the star initializer
                                   around its centre                                    StarMerge.h
         StarMergeGraph::Solve     rotations, then centres and STAR scales
                                   (walk, joint refinement), prune                      StarMergeGraph.h
    3. ReconstructFromPoses        structure and bundle adjustment on the merged poses  Scene.cpp
  tail of Scene::Reconstruct       final BA, weak-image filter, resection, GPS alignment
```

The method is opt-in: `ReconstructionConfig::starMergeCfg.enabled`, `CreateStructure --star-merge 1`. Imported poses take the known-poses method before it; `CreateStructure` refuses it together with the global solver, imported poses or the clustering options.

## Code

| File | Content |
|---|---|
| `StarMerge.h/.cpp` | the STARs (`BuildStarMembership`, `ScoreScenePairs`, `BuildSceneStars`, `CollectStarPairs`), `StarMergeConfig`, the local reconstruction of a STAR (`ReconstructStar`) and the method on a matched scene (`MergeStars`) |
| `StarMergeGraph.h/.cpp` | the merge: `StarMergeGraphConfig` and `StarMergeGraph` (edges, rotations, the walk and the joint refinement of the centres and STAR scales, prune) |

What the method shares with the others:

| Shared code | Use |
|---|---|
| `StarInitializer::Initialize` | the reconstruction of a STAR: the star a block of the hierarchical method starts from, here with the STAR's centre as its reference view |
| `ReconstructionConfig::MakeStarInitConfig` | the star initializer's configuration as the reconstruction derives it, for a block and for a STAR |
| `BAConfig::maxObservationsPerImage`, `minObservationsForCap` | the observation budget of the bundle adjustments, which a STAR sets to 200 per image, always applied. Its tie-break is drawn from the observation counts of the scene and of the solve, so a solve does not depend on the solves other threads ran before it |
| `Scene::ReconstructFromPoses` | the structure and the bundle adjustments on posed images; `ReconstructKnownPoses` is the import checks followed by it |
| `StarInitConfig::referenceView` | the reference view given instead of chosen (a STAR's centre) |
| `StarInitConfig::evidenceMinAngle` 0 | every inlier of a pair counts as star evidence |
| `MatchConfig::starNeighbours`, `PairsMatcher::CollectStarClosurePairs` | the closing round of the matching |
| `WeakImageFilterConfig::maxCorroborationAngle` (`Track.cpp`: `CorroborateImages`) | the two-view corroboration of the weak-image filter |
| `GlobalRotationEstimator` | the rotations of the merge |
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

**The closing round of the matching.** A local reconstruction wants the pairs among all the images of a STAR, not only the ones the candidate rounds proposed. With `MatchConfig::starNeighbours` set (by `Scene::Reconstruct`, to `maxNeighbours`), `PairsMatcher::Match` builds the STARs of the pairs its rounds stored and matches every pair inside them that no round attempted (`CollectStarClosurePairs`), with the same features and the same dense-matcher session. A `--match-images-only` run with `--star-merge 1` stores those pairs too.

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
3. **Centres and STAR scales.** Every edge the rotation stage left gives the offset of its two centres in its STAR's units: `offset = s (C_member - C_centre)`, `s` the STAR's scale. Edges under 1 degree of ray angle fix no baseline and take no part.
   - *Gauge.* The centre of the first STAR in the largest component of those edges sits at the origin, its STAR at scale 1 (`PlaceGauge`).
   - *Walk.* Round after round, a STAR whose centre and a member are placed takes the least-squares scale of its edges; an unplaced image takes its place from its heaviest edge to a placed image in a STAR of known scale; an unplaced centre with two placed members takes the scale and the place its edges fit best (`WalkUnplaced`). The walk ends when a round changes nothing.
   - *Joint refinement.* One Ceres problem refines every centre and STAR scale over the same edges (Huber 1e-2 scaled by the edge weight, 200 iterations, one thread). The loss is what holds an outlier edge down: no edge is removed for its offset.
4. **Prune.** Two STARs are tied when they share at least `pruneSharedCameras` (3) posed registered cameras. The STARs outside the largest component of that tie graph rest on too few cameras: their centres, and their members no other STAR holds, are left unregistered.

An image the walk does not reach stays unregistered with a recorded reason (`StarMergeGraph::Unregistered`), as does one without a rotation or without an edge; none gets a default pose.

## 4. Reconstruction from the merged poses and the tail

`MergeStars` gives the merged rotations and centres to the scene's images (intrinsics untouched). A merge that poses fewer than 20% of the images fails the method. `ReconstructFromPoses` then builds the tracks, triangulates them at a permissive bar and runs two bundle adjustments, as for imported poses. The tail of `Scene::Reconstruct` follows as for every method: final bundle adjustment, weak-image filter, resection of the unregistered images, GPS alignment when the images carry it. The frame of the merged poses is the merge's own, so the result is not aligned back to them.

One setting of the tail is the method's (`StarMergeConfig::corroborationAngle`, 5 degrees): the weak-image filter keeps an image that two verified pairs to settled images agree with (`WeakImageFilterConfig::maxCorroborationAngle`). A merged pose can be right while its tracks only have two views, which the filter otherwise reads as no structure. Settled are the images the filter keeps on their own structure and the ones corroborated in an earlier round, so a chain of two-view poses is followed one verified link at a time.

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

The log reports the membership (STARs, mean size, images over the cap, pairs put back), the closing round of the matching, how many local reconstructions are usable, and how many images the merge registered and pruned. At debug verbosity it adds the counts of unusable STARs and of unregistered images by reason, and at `-v 2` one line per STAR. The local reconstructions run with their debug lines off, since hundreds of them run in parallel.

## Validation

| Case | Result |
|---|---|
| `StarMergeGraphTest` (synthetic): 36 images, STARs in random similarity frames, planted outliers | rotations within 1e-3 degrees, centres within 1e-4 of the extent, STAR scales within 1e-6; joint refinement from a state 2% off recovers centres within 1e-6; the prune removes exactly a planted pan |
| `StarMergePipelineTest` (synthetic): 10 images | given STARs: the main group merged, the weakly tied images pruned, bit for bit twice; from the matched pairs: 10/10 registered, rotations within 1 degree |
| House, 96 images, SIFT, from images | the closing round matches 1422 pairs on top of the 2306 of the candidate rounds (1273 stored); 96 STARs of 26 images, all usable; 96/96 images merged, none pruned; 96/96 registered, 148284 points at 1.04 px. Against the hierarchical solver's result on the same images (`--compare-mvs`): rotations 0.004 degrees apart on average (0.037 at the most), centres 0.0016 (0.0066 at the most). 4m33s against 2m42s |
| SceauxCastle, 11 images, SIFT, `--star-max-neighbours 4` | 11/11 registered, 23992 points at 0.54 px |

The synthetic cases are in `apps/Tests/TestsSFMStarMerge.cpp` (run by `Tests 1`).

## Rejected alternatives

- STARs chosen by the matching and kept for the reconstruction: a second definition of the membership, which a saved matched scene cannot reproduce.
- The gauge of the solves and the main component of the prune tied to one fixed image: a weakly tied first image would prune everything else.
- A separate camera projection in the merge for the ray angles: the block's own cameras are used, so every camera model works.
- Scale averaging and translation averaging before the joint refinement (robust averaging of the STAR scale ratios, then of the centre offsets, each at a sigma narrowing from wide to tight): the same registered images and pose scores on the six captures measured (b68e320e, Truck, 935c0f53, dd20ce7c, 5992d620, 8d2f4877) as the walk alone, for two more solves and their thresholds.
- The resection inside a STAR (a STAR reconstructed as a block of the hierarchical method): the same final models at 12 times the processor time of the local stage on b68e320e (269 images, dense matches).
- The bundle adjustments of a STAR over all its observations: 6.5 times the time of the 200 per image, and STARs that agree no better in the merge.
- Only the pairs of the centre in a STAR: three times faster again, but the scales of a STAR's neighbours then disagree across STARs (2024 of 2311 scale equations inliers on b68e320e against 2376 of 2378).

## Open items

- **Hard scenes.** The two real scenes measured are ones the hierarchical solver reconstructs too; the method has no measurement here on captures that solver fails on, nor with the dense matcher. Its bars (25 neighbours, the thresholds of the merge, the corroboration angle) are the ones the method was designed with.
- **STARs of the matching time.** On House 21% of the neighbours differ between the STARs the closing round matched and the STARs the reconstruction builds (502 of 2400), and 6% of the pairs inside the latter were never attempted. Reconstructed with the former, a STAR poses 22.5 images instead of 24.6 and the final model is the same.
- **Look-alike places.** Two frames of different places that share a distinctive structure pass the two-view verification; in one STAR they give a consistent local reconstruction and the merge folds the two places together. The prune does not catch a well tied wrong STAR.
- **Pruned cameras with few matches.** A pruned camera comes back only through the tail's resection.
- **Neighbour cap by score only.** A sequence gets no preference for neighbours close in capture order.
- **Cost of the closing round.** Up to `maxNeighbours^2 / 2` pairs per image are matched on top of the candidate rounds.
