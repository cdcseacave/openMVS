/*
 * StarMerge.h
 *
 * Copyright (c) 2014-2025 SEACAVE
 */

#ifndef _SFM_STARMERGE_H_
#define _SFM_STARMERGE_H_


// I N C L U D E S /////////////////////////////////////////////////

#include "StarMergeGraph.h"


// D E F I N E S ///////////////////////////////////////////////////


// S T R U C T S ///////////////////////////////////////////////////

namespace SFM {

// forward declarations to avoid circular includes
class SFM_API Scene;
struct SFM_API ReconstructionConfig;

/*
 * Star merge -- the STARs and their local reconstructions (docs/design/StarMergeSFM.md)
 *
 * The reconstruction method of Scene::ReconstructStarMerge: every image is the centre of a STAR, itself and
 * its best matched neighbours; each STAR is reconstructed on its own by the star initializer, with its centre
 * as the reference view: the neighbours are placed by their relative poses with the centre, nothing is added
 * by resection; and the local reconstructions are merged by one solve over the image graph (StarMergeGraph)
 * instead of being grown into each other.
 */

// A matched image pair and what it is worth to the membership of a STAR
struct SFM_API ScoredPair
{
	IIndex a, b;
	float score;
};

// The STARs of a scene: stars[k][0] is the centre, its neighbours follow by image ID ascending; the STARs
// by size descending, equal sizes by centre descending. An image without a pair has no STAR.
struct SFM_API StarMembership
{
	std::vector<IIndexArr> stars;
	unsigned numCapped{0};  // images with more neighbours than the cap
	unsigned numRepairs{0}; // pairs the cap dropped, put back to keep the image graph connected
};

// The membership rule on the scored pairs of numImages images (each pair once):
//  - every pair is an edge of the image graph;
//  - the neighbours of an image are its maxNeighbours best by score, ties to the lower image;
//  - the pairs no image kept, best first (ties to the lower pair), are put back, a neighbour to both their
//    images, while they join two components: the kept graph has the components of the whole one.
SFM_API StarMembership BuildStarMembership(IIndex numImages, const std::vector<ScoredPair>& pairs, unsigned maxNeighbours);

// The score of every pair of the scene: its verified descriptor inliers times the coverage of its
// track-forming matches (ComputePairCoverage on a gridSize grid)
SFM_API std::vector<ScoredPair> ScoreScenePairs(const Scene& scene, int gridSize);

// The STARs of a matched scene: the rule on the scores of its pairs
SFM_API StarMembership BuildSceneStars(const Scene& scene, unsigned maxNeighbours, int gridSize);

// Every image pair inside a STAR, the pairs of two of its neighbours included, once, in (ID1,ID2) order
SFM_API PairIdxArr CollectStarPairs(const StarMembership& membership);
/*----------------------------------------------------------------*/

struct SFM_API StarMergeConfig
{
	bool enabled{false};        // reconstruct by Scene::ReconstructStarMerge
	unsigned maxNeighbours{25}; // the most neighbours in the STAR of an image (BuildStarMembership), at least 1
	// The final weak-image filter keeps an image two verified pairs vouch for within this angle, in degrees
	// (WeakImageFilterConfig::maxCorroborationAngle; 0 = off): a merged pose can be right with two-view support only
	float corroborationAngle{5.f};
	StarMergeGraphConfig merge; // the merge of the local reconstructions
};

// The local reconstruction of one STAR: its images (poses invalidated, features shared with the source, which is
// not changed) and the source's pairs between them as a scene of its own, single-threaded, its local images by
// scene ID ascending (localToGlobal). Its tracks are the ones the centre, star[0], observes; the star initializer
// reconstructs it with the centre as its reference view, the neighbours admitted by inlier count
// (StarInitConfig::evidenceMinAngle 0) and its bundle adjustments held to a few observations per image.
// Returns NULL, or what failed (the block then holds whatever the failed step left).
SFM_API const char* ReconstructStar(const Scene& source, const IIndexArr& star, const ReconstructionConfig& config,
	Scene& block, IIndexArr& localToGlobal);

// The star merge on a matched scene: every STAR reconstructed on its own (on the scene's thread pool, one
// STAR per thread at a time, each reduced to its record of the merge and freed), the local reconstructions
// merged (StarMergeGraph), and the merged poses given to the scene's images; an image the merge did not
// register is left without a pose. False when the merge fails.
SFM_API bool MergeStars(Scene& scene, const ReconstructionConfig& config, const StarMembership& membership);
/*----------------------------------------------------------------*/

} // namespace SFM

#endif // _SFM_STARMERGE_H_
