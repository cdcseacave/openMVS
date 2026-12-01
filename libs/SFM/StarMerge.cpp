/*
 * StarMerge.cpp
 *
 * Copyright (c) 2014-2025 SEACAVE
 */

#include "Common.h"
#include "StarMerge.h"
#include "Scene.h"
#include "PairsWeighting.h"
#include "../Math/DisjointSet.h"

using namespace SFM;


// D E F I N E S ///////////////////////////////////////////////////


// S T R U C T S ///////////////////////////////////////////////////

namespace {

// the observations an image of a STAR gives to its bundle adjustments, at most (BAConfig::maxObservationsPerImage)
constexpr unsigned kStarObservationsPerImage = 200;
// the points of a STAR its ray angles are measured on, at most (the points the centre sees, evenly thinned)
constexpr size_t kMaxRayAnglePoints = 4096;
// the point distances a posed image of a STAR keeps for the scale equations of the merge, at most
constexpr size_t kMaxDepthSamples = 256;

// a fixed mix of a feature index: an image keeps the depth samples of least mix, so the same features in every
// STAR, spread over the image whatever order its features come in
uint32_t FeatureMix(uint32_t feature)
{
	uint32_t key = feature * 0x9E3779B1u;
	key ^= key >> 16;
	key *= 0x85EBCA6Bu;
	return key ^ (key >> 13);
}

// the local index of a scene image in a block (localToGlobal is sorted)
IIndex LocalOf(const IIndexArr& localToGlobal, IIndex globalID)
{
	const auto it = std::lower_bound(localToGlobal.begin(), localToGlobal.end(), globalID);
	ASSERT(it != localToGlobal.end() && *it == globalID);
	return (IIndex)(it - localToGlobal.begin());
}

// One STAR of the merge from its local reconstruction: the pose, the support (inlier observations) and a sample
// of the point distances of every posed image and, of every one but the centre, the median over the block's
// points the centre sees of the angle its ray makes with the centre's. The STAR takes no part in the merge when its reconstruction failed, when it
// did not pose its centre and another image, or when the centre sees none of its points.
StarMergeGraph::Star MakeStar(const IIndexArr& star, const Scene& block, const IIndexArr& localToGlobal, const char* failure)
{
	StarMergeGraph::Star record;
	record.members.resize(star.size());
	FOREACH(k, star)
		record.members[k].image = star[k];
	record.failure = failure;
	if (failure != NULL)
		return record;
	// the inlier observations of every image, and the points that project inside the centre image
	const Image& centre = block.images[LocalOf(localToGlobal, star.front())];
	UnsignedArr support(block.images.size());
	support.Memset(0);
	Point3Arr points;
	// the distance of every inlier point from every posed image observing it
	typedef StarMergeGraph::Member::DepthArr DepthArr;
	std::vector<DepthArr> depths(block.images.size());
	for (const Track& track : block.tracks) {
		if (!track.IsInlier())
			continue;
		for (const Observation& obs : track) {
			++support[obs.imageID];
			const Image& image = block.images[obs.imageID];
			if (image.IsValid()) {
				const float depth = (float)norm(track.position - image.C);
				ASSERT(depth > 0);
				depths[obs.imageID].push_back({obs.featureID, depth});
			}
		}
		if (centre.IsValid()) {
			const auto [projection, valid] = centre.ProjectPoint(track.position);
			if (valid && Image8U::isInside(projection, centre.GetSize()))
				points.push_back(track.position);
		}
	}
	// the pose and the support of every posed image
	unsigned numPosed = 0;
	FOREACH(k, star) {
		const IIndex local = LocalOf(localToGlobal, star[k]);
		const Image& image = block.images[local];
		if (!image.IsValid())
			continue;
		StarMergeGraph::Member& member = record.members[k];
		member.posed = true;
		member.pose = Pose3D(image.R, image.C);
		member.support = support[local];
		// its kMaxDepthSamples samples of least mix, by feature
		DepthArr& own = depths[local];
		typedef StarMergeGraph::Member::Depth Depth;
		if (own.size() > kMaxDepthSamples) {
			std::nth_element(own.begin(), own.begin() + kMaxDepthSamples, own.end(), [](const Depth& a, const Depth& b) {
				const uint32_t mixA(FeatureMix(a.feature)), mixB(FeatureMix(b.feature));
				return mixA != mixB ? mixA < mixB : a.feature < b.feature;
			});
			own.resize(kMaxDepthSamples);
		}
		std::sort(own.begin(), own.end(), [](const Depth& a, const Depth& b) { return a.feature < b.feature; });
		member.depths.Swap(own);
		++numPosed;
	}
	if (!centre.IsValid())
		record.failure = "centre not posed";
	else if (numPosed < 2)
		record.failure = "no image posed with the centre";
	else if (points.empty())
		record.failure = "no point in the centre image";
	else {
		// the ray angle of every posed member: the lower median over the (thinned) points
		const size_t step = (points.size() + kMaxRayAnglePoints - 1) / kMaxRayAnglePoints;
		CLISTDEF0(REAL) angles;
		for (size_t k = 1; k < record.members.size(); ++k) {
			StarMergeGraph::Member& member = record.members[k];
			if (!member.posed)
				continue;
			angles.clear();
			for (size_t p = 0; p < points.size(); p += step)
				angles.push_back(ACOS(ComputeAngle(points[p].ptr(), centre.C.ptr(), member.pose.C.ptr())));
			member.rayAngle = R2D(angles.GetNth((angles.size() - 1) / 2));
		}
	}
	return record;
}

} // namespace
/*----------------------------------------------------------------*/


// S T A R   M E M B E R S H I P ///////////////////////////////////

StarMembership SFM::BuildStarMembership(IIndex numImages, const std::vector<ScoredPair>& pairs, unsigned maxNeighbours)
{
	ASSERT(maxNeighbours > 0);
	struct Neighbour { IIndex image; float score; };
	std::vector<std::vector<Neighbour>> neighbours(numImages);
	for (const ScoredPair& pair : pairs) {
		ASSERT(pair.a < numImages && pair.b < numImages && pair.a != pair.b && ISFINITE(pair.score));
		neighbours[pair.a].push_back({pair.b, pair.score});
		neighbours[pair.b].push_back({pair.a, pair.score});
	}

	// the cap: an image keeps its best neighbours
	StarMembership membership;
	std::vector<IIndexArr> starOf(numImages);
	DisjointSet<IIndex> sets(numImages);
	std::unordered_set<PairIdx> kept;
	for (IIndex i = 0; i < numImages; ++i) {
		std::vector<Neighbour>& candidates = neighbours[i];
		if (candidates.size() > maxNeighbours) {
			std::sort(candidates.begin(), candidates.end(), [](const Neighbour& x, const Neighbour& y) {
				return x.score != y.score ? x.score > y.score : x.image < y.image;
			});
			candidates.resize(maxNeighbours);
			++membership.numCapped;
		}
		for (const Neighbour& neighbour : candidates) {
			starOf[i].push_back(neighbour.image);
			sets.Union(i, neighbour.image);
			kept.insert(MakePairIdx(i, neighbour.image));
		}
	}

	// the repair: the pairs the cap dropped, best first, while they join two components
	std::vector<ScoredPair> dropped;
	for (const ScoredPair& pair : pairs)
		if (!kept.count(MakePairIdx(pair.a, pair.b)))
			dropped.push_back(pair);
	std::sort(dropped.begin(), dropped.end(), [](const ScoredPair& x, const ScoredPair& y) {
		return x.score != y.score ? x.score > y.score : MakePairIdx(x.a, x.b) < MakePairIdx(y.a, y.b);
	});
	for (const ScoredPair& pair : dropped) {
		if (sets.Find(pair.a) == sets.Find(pair.b))
			continue;
		sets.Union(pair.a, pair.b);
		starOf[pair.a].push_back(pair.b);
		starOf[pair.b].push_back(pair.a);
		++membership.numRepairs;
	}

	// one STAR per image with a pair: the centre, then its neighbours ascending
	for (IIndex i = numImages; i-- > 0; ) {
		if (starOf[i].empty())
			continue;
		starOf[i].Sort();
		IIndexArr& star = membership.stars.emplace_back();
		star.reserve(starOf[i].size() + 1);
		star.push_back(i);
		star.Join(starOf[i]);
	}
	// by size descending; equal sizes stay by centre descending
	std::stable_sort(membership.stars.begin(), membership.stars.end(), [](const IIndexArr& x, const IIndexArr& y) {
		return x.size() > y.size();
	});
	return membership;
}

std::vector<ScoredPair> SFM::ScoreScenePairs(const Scene& scene, int gridSize)
{
	std::vector<ScoredPair> scores;
	scores.reserve(scene.pairs.size());
	for (const ImagePair& pair : scene.pairs)
		scores.push_back({pair.ID1, pair.ID2,
			float(double(pair.GetNumFilteredInliers()) * ComputePairCoverage(pair, scene.images[pair.ID1], scene.images[pair.ID2], gridSize))});
	return scores;
}

StarMembership SFM::BuildSceneStars(const Scene& scene, unsigned maxNeighbours, int gridSize)
{
	StarMembership membership(BuildStarMembership(scene.images.size(), ScoreScenePairs(scene, gridSize), maxNeighbours));
	size_t numMembers = 0;
	for (const IIndexArr& star : membership.stars)
		numMembers += star.size();
	VERBOSE("STAR membership: %u STARs of %.1f images on average from %u pairs (%u images over the cap of %u neighbours, %u pairs put back for connectivity)",
		(unsigned)membership.stars.size(), membership.stars.empty() ? 0.0 : (double)numMembers / membership.stars.size(),
		scene.pairs.size(), membership.numCapped, maxNeighbours, membership.numRepairs);
	return membership;
}
/*----------------------------------------------------------------*/


// S T A R   M E R G E /////////////////////////////////////////////

const char* SFM::ReconstructStar(const Scene& source, const IIndexArr& star, const ReconstructionConfig& config,
	Scene& block, IIndexArr& localToGlobal)
{
	ASSERT(block.IsEmpty() && block.pairs.empty() && block.nMaxThreads == 1);
	// the block: the STAR's images, in scene order so that a pair keeps ID1 < ID2, and the pairs between them
	localToGlobal = star;
	localToGlobal.Sort();
	IIndexArr globalToLocal(source.images.size());
	globalToLocal.MemsetValue(NO_ID);
	std::unordered_map<IIndex, IIndex> cameraMap;
	block.images.reserve(localToGlobal.size());
	for (const IIndex globalID : localToGlobal) {
		ASSERT(globalID < source.images.size() && globalToLocal[globalID] == NO_ID);
		const Image& srcImage = source.images[globalID];
		const auto ret = cameraMap.emplace(srcImage.cameraID, (IIndex)block.cameras.size());
		if (ret.second)
			block.cameras.emplace_back(source.cameras[srcImage.cameraID]->Clone());
		// a copy: the descriptors are shared (nothing here reads or changes them), the keypoints copied
		Image& image = block.images.emplace_back(srcImage);
		image.ID = globalToLocal[globalID] = (IIndex)block.images.size() - 1;
		image.cameraID = ret.first->second;
		image.pCamera = block.cameras[image.cameraID];
		image.InvalidatePose();
		image.ReleasePixels();
	}
	for (const ImagePair& srcPair : source.pairs) {
		const IIndex ID1 = globalToLocal[srcPair.ID1], ID2 = globalToLocal[srcPair.ID2];
		if (ID1 == NO_ID || ID2 == NO_ID)
			continue;
		ASSERT(ID1 < ID2);
		ImagePair& pair = block.pairs.emplace_back(srcPair);
		pair.ID1 = ID1;
		pair.ID2 = ID2;
	}
	block.status.nFeaturesType = source.status.nFeaturesType;
	block.status.nState.set(Scene::Status::STATE::FEATURES_EXTRACTED);
	block.status.nState.set(Scene::Status::STATE::MATCHED);

	// the tracks the centre observes, built from every pair between the STAR's images: the points the poses of
	// its neighbours are measured on; a track of neighbours only says nothing about the centre and costs as much
	const IIndex centre = globalToLocal[star.front()];
	BuildTracks(block, config.minPairWeight, config.trackConflictCfg);
	TrackArr::IDX numTracks = 0;
	for (Track& track : block.tracks)
		if (std::any_of(track.observations.begin(), track.observations.end(), [centre](const Observation& obs) { return obs.imageID == centre; }))
			block.tracks[numTracks++] = std::move(track);
	block.tracks.resize(numTracks);
	if (block.tracks.empty())
		return "no tracks";

	// the star initializer alone, around the centre: its neighbours placed by their relative poses with it,
	// scaled against each other and bundle adjusted; no image is added by resection. Every neighbour of enough
	// inliers is taken: the ray-angle discount of the star's evidence would refuse the short-baseline
	// neighbours, whose rotations the merge needs. The bundle adjustments fit a few observations per image:
	// a STAR is the start of the merge, which the reconstruction's own adjustments refine.
	StarInitConfig initCfg(config.MakeStarInitConfig());
	initCfg.referenceView = centre;
	initCfg.evidenceMinAngle = 0;
	initCfg.baConfig.maxObservationsPerImage = kStarObservationsPerImage;
	initCfg.baConfig.minObservationsForCap = 0;
	// the calibration of the matching stage is the scene's until its own adjustments: a STAR of a few views does
	// not improve it (its refined copy goes with the STAR)
	if (config.starMergeCfg.fixIntrinsics)
		initCfg.refineFocalLength = false;
	return StarInitializer::Initialize(block, initCfg) ? NULL : "star initialization failed";
}

bool SFM::MergeStars(Scene& scene, const ReconstructionConfig& config, const StarMembership& membership)
{
	ASSERT(scene.status.nState.isSet(Scene::Status::STATE::MATCHED) && !scene.status.nState.isSet(Scene::Status::STATE::CALIBRATED));
	TD_TIMER_START();
	const size_t numStars = membership.stars.size();
	std::vector<StarMergeGraph::Star> stars(numStars);

	// 1. Reconstruct every STAR on its own, each reduced to its record of the merge and freed: only the blocks
	// in flight are resident. The STARs are tasks of their own (they come by size), each single-threaded. Their
	// stages would log tens of thousands of interleaved debug lines, so they run with the debug lines off and
	// each logs one summary line instead.
	#if TD_VERBOSE != TD_VERBOSE_OFF
	const int verbosity = VERBOSITY_LEVEL;
	VERBOSITY_LEVEL = 0;
	#endif
	scene.threadPool.detach_loop(size_t(0), numStars, [&](size_t s) {
		TD_TIMER_STARTD();
		#ifdef _USE_OPENMP
		const int numOpenMPThreads = omp_get_max_threads(); // the block sets its own on this pool thread
		#endif
		{
			const IIndexArr& star = membership.stars[s];
			Scene block(1);
			IIndexArr localToGlobal;
			const char* failure = ReconstructStar(scene, star, config, block, localToGlobal);
			stars[s] = MakeStar(star, block, localToGlobal, failure);
			#if TD_VERBOSE != TD_VERBOSE_OFF
			if (verbosity > 1)
				VERBOSE("STAR %u (centre %u): %u/%u images posed, %u points%s%s (%s)", (unsigned)s, star.front(),
					failure ? 0u : block.RecomputeCalibratedImages(), star.size(), failure ? 0u : block.status.nTracks,
					stars[s].failure ? ", unusable: " : "", stars[s].failure ? stars[s].failure : "", TD_TIMER_GET_FMT().c_str());
			#endif
		}
		#ifdef _USE_OPENMP
		omp_set_num_threads(numOpenMPThreads);
		#endif
	}, numStars);
	scene.threadPool.wait();
	#if TD_VERBOSE != TD_VERBOSE_OFF
	VERBOSITY_LEVEL = verbosity;
	#endif
	std::map<String, unsigned> reasons; // why a STAR or an image is left out, counted
	for (const StarMergeGraph::Star& star : stars)
		if (star.failure != NULL)
			++reasons[String("STARs: ") + star.failure];
	const unsigned numUsable = (unsigned)std::count_if(stars.begin(), stars.end(), [](const StarMergeGraph::Star& star) { return star.failure == NULL; });
	VERBOSE("Star merge: %u/%u local reconstructions usable (%s)", numUsable, (unsigned)numStars, TD_TIMER_GET_FMT().c_str());

	// 2. Merge them and give the merged poses to the scene; an image the merge did not register is left to the resection
	StarMergeGraph graph(config.starMergeCfg.merge, scene.images.size(), stars);
	const bool merged = graph.Solve();
	if (merged) {
		FOREACH(i, scene.images) {
			Image& image = scene.images[i];
			if (graph.registered[i])
				static_cast<Pose3D&>(image) = graph.GetPose(i);
			else {
				image.InvalidatePose();
				++reasons[String("images: ") + StarMergeGraph::ToString(graph.reasons[i])];
			}
		}
		VERBOSE("Star merge: %u/%u images registered (%s)",
			(unsigned)std::count(graph.registered.begin(), graph.registered.end(), true), scene.images.size(), TD_TIMER_GET_FMT().c_str());
	}
	for (const auto& [reason, count] : reasons)
		DEBUG("Star merge: %u %s", count, reason.c_str());
	return merged;
}
/*----------------------------------------------------------------*/
