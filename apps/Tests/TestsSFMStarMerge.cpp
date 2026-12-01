/*
 * TestsSFMStarMerge.cpp
 *
 * Tests of the star merge (Scene::ReconstructStarMerge, docs/design/StarMergeSFM.md), in the order the method
 * runs: the STARs, the merge, and the method end to end with the local reconstruction of a STAR. All synthetic.
 * The admission of a short-baseline neighbour into a STAR is in StarInitTest (TestsSFMBlock.cpp).
 */

#include "../../libs/SFM.h"
#include "Tests.h"
#include "TestsSFMFramework.h"
#include <random>

namespace SFM {

namespace {
typedef std::vector<IIndex> Indices;
typedef StarMergeGraph::Star Star;

// the STAR of the given centre
Indices StarOf(const StarMembership& membership, IIndex center)
{
	for (const IIndexArr& star : membership.stars)
		if (star.front() == center)
			return Indices(star.begin(), star.end());
	return Indices();
}

// a camera at C looking at target
Pose3D LookAt(const Point3& C, const Point3& target)
{
	Pose3D pose;
	pose.C = C;
	pose.R.LookAt(C, target, ABS(normalized(target - C).z) > 0.9 ? Point3(0, 1, 0) : Point3(0, 0, 1));
	return pose;
}

Point3 RandomNormal(std::mt19937& rng)
{
	std::normal_distribution<REAL> gauss(0, 1);
	return Point3(gauss(rng), gauss(rng), gauss(rng));
}
} // namespace


// The membership rule on scored pairs: the STARs of a chain and their order, the neighbour cap with a tie at its
// boundary, and the repair of two cliques the caps split
bool StarMembershipTest()
{
	TestScope scope("StarMembershipTest");
	// a chain 0-1-2-3: the centre, then its neighbours ascending; STARs by size descending, then by centre descending
	StarMembership m = BuildStarMembership(4, {{2, 3, 1.f}, {0, 1, 1.f}, {1, 2, 1.f}}, 25);
	TEST_CHECK(m.stars.size() == 4 && StarOf(m, 2) == Indices({2, 1, 3}) && StarOf(m, 1) == Indices({1, 0, 2}) &&
		StarOf(m, 3) == Indices({3, 2}) && StarOf(m, 0) == Indices({0, 1}), "chain: the STARs");
	TEST_CHECK(m.stars[0].front() == 2 && m.stars[1].front() == 1 && m.stars[2].front() == 3 && m.stars[3].front() == 0, "chain: the order of the STARs");

	// cap 25 with a tie at the boundary: image 0 sees 27 images, the last three at an equal score, cut by ID ascending
	std::vector<ScoredPair> ties;
	for (IIndex j = 1; j < 28; ++j)
		ties.push_back({0, j, j < 25 ? float(0.95 - 0.001 * j) : 0.85f});
	m = BuildStarMembership(28, ties, 25);
	TEST_CHECK(m.numCapped == 1 && m.numRepairs == 0 && StarOf(m, 0).size() == 26 && StarOf(m, 0).back() == 25 && StarOf(m, 26) == Indices({26, 0}),
		"tie: %u images over the cap, %u pairs put back, the STAR of 0 ends at %u", m.numCapped, m.numRepairs, StarOf(m, 0).back());

	// two 27-cliques joined by their weakest pair, which both caps drop: the repair puts it back
	std::vector<ScoredPair> cliques;
	for (IIndex base : {0u, 27u})
		for (IIndex a = base; a < base + 27; ++a)
			for (IIndex b = a + 1; b < base + 27; ++b)
				cliques.push_back({a, b, 0.9f});
	cliques.push_back({0, 27, 0.81f});
	m = BuildStarMembership(54, cliques, 25);
	const Indices star0(StarOf(m, 0)), star27(StarOf(m, 27));
	TEST_CHECK(m.numCapped == 54 && m.numRepairs == 1 && star0.size() == 27 && star0.back() == 27 && star27.size() == 27 && star27[1] == 0 && StarOf(m, 30).size() == 26,
		"repair: %u images over the cap, %u pairs put back", m.numCapped, m.numRepairs);
	return scope.Pass("chain, tie at the cap, connectivity repair");
}
/*----------------------------------------------------------------*/


// The merge (StarMergeGraph) on synthetic STARs of known poses: 32 ring cameras, each the centre of a STAR of eight
// ring neighbours, a far pair 32/33, 34 (its STAR failed) and 35 (its STAR did not pose it).
// 1. STARs in random frames of their own (a similarity each) with a member of an outlier rotation, a member of
//    outlier point distances and two degenerate members without support: rotations within 1e-3 degrees, centres
//    within 1e-4 of the extent, the STAR scales, and the images left out unregistered with their reasons.
// 2. The joint refinement from a noisy state: centres off by 2% of the extent, STAR scales by exp(N(0, 0.2)), two
//    images not placed and two STAR scales unknown (the walk gives them).
bool StarMergeGraphTest()
{
	TestScope scope("StarMergeGraphTest");
	std::mt19937 rng(44);
	constexpr IIndex numRing = 32, numImages = 36;
	std::vector<Pose3D> truth(numImages);
	for (IIndex i = 0; i < numRing; ++i) {
		const REAL a = 2 * M_PI * i / numRing;
		truth[i] = LookAt(Point3(3 * COS(a), 3 * SIN(a), 0.3 * SIN(3 * a)), Point3::ZERO);
		truth[i].R = RMatrix(GenerateRandomRotation(rng, D2R(REAL(8))) * truth[i].R);
	}
	const Point3 farTarget(12, 0, 0);
	truth[32] = LookAt(Point3(10, -0.3, 0), farTarget);
	truth[33] = LookAt(Point3(10, 0.3, 0), farTarget);
	truth[34] = LookAt(Point3(0, 0, 5), Point3::ZERO);
	truth[35] = LookAt(Point3(0, 0, -5), Point3::ZERO);
	std::vector<Indices> starMembers;
	for (IIndex i = 0; i < numRing; ++i) {
		Indices& members = starMembers.emplace_back(Indices{i});
		for (int d : {1, -1, 2, -2, 3, -3, 5, -5})
			members.push_back((IIndex)((int)i + d + (int)numRing) % numRing);
	}
	starMembers.insert(starMembers.end(), {{32, 33}, {33, 32}, {34, 0, 1}, {35, 2, 3}});
	// the points every image sees, feature p of every image observing point p: around the ring's target and the far one
	constexpr uint32_t numPoints = 32;
	std::vector<Point3> ringPoints(numPoints), farPoints(numPoints);
	for (uint32_t p = 0; p < numPoints; ++p) {
		ringPoints[p] = RandomNormal(rng) * 0.5;
		farPoints[p] = farTarget + RandomNormal(rng) * 0.5;
	}
	std::vector<Star> stars;
	std::vector<REAL> trueScales(numImages, 0);
	std::uniform_int_distribution<int> support(100, 5000);
	std::uniform_real_distribution<REAL> scaleOf(0.5, 2);
	const RMatrix turn20(Point3(0, D2R(REAL(20)), 0));
	for (const Indices& members : starMembers) {
		// the frame of the STAR's local reconstruction: x_local = scale Q x + q
		const IIndex center = members[0];
		const RMatrix Q(GenerateRandomRotation(rng, M_PI));
		const REAL scale = trueScales[center] = scaleOf(rng);
		const Point3 q(RandomNormal(rng));
		const Point3 target(center >= 32 && center < 34 ? farTarget : Point3::ZERO);
		Star& star = stars.emplace_back();
		for (const IIndex m : members) {
			Pose3D pose(truth[m]);
			StarMergeGraph::Member& member = star.members.emplace_back();
			member.image = m;
			member.posed = center != 34 && m != 35;
			member.support = support(rng);
			// the angle the rays of the centre and of the member make at the point they look at
			member.rayAngle = R2D(ACOS(ComputeAngle(target.ptr(), truth[center].C.ptr(), truth[m].C.ptr())));
			if (center == 5 && m == 6) // an outlier: the member turned by 20 degrees
				pose.R = RMatrix(turn20 * pose.R);
			if ((center == 10 || center == 20) && m == (center + 5) % numRing) { // degenerate: the right ray, 1e4 times too far, no support
				pose.C = truth[center].C + (truth[m].C - truth[center].C) * 1e4;
				member.support = 0;
			}
			member.pose = Pose3D(RMatrix(pose.R * Q.t()), CMatrix(Q * Point3(pose.C) * scale + q));
			// the distances of its points in the STAR's units; an outlier: those of 9 in the STAR of 8, 1.5 times too long
			if (member.posed)
				for (uint32_t p = 0; p < numPoints; ++p)
					member.depths.push_back({p, float(norm((m < 32 ? ringPoints : farPoints)[p] - Point3(truth[m].C)) * scale * (center == 8 && m == 9 ? 1.5 : 1))});
		}
		if (center >= 34)
			star.failure = center == 34 ? "star initialization failed" : "centre not posed";
	}
	// the order the merge takes its STARs in: by size descending, equal sizes by centre descending
	std::sort(stars.begin(), stars.end(), [](const Star& a, const Star& b) {
		return a.members.size() != b.members.size() ? a.members.size() > b.members.size() : a.Center() > b.Center();
	});
	// the largest distance of a ring centre from its true place, once the centres are aligned to the true ones, over the extent (the ring's diameter)
	const auto CenterError = [&](const std::vector<Point3>& centres) {
		Eigen::Matrix3Xd src(3, numRing), dst(3, numRing);
		for (IIndex i = 0; i < numRing; ++i) {
			src.col(i) = static_cast<Point3::EVec>(centres[i]);
			dst.col(i) = static_cast<Point3::EVec>(Point3(truth[i].C));
		}
		const Eigen::Matrix4d T = Eigen::umeyama(src, dst, true);
		return ((T.topLeftCorner<3, 3>() * src).colwise() + T.topRightCorner<3, 1>() - dst).colwise().norm().maxCoeff() / 6;
	};
	const auto ScaleError = [&](const std::vector<REAL>& scales) {
		REAL maxError = 0;
		for (IIndex i = 0; i < numRing; ++i)
			maxError = MAXF(maxError, ABS(scales[i] / scales[0] / (trueScales[i] / trueScales[0]) - 1));
		return maxError;
	};
	const StarMergeGraphConfig config;
	StarMergeGraph graph(config, numImages, stars);
	TEST_CHECK(graph.Solve(), "the merge failed");
	// 1. the merge
	typedef StarMergeGraph::Unregistered Reason;
	typedef StarMergeGraph::EdgeState State;
	for (IIndex i = 0; i < numImages; ++i)
		TEST_CHECK(graph.registered[i] == (i < numRing), "image %u registered %d (%s)", i, (int)graph.registered[i], StarMergeGraph::ToString(graph.reasons[i]));
	TEST_CHECK(graph.reasons[32] == Reason::NO_ROTATION && graph.reasons[33] == Reason::NO_ROTATION &&
		graph.reasons[34] == Reason::NO_EDGE && graph.reasons[35] == Reason::NO_EDGE, "the reasons of the unregistered images");
	// the outlier is dropped in both directions by the two-way check, the degenerate members for their support
	unsigned numTwoWay = 0;
	for (const StarMergeGraph::Edge& edge : graph.edges) {
		if (edge.state == State::TWO_WAY_INCONSISTENT) {
			++numTwoWay;
			TEST_CHECK((edge.center == 5 && edge.member == 6) || (edge.center == 6 && edge.member == 5), "the two-way check dropped the edge %u -> %u", edge.center, edge.member);
		}
		TEST_CHECK(!((edge.center == 10 && edge.member == 15) || (edge.center == 20 && edge.member == 25)) || edge.state == State::ZERO_SUPPORT,
			"the degenerate edge %u -> %u was not dropped for its support", edge.center, edge.member);
	}
	TEST_CHECK(numTwoWay == 2, "the outlier was dropped %u times (both directions expected)", numTwoWay);
	REAL rotationError = 0;
	for (IIndex i = 1; i < numRing; ++i)
		rotationError = MAXF(rotationError, RotationErrorDeg(RMatrix(graph.rotations[i] * graph.rotations[0].t()), RMatrix(truth[i].R * truth[0].R.t())));
	REAL scaleError = ScaleError(graph.starScales), centerError = CenterError(graph.centres);
	TEST_CHECK(scaleError < 1e-6 && rotationError < 1e-3 && centerError < 1e-4, "STAR scales %.3g, rotations %.3g degrees, centres %.3g of the extent off", scaleError, rotationError, centerError);
	// 2. the joint refinement from a noisy state
	for (IIndex i = 0; i < numRing; ++i) {
		graph.centres[i] += RandomNormal(rng) * (0.02 * 6 / graph.starScales[0] * trueScales[0]);
		graph.starScales[i] *= EXP(0.2 * std::normal_distribution<REAL>(0, 1)(rng));
	}
	graph.registered[7] = graph.registered[19] = false; // placed by the walk
	graph.starScales[11] = graph.starScales[23] = 0;    // least squares of their placed members
	graph.RefineJoint();
	for (IIndex i = 0; i < numImages; ++i)
		TEST_CHECK(graph.registered[i] == (i < numRing), "refinement: image %u placed %d after the walk", i, (int)graph.registered[i]);
	TEST_CHECK(graph.starScales[11] > 0 && graph.starScales[23] > 0, "refinement: the walk gave an unknown STAR no scale");
	scaleError = ScaleError(graph.starScales), centerError = CenterError(graph.centres);
	TEST_CHECK(centerError < 1e-6 && scaleError < 1e-6, "refinement: centres %.3g of the extent and STAR scales %.3g off", centerError, scaleError);
	return scope.Pass("STARs merged to their true poses, the outlier dropped both ways, the images left out with their reasons; joint refinement from a noisy state");
}
/*----------------------------------------------------------------*/


// Eight synthetic images, matched, their poses removed.
// 1. ReconstructStar starts at the STAR's centre, wherever the centre lies among its images, and leaves the scene it
//    was cut from as it was; a centre that cannot carry the star fails the STAR: no other view takes its place.
//    A STAR keeps the scene's focal (StarMergeConfig::fixIntrinsics), or refines it when told to.
// 2. MergeStars on the STARs of the scene under a cap that binds: every image at its true pose, two runs bit for
//    bit the same; STARs that cannot be reconstructed fail the merge.
// 3. Scene::Reconstruct with the star merge on: every image is registered at its true pose.
bool StarMergePipelineTest()
{
	TestScope scope("StarMergePipelineTest");
	const ScopedTempDir temp("StarMergePipelineTest");
	TEST_CHECK(temp.IsValid(), "no temporary folder");
	constexpr IIndex numImages = 8;
	std::vector<Pose3D> truth;
	Scene matched(2);
	{
		// translating, slightly turning cameras with their pairs, weighted
		SceneConfig fixture;
		fixture.numImages = numImages;
		fixture.numPoints = 400;
		fixture.poseMode = SceneConfig::SIMPLE_TRANSLATION;
		fixture.addPoseRotations = true;
		fixture.rotationAngleStep = 2;
		fixture.generatePairs = true;
		GenerateTestScene(matched, fixture);
		ComputePairsWeights(matched);
		FOREACH(i, matched.images) {
			matched.images[i].fileName = temp(String::FormatString("image_%u.jpg", (unsigned)i));
			truth.push_back(matched.images[i]);
			matched.images[i].InvalidatePose();
		}
		matched.tracks.clear();
		matched.status.nTracks = matched.status.nCalibratedImages = 0;
		TEST_CHECK(matched.Save(temp("matched.sfm")), "the matched scene was not saved");
	}
	// exact intrinsics, kept
	ReconstructionConfig config;
	config.baIntrinsicFlags = ReconstructionConfig::INTRINSIC_NONE;
	config.initCfg.refineFocalLength = false;
	SetBAPairConstraints(config.baConfig, config.relativeRotationSigma);
	// the largest relative rotation error and baseline direction error (degrees), against image 0
	const auto PosesOff = [&truth](const Scene& scene, REAL& maxRotation, REAL& maxDirection) {
		maxRotation = maxDirection = 0;
		for (IIndex i = 1; i < numImages; ++i) {
			const Pose3D expected(truth[i] / truth[0]), actual(scene.images[i] / scene.images[0]);
			maxRotation = MAXF(maxRotation, RotationErrorDeg(expected.R, actual.R));
			maxDirection = MAXF(maxDirection, DirectionAngleDeg(expected.C, actual.C));
		}
		return maxRotation < 1 && maxDirection < 5;
	};
	REAL maxRotation, maxDirection;
	// 1. a STAR whose centre is first in the STAR and last among the block's images
	{
		const IIndexArr star{5, 2, 0, 4, 1, 3};
		Scene block(1), failed(1);
		IIndexArr localToGlobal;
		LogCapture log;
		const char* failure = ReconstructStar(matched, star, config, block, localToGlobal);
		TEST_CHECK(failure == NULL && localToGlobal == IIndexArr({0, 1, 2, 3, 4, 5}) && block.RecomputeCalibratedImages() == 6,
			"the STAR: %s, %u of its 6 images registered", failure ? failure : "reconstructed", block.status.nCalibratedImages);
		TEST_CHECK(log.Contains("Reference view 5 set to identity pose"), "the star was not started at its centre");
		for (const Image& image : matched.images)
			TEST_CHECK(!image.HasPose() && !image.keypoints.empty(), "the local reconstruction changed the scene it was cut from");
		TEST_CHECK(matched.tracks.empty(), "the local reconstruction gave the scene tracks");
		// the centre left a single pair while the other views stay connected
		Scene onePair(matched);
		RFOREACH(i, onePair.pairs)
			if ((onePair.pairs[i].ID1 == 5 || onePair.pairs[i].ID2 == 5) && onePair.pairs[i].ID1 != 0)
				onePair.pairs.RemoveAt(i);
		TEST_CHECK(ReconstructStar(onePair, star, config, failed, localToGlobal) != NULL, "a centre of one pair carried its STAR, or another view took its place");
		// the focal 3% off: a STAR keeps it (StarMergeConfig::fixIntrinsics), or its last adjustment brings it closer
		PinholeCamera* camera = dynamic_cast<PinholeCamera*>(static_cast<Camera*>(matched.cameras[0]));
		TEST_CHECK(camera != NULL, "fixture: the camera is not a pinhole");
		const REAL trueFocal = camera->fx;
		camera->fx = camera->fy = trueFocal * 1.03;
		ReconstructionConfig refine(config);
		refine.initCfg.refineFocalLength = true;
		REAL focals[2];
		for (const bool fix : {false, true}) {
			refine.starMergeCfg.fixIntrinsics = fix;
			Scene block(1);
			TEST_CHECK(ReconstructStar(matched, star, refine, block, localToGlobal) == NULL, "the STAR of the focal 3%% off failed (fixIntrinsics %d)", (int)fix);
			focals[fix] = dynamic_cast<const PinholeCamera*>(block.images[0].pCamera)->fx;
		}
		camera->fx = camera->fy = trueFocal;
		TEST_CHECK(focals[1] == trueFocal * 1.03 && ABS(focals[0] - trueFocal) < 0.015 * trueFocal,
			"the focal of the STAR: %g kept, %g refined, from %g (true %g)", focals[1], focals[0], trueFocal * 1.03, trueFocal);
	}
	// 2. the merge of the scene's STARs
	{
		Scene scene(2), second(2);
		TEST_CHECK(scene.Load(temp("matched.sfm")) && second.Load(temp("matched.sfm")), "the matched scene did not load");
		const StarMembership membership(BuildSceneStars(scene, 4, config.matchCfg.weightingCfg.gridSize));
		TEST_CHECK(membership.stars.size() == numImages && membership.numCapped > 0, "%u STARs, %u images over the cap", (unsigned)membership.stars.size(), membership.numCapped);
		TEST_CHECK(MergeStars(scene, config, membership) && MergeStars(second, config, membership), "the merge failed");
		for (IIndex i = 0; i < numImages; ++i)
			TEST_CHECK(scene.images[i].HasPose() && static_cast<const Pose3D&>(second.images[i]) == static_cast<const Pose3D&>(scene.images[i]),
				"image %u is not posed by the merge, or its pose differs between two runs", i);
		TEST_CHECK(PosesOff(scene, maxRotation, maxDirection), "merged poses: relative rotations %.3g and baseline directions %.3g degrees off", maxRotation, maxDirection);
		ReconstructionConfig unusable(config);
		unusable.initCfg.minViews = 100; // no STAR can be initialized
		TEST_CHECK(!MergeStars(second, unusable, membership), "a merge without a usable STAR succeeded");
	}
	// 3. the method end to end
	config = ReconstructionConfig();
	config.starMergeCfg.enabled = true;
	config.starMergeCfg.maxNeighbours = 4;
	config.tripletFilterCfg.enabled = false; // synthetic pairs carry no triplet scores
	config.importCfg.focalLength = 400;
	config.baIntrinsicFlags = ReconstructionConfig::INTRINSIC_NONE;
	config.featuresCfg.useCUDA = config.matchCfg.useCUDA = false;
	config.thAlignGPS = 0;
	Scene result(2);
	{
		LogCapture log(2); // under the level Reconstruct saves its debug scenes at
		TEST_CHECK(result.Reconstruct(temp("matched.sfm"), config), "the star merge failed");
		TEST_CHECK(log.Contains("STAR membership: 8 STARs") && log.Contains("Star merge: 8/8 local reconstructions usable"), "the reconstruction did not go through the STARs of the eight images");
	}
	TEST_CHECK(result.status.nCalibratedImages == numImages && result.status.nTracks > 100, "%u of %u images registered, %u tracks", result.status.nCalibratedImages, numImages, result.status.nTracks);
	TEST_CHECK(PosesOff(result, maxRotation, maxDirection), "final poses: relative rotations %.3g and baseline directions %.3g degrees off", maxRotation, maxDirection);
	return scope.Pass("a STAR starts at its centre; the scene's STARs merged, bit for bit twice; from the matched pairs 8/8 registered, relative rotations within %.3g degrees", maxRotation);
}
/*----------------------------------------------------------------*/

} // namespace SFM
