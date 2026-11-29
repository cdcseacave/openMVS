/*
 * TestsSFMStarMerge.cpp
 *
 * Tests of the star merge (Scene::ReconstructStarMerge, docs/design/StarMergeSFM.md), in the order the method
 * runs: the STARs, the closing round of the matching, the local reconstruction of a STAR, the merge, the method
 * end to end, and the two-view corroboration of the final weak-image filter. All synthetic.
 */

#include "../../libs/SFM.h"
#include "../../libs/SFM/PairsMatcher.h"
#include "../../libs/SFM/PairsWeighting.h"
#include "../../libs/SFM/StarMerge.h"
#include "Tests.h"
#include "TestsSFMFramework.h"
#include <random>

namespace SFM {

namespace {

typedef std::vector<IIndex> Indices;

// the STAR of the given centre
Indices StarOf(const StarMembership& membership, IIndex center)
{
	for (const IIndexArr& star : membership.stars)
		if (star.front() == center)
			return Indices(star.begin(), star.end());
	return Indices();
}

// STARs by size descending, equal sizes by centre descending
bool StarsOrdered(const StarMembership& membership)
{
	for (size_t k = 1; k < membership.stars.size(); ++k) {
		const IIndexArr& a = membership.stars[k - 1];
		const IIndexArr& b = membership.stars[k];
		if (a.size() < b.size() || (a.size() == b.size() && a.front() < b.front()))
			return false;
	}
	return true;
}

// a small scene of translating, slightly turning cameras with its pairs, weighted
void MakeMatchedScene(Scene& scene, unsigned numImages, unsigned numPoints)
{
	SceneConfig fixture;
	fixture.cameras[0].type = SceneConfig::PINHOLE;
	fixture.numImages = numImages;
	fixture.numPoints = numPoints;
	fixture.poseMode = SceneConfig::SIMPLE_TRANSLATION;
	fixture.addPoseRotations = true;
	fixture.rotationAngleStep = 2;
	fixture.generatePairs = true;
	GenerateTestScene(scene, fixture);
	ComputePairsWeights(scene);
}

// the configuration of the synthetic reconstructions: exact intrinsics, kept
ReconstructionConfig ExactIntrinsicsConfig()
{
	ReconstructionConfig config;
	config.baIntrinsicFlags = ReconstructionConfig::INTRINSIC_NONE;
	config.initCfg.refineFocalLength = false;
	SetBAPairConstraints(config.baConfig, config.relativeRotationSigma);
	return config;
}

} // namespace


// ===============================================================================
// The STARs (BuildStarMembership, ScoreScenePairs, CollectStarPairs)
// ===============================================================================

// The membership rule on synthetic scored pairs: the STARs of a chain and the pairs inside them, the neighbour
// cap with a tie at its boundary, the repair of two cliques the caps split, a graph of several components, and
// the scores of a scene's pairs
bool StarMembershipTest()
{
	TestScope scope("StarMembershipTest");
	// a chain 0-1-2-3: the centre, then its neighbours ascending; STARs by size descending, then by centre descending
	StarMembership m = BuildStarMembership(4, {{2, 3, 1.f}, {0, 1, 1.f}, {1, 2, 1.f}}, 25);
	TEST_CHECK(m.stars.size() == 4 && StarOf(m, 2) == Indices({2, 1, 3}) && StarOf(m, 1) == Indices({1, 0, 2}) &&
		StarOf(m, 3) == Indices({3, 2}) && StarOf(m, 0) == Indices({0, 1}), "chain: the STARs");
	TEST_CHECK(m.stars[0].front() == 2 && m.stars[1].front() == 1 && m.stars[2].front() == 3 && m.stars[3].front() == 0, "chain: the order of the STARs");
	const PairIdxArr pairs(CollectStarPairs(m));
	const PairIdx expectedPairs[] = {MakePairIdx(0, 1), MakePairIdx(0, 2), MakePairIdx(1, 2), MakePairIdx(1, 3), MakePairIdx(2, 3)};
	TEST_CHECK(pairs.size() == 5 && std::equal(pairs.begin(), pairs.end(), expectedPairs),
		"CollectStarPairs gave %u pairs, not each of the 5 pairs inside the STARs once, in order", (unsigned)pairs.size());

	// cap 25 with a tie at the boundary: image 0 sees 27 images, the last three at an equal score, cut by ID ascending
	std::vector<ScoredPair> ties;
	for (IIndex j = 1; j < 25; ++j)
		ties.push_back({0, j, float(0.95 - 0.001 * j)});
	for (IIndex j = 25; j < 28; ++j)
		ties.push_back({0, j, 0.85f});
	m = BuildStarMembership(28, ties, 25);
	TEST_CHECK(m.numCapped == 1 && m.numRepairs == 0, "tie: %u images over the cap, %u pairs put back", m.numCapped, m.numRepairs);
	TEST_CHECK(StarOf(m, 0).size() == 26 && StarOf(m, 0).back() == 25, "tie: the tie at the cap was not cut by ID ascending");
	TEST_CHECK(StarOf(m, 26) == Indices({26, 0}), "tie: an image over the cap of another lost its own STAR");
	TEST_CHECK(StarsOrdered(m), "tie: the order of the STARs");

	// two 27-cliques joined by their weakest pair, which both caps drop: the repair puts it back
	std::vector<ScoredPair> cliques;
	for (IIndex base : {0u, 27u})
		for (IIndex a = base; a < base + 27; ++a)
			for (IIndex b = a + 1; b < base + 27; ++b)
				cliques.push_back({a, b, 0.9f});
	const size_t numCliquePairs = cliques.size();
	cliques.push_back({0, 27, 0.81f});
	m = BuildStarMembership(54, cliques, 25);
	TEST_CHECK(m.numCapped == 54 && m.numRepairs == 1, "repair: %u images over the cap, %u pairs put back", m.numCapped, m.numRepairs);
	Indices center0{0}, center27{27, 0};
	for (IIndex j = 1; j < 26; ++j)
		center0.push_back(j);
	center0.push_back(27);
	for (IIndex j = 28; j < 53; ++j)
		center27.push_back(j);
	TEST_CHECK(StarOf(m, 0) == center0 && StarOf(m, 27) == center27, "repair: the pair put back or the order of the members");
	TEST_CHECK(StarsOrdered(m), "repair: the order of the STARs");

	// the cliques on their own and an image without a pair: every component keeps its STARs, nothing is put back
	cliques.resize(numCliquePairs);
	m = BuildStarMembership(55, cliques, 25);
	TEST_CHECK(m.stars.size() == 54 && m.numRepairs == 0 && StarOf(m, 54).empty() && StarOf(m, 30).size() == 26 && StarsOrdered(m),
		"components: %u STARs, %u pairs put back", (unsigned)m.stars.size(), m.numRepairs);

	// the scores of a scene's pairs: the verified descriptor inliers times the coverage
	Scene scene(1);
	MakeMatchedScene(scene, 6, 600);
	TEST_CHECK(scene.pairs.size() >= 3, "fixture: %u pairs", scene.pairs.size());
	scene.pairs[0].numFilteredInliers = 0;
	const int gridSize = 8;
	const std::vector<ScoredPair> scores = ScoreScenePairs(scene, gridSize);
	TEST_CHECK(scores.size() == scene.pairs.size() && scores[0].score == 0.f, "%u scores for %u pairs, %g for a pair without inliers",
		(unsigned)scores.size(), scene.pairs.size(), scores.empty() ? -1.f : scores[0].score);
	unsigned numFractional = 0;
	FOREACH(k, scene.pairs) {
		const ImagePair& pair = scene.pairs[k];
		const float coverage = ComputePairCoverage(pair, scene.images[pair.ID1], scene.images[pair.ID2], gridSize);
		TEST_CHECK(scores[k].a == pair.ID1 && scores[k].b == pair.ID2 && scores[k].score == float(double(pair.GetNumFilteredInliers()) * coverage),
			"pair %u: score %g of (%u,%u), %u inliers x coverage %g", (unsigned)k, scores[k].score, scores[k].a, scores[k].b, pair.GetNumFilteredInliers(), coverage);
		numFractional += coverage > 0 && coverage < 1 ? 1 : 0;
	}
	TEST_CHECK(numFractional > 0, "fixture: no pair of a fractional coverage");
	const StarMembership stars = BuildSceneStars(scene, 3, gridSize);
	TEST_CHECK(stars.stars == BuildStarMembership(scene.images.size(), scores, 3).stars && stars.numCapped > 0, "the STARs of the scene are not the rule on its scores");
	return scope.Pass("chain, tie at the cap, connectivity repair, components, pair scores");
}
/*----------------------------------------------------------------*/


// ===============================================================================
// The closing round of the matching (MatchConfig::starNeighbours)
// ===============================================================================

// Five images, each point seen by four of them. A SEQUENTIAL pass matches the ring of the five consecutive pairs;
// the STAR of every image is then itself and its two ring neighbours, and the closing round matches the pair of
// those two: the five remaining pairs. The scene holds what one EXHAUSTIVE pass stores -- pairs, matches, feature
// IDs -- and no pair is matched twice (deterministic: brute-force matcher, one thread, no geometric verification).
bool StarClosureMatchTest()
{
	TestScope scope("StarClosureMatchTest");
	const auto MakeScene = [](Scene& scene) {
		scene.cameras.emplace_back(new PinholeCamera(cv::Size(640, 480), 400, 400, 320, 240));
		std::mt19937 rng(7);
		std::uniform_real_distribution<float> x(10.f, 630.f), y(10.f, 470.f);
		std::uniform_int_distribution<int> byte(0, 255);
		constexpr unsigned numImages = 5, numPoints = 60;
		cv::Mat pointDescriptors((int)numPoints, 128, CV_8U);
		for (int r = 0; r < pointDescriptors.rows; ++r)
			for (int c = 0; c < pointDescriptors.cols; ++c)
				pointDescriptors.at<uint8_t>(r, c) = (uint8_t)byte(rng);
		for (unsigned i = 0; i < numImages; ++i) {
			Image& img = scene.images.emplace_back((IIndex)i, String::FormatString("%u.jpg", i), Pose3D(), 0u, scene.cameras[0]);
			std::vector<int> rows;
			for (unsigned p = 0; p < numPoints; ++p)
				if ((p * 7 + i * 3) % 5 != 0) {
					img.keypoints.emplace_back(x(rng), y(rng), 10.f);
					rows.push_back((int)p);
				}
			img.descriptors.create((int)rows.size(), 128, CV_8U);
			for (size_t k = 0; k < rows.size(); ++k)
				pointDescriptors.row(rows[k]).copyTo(img.descriptors.row((int)k));
		}
		scene.status.nState.set(Scene::Status::STATE::FEATURES_EXTRACTED);
		scene.status.nFeaturesType = FeatureType::SIFT;
	};
	MatchConfig config;
	config.maxEpipolarError = 0;
	config.minTriangulationAngle = 0;
	config.reprojThreshold = 0;
	config.minMatches = 10;
	config.matchDistance = FLT_MAX;
	config.descriptorsAreBinary = false;
	config.useFlannMatcher = false;
	config.verificationFeedback = false;
	Scene exhaustive(1), sequential(1), closed(1);
	MakeScene(exhaustive);
	MakeScene(sequential);
	MakeScene(closed);
	bool bFatal = false;
	config.mode = MatchConfig::EXHAUSTIVE;
	TEST_CHECK(PairsMatcher(exhaustive, config).Match(bFatal) == 10 && !bFatal, "one EXHAUSTIVE pass did not store the 10 pairs");
	config.mode = MatchConfig::SEQUENTIAL;
	config.matchSequenceOverlap = 1;
	TEST_CHECK(PairsMatcher(sequential, config).Match(bFatal) == 5 && !bFatal, "the SEQUENTIAL pass did not store the 5 pairs of the ring");
	config.starNeighbours = 2;
	{
		LogCapture log;
		TEST_CHECK(PairsMatcher(closed, config).Match(bFatal) == 10 && !bFatal, "the closing round did not bring the scene to 10 pairs");
		TEST_CHECK(log.Contains("Star closure: 5 pairs inside the STARs matched, 5 stored (5 pairs before)"), "the closing round did not match exactly the 5 pairs the ring left");
	}
	// the rounds store the pairs in another order than one pass: compare them in (ID1,ID2) order
	for (Scene* scene : {&exhaustive, &closed})
		std::sort(scene->pairs.begin(), scene->pairs.end(), [](const ImagePair& a, const ImagePair& b) {
			return a.ID1 != b.ID1 ? a.ID1 < b.ID1 : a.ID2 < b.ID2;
		});
	FOREACH(i, exhaustive.images)
		TEST_CHECK(exhaustive.images[i].keypoints.size() == closed.images[i].keypoints.size(), "image %u: the keypoints differ", (unsigned)i);
	FOREACH(p, exhaustive.pairs) {
		const ImagePair& a = exhaustive.pairs[p];
		const ImagePair& b = closed.pairs[p];
		TEST_CHECK(a.ID1 == b.ID1 && a.ID2 == b.ID2 && a.numFilteredInliers == b.numFilteredInliers && a.matches.size() == b.matches.size() &&
			std::equal(a.matches.begin(), a.matches.end(), b.matches.begin(), [](const DMatch& x, const DMatch& y) { return x.queryIdx == y.queryIdx && x.trainIdx == y.trainIdx; }),
			"pair %u (%u,%u) differs from the one of the EXHAUSTIVE pass", (unsigned)p, a.ID1, a.ID2);
	}
	return scope.Pass("a ring of 5 pairs closed by the 5 pairs inside its STARs: the store of one pass over the 10");
}
/*----------------------------------------------------------------*/


// ===============================================================================
// The local reconstruction of a STAR (ReconstructStar)
// ===============================================================================

// A short-baseline spoke has enough inliers and scale equations, but no ray-angle evidence: the star initializer
// at the reconstruction's evidence angle refuses it, at an evidence angle of 0 it places it, and so does the local
// reconstruction of a STAR, which keeps the scale solve and the bundle adjustments of the initializer.
bool StarBlockAdmissionTest()
{
	TestScope scope("StarBlockAdmissionTest");
	Scene matched(1);
	const REAL sides[] = {0, 0.08, 0.8, 1.2};
	PinholeCamera* camera = new PinholeCamera(cv::Size(640, 480), REAL(400), REAL(400), REAL(320), REAL(240));
	camera->trustIntrinsics = true;
	matched.cameras.emplace_back(camera);
	std::vector<Point3> centers;
	for (IIndex i = 0; i < 4; ++i) {
		const Pose3D pose(RMatrix::IDENTITY, CMatrix(sides[i], (i % 2) * sides[i] * 0.3, 0));
		centers.push_back(pose.C);
		matched.images.emplace_back(i, String::FormatString("admission_%u.jpg", i), pose, 0, matched.cameras[0]);
	}
	std::mt19937 rng(7);
	std::uniform_real_distribution<REAL> xy(-1, 1), depth(6, 8);
	constexpr unsigned numPoints = 500;
	for (unsigned p = 0; p < numPoints; ++p) {
		const Point3 point(xy(rng), xy(rng), depth(rng));
		for (Image& image : matched.images) {
			const auto [projection, valid] = image.ProjectPoint(point);
			TEST_CHECK(valid && Image8U::isInside(projection, image.GetSize()), "fixture: point %u is not visible in all four cameras", p);
			image.keypoints.emplace_back(projection, 0.f, 0.f, 10.f);
		}
	}
	for (IIndex i = 0; i < 4; ++i)
		for (IIndex j = i + 1; j < 4; ++j) {
			ImagePair& pair = matched.pairs.emplace_back(i, j);
			for (unsigned p = 0; p < numPoints; ++p)
				pair.matches.emplace_back(p, p);
			pair.numFilteredInliers = (int)pair.matches.size();
			pair.relativePose = matched.images[j] / matched.images[i];
			pair.relativePose->C /= norm(pair.relativePose->C);
			pair.E = ImagePair::ComposeEssentialMatrix(pair.relativePose.value());
			pair.F = ImagePair::ComposeFundamentalMatrix(pair.E.value(), matched.images[i].GetK(), matched.images[j].GetK());
			pair.weightSpatial = pair.weightConnectivity = 1.f;
			pair.overlapArea = 1.f;
		}
	const ReconstructionConfig config = ExactIntrinsicsConfig();
	for (unsigned i = 0; i < 3; ++i) {
		const ImagePair& pair = matched.pairs[i]; // (0,1), (0,2), (0,3)
		const unsigned evidence = ROUND2INT<unsigned>(pair.GetNumWeightedInliers() *
			pair.ComputeShareAboveAngle(matched.images[pair.ID1], matched.images[pair.ID2], config.minAngleThreshold));
		TEST_CHECK(pair.ID1 == 0 && pair.ID2 == i + 1 && pair.HasValidWeight() && pair.GetNumWeightedInliers() == numPoints,
			"fixture: spoke %u is not a strong spoke by its inliers", i);
		TEST_CHECK(i == 0 ? evidence == 0 : evidence > 0, "fixture: spoke %u has %u inliers of evidence (only spoke 0 without)", i, evidence);
	}
	for (Image& image : matched.images)
		image.InvalidatePose();
	matched.status.nCalibratedImages = 0;

	const auto CheckBlock = [&](const Scene& block, const char* what) {
		TEST_CHECK(block.status.nCalibratedImages == 4 && block.status.nTracks >= 100,
			"%s: %u cameras and %u tracks (4 and 100 expected)", what, block.status.nCalibratedImages, block.status.nTracks);
		const REAL scale = norm(block.images[2].C - block.images[0].C) / norm(centers[2]);
		TEST_CHECK(ISFINITE(scale) && scale > 0, "%s: invalid scale %g", what, scale);
		for (IIndex i = 1; i < 4; ++i)
			TEST_CHECK(norm(Point3(block.images[i].C - block.images[0].C) - centers[i] * scale) <= REAL(0.01) * scale * norm(centers[i]),
				"%s: camera %u is more than 1 percent of its baseline off", what, i);
		for (const Image& image : block.images) {
			const PinholeCamera* pinhole = dynamic_cast<const PinholeCamera*>(image.pCamera);
			TEST_CHECK(pinhole && pinhole->fx == REAL(400) && pinhole->fy == REAL(400), "%s: the fixed focal length changed", what);
		}
		return true;
	};
	// the star initializer around image 0, at the reconstruction's evidence angle and at none
	for (const bool byInliers : {false, true}) {
		Scene scene(matched);
		BuildTracks(scene, config.minPairWeight, config.trackConflictCfg);
		StarInitConfig initCfg = config.MakeStarInitConfig();
		TEST_CHECK(initCfg.evidenceMinAngle == config.minAngleThreshold && initCfg.evidenceMinAngle > 0, "the evidence angle of a block is not the reconstruction's");
		initCfg.referenceView = 0;
		if (byInliers)
			initCfg.evidenceMinAngle = 0;
		LogCapture log;
		TEST_CHECK(StarInitializer::Initialize(scene, initCfg) == byInliers, "evidence by %s: initialized %d", byInliers ? "inliers" : "ray angle", (int)!byInliers);
		if (!byInliers)
			TEST_CHECK(log.Contains("insufficient initial views (2 < 3)"), "the evidence by ray angle did not refuse the spoke at the admission");
		else if (!CheckBlock(scene, "evidence by inliers"))
			return false;
	}
	// the STAR of image 0
	Scene block(1);
	IIndexArr localToGlobal;
	const char* failure = ReconstructStar(matched, IIndexArr{0, 1, 2, 3}, config, block, localToGlobal);
	TEST_CHECK(failure == NULL, "the STAR failed: %s", failure);
	block.RecomputeCalibratedImages();
	if (!CheckBlock(block, "STAR"))
		return false;
	return scope.Pass("the evidence by ray angle refuses the spoke without parallax (2 < 3); the evidence by inliers and the STAR recover four cameras at scale");
}

// The local reconstruction of a STAR starts at its centre, wherever the centre lies among its images, leaves the
// scene it was cut from as it was, and fails when the centre cannot carry the star: no other view takes its place.
bool StarBlockCenterTest()
{
	TestScope scope("StarBlockCenterTest");
	Scene matched(1);
	MakeMatchedScene(matched, 6, 1200);
	for (Image& image : matched.images)
		image.InvalidatePose();
	matched.tracks.clear();
	matched.status.nTracks = matched.status.nCalibratedImages = 0;
	// the centre is first in the STAR and last among the block's images
	const IIndexArr star{5, 2, 0, 4, 1, 3};
	const ReconstructionConfig config = ExactIntrinsicsConfig();
	{
		Scene block(1);
		IIndexArr localToGlobal;
		LogCapture log;
		const char* failure = ReconstructStar(matched, star, config, block, localToGlobal);
		TEST_CHECK(failure == NULL, "the STAR failed: %s", failure);
		TEST_CHECK(localToGlobal.size() == 6 && std::is_sorted(localToGlobal.begin(), localToGlobal.end()) && block.pairs.size() == matched.pairs.size(),
			"the block holds %u images and %u of the %u pairs", localToGlobal.size(), block.pairs.size(), matched.pairs.size());
		TEST_CHECK(log.Contains("Reference view 5 set to identity pose"), "the star was not started at its centre");
		TEST_CHECK(block.RecomputeCalibratedImages() == 6, "the STAR registered %u of its 6 images", block.status.nCalibratedImages);
		for (const Image& image : matched.images)
			TEST_CHECK(!image.HasPose() && !image.keypoints.empty(), "the local reconstruction changed the scene it was cut from");
		TEST_CHECK(matched.tracks.empty(), "the local reconstruction gave the scene tracks");
	}
	// leave the centre a single pair while the other five views stay connected
	RFOREACH(i, matched.pairs)
		if (matched.pairs[i].ID2 == 5 && matched.pairs[i].ID1 != 0)
			matched.pairs.RemoveAt(i);
	TEST_CHECK(StarInitializer::SelectReferenceView(matched, IIndexArr(), config.initCfg.minViews - 1, config.matchCfg.weightingCfg) != 5,
		"fixture: the reference view a star is free to choose is still the centre");
	Scene block(1);
	IIndexArr localToGlobal;
	TEST_CHECK(ReconstructStar(matched, star, config, block, localToGlobal) != NULL, "a centre of one pair carried its STAR, or another view took its place");
	return scope.Pass("a STAR starts at its centre; a centre that cannot carry it fails the STAR");
}
/*----------------------------------------------------------------*/


// ===============================================================================
// The merge (StarMergeGraph) on synthetic STARs of known poses
// ===============================================================================

namespace {

typedef StarMergeGraph::Star Star;
typedef StarMergeGraph::Member Member;

// a camera at C looking at target
Pose3D LookAt(const Point3& C, const Point3& target)
{
	Pose3D pose;
	pose.C = C;
	const Point3 direction(normalized(target - C));
	pose.R.LookAt(C, target, ABS(direction.z) > 0.9 ? Point3(0, 1, 0) : Point3(0, 0, 1));
	return pose;
}

Point3 RandomPoint(std::mt19937& rng, REAL extent = 1)
{
	std::uniform_real_distribution<REAL> uni(-extent, extent);
	return Point3(uni(rng), uni(rng), uni(rng));
}
Point3 RandomNormal(std::mt19937& rng)
{
	std::normal_distribution<REAL> gauss(0, 1);
	return Point3(gauss(rng), gauss(rng), gauss(rng));
}
// a rotation of up to maxAngle degrees about a random axis
RMatrix RandomRotation(std::mt19937& rng, REAL maxAngle = 180)
{
	const Point3 axis(normalized(RandomNormal(rng)));
	return RMatrix(axis * D2R(std::uniform_real_distribution<REAL>(0, maxAngle)(rng)));
}

// points in the unit ball around the given centre, scaled
std::vector<Point3> BallPoints(std::mt19937& rng, unsigned numPoints, const Point3& center = Point3::ZERO, REAL radius = 1)
{
	std::vector<Point3> points;
	while (points.size() < numPoints) {
		const Point3 p(RandomPoint(rng));
		if (norm(p) <= 1)
			points.push_back(center + p * radius);
	}
	return points;
}

// The frame of a STAR's local reconstruction: x_local = scale Q x + q
struct LocalFrame
{
	RMatrix Q;
	REAL scale;
	Point3 q;
	explicit LocalFrame(std::mt19937& rng)
		: Q(RandomRotation(rng)), scale(std::uniform_real_distribution<REAL>(0.5, 2)(rng)), q(RandomPoint(rng, 2)) {}
	Point3 operator()(const Point3& X) const { return Q * X * scale + q; }
	Member Pose(IIndex image, const Pose3D& pose, REAL support) const {
		Member member;
		member.image = image;
		member.posed = true;
		member.pose = Pose3D(RMatrix(pose.R * Q.t()), CMatrix((*this)(pose.C)));
		member.support = support;
		return member;
	}
};

// the ray angles of the posed members: the median over the points (world frame; an angle does not depend on the frame)
// of the angle between the rays of the centre and of the member, both at their true places
void SetRayAngles(Star& star, const std::vector<Pose3D>& truth, const std::vector<Point3>& points)
{
	const Point3 center(truth[star.Center()].C);
	CLISTDEF0(REAL) angles;
	for (size_t k = 1; k < star.members.size(); ++k) {
		if (!star.members[k].posed)
			continue;
		const Point3 other(truth[star.members[k].image].C);
		angles.clear();
		for (const Point3& X : points)
			angles.push_back(ACOS(ComputeAngle(X.ptr(), center.ptr(), other.ptr())));
		star.members[k].rayAngle = R2D(angles.GetNth((angles.size() - 1) / 2));
	}
}

// the order the merge takes its STARs in: by size descending, equal sizes by centre descending
void SortStars(std::vector<Star>& stars)
{
	std::sort(stars.begin(), stars.end(), [](const Star& a, const Star& b) {
		return a.members.size() != b.members.size() ? a.members.size() > b.members.size() : a.Center() > b.Center();
	});
}

// 24 cameras on a ring around a ball of points, each the centre of a STAR of its six ring neighbours, plus
//  - pan: four cameras at one place (1e-4 apart), turning, whose STARs hold each other and two ring cameras
//    (one of them posed 15 degrees off): tied to the ring through two cameras only;
//  - rogue: one camera three ring STARs (120 degrees apart) pose 0.3 off in three directions and whose own STAR
//    turns the directions to its members by 12 degrees: every edge of it is off, but it is tied to the ring.
enum class PruneCase { RING, PAN, ROGUE };
std::vector<Star> PruneStars(PruneCase which, std::mt19937& rng, IIndex& numImages)
{
	constexpr IIndex numRing = 24, rogue = numRing, far1 = 3, far2 = 9;
	const IIndex numPan = which == PruneCase::PAN ? 4 : 0;
	numImages = numRing + numPan + (which == PruneCase::ROGUE ? 1 : 0);
	const Indices voters{3, 11, 19};
	std::vector<Pose3D> truth(numImages);
	for (IIndex i = 0; i < numRing; ++i) {
		const REAL a = 2 * M_PI * i / numRing;
		truth[i] = LookAt(Point3(3 * COS(a), 3 * SIN(a), 0.3 * SIN(3 * a)), Point3::ZERO);
		truth[i].R = RMatrix(RandomRotation(rng, 5) * truth[i].R);
	}
	for (IIndex k = 0; k < numPan; ++k)
		truth[numRing + k] = LookAt(Point3(0.2 + 1e-4 * k, 0.1, 2.5), Point3(0.3 * k - 0.45, 0.1 * k, 0));
	if (which == PruneCase::ROGUE)
		truth[rogue] = LookAt(Point3(0.3, -0.2, 2.5), Point3(0.1, 0.1, 0));
	const std::vector<Point3> points(BallPoints(rng, 600));
	const RMatrix turn15(Point3(0, 0, D2R(REAL(15)))), turn12(Point3(0, 0, D2R(REAL(12))));
	std::uniform_int_distribution<int> support(100, 5000);
	std::vector<Star> stars;
	for (IIndex c = 0; c < numImages; ++c) {
		Indices members{c};
		if (c < numRing) {
			for (int d : {1, -1, 2, -2, 3, -3})
				members.push_back((IIndex)((int)c + d + (int)numRing) % numRing);
			if (which == PruneCase::ROGUE && std::find(voters.begin(), voters.end(), c) != voters.end())
				members.push_back(rogue);
		} else if (which == PruneCase::ROGUE) {
			members.insert(members.end(), voters.begin(), voters.end());
		} else {
			for (IIndex k = 0; k < numPan; ++k)
				if (numRing + k != c && ABS((int)(numRing + k) - (int)c) <= 2)
					members.push_back(numRing + k);
			members.push_back(far1);
			members.push_back(far2);
		}
		const LocalFrame frame(rng);
		Star& star = stars.emplace_back();
		for (const IIndex m : members) {
			Pose3D pose(truth[m]);
			if (m != c) {
				const Point3 offset(truth[m].C - truth[c].C);
				if (which == PruneCase::PAN && c >= numRing && m == far2)
					pose.C = truth[c].C + turn15 * offset;
				if (which == PruneCase::ROGUE && c == rogue)
					pose.C = truth[c].C + turn12 * offset;
				if (which == PruneCase::ROGUE && m == rogue) {
					const REAL a = 2 * M_PI * (REAL)(std::find(voters.begin(), voters.end(), c) - voters.begin()) / 3;
					pose.C = truth[m].C + Point3(COS(a), SIN(a), 0) * 0.3;
				}
				pose.C += RandomNormal(rng) * (1e-3 * norm(offset)); // the noise of a block, relative to the baseline
			}
			star.members.push_back(frame.Pose(m, pose, support(rng)));
		}
		SetRayAngles(star, truth, points);
	}
	SortStars(stars);
	return stars;
}

} // namespace

// 1. STARs in random frames of their own (a similarity each) with a member of an outlier rotation, two degenerate
//    members without support, a separate two-image component, a STAR that failed and one that did not pose its
//    centre: rotations within 1e-3 degrees, centres within 1e-4 of the extent, the STAR scales, and the images
//    left out unregistered with their reasons.
// 2. The joint refinement from a noisy state: centres off by 2% of the extent, STAR scales by exp(N(0, 0.2)), two
//    images not placed and two STAR scales unknown (the walk gives them).
// 3. The prune: a pan tied to the rest through two cameras is unregistered, exactly; a well tied rogue camera and
//    a healthy ring lose no ring camera.
bool StarMergeGraphTest()
{
	TestScope scope("StarMergeGraphTest");
	std::mt19937 rng(44);
	StarMergeGraphConfig noPrune;
	noPrune.prune = false;

	// the truth: 32 ring cameras around a ball of points, a far pair 32/33 with points of its own, 34 (its
	// STAR failed) and 35 (its STAR did not pose it)
	constexpr IIndex numRing = 32, numImages = 36;
	std::vector<Pose3D> truth(numImages);
	for (IIndex i = 0; i < numRing; ++i) {
		const REAL a = 2 * M_PI * i / numRing;
		truth[i] = LookAt(Point3(3 * COS(a), 3 * SIN(a), 0.3 * SIN(3 * a)), Point3::ZERO);
		truth[i].R = RMatrix(RandomRotation(rng, 8) * truth[i].R);
	}
	truth[32] = LookAt(Point3(10, -0.3, 0), Point3(12, 0, 0));
	truth[33] = LookAt(Point3(10, 0.3, 0), Point3(12, 0, 0));
	truth[34] = LookAt(Point3(0, 0, 5), Point3::ZERO);
	truth[35] = LookAt(Point3(0, 0, -5), Point3::ZERO);
	const std::vector<Point3> ringPoints(BallPoints(rng, 600)), farPoints(BallPoints(rng, 200, Point3(12, 0, 0), 0.5));
	std::vector<Indices> starMembers;
	for (IIndex i = 0; i < numRing; ++i) {
		Indices members{i};
		for (int d : {1, -1, 2, -2, 3, -3, 5, -5})
			members.push_back((IIndex)((int)i + d + (int)numRing) % numRing);
		starMembers.push_back(members);
	}
	starMembers.push_back({32, 33});
	starMembers.push_back({33, 32});
	starMembers.push_back({34, 0, 1});
	starMembers.push_back({35, 2, 3});
	std::vector<Star> stars;
	std::vector<REAL> trueScales(numImages, 0);
	std::uniform_int_distribution<int> support(100, 5000);
	const RMatrix turn20(Point3(0, D2R(REAL(20)), 0));
	for (const Indices& members : starMembers) {
		const IIndex center = members[0];
		const LocalFrame frame(rng);
		trueScales[center] = frame.scale;
		Star& star = stars.emplace_back();
		for (const IIndex m : members) {
			Pose3D pose(truth[m]);
			REAL memberSupport = support(rng);
			if (center == 5 && m == 6) // an outlier: the member turned by 20 degrees
				pose.R = RMatrix(turn20 * pose.R);
			if ((center == 10 || center == 20) && m == (center + 5) % numRing) { // degenerate: the right ray, 1e4 times too far, no support
				pose.C = truth[center].C + (truth[m].C - truth[center].C) * 1e4;
				memberSupport = 0;
			}
			star.members.push_back(frame.Pose(m, pose, memberSupport));
			if (center == 34 || m == 35)
				star.members.back().posed = false;
		}
		if (center == 34)
			star.failure = "star initialization failed";
		else if (center == 35)
			star.failure = "centre not posed";
		else
			SetRayAngles(star, truth, center >= numRing ? farPoints : ringPoints);
	}
	SortStars(stars);
	REAL extent = 0;
	for (IIndex i = 0; i < numRing; ++i)
		for (IIndex j = 0; j < i; ++j)
			extent = MAXF(extent, norm(truth[i].C - truth[j].C));
	// the largest distance of a ring centre from its true place, once the centres are aligned to the true ones, over the extent
	const auto CenterError = [&](const std::vector<Point3>& centres) {
		Eigen::Matrix3Xd src(3, numRing), dst(3, numRing);
		for (IIndex i = 0; i < numRing; ++i) {
			src.col(i) = static_cast<Point3::EVec>(centres[i]);
			dst.col(i) = static_cast<Point3::EVec>(Point3(truth[i].C));
		}
		const Eigen::Matrix4d T = Eigen::umeyama(src, dst, true);
		REAL maxError = 0;
		for (IIndex i = 0; i < numRing; ++i)
			maxError = MAXF(maxError, (T.topLeftCorner<3, 3>() * src.col(i) + T.topRightCorner<3, 1>() - dst.col(i)).norm());
		return maxError / extent;
	};
	const auto ScaleError = [&](const std::vector<REAL>& scales) {
		REAL maxError = 0;
		for (IIndex i = 0; i < numRing; ++i)
			maxError = MAXF(maxError, ABS(scales[i] / scales[0] / (trueScales[i] / trueScales[0]) - 1));
		return maxError;
	};
	StarMergeGraph graph(noPrune, numImages, stars);
	TEST_CHECK(graph.Solve(), "the merge failed");
	// 1. the merge
	{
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
			rotationError = MAXF(rotationError, R2D(ACOS(ComputeAngle(Matrix3x3(graph.rotations[i] * graph.rotations[0].t()), Matrix3x3(truth[i].R * truth[0].R.t())))));
		const REAL scaleError = ScaleError(graph.starScales), centerError = CenterError(graph.centres);
		TEST_CHECK(scaleError < 1e-6, "STAR scales %.3g off", scaleError);
		TEST_CHECK(rotationError < 1e-3, "rotations %.3g degrees off", rotationError);
		TEST_CHECK(centerError < 1e-4, "centres %.3g of the extent off", centerError);
	}
	// 2. the joint refinement from a noisy state
	{
		REAL mergedExtent = 0;
		for (IIndex i = 0; i < numRing; ++i)
			for (IIndex j = 0; j < i; ++j)
				mergedExtent = MAXF(mergedExtent, norm(graph.centres[i] - graph.centres[j]));
		for (IIndex i = 0; i < numRing; ++i) {
			graph.centres[i] += RandomNormal(rng) * (0.02 * mergedExtent);
			graph.starScales[i] *= EXP(0.2 * std::normal_distribution<REAL>(0, 1)(rng));
		}
		graph.registered[7] = graph.registered[19] = false; // placed by the walk
		graph.starScales[11] = graph.starScales[23] = 0;    // least squares of their placed members
		graph.RefineJoint();
		for (IIndex i = 0; i < numImages; ++i)
			TEST_CHECK(graph.registered[i] == (i < numRing), "refinement: image %u placed %d after the walk", i, (int)graph.registered[i]);
		TEST_CHECK(graph.starScales[11] > 0 && graph.starScales[23] > 0, "refinement: the walk gave an unknown STAR no scale");
		const REAL centerError = CenterError(graph.centres), scaleError = ScaleError(graph.starScales);
		TEST_CHECK(centerError < 1e-6, "refinement: centres %.3g of the extent off", centerError);
		TEST_CHECK(scaleError < 1e-6, "refinement: STAR scales %.3g off", scaleError);
	}
	// 3. the prune
	{
		std::mt19937 pruneRng(4505);
		constexpr IIndex numPruneRing = 24;
		StarMergeGraphConfig prune;
		IIndex numPruneImages;
		const std::vector<Star> panStars(PruneStars(PruneCase::PAN, pruneRng, numPruneImages));
		StarMergeGraph kept(noPrune, numPruneImages, panStars), pruned(prune, numPruneImages, panStars);
		TEST_CHECK(kept.Solve() && kept.pruned.empty(), "pan: the merge without the prune failed or pruned");
		for (IIndex i = 0; i < numPruneImages; ++i)
			TEST_CHECK(kept.registered[i], "pan: image %u unregistered before the prune (%s)", i, StarMergeGraph::ToString(kept.reasons[i]));
		TEST_CHECK(pruned.Solve() && pruned.pruned == IIndexArr({24, 25, 26, 27}), "pan: the prune does not remove exactly the pan");
		for (IIndex i = 0; i < numPruneImages; ++i) {
			const bool isPan = i >= numPruneRing;
			TEST_CHECK(pruned.registered[i] != isPan && (!isPan || pruned.reasons[i] == StarMergeGraph::Unregistered::PRUNED), "pan: image %u registered %d", i, (int)pruned.registered[i]);
			TEST_CHECK(isPan || pruned.centres[i] == kept.centres[i], "pan: the prune moved the kept camera %u", i);
		}
		for (const PruneCase which : {PruneCase::ROGUE, PruneCase::RING}) {
			const std::vector<Star> controlStars(PruneStars(which, pruneRng, numPruneImages));
			StarMergeGraph control(prune, numPruneImages, controlStars);
			TEST_CHECK(control.Solve(), "prune control %d: the merge failed", (int)which);
			for (const IIndex image : control.pruned)
				TEST_CHECK(image >= numPruneRing, "prune control %d: the ring camera %u was pruned", (int)which, image);
		}
	}
	return scope.Pass("STARs merged to their true poses, the outlier dropped both ways, the images left out with their reasons; joint refinement from a noisy state; prune");
}
/*----------------------------------------------------------------*/


// ===============================================================================
// The method (MergeStars, Scene::ReconstructStarMerge)
// ===============================================================================

namespace {
// largest relative rotation error (degrees) and largest baseline direction error (degrees), against the first of the given images
void PoseErrors(const Scene& scene, const std::vector<Pose3D>& truth, const Indices& images, REAL& maxRotation, REAL& maxDirection)
{
	maxRotation = maxDirection = 0;
	for (size_t k = 1; k < images.size(); ++k) {
		const Pose3D expected(truth[images[k]] / truth[images[0]]), actual(scene.images[images[k]] / scene.images[images[0]]);
		maxRotation = MAXF(maxRotation, R2D(ACOS(ComputeAngle(Matrix3x3(expected.R), Matrix3x3(actual.R)))));
		maxDirection = MAXF(maxDirection, DirectionAngleDeg(expected.C, actual.C));
	}
}
} // namespace

// Ten synthetic images, matched, their poses removed.
// 1. MergeStars on given STARs: a main group of seven images whose STARs hold each other (the STAR of 6 also
//    image 7) and a "pan" of the three others, whose STARs hold each other and image 6, so that a pan STAR shares
//    two cameras with a main one at the most: the merge poses the main group at its true poses and the prune leaves
//    the pan centres unposed; two runs merge the same poses bit for bit; STARs that cannot be reconstructed fail
//    the merge.
// 2. Scene::Reconstruct with the star merge on, the STARs built from the matched pairs under a cap that binds:
//    every image is registered at its true pose.
bool StarMergePipelineTest()
{
	TestScope scope("StarMergePipelineTest");
	const ScopedTempDir temp("StarMergePipelineTest");
	TEST_CHECK(temp.IsValid(), "no temporary folder");
	constexpr IIndex numImages = 10;
	std::vector<Pose3D> truth;
	{
		Scene matched(2);
		MakeMatchedScene(matched, numImages, 2000);
		FOREACH(i, matched.images) {
			matched.images[i].fileName = temp(String::FormatString("image_%u.jpg", (unsigned)i));
			truth.push_back(matched.images[i]);
			matched.images[i].InvalidatePose();
		}
		matched.tracks.clear();
		matched.status.nTracks = matched.status.nCalibratedImages = 0;
		TEST_CHECK(matched.Save(temp("matched.sfm")), "the matched scene was not saved");
	}
	// 1. the merge of given STARs, in the order of the membership: by size descending, then by centre descending
	{
		StarMembership membership;
		membership.stars.push_back({6, 0, 1, 2, 3, 4, 5, 7});
		for (IIndex c = 6; c-- > 0; ) {
			IIndexArr& star = membership.stars.emplace_back();
			star.push_back(c);
			for (IIndex m = 0; m < 7; ++m)
				if (m != c)
					star.push_back(m);
		}
		membership.stars.push_back({9, 6, 7, 8});
		membership.stars.push_back({8, 6, 7, 9});
		membership.stars.push_back({7, 6, 8, 9});
		const ReconstructionConfig config = ExactIntrinsicsConfig();
		Scene scene(2), second(2);
		TEST_CHECK(scene.Load(temp("matched.sfm")) && second.Load(temp("matched.sfm")), "the matched scene did not load");
		TEST_CHECK(MergeStars(scene, config, membership), "the merge failed");
		for (IIndex i = 0; i < numImages; ++i)
			TEST_CHECK(scene.images[i].HasPose() == (i < 7), "image %u posed %d by the merge (the main group is, the pan is pruned)", i, (int)scene.images[i].HasPose());
		REAL maxRotation, maxDirection;
		PoseErrors(scene, truth, {0, 1, 2, 3, 4, 5, 6}, maxRotation, maxDirection);
		TEST_CHECK(maxRotation < 1 && maxDirection < 5, "merged poses: relative rotations %.3g and baseline directions %.3g degrees off", maxRotation, maxDirection);
		TEST_CHECK(MergeStars(second, config, membership), "the second merge failed");
		for (IIndex i = 0; i < 7; ++i)
			TEST_CHECK(static_cast<const Pose3D&>(second.images[i]) == static_cast<const Pose3D&>(scene.images[i]), "the merged pose of image %u differs between two runs", i);
		ReconstructionConfig unusable(config);
		unusable.initCfg.minViews = 100; // no STAR can be initialized
		TEST_CHECK(!MergeStars(second, unusable, membership), "a merge without a usable STAR succeeded");
	}
	// 2. the method end to end
	ReconstructionConfig config;
	config.starMergeCfg.enabled = true;
	config.starMergeCfg.maxNeighbours = 6;
	config.tripletFilterCfg.enabled = false; // synthetic pairs carry no triplet scores
	config.importCfg.focalLength = 400;
	config.baIntrinsicFlags = ReconstructionConfig::INTRINSIC_NONE;
	config.featuresCfg.useCUDA = config.matchCfg.useCUDA = false;
	config.thAlignGPS = 0;
	Scene result(2);
	{
		LogCapture log(2); // under the level Reconstruct saves its debug scenes at
		TEST_CHECK(result.Reconstruct(temp("matched.sfm"), config), "the star merge failed");
		TEST_CHECK(log.Contains("STAR membership: 10 STARs") && log.Contains("Star merge: 10/10 local reconstructions usable"), "the reconstruction did not go through the STARs of the ten images");
	}
	TEST_CHECK(result.status.nCalibratedImages == numImages && result.status.nTracks > 100, "%u of %u images registered, %u tracks", result.status.nCalibratedImages, numImages, result.status.nTracks);
	REAL maxRotation, maxDirection;
	PoseErrors(result, truth, {0, 1, 2, 3, 4, 5, 6, 7, 8, 9}, maxRotation, maxDirection);
	TEST_CHECK(maxRotation < 1 && maxDirection < 5, "final poses: relative rotations %.3g and baseline directions %.3g degrees off", maxRotation, maxDirection);
	return scope.Pass("given STARs merged, the pan pruned, bit for bit twice; from the matched pairs 10/10 registered, relative rotations within %.3g degrees", maxRotation);
}
/*----------------------------------------------------------------*/


// ===============================================================================
// The two-view corroboration of the weak-image filter (WeakImageFilterConfig::maxCorroborationAngle)
// ===============================================================================

// A core of four views and a camera 0.1 degrees along the arc from camera 3: its exact two-view tracks with it
// triangulate under the filter's 1.5 degrees, and its verified pairs reach the core cameras 2 and 3. Without
// corroboration the camera is removed; two verified pairs that agree with its pose keep it, while a single one,
// a contradicting, a thin or an invalid one do not.
bool StarCorroborationTest()
{
	TestScope scope("StarCorroborationTest");
	const auto BuildScene = []() {
		ArcScene arc(5, 20261026);
		arc.Place(4, 3 * ArcScene::STEP + REAL(0.1));
		arc.Tracks({0, 1, 2, 3}, 150);
		arc.Tracks({3, 4}, 40);
		arc.Pair(2, 4, 100, {0, 0, 0, true});
		arc.Pair(3, 4, 100, {0, 0, 0, true});
		TriangulateTracks(arc.scene, false, 4.f, 0.01f); // keeps the low-parallax inliers the filter judges
		return arc.scene;
	};
	const auto CheckResult = [&scope](const Scene& scene, const RemovedImages& removed, bool kept, const char* label) {
		for (IIndex id = 0; id < 5; ++id)
			TEST_CHECK(scene.images[id].IsValid() == (id < 4 || kept), "%s: camera %u valid %d", label, id, (int)scene.images[id].IsValid());
		TEST_CHECK(scene.status.nCalibratedImages == (kept ? 5u : 4u) && removed.all.size() == (kept ? 0u : 1u) &&
			(kept || removed.all[0] == 4) && removed.contradicting.empty(), "%s: the account of the removed images", label);
		return true;
	};
	WeakImageFilterConfig filterCfg;
	filterCfg.minObservationArea = 0.f;
	{
		Scene scene = BuildScene();
		// the fixture poses the problem: the core has four-view support and every track of the camera is a genuine
		// two-view inlier under the filter's angle
		TEST_CHECK(scene.tracks.size() == 190, "fixture: %u tracks after triangulation (190 expected)", scene.tracks.size());
		FOREACH(t, scene.tracks) {
			const Track& track = scene.tracks[t];
			TEST_CHECK(track.numInliers == (t < 150 ? 4 : 2) && (t < 150 || R2D(track.ComputeMaxAngleBetweenRays(scene.images)) < filterCfg.minTriangulationAngle),
				"fixture: track %u does not establish the low-parallax camera", t);
		}
		if (!CheckResult(scene, FilterWeaklyConnectedImages(scene, filterCfg), false, "no corroboration"))
			return false;
	}
	filterCfg.maxCorroborationAngle = 5.f;
	enum class Witness { TWO, ONE, CONTRADICTING, THIN, INVALID };
	const struct { Witness kind; const char* label; } cases[] = {
		{Witness::TWO, "two pairs that agree"},
		{Witness::ONE, "a single pair"},
		{Witness::CONTRADICTING, "the second pair contradicts the pose"},
		{Witness::THIN, "the second pair under the inlier floor"},
		{Witness::INVALID, "the second pair without a valid weight"},
	};
	for (const auto& c : cases) {
		Scene scene = BuildScene();
		switch (c.kind) {
		case Witness::TWO: break;
		case Witness::ONE: scene.pairs.RemoveLast(); break;
		case Witness::CONTRADICTING: scene.pairs.back().relativePose = ArcScene::Pose(3 * ArcScene::STEP + REAL(20.1)) / scene.images[3]; break;
		case Witness::THIN: scene.pairs.back().weightedInliers = 14.f; break;
		case Witness::INVALID: scene.pairs.back().weightConnectivity = 0.f; break;
		}
		const bool kept = c.kind == Witness::TWO;
		if (!CheckResult(scene, FilterWeaklyConnectedImages(scene, filterCfg), kept, c.label))
			return false;
		if (kept)
			FOREACH(t, scene.tracks)
				TEST_CHECK(scene.tracks[t].numInliers == (t < 150 ? 4 : 2), "the kept camera lost its observation of track %u", t);
	}
	return scope.Pass("without corroboration the low-parallax camera is removed; only two valid pairs that agree with its pose keep it");
}
/*----------------------------------------------------------------*/

} // namespace SFM
