/*
 * TestsSFMCalibration.cpp
 *
 * Copyright (c) 2014-2025 SEACAVE
 *
 * Author(s):
 *
 *      cDc <cdc.seacave@gmail.com>
 *
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU Affero General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU Affero General Public License for more details.
 *
 * You should have received a copy of the GNU Affero General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 *
 *
 * Additional Terms:
 *
 *      You are required to preserve legal notices and author attributions in
 *      that material or in the Appropriate Legal Notices displayed by works
 *      containing it.
 */

#include "../../libs/SFM.h"
#include "../../libs/SFM/GlobalRotationAveraging.h"
#include "../../libs/SFM/GlobalScaleAveraging.h"
#include "../../libs/SFM/GlobalTranslationAveraging.h"
#include "../../libs/Math/DisjointSet.h"
#include "../../libs/SFM/RobustAveraging.h"
#include "../../libs/SFM/PairsWeighting.h"
#include "../../libs/SFM/ViewGraphCalibrator.h"
#include "../../libs/SFM/BundleAdjustment.h"
#include "../../libs/SFM/SceneCluster.h"
#include "../../libs/SFM/SceneBlocks.h"
#include "../../libs/SFM/GlobalAlignment.h"
#include "../../libs/SFM/PoseLink.h"
#include "../../libs/SFM/Link2D3D.h"
#include "../../libs/SFM/Triangulation.h"
#include "../../libs/SFM/MatchGeometric.h"
#include "../../libs/SFM/LensFit.h"
#include "../../libs/SFM/RoMa2Matcher.h"
#include "../../libs/SFM/FlexGlueMatcher.h"
#include "../../libs/Math/Camera/CameraUndistort.h"
#include "../../libs/SFM/InterfaceMVS.h"
#include "../../libs/MVS.h"
#include <nlohmann/json.hpp>
#include "Tests.h"
#include "TestsSFMFramework.h"
#include <filesystem>
#include <chrono>
#include <random>
#include <future>
#include <thread>
#include <functional>


// D E F I N E S ///////////////////////////////////////////////////


// S T R U C T S ///////////////////////////////////////////////////

DEFINE_LOG_NAME(lt, _T("TestSFM "));

namespace SFM {

// The two-view fixture of the inlier tests through a lens: a 640x480 camera at f 400 with a barrel
// lens it knows (LENS_INLIER_K1: 44 px at the corner), and a second view turned
// LENS_INLIER_YAW_DEG about the vertical and moved 0.3 sideways, so that a point near the edge of
// one image lands near the centre of the other and the lens displaces it differently in each --
// what bends the epipolar line. The points sit on a 16x12 grid of the first image at depths 4-7;
// each one whose exact projection lands at least LENS_INLIER_MARGIN px inside the second image is
// kept, as one keypoint in each image under the same index.
constexpr REAL LENS_INLIER_K1 = REAL(-0.08);
constexpr REAL LENS_INLIER_YAW_DEG = REAL(15);
constexpr int LENS_INLIER_MARGIN = 8;
// a keypoint of the first image this far out of its corner radius counts as a corner match
constexpr REAL LENS_INLIER_CORNER_SHARE = REAL(0.75);
// the epipolar bar the keyframe matcher is called with in the test below, pixels
constexpr float LENS_INLIER_GEOMETRIC_BAR = 2.f;

static void MakeLensInlierScene(Scene& scene)
{
	const int width = 640, height = 480;
	PinholeCamera* const camera = new PinholeCamera(cv::Size(width, height),
		REAL(400), REAL(400), REAL(width - 1)/2, REAL(height - 1)/2);
	camera->trustIntrinsics = true;
	camera->SetDistortion(LENS_INLIER_K1, 0, 0, 0);
	scene.cameras.emplace_back(camera);
	const REAL yaw = D2R(LENS_INLIER_YAW_DEG);
	Pose3D poseA, poseB;
	poseA.R = Matrix3x3::IDENTITY;
	poseA.C = Point3(0, 0, 0);
	poseB.R = Matrix3x3(COS(yaw), 0, -SIN(yaw), 0, 1, 0, SIN(yaw), 0, COS(yaw));
	poseB.C = Point3(REAL(0.3), 0, 0);
	scene.images.emplace_back((IIndex)0, String("0.jpg"), poseA, (IIndex)0, scene.cameras[0]);
	scene.images.emplace_back((IIndex)1, String("1.jpg"), poseB, (IIndex)0, scene.cameras[0]);
	Image& imgA = scene.images[0];
	Image& imgB = scene.images[1];
	constexpr int gridX = 16, gridY = 12;
	for (int gy = 0; gy < gridY; ++gy) {
		for (int gx = 0; gx < gridX; ++gx) {
			const Point2 ptA(
				LENS_INLIER_MARGIN + gx*REAL(width - 1 - 2*LENS_INLIER_MARGIN)/(gridX - 1),
				LENS_INLIER_MARGIN + gy*REAL(height - 1 - 2*LENS_INLIER_MARGIN)/(gridY - 1));
			// camera A sits at the origin unrotated: its ray, which Unproject leaves at z = 1, scaled to the depth
			const REAL depth = REAL(4) + REAL((gx*5 + gy*3) % 7)*REAL(0.5);
			const Point3 X(imgA.Ray(ptA)*depth);
			const auto [ptB, valid] = imgB.ProjectPoint(X);
			if (!valid ||
				ptB.x < LENS_INLIER_MARGIN || ptB.x > width - 1 - LENS_INLIER_MARGIN ||
				ptB.y < LENS_INLIER_MARGIN || ptB.y > height - 1 - LENS_INLIER_MARGIN)
				continue;
			imgA.keypoints.emplace_back((float)ptA.x, (float)ptA.y, 10.f);
			imgB.keypoints.emplace_back((float)ptB.x, (float)ptB.y, 10.f);
		}
	}
}

// the keypoints of the first image of MakeLensInlierScene that lie in its corners
static std::vector<uint32_t> LensInlierCorners(const Image& img)
{
	const PinholeCamera& camera = *static_cast<const PinholeCamera*>(img.pCamera);
	const REAL cornerRadius = norm(Point2(camera.cx, camera.cy));
	std::vector<uint32_t> corners;
	FOREACH(i, img.keypoints)
		if (norm(Point2(img.keypoints[i].pt.x - camera.cx, img.keypoints[i].pt.y - camera.cy)) >= LENS_INLIER_CORNER_SHARE*cornerRadius)
			corners.push_back((uint32_t)i);
	return corners;
}

// The pixel Sampson distance of a correspondence to a fundamental matrix, x2^T F x1 over its gradient
static double PixelSampsonDistance(const Matrix3x3& F, const Point2f& ptA, const Point2f& ptB)
{
	const Eigen::Matrix3d M = F; // implicit TMatrix<double,3,3> -> Eigen::Matrix3d, as MatchGeometric.cpp reads E
	const Eigen::Vector3d a(ptA.x, ptA.y, 1.0), b(ptB.x, ptB.y, 1.0);
	const Eigen::Vector3d Ma(M*a), Mtb(M.transpose()*b);
	return ABS(b.dot(Ma))/SQRT(Ma.x()*Ma.x() + Ma.y()*Ma.y() + Mtb.x()*Mtb.x() + Mtb.y()*Mtb.y());
}

constexpr double LENS_REVERIFY_WRONG_SHIFT = 8.0;
// a dense sample within this share of the corner radius of the centre is a central one: the lens
// moves it about 2 px at most there (LENS_INLIER_K1), so the pinhole and the true geometry agree on it
constexpr REAL LENS_REVERIFY_CENTRAL_SHARE = REAL(0.4);
// where a dense sample is drawn from its keypoint of A, in pixels along each axis: a central one
// between the grid points, a corner one toward the image corner, where the lens bends the pinhole
// epipolar line the most and inside the LENS_INLIER_MARGIN the keypoints keep from the edges
constexpr REAL LENS_REVERIFY_CENTRAL_OFFSET = REAL(12);
constexpr REAL LENS_REVERIFY_CORNER_OFFSET = REAL(6);

// The lens fixture with the guided matches (every keypoint of A matched to its own index in B) and the keypoints of A's corners, which
// the matching tests below share
struct LensInlierFixture {
	Scene scene;
	std::vector<uint32_t> corners;
	std::vector<DMatch> guided;

	LensInlierFixture()
	{
		MakeLensInlierScene(scene);
		corners = LensInlierCorners(scene.images[0]);
		FOREACH(i, scene.images[0].keypoints)
			guided.emplace_back((uint32_t)i, (uint32_t)i);
	}
};

// The inlier tests of a RoMa2 pair through a lens (SampsonTest): on two views through a barrel lens the camera knows, every guided
// match on the true geometry is a sparse inlier, the corner ones included, while the pixel fundamental matrix of the same geometry,
// composed without the lens, puts the corner ones past the matcher's epipolar bar
static bool CheckDenseLensInliers(const TestScope& scope)
{
	LensInlierFixture fx;
	Image& imgA = fx.scene.images[0];
	Image& imgB = fx.scene.images[1];
	MatchConfig matchCfg;
	PairsMatcher matcher(fx.scene, matchCfg);
	DenseMatchConfig config;
	// an admitted pair with no inlier cells: no dense fill, the guided matches alone are fitted and classified
	PairVerdict verdict;
	verdict.admitted = true;
	ImagePair pair(0, 1);
	ArmPair(pair, fx.scene);
	DenseMatches dense;
	constexpr int warpSize = 64;
	TEST_CHECK(AssemblePairDense(matcher, imgA, imgB, verdict, fx.guided, config, warpSize, pair, dense), "the pair was not assembled");
	TEST_CHECK(pair.outlierMatches.empty() && pair.GetNumFilteredInliers() == fx.guided.size(), "%u of the %u matches on the true geometry are inliers, %u rejected",
		pair.GetNumFilteredInliers(), (unsigned)fx.guided.size(), (unsigned)pair.outlierMatches.size());
	double worst = 0;
	for (uint32_t i : fx.corners)
		worst = MAXF(worst, PixelSampsonDistance(pair.F.value(), imgA.keypoints[i].pt, imgB.keypoints[i].pt));
	TEST_CHECK(worst > (double)matchCfg.maxEpipolarError, "the corner matches lie within %.2f px of the pixel F, the fixture does not bend the epipolar lines past the %.1f px bar",
		worst, matchCfg.maxEpipolarError);
	VERBOSE("LensMatchingTest: %u corner matches kept through the lens, up to %.1f px off the pixel F", (unsigned)fx.corners.size(), worst);
	return true;
}

// The keyframe extractor's geometric match through a lens (MatchFeaturesGeometric): on the same two views, with exact tracked guesses
// and a unique descriptor per correspondence, every corner correspondence is matched, while its pixel Sampson distance to the pixel F
// the match estimates exceeds the bar the match is held to
static bool CheckKeyframeMatchThroughLens(const TestScope& scope)
{
	LensInlierFixture fx;
	Image& imgA = fx.scene.images[0];
	Image& imgB = fx.scene.images[1];
	const int numPoints = (int)imgA.keypoints.size();
	constexpr int descBytes = 32;
	imgA.descriptors.create(numPoints, descBytes, CV_8U);
	imgB.descriptors.create(numPoints, descBytes, CV_8U);
	for (int i = 0; i < numPoints; ++i) {
		std::mt19937 descRng(0x5EEDu ^ (unsigned)i);
		for (int b = 0; b < descBytes; ++b) {
			const uint8_t byte = (uint8_t)(descRng() & 0xFF);
			imgA.descriptors.at<uint8_t>(i, b) = byte;
			imgB.descriptors.at<uint8_t>(i, b) = byte;
		}
	}
	std::vector<Point2f> tracked1(numPoints), tracked2(numPoints);
	std::vector<uchar> trackStatus(numPoints, 1);
	for (int i = 0; i < numPoints; ++i) {
		tracked1[i] = imgA.keypoints[i].pt;
		tracked2[i] = imgB.keypoints[i].pt;
	}
	MatchConfig matchCfg;
	matchCfg.minMatches = 30;
	matchCfg.maxEpipolarError = 4.f;
	matchCfg.matchRatio = 0.9f;
	matchCfg.descriptorsAreBinary = true;
	matchCfg.minTriangulationAngle = 0.f;
	matchCfg.reprojThreshold = 0.f;
	matchCfg.epipoleFilterThreshold = 0.f;
	PairsMatcher matcher(fx.scene, matchCfg);
	ImagePair pair(0, 1);
	TEST_CHECK(MatchFeaturesGeometric(matcher, imgA, imgB, tracked1, tracked2, trackStatus, pair, LENS_INLIER_GEOMETRIC_BAR), "no geometry was estimated");
	std::unordered_set<uint32_t> matched;
	for (const DMatch& m : pair.matches)
		if (m.queryIdx == m.trainIdx)
			matched.insert(m.queryIdx);
	unsigned numCornersMatched = 0;
	double worst = 0;
	for (uint32_t i : fx.corners) {
		numCornersMatched += (unsigned)matched.count(i);
		worst = MAXF(worst, PixelSampsonDistance(pair.F.value(), imgA.keypoints[i].pt, imgB.keypoints[i].pt));
	}
	TEST_CHECK(numCornersMatched == fx.corners.size(), "%u of the %u corner correspondences matched", numCornersMatched, (unsigned)fx.corners.size());
	TEST_CHECK(worst > (double)LENS_INLIER_GEOMETRIC_BAR, "the corner correspondences lie within %.2f px of the pixel epipolar geometry, the fixture does not exercise the lens", worst);
	VERBOSE("LensMatchingTest: %u corner correspondences matched through the lens, up to %.1f px off the pixel F", numCornersMatched, worst);
	return true;
}

// A RoMa2 pair matched through the pinhole and re-verified once its camera knows its lens: on the lens fixture, classified at matching
// through the pinhole geometry of the true pose (the verdict's, which stands when the union fit is refused), the guided matches at the
// corners the pinhole rejected are on the true geometry and come back as sparse inliers, and the dense samples the pinhole bar let
// through off the true geometry (placed on the pinhole epipolar line, LENS_REVERIFY_WRONG_SHIFT px or more from the true position) are
// dropped while the true dense samples stay
static bool CheckReverifyThroughLens(const TestScope& scope)
{
	LensInlierFixture fx;
	Scene& scene = fx.scene;
	PinholeCamera& camera = *static_cast<PinholeCamera*>(scene.cameras[0]);
	const PinholeCamera truth(camera); // the true lens, which projects the dense samples below
	camera.SetDistortion(0, 0, 0, 0);   // the matching sees a pinhole
	Image& imgA = scene.images[0];
	Image& imgB = scene.images[1];
	MatchConfig matchCfg;
	PairsMatcher matcher(scene, matchCfg);
	DenseMatchConfig config;
	matcher.SetDense(NULL, config);
	// the matching keeps the pinhole geometry of the true pose: its own union fit, refused here by an estimator asking for more inliers
	// than the pair has, would absorb the lens into a pose degrees off whose epipolar lines pass within a pixel of every corner match
	// (3.8 deg and 0.96 px at LENS_INLIER_K1), leaving nothing for the lens to regain
	MatchConfig matchCfgPinhole(matchCfg);
	matchCfgPinhole.minMatches = (unsigned)fx.guided.size() + 1;
	PairsMatcher matcherPinhole(scene, matchCfgPinhole);
	PairVerdict verdict;
	verdict.admitted = true;
	ImagePair pair(0, 1);
	ArmPair(pair, scene);
	DenseMatches unused;
	constexpr int warpSize = 64;
	TEST_CHECK(AssemblePairDense(matcherPinhole, imgA, imgB, verdict, fx.guided, config, warpSize, pair, unused), "the pair was not assembled through the pinhole");
	const size_t numRejected = pair.outlierMatches.size();
	TEST_CHECK(numRejected >= 4, "the pinhole rejected only %u true matches, the fixture does not exercise the lens", (unsigned)numRejected);
	// the dense segment as a pinhole bar leaves it: true samples between the central grid points, and at the corners samples drawn toward
	// the image corner and moved onto the pinhole epipolar line, off the true position
	DenseMatches dense;
	unsigned numTrueDense = 0;
	FOREACH(i, imgA.keypoints) {
		const Point2f& kA = imgA.keypoints[i].pt;
		const bool corner = std::find(fx.corners.begin(), fx.corners.end(), (uint32_t)i) != fx.corners.end();
		const Point2 ptA(corner ?
			Point2(kA.x + (kA.x < camera.cx ? -LENS_REVERIFY_CORNER_OFFSET : LENS_REVERIFY_CORNER_OFFSET),
			       kA.y + (kA.y < camera.cy ? -LENS_REVERIFY_CORNER_OFFSET : LENS_REVERIFY_CORNER_OFFSET)) :
			Point2(kA.x + LENS_REVERIFY_CENTRAL_OFFSET, kA.y + LENS_REVERIFY_CENTRAL_OFFSET));
		if (!Image8U::isInside(Point2f((float)ptA.x, (float)ptA.y), imgA.GetSize()))
			continue; // off the edge of A
		const Point3 X(truth.Unproject(ptA)*REAL(5)); // camera A at the origin unrotated
		const auto [ptBtrue, valid] = truth.Project(imgB.R*(X - imgB.C));
		if (!valid || !Image8U::isInside(Point2f((float)ptBtrue.x, (float)ptBtrue.y), imgB.GetSize()))
			continue;
		Point2f ptB((float)ptBtrue.x, (float)ptBtrue.y);
		if (corner) {
			// onto the epipolar line of the pinhole F the pair holds
			const Eigen::Matrix3d F = pair.F.value();
			const Eigen::Vector3d l(F*Eigen::Vector3d(ptA.x, ptA.y, 1.0));
			const double d = (l.x()*ptB.x + l.y()*ptB.y + l.z())/(l.x()*l.x() + l.y()*l.y());
			const Point2f moved((float)(ptB.x - d*l.x()), (float)(ptB.y - d*l.y()));
			if (norm(moved - ptB) < LENS_REVERIFY_WRONG_SHIFT)
				continue;
			ptB = moved;
		} else if (norm(Point2(ptA.x - camera.cx, ptA.y - camera.cy)) < LENS_REVERIFY_CENTRAL_SHARE*norm(Point2(camera.cx, camera.cy))) {
			++numTrueDense;
		} else {
			continue; // neither central nor a corner: left out
		}
		dense.pointsA.emplace_back((float)ptA.x, (float)ptA.y);
		dense.pointsB.push_back(ptB);
		dense.confidences.push_back(0.5f);
	}
	const unsigned numWrongDense = (unsigned)dense.pointsA.size() - numTrueDense;
	TEST_CHECK(numTrueDense >= 4 && numWrongDense >= 2, "%u true and %u wrong dense samples, too few to judge", numTrueDense, numWrongDense);
	std::unordered_map<PairIdx::PairIndex, IIndex> pairIndexMap;
	StorePairDense(scene, pairIndexMap, std::move(pair), dense, warpSize);
	// now the camera knows its lens, and the pair is verified again through it
	camera.SetDistortion(LENS_INLIER_K1, 0, 0, 0);
	matcher.ComputeRelativePoses(true, false, {scene.cameras[0]});
	const ImagePair& stored = scene.pairs[0];
	TEST_CHECK(stored.GetNumFilteredInliers() == fx.guided.size(), "%u of the %u true matches are sparse inliers through the lens", stored.GetNumFilteredInliers(), (unsigned)fx.guided.size());
	TEST_CHECK(stored.outlierMatches.empty(), "%u matches are still outliers through the lens, where every true match is an inlier and every wrong dense sample dropped", (unsigned)stored.outlierMatches.size());
	TEST_CHECK(stored.matches.size() == stored.GetNumTrackFormingMatches(), "%u matches past the track-forming ones", (unsigned)stored.matches.size() - stored.GetNumTrackFormingMatches());
	TEST_CHECK(stored.GetNumDenseInliers() == numTrueDense && HasDensePartition(scene, stored), "%u dense samples kept, expected the %u true ones of the %u (partition %s)",
		stored.GetNumDenseInliers(), numTrueDense, numTrueDense + numWrongDense, HasDensePartition(scene, stored) ? "kept" : "broken");
	for (unsigned k = 0; k < stored.GetNumDenseInliers(); ++k) {
		const Point2f& ptA = imgA.keypoints[stored.matches[stored.GetNumFilteredInliers() + k].queryIdx].pt;
		TEST_CHECK(norm(Point2(ptA.x - camera.cx, ptA.y - camera.cy)) < LENS_REVERIFY_CENTRAL_SHARE*norm(Point2(camera.cx, camera.cy)),
			"a dense sample off the true geometry was kept at (%.1f, %.1f)", ptA.x, ptA.y);
	}
	VERBOSE("LensMatchingTest: %u true matches regained, %u wrong dense samples dropped", (unsigned)numRejected, numWrongDense);
	return true;
}

// The matchers and the re-verification through a lens the camera knows, on one fixture of two views through a barrel lens (the second
// turned 15 degrees and moved 0.3 sideways, so that a point near the edge of one image lands near the centre of the other):
// - the inlier tests of a RoMa2 pair: every guided match on the true geometry is a sparse inlier, the corner ones included, while
//   the pixel fundamental matrix of the same geometry, composed without the lens, puts the corner ones past the matcher's epipolar bar;
// - the keyframe extractor's geometric match: every corner correspondence is matched though it lies past the bar of the pixel geometry;
// - the re-verification once the camera knows its lens: the guided matches at the corners the pinhole rejected come back as sparse
//   inliers, and the dense samples the pinhole bar let through off the true geometry are dropped while the true ones stay.
bool LensMatchingTest()
{
	TestScope scope("LensMatchingTest");
	{
		LensInlierFixture fx;
		TEST_CHECK(fx.corners.size() >= 4, "only %u correspondences in A's corners, the fixture does not reach the lens", (unsigned)fx.corners.size());
	}
	if (!CheckDenseLensInliers(scope) || !CheckKeyframeMatchThroughLens(scope) || !CheckReverifyThroughLens(scope))
		return false;
	return scope.Pass("the inlier tests, the keyframe match and the re-verification through the lens");
}

namespace {

// One synthetic camera of the calibration scenes: its frame, focal and TRUE lens
struct LensTestCamera {
	int width, height;
	REAL focal, k1, k2;
};
// A: a strong barrel lens, 164 px at the corner; B: another device, a mild pincushion of 22 px; P: A's frame without
// a lens; PINCUSHION: A's frame through a pincushion of +160 px at the corner (k1 alone)
const LensTestCamera LENS_TEST_A{1920, 1080, REAL(1400), REAL(-0.20), REAL(0.05)};
const LensTestCamera LENS_TEST_B{1280, 960, REAL(900), REAL(0.06), REAL(-0.03)};
const LensTestCamera LENS_TEST_P{1920, 1080, REAL(1400), REAL(0), REAL(0)};
const LensTestCamera LENS_TEST_PINCUSHION{1920, 1080, REAL(1400), REAL(0.37664), REAL(0)};

// The focal a camera of a lens scene is given, and whether it is trusted (a calibration, a forced focal) or not (an EXIF
// 35 mm-equivalent focal, the import's default)
struct LensTestGiven {
	REAL focalScale; // the given focal, a scale of the true one
	bool trusted;
};

enum class LensTestMotion {
	TURN,   // the second view turns 10-30 deg about a near-vertical axis and moves 0.2-0.8 sideways: the lens shows
	FORWARD // it moves 0.5-1.5 along the optical axis rolling 6-10 deg about it: the lens moves points along the epipolar lines, and hides
};
struct LensTestPairs {
	unsigned cameraA, cameraB; // indices into the cameras given to BuildLensTestScene
	LensTestMotion motion;
	unsigned count;
};
constexpr unsigned LENS_TEST_POINTS = 400;                   // correspondences a pair is drawn with, before its verification
constexpr unsigned LENS_TEST_ATTEMPTS = 40*LENS_TEST_POINTS; // points tried for them
constexpr REAL LENS_TEST_NOISE_PX = REAL(0.5);               // Gaussian noise of every measured position, pixels
constexpr REAL LENS_TEST_OUTLIER_SHARE = REAL(0.05);         // share of a pair's second-view positions replaced by random ones
constexpr unsigned LENS_TEST_RADII = 64;                     // radii the displacement curves are compared at
constexpr REAL LENS_TEST_REACH_PERCENTILE = REAL(0.99);      // a camera's reach: this quantile of its matched keypoints' radii
// the bars: within the reach of its matches a lens is recovered to 2 px (1.2% of the 164 px lens; the stage's worst over
// the scenes of CalibrationSyntheticTest is 0.8 px), and a focal to 1% (its worst is 0.2%)
constexpr REAL LENS_TEST_MAX_ERROR_PX = REAL(2);
constexpr REAL LENS_TEST_FOCAL_MAX_ERROR = REAL(0.01);

// A rotation of `deg` degrees about `axis` (normalized here), Rodrigues
Matrix3x3 LensTestRotation(Point3 axis, REAL deg)
{
	axis = normalized(axis);
	const REAL a = D2R(deg), c = COS(a), s = SIN(a), t = REAL(1) - c;
	return Matrix3x3(
		t*axis.x*axis.x + c,        t*axis.x*axis.y - s*axis.z, t*axis.x*axis.z + s*axis.y,
		t*axis.x*axis.y + s*axis.z, t*axis.y*axis.y + c,        t*axis.y*axis.z - s*axis.x,
		t*axis.x*axis.z - s*axis.y, t*axis.y*axis.z + s*axis.x, t*axis.z*axis.z + c);
}

// A synthetic capture whose lenses only its pairs can tell: for every entry of `pairs`, `count`
// two-view setups of their own (two images each), LENS_TEST_POINTS points 3-15 m in front of the
// first view projected into both through the TRUE lenses, with `noisePx` of Gaussian noise and
// `outlierShare` of the second view's positions replaced by random ones. The scene's cameras carry
// the true focal times `givenFocalScale` (1: the true focal) and the true centre, trust them and have
// NO lens, and every pair is verified through that pinhole exactly as the matching verifies it
// (PairsMatcher::GeometricFilter at the default MatchConfig); a pair that fails is not stored. A
// stored pair weighs its inlier count (unit quality factors, triplet 0.75). truePoses receives each
// stored pair's true relative pose (x2 = R x1 + t), keyed by the pair's image IDs: neither the order
// the pairs are built in (a pair that fails leaves a gap) nor their position in scene.pairs
// (ComputePairsWeights sorts them) names a pair. `given`, where not empty, gives each camera its own focal scale and kind
// instead: an untrusted camera's pairs are verified through F, as the matching verifies them.
// Every draw is made from the raw output of the std::mt19937, whose sequence the standard fixes, and
// not through std::uniform_real_distribution or std::normal_distribution, whose algorithms are each
// standard library's own: so that every platform the suite runs on draws the same scene, to the
// rounding of its own log and cos. Each draw is a statement of its own, since C++ leaves the order in
// which a call's arguments are evaluated unspecified.
void BuildLensTestScene(Scene& scene, const std::vector<LensTestCamera>& cameras,
	const std::vector<LensTestPairs>& pairs, unsigned seed, std::unordered_map<PairIdx, Pose3D>& truePoses,
	REAL noisePx = LENS_TEST_NOISE_PX, REAL outlierShare = LENS_TEST_OUTLIER_SHARE, REAL givenFocalScale = REAL(1),
	const std::vector<LensTestGiven>& given = {})
{
	ASSERT(givenFocalScale > 0);
	ASSERT(given.empty() || given.size() == cameras.size()); // one entry per camera
	std::mt19937 rng(seed);
	// a uniform in [0, 1) at a double's precision: the top 27 bits of one output and the top 26 of the
	// next, a 53-bit integer scaled by 2^-53
	const auto Unit = [&]() {
		const uint64_t high = rng() >> 5;
		const uint64_t low = rng() >> 6;
		return std::ldexp((double)((high << 26) | low), -53);
	};
	const auto Uniform = [&](double a, double b) { return a + (b - a)*Unit(); };
	const auto Sign = [&]() { return Unit() < 0.5 ? -1.0 : 1.0; };
	// a standard normal by Box-Muller, its first uniform taken in (0, 1] so that its log is finite
	const auto Gauss = [&]() {
		const double u1 = 1.0 - Unit();
		const double u2 = Unit();
		return SQRT(-2.0*std::log(u1))*COS(2.0*M_PI*u2);
	};
	std::vector<PinholeCamera> truth;
	FOREACH(i, cameras) {
		const LensTestCamera& c = cameras[i];
		const REAL scale = given.empty() ? givenFocalScale : given[i].focalScale;
		PinholeCamera* const camera = new PinholeCamera(cv::Size(c.width, c.height),
			c.focal*scale, c.focal*scale, REAL(c.width - 1)/2, REAL(c.height - 1)/2);
		camera->trustIntrinsics = given.empty() || given[i].trusted;
		scene.cameras.emplace_back(camera);
		truth.push_back(PinholeCamera(cv::Size(c.width, c.height),
			c.focal, c.focal, REAL(c.width - 1)/2, REAL(c.height - 1)/2));
		truth.back().trustIntrinsics = true;
		truth.back().SetDistortion(c.k1, c.k2, 0, 0);
	}
	const auto Inside = [](const PinholeCamera& camera, const Point2& x) {
		return x.x >= 0 && x.y >= 0 && x.x <= camera.size.width - 1 && x.y <= camera.size.height - 1;
	};
	MatchConfig matchCfg;
	PairsMatcher matcher(scene, matchCfg);
	for (const LensTestPairs& spec : pairs) {
		const PinholeCamera& trueA = truth[spec.cameraA];
		const PinholeCamera& trueB = truth[spec.cameraB];
		for (unsigned n = 0; n < spec.count; ++n) {
			// the first view turned a little about a random axis at the origin, the second placed by the motion
			const double axisX = Gauss();
			const double axisY = Gauss();
			const double axisZ = Gauss();
			const double angle = Uniform(0, 5);
			const Matrix3x3 R1(LensTestRotation(Point3(axisX, axisY, axisZ), angle));
			Matrix3x3 Rrel;
			Point3 Crel;
			if (spec.motion == LensTestMotion::TURN) {
				const double tiltX = 0.2*Gauss();
				const double tiltZ = 0.2*Gauss();
				const double turnSign = Sign();
				const double turn = Uniform(10, 30);
				const double sideSign = Sign();
				const double side = Uniform(0.2, 0.8);
				const double rise = 0.05*Gauss();
				const double advance = 0.1*Gauss();
				Rrel = LensTestRotation(Point3(tiltX, 1, tiltZ), turnSign*turn);
				Crel = Point3(sideSign*side, rise, advance);
			} else {
				const double rollSign = Sign();
				const double roll = Uniform(6, 10);
				const double advance = Uniform(0.5, 1.5);
				Rrel = LensTestRotation(Point3(0, 0, 1), rollSign*roll);
				Crel = Point3(0, 0, advance);
			}
			Pose3D pose1, pose2;
			pose1.R = R1;
			pose1.C = Point3(0, 0, 0);
			pose2.R = Rrel*R1;
			pose2.C = R1.t()*Crel;
			// the points, through the first view's frustum, and their projections through the true lenses
			const double spread = (double)trueA.size.width/trueA.fx/1.3;
			std::vector<Point2f> xA, xB;
			for (unsigned attempt = 0; attempt < LENS_TEST_ATTEMPTS && xA.size() < LENS_TEST_POINTS; ++attempt) {
				const double z = Uniform(3, 15);
				const double x = Uniform(-0.75, 0.75)*spread*z;
				const double y = Uniform(-0.45, 0.45)*spread*z;
				const Point3 Xc(x, y, z);
				const Point3 X(pose1.R.t()*Xc + pose1.C);
				const auto [pA, okA] = trueA.Project(pose1.R*(X - pose1.C));
				const auto [pB, okB] = trueB.Project(pose2.R*(X - pose2.C));
				if (!okA || !okB || !Inside(trueA, pA) || !Inside(trueB, pB))
					continue;
				const double noiseAx = noisePx*Gauss();
				const double noiseAy = noisePx*Gauss();
				const double noiseBx = noisePx*Gauss();
				const double noiseBy = noisePx*Gauss();
				xA.emplace_back((float)(pA.x + noiseAx), (float)(pA.y + noiseAy));
				xB.emplace_back((float)(pB.x + noiseBx), (float)(pB.y + noiseBy));
			}
			const size_t numOutliers = (size_t)(outlierShare*(REAL)xA.size());
			for (size_t k = 0; k < numOutliers; ++k) {
				const double x = Uniform(0, trueB.size.width - 1);
				const double y = Uniform(0, trueB.size.height - 1);
				xB[k] = Point2f((float)x, (float)y);
			}
			// two images of their own, with no pose: the fit reads the pairs alone
			const IIndex id1 = (IIndex)scene.images.size(), id2 = id1 + 1;
			scene.images.emplace_back(id1, String::FormatString("%u.jpg", id1), Pose3D(), (IIndex)spec.cameraA, scene.cameras[spec.cameraA]);
			scene.images.emplace_back(id2, String::FormatString("%u.jpg", id2), Pose3D(), (IIndex)spec.cameraB, scene.cameras[spec.cameraB]);
			Image& img1 = scene.images[id1];
			Image& img2 = scene.images[id2];
			img1.InvalidatePose();
			img2.InvalidatePose();
			ImagePair pair(id1, id2);
			FOREACH(k, xA) {
				img1.keypoints.emplace_back(xA[k].x, xA[k].y, 1.f);
				img2.keypoints.emplace_back(xB[k].x, xB[k].y, 1.f);
				pair.matches.emplace_back((uint32_t)k, (uint32_t)k);
			}
			if (!matcher.GeometricFilter(img1, img2, pair))
				continue;
			pair.weightSpatial = pair.weightConnectivity = 1.f;
			pair.overlapArea = 1.f; // the coverage, a full factor of the composite weight
			pair.weightTriplet = 0.75f;
			truePoses.emplace(PairIdx(pair.ID1, pair.ID2), pose2 / pose1);
			scene.pairs.emplace_back(std::move(pair));
		}
	}
}

// The worst difference, pixels, between a fitted lens's undistortion displacement (at the camera's own
// focal) and the true one's (at the true focal) over the radii a camera's matched keypoints reach (their
// LENS_TEST_REACH_PERCENTILE quantile), at LENS_TEST_RADII radii from the centre
REAL LensCurveError(const Scene& scene, unsigned idxCamera, const LensTestCamera& lens)
{
	const PinholeCamera& camera = *static_cast<const PinholeCamera*>(scene.cameras[idxCamera]);
	std::vector<REAL> radii;
	for (const ImagePair& pair : scene.pairs) {
		for (unsigned k = 0; k < pair.GetNumFilteredInliers(); ++k) {
			const DMatch& m = pair.matches[k];
			for (const auto& [imageID, featureID] : {std::make_pair(pair.ID1, m.queryIdx), std::make_pair(pair.ID2, m.trainIdx)})
				if (scene.images[imageID].pCamera == scene.cameras[idxCamera])
					radii.push_back(norm(Point2(scene.images[imageID].keypoints[featureID].pt.x - camera.cx,
						scene.images[imageID].keypoints[featureID].pt.y - camera.cy)));
		}
	}
	ASSERT(!radii.empty());
	std::sort(radii.begin(), radii.end());
	const REAL reach = radii[(size_t)(LENS_TEST_REACH_PERCENTILE*(radii.size() - 1))];
	REAL worst = 0;
	for (unsigned i = 0; i <= LENS_TEST_RADII; ++i) {
		const REAL r = reach*i/LENS_TEST_RADII;
		worst = MAXF(worst, ABS(LensDisplacement(camera.fx, camera.k1, camera.k2, r) - LensDisplacement(lens.focal, lens.k1, lens.k2, r)));
	}
	return worst;
}
} // namespace

// One case of CalibrationSyntheticTest: a synthetic capture, what its cameras are given, and what the stage must make of them
struct CalibrationCase {
	const char* name;
	std::vector<LensTestCamera> cameras; // the true ones
	std::vector<LensTestPairs> pairs;
	unsigned seed;
	std::vector<LensTestGiven> given;    // the focal each camera starts from, and whether it trusts it
	std::vector<bool> fitted;            // whether each camera's lens must be fitted and kept
};
// The stage's bars on a scene's pairs: every pair verified again lands within LENS_STAGE_MAX_ROTATION_DEG of its true rotation and, in
// the median, LENS_STAGE_MAX_DIRECTION_DEG of its true baseline direction
constexpr REAL LENS_STAGE_MAX_ROTATION_DEG = REAL(0.5);
constexpr REAL LENS_STAGE_MAX_DIRECTION_DEG = REAL(0.5);
constexpr REAL LENS_STAGE_MIN_PINHOLE_ERROR_DEG = REAL(1); // the fixture: the pinhole's median rotation error must reach this
// The rotation error and the baseline direction error, degrees, of every pair of the scene against its true pose (named by its images:
// ComputeRelativePoses recomputes the pair weights, which sorts scene.pairs, and BuildLensTestScene stores only the pairs its verification
// passes): the median rotation error, the worst rotation error and the median direction error; false where a pair has no pose
static bool LensStageErrors(const Scene& scene, const std::unordered_map<PairIdx, Pose3D>& truePoses, REAL& medianRotation, REAL& worstRotation, REAL& medianDirection)
{
	ASSERT(!scene.pairs.empty());
	std::vector<REAL> rotation, direction;
	for (const ImagePair& pair : scene.pairs) {
		if (!pair.relativePose.has_value())
			return false;
		const Pose3D& truePose = truePoses.at(PairIdx(pair.ID1, pair.ID2));
		rotation.push_back(RotationErrorDeg(pair.relativePose->R, truePose.R));
		direction.push_back(R2D(ACOS(CLAMP(normalized(pair.relativePose->GetT()).dot(normalized(truePose.GetT())), REAL(-1), REAL(1)))));
	}
	worstRotation = *std::max_element(rotation.begin(), rotation.end());
	medianRotation = SFM::Median(rotation);
	medianDirection = SFM::Median(direction);
	return true;
}

// The focal and lens stage of the matching (CalibrateFocalsAndFitLenses) on synthetic captures whose cameras only their pairs can
// tell. Every camera must end within LENS_TEST_FOCAL_MAX_ERROR of its true focal, trusting it, with square pixels; a lens that must be
// fitted ends within LENS_TEST_MAX_ERROR_PX of the true one over the radii its matches reach and is set on the camera as k1, k2 alone,
// and a camera whose lens must not be kept ends with none:
// - the lens beside a right focal: the strong barrel of camera A (three scenes whose pinhole poses leave many baselines reversed),
//   a strong pincushion, and two cameras with different lenses joined by cross pairs alone;
// - a trusted focal that is wrong: 20% either way and 5% short with a strong barrel, 15% either way with a strong pincushion,
//   15% short without a lens;
// - a focal that is not trusted, from half to 1.65 times the true one, with a strong lens, a mild one and none; two cameras at once;
// - no lens to find: a camera without one, exactly as it was (its true focal bit for bit), and pairs that advance along the optical
//   axis, which hide the lens.
bool CalibrationSyntheticTest()
{
	TestScope scope("CalibrationSyntheticTest");
	const LensTestMotion TURN = LensTestMotion::TURN;
	const std::vector<LensTestPairs> own{{0, 0, TURN, 40}};
	const std::vector<CalibrationCase> cases = {
		{"a strong barrel", {LENS_TEST_A}, own, 7, {{1, true}}, {true}},
		{"a strong barrel, seed 32", {LENS_TEST_A}, own, 32, {{1, true}}, {true}},
		{"a strong barrel, seed 14", {LENS_TEST_A}, own, 14, {{1, true}}, {true}},
		{"a strong pincushion", {LENS_TEST_PINCUSHION}, own, 7, {{1, true}}, {true}},
		{"two cameras joined by cross pairs alone", {LENS_TEST_A, LENS_TEST_B}, {{0, 1, TURN, 40}}, 11, {{1, true}, {1, true}}, {true, true}},
		{"a strong barrel, the trusted focal 20% short", {LENS_TEST_A}, own, 7, {{REAL(0.8), true}}, {true}},
		{"a strong barrel, the trusted focal 20% long", {LENS_TEST_A}, own, 7, {{REAL(1.2), true}}, {true}},
		{"a strong barrel, the trusted focal 5% short", {LENS_TEST_A}, own, 7, {{REAL(0.95), true}}, {true}},
		{"a strong pincushion, the trusted focal 15% short", {LENS_TEST_PINCUSHION}, own, 7, {{REAL(0.85), true}}, {true}},
		{"a strong pincushion, the trusted focal 15% long", {LENS_TEST_PINCUSHION}, own, 7, {{REAL(1.15), true}}, {true}},
		{"no lens, the trusted focal 15% short", {LENS_TEST_P}, own, 7, {{REAL(0.85), true}}, {false}},
		{"a strong barrel, the focal a guess 20% short", {LENS_TEST_A}, own, 7, {{REAL(0.8), false}}, {true}},
		{"a strong barrel, the focal a guess 65% long", {LENS_TEST_A}, own, 14, {{REAL(1.65), false}}, {true}},
		{"a strong barrel, the focal a guess of half", {LENS_TEST_A}, own, 32, {{REAL(0.5), false}}, {true}},
		{"a mild lens, the focal a guess 30% short", {LENS_TEST_B}, own, 7, {{REAL(0.7), false}}, {true}},
		{"no lens, the focal a guess 50% long", {LENS_TEST_P}, own, 7, {{REAL(1.5), false}}, {false}},
		{"two cameras with pairs of their own and cross pairs, both focals guesses", {LENS_TEST_A, LENS_TEST_B},
			{{0, 0, TURN, 30}, {1, 1, TURN, 30}, {0, 1, TURN, 20}}, 11, {{REAL(1.3), false}, {REAL(0.7), false}}, {true, true}},
		{"no lens", {LENS_TEST_P}, own, 7, {{1, true}}, {false}},
		{"pairs that advance along the optical axis", {LENS_TEST_A}, {{0, 0, LensTestMotion::FORWARD, 40}}, 7, {{1, true}}, {false}},
	};
	for (const CalibrationCase& test : cases) {
		Scene scene;
		std::unordered_map<PairIdx, Pose3D> truePoses;
		BuildLensTestScene(scene, test.cameras, test.pairs, test.seed, truePoses, LENS_TEST_NOISE_PX, LENS_TEST_OUTLIER_SHARE, REAL(1), test.given);
		PairsMatcher matcher(scene, MatchConfig());
		const LensFitReport report(CalibrateFocalsAndFitLenses(matcher, ViewGraphCalibratorConfig()));
		FOREACH(c, test.cameras) {
			const PinholeCamera& camera = *static_cast<const PinholeCamera*>(scene.cameras[c]);
			const LensFitOutcome& outcome = report.cameras[c];
			const REAL focalError = ABS(camera.fx/test.cameras[c].focal - REAL(1));
			const REAL lensError = LensCurveError(scene, (unsigned)c, test.cameras[c]);
			VERBOSE("CalibrationSyntheticTest: %s, camera %u: focal %g -> %g (true %g, %.2f%% off), lens %s %.4f %.4f (true %.4f %.4f, %.2f px off), median %.3f -> %.3f px over %u pairs, %.1f s",
				test.name, (unsigned)c, outcome.focalBefore, camera.fx, test.cameras[c].focal, 100*focalError, outcome.status == LensFitOutcome::FITTED ? "fitted" : "not kept",
				outcome.k1, outcome.k2, test.cameras[c].k1, test.cameras[c].k2, lensError, outcome.medianBefore, outcome.medianAfter, outcome.numPairs, report.seconds);
			TEST_CHECK(camera.TrustIntrinsics() && camera.fx == camera.fy && focalError <= LENS_TEST_FOCAL_MAX_ERROR && outcome.focal == camera.fx,
				"%s, camera %u: focal %g -> %g, true %g (%.2f%% off)", test.name, (unsigned)c, outcome.focalBefore, camera.fx, test.cameras[c].focal, 100*focalError);
			if (test.fitted[c])
				TEST_CHECK(outcome.status == LensFitOutcome::FITTED && camera.k1 == outcome.k1 && camera.k2 == outcome.k2 && camera.k3 == 0 && camera.p1 == 0 && camera.p2 == 0 &&
					lensError <= LENS_TEST_MAX_ERROR_PX, "%s, camera %u: lens status %u, %g %g on the camera, %.2f px off the true one within its matches' reach",
					test.name, (unsigned)c, (unsigned)outcome.status, camera.k1, camera.k2, lensError);
			else
				TEST_CHECK(outcome.status != LensFitOutcome::FITTED && !camera.HasDistortion(), "%s, camera %u: a lens was kept (status %u, %g %g)",
					test.name, (unsigned)c, (unsigned)outcome.status, camera.k1, camera.k2);
			if (!test.fitted[c] && test.given[c].trusted && test.given[c].focalScale == 1)
				TEST_CHECK(camera.fx == test.cameras[c].focal && report.ChangedCameras().empty(), "%s, camera %u: the right focal %g became %g", test.name, (unsigned)c, test.cameras[c].focal, camera.fx);
		}
	}
	return scope.Pass("%u scenes", (unsigned)cases.size());
}

// What the stage leaves alone, and what it does to the pairs:
// - a camera with fewer pairs than MatchConfig::lensFitMinPairs is fitted no lens, and its right focal is not contradicted by the
//   pairs its strong lens bends (the lens they agree on is read off before their focal);
// - a given lens is held and its camera's matches read through it: camera B, its true lens given, lets camera A's be fitted from
//   their cross pairs, and has its own focal, a guess 30% short, estimated through its lens (by the view graph alone: to 2%);
// - MatchConfig::lensFitEnabled off fits no lens, MatchConfig::viewGraphCalibrationEnabled off estimates no focal: a camera that does
//   not trust its focal stays as it is;
// - every pair of a camera the stage changed is verified again: on 40 pairs of camera A verified through the pinhole, whose rotations
//   come out degrees off, every pair lands within LENS_STAGE_MAX_ROTATION_DEG of its true rotation and, in the median,
//   LENS_STAGE_MAX_DIRECTION_DEG of its true baseline direction, and so do those of a camera without a lens whose focal was 15% short;
//   a second run changes nothing.
bool CalibrationStageTest()
{
	TestScope scope("CalibrationStageTest");
	const LensTestMotion TURN = LensTestMotion::TURN;
	const auto Camera = [](const Scene& scene, unsigned c) -> PinholeCamera& { return *static_cast<PinholeCamera*>(scene.cameras[c]); };
	std::unordered_map<PairIdx, Pose3D> truePoses;
	{
		Scene scene;
		BuildLensTestScene(scene, {LENS_TEST_A}, {{0, 0, TURN, 4}}, 7, truePoses);
		PairsMatcher matcher(scene, MatchConfig());
		const LensFitReport report(CalibrateFocalsAndFitLenses(matcher, ViewGraphCalibratorConfig()));
		TEST_CHECK(report.cameras[0].status == LensFitOutcome::TOO_FEW_PAIRS && !Camera(scene, 0).HasDistortion() && Camera(scene, 0).fx == LENS_TEST_A.focal,
			"4 pairs: status %u, focal %g -> %g", (unsigned)report.cameras[0].status, LENS_TEST_A.focal, Camera(scene, 0).fx);
	}
	for (const bool cross : {true, false}) {
		// camera B's true lens given: beside a right focal, with camera A fitted from their cross pairs; alone, its focal a guess
		Scene scene;
		if (cross)
			BuildLensTestScene(scene, {LENS_TEST_A, LENS_TEST_B}, {{0, 1, TURN, 40}}, 11, truePoses);
		else
			BuildLensTestScene(scene, {LENS_TEST_A, LENS_TEST_B}, {{1, 1, TURN, 40}}, 11, truePoses, LENS_TEST_NOISE_PX, LENS_TEST_OUTLIER_SHARE, REAL(1), {{1, true}, {REAL(0.7), false}});
		Camera(scene, 1).SetDistortion(LENS_TEST_B.k1, LENS_TEST_B.k2, 0, 0);
		PairsMatcher matcher(scene, MatchConfig());
		const LensFitReport report(CalibrateFocalsAndFitLenses(matcher, ViewGraphCalibratorConfig()));
		const REAL focalError = ABS(Camera(scene, 1).fx/LENS_TEST_B.focal - REAL(1));
		TEST_CHECK(report.cameras[1].status == LensFitOutcome::EXCLUDED && Camera(scene, 1).k1 == LENS_TEST_B.k1 && Camera(scene, 1).k2 == LENS_TEST_B.k2 &&
			Camera(scene, 1).TrustIntrinsics() && (cross ? Camera(scene, 1).fx == LENS_TEST_B.focal : focalError <= 2*LENS_TEST_FOCAL_MAX_ERROR),
			"a given lens: status %u, lens %g %g, focal %g (true %g, %.2f%% off)", (unsigned)report.cameras[1].status, Camera(scene, 1).k1, Camera(scene, 1).k2,
			Camera(scene, 1).fx, LENS_TEST_B.focal, 100*focalError);
		if (cross) {
			const REAL lensError = LensCurveError(scene, 0, LENS_TEST_A);
			TEST_CHECK(report.cameras[0].status == LensFitOutcome::FITTED && lensError <= LENS_TEST_MAX_ERROR_PX && Camera(scene, 0).fx == LENS_TEST_A.focal,
				"beside a given lens: camera A status %u, %.2f px off its true lens, focal %g", (unsigned)report.cameras[0].status, lensError, Camera(scene, 0).fx);
		}
	}
	for (const bool lensFit : {false, true}) {
		Scene scene;
		BuildLensTestScene(scene, {LENS_TEST_B}, {{0, 0, TURN, 40}}, 7, truePoses, LENS_TEST_NOISE_PX, LENS_TEST_OUTLIER_SHARE, REAL(1), {{REAL(0.7), false}});
		MatchConfig config;
		config.lensFitEnabled = lensFit;
		config.viewGraphCalibrationEnabled = !lensFit;
		PairsMatcher matcher(scene, config);
		const LensFitReport report(CalibrateFocalsAndFitLenses(matcher, ViewGraphCalibratorConfig()));
		if (lensFit)
			TEST_CHECK(report.ChangedCameras().empty() && !Camera(scene, 0).TrustIntrinsics() && Camera(scene, 0).fx == REAL(0.7)*LENS_TEST_B.focal && !Camera(scene, 0).HasDistortion(),
				"the focals off: focal %g, lens status %u", Camera(scene, 0).fx, (unsigned)report.cameras[0].status);
		else
			TEST_CHECK(report.cameras[0].status == LensFitOutcome::EXCLUDED && !Camera(scene, 0).HasDistortion() && Camera(scene, 0).TrustIntrinsics() &&
				ABS(Camera(scene, 0).fx/LENS_TEST_B.focal - REAL(1)) <= REAL(0.05), "the lens fit off: status %u, focal %g (true %g)",
				(unsigned)report.cameras[0].status, Camera(scene, 0).fx, LENS_TEST_B.focal);
	}
	for (const bool lens : {true, false}) {
		Scene scene;
		truePoses.clear();
		BuildLensTestScene(scene, {lens ? LENS_TEST_A : LENS_TEST_P}, {{0, 0, TURN, 40}}, lens ? 23 : 7, truePoses, LENS_TEST_NOISE_PX, LENS_TEST_OUTLIER_SHARE, lens ? REAL(1) : REAL(0.85));
		REAL pinholeRotation, worstRotation, medianDirection, unused;
		TEST_CHECK(LensStageErrors(scene, truePoses, pinholeRotation, unused, unused) && pinholeRotation >= LENS_STAGE_MIN_PINHOLE_ERROR_DEG,
			"as given the pairs are only %.2f deg off (median), the fixture does not exercise the stage", pinholeRotation);
		PairsMatcher matcher(scene, MatchConfig());
		const LensFitReport report(CalibrateFocalsAndFitLenses(matcher, ViewGraphCalibratorConfig()));
		TEST_CHECK(report.ChangedCameras().size() == 1 && Camera(scene, 0).HasDistortion() == lens, "the camera was not calibrated (status %u)", (unsigned)report.cameras[0].status);
		TEST_CHECK(LensStageErrors(scene, truePoses, unused, worstRotation, medianDirection), "a pair lost its pose when verified again");
		TEST_CHECK(worstRotation <= LENS_STAGE_MAX_ROTATION_DEG && medianDirection <= LENS_STAGE_MAX_DIRECTION_DEG,
			"verified again the pairs are up to %.2f deg off in rotation, %.2f deg in baseline direction (median)", worstRotation, medianDirection);
		const KMatrix K(Camera(scene, 0).GetK());
		const LensFitReport again(CalibrateFocalsAndFitLenses(matcher, ViewGraphCalibratorConfig()));
		TEST_CHECK(again.ChangedCameras().empty() && Camera(scene, 0).GetK() == K, "a second run changed the camera (status %u)", (unsigned)again.cameras[0].status);
		VERBOSE("CalibrationStageTest: %s: rotation median %.2f -> worst %.2f deg, baseline direction median %.2f deg", lens ? "a strong lens" : "a focal 15% short", pinholeRotation, worstRotation, medianDirection);
	}
	return scope.Pass("few pairs, a given lens, the switches, the pairs verified again within %.1f deg", LENS_STAGE_MAX_ROTATION_DEG);
}


// View graph calibrator test: Refine focal length using view graph optimization
bool ViewGraphCalibratorTest()
{
	TestScope scope("ViewGraphCalibratorTest");

	// Generate synthetic scene with known ground truth focal length
	Scene sceneGT, scene;
	SceneConfig cfg;
	cfg.poseMode = SceneConfig::RANDOM_POSES;
	cfg.numImages = 8;             // Use multiple views for stronger constraints
	cfg.numPoints = 500;           // Sufficient 3D points for robust estimation
	cfg.generatePairs = true;      // Generate pairs with matches
	cfg.generateDescriptors = true;
	cfg.perturbOptions = SceneConfig::PERTURB_KEYPOINTS;  // Only perturb keypoints, keep poses exact
	GenerateTestScene(sceneGT, cfg, &scene);

	// Get initial camera state
	const PinholeCamera& gt_camera = *static_cast<PinholeCamera*>(sceneGT.cameras[0]);
	PinholeCamera& cam = *static_cast<PinholeCamera*>(scene.cameras[0]);
	const double gt_focal = gt_camera.fx;

	// Re-estimate F from noisy keypoints using RANSAC and validate them first;
	// with the GT focal length still in place. The calibrated branch of
	// PairsMatcher::GeometricFilter composes F = K2^-T * E * K1^-1 using
	// the camera's current K, so any perturbation applied to cam.fx before
	// this loop would be baked into F itself
	unsigned numFailedPairs = 0;
	MatchConfig matchCfg;
	matchCfg.maxEpipolarError = 3.f; // pixels
	matchCfg.descriptorsAreBinary = cfg.binaryDescriptors;
	PairsMatcher matcher(scene, matchCfg);
	for (ImagePair& pair : scene.pairs) {
		ASSERT(pair.GetNumMatches() >= 15);
		// Re-estimate F from noisy keypoints using RANSAC.
		// This is how F would be computed in a real SfM pipeline
		// (computing F analytically from accurate E creates degenerate σ₁=σ₂ case)
		TEST_CHECK(matcher.GeometricFilter(scene.images[pair.ID1], scene.images[pair.ID2], pair), "failed to estimate F for pair %u-%u", pair.ID1, pair.ID2);
		if (pair.GetNumFilteredInliers() < pair.GetNumMatches())
			++numFailedPairs;
	}
	if (numFailedPairs > 0)
		VERBOSE("warning: ViewGraphCalibratorTest: %u / %u pairs had epipolar constraint violations", numFailedPairs, (unsigned)scene.pairs.size());

	// Now that F encodes the GT focal length, perturb the camera's stored
	// focal so the calibrator has actual work to do.
	const double initial_focal = cam.fy = cam.fx *= 1.3; // perturb initial focal length by +30%

	// Apply view graph calibrator
	cam.trustIntrinsics = false; // the synthetic scene generator marks intrinsics trusted; the test exercises focal refinement
	ViewGraphCalibratorConfig vgConfig;
	vgConfig.minPairWeight = -1.f; // use all pairs, the synthetic ones carry no weight
	TEST_CHECK(CalibrateFocalsFromViewGraph(scene, vgConfig).size() == 1, "the camera's focal was not estimated");

	// Check refined focal length
	const double refined_focal = cam.fx;
	const double focal_error = ABS(refined_focal - gt_focal) / gt_focal;
	const double initial_error = ABS(initial_focal - gt_focal) / gt_focal;
	// refined estimate should be closer to GT than initial estimate
	TEST_CHECK(focal_error < initial_error, "refinement did not improve the focal estimate: initial error %.2f%%, refined error %.2f%%", initial_error*100, focal_error*100);
	// refined estimate should be within 15% of ground truth (reasonable tolerance given keypoint perturbation and RANSAC F estimation)
	const double tolerance = 0.15;
	TEST_CHECK(focal_error <= tolerance, "refined focal length error %.2f%% exceeds the tolerance %.2f%%", focal_error*100, tolerance*100);
	// the camera intrinsics stay reasonable (square pixels)
	const double aspect_ratio = cam.fy / cam.fx;
	if (ABS(aspect_ratio - 1.0) > 0.05)
		VERBOSE("warning: ViewGraphCalibratorTest - Camera aspect ratio differs from 1.0 (%.4f)", aspect_ratio);
	// pairs that do not determine the focal estimate none: on a static scene every F = [e]x, essential at every focal
	std::vector<FocalEdge> staticEdges;
	for (int i = 0; i < 20; ++i) {
		const Point3d e(COS(0.7*i), SIN(0.7*i), 0.5 + 0.1*i);
		staticEdges.push_back(FocalEdge{0, 0, Matrix3x3(0, -e.z, e.y, e.z, 0, -e.x, -e.y, e.x, 0)});
	}
	TEST_CHECK(EstimateFocals(staticEdges, {initial_focal}, {false})[0] == initial_focal, "a focal was estimated from pairs that do not determine it");
	return scope.Pass("focal error %.2f%%, improvement %.2f%%", focal_error * 100, (initial_error - focal_error) / initial_error * 100);
}

// The calibration benchmark tool, on real images against a reference calibration (the driver holds it):
//   Tests calib-match <verbosity> <images> <out.sfm> [threads]: the images matched by the default pipeline, the
//     focal and lens stage off, saved
//   Tests calib <verbosity> <matched.sfm> <out.txt> <focal px> <trusted 0|1> [threads] [jitter] [seed] [lensfit=1]: every pinhole
//     camera of the matched scene given the focal (times exp(jitter N(0,1)) per camera), no lens, trusted or not;
//     every pair verified again from its matches through those cameras; the focal and lens stage run, and its
//     seconds, every image's camera and every pair's relative pose (x2 = R x1 + t) written to out.txt
bool CalibTool(int argc, LPCTSTR* argv)
{
	const String mode(argv[0]);
	const auto Arg = [&](int i, double def) { return i < argc ? std::atof(argv[i]) : def; };
	ReconstructionConfig cfg;
	if (mode == "calib-match" && argc >= 4) {
		Scene scene((unsigned)Arg(4, 0));
		cfg.matchCfg.DefaultsForFeatureType(cfg.featuresCfg.detectorType);
		cfg.matchCfg.lensFitEnabled = cfg.matchCfg.viewGraphCalibrationEnabled = false;
		return scene.Import(argv[2], cfg.importCfg) && scene.ExtractFeatures(cfg.featuresCfg) &&
			scene.MatchPairs(cfg.matchCfg, cfg.denseCfg, cfg.viewgraphCfg) && scene.Save(argv[3]);
	}
	if (mode == "calib" && argc >= 6) {
		Scene scene((unsigned)Arg(6, 0));
		if (!scene.Load(argv[2]))
			return false;
		cfg.matchCfg.DefaultsForFeatureType(scene.status.nFeaturesType);
		std::mt19937 rng((unsigned)Arg(8, 0));
		std::normal_distribution<double> jitter(0.0, 1.0);
		for (const CameraPtr pCamera : scene.cameras) {
			if (pCamera->GetType() != CameraType::PINHOLE)
				continue;
			PinholeCamera& camera = *static_cast<PinholeCamera*>(pCamera);
			camera.fx = camera.fy = (REAL)(Arg(4, 0)*std::exp(Arg(7, 0)*jitter(rng)));
			camera.SetDistortion(0, 0, 0, 0);
			camera.trustIntrinsics = Arg(5, 0) != 0;
		}
		for (ImagePair& pair : scene.pairs) {
			pair.relativePose.reset();
			pair.E.reset();
			pair.F.reset();
		}
		cfg.matchCfg.lensFitEnabled = Arg(9, 1) != 0;
		PairsMatcher pairsMatcher(scene, cfg.matchCfg);
		pairsMatcher.ComputeRelativePoses(false, false);
		const auto start = std::chrono::steady_clock::now();
		const bool calibrated = true;
		CalibrateFocalsAndFitLenses(pairsMatcher, cfg.viewgraphCfg);
		const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
		std::ofstream out(argv[3]);
		out << "calibrated " << calibrated << " seconds " << seconds << " cameras " << scene.cameras.size() << " pairs " << scene.pairs.size() << "\n";
		out << std::setprecision(10);
		for (const Image& image : scene.images) {
			if (image.GetCameraType() != CameraType::PINHOLE)
				continue;
			const PinholeCamera& camera = *static_cast<const PinholeCamera*>(image.pCamera);
			out << Util::getFileNameExt(image.fileName) << " " << scene.cameras.Find(image.pCamera) << " " << camera.size.width << " " << camera.size.height
				<< " " << camera.fx << " " << camera.fy << " " << camera.cx << " " << camera.cy << " " << camera.k1 << " " << camera.k2
				<< " " << camera.TrustIntrinsics() << "\n";
		}
		for (const ImagePair& pair : scene.pairs) {
			if (!pair.relativePose.has_value())
				continue;
			out << "pair " << Util::getFileNameExt(scene.images[pair.ID1].fileName) << " " << Util::getFileNameExt(scene.images[pair.ID2].fileName) << " " << pair.GetNumFilteredInliers();
			const Matrix3x3 R(pair.relativePose->R);
			const Point3 t(pair.relativePose->GetT());
			for (int i = 0; i < 9; ++i)
				out << " " << R.val[i];
			out << " " << t.x << " " << t.y << " " << t.z << "\n";
		}
		return out.good();
	}
	std::printf("usage:\n  Tests calib-match <verbosity> <images> <out.sfm> [threads]\n  Tests calib <verbosity> <matched.sfm> <out.txt> <focal px> <trusted 0|1> [threads] [jitter] [seed] [lensfit=1]\n");
	return false;
}

} // namespace SFM
