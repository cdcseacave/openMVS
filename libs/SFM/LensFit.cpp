/*
 * LensFit.cpp
 *
 * Copyright (c) 2014-2026 SEACAVE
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
 */

// I N C L U D E S /////////////////////////////////////////////////

#include "Common.h"
#include "LensFit.h"
#include "Scene.h"
#include "PairsMatcher.h"
#include "ViewGraphCalibrator.h"
#pragma push_macro("VERBOSE")
#undef VERBOSE
#pragma push_macro("LOG")
#undef LOG
#include <ceres/ceres.h>
#include <ceres/rotation.h>
#pragma pop_macro("VERBOSE")
#pragma pop_macro("LOG")
#include <PoseLib/poselib.h>

#include <array>

using namespace SFM;


// D E F I N E S ///////////////////////////////////////////////////

#pragma push_macro("VERBOSE")
#undef VERBOSE
#define VERBOSE(...) LOG(lt, __VA_ARGS__)

// multi-threading of the fit's work per pair based on OpenMP
#ifdef _USE_OPENMP
#define LENSFIT_USE_OPENMP
#endif

// A lens is held one to one this far past the farthest radius its camera's matches reach while it is
// fitted, and past the image corner to be kept: right at the farthest match the fit can walk into a lens
// that folds just beyond it, where the undistortion stops having one answer and the cost stops being
// smooth (the fit then stalls well above the residual the right lens gives)
constexpr REAL LENS_VALID_MARGIN = REAL(1.05);
// Newton iterations of the undistortion inside the fit, on the radius from r_u = r_d: a fixed count,
// so that the automatic derivatives of every residual run through the same iterations; it converges
// wherever the lens is one to one out to the point, which LENS_VALID_MARGIN keeps true
constexpr int LENS_UNDISTORT_ITERATIONS = 10;
// Levenberg-Marquardt iterations of one fit, a bound well past what the fits take
constexpr int LENS_FIT_MAX_ITERATIONS = 200;
// Below this median Sampson error, pixels, the poses explain the matches to the rounding of their
// stored float positions (exact synthetic data sit within 1e-3 px): there is no error for a lens to
// explain, and none is kept
constexpr double LENS_MIN_MEDIAN_ERROR = 0.01;
// Added to the squared gradient of a match's epipolar constraint so its distance stays finite on the epipole
constexpr double LENS_MIN_GRADIENT_SQ = 1e-30;
// RANSAC iterations of a pair's fundamental matrix: the bounds PairsMatcher::GeometricFilter uses
constexpr size_t LENS_RANSAC_MIN_ITERATIONS = 100;
constexpr size_t LENS_RANSAC_MAX_ITERATIONS = 10000;
// The pairs a camera's lens needs to agree on one across the view graph: their median
constexpr size_t LENS_MIN_VOTES = 3;
// The matches of a pair its fundamental matrix is estimated from, at most: its first ones (the verified sparse ones lead)
constexpr size_t LENS_MAX_MATCHES = 2000;
// A pair's vote for its cameras' lenses reads one match in so many, in a RANSAC of at most so many iterations: the
// lens is one number, which a few hundred matches spread over the frame tell as well as all of them
constexpr size_t LENS_VOTE_STRIDE = 4;
constexpr size_t LENS_VOTE_MAX_ITERATIONS = 1000;
// How far the joint fit may move a focal from its start, as a ratio. Beside a strong lens, one that lowers the median
// error by LENS_STRONG_ERROR_DROP, it moves up to 1.22 times (such lenses lower the error by 3/4 and more); beside any
// other it stays within 5%. Past these the focal ran away along the valley it shares with a mild lens and the pairs'
// poses (715 to 848 px on a phone capture, 577 to 3112 px on seven pairs of weak geometry), and the fit is refused
constexpr double LENS_MAX_FOCAL_CHANGE = 1.3;
constexpr double LENS_MILD_MAX_FOCAL_CHANGE = 1.05;
constexpr double LENS_STRONG_ERROR_DROP = 0.5;


// S T R U C T S ///////////////////////////////////////////////////

DEFINE_LOG_NAME(lt, _T("LensFit "));

namespace {

inline double Scalar(double x) { return x; }
template <typename T, int N>
inline double Scalar(const ceres::Jet<T, N>& x) { return x.a; }

// The undistortion of a normalized distorted radius rd through the radial lens (k1, k2), as the
// ratio r_u / r_d: Newton on r_u (1 + k1 r_u^2 + k2 r_u^4) = r_d from r_u = r_d
template <typename T, typename R>
T UndistortionScale(const T& k1, const T& k2, const R& rd)
{
	if (Scalar(rd) <= 0)
		return T(1);
	T ru(rd);
	for (int i = 0; i < LENS_UNDISTORT_ITERATIONS; ++i) {
		const T r2(ru*ru);
		const T D(ru*(T(1) + k1*r2 + k2*r2*r2) - T(rd));
		const T dD(T(1) + T(3)*k1*r2 + T(5)*k2*r2*r2);
		ru -= D/dD;
	}
	return ru/T(rd);
}

// J^-1 v, J = s I + c u u^T the Jacobian of the radial distortion at the undistorted point u
// (s = 1 + k1 r^2 + k2 r^4, c = 2 k1 + 4 k2 r^2), by Sherman-Morrison
template <typename T>
void InverseLensJacobianTimes(const T& k1, const T& k2, const T* u, const T* v, T* out)
{
	const T r2(u[0]*u[0] + u[1]*u[1]);
	const T s(T(1) + k1*r2 + k2*r2*r2);
	const T c(T(2)*k1 + T(4)*k2*r2);
	const T k(c*(u[0]*v[0] + u[1]*v[1])/(s + c*r2));
	out[0] = (v[0] - k*u[0])/s;
	out[1] = (v[1] - k*u[1])/s;
}

// The normalized radius of a pinhole camera's image corner farthest from its principal point
double CornerRadius(const PinholeCamera& pinhole)
{
	double radius = 0;
	for (const Point2d& corner : {Point2d(0, 0), Point2d(pinhole.size.width - 1, 0),
		Point2d(0, pinhole.size.height - 1), Point2d(pinhole.size.width - 1, pinhole.size.height - 1)})
		radius = MAXF(radius, norm(Point2d((corner.x - pinhole.cx)/pinhole.fx, (corner.y - pinhole.cy)/pinhole.fy)));
	return radius;
}

// One match of one pair: the first-order distance of its two measured, distorted pixels to the pair's
// epipolar constraint u2^T [t]x R u1 = 0, each side through its own lens and focal -- the gradient of
// the constraint with respect to each measured pixel passes through the inverse of that side's lens
// Jacobian -- in pixels.
// The pair's pose is 5 numbers about its base pose (R0, t0): R = exp([w]x) R0 and
// t = normalized(t0 + a e1 + b e2), e1 and e2 spanning the plane orthogonal to t0 (x2 = R x1 + t).
// A side's camera is 3 numbers, its lens k1, k2 and the logarithm q of the scale of its focal (the measured
// points normalized by the focal times exp(q), the gradient brought back to pixels by it): a parameter block
// where the fit estimates any of them, else held here.
// A fitted lens that is not one to one out to its valid radius (the farthest normalized radius its
// camera's matches reach, times LENS_VALID_MARGIN) makes the evaluation fail, which Ceres answers by
// shrinking its trust region; a held lens (valid radius 0) is not tested.
struct LensSampsonError {
	Point2d m1, m2;            // the measured points, normalized by their camera's focal and centre (distorted)
	Point2d f1, f2;            // each side's focal (fx, fy), to bring the gradient back to pixels
	Matrix3x3 R0;              // the base rotation
	Point3 t0, e1, e2;         // the base baseline direction and its tangent basis
	double held1[3], held2[3]; // each side's camera where it is held
	double valid1, valid2;     // each side's valid radius where its lens is fitted, else 0
	bool sameCamera;           // both sides are one camera: one block
	bool blockFirst;           // one block of two cameras: whether it is the first side's

	template <typename T>
	bool Evaluate(const T* pose, const T* lens1, const T* lens2, T* residual) const {
		const T& q1 = lens1[2];
		const T& q2 = lens2[2];
		const T scale1(ceres::exp(q1)), scale2(ceres::exp(q2));
		if (valid1 > 0 && !IsLensOneToOne(Scalar(lens1[0]), Scalar(lens1[1]), valid1/Scalar(scale1)))
			return false;
		if (valid2 > 0 && !IsLensOneToOne(Scalar(lens2[0]), Scalar(lens2[1]), valid2/Scalar(scale2)))
			return false;
		T dR[9];
		ceres::AngleAxisToRotationMatrix(pose, ceres::RowMajorAdapter3x3(dR));
		T R[9];
		for (int r = 0; r < 3; ++r)
			for (int c = 0; c < 3; ++c)
				R[r*3+c] = dR[r*3+0]*T(R0(0,c)) + dR[r*3+1]*T(R0(1,c)) + dR[r*3+2]*T(R0(2,c));
		T t[3] = {
			T(t0.x) + pose[3]*T(e1.x) + pose[4]*T(e2.x),
			T(t0.y) + pose[3]*T(e1.y) + pose[4]*T(e2.y),
			T(t0.z) + pose[3]*T(e1.z) + pose[4]*T(e2.z) };
		const T tNorm(ceres::sqrt(t[0]*t[0] + t[1]*t[1] + t[2]*t[2]));
		for (T& v : t)
			v /= tNorm;
		const T tx[9] = { T(0), -t[2], t[1],  t[2], T(0), -t[0],  -t[1], t[0], T(0) };
		T E[9];
		for (int r = 0; r < 3; ++r)
			for (int c = 0; c < 3; ++c)
				E[r*3+c] = tx[r*3+0]*R[0*3+c] + tx[r*3+1]*R[1*3+c] + tx[r*3+2]*R[2*3+c];
		const T d1[2] = { T(m1.x)/scale1, T(m1.y)/scale1 };
		const T d2[2] = { T(m2.x)/scale2, T(m2.y)/scale2 };
		const T s1(UndistortionScale(lens1[0], lens1[1], T(norm(m1))/scale1));
		const T s2(UndistortionScale(lens2[0], lens2[1], T(norm(m2))/scale2));
		const T u1[2] = { d1[0]*s1, d1[1]*s1 };
		const T u2[2] = { d2[0]*s2, d2[1]*s2 };
		const T Eu1[3] = {
			E[0]*u1[0] + E[1]*u1[1] + E[2],
			E[3]*u1[0] + E[4]*u1[1] + E[5],
			E[6]*u1[0] + E[7]*u1[1] + E[8] };
		const T Etu2[2] = {
			E[0]*u2[0] + E[3]*u2[1] + E[6],
			E[1]*u2[0] + E[4]*u2[1] + E[7] };
		const T g(u2[0]*Eu1[0] + u2[1]*Eu1[1] + Eu1[2]);
		T ga[2], gb[2];
		InverseLensJacobianTimes(lens1[0], lens1[1], u1, Etu2, ga);
		InverseLensJacobianTimes(lens2[0], lens2[1], u2, Eu1, gb);
		const T gradSq(ga[0]*ga[0]/(T(f1.x*f1.x)*scale1*scale1) + ga[1]*ga[1]/(T(f1.y*f1.y)*scale1*scale1) +
			gb[0]*gb[0]/(T(f2.x*f2.x)*scale2*scale2) + gb[1]*gb[1]/(T(f2.y*f2.y)*scale2*scale2));
		residual[0] = g/ceres::sqrt(gradSq + T(LENS_MIN_GRADIENT_SQ));
		return true;
	}
	template <typename T>
	static std::array<T, 3> Held(const double* held) { return {T(held[0]), T(held[1]), T(held[2])}; }
	// both cameras held
	template <typename T>
	bool operator()(const T* pose, T* residual) const {
		return Evaluate(pose, Held<T>(held1).data(), Held<T>(held2).data(), residual);
	}
	// one block: the camera of both sides, or the one side the fit estimates
	template <typename T>
	bool operator()(const T* pose, const T* lens, T* residual) const {
		if (sameCamera)
			return Evaluate(pose, lens, lens, residual);
		return blockFirst ? Evaluate(pose, lens, Held<T>(held2).data(), residual) : Evaluate(pose, Held<T>(held1).data(), lens, residual);
	}
	// two blocks
	template <typename T>
	bool operator()(const T* pose, const T* lens1, const T* lens2, T* residual) const {
		return Evaluate(pose, lens1, lens2, residual);
	}
};

// One camera of the stage
struct FitCamera {
	unsigned idxScene;      // its index in scene.cameras and the report
	bool given;             // a lens is given: its matches are undistorted through it once, and it has no lens to fit
	bool trusted;           // it trusts its focal
	bool estimated;         // its focal is the view graph's estimate
	bool freeLens;          // its lens is fitted
	bool freeFocal;         // its focal is fitted
	double lens[3];         // k1, k2 and q (its focal is `focal` times exp(q)): the start, then the fit
	Point2d focal;          // fx, fy
	double division;        // the lens its pairs agree on, as the coefficient of the division model on pixels: x_u = x_d / (1 + division r_d^2)
	double reach;           // the farthest normalized distorted radius its drawn matches reach
	double corner;          // the normalized radius of its image corner farthest from the centre
	unsigned numPairs;      // pairs of the joint fit

	bool IsFitted() const { return freeLens || freeFocal; }
	// the stage estimates something of it: it has no lens, or does not trust its focal
	bool IsToCalibrate() const { return freeLens || !trusted; }
};
// One pair of the stage
struct FitPair {
	uint64_t id;                 // of its two images (PairIdx)
	unsigned cam1, cam2;         // into the stage's cameras
	std::vector<Point2d> x1, x2; // its matches, pixels about each camera's principal point, of unit aspect (y scaled to the focal of x), through a given lens
	Matrix3x3 F;                 // its fundamental matrix on the matches undistorted through the lens its cameras' pairs agree on
	std::vector<char> inliers;   // of F
	Matrix3x3 R0;                // its base pose (x2 = R x1 + t)
	Point3 t0;
	std::vector<Point2d> m1, m2; // the inliers drawn for the joint fit, normalized by each camera's focal (distorted)
};

// The residual of match k of pair p; refine false holds every camera at its current value
LensSampsonError MakeResidual(const FitPair& p, size_t k, const std::vector<FitCamera>& cameras, bool refine)
{
	const FitCamera& c1 = cameras[p.cam1];
	const FitCamera& c2 = cameras[p.cam2];
	LensSampsonError e;
	e.m1 = p.m1[k];
	e.m2 = p.m2[k];
	e.f1 = c1.focal;
	e.f2 = c2.focal;
	e.R0 = p.R0;
	e.t0 = p.t0;
	OrthonormalBasis(p.t0, e.e1, e.e2);
	std::copy_n(c1.lens, 3, e.held1);
	std::copy_n(c2.lens, 3, e.held2);
	e.valid1 = refine && c1.freeLens ? LENS_VALID_MARGIN*c1.reach : 0;
	e.valid2 = refine && c2.freeLens ? LENS_VALID_MARGIN*c2.reach : 0;
	e.sameCamera = p.cam1 == p.cam2;
	e.blockFirst = c1.IsFitted();
	return e;
}

// Match k of pair p's Sampson error at the pair's base pose and the cameras as they are, pixels
double ResidualAt(const FitPair& p, size_t k, const std::vector<FitCamera>& cameras)
{
	static const double zero[5] = {0, 0, 0, 0, 0};
	double residual;
	MakeResidual(p, k, cameras, false)(zero, &residual);
	return residual;
}

// Move a pair's base to the pose its 5 numbers describe
void Rebase(FitPair& p, const double* pose)
{
	double dR[9];
	ceres::AngleAxisToRotationMatrix(pose, ceres::RowMajorAdapter3x3(dR));
	Point3 e1, e2;
	OrthonormalBasis(p.t0, e1, e2);
	p.R0 = Matrix3x3(dR) * p.R0;
	p.t0 = normalized(p.t0 + e1*pose[3] + e2*pose[4]);
}

// The poses alone at the cameras as they are: each pair its own small problem
void RefinePosesAlone(std::vector<FitPair>& pairs, const std::vector<FitCamera>& cameras, double lossScale, unsigned numThreads)
{
	#ifdef LENSFIT_USE_OPENMP
	#pragma omp parallel for schedule(dynamic) num_threads(numThreads)
	#endif
	for (int_t i = 0; i < (int_t)pairs.size(); ++i) {
		FitPair& p = pairs[i];
		ceres::Problem problem;
		ceres::LossFunction* const loss = new ceres::SoftLOneLoss(lossScale);
		double pose[5] = {0, 0, 0, 0, 0};
		for (size_t k = 0; k < p.m1.size(); ++k)
			problem.AddResidualBlock(new ceres::AutoDiffCostFunction<LensSampsonError, 1, 5>(
				new LensSampsonError(MakeResidual(p, k, cameras, false))), loss, pose);
		ceres::Solver::Options options;
		options.linear_solver_type = ceres::DENSE_QR;
		options.max_num_iterations = LENS_FIT_MAX_ITERATIONS;
		options.logging_type = ceres::SILENT;
		ceres::Solver::Summary summary;
		ceres::Solve(options, &problem, &summary);
		Rebase(p, pose);
	}
}

// The cameras the fit estimates (the lens of those that fit one, the focal of those that fit theirs) and every
// pair's pose together, from the pairs' bases, each pair's 5 pose numbers eliminated first (they touch only
// their own pair's residuals), so the reduced system holds 3 unknowns per fitted camera at most; the bases
// then move to the solution. Returns whether the solver reached a usable solution; where it did not, nothing
// of the fit may be judged.
bool RefineJointly(std::vector<FitPair>& pairs, std::vector<FitCamera>& cameras, double lossScale, unsigned numThreads)
{
	ceres::Problem problem;
	ceres::LossFunction* const loss = new ceres::SoftLOneLoss(lossScale);
	std::vector<std::array<double, 5>> poses(pairs.size(), std::array<double, 5>{0, 0, 0, 0, 0});
	auto ordering = std::make_shared<ceres::ParameterBlockOrdering>();
	FOREACH(i, pairs) {
		const FitPair& p = pairs[i];
		FitCamera& c1 = cameras[p.cam1];
		FitCamera& c2 = cameras[p.cam2];
		if (!c1.IsFitted() && !c2.IsFitted())
			continue; // it informs no camera
		for (size_t k = 0; k < p.m1.size(); ++k) {
			LensSampsonError* const e = new LensSampsonError(MakeResidual(p, k, cameras, true));
			if (p.cam1 != p.cam2 && c1.IsFitted() && c2.IsFitted())
				problem.AddResidualBlock(new ceres::AutoDiffCostFunction<LensSampsonError, 1, 5, 3, 3>(e), loss, poses[i].data(), c1.lens, c2.lens);
			else
				problem.AddResidualBlock(new ceres::AutoDiffCostFunction<LensSampsonError, 1, 5, 3>(e), loss, poses[i].data(), c1.IsFitted() ? c1.lens : c2.lens);
		}
		ordering->AddElementToGroup(poses[i].data(), 0);
	}
	if (problem.NumResidualBlocks() == 0)
		return true;
	for (FitCamera& c : cameras) {
		if (!problem.HasParameterBlock(c.lens))
			continue;
		ordering->AddElementToGroup(c.lens, 1);
		if (!c.freeLens)
			problem.SetManifold(c.lens, new ceres::SubsetManifold(3, {0, 1}));
		else if (!c.freeFocal)
			problem.SetManifold(c.lens, new ceres::SubsetManifold(3, {2}));
	}
	ceres::Solver::Options options;
	options.linear_solver_type = ceres::DENSE_SCHUR;
	options.linear_solver_ordering = ordering;
	options.max_num_iterations = LENS_FIT_MAX_ITERATIONS;
	options.num_threads = (int)numThreads;
	options.logging_type = ceres::SILENT;
	ceres::Solver::Summary summary;
	ceres::Solve(options, &problem, &summary);
	DEBUG_EXTRA("Lens fit over %u pairs: %s", (unsigned)pairs.size(), summary.BriefReport().c_str());
	FOREACH(i, pairs)
		Rebase(pairs[i], poses[i].data());
	return summary.IsSolutionUsable();
}

// The median absolute Sampson error of every fit camera's matches at the current bases and lenses,
// pixels; a match between two cameras counts for both. A camera with an error that is not finite (an
// undistortion with no answer, which the fit's valid radius keeps every lens clear of) gets a NaN median:
// it fails every comparison of the verdict, which therefore refuses its lens.
std::vector<double> MedianErrors(const std::vector<FitPair>& pairs, const std::vector<FitCamera>& cameras)
{
	std::vector<std::vector<double>> errors(cameras.size());
	for (const FitPair& p : pairs) {
		for (size_t k = 0; k < p.m1.size(); ++k) {
			const double e = ABS(ResidualAt(p, k, cameras));
			errors[p.cam1].push_back(e);
			if (p.cam2 != p.cam1)
				errors[p.cam2].push_back(e);
		}
	}
	std::vector<double> medians(cameras.size(), 0.0);
	FOREACH(c, errors) {
		std::vector<double>& e = errors[c];
		if (e.empty())
			continue;
		if (std::any_of(e.begin(), e.end(), [](double v) { return !ISFINITE(v); })) {
			medians[c] = std::numeric_limits<double>::quiet_NaN();
			continue;
		}
		std::nth_element(e.begin(), e.begin() + e.size()/2, e.end());
		medians[c] = e[e.size()/2];
	}
	return medians;
}

// The Brown lens (k1, k2) closest to the division lens x_u = x_d / (1 + lambda r_d^2) out to the distorted
// radius `radius`, all normalized by the focal: least squares on r_d = r_u (1 + k1 r_u^2 + k2 r_u^4)
void BrownFromDivision(double lambda, double radius, double lens[2])
{
	Eigen::Matrix2d A(Eigen::Matrix2d::Zero());
	Eigen::Vector2d b(Eigen::Vector2d::Zero());
	for (int i = 1; i <= 20; ++i) {
		const double rd = radius*i/20, scale = 1 + lambda*rd*rd;
		if (scale <= 0.1)
			break; // past what the division lens describes
		const double ru = rd/scale, ru3 = ru*ru*ru;
		const Eigen::Vector2d a(ru3, ru3*ru*ru);
		A += a*a.transpose();
		b += a*(rd - ru);
	}
	const Eigen::Vector2d k(A.ldlt().solve(b));
	lens[0] = k(0);
	lens[1] = k(1);
}

// The stage's cameras: every pinhole camera of the scene, in the scene's order
std::vector<FitCamera> MakeCameras(const Scene& scene, bool fitLenses)
{
	std::vector<FitCamera> cameras;
	FOREACH(c, scene.cameras) {
		if (scene.cameras[c]->GetType() != CameraType::PINHOLE)
			continue;
		const PinholeCamera& pinhole = *static_cast<const PinholeCamera*>(scene.cameras[c]);
		FitCamera& f = cameras.emplace_back();
		f.idxScene = (unsigned)c;
		f.given = pinhole.HasDistortion();
		f.trusted = pinhole.TrustIntrinsics();
		f.estimated = false;
		f.freeLens = fitLenses && !f.given;
		f.freeFocal = false;
		f.lens[0] = f.lens[1] = f.lens[2] = 0;
		f.focal = Point2d(pinhole.fx, pinhole.fy);
		f.division = 0;
		f.reach = 0;
		f.corner = CornerRadius(pinhole);
		f.numPairs = 0;
	}
	return cameras;
}

// The stage's pairs: the scene's pairs between two pinhole cameras, one at least to calibrate, that hold
// MatchConfig::lensFitMatchesPerPair matches (verified or not: a wrong focal verifies few), heaviest first
// until every camera to calibrate has MatchConfig::lensFitMaxPairs; each with its matches as the cameras see them
std::vector<FitPair> MakePairs(const Scene& scene, const std::vector<FitCamera>& cameras, const MatchConfig& config)
{
	std::vector<int> fitIndex(scene.cameras.size(), -1);
	FOREACH(f, cameras)
		fitIndex[cameras[f].idxScene] = (int)f;
	std::unordered_map<const Camera*, int> cameraIndex;
	FOREACH(c, scene.cameras)
		cameraIndex.emplace(scene.cameras[c], fitIndex[c]);
	std::vector<IIndex> candidates;
	FOREACH(idxPair, scene.pairs) {
		const ImagePair& pair = scene.pairs[idxPair];
		const int c1 = cameraIndex.at(scene.images[pair.ID1].pCamera), c2 = cameraIndex.at(scene.images[pair.ID2].pCamera);
		if (c1 >= 0 && c2 >= 0 && (cameras[c1].IsToCalibrate() || cameras[c2].IsToCalibrate()) &&
			pair.matches.size() + pair.outlierMatches.size() >= config.lensFitMatchesPerPair)
			candidates.push_back((IIndex)idxPair);
	}
	// heaviest first; the pairs a wrong focal left without a weight follow, those with the most matches first
	const auto Rank = [&](IIndex i) { return std::make_pair(scene.pairs[i].GetCompositeWeight(), scene.pairs[i].matches.size() + scene.pairs[i].outlierMatches.size()); };
	std::stable_sort(candidates.begin(), candidates.end(), [&](IIndex a, IIndex b) { return Rank(a) > Rank(b); });
	std::vector<unsigned> numSelected(cameras.size(), 0);
	std::vector<FitPair> pairs;
	for (const IIndex idxPair : candidates) {
		const ImagePair& pair = scene.pairs[idxPair];
		const Image& img1 = scene.images[pair.ID1];
		const Image& img2 = scene.images[pair.ID2];
		const unsigned c1 = (unsigned)cameraIndex.at(img1.pCamera), c2 = (unsigned)cameraIndex.at(img2.pCamera);
		if (!(cameras[c1].IsToCalibrate() && numSelected[c1] < config.lensFitMaxPairs) && !(cameras[c2].IsToCalibrate() && numSelected[c2] < config.lensFitMaxPairs))
			continue;
		++numSelected[c1];
		if (c2 != c1)
			++numSelected[c2];
		FitPair& p = pairs.emplace_back();
		p.id = PairIdx(pair.ID1, pair.ID2).idx;
		p.cam1 = c1;
		p.cam2 = c2;
		const auto Point = [](const Image& img, const cv::Point2f& x) {
			const PinholeCamera& pinhole = *static_cast<const PinholeCamera*>(img.pCamera);
			Point2d n((x.x - pinhole.cx)/pinhole.fx, (x.y - pinhole.cy)/pinhole.fy);
			if (pinhole.HasDistortion())
				n = pinhole.Undistort(Point2(n));
			return n*(double)pinhole.fx;
		};
		for (const std::vector<DMatch>* matches : {&pair.matches, &pair.outlierMatches}) {
			for (const DMatch& m : *matches) {
				if (p.x1.size() == LENS_MAX_MATCHES)
					break;
				p.x1.push_back(Point(img1, img1.keypoints[m.queryIdx].pt));
				p.x2.push_back(Point(img2, img2.keypoints[m.trainIdx].pt));
			}
		}
	}
	return pairs;
}

// One point in `stride` undistorted through the division lens of coefficient `division`
std::vector<poselib::Point2D> Undistorted(const std::vector<Point2d>& points, double division, size_t stride = 1)
{
	std::vector<poselib::Point2D> undistorted;
	undistorted.reserve(points.size()/stride + 1);
	for (size_t i = 0; i < points.size(); i += stride)
		undistorted.emplace_back(poselib::Point2D(points[i].x, points[i].y)/(1 + division*normSq(points[i])));
	return undistorted;
}

// The lens the pairs of every camera that fits one agree on, and every pair's fundamental matrix through it.
// A pair's matches give its fundamental matrix together with the division coefficient of each of its cameras
// (one where both images are one camera's): the pair's vote for its cameras' lenses. A camera's lens is the
// median of its votes; with fewer than LENS_MIN_VOTES it has none and fits none. Every pair's
// fundamental matrix is then estimated on its matches undistorted through those lenses, and a pair it
// leaves fewer than half of MatchConfig::lensFitMatchesPerPair inliers is removed.
void EstimateFundamentals(std::vector<FitPair>& pairs, std::vector<FitCamera>& cameras, const MatchConfig& config, unsigned numThreads)
{
	poselib::RelativePoseOptions opt;
	opt.max_error = config.maxEpipolarError;
	opt.ransac.min_iterations = LENS_RANSAC_MIN_ITERATIONS;
	opt.ransac.max_iterations = LENS_RANSAC_MAX_ITERATIONS;
	poselib::RelativePoseOptions optVote(opt);
	optVote.ransac.max_iterations = LENS_VOTE_MAX_ITERATIONS;
	const size_t minInliers = config.lensFitMatchesPerPair/2;
	TD_TIMER_STARTD();
	// a camera votes with the pairs of its own two images (one lens: the solver is fast and well posed); only one with
	// too few of them votes with its pairs with other cameras
	std::vector<unsigned> numOwnPairs(cameras.size(), 0);
	for (const FitPair& p : pairs)
		if (p.cam1 == p.cam2)
			++numOwnPairs[p.cam1];
	const auto Votes = [&](unsigned c, bool own) { return cameras[c].freeLens && (own || numOwnPairs[c] < LENS_MIN_VOTES); };
	std::vector<std::optional<std::array<double, 2>>> pairVotes(pairs.size());
	#ifdef LENSFIT_USE_OPENMP
	#pragma omp parallel for schedule(dynamic) num_threads(numThreads)
	#endif
	for (int_t i = 0; i < (int_t)pairs.size(); ++i) {
		const FitPair& p = pairs[i];
		if (!Votes(p.cam1, p.cam1 == p.cam2) && !Votes(p.cam2, p.cam1 == p.cam2))
			continue;
		poselib::ProjectiveImagePair radial;
		std::vector<char> inliers;
		const std::vector<poselib::Point2D> x1(Undistorted(p.x1, 0, LENS_VOTE_STRIDE)), x2(Undistorted(p.x2, 0, LENS_VOTE_STRIDE));
		const poselib::RansacStats stats = p.cam1 == p.cam2 ?
			poselib::estimate_shared_rd_fundamental(x1, x2, {}, optVote, &radial, &inliers) :
			poselib::estimate_rd_fundamental(x1, x2, {}, optVote, &radial, &inliers);
		if (stats.num_inliers >= minInliers/LENS_VOTE_STRIDE)
			pairVotes[i] = {radial.camera1.params[4], radial.camera2.params[4]};
	}
	DEBUG("Lenses estimated with the fundamental matrices of their pairs (%s)", TD_TIMER_GET_FMT().c_str());
	std::vector<std::vector<double>> votes(cameras.size());
	FOREACH(i, pairs) {
		const FitPair& p = pairs[i];
		if (!pairVotes[i].has_value())
			continue;
		if (Votes(p.cam1, p.cam1 == p.cam2))
			votes[p.cam1].push_back((*pairVotes[i])[0]);
		if (p.cam2 != p.cam1 && Votes(p.cam2, false))
			votes[p.cam2].push_back((*pairVotes[i])[1]);
	}
	FOREACH(c, cameras) {
		FitCamera& camera = cameras[c];
		if (!camera.freeLens)
			continue;
		if (votes[c].size() < LENS_MIN_VOTES) {
			camera.freeLens = false;
			continue;
		}
		std::nth_element(votes[c].begin(), votes[c].begin() + votes[c].size()/2, votes[c].end());
		camera.division = votes[c][votes[c].size()/2];
	}
	#ifdef LENSFIT_USE_OPENMP
	#pragma omp parallel for schedule(dynamic) num_threads(numThreads)
	#endif
	for (int_t i = 0; i < (int_t)pairs.size(); ++i) {
		FitPair& p = pairs[i];
		Eigen::Matrix3d F;
		if (poselib::estimate_fundamental(Undistorted(p.x1, cameras[p.cam1].division), Undistorted(p.x2, cameras[p.cam2].division), opt, &F, &p.inliers).num_inliers < minInliers)
			p.inliers.clear();
		else
			p.F = Matrix3x3(F);
	}
	pairs.erase(std::remove_if(pairs.begin(), pairs.end(), [](const FitPair& p) { return p.inliers.empty(); }), pairs.end());
	DEBUG("Fundamental matrices of %u pairs estimated through their cameras' lenses (%s)", (unsigned)pairs.size(), TD_TIMER_GET_FMT().c_str());
}

// The focals from the pairs' fundamental matrices (EstimateFocals): every camera that does not trust its focal,
// and every one whose trusted focal its pairs contradict, takes the estimate (fx and fy scaled alike). A camera
// whose pairs do not determine its focal keeps its own; every camera of a pair trusts its focal from here (pairs
// that do not determine a focal verify through the camera's own as well as through any other)
void EstimateFocalsOfPairs(const std::vector<FitPair>& pairs, std::vector<FitCamera>& cameras, const ViewGraphCalibratorConfig& vgConfig, unsigned numThreads)
{
	std::vector<FocalEdge> edges;
	std::vector<double> focals;
	std::vector<bool> trusted;
	for (const FitPair& p : pairs)
		edges.push_back(FocalEdge{p.cam1, p.cam2, p.F});
	for (const FitCamera& camera : cameras) {
		focals.push_back(camera.focal.x);
		trusted.push_back(camera.trusted);
	}
	const std::vector<double> estimates(EstimateFocals(edges, focals, trusted, vgConfig, numThreads));
	FOREACH(c, cameras) {
		FitCamera& camera = cameras[c];
		if (estimates[c] != focals[c]) {
			camera.focal *= estimates[c]/focals[c];
			camera.corner *= focals[c]/estimates[c];
			camera.estimated = true;
		}
	}
	for (const FitPair& p : pairs)
		cameras[p.cam1].trusted = cameras[p.cam2].trusted = true;
}

// Every pair posed from its fundamental matrix at its cameras' focals (the pose that puts the most of its inliers
// in front of both views), and MatchConfig::lensFitMatchesPerPair of its inliers drawn for the joint fit; a pair
// with fewer inliers, or that turns outside MatchConfig::lensFitMinRotation to lensFitMaxRotation, is removed,
// then every pair of a camera left with fewer than MatchConfig::lensFitMinPairs, which fits no lens.
// Every camera that fits its lens starts from the Brown lens closest to the one its pairs agree on, and fits
// beside it the focal the view graph estimated.
void PosePairs(std::vector<FitPair>& pairs, std::vector<FitCamera>& cameras, const MatchConfig& config, unsigned numThreads)
{
	#ifdef LENSFIT_USE_OPENMP
	#pragma omp parallel for schedule(dynamic) num_threads(numThreads)
	#endif
	for (int_t i = 0; i < (int_t)pairs.size(); ++i) {
		FitPair& p = pairs[i];
		const FitCamera& c1 = cameras[p.cam1];
		const FitCamera& c2 = cameras[p.cam2];
		std::vector<uint32_t> draw;
		std::vector<Eigen::Vector3d> bearings1, bearings2;
		const std::vector<poselib::Point2D> u1(Undistorted(p.x1, c1.division)), u2(Undistorted(p.x2, c2.division));
		FOREACH(k, p.inliers) {
			if (!p.inliers[k])
				continue;
			draw.push_back((uint32_t)k);
			bearings1.emplace_back((u1[k]/c1.focal.x).homogeneous().normalized());
			bearings2.emplace_back((u2[k]/c2.focal.x).homogeneous().normalized());
		}
		p.inliers.clear(); // an empty pair is removed below
		if (draw.size() < config.lensFitMatchesPerPair)
			continue;
		KMatrix K1(KMatrix::IDENTITY), K2(KMatrix::IDENTITY);
		K1(0,0) = K1(1,1) = c1.focal.x;
		K2(0,0) = K2(1,1) = c2.focal.x;
		Pose3D pose;
		if (ImagePair::RecoverPose(ImagePair::DecomposeFundamentalMatrix(p.F, K1, K2), bearings1, bearings2, pose) == 0)
			continue;
		const REAL angle = R2D(ACOS(ComputeAngle(pose.R)));
		if (angle < config.lensFitMinRotation || angle > config.lensFitMaxRotation)
			continue;
		p.R0 = pose.R;
		p.t0 = normalized(pose.GetT());
		// lensFitMatchesPerPair of its inliers, drawn by a partial Fisher-Yates shuffle from a generator seeded
		// from the pair's images, so that the same pair always contributes the same ones, on every platform:
		// each index is the engine's raw output, whose sequence the standard fixes, modulo the inliers left to
		// draw from (std::uniform_int_distribution's algorithm is each standard library's own)
		std::mt19937_64 rng(p.id);
		for (unsigned k = 0; k < config.lensFitMatchesPerPair; ++k) {
			std::swap(draw[k], draw[k + rng() % (draw.size() - k)]);
			p.m1.push_back(p.x1[draw[k]]/c1.focal.x);
			p.m2.push_back(p.x2[draw[k]]/c2.focal.x);
		}
		p.inliers.assign(1, 1);
	}
	// the pairs of the joint fit: a camera with too few fits no lens, which can leave another one with too few
	for (bool changed = true; changed; ) {
		changed = false;
		pairs.erase(std::remove_if(pairs.begin(), pairs.end(), [&](const FitPair& p) {
			return p.inliers.empty() || (!cameras[p.cam1].freeLens && !cameras[p.cam2].freeLens); }), pairs.end());
		for (FitCamera& camera : cameras)
			camera.numPairs = 0;
		for (const FitPair& p : pairs) {
			++cameras[p.cam1].numPairs;
			if (p.cam2 != p.cam1)
				++cameras[p.cam2].numPairs;
		}
		for (FitCamera& camera : cameras) {
			if (camera.freeLens && camera.numPairs < config.lensFitMinPairs) {
				camera.freeLens = false;
				changed = true;
			}
		}
	}
	for (const FitPair& p : pairs) {
		for (const Point2d& m : p.m1)
			cameras[p.cam1].reach = MAXF(cameras[p.cam1].reach, norm(m));
		for (const Point2d& m : p.m2)
			cameras[p.cam2].reach = MAXF(cameras[p.cam2].reach, norm(m));
	}
	for (FitCamera& camera : cameras) {
		if (!camera.freeLens)
			continue;
		camera.freeFocal = camera.estimated; // beside its lens: the two trade against each other
		BrownFromDivision(camera.division*SQUARE(camera.focal.x), camera.corner, camera.lens);
		if (!IsLensOneToOne((REAL)camera.lens[0], (REAL)camera.lens[1], LENS_VALID_MARGIN*(REAL)camera.reach))
			camera.lens[0] = camera.lens[1] = 0; // a start the fit could not evaluate
	}
}

// The joint fit of the lenses, with the focal of every camera that estimated it, then the check of the trusted
// focals: the fit again from there with every fitted camera's focal free, a trusted camera taking its focal
// free where its median error then falls MatchConfig::lensFitFocalMinErrorDrop below the fit that held it
// (and where only some do, the fit from the first one with those free). Returns whether the fits were solved.
bool FitLenses(std::vector<FitPair>& pairs, std::vector<FitCamera>& cameras, const MatchConfig& config, unsigned numThreads)
{
	if (!RefineJointly(pairs, cameras, config.lensFitLossScale, numThreads))
		return false;
	if (std::none_of(cameras.begin(), cameras.end(), [](const FitCamera& c) { return c.freeLens && !c.freeFocal; }))
		return true;
	const std::vector<double> mediansHeld(MedianErrors(pairs, cameras));
	std::vector<FitPair> freePairs(pairs);
	std::vector<FitCamera> freeCameras(cameras);
	for (FitCamera& c : freeCameras)
		c.freeFocal = c.IsFitted();
	if (!RefineJointly(freePairs, freeCameras, config.lensFitLossScale, numThreads))
		return true; // the fit that held them stands
	const std::vector<double> mediansFree(MedianErrors(freePairs, freeCameras));
	unsigned numMoved = 0, numHeld = 0;
	FOREACH(c, cameras) {
		if (!cameras[c].freeLens || cameras[c].freeFocal)
			continue;
		// written so that a NaN median, which fails every comparison, keeps the focal
		cameras[c].freeFocal = mediansFree[c] <= (1.0 - (double)config.lensFitFocalMinErrorDrop)*mediansHeld[c];
		++(cameras[c].freeFocal ? numMoved : numHeld);
	}
	if (numMoved == 0)
		return true;
	if (numHeld == 0) {
		pairs.swap(freePairs);
		cameras.swap(freeCameras);
		return true;
	}
	return RefineJointly(pairs, cameras, config.lensFitLossScale, numThreads);
}

} // namespace

REAL SFM::LensDisplacement(REAL focal, REAL k1, REAL k2, REAL radius)
{
	ASSERT(focal > 0 && radius >= 0);
	const double rd = radius/focal;
	return radius - rd*UndistortionScale<double>(k1, k2, rd)*focal;
}

bool SFM::IsLensOneToOne(REAL k1, REAL k2, REAL radius)
{
	ASSERT(radius > 0);
	// D(r) = r (1 + k1 r^2 + k2 r^4) rises from 0 while D'(r) = 1 + 3 k1 s + 5 k2 s^2 stays positive,
	// s = r^2: it is one to one out to `radius` when it passes it before the first positive root s* of
	// D', or when D' has none (then D rises without bound: k2 > 0, or k2 = 0 and k1 >= 0)
	REAL sStar = -1;
	if (k2 == 0) {
		if (k1 < 0)
			sStar = REAL(-1)/(3*k1);
	} else {
		const REAL disc = 9*k1*k1 - 20*k2;
		if (disc >= 0) {
			const REAL root = SQRT(disc);
			for (const REAL s : {(-3*k1 - root)/(10*k2), (-3*k1 + root)/(10*k2)})
				if (s > 0 && (sStar < 0 || s < sStar))
					sStar = s;
		}
	}
	if (sStar < 0)
		return true;
	return SQRT(sStar)*(1 + k1*sStar + k2*sStar*sStar) > radius;
}


std::unordered_set<CameraPtr> LensFitReport::ChangedCameras() const
{
	std::unordered_set<CameraPtr> changed;
	for (const LensFitOutcome& outcome : cameras)
		if (outcome.status == LensFitOutcome::FITTED || outcome.focal != outcome.focalBefore || outcome.trustGained)
			changed.insert(outcome.pCamera);
	return changed;
}

LensFitReport SFM::CalibrateFocalsAndFitLenses(PairsMatcher& pairsMatcher, const ViewGraphCalibratorConfig& vgConfig)
{
	// every pair draws at least one match; the rotation band is not empty, the error drops are fractions, and the loss has a scale
	static_assert(MatchConfig::lensFitMinPairs >= 1 && MatchConfig::lensFitMaxPairs >= MatchConfig::lensFitMinPairs && MatchConfig::lensFitMatchesPerPair >= 2);
	static_assert(MatchConfig::lensFitMinRotation <= MatchConfig::lensFitMaxRotation);
	static_assert(MatchConfig::lensFitMinErrorDrop >= 0 && MatchConfig::lensFitMinErrorDrop < 1);
	static_assert(MatchConfig::lensFitFocalMinErrorDrop >= 0 && MatchConfig::lensFitFocalMinErrorDrop < 1);
	static_assert(MatchConfig::lensFitLossScale > 0);
	TD_TIMER_START();
	Scene& scene = pairsMatcher.GetScene();
	const MatchConfig& config = pairsMatcher.GetConfig();
	const unsigned numThreads = scene.nMaxThreads;
	const double lossScale = config.lensFitLossScale;
	LensFitReport report;
	report.cameras.resize(scene.cameras.size());
	FOREACH(c, scene.cameras)
		report.cameras[c].pCamera = scene.cameras[c];

	// the cameras and their pairs; the lens each camera's pairs agree on and the pairs' fundamental matrices through it
	std::vector<FitCamera> cameras(MakeCameras(scene, config.lensFitEnabled));
	std::vector<FitPair> pairs(MakePairs(scene, cameras, config));
	EstimateFundamentals(pairs, cameras, config, numThreads);
	// the focals the fundamental matrices give
	if (config.viewGraphCalibrationEnabled)
		EstimateFocalsOfPairs(pairs, cameras, vgConfig, numThreads);
	else
		pairs.erase(std::remove_if(pairs.begin(), pairs.end(), [&](const FitPair& p) { return !cameras[p.cam1].trusted || !cameras[p.cam2].trusted; }), pairs.end());
	// the lenses, and the focals with them, on the matches themselves
	PosePairs(pairs, cameras, config, numThreads);
	std::vector<FitPair> noLensPairs(pairs);
	const bool solved = FitLenses(pairs, cameras, config, numThreads);
	// the verdict on every fitted lens, against what the poses alone explain without it at the fitted focal: it is kept, with
	// the focal fitted beside it, where it stays one to one past the image corner, the focal within LENS_MAX_FOCAL_CHANGE of its
	// start (LENS_MILD_MAX_FOCAL_CHANGE unless the lens is strong), and it lowers the median error lensFitMinErrorDrop
	std::vector<FitCamera> noLens(cameras);
	for (FitCamera& c : noLens)
		c.lens[0] = c.lens[1] = 0;
	const std::vector<double> mediansFit(MedianErrors(pairs, cameras));
	RefinePosesAlone(noLensPairs, noLens, lossScale, numThreads);
	const std::vector<double> mediansNoLens(MedianErrors(noLensPairs, noLens));
	bool refit = false;
	FOREACH(f, cameras) {
		FitCamera& fc = cameras[f];
		LensFitOutcome& outcome = report.cameras[fc.idxScene];
		outcome.numPairs = fc.numPairs;
		if (fc.given || !config.lensFitEnabled)
			outcome.status = LensFitOutcome::EXCLUDED;
		else if (!fc.freeLens)
			outcome.status = LensFitOutcome::TOO_FEW_PAIRS;
		else {
			const REAL scale = (REAL)std::exp(fc.lens[2]), focal = REAL(0.5)*(REAL)(fc.focal.x + fc.focal.y);
			const bool oneToOne = IsLensOneToOne((REAL)fc.lens[0], (REAL)fc.lens[1], LENS_VALID_MARGIN*(REAL)fc.corner/scale);
			outcome.k1 = (REAL)fc.lens[0];
			outcome.k2 = (REAL)fc.lens[1];
			outcome.medianBefore = mediansNoLens[f];
			outcome.medianAfter = mediansFit[f];
			outcome.cornerDisplacement = oneToOne ? LensDisplacement(focal*scale, outcome.k1, outcome.k2, (REAL)fc.corner*focal) : REAL(0);
			// written so that a NaN median, which fails every comparison, refuses the lens
			const bool strong = mediansFit[f] <= (1.0 - LENS_STRONG_ERROR_DROP)*mediansNoLens[f];
			outcome.status = solved && oneToOne && ABS(fc.lens[2]) <= LOGN(strong ? LENS_MAX_FOCAL_CHANGE : LENS_MILD_MAX_FOCAL_CHANGE) &&
				mediansNoLens[f] >= LENS_MIN_MEDIAN_ERROR && mediansFit[f] <= (1.0 - (double)config.lensFitMinErrorDrop)*mediansNoLens[f] ?
				LensFitOutcome::FITTED : (solved && !oneToOne) ? LensFitOutcome::FOLDS : LensFitOutcome::NO_ERROR_DROP;
		}
		// a focal fitted beside a lens that is not kept follows that lens' noise: the view graph's estimate stands (it read
		// every match of the pairs, the fit a draw of them), and a trusted focal the check freed is fitted again without the
		// lens, every other camera held as fitted; a fit the solver could not complete leaves every camera as the fit found it
		const bool refused = fc.freeLens && outcome.status != LensFitOutcome::FITTED;
		if (refused || !solved)
			fc.lens[0] = fc.lens[1] = fc.lens[2] = 0;
		fc.freeFocal = fc.freeFocal && refused && solved && !fc.estimated;
		fc.freeLens = false;
		refit = refit || fc.freeFocal;
	}
	if (refit) {
		const bool refitted = RefineJointly(pairs, cameras, lossScale, numThreads);
		for (FitCamera& fc : cameras)
			if (fc.freeFocal && (!refitted || ABS(fc.lens[2]) > LOGN(LENS_MAX_FOCAL_CHANGE)))
				fc.lens[2] = 0;
	}
	// the cameras take their focals and lenses
	FOREACH(f, cameras) {
		const FitCamera& fc = cameras[f];
		PinholeCamera& pinhole = *static_cast<PinholeCamera*>(scene.cameras[fc.idxScene]);
		LensFitOutcome& outcome = report.cameras[fc.idxScene];
		outcome.focalBefore = REAL(0.5)*(pinhole.fx + pinhole.fy);
		const REAL scale = REAL(0.5)*(REAL)(fc.focal.x + fc.focal.y)*(REAL)std::exp(fc.lens[2])/outcome.focalBefore;
		pinhole.fx *= scale;
		pinhole.fy *= scale;
		outcome.focal = REAL(0.5)*(pinhole.fx + pinhole.fy);
		outcome.trustGained = fc.trusted && !pinhole.TrustIntrinsics();
		pinhole.trustIntrinsics = fc.trusted;
		switch (outcome.status) {
		case LensFitOutcome::FITTED:
			pinhole.SetDistortion(outcome.k1, outcome.k2, 0, 0);
			VERBOSE("Camera %u calibrated from %u pairs: focal %.2f -> %.2f px, lens k1 %.4f, k2 %.4f (%.1f px at the corner), median error %.3f -> %.3f px",
				fc.idxScene, outcome.numPairs, outcome.focalBefore, outcome.focal, outcome.k1, outcome.k2, outcome.cornerDisplacement, outcome.medianBefore, outcome.medianAfter);
			break;
		case LensFitOutcome::FOLDS:
		case LensFitOutcome::NO_ERROR_DROP:
			VERBOSE("Camera %u: focal %.2f -> %.2f px, lens not kept (%s): k1 %.4f, k2 %.4f from %u pairs, median error %.3f -> %.3f px",
				fc.idxScene, outcome.focalBefore, outcome.focal, outcome.status == LensFitOutcome::FOLDS ? "it folds before the image corner" : "it does not lower the median error enough",
				outcome.k1, outcome.k2, outcome.numPairs, outcome.medianBefore, outcome.medianAfter);
			break;
		default:
			if (outcome.focal != outcome.focalBefore || outcome.trustGained || outcome.status == LensFitOutcome::TOO_FEW_PAIRS)
				VERBOSE("Camera %u: focal %.2f -> %.2f px%s", fc.idxScene, outcome.focalBefore, outcome.focal,
					outcome.status == LensFitOutcome::TOO_FEW_PAIRS ? String::FormatString(", lens not fitted (%u pairs, %u needed)", outcome.numPairs, config.lensFitMinPairs).c_str() : "");
			break;
		}
	}
	report.seconds = TD_TIMER_GET()/1000;
	// every pair of a camera whose focal or lens changed verified again through them
	const std::unordered_set<CameraPtr> changed(report.ChangedCameras());
	if (!changed.empty()) {
		pairsMatcher.ComputeRelativePoses(true, false, changed);
		VERBOSE("Focals and lenses: %u of %u cameras changed, their pairs verified again (%s)", (unsigned)changed.size(), (unsigned)scene.cameras.size(), TD_TIMER_GET_FMT().c_str());
	}
	return report;
}
/*----------------------------------------------------------------*/

#pragma pop_macro("VERBOSE")
