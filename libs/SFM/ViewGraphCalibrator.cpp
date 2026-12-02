////////////////////////////////////////////////////////////////////
// ViewGraphCalibrator.cpp
//
// Copyright 2007 cDc@seacave
// Distributed under the Boost Software License, Version 1.0
// (See http://www.boost.org/LICENSE_1_0.txt)

#include "Common.h"
#include "ViewGraphCalibrator.h"
#include "Scene.h"

#pragma push_macro("VERBOSE")
#undef VERBOSE
#pragma push_macro("LOG")
#undef LOG
#pragma push_macro("CHECK")
#undef CHECK
#pragma push_macro("DEBUG_EXTRA")
#undef DEBUG_EXTRA
#include <ceres/ceres.h>
#pragma pop_macro("DEBUG_EXTRA")
#pragma pop_macro("CHECK")
#pragma pop_macro("LOG")
#pragma pop_macro("VERBOSE")

using namespace SFM;


// D E F I N E S ///////////////////////////////////////////////////

#pragma push_macro("VERBOSE")
#undef VERBOSE
#define VERBOSE(...) LOG(lt, __VA_ARGS__)


// S T R U C T S ///////////////////////////////////////////////////

DEFINE_LOG_NAME(lt, _T("ViewGhCa"));

namespace {

// One pair's constraint on the focals of its two cameras: the distance of A = D2 G D1 to the essential manifold
// relative to its norm, D = diag(f, f, 1) and G the pair's fundamental matrix with both principal points at the
// origin. A has rank 2, so between the complements of its two null spaces it is a 2x2 matrix C with the same
// singular values, and A is essential when C is a scaled rotation or reflection: two linear conditions on C,
// the two components of the residual, whose squared norm is (s1 - s2)^2 / (2 (s1^2 + s2^2)).
// The parameters are the logarithms of the focals.
struct EssentialManifoldError {
	Eigen::Matrix3d G;      // of rank 2 and unit norm (x2^T G x1 = 0)
	Eigen::Vector3d n1, n2; // its right and left null vectors: those of A are (n.x, n.y, f n.z)
	Eigen::Vector3d u1, u2; // a unit vector orthogonal to each null vector of A at every focal
	double sign;            // of det C: C is compared with the rotations (1) or the reflections (-1), the same at every focal

	// from the pair's fundamental matrix and any focals of its cameras
	EssentialManifoldError(const Matrix3x3& F, double focal1, double focal2) {
		const Eigen::JacobiSVD<Eigen::Matrix3d> svd(Eigen::Matrix3d(Matrix3x3d(F)), Eigen::ComputeFullU | Eigen::ComputeFullV);
		const Eigen::Vector3d s(svd.singularValues());
		ASSERT(s(1) > 0); // a fundamental matrix
		G = svd.matrixU()*Eigen::Vector3d(s(0), s(1), 0).asDiagonal()*svd.matrixV().transpose()/Eigen::Vector2d(s(0), s(1)).norm();
		n1 = svd.matrixV().col(2);
		n2 = svd.matrixU().col(2);
		// the null vector of A stays in the plane of (n.x, n.y, 0) and the optical axis; on the axis any vector across it does
		const auto Across = [](const Eigen::Vector3d& n) {
			const Eigen::Vector3d u(n.y(), -n.x(), 0);
			return u.norm() > 1e-12 ? Eigen::Vector3d(u.normalized()) : Eigen::Vector3d(Eigen::Vector3d::UnitX());
		};
		u1 = Across(n1);
		u2 = Across(n2);
		sign = Reduced(focal1, focal2).determinant() < 0 ? -1 : 1;
	}

	// C at the focals f1, f2
	template <typename T>
	Eigen::Matrix<T,2,2> Reduced(const T& f1, const T& f2) const {
		typedef Eigen::Matrix<T,3,1> Vec3;
		Eigen::Matrix<T,3,3> A(G.cast<T>());
		A.template topRows<2>() *= f2;
		A.template leftCols<2>() *= f1;
		const Vec3 a1(u1.cast<T>()), a2(u2.cast<T>());
		const Vec3 b1(Vec3(T(n1.x()), T(n1.y()), f1*n1.z()).normalized().cross(a1));
		const Vec3 b2(Vec3(T(n2.x()), T(n2.y()), f2*n2.z()).normalized().cross(a2));
		Eigen::Matrix<T,2,2> C;
		C << a2.dot(A*a1), a2.dot(A*b1),
		     b2.dot(A*a1), b2.dot(A*b1);
		return C;
	}

	template <typename T>
	bool operator()(const T* const logFocal1, const T* const logFocal2, T* residual) const {
		const Eigen::Matrix<T,2,2> C(Reduced(T(ceres::exp(logFocal1[0])), T(ceres::exp(logFocal2[0]))));
		const T scale(M_SQRT2*C.norm());
		residual[0] = (C(0,0) - sign*C(1,1))/scale;
		residual[1] = (C(0,1) + sign*C(1,0))/scale;
		return true;
	}
	// both images of one camera
	template <typename T>
	bool operator()(const T* const logFocal, T* residual) const {
		return (*this)(logFocal, logFocal, residual);
	}

	// The squared focal of the first camera (second: of G transposed) the pair alone gives, in closed form (Bougnoux);
	// not positive where the pair does not determine it
	double ClosedFormFocalSq(bool second) const {
		const Eigen::Matrix3d M(second ? Eigen::Matrix3d(G.transpose()) : G);
		const Eigen::Vector3d e(second ? n1 : n2); // the epipole of the other image: M^T e = 0
		const Eigen::Vector3d p(0, 0, 1);
		const Eigen::Matrix3d I2(Eigen::Vector3d(1, 1, 0).asDiagonal());
		const Eigen::Vector3d l(M.transpose()*I2*p.cross(e)); // (p^T [e]x I2 M)^T
		const double den = l.dot(I2*M.transpose()*p);
		return den == 0 ? 0.0 : -l.dot(p)*M(2,2)/den;
	}
};

// The value at the share q of the sorted `values`
double Quantile(std::vector<double>& values, double q) {
	ASSERT(!values.empty());
	const auto it = values.begin() + (size_t)(q*(values.size() - 1));
	std::nth_element(values.begin(), it, values.end());
	return *it;
}

} // namespace

std::vector<double> SFM::EstimateFocals(const std::vector<FocalEdge>& edges, const std::vector<double>& focals, const std::vector<bool>& trusted,
	const ViewGraphCalibratorConfig& config, unsigned numThreads)
{
	ASSERT(focals.size() == trusted.size());
	TD_TIMER_STARTD();
	const size_t numCameras = focals.size();
	// every edge's residual, and its votes: the focals the pair alone gives, as ratios of each camera's own
	std::vector<EssentialManifoldError> errors;
	errors.reserve(edges.size());
	std::vector<std::vector<double>> votes(numCameras);
	for (const FocalEdge& edge : edges) {
		ASSERT(edge.camera1 < numCameras && edge.camera2 < numCameras && focals[edge.camera1] > 0 && focals[edge.camera2] > 0);
		const EssentialManifoldError& error = errors.emplace_back(edge.F, focals[edge.camera1], focals[edge.camera2]);
		for (const bool second : {false, true}) {
			const unsigned c = second ? edge.camera2 : edge.camera1;
			const double focalSq = error.ClosedFormFocalSq(second);
			const double ratio = focalSq > 0 ? SQRT(focalSq)/focals[c] : 0;
			if (ratio < config.minFocalRatio || ratio > config.maxFocalRatio)
				continue;
			votes[c].push_back(ratio);
		}
	}
	// the median vote of every camera whose votes agree, else 0
	std::vector<double> consensus(numCameras, 0);
	for (size_t c = 0; c < numCameras; ++c) {
		std::vector<double>& v = votes[c];
		if (v.size() < config.minVotes)
			continue;
		const double q25 = Quantile(v, 0.25), q50 = Quantile(v, 0.5), q75 = Quantile(v, 0.75);
		if (q75 < config.maxVoteSpread*q25)
			consensus[c] = q50;
		DEBUG("Focal votes of camera %u (%.2f px%s): %u, quartiles %.2f %.2f %.2f", (unsigned)c, focals[c], trusted[c] ? ", trusted" : "", (unsigned)v.size(), q25, q50, q75);
	}
	// the fit of the cameras to estimate, the others held: every camera's focal, its own where its pairs do not determine
	// it; none where the fit fails
	const auto Fit = [&](const std::vector<char>& estimate) -> std::vector<double> {
		// each starts from the median of its votes where they agree, else from its own focal scaled by the median vote of the scene
		std::vector<double> sceneVotes;
		for (size_t c = 0; c < numCameras; ++c)
			if (estimate[c])
				sceneVotes.insert(sceneVotes.end(), votes[c].begin(), votes[c].end());
		const double sceneRatio = sceneVotes.empty() ? 1.0 : Quantile(sceneVotes, 0.5);
		std::vector<double> logFocals(numCameras);
		for (size_t c = 0; c < numCameras; ++c)
			logFocals[c] = LOGN(focals[c]*(!estimate[c] ? 1.0 : consensus[c] > 0 ? consensus[c] : sceneRatio));
		ceres::Problem::Options problemOptions;
		problemOptions.loss_function_ownership = ceres::DO_NOT_TAKE_OWNERSHIP;
		ceres::Problem problem(problemOptions);
		ceres::LossFunctionWrapper loss(new ceres::CauchyLoss(config.warmupLossScale), ceres::TAKE_OWNERSHIP);
		FOREACH(e, edges) {
			const FocalEdge& edge = edges[e];
			if (!estimate[edge.camera1] && !estimate[edge.camera2])
				continue;
			if (edge.camera1 == edge.camera2)
				problem.AddResidualBlock(new ceres::AutoDiffCostFunction<EssentialManifoldError, 2, 1>(new EssentialManifoldError(errors[e])), &loss, &logFocals[edge.camera1]);
			else
				problem.AddResidualBlock(new ceres::AutoDiffCostFunction<EssentialManifoldError, 2, 1, 1>(new EssentialManifoldError(errors[e])), &loss, &logFocals[edge.camera1], &logFocals[edge.camera2]);
		}
		if (problem.NumResidualBlocks() == 0)
			return focals;
		for (size_t c = 0; c < numCameras; ++c)
			if (!estimate[c] && problem.HasParameterBlock(&logFocals[c]))
				problem.SetParameterBlockConstant(&logFocals[c]);
		ceres::Solver::Options options;
		options.linear_solver_type = numCameras < 50 ? ceres::DENSE_NORMAL_CHOLESKY : ceres::SPARSE_NORMAL_CHOLESKY;
		options.max_num_iterations = 500;
		options.function_tolerance = options.gradient_tolerance = options.parameter_tolerance = 1e-10;
		options.num_threads = (int)numThreads;
		options.logging_type = ceres::SILENT;
		for (const bool warmup : {true, false}) {
			if (!warmup)
				loss.Reset(new ceres::TukeyLoss(config.lossScale), ceres::TAKE_OWNERSHIP);
			ceres::Solver::Summary summary;
			ceres::Solve(options, &problem, &summary);
			DEBUG_EXTRA("View-graph calibration (%s): %s", warmup ? "Cauchy" : "Tukey", summary.BriefReport().c_str());
			if (!summary.IsSolutionUsable())
				return {};
		}
		// each estimate's support, the camera's pairs within the loss scale, and its standard error: the scatter of their
		// residuals over their sensitivity to its log focal
		std::vector<double> sumSq(numCameras, 0), sumSensitivitySq(numCameras, 0);
		std::vector<unsigned> numPairs(numCameras, 0), numInliers(numCameras, 0);
		FOREACH(e, edges) {
			typedef ceres::Jet<double,2> Jet;
			const unsigned c1 = edges[e].camera1, c2 = edges[e].camera2;
			const Jet l1(logFocals[c1], 0), l2(logFocals[c2], 1);
			Jet r[2];
			errors[e](&l1, &l2, r);
			const double sq = SQUARE(r[0].a) + SQUARE(r[1].a);
			++numPairs[c1];
			if (c2 != c1)
				++numPairs[c2];
			if (sq >= SQUARE(config.lossScale))
				continue;
			const Eigen::Vector2d d1(r[0].v[0], r[1].v[0]), d2(r[0].v[1], r[1].v[1]);
			const auto Add = [&](unsigned c, double sensitivitySq) { sumSq[c] += sq; sumSensitivitySq[c] += sensitivitySq; ++numInliers[c]; };
			if (c1 == c2)
				Add(c1, (d1 + d2).squaredNorm());
			else {
				Add(c1, d1.squaredNorm());
				Add(c2, d2.squaredNorm());
			}
		}
		std::vector<double> fitted(focals);
		for (size_t c = 0; c < numCameras; ++c) {
			if (!estimate[c] || !problem.HasParameterBlock(&logFocals[c]))
				continue;
			const double stdError = sumSensitivitySq[c] > 0 ? SQRT(sumSq[c]/MAXF(1.0, 2.0*numInliers[c] - 1)/sumSensitivitySq[c]) : std::numeric_limits<double>::infinity();
			DEBUG("Fitted focal of camera %u: %.2f px, standard error %.2f%% from %u of %u pairs", (unsigned)c, EXP(logFocals[c]), 100*stdError, numInliers[c], numPairs[c]);
			if (stdError <= (trusted[c] ? config.maxTrustedFocalStdError : config.maxFocalStdError) && numInliers[c] >= config.minSupport*numPairs[c])
				fitted[c] = EXP(logFocals[c]);
		}
		return fitted;
	};
	// a trusted camera with enough votes is estimated with the others, then held again where the estimate confirms its focal
	// (or is none: its pairs do not determine one)
	std::vector<char> estimate(numCameras);
	for (size_t c = 0; c < numCameras; ++c)
		estimate[c] = !trusted[c] || votes[c].size() >= config.minTrustedVotes;
	std::vector<double> fitted(Fit(estimate));
	bool confirmed = false;
	for (size_t c = 0; c < numCameras && !fitted.empty(); ++c) {
		if (!trusted[c] || !estimate[c])
			continue;
		const double ratio = fitted[c]/focals[c];
		estimate[c] = ratio > config.maxTrustedFocalRatio || ratio*config.maxTrustedFocalRatio < 1;
		DEBUG("Trusted focal of camera %u %s by the view graph: %.2f px against %.2f px", (unsigned)c, estimate[c] ? "contradicted" : "kept", focals[c], fitted[c]);
		confirmed = confirmed || !estimate[c];
	}
	if (confirmed)
		fitted = Fit(estimate);
	if (fitted.empty()) {
		VERBOSE("warning: view-graph calibration failed, no focal estimated");
		return focals;
	}
	unsigned numEstimated = 0;
	for (size_t c = 0; c < numCameras; ++c) {
		if (fitted[c] == focals[c])
			continue;
		const double ratio = fitted[c]/focals[c];
		if (ratio < config.minFocalRatio || ratio > config.maxFocalRatio) {
			VERBOSE("warning: focal of camera %u not estimated: %.2f px is %.2f times its start %.2f px", (unsigned)c, fitted[c], ratio, focals[c]);
			fitted[c] = focals[c];
			continue;
		}
		VERBOSE("Focal of camera %u estimated from the view graph: %.2f -> %.2f px (%u votes%s)", (unsigned)c, focals[c], fitted[c],
			(unsigned)votes[c].size(), consensus[c] > 0 ? ", in agreement" : "");
		++numEstimated;
	}
	DEBUG("View-graph calibration: %u cameras estimated from %u pairs (%s)", numEstimated, (unsigned)edges.size(), TD_TIMER_GET_FMT().c_str());
	return fitted;
}

std::unordered_set<CameraPtr> SFM::CalibrateFocalsFromViewGraph(Scene& scene, const ViewGraphCalibratorConfig& config)
{
	// every pinhole camera's focal, and every weighty pair's fundamental matrix moved about the principal points
	std::unordered_map<const Camera*, unsigned> cameraIndex;
	std::vector<double> focals(scene.cameras.size(), 1.0);
	std::vector<bool> trusted(scene.cameras.size(), true);
	FOREACH(c, scene.cameras) {
		cameraIndex.emplace(scene.cameras[c], (unsigned)c);
		if (scene.cameras[c]->GetType() != CameraType::PINHOLE)
			continue;
		const PinholeCamera& camera = *static_cast<const PinholeCamera*>(scene.cameras[c]);
		focals[c] = 0.5*(camera.fx + camera.fy);
		trusted[c] = camera.TrustIntrinsics();
	}
	std::vector<FocalEdge> edges;
	for (const ImagePair& pair : scene.pairs) {
		const Image& img1 = scene.images[pair.ID1];
		const Image& img2 = scene.images[pair.ID2];
		if (!pair.F.has_value() || img1.GetCameraType() != CameraType::PINHOLE || img2.GetCameraType() != CameraType::PINHOLE ||
			(img1.TrustIntrinsics() && img2.TrustIntrinsics()) ||
			pair.GetNumWeightedInliers() < config.minInliers || !pair.ExceedsWeightBar(config.minPairWeight))
			continue;
		KMatrix T1(KMatrix::IDENTITY), T2(KMatrix::IDENTITY);
		T1(0,2) = static_cast<const PinholeCamera*>(img1.pCamera)->cx; T1(1,2) = static_cast<const PinholeCamera*>(img1.pCamera)->cy;
		T2(0,2) = static_cast<const PinholeCamera*>(img2.pCamera)->cx; T2(1,2) = static_cast<const PinholeCamera*>(img2.pCamera)->cy;
		edges.push_back(FocalEdge{cameraIndex.at(img1.pCamera), cameraIndex.at(img2.pCamera), ImagePair::DecomposeFundamentalMatrix(pair.F.value(), T1, T2)});
	}
	const std::vector<double> estimates(EstimateFocals(edges, focals, trusted, config, scene.nMaxThreads));
	std::unordered_set<CameraPtr> estimated;
	FOREACH(c, scene.cameras) {
		if (estimates[c] == focals[c])
			continue;
		PinholeCamera& camera = *static_cast<PinholeCamera*>(scene.cameras[c]);
		camera.fx = camera.fy = (REAL)estimates[c];
		camera.trustIntrinsics = true;
		estimated.insert(scene.cameras[c]);
	}
	return estimated;
}
/*----------------------------------------------------------------*/

#pragma pop_macro("VERBOSE")
