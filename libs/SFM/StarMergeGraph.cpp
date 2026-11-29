/*
 * StarMergeGraph.cpp
 *
 * Copyright (c) 2014-2025 SEACAVE
 */

#include "Common.h"
#include "StarMergeGraph.h"
#include "GlobalRotationAveraging.h"
#include "GlobalScaleAveraging.h"
#include "GlobalTranslationAveraging.h"
#include "../Math/DisjointSet.h"
#pragma push_macro("VERBOSE")
#undef VERBOSE
#pragma push_macro("LOG")
#undef LOG
#pragma push_macro("DEBUG_EXTRA")
#undef DEBUG_EXTRA
#include <ceres/ceres.h>
#pragma pop_macro("DEBUG_EXTRA")
#pragma pop_macro("LOG")
#pragma pop_macro("VERBOSE")

using namespace SFM;


// D E F I N E S ///////////////////////////////////////////////////


// S T R U C T S ///////////////////////////////////////////////////

namespace {

// the weight of a scale equation grows with the smaller ray angle of its two edges up to this many degrees
constexpr REAL kScaleAngleSaturation = 20;
// a translation's error is read against its baseline: the smaller of the claimed and the solved one, but not
// under this share of the claimed one (a claim far too long reads as gross, not as fine)
constexpr REAL kBaselineFloorRatio = 0.1;

// Per node, whether it lies in the largest connected component of the graph of the given pairs, ties to the
// component of the lowest node; no node when there is no pair
template <typename Pair>
std::vector<bool> LargestComponent(uint32_t numNodes, const std::vector<Pair>& pairs)
{
	std::vector<bool> inComponent(numNodes, false);
	if (pairs.empty())
		return inComponent;
	DisjointSet<uint32_t> sets(numNodes);
	for (const Pair& pair : pairs)
		sets.UnionMin(pair.idxA, pair.idxB);
	const uint32_t root = sets.CompressAllPaths().GetLargestComponentRoot();
	for (uint32_t i = 0; i < numNodes; ++i)
		inComponent[i] = sets.Find(i) == root;
	return inComponent;
}

// the residual of an edge of the joint refinement: offset - s (C_member - C_centre)
struct OffsetError
{
	const Point3 offset;
	template <typename T>
	bool operator()(const T* centre, const T* member, const T* scale, T* residual) const {
		for (int k = 0; k < 3; ++k)
			residual[k] = T(offset[k]) - scale[0] * (member[k] - centre[k]);
		return true;
	}
};

} // namespace

const char* StarMergeGraph::ToString(Unregistered reason)
{
	switch (reason) {
	case Unregistered::NO: return "registered";
	case Unregistered::NO_EDGE: return "in no edge";
	case Unregistered::EDGES_DROPPED: return "every edge dropped";
	case Unregistered::NO_ROTATION: return "no rotation";
	case Unregistered::NO_TRANSLATION_EDGE: return "no translation edge";
	case Unregistered::TRANSLATION_COMPONENT: return "another translation component";
	case Unregistered::TRANSLATION_OUTLIER: return "translation outlier";
	case Unregistered::PRUNED: return "pruned";
	}
	ASSERT("unknown reason" == NULL);
	return "";
}
/*----------------------------------------------------------------*/

StarMergeGraph::StarMergeGraph(const StarMergeGraphConfig& _config, IIndex _numImages, const std::vector<Star>& _stars)
	: config(_config), numImages(_numImages), stars(_stars)
{
	ASSERT(config.minRayAngle >= 0 && config.maxRotationError > 0 && config.maxTwoWayRotation > 0 && config.maxTwoWayDirection > 0);
	ASSERT(config.scaleSigma > 1 && config.scaleSigmaStart >= config.scaleSigma);
	ASSERT(config.translationSigma > 0 && config.translationSigmaStart >= config.translationSigma);
	ASSERT(config.robustRounds > 0 && config.refineHuber > 0 && config.pruneSharedCameras > 0);
	#ifndef _RELEASE
	// one STAR per centre, by size descending, equal sizes by centre descending
	FOREACH(s, stars) {
		ASSERT(!stars[s].members.empty() && stars[s].Center() < numImages);
		ASSERT(s == 0 || stars[s-1].members.size() > stars[s].members.size() ||
			(stars[s-1].members.size() == stars[s].members.size() && stars[s-1].Center() > stars[s].Center()));
	}
	#endif
}

// One directed edge centre -> member per posed member of every usable STAR, each linked to the edge of the
// opposite direction when the member's own STAR holds the centre
void StarMergeGraph::BuildEdges()
{
	edges.clear();
	FOREACH(s, stars) {
		const Star& star = stars[s];
		if (star.failure != NULL)
			continue;
		const Member& centre = star.members.front();
		ASSERT(centre.posed);
		// the weight of an edge: the member's support over that of the best supported member
		REAL peak = 0;
		for (size_t j = 1; j < star.members.size(); ++j)
			if (star.members[j].posed)
				peak = MAXF(peak, star.members[j].support);
		for (size_t j = 1; j < star.members.size(); ++j) {
			const Member& member = star.members[j];
			ASSERT(member.image < numImages && member.image != centre.image);
			if (!member.posed)
				continue;
			Edge& edge = edges.emplace_back();
			edge.star = (uint32_t)s;
			edge.center = centre.image;
			edge.member = member.image;
			edge.weight = peak > 0 ? member.support / peak : REAL(0);
			edge.rayAngle = member.rayAngle;
			edge.relPose = member.pose / centre.pose;
			if (edge.weight <= 0)
				edge.state = EdgeState::ZERO_SUPPORT;
			else if (norm(edge.relPose.C) <= ZEROTOLERANCE<REAL>())
				edge.state = EdgeState::ZERO_BASELINE;
		}
	}
	// link the two directions of an image pair: the edges A -> B and B -> A
	std::unordered_map<PairIdx, uint32_t> edgeOf; // (centre, member) -> edge
	edgeOf.reserve(edges.size());
	FOREACH(i, edges)
		edgeOf.emplace(PairIdx(edges[i].center, edges[i].member), (uint32_t)i);
	for (Edge& edge : edges) {
		const auto it = edgeOf.find(PairIdx(edge.member, edge.center));
		if (it != edgeOf.end())
			edge.reverse = it->second;
	}
}

// An image pair seen from both its STARs must agree on the relative rotation and on the direction of the
// baseline, else both edges are dropped
void StarMergeGraph::DropTwoWayInconsistentEdges()
{
	FOREACH(i, edges) {
		Edge& edge = edges[i];
		if (edge.reverse == NO_ID || edge.reverse < i)
			continue;
		Edge& reverse = edges[edge.reverse];
		// the reverse edge, turned around, is the member seen from the centre once more
		const Pose3D turned(reverse.relPose.Inverse());
		const REAL errorRotation = R2D(ACOS(ComputeAngle(Matrix3x3(edge.relPose.R), Matrix3x3(turned.R))));
		if (errorRotation <= config.maxTwoWayRotation &&
			(norm(edge.relPose.C) <= ZEROTOLERANCE<REAL>() || norm(turned.C) <= ZEROTOLERANCE<REAL>() ||
			 DirectionAngleDeg(edge.relPose.C, turned.C) <= config.maxTwoWayDirection))
			continue;
		for (Edge* dropped : {&edge, &reverse})
			if (dropped->state == EdgeState::ALIVE)
				dropped->state = EdgeState::TWO_WAY_INCONSISTENT;
	}
}

// Rotations: one relative rotation per image pair, its alive edge of larger weight, solved unweighted (the
// weights only seed the spanning tree); every alive edge is then judged against the solution and dropped past
// maxRotationError, and the rotations are solved once more without the dropped ones
bool StarMergeGraph::SolveRotations()
{
	GlobalRotationEstimatorOptions options;
	options.useWeight = false;
	const REAL minCosAngle = COS(D2R(config.maxRotationError));
	std::vector<Point3> solution;
	for (unsigned pass = 0; pass < 2; ++pass) {
		// 1. the edge of larger weight of every image pair
		std::map<PairIdx, uint32_t> bestEdges; // ordered: the order of the pairs does not depend on the edges'
		FOREACH(i, edges) {
			if (edges[i].state != EdgeState::ALIVE)
				continue;
			const auto [it, inserted] = bestEdges.emplace(MakePairIdx(edges[i].center, edges[i].member), (uint32_t)i);
			if (!inserted && edges[i].weight > edges[it->second].weight)
				it->second = (uint32_t)i;
		}
		if (bestEdges.empty()) {
			VERBOSE("error: star merge: no usable STAR joins two images");
			return false;
		}
		// 2. the rotations of the largest component of those pairs
		std::vector<RotationPair> pairs;
		pairs.reserve(bestEdges.size());
		for (const auto& [pair, i] : bestEdges)
			pairs.emplace_back(edges[i].center, edges[i].member, Matrix3x3(edges[i].relPose.R), (float)edges[i].weight);
		solution.clear();
		if (!GlobalRotationEstimator(options).EstimateRotations(pairs, numImages, solution)) {
			VERBOSE("error: star merge: rotation averaging over %u image pairs failed", (unsigned)pairs.size());
			return false;
		}
		FOREACH(i, rotated) {
			rotated[i] = solution[i] != Point3::INF;
			if (rotated[i])
				rotations[i] = RMatrix(solution[i]);
		}
		// 3. every edge, not only the best of its pair, against the solution
		unsigned numDropped = 0;
		for (Edge& edge : edges) {
			if (edge.state != EdgeState::ALIVE || !rotated[edge.center] || !rotated[edge.member])
				continue;
			if (ComputeAngle(Matrix3x3(edge.relPose.R), Matrix3x3(rotations[edge.member] * rotations[edge.center].t())) < minCosAngle) {
				edge.state = EdgeState::ROTATION_INCONSISTENT;
				++numDropped;
			}
		}
		DEBUG_EXTRA("Star merge: rotations of %u image pairs solved, %u edges more than %g degrees off dropped",
			(unsigned)pairs.size(), numDropped, config.maxRotationError);
		if (numDropped == 0)
			break;
	}
	// an edge to an image outside the solved component is of no use to the stages that follow
	for (Edge& edge : edges) {
		if (edge.state == EdgeState::ALIVE && (!rotated[edge.center] || !rotated[edge.member]))
			edge.state = EdgeState::ROTATION_UNSOLVED;
		edge.postRotation = edge.state == EdgeState::ALIVE;
	}
	return true;
}

// Scales, one per STAR (the node is its centre image): an image pair two STARs both hold gives the ratio of
// their scales, the baseline in the one over the same baseline in the other; robustly averaged over the largest
// component of those equations. The scales the inlier equations connect are known; the edges of an outlier
// equation are dropped.
bool StarMergeGraph::SolveScales()
{
	// 1. one equation per image pair seen from both sides: scale(centre's STAR) / scale(member's STAR) =
	// the baseline in the centre's STAR over the baseline in the member's; weighted by the weaker edge and,
	// up to kScaleAngleSaturation, by the smaller ray angle
	std::vector<ScalePair> pairs;
	std::vector<PairIdx> pairEdges; // the two edges of every equation
	FOREACH(i, edges) {
		const Edge& edge = edges[i];
		if (edge.state != EdgeState::ALIVE || edge.reverse == NO_ID || edge.reverse < i)
			continue;
		const Edge& reverse = edges[edge.reverse];
		if (reverse.state != EdgeState::ALIVE || edge.rayAngle < config.minRayAngle || reverse.rayAngle < config.minRayAngle)
			continue;
		const REAL weight = MINF(edge.weight, reverse.weight) * MINF3(kScaleAngleSaturation, edge.rayAngle, reverse.rayAngle) / kScaleAngleSaturation;
		if (weight <= 0)
			continue;
		// the estimators weigh a row by its weight, so the least squares by its square
		pairs.emplace_back(edge.member, edge.center, norm(edge.relPose.C) / norm(reverse.relPose.C), (float)SQRT(weight));
		pairEdges.emplace_back((uint32_t)i, edge.reverse);
	}
	// 2. the equations of the largest component: a scale is only known relative to the others of its component
	const std::vector<bool> inComponent(LargestComponent(numImages, pairs));
	std::vector<ScalePair> equations;
	std::vector<PairIdx> equationEdges;
	FOREACH(k, pairs)
		if (inComponent[pairs[k].idxA]) {
			equations.push_back(pairs[k]);
			equationEdges.push_back(pairEdges[k]);
		}
	if (equations.empty())
		return true; // no STAR shares an image pair with another: the walk of the joint stage scales them
	// 3. robust averaging of the log scales, the residual of an equation the log of the ratio it misses by
	const REAL sigma = LOGN(config.scaleSigma);
	GlobalScaleEstimator estimator;
	std::vector<REAL> scales, residuals;
	if (!RobustAverageGraduated(equations, LOGN(config.scaleSigmaStart), sigma, config.robustRounds,
		[&](const std::vector<ScalePair>& active, std::vector<REAL>& s) { return estimator.EstimateScales(active, numImages, s); },
		[&](size_t i, const std::vector<REAL>& s) {
			const ScalePair& p = equations[i];
			return LOGN(p.scaleRatio) - (LOGN(s[p.idxB]) - LOGN(s[p.idxA]));
		},
		scales, residuals))
	{
		VERBOSE("error: star merge: scale averaging over %u equations failed", (unsigned)equations.size());
		return false;
	}
	// 4. the outlier equations drop their two edges; the scales the inlier ones connect are known
	const REAL maxResidual = GemanMcClureInlierError(sigma);
	std::vector<ScalePair> inliers;
	FOREACH(k, equations) {
		if (residuals[k] <= maxResidual) {
			inliers.push_back(equations[k]);
			continue;
		}
		// the two STARs disagree on the length of this baseline: neither edge places a centre
		for (const uint32_t i : {equationEdges[k].i, equationEdges[k].j})
			if (edges[i].state == EdgeState::ALIVE)
				edges[i].state = EdgeState::SCALE_OUTLIER;
	}
	const std::vector<bool> known(LargestComponent(numImages, inliers));
	FOREACH(i, known)
		if (known[i])
			starScales[i] = scales[i];
	DEBUG_EXTRA("Star merge: %u STAR scales from %u equations (%u inliers)",
		(unsigned)std::count(known.begin(), known.end(), true), (unsigned)equations.size(), (unsigned)inliers.size());
	return true;
}

// Translations (the node value is a camera centre): every alive edge of a STAR of known scale, with enough ray
// angle, gives the offset of its two centres in merged units; robustly averaged over the largest component of
// those offsets. The images the inlier offsets connect are placed.
bool StarMergeGraph::SolveTranslations()
{
	// 1. one offset per usable edge: C_member - C_centre, the edge's baseline turned to the merged frame and
	// divided by its STAR's scale
	std::vector<TranslationPair> pairs;
	std::vector<uint32_t> pairEdges;
	FOREACH(i, edges) {
		Edge& edge = edges[i];
		if (edge.state != EdgeState::ALIVE)
			continue;
		if (edge.rayAngle < config.minRayAngle)
			edge.state = EdgeState::LOW_RAY_ANGLE;
		else if (starScales[edge.center] <= 0)
			edge.state = EdgeState::SCALE_UNKNOWN;
		else {
			pairs.emplace_back(edge.center, edge.member, Offset(edge) / starScales[edge.center], (float)SQRT(edge.weight));
			pairEdges.push_back((uint32_t)i);
		}
	}
	// 2. the offsets of the largest component
	const std::vector<bool> inComponent(LargestComponent(numImages, pairs));
	std::vector<bool> inPair(numImages, false);
	std::vector<TranslationPair> offsets;
	std::vector<uint32_t> offsetEdges;
	FOREACH(k, pairs) {
		inPair[pairs[k].idxA] = inPair[pairs[k].idxB] = true;
		if (inComponent[pairs[k].idxA]) {
			offsets.push_back(pairs[k]);
			offsetEdges.push_back(pairEdges[k]);
		} else
			edges[pairEdges[k]].state = EdgeState::OTHER_COMPONENT;
	}
	if (!offsets.empty()) {
		// 3. robust averaging of the centres, the residual of an offset its error over its baseline
		GlobalTranslationEstimator estimator;
		std::vector<Point3> translations;
		std::vector<REAL> residuals;
		if (!RobustAverageGraduated(offsets, config.translationSigmaStart, config.translationSigma, config.robustRounds,
			[&](const std::vector<TranslationPair>& active, std::vector<Point3>& t) { return estimator.EstimateTranslations(active, numImages, t); },
			[&](size_t i, const std::vector<Point3>& t) {
				const TranslationPair& p = offsets[i];
				const Point3 solved(t[p.idxB] - t[p.idxA]);
				const REAL claimed = norm(p.relativeTranslation);
				return norm(solved - p.relativeTranslation) / MAXF(MINF(claimed, norm(solved)), kBaselineFloorRatio * claimed);
			},
			translations, residuals))
		{
			VERBOSE("error: star merge: translation averaging over %u edges failed", (unsigned)offsets.size());
			return false;
		}
		// 4. the images the inlier offsets connect are placed
		const REAL maxResidual = GemanMcClureInlierError(config.translationSigma);
		std::vector<TranslationPair> inliers;
		FOREACH(k, offsets) {
			const bool inlier = residuals[k] <= maxResidual;
			edges[offsetEdges[k]].state = inlier ? EdgeState::USED : EdgeState::TRANSLATION_OUTLIER;
			if (inlier)
				inliers.push_back(offsets[k]);
		}
		const std::vector<bool> placed(LargestComponent(numImages, inliers));
		FOREACH(i, placed)
			if (placed[i]) {
				registered[i] = true;
				centres[i] = translations[i];
			}
		DEBUG_EXTRA("Star merge: %u centres from %u edges (%u inliers)",
			(unsigned)std::count(placed.begin(), placed.end(), true), (unsigned)offsets.size(), (unsigned)inliers.size());
	}
	// why the others are not: the first reason that applies
	FOREACH(i, registered)
		if (!registered[i] && reasons[i] == Unregistered::NO)
			reasons[i] = inComponent[i] ? Unregistered::TRANSLATION_OUTLIER :
				inPair[i] ? Unregistered::TRANSLATION_COMPONENT : Unregistered::NO_TRANSLATION_EDGE;
	return true;
}
/*----------------------------------------------------------------*/

// The walk over the edges of the joint refinement, round after round until one changes nothing; every round
// reads the state the one before left:
//  (a) a STAR of unknown scale with its centre and members placed takes the least-squares scale of its edges;
//  (b) an unplaced image takes its place from its heaviest edge to a placed image, in a STAR of known scale;
//  (c) an unplaced centre of unknown scale with at least two placed members takes the scale and the place
//      its edges fit best
void StarMergeGraph::WalkUnplaced(const std::vector<uint32_t>& refineEdges)
{
	std::vector<std::vector<uint32_t>> edgesOfCenter(numImages);
	for (const uint32_t i : refineEdges)
		edgesOfCenter[edges[i].center].push_back(i);
	for (bool changed = true; changed; ) {
		// (a) argmin_s sum w |offset - s (C_member - C_centre)|^2, read by (b) and (c) of this round
		std::vector<std::pair<IIndex, REAL>> scales;
		for (IIndex c = 0; c < numImages; ++c) {
			if (starScales[c] > 0 || !registered[c])
				continue;
			REAL num = 0, den = 0;
			for (const uint32_t i : edgesOfCenter[c]) {
				const Edge& edge = edges[i];
				if (!registered[edge.member])
					continue;
				const Point3 d(centres[edge.member] - centres[c]);
				num += edge.weight * Offset(edge).dot(d);
				den += edge.weight * normSq(d);
			}
			if (den > 0 && num > 0)
				scales.emplace_back(c, num / den);
		}
		for (const auto& [c, scale] : scales)
			starScales[c] = scale;
		// (b) the heaviest edge of each unplaced image, ties to the lower edge
		struct Placement { uint32_t edge; Point3 centre; };
		std::map<IIndex, Placement> placements;
		for (const uint32_t i : refineEdges) {
			const Edge& edge = edges[i];
			if (starScales[edge.center] <= 0 || registered[edge.center] == registered[edge.member])
				continue;
			const Point3 offset(Offset(edge) / starScales[edge.center]); // C_member - C_centre
			const IIndex image = registered[edge.center] ? edge.member : edge.center;
			const auto [it, inserted] = placements.emplace(image, Placement{i, Point3()});
			if (!inserted && edge.weight <= edges[it->second.edge].weight)
				continue;
			it->second = Placement{i, registered[edge.center] ? Point3(centres[edge.center] + offset) : Point3(centres[edge.member] - offset)};
		}
		// (c) offset = s C_member - u, u = s C_centre
		struct Fit { REAL scale; Point3 centre; };
		std::map<IIndex, Fit> fits;
		for (IIndex c = 0; c < numImages; ++c) {
			if (registered[c] || starScales[c] > 0 || placements.count(c))
				continue;
			std::vector<uint32_t> placed;
			for (const uint32_t i : edgesOfCenter[c])
				if (registered[edges[i].member])
					placed.push_back(i);
			if (placed.size() < 2)
				continue;
			Eigen::MatrixXd A(Eigen::MatrixXd::Zero(3 * placed.size(), 4));
			Eigen::VectorXd b(3 * placed.size());
			FOREACH(k, placed) {
				const Edge& edge = edges[placed[k]];
				const double w = SQRT(edge.weight);
				A.block<3, 1>(3 * k, 0) = w * static_cast<Point3::EVec>(centres[edge.member]);
				A.block<3, 3>(3 * k, 1) = -w * Eigen::Matrix3d::Identity();
				b.segment<3>(3 * k) = w * static_cast<Point3::EVec>(Offset(edge));
			}
			const Eigen::ColPivHouseholderQR<Eigen::MatrixXd> qr(A);
			if (qr.rank() < 4)
				continue;
			const Eigen::Vector4d x(qr.solve(b));
			if (x[0] > 0)
				fits.emplace(c, Fit{x[0], Point3(Eigen::Vector3d(x.tail<3>() / x[0]))});
		}
		for (const auto& [image, placement] : placements) {
			centres[image] = placement.centre;
			registered[image] = true;
		}
		for (const auto& [c, fit] : fits) {
			centres[c] = fit.centre;
			starScales[c] = fit.scale;
			registered[c] = true;
		}
		changed = !scales.empty() || !placements.empty() || !fits.empty();
	}
}

void StarMergeGraph::RefineJoint()
{
	// 1. the edges the rotation stage left (the scale and translation outliers are judged again, by the loss)
	// and a place or a scale for what the two solves left out
	std::vector<uint32_t> refineEdges;
	FOREACH(i, edges)
		if (IsRefineEdge(edges[i]))
			refineEdges.push_back((uint32_t)i);
	WalkUnplaced(refineEdges);

	// 2. one residual per edge between two placed images of a STAR of known scale, weighted by the edge:
	// offset - s (C_member - C_centre). The centre and the scale of the first STAR with a residual are the gauge,
	// every other scale is bounded. One thread: the solve is deterministic.
	std::vector<Point3> refined(centres);
	std::vector<REAL> scales(starScales);
	std::vector<bool> hasResidual(numImages, false);
	ceres::Problem problem;
	unsigned numResiduals = 0;
	for (const uint32_t i : refineEdges) {
		const Edge& edge = edges[i];
		if (!registered[edge.center] || !registered[edge.member] || starScales[edge.center] <= 0)
			continue;
		problem.AddResidualBlock(new ceres::AutoDiffCostFunction<OffsetError, 3, 3, 3, 1>(new OffsetError{Offset(edge)}),
			new ceres::ScaledLoss(new ceres::HuberLoss(config.refineHuber), edge.weight, ceres::TAKE_OWNERSHIP),
			refined[edge.center].ptr(), refined[edge.member].ptr(), &scales[edge.center]);
		hasResidual[edge.center] = true;
		++numResiduals;
	}
	if (numResiduals == 0)
		return;
	IIndex gauge = NO_ID;
	for (const Star& star : stars)
		if (hasResidual[star.Center()]) {
			gauge = star.Center();
			break;
		}
	ASSERT(gauge != NO_ID);
	problem.SetParameterBlockConstant(refined[gauge].ptr());
	problem.SetParameterBlockConstant(&scales[gauge]);
	FOREACH(c, scales)
		if (hasResidual[c] && c != gauge) {
			problem.SetParameterLowerBound(&scales[c], 0, 1e-5);
			problem.SetParameterUpperBound(&scales[c], 0, 1e5);
		}
	// 3. solve; a solution Ceres does not vouch for leaves the state as the walk left it
	ceres::Solver::Options options;
	options.linear_solver_type = ceres::SPARSE_NORMAL_CHOLESKY;
	options.max_num_iterations = (int)config.refineIterations;
	options.num_threads = 1;
	options.logging_type = ceres::SILENT;
	ceres::Solver::Summary summary;
	ceres::Solve(options, &problem, &summary);
	if (!summary.IsSolutionUsable()) {
		DEBUG("Star merge: joint refinement not usable (%s), the averaged solution is kept", summary.message.c_str());
		return;
	}
	centres.swap(refined);
	FOREACH(c, scales)
		if (hasResidual[c])
			starScales[c] = scales[c];
	DEBUG_EXTRA("Star merge: joint refinement over %u edges, cost %g -> %g", numResiduals, summary.initial_cost, summary.final_cost);
}
/*----------------------------------------------------------------*/

// Two STARs are tied when they share at least pruneSharedCameras posed registered cameras. The STARs outside the
// largest component of that tie graph are suspect: their merge with the rest rests on too few cameras. A suspect
// STAR unregisters its centre, and its posed members that no other STAR holds through an edge of the refinement.
void StarMergeGraph::Prune()
{
	// the posed registered cameras of every usable STAR
	const uint32_t numStars = (uint32_t)stars.size();
	std::vector<IIndexArr> cameras(numStars);
	std::vector<std::vector<uint32_t>> starsOfImage(numImages);
	FOREACH(s, stars) {
		if (stars[s].failure != NULL)
			continue;
		for (const Member& member : stars[s].members)
			if (member.posed && registered[member.image]) {
				cameras[s].push_back(member.image);
				starsOfImage[member.image].push_back((uint32_t)s);
			}
	}
	// the tie graph: two STARs sharing enough cameras are tied
	std::unordered_map<PairIdx, unsigned> numShared; // (STAR a, STAR b), a < b -> the cameras they share
	for (const std::vector<uint32_t>& holders : starsOfImage)
		FOREACH(a, holders)
			for (size_t b = a + 1; b < holders.size(); ++b)
				++numShared[PairIdx(holders[a], holders[b])];
	DisjointSet<uint32_t> ties(numStars);
	for (const auto& [pair, count] : numShared)
		if (count >= config.pruneSharedCameras)
			ties.UnionMin(pair.i, pair.j);
	// the largest component, in STARs holding a camera; ties to the one of the lowest STAR (its root)
	UnsignedArr sizes(numStars);
	sizes.Memset(0);
	FOREACH(s, stars)
		if (!cameras[s].empty())
			++sizes[ties.Find((uint32_t)s)];
	uint32_t mainRoot = NO_ID;
	FOREACH(root, sizes)
		if (sizes[root] > 0 && (mainRoot == NO_ID || sizes[root] > sizes[mainRoot]))
			mainRoot = (uint32_t)root;
	std::vector<bool> suspect(numStars);
	FOREACH(s, stars)
		suspect[s] = !cameras[s].empty() && ties.Find((uint32_t)s) != mainRoot;
	// the cameras a healthy STAR holds
	std::vector<bool> held(numImages, false);
	for (const Edge& edge : edges)
		if (!suspect[edge.star] && IsRefineEdge(edge) && registered[edge.center] && registered[edge.member] && starScales[edge.center] > 0)
			held[edge.center] = held[edge.member] = true;
	// a suspect STAR unregisters its centre and the cameras it alone holds
	std::vector<bool> drop(numImages, false);
	FOREACH(s, stars)
		if (suspect[s])
			for (const IIndex image : cameras[s])
				if (image == stars[s].Center() || !held[image])
					drop[image] = true;
	FOREACH(i, drop)
		if (drop[i]) {
			pruned.push_back((IIndex)i);
			registered[i] = false;
			reasons[i] = Unregistered::PRUNED;
		}
}
/*----------------------------------------------------------------*/

bool StarMergeGraph::Solve()
{
	registered.assign(numImages, false);
	rotated.assign(numImages, false);
	rotations.assign(numImages, RMatrix::IDENTITY);
	centres.assign(numImages, Point3::ZERO);
	starScales.assign(numImages, REAL(0));
	reasons.assign(numImages, Unregistered::NO);
	pruned.clear();

	// the edges, and the images none of them reaches
	BuildEdges();
	DropTwoWayInconsistentEdges();
	{
		std::vector<bool> inEdge(numImages, false), inAliveEdge(numImages, false);
		for (const Edge& edge : edges) {
			inEdge[edge.center] = inEdge[edge.member] = true;
			if (edge.state == EdgeState::ALIVE)
				inAliveEdge[edge.center] = inAliveEdge[edge.member] = true;
		}
		FOREACH(i, reasons)
			if (!inAliveEdge[i])
				reasons[i] = inEdge[i] ? Unregistered::EDGES_DROPPED : Unregistered::NO_EDGE;
	}

	if (!SolveRotations())
		return false;
	FOREACH(i, reasons)
		if (!rotated[i] && reasons[i] == Unregistered::NO)
			reasons[i] = Unregistered::NO_ROTATION;
	if (!SolveScales() || !SolveTranslations())
		return false;

	// the joint refinement places an image a solve left out, never one without a rotation: its edges are dropped
	RefineJoint();
	FOREACH(i, registered) {
		ASSERT(!registered[i] || rotated[i]);
		if (registered[i])
			reasons[i] = Unregistered::NO;
	}
	if (config.prune)
		Prune();

	if (std::find(registered.begin(), registered.end(), true) == registered.end()) {
		VERBOSE("error: star merge: no image registered");
		return false;
	}
	return true;
}
/*----------------------------------------------------------------*/
