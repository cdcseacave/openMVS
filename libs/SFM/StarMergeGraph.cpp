/*
 * StarMergeGraph.cpp
 *
 * Copyright (c) 2014-2025 SEACAVE
 */

#include "Common.h"
#include "StarMergeGraph.h"
#include "GlobalRotationAveraging.h"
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
	case Unregistered::NOT_PLACED: return "not placed";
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
	ASSERT(config.refineHuber > 0 && config.pruneSharedCameras > 0);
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
	for (Edge& edge : edges)
		if (edge.state == EdgeState::ALIVE && (!rotated[edge.center] || !rotated[edge.member]))
			edge.state = EdgeState::ROTATION_UNSOLVED;
	return true;
}
/*----------------------------------------------------------------*/

// The gauge of the centres and of the STAR scales: the centre of the first STAR (they come by size) in the
// largest component of the edges of the joint stage, at the origin, its STAR at a scale of 1. The walk of the
// joint stage places the other images from it.
bool StarMergeGraph::PlaceGauge()
{
	DisjointSet<IIndex> sets(numImages);
	bool hasEdge = false;
	for (const Edge& edge : edges)
		if (IsRefineEdge(edge)) {
			sets.UnionMin(edge.center, edge.member);
			hasEdge = true;
		}
	if (!hasEdge) {
		VERBOSE("error: star merge: no edge of the solved rotations has the ray angle to fix a baseline");
		return false;
	}
	const IIndex root = sets.CompressAllPaths().GetLargestComponentRoot();
	for (const Edge& edge : edges) // in the order of the STARs
		if (IsRefineEdge(edge) && sets.Find(edge.center) == root) {
			registered[edge.center] = true;
			centres[edge.center] = Point3::ZERO;
			starScales[edge.center] = 1;
			return true;
		}
	ASSERT("the largest component holds an edge" == NULL);
	return false;
}
/*----------------------------------------------------------------*/

// The walk over the edges of the joint stage, round after round until one changes nothing; every round reads the
// state the one before left, so the placed images grow outwards from the ones placed on entry (the gauge):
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
	// 1. the edges the rotation stage left with the ray angle to fix a baseline, and a first place and scale
	// for every image and STAR they reach from the ones placed on entry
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
		DEBUG("Star merge: joint refinement not usable (%s), the centres of the walk are kept", summary.message.c_str());
		return;
	}
	centres.swap(refined);
	FOREACH(c, scales)
		if (hasResidual[c])
			starScales[c] = scales[c];
	DEBUG_EXTRA("Star merge: %u centres and %u STAR scales refined over %u edges, cost %g -> %g",
		(unsigned)std::count(registered.begin(), registered.end(), true), (unsigned)std::count(hasResidual.begin(), hasResidual.end(), true),
		numResiduals, summary.initial_cost, summary.final_cost);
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

	// the centres and the STAR scales: walked out from the gauge, then refined jointly. An image without a
	// rotation is never placed: its edges are dropped
	if (!PlaceGauge())
		return false;
	RefineJoint();
	FOREACH(i, registered) {
		ASSERT(!registered[i] || rotated[i]);
		if (registered[i])
			reasons[i] = Unregistered::NO;
		else if (reasons[i] == Unregistered::NO)
			reasons[i] = Unregistered::NOT_PLACED;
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
