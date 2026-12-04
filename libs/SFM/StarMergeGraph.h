/*
 * StarMergeGraph.h
 *
 * Copyright (c) 2014-2025 SEACAVE
 */

#ifndef _SFM_STARMERGEGRAPH_H_
#define _SFM_STARMERGEGRAPH_H_


// I N C L U D E S /////////////////////////////////////////////////

#include "Pose.h"
#include "RobustAveraging.h"


// D E F I N E S ///////////////////////////////////////////////////


// S T R U C T S ///////////////////////////////////////////////////

namespace SFM {

/*
 * Star merge -- the merge of the local STAR reconstructions (docs/design/StarMergeSFM.md)
 *
 * A STAR is a centre image and its members, reconstructed on their own in a frame of their own (StarMerge.h).
 * The merge solves one pose per image from all of them, on a graph with one node per image: every usable STAR
 * adds a directed edge centre -> member per posed member, carrying the relative pose of the two cameras in the
 * STAR's frame and a weight (the member's support over that of the best supported member). The stages:
 *  - rotations: one relative rotation per image pair (its edge of larger weight) by GlobalRotationEstimator;
 *    the edges off the solution are dropped and the rotations solved once more;
 *  - scales: one per STAR, from the images two STARs both pose: the distances of the points both see from
 *    the image (GlobalScaleEstimator);
 *  - translations: the camera centres, from the edges and the scales (GlobalTranslationEstimator);
 *    both by robust averaging (RobustAveraging.h), each keeping the largest component its inliers connect;
 *  - joint refinement of the centres and the STAR scales over the edges the rotation stage left (one Ceres
 *    problem), after a walk that places what the two solves above left out.
 * An image the merge does not register keeps the reason; none is given a default pose.
 */
struct SFM_API StarMergeGraphConfig
{
	REAL minRayAngle{1};             // degrees; an edge under it carries no translation evidence
	REAL maxRotationError{5};        // degrees; an edge farther from the averaged rotations is dropped
	// both directions of an image pair (A's STAR holds B and B's holds A) must agree within these, in degrees
	REAL maxTwoWayRotation{10};
	REAL maxTwoWayDirection{30};
	unsigned robustRounds{kRobustRounds}; // reweighting rounds of the scale and translation averaging
	REAL scaleSigma{1.05};           // sigma of the scale averaging, as a ratio (> 1)
	REAL translationSigma{0.1};      // and of the translation averaging, in edge baselines
	unsigned refineIterations{200};  // joint refinement
	REAL refineHuber{1e-2};
};

class SFM_API StarMergeGraph
{
public:
	// One image of a STAR as its local reconstruction leaves it
	struct Member
	{
		IIndex image{NO_ID};
		bool posed{false};
		Pose3D pose;      // in the STAR's frame (posed)
		REAL support{0};  // its inlier observations: the weight of its edge, relative to the STAR's best
		REAL rayAngle{0}; // degrees; the median angle its rays make with the centre's on the STAR's points
		// a sample of the STAR's points this image sees (posed): the feature and the distance (> 0) of its point
		// from the camera centre, in the STAR's units, by feature ascending; every STAR keeps the same features
		// of an image (the ones of least mix, see MakeStar), so two STARs share most of their samples
		struct Depth { uint32_t feature; float depth; };
		typedef CLISTDEF0(Depth) DepthArr;
		DepthArr depths;
	};
	// One STAR; the STARs are given by size (members) descending, equal sizes by centre descending, each
	// centre once: every stage accumulates over them in order
	struct Star
	{
		std::vector<Member> members;  // the centre first
		const char* failure{NULL};    // why the STAR takes no part in the merge; NULL: it does (centre and one member posed)
		IIndex Center() const { return members.front().image; }
	};

	// why an edge left the merge (the first reason that applied); USED once the translations hold it as an inlier
	enum class EdgeState : uint8_t {
		ALIVE,
		ZERO_SUPPORT,
		ZERO_BASELINE,
		TWO_WAY_INCONSISTENT,
		ROTATION_INCONSISTENT,
		ROTATION_UNSOLVED,
		LOW_RAY_ANGLE,
		SCALE_UNKNOWN,
		OTHER_COMPONENT,
		TRANSLATION_OUTLIER,
		USED
	};
	struct Edge
	{
		uint32_t star;          // index of its STAR
		IIndex center, member;
		REAL weight, rayAngle;
		Pose3D relPose;         // member / centre, in the STAR's frame and scale
		uint32_t reverse{NO_ID}; // the edge member -> centre of the member's own STAR, if any
		EdgeState state{EdgeState::ALIVE};
		bool postRotation{false}; // alive after the rotation stage: the joint refinement's edges
	};

	// why the merge does not register an image
	enum class Unregistered : uint8_t {
		NO, // registered
		NO_EDGE,
		EDGES_DROPPED,
		NO_ROTATION,
		NO_TRANSLATION_EDGE,
		TRANSLATION_COMPONENT,
		TRANSLATION_OUTLIER
	};
	static const char* ToString(Unregistered reason);

public:
	StarMergeGraph(const StarMergeGraphConfig& config, IIndex numImages, const std::vector<Star>& stars);

	// The merge: false when a solve fails or no image is registered
	bool Solve();

	// The joint stage on the current state (registered, centres, starScales): a deterministic walk gives a scale
	// to the STARs whose centre and members are placed and places the images the solves left out, then one Ceres
	// problem refines every centre and STAR scale
	void RefineJoint();

	Pose3D GetPose(IIndex image) const { ASSERT(registered[image]); return Pose3D(rotations[image], CMatrix(centres[image])); }

public:
	// the state of the merge, per image but for the edges; final once Solve returns
	std::vector<Edge> edges;
	std::vector<bool> registered;      // the image holds a rotation and a centre
	std::vector<RMatrix> rotations;    // world-to-camera (rotated)
	std::vector<bool> rotated;
	std::vector<Point3> centres;       // camera centres (registered)
	std::vector<REAL> starScales;      // by centre image: the STAR's frame over the merged one; 0 when unknown
	std::vector<Unregistered> reasons; // NO when registered

private:
	void BuildEdges();
	void DropTwoWayInconsistentEdges();
	bool SolveRotations();
	bool SolveScales();
	bool SolveTranslations();
	void WalkUnplaced(const std::vector<uint32_t>& refineEdges);

	bool IsRefineEdge(const Edge& edge) const { return edge.postRotation && edge.rayAngle >= config.minRayAngle; }
	// what an edge observes of the centres: s (C_member - C_centre), s its STAR's scale
	Point3 Offset(const Edge& edge) const { return rotations[edge.member].t() * (edge.relPose.R * edge.relPose.C); }

private:
	const StarMergeGraphConfig& config;
	const IIndex numImages;
	const std::vector<Star>& stars;
};
/*----------------------------------------------------------------*/

} // namespace SFM

#endif // _SFM_STARMERGEGRAPH_H_
