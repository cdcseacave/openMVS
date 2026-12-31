/*
* SceneReconstruct.cpp
*
* Copyright (c) 2014-2015 SEACAVE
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

#include "Common.h"
#include "Scene.h"
#include "../Math/TetraFlow.h"
// Delaunay: mesh reconstruction
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Delaunay_triangulation_3.h>
#include <CGAL/Triangulation_vertex_base_with_info_3.h>
#include <CGAL/Triangulation_cell_base_with_info_3.h>
#include <CGAL/Spatial_sort_traits_adapter_3.h>
#ifdef CGAL_LINKED_WITH_TBB
#include <CGAL/hilbert_sort.h>
#include <CGAL/Spatial_lock_grid_3.h>
#include <tbb/enumerable_thread_specific.h>
#include <tbb/parallel_for.h>
#include <tbb/task_arena.h>
#endif
#include <CGAL/AABB_tree.h>
#include <CGAL/AABB_traits_3.h>
#include <CGAL/AABB_triangle_primitive_3.h>
#include <CGAL/Polyhedron_3.h>

using namespace MVS;


// D E F I N E S ///////////////////////////////////////////////////

// uncomment to enable multi-threading based on OpenMP
#ifdef _USE_OPENMP
#define DELAUNAY_USE_OPENMP
#endif

// uncomment to enable reconstruction algorithm of weakly supported surfaces
#define DELAUNAY_WEAKSURF

#pragma push_macro("VERBOSE")
#undef VERBOSE
#define VERBOSE(...) LOG(lt, __VA_ARGS__)


// S T R U C T S ///////////////////////////////////////////////////

DEFINE_LOG_NAME(lt, _T("ScnRecnt"));

// construct the mesh out of the dense point-cloud using Delaunay tetrahedralization & graph-cut method
// see "Exploiting Visibility Information in Surface Reconstruction to Preserve Weakly Supported Surfaces", Jancosek and Pajdla, 2015
namespace DELAUNAY {
typedef CGAL::Exact_predicates_inexact_constructions_kernel kernel_t;
typedef kernel_t::Point_3 point_t;
typedef kernel_t::Vector_3 vector_t;
typedef kernel_t::Direction_3 direction_t;
typedef kernel_t::Segment_3 segment_t;
typedef kernel_t::Plane_3 plane_t;
typedef kernel_t::Triangle_3 triangle_t;
typedef kernel_t::Ray_3 ray_t;

typedef uint32_t vert_size_t;
typedef uint32_t cell_size_t;

typedef float edge_cap_t;

#ifdef DELAUNAY_WEAKSURF
struct view_info_t;
#endif
struct vert_info_t {
	typedef edge_cap_t Type;
	struct view_t {
		PointCloud::View idxView; // view index
		Type weight; // point's weight
		inline view_t() {}
		inline view_t(PointCloud::View _idxView, Type _weight) : idxView(_idxView), weight(_weight) {}
		inline bool operator <(const view_t& v) const { return idxView < v.idxView; }
		inline operator PointCloud::View() const { return idxView; }
	};
	typedef SEACAVE::cList<view_t,const view_t&,0,4,uint32_t> view_vec_t;
	view_vec_t views; // faces' weight from the cell outwards
	vert_size_t idx; // insertion index (the cells are numbered by it, see ReconstructMesh)
	#ifdef DELAUNAY_WEAKSURF
	view_info_t* viewsInfo; // each view caches the two faces from the point towards the camera and the end (used only by the weakly supported surfaces)
	inline vert_info_t() : idx(0), viewsInfo(NULL) {}
	~vert_info_t();
	void AllocateInfo();
	#else
	inline vert_info_t() : idx(0) {}
	#endif
	void InsertViews(const PointCloud& pc, PointCloud::Index idxPoint) {
		const PointCloud::ViewArr& _views = pc.pointViews[idxPoint];
		ASSERT(!_views.IsEmpty());
		const PointCloud::WeightArr* pweights(pc.pointWeights.IsEmpty() ? NULL : pc.pointWeights.Begin()+idxPoint);
		ASSERT(pweights == NULL || _views.GetSize() == pweights->GetSize());
		FOREACH(i, _views) {
			const PointCloud::View viewID(_views[i]);
			// pointWeights holds the plain [0,1] per-view confidence (see SceneDensify fusion), i.e.
			// the expected value of the constant-weight vote of 1: dimensionless and independent of
			// the scene's length unit, so it can feed the graph-cut constants (kb, kf, kRel, kAbs,
			// kOutl, tuned for the uniform-weight regime) directly, with no normalization step;
			// a point-cloud without weights votes 1 per view
			const PointCloud::Weight weight(pweights ? (*pweights)[i] : PointCloud::Weight(1));
			// insert viewID in increasing order
			const uint32_t idx(views.FindFirstEqlGreater(viewID));
			if (idx < views.GetSize() && views[idx] == viewID) {
				// the new view is already in the array
				ASSERT(views.FindFirst(viewID) == idx);
				// update point's weight
				views[idx].weight += weight;
			} else {
				// the new view is not in the array,
				// insert it
				views.InsertAt(idx, view_t(viewID, weight));
				ASSERT(views.IsSorted());
			}
		}
	}
};

// the graph-cut graph: one solver node per cell (the node id is the cell id, arc slot i of a cell is
// its facet i, towards neighbor(i)); the visibility weights are accumulated directly in the solver's
// nodes, there is no separate per-cell weight array (the solver's storage is the memory peak of the
// reconstruction, see ReconstructMesh)
typedef SEACAVE::TetraFlow maxflow_t;
static_assert(std::is_same<maxflow_t::NodeID,cell_size_t>::value && std::is_same<maxflow_t::Cap,edge_cap_t>::value, "the cell ids and weights are the solver's node ids and capacities");

typedef CGAL::Triangulation_vertex_base_with_info_3<vert_info_t, kernel_t> vertex_base_t;
typedef CGAL::Triangulation_cell_base_with_info_3<cell_size_t, kernel_t> cell_base_t;
#ifdef CGAL_LINKED_WITH_TBB
typedef CGAL::Triangulation_data_structure_3<vertex_base_t, cell_base_t, CGAL::Parallel_tag> triangulation_data_structure_t;
typedef CGAL::Spatial_lock_grid_3<CGAL::Tag_priority_blocking> lock_ds_t;
typedef CGAL::Delaunay_triangulation_3<kernel_t, triangulation_data_structure_t, CGAL::Default, lock_ds_t> delaunay_t;
#else
typedef CGAL::Triangulation_data_structure_3<vertex_base_t, cell_base_t> triangulation_data_structure_t;
typedef CGAL::Delaunay_triangulation_3<kernel_t, triangulation_data_structure_t> delaunay_t;
#endif
typedef delaunay_t::Vertex_handle vertex_handle_t;
typedef delaunay_t::Cell_handle cell_handle_t;
typedef delaunay_t::Facet facet_t;
typedef delaunay_t::Edge edge_t;

#ifdef DELAUNAY_WEAKSURF
struct view_info_t {
	cell_handle_t cell2Cam;
	cell_handle_t cell2End;
};
vert_info_t::~vert_info_t() {
	delete[] viewsInfo;
}
void vert_info_t::AllocateInfo() {
	ASSERT(!views.IsEmpty());
	viewsInfo = new view_info_t[views.size()];
	#ifndef _RELEASE
	memset(reinterpret_cast<void*>(viewsInfo), 0, sizeof(view_info_t)*views.size());
	#endif
}
#endif

struct camera_cell_t {
	cell_handle_t cell; // cell containing the camera
	std::vector<facet_t> facets; // all facets on the convex-hull in view of the camera (ordered by importance)
};

struct adjacent_vertex_back_inserter_t {
	const delaunay_t& delaunay;
	const point_t& p;
	vertex_handle_t& v;
	inline adjacent_vertex_back_inserter_t(const delaunay_t& _delaunay, const point_t& _p, vertex_handle_t& _v) : delaunay(_delaunay), p(_p), v(_v) {}
	inline adjacent_vertex_back_inserter_t& operator*() { return *this; }
	inline adjacent_vertex_back_inserter_t& operator++(int) { return *this; }
	inline void operator=(const vertex_handle_t& w) {
		ASSERT(!delaunay.is_infinite(v));
		if (!delaunay.is_infinite(w) && delaunay.geom_traits().compare_distance_3_object()(p, w->point(), v->point()) == CGAL::SMALLER)
			v = w;
	}
};

typedef TPoint3<kernel_t::RT> DPoint3;
template <typename TYPE>
inline TPoint3<TYPE> CGAL2MVS(const point_t& p) {
	return TPoint3<TYPE>((TYPE)p.x(), (TYPE)p.y(), (TYPE)p.z());
}
template <typename TYPE>
inline point_t MVS2CGAL(const TPoint3<TYPE>& p) {
	return point_t((kernel_t::RT)p.x, (kernel_t::RT)p.y, (kernel_t::RT)p.z);
}

// |log2(median Delaunay edge)| past which the canonical rescale engages; inside the band the
// orientation predicate below has orders of magnitude of headroom either way
constexpr double kLog2CanonicalBand = 10;
// Canonical coordinate rescale of the triangulation (ReconstructMeshParams::bCanonicalRescale).
// orientation() tests an unnormalized determinant, which grows as the cube of the local edge
// length, against a fixed absolute epsilon, so the predicate is calibrated only while the scene's
// median Delaunay edge stays near one unit: far below it every call answers COPLANAR and the ray
// walks collapse, far above it the epsilon is inert. A uniform power-of-two factor moves the median
// edge back into that band. Power of two matters twice: multiplying by it is exact in IEEE
// arithmetic (it shifts the exponent, the mantissa is untouched), so the working coordinates and
// the inverse applied at extraction round-trip bit-for-bit; and the kernel's exact predicates
// answer identically at any scale, so every cell and vertex handle survives and nothing is
// retriangulated. This repairs the predicate only: a scene whose geometry the float storage of
// PointCloud::Point already quantized away needs centering at load time, before this code runs.
struct coord_rescale_t {
	double scale;    // scene space -> working space
	double invScale; // working space -> scene space
	int exponent;    // log2(scale), reported when the rescale engages
	bool bEnabled;   // false keeps every consumer below on its untouched, unscaled path
	inline coord_rescale_t() : scale(1), invScale(1), exponent(0), bEnabled(false) {}
	// decide the factor from the measured median edge length
	inline void Setup(float medianEdge) {
		ASSERT(!bEnabled);
		ASSERT(ISFINITE(medianEdge) && medianEdge > 0); // validated where measured
		const double log2Edge(std::log2((double)medianEdge));
		if (ABS(log2Edge) <= kLog2CanonicalBand)
			return;
		exponent = -(int)std::lround(log2Edge);
		scale = std::ldexp(1.0, exponent);
		invScale = std::ldexp(1.0, -exponent);
		bEnabled = true;
	}
	// unconditional, for the single loop that scales the triangulation in place
	inline point_t Scaled(const point_t& p) const {
		ASSERT(bEnabled);
		return point_t(p.x()*scale, p.y()*scale, p.z()*scale);
	}
	// every other conversion branches, so the disabled path executes the original code exactly
	inline Point3 ToWorking(const Point3& p) const { return bEnabled ? Point3(p*scale) : p; }
	inline point_t ToWorld(const point_t& p) const { return bEnabled ? point_t(p.x()*invScale, p.y()*invScale, p.z()*invScale) : p; }
};

// Given a facet, compute the plane containing it
inline Plane getFacetPlane(const facet_t& facet)
{
	const point_t& v0(facet.first->vertex((facet.second+1)%4)->point());
	const point_t& v1(facet.first->vertex((facet.second+2)%4)->point());
	const point_t& v2(facet.first->vertex((facet.second+3)%4)->point());
	return Plane(CGAL2MVS<REAL>(v0), CGAL2MVS<REAL>(v1), CGAL2MVS<REAL>(v2));
}

// Check if a point (p) is coplanar with a triangle (a, b, c);
// return orientation type
// Disable FP contraction (FMA) for this geometric predicate so the sign of the
// determinant is reproducible across architectures and compilers: a fused
// multiply-add rounds once instead of twice and can flip the sign near the
// epsilon threshold
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC push_options
#pragma GCC optimize("-ffp-contract=off")
#endif
static inline int orientation(const point_t& a, const point_t& b, const point_t& c, const point_t& p)
{
	#if defined(__clang__)
	#pragma clang fp contract(off)
	#endif
	#if 0
	return CGAL::orientation(a, b, c, p);
	#else
	// inexact_orientation
	const double& px = a.x(); const double& py = a.y(); const double& pz = a.z();
	const double pqx(b.x()-px); const double prx(c.x()-px); const double psx(p.x()-px);
	const double pqy(b.y()-py); const double pry(c.y()-py); const double psy(p.y()-py);
	#if 1
	const double det((pqx*pry-prx*pqy)*(p.z()-pz) - (pqx*psy-psx*pqy)*(c.z()-pz) + (prx*psy-psx*pry)*(b.z()-pz));
	const double eps(1e-12);
	#else // very slow due to ABS()
	const double pqz(b.z()-pz); const double prz(c.z()-pz); const double psz(p.z()-pz);
	const double det(CGAL::determinant(
		pqx, pqy, pqz,
		prx, pry, prz,
		psx, psy, psz));
	const double max0(MAXF3(ABS(pqx), ABS(pqy), ABS(pqz)));
	const double max1(MAXF3(ABS(prx), ABS(pry), ABS(prz)));
	const double eps(5.1107127829973299e-15 * MAXF(max0, max1));
	#endif
	if (det >  eps) return CGAL::POSITIVE;
	if (det < -eps) return CGAL::NEGATIVE;
	return CGAL::COPLANAR;
	#endif
}
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC pop_options
#endif

// Check if a point (p) is inside a frustum
// given the four corners (a, b, c, d) and the origin (o) of the frustum
inline bool checkPointInside(const point_t& a, const point_t& b, const point_t& c, const point_t& d, const point_t& o, const point_t& p)
{
	return (
		orientation(o, a, b, p) == CGAL::POSITIVE &&
		orientation(o, b, c, p) == CGAL::POSITIVE &&
		orientation(o, c, d, p) == CGAL::POSITIVE &&
		orientation(o, d, a, p) == CGAL::POSITIVE
	);
}

// Given a cell and a camera inside it, if the cell is infinite,
// find all facets on the convex-hull and inside the camera frustum,
// else return all four cell's facets
template <int FacetOrientation>
void fetchCellFacets(const delaunay_t& Tr, const std::vector<facet_t>& hullFacets, const cell_handle_t& cell, const Image& imageData, const coord_rescale_t& rescale, std::vector<facet_t>& facets)
{
	if (!Tr.is_infinite(cell)) {
		// store all 4 facets of the cell
		for (int i=0; i<4; ++i) {
			const facet_t f(cell, i);
			ASSERT(!Tr.is_infinite(f));
			facets.push_back(f);
		}
		return;
	}
	// find all facets on the convex-hull in camera's view
	// create the 4 frustum planes
	ASSERT(facets.empty());
	ASSERT(!imageData.camera.IsSpherical());
	const TFrustum<REAL,4> frustum(imageData.camera.P, imageData.width, imageData.height, 0, 1);
	// loop over all cells
	// the orientation test runs in the working space, which is the whole point of the rescale,
	// while the frustum keeps the camera's own space and the facet bounds are mapped back into
	// it: the round-trip is exact, so the culling verdict is the same at any scale
	const point_t ptOrigin(MVS2CGAL(rescale.ToWorking(imageData.camera.C)));
	for (const facet_t& face: hullFacets) {
		// add face if visible
		const triangle_t verts(Tr.triangle(face));
		if (orientation(verts[0], verts[1], verts[2], ptOrigin) != FacetOrientation)
			continue;
		AABB3 ab(CGAL2MVS<REAL>(rescale.ToWorld(verts[0])));
		for (int i=1; i<3; ++i)
			ab.Insert(CGAL2MVS<REAL>(rescale.ToWorld(verts[i])));
		if (frustum.Classify(ab) == CULLED)
			continue;
		facets.push_back(face);
	}
}


// aggregate ray-walk accounting; observed only, never fed back into the reconstruction.
// Every worker walks with its own instance, so the increments need no synchronization and no
// two threads can share a cache line; the instances are folded into the caller's total once,
// after the weighting loop has finished
struct walk_stats_t {
	uint64_t nSteps; // facet/edge/vertex steps accepted by intersect()
	uint64_t nBadEnd; // intersect() gave up with the segment not consumed
	uint64_t nCamRayDropped; // camera-side walk failed on its first step, the whole ray is discarded
	uint64_t nCamWalkAborted; // camera-side walk did not end on its own vertex, so cell2Cam stays unset
	uint64_t nEndWalkAborted; // end-point-side walk did not end on its own vertex, so cell2End stays unset

	// fold this worker's counts into the shared total, one atomic per field: the accounting must
	// not serialize the walks, and an unnamed critical section is program-wide, not local to it
	inline void AccumulateInto(walk_stats_t& total) const {
		#ifdef DELAUNAY_USE_OPENMP
		#pragma omp atomic
		total.nSteps += nSteps;
		#pragma omp atomic
		total.nBadEnd += nBadEnd;
		#pragma omp atomic
		total.nCamRayDropped += nCamRayDropped;
		#pragma omp atomic
		total.nCamWalkAborted += nCamWalkAborted;
		#pragma omp atomic
		total.nEndWalkAborted += nEndWalkAborted;
		#else
		total.nSteps += nSteps;
		total.nBadEnd += nBadEnd;
		total.nCamRayDropped += nCamRayDropped;
		total.nCamWalkAborted += nCamWalkAborted;
		total.nEndWalkAborted += nEndWalkAborted;
		#endif
	}
};


// information about an intersection between a segment and a facet
struct intersection_t {
	enum Type {FACET, EDGE, VERTEX};
	cell_handle_t ncell; // cell neighbor to the last intersected facet
	vertex_handle_t v1; // vertex for vertex intersection, 1st edge vertex for edge intersection
	vertex_handle_t v2; // 2nd edge vertex for edge intersection
	facet_t facet; // intersected facet
	Type type; // type of intersection (inside facet, on edge, or vertex)
	REAL dist; // distance from starting point (camera) to this facet
	bool bigger; // are we advancing away or towards the starting point?
	const Ray3 ray; // the ray from starting point into the direction of the end point (point -> camera/end-point)
	inline intersection_t() {}
	inline intersection_t(const Point3& pt, const Point3& dir) : dist(-FLT_MAX), bigger(true), ray(pt, dir) {}
};

// Check if a segment (p, q) is coplanar with edges of a triangle (a, b, c):
//  coplanar [in,out] : pointer to the 3 int array of indices of the edges coplanar with pq
// return number of entries in coplanar
inline int checkEdges(const point_t& a, const point_t& b, const point_t& c, const point_t& p, const point_t& q, int coplanar[3])
{
	int nCoplanar(0);
	switch (orientation(p,q,a,b)) {
	case CGAL::POSITIVE: return -1;
	case CGAL::COPLANAR: coplanar[nCoplanar++] = 0;
	}
	switch (orientation(p,q,b,c)) {
	case CGAL::POSITIVE: return -1;
	case CGAL::COPLANAR: coplanar[nCoplanar++] = 1;
	}
	switch (orientation(p,q,c,a)) {
	case CGAL::POSITIVE: return -1;
	case CGAL::COPLANAR: coplanar[nCoplanar++] = 2;
	}
	return nCoplanar;
}

// Check intersection between a facet (f) and a segment (s)
// (derived from CGAL::do_intersect in CGAL/Triangle_3_Segment_3_do_intersect.h)
//  coplanar [out] : pointer to the 3 int array of indices of the edges coplanar with (s)
// return -1 if there is no intersection or
// the number of edges coplanar with the segment (0 = intersection inside the triangle)
int intersect(const triangle_t& t, const segment_t& s, int coplanar[3])
{
	const point_t& a = t.vertex(0);
	const point_t& b = t.vertex(1);
	const point_t& c = t.vertex(2);
	const point_t& p = s.source();
	const point_t& q = s.target();

	switch (orientation(a,b,c,p)) {
	case CGAL::POSITIVE:
		switch (orientation(a,b,c,q)) {
		case CGAL::POSITIVE:
			// the segment lies in the positive open halfspaces defined by the
			// triangle's supporting plane
			return -1;
		case CGAL::COPLANAR:
			// q belongs to the triangle's supporting plane
			// p sees the triangle in counterclockwise order
			return checkEdges(a,b,c,p,q,coplanar);
		case CGAL::NEGATIVE:
			// p sees the triangle in counterclockwise order
			return checkEdges(a,b,c,p,q,coplanar);
		default:
			break;
		}
	case CGAL::NEGATIVE:
		switch (orientation(a,b,c,q)) {
		case CGAL::POSITIVE:
			// q sees the triangle in counterclockwise order
			return checkEdges(a,b,c,q,p,coplanar);
		case CGAL::COPLANAR:
			// q belongs to the triangle's supporting plane
			// p sees the triangle in clockwise order
			return checkEdges(a,b,c,q,p,coplanar);
		case CGAL::NEGATIVE:
			// the segment lies in the negative open halfspaces defined by the
			// triangle's supporting plane
			return -1;
		default:
			break;
		}
	case CGAL::COPLANAR: // p belongs to the triangle's supporting plane
		switch (orientation(a,b,c,q)) {
		case CGAL::POSITIVE:
			// q sees the triangle in counterclockwise order
			return checkEdges(a,b,c,q,p,coplanar);
		case CGAL::COPLANAR:
			// the segment is coplanar with the triangle's supporting plane
			// as we know that it is inside the tetrahedron it intersects the face
			//coplanar[0] = coplanar[1] = coplanar[2] = 3;
			return 3;
		case CGAL::NEGATIVE:
			// q sees the triangle in clockwise order
			return checkEdges(a,b,c,p,q,coplanar);
		default:
			break;
		}
	}
	ASSERT("should not happen" == NULL);
	return -1;
}

// Find which facet is intersected by the segment (seg) and return next facets to check:
//  in_facets [in] : vector of facets to check
//  out_facets [out] : vector of facets to check at next step (can be in_facets)
//  out_inter [out] : kind of intersection
//  stats [in,out] : the calling thread's own accounting, updated in place
// return false if no intersection found and the end of the segment was not reached
bool intersect(const delaunay_t& Tr, const segment_t& seg, const std::vector<facet_t>& in_facets, std::vector<facet_t>& out_facets, intersection_t& inter, walk_stats_t& stats)
{
	ASSERT(!in_facets.empty());
	static const int facet_vertex_order[] = {2,1,3,2,2,3,0,2,0,3,1,0,0,1,2,0};
	int coplanar[3];
	const REAL prevDist(inter.dist);
	for (const facet_t& in_facet: in_facets) {
		ASSERT(!Tr.is_infinite(in_facet));
		const int nb_coplanar(intersect(Tr.triangle(in_facet), seg, coplanar));
		if (nb_coplanar >= 0) {
			if (nb_coplanar == 3) {
				// coplanar with 3 edges = tangent: the segment travels in the facet's
				// supporting plane, so no crossing distance exists; give up
				break;
			}
			// skip this cell if the intersection is not in the desired direction
			const REAL interDist(inter.ray.IntersectsDist(getFacetPlane(in_facet)));
			ASSERT(ISFINITE(interDist)); // the exact test above says the segment straddles this plane
			if ((interDist > prevDist) != inter.bigger) {
				continue;
			}
			// vertices of facet i: j = 4 * i, vertices = facet_vertex_order[j,j+1,j+2] negative orientation
			inter.facet = in_facet;
			inter.dist = interDist;
			++stats.nSteps;
			switch (nb_coplanar) {
			case 0: {
				// face intersection
				inter.type = intersection_t::FACET;
				// now find next facets to be checked as
				// the three faces in the neighbor cell different than the origin face
				out_facets.clear();
				const cell_handle_t nc(inter.facet.first->neighbor(inter.facet.second));
				ASSERT(!Tr.is_infinite(nc));
				for (int i=0; i<4; ++i)
					if (nc->neighbor(i) != inter.facet.first)
						out_facets.push_back(facet_t(nc, i));
				return true; }
			case 1: {
				// coplanar with 1 edge = intersect edge
				const int j(4 * inter.facet.second);
				const int i1(j + coplanar[0]);
				inter.type = intersection_t::EDGE;
				inter.v1 = inter.facet.first->vertex(facet_vertex_order[i1+0]);
				inter.v2 = inter.facet.first->vertex(facet_vertex_order[i1+1]);
				// now find next facets to be checked as
				// the two faces in this cell opposing this edge
				out_facets.clear();
				const edge_t out_edge(inter.facet.first, facet_vertex_order[i1+0], facet_vertex_order[i1+1]);
				const typename delaunay_t::Cell_circulator efc(Tr.incident_cells(out_edge));
				typename delaunay_t::Cell_circulator ifc(efc);
				do {
					const cell_handle_t c(ifc);
					if (c == inter.facet.first) continue;
					const facet_t f1(c, c->index(inter.v1));
					if (!Tr.is_infinite(f1))
						out_facets.push_back(f1);
					const facet_t f2(c, c->index(inter.v2));
					if (!Tr.is_infinite(f2))
						out_facets.push_back(f2);
				} while (++ifc != efc);
				return true; }
			case 2: {
				// coplanar with 2 edges = hit a vertex
				// find vertex index
				const int j(4 * inter.facet.second);
				const int i1(j + coplanar[0]);
				const int i2(j + coplanar[1]);
				int i;
				if (facet_vertex_order[i1] == facet_vertex_order[i2] || facet_vertex_order[i1] == facet_vertex_order[i2+1]) {
					i = facet_vertex_order[i1];
				} else
				if (facet_vertex_order[i1+1] == facet_vertex_order[i2] || facet_vertex_order[i1+1] == facet_vertex_order[i2+1]) {
					i = facet_vertex_order[i1+1];
				} else {
					ASSERT("2 edges intersections without common vertex" == NULL);
				}
				inter.type = intersection_t::VERTEX;
				inter.v1 = inter.facet.first->vertex(i);
				ASSERT(!Tr.is_infinite(inter.v1));
				if (inter.v1->point() == seg.target()) {
					// target reached
					out_facets.clear();
					return false;
				}
				// now find next facets to be checked as
				// the faces in the cells around opposing this common vertex
				out_facets.clear();
				struct cell_back_inserter_t {
					const delaunay_t& Tr;
					const vertex_handle_t v;
					const cell_handle_t current_cell;
					std::vector<facet_t>& out_facets;
					inline cell_back_inserter_t(const delaunay_t& _Tr, const intersection_t& inter, std::vector<facet_t>& _out_facets)
						: Tr(_Tr), v(inter.v1), current_cell(inter.facet.first), out_facets(_out_facets) {}
					inline cell_back_inserter_t& operator*() { return *this; }
					inline cell_back_inserter_t& operator++(int) { return *this; }
					inline void operator=(cell_handle_t c) {
						if (c == current_cell)
							return;
						const facet_t f(c, c->index(v));
						if (Tr.is_infinite(f))
							return;
						out_facets.push_back(f);
					}
				};
				Tr.finite_incident_cells(inter.v1, cell_back_inserter_t(Tr, inter, out_facets));
				return true; }
			}
			ASSERT("should not happen" == NULL);
		}
	}
	// Bad end: no intersection found and we are not at the end of the segment (very rarely, but it happens)!
	++stats.nBadEnd;
	out_facets.clear();
	return false;
}

// same as above, but simplified only to find face intersection (otherwise terminate);
// terminate if cell containing the segment endpoint is found or if an infinite cell is encountered
bool intersectFace(const delaunay_t& Tr, const segment_t& seg, const std::vector<facet_t>& in_facets, std::vector<facet_t>& out_facets, intersection_t& inter)
{
	int coplanar[3];
	for (std::vector<facet_t>::const_iterator it=in_facets.cbegin(); it!=in_facets.cend(); ++it) {
		ASSERT(!Tr.is_infinite(*it));
		if (intersect(Tr.triangle(*it), seg, coplanar) == 0) {
			// face intersection
			inter.facet = *it;
			inter.type = intersection_t::FACET;
			// now find next facets to be checked as
			// the three faces in the neighbor cell different than the origin face
			out_facets.clear();
			inter.ncell = inter.facet.first->neighbor(inter.facet.second);
			if (Tr.is_infinite(inter.ncell))
				return false;
			for (int i=0; i<4; ++i)
				if (inter.ncell->neighbor(i) != inter.facet.first)
					out_facets.push_back(facet_t(inter.ncell, i));
			return true;
		}
	}
	out_facets.clear();
	return false;
}
// same as above, but starts from a known vertex and incident cell
inline bool intersectFace(const delaunay_t& Tr, const segment_t& seg, const vertex_handle_t& v, const cell_handle_t& cell, std::vector<facet_t>& out_facets, intersection_t& inter)
{
	if (cell == cell_handle_t())
		return false;
	if (Tr.is_infinite(cell)) {
		inter.ncell = inter.facet.first = cell;
		return true;
	}
	std::vector<facet_t>& in_facets = out_facets;
	ASSERT(in_facets.empty());
	in_facets.push_back(facet_t(cell, cell->index(v)));
	return intersectFace(Tr, seg, in_facets, out_facets, inter);
}


// Given a cell, compute the free-space support for it
edge_cap_t freeSpaceSupport(const delaunay_t& Tr, const maxflow_t& graph, const cell_handle_t& cell)
{
	// sum up all 4 incoming weights
	// (corresponding to the 4 facets of the neighbor cells)
	edge_cap_t wf(0);
	for (int i=0; i<4; ++i) {
		const facet_t& mfacet(Tr.mirror_facet(facet_t(cell, i)));
		wf += graph.EdgeCapacity(mfacet.first->info(), mfacet.second);
	}
	return wf;
}

// Fetch the triangle formed by the facet vertices,
// making sure the facet orientation is kept (as in CGAL::Triangulation_3::triangle())
// return the vertex handles of the triangle
struct triangle_vhandles_t {
	vertex_handle_t verts[3];
	triangle_vhandles_t() {}
	triangle_vhandles_t(vertex_handle_t _v0, vertex_handle_t _v1, vertex_handle_t _v2)
		: verts{_v0,_v1,_v2} {}
};
inline triangle_vhandles_t getTriangle(cell_handle_t cell, int i)
{
	ASSERT(i >= 0 && i <= 3);
	if ((i&1) == 0)
		return triangle_vhandles_t(
			cell->vertex((i+2)&3),
			cell->vertex((i+1)&3),
			cell->vertex((i+3)&3) );
	return triangle_vhandles_t(
		cell->vertex((i+1)&3),
		cell->vertex((i+2)&3),
		cell->vertex((i+3)&3) );
}

// Compute the angle between the plane containing the given facet and the cell's circumscribed sphere
// return cosines of the angle
float computePlaneSphereAngle(const delaunay_t& Tr, const facet_t& facet)
{
	// compute facet normal
	if (Tr.is_infinite(facet.first))
		return 1.f;
	const triangle_vhandles_t tri(getTriangle(facet.first, facet.second));
	const Point3f v0(CGAL2MVS<float>(tri.verts[0]->point()));
	const Point3f v1(CGAL2MVS<float>(tri.verts[1]->point()));
	const Point3f v2(CGAL2MVS<float>(tri.verts[2]->point()));
	const Point3f fn((v1-v0).cross(v2-v0));
		const float fnLenSq(normSq(fn));
		if (fnLenSq == 0.f)
			return 0.5f;

	// compute the co-tangent to the circumscribed sphere in one of the vertices
	#if CGAL_VERSION_NR < 1041101000
	const Point3f cc(CGAL2MVS<float>(facet.first->circumcenter(Tr.geom_traits())));
	#else
	struct Tools {
		static point_t circumcenter(const delaunay_t& Tr, const facet_t& facet) {
			return Tr.geom_traits().construct_circumcenter_3_object()(
				facet.first->vertex(0)->point(),
				facet.first->vertex(1)->point(),
				facet.first->vertex(2)->point(),
				facet.first->vertex(3)->point()
			);
		}
	};
	const Point3f cc(CGAL2MVS<float>(Tools::circumcenter(Tr, facet)));
	#endif
	const Point3f ct(cc-v0);
	const float ctLenSq(normSq(ct));
	if (ctLenSq == 0.f)
		return 0.5f;

	// compute the angle between the two vectors
	return CLAMP((fn.dot(ct))/SQRT(fnLenSq*ctLenSq), -1.f, 1.f);
}

#ifdef CGAL_LINKED_WITH_TBB
struct DedupVertex {
	PointCloud::Point pt;
	vert_info_t::view_vec_t views;
};

static inline void MergeViewVec(vert_info_t::view_vec_t& dst, const vert_info_t::view_vec_t& src)
{
	ASSERT(dst.IsSorted() && src.IsSorted());
	FOREACH(i, src) {
		const vert_info_t::view_t& sv = src[i];
		const uint32_t pos(dst.FindFirstEqlGreater(sv.idxView));
		if (pos < dst.GetSize() && dst[pos] == sv.idxView)
			dst[pos].weight += sv.weight;
		else
			dst.InsertAt(pos, sv);
	}
}

// Parallel spatial-chunk distInsert deduplication over Hilbert-sorted point indices.
// Partitions indices into spatial chunks (never splitting identical coordinates) and deduplicates
// each chunk in parallel using a flat-array spatial hash grid + exact multi-view distInsert check.
static void DeduplicatePointsParallel(
	const PointCloud& pointcloud,
	const ImageArr& images,
	const std::vector<std::ptrdiff_t>& indices,
	float distInsert,
	std::vector<DedupVertex>& outVerts)
{
	const size_t nPts = indices.size();
	ASSERT(nPts > 0 && distInsert > 0.f);
	const float distInsertSq = SQUARE(distInsert);

	#ifdef DELAUNAY_USE_OPENMP
	const size_t nThreads = (size_t)MAXF(omp_get_max_threads(), 1);
	#else
	const size_t nThreads = 1;
	#endif
	const size_t numChunks = CLAMP(nPts / 524288u, (size_t)1, nThreads * 2u);
	std::vector<size_t> chunkBeg(numChunks + 1, 0);
	for (size_t c = 1; c < numChunks; ++c) {
		size_t b = (c * nPts) / numChunks;
		while (b < nPts && pointcloud.points[(PointCloud::Index)indices[b]] == pointcloud.points[(PointCloud::Index)indices[b - 1]])
			++b;
		chunkBeg[c] = b;
	}
	chunkBeg[numChunks] = nPts;

	std::vector<std::vector<DedupVertex>> chunkOut(numChunks);

	#ifdef DELAUNAY_USE_OPENMP
	#pragma omp parallel for schedule(dynamic, 1)
	#endif
	for (int64_t ci = 0; ci < (int64_t)numChunks; ++ci) {
		const size_t beg = chunkBeg[(size_t)ci];
		const size_t end = chunkBeg[(size_t)ci + 1];
		if (beg >= end)
			continue;

		const size_t len = end - beg;
		const size_t stride = MAXF(len / 128u, (size_t)1);
		std::vector<float> transSamples;
		std::vector<float> depthSamples;
		transSamples.reserve(128);
		depthSamples.reserve(128);
		AABB3f chunkBox(true);
		for (size_t k = beg; k < end; k += stride) {
			const PointCloud::Index idx = (PointCloud::Index)indices[k];
			const PointCloud::Point& pt = pointcloud.points[idx];
			chunkBox.InsertFull(pt);
			const PointCloud::ViewArr& vs = pointcloud.pointViews[idx];
			float minTrans = FLT_MAX;
			float minDepth = FLT_MAX;
			FOREACHPTR(pViewID, vs) {
				const Image& img = images[*pViewID];
				const Point3f proj(img.camera.ProjectPointP3(pt));
				if (proj.z > 0.f) {
					minDepth = MINF(minDepth, 0.01f * proj.z);
					const float f = (float)img.camera.GetFocalLength();
					if (f > 0.f)
						minTrans = MINF(minTrans, distInsert * proj.z / f);
				}
			}
			if (minTrans < FLT_MAX && minTrans > 0.f)
				transSamples.push_back(minTrans);
			if (minDepth < FLT_MAX && minDepth > 0.f)
				depthSamples.push_back(minDepth);
		}
		const float minCellFloor = MAXF(chunkBox.GetSize().norm() * 1e-6f, 1e-6f);
		float fineSize = MAXF(0.05f, minCellFloor);
		if (!transSamples.empty()) {
			const size_t mid = (transSamples.size() * 3) / 4;
			std::nth_element(transSamples.begin(), transSamples.begin() + (ptrdiff_t)mid, transSamples.end());
			fineSize = MAXF(transSamples[mid] * 2.5f, minCellFloor);
		}
		float coarseSize = fineSize * 4.f;
		if (!depthSamples.empty()) {
			const size_t p95 = (depthSamples.size() * 19) / 20;
			std::nth_element(depthSamples.begin(), depthSamples.begin() + (ptrdiff_t)p95, depthSamples.end());
			coarseSize = MAXF(depthSamples[p95] * 1.05f, fineSize * 2.f);
		}
		const float invFine = 1.f / fineSize;
		const float invCoarse = 1.f / coarseSize;
		const float fineSizeSq = fineSize * fineSize;

		size_t nBuckets = 1024;
		while (nBuckets < len)
			nBuckets <<= 1;
		const size_t bucketMask = nBuckets - 1;
		size_t nCoarseBuckets = 1024;
		while (nCoarseBuckets < (len >> 2))
			nCoarseBuckets <<= 1;
		const size_t coarseMask = nCoarseBuckets - 1;

		std::vector<int32_t> headFine(nBuckets, -1);
		std::vector<int32_t> nextFine;
		nextFine.reserve(len / 2);
		std::vector<int32_t> headCoarse(nCoarseBuckets, -1);
		std::vector<int32_t> nextCoarse;
		nextCoarse.reserve(len / 2);
		std::vector<DedupVertex>& kept = chunkOut[(size_t)ci];
		kept.reserve(len / 2);

		const auto hashCell = [](int64_t ix, int64_t iy, int64_t iz, size_t mask) -> size_t {
			uint64_t h = (uint64_t)ix * 73856093ull ^ (uint64_t)iy * 19349663ull ^ (uint64_t)iz * 83492791ull;
			h ^= h >> 33;
			return (size_t)h & mask;
		};
		const auto mergeViews = [&](vert_info_t::view_vec_t& dst, PointCloud::Index idxPoint) {
			const PointCloud::ViewArr& _views = pointcloud.pointViews[idxPoint];
			ASSERT(!_views.IsEmpty());
			const PointCloud::WeightArr* pweights(pointcloud.pointWeights.IsEmpty() ? NULL : pointcloud.pointWeights.Begin() + idxPoint);
			FOREACH(v, _views) {
				const PointCloud::View viewID(_views[v]);
				const PointCloud::Weight weight(pweights ? (*pweights)[v] : PointCloud::Weight(1));
				const uint32_t pos(dst.FindFirstEqlGreater(viewID));
				if (pos < dst.GetSize() && dst[pos] == viewID)
					dst[pos].weight += weight;
				else
					dst.InsertAt(pos, vert_info_t::view_t(viewID, weight));
			}
		};

		const PointCloud::Point origin = pointcloud.points[(PointCloud::Index)indices[beg]];
		for (size_t k = beg; k < end; ++k) {
			const PointCloud::Index idx = (PointCloud::Index)indices[k];
			const PointCloud::Point& pt = pointcloud.points[idx];
			const PointCloud::ViewArr& views = pointcloud.pointViews[idx];
			const int64_t fx = (int64_t)std::floor((pt.x - origin.x) * invFine);
			const int64_t fy = (int64_t)std::floor((pt.y - origin.y) * invFine);
			const int64_t fz = (int64_t)std::floor((pt.z - origin.z) * invFine);

			int32_t bestU = -1;
			float bestDistSq = FLT_MAX;
			for (int64_t dz = -1; dz <= 1; ++dz) {
				for (int64_t dy = -1; dy <= 1; ++dy) {
					for (int64_t dx = -1; dx <= 1; ++dx) {
						int32_t u = headFine[hashCell(fx + dx, fy + dy, fz + dz, bucketMask)];
						while (u >= 0) {
							const float d2 = normSq(pt - kept[(size_t)u].pt);
							if (d2 < bestDistSq) {
								bestDistSq = d2;
								bestU = u;
							}
							u = nextFine[(size_t)u];
						}
					}
				}
			}

			// Any point outside the fine 3x3x3 neighborhood is at distance >= fineSize;
			// probe the coarse grid only when no closer neighbor was already certified.
			if (bestU < 0 || bestDistSq >= fineSizeSq) {
				const int64_t cx = (int64_t)std::floor((pt.x - origin.x) * invCoarse);
				const int64_t cy = (int64_t)std::floor((pt.y - origin.y) * invCoarse);
				const int64_t cz = (int64_t)std::floor((pt.z - origin.z) * invCoarse);
				for (int64_t dz = -1; dz <= 1; ++dz) {
					for (int64_t dy = -1; dy <= 1; ++dy) {
						for (int64_t dx = -1; dx <= 1; ++dx) {
							int32_t u = headCoarse[hashCell(cx + dx, cy + dy, cz + dz, coarseMask)];
							while (u >= 0) {
								const float d2 = normSq(pt - kept[(size_t)u].pt);
								if (d2 < bestDistSq) {
									bestDistSq = d2;
									bestU = u;
								}
								u = nextCoarse[(size_t)u];
							}
						}
					}
				}
			}

			bool bInsert = true;
			if (bestU >= 0) {
				bInsert = false;
				const PointCloud::Point& nearPt = kept[(size_t)bestU].pt;
				FOREACHPTR(pViewID, views) {
					const Image& imageData = images[*pViewID];
					const Point3f pn(imageData.camera.ProjectPointP3(pt));
					const Point3f pe(imageData.camera.ProjectPointP3(nearPt));
					if (!IsDepthSimilar(pn.z, pe.z) || normSq(Point2f(pn) - Point2f(pe)) > distInsertSq) {
						bInsert = true;
						break;
					}
				}
			}

			if (bInsert) {
				const int32_t newId = (int32_t)kept.size();
				kept.emplace_back();
				kept.back().pt = pt;
				mergeViews(kept.back().views, idx);
				const size_t bf = hashCell(fx, fy, fz, bucketMask);
				nextFine.push_back(headFine[bf]);
				headFine[bf] = newId;
				const int64_t cx = (int64_t)std::floor((pt.x - origin.x) * invCoarse);
				const int64_t cy = (int64_t)std::floor((pt.y - origin.y) * invCoarse);
				const int64_t cz = (int64_t)std::floor((pt.z - origin.z) * invCoarse);
				const size_t bc = hashCell(cx, cy, cz, coarseMask);
				nextCoarse.push_back(headCoarse[bc]);
				headCoarse[bc] = newId;
			} else {
				mergeViews(kept[(size_t)bestU].views, idx);
			}
		}
	}

	size_t totalVerts = 0;
	for (const auto& c : chunkOut)
		totalVerts += c.size();
	outVerts.clear();
	outVerts.reserve(totalVerts);
	for (auto& c : chunkOut) {
		for (auto& v : c)
			outVerts.emplace_back(std::move(v));
		std::vector<DedupVertex>().swap(c);
	}
}
#endif

// Compute circumcenter once per finite cell and 4 plane-sphere cosines in parallel,
// then clamp sink capacities, add facet quality weights, and link TetraFlow slots in parallel.
static void FinalizeAndLinkGraphParallel(
	const delaunay_t& delaunay,
	maxflow_t& graph,
	float kQual)
{
	const size_t numCells = delaunay.number_of_cells();
	ASSERT(numCells > 0 && kQual >= 0.f);
	std::vector<cell_handle_t> cellHandles(numCells);
	for (delaunay_t::All_cells_iterator ci = delaunay.all_cells_begin(), ce = delaunay.all_cells_end(); ci != ce; ++ci)
		cellHandles[ci->info()] = ci;

	constexpr edge_cap_t maxCap(3.402823466e+34f/*FLT_MAX*0.0001f*/);
	std::vector<float> cellCos;
	if (kQual != 0.f) {
		cellCos.resize(numCells * 4u, 1.f);
		const auto ccObj = delaunay.geom_traits().construct_circumcenter_3_object();
		#ifdef DELAUNAY_USE_OPENMP
		#pragma omp parallel for schedule(static)
		#endif
		for (int64_t ci = 0; ci < (int64_t)numCells; ++ci) {
			const cell_handle_t c = cellHandles[(size_t)ci];
			if (delaunay.is_infinite(c))
				continue;
			const point_t& p0 = c->vertex(0)->point();
			const point_t& p1 = c->vertex(1)->point();
			const point_t& p2 = c->vertex(2)->point();
			const point_t& p3 = c->vertex(3)->point();
			const Point3f cc(CGAL2MVS<float>(ccObj(p0, p1, p2, p3)));
			const Point3f vf[4] = {
				CGAL2MVS<float>(p0), CGAL2MVS<float>(p1),
				CGAL2MVS<float>(p2), CGAL2MVS<float>(p3)
			};
			const size_t base = (size_t)ci * 4u;
			for (int f = 0; f < 4; ++f) {
				const int i0 = ((f & 1) == 0) ? ((f + 2) & 3) : ((f + 1) & 3);
				const int i1 = ((f & 1) == 0) ? ((f + 1) & 3) : ((f + 2) & 3);
				const int i2 = (f + 3) & 3;
				const Point3f fn((vf[i1] - vf[i0]).cross(vf[i2] - vf[i0]));
				const float fnLenSq(normSq(fn));
				if (fnLenSq == 0.f) {
					cellCos[base + (size_t)f] = 0.5f;
					continue;
				}
				const Point3f ct(cc - vf[i0]);
				const float ctLenSq(normSq(ct));
				if (ctLenSq == 0.f) {
					cellCos[base + (size_t)f] = 0.5f;
					continue;
				}
				cellCos[base + (size_t)f] = CLAMP((fn.dot(ct)) / SQRT(fnLenSq * ctLenSq), -1.f, 1.f);
			}
		}
	}

	#ifdef DELAUNAY_USE_OPENMP
	#pragma omp parallel for schedule(static)
	#endif
	for (int64_t ci = 0; ci < (int64_t)numCells; ++ci) {
		const cell_handle_t c = cellHandles[(size_t)ci];
		const cell_size_t ciID = (cell_size_t)ci;
		ASSERT(c->info() == ciID);
		edge_cap_t& t = graph.SinkCapacity(ciID);
		if (t > maxCap)
			t = maxCap;
		for (int i = 0; i < 4; ++i) {
			const cell_handle_t cj = c->neighbor(i);
			const cell_size_t cjID = cj->info();
			const int j = cj->index(c);
			if (kQual != 0.f) {
				const edge_cap_t q((1.f - MINF(cellCos[(size_t)ciID * 4u + (size_t)i], cellCos[(size_t)cjID * 4u + (size_t)j])) * kQual);
				graph.EdgeCapacity(ciID, (unsigned)i) += q;
			}
			graph.SetSlot(ciID, (unsigned)i, cjID, (unsigned)j);
		}
	}
}
} // namespace DELAUNAY

// First, iteratively create a Delaunay triangulation of the existing point-cloud by inserting point by point,
// iif the point to be inserted is not closer than distInsert pixels in at least one of its views to
// the projection of any of already inserted points.
// Next, the score is computed for all the edges of the directed graph composed of points as vertices.
// Finally, graph-cut algorithm is used to split the tetrahedrons in inside and outside,
// and the surface is such extracted.
bool Scene::ReconstructMesh(const ReconstructMeshParams& params)
{
	using namespace DELAUNAY;
	ASSERT(pointcloud.IsValid());
	if (!CheckPinholeOnly(_T("the mesh reconstruction")))
		return false;
	mesh.Release();
	const float distInsert(params.distInsert);
	const bool bUseFreeSpaceSupport(params.bUseFreeSpaceSupport);
	bool bUseOnlyROI(params.bUseOnlyROI);
	const float kSigma(params.kSigma);
	const float kQual(params.kQual);
	const float kb(params.kb);
	const float kf(params.kf);
	const float kRel(params.kRel);
	const float kAbs(params.kAbs);
	const float kOutl(params.kOutl);
	const float kInf(params.kInf);

	// create the Delaunay triangulation
	delaunay_t delaunay;
	maxflow_t graph;
	std::vector<camera_cell_t> camCells;
	std::vector<facet_t> hullFacets;
	// median length over all finite Delaunay edges, measured once the triangulation is complete:
	// the reference the canonical rescale is decided from and the base of sigma further down.
	// Both live in the working space, so a rescaled scene keeps every distance comparison
	// downstream on the same footing
	float medianEdge(0);
	coord_rescale_t rescale;
	vert_size_t numAllVertices(0);
	std::vector<float> rawLocalMedianEdge;
	{
		TD_TIMER_STARTD();

		std::vector<point_t> vertices(pointcloud.points.GetSize());
		std::vector<std::ptrdiff_t> indices;
		indices.reserve(pointcloud.points.GetSize());
		// fetch points
		if (bUseOnlyROI && !IsBounded())
			bUseOnlyROI = false;
		FOREACH(i, pointcloud.points) {
			const PointCloud::Point& X(pointcloud.points[i]);
			if (bUseOnlyROI && !obb.Intersects(X))
				continue;
			vertices[i] = point_t(X.x, X.y, X.z);
			indices.emplace_back(i);
		}
		if (indices.empty()) {
			VERBOSE("error: no points available for Delaunay reconstruction");
			return false;
		}
		#ifdef DELAUNAY_USE_OPENMP
		const int nMaxThreads(omp_get_max_threads());
		#else
		const int nMaxThreads(1);
		#endif
		// sort vertices
		typedef CGAL::Spatial_sort_traits_adapter_3<delaunay_t::Geom_traits, point_t*> Search_traits;
		#ifdef CGAL_LINKED_WITH_TBB
		const bool bParallelInsert(nMaxThreads > 1 && indices.size() >= 4096);
		#endif
		{
		TD_TIMER_STARTD();
		#ifdef CGAL_LINKED_WITH_TBB
		if (bParallelInsert) {
			tbb::task_arena arena(nMaxThreads);
			arena.execute([&]() {
				if (distInsert > 0) {
					// pure Hilbert order (no multiscale prefix) so spatial chunks cover disjoint 3D regions
					CGAL::hilbert_sort<CGAL::Parallel_tag>(indices.begin(), indices.end(), Search_traits(vertices.data(), delaunay.geom_traits()));
				} else {
					CGAL::spatial_sort<CGAL::Parallel_tag>(indices.begin(), indices.end(), Search_traits(vertices.data(), delaunay.geom_traits()));
				}
			});
		} else
		#endif
		CGAL::spatial_sort(indices.begin(), indices.end(), Search_traits(vertices.data(), delaunay.geom_traits()));
		DEBUG_ULTIMATE("\tspatial sort completed in %s", TD_TIMER_GET_FMT().c_str());
		}

		// insert vertices
		const size_t numPoints(indices.size());
		#ifdef CGAL_LINKED_WITH_TBB
		if (bParallelInsert) {
			// release vertices buffer early when distInsert > 0 (DeduplicatePointsParallel reads pointcloud.points)
			std::vector<DedupVertex> dedupVerts;
			{
			TD_TIMER_STARTD();
			if (distInsert > 0) {
				std::vector<point_t>().swap(vertices);
				DeduplicatePointsParallel(pointcloud, images, indices, distInsert, dedupVerts);
			} else {
				std::vector<point_t>().swap(vertices);
				dedupVerts.resize(numPoints);
				#ifdef DELAUNAY_USE_OPENMP
				#pragma omp parallel for schedule(static)
				#endif
				for (int64_t k = 0; k < (int64_t)numPoints; ++k) {
					const PointCloud::Index idx = (PointCloud::Index)indices[(size_t)k];
					dedupVerts[(size_t)k].pt = pointcloud.points[idx];
					const PointCloud::ViewArr& _views = pointcloud.pointViews[idx];
					ASSERT(!_views.IsEmpty());
					const PointCloud::WeightArr* pweights(pointcloud.pointWeights.IsEmpty() ? NULL : pointcloud.pointWeights.Begin() + idx);
					auto& dst = dedupVerts[(size_t)k].views;
					FOREACH(v, _views) {
						const PointCloud::View viewID(_views[v]);
						const PointCloud::Weight weight(pweights ? (*pweights)[v] : PointCloud::Weight(1));
						const uint32_t pos(dst.FindFirstEqlGreater(viewID));
						if (pos < dst.GetSize() && dst[pos] == viewID)
							dst[pos].weight += weight;
						else
							dst.InsertAt(pos, vert_info_t::view_t(viewID, weight));
					}
				}
			}
			DEBUG_ULTIMATE("\tpoint deduplication completed (%zu -> %zu) in %s", numPoints, dedupVerts.size(), TD_TIMER_GET_FMT().c_str());
			}
			pointcloud.Release();
			std::vector<std::ptrdiff_t>().swap(indices);

			// Multiscale spatial sort of the deduplicated vertices for optimal parallel Delaunay insertion
			const size_t nDedup = dedupVerts.size();
			std::vector<std::ptrdiff_t> insertOrder(nDedup);
			if (distInsert > 0) {
				TD_TIMER_STARTD();
				std::vector<point_t> dedupPts(nDedup);
				#ifdef DELAUNAY_USE_OPENMP
				#pragma omp parallel for schedule(static)
				#endif
				for (int64_t k = 0; k < (int64_t)nDedup; ++k) {
					const PointCloud::Point& pt = dedupVerts[(size_t)k].pt;
					dedupPts[(size_t)k] = point_t(pt.x, pt.y, pt.z);
					insertOrder[(size_t)k] = (std::ptrdiff_t)k;
				}
				tbb::task_arena arena(nMaxThreads);
				arena.execute([&]() {
					CGAL::spatial_sort<CGAL::Parallel_tag>(insertOrder.begin(), insertOrder.end(), Search_traits(dedupPts.data(), delaunay.geom_traits()));
				});
				DEBUG_ULTIMATE("\tdedup spatial sort completed in %s", TD_TIMER_GET_FMT().c_str());
			} else {
				for (size_t k = 0; k < nDedup; ++k)
					insertOrder[k] = (std::ptrdiff_t)k;
			}

			TD_TIMER_STARTD();
			// Compute bounding box for spatial lock grid (padded so every axis has positive span)
			double xmin = DBL_MAX, ymin = DBL_MAX, zmin = DBL_MAX;
			double xmax = -DBL_MAX, ymax = -DBL_MAX, zmax = -DBL_MAX;
			for (const DedupVertex& dv : dedupVerts) {
				if (dv.pt.x < xmin) xmin = dv.pt.x;
				if (dv.pt.y < ymin) ymin = dv.pt.y;
				if (dv.pt.z < zmin) zmin = dv.pt.z;
				if (dv.pt.x > xmax) xmax = dv.pt.x;
				if (dv.pt.y > ymax) ymax = dv.pt.y;
				if (dv.pt.z > zmax) zmax = dv.pt.z;
			}
			const double diag = std::sqrt(SQUARE(xmax - xmin) + SQUARE(ymax - ymin) + SQUARE(zmax - zmin));
			const double pad = MAXF(diag * 1e-4, 1e-3);
			lock_ds_t lockDs(CGAL::Bbox_3(xmin - pad, ymin - pad, zmin - pad, xmax + pad, ymax + pad, zmax + pad), 50);
			delaunay.set_lock_data_structure(&lockDs);

			// Seed initial 3D simplex serially before parallel insertion
			size_t iSeq = 0;
			const size_t minSeq = MINF(nDedup, (size_t)100);
			vertex_handle_t hint;
			while (iSeq < minSeq || (delaunay.dimension() < 3 && iSeq < nDedup)) {
				const vert_size_t hilbertRank = (vert_size_t)insertOrder[iSeq];
				DedupVertex& dv = dedupVerts[hilbertRank];
				hint = delaunay.insert(point_t(dv.pt.x, dv.pt.y, dv.pt.z), hint);
				ASSERT(hint != vertex_handle_t());
				if (hint->info().views.IsEmpty()) {
					hint->info().idx = hilbertRank;
					hint->info().views.Swap(dv.views);
				} else {
					hint->info().idx = MINF(hint->info().idx, hilbertRank);
					MergeViewVec(hint->info().views, dv.views);
				}
				++iSeq;
			}

			if (iSeq < nDedup && delaunay.dimension() == 3) {
				tbb::task_arena arena(nMaxThreads);
				arena.execute([&]() {
					tbb::enumerable_thread_specific<vertex_handle_t> tlsHint(hint);
					tbb::parallel_for(tbb::blocked_range<size_t>(iSeq, nDedup, 1024), [&](const tbb::blocked_range<size_t>& r) {
						vertex_handle_t& localHint = tlsHint.local();
						for (size_t k = r.begin(); k != r.end(); ++k) {
							const vert_size_t hilbertRank = (vert_size_t)insertOrder[k];
							DedupVertex& dv = dedupVerts[hilbertRank];
							const point_t p(dv.pt.x, dv.pt.y, dv.pt.z);
							for (;;) {
								if (delaunay.try_lock_vertex(localHint) && delaunay.try_lock_point(p)) {
									bool couldLock = false;
									const vertex_handle_t vh = delaunay.insert(p, localHint, &couldLock);
									if (couldLock) {
										ASSERT(vh != vertex_handle_t());
										if (vh->info().views.IsEmpty()) {
											vh->info().idx = hilbertRank;
											vh->info().views.Swap(dv.views);
										} else {
											vh->info().idx = MINF(vh->info().idx, hilbertRank);
											MergeViewVec(vh->info().views, dv.views);
										}
										delaunay.unlock_all_elements();
										localHint = vh;
										break;
									}
									delaunay.unlock_all_elements();
								} else {
									delaunay.unlock_all_elements();
								}
							}
						}
					});
				});
			}
			delaunay.set_lock_data_structure(nullptr);
			std::vector<std::ptrdiff_t>().swap(insertOrder);
			std::vector<DedupVertex>().swap(dedupVerts);
			DEBUG_ULTIMATE("\tparallel Delaunay insertion completed in %s", TD_TIMER_GET_FMT().c_str());
		} else
		#endif
		{
			Util::Progress progress(_T("Points inserted"), indices.size());
			const float distInsertSq(SQUARE(distInsert));
			vertex_handle_t hint;
			delaunay_t::Locate_type lt;
			int li, lj;
			std::for_each(indices.cbegin(), indices.cend(), [&](size_t idx) {
				const point_t& p = vertices[idx];
				const PointCloud::Point& point = pointcloud.points[idx];
				const PointCloud::ViewArr& views = pointcloud.pointViews[idx];
				ASSERT(!views.IsEmpty());
				if (hint == vertex_handle_t()) {
					// this is the first point,
					// insert it
					hint = delaunay.insert(p);
					ASSERT(hint != vertex_handle_t());
				} else
				if (distInsert <= 0) {
					// insert all points
					hint = delaunay.insert(p, hint);
					ASSERT(hint != vertex_handle_t());
				} else {
					// locate cell containing this point
					const cell_handle_t c(delaunay.locate(p, lt, li, lj, hint->cell()));
					if (lt == delaunay_t::VERTEX) {
						// duplicate point, nothing to insert,
						// just update its visibility info
						hint = c->vertex(li);
						ASSERT(hint != delaunay.infinite_vertex());
					} else {
						// locate the nearest vertex
						vertex_handle_t nearest;
						if (delaunay.dimension() < 3) {
							// use a brute-force algorithm if dimension < 3
							delaunay_t::Finite_vertices_iterator vit = delaunay.finite_vertices_begin();
							nearest = vit;
							++vit;
							adjacent_vertex_back_inserter_t inserter(delaunay, p, nearest);
							for (delaunay_t::Finite_vertices_iterator end = delaunay.finite_vertices_end(); vit != end; ++vit)
								inserter = vit;
						} else {
							// - start with the closest vertex from the located cell
							// - repeatedly take the nearest of its incident vertices if any
							// - if not, we're done
							ASSERT(c != cell_handle_t());
							nearest = delaunay.nearest_vertex_in_cell(p, c);
							while (true) {
								const vertex_handle_t v(nearest);
								delaunay.adjacent_vertices(nearest, adjacent_vertex_back_inserter_t(delaunay, p, nearest));
								if (v == nearest)
									break;
							}
						}
						ASSERT(nearest == delaunay.nearest_vertex(p, hint->cell()));
						hint = nearest;
						// check if point is far enough to all existing points
						FOREACHPTR(pViewID, views) {
							const Image& imageData = images[*pViewID];
							const Point3f pn(imageData.camera.ProjectPointP3(point));
							const Point3f pe(imageData.camera.ProjectPointP3(CGAL2MVS<float>(nearest->point())));
							if (!IsDepthSimilar(pn.z, pe.z) || normSq(Point2f(pn)-Point2f(pe)) > distInsertSq) {
								// point far enough to an existing point,
								// insert as a new point
								hint = delaunay.insert(p, lt, c, li, lj);
								ASSERT(hint != vertex_handle_t());
								break;
							}
						}
					}
				}
				// update point visibility info
				hint->info().InsertViews(pointcloud, (PointCloud::Index)idx);
				++progress;
			});
			progress.close();
			pointcloud.Release();
			// release the insertion buffers now: the solver allocated below is the memory peak of the
			// reconstruction and must not overlap them
			std::vector<point_t>().swap(vertices);
			std::vector<std::ptrdiff_t>().swap(indices);
		}
		if (delaunay.dimension() < 3) {
			VERBOSE("error: too few or degenerate points for Delaunay reconstruction (dimension %d)", delaunay.dimension());
			return false;
		}
		// init cells weights and
		// loop over all cells and store the finite facet of the infinite cells
		const size_t numNodes(delaunay.number_of_cells());
		// assign the cell ids: any numbering is valid (the solver only needs unique ids), but a
		// spatially coherent one makes the per-cell solver nodes, which the ray-walks and the
		// graph-cut access by id, cache-friendlier: this is optional and worth only ~5% of the
		// graph-cut stage (and a similar share of the weighting), so it must stay cheap. The points
		// were inserted in spatial (BRIO/Hilbert) order and the vertex container is never compacted,
		// hence the vertex order is that curve: number the cells by the last inserted of their
		// vertices with a counting sort, O(cells + vertices) and no geometry involved (the cells
		// around a vertex end up contiguous and the vertices run along the curve). The cell
		// container order itself is not usable: an insertion reuses the slots of the cells it
		// destroys, which scatters the surviving cells (-7% graph-cut and, on large scenes, a much
		// slower weighting); a Hilbert sort of the cell centroids gives the same graph-cut time but
		// costs 5-10x more to compute
		// the finite facets of the infinite cells are collected in the same pass
		std::vector<vertex_handle_t> finiteVerts;
		finiteVerts.reserve(delaunay.number_of_vertices());
		{
			TD_TIMER_STARTD();
			vert_size_t numVertices(0);
			#ifdef CGAL_LINKED_WITH_TBB
			if (bParallelInsert) {
				// Parallel insertion allocates vertices in thread-local slabs; restore deterministic
				// compact Hilbert/spatial order from the rank recorded during insertion so the cell
				// counting-sort produces spatially compact cell IDs for parallel TetraFlow and GPU L2.
				vert_size_t maxRank(0);
				for (delaunay_t::Finite_vertices_iterator vi=delaunay.finite_vertices_begin(), evi=delaunay.finite_vertices_end(); vi!=evi; ++vi)
					maxRank = MAXF(maxRank, vi->info().idx);
				std::vector<vertex_handle_t> ranked((size_t)maxRank + 1u);
				for (delaunay_t::Finite_vertices_iterator vi=delaunay.finite_vertices_begin(), evi=delaunay.finite_vertices_end(); vi!=evi; ++vi)
					ranked[vi->info().idx] = vi;
				for (const vertex_handle_t vi : ranked) {
					if (vi == vertex_handle_t())
						continue;
					vi->info().idx = numVertices++;
					finiteVerts.push_back(vi);
				}
				delaunay.infinite_vertex()->info().idx = numVertices++;
			} else
			#endif
			for (delaunay_t::All_vertices_iterator vi=delaunay.all_vertices_begin(), evi=delaunay.all_vertices_end(); vi!=evi; ++vi) {
				vi->info().idx = numVertices++;
				if (!delaunay.is_infinite(vi))
					finiteVerts.push_back(vi);
			}
			numAllVertices = numVertices;
			std::vector<vert_size_t> keys;
			keys.reserve(numNodes);
			std::vector<cell_size_t> offsets(numVertices+1, 0);
			for (delaunay_t::All_cells_iterator ci=delaunay.all_cells_begin(), eci=delaunay.all_cells_end(); ci!=eci; ++ci) {
				vert_size_t key(0);
				for (int v=0; v<4; ++v)
					key = MAXF(key, ci->vertex(v)->info().idx);
				keys.push_back(key);
				++offsets[key+1];
				// store the finite facet of the infinite cells
				if (delaunay.is_infinite(ci)) {
					for (int f=0; f<4; ++f) {
						const facet_t facet(ci, f);
						if (!delaunay.is_infinite(facet)) {
							hullFacets.push_back(facet);
							break;
						}
					}
				}
			}
			for (vert_size_t v=1; v<=numVertices; ++v)
				offsets[v] += offsets[v-1];
			cell_size_t k(0);
			for (delaunay_t::All_cells_iterator ci=delaunay.all_cells_begin(), eci=delaunay.all_cells_end(); ci!=eci; ++ci)
				ci->info() = offsets[keys[k++]]++;
			ASSERT(k == numNodes && offsets[numVertices] == numNodes);
			DEBUG_ULTIMATE("\tcell numbering completed in %s", TD_TIMER_GET_FMT().c_str());
		}
		// allocate the graph (all weights zero) only now, after the insertion and numbering buffers
		// are gone: the solver's storage is the memory peak of the reconstruction
		{
			TD_TIMER_STARTD();
			graph.Reset(numNodes);
			DEBUG_ULTIMATE("\tgraph reset completed in %s", TD_TIMER_GET_FMT().c_str());
		}
		// Single-pass parallel edge measurement: lists incident finite edges around each vertex
		// once to compute both the global median edge length (keeping each edge under its lower
		// vertex index) and, when adaptive sigma is enabled, each vertex's local median incident
		// edge length before rescaling (canonical rescale is an exact power-of-two factor).
		{
			TD_TIMER_STARTD();
			if (params.bAdaptiveSigma)
				rawLocalMedianEdge.resize(numAllVertices, 0.f);
			const int64_t nFinVerts((int64_t)finiteVerts.size());
			std::vector<std::vector<float>> tlsDists((size_t)MAXF(nMaxThreads, 1));
			#ifdef DELAUNAY_USE_OPENMP
			#pragma omp parallel
			#endif
			{
			#ifdef DELAUNAY_USE_OPENMP
			const int tid(omp_get_thread_num());
			#else
			const int tid(0);
			#endif
			std::vector<edge_t> edges;
			FloatArr localDistsSq;
			std::vector<float>& globalDistsSq = tlsDists[(size_t)tid];
			globalDistsSq.reserve((size_t)(nFinVerts / MAXF(nMaxThreads, 1)) * 8u);
			#ifdef DELAUNAY_USE_OPENMP
			#pragma omp for schedule(dynamic, 1024) nowait
			#endif
			for (int64_t i=0; i<nFinVerts; ++i) {
				const vertex_handle_t v0(finiteVerts[(size_t)i]);
				const vert_size_t idx0(v0->info().idx);
				const Point3f p0(CGAL2MVS<float>(v0->point()));
				edges.clear();
				// the threadsafe traversal keeps its visited set thread-local, while the plain
				// finite_incident_edges() marks the shared cell state the ray-walks also read
				delaunay.finite_incident_edges_threadsafe(v0, std::back_inserter(edges));
				if (params.bAdaptiveSigma)
					localDistsSq.Empty();
				for (const edge_t& e: edges) {
					const vertex_handle_t va(e.first->vertex(e.second));
					const vertex_handle_t v1(va == v0 ? e.first->vertex(e.third) : va);
					const float d2(normSq(p0 - CGAL2MVS<float>(v1->point())));
					if (params.bAdaptiveSigma)
						localDistsSq.Insert(d2);
					if (idx0 < v1->info().idx)
						globalDistsSq.push_back(d2);
				}
				if (params.bAdaptiveSigma) {
					// every finite vertex of a 3D triangulation has at least one finite incident edge
					ASSERT(!localDistsSq.IsEmpty());
					rawLocalMedianEdge[idx0] = SQRT(localDistsSq.GetMedian());
				}
			}
			}
			std::vector<size_t> distOffsets(tlsDists.size() + 1, 0);
			for (size_t t = 0; t < tlsDists.size(); ++t)
				distOffsets[t + 1] = distOffsets[t] + tlsDists[t].size();
			ASSERT(distOffsets.back() > 0);
			FloatArr distsSq(distOffsets.back());
			#ifdef DELAUNAY_USE_OPENMP
			#pragma omp parallel for schedule(static, 1)
			#endif
			for (int64_t t = 0; t < (int64_t)tlsDists.size(); ++t) {
				if (!tlsDists[(size_t)t].empty())
					memcpy(distsSq.GetData() + distOffsets[(size_t)t], tlsDists[(size_t)t].data(), tlsDists[(size_t)t].size() * sizeof(float));
				std::vector<float>().swap(tlsDists[(size_t)t]);
			}
			// estimate the size of the smallest reconstructible object: the median of the squared
			// finite edge lengths, square-rooted (median commutes with the square root, so this is
			// the median length itself and the long-edge tail cannot pull it)
			medianEdge = SQRT(distsSq.GetMedian());
			DEBUG_ULTIMATE("\tmedian edge measurement completed in %s", TD_TIMER_GET_FMT().c_str());
		}
		std::vector<vertex_handle_t>().swap(finiteVerts);
		// the boundary where the measurement of the input data becomes an internal invariant:
		// everything downstream (canonical rescale, sigma) relies on a usable scale, so a cloud
		// whose median edge cannot be represented in float is rejected here, once
		if (!ISFINITE(medianEdge) || medianEdge <= 0) {
			VERBOSE("error: degenerate point-cloud scale (median Delaunay edge %g)", medianEdge);
			return false;
		}
		// canonical rescale: everything from here on - the camera cells located below, both
		// weighting loops and sigma itself - lives in the working space, and
		// only the extracted mesh vertices are mapped back
		if (params.bCanonicalRescale) {
			rescale.Setup(medianEdge);
			if (rescale.bEnabled) {
				for (delaunay_t::Finite_vertices_iterator vit=delaunay.finite_vertices_begin(), vite=delaunay.finite_vertices_end(); vit!=vite; ++vit)
					vit->set_point(rescale.Scaled(vit->point()));
				const float medianEdgeScene(medianEdge);
				medianEdge = (float)(medianEdge*rescale.scale);
				DEBUG_EXTRA("Canonical rescale engaged: median Delaunay edge %g -> %g (scale 2^%d)", medianEdgeScene, medianEdge, rescale.exponent);
			} else
				DEBUG_ULTIMATE("\tcanonical rescale not needed: median Delaunay edge %g inside [2^-%g, 2^%g]", medianEdge, kLog2CanonicalBand, kLog2CanonicalBand);
		}
		// find all cells containing a camera
		camCells.resize(images.GetSize());
		FOREACH(i, images) {
			const Image& imageData = images[i];
			if (!imageData.IsValid())
				continue;
			const Camera& camera = imageData.camera;
			camera_cell_t& camCell = camCells[i];
			camCell.cell = delaunay.locate(MVS2CGAL(rescale.ToWorking(camera.C)));
			ASSERT(camCell.cell != cell_handle_t());
			fetchCellFacets<CGAL::POSITIVE>(delaunay, hullFacets, camCell.cell, imageData, rescale, camCell.facets);
			// link all cells contained by the camera to the source
			for (const facet_t& f: camCell.facets)
				graph.SourceCapacity(f.first->info()) = kInf;
		}

		// Euler's relation on the 3-sphere: each facet is shared by two cells, each infinite cell has 3 infinite facets
		const size_t numInfiniteCells(hullFacets.size()), numInfiniteFacets(numInfiniteCells*3/2);
		DEBUG_EXTRA("Delaunay tetrahedralization completed: %u points -> %u vertices, %u (+%u) cells, %u (+%u) faces (%s)", numPoints, delaunay.number_of_vertices(), numNodes-numInfiniteCells, numInfiniteCells, numNodes*2-numInfiniteFacets, numInfiniteFacets, TD_TIMER_GET_FMT().c_str());
	}

	// for every camera-point ray intersect it with the tetrahedrons and
	// add alpha_vis(point) to cell's directed edge in the graph
	{
		TD_TIMER_STARTD();

		// accounting for the ray walks below, owned by this block: nothing outlives the call,
		// so concurrent reconstructions each report their own counts
		walk_stats_t walkStats{};
		// scene coordinate magnitude, reported next to the ray-walk accounting below; measured in
		// the working space, so both it and the L it is printed with describe the space the walks
		// actually run in rather than the scene's own units
		AABB3 bbVerts(true);
		for (delaunay_t::Finite_vertices_iterator vit=delaunay.finite_vertices_begin(), vite=delaunay.finite_vertices_end(); vit!=vite; ++vit)
			bbVerts.InsertFull(CGAL2MVS<REAL>(vit->point()));
		const REAL sceneMagnitude(bbVerts.GetCenter().norm());

		// the size of the smallest reconstructible object, from the median edge measured with
		// the triangulation above and already expressed in the working space
		const float sigma(medianEdge*kSigma);
		const float inv2SigmaSq(0.5f/(sigma*sigma));

		// capacity reserved once per thread for the ray-walk facet front, which stays
		// small: at most the four facets of a cell, or the facets incident to a vertex
		constexpr size_t kFacetsReserve(64);

		// vertices weighted by the two loops below, collected once and reused by both.
		// The vertex range spans the infinite vertex as well, but neither it nor any
		// view-less vertex contributes weight, so both are filtered out here rather
		// than tested inside the loops; this also gives the loops a random-access
		// index, replacing the locked iterator handoff that used to serialize them.
		std::vector<vertex_handle_t> vertexHandles;
		vertexHandles.reserve(delaunay.number_of_vertices());
		for (delaunay_t::Vertex_iterator vi=delaunay.vertices_begin(), vie=delaunay.vertices_end(); vi!=vie; ++vi)
			if (!vi->info().views.IsEmpty())
				vertexHandles.push_back(vi);
		const int64_t nVerts((int64_t)vertexHandles.size());

		// per-vertex uncertainty: the global sigma is kSigma times the median length over all
		// finite edges, so its local counterpart is the same statistic restricted to the edges
		// incident to the vertex, clamped to [0.25,4] x global to keep the walks bounded;
		// indexed like vertexHandles, and allocated only by this arm
		const bool bAdaptiveSigma(params.bAdaptiveSigma);
		std::vector<float> sigmaVert;
		if (bAdaptiveSigma) {
			TD_TIMER_STARTD();
			const float sigmaVertMin(sigma*0.25f), sigmaVertMax(sigma*4.f);
			const float localScale(rescale.bEnabled ? (float)rescale.scale : 1.f);
			sigmaVert.resize((size_t)nVerts);
			ASSERT(rawLocalMedianEdge.size() == numAllVertices);
			for (int64_t i=0; i<nVerts; ++i) {
				const vert_size_t idx(vertexHandles[(size_t)i]->info().idx);
				sigmaVert[(size_t)i] = CLAMP(rawLocalMedianEdge[idx]*localScale*kSigma, sigmaVertMin, sigmaVertMax);
			}
			std::vector<float>().swap(rawLocalMedianEdge);
			// spread reported in units of the global sigma, so a uniform-scale scene reads ~1
			FloatArr sigmaRatios(0, (FloatArr::IDX)nVerts);
			const float invSigma(1.f/sigma);
			float ratioMin(FLT_MAX), ratioMax(0.f);
			size_t nClampedLow(0), nClampedHigh(0);
			for (int64_t i=0; i<nVerts; ++i) {
				const float sigmaV(sigmaVert[(size_t)i]);
				if (sigmaV <= sigmaVertMin)
					++nClampedLow;
				else if (sigmaV >= sigmaVertMax)
					++nClampedHigh;
				const float ratio(sigmaV*invSigma);
				if (ratioMin > ratio)
					ratioMin = ratio;
				if (ratioMax < ratio)
					ratioMax = ratio;
				sigmaRatios.Insert(ratio);
			}
			DEBUG_EXTRA("Adaptive sigma: %lld vertices, sigma_v/sigma min %.3f, median %.3f, max %.3f, clamped low %.2f%%, high %.2f%% (%s)",
				(long long)nVerts, ratioMin, sigmaRatios.GetMedian(), ratioMax,
				100.f*(float)nClampedLow/(float)nVerts, 100.f*(float)nClampedHigh/(float)nVerts, TD_TIMER_GET_FMT().c_str());
		}

		// compute the weights for each edge
		{
		TD_TIMER_STARTD();
		Util::Progress progress(_T("Points weighted"), delaunay.number_of_vertices());
		#ifdef DELAUNAY_USE_OPENMP
		#pragma omp parallel
		{
		std::vector<facet_t> facets;
		facets.reserve(kFacetsReserve);
		walk_stats_t stats{};
		#pragma omp for schedule(dynamic)
		for (int64_t i=0; i<nVerts; ++i) {
			const vertex_handle_t vi(vertexHandles[(size_t)i]);
		#else
		std::vector<facet_t> facets;
		facets.reserve(kFacetsReserve);
		walk_stats_t stats{};
		for (int64_t i=0; i<nVerts; ++i) {
			const vertex_handle_t vi(vertexHandles[(size_t)i]);
		#endif
			vert_info_t& vert(vi->info());
			#ifdef DELAUNAY_WEAKSURF
			if (bUseFreeSpaceSupport)
				vert.AllocateInfo();
			#endif
			const point_t& p(vi->point());
			const Point3 pt(CGAL2MVS<REAL>(p));
			// the point's own uncertainty, scaling the soft-visibility fall-off and the
			// end-cell offset below; both reduce to the global sigma when the arm is off
			const float sigmaV(bAdaptiveSigma ? sigmaVert[(size_t)i] : sigma);
			const float inv2SigmaSqV(bAdaptiveSigma ? 0.5f/(sigmaV*sigmaV) : inv2SigmaSq);
			FOREACH(v, vert.views) {
				const typename vert_info_t::view_t view(vert.views[v]);
				const uint32_t imageID(view.idxView);
				const edge_cap_t alpha_vis(view.weight);
				const Image& imageData = images[imageID];
				ASSERT(imageData.IsValid());
				const Camera& camera = imageData.camera;
				const camera_cell_t& camCell = camCells[imageID];
				// compute the ray used to find point intersection
				const Point3 camC(rescale.ToWorking(camera.C));
				const Point3 vecCamPoint(pt-camC);
				const REAL invLenCamPoint(REAL(1)/norm(vecCamPoint));
				intersection_t inter(pt, Point3(vecCamPoint*invLenCamPoint));
				// find faces intersected by the camera-point segment
				const segment_t segCamPoint(MVS2CGAL(camC), p);
				if (!intersect(delaunay, segCamPoint, camCell.facets, facets, inter, stats)) {
					++stats.nCamRayDropped;
					continue;
				}
				do {
					// assign score, weighted by the distance from the point to the intersection
					const edge_cap_t w(alpha_vis*(1.f-EXP(-SQUARE((float)inter.dist)*inv2SigmaSqV)));
					edge_cap_t& f(graph.EdgeCapacity(inter.facet.first->info(), inter.facet.second));
					#ifdef DELAUNAY_USE_OPENMP
					#pragma omp atomic
					#endif
					f += w;
				} while (intersect(delaunay, segCamPoint, facets, facets, inter, stats));
				const bool bCamWalkOK(facets.empty() && inter.type == intersection_t::VERTEX && inter.v1 == vi);
				if (!bCamWalkOK)
					++stats.nCamWalkAborted; // near-coplanar cells can end the walk off the vertex
				#ifdef DELAUNAY_WEAKSURF
				else if (bUseFreeSpaceSupport) {
					ASSERT(vert.viewsInfo[v].cell2Cam == NULL);
					vert.viewsInfo[v].cell2Cam = inter.facet.first;
				}
				#endif
				// find faces intersected by the endpoint-point segment
				inter.dist = FLT_MAX; inter.bigger = false;
				const Point3 endPoint(pt+vecCamPoint*(invLenCamPoint*sigmaV));
				const segment_t segEndPoint(MVS2CGAL(endPoint), p);
				const cell_handle_t endCell(delaunay.locate(segEndPoint.source(), vi->cell()));
				ASSERT(endCell != cell_handle_t());
				fetchCellFacets<CGAL::NEGATIVE>(delaunay, hullFacets, endCell, imageData, rescale, facets);
				edge_cap_t& t(graph.SinkCapacity(endCell->info()));
				#ifdef DELAUNAY_USE_OPENMP
				#pragma omp atomic
				#endif
				t += alpha_vis;
				while (intersect(delaunay, segEndPoint, facets, facets, inter, stats)) {
					// assign score, weighted by the distance from the point to the intersection
					const facet_t& mf(delaunay.mirror_facet(inter.facet));
					const edge_cap_t w(alpha_vis*(1.f-EXP(-SQUARE((float)inter.dist)*inv2SigmaSqV)));
					edge_cap_t& f(graph.EdgeCapacity(mf.first->info(), mf.second));
					#ifdef DELAUNAY_USE_OPENMP
					#pragma omp atomic
					#endif
					f += w;
				}
				const bool bEndWalkOK(facets.empty() && inter.type == intersection_t::VERTEX && inter.v1 == vi);
				if (!bEndWalkOK)
					++stats.nEndWalkAborted;
				#ifdef DELAUNAY_WEAKSURF
				else if (bUseFreeSpaceSupport) {
					ASSERT(vert.viewsInfo[v].cell2End == NULL);
					vert.viewsInfo[v].cell2End = inter.facet.first;
				}
				#endif
			}
			++progress;
		}
		stats.AccumulateInto(walkStats);
		#ifdef DELAUNAY_USE_OPENMP
		} // omp parallel
		#endif
		progress.close();
		DEBUG_ULTIMATE("\tweighting completed in %s", TD_TIMER_GET_FMT().c_str());
		}
		camCells.clear();

		#ifdef DELAUNAY_WEAKSURF
		// enforce t-edges for each point-camera pair with free-space support weights
		if (bUseFreeSpaceSupport) {
		TD_TIMER_STARTD();
		#ifdef DELAUNAY_USE_OPENMP
		#pragma omp parallel
		{
		std::vector<facet_t> facets;
		facets.reserve(kFacetsReserve);
		#pragma omp for schedule(dynamic)
		for (int64_t i=0; i<nVerts; ++i) {
			const vertex_handle_t vi(vertexHandles[(size_t)i]);
		#else
		std::vector<facet_t> facets;
		facets.reserve(kFacetsReserve);
		for (int64_t i=0; i<nVerts; ++i) {
			const vertex_handle_t vi(vertexHandles[(size_t)i]);
		#endif
			const vert_info_t& vert(vi->info());
			const point_t& p(vi->point());
			const Point3f pt(CGAL2MVS<float>(p));
			// same per-point uncertainty as the weighting loop, here sizing both search windows
			const float sigmaV(bAdaptiveSigma ? sigmaVert[(size_t)i] : sigma);
			FOREACH(v, vert.views) {
				const uint32_t imageID(vert.views[(vert_info_t::view_vec_t::IDX)v]);
				const Image& imageData = images[imageID];
				ASSERT(imageData.IsValid());
				const Camera& camera = imageData.camera;
				// compute the ray used to find point intersection
				const Point3f vecCamPoint(pt-Cast<float>(rescale.ToWorking(camera.C)));
				const float invLenCamPoint(1.f/norm(vecCamPoint));
				// find faces intersected by the point-camera segment and keep the max free-space support score
				const Point3f bgnPoint(pt-vecCamPoint*(invLenCamPoint*sigmaV*kf));
				const segment_t segPointBgn(p, MVS2CGAL(bgnPoint));
				intersection_t inter;
				if (!intersectFace(delaunay, segPointBgn, vi, vert.viewsInfo[v].cell2Cam, facets, inter))
					continue;
				edge_cap_t beta(0);
				do {
					const edge_cap_t fs(freeSpaceSupport(delaunay, graph, inter.facet.first));
					if (beta < fs)
						beta = fs;
				} while (intersectFace(delaunay, segPointBgn, facets, facets, inter));
				// find faces intersected by the point-endpoint segment
				const Point3f endPoint(pt+vecCamPoint*(invLenCamPoint*sigmaV*kb));
				const segment_t segPointEnd(p, MVS2CGAL(endPoint));
				if (!intersectFace(delaunay, segPointEnd, vi, vert.viewsInfo[v].cell2End, facets, inter))
					continue;
				edge_cap_t gammaMin(FLT_MAX), gammaMax(0);
				do {
					const edge_cap_t fs(freeSpaceSupport(delaunay, graph, inter.facet.first));
					if (gammaMin > fs)
						gammaMin = fs;
					if (gammaMax < fs)
						gammaMax = fs;
				} while (intersectFace(delaunay, segPointEnd, facets, facets, inter));
				const edge_cap_t gamma((gammaMin+gammaMax)*0.5f);
				// if the point can be considered an interface point,
				// enforce the t-edge weight of the end cell
				const edge_cap_t epsAbs(beta-gamma);
				const edge_cap_t epsRel(gamma/beta);
				if (epsRel < kRel && epsAbs > kAbs && gamma < kOutl) {
					// multiplied once per firing (vertex, view) pair; a zero t stays zero by
					// design - enforcing on cells no visibility vote ever reached collapses
					// thin structures, so the no-op is protective, not a defect
					edge_cap_t& t(graph.SinkCapacity(inter.ncell->info()));
					#ifdef DELAUNAY_USE_OPENMP
					#pragma omp atomic
					#endif
					t *= epsAbs;
				}
			}
		}
		#ifdef DELAUNAY_USE_OPENMP
		} // omp parallel
		#endif
		DEBUG_ULTIMATE("\tt-edge reinforcement completed in %s", TD_TIMER_GET_FMT().c_str());
		}
		#endif

		if (walkStats.nBadEnd)
			DEBUG_EXTRA("warning: %llu ray-walks ended badly (%.4f%% of %llu steps), %llu rays dropped, %llu walks aborted (M=%g L=%g)",
				(unsigned long long)walkStats.nBadEnd, 100.0*(double)walkStats.nBadEnd/(double)MAXF(walkStats.nSteps, uint64_t(1)),
				(unsigned long long)walkStats.nSteps, (unsigned long long)walkStats.nCamRayDropped,
				(unsigned long long)(walkStats.nCamWalkAborted+walkStats.nEndWalkAborted),
				sceneMagnitude, sigma/kSigma);
		DEBUG_EXTRA("Delaunay tetrahedras weighting completed: %u cells, %u faces (%s)", delaunay.number_of_cells(), delaunay.number_of_cells()*2, TD_TIMER_GET_FMT().c_str());
	}

	// run graph-cut and extract the mesh
	{
		TD_TIMER_STARTD();

		// finalize the graph: clamp the sink capacities, add the facet quality term to the visibility
		// weights (circumcenter once per finite cell) and link the cells across every facet in parallel
		{
			TD_TIMER_STARTD();
			FinalizeAndLinkGraphParallel(delaunay, graph, kQual);
			DEBUG_ULTIMATE("\tgraph finalize + link completed in %s", TD_TIMER_GET_FMT().c_str());
		}
		// find graph-cut solution
		float maxflow(0);
		{
			TD_TIMER_STARTD();
			maxflow = graph.ComputeMaxFlow();
			DEBUG_ULTIMATE("\tmax-flow completed in %s", TD_TIMER_GET_FMT().c_str());
		}
		// keep only the side of each cell and release the solver: it is the memory peak of the
		// reconstruction and the surface extraction needs only the sides
		const size_t numCells(delaunay.number_of_cells());
		std::vector<uint8_t> srcSide(numCells);
		for (size_t id=0; id<numCells; ++id)
			srcSide[id] = graph.IsNodeOnSrcSide((cell_size_t)id) ? 1u : 0u;
		graph.Release();
		// extract surface formed by the facets between inside/outside cells using the flat vertex index map
		const size_t nEstimatedNumVerts(delaunay.number_of_vertices());
		std::vector<Mesh::VIndex> vertMap(numAllVertices, NO_ID);
		mesh.vertices.Reserve((Mesh::VIndex)nEstimatedNumVerts);
		mesh.faces.Reserve((Mesh::FIndex)nEstimatedNumVerts*2);
		for (delaunay_t::All_cells_iterator ci=delaunay.all_cells_begin(), ce=delaunay.all_cells_end(); ci!=ce; ++ci) {
			const cell_size_t ciID(ci->info());
			for (int i=0; i<4; ++i) {
				if (delaunay.is_infinite(ci, i)) continue;
				const cell_handle_t cj(ci->neighbor(i));
				const cell_size_t cjID(cj->info());
				if (ciID < cjID) continue;
				const uint8_t ciType(srcSide[ciID]);
				if (ciType == srcSide[cjID]) continue;
				Mesh::Face& face = mesh.faces.AddEmpty();
				const triangle_vhandles_t tri(getTriangle(ci, i));
				for (int v=0; v<3; ++v) {
					const vertex_handle_t vh(tri.verts[v]);
					ASSERT(vh->point() == delaunay.triangle(ci,i)[v]);
					Mesh::VIndex& outIdx = vertMap[vh->info().idx];
					if (outIdx == NO_ID) {
						outIdx = (Mesh::VIndex)mesh.vertices.GetSize();
						mesh.vertices.Insert(CGAL2MVS<Mesh::Vertex::Type>(rescale.ToWorld(vh->point())));
					}
					ASSERT(outIdx < mesh.vertices.GetSize());
					face[v] = outIdx;
				}
				// correct face orientation
				if (!ciType)
					std::swap(face[0], face[2]);
			}
		}
		delaunay.clear();

		DEBUG_EXTRA("Delaunay tetrahedras graph-cut completed (%g flow): %u vertices, %u faces (%s)", maxflow, mesh.vertices.GetSize(), mesh.faces.GetSize(), TD_TIMER_GET_FMT().c_str());
	}

	// fix non-manifold vertices and edges;
	// a single pass is exhaustive: each vertex is split into one duplicate per incident
	// connected component of faces (itself manifold by construction), and splitting never
	// alters the incident-face set of any other vertex, so no vertex needs to be revisited.
	// The cut can legitimately extract nothing, when no facet has its two cells on opposite
	// sides, and FixNonManifold requires a mesh to work on, so skip it when there is none
	if (!mesh.vertices.empty() && !mesh.faces.empty())
		mesh.FixNonManifold();
	return true;
}
/*----------------------------------------------------------------*/


namespace {
// mesh renderer used by RemoveUnseenMeshFaces(): a z-buffer plus the face owning each pixel
typedef TImage<cuint32_t> UnseenFaceMap;
struct UnseenRasterMesh : TRasterMesh<UnseenRasterMesh> {
	typedef TRasterMesh<UnseenRasterMesh> Base;
	UnseenFaceMap& faceMap;
	Mesh::FIndex idxFace;
	UnseenRasterMesh(const Mesh::VertexArr& _vertices, const Camera& _camera, DepthMap& _depthMap, UnseenFaceMap& _faceMap)
		: Base(_vertices, _camera, _depthMap), faceMap(_faceMap) {}
	// accept any vertex in front of the camera and let RasterizeTriangleBary clip the triangle to
	// the image; the inherited TRasterMeshBase::ProjectVertex additionally requires every vertex
	// inside a hardcoded 3px border, which would drop the whole face -- and so report it unseen --
	// the moment it touches the image edge
	inline bool ProjectVertex(const Point3f& pt, int v, Triangle& t) {
		t.ptc[v] = camera.TransformPointW2C(Cast<REAL>(pt));
		if (t.ptc[v].z <= 0)
			return false;
		t.pti[v] = camera.TransformPointC2I(t.ptc[v]);
		return true;
	}
	inline void Clear() {
		Base::Clear();
		faceMap.memset((uint8_t)NO_ID);
	}
	void Raster(const ImageRef& pt, const Triangle& t, const Point3f& bary) {
		const Point3f pbary(PerspectiveCorrectBarycentricCoordinates(t, bary));
		const Depth z(ComputeDepth(t, pbary));
		ASSERT(z > Depth(0));
		Depth& depth = depthMap(pt);
		if (depth == 0 || depth > z) {
			depth = z;
			faceMap(pt) = idxFace;
		}
	}
};
} // unnamed namespace

// remove the mesh faces no image sees:
// the mesh is rendered with a z-buffer into every valid image of the scene and a face survives
// only if at least nMinViews images see it. An image sees a face when at least one pixel of its
// rasterization survives the depth test, or -- the sub-pixel case, a face smaller than a pixel
// never wins a pixel of its own -- when its centroid projects inside the image in front of the
// camera at a depth no deeper than the z-buffer there by more than kUnseenDepthTol (an empty
// z-buffer pixel means nothing stands in front of it).
// This deletes the surface the graph-cut invents in the volume no camera ever observed
// (undersides, vehicle interiors, pockets between wheels): correct as an interpolation, but with
// no observation behind it, so it only costs precision.
// Only the cameras are used, no image pixels are read; the views are rendered one at a time, so
// a single z-buffer pair per thread is alive at once
unsigned Scene::RemoveUnseenMeshFaces(unsigned nMinViews, unsigned nResolutionLevel, unsigned nMinResolution)
{
	ASSERT(nMinViews > 0);
	ASSERT(!mesh.vertices.IsEmpty() && !mesh.faces.IsEmpty());
	ASSERT(!images.IsEmpty() && !platforms.IsEmpty() && !HasSphericalImages());
	TD_TIMER_START();
	// relative depth tolerance of the centroid visibility probe
	constexpr float kUnseenDepthTol = 0.01f;
	const Mesh::FIndex numFaces(mesh.faces.GetSize());
	// how many images see each face
	CLISTDEF0IDX(uint32_t,Mesh::FIndex) faceViews(numFaces);
	faceViews.Memset(0);
	// face centroids, the sub-pixel visibility probes
	Mesh::VertexArr centroids(numFaces);
	FOREACH(idxFace, mesh.faces) {
		const Mesh::Face& face = mesh.faces[idxFace];
		centroids[idxFace] = (mesh.vertices[face[0]]+mesh.vertices[face[1]]+mesh.vertices[face[2]])/3.f;
	}
	#ifdef DELAUNAY_USE_OPENMP
	#pragma omp parallel for schedule(dynamic)
	for (int64_t i=0; i<(int64_t)images.GetSize(); ++i) {
		const IIndex idxImage((IIndex)i);
	#else
	FOREACH(idxImage, images) {
	#endif
		const Image& imageData = images[idxImage];
		if (!imageData.IsValid())
			continue;
		ASSERT(imageData.HasResolution());
		// working resolution and the camera matching it, both derived from the stored image size
		unsigned level(nResolutionLevel);
		const unsigned imageSize(Image8U::computeMaxResolution(imageData.width, imageData.height, level, nMinResolution));
		const cv::Size size(imageData.GetSize(imageSize));
		const Camera camera(imageData.GetCamera(platforms, size));
		// render the mesh into this view
		DepthMap depthMap(size);
		UnseenFaceMap faceMap(size);
		UnseenRasterMesh rasterizer(mesh.vertices, camera, depthMap, faceMap);
		UnseenRasterMesh::Triangle triangle;
		UnseenRasterMesh::TriangleRasterizer triangleRasterizer(triangle, rasterizer);
		rasterizer.Clear();
		FOREACH(idxFace, mesh.faces) {
			rasterizer.idxFace = idxFace;
			rasterizer.Project(mesh.faces[idxFace], triangleRasterizer);
		}
		// the faces this view sees: the ones owning at least one pixel...
		CLISTDEF0IDX(uint8_t,Mesh::FIndex) seen(numFaces);
		seen.Memset(0);
		const cuint32_t* pFaceMap(faceMap.getData());
		for (int p=0, np=faceMap.area(); p<np; ++p) {
			const uint32_t idxFace(pFaceMap[p]);
			if (idxFace != NO_ID)
				seen[idxFace] = 1;
		}
		// ...plus the ones whose centroid is not occluded
		FOREACH(idxFace, mesh.faces) {
			if (seen[idxFace])
				continue;
			const Point3 X(camera.TransformPointW2C(Cast<REAL>(centroids[idxFace])));
			if (X.z <= 0)
				continue;
			const ImageRef x(ROUND2INT(camera.TransformPointC2I(X)));
			if (!depthMap.isInside(x))
				continue;
			const Depth depth(depthMap(x));
			if (depth == 0 || (Depth)X.z <= depth*(1.f+kUnseenDepthTol))
				seen[idxFace] = 1;
		}
		FOREACH(idxFace, mesh.faces) {
			if (!seen[idxFace])
				continue;
			uint32_t& numViews(faceViews[idxFace]);
			#ifdef DELAUNAY_USE_OPENMP
			#pragma omp atomic
			#endif
			++numViews;
		}
	}
	// remove the faces too few views see, and the vertices they orphan
	Mesh::FaceIdxArr facesRemove(0, numFaces);
	FOREACH(idxFace, mesh.faces)
		if (faceViews[idxFace] < nMinViews)
			facesRemove.Insert(idxFace);
	const Mesh::FIndex numRemoved(facesRemove.GetSize());
	if (numRemoved > 0) {
		mesh.RemoveFaces(facesRemove);
		mesh.RemoveUnreferencedVertices();
	}
	DEBUG_EXTRA("Mesh unseen faces removed: %u of %u faces (%u views min) (%s)", numRemoved, numFaces, nMinViews, TD_TIMER_GET_FMT().c_str());
	return numRemoved;
} // RemoveUnseenMeshFaces
/*----------------------------------------------------------------*/

#pragma pop_macro("VERBOSE")
