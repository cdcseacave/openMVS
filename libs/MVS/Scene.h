/*
* Scene.h
*
* Copyright (c) 2014-2022 SEACAVE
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

#ifndef _MVS_SCENE_H_
#define _MVS_SCENE_H_


// I N C L U D E S /////////////////////////////////////////////////

#include "SceneDensify.h"
#include "Mesh.h"


// D E F I N E S ///////////////////////////////////////////////////


// S T R U C T S ///////////////////////////////////////////////////

namespace MVS {

// Forward declarations
struct MVS_API DenseDepthMapData;

class MVS_API Scene
{
public:
	PlatformArr platforms; // camera platforms, each containing the mounted cameras and all known poses
	ImageArr images; // images, each referencing a platform's camera pose
	PointCloud pointcloud; // point-cloud (sparse or dense), each containing the point position and the views seeing it
	Mesh mesh; // mesh, represented as vertices and triangles, constructed from the input point-cloud
	OBB3f obb; // region-of-interest represented as oriented bounding box containing the entire scene (optional)
	Matrix4x4 transform; // transformation used to convert from absolute to relative coordinate system (optional)

	// number of valid images. Filled by LoadInterface/Load; a scene built by hand (a test, the
	// Python bindings, the Viewer) must set it itself, since nothing else counts the images.
	// SelectNeighborViews clamps its required-neighbor count with nCalibratedImages-1, so the 0 a
	// hand-built scene starts from wraps that unsigned expression to UINT_MAX and leaves the
	// caller's nMinViews unclamped -- a stricter requirement every image then fails, reported as
	// "not enough images in view" rather than crashing
	unsigned nCalibratedImages;

	unsigned nMaxThreads; // maximum number of threads used to distribute the work load

public:
	inline Scene(unsigned _nMaxThreads=0)
		: obb(true), transform(Matrix4x4::IDENTITY), nCalibratedImages(0), nMaxThreads(Thread::getMaxThreads(_nMaxThreads)) {}

	void Release();
	bool IsValid() const;
	bool IsEmpty() const;
	bool ImagesHaveNeighbors() const;
	// the scene has equirectangular images (Image::IsSpherical)
	bool HasSphericalImages() const;
	// the stages that project through the pinhole camera only (the mesh reconstruction, refinement and
	// texturing, the neighbor views from a mesh) refuse a scene with spherical images: false, with an
	// error naming the stage and the cube-map export, if the scene has any
	bool CheckPinholeOnly(LPCTSTR stage) const;
	// how a scene with spherical images reaches those stages, for their error and the Viewer notice
	static constexpr LPCTSTR PINHOLE_ONLY_HINT = _T("convert the panoramas to cube-map faces (an OpenMVS SfM scene is exported so with CreateStructure --spherical-export cubemap) to run the mesh pipeline");
	bool IsBounded() const { return obb.IsValid(); }
	bool HasTransform() const { return transform != Matrix4x4::IDENTITY; }

	bool LoadInterface(const String& fileName);
	bool SaveInterface(const String& fileName, int version=-1) const;

	bool LoadROI(const String& fileName);
	bool LoadDMAP(const String& fileName);
	bool LoadViewNeighbors(const String& fileName);
	bool SaveViewNeighbors(const String& fileName) const;
	bool Import(const String& fileName);

	enum SCENE_TYPE {
		SCENE_NA = 0,
		SCENE_INTERFACE = 1,
		SCENE_MVS = 2,
		SCENE_IMPORT = 3,
	};
	SCENE_TYPE Load(const String& fileName, bool bImport=false);
	bool Save(const String& fileName, ARCHIVE_TYPE type=ARCHIVE_DEFAULT) const;
	// write the image files of the Brown cameras undistorted, as every consumer sees them, into the
	// given folder (with the given extension) and make those cameras pinhole cameras of the new files;
	// a mask file beside an image follows it; false if a posed image can not be undistorted
	bool UndistortImages(const String& folder, const String& extension);

	bool EstimatePointCloudNormals(bool bRefine=true);
	bool EstimateSparseSurface(unsigned kNeighbors=16, float sizeScale=0.9f, float normalAngleMax=D2R(0.f));
	bool EstimateNeighborViewsPointCloud(unsigned maxResolution=16);
	void SampleMeshWithVisibility(REAL sampling=0, unsigned maxResolution=320);
	bool ExportMeshToDepthMaps(const String& baseName);

	bool SelectNeighborViews(uint32_t ID, IndexArr& points, unsigned nMinViews=3, unsigned nMinPointViews=2, float fOptimAngle=D2R(12.f), float fWeightPointInsideROI=0.7f);
	void SelectNeighborViews(unsigned nMinViews=3, unsigned nMinPointViews=2, float fOptimAngle=D2R(12.f), float fWeightPointInsideROI=0.7f);
	static bool FilterNeighborViews(ViewScoreArr& neighbors, float fMinArea=0.1f, float fMinScale=0.2f, float fMaxScale=2.4f, float fMinAngle=D2R(3.f), float fMaxAngle=D2R(45.f), unsigned nMaxViews=12);

	bool ExportCamerasMLP(const String& fileName, const String& fileNameScene) const;
	static bool ExportLinesPLY(const String& fileName, const CLISTDEF0IDX(Line3f,uint32_t)& lines, const Pixel8U* colors=NULL, bool bBinary=true);

	// Sub-scene split and save
	struct ImagesChunk {
		std::unordered_set<IIndex> images;
		AABB3f aabb;
	};
	typedef cList<ImagesChunk,const ImagesChunk&,2,16,uint32_t> ImagesChunkArr;
	static float PredictSubsceneMemory(double numDepths, double numPoints);
	float Split(ImagesChunkArr& chunks, float maxMemory, int depthMapStep=8) const;
	bool ExportChunks(const ImagesChunkArr& chunks, const String& path, ARCHIVE_TYPE type=ARCHIVE_DEFAULT) const;

	// Transform scene
	bool Center(const Point3* pCenter=NULL);
	bool Scale(const REAL* pScale=NULL);
	bool ScaleImages(unsigned nMaxResolution, REAL scale, const String& folderName);
	Matrix4x4 ComputeNormalizationTransform(bool bScale = false) const;
	void Transform(const Matrix3x3& rotation, const Point3& translation, REAL scale);
	void Transform(const Matrix3x4& transform);
	bool AlignTo(const Scene&);
	REAL ComputeLeveledVolume(float planeThreshold=0, float sampleMesh=-100000, unsigned upAxis=2, bool verbose=true);
	void AddNoiseCameraPoses(float epsPosition, float epsRotation);
	Scene SubScene(const IIndexArr& idxImages) const;
	Scene& CropToROI(const OBB3f&, unsigned minNumPoints=3);
	bool EstimateROI(float scaleROI=1.1f, int upAxis=-1);
	bool EstimateGravityDirection(Point3f& up) const;
	FloatArr ROIPointWeights(const UnsignedArr& indices, float& medianNeighborDistance) const;
	float ComputeDistanceCameras2Scene(float depthPercentile=0.1f, bool bForceRecompute=false, bool bUseROI=true);

	// Tower scene
	bool ComputeCenterLine(Line3f &camCenterLine, const Point3f* up=NULL) const;
	bool ComputeTowerCylinder(Point2f& centerPoint, float& fRadius, float& fROIRadius, float& zMin, float& zMax, float& minCamZ, const int towerMode);
	void InitTowerScene(const int towerMode);
	size_t DrawCircle(PointCloud& pc,PointCloud::PointArr& outCircle, const Point3f& circleCenter, const float circleRadius, const unsigned nTargetPoints, const float fStartAngle, const float fAngleBetweenPoints);
	PointCloud BuildTowerMesh(const PointCloud& origPointCloud, const Point2f& centerPoint, const float fRadius, const float fROIRadius, const float zMin, const float zMax, const float minCamZ, bool bFixRadius = false);

	// Dense reconstruction
	bool DenseReconstruction(int nFusionMode=0, bool bCrop2ROI=true, float fBorderROI=0, float fSampleMeshNeighbors=0);
	bool ComputeDepthMaps(DenseDepthMapData& data);
	void DenseReconstructionEstimate(void*);
	void DenseReconstructionFilter(void*);
	void PointCloudFilter(int thRemove=-1);

	// Mesh reconstruction
	// hard-constraint capacity of the cells containing a camera; not exposed by the apps
	static constexpr float kInfCapacity = (float)(INT_MAX/8);
	// every knob of ReconstructMesh; the defaults are the recommended configuration, each
	// boolean opt-out restoring the corresponding legacy behavior.
	// The defaults are set by the constructor instead of member initializers, so that the
	// defaulted parameter of ReconstructMesh below can default-construct this type while the
	// enclosing class is still incomplete (GCC and Clang reject the member-initializer form)
	struct ReconstructMeshParams {
		// minimum distance in pixels between the projections of two points for both to be
		// inserted as vertices; 0 inserts every point, merging none
		float distInsert;
		// reconstruct weakly-represented surfaces by enforcing the t-edge of the end cell of
		// every point whose free-space support marks it an interface point (kb..kOutl below)
		bool bUseFreeSpaceSupport;
		// triangulate only the points inside the scene ROI
		bool bUseOnlyROI;
		// multiplier on the global sigma, the surface thickness the visibility votes resolve
		float kSigma;
		// multiplier on the quality weight each cut facet adds to its arc capacity
		float kQual;
		// free-space-support search windows, in units of the point's sigma: kf towards the
		// camera, where the support beta is the maximum crossed, and kb past the point, where
		// the support gamma is the mean of the extremes crossed
		float kb;
		float kf;
		// a point is an interface point, and its end cell has its t-edge multiplied by
		// beta-gamma, when gamma/beta < kRel and beta-gamma > kAbs and gamma < kOutl
		float kRel; // max 0.3
		float kAbs; // min 500
		float kOutl; // max 700
		// hard-constraint source capacity of the cells holding a camera, which the cut must
		// leave outside the surface
		float kInf;
		// per-vertex sigma in the three roles where sigma stands for the point's own positional
		// uncertainty (soft-visibility exponent, end-cell offset, free-space-support windows):
		// sigma_v = kSigma * median incident finite-Delaunay-edge length of the vertex, clamped
		// to [0.25, 4] x the global sigma, so a locally denser sample gets a tighter uncertainty;
		// false = the single global sigma everywhere, the legacy behavior
		bool bAdaptiveSigma;
		// rescale the triangulation by a power of two so the median Delaunay edge lands near 1,
		// where the ray-walk orientation predicate is calibrated: that predicate tests an
		// unnormalized determinant growing as the cube of the edge length against a fixed
		// absolute epsilon, so a scene whose median edge sits far below one unit collapses to
		// COPLANAR at every walk step. The factor multiplies exactly in IEEE arithmetic and the
		// kernel's exact predicates are scale-invariant, so the triangulation is scaled in place
		// and the inverse applied at extraction; scenes whose median edge already falls inside
		// [2^-10, 2^10] are left untouched. This repairs the predicate only - geometry already
		// quantized away by the float storage of PointCloud::Point needs a load-time fix instead
		bool bCanonicalRescale;
		inline ReconstructMeshParams()
			: distInsert(2.f), bUseFreeSpaceSupport(true), bUseOnlyROI(false),
			  kSigma(1.f), kQual(1.f), kb(4.f), kf(3.f), kRel(0.1f), kAbs(1000.f), kOutl(400.f), kInf(kInfCapacity),
			  bAdaptiveSigma(true), bCanonicalRescale(true) {}
	};
	bool ReconstructMesh(const ReconstructMeshParams& params=ReconstructMeshParams());

	// Remove the mesh faces no image sees, and the vertices they orphan; returns the number of
	// faces removed. A face survives only if at least nMinViews images see it, where an image
	// sees a face when a pixel of its rasterization survives the z-buffer depth test or, the
	// sub-pixel case, when its centroid projects unoccluded into that image. The mesh is
	// rendered at the resolution nResolutionLevel/nMinResolution select; only the cameras are
	// used, no image pixels are read; pinhole cameras only (CheckPinholeOnly)
	unsigned RemoveUnseenMeshFaces(unsigned nMinViews=1, unsigned nResolutionLevel=0, unsigned nMinResolution=640);

	// Mesh refinement: fThPlanarVertex > 0 removes the vertices of planar patches as the
	// refinement proceeds (CPU only), bUseCeres minimizes the exact energy with Ceres instead of
	// the bold-driver stepper (CPU only, opt-in: slower and no better, kept as the reference arm)
	bool RefineMesh(unsigned nResolutionLevel, unsigned nMinResolution, unsigned nMaxViews, float fDecimateMesh, unsigned nCloseHoles, unsigned nEnsureEdgeSize,
		unsigned nMaxFaceArea, unsigned nScales, float fScaleStep, unsigned nAlternatePair, float fRegularityWeight, float fRatioRigidityElasticity,
		float fThPlanarVertex=0.f, bool bUseCeres=false);
	#ifdef _USE_CUDA
	// the CPU overload minus its CPU-only arms; fThPlanarVertex > 0 is refused at the entry
	bool RefineMeshCUDA(unsigned nResolutionLevel, unsigned nMinResolution, unsigned nMaxViews, float fDecimateMesh, unsigned nCloseHoles, unsigned nEnsureEdgeSize,
		unsigned nMaxFaceArea, unsigned nScales, float fScaleStep, unsigned nAlternatePair, float fRegularityWeight, float fRatioRigidityElasticity,
		float fThPlanarVertex=0.f);
	#endif
	// input/output of RefineMeshEnergyProbe below
	struct RefineEnergyProbe {
		// in
		float regularityWeight{0.f}; // w of the thin-plate term; 0 evaluates the photometric energy alone
		bool photometric{true}; // false scores no image pair, leaving the thin-plate energy alone
		uint32_t seed{0}; // seeds the random direction u
		FloatArr steps; // the offsets t at which to evaluate E(v + t u)
		// out
		double energy{0}; // E(v)
		double dirDerivative{0}; // <grad E(v), u>
		DoubleArr steppedEnergies; // E(v + t u), one per steps entry
	};
	// finite-difference consistency gate for the exact energy the Ceres arm (--use-ceres)
	// minimizes: initializes one refinement scale in energy mode, evaluates E and its exact
	// gradient at the current mesh, then E again at mesh + t*u for a seeded random unit direction
	// u. Test entry point only (see MVS::MeshRefineEnergyGradientTest); no option reaches it and
	// it leaves the mesh unchanged
	bool RefineMeshEnergyProbe(unsigned nResolutionLevel, unsigned nMinResolution, unsigned nMaxViews, RefineEnergyProbe& probe);

	// Mesh texturing
	bool TextureMesh(unsigned nResolutionLevel, unsigned nMinResolution, unsigned minCommonCameras=0, float fOutlierThreshold=0.f, float fRatioDataSmoothness=0.3f,
		bool bGlobalSeamLeveling=true, bool bLocalSeamLeveling=true, unsigned nTextureSizeMultiple=0, Pixel8U colEmpty=Pixel8U(255,127,39),
		float fSharpnessWeight=0.f, int ignoreMaskLabel=-1, int maxTextureSize=0, const IIndexArr& views=IIndexArr());
	bool ComputeVertexColors(unsigned nResolutionLevel, unsigned nMinResolution, unsigned minCommonCameras=0,
		float fOutlierThreshold=0.f, float fRatioDataSmoothness=0.3f, Pixel8U colEmpty=Pixel8U(255,127,39),
		int ignoreMaskLabel=-1, const IIndexArr& views=IIndexArr());

	// Reconstruction quality assessment
	struct Score {
		float completeness{0}; // fraction of image covered by mesh [0,1]
		float ssim{0};         // SSIM in covered region [0,1]
		float psnr{0};         // PSNR in dB (diagnostic)
		float score() const { return 100.f * completeness * ssim; }
	};
	struct ImageScore : Score {
		IIndex idxImage = NO_ID;
	};
	struct ReconstructionQuality : Score {
		CLISTDEFIDX(ImageScore, IIndex) imageScores;
	};
	ReconstructionQuality ComputeReconstructionQuality(unsigned nMaxResolution = 0) const;

	#ifdef _USE_BOOST
	// implement BOOST serialization
	template <class Archive>
	void serialize(Archive& ar, const unsigned int /*version*/) {
		ar & platforms;
		ar & images;
		ar & pointcloud;
		ar & mesh;
		ar & obb;
		ar & transform;
	}
	#endif
};
/*----------------------------------------------------------------*/

} // namespace MVS

#endif // _MVS_SCENE_H_
