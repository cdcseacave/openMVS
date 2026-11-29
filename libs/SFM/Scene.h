////////////////////////////////////////////////////////////////////
// Scene.h
//
// Copyright 2007 cDc@seacave
// Distributed under the Boost Software License, Version 1.0
// (See http://www.boost.org/LICENSE_1_0.txt)

#ifndef _SFM_SCENE_H_
#define _SFM_SCENE_H_


// I N C L U D E S /////////////////////////////////////////////////

#include "Camera.h"
#include "Image.h"
#include "ImagePair.h"
#include "Track.h"
#include "PairsMatcher.h"
#include "FeaturesExtractor.h"
#include "ViewGraphCalibrator.h"
#include "StarInitializer.h"
#include "Resection.h"
#include "SceneCluster.h"
#include "BundleAdjustment.h"
#include "GlobalAlignment.h"
#include "StarMerge.h"
#include "MatchDense.h"
#include "ViewGraphTriplets.h"
#include "PoseIO.h"


// D E F I N E S ///////////////////////////////////////////////////


// S T R U C T S ///////////////////////////////////////////////////

namespace SFM {

/**
 * @brief Configuration for importing images and initializing cameras
 */
struct SFM_API ImportConfig {
	float defaultFocalRatio = 1.2f;  // fallback focal = ratio * max(width,height)
	// camera model of every image: UNDEFINED reads it from the image metadata (an equirectangular
	// projection tag makes a spherical camera, anything else a pinhole), PINHOLE or SPHERICAL forces it
	// (an equirectangular panorama whose file carries no projection tag)
	CameraType cameraType = CameraType::UNDEFINED;
	float focalLength = 0.f;         // force focal length (in pixels) for specified images (0 = disabled)
	float k1 = 0.f;                  // force k1 distortion coefficient (0 = not used)
	float k2 = 0.f;                  // force k2 distortion coefficient (0 = not used)
	String imageIndicesStr;          // image indices to apply forced parameters (empty = all images)
	String importPosesFile;          // import camera poses from file (.csv or .json); empty = disabled
	PoseImportMode importPosesMode = PoseImportMode::NONE; // what to import from the poses file (see PoseImportMode)
	// camera-axes convention of a frames.json poses file (ignored for .csv);
	// AUTO imports the poses with the ARKit convention and defers the decision to
	// ResolveFramesConvention(), which can only resolve it once the pairs are matched
	FramesConvention framesConvention = FramesConvention::AUTO;
	ARCHIVE_TYPE archiveType = ARCHIVE_DEFAULT; // archive type for loading/saving scenes
};

/**
 * @brief Reconstruction configuration
 *
 * Holds the configuration of every stage of Scene::Reconstruct() (import, features, matching,
 * view graph, tracks, clustering, initialization, resection, alignment, bundle adjustment) and the
 * options that cut across them; each stage reads its own member.
 */
struct SFM_API ReconstructionConfig {
	// Import configuration
	ImportConfig importCfg;

	// Feature extraction configuration
	FeatureExtractionConfig featuresCfg;

	// dense matcher configuration
	DenseMatchConfig denseCfg;

	// Matching parameters (will be translated to MatchConfig)
	MatchConfig matchCfg;
	// only match the image pairs and filter their view graph (the triplet filter and the contradiction
	// cut below), then stop: the scene is left at PAIRS_FILTERED, the state a reconstruction that loads
	// it starts from without matching or filtering again
	bool matchImagesOnly{false};

	// The pairs CSV written right after pair matching, before any reconstruction step can drop
	// images or pairs (empty = no export)
	String exportPairsCSV;

	// Triplet-based view-graph disambiguation, applied right after that CSV is written, so it
	// still describes the whole matched graph and carries the score of every pair
	TripletFilterConfig tripletFilterCfg;
	// Then the contradiction cut (FilterPairsByContradiction), weighted by those scores: its rotation
	// stage removes every pair whose rotation is not the one the global rotation averaging of the pairs
	// gives, and its translation stage removes every pair whose baseline direction is more than this
	// many degrees from the camera centres the pairs place; 0 = no translation stage, the rotation
	// stage alone
	float maxPairDirectionResidual{45.f};
	// Repair instead of remove: a pair the cut removed comes back, with a relative pose refitted
	// at the averaged rotation, when its matches agree with that pose and the camera centres confirm
	// its baseline direction (FilterPairsByContradiction); part of the translation stage, so it does
	// not act when maxPairDirectionResidual is 0
	bool repairContradictedPairs{true};

	// View graph calibration parameters
	ViewGraphCalibratorConfig viewgraphCfg;

	// Tracks parameters
	float minPairWeight{1.22f}; // minimum composite weight for a pair to form tracks and to enter the contradiction cut's averaging (a pair must exceed it: 0 drops only the pairs without weight); 0.9, the value of the other two bars, is the more aggressive setting: it lets more pairs in, equal on perspective captures but with many images wrong on a panorama capture (docs/design/PairWeight.md)
	TrackConflictConfig trackConflictCfg; // how a component holding one image twice is settled
	float maxReprojError{4.f}; // Reprojection error for coarse triangulation and filtering
	float maxFineReprojError{2.f}; // Reprojection error for fine triangulation and filtering
	float minAngleThreshold{1.5f}; // Minimum triangulation angle (degrees) of the merged scene's and the final triangulations and filters; a block starts and grows at the 1.0 of StarInitConfig and ResectionConfig
	// constant: near and far depth threshold multipliers of the track filter, the resection's (one value
	// for the reconstruction's filtering and the resection's)
	static constexpr float multDepthNear = ResectionConfig::multDepthNear;
	static constexpr float multDepthFar = ResectionConfig::multDepthFar;

	// Clustering parameters
	ClusterConfig clusterCfg;

	// Initialization parameters
	StarInitConfig initCfg;

	// Resection parameters
	ResectionConfig resectionCfg;
	bool useGlobalSolver{false}; // use global solver instead of hierarchical solver

	// Star merge: one local reconstruction per image, merged by one solve, instead of the hierarchical solver
	StarMergeConfig starMergeCfg;

	// Global alignment parameters
	GlobalAlignmentConfig globalAlignmentCfg;

	// Bundle adjustment parameters
	enum IntrinsicFlags : unsigned {
		INTRINSIC_NONE = 0,
		INTRINSIC_FOCAL_LENGTH = 1 << 0,              // Refine fx, fy
		INTRINSIC_FOCAL_LENGTH_ASPECT_RATIO = 1 << 1, // Refine fx, fy while keeping aspect ratio constant
		INTRINSIC_PRINCIPAL_POINT = 1 << 2,           // Refine cx, cy
		INTRINSIC_RADIAL_DIST_12 = 1 << 3,            // Refine k1, k2
		INTRINSIC_TANGENTIAL_DIST = 1 << 4,           // Refine p1, p2
		INTRINSIC_RADIAL_DIST_456 = 1 << 5,           // Refine k4, k5, k6
		INTRINSIC_RADIAL_DIST_3 = 1 << 6,             // Refine k3
		INTRINSIC_MAIN = INTRINSIC_FOCAL_LENGTH | INTRINSIC_RADIAL_DIST_12,
		INTRINSIC_MAIN_EXTRA = INTRINSIC_MAIN | INTRINSIC_RADIAL_DIST_3 |
						INTRINSIC_PRINCIPAL_POINT | INTRINSIC_TANGENTIAL_DIST,
		INTRINSIC_ALL = INTRINSIC_MAIN_EXTRA | INTRINSIC_FOCAL_LENGTH_ASPECT_RATIO |
						INTRINSIC_RADIAL_DIST_456
	};
	unsigned baIntrinsicFlags{INTRINSIC_MAIN}; // which intrinsics to refine
	// Relative-pose constraints from the verified pairs, in degrees (0 disables them): how far the
	// bundle adjustment lets the model's relative rotation sit from what a pair measured, and its
	// baseline direction relativeTranslationSigmaFactor times as far. Copied onto every BAConfig the
	// reconstruction derives.
	float relativeRotationSigma{1.f};
	// constant: the baseline direction of a verified pair is the weaker of the two measurements the
	// pair makes, so the bundle adjustment lets it sit this many times as far from the model's as the
	// relative rotation (the baseline direction's sigma is this times relativeRotationSigma)
	static constexpr float relativeTranslationSigmaFactor = 2.f;
	BAConfig baConfig;  // detailed BA configuration

	float thAlignGPS{5.f}; // threshold for aligning to GPS (meters)
	bool extractColors{false}; // extract colors for reconstructed points
	bool estimatePoseUncertainty{false}; // record per-image pose uncertainty from the last global bundle adjustment

	// true when the pose import was configured with a mode that brings in extrinsics,
	// which selects the known-poses ("finetune") reconstruction path
	bool HasKnownPoses() const {
		return !importCfg.importPosesFile.empty() &&
			(importCfg.importPosesMode == PoseImportMode::POSES_INTRINSICS ||
			 importCfg.importPosesMode == PoseImportMode::POSES);
	}

	// The star initializer's and the resection's configuration of every stage that reconstructs with them:
	// initCfg and resectionCfg with what the reconstruction decides for them (the bundle adjustments derived
	// from baConfig and baIntrinsicFlags, the evidence angle, the pair weighting the scene was weighted with)
	StarInitConfig MakeStarInitConfig() const;
	ResectionConfig MakeResectionConfig() const;
};

// Translate ReconstructionConfig's intrinsic flags (baIntrinsicFlags) into the matching
// bundle-adjustment switches on the given BAConfig
SFM_API void SetBAIntrinsicFlags(BAConfig& baCfg, unsigned baIntrinsicFlags);

// Copy ReconstructionConfig's relative-pose sigma onto the given BAConfig, the baseline direction's
// following at ReconstructionConfig::relativeTranslationSigmaFactor times it, so that every bundle
// adjustment the reconstruction derives hears the verified pairs on the same terms
SFM_API void SetBAPairConstraints(BAConfig& baCfg, float relativeRotationSigma);

// Reconstruct a sub-scene on its own (a block of the hierarchical method, a STAR of the star merge): build its
// tracks, initialize it with the star initializer, register the rest of its images by resection and filter its
// tracks at the reconstruction's bars. initCfg and resectionCfg are config's (MakeStarInitConfig,
// MakeResectionConfig) with the caller's choices (the seed or reference views).
// Returns NULL, or what failed ("no tracks" or "star initialization failed"), the scene left as that step left it.
SFM_API const char* ReconstructSubScene(Scene& scene, const ReconstructionConfig& config,
	const StarInitConfig& initCfg, const ResectionConfig& resectionCfg);


// Scene contains all data for a Structure-from-Motion reconstruction:
// cameras, images, image pairs, and optionally a 3D point cloud
class SFM_API Scene
{
public:
	// Camera array (can be shared between images)
	CameraPtrArr cameras;

	// Image array
	ImageArr images;

	// Image pair array (relationships between images)
	ImagePairArr pairs;

	// The images the star initializer chooses its reference view among: the largest piece the triplet
	// filter's ceiling leaves (FilterPairsByTriplets), written by the view-graph filters with the
	// PAIRS_FILTERED state; empty, every image (the triplet filter off, or the filters not run yet)
	IIndexArr seedViews;

	// 3D point tracks (observations + triangulated positions)
	TrackArr tracks;

	// Optional per-track colors (aligned with tracks array)
	Pixel8UArr colors;

	// Optional per-image pose uncertainty estimated from the last global bundle adjustment
	// run during reconstruction (empty unless ReconstructionConfig::estimatePoseUncertainty);
	// kept consistent with the current world frame by Scene::Transform
	PoseUncertaintyArr poseUncertainty;

	// Camera poses as imported before refinement, keyed by image ID; used to re-align the
	// refined reconstruction back to the input frame (Scene::AlignToPriorPoses).
	// Transient: deliberately not serialized, but preserved by regular Scene copies and moves.
	std::unordered_map<IIndex, Pose3D> priorPoses;

	// Optional transformation used to convert from absolute to relative coordinate system
	Matrix4x4 transform;

	// Optional minimum oriented bounding box containing the scene Region of Interest (ROI)
	OBB3 obb;

	// Structure storing status related data
	struct Status {
		enum class STATE : uint8_t {
			EMPTY = 0,
			FEATURES_EXTRACTED = 1,
			MATCHED = 2,
			CALIBRATED = 4,
			GEO_ALIGN = 8,
			GLOBAL_DESCRIPTORS = 16,
			// the view-graph filters (the triplet filter, the contradiction cut and its repair) ran on the matched
			// pairs: the pairs, their repair marks and the seed views are the ones the reconstruction starts from,
			// and a scene loaded in this state is neither matched nor filtered again
			PAIRS_FILTERED = 32
		};
		Flags nState{STATE::EMPTY}; // current state (now type-safe with STATE enum)
		FeatureType nFeaturesType{FeatureType::NONE}; // type of features extracted (0=none,1=AKAZE,2=ORB,3=SIFT,4=SIFTGPU)
		uint32_t nCalibratedImages{0}; // number of calibrated images
		uint32_t nTracks{0}; // number of inlier tracks

		#ifdef _USE_BOOST
		// implement BOOST serialization
		template<class Archive>
		void serialize(Archive& ar, const unsigned int /*version*/) {
			ar & nState;
			ar & nFeaturesType;
			ar & nCalibratedImages;
			ar & nTracks;
		}
		#endif
	} status;

	unsigned nMaxThreads; // maximum number of threads used to distribute the work load (always >0, default = hardware concurrency)
	BS::light_thread_pool threadPool; // thread pool for parallel processing

public:
	Scene(unsigned _nMaxThreads=0);
	Scene(const Scene& scene);
	Scene(Scene&& scene) noexcept;
	~Scene() { Release(); }

	Scene& operator=(const Scene& scene);
	Scene& operator=(Scene&& scene) noexcept;

	// Release all resources
	void Release();

	// Check if scene is empty
	inline bool IsEmpty() const {
		return images.empty();
	}

	// Check if any images have GPS metadata
	bool HasImagesWithGPS(bool validOnly = true) const;

	// Find pair by image IDs
	ImagePair* FindPair(IIndex ID1, IIndex ID2) {
		ASSERT(ID1 < ID2);
		for (ImagePair& pair: pairs)
			if (pair.ID1 == ID1 && pair.ID2 == ID2)
				return &pair;
		return NULL;
	}
	const ImagePair* FindPair(IIndex ID1, IIndex ID2) const {
		ASSERT(ID1 < ID2);
		for (const ImagePair& pair: pairs)
			if (pair.ID1 == ID1 && pair.ID2 == ID2)
				return &pair;
		return NULL;
	}

	// Invalidate image pose and remove it from any tracks it is part of
	bool InvalidateImage(IIndex imgID);
	// Batch variant: invalidate several images with a single sweep over all tracks
	// (O(tracks) total instead of O(tracks) per image). Returns the number invalidated.
	unsigned InvalidateImages(const IIndexArr& imgIDs);

	// Rescan all images and refresh status.nCalibratedImages (which is otherwise delta-maintained);
	// returns the recomputed count
	uint32_t RecomputeCalibratedImages();

	// Save/Load scene to file
	// (the save file embeds a small header recording the archive/compression type,
	//  so Load is self-describing and does not need to be told the archive type)
	bool Save(const String& fileName, ARCHIVE_TYPE nArchiveType = ARCHIVE_DEFAULT) const;
	bool Load(const String& fileName);

	/**
	 * @brief Import images and initialize cameras from source
	 * @param source Either a folder path (will scan images) or a list of image paths separated by ';'
	 * @param config Import configuration
	 * @return true if images were successfully imported
	 */
	bool Import(const String& source, const ImportConfig& config);

	/**
	 * @brief Extract features from all images that don't have features yet
	 * @param config Feature extraction configuration
	 * @return true if feature extraction completed successfully
	 */
	bool ExtractFeatures(const FeatureExtractionConfig& config);

	/**
	 * @brief Match image pairs to find correspondences
	 * @param config Matching configuration
	 * @param denseCfg In-process dense matcher configuration
	 * @param vgConfig View-graph calibration configuration
	 * @return true if matching completed successfully
	 */
	bool MatchPairs(const MatchConfig& config, const DenseMatchConfig& denseCfg = DenseMatchConfig(), const ViewGraphCalibratorConfig& vgConfig = ViewGraphCalibratorConfig());

	/**
	 * @brief Describe every image with the in-process dense matcher and pool the result into
	 * each image's global retrieval descriptor (a no-op returning true if the scene is already
	 * marked GLOBAL_DESCRIPTORS). Sets the flag only once every image was successfully described.
	 * @param matcher an already-loaded dense matcher (RoMa2Onnx or FlexGlueMatcher)
	 * @return true if every image now carries a global descriptor
	 */
	bool ComputeGlobalDescriptors(DenseMatcher& matcher);

	/**
	 * @brief Run a full reconstruction from a folder or semicolon-separated list
	 * @param source Either a folder path (will scan images) or a list of image paths separated by ';'
	 * @param config Reconstruction configuration
	 * @return true if reconstruction completed (partial recon still returns true but may be degraded)
	 */
	bool Reconstruct(const String& source, const ReconstructionConfig& config);

	/**
	 * @brief Run hierarchical reconstruction
	 * @param config Reconstruction configuration
	 * @param seeds the images the star initializer chooses its reference view among, in this
	 * scene's indices; empty, every image
	 * @return true if reconstruction completed
	 *
	 * Pipeline:
	 * 1. Cluster scene if necessary
	 * 2. Reconstruct each cluster
	 * 3. Merge/align sub-scenes
	 */
	bool ReconstructHierarchical(const ReconstructionConfig& config, const IIndexArr& seeds);

	/**
	 * @brief Run global reconstruction
	 * @param config Reconstruction configuration
	 * @return true if reconstruction completed
	 *
	 * Pipeline:
	 * 1. Global Rotation Averaging
	 * 2. Global Positioning (Rotation fixed, random translation init)
	 */
	bool ReconstructGlobal(const ReconstructionConfig& config);

	/**
	 * @brief Run the star-merge reconstruction (StarMerge.h, docs/design/StarMergeSFM.md)
	 * @param config Reconstruction configuration (config.starMergeCfg)
	 * @return true if reconstruction completed
	 *
	 * Pipeline:
	 * 1. One STAR per image, itself and its best matched neighbours (BuildSceneStars)
	 * 2. Reconstruct every STAR on its own and merge the local reconstructions by one solve (MergeStars)
	 * 3. Build the structure on the merged poses and refine both (ReconstructFromPoses)
	 *
	 * The images the merge did not register are left to the resection that closes Reconstruct().
	 */
	bool ReconstructStarMerge(const ReconstructionConfig& config);

	/**
	 * @brief Run a finetune reconstruction starting from the imported camera poses
	 * @param config Reconstruction configuration (must satisfy config.HasKnownPoses())
	 * @return true if reconstruction completed
	 *
	 * Pipeline:
	 * 1. Validate the pose import covered the dataset
	 * 2. Resolve the camera-axes convention of a frames.json import (see DetectFramesConvention)
	 *    and remember the imported poses
	 * 3. Build the structure on the imported poses and refine both (ReconstructFromPoses)
	 *
	 * The imported poses are used as initialization only; the result is brought back to the
	 * input coordinate frame at the end of Reconstruct() by AlignToPriorPoses().
	 */
	bool ReconstructKnownPoses(const ReconstructionConfig& config);

	/**
	 * @brief Reconstruct a scene whose images hold approximate poses (imported ones, the merged ones of the star merge)
	 * @param config Reconstruction configuration
	 * @return true if reconstruction completed
	 *
	 * Pipeline:
	 * 1. Build tracks and triangulate them with the poses the images hold, at a permissive bar
	 * 2. Bundle-adjust, re-triangulate the outliers, bundle-adjust again
	 *
	 * The images without a pose are left as they are.
	 */
	bool ReconstructFromPoses(const ReconstructionConfig& config);

	/**
	 * @brief Sample colors for each track from observations
	 *
	 * For inlier tracks, selects the observation with the smallest reprojection error
	 * and samples the color from that image at the observation location.
	 * For outlier tracks, sets the color to black.
	 * The colors array is resized to match the tracks array.
	 * @return true on success
	 */
	bool SampleColors();

	/**
	 * @brief Align the scene to GPS positions (if available)
	 *
	 * Estimates a similarity transform between the positions of the calibrated images
	 * and the corresponding GPS positions converted to ENU and centered to 0.
	 * The transform is stored in Scene::transform.
	 * @param threshold RANSAC threshold (0 to disable RANSAC)
	 * @return true if alignment was successful (requires at least 3 GPS positions)
	 */
	bool AlignToGPS(double threshold = 0.0);

	/**
	 * @brief Align the refined reconstruction back to the coordinate frame of the imported
	 *        prior poses (also anchors the otherwise-free scale)
	 *
	 * Estimates a similarity transform between the centers of the images still valid after
	 * filtering and their Scene::priorPoses counterparts, and applies it to the whole scene
	 * (including the images resected along the way, which have no prior). A (nearly)
	 * collinear capture (corridor walk, straight flight line) leaves the roll about the
	 * trajectory unconstrained by the centers, so there the rotation is estimated from the
	 * prior/refined camera rotations instead and only scale and translation come from the
	 * centers. Unlike AlignToGPS this does not touch Scene::transform nor set GEO_ALIGN:
	 * the prior frame is not a geo-referenced one, it is simply the frame the poses were
	 * imported in.
	 * @param thresholdRatio RANSAC inlier threshold, expressed as a fraction of the median
	 *        distance between neighboring prior camera centers; the prior frame may be in
	 *        arbitrary units, so no absolute threshold can be chosen here (0 disables RANSAC)
	 * @return false if the priors are too few or too degenerate to estimate a similarity transform
	 */
	bool AlignToPriorPoses(float thresholdRatio = 0.5f);

	/**
	 * @brief Get ECEF centroid stored in transform if the scene is aligned to GPS
	 * @return ECEF centroid
	 */
	const Point3 GetCenterECEF() const {
		ASSERT(status.nState.isSet(Status::STATE::GEO_ALIGN));
		return Point3(transform(0, 3), transform(1, 3), transform(2, 3));
	}

	/**
	 * @brief Apply a similarity transform to the scene
	 *
	 * Transforms all cameras, images, and 3D points.
	 * @param transform The similarity transform to apply
	 */
	void Transform(const struct Transform& transform);

	/**
	 * @brief Undistort all pinhole images with distortion using cached OpenCV remap maps.
	 * Writes undistorted images to the given directory and optionally returns the
	 * generated file paths and undistorted intrinsics (newK) per camera.
	 * @param outputDir destination directory (created if missing); no-op when empty
	 * @param extension output image extension (default: .jxl)
	 * @param alpha Free scaling parameter between 0 (when all the pixels in the undistorted image
	 *        are valid) and 1 (when all the source image pixels are retained in the undistorted image)
	 * @param outImagePaths optional output vector (size == images.size()) filled with
	 *        generated paths for images that were undistorted, empty otherwise
	 * @param undistortedIntrinsics optional output map camera* -> newK used for undistort
	 * @return true on success (including no-op when outputDir is empty)
	 */
	bool UndistortImages(String outputDir, String extension, float alpha = 0.6f,
		CLISTDEF2(String)* outImagePaths = NULL,
		std::unordered_map<const Camera*, KMatrix>* undistortedIntrinsics = NULL) const;

	/**
	 * @brief Export tracks and optionally image positions to PLY format
	 *
	 * Exports the reconstructed 3D positions of tracks to a PLY file.
	 * Track colors are exported if available (from colors array).
	 * Optionally, calibrated image positions can also be exported as vertices.
	 *
	 * @param fileName Output PLY file path
	 * @param bExportImages If true, also export calibrated image positions as vertices
	 * @param bInliersOnly If true, only export inlier tracks (numInliers >= 2)
	 * @param bBinary If true, write binary PLY; otherwise ASCII
	 * @return true on success
	 */
	bool ExportPLY(const String& fileName, bool bExportImages = false,
		bool bInliersOnly = true, bool bBinary = true) const;

	#ifdef _USE_BOOST
	// implement BOOST serialization
	template<class Archive>
	void serialize(Archive& ar, const unsigned int /*version*/) {
		ar & cameras;
		ar & images;
		ar & pairs;
		ar & seedViews;
		ar & tracks;
		ar & colors;
		ar & poseUncertainty;
		ar & transform;
		ar & obb;
		ar & status;
	}
	#endif
};
/*----------------------------------------------------------------*/


/**
 * @brief Compare reconstructed scene against ground-truth poses from an MVS file
 * @param scene The reconstructed scene to evaluate
 * @param gtFile Path to MVS file containing ground-truth poses
 * @param matchByName If true, match images by filename stem; otherwise by image ID
 * @return true if comparison succeeded (does not indicate quality)
 */
SFM_API bool CompareScenes(const Scene& scene, const String& gtFile, bool matchByName = true);
/*----------------------------------------------------------------*/


/**
 * @brief Median nearest-neighbor distance of the given camera centers
 *
 * The only scale reference a capture itself provides; used to derive relative thresholds
 * (pair-selection baselines, alignment RANSAC thresholds).
 * @return 0 when fewer than two centers are given or they all coincide
 */
SFM_API REAL MedianNearestCameraDistance(BS::light_thread_pool& threadPool, const Point3Arr& centers);
/*----------------------------------------------------------------*/

/**
 * @brief The adjustment a merged model takes before the reconstruction's own final one
 *
 * The merge joins the correspondences of its block pairs at GlobalAlignmentConfig::looseSeamFactor
 * times the reprojection bar: the tracks are filtered at that loose bar, triangulated again and
 * adjusted once, so a block bent within the merge's bars keeps the matches of its far end until the
 * adjustment has straightened it, and the final adjustment then filters at the bar.
 */
SFM_API void AdjustMergedScene(Scene& scene, const ReconstructionConfig& cfg);
/*----------------------------------------------------------------*/

} // namespace SFM

#endif // _SFM_SCENE_H_
