/*
 * RefineMesh.cpp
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

#include "../../libs/MVS/Common.h"
#include "../../libs/MVS/Scene.h"
#include "../../libs/MVS/SceneRefineCommon.h"
#include <boost/program_options.hpp>

using namespace MVS;


// D E F I N E S ///////////////////////////////////////////////////

#define APPNAME _T("RefineMesh")


// S T R U C T S ///////////////////////////////////////////////////

namespace {

namespace OPT {
String strInputFileName;
String strMeshFileName;
String strOutputFileName;
String strMaskPath;
bool bFast;
bool bAdaptiveFaceSize;
float fSimplifyTolerance;
unsigned nResolutionLevel;
unsigned nMinResolution;
unsigned nMaxViews;
float fDecimateMesh;
unsigned nCloseHoles;
unsigned nEnsureEdgeSize;
unsigned nScales;
float fScaleStep;
unsigned nAlternatePair;
float fRegularityWeight;
float fRatioRigidityElasticity;
unsigned nMaxFaceArea;
float fPlanarVertexRatio;
bool bUseCeres;
unsigned nArchiveType;
int nProcessPriority;
unsigned nMaxThreads;
String strExportType;
String strRefineConfigFileName;
String strConfigFileName;
boost::program_options::variables_map vm;
} // namespace OPT

class Application {
public:
	Application() {}
	~Application() { Finalize(); }

	bool Initialize(size_t argc, LPCTSTR* argv);
	void Finalize();
}; // Application

// initialize and parse the command line parameters
bool Application::Initialize(size_t argc, LPCTSTR* argv)
{
	// initialize log and console
	OPEN_LOG();
	OPEN_LOGCONSOLE();

	// group of options allowed only on command line
	boost::program_options::options_description generic("Generic options");
	generic.add_options()
		("help,h", "produce this help message")
		("working-folder,w", boost::program_options::value<std::string>(&WORKING_FOLDER), "working directory (default current directory)")
		("config-file,c", boost::program_options::value<std::string>(&OPT::strConfigFileName)->default_value(APPNAME _T(".cfg")), "file name containing program options")
		("export-type", boost::program_options::value<std::string>(&OPT::strExportType)->default_value(_T("ply")), "file type used to export the 3D scene (ply or obj)")
		("archive-type", boost::program_options::value(&OPT::nArchiveType)->default_value(ARCHIVE_MVS), "project archive type: -1-interface, 0-text, 1-binary, 2-compressed binary")
		("process-priority", boost::program_options::value(&OPT::nProcessPriority)->default_value(-1), "process priority (below normal by default)")
		("max-threads", boost::program_options::value(&OPT::nMaxThreads)->default_value(0), "maximum number of threads (0 for using all available cores)")
		#if TD_VERBOSE != TD_VERBOSE_OFF
		("verbosity,v", boost::program_options::value(&g_nVerbosityLevel)->default_value(
			#if TD_VERBOSE == TD_VERBOSE_DEBUG
			3
			#else
			2
			#endif
			), "verbosity level")
		#endif
		("device", boost::program_options::value(&deviceSelection)->default_value(deviceSelection), DEVICE_HELP " (the mesh refinement runs on CUDA or CPU only)")
		;

	// group of options allowed both on command line and in config file
	int nIgnoreMaskLabel;
	boost::program_options::options_description config("Refine options");
	config.add_options()
		("input-file,i", boost::program_options::value<std::string>(&OPT::strInputFileName), "input filename containing camera poses and image list")
		("mesh-file,m", boost::program_options::value<std::string>(&OPT::strMeshFileName), "mesh file name to refine (overwrite existing mesh)")
		("output-file,o", boost::program_options::value<std::string>(&OPT::strOutputFileName), "output filename for storing the mesh")
		("mask-path", boost::program_options::value<std::string>(&OPT::strMaskPath), "path to folder containing mask images with '.mask.png' extension")
		("ignore-mask-label", boost::program_options::value(&nIgnoreMaskLabel)->default_value(-1), "label value to ignore in the image mask, stored in the MVS scene or next to each image with '.mask.png' extension (<0 - disabled)")
		("resolution-level", boost::program_options::value(&OPT::nResolutionLevel)->default_value(0), "how many times to scale down the images before mesh refinement")
		("min-resolution", boost::program_options::value(&OPT::nMinResolution)->default_value(640), "do not scale images lower than this resolution")
		("max-views", boost::program_options::value(&OPT::nMaxViews)->default_value(8), "maximum number of neighbor images used to refine the mesh")
		("decimate", boost::program_options::value(&OPT::fDecimateMesh)->default_value(0.f), "decimation factor in range [0..1] to be applied to the input surface before refinement (0 - auto, 1 - disabled)")
		("close-holes", boost::program_options::value(&OPT::nCloseHoles)->default_value(30), "close every hole in the input surface spanned by at most this many boundary edges (0 - disabled)")
		("ensure-edge-size", boost::program_options::value(&OPT::nEnsureEdgeSize)->default_value(1), "ensure edge size and improve vertex valence of the input surface (0 - disabled, 1 - auto, 2 - force)")
		("max-face-area", boost::program_options::value(&OPT::nMaxFaceArea)->default_value(16), "maximum face area projected in any pair of images that is not subdivided (0 - disabled)")
		("adaptive-face-size", boost::program_options::value(&OPT::bAdaptiveFaceSize)->default_value(true), "grade the prepared faces per vertex so each one projects to about --max-face-area in the pair that refines it, instead of one world-space density for the whole mesh (a difference only where the camera-to-surface distance varies)")
		("simplify-tolerance", boost::program_options::value(&OPT::fSimplifyTolerance)->default_value(0.25f), "decimate the refined mesh within this reprojection error, in pixels of the working resolution in the pair that resolves each vertex best, once the refinement ends (accuracy-neutral, roughly halves the face count; 0 - disabled)")
		("fast", boost::program_options::bool_switch(&OPT::bFast)->default_value(false), "trade accuracy for speed: refine a mesh prepared at twice the default face area and decimate the result within 0.5 pixels (1.3x faster for -0.005 mean F1 and a 2.5x smaller mesh); an explicitly given --max-face-area or --simplify-tolerance wins over it")
		("scales", boost::program_options::value(&OPT::nScales)->default_value(2), "how many iterations to run mesh optimization on multi-scale images (0 - return the input mesh unchanged)")
		("scale-step", boost::program_options::value(&OPT::fScaleStep)->default_value(0.5f), "image scale factor used at each mesh optimization step")
		("alternate-pair", boost::program_options::value(&OPT::nAlternatePair)->default_value(0), "refine mesh using an image pair alternatively as reference (0 - both, 1 - alternate, 2 - only left, 3 - only right)")
		("regularity-weight", boost::program_options::value(&OPT::fRegularityWeight)->default_value(0.2f), "scalar regularity weight to balance between photo-consistency and regularization terms during mesh optimization")
		("rigidity-elasticity-ratio", boost::program_options::value(&OPT::fRatioRigidityElasticity)->default_value(0.9f), "scalar ratio used to compute the regularity gradient as a combination of rigidity and elasticity")
		("use-ceres", boost::program_options::value(&OPT::bUseCeres)->default_value(false), "minimize the refinement energy with the Ceres solver instead of the gradient descent (CPU only)")
		("planar-vertex-ratio", boost::program_options::value(&OPT::fPlanarVertexRatio)->default_value(0.f), "threshold used to remove vertices on planar patches (0 - disabled)")
		("refine-config-file", boost::program_options::value<std::string>(&OPT::strRefineConfigFileName), "optional configuration file for the refiner (overwritten by the command line options)")
		;

	boost::program_options::options_description cmdline_options;
	cmdline_options.add(generic).add(config);

	boost::program_options::options_description config_file_options;
	config_file_options.add(config);

	boost::program_options::positional_options_description p;
	p.add("input-file", -1);

	try {
		// parse command line options
		boost::program_options::store(boost::program_options::command_line_parser((int)argc, argv).options(cmdline_options).positional(p).run(), OPT::vm);
		boost::program_options::notify(OPT::vm);
		INIT_WORKING_FOLDER;
		// parse configuration file
		std::ifstream ifs(MAKE_PATH_SAFE(OPT::strConfigFileName));
		if (ifs) {
			boost::program_options::store(parse_config_file(ifs, config_file_options), OPT::vm);
			boost::program_options::notify(OPT::vm);
		}
	}
	catch (const std::exception& e) {
		LOG(e.what());
		return false;
	}

	// initialize the log file
	OPEN_LOGFILE(MAKE_PATH(APPNAME _T("-")+Util::getUniqueName(0)+_T(".log")).c_str());

	// print application details: version and command line
	Util::LogBuild();
	LOG(_T("Command line: ") APPNAME _T("%s"), Util::CommandLineToString(argc, argv).c_str());

	// validate input
	Util::ensureValidPath(OPT::strInputFileName);
	if (OPT::vm.count("help") || OPT::strInputFileName.empty()) {
		boost::program_options::options_description visible("Available options");
		visible.add(generic).add(config);
		GET_LOG() << visible;
	}
	if (OPT::strInputFileName.empty())
		return false;
	OPT::strExportType = OPT::strExportType.ToLower() == _T("obj") ? _T(".obj") : _T(".ply");

	// initialize optional options
	Util::ensureValidPath(OPT::strMeshFileName);
	Util::ensureValidPath(OPT::strOutputFileName);
	if (OPT::strMeshFileName.empty() && (ARCHIVE_TYPE)OPT::nArchiveType == ARCHIVE_MVS)
		OPT::strMeshFileName = Util::getFileFullName(OPT::strInputFileName) + _T(".ply");
	if (OPT::strOutputFileName.empty()) {
		// append this stage to the name of the mesh it refines (scene_dense_mesh -> scene_dense_mesh_refined),
		// or to the input scene's when the mesh comes with the scene
		OPT::strOutputFileName = (OPT::strMeshFileName.empty() ?
			Util::getFileFullName(OPT::strInputFileName) :
			Util::getFilePath(OPT::strInputFileName) + Util::getFileName(OPT::strMeshFileName)) + _T("_refined.mvs");
	}

	// init refine options
	if (!OPT::strRefineConfigFileName.empty())
		OPT::strRefineConfigFileName = MAKE_PATH_SAFE(OPT::strRefineConfigFileName);
	OPTREFINE::init();
	const bool bRefineConfigPresent(!OPT::strRefineConfigFileName.empty() && File::isFile(OPT::strRefineConfigFileName));
	const bool bValidRefineConfig(OPTREFINE::oConfig.Load(OPT::strRefineConfigFileName));
	OPTREFINE::update();
	// an option with a CLI default of its own (this app's own .cfg file included) overrides the
	// refine-config-file only when it was actually given, or the default silently undoes what the
	// file set
	if (!OPT::vm["ignore-mask-label"].defaulted())
		OPTREFINE::nIgnoreMaskLabel = nIgnoreMaskLabel;
	if (!OPT::vm["simplify-tolerance"].defaulted())
		OPTREFINE::fSimplifyTolerance = OPT::fSimplifyTolerance;
	if (!OPT::vm["adaptive-face-size"].defaulted())
		OPTREFINE::bAdaptiveFaceSize = OPT::bAdaptiveFaceSize;
	// the fast preset fills in only what the command line did not state itself; both values are
	// the ones measured in docs/design/MeshRefinement.md 2.9, and neither is a free lunch
	if (OPT::bFast) {
		if (OPT::vm["max-face-area"].defaulted())
			OPT::nMaxFaceArea = 32;
		if (OPT::vm["simplify-tolerance"].defaulted())
			OPTREFINE::fSimplifyTolerance = 0.5f;
		VERBOSE("fast mode: max-face-area %u, simplify-tolerance %g", OPT::nMaxFaceArea, OPTREFINE::fSimplifyTolerance);
	}
	if (!(OPTREFINE::fSimplifyTolerance >= 0)) {
		VERBOSE("error: simplify tolerance %g px is invalid (< 0)", OPTREFINE::fSimplifyTolerance);
		return false;
	}
	if (bValidRefineConfig) {
		// SML keeps every key it reads, registered or not, and update() only ever reads the
		// registered ones, so a misspelled knob would silently run the default; a key nobody
		// registered has no declared values
		String unknown;
		for (const auto& item: OPTREFINE::oConfig.GetConfig())
			if (((const CFGITEM*)item.second.data)->vals.IsEmpty())
				unknown += (unknown.empty() ? "" : ", ") + item.first;
		if (!unknown.empty()) {
			VERBOSE("error: refine configuration file '%s' sets unknown option(s): %s", OPT::strRefineConfigFileName.c_str(), unknown.c_str());
			return false;
		}
	}
	if (!bValidRefineConfig && !OPT::strRefineConfigFileName.empty()) {
		if (bRefineConfigPresent) {
			// an existing file that fails to parse is user input with a defect: overwriting it
			// with the defaults would both run settings the user did not ask for and destroy
			// the evidence of what they did ask for
			VERBOSE("error: refine configuration file '%s' exists but cannot be parsed; fix or remove it", OPT::strRefineConfigFileName.c_str());
			return false;
		}
		// write a template holding the defaults for the user to edit
		OPTREFINE::oConfig.Save(OPT::strRefineConfigFileName);
	}
	if (OPTREFINE::nIgnoreMaskLabel < -1) {
		VERBOSE("error: ignore mask label %d is invalid (< -1)", OPTREFINE::nIgnoreMaskLabel);
		return false;
	}
	if (!OPT::strMaskPath.empty()) {
		Util::ensureValidFolderPath(OPT::strMaskPath);
		if (!File::isFolder(OPT::strMaskPath)) {
			VERBOSE("error: mask path '%s' does not exist", OPT::strMaskPath.c_str());
			return false;
		}
	}
	#if TD_VERBOSE != TD_VERBOSE_OFF
	if (VERBOSITY_LEVEL > 2)
		DEBUG_EXTRA("OPTREFINE: ignoreMaskLabel=%d imageGradient=%d gateMeanDiff=%g gateVarRatio=%g maxEvaluations=%d adaptiveFaceSize=%d simplifyTolerance=%g",
			OPTREFINE::nIgnoreMaskLabel, OPTREFINE::nImageGradient, OPTREFINE::fGateMeanDiff, OPTREFINE::fGateVarRatio,
			OPTREFINE::nMaxEvaluations, (int)OPTREFINE::bAdaptiveFaceSize, OPTREFINE::fSimplifyTolerance);
	#endif

	MVS::Initialize(APPNAME, OPT::nMaxThreads, OPT::nProcessPriority);
	return true;
}

// finalize application instance
void Application::Finalize()
{
	MVS::Finalize();

	CLOSE_LOGFILE();
	CLOSE_LOGCONSOLE();
	CLOSE_LOG();
}

} // unnamed namespace

int main(int argc, LPCTSTR* argv)
{
	#ifdef _DEBUGINFO
	// set _crtBreakAlloc index or use _CrtSetBreakAlloc() to stop in <dbgheap.c> at allocation
	_CrtSetDbgFlag(_CRTDBG_ALLOC_MEM_DF | _CRTDBG_LEAK_CHECK_DF);// | _CRTDBG_CHECK_ALWAYS_DF);
	#endif

	Application application;
	if (!application.Initialize(argc, argv))
		return EXIT_FAILURE;

	Scene scene(OPT::nMaxThreads);
	// load and refine the coarse mesh
	const Scene::SCENE_TYPE sceneType(scene.Load(MAKE_PATH_SAFE(OPT::strInputFileName)));
	if (sceneType == Scene::SCENE_NA)
		return EXIT_FAILURE;
	if (!OPT::strMaskPath.empty()) {
		for (Image& image: scene.images) {
			if (!image.maskName.empty()) {
				VERBOSE("error: Image %s has non-empty maskName %s", image.name.c_str(), image.maskName.c_str());
				return EXIT_FAILURE;
			}
			image.maskName = OPT::strMaskPath + Util::getFileName(image.name) + ".mask.png";
		}
	}
	if (OPTREFINE::nIgnoreMaskLabel >= 0) {
		// unlike DensifyPointCloud, a missing per-image mask file is not an error here (that image
		// simply keeps every pixel): report it once per image now instead of repeating the warning
		// every scale, on both backends' hot per-view mask loader (SceneRefineCommon.cpp)
		for (const Image& image: scene.images) {
			if (!image.IsValid())
				continue;
			const String maskFileName(image.GetMaskFileName());
			if (File::isFile(maskFileName)) {
				DEBUG_EXTRA("Image %3u: using mask '%s' (ignore label %d)", image.ID, maskFileName.c_str(), OPTREFINE::nIgnoreMaskLabel);
			} else {
				DEBUG_EXTRA("Image %3u: no mask file '%s' found, keeping all pixels", image.ID, maskFileName.c_str());
			}
		}
	}
	if (!OPT::strMeshFileName.empty() && !scene.mesh.Load(MAKE_PATH_SAFE(OPT::strMeshFileName))) {
		VERBOSE("error: cannot load mesh file");
		return EXIT_FAILURE;
	}
	if (scene.mesh.IsEmpty()) {
		VERBOSE("error: empty initial mesh");
		return EXIT_FAILURE;
	}
	TD_TIMER_START();
	bool bRefined(false);
	#ifdef _USE_CUDA
	// the Ceres optimizer exists only on the CPU path
	if (!OPT::bUseCeres && deviceSelection.Allows(DeviceType::CUDA) && SEACAVE::CUDA::initDevice(deviceSelection.index)) {
		// refinement mutates the mesh in place (decimation, subdivision, moved vertices), so a
		// CUDA attempt that dies mid-run leaves neither the input nor a valid output behind;
		// snapshot the input so the CPU fallback starts from what the user supplied instead of
		// re-refining (and re-decimating) the half-refined wreck
		Mesh::VertexArr backupVertices(scene.mesh.vertices);
		Mesh::FaceArr backupFaces(scene.mesh.faces);
		bRefined = scene.RefineMeshCUDA(OPT::nResolutionLevel, OPT::nMinResolution, OPT::nMaxViews,
										OPT::fDecimateMesh, OPT::nCloseHoles, OPT::nEnsureEdgeSize,
										OPT::nMaxFaceArea,
										OPT::nScales, OPT::fScaleStep,
										OPT::nAlternatePair,
										OPT::fRegularityWeight,
										OPT::fRatioRigidityElasticity,
										OPT::fPlanarVertexRatio);
		if (!bRefined) {
			VERBOSE("WARNING: CUDA mesh refinement failed: falling back to the CPU implementation");
			scene.mesh.Release();
			scene.mesh.vertices.Swap(backupVertices);
			scene.mesh.faces.Swap(backupFaces);
		}
	}
	#endif
	if (!bRefined && deviceSelection.type != DeviceType::AUTO && deviceSelection.type != DeviceType::CPU)
		VERBOSE("WARNING: the mesh is refined on the CPU, not on the requested device '%s'", deviceSelection.ToString().c_str());
	if (!bRefined && !scene.RefineMesh(OPT::nResolutionLevel, OPT::nMinResolution, OPT::nMaxViews,
						  OPT::fDecimateMesh, OPT::nCloseHoles, OPT::nEnsureEdgeSize,
						  OPT::nMaxFaceArea,
						  OPT::nScales, OPT::fScaleStep,
						  OPT::nAlternatePair,
						  OPT::fRegularityWeight,
						  OPT::fRatioRigidityElasticity,
						  OPT::fPlanarVertexRatio,
						  OPT::bUseCeres))
		return EXIT_FAILURE;
	VERBOSE("Mesh refinement completed: %u vertices, %u faces (%s)", scene.mesh.vertices.GetSize(), scene.mesh.faces.GetSize(), TD_TIMER_GET_FMT().c_str());

	// save the final mesh
	const String baseFileName(MAKE_PATH_SAFE(Util::getFileFullName(OPT::strOutputFileName)));
	if (!scene.mesh.Save(baseFileName+OPT::strExportType))
		return EXIT_FAILURE;
	#if TD_VERBOSE != TD_VERBOSE_OFF
	if (VERBOSITY_LEVEL > 2)
		scene.ExportCamerasMLP(baseFileName+_T(".mlp"), baseFileName+OPT::strExportType);
	#endif
	if ((ARCHIVE_TYPE)OPT::nArchiveType != ARCHIVE_MVS || sceneType != Scene::SCENE_INTERFACE)
		scene.Save(baseFileName+_T(".mvs"), (ARCHIVE_TYPE)OPT::nArchiveType);
	return EXIT_SUCCESS;
}
/*----------------------------------------------------------------*/
