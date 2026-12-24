/*
 * Tests.cpp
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

#include "../../libs/MVS.h"
#include "../../libs/Math/LeastAbsoluteDeviationSolver.h"
#include "../../libs/Math/ConfidenceInterval.h"
#include "TestsMath.h"
#include "TestsMVS.h"
#include "TestsSynthetic.h"
#include "Tests.h"


// D E F I N E S ///////////////////////////////////////////////////

#define APPNAME _T("Tests")


// S T R U C T S ///////////////////////////////////////////////////

DEFINE_LOG_NAME(lt, _T("Test    "));

// test various algorithms independently
bool UnitTests()
{
	TD_TIMER_START();

	if (!SEACAVE::cListTest<true>(100)) {
		VERBOSE("ERROR: cListTest failed!");
		return false;
	}
	if (!SEACAVE::OctreeTest<double, 2>(100)) {
		VERBOSE("ERROR: OctreeTest<double,2> failed!");
		return false;
	}
	if (!SEACAVE::OctreeTest<float, 3>(100)) {
		VERBOSE("ERROR: OctreeTest<float,3> failed!");
		return false;
	}
	if (!SEACAVE::OctreeLODTest<double, 2>(100)) {
		VERBOSE("ERROR: OctreeLODTest<double,2> failed!");
		return false;
	}
	if (!SEACAVE::OctreeLODTest<float, 3>(100)) {
		VERBOSE("ERROR: OctreeLODTest<float,3> failed!");
		return false;
	}
	if (!SEACAVE::TestRayTriangleIntersection<float>(1000)) {
		VERBOSE("ERROR: TestRayTriangleIntersection<float> failed!");
		return false;
	}
	if (!SEACAVE::TestRayTriangleIntersection<double>(1000)) {
		VERBOSE("ERROR: TestRayTriangleIntersection<double> failed!");
		return false;
	}
	if (!SEACAVE::TestLeastAbsoluteDeviationSolver()) {
		VERBOSE("ERROR: TestLeastAbsoluteDeviationSolver failed!");
		return false;
	}
	if (!SEACAVE::TestConfidenceInterval()) {
		VERBOSE("ERROR: TestConfidenceInterval failed!");
		return false;
	}
	if (!SEACAVE::TestTetraFlow()) {
		VERBOSE("ERROR: TestTetraFlow failed!");
		return false;
	}
	if (!SEACAVE::TestLBPPotts()) {
		VERBOSE("ERROR: TestLBPPotts failed!");
		return false;
	}
	if (Util::toString(L"\x00A9\U0001F600") != "\xC2\xA9\xF0\x9F\x98\x80") {
		VERBOSE("ERROR: wide string UTF-8 conversion failed!");
		return false;
	}
	if (!MVS::MeshVertexColorsPLYTest()) {
		VERBOSE("ERROR: MeshVertexColorsPLYTest failed!");
		return false;
	}
	if (!MVS::PLYCodecTest()) {
		VERBOSE("ERROR: PLYCodecTest failed!");
		return false;
	}
	if (!MVS::MeshBipyramidFixtureTest()) {
		VERBOSE("ERROR: MeshBipyramidFixtureTest failed!");
		return false;
	}
	if (!MVS::MeshTetraInteriorPointFixtureTest()) {
		VERBOSE("ERROR: MeshTetraInteriorPointFixtureTest failed!");
		return false;
	}
	if (!MVS::MeshHalfMeshProcessingTest()) {
		VERBOSE("ERROR: MeshHalfMeshProcessingTest failed!");
		return false;
	}
	if (!MVS::MeshRefineStepTest()) {
		VERBOSE("ERROR: MeshRefineStepTest failed!");
		return false;
	}
	if (!MVS::MeshRefineWindowStatsTest()) {
		VERBOSE("ERROR: MeshRefineWindowStatsTest failed!");
		return false;
	}
	if (!MVS::MeshCleanPerVertexTest()) {
		VERBOSE("ERROR: MeshCleanPerVertexTest failed!");
		return false;
	}
	if (!MVS::ImageResizeCameraTest()) {
		VERBOSE("ERROR: ImageResizeCameraTest failed!");
		return false;
	}
	#ifdef _USE_OPENCL
	if (!MVS::OpenCLBackendTest()) {
		VERBOSE("ERROR: OpenCLBackendTest failed!");
		return false;
	}
	#endif
	#ifdef _IMAGE_HEIF
	// the reader's own semantics are tested next to the reader, in libs/IO/ImageHEIF.cpp
	if (!CImageHEIF::Test(MAKE_PATH("images"))) {
		VERBOSE("ERROR: CImageHEIF::Test failed!");
		return false;
	}
	#endif
	#ifdef _IMAGE_TIFF
	// the TIFF codec's own semantics (header parsing, channel order, read/write roundtrip,
	// OpenCV compatibility) are tested in libs/IO/ImageTIFF.cpp
	{
		const ScopedTempDir tmpDir(_T("ImageTIFF"));
		if (!tmpDir.IsValid() || !CImageTIFF::Test(tmpDir.Path())) {
			VERBOSE("ERROR: CImageTIFF::Test failed!");
			return false;
		}
	}
	#endif
	VERBOSE("All unit tests passed (%s)", TD_TIMER_GET_FMT().c_str());
	return true;
}
/*----------------------------------------------------------------*/


// test OpenMVS functionality
int main(int argc, LPCTSTR* argv)
{
	// Flush stdout/stderr per write so CI logs aren't lost on SIGKILL.
	// MSVC's ucrtbase rejects (buf=NULL, size=0) with mode!=_IONBF as an invalid
	// parameter (fatal), and treats _IOLBF as _IOFBF anyway — so use _IONBF there.
	#ifdef _MSC_VER
	std::setvbuf(stdout, NULL, _IONBF, 0);
	std::setvbuf(stderr, NULL, _IONBF, 0);
	#else
	std::setvbuf(stdout, NULL, _IOLBF, 0);
	std::setvbuf(stderr, NULL, _IOLBF, 0);
	#endif
	OPEN_LOG();
	OPEN_LOGCONSOLE();
	Initialize(APPNAME);
	WORKING_FOLDER = _DATA_PATH;
	INIT_WORKING_FOLDER;
	// Second argument is the verbosity level: non-zero also opens a log file, without which
	// every VERBOSE()/LOG() line the tests emit is discarded (the console sink does not reach
	// stdout, so failures would otherwise report nothing but an exit code). The log is written
	// to the current directory, not WORKING_FOLDER, to keep the source data folder clean.
	// The tool modes (named, not numbered) always write the log file: their results are logged.
	const bool toolMode = (argc > 1 && !std::isdigit((unsigned char)argv[1][0]));
	const int nVerbosity = (argc > 2 ? std::atoi(argv[2]) : 0);
	const bool verbose = (nVerbosity != 0);
	if (verbose)
		g_nVerbosityLevel = nVerbosity;
	if (verbose || toolMode)
		OPEN_LOGFILE((APPNAME _T("-")+Util::getUniqueName(0)+_T(".log")).c_str());
	const bool forceCPU = (argc > 3 && std::atoi(argv[3]) != 0);
	// run the selected suite inside a lambda so the teardown below is reached on failure
	// too: the log file in particular must be closed, or a failing run truncates its own log
	const bool succeeded = [&]() {
		// the tool modes are named (MVS::SynthTool), the suites numbered
		if (toolMode)
			return MVS::SynthTool(argc-1, argv+1);
		if (argc < 2 || std::atoi(argv[1]) == 0) {
			if (!UnitTests())
				return false;
		} else if (std::atoi(argv[1]) == 1) {
			// Run camera-model and geometry tests
			if (!SEACAVE::TestCameraModels())
				return false;
			if (!SEACAVE::TestSphericalPatchWarp())
				return false;
			if (!MVS::SphericalImageSizeTest())
				return false;
		} else {
			if (!MVS::InterfaceV8Test())
				return false;
			if (!MVS::BrownUndistortOnLoadTest())
				return false;
			// Run MVS pipeline test
			if (!MVS::PatchWarpModelTest())
				return false;
			if (!MVS::PipelineTest(forceCPU, verbose))
				return false;
			if (!MVS::MeshRefineSyntheticTest(forceCPU, verbose))
				return false;
			if (!MVS::MeshRefineEnergyGradientTest(verbose))
				return false;
			if (!MVS::MeshUnseenFacesTest())
				return false;
			if (!MVS::SelectNeighborViewsScaleTest())
				return false;
			if (!MVS::SelectNeighborViewsSphericalTest())
				return false;
			if (!MVS::GapInterpolationNormalsTest())
				return false;
			if (!MVS::WrapPixelTest())
				return false;
			if (!MVS::CameraModelTest())
				return false;
			if (!MVS::ConfidenceSeamTest())
				return false;
			if (!MVS::ComputeFOVTest())
				return false;
			if (!MVS::NeighborViewsPointCloudRigTest())
				return false;
			if (!MVS::EstimatePointCloudNormalsSphericalTest())
				return false;
			if (!MVS::TowerSphericalTest())
				return false;
			if (!MVS::DMapCacheKeepsRequestedImageTest())
				return false;
			if (!MVS::SyntheticDepthBaselineTest())
				return false;
			if (!MVS::SyntheticSphericalTest())
				return false;
			if (!MVS::SyntheticDepthBaselineGPUTest(forceCPU))
				return false;
			#ifdef _USE_METAL
			if (!MVS::MetalModelMathTest(forceCPU))
				return false;
			#endif
			if (!MVS::SyntheticFlatPatchTest())
				return false;
			#if defined(_USE_CUDA) || defined(_USE_METAL) || defined(_USE_OPENCL)
			if (!MVS::SyntheticFlatPatchGPUTest(forceCPU))
				return false;
			#endif
			if (!MVS::SyntheticSphericalGPUTest(forceCPU))
				return false;
			if (!MVS::SyntheticMixedGPUTest(forceCPU))
				return false;
			#ifdef _USE_OPENCL
			if (!MVS::OpenCLModelMathTest(forceCPU))
				return false;
			if (!MVS::SyntheticSphericalCLFallbackTest(forceCPU))
				return false;
			#endif
			if (!MVS::GPUConfidenceTest(forceCPU))
				return false;
			if (!MVS::SyntheticSphericalFusionTest())
				return false;
		}
		return true;
	}();
	Finalize();
	if (verbose || toolMode)
		CLOSE_LOGFILE();
	CLOSE_LOGCONSOLE();
	CLOSE_LOG();
	return succeeded ? EXIT_SUCCESS : EXIT_FAILURE;
}
/*----------------------------------------------------------------*/
