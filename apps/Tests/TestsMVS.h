/*
 * TestsMVS.h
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


// D E F I N E S ///////////////////////////////////////////////////


// S T R U C T S ///////////////////////////////////////////////////

namespace MVS {

// test vertex-colored PLY export and geometry reload
bool MeshVertexColorsPLYTest();
// test the PLY codec: exact binary/ascii round trips, big-endian input, skipped data, malformed files
bool PLYCodecTest();
bool MeshHalfMeshProcessingTest();

// test the pixel-unit bold-driver optimizer (MeshRefineStep, SceneRefineCommon.h) against
// hand-built Terms arrays: no images, no scene, milliseconds to run
bool MeshRefineStepTest();

// test the scalar window statistics and ZNCC math both refinement backends share
// (SceneRefineCommon.h) against closed-form identities and a finite difference
bool MeshRefineWindowStatsTest();

// test the per-vertex decimation bound Mesh::Clean routes into halfmesh, on a grid one half of
// which is locked by a negative bound
bool MeshCleanPerVertexTest();

// test that every image resize paired with a camera (Image::ResizeImage/GetImage, the neighbor
// scaling and the depth-estimation pyramid) moves the pixels exactly as the camera's K is scaled
bool ImageResizeCameraTest();

// test the Delaunay mesh cut on the two hand-solved synthetic fixtures
// (docs/design/DelaunayMeshReconstruction.md, Appendix)
bool MeshBipyramidFixtureTest();
bool MeshTetraInteriorPointFixtureTest();

// test the camera-model patch warp and depth geometry against the cached pinhole homography and
// closed forms of the CPU PatchMatch estimator
bool PatchWarpModelTest();

// test MVS stages on a small sample dataset
bool PipelineTest(bool forceCPU = false, bool verbose = false);

// synthetic end-to-end test of the mesh-refinement photometric pipeline (rasterize, warp,
// window statistics, ZNCC gradient, smoothing, stepper) against a textured flat plane with a
// known ground truth: no other automated test exercises Scene::RefineMesh/RefineMeshCUDA
bool MeshRefineSyntheticTest(bool forceCPU = false, bool verbose = false);

// finite-difference consistency gate for the exact energy the Ceres arm of Scene::RefineMesh
// (--use-ceres) minimizes: on the same synthetic fixture, E(v+t*u)-E(v) must agree with
// t*<grad E(v),u> to within 5% for the photometric term alone, the thin-plate term alone and
// their sum. Runs on the CPU with no Ceres dependency, so a build without _USE_CERES still proves
// that the cost and the gradient the solver would be handed are the same functional
bool MeshRefineEnergyGradientTest(bool verbose = false);

// test Scene::RemoveUnseenMeshFaces on a closed box photographed from one side only: only the
// faces a camera actually observes may survive, the nMinViews threshold must separate the side
// both cameras see from the side only one of them does, and a second pass must remove nothing
bool MeshUnseenFacesTest();

// test the neighbor-view scale Scene::SelectNeighborViews estimates and FilterNeighborViews bounds:
// one mis-triangulated point next to the reference camera center must not move it, the scene's
// unit must change neither the scale nor the neighbors picked, and no neighbor the filter keeps
// may carry a scale outside its bounds (an image is resampled by it)
bool SelectNeighborViewsScaleTest();
// the covered area of the neighbors of a spherical reference whose shared points lie past its seam,
// and the feature observations a sub-scene keeps
bool SelectNeighborViewsSphericalTest();

// test that DMapCache::UseImage() keeps the depth-map it was asked for loaded even when it alone
// exceeds the memory budget, ejecting the least recently used other depth-maps instead
bool DMapCacheKeepsRequestedImageTest();

// Interface v8: camera models (pinhole, Brown 5/8, spherical) and optional observations round trip,
// a v7 stream loads, the v8 size identity (v7 + 1 byte per camera + 1 flags byte without observations),
// MVS::Scene load/save round trip of the models, also through the native archive, the undistorted camera
// shared K' rule, and a standalone spherical .dmap importing as a spherical camera
bool InterfaceV8Test();

// every size of an equirectangular image (load scale, resolution level, neighbor scale, pyramid) keeps
// an even width, W = 2H, and the angular K of its camera
bool SphericalImageSizeTest();

// DepthMapsData::GapInterpolation fills a gap between two normals with unit normals within the angle between
// them, for pinhole and spherical views, also across the seam of a spherical row
bool GapInterpolationNormalsTest();

// Camera::WrapPixel wraps the columns of a spherical camera only, never rows
bool WrapPixelTest();

// the transforms of a Camera follow its projection model (pinhole and spherical), VisitModel hands its
// model, and the model survives the copies of the camera
bool CameraModelTest();

// EstimateConfidenceFromDepth/Normal read across the column seam of a spherical depth-map
bool ConfidenceSeamTest();

// Image::ComputeFOV spans 2pi x pi for a full equirectangular image, the pinhole angles otherwise
bool ComputeFOVTest();

#ifdef _USE_OPENCL
// the OpenCL PatchMatch backend finds the requested GPU and builds its kernels; skipped without a device
bool OpenCLBackendTest();
#endif
/*----------------------------------------------------------------*/

} // namespace MVS
