/*
* Scene.cpp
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
#include "../Math/Camera/CameraUndistort.h"


using namespace MVS;


// D E F I N E S ///////////////////////////////////////////////////

#define PROJECT_ID "MVS\0" // identifies the project stream
// identifies the version of a project stream: the native archive is not backward compatible (only the
// interface format is), so every change of what the scene serializes changes it
#define PROJECT_VER ((uint32_t)3)

#pragma push_macro("VERBOSE")
#undef VERBOSE
#define VERBOSE(...) LOG(lt, __VA_ARGS__)


// S T R U C T S ///////////////////////////////////////////////////

DEFINE_LOG_NAME(lt, _T("Scene   "));

static_assert((uint8_t)CameraModelType::PINHOLE == Interface::Platform::Camera::PINHOLE, "camera model ids differ");
static_assert((uint8_t)CameraModelType::BROWN == Interface::Platform::Camera::BROWN, "camera model ids differ");
static_assert((uint8_t)CameraModelType::SPHERICAL == Interface::Platform::Camera::SPHERICAL, "camera model ids differ");

void Scene::Release()
{
	platforms.Release();
	images.Release();
	pointcloud.Release();
	mesh.Release();
	obb.Reset();
	transform = Matrix4x4f::IDENTITY;
	// the images it counts are gone, so it goes back to what the constructor leaves (see Scene.h)
	nCalibratedImages = 0;
}

bool Scene::IsValid() const
{
	return !platforms.IsEmpty() && !images.IsEmpty();
}

bool Scene::IsEmpty() const
{
	return pointcloud.IsEmpty() && mesh.IsEmpty();
}

bool Scene::ImagesHaveNeighbors() const
{
	for (const Image& image: images)
		if (!image.neighbors.IsEmpty())
			return true;
	return false;
}

bool Scene::HasSphericalImages() const
{
	for (const Image& image: images)
		if (image.IsValid() && image.IsSpherical())
			return true;
	return false;
}

bool Scene::CheckPinholeOnly(LPCTSTR stage) const
{
	if (!HasSphericalImages())
		return true;
	VERBOSE("error: the scene has spherical images, %s supports pinhole cameras only; %s", stage, PINHOLE_ONLY_HINT);
	return false;
}


bool Scene::LoadInterface(const String& fileName)
{
	TD_TIMER_STARTD();
	Interface obj;

	// serialize in the current state
	if (!ARCHIVE::SerializeLoad(obj, fileName))
		return false;

	// import platforms and cameras
	ASSERT(!obj.platforms.empty());
	platforms.reserve((uint32_t)obj.platforms.size());
	for (const Interface::Platform& itPlatform: obj.platforms) {
		Platform& platform = platforms.emplace_back();
		platform.name = itPlatform.name;
		platform.cameras.reserve((uint32_t)itPlatform.cameras.size());
		for (const Interface::Platform::Camera& itCamera: itPlatform.cameras) {
			Platform::Camera& camera = platform.cameras.emplace_back();
			camera.K = itCamera.K;
			camera.R = itCamera.R;
			camera.C = itCamera.C;
			switch (itCamera.model) {
			case Interface::Platform::Camera::PINHOLE:
				break;
			case Interface::Platform::Camera::BROWN:
				// the camera exposes the undistorted images: K' from the lens of the image files
				if (!itCamera.HasResolution() || (itCamera.params.size() != 5 && itCamera.params.size() != 8)) {
					VERBOSE("error: Brown camera %u of platform %u needs its resolution and 5 or 8 distortion coefficients", platform.cameras.size()-1, platforms.size()-1);
					return false;
				}
				camera.SetBrownLens(itCamera.K, ParamsToBrownDistortion(itCamera.params), cv::Size((int)itCamera.width, (int)itCamera.height));
				break;
			case Interface::Platform::Camera::SPHERICAL:
				camera.model = CameraModelType::SPHERICAL;
				break;
			default:
				VERBOSE("error: unknown model %u of camera %u of platform %u", (unsigned)itCamera.model, platform.cameras.size()-1, platforms.size()-1);
				return false;
			}
			if (camera.model != CameraModelType::BROWN && !itCamera.IsNormalized()) {
				// normalize K
				ASSERT(itCamera.HasResolution());
				camera.K = camera.GetScaledK(REAL(1)/Camera::GetNormalizationScale(itCamera.width, itCamera.height));
			}
			DEBUG_EXTRA("Camera model loaded: platform %u; camera %2u; f %.3fx%.3f; poses %u", platforms.size()-1, platform.cameras.size()-1, camera.K(0,0), camera.K(1,1), itPlatform.poses.size());
		}
		ASSERT(platform.cameras.size() == itPlatform.cameras.size());
		platform.poses.reserve((uint32_t)itPlatform.poses.size());
		for (const Interface::Platform::Pose& itPose: itPlatform.poses) {
			Platform::Pose& pose = platform.poses.emplace_back();
			pose.R = itPose.R;
			pose.C = itPose.C;
		}
		ASSERT(platform.poses.size() == itPlatform.poses.size());
	}
	ASSERT(platforms.size() == obj.platforms.size());
	if (platforms.empty())
		return false;

	// import images
	nCalibratedImages = 0;
	size_t nTotalPixels(0);
	ASSERT(!obj.images.empty());
	images.reserve((uint32_t)obj.images.size());
	for (const Interface::Image& image: obj.images) {
		const uint32_t ID(images.size());
		Image& imageData = images.emplace_back();
		imageData.ID = (image.ID == NO_ID ? ID : image.ID);
		imageData.name = image.name;
		Util::ensureUnifySlash(imageData.name);
		imageData.name = MAKE_PATH_FULL(WORKING_FOLDER_FULL, imageData.name);
		if (!image.maskName.empty()) {
			imageData.maskName = image.maskName;
			Util::ensureUnifySlash(imageData.maskName);
			imageData.maskName = MAKE_PATH_FULL(WORKING_FOLDER_FULL, imageData.maskName);
		}
		imageData.platformID = image.platformID;
		imageData.cameraID = image.cameraID;
		imageData.poseID = image.poseID;
		if ((image.platformID != NO_ID && image.platformID >= obj.platforms.size()) ||
			(image.cameraID != NO_ID && (image.platformID == NO_ID || image.cameraID >= obj.platforms[image.platformID].cameras.size()))) {
			VERBOSE("error: invalid camera for image '%s'", image.name.c_str());
			return false;
		}
		if (imageData.poseID == NO_ID) {
			DEBUG_EXTRA("warning: uncalibrated image '%s'", image.name.c_str());
			continue;
		}
		if (image.platformID == NO_ID || image.cameraID == NO_ID ||
			image.poseID >= obj.platforms[image.platformID].poses.size()) {
			VERBOSE("error: invalid camera or pose for image '%s'", image.name.c_str());
			return false;
		}
		// init camera
		const Interface::Platform::Camera& camera = obj.platforms[image.platformID].cameras[image.cameraID];
		if (camera.HasResolution()) {
			// use stored resolution
			imageData.width = camera.width;
			imageData.height = camera.height;
			imageData.scale = 1;
		} else {
			// read image header for resolution
			if (!imageData.ReloadImage(platforms, 0, false))
				return false;
		}
		imageData.UpdateCamera(platforms);
		if (imageData.IsSpherical()) {
			// an equirectangular camera has no free intrinsics: its K is the angular K of the image size
			const Spherical<REAL> model(Spherical<REAL>::FromSize((int)imageData.width, (int)imageData.height));
			const KMatrix& K = imageData.camera.K;
			if (ABS(K(0,0)-model.fx) > model.fx*1e-3 || ABS(K(1,1)-model.fy) > model.fy*1e-3 ||
				ABS(K(0,2)-model.cx) > 1e-2 || ABS(K(1,2)-model.cy) > 1e-2 || K(0,1) != 0) {
				VERBOSE("error: spherical image '%s' (%ux%u) needs the equirectangular camera matrix of its size: fx %g, fy %g, cx %g, cy %g",
					image.name.c_str(), imageData.width, imageData.height, model.fx, model.fy, model.cx, model.cy);
				return false;
			}
		}
		// init neighbors
		imageData.neighbors.CopyOf(image.viewScores.data(), (uint32_t)image.viewScores.size());
		imageData.avgDepth = image.avgDepth;
		++nCalibratedImages;
		nTotalPixels += imageData.width * imageData.height;
		DEBUG_ULTIMATE("Image loaded %3u: %s", ID, Util::getFileNameExt(imageData.name).c_str());
	}
	if (images.size() < 2)
		return false;

	// import 3D points
	if ((!obj.verticesNormal.empty() && obj.verticesNormal.size() != obj.vertices.size()) ||
		(!obj.verticesColor.empty() && obj.verticesColor.size() != obj.vertices.size())) {
		VERBOSE("error: point attributes have different lengths in '%s'", fileName.c_str());
		return false;
	}
	if (!obj.vertices.empty()) {
		bool bValidWeights(false);
		pointcloud.points.resize(obj.vertices.size());
		pointcloud.pointViews.resize(obj.vertices.size());
		pointcloud.pointWeights.resize(obj.vertices.size());
		ObservationMapArr observationMaps;
		if (obj.HasObservations()) {
			pointcloud.pointObservations.resize(obj.vertices.size());
			observationMaps = ObservationMap::MakeMaps(images, platforms);
		}
		FOREACH(i, pointcloud.points) {
			const Interface::Vertex& vertex = obj.vertices[i];
			PointCloud::Point& point = pointcloud.points[i];
			point = vertex.X;
			PointCloud::ViewArr& views = pointcloud.pointViews[i];
			views.resize((PointCloud::ViewArr::IDX)vertex.views.size());
			PointCloud::WeightArr& weights = pointcloud.pointWeights[i];
			weights.resize((PointCloud::ViewArr::IDX)vertex.views.size());
			CLISTDEF0(PointCloud::ViewArr::IDX) indices(views.size());
			std::iota(indices.begin(), indices.end(), 0);
			std::sort(indices.begin(), indices.end(), [&](IndexArr::Type i0, IndexArr::Type i1) -> bool {
				return vertex.views[i0].imageID < vertex.views[i1].imageID;
			});
			ASSERT(vertex.views.size() >= 2);
			FOREACH(v, views) {
				const Interface::Vertex::View& view = vertex.views[indices[v]];
				if (view.imageID >= images.size() || !images[view.imageID].IsValid()) {
					VERBOSE("error: invalid image in views of point %u", (unsigned)i);
					return false;
				}
				views[v] = view.imageID;
				weights[v] = view.confidence;
				if (view.confidence != 0)
					bValidWeights = true;
			}
			if (obj.HasObservations()) {
				// observations in the frame of the camera, as the images are read
				PointCloud::ObservationArr& observations = pointcloud.pointObservations[i];
				observations.resize(views.size());
				views.ForEach([&](PointCloud::ViewArr::IDX v) {
					ASSERT(images[views[v]].IsValid());
					observations[v] = observationMaps[views[v]].FileToCamera(Point2f(vertex.views[indices[v]].x));
				});
			}
		}
		if (!bValidWeights)
			pointcloud.pointWeights.Release();
		if (!obj.verticesNormal.empty()) {
			ASSERT(obj.vertices.size() == obj.verticesNormal.size());
			pointcloud.normals.CopyOf((const Point3f*)&obj.verticesNormal[0].n, obj.vertices.size());
		}
		if (!obj.verticesColor.empty()) {
			ASSERT(obj.vertices.size() == obj.verticesColor.size());
			pointcloud.colors.CopyOf((const Pixel8U*)&obj.verticesColor[0].c, obj.vertices.size());
		}
	}

	// import region of interest
	obb.Set(Matrix3x3f(obj.obb.rot), Point3f(obj.obb.ptMin), Point3f(obj.obb.ptMax));

	// import transform
	transform = obj.transform;

	DEBUG_EXTRA("Scene loaded in interface format from '%s' (%s):\n"
				"\t%u images (%u calibrated) with a total of %.2f MPixels (%.2f MPixels/image)\n"
				"\t%u points, %u vertices, %u faces",
				Util::getFileNameExt(fileName).c_str(), TD_TIMER_GET_FMT().c_str(),
				images.size(), nCalibratedImages, (double)nTotalPixels/(1024.0*1024.0), (double)nTotalPixels/(1024.0*1024.0*nCalibratedImages),
				pointcloud.points.size(), mesh.vertices.size(), mesh.faces.size());
	return true;
} // LoadInterface

bool Scene::SaveInterface(const String& fileName, int version) const
{
	TD_TIMER_STARTD();
	// the versions before 8 hold pinhole cameras only
	if (version >= 0 && version < 8) {
		for (const Platform& platform: platforms) {
			for (const Platform::Camera& camera: platform.cameras) {
				if (camera.model != CameraModelType::PINHOLE) {
					VERBOSE("error: the interface version %d can not store the Brown or spherical cameras of the scene", version);
					return false;
				}
			}
		}
	}
	Interface obj;

	// export platforms
	obj.platforms.reserve(platforms.size());
	for (const Platform& platform: platforms) {
		Interface::Platform plat;
		plat.cameras.reserve(platform.cameras.size());
		for (const Platform::Camera& camera: platform.cameras) {
			Interface::Platform::Camera cam;
			cam.K = camera.K;
			cam.R = camera.R;
			cam.C = camera.C;
			cam.model = static_cast<uint8_t>(camera.model);
			if (camera.model == CameraModelType::BROWN) {
				// the lens of the image files, at their resolution
				cam.K = camera.lens.K;
				cam.width = (uint32_t)camera.lens.size.width;
				cam.height = (uint32_t)camera.lens.size.height;
				cam.params = BrownDistortionToParams(camera.lens.distortion);
			}
			plat.cameras.emplace_back(cam);
		}
		plat.poses.reserve(platform.poses.size());
		for (const Platform::Pose& pose: platform.poses) {
			Interface::Platform::Pose p;
			p.R = pose.R;
			p.C = pose.C;
			plat.poses.emplace_back(p);
		}
		obj.platforms.emplace_back(std::move(plat));
	}

	// export images
	obj.images.resize(images.size());
	FOREACH(i, images) {
		const Image& imageData = images[i];
		MVS::Interface::Image& image = obj.images[i];
		image.name = MAKE_PATH_REL(WORKING_FOLDER_FULL, imageData.name);
		if (!imageData.maskName.empty())
			image.maskName = MAKE_PATH_REL(WORKING_FOLDER_FULL, imageData.maskName);
		image.poseID = imageData.poseID;
		image.platformID = imageData.platformID;
		image.cameraID = imageData.cameraID;
		image.ID = imageData.ID;
		if (imageData.IsValid() && imageData.HasResolution()) {
			Interface::Platform& platform = obj.platforms[image.platformID];
			if (!platform.cameras[image.cameraID].HasResolution())
				platform.SetFullK(image.cameraID, imageData.camera.K, imageData.width, imageData.height);
		}
		image.viewScores = std::vector<MVS::Interface::Image::ViewScore>(imageData.neighbors.begin(), imageData.neighbors.end());
		image.avgDepth = imageData.avgDepth;
	}

	// export 3D points
	obj.vertices.resize(pointcloud.points.size());
	FOREACH(i, pointcloud.points) {
		const PointCloud::Point& point = pointcloud.points[i];
		const PointCloud::ViewArr& views = pointcloud.pointViews[i];
		MVS::Interface::Vertex& vertex = obj.vertices[i];
		ASSERT(sizeof(vertex.X.x) == sizeof(point.x));
		vertex.X = point;
		vertex.views.resize(views.size());
		views.ForEach([&](PointCloud::ViewArr::IDX v) {
			MVS::Interface::Vertex::View& view = vertex.views[v];
			view.imageID = views[v];
			view.confidence = (pointcloud.pointWeights.IsEmpty() ? 0.f : pointcloud.pointWeights[i][v]);
		});
	}
	if (!pointcloud.pointObservations.empty()) {
		ASSERT(pointcloud.pointObservations.size() == pointcloud.points.size());
		const ObservationMapArr observationMaps(ObservationMap::MakeMaps(images, platforms));
		FOREACH(i, pointcloud.points) {
			const PointCloud::ViewArr& views = pointcloud.pointViews[i];
			const PointCloud::ObservationArr& observations = pointcloud.pointObservations[i];
			ASSERT(observations.size() == views.size());
			MVS::Interface::Vertex& vertex = obj.vertices[i];
			views.ForEach([&](PointCloud::ViewArr::IDX v) {
				ASSERT(images[views[v]].IsValid());
				vertex.views[v].x = observationMaps[views[v]].CameraToFile(observations[v]);
			});
		}
		obj.flags |= Interface::HAS_OBSERVATIONS;
	}
	if (!pointcloud.normals.IsEmpty()) {
		obj.verticesNormal.resize(pointcloud.normals.size());
		FOREACH(i, pointcloud.normals) {
			const PointCloud::Normal& normal = pointcloud.normals[i];
			MVS::Interface::Normal& vertexNormal = obj.verticesNormal[i];
			vertexNormal.n = normal;
		}
	}
	if (!pointcloud.colors.IsEmpty()) {
		obj.verticesColor.resize(pointcloud.colors.size());
		FOREACH(i, pointcloud.colors) {
			const PointCloud::Color& color = pointcloud.colors[i];
			MVS::Interface::Color& vertexColor = obj.verticesColor[i];
			vertexColor.c = color;
		}
	}

	// export region of interest
	obj.obb.rot = Matrix3x3f(obb.m_rot);
	obj.obb.ptMin = Point3f((obb.m_pos-obb.m_ext).eval());
	obj.obb.ptMax = Point3f((obb.m_pos+obb.m_ext).eval());

	// export transform
	obj.transform = transform;

	// serialize out the current state
	if (!ARCHIVE::SerializeSave(obj, fileName, version>=0?uint32_t(version):MVSI_PROJECT_VER))
		return false;

	DEBUG_EXTRA("Scene saved in interface format to '%s' (%s):\n"
				"\t%u images (%u calibrated)\n"
				"\t%u points, %u vertices, %u faces",
				Util::getFileNameExt(fileName).c_str(), TD_TIMER_GET_FMT().c_str(),
				images.size(), nCalibratedImages,
				pointcloud.points.size(), mesh.vertices.size(), mesh.faces.size());
	return true;
} // SaveInterface
/*----------------------------------------------------------------*/


// load region-of-interest from a text file
bool Scene::LoadROI(const String& fileName)
{
	TD_TIMER_STARTD();

	std::ifstream fs(fileName);
	if (!fs)
		return false;
	// try to read OBB
	fs >> obb;
	if (fs.fail()) {
		// reset fs to the beginning position
		fs.clear();
		fs.seekg(0, std::ios::beg);
		// try to read AABB
		AABB3f box;
		fs >> box;
		if (fs.fail())
			return false;
		obb = OBB3f(box);
	}

	DEBUG_EXTRA("Region-of-interest loaded from file '%s' (%s)",
				fileName.c_str(), TD_TIMER_GET_FMT().c_str());
	return true;
} // LoadROI
/*----------------------------------------------------------------*/

// load depth-map and generate a Multi-View Stereo scene
bool Scene::LoadDMAP(const String& fileName)
{
	TD_TIMER_STARTD();

	// load depth-map data
	String imageFileName;
	IIndexArr IDs;
	cv::Size imageSize;
	Camera camera;
	Depth dMin, dMax;
	DepthMap depthMap;
	NormalMap normalMap;
	ConfidenceMap confMap;
	ViewsMap viewsMap;
	bool bSpherical;
	if (!ImportDepthDataRaw(fileName, imageFileName, IDs, imageSize, camera.K, camera.R, camera.C, dMin, dMax, depthMap, normalMap, confMap, viewsMap,
			HeaderDepthDataRaw::CONTENT_MASK, NULL, &bSpherical))
		return false;
	if (bSpherical)
		camera.model = CameraModelType::SPHERICAL; // K is the angular camera matrix, the depth the range

	// create image
	Platform& platform = platforms.AddEmpty();
	platform.name = _T("platform0");
	platform.cameras.emplace_back(camera.GetScaledK(REAL(1)/CameraIntern::GetNormalizationScale((uint32_t)imageSize.width,(uint32_t)imageSize.height)), RMatrix::IDENTITY, CMatrix::ZERO);
	platform.cameras.back().model = camera.model;
	platform.poses.emplace_back(Platform::Pose{camera.R, camera.C});
	Image& image = images.AddEmpty();
	image.name = MAKE_PATH_FULL(Util::getFullPath(Util::getFilePath(fileName)), imageFileName);
	image.platformID = 0;
	image.cameraID = 0;
	image.poseID = 0;
	image.ID = IDs.front();
	image.scale = 1;
	image.avgDepth = (dMin+dMax)/2;
	image.width = (uint32_t)imageSize.width;
	image.height = (uint32_t)imageSize.height;
	image.UpdateCamera(platforms);
	nCalibratedImages = 1;

	// load image pixels
	const Image8U3 imageDepth(DepthMap2Image(depthMap));
	Image8U3 imageColor;
	if (image.ReloadImageAtPreparedResolution(platforms))
		cv::resize(image.image, imageColor, depthMap.size());
	else
		imageColor = imageDepth;

	// create point-cloud
	camera.K = camera.GetScaledK(imageSize, depthMap.size());
	ASSERT(camera.model == image.camera.model);
	pointcloud.points.reserve(depthMap.area());
	pointcloud.pointViews.reserve(depthMap.area());
	pointcloud.colors.reserve(depthMap.area());
	if (!normalMap.empty())
		pointcloud.normals.reserve(depthMap.area());
	if (!confMap.empty())
		pointcloud.pointWeights.reserve(depthMap.area());
	for (int r=0; r<depthMap.rows; ++r) {
		for (int c=0; c<depthMap.cols; ++c) {
			const Depth depth = depthMap(r,c);
			if (depth <= 0)
				continue;
			pointcloud.points.emplace_back(camera.TransformPointI2W(Point2(c,r), depth));
			pointcloud.pointViews.emplace_back(PointCloud::ViewArr{0});
			pointcloud.colors.emplace_back(imageColor(r,c));
			if (!normalMap.empty())
				pointcloud.normals.emplace_back(Cast<PointCloud::Normal::Type>(camera.R.t()*Cast<REAL>(normalMap(r,c))));
			if (!confMap.empty())
				pointcloud.pointWeights.emplace_back(PointCloud::WeightArr{confMap(r,c)});
		}
	}

	// replace color-image with depth-image
	image.image = imageDepth;
	cv::resize(image.image, image.image, imageSize);

	#if TD_VERBOSE != TD_VERBOSE_OFF
	if (VERBOSITY_LEVEL > 2) {
		ExportDepthMap(ComposeDepthFilePath(image.ID, "png"), depthMap);
		ExportConfidenceMap(ComposeDepthFilePath(image.ID, "conf.png"), confMap);
		ExportPointCloud(ComposeDepthFilePath(image.ID, "ply"), image, depthMap, normalMap);
		if (VERBOSITY_LEVEL > 4) {
			ExportNormalMap(ComposeDepthFilePath(image.ID, "normal.png"), normalMap);
			confMap.Save(ComposeDepthFilePath(image.ID, "conf.pfm"));
		}
	}
	#endif

	DEBUG_EXTRA("Scene loaded from depth-map format - %dx%d size, %.2f%% coverage (%s):\n"
		"\t1 images (%u neighbors, %.2f FOV) with a total of %.2f MPixels (%.2f MPixels/image)\n"
		"\t%u points, 0 lines",
		depthMap.width(), depthMap.height(), 100.0*pointcloud.GetSize()/depthMap.area(), TD_TIMER_GET_FMT().c_str(),
		IDs.size()-1, R2D(image.ComputeFOV()), (double)image.image.area()/(1024.0*1024.0), (double)image.image.area()/(1024.0*1024.0*nCalibratedImages),
		pointcloud.GetSize());
	return true;
} // LoadDMAP
/*----------------------------------------------------------------*/

// load a text list of views and their neighbors and assign them to the scene images;
// each line store the view ID followed by the 3+ closest view IDs, ordered in decreasing overlap:
//
// <cam-id> <neighbor-cam-id-0> <neighbor-cam-id-1> <neighbor-cam-id-2> <...>
//
// for example:
// 0 1 2 3 4
// 1 0 2 3 4
// 2 1 3 0 4
// ...
bool Scene::LoadViewNeighbors(const String& fileName)
{
	TD_TIMER_STARTD();

	// parse image list
	SML smlImages(_T("ImageNeighbors"));
	smlImages.Load(fileName);
	ASSERT(smlImages.GetArrChildren().size() <= 1);

	// fetch image IDs list
	size_t argc;
	for (SML::const_iterator it=smlImages.begin(); it!=smlImages.end(); ++it) {
		// parse image element
		CAutoPtrArr<LPSTR> argv(Util::CommandLineToArgvA(it->second.val, argc));
		if (argc > 0 && argv[0][0] == _T('#'))
			continue;
		if (argc < 2) {
			VERBOSE("Invalid image IDs list: %s", it->second.val.c_str());
			continue;
		}
		// add neighbors to this image
		const IIndex ID(String::FromString<IIndex>(argv[0], NO_ID));
		ASSERT(ID != NO_ID);
		Image& imageData = images[ID];
		imageData.neighbors.resize(static_cast<IIndex>(argc-1));
		FOREACH(i, imageData.neighbors) {
			const IIndex nID(String::FromString<IIndex>(argv[i+1], NO_ID));
			ASSERT(nID != NO_ID);
			imageData.neighbors[i] = ViewScore{nID, 0, 1.f, D2R(15.f), 0.5f, 2.f+(argc-i)*0.5f};
		}
	}

	DEBUG_EXTRA("View neighbors list loaded (%s)", TD_TIMER_GET_FMT().c_str());
	return true;
} // LoadViewNeighbors
bool Scene::SaveViewNeighbors(const String& fileName) const
{
	ASSERT(ImagesHaveNeighbors());

	TD_TIMER_STARTD();

	File file(fileName, File::WRITE, File::CREATE | File::TRUNCATE);
	if (!file.isOpen()) {
		VERBOSE("error: unable to write file '%s'", fileName.c_str());
		return false;
	}
	FOREACH(ID, images) {
		const Image& imageData = images[ID];
		file.print("%u", ID);
		for (const ViewScore& neighbor: imageData.neighbors)
			file.print(" %u", neighbor.ID);
		file.print("\n");
	}

	DEBUG_EXTRA("View neighbors list saved (%s)", TD_TIMER_GET_FMT().c_str());
	return true;
} // SaveViewNeighbors
/*----------------------------------------------------------------*/

// try to load known point-cloud or mesh files
bool Scene::Import(const String& fileName)
{
	const String ext(Util::getFileExt(fileName).ToLower());
	if (ext == _T(".dmap")) {
		// import point-cloud from dmap file
		Release();
		return LoadDMAP(fileName);
	}
	if (ext == _T(".obj")) {
		// import mesh from obj file
		return mesh.Load(fileName);
	}
	if (ext == _T(".ply") || ext == _T(".gltf") || ext == _T(".glb")) {
		// import point-cloud/mesh from ply/gltf file
		if (mesh.Load(fileName))
			return true;
		return pointcloud.Load(fileName);
	}
	return false;
} // Import
/*----------------------------------------------------------------*/

Scene::SCENE_TYPE Scene::Load(const String& fileName, bool bImport)
{
	TD_TIMER_STARTD();
	Release();

	#ifdef _USE_BOOST
	// open the input stream
	std::ifstream fs(fileName, std::ios::in | std::ios::binary);
	if (!fs.is_open()) {
		VERBOSE("error: unable to open file '%s'", fileName.c_str());
		return SCENE_NA;
	}
	// load project header ID
	char szHeader[4];
	fs.read(szHeader, 4);
	if (!fs || _tcsncmp(szHeader, PROJECT_ID, 4) != 0) {
		fs.close();
		if (bImport && Import(fileName))
			return SCENE_IMPORT;
		if (LoadInterface(fileName))
			return SCENE_INTERFACE;
		VERBOSE("error: invalid project");
		return SCENE_NA;
	}
	// load project version
	uint32_t nVer = 0;
	fs.read((char*)&nVer, sizeof(uint32_t));
	if (!fs || nVer != PROJECT_VER) {
		VERBOSE("error: project saved by a different version (stream version %u, expected %u): "
			"regenerate it or exchange the scene in the interface format", nVer, PROJECT_VER);
		return SCENE_NA;
	}
	// load stream type
	uint32_t nType;
	fs.read((char*)&nType, sizeof(uint32_t));
	// skip reserved bytes
	uint64_t nReserved;
	fs.read((char*)&nReserved, sizeof(uint64_t));
	// serialize in the current state
	if (!fs || !SerializeLoad(*this, fs, (ARCHIVE_TYPE)nType)) {
		VERBOSE("error: unable to load project data");
		return SCENE_NA;
	}
	// init images
	nCalibratedImages = 0;
	size_t nTotalPixels(0);
	FOREACH(ID, images) {
		Image& imageData = images[ID];
		if (imageData.poseID == NO_ID)
			continue;
		imageData.UpdateCamera(platforms);
		++nCalibratedImages;
		nTotalPixels += imageData.width * imageData.height;
	}
	DEBUG_EXTRA("Scene loaded (%s):\n"
				"\t%u images (%u calibrated) with a total of %.2f MPixels (%.2f MPixels/image)\n"
				"\t%u points, %u vertices, %u faces",
				TD_TIMER_GET_FMT().c_str(),
				images.GetSize(), nCalibratedImages, (double)nTotalPixels/(1024.0*1024.0), (double)nTotalPixels/(1024.0*1024.0*nCalibratedImages),
				pointcloud.points.GetSize(), mesh.vertices.GetSize(), mesh.faces.GetSize());
	return SCENE_MVS;
	#else
	if (bImport && Import(fileName))
		return SCENE_IMPORT;
	if (LoadInterface(fileName))
		return SCENE_INTERFACE;
	return SCENE_NA;
	#endif
} // Load

bool Scene::UndistortImages(const String& folder, const String& extension)
{
	ASSERT(!folder.empty() && !extension.empty() && extension[0] == '.');
	TD_TIMER_STARTD();
	String outputDir(folder);
	Util::ensureValidFolderPath(outputDir); // created by the first image written
	int failures(0), undistorted(0);
	#ifdef _USE_OPENMP
	#pragma omp parallel for schedule(dynamic) reduction(+:failures,undistorted)
	#endif
	for (int ID = 0; ID < (int)images.size(); ++ID) {
		Image& imageData = images[ID];
		const Platform::Camera& platformCamera = imageData.GetPlatformCamera(platforms);
		if (platformCamera.model != CameraModelType::BROWN)
			continue;
		// the maps of the image loader, so the files hold the pixels every consumer saw so far
		const CameraLens& lens = platformCamera.lens;
		const std::shared_ptr<const CameraUndistortMaps> maps(GetCameraUndistortMaps(lens.K, lens.distortion, lens.size));
		const String fileName(outputDir + String::FormatString("%05u_", (unsigned)ID) + Util::getFileName(imageData.name) + extension);
		if (!maps->RemapFile(imageData.name, fileName, cv::INTER_CUBIC)) {
			// an unposed image that can not be undistorted is only left out
			if (imageData.IsValid())
				++failures;
			continue;
		}
		const String maskFileName(imageData.GetMaskFileName());
		if (File::access(maskFileName)) {
			const String undistortedMaskFileName(Util::getFileFullName(fileName) + ".mask.png");
			if (!maps->RemapFile(maskFileName, undistortedMaskFileName, cv::INTER_NEAREST, false, true)) {
				++failures;
				continue;
			}
			if (!imageData.maskName.empty())
				imageData.maskName = undistortedMaskFileName;
		}
		imageData.name = fileName;
		++undistorted;
	}
	if (failures > 0)
		return false;
	// the cameras describe the undistorted files: their K already is the undistorted one
	for (Platform& platform : platforms) {
		for (Platform::Camera& camera : platform.cameras) {
			if (camera.model != CameraModelType::BROWN)
				continue;
			camera.model = CameraModelType::PINHOLE;
			camera.lens = CameraLens();
		}
	}
	for (Image& imageData : images)
		if (imageData.IsValid())
			imageData.UpdateCamera(platforms);
	DEBUG("Undistorted %d images into '%s' (%s)", undistorted, outputDir.c_str(), TD_TIMER_GET_FMT().c_str());
	return true;
} // UndistortImages

bool Scene::Save(const String& fileName, ARCHIVE_TYPE type) const
{
	TD_TIMER_STARTD();
	// save using MVS interface if requested
	if (type == ARCHIVE_MVS) {
		if (mesh.IsEmpty())
			return SaveInterface(fileName);
		type = ARCHIVE_DEFAULT;
	}
	#ifdef _USE_BOOST
	// open the output stream
	std::ofstream fs(fileName, std::ios::out | std::ios::binary);
	if (!fs.is_open())
		return false;
	// save project ID
	fs.write(PROJECT_ID, 4);
	// save project version
	const uint32_t nVer(PROJECT_VER);
	fs.write((const char*)&nVer, sizeof(uint32_t));
	// save stream type
	const uint32_t nType = type;
	fs.write((const char*)&nType, sizeof(uint32_t));
	// reserve some bytes
	const uint64_t nReserved = 0;
	fs.write((const char*)&nReserved, sizeof(uint64_t));
	// serialize out the current state
	if (!SerializeSave(*this, fs, type))
		return false;
	DEBUG_EXTRA("Scene saved (%s):\n"
				"\t%u images (%u calibrated)\n"
				"\t%u points, %u vertices, %u faces",
				TD_TIMER_GET_FMT().c_str(),
				images.GetSize(), nCalibratedImages,
				pointcloud.points.GetSize(), mesh.vertices.GetSize(), mesh.faces.GetSize());
	return true;
	#else
	return false;
	#endif
} // Save
/*----------------------------------------------------------------*/


// export all estimated cameras in a MeshLab MLP project as raster layers
bool Scene::ExportCamerasMLP(const String& fileName, const String& fileNameScene) const
{
	static const char mlp_header[] =
		"<!DOCTYPE MeshLabDocument>\n"
		"<MeshLabProject>\n"
		" <MeshGroup>\n"
		"  <MLMesh label=\"%s\" filename=\"%s\">\n"
		"   <MLMatrix44>\n"
		"1 0 0 0 \n"
		"0 1 0 0 \n"
		"0 0 1 0 \n"
		"0 0 0 1 \n"
		"   </MLMatrix44>\n"
		"  </MLMesh>\n"
		" </MeshGroup>\n";
	static const char mlp_raster_pos[] =
		"  <MLRaster label=\"%s\">\n"
		"   <VCGCamera TranslationVector=\"%0.6g %0.6g %0.6g 1\"";
	static const char mlp_raster_cam[] =
		" LensDistortion=\"0 0\""
		" ViewportPx=\"%u %u\""
		" PixelSizeMm=\"1 %.10g\""
		" FocalMm=\"%0.4f\""
		" CenterPx=\"%0.4f %0.4f\"";
	static const char mlp_raster_rot[] =
		" RotationMatrix=\"%0.6g %0.6g %0.6g 0 %0.6g %0.6g %0.6g 0 %0.6g %0.6g %0.6g 0 0 0 0 1\"/>\n"
		"   <Plane semantic=\"\" fileName=\"%s\"/>\n"
		"  </MLRaster>\n";

	Util::ensureFolder(fileName);
	File f(fileName, File::WRITE, File::CREATE | File::TRUNCATE);

	if (!f.isOpen())
		return false;
	const String projectDir(MAKE_PATH_FULL(WORKING_FOLDER_FULL, Util::getFilePath(fileName)));
	// MeshLab resolves both mesh and raster paths relative to the project.
	const auto ProjectPath = [&](const String& path) {
		ASSERT(!path.empty());
		return MAKE_PATH_REL(projectDir, MAKE_PATH_FULL(WORKING_FOLDER_FULL, path));
	};
	const auto XmlAttribute = [](const String& value) {
		String escaped;
		escaped.reserve(value.size());
		for (const char c: value) {
			switch (c) {
			case '&': escaped += "&amp;"; break;
			case '<': escaped += "&lt;"; break;
			case '"': escaped += "&quot;"; break;
			default: escaped += c;
			}
		}
		return escaped;
	};
	// write MLP header containing the referenced PLY file
	f.print(mlp_header, XmlAttribute(Util::getFileName(fileNameScene)).c_str(), XmlAttribute(ProjectPath(fileNameScene)).c_str());

	// write the raster layers: MeshLab sees a pinhole camera, so a spherical image is left out, and the
	// image file of a BROWN camera is written undistorted onto the camera grid (the pixels the camera
	// describes) in the folder of the rasters
	const String rastersFolder(MAKE_PATH_FULL(WORKING_FOLDER_FULL, Util::getFileFullName(fileName)) + _T("_rasters") PATH_SEPARATOR_STR);
	unsigned nSkipped(0);
	f <<  " <RasterGroup>\n";
	FOREACH(i, images) {
		const Image& imageData = images[i];
		// skip invalid, uncalibrated or discarded images
		if (!imageData.IsValid())
			continue;
		if (imageData.IsSpherical()) {
			++nSkipped;
			continue;
		}
		String rasterName(imageData.name);
		if (imageData.IsUndistortedOnRead()) {
			Image8U3 pixels;
			if (imageData.ReadPixels(platforms, pixels) == NULL) {
				++nSkipped;
				continue;
			}
			if (pixels.size() != imageData.GetSize())
				cv::resize(pixels, pixels, imageData.GetSize(), 0, 0, cv::INTER_AREA);
			rasterName = rastersFolder + String::FormatString("%05u_", i) + Util::getFileNameExt(imageData.name);
			Util::ensureFolder(rasterName);
			if (!pixels.Save(rasterName)) {
				++nSkipped;
				continue;
			}
		}
		const Camera& camera = imageData.camera;
		f.print(mlp_raster_pos,
			XmlAttribute(Util::getFileName(imageData.name)).c_str(),
			-camera.C.x, -camera.C.y, -camera.C.z
		);
		f.print(mlp_raster_cam,
			imageData.width, imageData.height,
			camera.K(0,0)/camera.K(1,1), camera.K(0,0),
			camera.K(0,2), camera.K(1,2)
		);
		f.print(mlp_raster_rot,
			 camera.R(0,0),  camera.R(0,1),  camera.R(0,2),
			-camera.R(1,0), -camera.R(1,1), -camera.R(1,2),
			-camera.R(2,0), -camera.R(2,1), -camera.R(2,2),
			XmlAttribute(ProjectPath(rasterName)).c_str()
		);
	}
	f << " </RasterGroup>\n</MeshLabProject>\n";
	if (nSkipped > 0)
		DEBUG("warning: %u images left out of the MeshLab project: spherical or unreadable", nSkipped);

	return true;
} // ExportCamerasMLP

bool Scene::ExportLinesPLY(const String& fileName, const CLISTDEF0IDX(Line3f,uint32_t)& lines, const Pixel8U* colors, bool bBinary) {
	// a PLY file of vertices and edges: the two end points of each line and the edge joining them
	std::vector<Point3f> vertices(lines.size()*2);
	std::vector<uint32_t> edges(lines.size()*2);
	FOREACH(i, lines) {
		const Line3f& line = lines[i];
		vertices[i*2+0] = Point3f(line.pt1);
		vertices[i*2+1] = Point3f(line.pt2);
		edges[i*2+0] = i*2+0;
		edges[i*2+1] = i*2+1;
	}
	ASSERT(!fileName.empty());
	Util::ensureFolder(fileName);
	PLY ply;
	if (!lines.empty()) {
		ply.AddElement("vertex", vertices.size(), {
			PLY::Scalar("x", &vertices[0].x, sizeof(Point3f)),
			PLY::Scalar("y", &vertices[0].y, sizeof(Point3f)),
			PLY::Scalar("z", &vertices[0].z, sizeof(Point3f))});
		PLY::Bindings edgeBindings{
			PLY::Scalar("vertex1", &edges[0], sizeof(uint32_t)*2),
			PLY::Scalar("vertex2", &edges[1], sizeof(uint32_t)*2)};
		if (colors) {
			edgeBindings.push_back(PLY::Scalar("red", &colors[0].r, sizeof(Pixel8U)));
			edgeBindings.push_back(PLY::Scalar("green", &colors[0].g, sizeof(Pixel8U)));
			edgeBindings.push_back(PLY::Scalar("blue", &colors[0].b, sizeof(Pixel8U)));
		}
		ply.AddElement("edge", lines.size(), std::move(edgeBindings));
	}
	return ply.Save(fileName, bBinary ? PLY::BINARY_LE : PLY::ASCII);
} // ExportLinesPLY
/*----------------------------------------------------------------*/

#pragma pop_macro("VERBOSE")
