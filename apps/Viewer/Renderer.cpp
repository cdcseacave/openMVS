/*
 * Renderer.cpp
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

#include "Common.h"
#include "Renderer.h"
#include "Scene.h"
#include "BoundingBoxEdit.h"

using namespace VIEWER;

namespace {

// Pack a 3D normal into GL_INT_2_10_10_10_REV (4 bytes/normal, OpenGL 3.3 Core).
inline uint32_t PackNormal_2_10_10_10_REV(const Point3f& n) {
	const float len = norm(n);
	const float inv = len > 1e-12f ? 1.f / len : 0.f;
	const auto quant = [](float v) -> uint32_t {
		return static_cast<uint32_t>(CLAMP(ROUND2INT(v * 511.f), -511, 511)) & 0x3FFu;
	};
	return quant(n.x * inv) | (quant(n.y * inv) << 10) | (quant(n.z * inv) << 20);
}

inline Point3f ShiftPoint(const Point3& p, const Eigen::Vector3d& origin) {
	if (origin.isZero(0.0))
		return Point3f(p);
	const Eigen::Vector3d shifted = Eigen::Vector3d(p) - origin;
	return Point3f(shifted.cast<float>().eval());
}

inline Point3f ShiftPoint(const Point3f& p, const Eigen::Vector3d& origin) {
	if (origin.isZero(0.0))
		return p;
	return ShiftPoint(Point3(p), origin);
}

// Compute vertex normals without cloning the mesh when only normals are missing.
void ComputeVertexNormalsInto(const MVS::Mesh& mesh, MVS::Mesh::NormalArr& outNormals) {
	outNormals.assign(mesh.vertices.size(), Point3f(0.f, 0.f, 0.f));
	for (const MVS::Mesh::Face& face : mesh.faces) {
		const Point3f& v0 = mesh.vertices[face[0]];
		const Point3f& v1 = mesh.vertices[face[1]];
		const Point3f& v2 = mesh.vertices[face[2]];
		const Point3f fn = (v1 - v0).cross(v2 - v0);
		outNormals[face[0]] += fn;
		outNormals[face[1]] += fn;
		outNormals[face[2]] += fn;
	}
	for (Point3f& n : outNormals) {
		const float len = norm(n);
		if (len > 1e-12f)
			n /= len;
		else
			n = Point3f(0.f, 0.f, 1.f);
	}
}

// Shift-aware look-at matrix (matches Camera::ComputeLookAtMatrix with double-precision origin subtraction).
Eigen::Matrix4d ComputeShiftedLookAt(const Camera& camera, const Eigen::Vector3d& origin) {
	const Eigen::Vector3d eye = camera.GetPosition() - origin;
	const Eigen::Vector3d center = camera.GetTarget() - origin;
	const Eigen::Vector3d up = camera.GetUp();
	const Eigen::Vector3d n = (center - eye).normalized();
	Eigen::Vector3d s = n.cross(up);
	if (s.squaredNorm() < 1e-12) {
		const Eigen::Vector3d fallback = std::abs(n.y()) < 0.9 ? Eigen::Vector3d::UnitY() : Eigen::Vector3d::UnitX();
		s = n.cross(fallback);
	}
	s.normalize();
	const Eigen::Vector3d v = s.cross(n);
	Eigen::Matrix4d m;
	m <<
		 s(0),  s(1),  s(2), -eye.dot(s),
		 v(0),  v(1),  v(2), -eye.dot(v),
		-n(0), -n(1), -n(2),  eye.dot(n),
		 0.0,   0.0,   0.0,   1.0;
	return m;
}

std::array<Point3, 4> ComputeCameraFrustumCorners(const MVS::Image& imageData, float depth) {
	Point3 imageCorners[4] = {
		Point3(0, 0, depth),
		Point3(imageData.width, 0, depth),
		Point3(imageData.width, imageData.height, depth),
		Point3(0, imageData.height, depth)
	};
	std::array<Point3, 4> worldCorners;
	for (int i = 0; i < 4; ++i)
		worldCorners[i] = imageData.camera.TransformPointI2W(imageCorners[i]);
	return worldCorners;
}

void AppendCameraGlyphLines(const MVS::Image& imageData, float depth, const Eigen::Vector3d& origin, std::vector<Point3f>& lines) {
	if (!imageData.IsSpherical()) {
		const Point3f center = ShiftPoint(imageData.camera.C, origin);
		const std::array<Point3, 4> corners = ComputeCameraFrustumCorners(imageData, depth);
		for (int j = 0; j < 4; ++j) {
			lines.push_back(center);
			lines.push_back(ShiftPoint(corners[j], origin));
		}
		for (int j = 0; j < 4; ++j) {
			lines.push_back(ShiftPoint(corners[j], origin));
			lines.push_back(ShiftPoint(corners[(j + 1) % 4], origin));
		}
		return;
	}
	constexpr int SEGMENTS = 48;
	const REAL radius = depth * 0.5f;
	for (int circle = 0; circle < 3; ++circle) {
		Point3f prev;
		for (int k = 0; k <= SEGMENTS; ++k) {
			const REAL angle = REAL(TWO_PI) * k / SEGMENTS;
			const REAL s = SIN(angle) * radius, c = COS(angle) * radius;
			const Point3f X = ShiftPoint(imageData.camera.TransformPointC2W(
				circle == 0 ? Point3(s, 0, c) : (circle == 1 ? Point3(0, s, c) : Point3(c, s, 0))), origin);
			if (k > 0) {
				lines.push_back(prev);
				lines.push_back(X);
			}
			prev = X;
		}
	}
}

uint32_t CreateCameraFrustumGeometry(
	const MVS::Image& imageData,
	float depth,
	bool showLookAt,
	const Pixel32F& centerColor,
	const Pixel32F& frustumColor,
	const Eigen::Vector3d& origin,
	std::vector<float>& vertices,
	std::vector<float>& colors,
	std::vector<uint32_t>& indices,
	size_t baseIndex)
{
	ASSERT(baseIndex == vertices.size() / 3);
	const Point3f center = ShiftPoint(imageData.camera.C, origin);
	vertices.insert(vertices.end(), { center.x, center.y, center.z });
	colors.insert(colors.end(), { centerColor.r, centerColor.g, centerColor.b });

	uint32_t numIndices = 0;
	if (imageData.IsSpherical()) {
		std::vector<Point3f> lines;
		AppendCameraGlyphLines(imageData, depth, origin, lines);
		for (const Point3f& X : lines) {
			indices.push_back(static_cast<uint32_t>(vertices.size() / 3));
			vertices.insert(vertices.end(), { X.x, X.y, X.z });
			colors.insert(colors.end(), { frustumColor.r, frustumColor.g, frustumColor.b });
		}
		numIndices += static_cast<uint32_t>(lines.size());
	} else {
		for (const Point3& wc : ComputeCameraFrustumCorners(imageData, depth)) {
			const Point3f s = ShiftPoint(wc, origin);
			vertices.insert(vertices.end(), { s.x, s.y, s.z });
			colors.insert(colors.end(), { frustumColor.r, frustumColor.g, frustumColor.b });
		}
		for (int j = 0; j < 4; ++j) {
			indices.push_back(static_cast<uint32_t>(baseIndex));
			indices.push_back(static_cast<uint32_t>(baseIndex + 1 + j));
		}
		for (int j = 0; j < 4; ++j) {
			indices.push_back(static_cast<uint32_t>(baseIndex + 1 + j));
			indices.push_back(static_cast<uint32_t>(baseIndex + 1 + ((j + 1) % 4)));
		}
		numIndices += 16;
	}
	if (!showLookAt)
		return numIndices;

	const uint32_t lookAtIndex = static_cast<uint32_t>(vertices.size() / 3);
	const Point2 pp = imageData.camera.GetPrincipalPoint();
	const Point3f worldPP = ShiftPoint(imageData.camera.TransformPointI2W(Point3(pp.x, pp.y, depth)), origin);
	vertices.insert(vertices.end(), { worldPP.x, worldPP.y, worldPP.z });
	colors.insert(colors.end(), { 0.f, 1.f, 0.f });

	const Point3f worldUp = ShiftPoint(imageData.camera.TransformPointI2W(Point3(pp.x, pp.y - imageData.height * 0.25f, depth)), origin);
	vertices.insert(vertices.end(), { worldUp.x, worldUp.y, worldUp.z });
	colors.insert(colors.end(), { 0.f, 0.f, 1.f });

	indices.push_back(static_cast<uint32_t>(baseIndex));
	indices.push_back(lookAtIndex);
	indices.push_back(lookAtIndex);
	indices.push_back(lookAtIndex + 1);
	return numIndices + 4;
}

template <typename OverlayMesh>
void SetupOverlayMesh(OverlayMesh& mesh, const std::vector<float>& vertices, const std::vector<uint32_t>& indices) {
	ASSERT(!vertices.empty() && vertices.size() % 5 == 0 && !indices.empty());
	mesh.indexCount = indices.size();
	mesh.vao = std::make_unique<VAO>();
	mesh.vbo = std::make_unique<VBO>(GL_ARRAY_BUFFER);
	mesh.ebo = std::make_unique<VBO>(GL_ELEMENT_ARRAY_BUFFER);
	mesh.vao->Bind();
	mesh.vbo->Bind();
	mesh.vbo->SetData(vertices);
	mesh.vao->EnableAttribute(0, 3, GL_FLOAT, GL_FALSE, 5 * sizeof(float), (void*)0);
	mesh.vao->EnableAttribute(1, 2, GL_FLOAT, GL_FALSE, 5 * sizeof(float), (void*)(3 * sizeof(float)));
	mesh.ebo->Bind();
	mesh.ebo->SetData(indices);
	mesh.vao->Unbind();
}

} // namespace

// Frustum extraction & AABB intersection
void Frustum::Extract(const Eigen::Matrix4f& vp) {
	const Eigen::RowVector4f r0 = vp.row(0);
	const Eigen::RowVector4f r1 = vp.row(1);
	const Eigen::RowVector4f r2 = vp.row(2);
	const Eigen::RowVector4f r3 = vp.row(3);
	planes[0] = (r3 + r0).transpose(); // left
	planes[1] = (r3 - r0).transpose(); // right
	planes[2] = (r3 + r1).transpose(); // bottom
	planes[3] = (r3 - r1).transpose(); // top
	planes[4] = (r3 + r2).transpose(); // near
	planes[5] = (r3 - r2).transpose(); // far
	for (Eigen::Vector4f& p : planes) {
		const float len = p.head<3>().norm();
		if (len > 1e-12f)
			p /= len;
	}
}

bool Frustum::Intersects(const AABB3f& box) const {
	if (box.IsEmpty())
		return true;
	for (const Eigen::Vector4f& p : planes) {
		const Eigen::Vector3f positive(
			p.x() >= 0.f ? box.ptMax.x() : box.ptMin.x(),
			p.y() >= 0.f ? box.ptMax.y() : box.ptMin.y(),
			p.z() >= 0.f ? box.ptMax.z() : box.ptMin.z());
		if (p.head<3>().dot(positive) + p.w() < 0.f)
			return false;
	}
	return true;
}

Renderer::Renderer() {
}

Renderer::~Renderer() {
	Release();
}

bool Renderer::Initialize() {
	try {
		// Pre-allocate uniform buffer objects once (binding points 0 and 1)
		viewProjectionUBO = std::make_unique<UBO>(0);
		viewProjectionUBO->Allocate(sizeof(ViewProjectionData));
		lightingUBO = std::make_unique<UBO>(1);
		lightingUBO->Allocate(sizeof(LightingData));

		CreateShaders();
		CreateBuffers();

		SetLighting(Eigen::Vector3f(0.f, 0.f, 1.f), 1.f, Eigen::Vector3f(1.f, 1.f, 1.f));

		GL_CHECK(glEnable(GL_PROGRAM_POINT_SIZE));
		GL_CHECK(glEnable(GL_MULTISAMPLE));
		GL_CHECK(glEnable(GL_DEPTH_TEST));
		GL_CHECK(glDepthFunc(GL_LESS));
		GL_CHECK(glDisable(GL_BLEND));
		GL_CHECK(glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA));
		GL_CHECK(glDisable(GL_CULL_FACE));
		GL_CHECK(glFrontFace(GL_CCW));
		return true;
	}
	catch (const std::exception& e) {
		DEBUG("Renderer initialization failed: %s", e.what());
		return false;
	}
}

void Renderer::Release() {
	Reset();
	if (edlEmptyVAO) {
		GL_CHECK(glDeleteVertexArrays(1, &edlEmptyVAO));
		edlEmptyVAO = 0;
	}
}

void Renderer::Reset() {
	selectionPrimitiveCount = 0;
	neighborSelectionPrimitiveCount = 0;
	boundsPrimitiveCount = 0;
	selectedGeomRevision = 0;
	selectedGeomLayerID = NO_ID;
	selectedSubMeshMaskHash = 0;
	selectedPointsDrawCount = 0;
	selectedFacesIndexCount = 0;
	lastFrameUsedLOD = false;

	layerResources.clear();
	layerOrder.clear();
	flatSubMeshes.clear();
	layerPassFilter.clear();
	sceneOrigin.setZero();

	ReleasePickerBuffers();
	ReleaseEDLBuffers();

	if (selectionVBO)
		selectionVBO->AllocateBuffer(0);
	if (boundsVBO)
		boundsVBO->AllocateBuffer(0);
	if (selectedPointsEBO)
		selectedPointsEBO->AllocateBuffer(0);
	if (selectedFacesEBO)
		selectedFacesEBO->AllocateBuffer(0);
}

bool Renderer::HasVisiblePointCloud(const Scene& sceneController) const {
	for (uint32_t id : layerOrder) {
		const Scene::Layer* layer = sceneController.GetLayerByID(id);
		if (!layer || !layer->visible)
			continue;
		const auto it = layerResources.find(id);
		if (it != layerResources.end() && it->second.pointCount > 0)
			return true;
	}
	return false;
}

Eigen::Matrix4d Renderer::BuildShiftedViewMatrix(const Camera& camera) const {
	return ComputeShiftedLookAt(camera, sceneOrigin);
}

void Renderer::RebuildFlatSubMeshList() {
	flatSubMeshes.clear();
	for (uint32_t id : layerOrder) {
		auto it = layerResources.find(id);
		if (it == layerResources.end())
			continue;
		const size_t n = it->second.submeshes.size();
		for (size_t i = 0; i < n; ++i)
			flatSubMeshes.push_back({ id, i });
	}
}

size_t Renderer::FindLayerFlatSubMeshBase(uint32_t layerID) const {
	for (size_t i = 0; i < flatSubMeshes.size(); ++i)
		if (flatSubMeshes[i].layerID == layerID)
			return i;
	return flatSubMeshes.size();
}

bool Renderer::IsSubMeshVisible(const Window& window, uint32_t /*layerID*/, size_t localIdx, size_t flatBaseIdx) const {
	if (window.meshSubMeshVisible.empty())
		return true;
	const size_t flatIdx = flatBaseIdx + localIdx;
	return flatIdx >= window.meshSubMeshVisible.size() || window.meshSubMeshVisible[flatIdx];
}

void Renderer::UploadLayerPoints(LayerGPUResources& res, const MVS::PointCloud& pointcloud,
	const PointConfidenceFilter& confFilter, bool hasConfidence)
{
	res.pointVAO.reset();
	res.pointPosVBO.reset();
	res.pointColorVBO.reset();
	res.pointNormalsVAO.reset();
	res.pointNormalVBO.reset();
	res.pointChunks.clear();
	res.chunkToOriginalPoint.clear();
	res.originalToChunkPoint.clear();
	res.pointCount = 0;
	res.hasPointNormals = false;
	res.confidenceWindow = confFilter.ShaderWindow();

	const size_t numPoints = pointcloud.points.size();
	if (numPoints == 0)
		return;

	const bool hasColors = pointcloud.colors.size() == numPoints;
	const bool hasNormals = pointcloud.normals.size() == numPoints;
	res.pointCount = numPoints;
	res.hasPointNormals = hasNormals;

	// Build spatial grid chunks for large clouds so frustum culling and interactive LOD stay fast
	const bool useChunks = numPoints > POINT_CHUNK_THRESHOLD;
	const bool shiftPositions = !sceneOrigin.isZero(0.0);
	std::vector<Point3f> shiftedPoints;
	if (useChunks || shiftPositions) {
		shiftedPoints.resize(numPoints);
		for (size_t i = 0; i < numPoints; ++i)
			shiftedPoints[i] = ShiftPoint(pointcloud.points[i], sceneOrigin);
	}
	const auto getShiftedPoint = [&](size_t idx) -> const Point3f& {
		return shiftedPoints.empty() ? pointcloud.points[idx] : shiftedPoints[idx];
	};

	std::vector<uint32_t> order;
	if (useChunks) {
		AABB3f fullBounds(true);
		for (size_t i = 0; i < numPoints; ++i)
			fullBounds.InsertFull(shiftedPoints[i]);
		const Point3f ext = fullBounds.GetSize();
		const float maxExt = MAXF(MAXF(ext.x, ext.y), MAXF(ext.z, 1e-6f));
		const int targetChunks = CLAMP(static_cast<int>(numPoints / 49152) + 1, 8, 512);
		const int gridDim = CLAMP(static_cast<int>(std::cbrt(static_cast<double>(targetChunks))), 2, 12);
		const float cellSize = maxExt / static_cast<float>(gridDim);
		const float invCell = 1.f / cellSize;

		std::unordered_map<uint32_t, std::vector<uint32_t>> cells;
		cells.reserve(static_cast<size_t>(gridDim * gridDim * gridDim));
		for (size_t i = 0; i < numPoints; ++i) {
			const Point3f& sp = shiftedPoints[i];
			const int ix = CLAMP(static_cast<int>((sp.x - fullBounds.ptMin.x()) * invCell), 0, gridDim - 1);
			const int iy = CLAMP(static_cast<int>((sp.y - fullBounds.ptMin.y()) * invCell), 0, gridDim - 1);
			const int iz = CLAMP(static_cast<int>((sp.z - fullBounds.ptMin.z()) * invCell), 0, gridDim - 1);
			const uint32_t key = static_cast<uint32_t>(ix | (iy << 8) | (iz << 16));
			cells[key].push_back(static_cast<uint32_t>(i));
		}

		order.reserve(numPoints);
		res.chunkToOriginalPoint.reserve(numPoints);
		res.originalToChunkPoint.assign(numPoints, NO_ID);

		for (auto& kv : cells) {
			auto& indices = kv.second;
			if (indices.empty())
				continue;
			// Deterministic LCG intra-chunk shuffle so drawing any prefix yields a uniform LOD sample
			uint32_t rng = kv.first * 2654435761u + 1u;
			for (size_t i = indices.size(); i > 1; --i) {
				rng = rng * 1664525u + 1013904223u;
				std::swap(indices[i - 1], indices[rng % i]);
			}
			PointChunk chunk;
			chunk.offset = order.size();
			chunk.count = indices.size();
			for (uint32_t origIdx : indices) {
				chunk.bounds.InsertFull(shiftedPoints[origIdx]);
				res.originalToChunkPoint[origIdx] = static_cast<uint32_t>(order.size());
				order.push_back(origIdx);
			}
			res.pointChunks.push_back(chunk);
		}
		res.chunkToOriginalPoint = order;
	} else {
		PointChunk chunk;
		chunk.offset = 0;
		chunk.count = numPoints;
		for (size_t i = 0; i < numPoints; ++i)
			chunk.bounds.InsertFull(getShiftedPoint(i));
		res.pointChunks.push_back(chunk);
	}

	// Upload positions (reusing single shift pass above)
	res.pointPosVBO = std::make_unique<VBO>(GL_ARRAY_BUFFER);
	if (useChunks) {
		std::vector<float> posBuf(numPoints * 3);
		for (size_t bi = 0; bi < numPoints; ++bi) {
			const Point3f& sp = shiftedPoints[order[bi]];
			posBuf[bi * 3 + 0] = sp.x;
			posBuf[bi * 3 + 1] = sp.y;
			posBuf[bi * 3 + 2] = sp.z;
		}
		res.pointPosVBO->SetData(posBuf);
	} else if (shiftPositions) {
		res.pointPosVBO->SetData(shiftedPoints[0].ptr(), numPoints * 3);
	} else {
		res.pointPosVBO->SetData(pointcloud.points[0].ptr(), numPoints * 3);
	}

	// Upload RGBA8 colors (RGB + quantized confidence in alpha)
	std::vector<uint8_t> colors(numPoints * 4);
	for (size_t bi = 0; bi < numPoints; ++bi) {
		const size_t src = useChunks ? order[bi] : bi;
		const Pixel8U& c = hasColors ? pointcloud.colors[src] : Pixel8U::WHITE;
		uint8_t* const rgba = colors.data() + bi * 4;
		rgba[0] = c.r;
		rgba[1] = c.g;
		rgba[2] = c.b;
		rgba[3] = hasConfidence ? confFilter.Quantize(PointConfidenceFilter::Confidence(pointcloud.pointWeights[src])) : uint8_t(0);
	}
	res.pointColorVBO = std::make_unique<VBO>(GL_ARRAY_BUFFER);
	res.pointColorVBO->SetData(colors);

	// Setup point cloud VAO (also used by picker_points.vert and geometryselection.vert)
	res.pointVAO = std::make_unique<VAO>();
	res.pointVAO->Bind();
	res.pointPosVBO->Bind();
	res.pointVAO->EnableAttribute(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), (void*)0);
	res.pointColorVBO->Bind();
	res.pointVAO->EnableAttribute(1, 4, GL_UNSIGNED_BYTE, GL_TRUE, 4 * sizeof(uint8_t), (void*)0);
	res.pointVAO->Unbind();

	// Optional packed 4-byte normals + instanced line VAO (8x smaller than 32 B/pt line buffers)
	if (hasNormals) {
		std::vector<uint32_t> packedNormals(numPoints);
		for (size_t bi = 0; bi < numPoints; ++bi) {
			const size_t src = useChunks ? order[bi] : bi;
			packedNormals[bi] = PackNormal_2_10_10_10_REV(pointcloud.normals[src]);
		}
		res.pointNormalVBO = std::make_unique<VBO>(GL_ARRAY_BUFFER);
		res.pointNormalVBO->SetData(packedNormals);

		res.pointNormalsVAO = std::make_unique<VAO>();
		res.pointNormalsVAO->Bind();
		res.SetPointNormalsAttributes(0);
		for (GLuint attribute = 0; attribute < 3; ++attribute)
			res.pointNormalsVAO->SetAttributeDivisor(attribute, 1);
		res.pointNormalsVAO->Unbind();
	}
}

void Renderer::UploadLayerMesh(LayerGPUResources& res, const MVS::Mesh& mesh) {
	res.meshVAO.reset();
	res.meshPosVBO.reset();
	res.meshNormalVBO.reset();
	res.meshTexCoordVBO.reset();
	res.meshEBO.reset();
	res.submeshes.clear();
	res.textures.clear();
	res.localToGlobalFace.clear();
	res.globalFaceToLocal.clear();
	res.globalFaceToSubMesh.clear();
	res.totalFaces = 0;

	if (mesh.IsEmpty() || mesh.faces.empty())
		return;

	const MVS::Mesh* directMesh = nullptr;
	MVS::Mesh::NormalArr computedNormals;
	std::vector<MVS::Mesh> ownedSubmeshes;
	MVS::Mesh::FaceIdxArr faceSubsetIndices;
	std::vector<uint32_t> faceSubmeshIndices;

	const bool hasAnyTexture = mesh.HasTexture();
	if (hasAnyTexture) {
		if (mesh.texturesDiffuse.size() > 1) {
			std::vector<MVS::Mesh> split = mesh.SplitMeshPerTextureBlob(&faceSubsetIndices);
			std::vector<uint32_t> texToSub(split.size(), NO_ID);
			for (size_t ti = 0; ti < split.size(); ++ti) {
				if (split[ti].IsEmpty())
					continue;
				MVS::Mesh converted;
				split[ti].ConvertTexturePerVertex(converted);
				texToSub[ti] = static_cast<uint32_t>(ownedSubmeshes.size());
				ownedSubmeshes.emplace_back(std::move(converted));
			}
			faceSubmeshIndices.resize(mesh.faces.size());
			FOREACH(fi, mesh.faces) {
				const uint32_t ti = mesh.GetFaceTextureIndex(fi);
				ASSERT(ti < texToSub.size() && texToSub[ti] != NO_ID);
				faceSubmeshIndices[fi] = texToSub[ti];
			}
		} else {
			MVS::Mesh converted;
			mesh.ConvertTexturePerVertex(converted);
			ownedSubmeshes.emplace_back(std::move(converted));
		}
	} else {
		directMesh = &mesh;
		if (mesh.vertexNormals.size() != mesh.vertices.size())
			ComputeVertexNormalsInto(mesh, computedNormals);
	}

	const size_t submeshCount = directMesh ? 1 : ownedSubmeshes.size();
	const auto getSubmesh = [&](size_t idx) -> const MVS::Mesh& {
		return directMesh ? *directMesh : ownedSubmeshes[idx];
	};

	size_t totalVertices = 0;
	size_t totalFaces = 0;
	for (size_t i = 0; i < submeshCount; ++i) {
		const MVS::Mesh& sm = getSubmesh(i);
		totalVertices += sm.vertices.size();
		totalFaces += sm.faces.size();
	}
	res.totalFaces = static_cast<uint32_t>(totalFaces);

	res.meshPosVBO = std::make_unique<VBO>(GL_ARRAY_BUFFER);
	res.meshPosVBO->AllocateBuffer(totalVertices * 3 * sizeof(float));
	res.meshNormalVBO = std::make_unique<VBO>(GL_ARRAY_BUFFER);
	res.meshNormalVBO->AllocateBuffer(totalVertices * sizeof(uint32_t));
	if (hasAnyTexture) {
		res.meshTexCoordVBO = std::make_unique<VBO>(GL_ARRAY_BUFFER);
		res.meshTexCoordVBO->AllocateBuffer(totalVertices * 2 * sizeof(float));
	}
	res.meshEBO = std::make_unique<VBO>(GL_ELEMENT_ARRAY_BUFFER);
	res.meshEBO->AllocateBuffer(totalFaces * 3 * sizeof(uint32_t));

	res.submeshes.reserve(submeshCount);
	res.localToGlobalFace.assign(mesh.faces.size(), NO_ID);
	res.globalFaceToLocal.assign(totalFaces, NO_ID);
	res.globalFaceToSubMesh.assign(totalFaces, NO_ID);

	std::vector<uint32_t> submeshFaceOffsets(submeshCount, 0);
	for (size_t i = 1; i < submeshCount; ++i)
		submeshFaceOffsets[i] = submeshFaceOffsets[i - 1] + static_cast<uint32_t>(getSubmesh(i - 1).faces.size());

	uint32_t vertexOffset = 0;
	uint32_t faceOffset = 0;
	for (size_t si = 0; si < submeshCount; ++si) {
		const MVS::Mesh& sm = getSubmesh(si);
		MeshSubMesh gpuSM;
		gpuSM.vertexOffset = vertexOffset;
		gpuSM.indexOffset = faceOffset * 3;
		gpuSM.faceCount = static_cast<uint32_t>(sm.faces.size());

		// Positions (shifted by sceneOrigin in double precision only when non-zero)
		if (!sceneOrigin.isZero(0.0)) {
			std::vector<float> posBuf(sm.vertices.size() * 3);
			for (size_t vi = 0; vi < sm.vertices.size(); ++vi) {
				const Point3f sp = ShiftPoint(sm.vertices[vi], sceneOrigin);
				posBuf[vi * 3 + 0] = sp.x;
				posBuf[vi * 3 + 1] = sp.y;
				posBuf[vi * 3 + 2] = sp.z;
				gpuSM.bounds.InsertFull(sp);
			}
			res.meshPosVBO->SetSubData(posBuf, static_cast<size_t>(vertexOffset) * 3);
		} else {
			for (const Point3f& v : sm.vertices)
				gpuSM.bounds.InsertFull(v);
			res.meshPosVBO->SetSubData(&sm.vertices[0].x, sm.vertices.size() * 3, static_cast<size_t>(vertexOffset) * 3);
		}

		// Packed normals (4 bytes/vertex, avoiding MVS::Mesh clones)
		MVS::Mesh::NormalArr localNormals;
		const MVS::Mesh::NormalArr* pNormals = nullptr;
		if (sm.vertexNormals.size() == sm.vertices.size()) {
			pNormals = &sm.vertexNormals;
		} else if (directMesh && computedNormals.size() == sm.vertices.size()) {
			pNormals = &computedNormals;
		} else {
			ComputeVertexNormalsInto(sm, localNormals);
			pNormals = &localNormals;
		}
		std::vector<uint32_t> packedNormals(sm.vertices.size());
		for (size_t vi = 0; vi < sm.vertices.size(); ++vi)
			packedNormals[vi] = PackNormal_2_10_10_10_REV((*pNormals)[vi]);
		res.meshNormalVBO->SetSubData(packedNormals, vertexOffset);

		// Texture coordinates (only uploaded when layer uses textures)
		if (hasAnyTexture) {
			MVS::Mesh::TexCoordArr normUVs;
			if (!sm.faceTexcoords.empty())
				sm.FaceTexcoordsNormalize(normUVs, false);
			else
				normUVs.resize(sm.vertices.size());
			res.meshTexCoordVBO->SetSubData(&normUVs[0].x, normUVs.size() * 2, static_cast<size_t>(vertexOffset) * 2);
		}

		// Upload un-shifted indices directly (base vertex handled by glDrawElementsBaseVertex)
		res.meshEBO->SetSubData(sm.faces[0].ptr(), sm.faces.size() * 3, static_cast<size_t>(faceOffset) * 3);

		if (sm.HasTexture()) {
			ASSERT(sm.texturesDiffuse.size() == 1);
			gpuSM.textureIndex = static_cast<uint32_t>(res.textures.size());
			Image& img = res.textures.emplace_back(static_cast<MVS::IIndex>(gpuSM.textureIndex));
			img.SetImageLoading();
			img.AssignImage(sm.texturesDiffuse.front());
			img.TransferImage();
		}

		for (uint32_t lf = 0; lf < gpuSM.faceCount; ++lf)
			res.globalFaceToSubMesh[faceOffset + lf] = static_cast<uint32_t>(si);
		res.submeshes.push_back(gpuSM);
		vertexOffset += static_cast<uint32_t>(sm.vertices.size());
		faceOffset += gpuSM.faceCount;
	}

	if (!faceSubsetIndices.empty()) {
		FOREACH(fi, faceSubsetIndices) {
			const uint32_t si = faceSubmeshIndices[fi];
			const uint32_t gf = submeshFaceOffsets[si] + faceSubsetIndices[fi];
			res.localToGlobalFace[fi] = gf;
			res.globalFaceToLocal[gf] = static_cast<uint32_t>(fi);
		}
	} else {
		for (uint32_t fi = 0; fi < static_cast<uint32_t>(mesh.faces.size()); ++fi) {
			res.localToGlobalFace[fi] = fi;
			res.globalFaceToLocal[fi] = fi;
		}
	}

	// Setup VAO with EBO bound inside VAO state so draws never re-bind EBO
	res.meshVAO = std::make_unique<VAO>();
	res.meshVAO->Bind();
	res.meshPosVBO->Bind();
	res.meshVAO->EnableAttribute(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), (void*)0);
	res.meshNormalVBO->Bind();
	res.meshVAO->EnableAttribute(1, 4, GL_INT_2_10_10_10_REV, GL_TRUE, sizeof(uint32_t), (void*)0);
	if (res.meshTexCoordVBO) {
		res.meshTexCoordVBO->Bind();
		res.meshVAO->EnableAttribute(2, 2, GL_FLOAT, GL_FALSE, 2 * sizeof(float), (void*)0);
	}
	res.meshEBO->Bind();
	res.meshVAO->Unbind();
}

void Renderer::UploadLayerCameras(LayerGPUResources& res, const MVS::Scene& scene, const ImageArr& images,
	float depth, bool displayDots, bool showLookAt, bool useJetColor, const Point3f& solidColor)
{
	res.cameraPointIndexCount = 0;
	res.cameraLineIndexCount = 0;
	res.uploadedCameraDepth = depth;
	res.uploadedCameraLookAt = showLookAt;
	res.uploadedCameraJet = useJetColor;
	res.uploadedCameraColor = solidColor;
	res.uploadedCameraDots = displayDots;

	if (images.empty()) {
		res.cameraVAO.reset();
		res.cameraVBO.reset();
		res.cameraColorVBO.reset();
		res.cameraEBO.reset();
		return;
	}

	std::vector<float> vertices;
	std::vector<float> colors;
	std::vector<uint32_t> pointIndices;
	std::vector<uint32_t> lineIndices;
	vertices.reserve(images.size() * 21);
	colors.reserve(images.size() * 21);
	pointIndices.reserve(images.size());
	lineIndices.reserve(images.size() * 20);

	const Pixel32F layerColor(solidColor.x, solidColor.y, solidColor.z);
	const size_t n = images.size();
	for (size_t i = 0; i < n; ++i) {
		const MVS::Image& img = scene.images[images[i].idx];
		if (!img.IsValid())
			continue;
		const size_t baseIndex = vertices.size() / 3;
		const Pixel32F camColor = useJetColor
			? Pixel32F::gray2color(n > 1 ? static_cast<float>(i) / static_cast<float>(n - 1) : 0.5f)
			: layerColor;
		if (displayDots) {
			const uint32_t baseIdx = static_cast<uint32_t>(baseIndex);
			const Point3f c = ShiftPoint(img.camera.C, sceneOrigin);
			vertices.insert(vertices.end(), { c.x, c.y, c.z });
			colors.insert(colors.end(), { camColor.r, camColor.g, camColor.b });
			pointIndices.push_back(baseIdx);
			if (showLookAt) {
				const Point2 pp = img.camera.GetPrincipalPoint();
				const Point3f wp = ShiftPoint(img.camera.TransformPointI2W(Point3(pp.x, pp.y, depth)), sceneOrigin);
				vertices.insert(vertices.end(), { wp.x, wp.y, wp.z });
				colors.insert(colors.end(), { 0.f, 1.f, 0.f });
				lineIndices.push_back(baseIdx);
				lineIndices.push_back(baseIdx + 1);
			}
		} else {
			(void)CreateCameraFrustumGeometry(img, depth, showLookAt, camColor, camColor, sceneOrigin, vertices, colors, lineIndices, baseIndex);
		}
	}

	if (vertices.empty())
		return;

	res.cameraPointIndexCount = pointIndices.size();
	res.cameraLineIndexCount = lineIndices.size();

	std::vector<uint32_t> combinedIndices;
	combinedIndices.reserve(pointIndices.size() + lineIndices.size());
	combinedIndices.insert(combinedIndices.end(), pointIndices.begin(), pointIndices.end());
	combinedIndices.insert(combinedIndices.end(), lineIndices.begin(), lineIndices.end());

	if (!res.cameraVAO) {
		res.cameraVAO = std::make_unique<VAO>();
		res.cameraVBO = std::make_unique<VBO>(GL_ARRAY_BUFFER);
		res.cameraColorVBO = std::make_unique<VBO>(GL_ARRAY_BUFFER);
		res.cameraEBO = std::make_unique<VBO>(GL_ELEMENT_ARRAY_BUFFER);
		res.cameraVAO->Bind();
		res.cameraVBO->Bind();
		res.cameraVAO->EnableAttribute(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), (void*)0);
		res.cameraColorVBO->Bind();
		res.cameraVAO->EnableAttribute(1, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), (void*)0);
		res.cameraEBO->Bind();
		res.cameraVAO->Unbind();
	}
	res.cameraVBO->SetData(vertices);
	res.cameraColorVBO->SetData(colors);
	res.cameraEBO->SetData(combinedIndices);
}

void Renderer::SyncLayers(const Scene& sceneController, const Window& window, bool forceRebuild) {
	// Establish or update the double-precision scene origin for georeferenced scenes (UTM/ECEF)
	AABB3f totalBounds(true);
	for (const Scene::Layer& layer : sceneController.GetLayers()) {
		if (!layer.renderBounds.IsEmpty())
			totalBounds.Insert(layer.renderBounds);
	}
	const Eigen::Vector3d prevOrigin = sceneOrigin;
	Eigen::Vector3d center(0.0, 0.0, 0.0);
	if (!totalBounds.IsEmpty())
		center = totalBounds.GetCenter().cast<double>();
	const Eigen::Vector3d desiredOrigin = center.norm() > 1e3 ? center : Eigen::Vector3d::Zero();
	if (forceRebuild || layerResources.empty() ||
		(desiredOrigin.isZero(0.0) && !sceneOrigin.isZero(0.0)) ||
		(!desiredOrigin.isZero(0.0) && (desiredOrigin - sceneOrigin).norm() > 1e3)) {
		sceneOrigin = desiredOrigin;
	}
	const bool originChanged = !(sceneOrigin - prevOrigin).isZero(1e-6);

	// Remove GPU resources for deleted layers
	std::unordered_set<uint32_t> aliveIDs;
	layerOrder.clear();
	for (const Scene::Layer& layer : sceneController.GetLayers()) {
		aliveIDs.insert(layer.id);
		layerOrder.push_back(layer.id);
	}
	for (auto it = layerResources.begin(); it != layerResources.end(); ) {
		if (aliveIDs.find(it->first) == aliveIDs.end())
			it = layerResources.erase(it);
		else
			++it;
	}

	const float camDepth = window.GetCamera().GetSceneDistance() * window.cameraSize;
	const bool displayDots = window.cameraDisplayType == Window::CAMERA_DISPLAY_DOT;
	const bool showLookAt = window.showCameraLookAt;

	// Upload only new, modified, or forced layers
	for (const Scene::Layer& layer : sceneController.GetLayers()) {
		LayerGPUResources& res = layerResources[layer.id];
		const bool geomStale = forceRebuild ||
			res.layerID != layer.id ||
			res.uploadedRevision != layer.revision ||
			!(res.uploadedOrigin - sceneOrigin).isZero(1e-6);

		if (geomStale) {
			res.layerID = layer.id;
			res.uploadedRevision = layer.revision;
			res.uploadedOrigin = sceneOrigin;
			UploadLayerPoints(res, layer.scene.pointcloud, layer.pointConfidence, layer.HasPointConfidence());
			UploadLayerMesh(res, layer.scene.mesh);
			// Invalidate selection cache if active layer changed geometry
			if (layer.id == selectedGeomLayerID)
				selectedGeomRevision = 0;
		} else {
			res.confidenceWindow = layer.pointConfidence.ShaderWindow();
		}

		const bool camStale = geomStale ||
			ABS(res.uploadedCameraDepth - camDepth) > 1e-6f ||
			res.uploadedCameraLookAt != showLookAt ||
			res.uploadedCameraJet != layer.useCameraJetColor ||
			res.uploadedCameraColor != layer.cameraColor ||
			res.uploadedCameraDots != displayDots;
		if (camStale)
			UploadLayerCameras(res, layer.scene, layer.images, camDepth, displayDots, showLookAt, layer.useCameraJetColor, layer.cameraColor);
	}

	RebuildFlatSubMeshList();
	if (originChanged) {
		if (const Scene::Layer* active = sceneController.GetActiveLayer())
			UploadBounds(active->scene);
		UploadSelection(window);
	}
}

void Renderer::SetPointConfidence(uint32_t layerID, const PointConfidenceFilter& filter) {
	auto it = layerResources.find(layerID);
	if (it != layerResources.end())
		it->second.confidenceWindow = filter.ShaderWindow();
}

void Renderer::UploadCameras(const Window& window) {
	const Scene& sceneController = window.GetScene();
	const float camDepth = window.GetCamera().GetSceneDistance() * window.cameraSize;
	const bool displayDots = window.cameraDisplayType == Window::CAMERA_DISPLAY_DOT;
	const bool showLookAt = window.showCameraLookAt;
	for (const Scene::Layer& layer : sceneController.GetLayers()) {
		auto it = layerResources.find(layer.id);
		if (it == layerResources.end())
			continue;
		UploadLayerCameras(it->second, layer.scene, layer.images, camDepth, displayDots, showLookAt, layer.useCameraJetColor, layer.cameraColor);
	}
}

void Renderer::CreateShaders() {
	pointCloudShader = std::make_unique<Shader>(
		#include "shaders/pointcloud.vert"
		,
		#include "shaders/pointcloud.frag"
	);
	pointCloudNormalsShader = std::make_unique<Shader>(
		#include "shaders/pointcloudnormals.vert"
		,
		#include "shaders/pointcloudnormals.frag"
	);
	meshShader = std::make_unique<Shader>(
		#include "shaders/mesh.vert"
		,
		#include "shaders/mesh.frag"
	);
	meshTexturedShader = std::make_unique<Shader>(
		#include "shaders/meshtextured.vert"
		,
		#include "shaders/meshtextured.frag"
	);
	geometrySelectionShader = std::make_unique<Shader>(
		#include "shaders/geometryselection.vert"
		,
		#include "shaders/geometryselection.frag"
	);
	cameraShader = std::make_unique<Shader>(
		#include "shaders/camera.vert"
		,
		#include "shaders/camera.frag"
	);
	imageOverlayShader = std::make_unique<Shader>(
		#include "shaders/imageoverlay.vert"
		,
		#include "shaders/imageoverlay.frag"
	);
	selectionShader = std::make_unique<Shader>(
		#include "shaders/selection.vert"
		,
		#include "shaders/selection.frag"
	);
	selectionOverlayShader = std::make_unique<Shader>(
		#include "shaders/selectionoverlay.vert"
		,
		#include "shaders/selectionoverlay.frag"
	);
	pickerMeshShader = std::make_unique<Shader>(
		#include "shaders/picker_mesh.vert"
		,
		#include "shaders/picker_mesh.frag"
	);
	pickerPointsShader = std::make_unique<Shader>(
		#include "shaders/picker_points.vert"
		,
		#include "shaders/picker_points.frag"
	);
	boundsShader = std::make_unique<Shader>(
		#include "shaders/bounds.vert"
		,
		#include "shaders/bounds.frag"
	);
	axesShader = std::make_unique<Shader>(
		#include "shaders/axes.vert"
		,
		#include "shaders/axes.frag"
	);
	gizmoShader = std::make_unique<Shader>(
		#include "shaders/gizmo.vert"
		,
		#include "shaders/gizmo.frag"
	);
	edlShader = std::make_unique<Shader>(
		#include "shaders/edl.vert"
		,
		#include "shaders/edl.frag"
	);

	// Set constant sampler texture units once at init
	meshTexturedShader->Use();
	meshTexturedShader->SetInt("diffuseTexture", 0);
	imageOverlayShader->Use();
	imageOverlayShader->SetInt("overlayTexture", 0);
	edlShader->Use();
	edlShader->SetInt("colorTex", 0);
	edlShader->SetInt("depthTex", 1);

	// Bind UBOs to shaders once
	viewProjectionUBO->BindToShader(*pointCloudShader, "ViewProjection");
	viewProjectionUBO->BindToShader(*pointCloudNormalsShader, "ViewProjection");
	viewProjectionUBO->BindToShader(*meshShader, "ViewProjection");
	viewProjectionUBO->BindToShader(*meshTexturedShader, "ViewProjection");
	viewProjectionUBO->BindToShader(*geometrySelectionShader, "ViewProjection");
	viewProjectionUBO->BindToShader(*cameraShader, "ViewProjection");
	viewProjectionUBO->BindToShader(*imageOverlayShader, "ViewProjection");
	viewProjectionUBO->BindToShader(*selectionShader, "ViewProjection");
	viewProjectionUBO->BindToShader(*boundsShader, "ViewProjection");
	viewProjectionUBO->BindToShader(*gizmoShader, "ViewProjection");
	viewProjectionUBO->BindToShader(*pickerMeshShader, "ViewProjection");
	viewProjectionUBO->BindToShader(*pickerPointsShader, "ViewProjection");
	lightingUBO->BindToShader(*meshShader, "Lighting");
}

void Renderer::CreateBuffers() {
	SetupImageOverlayBuffers();
	SetupSelectionBuffers();
	SetupSelectionOverlayBuffers();
	SetupBoundsBuffers();
	SetupBBoxHandleBuffers();
	SetupAxesBuffers();
	SetupGizmoBuffers();
	selectedPointsEBO = std::make_unique<VBO>(GL_ELEMENT_ARRAY_BUFFER);
	selectedFacesEBO = std::make_unique<VBO>(GL_ELEMENT_ARRAY_BUFFER);
	GL_CHECK(glGenVertexArrays(1, &edlEmptyVAO));
}

void Renderer::SetupSelectionBuffers() {
	selectionVAO = std::make_unique<VAO>();
	selectionVBO = std::make_unique<VBO>(GL_ARRAY_BUFFER);
	selectionVAO->Bind();
	selectionVBO->Bind();
	selectionVAO->EnableAttribute(0, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), (void*)0);
	selectionVAO->SetAttributeDivisor(0, 1);
	selectionVAO->EnableAttribute(1, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), (void*)(3 * sizeof(float)));
	selectionVAO->SetAttributeDivisor(1, 1);
	selectionVAO->Unbind();
}

void Renderer::SetupSelectionOverlayBuffers() {
	selectionOverlayVAO = std::make_unique<VAO>();
	selectionOverlayVBO = std::make_unique<VBO>(GL_ARRAY_BUFFER);
	selectionOverlayVAO->Bind();
	selectionOverlayVBO->Bind();
	selectionOverlayVAO->EnableAttribute(0, 2, GL_FLOAT, GL_FALSE, 2 * sizeof(float), (void*)0);
	selectionOverlayVAO->Unbind();
	selectionOverlayVertexCount = 0;
}

void Renderer::SetupBoundsBuffers() {
	boundsVAO = std::make_unique<VAO>();
	boundsVBO = std::make_unique<VBO>(GL_ARRAY_BUFFER);
	boundsVAO->Bind();
	boundsVBO->Bind();
	boundsVAO->EnableAttribute(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), (void*)0);
	boundsVAO->Unbind();
}

void Renderer::SetupBBoxHandleBuffers() {
	bboxHandleVAO = std::make_unique<VAO>();
	bboxHandleVBO = std::make_unique<VBO>(GL_ARRAY_BUFFER);
	bboxHandleVAO->Bind();
	bboxHandleVBO->Bind();
	bboxHandleVAO->EnableAttribute(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), (void*)0);
	bboxHandleVAO->Unbind();
}

void Renderer::SetupAxesBuffers() {
	axesVAO = std::make_unique<VAO>();
	axesVBO = std::make_unique<VBO>(GL_ARRAY_BUFFER);
	axesColorVBO = std::make_unique<VBO>(GL_ARRAY_BUFFER);
	axesVAO->Bind();
	axesVBO->Bind();
	axesVAO->EnableAttribute(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), (void*)0);
	const std::vector<float> axesVertices{
		0.f, 0.f, 0.f, 1.f, 0.f, 0.f,
		0.f, 0.f, 0.f, 0.f, 1.f, 0.f,
		0.f, 0.f, 0.f, 0.f, 0.f, 1.f
	};
	axesVBO->SetData(axesVertices);
	axesColorVBO->Bind();
	axesVAO->EnableAttribute(1, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), (void*)0);
	const std::vector<float> axesColors{
		1.f, 0.f, 0.f, 1.f, 0.f, 0.f,
		0.f, 1.f, 0.f, 0.f, 1.f, 0.f,
		0.f, 0.f, 1.f, 0.f, 0.f, 1.f
	};
	axesColorVBO->SetData(axesColors);
	axesVAO->Unbind();
}

void Renderer::SetupImageOverlayBuffers() {
	SetupOverlayMesh(imageOverlayQuad,
		{0.f, 0.f, 1.f, 0.f, 0.f,
		 1.f, 0.f, 1.f, 1.f, 0.f,
		 1.f, 1.f, 1.f, 1.f, 1.f,
		 0.f, 1.f, 1.f, 0.f, 1.f},
		{0, 1, 2, 0, 2, 3});

	constexpr int STACKS = 64, SLICES = 128;
	std::vector<float> vertices;
	vertices.reserve((STACKS + 1) * (SLICES + 1) * 5);
	for (int i = 0; i <= STACKS; ++i) {
		const float v = float(i) / STACKS;
		const float el = FHALF_PI - FPI * v;
		for (int j = 0; j <= SLICES; ++j) {
			const float u = float(j) / SLICES;
			const float lon = FTWO_PI * u - FPI;
			const Eigen::Vector3f ray(Spherical<float>::Ray(SIN(lon), COS(lon), SIN(el), COS(el)));
			vertices.insert(vertices.end(), { ray.x(), ray.y(), ray.z(), u, v });
		}
	}
	std::vector<uint32_t> indices;
	indices.reserve(STACKS * SLICES * 6);
	const auto addTriangle = [&](uint32_t a, uint32_t b, uint32_t c) {
		const Eigen::Map<const Eigen::Vector3f> A(&vertices[a * 5]), B(&vertices[b * 5]), C(&vertices[c * 5]);
		if ((B - A).cross(C - A).dot(A + B + C) > 0)
			std::swap(b, c);
		indices.insert(indices.end(), { a, b, c });
	};
	for (int i = 0; i < STACKS; ++i) {
		for (int j = 0; j < SLICES; ++j) {
			const uint32_t a = i * (SLICES + 1) + j, b = a + 1, c = a + (SLICES + 1), d = c + 1;
			addTriangle(a, b, c);
			addTriangle(b, d, c);
		}
	}
	SetupOverlayMesh(imageOverlaySphere, vertices, indices);
}

void Renderer::BuildCircleLineSegments(int numSegments, float radius,
	std::vector<float>& vertices, std::vector<uint32_t>& indices, uint32_t baseIndex)
{
	for (int i = 0; i <= numSegments; ++i) {
		const float angle = FTWO_PI * i / numSegments;
		vertices.push_back(COS(angle) * radius);
		vertices.push_back(SIN(angle) * radius);
		vertices.push_back(0.f);
	}
	for (int i = 0; i < numSegments; ++i) {
		indices.push_back(baseIndex + i);
		indices.push_back(baseIndex + i + 1);
	}
}

void Renderer::SetupGizmoBuffers() {
	gizmoVAO = std::make_unique<VAO>();
	gizmoVBO = std::make_unique<VBO>(GL_ARRAY_BUFFER);
	gizmoEBO = std::make_unique<VBO>(GL_ELEMENT_ARRAY_BUFFER);
	gizmoVAO->Bind();
	gizmoVBO->Bind();
	gizmoVAO->EnableAttribute(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), (void*)0);

	std::vector<float> vertices;
	std::vector<uint32_t> indices;
	BuildCircleLineSegments(64, 1.f, vertices, indices, 0);
	gizmoCircleIndexCount = indices.size();

	gizmoCenterAxesBaseVertex = vertices.size() / 3;
	const std::vector<float> axesVertices{
		0.f, 0.f, 0.f, 1.f, 0.f, 0.f,
		0.f, 0.f, 0.f, 0.f, 1.f, 0.f,
		0.f, 0.f, 0.f, 0.f, 0.f, 1.f
	};
	vertices.insert(vertices.end(), axesVertices.begin(), axesVertices.end());
	gizmoCenterAxesVertexCount = 6;

	gizmoVBO->SetData(vertices);
	gizmoEBO->Bind();
	gizmoEBO->SetData(indices);
	gizmoVAO->Unbind();
}

void Renderer::UploadSelection(const Window& window) {
	selectionPrimitiveCount = 0;
	neighborSelectionPrimitiveCount = 0;
	selectionBounds.Reset();
	if (!window.GetScene().IsOpen() || window.selectionType == Window::SEL_NA)
		return;
	const bool requiresSelectionIndex = window.selectionType == Window::SEL_POINT || window.selectionType == Window::SEL_CAMERA;
	if (requiresSelectionIndex && !window.HasSelectionIds())
		return;
	const IDX primarySelectionIdx = window.GetSelectionId();

	std::vector<float> selectionVertices;
	const MVS::Scene& scene = window.GetScene().GetScene();
	if (window.selectionType == Window::SEL_POINT && scene.IsValid() && scene.pointcloud.IsValid()) {
		if (primarySelectionIdx >= scene.pointcloud.points.size() || primarySelectionIdx >= scene.pointcloud.pointViews.size())
			return;
		const Point3f sp = ShiftPoint(scene.pointcloud.points[primarySelectionIdx], sceneOrigin);
		const MVS::PointCloud::ViewArr& pointViews = scene.pointcloud.pointViews[primarySelectionIdx];
		selectionVertices.reserve(pointViews.size() * 6);
		for (const MVS::PointCloud::View& viewIdx : pointViews) {
			ASSERT(viewIdx < scene.images.size());
			const MVS::Image& imageData = scene.images[viewIdx];
			ASSERT(imageData.IsValid());
			const Point3f c = ShiftPoint(imageData.camera.C, sceneOrigin);
			selectionVertices.insert(selectionVertices.end(), { c.x, c.y, c.z, sp.x, sp.y, sp.z });
		}
	} else if (window.selectionType == Window::SEL_TRIANGLE) {
		const MVS::Mesh& mesh = scene.mesh;
		if (mesh.IsEmpty())
			return;
		selectionVertices.reserve(window.GetSelectionCount() * 18);
		for (IDX fi : window.GetSelectionIds()) {
			if (fi >= mesh.faces.size())
				continue;
			const MVS::Mesh::Face& face = mesh.faces[fi];
			const Point3f v0 = ShiftPoint(mesh.vertices[face[0]], sceneOrigin);
			const Point3f v1 = ShiftPoint(mesh.vertices[face[1]], sceneOrigin);
			const Point3f v2 = ShiftPoint(mesh.vertices[face[2]], sceneOrigin);
			selectionVertices.insert(selectionVertices.end(), {
				v0.x, v0.y, v0.z, v1.x, v1.y, v1.z,
				v1.x, v1.y, v1.z, v2.x, v2.y, v2.z,
				v2.x, v2.y, v2.z, v0.x, v0.y, v0.z
			});
		}
		if (selectionVertices.empty())
			return;
	} else if (window.selectionType == Window::SEL_CAMERA) {
		const ImageArr& viewerImages = window.GetScene().GetImages();
		const float depth = window.GetCamera().GetSceneDistance() * window.cameraSize * 10.f;
		bool hasValidCamera = false;
		for (IDX cameraIdx : window.GetSelectionIds()) {
			if (cameraIdx >= viewerImages.size())
				continue;
			const MVS::Image& selectedImage = scene.images[viewerImages[cameraIdx].idx];
			if (!selectedImage.IsValid())
				continue;
			std::vector<Point3f> lines;
			AppendCameraGlyphLines(selectedImage, depth, sceneOrigin, lines);
			selectionVertices.reserve(selectionVertices.size() + lines.size() * 3);
			for (const Point3f& X : lines)
				selectionVertices.insert(selectionVertices.end(), { X.x, X.y, X.z });
			hasValidCamera = true;
		}
		if (!hasValidCamera)
			return;
	}

	selectionPrimitiveCount = selectionVertices.size() / 3;
	if (window.selectedNeighborCamera != NO_ID) {
		const size_t neighborVertexOffset = selectionVertices.size() / 3;
		const Image& image = window.GetScene().GetImages()[window.selectedNeighborCamera];
		const MVS::Image& neighborImage = scene.images[image.idx];
		ASSERT(neighborImage.IsValid());
		const float depth = window.GetCamera().GetSceneDistance() * window.cameraSize * 10.f;
		std::vector<Point3f> lines;
		AppendCameraGlyphLines(neighborImage, depth, sceneOrigin, lines);
		for (const Point3f& X : lines)
			selectionVertices.insert(selectionVertices.end(), { X.x, X.y, X.z });
		neighborSelectionPrimitiveCount = selectionVertices.size() / 3 - neighborVertexOffset;
	}

	if (!selectionVertices.empty())
		selectionVBO->SetData(selectionVertices);
	for (size_t i = 0; i < selectionVertices.size(); i += 3)
		selectionBounds.InsertFull(Point3f(Point3(selectionVertices[i], selectionVertices[i+1], selectionVertices[i+2]) + Point3(sceneOrigin)));
}

void Renderer::UploadBounds(const MVS::Scene& scene) {
	boundsPrimitiveCount = 0;
	if (!scene.IsBounded())
		return;
	Point3f::EVec corners[8];
	scene.obb.GetCorners(corners);

	boundsPrimitiveCount = 24;
	std::vector<float> wireframeVertices;
	wireframeVertices.reserve(boundsPrimitiveCount * 3);
	const int edges[12][2] = {
		{0,1}, {2,3}, {4,5}, {6,7},
		{0,2}, {1,3}, {4,6}, {5,7},
		{0,4}, {1,5}, {2,6}, {3,7}
	};
	for (int i = 0; i < 12; ++i) {
		const Point3f p1 = ShiftPoint(Point3f(corners[edges[i][0]]), sceneOrigin);
		const Point3f p2 = ShiftPoint(Point3f(corners[edges[i][1]]), sceneOrigin);
		wireframeVertices.insert(wireframeVertices.end(), { p1.x, p1.y, p1.z, p2.x, p2.y, p2.z });
	}
	boundsVBO->SetData(wireframeVertices);
}

void Renderer::BeginFrame(const Camera& camera, const Eigen::Vector4f& clearColor) {
	lastFrameUsedLOD = false;
	currentViewport = cv::Rect(0, 0, camera.GetSize().width, camera.GetSize().height);
	GL_CHECK(glClearColor(clearColor.x(), clearColor.y(), clearColor.z(), clearColor.w()));
	GL_CHECK(glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT));
	UpdateViewProjection(camera);
}

void Renderer::UpdateViewProjection(const Camera& camera) {
	const Eigen::Matrix4d viewMatrix = BuildShiftedViewMatrix(camera);
	const Eigen::Matrix4d projMatrix = camera.GetProjectionMatrix();
	const Eigen::Matrix4d vpMatrix = projMatrix * viewMatrix;

	ViewProjectionData vpData;
	vpData.view = viewMatrix.cast<float>();
	vpData.projection = projMatrix.cast<float>();
	vpData.viewProjection = vpMatrix.cast<float>();
	vpData.cameraPos = (camera.GetPosition() - sceneOrigin).cast<float>();
	viewProjectionUBO->Update(vpData);

	currentViewProj = vpData.viewProjection;
	currentFrustum.Extract(currentViewProj);
}

void Renderer::SetLighting(const Eigen::Vector3f& direction, float intensity, const Eigen::Vector3f& color) {
	LightingData lightData;
	lightData.lightDirection = direction.normalized();
	lightData.lightIntensity = intensity;
	lightData.lightColor = color;
	lightData.ambientStrength = 0.1f;
	lightData.ambientColor = Eigen::Vector3f(1.f, 1.f, 1.f);
	lightingUBO->Update(lightData);
}

// Point the instanced attributes of the normals VAO (bound) at the given point: OpenGL 3.3 has no
// instanced draw with a first instance
void Renderer::LayerGPUResources::SetPointNormalsAttributes(size_t firstPoint) const {
	ASSERT(hasPointNormals && firstPoint < pointCount);
	pointPosVBO->Bind();
	pointNormalsVAO->EnableAttribute(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), (void*)(firstPoint * 3 * sizeof(float)));
	pointColorVBO->Bind();
	pointNormalsVAO->EnableAttribute(1, 4, GL_UNSIGNED_BYTE, GL_TRUE, 4 * sizeof(uint8_t), (void*)(firstPoint * 4 * sizeof(uint8_t)));
	pointNormalVBO->Bind();
	pointNormalsVAO->EnableAttribute(2, 4, GL_INT_2_10_10_10_REV, GL_TRUE, sizeof(uint32_t), (void*)(firstPoint * sizeof(uint32_t)));
}

// Fraction of every visible chunk to draw: below 1 only while interacting with more visible points
// (over the visible layers of this pass) than the budget
float Renderer::ComputePointLODFraction(const Window& window) const {
	if (!window.IsInteracting())
		return 1.f;
	const Scene& sceneController = window.GetScene();
	size_t totalVisiblePoints = 0;
	for (uint32_t id : layerOrder) {
		const Scene::Layer* layer = sceneController.GetLayerByID(id);
		if (!layer || !layer->visible || !IsLayerInPass(id))
			continue;
		const auto it = layerResources.find(id);
		if (it == layerResources.end() || it->second.pointCount == 0)
			continue;
		for (const PointChunk& chunk : it->second.pointChunks)
			if (currentFrustum.Intersects(chunk.bounds))
				totalVisiblePoints += chunk.count;
	}
	return totalVisiblePoints > POINT_LOD_BUDGET ?
		static_cast<float>(POINT_LOD_BUDGET) / static_cast<float>(totalVisiblePoints) : 1.f;
}

void Renderer::RenderPointCloud(const Window& window) {
	const Scene& sceneController = window.GetScene();
	const float lodFraction = ComputePointLODFraction(window);
	if (lodFraction < 1.f)
		lastFrameUsedLOD = true;

	const float dpr = static_cast<float>(MAXF(window.GetDevicePixelRatio().x(), 1.0));
	pointCloudShader->Use();
	pointCloudShader->SetFloat("pointSize", window.pointSize * dpr);

	for (uint32_t id : layerOrder) {
		const Scene::Layer* layer = sceneController.GetLayerByID(id);
		if (!layer || !layer->visible || !IsLayerInPass(id))
			continue;
		const auto it = layerResources.find(id);
		if (it == layerResources.end() || it->second.pointCount == 0)
			continue;
		const LayerGPUResources& res = it->second;
		pointCloudShader->SetVector2("confidenceWindow", res.confidenceWindow);
		pointCloudShader->SetBool("useSolidColor", layer->usePointSolidColor);
		if (layer->usePointSolidColor)
			pointCloudShader->SetVector3("solidColor", layer->pointColor);
		res.pointVAO->Bind();
		for (const PointChunk& chunk : res.pointChunks) {
			if (!currentFrustum.Intersects(chunk.bounds))
				continue;
			GL_CHECK(glDrawArrays(GL_POINTS, static_cast<GLint>(chunk.offset), chunk.GetDrawCount(lodFraction)));
		}
		res.pointVAO->Unbind();
	}
}

void Renderer::RenderPointCloudNormals(const Window& window) {
	const Scene& sceneController = window.GetScene();
	const float lodFraction = ComputePointLODFraction(window);
	pointCloudNormalsShader->Use();
	pointCloudNormalsShader->SetVector3("normalColor", Eigen::Vector3f(0.f, 1.f, 1.f));
	pointCloudNormalsShader->SetFloat("normalLength", window.pointNormalLength);
	for (uint32_t id : layerOrder) {
		const Scene::Layer* layer = sceneController.GetLayerByID(id);
		if (!layer || !layer->visible || !IsLayerInPass(id))
			continue;
		const auto it = layerResources.find(id);
		if (it == layerResources.end() || !it->second.hasPointNormals)
			continue;
		const LayerGPUResources& res = it->second;
		pointCloudNormalsShader->SetVector2("confidenceWindow", res.confidenceWindow);
		res.pointNormalsVAO->Bind();
		for (const PointChunk& chunk : res.pointChunks) {
			// the lines stick out of the bounds of their points
			AABB3f lineBounds(chunk.bounds);
			if (!currentFrustum.Intersects(lineBounds.Enlarge(window.pointNormalLength)))
				continue;
			res.SetPointNormalsAttributes(chunk.offset);
			GL_CHECK(glDrawArraysInstanced(GL_LINES, 0, 2, chunk.GetDrawCount(lodFraction)));
		}
		res.pointNormalsVAO->Unbind();
	}
}

void Renderer::RenderMesh(const Window& window) {
	const Scene& sceneController = window.GetScene();
	const bool drawWireframe = window.showMeshWireframe;
	const bool texturesEnabled = window.showMeshTextured;
	const bool flatShading = window.showMeshFlatShading;
	const bool shadeTextured = window.shadeTexturedMesh;

	const auto drawPass = [&](bool wireframePass) {
		if (wireframePass) {
			GL_CHECK(glPolygonMode(GL_FRONT_AND_BACK, GL_LINE));
			GL_CHECK(glEnable(GL_POLYGON_OFFSET_LINE));
			GL_CHECK(glPolygonOffset(-1.f, -1.f));
		} else {
			GL_CHECK(glPolygonMode(GL_FRONT_AND_BACK, GL_FILL));
			if (drawWireframe) {
				GL_CHECK(glEnable(GL_POLYGON_OFFSET_FILL));
				GL_CHECK(glPolygonOffset(1.f, 1.f));
			}
		}

		Shader* activeShader = nullptr;
		for (uint32_t id : layerOrder) {
			const Scene::Layer* layer = sceneController.GetLayerByID(id);
			if (!layer || !layer->visible || !IsLayerInPass(id))
				continue;
			const auto it = layerResources.find(id);
			if (it == layerResources.end() || it->second.submeshes.empty() || !it->second.meshVAO)
				continue;
			const LayerGPUResources& res = it->second;
			const size_t flatBase = FindLayerFlatSubMeshBase(id);

			res.meshVAO->Bind();
			for (size_t si = 0; si < res.submeshes.size(); ++si) {
				if (!IsSubMeshVisible(window, id, si, flatBase))
					continue;
				const MeshSubMesh& sm = res.submeshes[si];
				if (!currentFrustum.Intersects(sm.bounds))
					continue;

				const bool hasValidTex = sm.textureIndex < res.textures.size() && res.textures[sm.textureIndex].IsValid();
				const bool hasTexture = !wireframePass && texturesEnabled && hasValidTex;
				Shader* targetShader = hasTexture ? meshTexturedShader.get() : meshShader.get();
				if (targetShader != activeShader) {
					activeShader = targetShader;
					activeShader->Use();
					activeShader->SetBool("wireframe", wireframePass);
					if (hasTexture) {
						activeShader->SetBool("applyShading", shadeTextured);
					} else if (!wireframePass) {
						activeShader->SetBool("flatShading", flatShading);
						activeShader->SetVector3("meshColor", Eigen::Vector3f(0.8f, 0.8f, 0.8f));
					}
				}
				if (hasTexture) {
					GL_CHECK(glActiveTexture(GL_TEXTURE0));
					GL_CHECK(glBindTexture(GL_TEXTURE_2D, res.textures[sm.textureIndex].GetID()));
				}
				const void* indexPtr = reinterpret_cast<const void*>(static_cast<size_t>(sm.indexOffset) * sizeof(uint32_t));
				GL_CHECK(glDrawElementsBaseVertex(GL_TRIANGLES, static_cast<GLsizei>(sm.faceCount * 3), GL_UNSIGNED_INT, indexPtr, static_cast<GLint>(sm.vertexOffset)));
			}
			res.meshVAO->Unbind();
		}

		if (wireframePass) {
			GL_CHECK(glDisable(GL_POLYGON_OFFSET_LINE));
			GL_CHECK(glPolygonMode(GL_FRONT_AND_BACK, GL_FILL));
		} else if (drawWireframe) {
			GL_CHECK(glDisable(GL_POLYGON_OFFSET_FILL));
		}
	};

	drawPass(false);
	if (drawWireframe)
		drawPass(true);
}

void Renderer::RenderCameras(const Window& window) {
	const Scene& sceneController = window.GetScene();
	const bool displayDots = window.cameraDisplayType == Window::CAMERA_DISPLAY_DOT;
	bool shaderBound = false;

	for (uint32_t id : layerOrder) {
		const Scene::Layer* layer = sceneController.GetLayerByID(id);
		if (!layer || !layer->visible || !IsLayerInPass(id))
			continue;
		const auto it = layerResources.find(id);
		if (it == layerResources.end() || !it->second.cameraVAO)
			continue;
		const LayerGPUResources& res = it->second;
		if (res.cameraPointIndexCount == 0 && res.cameraLineIndexCount == 0)
			continue;
		if (!shaderBound) {
			cameraShader->Use();
			shaderBound = true;
		}
		res.cameraVAO->Bind();
		if (displayDots) {
			if (res.cameraPointIndexCount > 0)
				GL_CHECK(glDrawElements(GL_POINTS, static_cast<GLsizei>(res.cameraPointIndexCount), GL_UNSIGNED_INT, nullptr));
			if (window.showCameraLookAt && res.cameraLineIndexCount > 0) {
				const void* lineOffset = reinterpret_cast<const void*>(res.cameraPointIndexCount * sizeof(uint32_t));
				GL_CHECK(glDrawElements(GL_LINES, static_cast<GLsizei>(res.cameraLineIndexCount), GL_UNSIGNED_INT, lineOffset));
			}
		} else if (res.cameraLineIndexCount > 0) {
			const void* lineOffset = reinterpret_cast<const void*>(res.cameraPointIndexCount * sizeof(uint32_t));
			GL_CHECK(glDrawElements(GL_LINES, static_cast<GLsizei>(res.cameraLineIndexCount), GL_UNSIGNED_INT, lineOffset));
		}
		res.cameraVAO->Unbind();
	}
}

void Renderer::RenderImageOverlays(const Window& window, bool bActiveLayerPass) {
	const Camera& camera(window.GetCamera());
	const Scene& sceneController(window.GetScene());
	const Scene::Layer* activeLayer(sceneController.GetActiveLayer());
	const MVS::IIndex viewCameraID(bActiveLayerPass && camera.IsCameraViewMode() && activeLayer != nullptr && activeLayer->visible ? camera.GetCurrentCamID() : NO_ID);

	const auto GetTexture = [](const Image& image) -> Image* {
		Image& img(const_cast<Image&>(image));
		if (!img.IsValid()) {
			if (!img.IsImageValid())
				return nullptr;
			img.TransferImage();
		}
		return &img;
	};

	GL_CHECK(glEnable(GL_BLEND));
	GL_CHECK(glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA));
	imageOverlayShader->Use();
	imageOverlayShader->SetFloat("opacity", window.imageOverlayOpacity);
	GL_CHECK(glActiveTexture(GL_TEXTURE0));

	const auto DrawOverlay = [&](const OverlayMesh& mesh, Image& image, const Eigen::Matrix4d& model) {
		image.Bind();
		imageOverlayShader->SetMatrix4("model", model.cast<float>());
		mesh.vao->Bind();
		GL_CHECK(glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(mesh.indexCount), GL_UNSIGNED_INT, nullptr));
		mesh.vao->Unbind();
	};

	const auto DrawPanorama = [&](const MVS::Image& imageData, Image& image, double sphereRadius) {
		Eigen::Matrix4d model(Eigen::Matrix4d::Identity());
		model.topLeftCorner<3, 3>() = Eigen::Matrix3d(imageData.camera.R).transpose() * sphereRadius;
		model.topRightCorner<3, 1>() = Eigen::Vector3d(imageData.camera.C) - sceneOrigin;
		GL_CHECK(glEnable(GL_CULL_FACE));
		GL_CHECK(glCullFace(GL_BACK));
		GL_CHECK(glDepthMask(GL_FALSE));
		DrawOverlay(imageOverlaySphere, image, model);
		GL_CHECK(glDepthMask(GL_TRUE));
		GL_CHECK(glDisable(GL_CULL_FACE));
	};

	const auto DrawPhoto = [&](const MVS::Image& imageData, Image& image, double depth) {
		ASSERT(!imageData.IsSpherical() && imageData.width > 0 && imageData.height > 0 && depth > 0);
		const Eigen::Matrix3d K(imageData.camera.K);
		Eigen::Matrix4d imageToCamera(Eigen::Matrix4d::Identity());
		imageToCamera(0, 0) = imageData.width * depth / K(0, 0);
		imageToCamera(1, 1) = imageData.height * depth / K(1, 1);
		imageToCamera(0, 2) = -K(0, 2) * depth / K(0, 0);
		imageToCamera(1, 2) = -K(1, 2) * depth / K(1, 1);
		imageToCamera(2, 2) = depth;
		Eigen::Matrix4d cameraToWorld(Eigen::Matrix4d::Identity());
		cameraToWorld.topLeftCorner<3, 3>() = Eigen::Matrix3d(imageData.camera.R).transpose();
		cameraToWorld.topRightCorner<3, 1>() = Eigen::Vector3d(imageData.camera.C) - sceneOrigin;
		DrawOverlay(imageOverlayQuad, image, cameraToWorld * imageToCamera);
	};

	if (window.showCameras) {
		const double radius(camera.GetSceneDistance() * window.cameraSize * 0.5f);
		for (const Scene::Layer& layer : sceneController.GetLayers()) {
			if (!layer.visible || !IsLayerInPass(layer.id))
				continue;
			FOREACH(idx, layer.images) {
				const MVS::Image& imageData = layer.scene.images[layer.images[idx].idx];
				if (!imageData.IsSpherical() || (&layer == activeLayer && idx == viewCameraID))
					continue;
				if (Image* const pImage = GetTexture(layer.images[idx]))
					DrawPanorama(imageData, *pImage, radius);
			}
		}
	}

	if (viewCameraID != NO_ID && viewCameraID < activeLayer->images.size()) {
		const MVS::Image& imageData = activeLayer->scene.images[activeLayer->images[viewCameraID].idx];
		if (Image* const pImage = GetTexture(activeLayer->images[viewCameraID])) {
			GL_CHECK(glDisable(GL_DEPTH_TEST));
			if (imageData.IsSpherical())
				DrawPanorama(imageData, *pImage, MAXF(camera.GetNearPlane() * 2.0, camera.GetFarPlane() * 0.25));
			else
				DrawPhoto(imageData, *pImage, MAXF(camera.GetNearPlane() * 2.0, double(camera.GetSceneDistance() * window.cameraSize)));
			GL_CHECK(glEnable(GL_DEPTH_TEST));
		}
	}

	GL_CHECK(glDisable(GL_BLEND));
}

void Renderer::RenderSelection(const Window& window) {
	const float dpr = static_cast<float>(MAXF(window.GetDevicePixelRatio().x(), 1.0));
	const Scene::Layer* activeLayer = window.GetScene().GetActiveLayer();
	if (window.showPointCloud && window.selectionType == Window::SEL_POINT && activeLayer != nullptr && activeLayer->visible && window.HasSelectionIds()) {
		const auto it = layerResources.find(activeLayer->id);
		if (it != layerResources.end() && it->second.pointCount > 0 && it->second.pointVAO) {
			const LayerGPUResources& res = it->second;
			GL_CHECK(glEnable(GL_BLEND));
			GL_CHECK(glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA));
			geometrySelectionShader->Use();
			geometrySelectionShader->SetBool("useHighlight", true);
			geometrySelectionShader->SetBool("useConfidenceFilter", true);
			geometrySelectionShader->SetFloat("highlightOpacity", 0.8f);
			geometrySelectionShader->SetVector3("highlightColor", Eigen::Vector3f(1.f, 0.f, 0.f));
			geometrySelectionShader->SetFloat("pointSize", window.pointSize * 3.f * dpr);
			geometrySelectionShader->SetVector2("confidenceWindow", res.confidenceWindow);
			res.pointVAO->Bind();
			for (IDX selectedIdx : window.GetSelectionIds()) {
				const uint32_t bufIdx = res.MapPointToBuffer(static_cast<uint32_t>(selectedIdx));
				if (bufIdx != NO_ID && bufIdx < res.pointCount)
					GL_CHECK(glDrawArrays(GL_POINTS, static_cast<GLint>(bufIdx), 1));
			}
			res.pointVAO->Unbind();
			GL_CHECK(glDisable(GL_BLEND));
		}
	}

	if (selectionPrimitiveCount == 0)
		return;

	GL_CHECK(glDisable(GL_DEPTH_TEST));
	selectionShader->Use();
	selectionShader->SetVector2("viewportSize", Eigen::Vector2f(static_cast<float>(currentViewport.width), static_cast<float>(currentViewport.height)));
	selectionVAO->Bind();

	if (window.selectionType == Window::SEL_POINT) {
		selectionShader->SetFloat("lineWidth", MAXF(window.pointSize * 0.5f, 1.f) * dpr);
		selectionShader->SetVector3("selectionColor", Eigen::Vector3f(1.f, 0.f, 0.f));
	} else if (window.selectionType == Window::SEL_TRIANGLE) {
		selectionShader->SetFloat("lineWidth", 2.f * dpr);
		selectionShader->SetVector3("selectionColor", Eigen::Vector3f(1.f, 0.f, 0.f));
	} else if (window.selectionType == Window::SEL_CAMERA) {
		selectionShader->SetFloat("lineWidth", 1.f * dpr);
		selectionShader->SetVector3("selectionColor", Eigen::Vector3f(0.f, 1.f, 1.f));
	} else {
		selectionShader->SetFloat("lineWidth", 1.f * dpr);
		selectionShader->SetVector3("selectionColor", Eigen::Vector3f(1.f, 1.f, 0.f));
	}

	const GLsizei primarySegments = static_cast<GLsizei>(selectionPrimitiveCount / 2);
	if (primarySegments > 0)
		GL_CHECK(glDrawArraysInstanced(GL_TRIANGLE_STRIP, 0, 4, primarySegments));

	const GLsizei neighborSegments = static_cast<GLsizei>(neighborSelectionPrimitiveCount / 2);
	if (window.selectedNeighborCamera != NO_ID && neighborSegments > 0) {
		selectionShader->SetFloat("lineWidth", 1.f * dpr);
		selectionShader->SetVector3("selectionColor", Eigen::Vector3f(1.f, 0.f, 1.f));
		selectionVBO->Bind();
		const size_t baseByteOffset = selectionPrimitiveCount * 3 * sizeof(float);
		selectionVAO->EnableAttribute(0, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), (void*)baseByteOffset);
		selectionVAO->EnableAttribute(1, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), (void*)(baseByteOffset + 3 * sizeof(float)));
		GL_CHECK(glDrawArraysInstanced(GL_TRIANGLE_STRIP, 0, 4, neighborSegments));
		selectionVAO->EnableAttribute(0, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), (void*)0);
		selectionVAO->EnableAttribute(1, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), (void*)(3 * sizeof(float)));
	}

	selectionVAO->Unbind();
	GL_CHECK(glEnable(GL_DEPTH_TEST));
}

void Renderer::RenderBounds() {
	if (boundsPrimitiveCount == 0)
		return;
	boundsShader->Use();
	boundsShader->SetVector3("boundsColor", Eigen::Vector3f(0.f, 1.f, 0.f));
	boundsVAO->Bind();
	GL_CHECK(glDrawArrays(GL_LINES, 0, static_cast<GLsizei>(boundsPrimitiveCount)));
	boundsVAO->Unbind();
}

void Renderer::RenderBoundingBoxGizmos(const OBB3f& obb, int hoverCornerIdx, int hoverFaceIdx, int hoverAxisIdx) {
	if (!obb.IsValid() || !boundsShader || !bboxHandleVAO || !bboxHandleVBO)
		return;

	Eigen::Vector3f corners[8];
	BoxHandleInteraction::GetCornerWorldPositions(obb, corners);
	Eigen::Vector3f faceCenters[6];
	BoxHandleInteraction::GetFaceCenterWorldPositions(obb, faceCenters);

	std::vector<float> handleVerts;
	handleVerts.reserve(14 * 3);
	for (int i = 0; i < 8; ++i) {
		const Eigen::Vector3f sc = (corners[i].cast<double>() - sceneOrigin).cast<float>();
		handleVerts.insert(handleVerts.end(), { sc.x(), sc.y(), sc.z() });
	}
	for (int i = 0; i < 6; ++i) {
		const Eigen::Vector3f sf = (faceCenters[i].cast<double>() - sceneOrigin).cast<float>();
		handleVerts.insert(handleVerts.end(), { sf.x(), sf.y(), sf.z() });
	}
	bboxHandleVBO->SetData(handleVerts);

	GL_CHECK(glDisable(GL_DEPTH_TEST));
	GL_CHECK(glEnable(GL_BLEND));
	GL_CHECK(glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA));

	boundsShader->Use();
	bboxHandleVAO->Bind();

	boundsShader->SetFloat("pointSize", 12.f);
	boundsShader->SetVector3("boundsColor", Eigen::Vector3f(1.f, 0.85f, 0.2f));
	GL_CHECK(glDrawArrays(GL_POINTS, 0, 8));
	if (hoverCornerIdx >= 0 && hoverCornerIdx < 8) {
		boundsShader->SetFloat("pointSize", 18.f);
		boundsShader->SetVector3("boundsColor", Eigen::Vector3f(1.f, 0.4f, 0.1f));
		GL_CHECK(glDrawArrays(GL_POINTS, hoverCornerIdx, 1));
	}

	boundsShader->SetFloat("pointSize", 10.f);
	boundsShader->SetVector3("boundsColor", Eigen::Vector3f(0.3f, 0.9f, 1.f));
	GL_CHECK(glDrawArrays(GL_POINTS, 8, 6));
	if (hoverFaceIdx >= 0 && hoverFaceIdx < 6) {
		boundsShader->SetFloat("pointSize", 16.f);
		boundsShader->SetVector3("boundsColor", Eigen::Vector3f(1.f, 0.4f, 0.1f));
		GL_CHECK(glDrawArrays(GL_POINTS, 8 + hoverFaceIdx, 1));
	}
	bboxHandleVAO->Unbind();

	if (gizmoShader && gizmoVAO) {
		gizmoVAO->Bind();
		gizmoShader->Use();
		const float ringRadius = BoxHandleInteraction::GetRotationRingRadius(obb);
		const Eigen::Vector3f center = (obb.m_pos.cast<double>() - sceneOrigin).cast<float>();
		const Eigen::Matrix3f rot = obb.m_rot;
		const Eigen::Vector3f baseColors[3] = {
			Eigen::Vector3f(1.f, 0.35f, 0.35f),
			Eigen::Vector3f(0.35f, 1.f, 0.35f),
			Eigen::Vector3f(0.35f, 0.35f, 1.f)
		};
		const Eigen::Vector3f hoverColor(1.f, 0.9f, 0.2f);
		for (int axis = 0; axis < 3; ++axis) {
			const Eigen::Vector3f n = rot.row(axis).normalized();
			Eigen::Vector3f e1 = (std::abs(n.x()) < 0.9f ? Eigen::Vector3f::UnitX() : Eigen::Vector3f::UnitY()).cross(n);
			if (e1.norm() < 1e-6f)
				continue;
			e1.normalize();
			const Eigen::Vector3f e2 = n.cross(e1);
			Eigen::Matrix4f model = Eigen::Matrix4f::Identity();
			model.block<3, 1>(0, 0) = e1 * ringRadius;
			model.block<3, 1>(0, 1) = e2 * ringRadius;
			model.block<3, 1>(0, 2) = n * ringRadius;
			model.block<3, 1>(0, 3) = center;
			const bool isHovered = (hoverAxisIdx == axis);
			gizmoShader->SetMatrix4("modelMatrix", model);
			gizmoShader->SetVector3("gizmoColor", isHovered ? hoverColor : baseColors[axis]);
			gizmoShader->SetFloat("opacity", isHovered ? 1.f : 0.85f);
			GL_CHECK(glDrawElements(GL_LINES, static_cast<GLsizei>(gizmoCircleIndexCount), GL_UNSIGNED_INT, nullptr));
		}
		gizmoVAO->Unbind();
	}

	GL_CHECK(glDisable(GL_BLEND));
	GL_CHECK(glEnable(GL_DEPTH_TEST));
}

void Renderer::RenderCoordinateAxes(const Camera& camera) {
	if (!axesShader || !axesVAO)
		return;
	const cv::Rect oldViewport = currentViewport;
	const int axesSize = 100;
	const int margin = 10;

	GL_CHECK(glViewport(oldViewport.x + oldViewport.width - axesSize - margin, oldViewport.y + margin, axesSize, axesSize));
	GL_CHECK(glDisable(GL_DEPTH_TEST));

	axesShader->Use();
	Eigen::Matrix4f orthoProj = Eigen::Matrix4f::Identity();
	orthoProj(0, 0) = 1.5f;
	orthoProj(1, 1) = 1.5f;
	orthoProj(2, 2) = -0.1f;
	const Eigen::Matrix4d viewMatrix = camera.GetViewMatrix();
	Eigen::Matrix4f rotationOnlyView = Eigen::Matrix4f::Identity();
	rotationOnlyView.topLeftCorner<3, 3>() = viewMatrix.topLeftCorner<3, 3>().cast<float>();
	axesShader->SetMatrix4("viewProjection", orthoProj * rotationOnlyView);

	axesVAO->Bind();
	GL_CHECK(glDrawArrays(GL_LINES, 0, 6));
	axesVAO->Unbind();

	GL_CHECK(glViewport(oldViewport.x, oldViewport.y, oldViewport.width, oldViewport.height));
	GL_CHECK(glEnable(GL_DEPTH_TEST));
}

void Renderer::RenderArcballGizmos(const Camera& camera, const class ArcballControls& controls) {
	if (!gizmoShader || !gizmoVAO || !controls.getEnableGizmos())
		return;
	const Eigen::Vector3d targetShifted = camera.GetTarget() - sceneOrigin;
	const double distance = (camera.GetPosition() - camera.GetTarget()).norm();
	const float fov = static_cast<float>(D2R(camera.GetFOV()));
	const float minSide = static_cast<float>(MINF(camera.GetSize().width, camera.GetSize().height));
	const float gizmoRadius = static_cast<float>(distance) * TAN(fov / 2.f) * 0.67f * minSide / static_cast<float>(MAXF(camera.GetSize().height, 1));

	const float opacity = controls.getGizmosActive() ? 1.f : 0.6f;
	const Eigen::Vector3f colors[3] = {
		Eigen::Vector3f(1.f, 0.5f, 0.5f),
		Eigen::Vector3f(0.5f, 1.f, 0.5f),
		Eigen::Vector3f(0.5f, 0.5f, 1.f)
	};

	gizmoVAO->Bind();
	GL_CHECK(glEnable(GL_BLEND));
	GL_CHECK(glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA));
	gizmoShader->Use();

	for (int axis = 0; axis < 3; ++axis) {
		Eigen::Matrix4f transform = Eigen::Matrix4f::Identity();
		transform.col(3).head<3>() = targetShifted.cast<float>();
		transform.topLeftCorner<3, 3>() *= gizmoRadius;
		if (axis == 0)
			transform.topLeftCorner<3, 3>() *= Eigen::AngleAxisf(FHALF_PI, Eigen::Vector3f::UnitY()).toRotationMatrix();
		else if (axis == 2)
			transform.topLeftCorner<3, 3>() *= Eigen::AngleAxisf(FHALF_PI, Eigen::Vector3f::UnitX()).toRotationMatrix();
		gizmoShader->SetMatrix4("modelMatrix", transform);
		gizmoShader->SetVector3("gizmoColor", colors[axis]);
		gizmoShader->SetFloat("opacity", opacity);
		GL_CHECK(glDrawElements(GL_LINES, static_cast<GLsizei>(gizmoCircleIndexCount), GL_UNSIGNED_INT, nullptr));
	}

	if (controls.getEnableGizmosCenter()) {
		for (int axis = 0; axis < 3; ++axis) {
			Eigen::Matrix4f centerTransform = Eigen::Matrix4f::Identity();
			centerTransform.col(3).head<3>() = targetShifted.cast<float>();
			centerTransform.topLeftCorner<3, 3>() *= gizmoRadius * 0.15f;
			gizmoShader->SetMatrix4("modelMatrix", centerTransform);
			gizmoShader->SetVector3("gizmoColor", colors[axis]);
			gizmoShader->SetFloat("opacity", opacity);
			GL_CHECK(glDrawArrays(GL_LINES, static_cast<GLint>(gizmoCenterAxesBaseVertex + axis * 2), 2));
		}
	}

	gizmoVAO->Unbind();
	GL_CHECK(glDisable(GL_BLEND));
}

void Renderer::RenderSelectionOverlay(const Window& window) {
	if (window.GetControlMode() != Window::CONTROL_SELECTION)
		return;
	SelectionController& selectionController = window.GetSelectionController();
	if (!selectionController.isSelecting() && !selectionController.hasSelection())
		return;
	if (!selectionOverlayShader || !selectionOverlayVAO || !selectionOverlayVBO)
		return;

	GL_CHECK(glDisable(GL_DEPTH_TEST));
	GL_CHECK(glEnable(GL_BLEND));
	GL_CHECK(glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA));
	selectionOverlayShader->Use();
	selectionOverlayShader->SetVector3("overlayColor", Eigen::Vector3f(1.f, 1.f, 0.f));
	selectionOverlayShader->SetFloat("overlayOpacity", 0.8f);
	selectionOverlayVAO->Bind();

	if (selectionController.getSelectionMode() == SelectionController::MODE_BOX) {
		if (selectionController.isSelecting()) {
			const auto& s = selectionController.getSelectionStart();
			const auto& e = selectionController.getSelectionEnd();
			const std::vector<float> boxVertices{
				static_cast<float>(s.x()), static_cast<float>(s.y()),
				static_cast<float>(e.x()), static_cast<float>(s.y()),
				static_cast<float>(e.x()), static_cast<float>(e.y()),
				static_cast<float>(s.x()), static_cast<float>(e.y()),
				static_cast<float>(s.x()), static_cast<float>(s.y())
			};
			selectionOverlayVBO->SetData(boxVertices);
			GL_CHECK(glDrawArrays(GL_LINE_STRIP, 0, 5));
		}
	} else {
		const auto& path = selectionController.getCurrentSelectionPath();
		if (!path.empty()) {
			std::vector<float> pathVertices;
			pathVertices.reserve(path.size() * 2);
			for (const auto& pt : path) {
				pathVertices.push_back(static_cast<float>(pt.x()));
				pathVertices.push_back(static_cast<float>(pt.y()));
			}
			selectionOverlayVBO->SetData(pathVertices);
			GL_CHECK(glDrawArrays(GL_LINE_STRIP, 0, static_cast<GLsizei>(pathVertices.size() / 2)));
		}
	}

	selectionOverlayVAO->Unbind();
	GL_CHECK(glDisable(GL_BLEND));
	GL_CHECK(glEnable(GL_DEPTH_TEST));
}

void Renderer::BuildSelectionEBOs(const Window& window, const LayerGPUResources& res, uint32_t layerID, size_t subMeshHash) {
	selectedGeomRevision = window.GetSelectionController().getSelectionRevision();
	selectedGeomLayerID = layerID;
	selectedSubMeshMaskHash = subMeshHash;

	const SelectionController& sc = window.GetSelectionController();
	const auto& selPts = sc.getSelectedPointIndices();
	std::vector<uint32_t> pointIdxBuf;
	if (!selPts.empty() && res.pointCount > 0) {
		pointIdxBuf.reserve(selPts.size());
		for (const auto pi : selPts) {
			const uint32_t bufIdx = res.MapPointToBuffer(static_cast<uint32_t>(pi));
			if (bufIdx != NO_ID && bufIdx < res.pointCount)
				pointIdxBuf.push_back(bufIdx);
		}
	}
	selectedPointsDrawCount = static_cast<uint32_t>(pointIdxBuf.size());
	if (!pointIdxBuf.empty())
		selectedPointsEBO->SetData(pointIdxBuf, GL_DYNAMIC_DRAW);

	const auto& selFaces = sc.getSelectedFaceIndices();
	std::vector<uint32_t> faceIdxBuf;
	if (!selFaces.empty() && res.totalFaces > 0 && res.meshEBO) {
		const size_t flatBase = FindLayerFlatSubMeshBase(layerID);
		std::vector<uint32_t> visibleGlobalFaces;
		visibleGlobalFaces.reserve(selFaces.size());
		for (const auto lf : selFaces) {
			if (lf >= res.localToGlobalFace.size())
				continue;
			const uint32_t gf = res.localToGlobalFace[lf];
			if (gf == NO_ID || gf >= res.globalFaceToSubMesh.size())
				continue;
			const uint32_t si = res.globalFaceToSubMesh[gf];
			if (si >= res.submeshes.size() || !IsSubMeshVisible(window, layerID, si, flatBase))
				continue;
			visibleGlobalFaces.push_back(gf);
		}
		if (!visibleGlobalFaces.empty()) {
			// Build final VBO-indexed triangle list (adding submesh vertexOffset so one draw call covers all submeshes)
			std::vector<uint32_t> layerIndices(static_cast<size_t>(res.totalFaces) * 3);
			res.meshEBO->GetData(layerIndices);
			faceIdxBuf.reserve(visibleGlobalFaces.size() * 3);
			for (uint32_t gf : visibleGlobalFaces) {
				const uint32_t baseVert = res.submeshes[res.globalFaceToSubMesh[gf]].vertexOffset;
				const size_t base = static_cast<size_t>(gf) * 3;
				faceIdxBuf.push_back(baseVert + layerIndices[base + 0]);
				faceIdxBuf.push_back(baseVert + layerIndices[base + 1]);
				faceIdxBuf.push_back(baseVert + layerIndices[base + 2]);
			}
		}
	}
	selectedFacesIndexCount = static_cast<uint32_t>(faceIdxBuf.size());
	if (!faceIdxBuf.empty())
		selectedFacesEBO->SetData(faceIdxBuf, GL_DYNAMIC_DRAW);
}

void Renderer::RenderSelectedGeometry(const Window& window) {
	const SelectionController& sc = window.GetSelectionController();
	if (!sc.hasSelection())
		return;
	const Scene::Layer* activeLayer = window.GetScene().GetActiveLayer();
	if (!activeLayer || !activeLayer->visible)
		return;
	const auto it = layerResources.find(activeLayer->id);
	if (it == layerResources.end())
		return;
	const LayerGPUResources& res = it->second;

	size_t subMeshHash = window.meshSubMeshVisible.size();
	for (bool vis : window.meshSubMeshVisible)
		subMeshHash = subMeshHash * 131 + (vis ? 1u : 2u);
	if (selectedGeomRevision != sc.getSelectionRevision() || selectedGeomLayerID != activeLayer->id || selectedSubMeshMaskHash != subMeshHash)
		BuildSelectionEBOs(window, res, activeLayer->id, subMeshHash);

	GL_CHECK(glEnable(GL_BLEND));
	GL_CHECK(glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA));
	geometrySelectionShader->Use();
	geometrySelectionShader->SetBool("useHighlight", true);
	geometrySelectionShader->SetFloat("highlightOpacity", 0.8f);
	geometrySelectionShader->SetVector3("highlightColor", Eigen::Vector3f(1.f, 0.f, 0.f));

	const float dpr = static_cast<float>(MAXF(window.GetDevicePixelRatio().x(), 1.0));
	if (window.showPointCloud && selectedPointsDrawCount > 0 && res.pointVAO) {
		geometrySelectionShader->SetBool("useConfidenceFilter", true);
		geometrySelectionShader->SetFloat("pointSize", window.pointSize * 2.5f * dpr);
		geometrySelectionShader->SetVector2("confidenceWindow", res.confidenceWindow);
		res.pointVAO->Bind();
		selectedPointsEBO->Bind();
		GL_CHECK(glDrawElements(GL_POINTS, static_cast<GLsizei>(selectedPointsDrawCount), GL_UNSIGNED_INT, nullptr));
		GL_CHECK(glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0));
		res.pointVAO->Unbind();
	}

	if (window.showMesh && selectedFacesIndexCount > 0 && res.meshVAO) {
		// Mesh location 1 holds packed normals (not confidence); disable confidence filtering
		geometrySelectionShader->SetBool("useConfidenceFilter", false);
		GL_CHECK(glPolygonMode(GL_FRONT_AND_BACK, GL_LINE));
		GL_CHECK(glEnable(GL_POLYGON_OFFSET_LINE));
		GL_CHECK(glPolygonOffset(-1.f, -1.f));
		res.meshVAO->Bind();
		selectedFacesEBO->Bind();
		GL_CHECK(glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(selectedFacesIndexCount), GL_UNSIGNED_INT, nullptr));
		// Restore layer's own meshEBO binding inside its VAO
		if (res.meshEBO)
			res.meshEBO->Bind();
		res.meshVAO->Unbind();
		GL_CHECK(glDisable(GL_POLYGON_OFFSET_LINE));
		GL_CHECK(glPolygonMode(GL_FRONT_AND_BACK, GL_FILL));
	}

	geometrySelectionShader->SetBool("useHighlight", false);
	GL_CHECK(glDisable(GL_BLEND));
}

void Renderer::ReleaseEDLBuffers() {
	if (edlColorTex) { GL_CHECK(glDeleteTextures(1, &edlColorTex)); edlColorTex = 0; }
	if (edlDepthTex) { GL_CHECK(glDeleteTextures(1, &edlDepthTex)); edlDepthTex = 0; }
	if (edlFBO) { GL_CHECK(glDeleteFramebuffers(1, &edlFBO)); edlFBO = 0; }
	if (edlMSAAColorRBO) { GL_CHECK(glDeleteRenderbuffers(1, &edlMSAAColorRBO)); edlMSAAColorRBO = 0; }
	if (edlMSAADepthRBO) { GL_CHECK(glDeleteRenderbuffers(1, &edlMSAADepthRBO)); edlMSAADepthRBO = 0; }
	if (edlMSAARFBO) { GL_CHECK(glDeleteFramebuffers(1, &edlMSAARFBO)); edlMSAARFBO = 0; }
	edlFBOSize = cv::Size(0, 0);
	edlFBOSamples = 0;
}

void Renderer::EnsureEDLBuckets(int width, int height, int samples) {
	if (samples > 1) {
		GLint maxSamples = 0;
		glGetIntegerv(GL_MAX_SAMPLES, &maxSamples);
		samples = MINF(samples, maxSamples > 1 ? maxSamples : 0);
	}
	if (edlFBO != 0 && edlFBOSize.width == width && edlFBOSize.height == height && edlFBOSamples == samples)
		return;
	ReleaseEDLBuffers();
	edlFBOSize = cv::Size(width, height);
	edlFBOSamples = samples;

	GL_CHECK(glGenTextures(1, &edlColorTex));
	GL_CHECK(glBindTexture(GL_TEXTURE_2D, edlColorTex));
	GL_CHECK(glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, width, height, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr));
	GL_CHECK(glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST));
	GL_CHECK(glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST));
	GL_CHECK(glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE));
	GL_CHECK(glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE));

	GL_CHECK(glGenTextures(1, &edlDepthTex));
	GL_CHECK(glBindTexture(GL_TEXTURE_2D, edlDepthTex));
	GL_CHECK(glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT32F, width, height, 0, GL_DEPTH_COMPONENT, GL_FLOAT, nullptr));
	GL_CHECK(glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST));
	GL_CHECK(glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST));
	GL_CHECK(glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE));
	GL_CHECK(glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE));
	GL_CHECK(glBindTexture(GL_TEXTURE_2D, 0));

	GL_CHECK(glGenFramebuffers(1, &edlFBO));
	GL_CHECK(glBindFramebuffer(GL_FRAMEBUFFER, edlFBO));
	GL_CHECK(glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, edlColorTex, 0));
	GL_CHECK(glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, edlDepthTex, 0));
	ASSERT(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE);

	if (samples > 1) {
		GL_CHECK(glGenRenderbuffers(1, &edlMSAAColorRBO));
		GL_CHECK(glBindRenderbuffer(GL_RENDERBUFFER, edlMSAAColorRBO));
		GL_CHECK(glRenderbufferStorageMultisample(GL_RENDERBUFFER, samples, GL_RGBA8, width, height));
		GL_CHECK(glGenRenderbuffers(1, &edlMSAADepthRBO));
		GL_CHECK(glBindRenderbuffer(GL_RENDERBUFFER, edlMSAADepthRBO));
		GL_CHECK(glRenderbufferStorageMultisample(GL_RENDERBUFFER, samples, GL_DEPTH_COMPONENT32F, width, height));
		GL_CHECK(glBindRenderbuffer(GL_RENDERBUFFER, 0));
		GL_CHECK(glGenFramebuffers(1, &edlMSAARFBO));
		GL_CHECK(glBindFramebuffer(GL_FRAMEBUFFER, edlMSAARFBO));
		GL_CHECK(glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, edlMSAAColorRBO));
		GL_CHECK(glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, edlMSAADepthRBO));
		ASSERT(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE);
	}
	GL_CHECK(glBindFramebuffer(GL_FRAMEBUFFER, 0));
}

void Renderer::BeginEDLPass(const cv::Size& vpSize, const Eigen::Vector4f& clearColor, int msaaSamples) {
	if (vpSize.width <= 0 || vpSize.height <= 0)
		return;
	EnsureEDLBuckets(vpSize.width, vpSize.height, msaaSamples);
	GL_CHECK(glBindFramebuffer(GL_FRAMEBUFFER, edlMSAARFBO ? edlMSAARFBO : edlFBO));
	GL_CHECK(glViewport(0, 0, vpSize.width, vpSize.height));
	currentViewport = cv::Rect(0, 0, vpSize.width, vpSize.height);
	GL_CHECK(glClearColor(clearColor.x(), clearColor.y(), clearColor.z(), clearColor.w()));
	GL_CHECK(glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT));
}

void Renderer::EndEDLPassAndComposite(const Camera& camera, float strength,
	const cv::Rect& dstRect, const Eigen::Vector2f& uvMin, const Eigen::Vector2f& uvMax)
{
	if (!edlFBO || !edlShader || edlFBOSize.width <= 0 || edlFBOSize.height <= 0)
		return;
	const bool useScissor = dstRect.width > 0 && dstRect.height > 0;
	// Resolve MSAA once before the first composite pass (uvMin == 0 && uvMax.x > 0)
	if (edlMSAARFBO && (!useScissor || dstRect.x == 0)) {
		GL_CHECK(glBindFramebuffer(GL_READ_FRAMEBUFFER, edlMSAARFBO));
		GL_CHECK(glBindFramebuffer(GL_DRAW_FRAMEBUFFER, edlFBO));
		GL_CHECK(glBlitFramebuffer(0, 0, edlFBOSize.width, edlFBOSize.height,
			0, 0, edlFBOSize.width, edlFBOSize.height,
			GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT, GL_NEAREST));
	}

	GL_CHECK(glBindFramebuffer(GL_FRAMEBUFFER, 0));
	GL_CHECK(glViewport(0, 0, edlFBOSize.width, edlFBOSize.height));
	currentViewport = cv::Rect(0, 0, edlFBOSize.width, edlFBOSize.height);
	if (useScissor) {
		GL_CHECK(glEnable(GL_SCISSOR_TEST));
		GL_CHECK(glScissor(dstRect.x, dstRect.y, dstRect.width, dstRect.height));
	}
	// the shader passes the scene depth on: what is drawn next (navigation gizmos) is hidden by the scene
	GL_CHECK(glDepthFunc(GL_ALWAYS));
	GL_CHECK(glDisable(GL_BLEND));

	edlShader->Use();
	edlShader->SetVector2("texelSize", Eigen::Vector2f(1.f / edlFBOSize.width, 1.f / edlFBOSize.height));
	edlShader->SetVector2("uvMin", uvMin);
	edlShader->SetVector2("uvMax", uvMax);
	edlShader->SetFloat("edlStrength", strength);
	edlShader->SetFloat("nearPlane", static_cast<float>(camera.GetNearPlane()));
	edlShader->SetFloat("farPlane", static_cast<float>(camera.GetFarPlane()));
	edlShader->SetBool("isOrtho", camera.IsOrthographic());

	GL_CHECK(glActiveTexture(GL_TEXTURE0));
	GL_CHECK(glBindTexture(GL_TEXTURE_2D, edlColorTex));
	GL_CHECK(glActiveTexture(GL_TEXTURE1));
	GL_CHECK(glBindTexture(GL_TEXTURE_2D, edlDepthTex));

	GL_CHECK(glBindVertexArray(edlEmptyVAO));
	GL_CHECK(glDrawArrays(GL_TRIANGLES, 0, 3));
	GL_CHECK(glBindVertexArray(0));

	if (useScissor)
		GL_CHECK(glDisable(GL_SCISSOR_TEST));
	GL_CHECK(glActiveTexture(GL_TEXTURE0));
	GL_CHECK(glDepthFunc(GL_LESS));
}

void Renderer::EndFrame() {
}

void Renderer::ReleasePickerBuffers() {
	if (pickIDTex) { GL_CHECK(glDeleteTextures(1, &pickIDTex)); pickIDTex = 0; }
	if (pickDepthRBO) { GL_CHECK(glDeleteRenderbuffers(1, &pickDepthRBO)); pickDepthRBO = 0; }
	if (pickFBO) { GL_CHECK(glDeleteFramebuffers(1, &pickFBO)); pickFBO = 0; }
}

void Renderer::EnsurePickFBO() {
	if (pickFBO != 0)
		return;
	GL_CHECK(glGenTextures(1, &pickIDTex));
	GL_CHECK(glBindTexture(GL_TEXTURE_2D, pickIDTex));
	GL_CHECK(glTexImage2D(GL_TEXTURE_2D, 0, GL_R32UI, PICK_FBO_SIZE, PICK_FBO_SIZE, 0, GL_RED_INTEGER, GL_UNSIGNED_INT, nullptr));
	GL_CHECK(glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST));
	GL_CHECK(glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST));
	GL_CHECK(glBindTexture(GL_TEXTURE_2D, 0));

	GL_CHECK(glGenRenderbuffers(1, &pickDepthRBO));
	GL_CHECK(glBindRenderbuffer(GL_RENDERBUFFER, pickDepthRBO));
	GL_CHECK(glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT24, PICK_FBO_SIZE, PICK_FBO_SIZE));
	GL_CHECK(glBindRenderbuffer(GL_RENDERBUFFER, 0));

	GL_CHECK(glGenFramebuffers(1, &pickFBO));
	GL_CHECK(glBindFramebuffer(GL_FRAMEBUFFER, pickFBO));
	GL_CHECK(glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, pickIDTex, 0));
	GL_CHECK(glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, pickDepthRBO));
	ASSERT(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE);
	GL_CHECK(glBindFramebuffer(GL_FRAMEBUFFER, 0));
}

// Fixed tiny 32x32 sub-frustum GPU pick with direct CPU vertex lookup (zero glGetBufferSubData stalls).
Renderer::PickResult Renderer::PickPrimitiveAt(const Point2f& screenPos, int radius, const Window& window) {
	const cv::Size& fullSize = window.GetSize();
	if (fullSize.width <= 0 || fullSize.height <= 0)
		return {};
	EnsurePickFBO();

	const int half = CLAMP(radius, 1, (PICK_FBO_SIZE - 1) / 2);
	const int winSize = 2 * half + 1;

	int cursorSide = 0;
	cv::Rect vpRect(0, 0, fullSize.width, fullSize.height);
	const Camera* pickCam = &window.GetCamera();
	if (window.compareMode) {
		cursorSide = screenPos.x >= static_cast<float>(window.GetCompareSplitX()) ? 1 : 0;
		vpRect = window.GetCompareViewport(cursorSide);
		pickCam = &window.GetSideCamera(cursorSide);
	}
	if (vpRect.width <= 0 || vpRect.height <= 0)
		return {};

	// Build sub-frustum pick matrix zooming the (winSize x winSize) cursor window into [-1, 1] NDC
	const double glCursorX = static_cast<double>(screenPos.x) - vpRect.x;
	const double glCursorY = static_cast<double>(fullSize.height - 1) - static_cast<double>(screenPos.y) - vpRect.y;
	Eigen::Matrix4d pickMat = Eigen::Matrix4d::Identity();
	pickMat(0, 0) = static_cast<double>(vpRect.width) / winSize;
	pickMat(1, 1) = static_cast<double>(vpRect.height) / winSize;
	pickMat(0, 3) = (static_cast<double>(vpRect.width) - 2.0 * glCursorX) / winSize;
	pickMat(1, 3) = (static_cast<double>(vpRect.height) - 2.0 * glCursorY) / winSize;

	const Eigen::Matrix4d viewMat = BuildShiftedViewMatrix(*pickCam);
	const Eigen::Matrix4d projMat = pickMat * pickCam->GetProjectionMatrix();
	const Eigen::Matrix4d vpMat = projMat * viewMat;

	ViewProjectionData vpData;
	vpData.view = viewMat.cast<float>();
	vpData.projection = projMat.cast<float>();
	vpData.viewProjection = vpMat.cast<float>();
	vpData.cameraPos = (pickCam->GetPosition() - sceneOrigin).cast<float>();
	viewProjectionUBO->Update(vpData);

	Frustum pickFrustum;
	pickFrustum.Extract(vpData.viewProjection);

	GL_CHECK(glBindFramebuffer(GL_FRAMEBUFFER, pickFBO));
	GL_CHECK(glViewport(0, 0, winSize, winSize));
	const bool swipeScissor = window.compareMode == Window::COMPARE_SWIPE;
	if (swipeScissor) {
		const int splitX = window.GetCompareSplitX();
		const int minWinX = static_cast<int>(std::floor(glCursorX)) - half;
		const int scX = cursorSide == 0 ? 0 : CLAMP(splitX - minWinX, 0, winSize);
		const int scW = cursorSide == 0 ? CLAMP(splitX - minWinX, 0, winSize) : (winSize - scX);
		if (scW <= 0) {
			GL_CHECK(glBindFramebuffer(GL_FRAMEBUFFER, 0));
			GL_CHECK(glViewport(0, 0, fullSize.width, fullSize.height));
			return {};
		}
		GL_CHECK(glEnable(GL_SCISSOR_TEST));
		GL_CHECK(glScissor(scX, 0, scW, winSize));
	}
	const GLuint clearID = NO_ID;
	GL_CHECK(glClearBufferuiv(GL_COLOR, 0, &clearID));
	GL_CHECK(glClear(GL_DEPTH_BUFFER_BIT));

	struct PickRange {
		uint32_t layerID;
		uint32_t baseID;
		uint32_t count;
		bool isPoint;
	};
	std::vector<PickRange> ranges;
	uint32_t nextID = 0;
	const Scene& scene = window.GetScene();

	if (window.showMesh) {
		pickerMeshShader->Use();
		for (uint32_t id : layerOrder) {
			const Scene::Layer* layer = scene.GetLayerByID(id);
			if (!layer || !layer->visible)
				continue;
			if (window.compareMode && layer->compareRight != (cursorSide == 1))
				continue;
			const auto it = layerResources.find(id);
			if (it == layerResources.end() || !it->second.meshVAO || it->second.submeshes.empty())
				continue;
			const LayerGPUResources& res = it->second;
			const size_t flatBase = FindLayerFlatSubMeshBase(id);
			res.meshVAO->Bind();
			for (size_t si = 0; si < res.submeshes.size(); ++si) {
				if (!IsSubMeshVisible(window, id, si, flatBase))
					continue;
				const MeshSubMesh& sm = res.submeshes[si];
				if (!pickFrustum.Intersects(sm.bounds))
					continue;
				const uint32_t baseFaceOffset = sm.indexOffset / 3;
				pickerMeshShader->SetUInt("uBaseID", nextID + baseFaceOffset);
				const void* indexPtr = reinterpret_cast<const void*>(static_cast<size_t>(sm.indexOffset) * sizeof(uint32_t));
				GL_CHECK(glDrawElementsBaseVertex(GL_TRIANGLES, static_cast<GLsizei>(sm.faceCount * 3), GL_UNSIGNED_INT, indexPtr, static_cast<GLint>(sm.vertexOffset)));
			}
			res.meshVAO->Unbind();
			ranges.push_back({ id, nextID, res.totalFaces, false });
			nextID += res.totalFaces;
		}
	}

	if (window.showPointCloud) {
		const float dpr = static_cast<float>(MAXF(window.GetDevicePixelRatio().x(), 1.0));
		const float effectivePointSize = window.pointSize * dpr;
		const bool cullPointChunks = effectivePointSize <= 2.f;
		pickerPointsShader->Use();
		pickerPointsShader->SetFloat("pointSize", effectivePointSize);
		for (uint32_t id : layerOrder) {
			const Scene::Layer* layer = scene.GetLayerByID(id);
			if (!layer || !layer->visible)
				continue;
			if (window.compareMode && layer->compareRight != (cursorSide == 1))
				continue;
			const auto it = layerResources.find(id);
			if (it == layerResources.end() || !it->second.pointVAO || it->second.pointCount == 0)
				continue;
			const LayerGPUResources& res = it->second;
			pickerPointsShader->SetVector2("confidenceWindow", res.confidenceWindow);
			pickerPointsShader->SetUInt("uBaseID", nextID);
			res.pointVAO->Bind();
			for (const PointChunk& chunk : res.pointChunks) {
				if (cullPointChunks && !pickFrustum.Intersects(chunk.bounds))
					continue;
				GL_CHECK(glDrawArrays(GL_POINTS, static_cast<GLint>(chunk.offset), static_cast<GLsizei>(chunk.count)));
			}
			res.pointVAO->Unbind();
			ranges.push_back({ id, nextID, static_cast<uint32_t>(res.pointCount), true });
			nextID += static_cast<uint32_t>(res.pointCount);
		}
	}

	const size_t numPixels = static_cast<size_t>(winSize) * static_cast<size_t>(winSize);
	std::vector<GLuint> idBuf(numPixels);
	std::vector<float> depthBuf(numPixels);
	GL_CHECK(glPixelStorei(GL_PACK_ALIGNMENT, 1));
	GL_CHECK(glReadBuffer(GL_COLOR_ATTACHMENT0));
	GL_CHECK(glReadPixels(0, 0, winSize, winSize, GL_RED_INTEGER, GL_UNSIGNED_INT, idBuf.data()));
	GL_CHECK(glReadPixels(0, 0, winSize, winSize, GL_DEPTH_COMPONENT, GL_FLOAT, depthBuf.data()));

	if (swipeScissor)
		GL_CHECK(glDisable(GL_SCISSOR_TEST));
	GL_CHECK(glBindFramebuffer(GL_FRAMEBUFFER, 0));
	GL_CHECK(glViewport(0, 0, fullSize.width, fullSize.height));
	UpdateViewProjection(window.GetCamera());

	float bestDepth = FLT_MAX;
	GLuint bestID = NO_ID;
	for (size_t i = 0; i < numPixels; ++i) {
		if (idBuf[i] != NO_ID && depthBuf[i] < bestDepth) {
			bestDepth = depthBuf[i];
			bestID = idBuf[i];
		}
	}
	if (bestID == NO_ID)
		return {};

	// Resolve hit directly from CPU MVS::Scene (zero glGetBufferSubData stalls)
	for (const PickRange& pr : ranges) {
		if (bestID < pr.baseID || bestID >= pr.baseID + pr.count)
			continue;
		const Scene::Layer* layer = scene.GetLayerByID(pr.layerID);
		const auto it = layerResources.find(pr.layerID);
		if (!layer || it == layerResources.end())
			return {};
		const LayerGPUResources& res = it->second;
		PickResult result;
		result.layerID = pr.layerID;
		result.isPoint = pr.isPoint;
		const uint32_t relID = bestID - pr.baseID;
		if (pr.isPoint) {
			const uint32_t origIdx = res.MapBufferToPoint(relID);
			if (origIdx == NO_ID || origIdx >= layer->scene.pointcloud.points.size())
				return {};
			result.index = origIdx;
			result.points[0] = layer->scene.pointcloud.points[origIdx];
		} else {
			if (relID >= res.globalFaceToLocal.size())
				return {};
			const uint32_t origFace = res.globalFaceToLocal[relID];
			if (origFace == NO_ID || origFace >= layer->scene.mesh.faces.size())
				return {};
			result.index = origFace;
			const MVS::Mesh::Face& face = layer->scene.mesh.faces[origFace];
			result.points[0] = layer->scene.mesh.vertices[face[0]];
			result.points[1] = layer->scene.mesh.vertices[face[1]];
			result.points[2] = layer->scene.mesh.vertices[face[2]];
		}
		return result;
	}
	return {};
}
/*----------------------------------------------------------------*/
