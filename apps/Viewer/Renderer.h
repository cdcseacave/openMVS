/*
 * Renderer.h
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

#pragma once

#include "Camera.h"
#include "Image.h"
#include "Shader.h"
#include "BufferObjects.h"

namespace VIEWER {

// Forward declarations
class Window;
class Scene;

struct ViewProjectionData {
	EIGEN_MAKE_ALIGNED_OPERATOR_NEW
	Eigen::Matrix4f view;
	Eigen::Matrix4f projection;
	Eigen::Matrix4f viewProjection;
	Eigen::Vector3f cameraPos;
	float padding = 0; // Alignment
};

struct LightingData {
	Eigen::Vector3f lightDirection;
	float lightIntensity = 0;
	Eigen::Vector3f lightColor;
	float ambientStrength = 0;
	Eigen::Vector3f ambientColor;
	float padding = 0; // Alignment
};

// 6-plane frustum extracted from a view-projection matrix (Gribb-Hartmann method)
struct Frustum {
	Eigen::Vector4f planes[6]; // (nx, ny, nz, d) pointing inward
	void Extract(const Eigen::Matrix4f& vp);
	bool Intersects(const AABB3f& box) const;
};

class Renderer {
public:
	static constexpr int PICK_FBO_SIZE = 32;
	static constexpr size_t POINT_CHUNK_THRESHOLD = 65536;
	static constexpr size_t POINT_LOD_BUDGET = 2000000;

	struct PickResult {
		uint32_t index{NO_ID};
		uint32_t layerID{NO_ID};
		Point3f points[3];
		bool isPoint{false};
		bool IsValid() const { return index != NO_ID && layerID != NO_ID; }
	};

private:
	// Contiguous spatial chunk of a layer's point cloud (used for frustum culling and interactive LOD)
	struct PointChunk {
		size_t offset{0};
		size_t count{0};
		AABB3f bounds{true}; // shifted by sceneOrigin
		// (the points of a spatial chunk are shuffled: any prefix is a uniform sample of it)
		GLsizei GetDrawCount(float lodFraction) const {
			return lodFraction < 1.f ? MAXF(1, static_cast<GLsizei>(count * lodFraction)) : static_cast<GLsizei>(count);
		}
	};

	// One drawable sub-mesh belonging to a layer
	struct MeshSubMesh {
		uint32_t vertexOffset{0}; // base vertex inside layer mesh VBOs (used with glDrawElementsBaseVertex)
		uint32_t indexOffset{0};  // starting triangle index inside layer mesh EBO
		uint32_t faceCount{0};
		uint32_t textureIndex{NO_ID}; // index into LayerGPUResources::textures (NO_ID = untextured)
		AABB3f bounds{true}; // shifted by sceneOrigin
	};

	// Per-layer GPU resources: toggling visibility or adding/removing a layer never re-uploads untouched layers
	struct LayerGPUResources {
		uint32_t layerID{NO_ID};
		uint32_t uploadedRevision{NO_ID};
		Eigen::Vector3d uploadedOrigin{0.0, 0.0, 0.0};

		// Point cloud (optional packed 4-byte normals for instanced normal-line rendering)
		std::unique_ptr<VAO> pointVAO;
		std::unique_ptr<VBO> pointPosVBO;
		std::unique_ptr<VBO> pointColorVBO; // RGBA8: RGB + quantized confidence in alpha
		std::unique_ptr<VAO> pointNormalsVAO;
		std::unique_ptr<VBO> pointNormalVBO; // GL_INT_2_10_10_10_REV (4 bytes/point)
		size_t pointCount{0};
		bool hasPointNormals{false};
		Eigen::Vector2f confidenceWindow{-1.f, 2.f};
		std::vector<PointChunk> pointChunks;
		// When spatially chunked, maps GPU buffer index -> original MVS point index (and inverse)
		std::vector<uint32_t> chunkToOriginalPoint;
		std::vector<uint32_t> originalToChunkPoint;

		// Mesh (optional texcoord VBO allocated only when layer has textures)
		std::unique_ptr<VAO> meshVAO;
		std::unique_ptr<VBO> meshPosVBO;
		std::unique_ptr<VBO> meshNormalVBO; // GL_INT_2_10_10_10_REV (4 bytes/vertex)
		std::unique_ptr<VBO> meshTexCoordVBO;
		std::unique_ptr<VBO> meshEBO;
		std::vector<MeshSubMesh> submeshes;
		ImageArr textures;
		std::vector<uint32_t> localToGlobalFace;
		std::vector<uint32_t> globalFaceToLocal;
		std::vector<uint32_t> globalFaceToSubMesh;
		uint32_t totalFaces{0};

		// Cameras (rebuilt only when camera display settings change)
		std::unique_ptr<VAO> cameraVAO;
		std::unique_ptr<VBO> cameraVBO;
		std::unique_ptr<VBO> cameraColorVBO;
		std::unique_ptr<VBO> cameraEBO;
		size_t cameraPointIndexCount{0};
		size_t cameraLineIndexCount{0};
		float uploadedCameraDepth{-1.f};
		bool uploadedCameraLookAt{false};
		bool uploadedCameraJet{false};
		Point3f uploadedCameraColor{0.f, 0.f, 0.f};
		bool uploadedCameraDots{false};

		void SetPointNormalsAttributes(size_t firstPoint) const;
		uint32_t MapPointToBuffer(uint32_t originalIdx) const {
			return originalToChunkPoint.empty() ? originalIdx : (originalIdx < originalToChunkPoint.size() ? originalToChunkPoint[originalIdx] : NO_ID);
		}
		uint32_t MapBufferToPoint(uint32_t bufferIdx) const {
			return chunkToOriginalPoint.empty() ? bufferIdx : (bufferIdx < chunkToOriginalPoint.size() ? chunkToOriginalPoint[bufferIdx] : NO_ID);
		}
	};

	struct SubMeshRef {
		uint32_t layerID{NO_ID};
		size_t localSubMeshIdx{0};
	};

	// Uniform Buffer Objects
	std::unique_ptr<UBO> viewProjectionUBO;
	std::unique_ptr<UBO> lightingUBO;

	// Cached camera/viewport/origin state (eliminates synchronous glGet* calls)
	Eigen::Vector3d sceneOrigin{0.0, 0.0, 0.0};
	cv::Rect currentViewport{0, 0, 1, 1};
	Eigen::Matrix4f currentViewProj{Eigen::Matrix4f::Identity()};
	Frustum currentFrustum;
	bool lastFrameUsedLOD{false};

	// Per-layer GPU storage in layer display order
	std::unordered_map<uint32_t, LayerGPUResources> layerResources;
	std::vector<uint32_t> layerOrder;
	std::vector<SubMeshRef> flatSubMeshes; // flat index list matching Window::meshSubMeshVisible
	std::vector<uint32_t> layerPassFilter; // compare view pass filter (empty = draw all)

	// Shaders
	std::unique_ptr<Shader> pointCloudShader;
	std::unique_ptr<Shader> pointCloudNormalsShader;
	std::unique_ptr<Shader> meshShader;
	std::unique_ptr<Shader> meshTexturedShader;
	std::unique_ptr<Shader> geometrySelectionShader;
	std::unique_ptr<Shader> cameraShader;
	std::unique_ptr<Shader> imageOverlayShader;
	std::unique_ptr<Shader> selectionShader;
	std::unique_ptr<Shader> selectionOverlayShader;
	std::unique_ptr<Shader> boundsShader;
	std::unique_ptr<Shader> axesShader;
	std::unique_ptr<Shader> gizmoShader;
	std::unique_ptr<Shader> pickerMeshShader;
	std::unique_ptr<Shader> pickerPointsShader;
	std::unique_ptr<Shader> edlShader;

	// Batched selection highlighting EBOs
	std::unique_ptr<VBO> selectedPointsEBO;
	std::unique_ptr<VBO> selectedFacesEBO;
	uint64_t selectedGeomRevision = 0;
	uint32_t selectedGeomLayerID = NO_ID;
	size_t selectedSubMeshMaskHash = 0;
	uint32_t selectedPointsDrawCount = 0;
	uint32_t selectedFacesIndexCount = 0;

	// Image overlay static unit meshes
	struct OverlayMesh {
		std::unique_ptr<VAO> vao;
		std::unique_ptr<VBO> vbo;
		std::unique_ptr<VBO> ebo;
		size_t indexCount = 0;
	};
	OverlayMesh imageOverlayQuad;
	OverlayMesh imageOverlaySphere;

	// Primary selection highlight lines (instanced screen-space quads)
	std::unique_ptr<VAO> selectionVAO;
	std::unique_ptr<VBO> selectionVBO;
	size_t selectionPrimitiveCount = 0;
	AABB3f selectionBounds{true}; // of the selection lines, in world coordinates
	size_t neighborSelectionPrimitiveCount = 0;

	// Selection overlay rendering (2D screen space)
	std::unique_ptr<VAO> selectionOverlayVAO;
	std::unique_ptr<VBO> selectionOverlayVBO;
	size_t selectionOverlayVertexCount = 0;

	// Bounds & bounding-box edit handles
	std::unique_ptr<VAO> boundsVAO;
	std::unique_ptr<VBO> boundsVBO;
	size_t boundsPrimitiveCount = 0;
	std::unique_ptr<VAO> bboxHandleVAO;
	std::unique_ptr<VBO> bboxHandleVBO;

	// Coordinate axes
	std::unique_ptr<VAO> axesVAO;
	std::unique_ptr<VBO> axesVBO, axesColorVBO;

	// Arcball gizmos & OBB rotation rings
	std::unique_ptr<VAO> gizmoVAO;
	std::unique_ptr<VBO> gizmoVBO, gizmoEBO;
	size_t gizmoCircleIndexCount = 0;
	size_t gizmoCenterAxesBaseVertex = 0;
	size_t gizmoCenterAxesVertexCount = 0;

	// Fixed tiny sub-frustum picker FBO (32x32, ~8 KB VRAM)
	GLuint pickFBO = 0;
	GLuint pickIDTex = 0;
	GLuint pickDepthRBO = 0;

	// Eye-Dome Lighting (EDL) offscreen pass (optional MSAA FBO resolved into single-sample textures)
	GLuint edlMSAARFBO = 0;
	GLuint edlMSAAColorRBO = 0;
	GLuint edlMSAADepthRBO = 0;
	GLuint edlFBO = 0;
	GLuint edlColorTex = 0;
	GLuint edlDepthTex = 0;
	GLuint edlEmptyVAO = 0;
	cv::Size edlFBOSize{0, 0};
	int edlFBOSamples = 0;

public:
	Renderer();
	~Renderer();

	bool Initialize();
	void Release();
	void Reset();

	// Incremental layer synchronization and targeted uploads
	void SyncLayers(const Scene& sceneController, const Window& window, bool forceRebuild = false);
	void SetPointConfidence(uint32_t layerID, const PointConfidenceFilter& filter);
	void UploadCameras(const Window& window);
	void UploadSelection(const Window& window);
	void UploadBounds(const MVS::Scene& scene);
	void SetCurrentViewport(const cv::Rect& viewport) { currentViewport = viewport; }

	// Rendering
	void BeginFrame(const Camera& camera, const Eigen::Vector4f& clearColor);
	void UpdateViewProjection(const Camera& camera);
	void SetLighting(const Eigen::Vector3f& direction, float intensity, const Eigen::Vector3f& color);

	void RenderPointCloud(const Window& window);
	void RenderPointCloudNormals(const Window& window);
	void RenderMesh(const Window& window);
	void RenderCameras(const Window& window);
	void RenderImageOverlays(const Window& window, bool bActiveLayerPass);
	void RenderSelection(const Window& window);
	void RenderSelectionOverlay(const Window& window);
	void RenderSelectedGeometry(const Window& window);
	void RenderBounds();
	void RenderBoundingBoxGizmos(const OBB3f& obb,
	                             int hoverCornerIdx = -1,
	                             int hoverFaceIdx = -1,
	                             int hoverAxisIdx = -1);
	void RenderCoordinateAxes(const Camera& camera);
	void RenderArcballGizmos(const Camera& camera, const class ArcballControls& controls);

	void BeginEDLPass(const cv::Size& vpSize, const Eigen::Vector4f& clearColor, int msaaSamples);
	void EndEDLPassAndComposite(const Camera& camera, float strength,
		const cv::Rect& dstRect = cv::Rect(0, 0, 0, 0),
		const Eigen::Vector2f& uvMin = Eigen::Vector2f(0.f, 0.f),
		const Eigen::Vector2f& uvMax = Eigen::Vector2f(1.f, 1.f));
	bool HasVisiblePointCloud(const Scene& sceneController) const;
	bool DidUseLODLastFrame() const { return lastFrameUsedLOD; }
	const AABB3f& GetSelectionBounds() const { return selectionBounds; }

	PickResult PickPrimitiveAt(const Point2f& screenPos, int radius, const Window& window);

	void EndFrame();

	// Getters
	size_t GetMeshSubMeshCount() const { return flatSubMeshes.size(); }
	uint32_t GetMeshSubMeshLayerID(size_t submeshIdx) const {
		return submeshIdx < flatSubMeshes.size() ? flatSubMeshes[submeshIdx].layerID : NO_ID;
	}
	uint32_t GetLayerUploadedRevision(uint32_t layerID) const {
		const auto it = layerResources.find(layerID);
		return it != layerResources.end() ? it->second.uploadedRevision : NO_ID;
	}

	// Compare split view: restrict scene passes to a subset of layers (empty = all)
	void SetLayerPassFilter(std::vector<uint32_t> layerIDs) { layerPassFilter = std::move(layerIDs); }
	void ClearLayerPassFilter() { layerPassFilter.clear(); }
	bool IsLayerInPass(uint32_t layerID) const {
		return layerPassFilter.empty() ||
			std::find(layerPassFilter.begin(), layerPassFilter.end(), layerID) != layerPassFilter.end();
	}

private:
	float ComputePointLODFraction(const Window& window) const;
	void CreateShaders();
	void CreateBuffers();
	void RebuildFlatSubMeshList();
	void UploadLayerPoints(LayerGPUResources& res, const MVS::PointCloud& pointcloud, const PointConfidenceFilter& confFilter, bool hasConfidence);
	void UploadLayerMesh(LayerGPUResources& res, const MVS::Mesh& mesh);
	void UploadLayerCameras(LayerGPUResources& res, const MVS::Scene& scene, const ImageArr& images,
		float depth, bool displayDots, bool showLookAt, bool useJetColor, const Point3f& solidColor);
	void BuildSelectionEBOs(const Window& window, const LayerGPUResources& res, uint32_t layerID, size_t subMeshHash);
	bool IsSubMeshVisible(const Window& window, uint32_t layerID, size_t localIdx, size_t flatBaseIdx) const;
	size_t FindLayerFlatSubMeshBase(uint32_t layerID) const;
	Eigen::Matrix4d BuildShiftedViewMatrix(const Camera& camera) const;

	void SetupImageOverlayBuffers();
	void SetupSelectionBuffers();
	void SetupSelectionOverlayBuffers();
	void SetupBoundsBuffers();
	void SetupBBoxHandleBuffers();
	void SetupAxesBuffers();
	void SetupGizmoBuffers();

	static void BuildCircleLineSegments(int numSegments, float radius,
	                                    std::vector<float>& vertices,
	                                    std::vector<uint32_t>& indices,
	                                    uint32_t baseIndex = 0);

	void EnsurePickFBO();
	void ReleasePickerBuffers();
	void EnsureEDLBuckets(int width, int height, int samples);
	void ReleaseEDLBuffers();
};
/*----------------------------------------------------------------*/

} // namespace VIEWER
