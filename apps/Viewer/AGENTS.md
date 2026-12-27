# Viewer Application

Interactive 3D visualization and workflow execution tool for OpenMVS scenes. Lives in the `VIEWER` namespace.

## Architecture

### Class Composition

```
Scene (top-level container)
├── LayerArr            — independently visible scene/geometry layers
│   └── Layer
│       ├── MVS::Scene  — core photogrammetry data
│       ├── ImageArr    — valid photographs for this layer
│       └── appearance, bounds, renderBounds, working folder, dirty/pointConfidence state
├── Window              — GLFW window + event loop
│   ├── Camera          — view/projection matrices, perspective/orthographic
│   ├── Renderer        — OpenGL rendering, GPU buffers, shaders, picker FBO
│   ├── UI              — ImGui interface (panels, dialogs, menus)
│   ├── ArcballControls — virtual trackball navigation
│   ├── FirstPersonControls — FPS-style free-flight camera
│   ├── SelectionController — geometry selection (box/lasso/circle)
│   └── BoundingBoxEditController — interactive OBB editing (`CONTROL_BBOX_EDIT`)
└── Workflow state      — async pipeline execution with worker thread
```

### Precompiled Header Chain
`Common.h` → `MVS/Common.h` → `glad/gl.h` (GLAD 2, `_USE_GLAD2`) or `glad/glad.h` (GLAD 1) → `GLFW/glfw3.h` → `OpenGLDebug.h`; Common.h is the only place choosing the loader, so every Viewer file gets OpenGL by including it

### Coordinate System
`Common.h` defines `gs_convert` — a static 4x4 matrix converting from OpenGL default (Y-up) to camera coordinates (Y-down, Z-backward/NADIR). Helper functions `TransW2L(R,t)` and `TransL2W(R,t)` build world-to-local and local-to-world 4x4 Eigen matrices from rotation + translation.

## Application Lifecycle

```
main() [Viewer.cpp]
  → Application::Initialize()     — boost::program_options, logging
  → Scene::Initialize(size, name, file, geometry)
      → Window::Initialize()      — GLFW context, OpenGL setup, ImGui init
      → Scene::Open()             — load MVS project (if file provided)
  → Scene::Run() → Window::Run()  — main event loop
```

### Event Loop (`Window::Run`)
1. Check `ShouldClose()` and skip rendering while iconified or zero-sized
2. Wait/poll events BEFORE updating timing: `glfwPollEvents()` when continuous/animating/moving, `glfwWaitEventsTimeout(0.05)` while workflows run or menus/popups need periodic redraw, or `glfwWaitEvents()` when idle
3. `UpdateTiming()` (clamped `<= 0.1s` for camera controls) → `Scene::CheckWorkflowCompletion()` (drains async layer loads and finalizes workflows) → active control `update(deltaTime)`
4. Measure `Render()` → `glfwSwapBuffers()` (VSync enabled by default) → `UI::UpdateFrameStats()`

Use `Window::RequestRedraw()` to post a GLFW event that wakes the wait-for-events loop.

### Background Worker
`Scene::thread` processes `Scene::events` for async workflow execution, image loading (`EVTLoadImage`), and interactive layer loading (`EVTLoadLayer`). Workflows are tied to a stable layer ID; results and newly loaded layers are finalized on the main thread via `CheckWorkflowCompletion()`. Layer-container mutation is disabled while background work holds layer/image references; loaded layers are merged only once no image load is pending. An image load decodes into a copy of the `MVS::Image` and hands its pixels to the overlay: the scene image keeps its resolution, scale and camera, and the worker writes nothing the UI thread reads.

## Rendering Pipeline

### Per-Layer GPU Resources & Upload (CPU → GPU)
`Renderer::SyncLayers(Scene, Window)` manages independent `LayerGPUResources` keyed by `Layer::id`, uploading only new or revision-changed layers and deleting removed ones:
- **Points**: optional spatial-grid chunking (`> 65536` points) with per-chunk `AABB3f` frustum culling, deterministic intra-chunk shuffling for uniform interactive LOD prefixes (`~2M` point budget while dragging/animating), per-layer `useSolidColor`/`solidColor` uniforms, and optional packed normals (`GL_INT_2_10_10_10_REV`, 4 bytes/point) rendered per visible chunk, with the LOD fraction of the points, via `glDrawArraysInstanced(GL_LINES, 0, 2, count)` with uniform `normalLength` (the instanced attributes are re-pointed at each chunk)
- **Meshes**: packed normals (`GL_INT_2_10_10_10_REV`, 4 bytes/vertex), optional texcoord VBO allocated only when the layer has textures, un-shifted indices drawn with `glDrawElementsBaseVertex`, per-submesh `AABB3f` frustum culling, and `localToGlobalFace`/`globalFaceToLocal` maps; missing vertex normals are computed into a standalone buffer without cloning `MVS::Mesh`
- **Cameras**: per-layer VAO/VBO/colorVBO/EBO rebuilt only when camera display settings change
- **Large-coordinate precision**: double-precision `sceneOrigin` is subtracted during uploads and from view/gizmo/overlay transforms when the scene center exceeds `1e3`
- **Selection highlighting**: cached `selectedPointsEBO` and `selectedFacesEBO` render selected geometry in two batched `glDrawElements` calls, rebuilt only when selection revision or sub-mesh visibility changes
- **Layer visibility**: toggling `Layer::visible`, soloing, solid point color, or `pointNormalLength` performs zero GPU re-uploads

### Frame Cycle
```
Camera::UpdateNearFar(visibleBounds) — tight dynamic depth range over layers + selection, in every camera mode
BeginFrame(camera, clearColor)       — upload ViewProjection UBO (pre-allocated, glBufferSubData)
BeginEDLPass() (when enabled)        — offscreen MSAA color + DEPTH_COMPONENT32F
RenderPointCloud()                   — circular GL_POINTS, DPR-scaled size, frustum culled + LOD
RenderPointCloudNormals()            — instanced lines from packed 4-byte normals
RenderMesh()                         — shaded/textured (optional flat/shaded) + wireframe overlay
RenderCameras()                      — frustum/globe line rendering
RenderImageOverlays()                — camera-view photo and loaded panorama globes
RenderSelection()                    — instanced screen-space quad lines (clip-space near-plane clipped)
RenderSelectedGeometry()             — batched selection EBO highlights
RenderBounds() / RenderBoundingBoxGizmos()
EndEDLPassAndComposite()             — MSAA resolve + log-depth Eye-Dome Lighting pass, scene depth passed on
RenderSelectionOverlay()             — 2D screen-space selection UI
RenderCoordinateAxes() / RenderArcballGizmos()
EndFrame()
```

### UBO Layout (std140)
- **ViewProjection** (binding 0): `view`, `projection`, `viewProjection` (mat4) + `cameraPos` (vec3)
- **Lighting** (binding 1): `lightDirection` (vec3), `lightIntensity` (float), `lightColor` (vec3), `ambientStrength` (float), `ambientColor` (vec3)

### Picker System
Fixed `32×32` off-screen FBO (`PICK_FBO_SIZE = 32`, `GL_R32UI` + `GL_DEPTH_COMPONENT24`). `PickPrimitiveAt(screenPos, radius)` renders primitive IDs through a zoomed sub-frustum `pickMatrix * projMatrix` with frustum culling, reads back the tiny window, and resolves hit coordinates directly from CPU `MVS::Scene` (zero `glGetBufferSubData` stalls).

### Sub-Mesh Management
Each layer stores its own `LayerGPUResources::submeshes` (`std::vector<MeshSubMesh>`), drawn with `glDrawElementsBaseVertex` against the layer's `meshVAO`/`meshEBO`. `Renderer::flatSubMeshes` maps flat UI sub-mesh indices to `{ layerID, localSubMeshIdx }`, and `Window::meshSubMeshVisible` toggles visibility per sub-mesh (preserving visibility across incremental syncs for layers whose `revision` did not change). Layer-local/global face maps preserve picking and selection after texture-based face reordering.

### Compare View (A|B)
`Window::compareMode` renders side-A layers left and side-B layers right of a vertical divider in one of two modes:

- **Swipe** (`COMPARE_SWIPE`): both passes share the full-window projection and differ only by the scissor rectangle and the renderer layer pass filter (`Renderer::SetLayerPassFilter`), so aligned scenes line up pixel-exact across the draggable divider (`Window::compareSplitPos`).
- **Split** (`COMPARE_SPLIT`): two equal side-by-side viewports (`Window::GetCompareViewport`), each pass rendered with its own half-window projection (`Renderer::UpdateViewProjection` re-primes the view-projection UBO per pass), so each scene appears centered in its own full frustum.

Camera synchronization (`Window::compareSyncCameras`, default on) renders both sides from the same `Camera` object, so the views cannot drift apart. Unchecking it copies the current view into a second camera (`Window::cameraB`, driven by a second `ArcballControls`) and routes mouse input to the camera of the viewport under the cursor — the side is latched at button-press (`compareDragSide`) so a drag crossing the divider never switches cameras mid-gesture, and cursor positions are normalized into the side's viewport NDC. The main `camera` always renders the ACTIVE layer's side (poses are swapped when the active layer changes sides, see `Window::UpdateCompareState`), which keeps every active-layer interaction (selection, bbox edit, camera view mode, overlays) on the main camera and thus correct by construction; `Window::GetSize()` reports the framebuffer size independently of the (possibly half-window) camera viewport size.

Independent per-layer `LayerGPUResources` (points, normals, meshes, camera EBO point/line blocks, sub-meshes) make the filtered passes cheap draw-call subsets, with no re-upload when sides change. Active-layer extras (selection, bounds, bbox gizmos, image overlay) draw only in the pass showing the active layer while it is visible; `PickPrimitiveAt` restricts the pick pass to the layers displayed under the cursor (scissored at `splitX` in swipe mode) and rasterizes it with that side's camera and viewport. Side assignment lives in `Layer::compareRight` (Layers panel A/B buttons; enabling compare defaults the active layer to A, the rest to B; switching between swipe and split keeps the assignment).

### Layer Alignment
`Scene::AlignLayersToActive()` moves every other layer onto the active layer with a similarity transform (`SimilarityTransform` + `DecomposeSimilarityTransform` from libs/Math, applied via `MVS::Scene::Transform`) estimated from camera centers matched by photo file name, falling back to the preserved image ID. Requires ≥3 shared cameras per layer; aligned layers are marked dirty and bumped in `revision` so `SyncLayers` re-uploads only the aligned layers, then refits the viewpoint to the reference layer's bounds (`SetSceneBounds`).

## Shader System

30 shader files in `shaders/`, organized by render pass:

| Pass | Files |
|------|-------|
| Point cloud | `pointcloud.vert/frag` |
| Point normals | `pointcloudnormals.vert/frag` |
| Mesh (solid/wireframe) | `mesh.vert/frag` |
| Mesh (textured) | `meshtextured.vert/frag` |
| Camera frustums | `camera.vert/frag` |
| Selection highlight | `selection.vert/frag` |
| Selection overlay (2D) | `selectionoverlay.vert/frag` |
| Picker (points) | `picker_points.vert/frag` |
| Picker (mesh) | `picker_mesh.vert/frag` |
| Geometry selection | `geometryselection.vert/frag` |
| Image overlay | `imageoverlay.vert/frag` |
| Bounding box | `bounds.vert/frag` |
| Coordinate axes | `axes.vert/frag` |
| Arcball gizmo | `gizmo.vert/frag` |
| Eye-Dome Lighting | `edl.vert/frag` |

`selection.vert` expands instanced line segments into screen-space quads with clip-space near-plane clipping for variable-width line rendering (no geometry shader required).

`Shader` class (`Shader.h`) handles compilation, linking, uniform location caching (`std::map` transparent `std::string_view` lookup for C++17/C++20), and typed uniform setters (Matrix4/3, Vector3/2, float, uint, int, bool).

## Control Systems

Switched via `Window::SetControlMode(ControlMode)`:

### Arcball (`CONTROL_ARCBALL`)
Virtual trackball with states: IDLE, ROTATE, PAN, SCALE, FOV, FOCUS, ZROTATE, TOUCH_MULTI, ANIMATION_FOCUS, ANIMATION_ROTATE. Configurable mouse button/key/operation bindings. Double-click triggers smooth focus animation to clicked point. Gizmo rendering for visual feedback.

### First Person (`CONTROL_FIRST_PERSON`)
Mouse look (yaw/pitch) + WASD movement. Configurable base speed, sprint multiplier, and mouse sensitivity. Mouse wheel adjusts movement speed.

### Selection (`CONTROL_SELECTION`)
Three selection shapes: BOX (rectangular), LASSO (free-form polygon), CIRCLE. Three operations: REPLACE (default), ADD (Shift), SUBTRACT (Ctrl). States: IDLE → SELECTING → SELECTED. Uses 2D geometric tests (point-in-polygon, point-in-circle, point-in-box) with double-precision world-to-screen projection.

### Bounding Box Edit (`CONTROL_BBOX_EDIT`)
Interactive oriented bounding-box editing via `BoundingBoxEditController` (`BoundingBoxEdit.h/cpp`). Dragging handles updates the active layer's `OBB3f` live; `Esc` reverts an active drag. Switching active layers or completing a workflow syncs or exits edit mode.

## Selection & Picking

**Single-click picking**: Renderer FBO renders primitive IDs → readback identifies the owning layer and local point/face index; camera cone picking also scans visible layers. Selecting geometry in another layer activates that layer.

**Multi-select**: SelectionController classifies the active visible layer's point cloud points and mesh triangles against the 2D selection region. Results are stored as active-layer-local indices in `Window::selectionIdx`.

**Actions on selection**: `Scene::RemoveSelectedGeometry()` deletes selected triangles and the selected points the confidence filter shows (a point selected before the window was narrowed stays selected but hidden, and is kept). `Scene::SetROIFromSelection()` sets region-of-interest from selection. `Scene::CropToPoints()` extracts sub-scene from selected points.

**Index mapping**: `Scene::ImageIdxMVS2Viewer()` converts between active-layer MVS image indices and Viewer-local image indices (which skip invalid images).

## UI System

ImGui with docking support, GLFW/OpenGL3 backends, persistent `.ini` settings.

### Panels
- Layers (opens by itself once a second layer is loaded; visibility/solo/active, compare off/swipe/split with A|B sides and camera sync, align-to-active), scene info, camera controls, selection controls, render settings
- Camera colors (Camera Controls): per layer, *Sequence* (jet by image order, `Layer::useCameraJetColor`) or *Solid* (`Layer::cameraColor`); the last choice is persisted as `Window::useCameraJetColor` (ini key `CameraDisplayColor`) and applied to new layers
- Point Observations (Shift+P, `PointObservations.h`): for the selected point, one patch per view in `pointViews`, centered on its projection and cropped from the full resolution image. Crops run as `BS::light_thread_pool` tasks reading a per-layer `MVS::ImageCache` (color decoder, budget 1/4 of free RAM); the tasks get values only, never the layer, and a generation counter discards superseded requests. *Equalized* scales each patch by the view footprint so all cover the same surface (median view at the zoom), *Original* shows every image's pixels at the zoom; clicking a patch enters that camera's view mode. Rebuilt when the active layer, its `revision` (bumped by `RefreshLayerState`) or the selected point changes
- Point Confidence (open by default, shown only while the active layer's cloud has `pointWeights`, e.g. a `.dmap`): `Layer::pointConfidence` (`PointConfidenceFilter`, `Common.h`) quantizes each point's confidence (largest view weight) to 8 bits over the cloud's range; the byte rides in the alpha of the RGBA8 point color (no extra VRAM) and the [min, max] window of levels is a per-layer uniform (`confidenceWindow`) of `pointcloud.vert`/`picker_points.vert`/`pointcloudnormals.vert` (instanced normals read confidence from `aColor.a` in the shared color VBO)/`geometryselection.vert` (disabled for meshes via `useConfidenceFilter`), so moving the slider uploads nothing and point indices never change; box/lasso selection applies the same test; a cloud without confidence resets the window to show every point
- Console overlay (log output), performance overlay (frame stats)
- Viewport overlay, selection overlay

### Dialogs
- About, help (F1), export, camera info, selection info, save prompt

### Workflow Windows
- EstimateROI, Densify, ReconstructMesh, RefineMesh, TextureMesh, Batch

### Menu
Auto-hiding main menu bar with configurable fade delay (~2s). `UpdateMenuVisibility()` manages show/hide transitions.

## Integrated Workflows

Async MVS pipeline stages executable from the Viewer UI:

| Workflow | Options Struct | Key Parameters |
|----------|---------------|----------------|
| EstimateROI | `EstimateROIWorkflowOptions` | `scaleROI`, `upAxis` |
| Densify | `DensifyWorkflowOptions` | `resolutionLevel`, `numViews`, `minViews`, `fusionMode`, `cropToROI` |
| ReconstructMesh | `ReconstructMeshWorkflowOptions` | `minPointDistance`, `decimateMesh`, `closeHoles`, `smoothSteps` |
| RefineMesh | `RefineMeshWorkflowOptions` | `resolutionLevel`, `maxViews`, `scales`, `regularityWeight` |
| TextureMesh | `TextureMeshWorkflowOptions` | `resolutionLevel`, `ratioDataSmoothness`, `globalSeamLeveling`, `maxTextureSize` |

The mesh workflows (ReconstructMesh, RefineMesh, TextureMesh) support pinhole cameras only (`MVS::Scene::CheckPinholeOnly`): for a layer with spherical images (`Layer::hasSphericalImages`, set in `RefreshLayerState`, read instead of the scene a running workflow owns) their dialogs show a notice pointing to `--spherical-export cubemap` and disable Run, and the Batch window deselects them.

### State Machine
`WorkflowState`: IDLE → RUNNING → COMPLETED / FAILED. Tracked via atomics (`workflowState`, `currentWorkflowType`, `geometryModified`). Each worker event owns an immutable copy of its options. Batch execution queues workflow types and starts the next stage from main-thread finalization, so stages run sequentially against the same active layer. `workflowHistory` records duration and success for stats display. Protected by `workflowMutex`.

## I/O Interface

### Command-Line Options
```
-i, --input-file      MVS project file (positional)
-l, --layer-file      Additional scene/geometry layer (repeatable)
-g, --geometry-file   Mesh/point-cloud to override existing geometry
-o, --output-file     Output filename for saving
    --export-type     Export format: ply or obj
    --archive-type    Project format: -1=interface, 0=text, 1=binary, 2=compressed
-w, --working-folder  Working directory
-c, --config-file     Options file (default: Viewer.cfg)
    --log-file        Enable file logging
-v, --verbosity       Log verbosity level
```

### Runtime I/O
- **Drag-and-drop**: Files dropped on the window are added as layers
- **Save**: `Scene::Save()` writes the active layer as a self-contained `.mvs` project
- **Export**: export the active layer or merge all visible layer geometry
- **Screenshot**: `Window::RequestScreenshot(path, includeUI)` captures framebuffer, once no image load is
  pending; `--screenshot-show i` with `--view-camera` enters that camera's view mode (image overlay)

### Track-Based Neighbors
`Scene::GetTrackBasedNeighbors()` lazily computes and caches (via `ComputeTrackBasedNeighbors()`) per-image neighbor lists with shared 3D point indices in `Layer::trackBasedNeighbors`, invalidated when `Layer::revision` changes. Used for camera neighbor visualization in the UI.

## Build & Dependencies

**Required packages** (all via vcpkg): GLAD (GLAD 1 from vcpkg; a GLAD 2 CMake package with `glad_add_library` is preferred when found), GLFW3, ImGui, portable-file-dialogs
**Links against**: MVS library (which brings in Common, IO, Math, Eigen, OpenCV, etc.)

### Platform-Specific
- **macOS**: App bundle with `Info.plist.in` template, `.icns` icon, Cocoa framework link for `MacOpenFiles.mm` (ObjC++ bridge for Finder file-open events). `.mm` files skip PCH.
- **Windows**: `WIN32_EXECUTABLE` (no console), `.ico` icon via `.rc` file, `Viewer-fileassoc.reg.in` for file association.
- **Linux**: `.desktop` file, SVG icon in hicolor theme, MIME type registration for `.mvs`/`.dmap` via `openmvs-mime.xml.in`, `update-mime-database` at install time.

## Viewer-Specific Conventions

- **OpenGL error checking**: Wrap all GL calls with `GL_CHECK()` macro from `OpenGLDebug.h`. Use `GL_DEBUG_SCOPE(name)` for RAII scoped checks.
- **Eigen over OpenCV for transforms**: View/projection matrices and camera transforms use `Eigen::Matrix4d`, `Eigen::Vector3d` throughout the Viewer (unlike MVS core which mixes both).
- **Render-on-change**: Default mode only redraws when input occurs. Any code that modifies visual state must call `Window::RequestRedraw()`.
- **Layer identity**: Async jobs and renderer mappings use stable `Layer::id` values, never vector addresses or indices that can change after removal.
- **Working folders**: Activate a layer's own `workingFolder` before loading, saving, or running a workflow; restore/activate the current layer after temporary operations.
- **Image index duality**: `MVS::Scene::images` includes invalid entries; each layer's Viewer `images` array only has valid ones. Always use `Scene::ImageIdxMVS2Viewer()` for the active layer when crossing the boundary.
- **GPU buffer ownership**: `Renderer` owns all VAO/VBO/EBO/UBO/FBO resources. Upload methods are the only path from CPU data to GPU.
- **Control mode exclusivity**: Only one control system (arcball/first-person/selection/bbox-edit) is active at a time. Switch via `Window::SetControlMode()`.
