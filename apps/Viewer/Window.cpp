/*
 * Window.cpp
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
#include "Window.h"
#include "ArcballControls.h"
#include "FirstPersonControls.h"
#include "SelectionController.h"
#include "Scene.h"
#ifdef _MSC_VER
#define GLFW_EXPOSE_NATIVE_WIN32
#include <GLFW/glfw3native.h>
#endif

#ifdef __APPLE__
extern "C" void OpenMVS_InstallFileHandler();
extern "C" void OpenMVS_ConsumePendingOpenFiles(std::vector<std::string>& out);
#endif

using namespace VIEWER;

Window::Window()
	: window(nullptr)
	#ifdef _MSC_VER
	, hIconBig(nullptr)
	, hIconSmall(nullptr)
	#endif
	, devicePixelRatio(1.0, 1.0)
	, displayScale(1.f)
	, currentControlMode(CONTROL_ARCBALL)
	, lastMousePos(0, 0)
	, compareDragSide(-1)
	, compareActiveSide(-1)
	, lastFrame(0.0)
	, lastFrameRenderMs(0.0)
	, closeConfirmed(false)
	, inRender(false)
	, isFullscreen(false)
	, windowedX(0)
	, windowedY(0)
	, windowedWidth(1280)
	, windowedHeight(720)
	, msaaSamples(0)
	, fpsMouseCaptured(false)
	, pendingLODRefine(false)
	, escapeConsumedOnPress(false)
	, selectionType(SEL_NA)
	, selectedNeighborCamera(NO_ID)
	, clearColor(0.3f, 0.4f, 0.5f, 1.f)
	, minViews(2)
	, userFontScale(1.f)
	, cameraSize(0.1f)
	, cameraDisplayType(CAMERA_DISPLAY_FRUSTUM)
	, showCameraLookAt(true)
	, useCameraJetColor(false)
	, pointSize(3.f)
	, pointNormalLength(0.02f)
	, imageOverlayOpacity(0.5f)
	, renderOnlyOnChange(true)
	, vsync(true)
	, showCameras(true)
	, showPointCloud(true)
	, showPointCloudNormals(false)
	, showMesh(true)
	, showMeshWireframe(false)
	, showMeshTextured(true)
	, showMeshFlatShading(false)
	, shadeTexturedMesh(false)
	, enableEDL(true)
	, edlStrength(1.0f)
	, showBounds(true)
	, compareMode(COMPARE_DISABLED)
	, compareSplitPos(0.5f)
	, compareSyncCameras(true)
	, pendingScreenshotIncludeUI(false)
	, pendingScreenshotQuit(false)
	, pendingScreenshotWarmupFrames(0)
{
}

Window::~Window() {
	Release();
}

bool Window::Initialize(const cv::Size& size, const String& windowTitle, Scene& scene) {
	title = windowTitle;

	#ifdef __APPLE__
	// Swizzle NSApplication's finishLaunching and install Apple Event handler
	// BEFORE glfwInit() — this ensures our application:openURLs: delegate
	// method is injected into GLFW's delegate before finishLaunching processes
	// the queued file-open event during cold start.
	OpenMVS_InstallFileHandler();
	#endif

	// Register error callback before glfwInit so failures log exact codes & descriptions
	glfwSetErrorCallback([](int error, const char* description) {
		DEBUG("GLFW error (%d): %s", error, description ? description : "(null)");
	});

	// Initialize GLFW
	if (!glfwInit()) {
		DEBUG("Failed to initialize GLFW");
		return false;
	}

	// Set GLFW window hints for OpenGL 3.3 Core Profile
	glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
	glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
	glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
	glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GL_TRUE); // Required on Mac
	#ifdef OPENGL_DEBUG_ENABLE
	glfwWindowHint(GLFW_CONTEXT_DEBUG, GLFW_TRUE);
	#endif

	// Additional window hints
	glfwWindowHint(GLFW_RESIZABLE, GL_TRUE);
	glfwWindowHint(GLFW_DOUBLEBUFFER, GL_TRUE);
	glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE); // Create window initially hidden
	#ifdef GLFW_SCALE_TO_MONITOR
	glfwWindowHint(GLFW_SCALE_TO_MONITOR, GLFW_TRUE);
	#endif
	#ifdef GLFW_SCALE_FRAMEBUFFER
	glfwWindowHint(GLFW_SCALE_FRAMEBUFFER, GLFW_TRUE);
	#endif
	#ifdef GLFW_WAYLAND_APP_ID
	glfwWindowHintString(GLFW_WAYLAND_APP_ID, "openMVS-Viewer");
	#endif
	#ifdef GLFW_X11_CLASS_NAME
	glfwWindowHintString(GLFW_X11_CLASS_NAME, "openMVS-Viewer");
	#endif
	#ifdef GLFW_X11_INSTANCE_NAME
	glfwWindowHintString(GLFW_X11_INSTANCE_NAME, "openMVS-Viewer");
	#endif

	// Request 4x MSAA, falling back to non-MSAA if the driver rejects it
	glfwWindowHint(GLFW_SAMPLES, 4);
	window = glfwCreateWindow(size.width, size.height, title, nullptr, nullptr);
	if (window) {
		msaaSamples = 4;
	} else {
		glfwWindowHint(GLFW_SAMPLES, 0);
		window = glfwCreateWindow(size.width, size.height, title, nullptr, nullptr);
		msaaSamples = 0;
	}
	if (!window) {
		DEBUG("Failed to create GLFW window");
		glfwTerminate();
		return false;
	}

	#ifdef _MSC_VER
	// Set application icon from resources for both window and taskbar.
	// Taskbar uses the class big icon; set both big/small and also the class icons.
	const HINSTANCE hInst = ::GetModuleHandle(NULL);
	const HWND hwnd = glfwGetWin32Window(window);
	// Load big and small icons from the same resource (101 added via CMake create_rc_files)
	hIconBig = (HICON)::LoadImage(hInst, MAKEINTRESOURCE(101), IMAGE_ICON, GetSystemMetrics(SM_CXICON), GetSystemMetrics(SM_CYICON), 0);
	hIconSmall = (HICON)::LoadImage(hInst, MAKEINTRESOURCE(101), IMAGE_ICON, GetSystemMetrics(SM_CXSMICON), GetSystemMetrics(SM_CYSMICON), 0);
	// Set window icons (affects title bar, alt-tab)
	::SendMessage(hwnd, WM_SETICON, ICON_BIG, (LPARAM)hIconBig);
	::SendMessage(hwnd, WM_SETICON, ICON_SMALL, (LPARAM)hIconSmall);
	// Also set the class icons so the taskbar picks it up reliably
	::SetClassLongPtr(hwnd, GCLP_HICON, (LONG_PTR)hIconBig);
	::SetClassLongPtr(hwnd, GCLP_HICONSM, (LONG_PTR)hIconSmall);
	#endif

	// Make context current
	glfwMakeContextCurrent(window);

	// Load OpenGL functions with GLAD
	if (!LOAD_OPENGL_FUNCTIONS()) {
		DEBUG("Failed to initialize GLAD");
		glfwDestroyWindow(window);
		window = nullptr;
		glfwTerminate();
		return false;
	}

	// Clamp requested MSAA samples to driver limit
	if (msaaSamples > 1) {
		GLint maxSamples = 0;
		glGetIntegerv(GL_MAX_SAMPLES, &maxSamples);
		msaaSamples = MINF(msaaSamples, maxSamples > 1 ? maxSamples : 0);
	}

	// Print OpenGL info
	VERBOSE("OpenGL Vendor: %s", glGetString(GL_VENDOR));
	VERBOSE("OpenGL Renderer: %s", glGetString(GL_RENDERER));
	VERBOSE("OpenGL Version: %s", glGetString(GL_VERSION));
	VERBOSE("GLSL Version: %s", glGetString(GL_SHADING_LANGUAGE_VERSION));

	// Apply VSync setting
	glfwSwapInterval(vsync ? 1 : 0);

	// Associate Scene with the window
	glfwSetWindowUserPointer(window, &scene);

	// Set GLFW callbacks
	glfwSetFramebufferSizeCallback(window, FramebufferSizeCallback);
	glfwSetWindowRefreshCallback(window, WindowRefreshCallback);
	glfwSetWindowFocusCallback(window, WindowFocusCallback);
	#if GLFW_VERSION_MAJOR > 3 || (GLFW_VERSION_MAJOR == 3 && GLFW_VERSION_MINOR >= 3)
	glfwSetWindowContentScaleCallback(window, ContentScaleCallback);
	#endif
	glfwSetCursorPosCallback(window, MouseCallback);
	glfwSetMouseButtonCallback(window, MouseButtonCallback);
	glfwSetScrollCallback(window, ScrollCallback);
	glfwSetKeyCallback(window, KeyCallback);
	glfwSetDropCallback(window, DropCallback);

	// Try to enable OpenGL debug output for automatic error checking
	GL_ENABLE_DEBUG_OUTPUT();

	// Initialize core systems
	arcballControls = std::make_unique<ArcballControls>(camera);
	arcballControlsB = std::make_unique<ArcballControls>(cameraB);
	firstPersonControls = std::make_unique<FirstPersonControls>(camera);
	selectionController = std::make_unique<SelectionController>(camera);
	bboxEditController = std::make_unique<BoundingBoxEditController>(camera);
	// Route every controller-driven OBB change through Scene::SetBoundingBox
	// so GPU buffer refresh and redraw stay centralized in one place.
	bboxEditController->setChangeCallback([this](const OBB3f& obb) {
		if (GetScene().IsOpen() && !GetScene().HasBackgroundWork())
			GetScene().SetBoundingBox(obb);
	});
	renderer = std::make_unique<Renderer>();
	ui = std::make_unique<UI>();

	// Initialize renderer
	if (!renderer->Initialize()) {
		DEBUG("Failed to initialize renderer");
		return false;
	}

	// Initialize UI
	if (!ui->Initialize(*this, "#version 330")) {
		DEBUG("Failed to initialize UI");
		return false;
	}

	// Update device pixel ratio for accurate mouse coordinate conversion
	UpdateDevicePixelRatio();

	// Set up selection callback to automatically classify geometry when selection is completed
	selectionController->setChangeCallback([&scene, this]() {
		const Scene::Layer* activeLayer(scene.GetActiveLayer());
		if (!scene.HasBackgroundWork() && activeLayer != NULL && activeLayer->visible && selectionController->hasSelectionPath()) {
			// Automatically classify geometry when selection is finished
			if (!scene.GetScene().pointcloud.IsEmpty() && showPointCloud)
				selectionController->classifyPointCloud(scene.GetScene().pointcloud, camera, activeLayer->pointConfidence);
			if (!scene.GetScene().mesh.IsEmpty() && showMesh)
				selectionController->classifyMesh(scene.GetScene().mesh, camera);
			RequestRedraw();
		}
	});

	// Set up delete callback to remove selected geometry
	selectionController->setDeleteCallback([&scene, this]() {
		if (scene.HasBackgroundWork()) {
			DEBUG("Cannot remove geometry while workflow is running");
			return;
		}
		const Scene::Layer* activeLayer = scene.GetActiveLayer();
		if (activeLayer == NULL || !activeLayer->visible)
			return;
		scene.RemoveSelectedGeometry();
	});

	// Set up ROI callback to set region of interest from selection
	selectionController->setROICallback([&scene, this](bool aabb) {
		if (scene.HasBackgroundWork()) {
			DEBUG("Cannot set ROI while workflow is running");
			return;
		}
		scene.SetROIFromSelection(aabb);
	});

	// Initialize timing
	lastFrame = glfwGetTime();

	return true;
}

void Window::Release() {
	if (window) {
		// Cleanup systems (in reverse order)
		ui.reset();
		renderer.reset();
		arcballControls.reset();
		arcballControlsB.reset();
		firstPersonControls.reset();
		selectionController.reset();
		bboxEditController.reset();

		// Destroy window and terminate GLFW
		glfwDestroyWindow(window);
		window = nullptr;
	}
	#ifdef _MSC_VER
	// Destroy loaded icons if any
	if (hIconBig) { ::DestroyIcon(hIconBig); hIconBig = nullptr; }
	if (hIconSmall) { ::DestroyIcon(hIconSmall); hIconSmall = nullptr; }
	#endif
	glfwTerminate();
}

void Window::ResetView() {
	camera.Reset();
	cameraB.Reset();
	if (arcballControls) {
		currentControlMode = CONTROL_NONE;
		SetControlMode(CONTROL_ARCBALL);
	} else {
		currentControlMode = CONTROL_ARCBALL;
	}
	selectedNeighborCamera = NO_ID;
	selectionType = SEL_NA;
	selectionIdx.Release();
}

void Window::Reset() {
	ResetView();
	if (selectionController)
		selectionController->clearSelection();
	meshSubMeshVisible.clear();
	compareMode = COMPARE_DISABLED;
	compareSyncCameras = true;
	compareDragSide = -1;
	compareActiveSide = -1;
	if (renderer)
		renderer->Reset();
	SetTitle(_T("(empty)"));
}

void Window::Run() {
	// Main loop
	while (true) {
		if (ShouldClose()) {
			if (GetScene().HasBackgroundWork()) {
				glfwSetWindowShouldClose(window, GLFW_FALSE);
				DEBUG("Cannot close Viewer while background work is running");
				RequestAttention();
			} else if (!closeConfirmed && GetScene().IsGeometryModified()) {
				glfwSetWindowShouldClose(window, GLFW_FALSE);
				ui->RequestSavePrompt();
				RequestRedraw();
			} else {
				break;
			}
		}

		// Sleep without rendering while minimized or zero-sized (still drain completed workflows/loads)
		if (glfwGetWindowAttrib(window, GLFW_ICONIFIED) || windowSize.width <= 0 || windowSize.height <= 0) {
			glfwWaitEvents();
			GetScene().CheckWorkflowCompletion();
			continue;
		}

		// Choose waiting strategy before updating timing so idle sleep never spikes deltaTime
		const bool needsContinuous = !renderOnlyOnChange ||
			!pendingScreenshotPath.empty() ||
			arcballControls->getIsAnimating() ||
			(IsCompareEnabled() && !compareSyncCameras && arcballControlsB->getIsAnimating()) ||
			(currentControlMode == CONTROL_FIRST_PERSON && firstPersonControls->isMoving());
		if (needsContinuous) {
			glfwPollEvents();
		} else if (GetScene().IsWorkflowRunning() || GetScene().HasPendingLayerLoads() || ui->NeedsPeriodicRedraw()) {
			glfwWaitEventsTimeout(0.05);
		} else {
			glfwWaitEvents();
		}

		if (ShouldClose())
			continue;
		if (glfwGetWindowAttrib(window, GLFW_ICONIFIED) || windowSize.width <= 0 || windowSize.height <= 0)
			continue;

		// Update timing (clamped for camera controls so waking from idle never teleports)
		const double rawDeltaTime = UpdateTiming();
		const double controlDeltaTime = MINF(rawDeltaTime, 0.1);

		// Check for workflow completion
		GetScene().CheckWorkflowCompletion();

		// Update active control system
		switch (currentControlMode) {
		case CONTROL_ARCBALL:
			arcballControls->update(controlDeltaTime);
			if (IsCompareEnabled() && !compareSyncCameras)
				arcballControlsB->update(controlDeltaTime);
			break;
		case CONTROL_FIRST_PERSON:
			firstPersonControls->update(controlDeltaTime);
			break;
		case CONTROL_SELECTION:
			selectionController->update(controlDeltaTime);
			break;
		case CONTROL_BBOX_EDIT:
			bboxEditController->update(controlDeltaTime);
			break;
		}

		#ifdef __APPLE__
		// Check for files requested to open by Finder
		{
			std::vector<std::string> pending;
			OpenMVS_ConsumePendingOpenFiles(pending);
			if (!pending.empty()) {
				std::vector<String> filenames;
				filenames.reserve(pending.size());
				for (const std::string& path : pending) {
					String filename(path.c_str());
					Util::ensureValidPath(filename);
					filenames.emplace_back(std::move(filename));
				}
				GetScene().OpenFiles(filenames, false);
			}
		}
		#endif

		// Render frame and measure render time
		const double renderStart = glfwGetTime();
		Render();
		lastFrameRenderMs = (glfwGetTime() - renderStart) * 1000.0;

		// Swap buffers
		glfwSwapBuffers(window);

		// Update UI frame stats
		ui->UpdateFrameStats(rawDeltaTime, lastFrameRenderMs);
	}
}

void Window::SetVSync(bool enable) {
	vsync = enable;
	if (window)
		glfwSwapInterval(vsync ? 1 : 0);
}

void Window::SetFPSMouseCapture(bool capture) {
	if (!window || fpsMouseCaptured == capture)
		return;
	fpsMouseCaptured = capture;
	if (capture) {
		glfwSetInputMode(window, GLFW_CURSOR, GLFW_CURSOR_DISABLED);
		if (glfwRawMouseMotionSupported())
			glfwSetInputMode(window, GLFW_RAW_MOUSE_MOTION, GLFW_TRUE);
	} else {
		if (glfwRawMouseMotionSupported())
			glfwSetInputMode(window, GLFW_RAW_MOUSE_MOTION, GLFW_FALSE);
		glfwSetInputMode(window, GLFW_CURSOR, GLFW_CURSOR_NORMAL);
		if (pendingLODRefine && !IsInteracting()) {
			pendingLODRefine = false;
			RequestRedraw();
		}
	}
}

bool Window::ShouldClose() const {
	return window ? glfwWindowShouldClose(window) : true;
}

bool Window::IsInteracting() const {
	if (currentControlMode == CONTROL_ARCBALL) {
		if (arcballControls->getIsDragging() || arcballControls->getIsAnimating())
			return true;
		if (IsCompareEnabled() && !compareSyncCameras && (arcballControlsB->getIsDragging() || arcballControlsB->getIsAnimating()))
			return true;
	} else if (currentControlMode == CONTROL_FIRST_PERSON) {
		if (fpsMouseCaptured || firstPersonControls->isMoving())
			return true;
	}
	return false;
}

void Window::UploadRenderData() {
	Scene& scene = GetScene();
	if (!scene.IsOpen()) {
		renderer->Reset();
		meshSubMeshVisible.clear();
		return;
	}

	// Preserve existing sub-mesh visibility only for layers whose revision did not change
	const size_t prevCount = renderer->GetMeshSubMeshCount();
	std::unordered_map<SEACAVE::PairIdx, bool> prevVis;
	if (prevCount == meshSubMeshVisible.size()) {
		std::unordered_map<uint32_t, uint32_t> localCounts;
		for (size_t i = 0; i < prevCount; ++i) {
			const uint32_t lid = renderer->GetMeshSubMeshLayerID(i);
			const uint32_t lidx = localCounts[lid]++;
			const Scene::Layer* layer = scene.GetLayerByID(lid);
			if (layer && layer->revision == renderer->GetLayerUploadedRevision(lid))
				prevVis[SEACAVE::PairIdx(lid, lidx)] = meshSubMeshVisible[i];
		}
	}

	// Clear active selection since geometry may have changed
	selectionController->clearSelection();
	selectionType = SEL_NA;
	selectionIdx.Release();
	selectedNeighborCamera = NO_ID;

	renderer->SyncLayers(scene, *this, false);
	renderer->UploadSelection(*this);
	const size_t newCount = renderer->GetMeshSubMeshCount();
	meshSubMeshVisible.assign(newCount, true);
	if (!prevVis.empty()) {
		std::unordered_map<uint32_t, uint32_t> localCounts;
		for (size_t i = 0; i < newCount; ++i) {
			const uint32_t lid = renderer->GetMeshSubMeshLayerID(i);
			const uint32_t lidx = localCounts[lid]++;
			auto it = prevVis.find(SEACAVE::PairIdx(lid, lidx));
			if (it != prevVis.end())
				meshSubMeshVisible[i] = it->second;
		}
	}

	if (scene.GetActiveLayer() != NULL)
		renderer->UploadBounds(scene.GetActiveLayer()->scene);

	RequestRedraw();
}

void Window::Render() {
	if (inRender || windowSize.width <= 0 || windowSize.height <= 0)
		return;
	inRender = true;
	struct RenderGuard { bool& flag; ~RenderGuard() { flag = false; } } guard{inRender};
	GL_DEBUG_SCOPE("Window::Render");
	// Both compare-side arcballs use the same user-facing navigation settings.
	arcballControlsB->setRadiusFactor(arcballControls->getRadiusFactor());
	arcballControlsB->setSensitivity(arcballControls->getSensitivity());
	arcballControlsB->setRotationSensitivity(arcballControls->getRotationSensitivity());
	arcballControlsB->setZoomSensitivity(arcballControls->getZoomSensitivity());
	arcballControlsB->setPanSensitivity(arcballControls->getPanSensitivity());
	arcballControlsB->setEnableGizmos(arcballControls->getEnableGizmos());
	arcballControlsB->setEnableGizmosCenter(arcballControls->getEnableGizmosCenter());

	// Keep the compare cameras consistent with the current mode and active layer
	UpdateCompareState();

	// a pending screenshot waits for the images being loaded (the photo of the camera view mode is part
	// of the picture): tested once, before drawing, so a load finishing during the frame waits for the next
	const bool bScreenshotReady(!pendingScreenshotPath.empty() && !GetScene().HasPendingImageLoads());

	// Dynamically tighten near/far planes from full non-percentile visible scene bounds
	{
		AABB3f visibleBounds(true);
		for (const Scene::Layer& layer : GetScene().GetLayers())
			if (layer.visible && !layer.renderBounds.IsEmpty())
				visibleBounds.Insert(layer.renderBounds);
		if (visibleBounds.IsEmpty()) {
			if (const Scene::Layer* active = GetScene().GetActiveLayer())
				visibleBounds = active->renderBounds;
		}
		// the frustums of the selected cameras are drawn enlarged and can leave the scene bounds
		visibleBounds.Insert(renderer->GetSelectionBounds());
		camera.UpdateNearFar(visibleBounds);
		if (IsCompareEnabled() && !compareSyncCameras)
			cameraB.UpdateNearFar(visibleBounds);
	}

	// Enable depth testing
	GL_CHECK(glEnable(GL_DEPTH_TEST));
	GL_CHECK(glDepthFunc(GL_LESS));

	// Begin frame with UI's clear color
	renderer->BeginFrame(camera, clearColor);

	// Start UI frame
	ui->NewFrame(*this);

	// In split mode the main camera projects into the active-side viewport; scope
	// main-camera overlays (selection rectangle, arcball gizmos) to it
	const auto withMainCameraViewport = [this](auto&& draw) {
		if (compareMode == COMPARE_SPLIT && GetScene().IsOpen() && GetScene().GetActiveLayer() != NULL) {
			const cv::Rect viewport = GetCompareViewport(GetCompareActiveSide());
			GL_CHECK(glViewport(viewport.x, viewport.y, viewport.width, viewport.height));
			renderer->SetCurrentViewport(viewport);
			draw();
			GL_CHECK(glViewport(0, 0, windowSize.width, windowSize.height));
			renderer->SetCurrentViewport(cv::Rect(0, 0, windowSize.width, windowSize.height));
		} else
			draw();
	};

	Scene& scene = GetScene();
	if (scene.IsOpen()) {
		const bool useEDL = enableEDL && edlStrength > 0.f && showPointCloud && renderer->HasVisiblePointCloud(scene);
		if (useEDL)
			renderer->BeginEDLPass(windowSize, clearColor, msaaSamples);

		// One 3D scene pass; active-layer extras (selection, bounds, gizmos, image overlay)
		// are drawn only in the pass that shows the active layer.
		const auto renderScenePass = [this](bool renderActiveLayerExtras) {
			if (showPointCloud) {
				renderer->RenderPointCloud(*this);
				if (showPointCloudNormals)
					renderer->RenderPointCloudNormals(*this);
			}
			if (showMesh)
				renderer->RenderMesh(*this);
			if (showCameras)
				renderer->RenderCameras(*this);
			if (renderActiveLayerExtras) {
				renderer->RenderSelection(*this);
				renderer->RenderSelectedGeometry(*this);
				if (showBounds)
					renderer->RenderBounds();
				// Render the interactive bounding-box edit gizmos while edit mode is active
				if (currentControlMode == CONTROL_BBOX_EDIT) {
					const OBB3f& editOBB = bboxEditController->getOBB();
					if (editOBB.IsValid()) {
						renderer->RenderBoundingBoxGizmos(
							editOBB,
							bboxEditController->getHoverCornerIdx(),
							bboxEditController->getHoverFaceIdx(),
							bboxEditController->getHoverAxisIdx());
					}
				}
			}
			// the loaded panoramas of the pass's layers, and the image of the camera view mode
			renderer->RenderImageOverlays(*this, renderActiveLayerExtras);
		};
		const Scene::Layer* activeLayer = scene.GetActiveLayer();
		if (IsCompareEnabled() && activeLayer != NULL) {
			// A|B compare: each pass draws only one side's layers. In swipe mode both
			// passes share the full-window projection and differ only by the scissor
			// rectangle, so aligned scenes match pixel-exact across the divider; in
			// split mode each side renders into its own half-window viewport with its
			// own projection. The side cameras are the same object while camera
			// synchronization is on, so the views cannot drift apart.
			const int splitX = GetCompareSplitX();
			const int activeSide = GetCompareActiveSide();
			std::vector<uint32_t> sideLayers[2];
			for (const Scene::Layer& layer : scene.GetLayers())
				if (layer.visible)
					sideLayers[layer.compareRight ? 1 : 0].push_back(layer.id);
			GL_CHECK(glEnable(GL_SCISSOR_TEST));
			for (int side = 0; side < 2; ++side) {
				if (sideLayers[side].empty())
					continue; // an empty filter would mean "draw all layers"
				if (compareMode == COMPARE_SPLIT) {
					const cv::Rect viewport = GetCompareViewport(side);
					GL_CHECK(glViewport(viewport.x, viewport.y, viewport.width, viewport.height));
					renderer->SetCurrentViewport(viewport);
				}
				GL_CHECK(glScissor(side == 0 ? 0 : splitX, 0, side == 0 ? splitX : windowSize.width - splitX, windowSize.height));
				renderer->UpdateViewProjection(GetSideCamera(side));
				renderer->SetLayerPassFilter(std::move(sideLayers[side]));
				renderScenePass(side == activeSide && activeLayer->visible);
			}
			renderer->ClearLayerPassFilter();
			GL_CHECK(glDisable(GL_SCISSOR_TEST));
			GL_CHECK(glViewport(0, 0, windowSize.width, windowSize.height));
			renderer->SetCurrentViewport(cv::Rect(0, 0, windowSize.width, windowSize.height));
			renderer->UpdateViewProjection(camera); // restore the main camera for the overlays
		} else {
			renderScenePass(activeLayer != NULL && activeLayer->visible);
		}

		// Track whether this frame drew reduced interactive LOD; refine redraw fires when interaction ends
		pendingLODRefine = renderer->DidUseLODLastFrame();

		if (useEDL) {
			if (IsCompareEnabled() && activeLayer != NULL) {
				const int splitX = GetCompareSplitX();
				const float splitU = windowSize.width > 0 ? static_cast<float>(splitX) / static_cast<float>(windowSize.width) : 0.5f;
				renderer->EndEDLPassAndComposite(GetSideCamera(0), edlStrength,
					cv::Rect(0, 0, splitX, windowSize.height), Eigen::Vector2f(0.f, 0.f), Eigen::Vector2f(splitU, 1.f));
				renderer->EndEDLPassAndComposite(GetSideCamera(1), edlStrength,
					cv::Rect(splitX, 0, windowSize.width - splitX, windowSize.height), Eigen::Vector2f(splitU, 0.f), Eigen::Vector2f(1.f, 1.f));
			} else {
				renderer->EndEDLPassAndComposite(camera, edlStrength);
			}
		}

		// Render 2D selection overlay (after all 3D rendering, before UI)
		withMainCameraViewport([&] { renderer->RenderSelectionOverlay(*this); });

		// Flush pending screenshot if requested (without UI): capture after every
		// 3D layer so the screenshot-show flags (cameras, bounds, ...) take effect
		if (bScreenshotReady && !pendingScreenshotIncludeUI) {
			CaptureScreenshot(pendingScreenshotPath);
			pendingScreenshotPath.clear();
			if (pendingScreenshotQuit)
				ConfirmClose();
		}

		if (!scene.HasBackgroundWork()) {
			// Scene-dependent panels must not inspect or re-upload geometry while a worker mutates it.
			ui->ShowSceneInfo(*this);
			ui->ShowCameraControls(*this);
			ui->ShowSelectionControls(*this);
			ui->ShowRenderSettings(*this);
			ui->ShowBoundingBoxControls(*this);
			ui->ShowPointConfidenceFilter(*this);
			ui->ShowPointObservations(*this);
			ui->ShowWorkflowWindows(*this);
		}
	}

	// Show UI
	ui->ShowMainMenuBar(*this);

	// Render a navigation indicator for each split viewport. Arcball gizmos are
	// also clipped per side in swipe mode, making independently controlled camera
	// orientations visible without duplicating the corner-based axes widget.
	const auto renderNavigationIndicator = [this](int side) {
		const Camera& sideCamera(GetSideCamera(side));
		if (currentControlMode == CONTROL_ARCBALL && arcballControls->getEnableGizmos())
			renderer->RenderArcballGizmos(sideCamera, GetSideArcballControls(side));
		else
			renderer->RenderCoordinateAxes(sideCamera);
	};
	const bool renderEachCompareSide =
		IsCompareEnabled() && scene.IsOpen() &&
		(compareMode == COMPARE_SPLIT ||
		 (currentControlMode == CONTROL_ARCBALL && arcballControls->getEnableGizmos()));
	if (renderEachCompareSide) {
		const int splitX = GetCompareSplitX();
		GL_CHECK(glEnable(GL_SCISSOR_TEST));
		for (int side = 0; side < 2; ++side) {
			if (compareMode == COMPARE_SPLIT) {
				const cv::Rect viewport = GetCompareViewport(side);
				GL_CHECK(glViewport(viewport.x, viewport.y, viewport.width, viewport.height));
				renderer->SetCurrentViewport(viewport);
			}
			GL_CHECK(glScissor(side == 0 ? 0 : splitX, 0, side == 0 ? splitX : windowSize.width - splitX, windowSize.height));
			renderer->UpdateViewProjection(GetSideCamera(side));
			renderNavigationIndicator(side);
		}
		GL_CHECK(glDisable(GL_SCISSOR_TEST));
		GL_CHECK(glViewport(0, 0, windowSize.width, windowSize.height));
		renderer->SetCurrentViewport(cv::Rect(0, 0, windowSize.width, windowSize.height));
		renderer->UpdateViewProjection(camera);
	} else {
		renderNavigationIndicator(GetCompareActiveSide());
	}

	// Render UI
	ui->Render(*this);

	// Flush pending screenshot if requested (with UI; a ready one without UI was taken before the UI,
	// unless no scene is open)
	if (!pendingScreenshotPath.empty()) {
		if (!bScreenshotReady) {
			RequestRedraw();
		} else if (pendingScreenshotWarmupFrames > 0) {
			--pendingScreenshotWarmupFrames;
			RequestRedraw();
		} else {
			CaptureScreenshot(pendingScreenshotPath);
			pendingScreenshotPath.clear();
			if (pendingScreenshotQuit)
				ConfirmClose();
		}
	}

	// End frame
	renderer->EndFrame();

	#ifndef OPENGL_DEBUG_ENABLE
	// Manual error check as backup (this will be redundant if debug context is enabled)
	auto [error, errorString] = OPENGL_DEBUG::GetOpenGLError();
	if (error != GL_NO_ERROR)
		DEBUG("OpenGL Error in Render(): %s", errorString.c_str());
	#endif
}

void Window::SetTitle(const String& newTitle) {
	title = newTitle;
	if (window)
		glfwSetWindowTitle(window, title.c_str());
}

void Window::SetVisible(bool visible) {
	if (window) {
		if (visible)
			glfwShowWindow(window);
		else
			glfwHideWindow(window);
	}
}

void Window::ConfirmClose()
{
	closeConfirmed = true;
	if (window)
		glfwSetWindowShouldClose(window, GLFW_TRUE);
}

void Window::RequestAttention() {
	if (window)
		glfwRequestWindowAttention(window);
}

void Window::Focus() {
	if (window)
		glfwFocusWindow(window);
}

void Window::SetSceneBounds(const Point3f& center, const Point3f& size) {
	camera.SetSceneBounds(center, size);
	cameraB.SetSceneBounds(center, size);
	arcballControls->setSensitivity(norm(size) * 0.1);
	arcballControlsB->setSensitivity(norm(size) * 0.1);
	firstPersonControls->setMovementSpeed(norm(size) * 0.1);
}

// Divider position in framebuffer pixels (fixed at the middle in split mode,
// draggable in swipe mode)
int Window::GetCompareSplitX() const {
	return CLAMP(ROUND2INT(compareSplitPos * (float)windowSize.width), 1, windowSize.width - 1);
}

// Viewport rectangle of a compare side in framebuffer pixels; outside split mode
// both sides cover the full window (the swipe divider only scissors the draw)
cv::Rect Window::GetCompareViewport(int side) const {
	if (compareMode != COMPARE_SPLIT)
		return cv::Rect(0, 0, windowSize.width, windowSize.height);
	const int splitX = GetCompareSplitX();
	return side == 0 ?
		cv::Rect(0, 0, splitX, windowSize.height) :
		cv::Rect(splitX, 0, windowSize.width - splitX, windowSize.height);
}

int Window::GetCompareActiveSide() const {
	const Scene::Layer* activeLayer = GetScene().GetActiveLayer();
	return activeLayer != NULL && activeLayer->compareRight ? 1 : 0;
}

int Window::GetCompareSideAt(double xpos) const {
	if (!IsCompareEnabled())
		return 0;
	return xpos * devicePixelRatio.x() >= (double)GetCompareSplitX() ? 1 : 0;
}

Camera& Window::GetSideCamera(int side) {
	if (!IsCompareEnabled() || compareSyncCameras || side == GetCompareActiveSide())
		return camera;
	return cameraB;
}

const Camera& Window::GetSideCamera(int side) const {
	return const_cast<Window*>(this)->GetSideCamera(side);
}

ArcballControls& Window::GetSideArcballControls(int side) {
	return &GetSideCamera(side) == &cameraB ? *arcballControlsB : *arcballControls;
}

// Toggle synchronized camera movement; unsynchronizing hands the current view to
// the other side's camera so both sides start from the same view
void Window::SetCompareSyncCameras(bool sync) {
	if (compareSyncCameras == sync)
		return;
	compareSyncCameras = sync;
	if (!sync) {
		cameraB.CopyViewFrom(camera);
		arcballControlsB->reset();
	}
	compareDragSide = -1;
	RequestRedraw();
}

void Window::UpdateCompareState() {
	if (!IsCompareEnabled() || !GetScene().IsOpen() || GetScene().GetActiveLayer() == NULL) {
		if (camera.GetSize() != windowSize)
			camera.SetSize(windowSize);
		compareActiveSide = -1;
		return;
	}
	const int activeSide = GetCompareActiveSide();
	if (!compareSyncCameras && compareActiveSide != -1 && compareActiveSide != activeSide) {
		// The main camera always renders the active side; when the active layer
		// switches sides, swap the poses so both views stay visually in place.
		Camera prevCamera;
		prevCamera.CopyViewFrom(camera);
		camera.CopyViewFrom(cameraB);
		cameraB.CopyViewFrom(prevCamera);
	}
	compareActiveSide = activeSide;
	if (compareMode == COMPARE_SPLIT) {
		compareSplitPos = 0.5f; // equal-size viewports
		camera.SetSize(GetCompareViewport(activeSide).size());
		cameraB.SetSize(GetCompareViewport(1 - activeSide).size());
	} else {
		camera.SetSize(windowSize);
		cameraB.SetSize(windowSize);
	}
}

// Request an off-screen screenshot to be saved by the renderer on the next
// frame; if quitAfter is set the window closes once the image is written
void Window::RequestScreenshot(const String& filename, bool includeUI, bool quitAfter) {
	if (filename.empty())
		return;
	pendingScreenshotPath = filename;
	pendingScreenshotIncludeUI = includeUI;
	pendingScreenshotQuit = quitAfter;
	pendingScreenshotWarmupFrames = includeUI ? 1u : 0u;
	RequestRedraw();
}

GLFWwindow* Window::GetCurrentGLFWWindow()
{
	return glfwGetCurrentContext();
}

Window& Window::GetCurrentWindow()
{
	return GetCurrentScene().GetWindow();
}

void Window::SetControlMode(ControlMode mode) {
	if (currentControlMode == mode)
		return;
	if (fpsMouseCaptured)
		SetFPSMouseCapture(false);
	// Leaving bounding-box edit mode mid-drag: auto-commit the working OBB so
	// the next mode change doesn't drop user edits. Esc during drag should
	// revert instead - see HandleKeyboard which forwards Esc to the controller.
	if (currentControlMode == CONTROL_BBOX_EDIT && bboxEditController) {
		if (bboxEditController->isDragging())
			bboxEditController->commit();
	}
	currentControlMode = mode;
	// Reset any control state when switching modes
	switch (currentControlMode) {
	case CONTROL_FIRST_PERSON:
		firstPersonControls->reset();
		break;
	case CONTROL_ARCBALL:
		arcballControls->reset();
		break;
	case CONTROL_SELECTION:
		// Auto-open selection controls when switching to selection mode
		ui->SetSelectionControls(true);
		// Don't reset selection when switching to selection mode
		// This preserves the active selection for inspection while navigating
		break;
	case CONTROL_BBOX_EDIT:
		// Seed the controller with the current scene OBB so its hover/drag
		// math operates on the live bounding box.
		if (GetScene().IsOpen())
			bboxEditController->setOBB(GetScene().GetScene().obb);
		RequestRedraw();
		break;
	}
}

// Static GLFW Callbacks
void Window::FramebufferSizeCallback(GLFWwindow* window, int width, int height) {
	// Update device pixel ratio for accurate mouse coordinate conversion
	GetScene(window).GetWindow().UpdateDevicePixelRatio();
}

void Window::WindowRefreshCallback(GLFWwindow* window) {
	Window& win = GetScene(window).GetWindow();
	if (win.inRender || win.windowSize.width <= 0 || win.windowSize.height <= 0)
		return;
	win.Render();
	glfwSwapBuffers(window);
}

void Window::WindowFocusCallback(GLFWwindow* window, int focused) {
	if (!focused) {
		Window& win = GetScene(window).GetWindow();
		win.SetFPSMouseCapture(false);
		if (win.firstPersonControls)
			win.firstPersonControls->clearInput();
		if (win.arcballControls)
			win.arcballControls->reset();
		if (win.arcballControlsB)
			win.arcballControlsB->reset();
		if (win.selectionController && win.selectionController->isSelecting())
			win.selectionController->reset();
		if (win.bboxEditController && win.bboxEditController->isDragging())
			win.bboxEditController->revert();
		win.compareDragSide = -1;
		if (win.pendingLODRefine) {
			win.pendingLODRefine = false;
			RequestRedraw();
		}
	}
}

#if GLFW_VERSION_MAJOR > 3 || (GLFW_VERSION_MAJOR == 3 && GLFW_VERSION_MINOR >= 3)
void Window::ContentScaleCallback(GLFWwindow* window, float /*xscale*/, float /*yscale*/) {
	GetScene(window).GetWindow().UpdateDevicePixelRatio();
	RequestRedraw();
}
#endif

void Window::MouseCallback(GLFWwindow* window, double xpos, double ypos) {
	GetScene(window).GetWindow().HandleMouseMove(xpos, ypos);
}

void Window::MouseButtonCallback(GLFWwindow* window, int button, int action, int mods) {
	GetScene(window).GetWindow().HandleMouseButton(button, action, mods);
}

void Window::ScrollCallback(GLFWwindow* window, double xoffset, double yoffset) {
	GetScene(window).GetWindow().HandleScroll(yoffset);
}

void Window::KeyCallback(GLFWwindow* window, int key, int scancode, int action, int mods) {
	GetScene(window).GetWindow().HandleKeyboard(key, action, mods);
}

void Window::DropCallback(GLFWwindow* window, int count, const char** paths) {
	GetScene(window).GetWindow().HandleFileDrop(count, paths);
}

// Input Handling Methods
void Window::HandleMouseMove(double xpos, double ypos) {
	// Skip UI if it wants to capture mouse (never drop raw FPS mouse look mid-drag)
	if (!fpsMouseCaptured && ui->WantCaptureMouse())
		return;

	// While a drag is in progress the side latched at button-press keeps receiving
	// the input, so crossing the divider does not switch cameras mid-drag; only
	// arcball navigation is routed per side, the other modes always operate on the
	// active layer through the main camera
	const int side = compareDragSide != -1 ? compareDragSide : GetCompareSideAt(xpos);
	const int controlSide = currentControlMode == CONTROL_ARCBALL ? side : GetCompareActiveSide();

	// Normalize mouse position to [-1, 1] range inside the side's viewport
	Eigen::Vector2d normalizedPos = NormalizeMousePos(xpos, ypos, controlSide);

	// Pass to active control system
	switch (currentControlMode) {
	case CONTROL_ARCBALL:
		GetSideArcballControls(side).handleMouseMove(normalizedPos);
		break;
	case CONTROL_FIRST_PERSON:
		firstPersonControls->handleMouseMove(normalizedPos);
		break;
	case CONTROL_SELECTION:
		selectionController->handleMouseMove(normalizedPos);
		break;
	case CONTROL_BBOX_EDIT:
		bboxEditController->handleMouseMove(normalizedPos);
		RequestRedraw(); // hover highlight needs a redraw to refresh
		break;
	}

	lastMousePos = Eigen::Vector2d(xpos, ypos);
}

void Window::HandleMouseButton(int button, int action, int mods) {
	// Skip UI if it wants to capture mouse (never drop raw FPS mouse look mid-drag)
	if (!fpsMouseCaptured && ui->WantCaptureMouse())
		return;

	// Normalize current mouse position
	double xpos, ypos;
	glfwGetCursorPos(window, &xpos, &ypos);

	// Latch the compare side receiving this drag at button-press and release the
	// latch once no mouse button remains held
	const int cursorSide = GetCompareSideAt(xpos);
	if (action == GLFW_PRESS && compareDragSide == -1)
		compareDragSide = cursorSide;
	const int side = compareDragSide != -1 ? compareDragSide : cursorSide;
	if (action == GLFW_RELEASE &&
		glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT) == GLFW_RELEASE &&
		glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_RELEASE &&
		glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_MIDDLE) == GLFW_RELEASE)
		compareDragSide = -1;

	// Only arcball navigation is routed per side, the other modes always operate
	// on the active layer through the main camera
	const int controlSide = currentControlMode == CONTROL_ARCBALL ? side : GetCompareActiveSide();
	Eigen::Vector2d normalizedPos = NormalizeMousePos(xpos, ypos, controlSide);

	// Pass to active control system
	const bool wasFPSCaptured = fpsMouseCaptured;
	switch (currentControlMode) {
	case CONTROL_ARCBALL:
		GetSideArcballControls(side).handleMouseButton(button, action, normalizedPos);
		break;
	case CONTROL_FIRST_PERSON:
		if (button == GLFW_MOUSE_BUTTON_LEFT)
			SetFPSMouseCapture(action == GLFW_PRESS);
		firstPersonControls->handleMouseButton(button, action, normalizedPos);
		break;
	case CONTROL_SELECTION:
		selectionController->handleMouseButton(button, action, normalizedPos, mods);
		break;
	case CONTROL_BBOX_EDIT:
		bboxEditController->handleMouseButton(button, action, normalizedPos, mods);
		RequestRedraw();
		break;
	}

	if (action == GLFW_RELEASE && pendingLODRefine && !IsInteracting()) {
		pendingLODRefine = false;
		RequestRedraw();
	}

	// Skip click raycasting in FPS mode where GLFW_CURSOR_DISABLED returns unbounded coordinates
	if (currentControlMode != CONTROL_FIRST_PERSON && !wasFPSCaptured) {
		// Handle raycast on click: cast through the camera of the viewport under the cursor
		Ray3d ray = GetSideCamera(cursorSide).GetPickingRay(NormalizeMousePos(xpos, ypos, cursorSide));
		// Convert logical window cursor coords to framebuffer pixel coords using devicePixelRatio
		Point2f screenPos(
			static_cast<float>(xpos * devicePixelRatio.x()),
			static_cast<float>(ypos * devicePixelRatio.y()));
		GetScene().OnCastRay(screenPos, ray, button, action, mods);
	}
}

void Window::HandleScroll(double yoffset) {
	// Skip UI if it wants to capture mouse (never drop raw FPS mouse look mid-drag)
	if (!fpsMouseCaptured && ui->WantCaptureMouse())
		return;

	// Zoom the camera of the viewport under the cursor
	double xpos, ypos;
	glfwGetCursorPos(window, &xpos, &ypos);
	const int side = compareDragSide != -1 ? compareDragSide : GetCompareSideAt(xpos);

	// Pass to active control system
	switch (currentControlMode) {
	case CONTROL_ARCBALL:
		GetSideArcballControls(side).handleScroll(yoffset);
		break;
	case CONTROL_FIRST_PERSON:
		firstPersonControls->handleScroll(yoffset);
		break;
	case CONTROL_SELECTION:
		selectionController->handleScroll(yoffset);
		break;
	}
}

void Window::HandleKeyboard(int key, int action, int mods) {
	// Always release FPS movement/modifier keys so ImGui focus capture never leaves keys stuck
	if (currentControlMode == CONTROL_FIRST_PERSON && action == GLFW_RELEASE) {
		firstPersonControls->handleKeyboard(key, action, mods);
		if (pendingLODRefine && !IsInteracting()) {
			pendingLODRefine = false;
			RequestRedraw();
		}
	}

	// Always respect ImGui keyboard capture first so typing in text fields never triggers shortcuts
	if (ui->WantCaptureKeyboard())
		return;

	if (action == GLFW_PRESS && key == GLFW_KEY_ESCAPE) {
		if (currentControlMode == CONTROL_SELECTION)
			escapeConsumedOnPress = true;
		else if (currentControlMode == CONTROL_BBOX_EDIT && bboxEditController->isDragging())
			escapeConsumedOnPress = true;
	}

	const int disallowedMods = GLFW_MOD_CONTROL | GLFW_MOD_ALT | GLFW_MOD_SUPER;
	const bool shiftOnly = (mods & GLFW_MOD_SHIFT) && !(mods & disallowedMods);
	if (action == GLFW_PRESS && shiftOnly && currentControlMode != CONTROL_FIRST_PERSON) {
		switch (key) {
		case GLFW_KEY_A:
			ui->ToggleSceneInfo();
			RequestRedraw();
			return;
		case GLFW_KEY_Q:
			ui->ToggleCameraInfoDialog();
			RequestRedraw();
			return;
		case GLFW_KEY_C:
			ui->ToggleCameraControls();
			RequestRedraw();
			return;
		case GLFW_KEY_S:
			ui->ToggleSelectionDialog();
			RequestRedraw();
			return;
		case GLFW_KEY_R:
			ui->ToggleRenderSettings();
			RequestRedraw();
			return;
		case GLFW_KEY_B:
			ui->ToggleBoundingBoxControls();
			RequestRedraw();
			return;
		case GLFW_KEY_P:
			ui->TogglePointObservations();
			RequestRedraw();
			return;
		default:
			break;
		}
	}

	#ifdef __APPLE__
	const bool primaryMod = (mods & GLFW_MOD_SUPER) != 0;
	#else
	const bool primaryMod = (mods & GLFW_MOD_CONTROL) != 0;
	#endif

	// Handle special keys first
	if (action == GLFW_RELEASE) {
		switch (key) {
			case GLFW_KEY_ESCAPE:
				// Let camera view mode, selection/bbox-edit controllers, and UI dialogs consume Esc first
				if (camera.IsCameraViewMode() || currentControlMode == CONTROL_SELECTION || currentControlMode == CONTROL_BBOX_EDIT)
					return;
				if (ui->HasOpenOverlayOrDialog(GetScene()))
					return;
				glfwSetWindowShouldClose(window, GLFW_TRUE);
				return;

			case GLFW_KEY_F11:
				// Toggle fullscreen on the monitor with the largest overlap with the window
				{
					if (!isFullscreen) {
						glfwGetWindowPos(window, &windowedX, &windowedY);
						glfwGetWindowSize(window, &windowedWidth, &windowedHeight);

						int monitorCount = 0;
						GLFWmonitor** monitors = glfwGetMonitors(&monitorCount);
						GLFWmonitor* bestMonitor = glfwGetPrimaryMonitor();
						int bestOverlap = -1;
						for (int i = 0; i < monitorCount; ++i) {
							int mx = 0, my = 0;
							glfwGetMonitorPos(monitors[i], &mx, &my);
							const GLFWvidmode* mode = glfwGetVideoMode(monitors[i]);
							if (!mode)
								continue;
							const int ox = MAXF(0, MINF(windowedX + windowedWidth, mx + mode->width) - MAXF(windowedX, mx));
							const int oy = MAXF(0, MINF(windowedY + windowedHeight, my + mode->height) - MAXF(windowedY, my));
							const int overlap = ox * oy;
							if (overlap > bestOverlap) {
								bestOverlap = overlap;
								bestMonitor = monitors[i];
							}
						}
						if (const GLFWvidmode* mode = glfwGetVideoMode(bestMonitor)) {
							glfwSetWindowMonitor(window, bestMonitor, 0, 0, mode->width, mode->height, mode->refreshRate);
							isFullscreen = true;
						}
					} else {
						glfwSetWindowMonitor(window, nullptr, windowedX, windowedY, windowedWidth, windowedHeight, GLFW_DONT_CARE);
						isFullscreen = false;
					}
				}
				return;

			case GLFW_KEY_TAB:
				if (mods == 0) {
					if (currentControlMode == CONTROL_ARCBALL)
						SetControlMode(CONTROL_FIRST_PERSON);
					else
						SetControlMode(CONTROL_ARCBALL);
					return;
				}
				break;

			case GLFW_KEY_O:
				if (primaryMod) {
					if (GetScene().HasBackgroundWork())
						break;
					std::vector<String> filenames;
					if (ui->ShowOpenFileDialog(filenames) && ui->ConfirmDiscardChanges(GetScene(), "open another scene"))
						GetScene().OpenFiles(filenames, true);
					return;
				}
				break;

			case GLFW_KEY_S:
				if (primaryMod && currentControlMode != CONTROL_FIRST_PERSON) {
					if (GetScene().HasBackgroundWork())
						break;
					if (mods & GLFW_MOD_SHIFT) {
						String filename;
						if (ui->ShowSaveFileDialog(filename))
							GetScene().Save(filename, false);
					} else {
						GetScene().Save("", false);
					}
					return;
				}
				break;

			case GLFW_KEY_B:
				if (primaryMod) {
					GetScene().RunEstimateROIWorkflow(GetScene().GetEstimateROIWorkflowOptions());
					return;
				} else if (mods == 0 && currentControlMode != CONTROL_SELECTION) {
					showBounds = !showBounds;
					RequestRedraw();
					return;
				}
				break;

			case GLFW_KEY_LEFT:
				if (mods == 0)
					camera.PreviousCamera();
				break;
			case GLFW_KEY_RIGHT:
				if (mods == 0)
					camera.NextCamera();
				break;
			case GLFW_KEY_LEFT_BRACKET:
				if (mods == 0) {
					GetScene().ActivateNextLayer(-1);
					return;
				}
				break;
			case GLFW_KEY_RIGHT_BRACKET:
				if (mods == 0) {
					GetScene().ActivateNextLayer(1);
					return;
				}
				break;

			// Help dialog
			case GLFW_KEY_F1:
				ui->ToggleHelpDialog();
				return;

			// Screenshot
			case GLFW_KEY_X:
				if (primaryMod) {
					String filename;
					if (ui->ShowSaveImageDialog(filename)) {
						if (Util::getFileExt(filename).empty())
							filename += ".png";
						RequestScreenshot(filename, (mods & GLFW_MOD_SHIFT) != 0);
					}
					return;
				}
				return;

			// Rendering toggles (require no modifiers so Ctrl+W etc. never toggle them)
			case GLFW_KEY_P:
				if (mods == 0) {
					showPointCloud = !showPointCloud;
					RequestRedraw();
					return;
				}
				break;
			case GLFW_KEY_M:
				if (mods == 0) {
					showMesh = !showMesh;
					RequestRedraw();
					return;
				}
				break;
			case GLFW_KEY_C:
				if (mods == 0 && currentControlMode != CONTROL_FIRST_PERSON) {
					showCameras = !showCameras;
					RequestRedraw();
					return;
				}
				break;
			case GLFW_KEY_W:
				if (primaryMod && currentControlMode != CONTROL_FIRST_PERSON) {
					if (GetScene().IsOpen() && !GetScene().HasBackgroundWork()) {
						const int activeIdx = GetScene().GetActiveLayerIndex();
						if (activeIdx >= 0 && ui->ConfirmDiscardLayer(GetScene(), (size_t)activeIdx))
							GetScene().RemoveLayer((size_t)activeIdx);
					}
					return;
				}
				if (mods == 0 && currentControlMode != CONTROL_FIRST_PERSON) {
					showMeshWireframe = !showMeshWireframe;
					RequestRedraw();
					return;
				}
				break;
			case GLFW_KEY_T:
				if (mods == 0) {
					showMeshTextured = !showMeshTextured;
					RequestRedraw();
					return;
				}
				break;

			// Selection mode toggle
			case GLFW_KEY_G:
				if (mods == 0) {
					if (currentControlMode == CONTROL_SELECTION)
						SetControlMode(CONTROL_ARCBALL);
					else
						SetControlMode(CONTROL_SELECTION);
					return;
				}
				break;

			// Camera reset
			case GLFW_KEY_R:
				if (mods == 0) {
					ResetView();
					return;
				}
				break;
		}
	}

	// Pass to active control system
	if (currentControlMode == CONTROL_ARCBALL)
		arcballControls->handleKeyboard(key, action, mods);
	else if (currentControlMode == CONTROL_FIRST_PERSON)
		firstPersonControls->handleKeyboard(key, action, mods);
	else if (currentControlMode == CONTROL_SELECTION)
		selectionController->handleKeyboard(key, action, mods);
	else if (currentControlMode == CONTROL_BBOX_EDIT)
		bboxEditController->handleKeyboard(key, action, mods);
}

void Window::HandleFileDrop(int count, const char** paths) {
	if (count > 0) {
		std::vector<String> filenames;
		filenames.reserve(count);
		for (int i = 0; i < count; ++i) {
			String filename(paths[i]);
			Util::ensureValidPath(filename);
			filenames.emplace_back(std::move(filename));
		}
		GetScene().OpenFiles(filenames, false);
	}
}

bool Window::CaptureScreenshot(const String& filename) {
	const cv::Size& size = windowSize;
	if (size.empty()) {
		DEBUG("error: invalid framebuffer size for screenshot");
		return false;
	}

	Image8U4 imgRGBA(size);
	GL_CHECK(glPixelStorei(GL_PACK_ALIGNMENT, 1));
	GL_CHECK(glReadBuffer(GL_BACK));
	GL_CHECK(glReadPixels(0, 0, size.width, size.height, GL_RGBA, GL_UNSIGNED_BYTE, imgRGBA.getData()));
	Image8U3 img(size);
	cv::cvtColor(imgRGBA, img, cv::COLOR_RGBA2BGR);
	cv::flip(img, img, 0);

	if (!img.Save(filename)) {
		DEBUG("error: failed to write screenshot to '%s'", filename.c_str());
		return false;
	}
	DEBUG("Screenshot saved to '%s'", filename.c_str());
	return true;
}

double Window::UpdateTiming() {
	double currentFrame = glfwGetTime();
	double deltaTime = currentFrame - lastFrame;
	lastFrame = currentFrame;
	return deltaTime;
}

void Window::UpdateDevicePixelRatio() {
	if (!window) {
		devicePixelRatio = Eigen::Vector2d(1.0, 1.0);
		displayScale = 1.f;
		return;
	}

	// Get logical window size and framebuffer size
	cv::Size logicalSize;
	glfwGetWindowSize(window, &logicalSize.width, &logicalSize.height);
	glfwGetFramebufferSize(window, &windowSize.width, &windowSize.height);

	// Calculate device pixel ratio (scale factor)
	devicePixelRatio.x() = (logicalSize.width > 0 ? static_cast<double>(windowSize.width) / static_cast<double>(logicalSize.width) : 1.0);
	devicePixelRatio.y() = (logicalSize.height > 0 ? static_cast<double>(windowSize.height) / static_cast<double>(logicalSize.height) : 1.0);

	// Calculate OS display scale to apply to UI sizes and fonts
	float newDisplayScale = 1.f;
	#if GLFW_VERSION_MAJOR > 3 || (GLFW_VERSION_MAJOR == 3 && GLFW_VERSION_MINOR >= 3)
	float xscale = 1.f, yscale = 1.f;
	glfwGetWindowContentScale(window, &xscale, &yscale);
	const float contentScale = MAXF(xscale, yscale);
	const float dpr = static_cast<float>(MAXF(devicePixelRatio.x(), devicePixelRatio.y()));
	if (contentScale > 0.f && dpr > 0.f) {
		// On macOS Retina and native Wayland, GLFW/ImGui already scale coordinates by
		// devicePixelRatio (DisplayFramebufferScale), so divide out dpr to avoid
		// double-scaling; on Windows and X11/XWayland dpr is 1.0 and contentScale applies.
		newDisplayScale = CLAMP(contentScale / dpr, 0.5f, 4.f);
	}
	#endif
	displayScale = newDisplayScale;
	if (ui)
		ui->UpdateScale(*this);

	// Set initial viewport to match framebuffer size
	GL_CHECK(glViewport(0, 0, windowSize.width, windowSize.height));

	// Set initial camera sizes (UpdateCompareState re-applies the per-mode
	// viewport sizes before the next frame is rendered)
	camera.SetSize(windowSize);
	cameraB.SetSize(windowSize);

	DEBUG("Framebuffer size changed: %dx%d (window size: %dx%d, display scale: %.2f)",
		windowSize.width, windowSize.height, logicalSize.width, logicalSize.height, displayScale);
}

// Normalize a mouse position to [-1, 1] inside the given compare side's viewport
// (the full window unless the split view is active)
Eigen::Vector2d Window::NormalizeMousePos(double x, double y, int side) const {
	const cv::Rect viewport = GetCompareViewport(side);
	const double framebufferX = x * devicePixelRatio.x();
	const double framebufferY = y * devicePixelRatio.y();
	const double normalizedX = (2.0 * (framebufferX - viewport.x)) / viewport.width - 1.0;
	const double normalizedY = 1.0 - (2.0 * framebufferY) / viewport.height;
	return Eigen::Vector2d(normalizedX, normalizedY);
}

// Hide/show mouse cursor (does not seem to work during remote desktop sessions)
void Window::SetCursorVisible(bool visible) {
	GLFWwindow* window = GetCurrentGLFWWindow();
	if (visible)
		glfwSetInputMode(window, GLFW_CURSOR, GLFW_CURSOR_NORMAL);
	else
		glfwSetInputMode(window, GLFW_CURSOR, GLFW_CURSOR_DISABLED);
}

// Static method to get the associated Scene from the window
Scene& Window::GetScene(GLFWwindow* window) {
	return *reinterpret_cast<Scene*>(glfwGetWindowUserPointer(window));
}

Scene& Window::GetCurrentScene()
{
	return GetScene(GetCurrentGLFWWindow());
}

// Static method to request a redraw by posting a GLFW event
void Window::RequestRedraw() {
	glfwPostEmptyEvent();
}
/*----------------------------------------------------------------*/
