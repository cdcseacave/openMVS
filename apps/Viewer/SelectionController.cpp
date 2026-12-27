/*
 * SelectionController.cpp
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
#include "SelectionController.h"
#include "Window.h"

using namespace VIEWER;

SelectionController::SelectionController(Camera& cam)
	: camera(cam)
	, currentMode(MODE_BOX)
	, currentState(STATE_IDLE)
	, selectionStart(0, 0)
	, selectionEnd(0, 0)
	, circleRadius(0.f)
	, currentCameraIdxForHighlight(NO_ID)
	, selectionRevision(1)
	, cachedPointIndicesRevision(0)
	, cachedFaceIndicesRevision(0)
	, hasSelectionCacheValid(false)
	, hasSelectionCached(false)
	, selectedPointCountCached(0)
	, selectedFaceCountCached(0)
	, pendingSelectionIsAdditive(false)
	, pendingSelectionIsSubtractive(false)
	, modeROIfromSelection(false)
	, changeCallback(NULL)
	, deleteCallback(NULL)
	, roiCallback(NULL)
{
	reset();
}

SelectionController::~SelectionController() {
}

void SelectionController::reset() {
	currentState = STATE_IDLE;
	clearSelection();
}

void SelectionController::handleMouseButton(int button, int action, const Eigen::Vector2d& pos, int mods) {
	if (button == GLFW_MOUSE_BUTTON_LEFT) {
		if (action == GLFW_PRESS) {
			// Determine selection operation mode based on modifiers
			bool isAdditive = (mods & GLFW_MOD_SHIFT) != 0;
			bool isSubtractive = (mods & GLFW_MOD_CONTROL) != 0;

			// If we're starting a new selection
			if (currentState == STATE_IDLE || currentState == STATE_SELECTED) {
				// Clear existing selection if no modifiers are pressed
				if (!isAdditive && !isSubtractive && currentState == STATE_SELECTED) {
					clearSelection();
				}

				// Store the selection operation mode for when we finish
				pendingSelectionIsAdditive = isAdditive;
				pendingSelectionIsSubtractive = isSubtractive;

				startSelection(pos);
			}
		} else if (action == GLFW_RELEASE && currentState == STATE_SELECTING) {
			finishSelection(pos);
		}
	}
}

void SelectionController::handleMouseMove(const Eigen::Vector2d& pos) {
	if (currentState == STATE_SELECTING) {
		updateSelection(pos);
	}
}

void SelectionController::handleKeyboard(int key, int action, int mods) {
	if (action == GLFW_PRESS || action == GLFW_REPEAT) {
		switch (key) {
		case GLFW_KEY_B:
			setSelectionMode(MODE_BOX);
			break;
		case GLFW_KEY_L:
			setSelectionMode(MODE_LASSO);
			break;
		case GLFW_KEY_C:
			setSelectionMode(MODE_CIRCLE);
			break;
		case GLFW_KEY_I:
			invertSelection();
			break;
		case GLFW_KEY_O:
			runROICallback();
			break;
		case GLFW_KEY_ESCAPE:
			clearSelection();
			currentState = STATE_IDLE;
			break;
		case GLFW_KEY_DELETE:
			runDeleteCallback();
			break;
		}
	}
}

void SelectionController::handleScroll(double yOffset) {
	// Not used for selection
}

void SelectionController::update(double deltaTime) {
	// No continuous updates needed for selection controller
}

void SelectionController::setSelectionMode(SelectionMode mode) {
	if (currentMode != mode) {
		currentMode = mode;
		// If we're currently selecting, restart with new mode
		if (currentState == STATE_SELECTING) {
			currentState = STATE_IDLE;
		}
	}
}

void SelectionController::MarkSelectionDirty() {
	++selectionRevision;
	hasSelectionCacheValid = false;
}

bool SelectionController::hasSelection() const {
	if (!hasSelectionCacheValid) {
		selectedPointCountCached = 0;
		for (uint8_t selected : pointsSelected)
			selectedPointCountCached += (selected != 0);
		selectedFaceCountCached = 0;
		for (uint8_t selected : facesSelected)
			selectedFaceCountCached += (selected != 0);
		hasSelectionCached = (selectedPointCountCached > 0 || selectedFaceCountCached > 0);
		hasSelectionCacheValid = true;
	}
	return hasSelectionCached;
}

void SelectionController::clearSelection() {
	selectionPath.clear();
	pointsSelected.clear();
	facesSelected.clear();
	selectionStart = Eigen::Vector2d(0, 0);
	selectionEnd = Eigen::Vector2d(0, 0);
	circleRadius = 0.f;
	currentCameraIdxForHighlight = NO_ID;
	MarkSelectionDirty();

	runChangeCallback();
}

void SelectionController::invertSelection() {
	// Invert all point selections
	for (uint8_t& selected : pointsSelected)
		selected = selected ? 0 : 1;
	// Invert all face selections
	for (uint8_t& selected : facesSelected)
		selected = selected ? 0 : 1;
	MarkSelectionDirty();
	Window::RequestRedraw();
}

void SelectionController::finishCurrentSelection() {
	if (currentState == STATE_SELECTING && !selectionPath.empty()) {
		// Just change state - geometry classification happens via changeCallback
		currentState = STATE_SELECTED;

		runChangeCallback();
	}
}

void SelectionController::setSelectedPoints(const MVS::PointCloud::IndexArr& indices, size_t totalPointCount, bool replace) {
	// Ensure the selection buffer matches the total number of points
	if (pointsSelected.size() != totalPointCount)
		pointsSelected.assign(totalPointCount, 0);

	// Mark provided indices as selected (ignore out-of-range safely)
	if (replace)
		std::fill(pointsSelected.begin(), pointsSelected.end(), uint8_t(0));
	for (const auto idx : indices)
		if (idx < pointsSelected.size())
			pointsSelected[idx] = 1;

	// Mark state as having a selection
	currentState = STATE_SELECTED;
	MarkSelectionDirty();

	// Notify listeners and request redraw
	selectionPath.clear();
	runChangeCallback();
	Window::RequestRedraw();
}

void SelectionController::startSelection(const Eigen::Vector2d& pos) {
	selectionStart = pos;
	selectionEnd = pos;
	selectionPath.clear();

	if (currentMode == MODE_LASSO) {
		selectionPath.push_back(pos);
	}

	currentState = STATE_SELECTING;
}

void SelectionController::updateSelection(const Eigen::Vector2d& pos) {
	selectionEnd = pos;

	switch (currentMode) {
	case MODE_BOX:
		// For box, we just track start and end points
		break;

	case MODE_LASSO:
		// Add point to the path
		selectionPath.push_back(pos);
		break;

	case MODE_CIRCLE: {
		// Scale X delta by aspect ratio so the circle matches visual screen distance
		const cv::Size vpSize = camera.GetSize();
		const double aspectRatio = vpSize.height > 0 ? static_cast<double>(vpSize.width) / static_cast<double>(vpSize.height) : 1.0;
		Eigen::Vector2d diff = pos - selectionStart;
		diff.x() *= aspectRatio;
		circleRadius = static_cast<float>(diff.norm());
		generateCircleVertices(selectionStart, circleRadius);
		break;
	}
	}
}

void SelectionController::finishSelection(const Eigen::Vector2d& pos) {
	updateSelection(pos);

	// Create the final selection path based on mode
	switch (currentMode) {
	case MODE_BOX:
		// Create rectangle path from start/end points
		selectionPath.push_back(selectionStart);
		selectionPath.push_back(selectionEnd);
		break;

	case MODE_CIRCLE:
		// Generate circle vertices for rendering (already done in updateSelection)
		break;

	case MODE_LASSO:
		// selectionPath is already populated from mouse moves
		break;
	}

	currentState = STATE_SELECTED;

	// Classification will happen in the changeCallback
	runChangeCallback();
	selectionPath.clear();

	// Reset pending operation flags
	pendingSelectionIsAdditive = false;
	pendingSelectionIsSubtractive = false;
}

const MVS::PointCloud::IndexArr& SelectionController::getSelectedPointIndices() const {
	if (cachedPointIndicesRevision != selectionRevision) {
		selectedPointIndicesCache.clear();
		for (size_t i = 0; i < pointsSelected.size(); ++i) {
			if (pointsSelected[i])
				selectedPointIndicesCache.push_back(static_cast<MVS::PointCloud::Index>(i));
		}
		cachedPointIndicesRevision = selectionRevision;
	}
	return selectedPointIndicesCache;
}

const MVS::Mesh::FaceIdxArr& SelectionController::getSelectedFaceIndices() const {
	if (cachedFaceIndicesRevision != selectionRevision) {
		selectedFaceIndicesCache.clear();
		for (size_t i = 0; i < facesSelected.size(); ++i) {
			if (facesSelected[i])
				selectedFaceIndicesCache.push_back(static_cast<MVS::Mesh::FIndex>(i));
		}
		cachedFaceIndicesRevision = selectionRevision;
	}
	return selectedFaceIndicesCache;
}

size_t SelectionController::getSelectedPointCount() const {
	(void)hasSelection();
	return selectedPointCountCached;
}

size_t SelectionController::getSelectedFaceCount() const {
	(void)hasSelection();
	return selectedFaceCountCached;
}

bool SelectionController::isPointInBox(const Eigen::Vector2f& point, const Eigen::Vector2f& minPt, const Eigen::Vector2f& maxPt) {
	return point.x() >= minPt.x() && point.x() <= maxPt.x() &&
	       point.y() >= minPt.y() && point.y() <= maxPt.y();
}

bool SelectionController::isPointInCircle(const Eigen::Vector2f& point, const Eigen::Vector2f& center, float radiusSq, float aspectRatio) {
	const float dx = (point.x() - center.x()) * aspectRatio;
	const float dy = point.y() - center.y();
	return dx * dx + dy * dy <= radiusSq;
}

bool SelectionController::isPointInPolygon(const Eigen::Vector2f& point, const std::vector<Eigen::Vector2d>& polygon) {
	const size_t n = polygon.size();
	if (n < 3) return false;

	bool inside = false;
	const float px = point.x();
	const float py = point.y();
	size_t j = n - 1;
	for (size_t i = 0; i < n; ++i) {
		const float yi = static_cast<float>(polygon[i].y());
		const float yj = static_cast<float>(polygon[j].y());
		if ((yi > py) != (yj > py)) {
			const float xi = static_cast<float>(polygon[i].x());
			const float xj = static_cast<float>(polygon[j].x());
			if (px < (xj - xi) * (py - yi) / (yj - yi) + xi)
				inside = !inside;
		}
		j = i;
	}
	return inside;
}

bool SelectionController::BuildSelectionQuery(const Camera& camera, SelectionQuery& query) const {
	if (selectionPath.empty())
		return false;
	const cv::Size vpSize = camera.GetSize();
	if (vpSize.width <= 0 || vpSize.height <= 0)
		return false;

	query.viewProj = camera.GetProjectionMatrix() * camera.GetViewMatrix();
	query.mode = currentMode;
	query.aspectRatio = static_cast<float>(vpSize.width) / static_cast<float>(vpSize.height);
	query.circleCenter = selectionStart.cast<float>();
	query.circleRadiusSq = circleRadius * circleRadius;
	query.polygon = &selectionPath;

	switch (currentMode) {
	case MODE_BOX:
		if (selectionPath.size() != 2)
			return false;
		query.boxMin = Eigen::Vector2f(
			static_cast<float>(MINF(selectionPath[0].x(), selectionPath[1].x())),
			static_cast<float>(MINF(selectionPath[0].y(), selectionPath[1].y())));
		query.boxMax = Eigen::Vector2f(
			static_cast<float>(MAXF(selectionPath[0].x(), selectionPath[1].x())),
			static_cast<float>(MAXF(selectionPath[0].y(), selectionPath[1].y())));
		return true;
	case MODE_CIRCLE:
		return selectionPath.size() > 2 && circleRadius > 0.f;
	case MODE_LASSO: {
		if (selectionPath.size() < 3)
			return false;
		float minX = FLT_MAX, minY = FLT_MAX, maxX = -FLT_MAX, maxY = -FLT_MAX;
		for (const Eigen::Vector2d& p : selectionPath) {
			const float x = static_cast<float>(p.x());
			const float y = static_cast<float>(p.y());
			minX = MINF(minX, x); maxX = MAXF(maxX, x);
			minY = MINF(minY, y); maxY = MAXF(maxY, y);
		}
		query.polyMin = Eigen::Vector2f(minX, minY);
		query.polyMax = Eigen::Vector2f(maxX, maxY);
		return true;
	}
	}
	return false;
}

bool SelectionController::SelectionQuery::Contains(const Point3f& worldPoint) const {
	// Transform in double precision to preserve accuracy on georeferenced (UTM/ECEF) coordinates
	const Eigen::Vector4d wp = Eigen::Vector3d(Point3(worldPoint)).homogeneous();
	const Eigen::Vector4d clip = viewProj * wp;
	if (clip.w() <= 1e-6)
		return false;
	if (ABS(clip.x()) > clip.w() || ABS(clip.y()) > clip.w() || ABS(clip.z()) > clip.w())
		return false;

	const double invW = 1.0 / clip.w();
	const Eigen::Vector2f ndc(static_cast<float>(clip.x() * invW), static_cast<float>(clip.y() * invW));

	switch (mode) {
	case MODE_BOX:
		return isPointInBox(ndc, boxMin, boxMax);
	case MODE_CIRCLE:
		return isPointInCircle(ndc, circleCenter, circleRadiusSq, aspectRatio);
	case MODE_LASSO:
		// Fast 2D AABB pre-rejection before O(polygon.size()) test
		if (!isPointInBox(ndc, polyMin, polyMax))
			return false;
		return isPointInPolygon(ndc, *polygon);
	}
	return false;
}

void SelectionController::classifyPointCloud(const MVS::PointCloud& pointcloud, const Camera& camera, const PointConfidenceFilter& confFilter) {
	SelectionQuery query;
	if (!BuildSelectionQuery(camera, query))
		return;

	const size_t numPoints = pointcloud.points.size();
	if (pointsSelected.size() != numPoints)
		pointsSelected.assign(numPoints, 0);

	SelectionOperation operation = OP_REPLACE;
	if (pendingSelectionIsAdditive)
		operation = OP_ADD;
	else if (pendingSelectionIsSubtractive)
		operation = OP_SUBTRACT;

	#ifdef _USE_OPENMP
	#pragma omp parallel for schedule(static)
	#endif
	for (int_t i = 0; i < (int_t)numPoints; ++i) {
		const bool hit = confFilter.IsShown(pointcloud, (size_t)i) && query.Contains(pointcloud.points[(size_t)i]);
		if (hit) {
			if (operation == OP_REPLACE || operation == OP_ADD)
				pointsSelected[(size_t)i] = 1;
			else
				pointsSelected[(size_t)i] = 0;
		} else if (operation == OP_REPLACE) {
			pointsSelected[(size_t)i] = 0;
		}
	}
	MarkSelectionDirty();
}

void SelectionController::classifyMesh(const MVS::Mesh& mesh, const Camera& camera) {
	SelectionQuery query;
	if (!BuildSelectionQuery(camera, query))
		return;

	const size_t numVertices = mesh.vertices.size();
	const size_t numFaces = mesh.faces.size();
	if (facesSelected.size() != numFaces)
		facesSelected.assign(numFaces, 0);

	std::vector<uint8_t> vertexInSelection(numVertices, 0);
	#ifdef _USE_OPENMP
	#pragma omp parallel for schedule(static)
	#endif
	for (int_t i = 0; i < (int_t)numVertices; ++i)
		vertexInSelection[(size_t)i] = query.Contains(mesh.vertices[(size_t)i]) ? 1 : 0;

	SelectionOperation operation = OP_REPLACE;
	if (pendingSelectionIsAdditive)
		operation = OP_ADD;
	else if (pendingSelectionIsSubtractive)
		operation = OP_SUBTRACT;

	#ifdef _USE_OPENMP
	#pragma omp parallel for schedule(static)
	#endif
	for (int_t i = 0; i < (int_t)numFaces; ++i) {
		const MVS::Mesh::Face& face = mesh.faces[(size_t)i];
		const bool hit = vertexInSelection[face[0]] || vertexInSelection[face[1]] || vertexInSelection[face[2]];
		if (hit) {
			if (operation == OP_REPLACE || operation == OP_ADD)
				facesSelected[(size_t)i] = 1;
			else
				facesSelected[(size_t)i] = 0;
		} else if (operation == OP_REPLACE) {
			facesSelected[(size_t)i] = 0;
		}
	}
	MarkSelectionDirty();
}

void SelectionController::generateCircleVertices(const Eigen::Vector2d& center, float radius) {
	// Clear previous circle vertices
	selectionPath.clear();

	// Skip if radius is too small
	if (radius < 0.001f)
		return;

	// Calculate aspect ratio to make circle appear round
	const cv::Size vpSize = camera.GetSize();
	if (vpSize.width <= 0 || vpSize.height <= 0)
		return;
	const double aspectRatio = static_cast<double>(vpSize.width) / static_cast<double>(vpSize.height);

	// Generate circle vertices
	const int numSegments = 64; // Number of segments for the circle
	selectionPath.reserve(numSegments + 1);

	for (int i = 0; i <= numSegments; ++i) {
		double angle = TWO_PI * i / numSegments;
		// Adjust X coordinate by aspect ratio to maintain circular shape
		double x = center.x() + (radius / aspectRatio) * COS(angle);
		double y = center.y() + radius * SIN(angle);
		selectionPath.push_back(Eigen::Vector2d(x, y));
	}
}
/*----------------------------------------------------------------*/
