/*
 * TestsMath.h
 *
 * Copyright (c) 2014-2026 SEACAVE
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

namespace SEACAVE {

// test the TetraFlow max-flow solver on random graphs with at most four arcs per node
// against an exact reference solver and the min-cut certificate
bool TestTetraFlow();

// test the Potts message path of the loopy belief propagation against the generic one on random
// graphs whose nodes have random, partly shared label sets: the labels must match after every iteration
bool TestLBPPotts();

// the local ENU frame of a geo-referenced scene (LocalENU): round trips, axes, transform, rotations
bool TestLocalENU();

// the camera models (pinhole, Brown, spherical): round trips, conventions and Ceres Jet evaluation
bool TestCameraModels();

// the spherical tangent-plane patch warp against the exact per-texel warp, per target elevation
bool TestSphericalPatchWarp();
/*----------------------------------------------------------------*/

} // namespace SEACAVE
