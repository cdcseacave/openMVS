/*
* PatchMatchGPU.h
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

#ifndef _MVS_PATCHMATCHGPU_H_
#define _MVS_PATCHMATCHGPU_H_


// I N C L U D E S /////////////////////////////////////////////////

#include <cstdint>


// S T R U C T S ///////////////////////////////////////////////////

// the CUDA compiler sees no MVS headers: PlatformArr is declared as in Platform.h, which the
// host translation units check, as they see both declarations
namespace SEACAVE {
template <typename TYPE, typename ARG_TYPE, int useConstruct, int grow, typename IDX_TYPE> class cList;
} // namespace SEACAVE

namespace MVS {

class Platform;
typedef SEACAVE::cList<Platform, const Platform&, 1, 16, uint32_t> PlatformArr;
struct DepthData;
struct ConfAdjustRequest; // ConfidenceGPU.h

// The PatchMatch depth-map estimator on a GPU, implemented by each backend (CUDA::PatchMatch, also compiled
// as HIP, METAL::PatchMatch and CL::PatchMatch). Each instance estimates one depth-map at a time, on any
// thread; several of them share the device.
class GPUPatchMatch {
public:
	virtual ~GPUPatchMatch() {}

	// whether the device resources of the instance were created
	virtual bool IsValid() const = 0;

	// set up the photometric or the geometric-consistency estimation
	virtual void Init(bool bGeomConsistency) = 0;
	// the end of the estimation set up by Init
	virtual void Release() = 0;

	// estimate the depth-map; given a confidence request (the last geometric-consistency iteration), also
	// recalibrate its confidence-map from the estimates still on the device (pConfRequest->done).
	// Returns false, leaving depthData unchanged for the CPU to estimate, if the device fails or can not do it
	virtual bool EstimateDepthMap(const PlatformArr&, DepthData&, ConfAdjustRequest* pConfRequest = nullptr) = 0;

	// recalibrate the confidence-map of a reference from its host maps and the request's neighbors, when
	// EstimateDepthMap did not; returns false, leaving depthData unchanged, if the device fails or can not do it
	virtual bool AdjustConfidence(DepthData&, const ConfAdjustRequest&) = 0;
};
/*----------------------------------------------------------------*/

} // namespace MVS

#endif // _MVS_PATCHMATCHGPU_H_
