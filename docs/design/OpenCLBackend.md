# OpenCL Backend (GPUs without CUDA or HIP)

## 1. Purpose and scope

The OpenCL backend (`-DOpenMVS_USE_OPENCL=ON`) runs PatchMatch depth estimation (`libs/MVS/PatchMatchCL.cpp/.cl`)
and depth-map confidence recalibration (`libs/MVS/ConfidenceCL.cl`) on OpenCL 1.2 GPUs; `libs/MVS/CLDevice.cpp/.h`
owns device selection, the shared context, memory queries, error reporting, and program builds. It is a port of the
CUDA kernels, not a second algorithm: every kernel keeps the CUDA orders and thresholds (see `PatchMatchSmoothness.md`
and `DepthMapConfidence.md`), and the deviations forced by the platform are listed in section 2. Where CUDA or HIP
(`HIPBackend.md`) is enabled, they are used and the OpenCL backend is not built; Metal keeps macOS.

Why OpenCL next to HIP: the HIP build compiles the CUDA sources through ROCm, so every CUDA change reaches it without
a second copy, but its densify path has not been run on a wave64 GPU (Polaris, Vega; `HIPBackend.md`, sections 2 and
5). OpenCL C 1.2 has no sub-groups, so the OpenCL kernels use no wavefront-level operation and do not depend on its
width. It needs no ROCm either: on Linux it runs on Mesa's rusticl driver over radeonsi, and on Windows it links against
an ICD loader (the vcpkg `opencl` manifest feature) and runs on vendor drivers such as Intel NEO. Camera math lives in
one block mirroring the host (`libs/MVS/CameraModelsCL.cl`).

Pinhole cameras only. A depth map with a spherical view (as reference or neighbor) is estimated on the CPU; the log
reports it. Confidence recalibration (`ConfidenceCL.cl`) runs fused into the last geometric-consistency iteration (or
as the standalone `AdjustConfidence` epilogue) and is enabled by default under `ADJUST_CONFIDENCE_AUTO`, matching CUDA
and Metal.

## 2. Design as implemented

### Device, build, and recoverable fallback

- **Build configuration**: `-DOpenMVS_USE_OPENCL=ON` adds the `opencl` vcpkg manifest feature when vcpkg is used,
  finds `OpenCL::OpenCL`, defines `_USE_OPENCL`, and embeds `CameraModelsCL.cl`, `PatchMatchCL.cl`, and
  `ConfidenceCL.cl` as hex byte arrays at configure time (`*_cl.h`). Disabled automatically when `_USE_CUDA` or `APPLE`
  is set.
- **Device selection**: `CL::SelectDevice` (`CLDevice.cpp`) takes the GPU named by `--gpu-device` (`-2`/`cpu`/empty
  forces the CPU), else the GPU with the most compute units times clock. On Linux with Mesa rusticl, no device is
  listed unless enabled (e.g. `RUSTICL_ENABLE=radeonsi`; the backend does not set it).
- **Handles and errors**: every OpenCL object is held by a releasing handle (`CL::Mem`, `CL::Kernel`, ...), and every
  call goes through `CL_TRY`, which logs the failure and makes the caller return `false`; nothing aborts the process.
- **One GPU pool for all the backends**: `DepthMapsData::gpuPool` (`GPUWorkerPool`, `SceneDensify.h`) holds the
  `PatchMatch` instances of the backend compiled in (CUDA/HIP, Metal or OpenCL, all with the same interface) and lends
  each to one host thread at a time. `Scene::ComputeDepthMaps` runs one host thread more than there are instances, so
  that the views of the next depth map load while the GPU works.
- **Per-image CPU fallback**: `EstimateDepthMap` writes its outputs only after every pass succeeded; on failure it
  releases its device buffers and returns `false`, and `DepthMapsData::EstimateDepthMap` estimates that image on the CPU,
  one image at a time. The number of these images is logged at the end. `AdjustConfidence` likewise leaves the depth
  data unchanged on failure.

### Limits of the target and what the code does about them

| Limit | Consequence |
|---|---|
| OpenCL C 1.2 | no generic address space, no sub-groups; kernels use `image2d_array_t`/`image2d_t` reads and `__local` memory only |
| Driver per-allocation cap (e.g. 1 GiB on Mesa rusticl/Polaris) | a depth map whose image array or per-pixel buffers exceed `CL_DEVICE_MAX_MEM_ALLOC_SIZE` is estimated on the CPU |
| No correctly rounded division/square root | `div_cr`/`sqrt_cr` (`CameraModelsCL.cl`), and `#pragma OPENCL FP_CONTRACT OFF` where the CPU reference must match |
| `sin`/`cos` do not link in Mesa rusticl 26.2 | `PerturbedNormal` evaluates a Taylor polynomial (angle at most 0.005π, error below 1e-16) |
| 2 s GPU job timeout (Linux amdgpu `lockup_timeout`) | no job may run near 2 s; PatchMatch splits work into dynamically sized row bands (target 200 ms) |
| No standard OpenCL query for free VRAM | on Linux, queried from amdgpu sysfs (`mem_info_vram_*`) via `cl_khr_pci_bus_info` (guarded by `#if defined(__linux__)`); on other platforms, `CL_DEVICE_GLOBAL_MEM_SIZE` is used |

The 2 s timeout is the central constraint on Mesa rusticl/radeonsi: rusticl submits everything up to the next blocking
call or `clFlush` as one GPU job, and a job past the timeout is killed by the kernel driver without rusticl reporting
it (`clFinish` returns success). PatchMatch therefore executes in bands of checkerboard rows sized from measured row
costs (target 200 ms; the first bands of a level scale from `InitializeScore`'s duration).

### PatchMatch (`PatchMatchCL.cpp/.cl`)

The kernels mirror the CUDA ones (initialize, checkerboard half iterations with ACMH view selection, smoothing,
refinement, filter, and on-device `UpscalePlanes`) with these platform details:

- **Shifted weighted ZNCC**: reference patch intensities are shifted by the center pixel, so a constant patch has a
  variance of exactly `0.f` and is rejected by the `<= 0.f` guard, without a separate constant-patch branch. The target
  patch is not shifted (section 4).
- **Geometric weight**: reshaped to avoid cancellation/FMA drift; the first stage up to the sampled depth disables
  contraction and uses correctly rounded divisions.
- **Images and sampling**: `image2d_array_t` layers sampled by the hardware bilinear sampler clamped to each view's
  bounds; depth maps use software bilinear sampling.
- **RNG and work-groups**: 32-bit PCG per pixel (as in Metal), 8×8 work-groups. The number of views, the geometric
  consistency (`NUM_VIEWS`, `GEOM`) and the constants shared with the other estimators (`PatchMatchConstants.h`) are
  build options, so each program is specialized and the constants have a single source.
- **Per-worker programs and reserved buffers**: each worker builds its own programs and owns its command queue and
  device buffers. Sharing a `cl_program` between queues crashes Mesa radeonsi (`si_launch_grid`) on pre-GFX11 GPUs
  because each queue patches its own scratch address into the shared binary. The buffers are reserved once, for the
  largest depth map with a pinhole reference (`CL::Capacity`, whose `DeviceMemory()` also bounds the number of workers),
  and grow only if a depth map needs more.
- **Pyramid**: the planes stay on the device between the pyramid levels (`UpscalePlanes`); only the views are uploaded.

### Confidence recalibration (`ConfidenceCL.cl`)

The confidence kernels (`ConfidencePrior`, `ConfidenceSweep`, `ConfidencePosterior`) stream one neighbor at a time into
buffers sized to the largest depth map, so VRAM cost stays independent of neighbor count. When fused into the last
geometric-consistency iteration, the recalibration reads the already-resident device `planes` buffer while the host
unpacks `selectedViews`. The standalone `AdjustConfidence` path uploads host maps into the same worker buffers and runs
when the fused path did not run.

### Camera models (`CameraModelsCL.cl`)

The pinhole math comes from `CameraModelsCL.cl`, mirroring `CameraModels.h`/`DepthGeometry.h` (ray, ray frame,
projection, plane homography, normal from depth gradient, plane depth) and prepended to every program by
`CL::Device::BuildProgram`. `OpenCLModelMathTest` checks it on the device against the host.

## 3. Validation

| Platform / Check | Result |
|---|---|
| AMD Radeon 550X (Polaris, 25 W cap), Linux Mesa 26.2 rusticl/radeonsi — ETH3D depth maps (without confidence recalibration) | F-score at 2 cm / 5 cm: `0.744 / 0.842` (pipes), `0.874 / 0.952` (courtyard), `0.648 / 0.838` (facade) |
| AMD Radeon 550X vs. Ryzen 7 2700 CPU — depth-map stage (median of 5 runs) | `5.9x` pipes, `8.8x` courtyard; 1, 2, and 4 workers produce byte-identical pipes depth maps |
| Intel Iris Xe Graphics (96 CU, 7110 MiB), Windows 11, OpenCL 3.0 NEO (driver 32.0.101.7026) — `Tests 0 1`, `Tests 1 1`, `Tests 2 1` (Release) | All exit `0`; synthetic baseline on OpenCL: completeness `0.948`, absrel-med `0.00177`, `<1%` `0.860`, `<2%` `0.928`, normal-med `3.00°`, `0` depths in constant patches; confidence against the CPU: mean `|diff|` at most `1.82e-06` |
| Intel Iris Xe — `OpenCLModelMathTest` (16,384 samples) | Max error: `Ray 0.00e+00`, `RayFrame 0.00e+00`, `Project 0.00e+00`, `PixelHomography 1.19e-07`, `NormalFromDepthGradient 0.00e+00`, `InterpolatePlaneDepth 9.41e-06`; `0` visibility mismatches |
| Intel Iris Xe — `DensifyPointCloud` on `apps/Tests/data/scene.mvs` (4 images, 1.17 MP) | OpenCL Release: `10.75 s` (`146,762` pts, fused confidence `4/4`, longest band `8–11 ms`, longest conf kernel `0.4 ms`, `39 MiB/worker`, cold kernel build `1.6 s`; warm Debug depth passes `1.56 s + 1.42 s + 1.26 s`). CPU Release: `17.92 s` (`191,598` pts, adaptive confidence auto-disabled). Zero errors or fallbacks |
| Intel Iris Xe — ETH3D `pipes` depth maps (`--max-resolution 2560`, 14 images, vs. GT Z-depth, 7.04M valid GT px) | OpenCL (3 workers, `1243 MiB/worker`, fused confidence `14/14`): depth stage `40.56 s` (total `58.48 s`, `4.07M` pts), completeness `0.822`, med `\|err\|` `2.37 mm` (`absrel 0.00100`), `<1/<2/<5 cm` `0.707 / 0.759 / 0.808`, `F@2cm / 5cm` `0.685 / 0.729`. CPU (i7-1185G7): depth stage `544.52 s` (total `557.72 s`, `2.00M` pts), completeness `0.330`, med `\|err\|` `3.78 mm` (`absrel 0.00146`), `F@2cm / 5cm` `0.356 / 0.385`. Depth-stage speedup `13.4×`; zero errors or fallbacks |
| Intel Iris Xe — ETH3D `courtyard` depth maps (`--max-resolution 2560`, 38 images, vs. GT Z-depth, 25.25M valid GT px) | OpenCL (auto-capped to 2 workers, `2678 MiB/worker`, fused confidence `38/38`): depth stage `274.74 s` (total `401.89 s`, `19.08M` pts), completeness `0.964`, med `\|err\|` `4.94 mm` (`absrel 0.00062`), `<1/<2/<5 cm` `0.713 / 0.878 / 0.950`, `<1/<2/<5%` `0.968 / 0.974 / 0.977`, `F@2cm / 5cm` `0.862 / 0.932`. Zero errors or fallbacks |
| Debug build (`_HEADLESS_DEBUG`) on Intel Iris Xe — `Tests 0 1`, `Tests 1 1`, `DensifyPointCloud` | All exit `0`, `0` `[ASSERT]` lines on stderr; `DensifyPointCloud` matches Release OpenCL point count (`146,762` pts) |

NVIDIA RTX 4070 (Windows 11, driver 621.24, OpenCL 3.0): the same scenes estimated by all the backends with the default
options, every depth map scored against the ground-truth depth of its view (rendered from the laser scan or the
ground-truth mesh; every 5th view of the Tanks and Temples scenes). F is the depth-map F-score at the given error, the
completeness its share of ground-truth pixels with an estimate, and the cloud F-score that of the fused cloud (at 2 cm;
at the official 3 mm and 5 mm for Ignatius and Truck). The CPU estimation is not deterministic: its values are the mean
of 4 runs on pipes and office (standard deviation of F at most 0.003).

| Scene (views, error) | F: CPU / CUDA / OpenCL | Completeness: CPU / CUDA / OpenCL | Cloud F: CPU / CUDA / OpenCL |
|---|---|---|---|
| EPFL fountain-P11 (11, 1 cm) | `0.601 / 0.589 / 0.589` | `0.986 / 0.991 / 0.991` | `0.889 / 0.889 / 0.889` |
| EPFL Herz-Jesu-P8 (8, 1 cm) | `0.506 / 0.512 / 0.513` | `0.987 / 0.981 / 0.981` | `0.813 / 0.810 / 0.810` |
| ETH3D pipes (14, 2 cm) | `0.718 / 0.705 / 0.705` | `0.955 / 0.864 / 0.864` | `0.740 / 0.749 / 0.749` |
| ETH3D office (24, 2 cm) | `0.453 / 0.457 / 0.458` | `0.817 / 0.692 / 0.692` | `0.593 / 0.591 / 0.591` |
| ETH3D courtyard (38, 2 cm) | `0.762 / 0.786 / 0.786` | `0.970 / 0.961 / 0.961` | `0.815 / 0.874 / 0.875` |
| Ignatius (53, 6 mm) | `0.525 / 0.606 / 0.607` | `0.988 / 0.996 / 0.996` | `0.715 / 0.788 / 0.788` |
| Truck (51, 1 cm) | `0.565 / 0.617 / 0.618` | `0.988 / 0.995 / 0.995` | `0.700 / 0.743 / 0.742` |

Run the OpenCL tests on Linux with `RUSTICL_ENABLE=radeonsi build/bin/Tests 0 1` (and `2 1`), or on Windows with an
installed OpenCL 1.2+ ICD via `Tests.exe 0 1` (and `2 1`).

## 4. Rejected alternatives

- Vulkan compute (SPIR-V): only 4.8% (geometric) and 7.2% (photometric) faster than OpenCL on Polaris, with a second host
  stack to maintain.
- Software bilinear sampling: bit-identical to the CPU but 44% slower (ETH3D pipes 90.7 s vs. 50.9 s); the hardware
  sampler preserves the F-score.
- Shifting the target patch by its first sample as well, as the CPU does: exact in single precision, but worse on
  texture-poor scenes (OpenCL, 3 seeds, depth-map F-score at 2 cm: ETH3D pipes −0.10 pp, office −0.06 pp;
  cloud F-score at 1 cm of pipes −0.13 pp), with no difference on textured ones. Rejecting or damping faint target texture
  does not recover it. The CPU keeps the shift: without it office loses 0.17 pp (4 runs) and pipes does not change.
- Packing views into one image atlas: loses precision above 8192 px before the 1/256 filter weight rounding.
- Moving private per-pixel arrays or the cost array to `__local`, or enlarging the register budget: no gain or slower
  on Polaris.
- Sharing a `cl_program` across worker queues: crashes Mesa radeonsi (`si_launch_grid`).

## 5. Open items

- Spherical (panorama) views run on the CPU; `CameraModelsCL.cl` is structured so a `Spherical` model can be added
  without changing callers.
- Tested platforms are Linux Mesa rusticl/radeonsi (Polaris, Vega), Windows Intel OpenCL 3.0 NEO (Iris Xe), and Windows
  NVIDIA OpenCL 3.0 (RTX 4070); Apple and other OpenCL ICDs are untested.
- A job past the 2 s amdgpu timeout is not reported by rusticl; behavior after such a driver kill is not examined.
