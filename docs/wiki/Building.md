------------
Dependencies
------------

*OpenMVS* relies on a number of open source libraries, some optional, which are managed automatically by [vcpkg](https://github.com/Microsoft/vcpkg). For details on customizing the build process, see the build instructions.
* [Eigen](http://eigen.tuxfamily.org) version 3.4 or higher
* [OpenCV](http://opencv.org) version 2.4 or higher
* [Ceres](http://ceres-solver.org) version 1.10 or higher (optional)
* [CGAL](http://www.cgal.org) version 4.2 or higher
* [Boost](http://www.boost.org) version 1.56 or higher
* [CUDA](https://developer.nvidia.com/cuda-downloads) (optional)
* [GLFW](http://www.glfw.org) (optional)

------------------
Build instructions
------------------

Required tools:
* [CMake](http://www.cmake.org)
* [git](https://git-scm.com)
* C/C++ compiler with C++17 support: Visual Studio 2019, GCC 9, Clang 9 (Apple Clang 11) or newer

The dependencies can be fetched and built automatically using `vcpkg` on all major platform, by setting the environment variable `VCPKG_ROOT` to point to its path or by using the `cmake` parameter `-DCMAKE_TOOLCHAIN_FILE=[path to vcpkg]/scripts/buildsystems/vcpkg.cmake`.

Pre-built stable binaries for every supported platform (Windows x64, Windows x64 with CUDA, Ubuntu x64 and macOS arm64) are published with each tagged release on the [OpenMVS releases page](https://github.com/cdcseacave/openMVS/releases/latest).

```
#Install necesary system packages, for ex. on Debian OS:
#  The libav*-dev / libsw*-dev packages provide system FFmpeg, which the opencv4 overlay
#  generated at configure time on Linux links against (via pkg-config) so OpenCV's videoio can
#  videoio uses Media Foundation (Windows) or AVFoundation (macOS).
sudo apt install git cmake autoconf autoconf-archive automake libtool bison gfortran pkg-config nasm libavcodec-dev libavformat-dev libavutil-dev libswscale-dev libswresample-dev
#  The X11 and OpenGL packages are needed only by the Viewer
#  (skip them for a headless build with -DOpenMVS_BUILD_VIEWER=OFF):
sudo apt install libxi-dev libx11-dev libxft-dev libxtst-dev libxext-dev libxrandr-dev libxinerama-dev libxcursor-dev xorg-dev libgl-dev libglu1-mesa-dev

#Clone OpenMVS
git clone --recurse-submodules https://github.com/cdcseacave/openMVS.git

#Make build directory:
cd openMVS
mkdir make
cd make

#Run CMake:
cmake ..

#Build:
cmake --build . -j4

#Install OpenMVS library (optional):
cmake --install .
```

A CUDA build compiles the GPU code only for the GPU of the build machine by default (`CMAKE_CUDA_ARCHITECTURES=native`). Binaries meant to run on other machines must list the targeted architectures, ex. `cmake .. -DCMAKE_CUDA_ARCHITECTURES=all-major` (native code for every GPU generation supported by the CUDA toolkit, plus PTX for newer ones). At runtime, a GPU the build contains no code for is reported in the log and skipped, and the CPU is used instead.

AMD GPUs (Linux, ROCm 7 or newer) run the same GPU code compiled with HIP: `cmake .. -DOpenMVS_USE_HIP=ON -DCMAKE_PREFIX_PATH=/opt/rocm -DCMAKE_HIP_ARCHITECTURES="gfx1100;gfx1201"`. `OpenMVS_USE_HIP` replaces `OpenMVS_USE_CUDA` (no CUDA toolkit is needed or asked from vcpkg). ROCm has to provide the HIP SDK and hipRAND (ex. the `rocm-hip-sdk` package, or the user-space `rocm[libraries,devel]` Python wheels, whose root `rocm-sdk path --root` prints, with `-DCMAKE_HIP_COMPILER=<root>/lib/llvm/bin/clang++`). `CMAKE_HIP_ARCHITECTURES` lists the gfx targets to run on (`rocminfo | grep gfx` shows the local ones, ex. gfx1201 for a Radeon RX 9070); left unset, CMake takes the GPUs of the build machine. At runtime a GPU whose architecture is not in the list is reported and the CPU is used instead; the mesh refinement needs a GPU running 32-lane wavefronts (Radeon, RDNA) and refines on the CPU on the others (Instinct, GCN).

GPUs without CUDA, HIP or Metal (AMD GCN cards such as Polaris and Vega on Linux via Mesa rusticl, or Intel GPUs on Windows/Linux) can use the OpenCL 1.2 backend: `cmake .. -DOpenMVS_USE_OPENCL=ON`, alone or together with CUDA or HIP, so that one build serves both kinds of machines (needs an OpenCL 1.2 ICD loader and headers, ex. `ocl-icd-opencl-dev` on Linux or the optional `opencl` vcpkg feature; not used on macOS). With Mesa rusticl, enable the GPU at runtime with `RUSTICL_ENABLE=radeonsi`. The OpenCL backend runs PatchMatch depth estimation and confidence recalibration for pinhole cameras; with spherical views, or when a depth map fails or exceeds device limits, the CPU is used instead and the log says so. See `docs/design/OpenCLBackend.md`.

At runtime, `--device` of `DensifyPointCloud` and `RefineMesh` selects where they compute: `auto` (the default) takes the first one available of CUDA (HIP), Metal, OpenCL and CPU; `cuda`, `metal`, `opencl` or `cpu` only the named one. On a machine with several GPUs the fastest is used, unless its index is given, ex. `--device cuda:1`. The mesh refinement runs on CUDA (HIP) or on the CPU only.

-------------------
Library usage
-------------------

In order to use *OpenMVS* as a third-party library in your project, first compile it as described above or simply use `vcpgk`:
```
vcpkg install openmvs
```

Inside your project CMake script, use:
```
find_package(OpenMVS CONFIG REQUIRED)

add_executable(your_project source_code.cpp)
target_link_libraries(your_project PRIVATE OpenMVS::MVS)
```

The imported targets carry the include directories, definitions and dependencies, which `find_package(OpenMVS)` looks up the same way OpenMVS found them when it was built. Point `CMAKE_PREFIX_PATH` to the install prefix (and use the same toolchain, ex. vcpkg, as for OpenMVS); `build/PackageTest` is a minimal example.

-------------------
Python API
-------------------

The Python API can be enable by setting the `OpenMVS_USE_PYTHON` option to `ON` when running `cmake`. The bindings are exposed by the `pyOpenMVS` extension module itself, and the install step also places an `openmvs` package wrapper next to it. Use `import openmvs as omvs` if you are importing the installed package wrapper; on Windows the wrapper adds the CUDA and co-located DLL search paths before re-exporting the same API.

Use `import pyOpenMVS as omvs` if you are importing the extension module directly from the build or install location.

Example:
```
import openmvs as omvs

def run_mvs():
    # set the working folder; all files used next are relative to this folder (optional)
    omvs.set_working_folder("folder/containing/the/scene")
    # create an empty scene
    scene = omvs.Scene()
    # load a MVS scene from a file
    if not scene.load("scene.mvs"):
        print("ERROR: scene could not be loaded")
        return
    # estimate depth-maps and fuse them into a point-cloud
    if not scene.dense_reconstruction():
        print("ERROR: could not dense reconstruct the scene")
        return
    scene.save_pointcloud("pointcloud.ply")
    # reconstruct a mesh from the point-cloud
    if not scene.reconstruct_mesh():
        print("ERROR: could not reconstruct the mesh for this scene")
        return
    scene.save_mesh("mesh.ply")
    # refine the mesh using gradient descent optimization (optional)
    if not scene.refine_mesh():
        print("ERROR: could not refine the mesh for this scene")
        return
    scene.save_mesh("refined_mesh.ply")
    # texture the mesh using the input images
    if not scene.texture_mesh():
        print("ERROR: could not texture the mesh for this scene")
        return
    scene.save_mesh("textured_mesh.ply")

if __name__ == "__main__":
    run_mvs()
```
