# OpenMVS General Instructions

OpenMVS is a comprehensive photogrammetry library implementing a complete pipeline from image sequences to textured 3D models. It includes Structure-from-Motion (SFM) for camera pose estimation and sparse reconstruction, plus Multi-View Stereo (MVS) for dense reconstruction and mesh generation. The codebase is mature C++ with custom framework patterns.

## Project Architecture

### Core Namespaces & Structure
- **SFM namespace**: Structure-from-Motion reconstruction algorithms (`libs/SFM/`)
- **MVS namespace**: Multi-view Stereo reconstruction algorithms (`libs/MVS/`)
- **VIEWER namespace**: 3D visualization application (`apps/Viewer/`)
- **SEACAVE namespace**: Low-level utilities (`libs/Common/`)

### Key Libraries (libs/)
- `Common/`: Custom framework (types, logging, containers, math utilities)
- `IO/`: File format support (PLY, OBJ, MVS formats)
- `Math/`: Mathematical primitives and operations
- `SFM/`: Core SFM algorithms (Scene, Image, Camera, FeaturesExtractor, PairsMatcher, BundleAdjustment, etc.)
- `MVS/`: Core MVS algorithms (Scene, Image, Camera, Mesh, PointCloud, etc.)

### Applications (apps/)
Each app is a standalone executable for specific pipeline stages:

**SFM Stage:**
- `CreateStructure`: Run the whole SFM pipeline on images (features, matching, view-graph filtering, reconstruction, final adjustment) and save the scene, optionally exporting an `.mvs`

**MVS Stage:**
- `DensifyPointCloud`: Dense reconstruction from sparse SFM points
- `ReconstructMesh`: Surface reconstruction from dense point clouds
- `RefineMesh`: Mesh quality improvement and optimization
- `TextureMesh`: Texture mapping onto reconstructed meshes

**Utilities:**
- `ExtractKeyframes`: Extract representative frames from video sequences
- `TransformScene`: Apply transformations to scene geometry
- `Tests`: Test suite for SFM and MVS algorithms
- `Viewer`: Interactive 3D visualization with OpenGL

**Interface/Import-Export:**
- `InterfaceCOLMAP`: COLMAP format import/export
- `InterfaceOpenMVG`: OpenMVG format import/export
- `InterfaceMetashape`: Metashape format import/export
- `InterfaceMVSNet`: MVSNet format import/export
- `InterfacePolycam`: Polycam format import/export

## Build System & Workflows

### Building
```bash
# Standard build (uses vcpkg for dependencies)
mkdir make && cd make
cmake ..
cmake --build . -j4  # or ninja (generates ninja files)
```

### Key Build Tools
- **vcpkg**: Automatic dependency management (see `vcpkg.json`)
- **CMake**: Primary build system with custom utilities in `build/Utils.cmake`
- **ninja**: Preferred generator (faster than make)

### Development Builds
- Debug builds in `make/bin/Debug/`
- Built executables: `./bin/Debug/Viewer`, `./bin/Debug/DensifyPointCloud`, etc.
- Use `cmake --build . -j4` from `make/` directory for incremental builds

## Code Patterns & Conventions

### Memory Management
- Reference counting with automatic cleanup
- RAII patterns throughout

### Logging & Debugging
```cpp
DEBUG("Message");           // Level 0 (always shown in debug)
DEBUG_EXTRA("Details");     // Level 1 (verbose)
VERBOSE("Info: %s", str);   // General logging
```

### Error Handling — permanent rules
- **Every function you write states its contract with `ASSERT`.** Assert what the inputs must be (non-empty images, matching sizes, unit vectors, positive depths, valid indices, initialized state) at the top of the function and at every point where an invariant is relied upon. Functions are designed to work on a particular kind of input; they do not silently accept anything else.
- **Do not write code paths that "handle" every possible input** for a function designed for a particular one: no fallbacks, no clamping, no `normalized()` at the consumer, no early `return` on a state that should be impossible, no retry loops hoping for a valid value. Such paths hide which producer is broken and remove the diagnostic value of the assert.
- **Always fix the cause, never the symptom.** When an `ASSERT` fires, trace upstream to the producer that violated the contract and fix that one place; the consumer's `ASSERT` stays — it is the contract. The same applies to crashes, NaNs and wrong results found by tests or benchmarks: find the defect, do not paper over it.
- Use runtime validation and `return false`/`NULL` only for *expected, recoverable* failures caused by the outside world (a file that does not exist, invalid user input, an unavailable device) — never for internal state.
- `ASSERT` also communicates its invariant to MSVC Code Analysis; do not add separate analyzer assumptions at call sites.

### Common Typedefs
```cpp
typedef SEACAVE::TPoint3<float> Point3f;  // 3D points compatible with both OpenCV and Eigen
typedef SEACAVE::TMatrix<float,3,3> Matrix3x3f;  // 3x3 floats matrix compatible with both OpenCV and Eigen
typedef SEACAVE::String String;  // String type
#define NO_ID ((uint32_t)-1)  // Invalid index
```
Most of OpenMVS code uses custom point and matrix types derived from OpenCV types, e.g., `SEACAVE::Point3f`, `SEACAVE::Matrix4f`. Hoewever, some components use Eigen3 types, e.g. `SEACAVE::AABB3d` and `SEACAVE::Ray3d` classes. There custom types support convertion operation to and from Eigen3 types.

SEACAVE::cList template class is a custom vector implementation used throughout the codebase, fully compatible with std::vector. It provides additional functionality such as using or not the constructor for the elements, custom size type, and additional operations like GetMean, GetMedian, Sort, etc. By default it uses memcpy to manage elements, but it can be configured (useConstruct) to use constructors and destructors when needed. It also provides a custom size type (IDX_TYPE) which is typically defined as size_t, but can be changed if needed.

Often used is also FOREACH macro for iterating over any vector-like container:
```cpp
FOREACH(index, container) {
    auto& element = container[index];
    // Do something with element
}
```
Similarly, RFOREACH macro iterates in reverse order.

### Eigen Interop of the OpenMVS Math Types — permanent rule
`TPoint2`, `TPoint3`, `TMatrix` (and every type derived from them: `Point2/2f/3/3f`, `ImageRef`, `Normal`,
`Matrix3x3/3x4/4x4`, `KMatrix`, `RMatrix`, `CMatrix`, `PMatrix`, ...) and `TDMatrix` convert to and from Eigen
by themselves (`libs/Common/Types.h`). **Never** wrap them in `Eigen::Map<...>(x.val)` / `Eigen::Map<...>(x.ptr())`
and never copy them component by component (`Eigen::Vector3d(p.x, p.y, p.z)`, `Point3(v.x(), v.y(), v.z())`).
- Each type has `EVec`/`EMat` (a `TMatrix` with more than one column is **row-major**; it also converts
  implicitly to the column-major `Eigen::Matrix<TYPE,m,n>`), `CEVecMap`/`EVecMap`, `CEMatMap`/`EMatMap`
  (no-copy views), and constructors and `operator=` from Eigen.
- Non-template Eigen parameter or assignment: pass the type itself — `camera.Ray(Point2(x0))`,
  `ProjectFast(trg, X1, x)`, `Rrel = Matrix3x3f(R)`, `const Eigen::Vector3d X(Xc)`.
- Template Eigen functions cannot deduce through a conversion: cast explicitly —
  `static_cast<Point3f::EVec>(p)` or, without a copy, `static_cast<Matrix3x3::CEMatMap>(R)`.
- From Eigen: `Point3f(v)`, `Point2f(Point2(u))`, `Point3(u.homogeneous())`, `Normal(n.cast<float>())`.
- Another scalar type: convert the OpenMVS type first (`Matrix3x3f(R)`, `Point3f(C)`, `Cast<float>(x)`),
  then let it convert to Eigen.
- A view to write into: `PMatrix::EMatMap mapP(P); mapP.leftCols<3>() = R;`.
- Beware the vexing parse: `const Eigen::Vector2d v(Point2(x0));` declares a function; write
  `const Eigen::Vector2d v = Point2(x0);`.
- `Eigen::Map` stays for raw buffers only (Ceres parameter/residual arrays, strided channel arrays) and for
  the `libs/IO/Interface.h` types, which are plain OpenCV types without Eigen support by design.
- CUDA host code builds the kernels' Eigen types the same way:
  `CUDA::Camera(Matrix3x3f(K), Matrix3x3f(R), Point3f(C), width, height)`.

### Camera Models on the GPU — permanent rule
The camera models are `libs/Math/Camera/CameraModels.h` (`Pinhole<T>`, `Spherical<T>`, `HOST_DEVICE`). GPU code
uses them directly: `CUDA::Camera` (`libs/MVS/CUDA/Camera.h`) stores only the model-neutral intrinsics
`fx, fy, cx, cy` (plus pose and size) and the kernel builds the model it knows with
`camera.Model<PinholeModel>()` / `Model<SphericalModel>()`. Do not add camera classes or pinhole helpers
(`K()`, `TransformPointI2C`, ...) that duplicate the models; the Metal shader mirrors the same models in its
one hand-mirror block (`AsPinhole`/`AsSpherical`), covered by `MetalModelMathTest`.

`SEACAVE::PairIdx` (in `libs/Common/Types.h`) packs two `uint32_t` indices into a single `uint64_t` via a union. Use it — never hand-rolled `(uint64_t(a) << 32) | b` bit-packing — whenever you need a composite key from two 32-bit indices. Common cases: `(imageID, featureID)` for per-observation lookups, `(platformID, cameraID)`, or image-pair buckets. Two forms:
- `PairIdx(a, b)` — raw constructor; stores the two fields in order, no reordering. Use this when `a` and `b` have *different meaning* (e.g. image vs feature). Works as an `unordered_map` key out-of-the-box since `std::hash<PairIdx>` is already specialized in `Types.inl`.
- `MakePairIdx(a, b)` — asserts `a != b` and swaps so the smaller index comes first. Use this only for *symmetric* pairs where `(a,b)` and `(b,a)` should hash to the same bucket, e.g. image-pair buckets in match graphs.

TD_TIMER_START() and TD_TIMER_GET_FMT() macros are used for performance measurements. TD_TIMER_START() (similarly TD_TIMER_STARTD() paird with DEBUG() prints) starts a timer, and TD_TIMER_GET_FMT() returns a formatted string with the elapsed time since the timer was started.

VERBOSE() macro is used for general logging messages. It works similarly to DEBUG() macro, but is intended for critical information, as it always prints regardless of debug level. DEBUG_EXTRA() and DEBUG_ULTIMATE() macros are used for more verbose logging, with DEBUG_ULTIMATE() being the most verbose.

### Pixel & Image Types
`TPixel<TYPE>` is a 3-channel color type with BGR memory layout (matching OpenCV). Access channels by name (`p.r`, `p.g`, `p.b`) or by index (`p.c[0]=b, c[1]=g, c[2]=r`). Common typedefs: `Pixel8U` (`TPixel<uint8_t>`), `Pixel32F` (`TPixel<float>`).

`TImage<TYPE>` wraps `cv::Mat_<TYPE>`. Common typedefs: `Image8U3` (`TImage<Pixel8U>`), `Image32F3` (`TImage<Pixel32F>`), `Image8U`, `Image32F`, `Image16U`.

**Critical**: `Point3f` (`TPoint3<float>`) has `{x, y, z}` fields mapping to memory positions `[0, 1, 2]`, while `Pixel32F` stores `{b, g, r}` at positions `[0, 1, 2]`. When `Image32F3` stores `Pixel32F` but is accessed via `Point3f&`, field `.x` reads `b`, not `r`. Always use `Pixel32F` with named fields (`.r`, `.g`, `.b`) for pixel operations, not `Point3f`.

**Pixel conversions**:
- Use `Pixel32F::cast<uint8_t>()` for float→uint8 conversion (proper channel mapping with clamping)
- Use `Pixel32F(Pixel8U::RED)` to construct from named constants (channel-correct)
- Named constants: `Pixel8U::RED`, `BLACK`, `WHITE`, `GREEN`, `BLUE`, `CYAN`, `GRAY` (uint8 range 0-255); `Pixel32F::RED` etc. use float range [0,1]

**Image sampling** — use `TImage` built-in samplers instead of manual bilinear interpolation:
```cpp
typedef Sampler::Linear<float> LinearSampler;
static const LinearSampler linearSampler;
// bilinear sample returning Pixel32F from an Image8U3
Pixel32F color = img.sample<LinearSampler, Pixel32F>(linearSampler, pt);
```

**Bounds checking** — use `TImage::isInsideWithBorder` instead of manual coordinate checks:
```cpp
// check that bilinear sampling (border=1) won't read out of bounds
if (img.isInsideWithBorder<float, 1>(pt))
    color = img.sample<LinearSampler, Pixel32F>(linearSampler, pt);
```

**Image I/O** — use `TImage::Load`/`TImage::Save` instead of `cv::imread`/`cv::imwrite`:
```cpp
Image8U4 image;
image.Load(fileName);  // loads with correct channel/depth conversion
image.Save(fileName);  // saves via OpenCV with correct format
```

### Mesh Texture Coordinates — permanent rule
- `Mesh::faceTexcoords` always holds **3 coordinates per face** (face-vertex order) in all library code; `faceTexindices` holds one texture index per face (or is empty: texture 0, read it through `GetFaceTextureIndex()`). Every loader produces this layout.
- The per-vertex layout (`HasTextureCoordinatesPerVertex()`) exists only for rendering (`ConvertTexturePerVertex()`, used by the Viewer) and inside exporters whose format needs it. Internal code never handles per-vertex UVs: do not add branches or fallbacks for them, and dismiss review comments asking for them.

### Headless Debug Mode (`_HEADLESS_DEBUG`) — permanent rule
- **Every Debug build that an agent runs or tests must define `_HEADLESS_DEBUG`.** Without it a failed `ASSERT` goes to `_CrtDbgReport`: a modal "Microsoft Visual C++ Runtime Library" dialog when a console is attached (the process looks hung, the user has to click it away), or a silent `abort()` (exit code 3, nothing in the `.log`) when stdout is redirected — either way the assertion text is lost. With it the assertion prints `[ASSERT] file:line: expression` to **stderr** and execution continues, so capture stderr (`2> err.txt`) when running Debug binaries.
- Build flag: `cmake -DOpenMVS_HEADLESS_DEBUG=ON` — controlled by the `OpenMVS_HEADLESS_DEBUG` OPTION in the top-level CMakeLists.txt. It lands in `ConfigLocal.h` for every configuration of that build tree (and stops the apps redirecting cout/cerr), so in a tree that also hosts benchmark RelWithDebInfo binaries define it for the Debug configuration only: append `/D_HEADLESS_DEBUG` to `CMAKE_CXX_FLAGS_DEBUG` and `-D_HEADLESS_DEBUG` (inside `-Xcompiler`) to `CMAKE_CUDA_FLAGS_DEBUG` in that tree's CMake cache and re-run `cmake`.
- Gating: the `build/Templates/ConfigLocal.h.in` template expands `#cmakedefine _HEADLESS_DEBUG` when the CMake variable is ON
- Effect: prints `[ASSERT]` to stderr and continues (no modal dialogs, no `_CrtDbgBreak()`); `LogConsole::Open()` short-circuits to leave stdout/stderr on inherited terminal
- Implementation: the `#ifdef _HEADLESS_DEBUG` block in `libs/Common/Config.h` redefines the `PRINT_ASSERT_MSG` macro and defines `_ASSERT_BREAK()` empty; the `_HEADLESS_DEBUG` branch of the `_MSC_VER` `ASSERT` definitions in `Config.h` skips the `_CrtDbgReport()` modal; `LogConsole::Open()` and `LogConsole::Close()` in `libs/Common/Log.cpp` short-circuit the redirection
- Use case: CI/test runners capture all invariant failures in one pass without blocking on popups
- Production builds (flag OFF): zero code change — byte-identical to baseline

### Design Documents (`docs/design/`) — permanent rule
- **Each file describes the current design of a method as it exists in the code right now:** purpose and scope, the algorithm as implemented (with file/function references), parameters and defaults, invariants, the validation behind the shipped defaults (one table, current numbers only), rejected alternatives as one-liners, open items.
- **No change logs, no dated sections, no commit references, no history of how the module got here;** git keeps the history. When the code changes, rewrite the affected section to describe the new state instead of appending an entry.

### Configuration
- Build-time config in `ConfigLocal.h` (generated) included in every code file
- Runtime options via boost::program_options pattern
- Feature flags like `OpenMVS_USE_CUDA`, `OpenMVS_USE_CERES`, `OpenMVS_HEADLESS_DEBUG`
- Each library uses a precompiled header (`Common.h`) for common includes, like Eigen, OpenCV, etc.

## Viewer Application Specifics

### Key Classes
- `Scene`: Main data container (MVS::Scene + rendering state)
- `Window`: GLFW window management + input handling
- `Renderer`: OpenGL rendering (points, meshes, cameras)
- `Camera`: View/projection matrices + navigation
- `UI`: ImGui interface components

### Rendering Pipeline
```cpp
window.Run(scene) →
  Render(scene) →
    renderer->RenderPointCloud/RenderMesh →
      OpenGL draw calls
```

### Event System
- GLFW events → Window callbacks → Control system updates
- Render-only-on-change optimization uses `glfwWaitEventsTimeout()`
- `Window::RequestRedraw()` triggers frame updates

## Integration Points

### File Formats
- `.mvs`: Native binary format (boost serialization)
- `.ply`: Point clouds and meshes (ASCII/binary)
- `.obj`: Mesh export with MTL materials
- Interface apps handle external formats (COLMAP, etc.)

### External Dependencies
- **Eigen3**: Linear algebra (matrices, vectors)
- **OpenCV**: Image processing and I/O
- **CGAL**: Computational geometry
- **halfmesh**: Half-edge mesh processing (see `libs/MVS/MeshHalfMesh.cpp`)
- **Boost**: Serialization, program options, containers
- **CUDA**: GPU acceleration (optional)
- **GLFW/OpenGL**: Viewer rendering

### Cross-Component Communication
- `SFM::Scene` is used for sparse reconstruction and camera pose management
- `MVS::Scene` is the central data exchange format for dense reconstruction
- Applications typically: load scene → process → save scene
- Viewer loads and visualizes any stage of the pipeline

## Pipeline Overview

The typical photogrammetry workflow:
1. **SFM Stage**: Import and cameras → Feature extraction → Pair selection and matching (SIFT or dense matcher) → Pair verification, focals and lenses → Pair weighting, triplet scoring and contradiction cut → Clustering into blocks → Star initialization and incremental resection per block → Merge of the blocks → Final bundle adjustment and resection of leftover images (stage-by-stage reference: `docs/design/SfMPipeline.md`)
2. **MVS Stage**: Dense point cloud generation → Mesh reconstruction → Mesh refinement → Texturing → Viewer visualization

## Testing & Debugging

### Running Tests
```bash
# From make/ directory
ctest                    # Run all tests
./bin/Debug/Tests        # Direct test executable
```

### Common Debugging
- Use `DEBUG()` macros liberally
- Check `ASSERT()` failures for logic errors
- Use `TD_TIMER_START()` for performance timing.
- Viewer: Use F1 for help dialog, check console output
- Memory issues: Build with `_DEBUG` for additional checks

## Code Style & Conventions

- Naming: Functions `CamelCase()`, variables `lowerCamelCase`, type prefixes: `n` (numeric), `f` (float), `b` (bool), `p` (pointer), `_` (private members). Constants/enums UPPERCASE.
- Formatting: K&R brackets, tabs for indentation.
- Patterns: Early returns, range-based loops preferred, STL/cList containers, const correctness.

## Performance Considerations

- Multi-threading via OpenMP (`#pragma omp parallel`) for simple parallelism and `BS::light_thread_pool` for task-based parallelism.
- CUDA kernels for GPU acceleration (when enabled)
- Memory-mapped files for large datasets
- Spatial data structures (octrees) for efficient queries
- Viewer optimizations: frustum culling, render-only-on-change mode

## Available Tasks

The task files in `.github/instructions/` define step-by-step
workflows. Read and follow the relevant one when the context matches a defined workflow.

# Use the analyze-codebase agent to document this codebase using the full orchestrated analysis
claude --agent analyze-codebase
# Or run individual agents directly
claude --agent catalog-features
claude --agent suggest-improvements
