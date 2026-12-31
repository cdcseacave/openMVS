# Find required packages
find_exported_dependency(CGAL REQUIRED)
if(CGAL_FOUND)
	include_directories(${CGAL_INCLUDE_DIRS})
	add_definitions(${CGAL_DEFINITIONS})
	link_directories(${CGAL_LIBRARY_DIRS})
endif()
find_exported_dependency(halfmesh CONFIG REQUIRED)
# PointCloud.cpp includes <tiny_gltf.h> directly (halfmesh owns the only
# TINYGLTF_IMPLEMENTATION in the build, this side is declarations only), and
# vcpkg's tinygltf ships no CMake config, so locate the header by name.
FIND_PATH(TINYGLTF_INCLUDE_DIR NAMES "tiny_gltf.h" REQUIRED)

# link Ceres through its config target, which carries the compile definitions recent
# Ceres and glog need
set(CERES_LIBS "")
if(OpenMVS_USE_CERES)
	find_exported_dependency(Ceres CONFIG REQUIRED)
	set(CERES_LIBS Ceres::ceres)
endif()

# List sources files
FILE(GLOB LIBRARY_FILES_C "*.cpp")
FILE(GLOB LIBRARY_FILES_H "*.h" "*.inl")
if(_USE_CUDA)
	FILE(GLOB LIBRARY_FILES_CUDA "*.cu")
	LIST(APPEND LIBRARY_FILES_C ${LIBRARY_FILES_CUDA})
	FILE(GLOB CUDA_LIBRARY_FILES_C "CUDA/*.cpp")
	FILE(GLOB CUDA_LIBRARY_FILES_H "CUDA/*.h" "CUDA/*.inl")
	FILE(GLOB CUDA_LIBRARY_FILES_CUDA "CUDA/*.cu")
	LIST(APPEND CUDA_LIBRARY_FILES_C ${CUDA_LIBRARY_FILES_CUDA})
	SOURCE_GROUP("CUDA" FILES ${CUDA_LIBRARY_FILES_C} ${CUDA_LIBRARY_FILES_H})
	if(_USE_HIP)
		# the same kernels, compiled by hipcc
		SET_SOURCE_FILES_PROPERTIES(${LIBRARY_FILES_CUDA} ${CUDA_LIBRARY_FILES_CUDA} PROPERTIES LANGUAGE HIP)
	endif()
endif()

GET_FILENAME_COMPONENT(PATH_PythonWrapper_cpp ${CMAKE_CURRENT_SOURCE_DIR}/PythonWrapper.cpp ABSOLUTE)
LIST(REMOVE_ITEM LIBRARY_FILES_C "${PATH_PythonWrapper_cpp}")

# Metal backend: the Objective-C++ source is not matched by the *.cpp glob.
# The MSL kernels (PatchMatchMetal.metal, ConfidenceMetal.metal) are the single
# source of truth; embed them as strings (compiled at runtime into one library via
# newLibraryWithSource) by generating PatchMatchMetal_msl.h into the build dir at
# configure time.
set(_METAL_SHADERS PatchMatchMetal ConfidenceMetal)
if(_USE_METAL)
	set(_METAL_MSL_HEADER "// AUTO-GENERATED at configure time from ${_METAL_SHADERS} (.metal) -- do not edit.\n#pragma once\n")
	set(_METAL_LIBRARY_SRC "")
	foreach(_SHADER ${_METAL_SHADERS})
		# an edit of the kernels re-runs the configure step that embeds them
		set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/${_SHADER}.metal")
		file(READ "${CMAKE_CURRENT_SOURCE_DIR}/${_SHADER}.metal" _MSL_SRC)
		string(APPEND _METAL_MSL_HEADER "static const char* k${_SHADER}MSL = R\"METALSRC(\n${_MSL_SRC})METALSRC\";\n")
		string(APPEND _METAL_LIBRARY_SRC "#line 1 \"${CMAKE_CURRENT_SOURCE_DIR}/${_SHADER}.metal\"\n${_MSL_SRC}\n")
	endforeach()
	file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/PatchMatchMetal_msl.h" "${_METAL_MSL_HEADER}")
	# the one library the runtime compiles: the shader sources joined in this order (PatchMatchMetal.mm),
	# ConfidenceMetal.metal using the camera models of PatchMatchMetal.metal; the line directives keep
	# the offline compiler's messages on the source files
	file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/MetalLibrary.metal" "${_METAL_LIBRARY_SRC}")
	LIST(APPEND LIBRARY_FILES_C "${CMAKE_CURRENT_SOURCE_DIR}/PatchMatchMetal.mm")
endif()

# OpenCL backend: embed the kernels (CameraModelsCL.cl, PatchMatchCL.cl, ConfidenceCL.cl)
# as byte arrays in <name>_cl.h at configure time, compiled at runtime by the OpenCL driver.
if(_USE_OPENCL)
	foreach(_CL_NAME CameraModelsCL PatchMatchCL ConfidenceCL)
		set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/${_CL_NAME}.cl")
		file(READ "${CMAKE_CURRENT_SOURCE_DIR}/${_CL_NAME}.cl" _CL_HEX HEX)
		string(REGEX REPLACE "([0-9a-f][0-9a-f])" "0x\\1," _CL_BYTES "${_CL_HEX}")
		# Written only when changed so a reconfigure does not rebuild PatchMatchCL.cpp.
		file(CONFIGURE OUTPUT "${CMAKE_CURRENT_BINARY_DIR}/${_CL_NAME}_cl.h" @ONLY CONTENT
			"// AUTO-GENERATED at configure time from @_CL_NAME@.cl -- do not edit.\n#pragma once\nstatic const char k@_CL_NAME@[] = {@_CL_BYTES@0x00};\n")
	endforeach()
endif()

cxx_library_with_type(MVS "Libs" "" "${cxx_default}"
	${LIBRARY_FILES_C} ${LIBRARY_FILES_H}
	${CUDA_LIBRARY_FILES_C} ${CUDA_LIBRARY_FILES_H}
)
# halfmesh's InteropOpenMVS.h includes <MVS/Mesh.h>, so libs/ has to be on the
# include path; TINYGLTF_INCLUDE_DIR is asked for above rather than relying on
# halfmesh's exported include directory happening to be the same vcpkg prefix
TARGET_INCLUDE_DIRECTORIES(MVS PRIVATE "${PROJECT_SOURCE_DIR}/libs" "${TINYGLTF_INCLUDE_DIR}")

# Metal backend: compile the .mm as Objective-C++ with ARC and skip the C++ PCH.
# The Metal/Foundation frameworks are linked centrally via OpenMVS_EXTRA_LIBS
# (root CMakeLists) and propagate here transitively through Common.
if(_USE_METAL)
	set_source_files_properties("${CMAKE_CURRENT_SOURCE_DIR}/PatchMatchMetal.mm" PROPERTIES
		SKIP_PRECOMPILE_HEADERS ON
		COMPILE_OPTIONS "-fobjc-arc")
	TARGET_INCLUDE_DIRECTORIES(MVS PRIVATE "${CMAKE_CURRENT_BINARY_DIR}") # generated PatchMatchMetal_msl.h
	# the kernels are compiled from source at runtime, which a machine without a Metal device never
	# does: compile them with the offline Metal compiler too when the toolchain has a working one
	set(_METAL_PROBE "${CMAKE_CURRENT_BINARY_DIR}/MetalProbe.metal")
	file(WRITE "${_METAL_PROBE}" "kernel void Probe(device float* x [[buffer(0)]]) { x[0] = 0; }\n")
	execute_process(COMMAND xcrun -sdk macosx metal -c "${_METAL_PROBE}" -o "${CMAKE_CURRENT_BINARY_DIR}/MetalProbe.air"
		RESULT_VARIABLE _METAL_PROBE_RESULT OUTPUT_QUIET ERROR_QUIET)
	if(_METAL_PROBE_RESULT EQUAL 0)
		add_custom_command(OUTPUT "${CMAKE_CURRENT_BINARY_DIR}/MetalLibrary.air"
			COMMAND xcrun -sdk macosx metal -c "${CMAKE_CURRENT_BINARY_DIR}/MetalLibrary.metal" -o "${CMAKE_CURRENT_BINARY_DIR}/MetalLibrary.air"
			DEPENDS "${CMAKE_CURRENT_BINARY_DIR}/MetalLibrary.metal"
			COMMENT "Compiling the Metal kernels with the offline Metal compiler")
		add_custom_target(PatchMatchMetalCheck DEPENDS "${CMAKE_CURRENT_BINARY_DIR}/MetalLibrary.air")
		add_dependencies(MVS PatchMatchMetalCheck)
	else()
		MESSAGE(STATUS "No offline Metal compiler: the Metal kernels are compiled at runtime only")
	endif()
endif()

if(_USE_OPENCL)
	TARGET_INCLUDE_DIRECTORIES(MVS PRIVATE "${CMAKE_CURRENT_BINARY_DIR}") # generated *_cl.h
endif()

# Manually set Common.h as the precompiled header
IF(CMAKE_VERSION VERSION_GREATER_EQUAL 3.16.0)
	TARGET_PRECOMPILE_HEADERS(MVS PRIVATE "Common.h")
endif()

# Link its dependencies
TARGET_LINK_LIBRARIES(MVS PUBLIC Common Math IO CGAL::CGAL halfmesh::halfmesh ${CERES_LIBS})
find_package(TBB QUIET COMPONENTS tbb tbbmalloc)
if(TARGET TBB::tbb AND TARGET TBB::tbbmalloc)
	TARGET_LINK_LIBRARIES(MVS PRIVATE TBB::tbb TBB::tbbmalloc)
	TARGET_COMPILE_DEFINITIONS(MVS PRIVATE CGAL_LINKED_WITH_TBB)
	MESSAGE(STATUS "Found TBB: enabling parallel CGAL Delaunay triangulation")
endif()

if(_USE_BOOST_PYTHON)
	# Create the Python wrapper
	cxx_library_with_type(pyOpenMVS "Libs" "SHARED" "${cxx_default}"
		${PATH_PythonWrapper_cpp}
	)
	# Link its dependencies; CUDA_ARCHITECTURES intentionally not set here so
	# pyOpenMVS inherits the global CMAKE_CUDA_ARCHITECTURES (defaulted to
	# "native" by the root CMakeLists when undefined) and respects any
	# -DCMAKE_CUDA_ARCHITECTURES=... the user or toolchain provides.
	TARGET_LINK_LIBRARIES(pyOpenMVS PRIVATE MVS ${OpenMVS_PYTHON_LIBS})
	# Output as a Python extension module: no "lib" prefix, ".pyd" suffix on
	# Windows so the standard `import pyOpenMVS` machinery loads it directly.
	SET_TARGET_PROPERTIES(pyOpenMVS PROPERTIES PREFIX "")
	IF(WIN32)
		SET_TARGET_PROPERTIES(pyOpenMVS PROPERTIES SUFFIX ".pyd")
	ENDIF()
	# Install pyOpenMVS.pyd alongside the openmvs/__init__.py loader so users
	# get a self-contained package: import openmvs (which adds CUDA + co-located
	# DLL search paths, then re-exports pyOpenMVS).
	INSTALL(TARGETS pyOpenMVS DESTINATION "${PYTHON_INSTALL_PATH}/openmvs")
	INSTALL(FILES ${CMAKE_SOURCE_DIR}/build/python/__init__.py
		DESTINATION "${PYTHON_INSTALL_PATH}/openmvs")
endif()

# Install
SET_TARGET_PROPERTIES(MVS PROPERTIES
	PUBLIC_HEADER "${LIBRARY_FILES_H}")
INSTALL(TARGETS MVS
	EXPORT OpenMVSTargets
	LIBRARY DESTINATION "${INSTALL_LIB_DIR}"
	ARCHIVE DESTINATION "${INSTALL_LIB_DIR}"
	RUNTIME DESTINATION "${INSTALL_BIN_DIR}"
	PUBLIC_HEADER DESTINATION "${INSTALL_INCLUDE_DIR}/MVS")
if(_USE_CUDA)
	INSTALL(FILES ${CUDA_LIBRARY_FILES_H} DESTINATION "${INSTALL_INCLUDE_DIR}/MVS/CUDA")
endif()
