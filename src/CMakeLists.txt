cmake_minimum_required(VERSION 3.30)
message("CMake version: ${CMAKE_MAJOR_VERSION}.${CMAKE_MINOR_VERSION}")

include(${CMAKE_CURRENT_LIST_DIR}/cmake/ConditionalOption.cmake)

include(CMakeDependentOption)

# ==============================================================================
# AliceVision version
# ==============================================================================
file(STRINGS "aliceVision/version.hpp" _ALICEVISION_VERSION_HPP_CONTENTS REGEX "#define ALICEVISION_VERSION_")
foreach (v MAJOR MINOR REVISION)
    if ("${_ALICEVISION_VERSION_HPP_CONTENTS}" MATCHES "#define ALICEVISION_VERSION_${v} ([0-9]+)")
        set(ALICEVISION_VERSION_${v} "${CMAKE_MATCH_1}")
    else()
        message(FATAL_ERROR "Failed to retrieve the AliceVision version the source code. Missing ALICEVISION_VERSION_${v}.")
    endif()
endforeach()
set(ALICEVISION_VERSION ${ALICEVISION_VERSION_MAJOR}.${ALICEVISION_VERSION_MINOR}.${ALICEVISION_VERSION_REVISION})

project(aliceVisionSrc LANGUAGES C CXX VERSION ${ALICEVISION_VERSION})

# Guard against in-source builds
if (${CMAKE_SOURCE_DIR} STREQUAL ${CMAKE_BINARY_DIR})
    message(FATAL_ERROR "In-source builds not allowed.")
endif()

if (NOT ALICEVISION_ROOT)
    message(FATAL_ERROR "Should build from the CMakeLists.txt in the root folder.")
endif()

# Trilean option
function(trilean_option NAME DESCRIPTION DEFAULT_VALUE)
    set(${NAME} ${DEFAULT_VALUE} CACHE STRING ${DESCRIPTION})
    set(TRILEAN_VALUES "AUTO;ON;OFF")

    set_property(CACHE ${NAME} PROPERTY STRINGS "${TRILEAN_VALUES}")
    if ("${${NAME}}" IN_LIST TRILEAN_VALUES)
        message(STATUS "** ${NAME}: '${${NAME}}'")
    else()
        message(FATAL_ERROR "A trilean option only accept the values: '${TRILEAN_VALUES}'")
    endif()
endfunction()

# C++20
set(CMAKE_CXX_STANDARD 20 CACHE STRING "The C++ standard used by the project")
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CUDA_STANDARD ${CMAKE_CXX_STANDARD} CACHE STRING "The C++ standard used to compile cuda code in the project")
set(CMAKE_CUDA_STANDARD_REQUIRED ON)
# No C++20 modules are used: disable the scan, whose flags (-fmodules-ts...) prevent ccache/sccache from caching
set(CMAKE_CXX_SCAN_FOR_MODULES OFF)

# ==============================================================================
# AliceVision build options
# ==============================================================================
option(ALICEVISION_BUILD_SFM "Build AliceVision SfM part" ON)
option(ALICEVISION_BUILD_MVS "Build AliceVision MVS part" ON)
option(ALICEVISION_BUILD_HDR "Build AliceVision HDR part" ON)
option(ALICEVISION_BUILD_PHOTOMETRICSTEREO "Build AliceVision Photometric Stereo part" ON)
option(ALICEVISION_BUILD_PANORAMA "Build AliceVision panorama part" ON)
option(ALICEVISION_BUILD_SOFTWARE "Build AliceVision command line tools." ON)
option(ALICEVISION_BUILD_COVERAGE "Enable code coverage generation (gcc only)" OFF)
option(ALICEVISION_BUILD_SWIG_BINDING "Build the Python binding with SWIG." OFF)
trilean_option(ALICEVISION_BUILD_LIDAR "Build AliceVision LIDAR part" AUTO)
trilean_option(ALICEVISION_BUILD_DOC "Build AliceVision documentation" AUTO)

trilean_option(ALICEVISION_USE_OPENMP "Enable OpenMP parallelization" ON)
trilean_option(ALICEVISION_USE_CCTAG "Enable CCTAG markers" AUTO)
trilean_option(ALICEVISION_USE_APRILTAG "Enable AprilTag markers" AUTO)
trilean_option(ALICEVISION_USE_POPSIFT "Enable GPU SIFT implementation" AUTO)
trilean_option(ALICEVISION_USE_ALEMBIC "Enable Alembic I/O" AUTO)
trilean_option(ALICEVISION_USE_EMBREE "Enable Embree ray tracing" AUTO)
trilean_option(ALICEVISION_USE_UNCERTAINTYTE "Enable Uncertainty computation" AUTO)
trilean_option(ALICEVISION_USE_ONNX "Enable ONNX Runtime" ON)
option(ALICEVISION_USE_ONNX_GPU "Use CUDA with ONNX Runtime" ON)
if(APPLE)
    trilean_option(ALICEVISION_USE_CUDA "Enable CUDA" OFF)
else()
    trilean_option(ALICEVISION_USE_CUDA "Enable CUDA" ON)
endif()
trilean_option(ALICEVISION_USE_SYCL "Enable SYCL" AUTO)
option(ALICEVISION_DEPTHMAP_BACKEND "Compile DepthMap component with support for CUDA or SYCL or both" AUTO)
trilean_option(ALICEVISION_USE_OPENCV "Enable use of OpenCV algorithms" OFF)
trilean_option(ALICEVISION_USE_OPENCV_CONTRIB "Enable use of OpenCV algorithms from extra modules" AUTO)
trilean_option(ALICEVISION_USE_USD "Enable USD" AUTO)
option(ALICEVISION_USE_OCVSIFT "Add or not OpenCV SIFT in available features" OFF)
mark_as_advanced(FORCE ALICEVISION_USE_OCVSIFT)

option(ALICEVISION_USE_MESHSDFILTER "Use MeshSDFilter library (enable MeshDenoising and MeshDecimate)" ON)

# Apple users *could* technically still want SuiteSparse, so let them overwrite that
# Non-Apple users can never use Accelerate.framework, hard-disable and hide it for them
av_conditional_option(ALICEVISION_REQUIRE_CERES_WITH_SUITESPARSE "Require Ceres with SuiteSparse (ensure best performance)" IF "NOT APPLE" THEN ON ELSE OFF)
cmake_dependent_option(ALICEVISION_REQUIRE_CERES_WITH_ACCELERATESPARSE "Require Ceres with Accelerate.framework (ensure best performance)" ON "APPLE" OFF)

option(ALICEVISION_USE_RPATH "Add RPATH on software with relative paths to libraries" ON)
option(ALICEVISION_REMOVE_ABSOLUTE "Remove absolute paths in dependencies" OFF)
option(ALICEVISION_BUILD_TESTS "Build AliceVision tests" OFF)

option(BUILD_SHARED_LIBS "Build shared libraries" ON)


# Default build is in Release mode
if (NOT CMAKE_BUILD_TYPE AND NOT MSVC)
    set(CMAKE_BUILD_TYPE "Release")
endif()

if (NOT ALICEVISION_BUILD_SFM)
    SET(ALICEVISION_BUILD_MVS OFF)
    SET(ALICEVISION_BUILD_HDR OFF)
    SET(ALICEVISION_BUILD_PHOTOMETRICSTEREO OFF)
    SET(ALICEVISION_BUILD_PANORAMA OFF)
    SET(ALICEVISION_BUILD_LIDAR OFF)
endif()

# ==============================================================================
# Enable cmake UNIT TEST framework
# ==============================================================================
if (ALICEVISION_BUILD_TESTS AND NOT CMAKE_TESTING_ENABLED)
    enable_testing()
endif()

# ==============================================================================
# GNUInstallDirs CMake module
# - Define GNU standard installation directories
# - Provides install directory variables as defined by the GNU Coding Standards.
# ==============================================================================
include(GNUInstallDirs)

if (CMAKE_BUILD_TYPE MATCHES Release)
    message(STATUS "Force CMAKE_INSTALL_DO_STRIP in Release")
    set(CMAKE_INSTALL_DO_STRIP TRUE)
endif()

if (ALICEVISION_USE_RPATH)
    if (APPLE)
        set(CMAKE_MACOSX_RPATH 1)
        set(CMAKE_INSTALL_RPATH
            "@loader_path/../${CMAKE_INSTALL_LIBDIR}"
            "@loader_path"
            "@loader_path/.." # For SWIG .so files, which do not get fixed up
            "@loader_path/../lib"
            "@loader_path/../Libraries"
            "@loader_path/../Frameworks"
            "@executable_path/../${CMAKE_INSTALL_LIBDIR}"
            "@executable_path/../lib"
            "@executable_path/../Libraries"
            "@executable_path/../Frameworks"
        )
    elseif (UNIX)
        set(CMAKE_INSTALL_RPATH "\\$ORIGIN/../${CMAKE_INSTALL_LIBDIR};\\$ORIGIN")
    endif()
endif()


# Set build path
if(APPLE)
    set(EXECUTABLE_OUTPUT_PATH "${ALICEVISION_ROOT}/${CMAKE_SYSTEM_NAME}-${CMAKE_OSX_ARCHITECTURES}")
    set(LIBRARY_OUTPUT_PATH "${ALICEVISION_ROOT}/${CMAKE_SYSTEM_NAME}-${CMAKE_OSX_ARCHITECTURES}")
else()
    set(EXECUTABLE_OUTPUT_PATH "${ALICEVISION_ROOT}/${CMAKE_SYSTEM_NAME}-${CMAKE_SYSTEM_PROCESSOR}")
    set(LIBRARY_OUTPUT_PATH "${ALICEVISION_ROOT}/${CMAKE_SYSTEM_NAME}-${CMAKE_SYSTEM_PROCESSOR}")
endif()

# Windows specific defines
if (WIN32)
    add_definitions(-DNOMINMAX)
    add_definitions(-D_USE_MATH_DEFINES)
    if (MSVC)
        # MSVC library version
        cmake_policy(SET CMP0091 NEW)   # Manually choose msvcrt version
        if(BUILD_SHARED_LIBS)
            set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>DLL")
        else()
            set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")
        endif()
        add_compile_options($<$<COMPILE_LANGUAGE:C,CXX>:/bigobj>)
        add_compile_options($<$<COMPILE_LANGUAGE:C,CXX>:/MP>)
        add_compile_options($<$<COMPILE_LANGUAGE:C,CXX>:/GR>)   # See policy CMP0117: Enable RTTI on MSVC
    endif()
endif()

# Avoids deprecation warning caused by internals of json_parser. This is properly fixed in
# Boost 1.76.0: https://github.com/boostorg/property_tree/commit/d1c8825a45a0717e1ad79583d3283b0e5e32831e
add_definitions(-DBOOST_BIND_GLOBAL_PLACEHOLDERS=1)

# Folders
set_property(GLOBAL PROPERTY USE_FOLDERS ON)
set_property(GLOBAL PROPERTY PREDEFINED_TARGETS_FOLDER "_CMakePredefinedTargets")

set(CMAKE_MODULE_PATH ${CMAKE_MODULE_PATH} ${CMAKE_CURRENT_SOURCE_DIR}/cmake)

if (BUILD_SHARED_LIBS)
    if (WIN32)
        # Export all symbols from the dynamic libraries by default (avoid dllexport markup)
        set(CMAKE_WINDOWS_EXPORT_ALL_SYMBOLS ON)
    endif()
endif()

# ==============================================================================
# MACRO utility
# ==============================================================================
macro(add_target_properties _target _name)
    set(_properties)
    foreach (_prop ${ARGN})
        set(_properties "${_properties} ${_prop}")
    endforeach(_prop)
    get_target_property(_old_properties ${_target} ${_name})
    if (NOT _old_properties)
        # in case it's NOTFOUND
        set(_old_properties)
    endif(NOT _old_properties)
    set_target_properties(${_target} PROPERTIES ${_name} "${_old_properties} ${_properties}")
endmacro(add_target_properties)

# ==============================================================================
# Additional cmake find modules
# ==============================================================================
set(CMAKE_MODULE_PATH
    ${CMAKE_MODULE_PATH} ${CMAKE_CURRENT_SOURCE_DIR}/cmake)
include(OFA/OptimizeForArchitecture)
OptimizeForArchitecture()
set(ALICEVISION_HAVE_SSE 0 CACHE BOOL "SSE2 is available" FORCE)
if (USE_SSE2 OR TARGET_ARCHITECTURE STREQUAL "native")
    if (MSVC)
        if (NOT ${CMAKE_CL_64})
            add_definitions(/arch:SSE2)
        else()
            # MSVC x64: SSE2 is always the baseline but __SSE2__ is not implicitly defined.
            add_compile_options($<$<COMPILE_LANGUAGE:C,CXX>:/D__SSE2__>)
        endif()
    endif()
    set(ALICEVISION_HAVE_SSE 1 CACHE BOOL "SSE2 is available" FORCE)
endif()
set(ALICEVISION_HAVE_AVX 0 CACHE BOOL "AVX is available" FORCE)
if(USE_AVX OR TARGET_ARCHITECTURE STREQUAL "native")
    if (MSVC AND NOT ${CMAKE_CL_64})
        add_definitions(/arch:AVX)
    endif()
    set(ALICEVISION_HAVE_AVX 1 CACHE BOOL "AVX is available" FORCE)
endif()

if (UNIX)
    if (ALICEVISION_BUILD_COVERAGE)
        set(CMAKE_C_FLAGS_RELEASE "-O1")
        set(CMAKE_CXX_FLAGS_RELEASE "-O1")
    else ()
        set(CMAKE_C_FLAGS_RELEASE "-O3")
        set(CMAKE_CXX_FLAGS_RELEASE "-O3")
    endif()
endif()

if (CMAKE_COMPILER_IS_GNUCXX)
    include(AddCompilerFlag)

    # This flag is useful as not returning from a non-void function is an error with MSVC
    AddCompilerFlag("-Werror=return-type")
    AddCompilerFlag("-Werror=switch")
    AddCompilerFlag("-Werror=return-local-addr")
endif()

# Eigen requires overaligned buffers for maximum efficiency (e.g. on AVX512 buffers may need to
# be aligned to 64 bytes). AliceVision currently does not support this. Fortunately this is fixed
# in C++17. While we can't upgrade to C++17 just yet, some compilers support overaligned
# allocation feature with a separate flag, so use it if alignment is enabled in Eigen.
# See https://eigen.tuxfamily.org/dox/group__TopicUnalignedArrayAssert.html
if (AV_EIGEN_MEMORY_ALIGNMENT)
    include(AddCompilerFlag)
    if (CMAKE_CXX_COMPILER_ID STREQUAL "GNU" AND CMAKE_CXX_COMPILER_VERSION VERSION_GREATER_EQUAL 7.1)
        AddCompilerFlag("-faligned-new")
    elseif (CMAKE_CXX_COMPILER_ID STREQUAL "Clang" AND CMAKE_CXX_COMPILER_VERSION VERSION_GREATER_EQUAL 6.0)
        AddCompilerFlag("-faligned-new")
    elseif (CMAKE_CXX_COMPILER_ID STREQUAL "AppleClang" AND CMAKE_CXX_COMPILER_VERSION VERSION_GREATER_EQUAL 10.0)
        AddCompilerFlag("-faligned-new")
    elseif (CMAKE_CXX_COMPILER_ID STREQUAL "MSVC" AND CMAKE_CXX_COMPILER_VERSION VERSION_GREATER_EQUAL 19.12)
        AddCompilerFlag("/Zc:alignedNew")
    else()
        message(FATAL_ERROR "AV_EIGEN_MEMORY_ALIGNMENT is only supported starting GCC 7.1, Clang 6.0 and MSVC 2017 15.5")
    endif()
endif()

# ==============================================================================
# Enable code coverage generation (only with GCC)
# ==============================================================================
if (ALICEVISION_BUILD_COVERAGE AND CMAKE_COMPILER_IS_GNUCXX)
    message("ALICEVISION_BUILD_COVERAGE enabled")
    include(CodeCoverage)
    setup_target_for_coverage_gcovr_xml(
        NAME coverage                 
        EXECUTABLE ctest -j 4
    )
endif()

# ==============================================================================
# OpenMP
# ==============================================================================
if (ALICEVISION_USE_OPENMP STREQUAL "OFF")
    set(ALICEVISION_HAVE_OPENMP 0)
else() # ON OR AUTO
    if (MSVC)
        set(OpenMP_RUNTIME_MSVC "llvm")
        # /openmp:llvm links a default library named libomp.lib. The toolset's one imports libomp140.x86_64.dll,
        # which vc_redist does not install and Visual Studio does not allow to redistribute (debug_nonredist):
        # link instead the same runtime built from source (libomp.dll, vcpkg port llvm-openmp), which the bundle ships.
        find_library(ALICEVISION_OPENMP_LIBRARY NAMES libomp
                     DOC "Import library of the LLVM OpenMP runtime (libomp.dll) linked instead of the toolset's libomp140.x86_64.dll"
                     NO_SYSTEM_ENVIRONMENT_PATH NO_CMAKE_SYSTEM_PATH)
    endif()
    find_package(OpenMP COMPONENTS C CXX)

    if (OPENMP_FOUND)
        set(ALICEVISION_HAVE_OPENMP 1)
        message(STATUS "OpenMP found.")
    elseif (ALICEVISION_USE_OPENMP STREQUAL "ON")
        set(ALICEVISION_HAVE_OPENMP 0)
        message(SEND_ERROR "Failed to find OpenMP.")
    else()
        set(ALICEVISION_HAVE_OPENMP 0)
    endif()
endif()

if (ALICEVISION_HAVE_OPENMP AND MSVC)
    if (ALICEVISION_OPENMP_LIBRARY)
        message(STATUS "OpenMP runtime: ${ALICEVISION_OPENMP_LIBRARY}")
        foreach(_lang C CXX)
            set_property(TARGET OpenMP::OpenMP_${_lang} APPEND PROPERTY INTERFACE_LINK_LIBRARIES "${ALICEVISION_OPENMP_LIBRARY}")
        endforeach()
        # For every binary, so that one compiled with /openmp:llvm without linking OpenMP::OpenMP_<lang>
        # fails to link instead of silently using the toolset's runtime
        add_link_options("LINKER:/NODEFAULTLIB:libomp.lib" "LINKER:/NODEFAULTLIB:libompd.lib")
    else()
        message(WARNING "LLVM OpenMP runtime not found (vcpkg port llvm-openmp, or set ALICEVISION_OPENMP_LIBRARY to its libomp.lib): "
                        "linking the toolset's libomp140.x86_64.dll, which cannot be redistributed (the bundle target will fail).")
    endif()
endif()

if (ALICEVISION_HAVE_OPENMP)
    set(ALICEVISION_OPENMP_CXX_TARGETS OpenMP::OpenMP_CXX)
    set(ALICEVISION_OPENMP_C_TARGETS OpenMP::OpenMP_C)
    list(APPEND ALICEVISION_LIBRARY_DEPENDENCIES OpenMP::OpenMP_CXX)
endif()

# ==============================================================================
# Boost
# ==============================================================================
option(BOOST_NO_CXX11 "if Boost is compiled without C++11 support (as it is often the case in OS packages) this must be enabled to avoid symbol conflicts (SCOPED_ENUM)." OFF)
set(ALICEVISION_BOOST_COMPONENTS atomic container date_time graph json log log_setup program_options regex serialization thread timer)
if (ALICEVISION_BUILD_TESTS)
    set(ALICEVISION_BOOST_COMPONENT_UNITTEST unit_test_framework)
endif()
find_package(Boost 1.76.0 QUIET COMPONENTS ${ALICEVISION_BOOST_COMPONENTS} ${ALICEVISION_BOOST_COMPONENT_UNITTEST})

if (Boost_FOUND)
    message(STATUS "Boost ${Boost_LIB_VERSION} found.")
else()
    message(SEND_ERROR "Failed to find Boost.")
    message(SEND_ERROR "${Boost_ERROR_REASON}")
endif()


if (WIN32)
    # Disable BOOST autolink
    add_definitions(-DBOOST_ALL_NO_LIB)

   # To be removed later, a bug to make things work with current vcpkg
   # https://github.com/microsoft/vcpkg/issues/22495
   add_definitions(-DBOOST_USE_WINAPI_VERSION=BOOST_WINAPI_VERSION_WIN10)
endif()

if (BUILD_SHARED_LIBS)
    # Force BOOST to use dynamic libraries (avoid link error with boost program_options)
    # https://lists.boost.org/boost-users/2009/11/54015.php
    add_definitions(-DBOOST_ALL_DYN_LINK)
    add_definitions(-DBOOST_TEST_DYN_LINK)
else()
    set(Boost_USE_STATIC_LIBS ON)
endif()


# ==============================================================================
# OpenEXR >= 2.5
# ==============================================================================
find_package(OpenEXR REQUIRED)
if (TARGET OpenEXR::OpenEXR OR TARGET IlmBase::Half)
    if (OpenEXR_VERSION VERSION_GREATER_EQUAL 2.5)
        message(STATUS "OpenEXR found. (Version ${OpenEXR_VERSION})")
    else()
        message(SEND_ERROR "OpenEXR: Version found is ${OpenEXR_VERSION}, the minimal version required is 2.5.")
    endif()
else()
    message(SEND_ERROR "Failed to find OpenEXR.")
endif()

# ==============================================================================
# OpenImageIO
# ==============================================================================
find_package(OpenImageIO 3.0 REQUIRED)
if (OPENIMAGEIO_FOUND OR OpenImageIO_FOUND)
    message(STATUS "OpenImageIO found.")
else()
    message(SEND_ERROR "Failed to find OpenImageIO.")
endif()

# ==============================================================================
# Expat
# ==============================================================================
find_package(expat CONFIG REQUIRED)
if (EXPAT_FOUND OR expat_FOUND OR TARGET expat::expat)
    message(STATUS "Expat found.")
else()
    message(SEND_ERROR "Failed to find Expat.")
endif()

# ==============================================================================
# Mosek (linear programming interface)
# ==============================================================================
set(ALICEVISION_HAVE_MOSEK 0)

if (ALICEVISION_BUILD_SFM)
    find_package(Mosek)
    if (MOSEK_FOUND)
        find_package(Coin::OsiMsk)
    endif()

    # Install RULES
    install(
        DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/dependencies/
        DESTINATION include/aliceVision_dependencies
        COMPONENT headers
        FILES_MATCHING PATTERN "*.hpp" PATTERN "*.h"
    )
endif()

# ==============================================================================
# Eigen
# ==============================================================================
find_package(Eigen3 REQUIRED)
if (Eigen3_FOUND OR EIGEN3_FOUND)
    # message(STATUS "EIGEN_INCLUDE_DIR: ${EIGEN_INCLUDE_DIR}")
    if (AV_EIGEN_MEMORY_ALIGNMENT)
        set(AV_EIGEN_DEFINITIONS -DALICEVISION_EIGEN_REQUIRE_ALIGNMENT=1)
    else()
        set(AV_EIGEN_DEFINITIONS -DEIGEN_MAX_ALIGN_BYTES=0 -DEIGEN_MAX_STATIC_ALIGN_BYTES=0)
    endif()
else()
    message(FATAL_ERROR " EIGEN NOT FOUND. EIGEN_INCLUDE_DIR: ${EIGEN_INCLUDE_DIR}")
endif()

# ==============================================================================
# onnxruntime
# ==============================================================================
set(ALICEVISION_HAVE_ONNX 0)
set(ALICEVISION_HAVE_ONNX_GPU 1)

if (NOT ALICEVISION_USE_ONNX STREQUAL "OFF")
    find_package(ONNXRuntime)

    if (TARGET ONNXRuntime::ONNXRuntime)
        set(ALICEVISION_HAVE_ONNX 1)
        message(STATUS "ONNXRuntime FOUND: ${ONNXRuntime_LIBRARY}")
        if (WIN32)
            # Windows also ships an onnxruntime.dll in System32, where the bundle's dependency scan looks
            # first (and skips it as a system library): give the bundle target our DLL explicitly.
            get_filename_component(_onnxLibDir "${ONNXRuntime_LIBRARY}" DIRECTORY)
            find_file(ONNXRuntime_DLL onnxruntime.dll
                      HINTS "${_onnxLibDir}/../bin" "${_onnxLibDir}"
                      NO_DEFAULT_PATH)
            if (ONNXRuntime_DLL)
                set_property(GLOBAL APPEND PROPERTY ALICEVISION_BUNDLE_EXTRA_LIBS "${ONNXRuntime_DLL}")
            else()
                message(WARNING "onnxruntime.dll not found next to ${ONNXRuntime_LIBRARY}: it will be missing from the bundle")
            endif()
        endif()
    elseif (ALICEVISION_USE_ONNX STREQUAL "ON")
        message(SEND_ERROR "Failed to find ONNX Runtime.")
    endif()
endif()

if (ALICEVISION_USE_ONNX_GPU STREQUAL "OFF" OR ALICEVISION_USE_CUDA STREQUAL "OFF")
    set(ALICEVISION_HAVE_ONNX_GPU 0)
endif()

# ==============================================================================
# Ceres
# ==============================================================================
# - rely on Ceres_DIR
# ==============================================================================
if (ALICEVISION_BUILD_SFM)
    message(STATUS "Trying to find package Ceres for aliceVision: ${Ceres_DIR}")
    if (ALICEVISION_REQUIRE_CERES_WITH_SUITESPARSE)
        message(STATUS "By default, Ceres required SuiteSparse to ensure best performances. if you explicitly need to build without it, you can use the option: -DALICEVISION_REQUIRE_CERES_WITH_SUITESPARSE=OFF")
        find_package(Ceres QUIET REQUIRED COMPONENTS SuiteSparse CONFIG)
    elseif(ALICEVISION_REQUIRE_CERES_WITH_ACCELERATESPARSE)
      message(STATUS "By default, Ceres required Accelerate.framework to ensure best performances. if you explicitly need to build without it, you can use the option: -DALICEVISION_REQUIRE_CERES_WITH_ACCELERATESPARSE=OFF")
      find_package(Ceres QUIET REQUIRED COMPONENTS AccelerateSparse CONFIG)
    else()
        find_package(Ceres CONFIG QUIET CONFIG)
    endif()

    if (Ceres_FOUND)
        message(STATUS "Ceres include dirs ${CERES_INCLUDE_DIRS}")
        message(STATUS "Ceres libraries ${CERES_LIBRARIES}")
        if (ALICEVISION_REQUIRE_CERES_WITH_SUITESPARSE)
            # Ceres export include dirs but doesn't export suitesparse lib dependencies in CeresConfig.cmake
            # So here is a workaround:
            find_package(SuiteSparse)
            message(STATUS "SUITESPARSE_LIBRARIES: ${SUITESPARSE_LIBRARIES}")
            if (SUITESPARSE_LIBRARIES)
                list(APPEND CERES_LIBRARIES ${SUITESPARSE_LIBRARIES})
            endif()
        endif()
        message(STATUS "CERES_LIBRARIES: ${CERES_LIBRARIES}")
        message(STATUS "CERES_INCLUDE_DIRS: ${CERES_INCLUDE_DIRS}")
        if (WIN32)
            # avoid 'ERROR' macro clashing on Windows
            add_definitions(-DGLOG_NO_ABBREVIATED_SEVERITIES)
        endif()
        include_directories(${CERES_INCLUDE_DIRS})
    else()
        message(FATAL_ERROR "External CERES not found. Not found in Ceres_DIR: ${Ceres_DIR}")
    endif()
endif()

# ==============================================================================
# Flann, Nanoflann
# ==============================================================================
if (ALICEVISION_BUILD_SFM)
    find_package(lz4 REQUIRED)
    find_package(flann REQUIRED)
    # Also used by MVS and LIDAR, which both require SFM
    find_package(nanoflann REQUIRED)

    if (TARGET lz4::lz4)
        set(FLANN_LIBRARIES flann::flann_cpp lz4::lz4)
    elseif (TARGET LZ4::lz4_static)
        set(FLANN_LIBRARIES flann::flann_cpp LZ4::lz4_static)
    elseif (TARGET LZ4::lz4_shared)
        set(FLANN_LIBRARIES flann::flann_cpp LZ4::lz4_shared)
    else()
        message(FATAL_ERROR "FLANN can not be found")
    endif()
endif()

# ==============================================================================
# CoinUtils, Clp, Osi
# ==============================================================================
if (ALICEVISION_BUILD_SFM)
    find_package(CoinUtils REQUIRED)
    find_package(Clp REQUIRED)
    find_package(Osi REQUIRED)
endif()

# ==============================================================================
# Lemon
# ==============================================================================
if (ALICEVISION_BUILD_SFM)
    find_package(LEMON REQUIRED)
endif()

# ==============================================================================
# libE57Format
# ==============================================================================
if (NOT ALICEVISION_BUILD_LIDAR STREQUAL "OFF")
    find_package(E57Format)

    if (E57Format_FOUND)
        message(STATUS "E57Format found")
    elseif (ALICEVISION_BUILD_LIDAR STREQUAL "ON")
        message(SEND_ERROR "Failed to find E57Format")
    endif()
endif()


# ==============================================================================
# Assimp
# ==============================================================================
# Needed by sfmDataIO (core)
find_package(assimp REQUIRED)
message(STATUS "Assimp: ${ASSIMP_LIBRARIES}, ${ASSIMP_INCLUDE_DIRS}, ${ASSIMP_LIBRARY_DIRS}")

# ==============================================================================
# OpenCV
# ==============================================================================
# - optional, only external and enabled only if ALICEVISION_USE_OPENCV is ON
# ==============================================================================
set(ALICEVISION_HAVE_OPENCV 0)
set(ALICEVISION_HAVE_OCVSIFT 0)
set(ALICEVISION_HAVE_OPENCV_CONTRIB 0)

if (ALICEVISION_BUILD_SFM)
    if (NOT ALICEVISION_USE_OPENCV STREQUAL "OFF")
        find_package(OpenCV COMPONENTS core imgproc video imgcodecs videoio features2d optflow photo)

        if (OpenCV_FOUND)
            # We do not set the minimal version directly in find_package
            # due to this issue in opencv: https://github.com/opencv/opencv/issues/5931
            # which considers major version as exact requirement.
            if (OpenCV_VERSION VERSION_LESS "3.4.11")
                if (ALICEVISION_USE_OPENCV STREQUAL "ON")
                    message(SEND_ERROR "Failed to find OpenCV 3.4.11+")
                endif()
            else()
                set(ALICEVISION_HAVE_OPENCV 1)
                message(STATUS "OpenCV found.")
            endif()

        elseif (ALICEVISION_USE_OPENCV STREQUAL "ON")
            message(SEND_ERROR "Failed to find OpenCV.")
        endif()
    endif()

    if (ALICEVISION_HAVE_OPENCV)
        if (NOT ALICEVISION_USE_OPENCV_CONTRIB STREQUAL "OFF")
            find_package(OpenCV COMPONENTS mcc)
            if (OpenCV_FOUND)
                set(ALICEVISION_HAVE_OPENCV_CONTRIB 1)
                message(STATUS "OpenCV contrib found.")
            elseif (ALICEVISION_USE_OPENCV_CONTRIB STREQUAL "ON")
                message(SEND_ERROR "Failed to find OpenCV.")
            endif()
        endif()

        include_directories(${OpenCV_INCLUDE_DIRS})
        # add a definition that allows the conditional compiling
        if (ALICEVISION_USE_OCVSIFT)
            set(ALICEVISION_HAVE_OCVSIFT 1)
        endif()
    endif()
endif()

# ==============================================================================
# Alembic
# ==============================================================================
# - optional, it allows to use the classes to export data in alembic format
# ==============================================================================
set(ALICEVISION_HAVE_ALEMBIC 0)

# Used by sfmDataIO (core)
if (NOT ALICEVISION_USE_ALEMBIC STREQUAL "OFF")
    find_package(Alembic 1.7.0 CONFIG)

    if (Alembic_FOUND)
        set(ALICEVISION_HAVE_ALEMBIC 1)
        message(STATUS "Alembic version ${Alembic_VERSION} found.")
        # There is a missing include dependency in Alembic cmake export.
        add_target_properties(Alembic::Alembic PROPERTIES
            INTERFACE_INCLUDE_DIRECTORIES "${ILMBASE_INCLUDE_DIR}"
        )
    elseif (ALICEVISION_USE_ALEMBIC STREQUAL "ON")
        message(SEND_ERROR "Failed to find Alembic.")
    endif()
endif()

# ==============================================================================
# USD
# ==============================================================================
# - optional, it allows to export the geometry and textures as USD
# ==============================================================================
set(ALICEVISION_HAVE_USD 0)

if (NOT ALICEVISION_USE_USD STREQUAL "OFF")
    find_package(pxr CONFIG)

    if (pxr_FOUND)
        set(ALICEVISION_HAVE_USD 1)
        message(STATUS "USD version ${PXR_VERSION} found.")
    elseif (ALICEVISION_USE_USD STREQUAL "ON")
        message(SEND_ERROR "Failed to find USD.")
    endif()
endif()

# ==============================================================================
# UncertaintyTE
# ==============================================================================
# - optional, only external and enabled only if ALICEVISION_USE_UNCERTAINTYTE is ON
# ==============================================================================
set(ALICEVISION_HAVE_UNCERTAINTYTE 0)

if (ALICEVISION_BUILD_SFM)
    if (NOT ALICEVISION_USE_UNCERTAINTYTE STREQUAL "OFF")
        find_package(UncertaintyTE)

        if (UNCERTAINTYTE_FOUND)
            set(ALICEVISION_HAVE_UNCERTAINTYTE 1)
            message(STATUS "UncertaintyTE found.")
        elseif (ALICEVISION_USE_UNCERTAINTYTE STREQUAL "ON")
            message(SEND_ERROR "Failed to find UncertaintyTE.")
        endif()
    endif()

    if (ALICEVISION_HAVE_UNCERTAINTYTE)
        include_directories(${UNCERTAINTYTE_INCLUDE_DIR})
        link_directories(${UNCERTAINTYTE_LIBRARY_DIR})
    endif()
endif()

# ==============================================================================
# ZLIB
# ==============================================================================
if (ALICEVISION_BUILD_MVS)
    find_package(ZLIB REQUIRED)
endif()

# ==============================================================================
# GEOGRAM
# ==============================================================================
if (ALICEVISION_BUILD_MVS)
    find_package(Geogram REQUIRED)
    message(STATUS "Geogram: ${GEOGRAM_LIBRARY}, ${GEOGRAM_INCLUDE_DIR}")
endif()

# ==============================================================================
# MeshSDFilter
# ==============================================================================
# - optional, only internal and enabled only if ALICEVISION_USE_MESHSDFILTER is ON
# ==============================================================================
set(ALICEVISION_HAVE_MESHSDFILTER 0)

if (ALICEVISION_BUILD_MVS)
    find_package(OpenMesh REQUIRED)

    if (ALICEVISION_USE_MESHSDFILTER STREQUAL "ON")
        set(ALICEVISION_HAVE_MESHSDFILTER 1)
        add_subdirectory(dependencies/MeshSDFilter)
    endif()
endif()

# ==============================================================================
# CUDA
# ==============================================================================
option(ALICEVISION_USE_NVTX_PROFILING "Use CUDA NVTX for profiling." OFF)
option(ALICEVISION_NVCC_WARNINGS      "Switch on several additional warnings for CUDA nvcc." OFF)

set(ALICEVISION_HAVE_CUDA 0)
set(ALICEVISION_CUDA_LIBRARIES "")
set(ALICEVISION_NVTX_LIBRARY "")

if (NOT ALICEVISION_USE_CUDA STREQUAL "OFF")

    include(CheckLanguage)
    check_language(CUDA)

    if (NOT CMAKE_CUDA_COMPILER)
        if (ALICEVISION_USE_CUDA STREQUAL "ON")
            message(SEND_ERROR "Failed to find a CUDA compiler.")
        endif()
    else()
        if (BUILD_SHARED_LIBS)
            message(STATUS "BUILD_SHARED_LIBS ON")
            set(CMAKE_CUDA_RUNTIME_LIBRARY Shared)
        else()
            message(STATUS "BUILD_SHARED_LIBS OFF")
            set(CMAKE_CUDA_RUNTIME_LIBRARY Static)
        endif()

        # Must be set before enable_language(CUDA), which otherwise initializes it
        # to the nvcc default arch. Override with -DCMAKE_CUDA_ARCHITECTURES=...
        set(CMAKE_CUDA_ARCHITECTURES "all-major" CACHE STRING "CUDA architectures used to build AliceVision")
        enable_language(CUDA)
        find_package(CUDAToolkit 11.0 QUIET)

        if (CUDAToolkit_FOUND)
            set(ALICEVISION_HAVE_CUDA 1)
            list(APPEND ALICEVISION_CUDA_LIBRARIES CUDA::cudart)
            if (TARGET CUDA::cudadevrt)
                list(APPEND ALICEVISION_CUDA_LIBRARIES CUDA::cudadevrt)
            endif()
            message(STATUS "CUDA found: ${CUDAToolkit_VERSION}")
        elseif (ALICEVISION_USE_CUDA STREQUAL "ON")
            message(SEND_ERROR "Failed to find CUDA Toolkit (>= 11.0).")
        endif()
    endif()
endif()

if (ALICEVISION_HAVE_CUDA)

    # default stream legacy implies that the 0 stream synchronizes all streams
    add_compile_options($<$<COMPILE_LANGUAGE:CUDA>:--default-stream=legacy>)
    # default stream per-thread implies that each host thread has one non-synchronizing 0-stream
    # add_compile_options($<$<COMPILE_LANGUAGE:CUDA>:--default-stream=per-thread>)
    # print local memory usage per kernel: -Xptxas;-v
    #   -Xptxas;--warn-on-local-memory-usage;-Xptxas;--warn-on-spills
    message(STATUS "CUDA Version is ${CUDAToolkit_VERSION}")
    add_compile_options(
        $<$<AND:$<COMPILE_LANGUAGE:CUDA>,$<CONFIG:Debug>>:-G>
        $<$<AND:$<COMPILE_LANGUAGE:CUDA>,$<CONFIG:Debug>>:-g>
    )
    if (UNIX)
        add_compile_options($<$<COMPILE_LANGUAGE:CUDA>:-D_FORCE_INLINES>)
    endif()
    if (ALICEVISION_NVCC_WARNINGS)
        add_compile_options(
            $<$<AND:$<COMPILE_LANGUAGE:CUDA>,$<CONFIG:Release>>:-Xptxas=-warn-lmem-usage>
            $<$<AND:$<COMPILE_LANGUAGE:CUDA>,$<CONFIG:Release>>:-Xptxas=-warn-spills>
            $<$<AND:$<COMPILE_LANGUAGE:CUDA>,$<CONFIG:Release>>:-Xptxas=--warn-on-local-memory-usage>
            $<$<AND:$<COMPILE_LANGUAGE:CUDA>,$<CONFIG:Release>>:-Xptxas=--warn-on-spills>
        )
    endif()

    # If user activates NVTX profiling, add library and flags
    if (ALICEVISION_USE_NVTX_PROFILING)
        message(STATUS "PROFILING CPU/GPU CODE: NVTX is in use")
        if (TARGET CUDA::nvToolsExt)
            add_definitions(-DALICEVISION_USE_NVTX)
            set(ALICEVISION_NVTX_LIBRARY CUDA::nvToolsExt)
        elseif (TARGET CUDA::nvtx3)
            add_definitions(-DALICEVISION_USE_NVTX)
            set(ALICEVISION_NVTX_LIBRARY CUDA::nvtx3)
        else()
            message(WARNING "NVTX profiling requested but no NVTX CMake target was found in CUDAToolkit.")
        endif()
    endif()
endif()

# ==============================================================================
# SYCL/AdaptiveCpp
# ==============================================================================


set(ALICEVISION_HAVE_SYCL 0)
if (NOT ALICEVISION_USE_SYCL STREQUAL OFF)

    # When using gcc, make sure adaptive cpp is using the correct toolchain.
    if (CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
        set(_alicevision_acpp_extra_args "${ACPP_EXTRA_ARGS}")
        if (NOT _alicevision_acpp_extra_args MATCHES "(^| )--gcc-toolchain=")
            get_filename_component(_alicevision_gxx_bin_dir "${CMAKE_CXX_COMPILER}" DIRECTORY)
            get_filename_component(_alicevision_gxx_toolchain_root "${_alicevision_gxx_bin_dir}" DIRECTORY)
            string(STRIP "${_alicevision_acpp_extra_args} --gcc-toolchain=${_alicevision_gxx_toolchain_root}" _alicevision_acpp_extra_args)
            set(ACPP_EXTRA_ARGS "${_alicevision_acpp_extra_args}" CACHE STRING "Arguments to pass through directly to acpp." FORCE)
            message(STATUS "AdaptiveCpp will use GCC toolchain from ${_alicevision_gxx_toolchain_root}")
        endif()
    endif()

    set(ACPP_TARGETS generic) # Use runtime compilation for selected hardware device. Supports host CPU and GPUs from NVIDIA, AMD and Intel
    find_package(AdaptiveCpp)
    if (AdaptiveCpp_FOUND)
        set(ALICEVISION_HAVE_SYCL 1)
        message(STATUS "AdaptiveCpp found.")
    elseif(ALICEVISION_USE_SYCL STREQUAL ON)
        message(SEND_ERROR "Failed to find AdaptiveCpp, required for SYCL compilation.")
    endif()
endif()

# ==============================================================================
# SWIG
# ==============================================================================
if (ALICEVISION_BUILD_SWIG_BINDING)
    find_package(SWIG REQUIRED)  # SWIG dependency
    if (SWIG_FOUND)
        # Remove CMake warnings related to SWIG old policies
        cmake_policy(SET CMP0078 NEW)  # Use the specified module name for the target's name
        cmake_policy(SET CMP0086 NEW)  # Use "-module {name}" when the module name has been set with SWIG_MODULE_NAME
    
        set(ALICEVISION_PYTHON_INSTALL_DIR "${CMAKE_INSTALL_LIBDIR}/python/pyalicevision")
        include(UseSWIG)
        message(STATUS "SWIG found.")
    else()
        message(SEND_ERROR "Failed to find SWIG.")
    endif()

    find_package(Python3 REQUIRED COMPONENTS Interpreter Development.Module NumPy)  # Python dependencies
endif()


# ==============================================================================
# CCTag
# ==============================================================================
# - optional, only external and enabled only if ALICEVISION_USE_CCTAG is ON
# ==============================================================================
set(ALICEVISION_HAVE_CCTAG 0)

if (ALICEVISION_BUILD_SFM)
    if (NOT ALICEVISION_USE_CCTAG STREQUAL "OFF")
        if (ALICEVISION_HAVE_OPENCV)
            find_package(CCTag 1.0.4 CONFIG)

            if (CCTag_FOUND)
                set(ALICEVISION_HAVE_CCTAG 1)
                message(STATUS "CCTAG ${CCTag_VERSION} found.")
            elseif (ALICEVISION_USE_CCTAG STREQUAL "ON")
                message(SEND_ERROR "Failed to find CCTAG.")
            endif()
        elseif (ALICEVISION_USE_CCTAG STREQUAL "ON")
            message(SEND_ERROR "Can't use CCTAG without OPENCV.")
        endif()
    endif()
endif()

# ==============================================================================
# AprilTag
# ==============================================================================
# - optional, only external and enabled only if ALICEVISION_USE_APRILTAG is ON
# ==============================================================================
set(ALICEVISION_HAVE_APRILTAG 0)

if (ALICEVISION_BUILD_SFM)
    if (NOT ALICEVISION_USE_APRILTAG STREQUAL "OFF")
        find_package(apriltag CONFIG)

        if (apriltag_FOUND)
            set(ALICEVISION_HAVE_APRILTAG 1)
            message(STATUS "AprilTag found.")
        elseif (ALICEVISION_USE_APRILTAG STREQUAL "ON")
            message(SEND_ERROR "Failed to find AprilTag.")
        endif()
    endif()
endif()

# ==============================================================================
# Embree
# ==============================================================================
# - optional, only external and enabled only if ALICEVISION_USE_EMBREE is ON
# ==============================================================================
set(ALICEVISION_HAVE_EMBREE 0)

if (NOT ALICEVISION_USE_EMBREE STREQUAL "OFF")
    find_package(embree 4 CONFIG)

    if (embree_FOUND)
        set(ALICEVISION_HAVE_EMBREE 1)
        message(STATUS "Embree found.")
        # No AliceVision binary links Embree, but software built against AliceVision does
        # (QtAliceVision's meshViewer): make the target visible to the bundle target, which ships it.
        if (TARGET embree)
            set_target_properties(embree PROPERTIES IMPORTED_GLOBAL TRUE)
        endif()
    elseif (ALICEVISION_USE_EMBREE STREQUAL "ON")
        message(SEND_ERROR "Failed to find Embree.")
    endif()
endif()

# ==============================================================================
# PopSift
# ==============================================================================
# - optional, only external and enabled only if ALICEVISION_USE_POPSIFT is ON
# ==============================================================================
set(ALICEVISION_HAVE_POPSIFT 0)

if (ALICEVISION_BUILD_SFM)
    if (NOT ALICEVISION_USE_POPSIFT STREQUAL "OFF")
        find_package(PopSift CONFIG)

        if (PopSift_FOUND)
            set(ALICEVISION_HAVE_POPSIFT 1)
            message(STATUS "PopSIFT found.")
        elseif (ALICEVISION_USE_POPSIFT STREQUAL "ON")
            message(SEND_ERROR "Failed to find PopSIFT.")
        endif()
    endif()
endif()


# ==============================================================================
# Include directories
# ==============================================================================
# set the directory where all the generated files (config etc) will be placed
# ==============================================================================
set(generatedDir "${CMAKE_CURRENT_BINARY_DIR}/generated")
message("generatedDir: ${generatedDir}")

# contains the "root" directory from which including all headers
set(ALICEVISION_INCLUDE_DIR ${CMAKE_CURRENT_SOURCE_DIR})

set(ALICEVISION_INCLUDE_DIRS
        ${CMAKE_CURRENT_SOURCE_DIR}
        ${generatedDir}
        ${CMAKE_CURRENT_SOURCE_DIR}/dependencies
        ${LEMON_INCLUDE_DIRS}
        ${EIGEN3_INCLUDE_DIRS}
        ${CERES_INCLUDE_DIRS}
        ${UNCERTAINTYTE_INCLUDE_DIRS}
        ${MAGMA_INCLUDE_DIRS}
        ${FLANN_INCLUDE_DIRS}
        ${LP_INCLUDE_DIRS}
        ${COINUTILS_INCLUDE_DIRS}
        ${CLP_INCLUDE_DIRS}
        ${OSI_INCLUDE_DIRS}
)

include_directories(${ALICEVISION_INCLUDE_DIRS})

# ==============================================================================
# Documentation
# --------------------------
# Sphinx and Doxygen detection
# ==============================================================================
if (ALICEVISION_BUILD_DOC STREQUAL "OFF")
    set(ALICEVISION_HAVE_DOC 0)
else()
    # try to find the packages
    find_package(Sphinx)
    find_package(Doxygen)

    # if neither one is found
    if (NOT EXISTS ${SPHINX_EXECUTABLE} AND NOT DOXYGEN_FOUND)
        # generate error if build doc was required
        if (ALICEVISION_BUILD_DOC STREQUAL "ON")
            set(ALICEVISION_HAVE_DOC 0)
            message(SEND_ERROR "Failed to find Sphinx.\nSphinx need to be installed to generate the documentation")
        else()
            # otherwise quietly fail and set the variable to off
            set(ALICEVISION_HAVE_DOC 0)
        endif()
    else()
        # set the variable to true
        set(ALICEVISION_HAVE_DOC 1)

        # sphinx stuff
        if (EXISTS ${SPHINX_EXECUTABLE})
            message(STATUS "Sphinx found.")
            set(SPHINX_HTML_DIR "${CMAKE_CURRENT_BINARY_DIR}/htmlDoc")

            configure_file(
                "${CMAKE_CURRENT_SOURCE_DIR}/../docs/sphinx/rst/conf.py"
                "${CMAKE_CURRENT_BINARY_DIR}/conf.py"
                @ONLY
            )

            add_custom_target(doc ALL
                ${SPHINX_EXECUTABLE}
                -b html
                "${CMAKE_CURRENT_SOURCE_DIR}/../docs/sphinx/rst"
                "${SPHINX_HTML_DIR}"
                COMMENT "Building HTML documentation with Sphinx"
            )

            set_property(TARGET doc PROPERTY FOLDER AliceVision)
        endif()

        # doxygen stuff
        if (DOXYGEN_FOUND)
            message(STATUS "Doxygen found.")

            # set input and output files
            set(DOXYGEN_IN ${PROJECT_SOURCE_DIR}/../docs/doxygen/Doxyfile.in)
            set(DOXYGEN_OUT ${CMAKE_CURRENT_BINARY_DIR}/Doxyfile)

            # request to configure the file
            configure_file(${DOXYGEN_IN} ${DOXYGEN_OUT} @ONLY)

            add_custom_target(doc_doxygen
                COMMAND ${DOXYGEN_EXECUTABLE} ${DOXYGEN_OUT}
                WORKING_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}
                COMMENT "Generating API documentation with Doxygen"
                VERBATIM
            )

            set_property(TARGET doc_doxygen
                PROPERTY FOLDER AliceVision
            )

            if (EXISTS ${CMAKE_CURRENT_BINARY_DIR}/doc)
                install(DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/doc  DESTINATION ${CMAKE_INSTALL_DOCDIR})
            endif()

        endif()
    endif()
endif()

# ==============================================================================
# Information print
# ==============================================================================
message("\n")
message("** AliceVision version: " ${ALICEVISION_VERSION})
message("** Target architecture: " ${TARGET_ARCHITECTURE})
message("** Build Shared libs: " ${BUILD_SHARED_LIBS})
message("** Build SfM part: " ${ALICEVISION_BUILD_SFM})
message("** Build MVS part: " ${ALICEVISION_BUILD_MVS})
message("** Build LIDAR part: " ${ALICEVISION_BUILD_LIDAR})
message("** Build AliceVision tests: " ${ALICEVISION_BUILD_TESTS})
message("** Build AliceVision documentation: " ${ALICEVISION_HAVE_DOC})
message("** Build AliceVision+OpenCV samples programs: " ${ALICEVISION_HAVE_OPENCV})
message("** Build UncertaintyTE: " ${ALICEVISION_HAVE_UNCERTAINTYTE})
message("** Build MeshSDFilter: " ${ALICEVISION_HAVE_MESHSDFILTER})
message("** Build Alembic exporter: " ${ALICEVISION_HAVE_ALEMBIC})
message("** Build SWIG Python binding: " ${ALICEVISION_BUILD_SWIG_BINDING})
message("** Enable code coverage generation: " ${ALICEVISION_BUILD_COVERAGE})
message("** Enable OpenMP parallelization: " ${ALICEVISION_HAVE_OPENMP})
message("** Use CUDA: " ${ALICEVISION_HAVE_CUDA})
message("** Use SYCL: " ${ALICEVISION_HAVE_SYCL})
message("** Use OpenCV SIFT features: " ${ALICEVISION_HAVE_OCVSIFT})
message("** Use PopSift feature extractor: " ${ALICEVISION_HAVE_POPSIFT})
message("** Use CCTAG markers: " ${ALICEVISION_HAVE_CCTAG})
message("** Use AprilTag markers: " ${ALICEVISION_HAVE_APRILTAG})
message("** Use Embree: " ${ALICEVISION_HAVE_EMBREE})
message("** Use ONNX: " ${ALICEVISION_HAVE_ONNX})
message("** Use ONNX with CUDA: " ${ALICEVISION_HAVE_ONNX_GPU})
message("\n")

message(STATUS "EIGEN: " ${EIGEN_VERSION} "")

if (ALICEVISION_BUILD_SFM)
    message(STATUS "CERES: " ${CERES_VERSION} "")
    message(STATUS "FLANN: " ${FLANN_VERSION} "")
    message(STATUS "CLP: " ${Clp_VERSION} "")
    message(STATUS "COINUTILS: " ${CoinUtils_VERSION} "")
    message(STATUS "OSI: " ${Osi_VERSION} "")
    message(STATUS "LEMON: " ${LEMON_VERSION} "")
endif()

if (NOT ALICEVISION_BUILD_LIDAR STREQUAL "OFF")
    message(STATUS "E57FORMAT: " ${E57Format} "")
endif()

if (ALICEVISION_BUILD_SWIG_BINDING)
    message("\n")
    message(STATUS "SWIG: " ${SWIG_VERSION} "")
    message(STATUS "Python: " ${Python3_VERSION} "")
endif()

message("\n")

# ==============================================================================
# AliceVision CMake Helpers
# ==============================================================================
include(Helpers)

# ==============================================================================
# Internal libraries dependencies
# ==============================================================================
add_subdirectory(dependencies)

# ==============================================================================
# AliceVision modules
# ==============================================================================
# Backend selection for depthmap module
set(ALICEVISION_DEPTHMAP_BACKEND_CUDA 0)
set(ALICEVISION_DEPTHMAP_BACKEND_SYCL 0)
if(ALICEVISION_DEPTHMAP_BACKEND STREQUAL "CUDA")
    if(NOT ALICEVISION_HAVE_CUDA)
        message(FATAL_ERROR "CUDA backend was requested for depthmap stages but could not be found!")
    endif()
    set(ALICEVISION_DEPTHMAP_BACKEND_CUDA 1)
    set(ALICEVISION_DEPTHMAP_BACKEND_SYCL 0)
elseif(ALICEVISION_DEPTHMAP_BACKEND STREQUAL "SYCL")
    if(NOT ALICEVISION_HAVE_SYCL)
        message(FATAL_ERROR "SYCL backend was requested for depthmap stages but could not be found!")
    endif()
    set(ALICEVISION_DEPTHMAP_BACKEND_SYCL 1)
    set(ALICEVISION_DEPTHMAP_BACKEND_CUDA 0)
elseif(ALICEVISION_DEPTHMAP_BACKEND STREQUAL "BOTH")
    if(NOT ALICEVISION_HAVE_CUDA)
         message(FATAL_ERROR "CUDA backend was requested for depthmap stages but could not be found!")
    endif()
    if(NOT ALICEVISION_HAVE_SYCL)
        message(FATAL_ERROR "SYCL backend was requested for depthmap stages but could not be found!")
    endif()
    set(ALICEVISION_DEPTHMAP_BACKEND_CUDA 1)
    set(ALICEVISION_DEPTHMAP_BACKEND_SYCL 1)
else() # AUTO or unrecognosied option
    set(ALICEVISION_DEPTHMAP_BACKEND_CUDA ${ALICEVISION_HAVE_CUDA})
    set(ALICEVISION_DEPTHMAP_BACKEND_SYCL ${ALICEVISION_HAVE_SYCL})
endif()

# Add libraries based on selected backend
set(ALICEVISION_DEPTHMAP_LIBRARY "aliceVision_depthMapCommon")
if(ALICEVISION_DEPTHMAP_BACKEND_CUDA)
    list(APPEND ALICEVISION_DEPTHMAP_LIBRARY "aliceVision_depthMap_cuda")
endif()
if(ALICEVISION_DEPTHMAP_BACKEND_SYCL)
    list(APPEND ALICEVISION_DEPTHMAP_LIBRARY "aliceVision_depthMap_sycl")
endif()

# Initial global target list is empty, will be added by target helper functions
set(ALICEVISION_GLOBAL_TARGET_LIST "" CACHE INTERNAL "Global list of all AliceVision targets enabled")

# software(s) under patent or commercial licence
# Included for research purpose only
# aliceVision_vlsift is needed by feature (core)
add_subdirectory(nonFree)

# The aliceVision library itself
add_subdirectory(aliceVision)

# Complete software(s) build on aliceVision libraries
if (ALICEVISION_BUILD_SOFTWARE)
    add_subdirectory(software)
endif()

# ==============================================================================
# Install rules
# ==============================================================================

# Include module with function 'write_basic_package_version_file'
include(CMakePackageConfigHelpers)

# name of the exported project (cannot use PROJECT_NAME as it is AliceVisionSrc
set(exportedProjectName "AliceVision")
# the generated cmake config file
set(cmakeVersionConfig "${generatedDir}/${exportedProjectName}ConfigVersion.cmake")
# the generated cmake version file
set(cmakeProjectConfig "${generatedDir}/${exportedProjectName}Config.cmake")
# place to install the cmake-related files
# They contain architecture-specific paths: distributions may install them in an architecture-specific
# directory, e.g. -DALICEVISION_INSTALL_CMAKEDIR=lib/x86_64-linux-gnu/cmake/AliceVision
set(ALICEVISION_INSTALL_CMAKEDIR "${CMAKE_INSTALL_DATADIR}/aliceVision/cmake" CACHE STRING
    "Installation directory of the AliceVision CMake config files, relative to CMAKE_INSTALL_PREFIX")
set(cmakeConfigInstallDir "${ALICEVISION_INSTALL_CMAKEDIR}")
# the name of the cmake Target file to export
set(targetsExportName "${exportedProjectName}Targets")

# generate '<PROJECT-NAME>ConfigVersion.cmake'
# Note: major version number must be the same as requested
write_basic_package_version_file("${cmakeVersionConfig}" COMPATIBILITY SameMajorVersion)

# Configure '<PROJECT-NAME>Config.cmake'
configure_package_config_file("${CMAKE_CURRENT_SOURCE_DIR}/cmake/AliceVisionConfig.cmake.in"
        "${cmakeProjectConfig}"
        INSTALL_DESTINATION "${cmakeConfigInstallDir}")

# this exports the targets only to be used for the in-tree compilation, do not export this
export(EXPORT aliceVision-targets FILE "${generatedDir}/${targetsExportName}.cmake")

# generate and install the target.cmake file to be used when the library is installed.
install(EXPORT aliceVision-targets DESTINATION ${cmakeConfigInstallDir} FILE ${targetsExportName}.cmake)

# install ${PROJECT_NAME}ConfigVersion.cmake and ${PROJECT_NAME}Config.cmake
install(FILES "${cmakeProjectConfig}" "${cmakeVersionConfig}"
        DESTINATION "${cmakeConfigInstallDir}")


# create the config.hpp file containing all the preprocessor definitions
set(configfile "${generatedDir}/aliceVision/config.hpp")
configure_file("${CMAKE_CURRENT_SOURCE_DIR}/cmake/config.hpp.in"
               "${configfile}" @ONLY)

install(FILES "${configfile}"
        DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/aliceVision")


# Add uninstall target
set(cmakeUninstallFile "${CMAKE_CURRENT_BINARY_DIR}/cmake/cmake_uninstall.cmake")
configure_file(
    "${CMAKE_CURRENT_SOURCE_DIR}/cmake/cmake_uninstall.cmake.in" ${cmakeUninstallFile}
    IMMEDIATE @ONLY
)

if (ALICEVISION_BUILD_SWIG_BINDING)
    install(DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/aliceVision/python/" DESTINATION "${ALICEVISION_PYTHON_INSTALL_DIR}")
endif()

add_custom_target(uninstall "${CMAKE_COMMAND}" -P "${cmakeUninstallFile}")

# ==============================================================================
# Bundling on Apple targets
# ==============================================================================
# Get output file name for each target
if(APPLE)
    set(ALICEVISION_BUILD_ARTIFACTS)
    foreach(AV_TARGET ${ALICEVISION_GLOBAL_TARGET_LIST})
        # Different handling if Framework
        get_target_property(IS_FRAMEWORK ${AV_TARGET} FRAMEWORK)
        if(IS_FRAMEWORK)
            list(APPEND ALICEVISION_BUILD_ARTIFACTS "$<TARGET_BUNDLE_DIR:${AV_TARGET}>")
        else()
            list(APPEND ALICEVISION_BUILD_ARTIFACTS "$<TARGET_FILE:${AV_TARGET}>")
        endif()
    endforeach()

    # If the user chose not to use SWIG bindings, Python3 might not be found yet
    # This is system-provided on Apple, so we can safely rely on its existence
    if(NOT DEFINED Python3_EXECUTABLE)
      find_package(Python3 REQUIRED COMPONENTS Interpreter)
    endif()

    # Add a custom target
    add_custom_target(darwin-bundle
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_LIST_DIR}/cmake/darwin_bundle.py -o ${ALICEVISION_BUNDLE_PREFIX} -p ${CMAKE_INSTALL_PREFIX} ${ALICEVISION_BUILD_ARTIFACTS}
        COMMAND ${CMAKE_COMMAND} -E copy_directory ${CMAKE_INSTALL_PREFIX}/${CMAKE_INSTALL_DATADIR}/aliceVision ${ALICEVISION_BUNDLE_PREFIX}/${CMAKE_INSTALL_DATADIR}/aliceVision
        COMMAND ${CMAKE_COMMAND} -E copy_directory ${CMAKE_INSTALL_PREFIX}/${CMAKE_INSTALL_DATADIR}/meshroom ${ALICEVISION_BUNDLE_PREFIX}/${CMAKE_INSTALL_DATADIR}/meshroom
        COMMAND ${CMAKE_COMMAND} -E copy_directory ${CMAKE_INSTALL_PREFIX}/${CMAKE_INSTALL_INCLUDEDIR}/aliceVision ${ALICEVISION_BUNDLE_PREFIX}/${CMAKE_INSTALL_INCLUDEDIR}/aliceVision
        COMMAND ${CMAKE_COMMAND} -E copy_directory ${CMAKE_INSTALL_PREFIX}/${CMAKE_INSTALL_INCLUDEDIR}/aliceVision_dependencies ${ALICEVISION_BUNDLE_PREFIX}/${CMAKE_INSTALL_INCLUDEDIR}/aliceVision_dependencies
        COMMAND ${CMAKE_COMMAND} -E copy_directory ${CMAKE_INSTALL_PREFIX}/${CMAKE_INSTALL_LIBDIR}/python/pyalicevision ${ALICEVISION_BUNDLE_PREFIX}/${CMAKE_INSTALL_LIBDIR}/python/pyalicevision
        COMMAND ${CMAKE_CURRENT_LIST_DIR}/cmake/PatchSWIGBinaries.sh ${ALICEVISION_BUNDLE_PREFIX}/${CMAKE_INSTALL_LIBDIR}/python/pyalicevision
        COMMAND ${CMAKE_COMMAND} -DAV_BUNDLE_BINARY_DIR=${ALICEVISION_BUNDLE_PREFIX}/${CMAKE_INSTALL_BINDIR} -P ${CMAKE_CURRENT_LIST_DIR}/cmake/RecreateSymlinksInBundle.cmake
        DEPENDS ${ALICEVISION_GLOBAL_TARGET_LIST}
        COMMENT "Creating Darwin Bundle"
        COMMAND_EXPAND_LISTS
    )
endif()
