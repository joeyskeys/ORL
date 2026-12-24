cmake_minimum_required(VERSION 3.12)

if(POLICY CMP0091)
    cmake_policy(SET CMP0091 NEW)
endif()

project(ORL VERSION 0.1)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Debug CACHE STRING "Set the build type")
endif()

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_MODULE_PATH ${CMAKE_MODULE_PATH} ${CMAKE_CURRENT_SOURCE_DIR}/src/cmake)

option(BUILD_TESTS "Build ORL tests" ON)
option(ORL_BUILD_VIEWER "Build the ORL viewer" ON)
option(ORL_BUILD_HEADLESS
    "Build renderer-independent viewer core and batch session" OFF)
option(ORL_BUILD_PYTHON_BINDINGS
    "Build orlviewer Python bindings (nanobind)" OFF)
option(ORL_BUILD_EMBEDDED_PYTHON
    "Build the optional trusted CPython host for the GUI" OFF)
option(advanced_gui "Use Qt6 instead of GLFW for the viewer GUI when Qt6 is available" OFF)

if(NOT DEFINED VKKK_VCPKG_INSTALLED_DIR)
    set(VKKK_VCPKG_INSTALLED_DIR
        "${CMAKE_SOURCE_DIR}/../vcpkg/installed/x64-windows"
        CACHE PATH "Path to vcpkg installed triplet directory")
endif()
if(EXISTS "${VKKK_VCPKG_INSTALLED_DIR}")
    list(PREPEND CMAKE_PREFIX_PATH "${VKKK_VCPKG_INSTALLED_DIR}")
endif()

find_package(pxr CONFIG QUIET)
set(_orl_use_usd_default OFF)
if(pxr_FOUND)
    set(_orl_use_usd_default ON)
endif()
option(ORL_USE_USD
    "Enable native OpenUSD mesh loading in the viewer"
    ${_orl_use_usd_default})
unset(_orl_use_usd_default)
if(ORL_USE_USD)
    if(NOT pxr_FOUND)
        find_package(pxr CONFIG REQUIRED)
    endif()
    message(STATUS "ORL OpenUSD: enabled (${PXR_VERSION})")
else()
    message(STATUS "ORL OpenUSD: disabled")
endif()

# The GUI and Python are clients of the same renderer-independent session
# layer. Neither product should create a second logical data implementation.
if(ORL_BUILD_VIEWER OR ORL_BUILD_PYTHON_BINDINGS
    OR ORL_BUILD_EMBEDDED_PYTHON)
    set(ORL_BUILD_HEADLESS ON CACHE BOOL
        "Build renderer-independent viewer core and batch session" FORCE)
endif()

set(ORL_RHI_BACKEND "AUTO" CACHE STRING
    "Compile-time ORL graphics adapter selection")
set_property(CACHE ORL_RHI_BACKEND PROPERTY STRINGS AUTO VKKK MT)
string(TOUPPER "${ORL_RHI_BACKEND}" _orl_rhi_backend_input)
if(_orl_rhi_backend_input STREQUAL "AUTO")
    if(APPLE)
        set(ORL_RHI_BACKEND_RESOLVED "MT")
    else()
        set(ORL_RHI_BACKEND_RESOLVED "VKKK")
    endif()
elseif(_orl_rhi_backend_input STREQUAL "VKKK"
    OR _orl_rhi_backend_input STREQUAL "MT")
    set(ORL_RHI_BACKEND_RESOLVED "${_orl_rhi_backend_input}")
else()
    message(FATAL_ERROR
        "ORL_RHI_BACKEND must be AUTO, VKKK, or MT; got "
        "\"${ORL_RHI_BACKEND}\"")
endif()

if(ORL_RHI_BACKEND_RESOLVED STREQUAL "MT" AND NOT APPLE)
    message(FATAL_ERROR
        "ORL_RHI_BACKEND=MT is only supported on macOS")
endif()
if(ORL_RHI_BACKEND_RESOLVED STREQUAL "MT"
    AND CMAKE_VERSION VERSION_LESS 3.26)
    message(FATAL_ERROR
        "The mt backend requires CMake 3.26 or newer")
endif()

if(ORL_BUILD_VIEWER)
    set(_orl_build_rhi_adapters_default ON)
else()
    set(_orl_build_rhi_adapters_default OFF)
endif()
option(ORL_BUILD_RHI_ADAPTERS
    "Build the selected native RHI adapter target"
    ${_orl_build_rhi_adapters_default})
unset(_orl_build_rhi_adapters_default)

if(ORL_BUILD_VIEWER AND NOT ORL_BUILD_RHI_ADAPTERS)
    message(FATAL_ERROR
        "ORL_BUILD_VIEWER requires ORL_BUILD_RHI_ADAPTERS so the selected "
        "RHI target can be linked")
endif()

set(ORL_MT_SOURCE_DIR "" CACHE PATH
    "Optional local mt source tree; otherwise find_package(mt CONFIG REQUIRED)")

if(ORL_RHI_BACKEND_RESOLVED STREQUAL "VKKK")
    set(ORL_RHI_BACKEND_IS_VKKK 1)
    set(ORL_RHI_BACKEND_IS_MT 0)
else()
    set(ORL_RHI_BACKEND_IS_VKKK 0)
    set(ORL_RHI_BACKEND_IS_MT 1)
endif()
file(MAKE_DIRECTORY "${CMAKE_BINARY_DIR}/generated/orlviewer/rhi")
configure_file(
    "${CMAKE_CURRENT_SOURCE_DIR}/src/orlviewer/rhi/rhi_config.hpp.in"
    "${CMAKE_BINARY_DIR}/generated/orlviewer/rhi/rhi_config.hpp"
    @ONLY)
message(STATUS "ORL RHI backend: ${ORL_RHI_BACKEND_RESOLVED} (static)")

cmake_policy(SET CMP0074 NEW)

include_directories(src/include)

#include(flexbison)
find_package(GLM CONFIG REQUIRED)
find_package(Eigen3 CONFIG REQUIRED)
add_subdirectory(src/orlgraph)
add_subdirectory(src/orlcomp)
add_subdirectory(src/orlexec)
if(ORL_BUILD_VIEWER OR ORL_BUILD_HEADLESS)
    add_subdirectory(src/orlviewer/core)
endif()
if(ORL_BUILD_HEADLESS)
    add_subdirectory(src/orlviewer/headless_eval)
    add_subdirectory(src/orlviewer/headless)
    add_subdirectory(src/orlviewer/live)
endif()

#find_package(cglm CONFIG QUIET)

# The legacy viewer currently uses the vkkk host and feature hierarchy. Keep
# that host choice local to the vkkk build while the new RHI target is selected
# independently at configure time.
set(ORL_USE_QT6 OFF)
if(ORL_BUILD_VIEWER
    AND ORL_RHI_BACKEND_RESOLVED STREQUAL "VKKK"
    AND advanced_gui)
    find_package(Qt6 QUIET COMPONENTS Core Gui Widgets)
    if(Qt6_FOUND)
        set(ORL_USE_QT6 ON)
        message(STATUS "advanced_gui: Qt6 ${Qt6_VERSION} found; orl_viewer will use QtBackend")
    else()
        message(WARNING "advanced_gui is ON but Qt6 was not found; falling back to GLFW")
    endif()
endif()

if(ORL_BUILD_RHI_ADAPTERS
    AND ORL_RHI_BACKEND_RESOLVED STREQUAL "VKKK")
    # vkkk includes glm headers without linking the imported target. Keep this
    # compatibility include path local to the GUI/RHI subtree. In particular,
    # do not put the GUI dependency prefix in orlcomp: that directory may
    # contain an older TBB installation which must not shadow the configured
    # TBB target used by the compiler/runtime libraries.
    if(TARGET glm::glm-header-only)
        get_target_property(_orl_glm_includes glm::glm-header-only
            INTERFACE_INCLUDE_DIRECTORIES)
    elseif(TARGET glm::glm)
        get_target_property(_orl_glm_includes glm::glm
            INTERFACE_INCLUDE_DIRECTORIES)
    elseif(TARGET GLM::GLM)
        get_target_property(_orl_glm_includes GLM::GLM
            INTERFACE_INCLUDE_DIRECTORIES)
    endif()
    if(_orl_glm_includes
        AND NOT _orl_glm_includes STREQUAL "_orl_glm_includes-NOTFOUND")
        # Expose only glm/ from that prefix. The same directory also contains
        # older TBB and USD headers that must not shadow the vcpkg packages.
        set(_orl_glm_root "${CMAKE_BINARY_DIR}/glm_includes")
        file(MAKE_DIRECTORY "${_orl_glm_root}")
        if(NOT EXISTS "${_orl_glm_root}/glm")
            file(CREATE_LINK
                "${_orl_glm_includes}/glm"
                "${_orl_glm_root}/glm"
                SYMBOLIC COPY_ON_ERROR)
        endif()
        include_directories("${_orl_glm_root}")
        unset(_orl_glm_root)
    endif()
    unset(_orl_glm_includes)
    set(VKKK_BUILD_PYTHON_BINDINGS OFF CACHE BOOL "Build vkkk Python bindings" FORCE)
    add_subdirectory(thirdparty/vkkk EXCLUDE_FROM_ALL)

    get_directory_property(_vkkk_has_qt6 DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/vkkk"
        DEFINITION VKKK_HAS_QT6)
    get_directory_property(_vkkk_has_glfw DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/vkkk"
        DEFINITION VKKK_HAS_GLFW)
    if(ORL_USE_QT6 AND NOT _vkkk_has_qt6)
        message(WARNING "advanced_gui is ON but vkkk did not enable Qt6; falling back to GLFW")
        set(ORL_USE_QT6 OFF)
    endif()
    if(NOT ORL_USE_QT6 AND NOT _vkkk_has_glfw)
        message(FATAL_ERROR "orl_viewer requires GLFW, or enable advanced_gui with Qt6 available")
    endif()
    unset(_vkkk_has_qt6)
    unset(_vkkk_has_glfw)

endif()

if(ORL_BUILD_RHI_ADAPTERS
    AND ORL_RHI_BACKEND_RESOLVED STREQUAL "MT")
    if(ORL_MT_SOURCE_DIR)
        set(MT_BUILD_TESTS OFF CACHE BOOL "Build mt unit tests" FORCE)
        set(MT_BUILD_EXAMPLES OFF CACHE BOOL "Build mt examples" FORCE)
        set(MT_BUILD_APPKIT OFF CACHE BOOL "Build mt AppKit adapter" FORCE)
        set(MT_BUILD_MTKVIEW OFF CACHE BOOL "Build mt MTKView adapter" FORCE)
        add_subdirectory("${ORL_MT_SOURCE_DIR}"
            "${CMAKE_BINARY_DIR}/_deps/mt"
            EXCLUDE_FROM_ALL)
    else()
        find_package(mt CONFIG REQUIRED)
    endif()
endif()

add_subdirectory(src/orlviewer/rhi)

if(ORL_BUILD_VIEWER AND ORL_RHI_BACKEND_RESOLVED STREQUAL "VKKK")
    add_subdirectory(src/orlviewer)
elseif(ORL_BUILD_VIEWER AND ORL_RHI_BACKEND_RESOLVED STREQUAL "MT")
    message(WARNING
        "The legacy orl_viewer is still vkkk/Vulkan-coupled and is not "
        "compiled for the MT configuration yet. Build the RHI contract and "
        "adapter targets while the viewer feature migration proceeds.")
endif()

if(ORL_BUILD_PYTHON_BINDINGS OR ORL_BUILD_EMBEDDED_PYTHON)
    add_subdirectory(src/orlviewer/python)
endif()

#add_subdirectory(orltest)

if (BUILD_TESTS)
    find_package(Catch2 CONFIG REQUIRED)
endif()

if (Catch2_FOUND AND BUILD_TESTS)
    add_subdirectory(tests)
endif()
