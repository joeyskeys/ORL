# Python bindings for orlviewer ops (nanobind).
#
# Configure tips:
#   -DORL_BUILD_PYTHON_BINDINGS=ON
#   -DPython_ROOT_DIR=E:/soft/conda/envs/py311
#   -DORL_NANOBIND_DIR=E:/soft/conda/envs/py311/Lib/site-packages/nanobind
#     (optional; otherwise discovered via `python -m nanobind --cmake_dir`)
#   -DORL_NANOBIND_ROOT=<path>   # alias of ORL_NANOBIND_DIR

# ORL_BUILD_PYTHON_BINDINGS is declared in the root CMakeLists.txt.
if(NOT ORL_BUILD_PYTHON_BINDINGS AND NOT ORL_BUILD_EMBEDDED_PYTHON)
    return()
endif()

# ---------------------------------------------------------------------------
# Python
# ---------------------------------------------------------------------------
if(ORL_BUILD_PYTHON_BINDINGS)
    if(CMAKE_VERSION VERSION_LESS 3.18)
        set(_orl_python_dev_module Development)
    else()
        set(_orl_python_dev_module Development.Module)
    endif()
else()
    set(_orl_python_dev_module Development.Embed)
endif()

# Prefer an explicit Python root (conda env) when provided.
set(ORL_PYTHON_ROOT "" CACHE PATH
    "Optional Python prefix (e.g. conda env). Alias for Python_ROOT_DIR.")
if(ORL_PYTHON_ROOT)
    set(Python_ROOT_DIR "${ORL_PYTHON_ROOT}" CACHE PATH
        "Python root directory" FORCE)
endif()

# Keep FindPython pinned to the requested prefix/interpreter on Windows,
# where registry / PATH copies of Python often win otherwise.
if(Python_ROOT_DIR OR Python_EXECUTABLE)
    set(Python_FIND_REGISTRY NEVER)
    set(Python_FIND_STRATEGY LOCATION)
    set(Python_FIND_VIRTUALENV ONLY)
endif()

find_package(Python 3.10 COMPONENTS Interpreter
    ${_orl_python_dev_module} REQUIRED)
unset(_orl_python_dev_module)

# Conda environments commonly ship only the release import library even when
# CMake is generating a multi-config Visual Studio build. Reuse that library
# for Debug rather than making the optional embedded target require an
# unavailable python311_d.lib.
function(_orl_patch_python_debug_import target)
    if(NOT TARGET ${target})
        return()
    endif()
    get_target_property(_orl_python_release
        ${target} IMPORTED_IMPLIB_RELEASE)
    if(_orl_python_release AND EXISTS "${_orl_python_release}")
        set_property(TARGET ${target} PROPERTY
            IMPORTED_IMPLIB_DEBUG "${_orl_python_release}")
    endif()
endfunction()
_orl_patch_python_debug_import(Python::Python)
_orl_patch_python_debug_import(Python::Module)

# ---------------------------------------------------------------------------
# nanobind discovery
# ---------------------------------------------------------------------------
if(ORL_BUILD_PYTHON_BINDINGS)
# Priority:
#   1. ORL_NANOBIND_DIR / ORL_NANOBIND_ROOT (user-provided install or source)
#   2. nanobind_ROOT / nanobind_DIR CMake package vars
#   3. `python -m nanobind --cmake_dir` from the selected interpreter
set(ORL_NANOBIND_DIR "" CACHE PATH
    "Path to nanobind (install prefix, cmake dir, or source tree)")
set(ORL_NANOBIND_ROOT "" CACHE PATH
    "Alias for ORL_NANOBIND_DIR")

if(ORL_NANOBIND_ROOT AND NOT ORL_NANOBIND_DIR)
    set(ORL_NANOBIND_DIR "${ORL_NANOBIND_ROOT}" CACHE PATH
        "Path to nanobind (install prefix, cmake dir, or source tree)" FORCE)
endif()

set(_orl_nanobind_found FALSE)

function(_orl_try_nanobind_path candidate)
    if(_orl_nanobind_found OR NOT candidate)
        return()
    endif()
    if(EXISTS "${candidate}/nanobind-config.cmake"
        OR EXISTS "${candidate}/nanobindConfig.cmake")
        set(nanobind_DIR "${candidate}" PARENT_SCOPE)
        set(_orl_nanobind_found TRUE PARENT_SCOPE)
        return()
    endif()
    if(EXISTS "${candidate}/cmake/nanobind-config.cmake")
        set(nanobind_DIR "${candidate}/cmake" PARENT_SCOPE)
        set(_orl_nanobind_found TRUE PARENT_SCOPE)
        return()
    endif()
    if(EXISTS "${candidate}/CMakeLists.txt")
        # Source checkout — add as subdirectory once.
        if(NOT TARGET nanobind-static AND NOT TARGET nanobind)
            add_subdirectory("${candidate}"
                "${CMAKE_BINARY_DIR}/_deps/nanobind"
                EXCLUDE_FROM_ALL)
        endif()
        set(_orl_nanobind_found TRUE PARENT_SCOPE)
        return()
    endif()
endfunction()

_orl_try_nanobind_path("${ORL_NANOBIND_DIR}")

if(NOT _orl_nanobind_found)
    execute_process(
        COMMAND "${Python_EXECUTABLE}" -m nanobind --cmake_dir
        OUTPUT_VARIABLE _orl_nanobind_cmake_dir
        OUTPUT_STRIP_TRAILING_WHITESPACE
        RESULT_VARIABLE _orl_nanobind_query_status
        ERROR_VARIABLE _orl_nanobind_query_error)
    if(_orl_nanobind_query_status EQUAL 0 AND _orl_nanobind_cmake_dir)
        _orl_try_nanobind_path("${_orl_nanobind_cmake_dir}")
        if(NOT _orl_nanobind_found)
            set(nanobind_ROOT "${_orl_nanobind_cmake_dir}")
        endif()
    endif()
endif()

if(NOT _orl_nanobind_found AND NOT TARGET nanobind-static AND NOT TARGET nanobind)
    find_package(nanobind CONFIG)
    if(nanobind_FOUND)
        set(_orl_nanobind_found TRUE)
    endif()
endif()

if(NOT _orl_nanobind_found AND NOT TARGET nanobind-static AND NOT TARGET nanobind)
    message(FATAL_ERROR
        "nanobind was not found.\n"
        "Install it into the selected Python env, or set ORL_NANOBIND_DIR "
        "to the nanobind cmake directory / source tree.\n"
        "Python: ${Python_EXECUTABLE}\n"
        "Query error: ${_orl_nanobind_query_error}")
endif()

if(NOT TARGET nanobind-static AND NOT TARGET nanobind)
    find_package(nanobind CONFIG REQUIRED)
endif()

message(STATUS "ORL Python bindings: Python ${Python_VERSION} "
    "(${Python_EXECUTABLE})")
if(ORL_NANOBIND_DIR)
    message(STATUS "ORL Python bindings: nanobind from ORL_NANOBIND_DIR="
        "${ORL_NANOBIND_DIR}")
elseif(DEFINED _orl_nanobind_cmake_dir AND _orl_nanobind_cmake_dir)
    message(STATUS "ORL Python bindings: nanobind cmake dir="
        "${_orl_nanobind_cmake_dir}")
endif()
endif()

# ---------------------------------------------------------------------------
# Extension module
# ---------------------------------------------------------------------------
# The extension is deliberately linked against the neutral batch session.
# It must remain usable with ORL_BUILD_VIEWER=OFF and without a vkkk target.
# Native extension is imported as orlviewer._orlviewer; a thin package
# __init__.py sets Windows DLL search paths before loading it.
if(ORL_BUILD_PYTHON_BINDINGS)
nanobind_add_module(_orlviewer NOMINSIZE
    module.cpp
    ops_session.cpp
    scene_query_python.cpp
)

target_include_directories(_orlviewer
    PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}"
        "${CMAKE_CURRENT_SOURCE_DIR}/.."
        "${CMAKE_CURRENT_SOURCE_DIR}/../.."
        "${CMAKE_SOURCE_DIR}/src/include"
)

target_link_libraries(_orlviewer
    PRIVATE
        orlviewer_headless
)

if(WIN32)
    target_compile_definitions(_orlviewer PRIVATE NOMINMAX)
endif()

set(_orl_py_pkg_dir "${CMAKE_BINARY_DIR}/python/orlviewer")
file(MAKE_DIRECTORY "${_orl_py_pkg_dir}")
configure_file(
    "${CMAKE_CURRENT_SOURCE_DIR}/package/__init__.py"
    "${_orl_py_pkg_dir}/__init__.py"
    COPYONLY)
configure_file(
    "${CMAKE_CURRENT_SOURCE_DIR}/package/live.py"
    "${_orl_py_pkg_dir}/live.py"
    COPYONLY)

set_target_properties(_orlviewer PROPERTIES
    LIBRARY_OUTPUT_DIRECTORY "${_orl_py_pkg_dir}"
    RUNTIME_OUTPUT_DIRECTORY "${_orl_py_pkg_dir}"
    ARCHIVE_OUTPUT_DIRECTORY "${_orl_py_pkg_dir}"
    OUTPUT_NAME "_orlviewer"
)

foreach(_orl_cfg IN ITEMS Debug Release RelWithDebInfo MinSizeRel)
    string(TOUPPER "${_orl_cfg}" _orl_cfg_upper)
    set_target_properties(_orlviewer PROPERTIES
        LIBRARY_OUTPUT_DIRECTORY_${_orl_cfg_upper} "${_orl_py_pkg_dir}"
        RUNTIME_OUTPUT_DIRECTORY_${_orl_cfg_upper} "${_orl_py_pkg_dir}"
        ARCHIVE_OUTPUT_DIRECTORY_${_orl_cfg_upper} "${_orl_py_pkg_dir}")
endforeach()

# Optional runtime DLL roots for the package bootstrap (Windows).
set(ORL_PYTHON_DLL_DIRS "" CACHE STRING
    "Semicolon-separated extra DLL directories for orlviewer package import")

# Write a small sidecar consumed by __init__.py.
set(_orl_dll_dirs_py "${_orl_py_pkg_dir}/_dll_dirs.txt")
file(WRITE "${_orl_dll_dirs_py}" "")
foreach(_orl_dll_dir IN LISTS ORL_PYTHON_DLL_DIRS)
    if(_orl_dll_dir)
        file(APPEND "${_orl_dll_dirs_py}" "${_orl_dll_dir}\n")
    endif()
endforeach()

install(TARGETS _orlviewer
    LIBRARY DESTINATION orlviewer
    RUNTIME DESTINATION orlviewer)
install(FILES
    "${CMAKE_CURRENT_SOURCE_DIR}/package/__init__.py"
    "${CMAKE_CURRENT_SOURCE_DIR}/package/live.py"
    "${_orl_dll_dirs_py}"
    DESTINATION orlviewer)
endif()

if(ORL_BUILD_EMBEDDED_PYTHON)
    find_package(Python 3.10 COMPONENTS Development.Embed REQUIRED)
    add_library(orlviewer_embedded_python STATIC
        embedded_python.cpp
        embedded_python.hpp
    )
    target_include_directories(orlviewer_embedded_python
        PUBLIC
            "${CMAKE_CURRENT_SOURCE_DIR}"
            "${CMAKE_CURRENT_SOURCE_DIR}/.."
            "${CMAKE_SOURCE_DIR}/src/include"
            ${Python_INCLUDE_DIRS}
    )
    target_compile_features(orlviewer_embedded_python PUBLIC cxx_std_20)
    target_link_libraries(orlviewer_embedded_python PUBLIC orlviewer_headless)
    if(WIN32)
        get_target_property(_orl_python_release
            Python::Python IMPORTED_IMPLIB_RELEASE)
        if(_orl_python_release)
            # Use the available conda release import library for every
            # Visual Studio configuration; conda does not ship _d.lib.
            target_link_libraries(
                orlviewer_embedded_python PUBLIC "${_orl_python_release}")
        else()
            target_link_libraries(
                orlviewer_embedded_python PUBLIC Python::Python)
        endif()
    else()
        target_link_libraries(orlviewer_embedded_python
            PUBLIC Python::Python)
    endif()
    if(WIN32)
        target_compile_definitions(
            orlviewer_embedded_python PRIVATE
                NOMINMAX
                # Keep the regular DLL import declarations while /U_DEBUG
                # below selects conda's release Python import library.
                )
        target_compile_options(orlviewer_embedded_python PRIVATE
            "$<$<CONFIG:Debug>:/U_DEBUG>")
    endif()
endif()
