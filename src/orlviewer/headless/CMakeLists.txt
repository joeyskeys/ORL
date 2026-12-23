# Renderer-independent batch session.
#
# This target intentionally does not include the legacy viewer executable,
# vkkk, Qt, GLFW, Vulkan, or any window backend. The shared core target is
# defined independently so the GUI and headless products link the same code.

add_library(orlviewer_headless STATIC
    headless_session.cpp
    headless_session.hpp
    headless_mesh_store.cpp
    headless_mesh_store.hpp
)

target_include_directories(orlviewer_headless
    PUBLIC
        "${CMAKE_CURRENT_SOURCE_DIR}"
        "${CMAKE_CURRENT_SOURCE_DIR}/../core"
)

target_compile_features(orlviewer_headless PUBLIC cxx_std_20)
target_link_libraries(orlviewer_headless
    PUBLIC
        orlviewer_core
        orlviewer_headless_eval
)
