# Renderer-independent viewer/project state.
#
# This target must remain free of Qt, Vulkan, GLFW, ImGui, vkkk, and window
# backend headers so it can be reused by both the GUI executable and batch
# clients.
add_library(orlviewer_core STATIC
    authoring_document.cpp
    authoring_document.hpp
    graph_authoring.cpp
    graph_authoring.hpp
    semantic_command_facade.cpp
    semantic_command_facade.hpp
    project_serialization.cpp
    project_serialization.hpp
    scene_query.cpp
    scene_query.hpp
    mesh_pool.cpp
    mesh_pool.hpp
    mesh_geometry_provider.hpp
    scene_model.cpp
    scene_model.hpp
)

target_include_directories(orlviewer_core
    PUBLIC
        "${CMAKE_CURRENT_SOURCE_DIR}"
        "${CMAKE_SOURCE_DIR}/src/include"
        "${CMAKE_SOURCE_DIR}/src/orlexec"
)

target_compile_features(orlviewer_core PUBLIC cxx_std_20)
find_package(RapidJSON CONFIG REQUIRED)
target_link_libraries(orlviewer_core
    PUBLIC
        orlrig
        orlgraph
        orlgraph_io
        RapidJSON
)
