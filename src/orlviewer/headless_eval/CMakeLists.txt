# Renderer-independent headless evaluation. Authoring-only clients can keep
# linking orlviewer_headless; evaluation and CUDA mesh residency live here.

add_library(orlviewer_headless_eval STATIC
    headless_rig_runtime.cpp
    headless_rig_runtime.hpp
)

target_include_directories(orlviewer_headless_eval
    PUBLIC
        "${CMAKE_CURRENT_SOURCE_DIR}"
        "${CMAKE_CURRENT_SOURCE_DIR}/../headless"
        "${CMAKE_CURRENT_SOURCE_DIR}/../core"
)

target_compile_features(orlviewer_headless_eval PUBLIC cxx_std_20)
target_link_libraries(orlviewer_headless_eval
    PUBLIC
        orlviewer_core
        orlrig
        orlexec
)
