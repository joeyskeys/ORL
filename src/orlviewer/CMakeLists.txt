add_executable(orl_viewer
    main.cpp
    control_map.cpp
    viewer_config.cpp
    viewer_config.hpp
    component_manager.cpp
    comps/joint.hpp
    comps/joint.glsl
    comps/controller.hpp
    comps/controller_curves.hpp
    comps/weight.hpp
    comps/deformer.hpp
    scene_graph_context.cpp
    scene_graph_context.hpp
    project_serialization.cpp
    project_serialization.hpp
    graph_scene_runtime.cpp
    graph_scene_runtime.hpp
    graph_scene_inputs.cpp
    graph_scene_inputs.hpp
    ops/load_model_op.cpp
    ops/clear_scene_op.cpp
    ops/create_joint_op.cpp
    ops/scriptable_ops.cpp
    ops/mirror_op.cpp
    ops/delete_op.cpp
    ops/create_locator_op.hpp
    ops/toggle_controller_attachment_op.hpp
    vp/mesh_csr_feature.cpp
    vp/auto_weight_feature.cpp
    vp/solver_feature.cpp
    vp/deformer_feature.cpp
    vp/locator_feature.hpp
    viewer_mesh_geometry_provider.cpp
    viewer_mesh_geometry_provider.hpp
)
set_source_files_properties(
    comps/joint.hpp
    comps/joint.glsl
    comps/controller.hpp
    comps/controller_curves.hpp
    comps/weight.hpp
    comps/deformer.hpp
    ops/create_locator_op.hpp
    ops/toggle_controller_attachment_op.hpp
    vp/locator_feature.hpp
    PROPERTIES HEADER_FILE_ONLY TRUE
)

if(VKKK_VCPKG_INSTALLED_DIR)
    list(PREPEND CMAKE_PREFIX_PATH "${VKKK_VCPKG_INSTALLED_DIR}")
endif()
find_package(RapidJSON CONFIG REQUIRED)

target_link_libraries(orl_viewer
    PRIVATE
        orl_rhi_selected
        orlviewer_core
        orlviewer_headless
        orlviewer_live
        orlexec
        orlrig
        orlgraph_io
        Eigen3::Eigen
        RapidJSON
)
if(ORL_BUILD_EMBEDDED_PYTHON)
    target_link_libraries(orl_viewer PRIVATE orlviewer_embedded_python)
    target_compile_definitions(orl_viewer PRIVATE ORL_HAS_EMBEDDED_PYTHON=1)
endif()
if(WIN32 AND NOT ORL_USE_QT6)
    target_link_libraries(orl_viewer PRIVATE comdlg32)
endif()
if(WIN32)
    target_compile_definitions(orl_viewer PRIVATE NOMINMAX)
endif()

target_include_directories(orl_viewer
    PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}"
        "${CMAKE_SOURCE_DIR}/src/include"
        "${CMAKE_SOURCE_DIR}/thirdparty/vkkk/src"
)

target_compile_definitions(orl_viewer
    PRIVATE
        ORL_VKKK_SOURCE_DIR="${CMAKE_SOURCE_DIR}/thirdparty/vkkk"
        ORL_RESOURCE_DIR="${CMAKE_SOURCE_DIR}/resource"
)

if(ORL_USE_QT6)
    target_sources(orl_viewer PRIVATE
        qt/node_graph_editor.cpp
        qt/node_graph_editor.hpp
        qt/node_color_theme.cpp
        qt/node_color_theme.hpp
        qt/hierarchy_outliner.cpp
        qt/hierarchy_outliner.hpp
        qt/mesh_pool_widget.cpp
        qt/mesh_pool_widget.hpp
        qt/property_editor.cpp
        qt/property_editor.hpp
        node_graph/node_ops.cpp
        node_graph/node_ops.hpp
    )
    if(ORL_BUILD_EMBEDDED_PYTHON)
        target_sources(orl_viewer PRIVATE
            qt/script_editor_window.cpp
            qt/script_editor_window.hpp
        )
    endif()
    target_compile_definitions(orl_viewer PRIVATE ORL_USE_QT6=1)
    if(NOT TARGET Qt6::Widgets)
        find_package(Qt6 REQUIRED COMPONENTS Core Gui Widgets)
    endif()
    target_link_libraries(orl_viewer PRIVATE Qt6::Core Qt6::Gui Qt6::Widgets)
    if(MSVC)
        target_compile_options(orl_viewer PRIVATE /Zc:__cplusplus)
    endif()
else()
    target_compile_definitions(orl_viewer PRIVATE ORL_USE_QT6=0)
    target_include_directories(orl_viewer PRIVATE
        "${CMAKE_SOURCE_DIR}/thirdparty/vkkk/thirdparty/imgui")
endif()
