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
    scene_mesh_batches.cpp
    scene_mesh_batches.hpp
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
if(ORL_USE_USD)
    # Compile USD in its own library so E:/lib's older TBB headers cannot
    # shadow vcpkg oneTBB. pxr uses __has_include(<tbb/tbb_stddef.h>) and
    # would otherwise select the legacy TBB API.
    set(_orl_usd_glm_root "${CMAKE_BINARY_DIR}/glm_includes")
    if(NOT EXISTS "${_orl_usd_glm_root}/glm")
        message(FATAL_ERROR "OpenUSD support needs isolated GLM headers")
    endif()
    add_library(orlviewer_usd STATIC
        usd/usd_scene_loader.cpp
        usd/usd_scene_loader.hpp
        usd/usd_mesh_store.cpp
        usd/usd_mesh_store.hpp
        usd/usd_mesh_store_internal.hpp
    )
    target_include_directories(orlviewer_usd
        PUBLIC
            "${CMAKE_CURRENT_SOURCE_DIR}"
            "${CMAKE_CURRENT_SOURCE_DIR}/core"
            "${CMAKE_SOURCE_DIR}/src/include"
        PRIVATE
            "${_orl_usd_glm_root}"
            "${VKKK_VCPKG_INSTALLED_DIR}/include"
            ${PXR_INCLUDE_DIRS}
    )
    target_compile_definitions(orlviewer_usd
        PUBLIC
            ORL_USE_USD=1
        PRIVATE
            ORL_USD_PLUGIN_DIR="${VKKK_VCPKG_INSTALLED_DIR}/plugin/usd"
            NOMINMAX
    )
    target_compile_features(orlviewer_usd PUBLIC cxx_std_20)
    target_link_libraries(orlviewer_usd PUBLIC usd usdGeom)
    if(MSVC)
        target_compile_options(orlviewer_usd PRIVATE /bigobj)
    endif()
    target_link_libraries(orl_viewer PRIVATE orlviewer_usd)
    target_compile_definitions(orl_viewer PRIVATE ORL_USE_USD=1)
    include("${CMAKE_CURRENT_SOURCE_DIR}/cmake/usd_runtime_env.cmake")
    orl_apply_usd_runtime_environment(orl_viewer)
    unset(_orl_usd_glm_root)
else()
    target_sources(orl_viewer PRIVATE
        usd/usd_scene_loader.cpp
        usd/usd_mesh_store.cpp
    )
    target_compile_definitions(orl_viewer PRIVATE ORL_USE_USD=0)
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
