add_executable(orl_viewer_config_tests
    viewer_config_tests.cpp
    ${CMAKE_SOURCE_DIR}/src/orlviewer/viewer_config.cpp
)

target_include_directories(orl_viewer_config_tests
    PRIVATE
        ${CMAKE_SOURCE_DIR}/src/orlviewer
)

target_link_libraries(orl_viewer_config_tests
    PRIVATE
        Catch2::Catch2WithMain
)
