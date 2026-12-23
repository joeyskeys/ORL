if (NOT TARGET orlviewer_headless)
    return()
endif()

add_executable(orl_headless_session_tests
    headless_session_tests.cpp
)

target_link_libraries(orl_headless_session_tests
    PRIVATE
        Catch2::Catch2WithMain
        orlviewer_headless
        orlviewer_headless_eval
)

target_include_directories(orl_headless_session_tests
    PRIVATE
        "${CMAKE_SOURCE_DIR}/src/orlviewer/headless_eval"
)
