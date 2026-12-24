if(NOT ORL_USE_USD OR NOT TARGET orlviewer_usd)
    return()
endif()

add_executable(orl_usd_tests
    usd_tests.cpp
)

target_include_directories(orl_usd_tests
    PRIVATE
        ${CMAKE_SOURCE_DIR}/src/orlviewer
        ${CMAKE_SOURCE_DIR}/src/include
)

target_compile_definitions(orl_usd_tests
    PRIVATE
        ORL_USE_USD=1
        ORL_USD_TEST_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
)

target_link_libraries(orl_usd_tests
    PRIVATE
        Catch2::Catch2WithMain
        orlviewer_usd
        orlviewer_core
)

include("${CMAKE_SOURCE_DIR}/src/orlviewer/cmake/usd_runtime_env.cmake")
orl_apply_usd_runtime_environment(orl_usd_tests)
