if (NOT TARGET orlviewer_live)
    return()
endif()

add_executable(orl_live_control_tests
    live_control_tests.cpp
)

target_link_libraries(orl_live_control_tests
    PRIVATE
        Catch2::Catch2WithMain
        orlviewer_live
)

if (WIN32)
    target_link_libraries(orl_live_control_tests PRIVATE ws2_32)
endif()
