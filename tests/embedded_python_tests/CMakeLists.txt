if (NOT TARGET orlviewer_embedded_python)
    return()
endif()

add_executable(orl_embedded_python_tests
    embedded_python_tests.cpp
)

target_link_libraries(orl_embedded_python_tests
    PRIVATE
        Catch2::Catch2WithMain
        orlviewer_embedded_python
)
