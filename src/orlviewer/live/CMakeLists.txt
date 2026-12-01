# Renderer-independent live command transport. The socket thread only owns
# protocol state; document mutations are dispatched by process_pending() on
# the session owner thread.
add_library(orlviewer_live STATIC
    live_control.cpp
    live_control.hpp
    live_protocol.cpp
    live_protocol.hpp
)

target_include_directories(orlviewer_live
    PUBLIC
        "${CMAKE_CURRENT_SOURCE_DIR}"
        "${CMAKE_CURRENT_SOURCE_DIR}/../headless"
        "${CMAKE_CURRENT_SOURCE_DIR}/../core"
)

target_compile_features(orlviewer_live PUBLIC cxx_std_20)
target_link_libraries(orlviewer_live
    PUBLIC
        orlviewer_headless
)

if(WIN32)
    target_link_libraries(orlviewer_live PRIVATE ws2_32)
    target_compile_definitions(orlviewer_live PRIVATE NOMINMAX)
endif()
