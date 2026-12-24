# Visual Studio launches inherit the process PATH. That PATH can find
# Release USD before Debug USD, and another product's tbb12.dll before
# vcpkg oneTBB. Prepend the matching vcpkg bin directories for debugger
# launches. Do not copy the DLLs beside the executable.
function(orl_apply_usd_runtime_environment target)
    if(NOT WIN32 OR NOT ORL_USE_USD OR NOT VKKK_VCPKG_INSTALLED_DIR)
        return()
    endif()

    set(_orl_usd_debug_path
        "${VKKK_VCPKG_INSTALLED_DIR}/debug/bin;${VKKK_VCPKG_INSTALLED_DIR}/bin")
    set(_orl_usd_release_path
        "${VKKK_VCPKG_INSTALLED_DIR}/bin")
    set_property(TARGET ${target} PROPERTY VS_DEBUGGER_ENVIRONMENT
        "$<$<CONFIG:Debug>:PATH=${_orl_usd_debug_path};%PATH%>$<$<NOT:$<CONFIG:Debug>>:PATH=${_orl_usd_release_path};%PATH%>")

    # Drop any previously copied runtime DLLs so the executable directory
    # cannot shadow the debugger PATH.
    add_custom_command(TARGET ${target} POST_BUILD
        COMMAND ${CMAKE_COMMAND}
            -DDEST_DIR=$<TARGET_FILE_DIR:${target}>
            -P "${CMAKE_CURRENT_FUNCTION_LIST_DIR}/remove_copied_usd_runtime.cmake"
        COMMENT "Removing leftover copied OpenUSD runtime DLLs")
endfunction()

