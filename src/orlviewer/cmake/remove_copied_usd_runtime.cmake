if(NOT DEFINED DEST_DIR)
    message(FATAL_ERROR "remove_copied_usd_runtime.cmake needs DEST_DIR")
endif()

file(GLOB _copied_dlls
    "${DEST_DIR}/usd_*.dll"
    "${DEST_DIR}/tbb12.dll"
    "${DEST_DIR}/tbb12_debug.dll"
    "${DEST_DIR}/tbbmalloc.dll"
    "${DEST_DIR}/tbbmalloc_debug.dll")
if(_copied_dlls)
    file(REMOVE ${_copied_dlls})
endif()

file(GLOB _leftover_dlls
    "${DEST_DIR}/usd_*.dll"
    "${DEST_DIR}/tbb12.dll"
    "${DEST_DIR}/tbb12_debug.dll"
    "${DEST_DIR}/tbbmalloc.dll"
    "${DEST_DIR}/tbbmalloc_debug.dll")
if(_leftover_dlls)
    message(FATAL_ERROR
        "Could not remove copied USD/TBB DLLs from ${DEST_DIR}. "
        "Stop the running viewer and rebuild so PATH can select the vcpkg binaries.")
endif()
