add_library(path_blending INTERFACE)

target_sources(path_blending INTERFACE
 ${CMAKE_CURRENT_LIST_DIR}/path_blending.c
)

target_include_directories(path_blending INTERFACE ${CMAKE_CURRENT_LIST_DIR})
