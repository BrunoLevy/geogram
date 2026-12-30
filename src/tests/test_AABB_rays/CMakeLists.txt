aux_source_directories(SOURCES "" .)
vor_add_executable(test_AABB_rays ${SOURCES})
target_link_libraries(test_AABB_rays geogram)
set_target_properties(test_AABB_rays PROPERTIES FOLDER "GEOGRAM/Tests")
