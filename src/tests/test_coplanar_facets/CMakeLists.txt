aux_source_directories(SOURCES "" .)
vor_add_executable(test_coplanar_facets ${SOURCES})
target_link_libraries(test_coplanar_facets geogram)
set_target_properties(test_coplanar_facets PROPERTIES FOLDER "GEOGRAM/Tests")
