aux_source_directories(SOURCES "" .)
vor_add_executable(test_ascii_precision ${SOURCES})
target_link_libraries(test_ascii_precision geogram)
set_target_properties(test_ascii_precision PROPERTIES FOLDER "GEOGRAM/Tests")
