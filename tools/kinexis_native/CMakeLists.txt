# Opt-in bridge to real libslic3r paths; no changes to normal GUI/export behavior.
add_subdirectory(../kinexis_sim ${CMAKE_CURRENT_BINARY_DIR}/simulation)
add_executable(kinexis-native-infill native_infill.cpp object_source.cpp stl_source.cpp motion_csv.cpp)
target_link_libraries(kinexis-native-infill PRIVATE libslic3r kinexis_bed)
if(WIN32)
    prusaslicer_copy_dlls(kinexis-native-infill)
endif()
find_package(Python3 COMPONENTS Interpreter)
if(Python3_Interpreter_FOUND)
    add_test(NAME native-infill-transition COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/check_native.py $<TARGET_FILE:kinexis-native-infill>)
    set_tests_properties(native-infill-transition PROPERTIES TIMEOUT 120)
endif()
