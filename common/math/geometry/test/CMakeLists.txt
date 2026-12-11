add_subdirectory(src/intersection)
add_subdirectory(src/polygon)
add_subdirectory(src/solver)
add_subdirectory(src/spline)

ament_add_gtest(test_bounding_box src/test_bounding_box.cpp)
target_link_libraries(test_bounding_box geometry)

