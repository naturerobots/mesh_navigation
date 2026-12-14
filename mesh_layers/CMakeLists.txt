cmake_minimum_required(VERSION 3.16)
project(mesh_layers)

# DEFAULT RELEASE
if (NOT EXISTS ${CMAKE_BINARY_DIR}/CMakeCache.txt)
  if (NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Release" CACHE STRING "" FORCE)
  endif()
endif()

set(dependencies
  mesh_map
  lvr2
  pluginlib
  rclcpp
  sensor_msgs
)

find_package(ament_cmake_ros REQUIRED)
foreach(dep IN LISTS dependencies)
  find_package(${dep} REQUIRED)
endforeach()
find_package(OpenMP REQUIRED)

pluginlib_export_plugin_description_file(mesh_map mesh_layers.xml)

add_library(${PROJECT_NAME}
  src/border_layer.cpp
  src/roughness_layer.cpp
  src/height_diff_layer.cpp
  src/inflation_layer.cpp
  src/steepness_layer.cpp
  src/ridge_layer.cpp
  src/clearance_layer.cpp
  src/combination_layer.cpp
  src/obstacle_layer.cpp
)
add_library(${PROJECT_NAME}::${PROJECT_NAME} ALIAS ${PROJECT_NAME})

target_compile_features(${PROJECT_NAME} PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_definitions(${PROJECT_NAME} PRIVATE "MESH_LAYERS_BUILDING_LIBRARY")
target_link_libraries(${PROJECT_NAME} PUBLIC
  lvr2::lvr2
  ${mesh_map_TARGETS}
  ${pluginlib_TARGETS}
  ${rclcpp_TARGETS}
  ${sensor_msgs_TARGETS}
)
target_link_libraries(${PROJECT_NAME} PRIVATE
  OpenMP::OpenMP_CXX
)

install(DIRECTORY include/
  DESTINATION include
)

install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

if (BUILD_TESTING)
  # Add GTest tests (pure algorithm tests, no ROS nodes involved)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(${PROJECT_NAME}_inflation_layer_test test/inflation_layer_test.cpp)
  target_link_libraries(${PROJECT_NAME}_inflation_layer_test ${PROJECT_NAME})
endif()

ament_export_include_directories(include)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(${dependencies})
ament_package()
