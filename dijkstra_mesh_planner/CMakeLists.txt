cmake_minimum_required(VERSION 3.16)
project(dijkstra_mesh_planner)

# DEFAULT RELEASE
if (NOT EXISTS ${CMAKE_BINARY_DIR}/CMakeCache.txt)
  if (NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Release" CACHE STRING "" FORCE)
  endif()
endif()

set(dependencies
  mbf_mesh_core
  mbf_msgs
  mbf_utility
  mesh_map
  nav_msgs
  pluginlib
  rclcpp
  lvr2
)

find_package(ament_cmake_ros REQUIRED)
foreach(dep IN LISTS dependencies)
  find_package(${dep} REQUIRED)
endforeach()

pluginlib_export_plugin_description_file(mbf_mesh_core dijkstra_mesh_planner.xml)

add_library(${PROJECT_NAME}
  src/dijkstra_mesh_planner.cpp
)
add_library(${PROJECT_NAME}::${PROJECT_NAME} ALIAS ${PROJECT_NAME})

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_compile_definitions(${PROJECT_NAME} PRIVATE "DIJKSTRA_MESH_PLANNER_BUILDING_LIBRARY")
target_link_libraries(${PROJECT_NAME} PUBLIC
  lvr2::lvr2
  ${mbf_mesh_core_TARGETS}
  ${mbf_msgs_TARGETS}
  ${mbf_utility_TARGETS}
  ${mesh_map_TARGETS}
  ${nav_msgs_TARGETS}
  ${pluginlib_TARGETS}
  ${rclcpp_TARGETS}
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

ament_export_include_directories(include)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(${dependencies})
ament_package()
