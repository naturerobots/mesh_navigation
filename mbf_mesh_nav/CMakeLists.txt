cmake_minimum_required(VERSION 3.16)
project(mbf_mesh_nav)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

# DEFAULT RELEASE
if (NOT EXISTS ${CMAKE_BINARY_DIR}/CMakeCache.txt)
  if (NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Release" CACHE STRING "" FORCE)
  endif()
endif()

find_package(ament_cmake_ros REQUIRED)

set(dependencies
  geometry_msgs
  mbf_abstract_nav
  mbf_abstract_core
  mbf_simple_nav
  mbf_simple_core
  mbf_mesh_core
  mbf_msgs
  mbf_utility
  mesh_map
  nav_msgs
  pluginlib
  rclcpp
  std_srvs
  tf2_ros
  lvr2
)

foreach(dep IN LISTS dependencies)
  find_package(${dep} REQUIRED)
endforeach()

add_library(mbf_mesh_server
  src/mesh_controller_execution.cpp
  src/mesh_navigation_server.cpp
  src/mesh_plugin_factory_set.cpp
  src/mesh_planner_execution.cpp
  src/mesh_recovery_execution.cpp
)
add_library(${PROJECT_NAME}::mbf_mesh_server ALIAS mbf_mesh_server)

target_include_directories(mbf_mesh_server PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(mbf_mesh_server PUBLIC
  lvr2::lvr2
  ${geometry_msgs_TARGETS}
  ${mbf_abstract_nav_TARGETS}
  ${mbf_abstract_core_TARGETS}
  ${mbf_simple_nav_TARGETS}
  ${mbf_simple_core_TARGETS}
  ${mbf_mesh_core_TARGETS}
  ${mbf_msgs_TARGETS}
  ${mbf_utility_TARGETS}
  ${mesh_map_TARGETS}
  ${nav_msgs_TARGETS}
  ${pluginlib_TARGETS}
  ${rclcpp_TARGETS}
  ${std_srvs_TARGETS}
)

add_executable(${PROJECT_NAME} src/mbf_mesh_nav.cpp)
target_link_libraries(${PROJECT_NAME} PRIVATE
  mbf_mesh_server
  ${tf2_ros_TARGETS}
)

install(DIRECTORY include/
  DESTINATION include
)

install(TARGETS mbf_mesh_server
  EXPORT export_${PROJECT_NAME}
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS ${PROJECT_NAME}
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

ament_export_include_directories(include)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(${dependencies})
ament_package()
