cmake_minimum_required(VERSION 3.16)
project(mesh_controller)

# DEFAULT RELEASE
if (NOT EXISTS ${CMAKE_BINARY_DIR}/CMakeCache.txt)
  if (NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Release" CACHE STRING "" FORCE)
  endif()
endif()

set(dependencies
  example_interfaces
  mbf_mesh_core
  mbf_msgs
  mbf_utility
  mesh_map
  pluginlib
  rclcpp
  tf2_geometry_msgs
  visualization_msgs
  lvr2
)

find_package(ament_cmake_ros REQUIRED)
foreach(dep IN LISTS dependencies)
  find_package(${dep} REQUIRED)
endforeach()

pluginlib_export_plugin_description_file(mbf_mesh_core mesh_controller.xml)

add_library(${PROJECT_NAME}
  src/mesh_controller.cpp
)
add_library(${PROJECT_NAME}::${PROJECT_NAME} ALIAS ${PROJECT_NAME})

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_compile_definitions(${PROJECT_NAME} PRIVATE "MESH_CONTROLLER_BUILDING_LIBRARY")
target_link_libraries(${PROJECT_NAME} PUBLIC
  lvr2::lvr2
  ${example_interfaces_TARGETS}
  ${mbf_mesh_core_TARGETS}
  ${mbf_msgs_TARGETS}
  ${mbf_utility_TARGETS}
  ${mesh_map_TARGETS}
  ${pluginlib_TARGETS}
  ${rclcpp_TARGETS}
  ${tf2_geometry_msgs_TARGETS}
  ${visualization_msgs_TARGETS}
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
