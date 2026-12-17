cmake_minimum_required(VERSION 3.16)
project(mesh_map)

# DEFAULT RELEASE
if (NOT EXISTS ${CMAKE_BINARY_DIR}/CMakeCache.txt)
  if (NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Release" CACHE STRING "" FORCE)
  endif()
endif()

find_package(ament_cmake_ros REQUIRED)
# ROS Deps
set(dependencies
  geometry_msgs
  mesh_msgs
  mesh_msgs_conversions
  pluginlib
  rclcpp
  tf2
  tf2_geometry_msgs
  tf2_ros
  visualization_msgs
  std_msgs
  std_srvs
)
foreach(dep IN LISTS dependencies)
  find_package(${dep} REQUIRED)
endforeach()

find_package(lvr2 REQUIRED)
find_package(assimp REQUIRED)
# header-only parts of Boost (graph, optional, uuid)
find_package(Boost CONFIG REQUIRED)


add_library(${PROJECT_NAME}
  src/abstract_layer.cpp
  src/mesh_map.cpp
  src/util.cpp
  src/layer_manager.cpp
  src/timer.cpp
)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME} PUBLIC
  lvr2::lvr2
  assimp::assimp
  Boost::headers
  ${geometry_msgs_TARGETS}
  ${mesh_msgs_TARGETS}
  ${mesh_msgs_conversions_TARGETS}
  ${pluginlib_TARGETS}
  ${rclcpp_TARGETS}
  ${tf2_TARGETS}
  ${tf2_geometry_msgs_TARGETS}
  ${tf2_ros_TARGETS}
  ${visualization_msgs_TARGETS}
  ${std_msgs_TARGETS}
  ${std_srvs_TARGETS}
)
add_library(${PROJECT_NAME}::${PROJECT_NAME} ALIAS ${PROJECT_NAME})

install(DIRECTORY include/
  DESTINATION include
)

install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
)

if(BUILD_TESTING)
  # Add test lib with layer plugin(s)
  # -> Why a test plugin? Concrete plugin are available in the mesh_layers package.
  #    However, mesh_map cannot test_depend on it without introducing a circular dependency (on colcon pkg level, the build order would be unclear).
  add_library(${PROJECT_NAME}_test_layer_plugin
    test/layer_plugin.cpp
  )
  target_link_libraries(${PROJECT_NAME}_test_layer_plugin PUBLIC ${PROJECT_NAME} ${pluginlib_TARGETS})
  pluginlib_export_plugin_description_file(mesh_map test/layer_plugin.xml)
  install(TARGETS 
    ${PROJECT_NAME}_test_layer_plugin
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin
  )

  # add gtest tests
  # The test creates ROS nodes: run it in its own ROS_DOMAIN_ID so that parallel
  # test processes can't see each other's topics.
  ament_add_ros_isolated_gtest(${PROJECT_NAME}_mesh_map_test test/mesh_map_test.cpp)
  target_include_directories(${PROJECT_NAME}_mesh_map_test PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
  )
  target_link_libraries(${PROJECT_NAME}_mesh_map_test ${PROJECT_NAME})
endif()

ament_export_include_directories(include)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(${dependencies} lvr2 assimp Boost)
ament_package()
