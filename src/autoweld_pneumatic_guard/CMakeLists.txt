cmake_minimum_required(VERSION 3.8)
project(autoweld_pneumatic_guard)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(std_srvs REQUIRED)

add_library(pneumatic_protocol src/pneumatic_protocol.cpp)
target_compile_features(pneumatic_protocol PUBLIC cxx_std_17)
target_include_directories(pneumatic_protocol PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

add_executable(pneumatic_guard_node src/pneumatic_guard_node.cpp)
target_compile_features(pneumatic_guard_node PUBLIC cxx_std_17)
target_link_libraries(pneumatic_guard_node pneumatic_protocol)
ament_target_dependencies(pneumatic_guard_node rclcpp rcl_interfaces std_srvs)

install(
  DIRECTORY include/
  DESTINATION include)

install(
  DIRECTORY config
  DESTINATION share/${PROJECT_NAME})

install(
  TARGETS pneumatic_protocol pneumatic_guard_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_pneumatic_protocol test/test_pneumatic_protocol.cpp)
  target_compile_features(test_pneumatic_protocol PUBLIC cxx_std_17)
  target_link_libraries(test_pneumatic_protocol pneumatic_protocol)
endif()

ament_package()
