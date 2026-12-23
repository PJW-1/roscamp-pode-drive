cmake_minimum_required(VERSION 3.8)
project(pode_closing_guard)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(pluginlib REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_util REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

# 다가옴 판정과 비키기 계획(ROS 없음)
add_library(pode_closing_core STATIC src/closing_guard.cpp src/dodge.cpp src/guard_board.cpp)
set_target_properties(pode_closing_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(pode_closing_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)

# 플러그인 둘(controller shim, progress checker)은 한 라이브러리에 둔다: 막기 상태판(GuardBoard)을 함께 본다
add_library(pode_closing_guard_plugin SHARED src/closing_guard_shim.cpp src/guard_progress_checker.cpp)
target_include_directories(pode_closing_guard_plugin PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
  ${nav2_core_INCLUDE_DIRS})
target_link_libraries(pode_closing_guard_plugin PUBLIC
  pode_closing_core
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  pluginlib::pluginlib
  nav2_util::nav2_util_core
  nav2_costmap_2d::nav2_costmap_2d_core
  tf2::tf2
  tf2_ros::tf2_ros
  ${geometry_msgs_TARGETS} ${nav_msgs_TARGETS} ${sensor_msgs_TARGETS} ${std_msgs_TARGETS})

pluginlib_export_plugin_description_file(nav2_core closing_guard_plugin.xml)

install(TARGETS pode_closing_guard_plugin
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(FILES closing_guard_plugin.xml DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(yaml_cpp_vendor REQUIRED)
  find_package(yaml-cpp REQUIRED)
  ament_add_gtest(test_closing_guard test/test_closing_guard.cpp)
  target_link_libraries(test_closing_guard pode_closing_core yaml-cpp::yaml-cpp)
  target_compile_definitions(test_closing_guard PRIVATE
    CLOSING_FIXTURE="${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures/closing/closing_cases.json"
    CLOSING_VARIANTS_FIXTURE="${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures/closing/closing_cases_variants.json")
  ament_add_gtest(test_dodge test/test_dodge.cpp)
  target_link_libraries(test_dodge pode_closing_core)
  ament_add_gtest(test_closing_guard_shim test/test_closing_guard_shim.cpp TIMEOUT 180)
  target_link_libraries(test_closing_guard_shim pode_closing_guard_plugin)
endif()

ament_package()
