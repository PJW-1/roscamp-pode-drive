cmake_minimum_required(VERSION 3.8)
project(pode_goal_relax)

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

# global planner 플러그인
add_library(pode_goal_relax_plugin SHARED src/goal_relax_planner.cpp)
target_include_directories(pode_goal_relax_plugin PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
  ${nav2_core_INCLUDE_DIRS})
target_link_libraries(pode_goal_relax_plugin PUBLIC
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  pluginlib::pluginlib
  nav2_util::nav2_util_core
  nav2_costmap_2d::nav2_costmap_2d_core
  ${geometry_msgs_TARGETS} ${nav_msgs_TARGETS})

pluginlib_export_plugin_description_file(nav2_core goal_relax_plugin.xml)

install(TARGETS pode_goal_relax_plugin
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(FILES goal_relax_plugin.xml DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  # 시험 전용 가짜 planner: BUILD_TESTING일 때만 만들고 등록한다(이름으로 불러오는 길까지 시험)
  add_library(pode_goal_relax_test_fake SHARED test/fake_inner_planner.cpp)
  target_include_directories(pode_goal_relax_test_fake PRIVATE ${nav2_core_INCLUDE_DIRS})
  target_link_libraries(pode_goal_relax_test_fake PRIVATE
    rclcpp::rclcpp rclcpp_lifecycle::rclcpp_lifecycle pluginlib::pluginlib
    nav2_util::nav2_util_core nav2_costmap_2d::nav2_costmap_2d_core)
  pluginlib_export_plugin_description_file(nav2_core test/fake_inner_plugin.xml)
  install(TARGETS pode_goal_relax_test_fake LIBRARY DESTINATION lib)

  ament_add_gtest(test_goal_relax test/test_goal_relax.cpp TIMEOUT 60)
  target_link_libraries(test_goal_relax pode_goal_relax_plugin)
endif()

ament_package()
