cmake_minimum_required(VERSION 3.8)
project(pode_touch_guard)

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
find_package(nav2_behaviors REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

# 검사 계산(ROS 없음)
add_library(pode_touch STATIC src/touch.cpp)
set_target_properties(pode_touch PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(pode_touch PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)

# controller 플러그인과 후진 동작 플러그인. pluginlib가 저마다 부르므로 라이브러리를 나눈다
foreach(kind controller behavior)
  if(kind STREQUAL "controller")
    add_library(pode_touch_guard_${kind} SHARED src/touch_shim.cpp)
  else()
    add_library(pode_touch_guard_${kind} SHARED src/touch_back_up.cpp)
  endif()
  target_include_directories(pode_touch_guard_${kind} PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
    ${nav2_core_INCLUDE_DIRS} ${nav2_behaviors_INCLUDE_DIRS})
  target_link_libraries(pode_touch_guard_${kind} PUBLIC
    pode_touch
    rclcpp::rclcpp
    rclcpp_lifecycle::rclcpp_lifecycle
    pluginlib::pluginlib
    nav2_util::nav2_util_core
    nav2_costmap_2d::nav2_costmap_2d_core
    nav2_costmap_2d::nav2_costmap_2d_client
    tf2_ros::tf2_ros
    ${geometry_msgs_TARGETS} ${nav_msgs_TARGETS} ${nav2_msgs_TARGETS})
endforeach()

pluginlib_export_plugin_description_file(nav2_core touch_guard_controller.xml)
pluginlib_export_plugin_description_file(nav2_core touch_guard_behavior.xml)

install(TARGETS pode_touch_guard_controller pode_touch_guard_behavior
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(FILES touch_guard_controller.xml touch_guard_behavior.xml DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_touch test/test_touch.cpp)
  target_link_libraries(test_touch pode_touch)
  # RPP는 pluginlib로 이름으로 불러온다(링크하지 않음)
  ament_add_gtest(test_touch_plugins test/test_touch_plugins.cpp TIMEOUT 180)
  target_link_libraries(test_touch_plugins pode_touch_guard_controller pode_touch_guard_behavior)
  # 지어내거나 녹화한 costmap을 같은 계산에 넣어 보는 도구(글자 줄 입력)
  add_executable(touch_replay test/touch_replay.cpp)
  target_link_libraries(touch_replay pode_touch)
endif()

ament_package()
