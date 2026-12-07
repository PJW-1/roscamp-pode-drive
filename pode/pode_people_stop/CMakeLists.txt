cmake_minimum_required(VERSION 3.8)
project(pode_people_stop)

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
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(fleet_interfaces REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(vision_msgs REQUIRED)

# 규칙(ROS 없음): 띠 · 거리 · 시각, 비전 종류 게이트
add_library(pode_people_rule STATIC src/people_rule.cpp src/vision_gate.cpp)
set_target_properties(pode_people_rule PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(pode_people_rule PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)

# controller 플러그인
add_library(pode_people_stop_plugin SHARED src/people_stop.cpp)
target_include_directories(pode_people_stop_plugin PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
  ${nav2_core_INCLUDE_DIRS})
target_link_libraries(pode_people_stop_plugin PUBLIC
  pode_people_rule
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  pluginlib::pluginlib
  nav2_util::nav2_util_core
  nav2_costmap_2d::nav2_costmap_2d_core
  tf2::tf2
  tf2_ros::tf2_ros
  ${geometry_msgs_TARGETS} ${nav_msgs_TARGETS} ${sensor_msgs_TARGETS} ${std_msgs_TARGETS}
  ${fleet_interfaces_TARGETS} ${vision_msgs_TARGETS})

pluginlib_export_plugin_description_file(nav2_core people_stop_plugin.xml)

# 행동 트리 조건 PeopleWaitCapped(bt_navigator plugin_lib_names로 읽는다, 상한을 켰을 때만)
add_library(pode_people_wait_capped_bt_node SHARED src/people_wait_capped_condition.cpp)
target_compile_definitions(pode_people_wait_capped_bt_node PRIVATE BT_PLUGIN_EXPORT)
target_include_directories(pode_people_wait_capped_bt_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(pode_people_wait_capped_bt_node PUBLIC
  behaviortree_cpp::behaviortree_cpp rclcpp::rclcpp ${std_msgs_TARGETS})

install(TARGETS pode_people_rule pode_people_stop_plugin pode_people_wait_capped_bt_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(FILES people_stop_plugin.xml DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_people_rule test/test_people_rule.cpp TIMEOUT 60)
  target_link_libraries(test_people_rule pode_people_rule)
  ament_add_gtest(test_vision_gate test/test_vision_gate.cpp TIMEOUT 60)
  target_link_libraries(test_vision_gate pode_people_rule)
  ament_add_gtest(test_people_stop test/test_people_stop.cpp TIMEOUT 60)
  target_link_libraries(test_people_stop pode_people_stop_plugin)
  # 상한 트리: 저장소의 트리 파일에 launch와 같은 함수(pode_nav_params.tree_with_people_cap)로 문을 넣은 사본
  find_package(nav2_msgs REQUIRED)
  set(NAV_CONFIG_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../pode_nav_config)
  set(CAP_DIR ${CMAKE_CURRENT_BINARY_DIR}/cap_trees)
  set(CAP_TREES)
  foreach(tree navigate_to_pose_w_replanning_and_recovery_goal.xml
      navigate_to_pose_w_replanning_and_recovery_goal_keep.xml)
    add_custom_command(OUTPUT ${CAP_DIR}/${tree}
      COMMAND ${CMAKE_COMMAND} -E make_directory ${CAP_DIR}
      COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/test/make_cap_tree.py
        ${NAV_CONFIG_DIR}/launch ${NAV_CONFIG_DIR}/bt/${tree} ${CAP_DIR}/${tree}
      DEPENDS ${NAV_CONFIG_DIR}/bt/${tree} ${NAV_CONFIG_DIR}/launch/pode_nav_params.py
        test/make_cap_tree.py)
    list(APPEND CAP_TREES ${CAP_DIR}/${tree})
  endforeach()
  add_custom_target(pode_people_cap_trees ALL DEPENDS ${CAP_TREES})
  ament_add_gtest(test_people_wait_capped test/test_people_wait_capped.cpp
    src/people_wait_capped_condition.cpp TIMEOUT 120)
  target_compile_definitions(test_people_wait_capped PRIVATE
    BT_DIR="${NAV_CONFIG_DIR}/bt" CAP_DIR="${CAP_DIR}")
  target_include_directories(test_people_wait_capped PRIVATE include)
  target_link_libraries(test_people_wait_capped behaviortree_cpp::behaviortree_cpp rclcpp::rclcpp
    ${std_msgs_TARGETS} ${nav2_msgs_TARGETS})
  add_dependencies(test_people_wait_capped pode_people_cap_trees)
endif()

ament_package()
