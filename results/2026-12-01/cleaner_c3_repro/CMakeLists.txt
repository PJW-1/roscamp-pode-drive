# 기준 3 원인 재현 도구: 플러그인의 wall_geometry.cpp를 고치지 않고 그대로 함께 컴파일한다.
# cmake -S <이 폴더> -B ~/gg_build/cleaner_c3/repro && cmake --build ~/gg_build/cleaner_c3/repro
cmake_minimum_required(VERSION 3.8)
project(cleaner_c3_repro CXX)
set(CMAKE_CXX_STANDARD 17)
add_compile_options(-Wall -Wextra)

find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_map_server REQUIRED)

set(PKG ${CMAKE_CURRENT_SOURCE_DIR}/../../../pode/pode_follow_wall)
add_executable(repro repro.cpp ${PKG}/src/wall_geometry.cpp)
target_include_directories(repro PRIVATE ${PKG}/include)
if(TARGET nav2_map_server::map_io)
  target_link_libraries(repro nav2_map_server::map_io)
else()
  target_include_directories(repro PRIVATE ${nav2_map_server_INCLUDE_DIRS})
  target_link_libraries(repro ${nav2_map_server_LIBRARIES})
endif()
target_link_libraries(repro ${nav_msgs_TARGETS} ${geometry_msgs_TARGETS})
