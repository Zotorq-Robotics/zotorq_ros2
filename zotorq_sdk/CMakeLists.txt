cmake_minimum_required(VERSION 3.12)
project(zotorq_sdk)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(zotorq_api REQUIRED)
find_package(zotorq_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_msgs REQUIRED)

# C++ 客户端封装库（include/zotorq_sdk 与 src/）
add_library(zotorq_sdk SHARED src/call_client.cpp src/sport_client.cpp)
target_include_directories(zotorq_sdk PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${zotorq_api_INCLUDE_DIRS})
target_compile_features(zotorq_sdk PUBLIC cxx_std_17)
ament_target_dependencies(zotorq_sdk rclcpp zotorq_api zotorq_msgs)

install(TARGETS zotorq_sdk EXPORT export_zotorq_sdk
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
ament_export_targets(export_zotorq_sdk HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_dependencies(rclcpp zotorq_api zotorq_msgs)

# Python 客户端封装库（zotorq_sdk/ 目录）
ament_python_install_package(${PROJECT_NAME})

# C++ 示例（examples/cpp/），可执行文件名带 _cpp 后缀以与 Python 示例区分
foreach(name IN ITEMS read_state state_monitor sport_walk switch_policy walk_switch_policy
                      perception_monitor)
  add_executable(${name}_cpp examples/cpp/${name}.cpp)
  target_compile_features(${name}_cpp PRIVATE cxx_std_17)
  target_include_directories(${name}_cpp PRIVATE ${zotorq_api_INCLUDE_DIRS})
  target_link_libraries(${name}_cpp zotorq_sdk)
  ament_target_dependencies(${name}_cpp
    rclcpp zotorq_api zotorq_msgs sensor_msgs nav_msgs tf2_msgs)
  install(TARGETS ${name}_cpp DESTINATION lib/${PROJECT_NAME})
endforeach()

# Python 示例（examples/python/）
install(PROGRAMS examples/python/read_state.py
  DESTINATION lib/${PROJECT_NAME} RENAME read_state)
install(PROGRAMS examples/python/state_monitor.py
  DESTINATION lib/${PROJECT_NAME} RENAME state_monitor)
install(PROGRAMS examples/python/sport_walk.py
  DESTINATION lib/${PROJECT_NAME} RENAME sport_walk)
install(PROGRAMS examples/python/switch_policy.py
  DESTINATION lib/${PROJECT_NAME} RENAME switch_policy)
install(PROGRAMS examples/python/walk_switch_policy.py
  DESTINATION lib/${PROJECT_NAME} RENAME walk_switch_policy)
install(PROGRAMS examples/python/perception_monitor.py
  DESTINATION lib/${PROJECT_NAME} RENAME perception_monitor)
install(PROGRAMS examples/python/cmd_vel_bridge.py
  DESTINATION lib/${PROJECT_NAME} RENAME cmd_vel_bridge)

# 对外发布的源码不带 test/
if(BUILD_TESTING AND IS_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/test)
  find_package(ament_cmake_pytest REQUIRED)
  # 以独立进程运行的用例同时覆盖 C++ 示例
  ament_add_pytest_test(test_perception_monitor test/test_perception_monitor.py TIMEOUT 60
    ENV PERCEPTION_MONITOR_CPP=$<TARGET_FILE:perception_monitor_cpp>)
  ament_add_pytest_test(test_state_monitor test/test_state_monitor.py TIMEOUT 60
    ENV STATE_MONITOR_CPP=$<TARGET_FILE:state_monitor_cpp>)
  ament_add_pytest_test(test_sport_walk test/test_sport_walk.py TIMEOUT 60
    ENV SPORT_WALK_CPP=$<TARGET_FILE:sport_walk_cpp>)
  ament_add_pytest_test(test_switch_policy test/test_switch_policy.py TIMEOUT 60)
  ament_add_pytest_test(test_cmd_vel_bridge test/test_cmd_vel_bridge.py TIMEOUT 90)
  ament_add_pytest_test(test_walk_switch_policy test/test_walk_switch_policy.py TIMEOUT 180
    ENV WALK_SWITCH_POLICY_CPP=$<TARGET_FILE:walk_switch_policy_cpp>)
endif()

ament_package()
