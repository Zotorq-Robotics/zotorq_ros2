cmake_minimum_required(VERSION 3.12)
project(zotorq_msgs)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake_auto REQUIRED)

# 依赖从 package.xml 自动查找；生成消息必需的包标记为 REQUIRED，缺失时在配置阶段直接报错
ament_auto_find_build_dependencies(REQUIRED
  rosidl_default_generators
  std_msgs
  diagnostic_msgs
)
# zotorq_enum_generate 是纯 CMake 包，不再由 ament_auto 查找
find_package(zotorq_enum_generate 0.2 REQUIRED)

# config/*.yaml 生成 C++ 与 Python 枚举，与 zotorq_api 的做法相同
zotorq_enum_generate_api(
  CONFIG_DIR "${CMAKE_CURRENT_SOURCE_DIR}/config"
  OUTPUT_DIR "${CMAKE_CURRENT_BINARY_DIR}/generated"
)
zotorq_enum_generate_ament_install(
  OUTPUT_DIR "${CMAKE_CURRENT_BINARY_DIR}/generated"
)

file(GLOB_RECURSE MSG_FILES CONFIGURE_DEPENDS
  RELATIVE ${CMAKE_CURRENT_SOURCE_DIR} "msg/*.msg")

message(STATUS "Message files: ${MSG_FILES}")

rosidl_generate_interfaces(${PROJECT_NAME}
  ${MSG_FILES}
  DEPENDENCIES std_msgs diagnostic_msgs
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

# rosidl_default_runtime 只是 exec_depend，ament_auto_package 不会自动导出它
ament_export_dependencies(rosidl_default_runtime)
ament_auto_package()
