cmake_minimum_required(VERSION 3.12)
project(zotorq_api)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake_auto REQUIRED)

# 依赖从 package.xml 自动查找；生成接口与枚举必需的包标记为 REQUIRED，缺失时在配置阶段直接报错
ament_auto_find_build_dependencies(REQUIRED
  rosidl_default_generators
  zotorq_msgs
)
# zotorq_enum_generate 是纯 CMake 包，不再由 ament_auto 查找
find_package(zotorq_enum_generate 0.2 REQUIRED)

set(ENUMS_GENERATED_DIR "${CMAKE_CURRENT_BINARY_DIR}/generated")

zotorq_enum_generate_api(
  CONFIG_DIR "${CMAKE_CURRENT_SOURCE_DIR}/config"
  OUTPUT_DIR "${ENUMS_GENERATED_DIR}"
)
zotorq_enum_generate_ament_install(
  OUTPUT_DIR "${ENUMS_GENERATED_DIR}"
)

file(GLOB_RECURSE SRV_FILES CONFIGURE_DEPENDS
  RELATIVE ${CMAKE_CURRENT_SOURCE_DIR} "srv/*.srv")

message(STATUS "Service files: ${SRV_FILES}")

rosidl_generate_interfaces(${PROJECT_NAME}
  ${SRV_FILES}
  DEPENDENCIES zotorq_msgs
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
