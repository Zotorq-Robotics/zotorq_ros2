cmake_minimum_required(VERSION 3.12)
project(zotorq_enum_generate VERSION 0.2.0)

include(CMakePackageConfigHelpers)

install(
  PROGRAMS scripts/enum_generate.py
  DESTINATION share/${PROJECT_NAME}/scripts
)

install(
  FILES cmake/zotorq_enum_generate.cmake
  DESTINATION share/${PROJECT_NAME}/cmake
)

configure_package_config_file(
  cmake/zotorq_enum_generateConfig.cmake.in
  "${CMAKE_CURRENT_BINARY_DIR}/zotorq_enum_generateConfig.cmake"
  INSTALL_DESTINATION share/${PROJECT_NAME}/cmake
)

write_basic_package_version_file(
  "${CMAKE_CURRENT_BINARY_DIR}/zotorq_enum_generateConfigVersion.cmake"
  VERSION ${PROJECT_VERSION}
  COMPATIBILITY SameMajorVersion
)

install(
  FILES
    "${CMAKE_CURRENT_BINARY_DIR}/zotorq_enum_generateConfig.cmake"
    "${CMAKE_CURRENT_BINARY_DIR}/zotorq_enum_generateConfigVersion.cmake"
  DESTINATION share/${PROJECT_NAME}/cmake
)

