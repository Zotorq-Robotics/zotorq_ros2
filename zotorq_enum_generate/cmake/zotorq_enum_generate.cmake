# Copyright 2026 Zotorq Robotics
#
# Reusable helper to generate C++ and Python enums from YAML definition files.
#
# This module is build-system agnostic: generation does not depend on ament or
# catkin.  Use zotorq_enum_generate() or zotorq_enum_generate_api() to generate
# files, then install/export them with the adapter for your build system.
#
# ROS 2 (ament_cmake):
#
#   find_package(zotorq_enum_generate 0.2 REQUIRED)
#   zotorq_enum_generate_api(
#     CONFIG_DIR  ${CMAKE_CURRENT_SOURCE_DIR}/config
#     OUTPUT_DIR  ${CMAKE_CURRENT_BINARY_DIR}/generated
#   )
#   zotorq_enum_generate_ament_install(
#     OUTPUT_DIR ${CMAKE_CURRENT_BINARY_DIR}/generated
#   )
#
# ROS 1 (catkin):
#
#   find_package(zotorq_enum_generate 0.2 REQUIRED)
#   zotorq_enum_generate_api(
#     CONFIG_DIR  ${CMAKE_CURRENT_SOURCE_DIR}/config
#     OUTPUT_DIR  ${CMAKE_CURRENT_BINARY_DIR}/generated
#   )
#   zotorq_enum_generate_catkin_install(
#     OUTPUT_DIR ${CMAKE_CURRENT_BINARY_DIR}/generated
#   )
#
# Single-file mode (caller manages installation):
#
#   zotorq_enum_generate(
#     YAML            ${CMAKE_CURRENT_SOURCE_DIR}/config/api_enums.yaml
#     CPP_OUTPUT      ${CMAKE_CURRENT_SOURCE_DIR}/include/<pkg>/api_enums.hpp
#     PY_PACKAGE_DIR  ${CMAKE_CURRENT_SOURCE_DIR}/<pkg>_enums
#     NAMESPACE       zotorq_enums           # optional, overrides the YAML value
#     CHECK                                  # optional, fail instead of writing
#   )

function(zotorq_enum_generate)
  cmake_parse_arguments(
    ARG
    "CHECK"
    "YAML;CPP_OUTPUT;PY_PACKAGE_DIR;NAMESPACE"
    ""
    ${ARGN})

  if(ARG_UNPARSED_ARGUMENTS)
    message(FATAL_ERROR
      "zotorq_enum_generate() called with unused arguments: ${ARG_UNPARSED_ARGUMENTS}")
  endif()

  if(NOT ARG_YAML)
    message(FATAL_ERROR "zotorq_enum_generate() requires the YAML argument")
  endif()
  if(NOT ARG_CPP_OUTPUT AND NOT ARG_PY_PACKAGE_DIR)
    message(FATAL_ERROR
      "zotorq_enum_generate() requires at least one of CPP_OUTPUT or PY_PACKAGE_DIR")
  endif()
  if(NOT EXISTS "${ARG_YAML}")
    message(FATAL_ERROR
      "zotorq_enum_generate() input file '${ARG_YAML}' does not exist")
  endif()

  find_package(Python3 REQUIRED COMPONENTS Interpreter)

  get_filename_component(
    _generator
    "${zotorq_enum_generate_DIR}/../scripts/enum_generate.py"
    ABSOLUTE)

  set(_args --input "${ARG_YAML}")
  if(ARG_CPP_OUTPUT)
    list(APPEND _args --cpp-out "${ARG_CPP_OUTPUT}")
  endif()
  if(ARG_PY_PACKAGE_DIR)
    list(APPEND _args --py-package-dir "${ARG_PY_PACKAGE_DIR}")
  endif()
  if(ARG_NAMESPACE)
    list(APPEND _args --namespace "${ARG_NAMESPACE}")
  endif()
  if(ARG_CHECK)
    list(APPEND _args --check)
  endif()
  list(APPEND _args --quiet)

  execute_process(
    COMMAND "${Python3_EXECUTABLE}" "${_generator}" ${_args}
    RESULT_VARIABLE _result)
  if(NOT _result EQUAL 0)
    message(FATAL_ERROR
      "zotorq_enum_generate() failed with exit code ${_result} while processing "
      "'${ARG_YAML}'")
  endif()

  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${ARG_YAML}")
endfunction()


# Pure generation: run the generator for every *.yaml in CONFIG_DIR and expose
# the generated files through the INTERFACE target zotorq_enum_generated.
# Installation and build-system export are handled by *_ament_install() or
# *_catkin_install().
#
#   zotorq_enum_generate_api(
#     CONFIG_DIR  ${CMAKE_CURRENT_SOURCE_DIR}/config
#     OUTPUT_DIR  ${CMAKE_CURRENT_BINARY_DIR}/generated
#     [CHECK]
#   )
macro(zotorq_enum_generate_api)
  cmake_parse_arguments(_ZEG "CHECK" "CONFIG_DIR;OUTPUT_DIR" "" ${ARGN})

  if(_ZEG_UNPARSED_ARGUMENTS)
    message(FATAL_ERROR
      "zotorq_enum_generate_api() unused arguments: ${_ZEG_UNPARSED_ARGUMENTS}")
  endif()
  if(NOT _ZEG_CONFIG_DIR OR NOT _ZEG_OUTPUT_DIR)
    message(FATAL_ERROR
      "zotorq_enum_generate_api() requires both CONFIG_DIR and OUTPUT_DIR")
  endif()
  if(NOT IS_DIRECTORY "${_ZEG_CONFIG_DIR}")
    message(FATAL_ERROR
      "zotorq_enum_generate_api() config dir '${_ZEG_CONFIG_DIR}' does not exist")
  endif()

  find_package(Python3 REQUIRED COMPONENTS Interpreter)

  file(GLOB _zeg_yamls CONFIGURE_DEPENDS "${_ZEG_CONFIG_DIR}/*.yaml")
  if(NOT _zeg_yamls)
    message(FATAL_ERROR
      "zotorq_enum_generate_api() found no *.yaml in '${_ZEG_CONFIG_DIR}'")
  endif()
  foreach(_zeg_yaml IN LISTS _zeg_yamls)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${_zeg_yaml}")
  endforeach()

  get_filename_component(
    _zeg_generator
    "${zotorq_enum_generate_DIR}/../scripts/enum_generate.py"
    ABSOLUTE)
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${_zeg_generator}")

  set(_zeg_manifest "${_ZEG_OUTPUT_DIR}/enums_manifest.cmake")
  set(_zeg_args
    --config-dir "${_ZEG_CONFIG_DIR}"
    --cpp-out-root "${_ZEG_OUTPUT_DIR}/include"
    --py-out-root "${_ZEG_OUTPUT_DIR}/python"
    --cmake-manifest "${_zeg_manifest}"
    --parent-namespace "${PROJECT_NAME}"
    --quiet)
  if(_ZEG_CHECK)
    list(APPEND _zeg_args --check)
  endif()

  execute_process(
    COMMAND "${Python3_EXECUTABLE}" "${_zeg_generator}" ${_zeg_args}
    RESULT_VARIABLE _zeg_result)
  if(NOT _zeg_result EQUAL 0)
    message(FATAL_ERROR
      "zotorq_enum_generate_api() failed with exit code ${_zeg_result}")
  endif()

  include("${_zeg_manifest}")

  # Outputs recorded by the generator (enums_manifest.cmake) and output roots
  # for the install adapters below.
  set(ZOTORQ_ENUM_GENERATED_DIR "${_ZEG_OUTPUT_DIR}")
  set(ZOTORQ_ENUM_GENERATED_INCLUDE_DIR "${_ZEG_OUTPUT_DIR}/include")
  set(ZOTORQ_ENUM_GENERATED_PYTHON_DIR "${_ZEG_OUTPUT_DIR}/python")

  # The generated headers require C++17 (nested namespaces, std::optional,
  # std::string_view). Bundle the include directory and that requirement into a
  # single interface target so a consumer cannot pick up the headers without the
  # language standard.
  if(NOT TARGET zotorq_enum_generated)
    add_library(zotorq_enum_generated INTERFACE)
    target_compile_features(zotorq_enum_generated INTERFACE cxx_std_17)
  endif()
  target_include_directories(zotorq_enum_generated INTERFACE "${_ZEG_OUTPUT_DIR}/include")
endmacro()


# Install/export generated files in an ament_cmake (ROS 2) package.
#
#   zotorq_enum_generate_ament_install(OUTPUT_DIR ${CMAKE_CURRENT_BINARY_DIR}/generated)
macro(zotorq_enum_generate_ament_install)
  cmake_parse_arguments(_ZEG_AMENT "" "OUTPUT_DIR" "" ${ARGN})

  if(_ZEG_AMENT_UNPARSED_ARGUMENTS)
    message(FATAL_ERROR
      "zotorq_enum_generate_ament_install() unused arguments: "
      "${_ZEG_AMENT_UNPARSED_ARGUMENTS}")
  endif()
  if(NOT _ZEG_AMENT_OUTPUT_DIR)
    if(DEFINED ZOTORQ_ENUM_GENERATED_DIR)
      set(_ZEG_AMENT_OUTPUT_DIR "${ZOTORQ_ENUM_GENERATED_DIR}")
    else()
      message(FATAL_ERROR
        "zotorq_enum_generate_ament_install() requires OUTPUT_DIR")
    endif()
  endif()
  if(NOT EXISTS "${_ZEG_AMENT_OUTPUT_DIR}/include")
    message(FATAL_ERROR
      "zotorq_enum_generate_ament_install() include directory "
      "'${_ZEG_AMENT_OUTPUT_DIR}/include' does not exist; call "
      "zotorq_enum_generate_api() first")
  endif()
  if(NOT COMMAND ament_export_include_directories)
    message(FATAL_ERROR
      "zotorq_enum_generate_ament_install() requires an ament_cmake project")
  endif()

  install(DIRECTORY "${_ZEG_AMENT_OUTPUT_DIR}/include/" DESTINATION include)
  ament_export_include_directories(include)

  if(EXISTS "${_ZEG_AMENT_OUTPUT_DIR}/python")
    find_package(ament_cmake_python REQUIRED)
    # The Python tree mirrors the C++ namespaces: <package>/<namespace>/<module>.py.
    # Installing it as a directory keeps the parent package (created by
    # rosidl_generator_py) intact, so both can live in the same site-packages dir.
    _ament_cmake_python_register_environment_hook()
    install(
      DIRECTORY "${_ZEG_AMENT_OUTPUT_DIR}/python/"
      DESTINATION "${PYTHON_INSTALL_DIR}")
  endif()
endmacro()


# Install generated files in a catkin (ROS 1) package.
# Generated headers and Python packages are placed the same way as generated
# message headers/modules: in devel space under ${CATKIN_DEVEL_PREFIX} and in
# install space under ${CATKIN_GLOBAL_INCLUDE_DESTINATION} /
# ${CATKIN_GLOBAL_PYTHON_DESTINATION}.  The parent Python package's __init__.py
# is not part of the generated tree, so it does not overwrite genpy's package.
#
#   zotorq_enum_generate_catkin_install(OUTPUT_DIR ${CMAKE_CURRENT_BINARY_DIR}/generated)
macro(zotorq_enum_generate_catkin_install)
  cmake_parse_arguments(_ZEG_CATKIN "" "OUTPUT_DIR" "" ${ARGN})

  if(_ZEG_CATKIN_UNPARSED_ARGUMENTS)
    message(FATAL_ERROR
      "zotorq_enum_generate_catkin_install() unused arguments: "
      "${_ZEG_CATKIN_UNPARSED_ARGUMENTS}")
  endif()
  if(NOT _ZEG_CATKIN_OUTPUT_DIR)
    if(DEFINED ZOTORQ_ENUM_GENERATED_DIR)
      set(_ZEG_CATKIN_OUTPUT_DIR "${ZOTORQ_ENUM_GENERATED_DIR}")
    else()
      message(FATAL_ERROR
        "zotorq_enum_generate_catkin_install() requires OUTPUT_DIR")
    endif()
  endif()
  if(NOT EXISTS "${_ZEG_CATKIN_OUTPUT_DIR}/include")
    message(FATAL_ERROR
      "zotorq_enum_generate_catkin_install() include directory "
      "'${_ZEG_CATKIN_OUTPUT_DIR}/include' does not exist; call "
      "zotorq_enum_generate_api() first")
  endif()
  if(NOT DEFINED CATKIN_DEVEL_PREFIX
      OR NOT DEFINED CATKIN_GLOBAL_INCLUDE_DESTINATION
      OR NOT DEFINED CATKIN_GLOBAL_PYTHON_DESTINATION)
    message(FATAL_ERROR
      "zotorq_enum_generate_catkin_install() requires a catkin package "
      "(call find_package(catkin REQUIRED ...) and catkin_package() first)")
  endif()

  # Devel space: make headers and Python modules importable without install.
  file(COPY
    "${_ZEG_CATKIN_OUTPUT_DIR}/include/"
    DESTINATION "${CATKIN_DEVEL_PREFIX}/${CATKIN_GLOBAL_INCLUDE_DESTINATION}")

  # Install space.
  install(
    DIRECTORY "${_ZEG_CATKIN_OUTPUT_DIR}/include/"
    DESTINATION "${CATKIN_GLOBAL_INCLUDE_DESTINATION}")

  if(EXISTS "${_ZEG_CATKIN_OUTPUT_DIR}/python")
    file(COPY
      "${_ZEG_CATKIN_OUTPUT_DIR}/python/"
      DESTINATION "${CATKIN_DEVEL_PREFIX}/${CATKIN_GLOBAL_PYTHON_DESTINATION}")
    install(
      DIRECTORY "${_ZEG_CATKIN_OUTPUT_DIR}/python/"
      DESTINATION "${CATKIN_GLOBAL_PYTHON_DESTINATION}")
  endif()

  # Convenience variables for targets / catkin_package() in the caller.
  set(ZOTORQ_ENUM_GENERATED_INCLUDE_DIR "${_ZEG_CATKIN_OUTPUT_DIR}/include")
  set(ZOTORQ_ENUM_GENERATED_PYTHON_DIR "${_ZEG_CATKIN_OUTPUT_DIR}/python")
endmacro()
