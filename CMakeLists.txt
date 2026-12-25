#
# Copyright 2015-2026 CNRS-UM LIRMM, CNRS-AIST JRL
#

cmake_minimum_required(VERSION 3.22)
if(POLICY CMP0063)
  cmake_policy(SET CMP0063 NEW)
endif()
if(POLICY CMP0054)
  cmake_policy(SET CMP0054 NEW)
endif()

set(PROJECT_DEBUG_POSTFIX "_d")
set(PROJECT_USE_KEYWORD_LINK_LIBRARIES TRUE)
# set(PROJECT_CUSTOM_HEADER_DIR "mc_rtc/macros") set(PROJECT_CUSTOM_HEADER_EXTENSION
# "h")
set(PROJECT_GENERATED_HEADERS_SKIP_CONFIG ON)
set(PROJECT_GENERATED_HEADERS_SKIP_WARNING ON)

set(DOXYGEN_USE_MATHJAX "YES")
set(DOXYGEN_DISTRIBUTE_GROUP_DOC "YES")
set(CXX_DISABLE_WERROR 1)
set(CMAKE_CXX_VISIBILITY_PRESET hidden)
set(CMAKE_C_STANDARD 99)

if(NOT DEFINED CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(CMAKE_POSITION_INDEPENDENT_CODE ON) # for static bundled qhull

find_package(jrl-cmakemodules 2.0.0 CONFIG QUIET)

include(cmake/get-jrl-cmakemodules.cmake)
jrl_configure_defaults()
jrl_option(
  MC_RTC_BUILD_DOXYGEN_DOCUMENTATION "Build the mc_rtc Doxygen documentation" OFF
)
jrl_option(
  MC_RTC_BUILD_SPHINX_DOCUMENTATION "Build the mc_rtc Sphinx documentation" OFF
)
jrl_option(MC_RTC_INSTALL_JEKYLL_PLUGINS "Install mc_rtc Jekyll plugins" ON)
jrl_option(MC_RTC_INSTALL_JSON_SCHEMAS "Install mc_rtc JSON schemas" ON)
# XXX: Legacy variables that used to be set by the old jrl-cmakemodules in base.cmake We
# should probably remove them
set(MC_RTC_SOURCE_DIR "${PROJECT_DIR}")
include(GNUInstallDirs)
# CMake can leave the GNUInstallDirs "full" variables relative when the
# install prefix was initially provided as a relative path. The generated
# mc_rtc macros are consumed by downstream projects, where such paths would
# be interpreted relative to the install prefix a second time.
get_filename_component(
  CMAKE_INSTALL_FULL_BINDIR "${CMAKE_INSTALL_PREFIX}/${CMAKE_INSTALL_BINDIR}" ABSOLUTE
)
get_filename_component(
  CMAKE_INSTALL_FULL_LIBDIR "${CMAKE_INSTALL_PREFIX}/${CMAKE_INSTALL_LIBDIR}" ABSOLUTE
)
set_property(GLOBAL PROPERTY USE_FOLDERS ON)

project(
  mc_rtc
  VERSION 2.17.1
  DESCRIPTION
    "mc_rtc is an interface for simulated and real robotic systems suitable for real-time control"
  HOMEPAGE_URL "https://jrl.cnrs.fr/mc_rtc"
  LANGUAGES C CXX
)
set(CMAKE_INSTALL_DOCDIR "${CMAKE_INSTALL_PREFIX}/share/doc/${PROJECT_NAME}")
get_filename_component(CMAKE_INSTALL_FULL_DOCDIR "${CMAKE_INSTALL_DOCDIR}" ABSOLUTE)
set(CONFIG_INSTALL_DIR "${CMAKE_INSTALL_LIBDIR}/cmake/${PROJECT_NAME}")
set(MC_RTC_SOURCE_DIR "${PROJECT_SOURCE_DIR}")

if(NOT DEFINED MC_RTC_INSTALL_PREFIX)
  set(MC_RTC_INSTALL_PREFIX "${CMAKE_INSTALL_PREFIX}")
endif()

if(WIN32)
  set(MC_RTC_LOADER_DEBUG_SUFFIX "/debug")
else()
  set(MC_RTC_LOADER_DEBUG_SUFFIX "")
endif()

# Check for Nix build environment
if(DEFINED ENV{NIX_BUILD_CORES}
   OR DEFINED ENV{NIX_STORE}
   OR DEFINED ENV{IN_NIX_SHELL}
)
  set(MC_RTC_BUILD_IN_NIX TRUE)
  message(STATUS "Detected Nix build environment")
else()
  set(MC_RTC_BUILD_IN_NIX FALSE)
endif()

jrl_option(GENERATE_COVERAGE "Generate coverage data" FALSE)
if("${CMAKE_CXX_FLAGS}" MATCHES "--coverage")
  set(GENERATE_COVERAGE
      TRUE
      CACHE BOOL "Generate coverage data" FORCE
  )
  string(REPLACE "--coverage" "" CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS}")
  string(REPLACE "--coverage" "" CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS}")
  string(REPLACE "--coverage" "" CMAKE_MODULE_LINKER_FLAGS
                 "${CMAKE_MODULE_LINKER_FLAGS}"
  )
endif()

jrl_option(TREAT_WARNINGS_AS_ERRORS "Treat warnings as errors" OFF)

jrl_option(BUILD_CONTROLLER_SAMPLES "Build sample controllers in the project" ON)
jrl_option(DISABLE_CONTROLLER_TESTS "Disable controller unit tests" OFF)
jrl_option(DISABLE_ROBOT_TESTS "Disable RobotModule unit tests" OFF)
jrl_option(ENABLE_FAST_TESTS "Run controllers tests for a few iterations" OFF)
jrl_option(PYTHON_BINDING "Build nanobind Python bindings" ON)

jrl_option(BUILD_BENCHMARKS "Build benchmarks" OFF)

jrl_option(
  MC_RTC_BUILD_STATIC
  "Build a static version of mc_rtc, this has no support for pluggable components" OFF
)
jrl_option(MC_RTC_DISABLE_NETWORK "Build without network support" OFF)
jrl_option(
  MC_RTC_DEVELOPER_MODE "Disable exact version embedding to speed up recompilations"
  OFF
)
jrl_option(
  MC_RTC_HONOR_INSTALL_PREFIX
  "Honor CMAKE_INSTALL_PREFIX for install locations instead of using a custom prefix (MC_RTC_INSTALL_PREFIX)"
  OFF
)

jrl_option(DISABLE_ROS "Build without ROS support (even if ROS was found)" OFF)

option(BUILD_MC_RTC "Build the main mc_rtc library" ON)
option(BUILD_MC_RTC_CPP_UTILS "Build cpp utilities (e.g mc_bin_utils, etc)" ON)
option(BUILD_MC_RTC_PYTHON_UTILS "Build Python utilities (e.g. mc_rtc_new_controller)"
       ON
)
jrl_option(USE_SYSTEM_QHULL "Use the system-provided Qhull" ON)
if(NOT BUILD_MC_RTC)
  if(NOT BUILD_MC_RTC_CPP_UTILS AND NOT BUILD_MC_RTC_PYTHON_UTILS)
    message(STATUS "Nothing to build, exiting.")
    return()
  endif()

  message(STATUS "Not building the main mc_rtc library, but building some utilities.")
  find_package(mc_rtc REQUIRED)
  add_subdirectory(utils)
  return()
endif()
message(STATES "Building mc_rtc ${PROJECT_VERSION} from ${PROJECT_SOURCE_DIR}")

set(BOOST_STACKTRACE "")
set(BOOST_USE_STACKTRACE_DEFINE "")
function(find_best_boost_stacktrace)
  set(stacktrace_variants backtrace addr2line basic)
  if(WIN32)
    set(stacktrace_variants windbg ${stacktrace_variants})
  endif()
  foreach(variant ${stacktrace_variants})
    find_package(Boost QUIET COMPONENTS stacktrace_${variant})
    string(TOUPPER "${variant}" VARIANT)
    if(Boost_stacktrace_${variant}_FOUND OR Boost_STACKTRACE_${VARIANT}_FOUND)
      set(BOOST_STACKTRACE
          stacktrace_${variant}
          PARENT_SCOPE
      )
      set(BOOST_USE_STACKTRACE_DEFINE
          "BOOST_STACKTRACE_USE_${VARIANT}"
          PARENT_SCOPE
      )
      return()
    endif()
  endforeach()
endfunction()
find_best_boost_stacktrace()
if(BOOST_STACKTRACE STREQUAL "")
  message(
    FATAL_ERROR
      "No suitable Boost.Stacktrace installed, maybe you are missing some dependencies"
  )
endif()

set(QHULL_ROOT
    ""
    CACHE PATH "Prefix containing the bundled Qhull installation"
)
if(USE_SYSTEM_QHULL)
  find_package(Qhull CONFIG REQUIRED)
else()
  if(QHULL_ROOT STREQUAL "")
    message(FATAL_ERROR "QHULL_ROOT must be set when USE_SYSTEM_QHULL=OFF")
  endif()
  find_package(Qhull CONFIG REQUIRED PATHS "${QHULL_ROOT}" NO_DEFAULT_PATH)
endif()

find_package(Boost REQUIRED COMPONENTS filesystem timer ${BOOST_STACKTRACE})
set(boost_export_targets Boost::filesystem Boost::disable_autolinking
                         Boost::${BOOST_STACKTRACE}
)
if(NOT Boost_USE_STATIC_LIBS)
  list(APPEND boost_export_targets Boost::dynamic_linking)
endif()
jrl_export_dependency(
  PACKAGE_NAME
  Boost
  FIND_PACKAGE_ARGS
  Boost
  COMPONENTS
  filesystem
  ${BOOST_STACKTRACE}
  PACKAGE_TARGETS
  ${boost_export_targets}
  EXPECTED_TARGETS
  ${boost_export_targets}
)
jrl_find_package(Tasks REQUIRED EXPECTED_TARGETS Tasks::Tasks)
jrl_find_package(
  mc_rtc_ros_compat REQUIRED EXPECTED_TARGETS mc_rtc_ros_compat::mc_rtc_ros_compat
)
jrl_find_package(TVM REQUIRED EXPECTED_TARGETS TVM::TVM)
if(NOT TARGET RBDyn::Parsers)
  message(FATAL_ERROR "RBDyn must be built with parsers support")
endif()
jrl_find_package(
  eigen-quadprog REQUIRED EXPECTED_TARGETS eigen-quadprog::eigen-quadprog
)
jrl_find_package(
  state-observation REQUIRED EXPECTED_TARGETS state-observation::state-observation
)
jrl_find_package(ndcurves REQUIRED EXPECTED_TARGETS ndcurves::ndcurves)
jrl_find_package(mesh_sampling REQUIRED EXPECTED_TARGETS mesh_sampling::mesh_sampling)

set(CMAKE_MODULE_PATH ${CMAKE_MODULE_PATH} ${PROJECT_SOURCE_DIR}/CMakeModules)

if(NOT MC_RTC_BUILD_STATIC)
  # LTDL (defines target: mc_rtc_3rd_party::ltdl)
  add_subdirectory(3rd-party/ltdl)
  if(NOT WIN32)
    jrl_export_dependency(
      PACKAGE_NAME
      mc_rtc_3rd_party_ltdl
      FIND_PACKAGE_ARGS
      mc_rtc_3rd_party_ltdl
      MODULE
      PACKAGE_TARGETS
      ${LTDL}
      EXPECTED_TARGETS
      ${LTDL}
      MODULE_FILE
      "${PROJECT_SOURCE_DIR}/CMakeModules/Findmc_rtc_3rd_party_ltdl.cmake"
    )
  endif()
endif()

# GEOS (defines/imports target: GEOS::geos)
jrl_find_package(mc_rtc_3rd_party_geos MODULE REQUIRED EXPECTED_TARGETS GEOS::geos)

if(NOT MC_RTC_DISABLE_NETWORK)
  # nanomsg (defines/imports target: nanomsg)
  find_package(mc_rtc_3rd_party_nanomsg REQUIRED)
endif()

if(DEFINED ENV{WSL_DISTRO_NAME})
  set(HOST_IS_WSL ON)
else()
  set(HOST_IS_WSL OFF)
endif()

if(HOST_IS_WSL)
  set(WSL_NOTIFY_SEND_VERSION "v0.1.871612270")
  set(WSL_NOTIFY_SEND_SHA256
      8531436fd005844aca9948d68b9e4e40df56645a9eade91f47027cdd4d0a1b0e
  )
  file(
    DOWNLOAD
    https://github.com/stuartleeks/wsl-notify-send/releases/download/${WSL_NOTIFY_SEND_VERSION}/wsl-notify-send_windows_amd64.zip
    ${PROJECT_BINARY_DIR}/3rd-party/wsl-notify-send.zip
    EXPECTED_HASH SHA256=${WSL_NOTIFY_SEND_SHA256}
  )
  set(WSL_NOTIFY_SEND_DIR "${PROJECT_BINARY_DIR}/3rd-party/wsl-notify-send/")
  file(MAKE_DIRECTORY ${WSL_NOTIFY_SEND_DIR})
  execute_process(
    COMMAND ${CMAKE_COMMAND} -E tar xf
            ${PROJECT_BINARY_DIR}/3rd-party/wsl-notify-send.zip
    WORKING_DIRECTORY "${WSL_NOTIFY_SEND_DIR}" COMMAND_ERROR_IS_FATAL ANY
  )
  set(WSL_NOTIFY_SEND_LOCATION "${WSL_NOTIFY_SEND_DIR}/wsl-notify-send.exe")
  message("-- Use wsl-notify-send for notifications at ${WSL_NOTIFY_SEND_LOCATION}")
endif()

option(MC_RTC_USE_LIBNOTIFY "Use libnotify for desktop notifications" ON)

if(MC_RTC_USE_LIBNOTIFY
   AND NOT HOST_IS_WSL
   AND NOT WIN32
)
  jrl_find_package(
    mc_rtc_3rd_party_libnotify MODULE REQUIRED EXPECTED_TARGETS
    PkgConfig::mc_rtc_3rd_party_libnotify
  )
  message("-- Use libnotify for notifications")
elseif(WIN32)
  message("-- Use WinToast for notifications")
else()
  message("-- Desktop notifications disabled")
endif()

# mpack (build static version)
add_subdirectory(3rd-party/mpack)

# yaml-cpp
jrl_find_package(yaml-cpp 0.5.0 REQUIRED)
if(TARGET yaml-cpp::yaml-cpp)
  set(YAML_CPP_TARGET yaml-cpp::yaml-cpp)
else()
  set(YAML_CPP_TARGET yaml-cpp)
endif()

find_package(RapidJSON QUIET)
if(RapidJSON_FOUND)
  message("-- Found RapidJSON package")
  add_library(mc_rtc_3rd_party::RapidJSON INTERFACE IMPORTED)
  set_target_properties(
    mc_rtc_3rd_party::RapidJSON PROPERTIES INTERFACE_INCLUDE_DIRECTORIES
                                           "${RapidJSON_INCLUDE_DIRS}"
  )
else()
  include(FetchContent)
  FetchContent_Declare(
    rapidjson
    GIT_REPOSITORY https://github.com/Tencent/rapidjson.git
    GIT_TAG master
  )
  FetchContent_Populate(rapidjson)
  message("-- Using RapidJSON fetched from ${rapidjson_SOURCE_DIR}")
  add_library(mc_rtc_3rd_party::RapidJSON INTERFACE IMPORTED)
  set_target_properties(
    mc_rtc_3rd_party::RapidJSON PROPERTIES INTERFACE_INCLUDE_DIRECTORIES
                                           ${rapidjson_SOURCE_DIR}/include
  )
endif()

# spdlog
jrl_find_package(spdlog 1.5.0 REQUIRED EXPECTED_TARGETS spdlog::spdlog)

macro(find_description_package PACKAGE)
  set(PACKAGE_PATH_VAR "${PACKAGE}_PATH")
  string(TOUPPER "${PACKAGE_PATH_VAR}" PACKAGE_PATH_VAR)
  if(NOT DEFINED ${PACKAGE_PATH_VAR})
    find_package(${PACKAGE} REQUIRED)
    if("${${PACKAGE}_INSTALL_PREFIX}" STREQUAL "")
      if("${${PACKAGE}_SOURCE_PREFIX}" STREQUAL "")
        message(
          FATAL_ERROR
            "Your ${PACKAGE} does not define where to find the data, please update."
        )
      else()
        set("${PACKAGE_PATH_VAR}" "${${PACKAGE}_SOURCE_PREFIX}")
      endif()
    else()
      set("${PACKAGE_PATH_VAR}" "${${PACKAGE}_INSTALL_PREFIX}")
    endif()
    # Cleanup the path provided by CMake
    get_filename_component("${PACKAGE_PATH_VAR}" "${${PACKAGE_PATH_VAR}}" REALPATH)
  endif()
  message("-- Found ${PACKAGE}: ${${PACKAGE_PATH_VAR}}")
endmacro()

find_description_package(jvrc_description)
find_description_package(mc_env_description)
find_description_package(mc_int_obj_description)

# -- Helper to set the components install prefix
#
# -- NOTE: Nix passes the CMAKE_INSTALL_LIBDIR and CMAKE_INSTALL_BINDIR as absolute
# paths to the nix store. See: https://github.com/NixOS/nixpkgs/issues/144170
macro(mc_rtc_set_prefix NAME FOLDER)
  set(MC_${NAME}_LIBRARY_INSTALL_PREFIX ${CMAKE_INSTALL_FULL_LIBDIR}/${FOLDER})
  if(WIN32)
    set(MC_${NAME}_RUNTIME_INSTALL_PREFIX ${CMAKE_INSTALL_FULL_BINDIR}/${FOLDER})
    if(IS_ABSOLUTE "${CMAKE_INSTALL_BINDIR}")
      set(MC_${NAME}_RUNTIME_DESTINATION_PREFIX "${CMAKE_INSTALL_BINDIR}/${FOLDER}")
    else()
      set(MC_${NAME}_RUNTIME_DESTINATION_PREFIX
          "${MC_RTC_INSTALL_PREFIX}/${CMAKE_INSTALL_BINDIR}/${FOLDER}"
      )
    endif()
  else()
    set(MC_${NAME}_RUNTIME_INSTALL_PREFIX ${CMAKE_INSTALL_FULL_LIBDIR}/${FOLDER})
    if(IS_ABSOLUTE "${CMAKE_INSTALL_LIBDIR}")
      set(MC_${NAME}_RUNTIME_DESTINATION_PREFIX "${CMAKE_INSTALL_LIBDIR}/${FOLDER}")
    else()
      set(MC_${NAME}_RUNTIME_DESTINATION_PREFIX
          "${MC_RTC_INSTALL_PREFIX}/${CMAKE_INSTALL_LIBDIR}/${FOLDER}"
      )
    endif()
  endif()
  # For backward compatibility
  set(MC_${NAME}_INSTALL_PREFIX "${MC_${NAME}_LIBRARY_INSTALL_PREFIX}")
  message(STATUS "MC_${NAME}_INSTALL_PREFIX: ${MC_${NAME}_INSTALL_PREFIX}")
  message(
    STATUS "MC_${NAME}_RUNTIME_INSTALL_PREFIX: ${MC_${NAME}_RUNTIME_INSTALL_PREFIX}"
  )
  message(
    STATUS
      "MC_${NAME}_RUNTIME_DESTINATION_PREFIX: ${MC_${NAME}_RUNTIME_DESTINATION_PREFIX}"
  )
endmacro()

mc_rtc_set_prefix(PLUGINS mc_plugins)
mc_rtc_set_prefix(ROBOTS mc_robots)
mc_rtc_set_prefix(OBSERVERS mc_observers)
mc_rtc_set_prefix(CONTROLLER mc_controller)

set(MC_RTC_BINDIR "${CMAKE_INSTALL_FULL_BINDIR}")
set(MC_RTC_LIBDIR "${CMAKE_INSTALL_FULL_LIBDIR}")
set(MC_RTC_JSON_SCHEMA_PATH "${CMAKE_INSTALL_FULL_DOCDIR}/json/schemas")

find_package(mc_rtc_3rd_party_ros QUIET)
if(TARGET mc_rtc_3rd_party::ROS)
  set(MC_RTC_HAS_ROS_SUPPORT "true")
else()
  set(MC_RTC_HAS_ROS_SUPPORT "false")
endif()

configure_file(
  ${PROJECT_SOURCE_DIR}/include/mc_rtc/config.in.h
  ${CMAKE_CURRENT_BINARY_DIR}/include/mc_rtc/config.h
)

# For MSVC, set local environment variable to enable finding the built dll of the main
# library when launching ctest with RUN_TESTS
if(MSVC)
  set(CMAKE_MSVCIDE_RUN_PATH
      "\$(SolutionDir)/3rd-party/ltdl/\$(Configuration);\$(SolutionDir)/src/\$(Configuration);\$(SolutionDir)/src/mc_control/fsm/\$(Configuration)"
  )
endif(MSVC)

include(CMakeModules/ListAllFiles.cmake)

add_subdirectory(CMakeModules)
add_subdirectory(doc)
add_subdirectory(src)
add_subdirectory(plugins)
add_subdirectory(utils)

if(PYTHON_BINDING)
  add_subdirectory(binding)
endif()

if(${BUILD_TESTING})
  add_subdirectory(tests)
endif()
if(${BUILD_BENCHMARKS})
  add_subdirectory(benchmarks)
endif()

add_subdirectory(robots)
add_subdirectory(observers)
add_subdirectory(controllers)

install(
  DIRECTORY include ${CMAKE_BINARY_DIR}/include
  DESTINATION ${CMAKE_INSTALL_PREFIX}
  FILES_MATCHING
  REGEX "h(pp)?$"
)

file(GLOB data_files "data/*.json")
install(FILES ${data_files} DESTINATION share/mc_rtc)
install(FILES etc/mc_rtc.yaml DESTINATION etc)

# Extra macros for mc_rtc
file(RELATIVE_PATH mc_rtc_macros_RELATIVE_PATH
     "${CMAKE_INSTALL_PREFIX}/${CONFIG_INSTALL_DIR}" "${CMAKE_INSTALL_PREFIX}"
)
configure_file(
  src/mc_rtcMacros.in.cmake "${CMAKE_CURRENT_BINARY_DIR}/src/mc_rtcMacros.cmake" @ONLY
)
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/src/mc_rtcMacros.cmake"
        DESTINATION "${CONFIG_INSTALL_DIR}"
)
set(MC_RTC_EXPORT_ROS_PLUGIN OFF)
if(TARGET mc_rtc::mc_rtc_ros)
  set(MC_RTC_EXPORT_ROS_PLUGIN ON)
endif()

jrl_copy_compile_commands_in_source_dir()
configure_file(cmake/mc_rtcPluginExports.cmake.in mc_rtcPluginExports.cmake @ONLY)
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/mc_rtcPluginExports.cmake"
        DESTINATION "${CONFIG_INSTALL_DIR}"
)
jrl_export_package(
  CMAKE_FILES_INSTALL_DIR "${CONFIG_INSTALL_DIR}" PACKAGE_CONFIG_EXTRA_CONTENT
  [[include("${CMAKE_CURRENT_LIST_DIR}/mc_rtcPluginExports.cmake")]]
)
# jrl_print_dependencies_summary() jrl_print_options_summary()
