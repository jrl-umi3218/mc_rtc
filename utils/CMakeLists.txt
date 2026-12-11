#
# Copyright 2015-2022 CNRS-UM LIRMM, CNRS-AIST JRL
#

if(NOT BUILD_MC_RTC_CPP_UTILS AND NOT BUILD_MC_RTC_PYTHON_UTILS)
  message(
    STATUS
      "Not building any utility, skipping (because MC_RTC_BUILD_PYTHON_UTILS and MC_RTC_BUILD_CPP_UTILS are OFF)"
  )
  return()
endif()

# ######################################################################################
# CPP UTILITIES #####
# ######################################################################################
if(BUILD_MC_RTC_CPP_UTILS)
  message(STATUS "Building C++ utilities (because MC_RTC_BUILD_CPP_UTILS is ON)")
  find_package(Boost REQUIRED COMPONENTS program_options)

  function(add_mc_rtc_utils NAME)
    set(SOURCES ${ARGN})
    if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/${NAME}.cpp)
      list(APPEND SOURCES ${CMAKE_CURRENT_SOURCE_DIR}/${NAME}.cpp)
    endif()
    add_executable(${NAME} ${SOURCES})
    jrl_target_set_output_directory(
      ${NAME} OUTPUT_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}
    )
    set_target_properties(
      ${NAME}
      PROPERTIES FOLDER utils
                 SKIP_BUILD_RPATH FALSE
                 BUILD_RPATH "${CMAKE_BINARY_DIR}/lib"
                 BUILD_RPATH_USE_ORIGIN TRUE
    )
    target_link_libraries(${NAME} PUBLIC mc_control)
    install(TARGETS ${NAME} DESTINATION bin)
  endfunction()

  add_mc_rtc_utils(mc_bin_to_log mc_bin_to_log_main.cpp)

  add_mc_rtc_utils(mc_bin_to_flat mc_bin_to_flat_main.cpp)

  add_mc_rtc_utils(mc_bin_perf)

  add_mc_rtc_utils(mc_old_bin_to_flat)

  add_mc_rtc_utils(mc_json_to_yaml)

  # Build RobotVisualizer without ROS
  add_library(RobotVisualizer OBJECT RobotVisualizer.h RobotVisualizer.cpp)
  target_link_libraries(RobotVisualizer PUBLIC mc_rtc::mc_control)

  # Build RobotVisualizer with ROS if available
  if(TARGET mc_rtc::mc_rtc_ros)
    add_library(RobotVisualizer_ros OBJECT RobotVisualizer.h RobotVisualizer.cpp)
    target_link_libraries(
      RobotVisualizer_ros PUBLIC mc_rtc::mc_control mc_rtc::mc_rtc_ros
    )
    target_compile_definitions(RobotVisualizer_ros PUBLIC MC_RTC_HAS_ROS)
  endif()

  # Non-ROS executables
  add_mc_rtc_utils(mc_convex_visualization)
  target_link_libraries(mc_convex_visualization PRIVATE RobotVisualizer)
  add_mc_rtc_utils(mc_robot_visualization)
  target_link_libraries(mc_robot_visualization PRIVATE RobotVisualizer)
  add_mc_rtc_utils(mc_surfaces_visualization)
  target_link_libraries(mc_surfaces_visualization PRIVATE RobotVisualizer)

  # ROS executables (with _ros suffix)
  if(TARGET mc_rtc::mc_rtc_ros)
    add_mc_rtc_utils(mc_convex_visualization_ros mc_convex_visualization.cpp)
    target_link_libraries(mc_convex_visualization_ros PRIVATE RobotVisualizer_ros)
    add_mc_rtc_utils(mc_robot_visualization_ros mc_robot_visualization.cpp)
    target_link_libraries(mc_robot_visualization_ros PRIVATE RobotVisualizer_ros)
    add_mc_rtc_utils(mc_surfaces_visualization_ros mc_surfaces_visualization.cpp)
    target_link_libraries(mc_surfaces_visualization_ros PRIVATE RobotVisualizer_ros)
  endif()

  add_mc_rtc_utils(mc_rtc_ticker)
  target_link_libraries(
    mc_rtc_ticker PUBLIC Boost::program_options Boost::disable_autolinking
  )

  configure_file(mc_bin_utils.in.cpp "${CMAKE_CURRENT_BINARY_DIR}/mc_bin_utils.cpp")
  set(mc_bin_utils_SRC "${CMAKE_CURRENT_BINARY_DIR}/mc_bin_utils.cpp" mc_bin_to_log.cpp
                       mc_bin_to_flat.cpp
  )
  add_mc_rtc_utils(mc_bin_utils ${mc_bin_utils_SRC})
  target_include_directories(mc_bin_utils PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}")
  target_link_libraries(
    mc_bin_utils PUBLIC Boost::program_options Boost::disable_autolinking
  )
  if(NOT Boost_USE_STATIC_LIBS)
    target_link_libraries(mc_bin_utils PUBLIC Boost::dynamic_linking)
  endif()
  if(NOT MC_RTC_BUILD_STATIC)
    target_link_libraries(mc_bin_utils PRIVATE mpack)
  endif()

endif() # MC_RTC_BUILD_CPP_UTILS

# ######################################################################################
# PYTHON UTILITIES #####
# ######################################################################################

if(BUILD_MC_RTC_PYTHON_UTILS)
  message(STATUS "Building Python3 utilities (because MC_RTC_BUILD_PYTHON_UTILS is ON)")
  find_program(PYTHON_PGM python3)
  if(NOT PYTHON_PGM)
    return()
  endif()
  if(NOT DEFINED MC_STATES_RUNTIME_INSTALL_PREFIX)
    set(MC_STATES_RUNTIME_INSTALL_PREFIX "${MC_RTC_LIBDIR}/mc_controller/fsm/states")
  endif()

  configure_file(
    mc_rtc_new_controller.in.py "${CMAKE_CURRENT_BINARY_DIR}/mc_rtc_new_controller"
    @ONLY
  )
  set(AROBASE "@")
  configure_file(
    mc_rtc_new_fsm_controller.in.py
    "${CMAKE_CURRENT_BINARY_DIR}/mc_rtc_new_fsm_controller" @ONLY
  )
  unset(AROBASE)
  if(NOT WIN32)
    set(UTILS_SCRIPT "${CMAKE_CURRENT_BINARY_DIR}/mc_rtc_new_controller"
                     "${CMAKE_CURRENT_BINARY_DIR}/mc_rtc_new_fsm_controller"
    )
    install(PROGRAMS ${UTILS_SCRIPT} DESTINATION bin)
  else()
    set(UTILS_SCRIPT mc_rtc_new_controller mc_rtc_new_fsm_controller)
    foreach(PGM ${UTILS_SCRIPT})
      install(
        PROGRAMS "${CMAKE_CURRENT_BINARY_DIR}/${PGM}"
        DESTINATION bin
        RENAME ${PGM}.py
      )
    endforeach()
  endif()

  add_subdirectory(mc_log_gui)
endif() # MC_RTC_BUILD_PYTHON_UTILITIES
