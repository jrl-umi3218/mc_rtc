#
# Copyright 2015-2020 CNRS-UM LIRMM, CNRS-AIST JRL
#

macro(add_controller controller_name)
  if(MC_RTC_BUILD_STATIC)
    target_sources(mc_control PRIVATE ${ARGN})
  else()
    add_library(${controller_name} SHARED ${ARGN})
    # XXX(v2): we probably want to mimic the install tree here
    jrl_target_set_output_directory(
      ${controller_name} OUTPUT_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}
    )
    set_target_properties(
      ${controller_name}
      PROPERTIES FOLDER controllers
                 BUILD_RPATH "${CMAKE_BINARY_DIR}/lib"
                 SKIP_BUILD_RPATH FALSE
                 BUILD_RPATH_USE_ORIGIN TRUE
    )
    set_target_properties(
      ${controller_name} PROPERTIES COMPILE_FLAGS "-DMC_CONTROL_EXPORTS" PREFIX ""
    )
    target_link_libraries(${controller_name} PUBLIC mc_control)
    install(
      TARGETS ${controller_name}
      ARCHIVE
        DESTINATION
          "${MC_CONTROLLER_LIBRARY_INSTALL_PREFIX}$<$<CONFIG:debug>:${MC_RTC_LOADER_DEBUG_SUFFIX}>"
      LIBRARY
        DESTINATION
          "${MC_CONTROLLER_LIBRARY_INSTALL_PREFIX}$<$<CONFIG:debug>:${MC_RTC_LOADER_DEBUG_SUFFIX}>"
      RUNTIME
        DESTINATION
          "${MC_CONTROLLER_RUNTIME_INSTALL_PREFIX}$<$<CONFIG:debug>:${MC_RTC_LOADER_DEBUG_SUFFIX}>"
    )
  endif()
endmacro()

macro(add_fsm_controller controller_name controller_SRC controller_HDR)
  if(MC_RTC_BUILD_STATIC)
    target_sources(
      mc_control_fsm PRIVATE ${controller_SRC} ${controller_HDR}
                             ${CMAKE_CURRENT_SOURCE_DIR}/lib.cpp
    )
  else()
    add_library(${controller_name} SHARED ${controller_SRC} ${controller_HDR})
    set_target_properties(
      ${controller_name}
      PROPERTIES COMPILE_FLAGS "-DMC_CONTROL_EXPORTS"
                 BUILD_RPATH
                 "${CMAKE_BINARY_DIR}/lib;${CMAKE_BINARY_DIR}/src/mc_control/fsm"
                 SKIP_BUILD_RPATH FALSE
                 BUILD_RPATH_USE_ORIGIN TRUE
    )
    target_link_libraries(${controller_name} PUBLIC mc_control_fsm)
    install(
      TARGETS ${controller_name}
      RUNTIME DESTINATION "${MC_RTC_BINDIR}"
      LIBRARY DESTINATION "${MC_RTC_LIBDIR}"
      ARCHIVE DESTINATION "${MC_RTC_LIBDIR}"
    )

    add_controller(${controller_name}_controller ${CMAKE_CURRENT_SOURCE_DIR}/lib.cpp "")
    set_target_properties(
      ${controller_name}_controller
      PROPERTIES FOLDER controllers/fsm
                 BUILD_RPATH
                 "${CMAKE_BINARY_DIR}/lib;${CMAKE_BINARY_DIR}/src/mc_control/fsm"
                 SKIP_BUILD_RPATH FALSE
                 BUILD_RPATH_USE_ORIGIN TRUE
    )
    target_link_libraries(${controller_name}_controller PUBLIC mc_control_fsm)
    target_link_libraries(${controller_name}_controller PUBLIC ${controller_name})
  endif()
endmacro()

add_subdirectory(fsm)

if(${BUILD_CONTROLLER_SAMPLES})
  add_subdirectory(samples/Posture)
  add_subdirectory(samples/EndEffector)
  add_subdirectory(samples/CoM)
  add_subdirectory(samples/Text)
  add_subdirectory(samples/FSM)
  add_subdirectory(samples/Door)
  add_subdirectory(samples/LIPMStabilizer)
  add_subdirectory(samples/Admittance)
  add_subdirectory(samples/Impedance)
  add_subdirectory(samples/ExternalForces)
endif()

add_subdirectory(HalfSitPose)
add_subdirectory(Passthrough)

if(${PYTHON_BINDING})
  add_subdirectory(python)
endif()
