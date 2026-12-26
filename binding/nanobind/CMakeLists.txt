message(STATUS "[${PROJECT_NAME}] Building Python bindings")
jrl_find_python(
  3.8 REQUIRED COMPONENTS Interpreter Development.Module Development.Embed
)
jrl_find_package(nanoeigenpy CONFIG REQUIRED)
jrl_python_compute_install_dir(MC_RTC_PYTHON_INSTALL_DIR)

jrl_find_nanobind(CONFIG QUIET)
if(NOT nanobind_FOUND)
  set(nanobind_GIT_REPOSITORY "https://github.com/wjakob/nanobind.git")
  set(nanobind_GIT_TAG "v2.10.2")

  message(
    STATUS
      "nanobind: fallback to FetchContent from ${nanobind_GIT_REPOSITORY} (tag: ${nanobind_GIT_TAG})"
  )

  include(FetchContent)
  FetchContent_Declare(
    nanobind
    GIT_REPOSITORY ${nanobind_GIT_REPOSITORY}
    GIT_TAG ${nanobind_GIT_TAG}
    GIT_SHALLOW True
  )
  FetchContent_MakeAvailable(nanobind)
endif()

if(IS_ABSOLUTE "${MC_RTC_PYTHON_INSTALL_DIR}")
  set(MC_RTC_PYTHON_INSTALL_PATH "${MC_RTC_PYTHON_INSTALL_DIR}")
else()
  get_filename_component(
    MC_RTC_PYTHON_INSTALL_PATH "${CMAKE_INSTALL_PREFIX}/${MC_RTC_PYTHON_INSTALL_DIR}"
    ABSOLUTE
  )
endif()

# Adds a target to build docs using Sphinx The sphinx mode is any mode supported by
# Sphinx, e.g., html, latexpdf, etc.
function(add_sphinx_target sphinx_mode)
  add_custom_target(
    mc_rtc-nanobind-docs
    COMMAND make html
    WORKING_DIRECTORY "${CMAKE_CURRENT_LIST_DIR}/nanobind/docs"
    COMMENT "Build Sphinx ${sphinx_mode} documentation for nanobind"
  )
endfunction()
if(MC_RTC_BUILD_SPHINX_DOCUMENTATION)
  add_sphinx_target(html)
endif()

# We are now ready to compile the actual extension module
nanobind_add_module(
  # Name of the extension
  _mc_rtc
  # The embedding plugins use the runtime initialized by importing this module.
  NB_SHARED
  LTO
  # Main mc_rtc module
  src/mc_rtc_module/mc_rtc_module.cpp
  # mc_rtc.mc_rtc submodule
  src/mc_rtc_module/mc_rtc/bind_Configuration.cpp
  src/mc_rtc_module/mc_rtc/bind_Loader.cpp
  src/mc_rtc_module/bind_gui.cpp
  # mc_rtc.mc_rbdyn submodule
  src/mc_rtc_module/mc_rbdyn/mc_rbdyn_module.cpp
  src/mc_rtc_module/mc_rbdyn/bind_ForceSensor.cpp
  src/mc_rtc_module/mc_rbdyn/bind_JointSensor.cpp
  src/mc_rtc_module/mc_rbdyn/bind_RobotModule.cpp
  src/mc_rtc_module/mc_rbdyn/bind_Device.cpp
  src/mc_rtc_module/mc_rbdyn/bind_RobotData.cpp
  src/mc_rtc_module/mc_rbdyn/bind_RobotFrame.cpp
  src/mc_rtc_module/mc_rbdyn/bind_Robots.cpp
  src/mc_rtc_module/mc_rbdyn/bind_Robot.cpp
  # mc_rtc.mc_control submodule
  src/mc_rtc_module/mc_control/mc_control_module.cpp
  src/mc_rtc_module/mc_control/bind_controller.cpp
  src/mc_rtc_module/mc_control/bind_Gripper.cpp
  # mc_rtc.mc_tasks submodule
  src/mc_rtc_module/mc_tasks/mc_tasks_module.cpp
  src/mc_rtc_module/mc_tasks/bind_MetaTask.cpp
  src/mc_rtc_module/mc_tasks/bind_TrajectoryTaskGeneric.cpp
  src/mc_rtc_module/mc_tasks/bind_PostureTask.cpp
  src/mc_rtc_module/mc_tasks/bind_TransformTask.cpp
  src/mc_rtc_module/mc_tasks/bind_GazeTask.cpp
  src/mc_rtc_module/mc_tasks/bind_PositionTask.cpp
  src/mc_rtc_module/mc_tasks/bind_OrientationTask.cpp
  src/mc_rtc_module/mc_tasks/bind_EndEffectorTask.cpp
  src/mc_rtc_module/mc_tasks/bind_ImpedanceTask.cpp
  src/mc_rtc_module/mc_tasks/bind_StabilizerTask.cpp
  src/mc_rtc_module/mc_tasks/bind_CoMTask.cpp
  src/mc_rtc_module/mc_tasks/bind_CoPTask.cpp
  src/mc_rtc_module/mc_tasks/bind_ComplianceTask.cpp
  src/mc_rtc_module/mc_tasks/bind_BSplineTrajectoryTask.cpp
  # mc_rtc.mc_solver submodule
  src/mc_rtc_module/mc_solver/mc_solver_module.cpp
  src/mc_rtc_module/mc_solver/bind_QPSolver.cpp
  src/mc_rtc_module/mc_solver/bind_KinematicsConstraint.cpp
  src/mc_rtc_module/mc_solver/bind_DynamicsConstraint.cpp
  src/mc_rtc_module/mc_solver/bind_DistanceConstraint.cpp
  src/mc_rtc_module/mc_solver/bind_ContactConstraint.cpp
  src/mc_rtc_module/mc_solver/bind_CompoundJointConstraint.cpp
  src/mc_rtc_module/mc_solver/bind_CoMIncPlaneConstr.cpp
  src/mc_rtc_module/mc_solver/bind_CollisionsConstraint.cpp
  src/mc_rtc_module/mc_solver/bind_BoundedSpeedConstr.cpp
)

jrl_check_python_module_name(_mc_rtc)
set_target_properties(nanobind PROPERTIES OUTPUT_NAME mc_rtc_nanobind)
jrl_target_set_output_directory(nanobind OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib)
install(
  TARGETS nanobind
  LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}"
  RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}"
)
target_link_libraries(
  _mc_rtc PRIVATE mc_rtc::mc_rtc_utils mc_rtc::mc_rbdyn mc_rtc::mc_tasks
                  mc_rtc::mc_solver mc_rtc::mc_control mc_rtc::mc_control_fsm
)
target_link_options(_mc_rtc PRIVATE "LINKER:--disable-new-dtags")
target_include_directories(
  _mc_rtc
  PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
         $<BUILD_INTERFACE:${CMAKE_BINARY_DIR}/src/mc_control/fsm/generated/include>
)

add_library(
  nanobind_controller SHARED
  ${PROJECT_SOURCE_DIR}/src/mc_control/python/nanobind_controller.cpp
)
set_target_properties(
  nanobind_controller
  PROPERTIES PREFIX ""
             OUTPUT_NAME nanobind
             LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/tests/controllers/nanobind
             RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/tests/controllers/nanobind
             BUILD_RPATH "$ORIGIN/../../../lib;${CMAKE_INSTALL_FULL_LIBDIR}"
             SKIP_BUILD_RPATH FALSE
             BUILD_RPATH_USE_ORIGIN TRUE
             INSTALL_RPATH "$ORIGIN/.."
)
target_include_directories(
  nanobind_controller PRIVATE ${PROJECT_SOURCE_DIR}/src
                              ${CMAKE_BINARY_DIR}/src/mc_control/fsm/generated/include
)
target_link_libraries(
  nanobind_controller PRIVATE nanobind Python::Python mc_rtc::mc_control
)
target_link_options(nanobind_controller PRIVATE "LINKER:--disable-new-dtags")
target_compile_definitions(
  nanobind_controller PRIVATE MC_RTC_PYTHON_INSTALL_DIR="${MC_RTC_PYTHON_INSTALL_PATH}"
)
jrl_target_set_output_directory(
  nanobind_controller OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/tests/controllers/nanobind
)
add_dependencies(nanobind_controller _mc_rtc)
install(
  TARGETS nanobind_controller
  LIBRARY DESTINATION "${MC_CONTROLLER_LIBRARY_INSTALL_PREFIX}"
  RUNTIME DESTINATION "${MC_CONTROLLER_RUNTIME_INSTALL_PREFIX}"
)
add_library(
  nanobindState SHARED
  ${PROJECT_SOURCE_DIR}/src/mc_control/fsm/states/nanobindState.cpp
)
mc_rtc_set_prefix(STATES mc_controller/fsm/states)
set(MC_RTC_PYTHON_STATE_INSTALL_PATH "${MC_STATES_RUNTIME_INSTALL_PREFIX}")
set_target_properties(
  nanobindState
  PROPERTIES
    PREFIX ""
    OUTPUT_NAME nanobindState
    LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/tests/controllers/nanobind_state
    RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/tests/controllers/nanobind_state
    BUILD_RPATH
    "$ORIGIN/../../../lib;$ORIGIN/../../../src/mc_control/fsm;${CMAKE_INSTALL_FULL_LIBDIR}"
    SKIP_BUILD_RPATH FALSE
    BUILD_RPATH_USE_ORIGIN TRUE
    # The installed state plugin lives below
    # lib/mc_controller/fsm/states, while mc_rtc libraries live in
    # lib.
    INSTALL_RPATH "$ORIGIN/../../.."
    COMPILE_DEFINITIONS MC_CONTROL_FSM_STATE_EXPORTS
)
target_include_directories(
  nanobindState PRIVATE ${PROJECT_SOURCE_DIR}/src
                        ${CMAKE_BINARY_DIR}/src/mc_control/fsm/generated/include
)
target_link_libraries(
  nanobindState PRIVATE nanobind Python::Python mc_rtc::mc_control_fsm
)
target_link_options(nanobindState PRIVATE "LINKER:--disable-new-dtags")
target_compile_definitions(
  nanobindState PRIVATE MC_RTC_PYTHON_INSTALL_DIR="${MC_RTC_PYTHON_INSTALL_PATH}"
)
jrl_target_set_output_directory(
  nanobindState OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/tests/controllers/nanobind_state
)
add_dependencies(nanobindState _mc_rtc)
install(
  TARGETS nanobindState
  LIBRARY DESTINATION "${MC_STATES_LIBRARY_INSTALL_PREFIX}"
  RUNTIME DESTINATION "${MC_STATES_RUNTIME_INSTALL_PREFIX}"
)

# nanobind_add_stub imports the extension from the build tree. Keep that import
# independent from the ambient environment's LD_LIBRARY_PATH.
file(RELATIVE_PATH MC_RTC_PYTHON_LIBDIR "${MC_RTC_PYTHON_INSTALL_PATH}/mc_rtc"
     "${CMAKE_INSTALL_FULL_LIBDIR}"
)
set_target_properties(
  _mc_rtc
  PROPERTIES SKIP_BUILD_RPATH FALSE
             # Nix enables CMAKE_SKIP_BUILD_RPATH. The extension is built in
             # lib/site-packages/mc_rtc, while the mc_rtc libraries are in lib.
             BUILD_RPATH "$ORIGIN/../../;${CMAKE_INSTALL_FULL_LIBDIR}"
             INSTALL_RPATH "$ORIGIN/${MC_RTC_PYTHON_LIBDIR}"
)
jrl_target_set_default_compile_options(_mc_rtc PRIVATE)
jrl_target_set_output_directory(
  _mc_rtc OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib/site-packages/mc_rtc
)

set(MC_RTC_MODULES mc_rtc mc_rbdyn mc_control mc_tasks mc_solver)

configure_file(
  ${CMAKE_CURRENT_SOURCE_DIR}/__init__.py
  ${CMAKE_BINARY_DIR}/lib/site-packages/mc_rtc/__init__.py COPYONLY
)

foreach(MODULE IN LISTS MC_RTC_MODULES)
  set(MOD_DIR "${CMAKE_BINARY_DIR}/lib/site-packages/mc_rtc/${MODULE}")
  file(MAKE_DIRECTORY "${MOD_DIR}")

  set(MODULE_NAME ${MODULE})
  configure_file(
    ${CMAKE_CURRENT_SOURCE_DIR}/__init__stub.conf.py ${MOD_DIR}/__init__.py @ONLY
  )

  nanobind_add_stub(
    mc_rtc_${MODULE}_stub
    MODULE
    mc_rtc._mc_rtc.${MODULE}
    OUTPUT
    ${MOD_DIR}/__init__.pyi
    MARKER_FILE
    ${MOD_DIR}/py.typed
    PYTHON_PATH
    ${CMAKE_BINARY_DIR}/lib/site-packages
    DEPENDS
    _mc_rtc
    VERBOSE
  )
endforeach()

jrl_python_compile_all(DIRECTORY ${CMAKE_BINARY_DIR}/lib/site-packages/mc_rtc VERBOSE)

install(TARGETS _mc_rtc LIBRARY DESTINATION "${MC_RTC_PYTHON_INSTALL_DIR}/mc_rtc")
install(
  DIRECTORY ${CMAKE_BINARY_DIR}/lib/site-packages/mc_rtc
  DESTINATION ${MC_RTC_PYTHON_INSTALL_DIR}
  FILES_MATCHING
  PATTERN "*.py"
  PATTERN "*.pyc"
  PATTERN "*.pyi"
  PATTERN "*.typed"
)

set(MC_RTC_SAMPLE_PYTHON_SOURCE_DIR
    ${PROJECT_SOURCE_DIR}/src/mc_control/samples/python/mc_rtc_samples
)
set(MC_RTC_SAMPLE_PYTHON_BUILD_DIR ${CMAKE_BINARY_DIR}/lib/site-packages/mc_rtc_samples)
set(MC_RTC_PYTHON_STATE_BUILD_PATH ${CMAKE_BINARY_DIR}/tests/controllers/nanobind_state)
file(COPY ${MC_RTC_SAMPLE_PYTHON_SOURCE_DIR}
     DESTINATION ${CMAKE_BINARY_DIR}/lib/site-packages
)
file(COPY ${PROJECT_SOURCE_DIR}/src/mc_control/fsm/states/data
     DESTINATION ${MC_RTC_PYTHON_STATE_BUILD_PATH}
)
set(MC_RTC_PYTHON_STATE_BUILD_PATH ${MC_RTC_PYTHON_STATE_BUILD_PATH})
set(MC_RTC_FSM_STATE_BUILD_PATH ${CMAKE_BINARY_DIR}/src/mc_control/fsm/states)
configure_file(
  "${MC_RTC_SAMPLE_PYTHON_SOURCE_DIR}/admittance/AdmittanceSample.in.yaml"
  "${MC_RTC_SAMPLE_PYTHON_BUILD_DIR}/admittance/AdmittanceSample.yaml"
)
configure_file(
  "${MC_RTC_SAMPLE_PYTHON_SOURCE_DIR}/door/DoorSample.in.yaml"
  "${MC_RTC_SAMPLE_PYTHON_BUILD_DIR}/door/DoorSample.yaml"
)
configure_file(
  "${MC_RTC_SAMPLE_PYTHON_SOURCE_DIR}/external_forces/ExternalForces.in.yaml"
  "${MC_RTC_SAMPLE_PYTHON_BUILD_DIR}/external_forces/ExternalForces.yaml"
)
configure_file(
  "${MC_RTC_SAMPLE_PYTHON_SOURCE_DIR}/fsm/FSM.in.conf"
  "${MC_RTC_SAMPLE_PYTHON_BUILD_DIR}/fsm/FSM.conf"
)
configure_file(
  "${MC_RTC_SAMPLE_PYTHON_SOURCE_DIR}/lipm_stabilizer/LIPMStabilizer.in.yaml"
  "${MC_RTC_SAMPLE_PYTHON_BUILD_DIR}/lipm_stabilizer/LIPMStabilizer.yaml"
)
jrl_python_compile_all(DIRECTORY ${MC_RTC_SAMPLE_PYTHON_BUILD_DIR} VERBOSE)

# Install a second configured copy: the build-tree package must refer only to
# build-tree test artifacts, while the installed package must remain relocatable
# within the install prefix.
set(MC_RTC_SAMPLE_PYTHON_INSTALL_DIR
    ${CMAKE_BINARY_DIR}/lib/site-packages-install/mc_rtc_samples
)
file(COPY ${MC_RTC_SAMPLE_PYTHON_SOURCE_DIR}
     DESTINATION ${CMAKE_BINARY_DIR}/lib/site-packages-install
)
set(MC_RTC_PYTHON_STATE_BUILD_PATH ${MC_RTC_PYTHON_STATE_INSTALL_PATH})
set(MC_RTC_FSM_STATE_BUILD_PATH ${MC_RTC_PYTHON_STATE_INSTALL_PATH})
configure_file(
  "${MC_RTC_SAMPLE_PYTHON_SOURCE_DIR}/admittance/AdmittanceSample.in.yaml"
  "${MC_RTC_SAMPLE_PYTHON_INSTALL_DIR}/admittance/AdmittanceSample.yaml"
)
configure_file(
  "${MC_RTC_SAMPLE_PYTHON_SOURCE_DIR}/door/DoorSample.in.yaml"
  "${MC_RTC_SAMPLE_PYTHON_INSTALL_DIR}/door/DoorSample.yaml"
)
configure_file(
  "${MC_RTC_SAMPLE_PYTHON_SOURCE_DIR}/external_forces/ExternalForces.in.yaml"
  "${MC_RTC_SAMPLE_PYTHON_INSTALL_DIR}/external_forces/ExternalForces.yaml"
)
configure_file(
  "${MC_RTC_SAMPLE_PYTHON_SOURCE_DIR}/fsm/FSM.in.conf"
  "${MC_RTC_SAMPLE_PYTHON_INSTALL_DIR}/fsm/FSM.conf"
)
configure_file(
  "${MC_RTC_SAMPLE_PYTHON_SOURCE_DIR}/lipm_stabilizer/LIPMStabilizer.in.yaml"
  "${MC_RTC_SAMPLE_PYTHON_INSTALL_DIR}/lipm_stabilizer/LIPMStabilizer.yaml"
)
install(
  DIRECTORY ${MC_RTC_SAMPLE_PYTHON_INSTALL_DIR}
  DESTINATION ${MC_RTC_PYTHON_INSTALL_DIR}
  FILES_MATCHING
  PATTERN "*.py"
  PATTERN "*.pyc"
  PATTERN "*.yaml"
  PATTERN "*.conf"
  PATTERN "*.in.yaml" EXCLUDE
)
