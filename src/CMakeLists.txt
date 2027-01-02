#
# Copyright 2015-2019 CNRS-UM LIRMM, CNRS-AIST JRL
#

set(MC_RTC_INCLUDE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../include")

set(VERSION_SCRIPT_LOCATION "${CMAKE_CURRENT_SOURCE_DIR}/version-script.lds")

if(UNIX AND NOT EMSCRIPTEN)
  include(CheckCXXCompilerFlag)
  check_cxx_compiler_flag("-msse2" SSE2_SUPPORTED)
endif()

macro(install_mc_rtc_lib_common MC_LIB KWD)
  target_compile_features(${MC_LIB} ${KWD} cxx_std_17)
  target_include_directories(
    ${MC_LIB} INTERFACE $<INSTALL_INTERFACE:include>
                        $<BUILD_INTERFACE:${MC_RTC_INCLUDE_DIR}>
  )
  if(MSVC)
    target_compile_options(${MC_LIB} ${KWD} /source-charset:utf-8)
  endif()
  if(NOT EMSCRIPTEN)
    if(WIN32)
      target_compile_definitions(
        ${MC_LIB} ${KWD} "-DNOMINMAX" "-D_ENABLE_EXTENDED_ALIGNED_STORAGE"
      )
    else()
      if(SSE2_SUPPORTED)
        target_compile_options(${MC_LIB} ${KWD} "-mfpmath=sse" "-msse2")
      endif()
    endif()
  else()
    target_compile_options(${MC_LIB} ${KWD} -matomics -s USE_PTHREADS=1)
  endif()
  target_compile_features(${MC_LIB} ${KWD} cxx_std_17)
  if(TREAT_WARNINGS_AS_ERRORS)
    if(MSVC)
      target_compile_options(${MC_LIB} ${KWD} $<BUILD_INTERFACE:/WX>)
    else()
      target_compile_options(${MC_LIB} ${KWD} $<BUILD_INTERFACE:-Werror>)
    endif()
  endif()
  if(MC_RTC_BUILD_STATIC)
    target_compile_definitions(${MC_LIB} ${KWD} MC_RTC_BUILD_STATIC)
  endif()
  add_library(mc_rtc::${MC_LIB} ALIAS ${MC_LIB})
endmacro()

macro(install_mc_rtc_header_lib MC_LIB)
  install_mc_rtc_lib_common(${MC_LIB} INTERFACE)
  jrl_add_export_component(NAME ${MC_LIB} TARGETS ${MC_LIB} ${ARGN})
  # install(TARGETS ${MC_LIB} EXPORT "${TARGETS_EXPORT_NAME}")
endmacro()

macro(install_mc_rtc_lib MC_LIB)
  set_target_properties(${MC_LIB} PROPERTIES FOLDER mc_libraries/${MC_LIB})
  install_mc_rtc_lib_common(${MC_LIB} PUBLIC)
  if(MSVC)
    target_compile_options(${MC_LIB} PRIVATE "/bigobj")
  endif()
  if(GENERATE_COVERAGE)
    target_compile_options(${MC_LIB} PRIVATE "--coverage")
    set_target_properties(${MC_LIB} PROPERTIES LINK_FLAGS "--coverage")
  endif()
  set_target_properties(
    ${MC_LIB} PROPERTIES SOVERSION ${PROJECT_VERSION_MAJOR} VERSION ${PROJECT_VERSION}
  )
  if(NOT MC_RTC_BUILD_STATIC)
    # add_version_script(${MC_LIB} "${VERSION_SCRIPT_LOCATION}") XXX: Check if this is
    # strictly equivalent to the old version script
    jrl_target_generate_config_header(
      ${MC_LIB} PUBLIC VERSION "${PROJECT_VERSION}" FILENAME "${MC_LIB}/api.h"
    )
    jrl_target_generate_deprecated_header(
      ${MC_LIB} PUBLIC FILENAME "${MC_LIB}/deprecated.hh"
    )
  endif()
  jrl_add_export_component(NAME ${MC_LIB} TARGETS ${MC_LIB} ${ARGN})
endmacro()

configure_file(mc_rtc/loader.in.cpp "${CMAKE_CURRENT_BINARY_DIR}/mc_rtc/loader.cpp")

set(VERSION_HEADER "${PROJECT_BINARY_DIR}/include/mc_rtc/version.h")
add_custom_command(
  OUTPUT ${VERSION_HEADER}
  COMMAND
    ${CMAKE_COMMAND} -DPROJECT_SOURCE_DIR="${PROJECT_SOURCE_DIR}"
    -DPROJECT_BINARY_DIR="${PROJECT_BINARY_DIR}" -DPROJECT_VERSION="${PROJECT_VERSION}"
    -DPROJECT_VERSION_MAJOR="${PROJECT_VERSION_MAJOR}"
    -DMC_RTC_DEVELOPER_MODE="${MC_RTC_DEVELOPER_MODE}" -P
    "${PROJECT_SOURCE_DIR}/CMakeModules/MakeVersionHeader.cmake"
)
add_custom_target(generate_version_header DEPENDS ${VERSION_HEADER})

set(DEBUG_SOURCE "${PROJECT_BINARY_DIR}/src/mc_rtc/$<LOWER_CASE:$<CONFIG>>/debug.cpp")
# This is not necessary but a work-around for
# https://gitlab.kitware.com/cmake/cmake/-/issues/21203
configure_file(mc_rtc/debug.in.cpp "${PROJECT_BINARY_DIR}/src/mc_rtc/debug.cpp")
file(
  GENERATE
  OUTPUT ${DEBUG_SOURCE}
  INPUT "${CMAKE_CURRENT_SOURCE_DIR}/mc_rtc/debug.in.cpp"
)

add_library(
  mc_rtc_utils SHARED
  mc_rtc/Configuration.cpp
  mc_rtc/ConfigurationHelpers.cpp
  mc_rtc/DataStore.cpp
  mc_rtc/FlatLog.cpp
  mc_rtc/iterate_binary_log.cpp
  mc_rtc/Logger.cpp
  mc_rtc/MessagePackBuilder.cpp
  mc_rtc/deprecated.cpp
  mc_rtc/logging.cpp
  mc_rtc/path.cpp
  mc_rtc/version.cpp
  ${DEBUG_SOURCE}
)

jrl_target_headers(
  mc_rtc_utils
  PUBLIC
  HEADERS
  ../include/mc_rtc/Configuration.h
  ../include/mc_rtc/ConfigurationHelpers.h
  ../include/mc_rtc/MessagePackBuilder.h
  ../include/mc_rtc/logging.h
  ../include/mc_rtc/fmt_formatters.h
  ../include/mc_rtc/log/FlatLog.h
  ../include/mc_rtc/log/iterate_binary_log.h
  ../include/mc_rtc/log/Logger.h
  ../include/mc_rtc/io_utils.h
  ../include/mc_rtc/utils.h
  ../include/mc_rtc/constants.h
  ../include/mc_rtc/DataStore.h
  ../include/mc_rtc/type_name.h
  ../include/mc_rtc/debug.h
  ../include/mc_rtc/deprecated.h
  ../include/mc_rtc/path.h
  ../include/mc_rtc/pragma.h
  ../include/mc_rtc/shared.h
  ../include/mc_rtc/visual_utils.h
  ../include/mc_rtc/utils/heatmap.h
  ../include/mc_rtc/clock.h
  ../include/mc_rtc/threading/AsyncJob.h
  ../include/mc_rtc/SignalSlot.h
  BASE_DIRS
  ../include
)
jrl_target_headers(
  mc_rtc_utils
  PUBLIC
  HEADERS
  ../src/mc_rtc/internals/json.h
  ../src/mc_rtc/internals/msgpack.h
  ../src/mc_rtc/internals/yaml.h
  ../src/mc_rtc/internals/LogEntry.h
  BASE_DIRS
  ../src
)
jrl_target_headers(
  mc_rtc_utils
  PRIVATE
  HEADERS
  "${VERSION_HEADER}"
  "${PROJECT_BINARY_DIR}/include/mc_rtc/config.h"
  BASE_DIRS
  ${PROJECT_BINARY_DIR}/include
)
jrl_target_headers(
  mc_rtc_utils PUBLIC HEADERS ${PROJECT_BINARY_DIR}/include/mc_rtc/config.h BASE_DIRS
  ${PROJECT_BINARY_DIR}/include
)

add_dependencies(mc_rtc_utils generate_version_header)
target_include_directories(mc_rtc_utils PRIVATE "${PROJECT_BINARY_DIR}/include/mc_rtc")
target_include_directories(
  mc_rtc_utils
  PUBLIC $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
         $<BUILD_INTERFACE:${PROJECT_BINARY_DIR}/include> $<INSTALL_INTERFACE:include>
)
target_compile_definitions(mc_rtc_utils PUBLIC ${BOOST_USE_STACKTRACE_DEFINE})
target_link_libraries(
  mc_rtc_utils
  PUBLIC SpaceVecAlg::SpaceVecAlg Boost::${BOOST_STACKTRACE} Boost::disable_autolinking
         ${YAML_CPP_TARGET} spdlog::spdlog ${CMAKE_DL_LIBS}
  PRIVATE $<BUILD_INTERFACE:mc_rtc_3rd_party::RapidJSON>
)
# link with ros-agnostic functions in mc_rtc_ros_compat
# this is done to keep mc-rtc ros-agnostic, and allow mc_rtc_ros to link against mc_rtc_utils
target_link_libraries(mc_rtc_utils PUBLIC mc_rtc_ros_compat::mc_rtc_ros_compat)
if(TARGET mc_rtc_3rd_party::ROS)
  target_link_libraries(mc_rtc_utils PRIVATE mc_rtc_3rd_party::ROS)
endif()
if(TARGET PkgConfig::mc_rtc_3rd_party_libnotify)
  target_link_libraries(mc_rtc_utils PUBLIC PkgConfig::mc_rtc_3rd_party_libnotify)
  target_compile_definitions(mc_rtc_utils PRIVATE MC_RTC_HAS_LIBNOTIFY)
elseif(HOST_IS_WSL)
  target_compile_definitions(mc_rtc_utils PRIVATE MC_RTC_HAS_WSL_NOTIFY_SEND)
  configure_file(
    mc_rtc/internals/logging.in.h
    "${CMAKE_CURRENT_BINARY_DIR}/mc_rtc/internals/logging.h"
  )
  target_include_directories(mc_rtc_utils PRIVATE "${CMAKE_CURRENT_BINARY_DIR}/mc_rtc")
elseif(WIN32)
  set(WinToast_DIR "${PROJECT_SOURCE_DIR}/3rd-party/WinToast/src")
  target_sources(
    mc_rtc_utils PRIVATE ${WinToast_DIR}/wintoastlib.cpp ${WinToast_DIR}/wintoastlib.h
  )
  target_include_directories(mc_rtc_utils PRIVATE "${WinToast_DIR}")
  target_compile_definitions(mc_rtc_utils PRIVATE MC_RTC_HAS_WINTOAST)
endif()
if(NOT Boost_USE_STATIC_LIBS)
  target_link_libraries(mc_rtc_utils PUBLIC Boost::dynamic_linking)
endif()
if(NOT MC_RTC_BUILD_STATIC)
  target_link_libraries(mc_rtc_utils PRIVATE mpack)
else()
  target_sources(mc_rtc_utils PRIVATE ${PROJECT_SOURCE_DIR}/3rd-party/mpack/mpack.c)
  target_include_directories(
    mc_rtc_utils PUBLIC $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/3rd-party/mpack>
  )
endif()
if("${CMAKE_CXX_COMPILER_ID}" STREQUAL "Clang"
   AND NOT EMSCRIPTEN
   AND NOT APPLE
)
  target_link_libraries(mc_rtc_utils PUBLIC atomic)
endif()
install_mc_rtc_lib(mc_rtc_utils)

add_library(
  mc_rtc_loader SHARED "${CMAKE_CURRENT_BINARY_DIR}/mc_rtc/loader.cpp"
                       ../include/mc_rtc/loader.h ../include/mc_rtc/loader_api.h
)
target_link_libraries(
  mc_rtc_loader PUBLIC Boost::filesystem Boost::disable_autolinking mc_rtc_utils
)
if(NOT Boost_USE_STATIC_LIBS)
  target_link_libraries(mc_rtc_loader PUBLIC Boost::dynamic_linking)
endif()
if(NOT MC_RTC_BUILD_STATIC)
  target_link_libraries(mc_rtc_loader PUBLIC ${LTDL})
endif()
install_mc_rtc_lib(mc_rtc_loader DEPENDS mc_rtc_utils)

add_library(mc_rbdyn SHARED)
target_sources(
  mc_rbdyn
  PRIVATE mc_rbdyn/SCHAddon.cpp
          mc_rbdyn/contact_transform.cpp
          mc_rbdyn/Surface.cpp
          mc_rbdyn/PlanarSurface.cpp
          mc_rbdyn/CylindricalSurface.cpp
          mc_rbdyn/GripperSurface.cpp
          mc_rbdyn/surface_utils.cpp
          mc_rbdyn/surface_hull.cpp
          mc_rbdyn/Contact.cpp
          mc_rbdyn/Robot.cpp
          mc_rbdyn/Robots.cpp
          mc_rbdyn/PolygonInterpolator.cpp
          mc_rbdyn/polygon_utils.cpp
          mc_rbdyn/RobotLoader.cpp
          mc_rbdyn/RobotConverter.cpp
          mc_rbdyn/DistanceLimit.cpp
          mc_rbdyn/ForceSensor.cpp
          mc_rbdyn/RobotModule.cpp
          mc_rbdyn/RobotModule_visual.cpp
          mc_rbdyn/inertia.cpp
          mc_rbdyn/RobotModule_connect.cpp
          mc_rbdyn/configuration_io.cpp
          mc_rbdyn/ZMP.cpp
          mc_control/generic_gripper.cpp
          mc_rbdyn/Device.cpp
          mc_rbdyn/BodySensor.cpp
          mc_rbdyn/Frame.cpp
          mc_rbdyn/RobotFrame.cpp
)
jrl_target_headers(
  mc_rbdyn
  PUBLIC
  HEADERS
  ${PROJECT_SOURCE_DIR}/include/mc_rbdyn/fwd.h
  ${PROJECT_SOURCE_DIR}/include/mc_rbdyn/hat.h
  ${PROJECT_SOURCE_DIR}/include/mc_rbdyn/Contact.h
  ${PROJECT_SOURCE_DIR}/include/mc_rbdyn/contact_transform.h
  ${PROJECT_SOURCE_DIR}/include/mc_rbdyn/CylindricalSurface.h
  ${PROJECT_SOURCE_DIR}/include/mc_rbdyn/GripperSurface.h
  ${PROJECT_SOURCE_DIR}/include/mc_rbdyn/Mimic.h
  ${PROJECT_SOURCE_DIR}/include/mc_rbdyn/PlanarSurface.h
  ${PROJECT_SOURCE_DIR}/include/mc_rbdyn/polygon_utils.h
  ${PROJECT_SOURCE_DIR}/include/mc_rbdyn/PolygonInterpolator.h
  ${PROJECT_SOURCE_DIR}/include/mc_rbdyn/Robot.h
  ${PROJECT_SOURCE_DIR}/include/mc_rbdyn/Robots.h
  ${PROJECT_SOURCE_DIR}/include/mc_rbdyn/RobotLoader.h
  ${PROJECT_SOURCE_DIR}/include/mc_rbdyn/RobotConverter.h
  ${PROJECT_SOURCE_DIR}/include/mc_rbdyn/RobotModule.h
  ${PROJECT_SOURCE_DIR}/include/mc_rbdyn/RobotModule_visual.h
  ${PROJECT_SOURCE_DIR}/include/mc_rbdyn/inertia.h
  ${PROJECT_SOURCE_DIR}/include/mc_rbdyn/RobotModuleMacros.h
  ${PROJECT_SOURCE_DIR}/include/mc_rbdyn/SCHAddon.h
  ${PROJECT_SOURCE_DIR}/include/mc_rbdyn/Surface.h
  ${PROJECT_SOURCE_DIR}/include/mc_rbdyn/rpy_utils.h
  ${PROJECT_SOURCE_DIR}/include/mc_rbdyn/surface_hull.h
  ${PROJECT_SOURCE_DIR}/include/mc_rbdyn/surface_utils.h
  ${PROJECT_SOURCE_DIR}/include/mc_rbdyn/Collision.h
  ${PROJECT_SOURCE_DIR}/include/mc_rbdyn/CompoundJointConstraintDescription.h
  ${PROJECT_SOURCE_DIR}/include/mc_rbdyn/ForceSensor.h
  ${PROJECT_SOURCE_DIR}/include/mc_rbdyn/Flexibility.h
  ${PROJECT_SOURCE_DIR}/include/mc_rbdyn/Springs.h
  ${PROJECT_SOURCE_DIR}/include/mc_rbdyn/Base.h
  ${PROJECT_SOURCE_DIR}/include/mc_rbdyn/BodySensor.h
  ${PROJECT_SOURCE_DIR}/include/mc_rbdyn/configuration_io.h
  ${PROJECT_SOURCE_DIR}/include/mc_rbdyn/lipm_stabilizer/StabilizerConfiguration.h
  ${PROJECT_SOURCE_DIR}/include/mc_rbdyn/lipm_stabilizer/ZMPCCConfiguration.h
  ${PROJECT_SOURCE_DIR}/include/mc_rbdyn/ZMP.h
  ${PROJECT_SOURCE_DIR}/include/mc_control/generic_gripper.h
  ${PROJECT_SOURCE_DIR}/include/mc_rbdyn/Device.h
  ${PROJECT_SOURCE_DIR}/include/mc_rbdyn/Frame.h
  ${PROJECT_SOURCE_DIR}/include/mc_rbdyn/RobotFrame.h
  ${PROJECT_SOURCE_DIR}/include/mc_rbdyn/JointSensor.h
  BASE_DIRS
  ${PROJECT_SOURCE_DIR}/include
)

# tvm is added on purpose to the rbdyn target because it depends on rbdyn
jrl_target_headers(
  mc_rbdyn
  PUBLIC
  HEADERS
  ${PROJECT_SOURCE_DIR}/include/mc_tvm/CollisionFunction.h
  ${PROJECT_SOURCE_DIR}/include/mc_tvm/CoM.h
  ${PROJECT_SOURCE_DIR}/include/mc_tvm/CoMFunction.h
  ${PROJECT_SOURCE_DIR}/include/mc_tvm/CoMInConvexFunction.h
  ${PROJECT_SOURCE_DIR}/include/mc_tvm/CompoundJointFunction.h
  ${PROJECT_SOURCE_DIR}/include/mc_tvm/ContactFunction.h
  ${PROJECT_SOURCE_DIR}/include/mc_tvm/Convex.h
  ${PROJECT_SOURCE_DIR}/include/mc_tvm/DynamicFunction.h
  ${PROJECT_SOURCE_DIR}/include/mc_tvm/Frame.h
  ${PROJECT_SOURCE_DIR}/include/mc_tvm/FrameVelocity.h
  ${PROJECT_SOURCE_DIR}/include/mc_tvm/GazeFunction.h
  ${PROJECT_SOURCE_DIR}/include/mc_tvm/Limits.h
  ${PROJECT_SOURCE_DIR}/include/mc_tvm/JointsSelectorFunction.h
  ${PROJECT_SOURCE_DIR}/include/mc_tvm/Momentum.h
  ${PROJECT_SOURCE_DIR}/include/mc_tvm/MomentumFunction.h
  ${PROJECT_SOURCE_DIR}/include/mc_tvm/OrientationFunction.h
  ${PROJECT_SOURCE_DIR}/include/mc_tvm/PositionFunction.h
  ${PROJECT_SOURCE_DIR}/include/mc_tvm/PositionBasedVisServoFunction.h
  ${PROJECT_SOURCE_DIR}/include/mc_tvm/PostureFunction.h
  ${PROJECT_SOURCE_DIR}/include/mc_tvm/Robot.h
  ${PROJECT_SOURCE_DIR}/include/mc_tvm/RobotFrame.h
  ${PROJECT_SOURCE_DIR}/include/mc_tvm/TransformFunction.h
  ${PROJECT_SOURCE_DIR}/include/mc_tvm/VectorOrientationFunction.h
  BASE_DIRS
  ${PROJECT_SOURCE_DIR}/include
)
target_sources(
  mc_rbdyn
  PRIVATE mc_tvm/CollisionFunction.cpp
          mc_tvm/DistanceFunction.cpp
          mc_tvm/CoM.cpp
          mc_tvm/CoMFunction.cpp
          mc_tvm/CoMInConvexFunction.cpp
          mc_tvm/CompoundJointFunction.cpp
          mc_tvm/ContactFunction.cpp
          mc_tvm/Convex.cpp
          mc_tvm/DynamicFunction.cpp
          mc_tvm/Frame.cpp
          mc_tvm/FrameVelocity.cpp
          mc_tvm/GazeFunction.cpp
          mc_tvm/JointsSelectorFunction.cpp
          mc_tvm/Momentum.cpp
          mc_tvm/MomentumFunction.cpp
          mc_tvm/OrientationFunction.cpp
          mc_tvm/PositionFunction.cpp
          mc_tvm/PositionBasedVisServoFunction.cpp
          mc_tvm/PostureFunction.cpp
          mc_tvm/Robot.cpp
          mc_tvm/RobotFrame.cpp
          mc_tvm/TransformFunction.cpp
          mc_tvm/VectorOrientationFunction.cpp
)
target_link_libraries(
  mc_rbdyn
  PUBLIC RBDyn::Parsers
         Tasks::Tasks
         mc_rtc_loader
         mc_rtc_utils
         mc_filter
         GEOS::geos
         TVM::TVM
  PRIVATE
    mesh_sampling::mesh_sampling # privately links against Qhull::qhull_r Qhull::qhullcpp
)
target_link_libraries(mc_rbdyn PRIVATE Qhull::qhull_r Qhull::qhullcpp)
target_compile_definitions(mc_rbdyn PUBLIC -DUSE_UNSTABLE_GEOS_CPP_API)

if(MC_RTC_BUILD_STATIC)
  # FIXME: confirm that static qhull build still works since mesh_sampling changes with re-entrant qhull
  # we at least will need the same static qhull logic for mesh_sampling
  target_link_libraries(
    mc_rbdyn PRIVATE "-Wl,--no-whole-archive" Qhull::qhullstatic_r
                     "-Wl,--no-whole-archive" Qhull::qhullcpp
  )
else()
  target_link_libraries(mc_rbdyn PRIVATE Qhull::qhull_r Qhull::qhullcpp)
endif()

if(TARGET mc_rtc_3rd_party::ROS)
  target_link_libraries(mc_rbdyn PRIVATE mc_rtc_3rd_party::ROS)
endif()

install_mc_rtc_lib(mc_rbdyn DEPENDS mc_rtc_loader mc_filter mc_rtc_utils)

add_library(mc_rtc_gui SHARED)
target_sources(
  mc_rtc_gui PRIVATE mc_rtc/gui/StateBuilder.cpp mc_rbdyn/gui/RobotConvex.cpp
                     mc_rbdyn/gui/RobotSurface.cpp
)
jrl_target_headers(
  mc_rtc_gui
  PUBLIC
  HEADERS
  ${PROJECT_SOURCE_DIR}/include/mc_rtc/gui/StateBuilder.h
  ${PROJECT_SOURCE_DIR}/include/mc_rtc/gui/StateBuilder.hpp
  ${PROJECT_SOURCE_DIR}/include/mc_rtc/gui/ArrayInput.h
  ${PROJECT_SOURCE_DIR}/include/mc_rtc/gui/ArrayLabel.h
  ${PROJECT_SOURCE_DIR}/include/mc_rtc/gui/Arrow.h
  ${PROJECT_SOURCE_DIR}/include/mc_rtc/gui/Box.h
  ${PROJECT_SOURCE_DIR}/include/mc_rtc/gui/Button.h
  ${PROJECT_SOURCE_DIR}/include/mc_rtc/gui/Checkbox.h
  ${PROJECT_SOURCE_DIR}/include/mc_rtc/gui/ComboInput.h
  ${PROJECT_SOURCE_DIR}/include/mc_rtc/gui/Cylinder.h
  ${PROJECT_SOURCE_DIR}/include/mc_rtc/gui/DataComboInput.h
  ${PROJECT_SOURCE_DIR}/include/mc_rtc/gui/elements.h
  ${PROJECT_SOURCE_DIR}/include/mc_rtc/gui/Ellipsoid.h
  ${PROJECT_SOURCE_DIR}/include/mc_rtc/gui/Force.h
  ${PROJECT_SOURCE_DIR}/include/mc_rtc/gui/Form.h
  ${PROJECT_SOURCE_DIR}/include/mc_rtc/gui/IntegerInput.h
  ${PROJECT_SOURCE_DIR}/include/mc_rtc/gui/Input.h
  ${PROJECT_SOURCE_DIR}/include/mc_rtc/gui/Label.h
  ${PROJECT_SOURCE_DIR}/include/mc_rtc/gui/NumberInput.h
  ${PROJECT_SOURCE_DIR}/include/mc_rtc/gui/NumberSlider.h
  ${PROJECT_SOURCE_DIR}/include/mc_rtc/gui/Pad2D.h
  ${PROJECT_SOURCE_DIR}/include/mc_rtc/gui/Point3D.h
  ${PROJECT_SOURCE_DIR}/include/mc_rtc/gui/Polygon.h
  ${PROJECT_SOURCE_DIR}/include/mc_rtc/gui/Rotation.h
  ${PROJECT_SOURCE_DIR}/include/mc_rtc/gui/Schema.h
  ${PROJECT_SOURCE_DIR}/include/mc_rtc/gui/Sphere.h
  ${PROJECT_SOURCE_DIR}/include/mc_rtc/gui/StringInput.h
  ${PROJECT_SOURCE_DIR}/include/mc_rtc/gui/Trajectory.h
  ${PROJECT_SOURCE_DIR}/include/mc_rtc/gui/Transform.h
  ${PROJECT_SOURCE_DIR}/include/mc_rtc/gui/types.h
  ${PROJECT_SOURCE_DIR}/include/mc_rtc/gui/Visual.h
  ${PROJECT_SOURCE_DIR}/include/mc_rtc/gui/XYTheta.h
  ${PROJECT_SOURCE_DIR}/include/mc_rtc/gui/details/traits.h
  ${PROJECT_SOURCE_DIR}/include/mc_rtc/gui/plot.h
  ${PROJECT_SOURCE_DIR}/include/mc_rtc/gui/plot/Abscissa.h
  ${PROJECT_SOURCE_DIR}/include/mc_rtc/gui/plot/AbscissaOrdinate.h
  ${PROJECT_SOURCE_DIR}/include/mc_rtc/gui/plot/types.h
  ${PROJECT_SOURCE_DIR}/include/mc_rtc/gui/plot/Ordinate.h
  ${PROJECT_SOURCE_DIR}/include/mc_rtc/gui/plot/Polygon.h
  ${PROJECT_SOURCE_DIR}/include/mc_rtc/gui/plot/Polygons.h
  ${PROJECT_SOURCE_DIR}/include/mc_rbdyn/gui/RobotConvex.h
  ${PROJECT_SOURCE_DIR}/include/mc_rbdyn/gui/RobotSurface.h
  BASE_DIRS
  ${PROJECT_SOURCE_DIR}/include
)
target_link_libraries(mc_rtc_gui PUBLIC mc_rbdyn)
install_mc_rtc_lib(mc_rtc_gui DEPENDS mc_rbdyn)

add_subdirectory(mc_robots)

add_library(mc_solver SHARED)
target_sources(
  mc_solver
  PRIVATE mc_solver/BoundedSpeedConstr.cpp
          mc_solver/CollisionsConstraint.cpp
          mc_solver/DistanceConstraint.cpp
          mc_solver/CoMIncPlaneConstr.cpp
          mc_solver/ConstraintSet.cpp
          mc_solver/CompoundJointConstraint.cpp
          mc_solver/ConstraintSetLoader.cpp
          mc_solver/ContactConstraint.cpp
          mc_solver/ContactWrenchMatrixToLambdaMatrix.cpp
          mc_solver/DynamicsConstraint.cpp
          mc_solver/KinematicsConstraint.cpp
          mc_solver/QPSolver.cpp
          mc_solver/TasksQPSolver.cpp
          mc_solver/TVMQPSolver.cpp
          mc_solver/Update.cpp
          mc_solver/UpdateNrVars.cpp
          mc_tasks/MetaTask.cpp
)
jrl_target_headers(
  mc_solver
  PUBLIC
  HEADERS
  ${PROJECT_SOURCE_DIR}/include/mc_solver/utils/Constraint.h
  ${PROJECT_SOURCE_DIR}/include/mc_solver/utils/ContactWrenchMatrixToLambdaMatrix.h
  ${PROJECT_SOURCE_DIR}/include/mc_solver/utils/Update.h
  ${PROJECT_SOURCE_DIR}/include/mc_solver/utils/UpdateNrVars.h
  ${PROJECT_SOURCE_DIR}/include/mc_solver/BoundedSpeedConstr.h
  ${PROJECT_SOURCE_DIR}/include/mc_solver/CollisionsConstraint.h
  ${PROJECT_SOURCE_DIR}/include/mc_solver/CoMIncPlaneConstr.h
  ${PROJECT_SOURCE_DIR}/include/mc_solver/CompoundJointConstraint.h
  ${PROJECT_SOURCE_DIR}/include/mc_solver/ConstraintSet.h
  ${PROJECT_SOURCE_DIR}/include/mc_solver/ContactConstraint.h
  ${PROJECT_SOURCE_DIR}/include/mc_solver/DynamicsConstraint.h
  ${PROJECT_SOURCE_DIR}/include/mc_solver/EqualityConstraint.h
  ${PROJECT_SOURCE_DIR}/include/mc_solver/GenInequalityConstraint.h
  ${PROJECT_SOURCE_DIR}/include/mc_solver/InequalityConstraint.h
  ${PROJECT_SOURCE_DIR}/include/mc_solver/KinematicsConstraint.h
  ${PROJECT_SOURCE_DIR}/include/mc_solver/TVMKinematicsConstraint.h
  ${PROJECT_SOURCE_DIR}/include/mc_solver/GenericLoader.h
  ${PROJECT_SOURCE_DIR}/include/mc_solver/GenericLoader.hpp
  ${PROJECT_SOURCE_DIR}/include/mc_solver/GenInequalityConstraint.h
  ${PROJECT_SOURCE_DIR}/include/mc_solver/InequalityConstraint.h
  ${PROJECT_SOURCE_DIR}/include/mc_solver/QPSolver.h
  ${PROJECT_SOURCE_DIR}/include/mc_solver/TasksQPSolver.h
  ${PROJECT_SOURCE_DIR}/include/mc_solver/TVMQPSolver.h
  ${PROJECT_SOURCE_DIR}/include/mc_tasks/MetaTask.h
  BASE_DIRS
  ${PROJECT_SOURCE_DIR}/include
)
target_link_libraries(mc_solver PUBLIC mc_rbdyn mc_rtc_gui)
install_mc_rtc_lib(mc_solver DEPENDS mc_rbdyn mc_rtc_gui)

add_library(mc_trajectory SHARED)
target_sources(
  mc_trajectory
  PRIVATE mc_trajectory/BSpline.cpp mc_trajectory/InterpolatedRotation.cpp
          mc_trajectory/spline_utils.cpp mc_trajectory/ExactCubic.cpp
)
jrl_target_headers(
  mc_trajectory
  PUBLIC
  HEADERS
  ${PROJECT_SOURCE_DIR}/include/mc_trajectory/Spline.h
  ${PROJECT_SOURCE_DIR}/include/mc_trajectory/Spline.hpp
  ${PROJECT_SOURCE_DIR}/include/mc_trajectory/BSpline.h
  ${PROJECT_SOURCE_DIR}/include/mc_trajectory/InterpolatedRotation.h
  ${PROJECT_SOURCE_DIR}/include/mc_trajectory/spline_utils.h
  ${PROJECT_SOURCE_DIR}/include/mc_trajectory/ExactCubic.h
  ${PROJECT_SOURCE_DIR}/include/mc_trajectory/SequenceInterpolator.h
  ${PROJECT_SOURCE_DIR}/include/mc_trajectory/LinearInterpolation.h
  BASE_DIRS
  ${PROJECT_SOURCE_DIR}/include
)
target_link_libraries(mc_trajectory PUBLIC ndcurves::ndcurves mc_rtc::mc_rtc_gui)
install_mc_rtc_lib(mc_trajectory DEPENDS mc_rtc_gui)

add_library(mc_tasks SHARED)
target_sources(
  mc_tasks
  PRIVATE mc_tasks/TrajectoryTaskGeneric.cpp
          mc_tasks/MomentumTask.cpp
          mc_tasks/PositionTask.cpp
          mc_tasks/TransformTask.cpp
          mc_tasks/OrientationTask.cpp
          mc_tasks/VectorOrientationTask.cpp
          mc_tasks/EndEffectorTask.cpp
          mc_tasks/RelativeEndEffectorTask.cpp
          mc_tasks/CoMTask.cpp
          mc_tasks/AddRemoveContactTask.cpp
          mc_tasks/BSplineTrajectoryTask.cpp
          mc_tasks/ExactCubicTrajectoryTask.cpp
          mc_tasks/ComplianceTask.cpp
          mc_tasks/AdmittanceTask.cpp
          mc_tasks/ImpedanceTask.cpp
          mc_tasks/FirstOrderImpedanceTask.cpp
          mc_tasks/DampingTask.cpp
          mc_tasks/CoPTask.cpp
          mc_tasks/GazeTask.cpp
          mc_tasks/PositionBasedVisServoTask.cpp
          mc_tasks/PostureTask.cpp
          mc_tasks/LookAtTask.cpp
          mc_tasks/LookAtFrameTask.cpp
          mc_tasks/MetaTaskLoader.cpp
          mc_tasks/lipm_stabilizer/StabilizerTask.cpp
          mc_tasks/lipm_stabilizer/StabilizerTask_log_gui.cpp
          mc_tasks/lipm_stabilizer/ZMPCC.cpp
          mc_tasks/lipm_stabilizer/Contact.cpp
)
jrl_target_headers(
  mc_tasks
  PUBLIC
  HEADERS
  ${PROJECT_SOURCE_DIR}/include/mc_tasks/AddRemoveContactTask.h
  ${PROJECT_SOURCE_DIR}/include/mc_tasks/CoMTask.h
  ${PROJECT_SOURCE_DIR}/include/mc_tasks/EndEffectorTask.h
  ${PROJECT_SOURCE_DIR}/include/mc_tasks/MetaTaskLoader.h
  ${PROJECT_SOURCE_DIR}/include/mc_tasks/MomentumTask.h
  ${PROJECT_SOURCE_DIR}/include/mc_tasks/OrientationTask.h
  ${PROJECT_SOURCE_DIR}/include/mc_tasks/VectorOrientationTask.h
  ${PROJECT_SOURCE_DIR}/include/mc_tasks/PositionTask.h
  ${PROJECT_SOURCE_DIR}/include/mc_tasks/SurfaceTransformTask.h
  ${PROJECT_SOURCE_DIR}/include/mc_tasks/TransformTask.h
  ${PROJECT_SOURCE_DIR}/include/mc_tasks/RelativeEndEffectorTask.h
  ${PROJECT_SOURCE_DIR}/include/mc_tasks/SmoothTask.h
  ${PROJECT_SOURCE_DIR}/include/mc_tasks/SplineTrajectoryTask.h
  ${PROJECT_SOURCE_DIR}/include/mc_tasks/SplineTrajectoryTask.hpp
  ${PROJECT_SOURCE_DIR}/include/mc_tasks/BSplineTrajectoryTask.h
  ${PROJECT_SOURCE_DIR}/include/mc_tasks/ExactCubicTrajectoryTask.h
  ${PROJECT_SOURCE_DIR}/include/mc_tasks/TrajectoryTaskGeneric.h
  ${PROJECT_SOURCE_DIR}/include/mc_tasks/ComplianceTask.h
  ${PROJECT_SOURCE_DIR}/include/mc_tasks/AdmittanceTask.h
  ${PROJECT_SOURCE_DIR}/include/mc_tasks/ImpedanceGains.h
  ${PROJECT_SOURCE_DIR}/include/mc_tasks/ImpedanceTask.h
  ${PROJECT_SOURCE_DIR}/include/mc_tasks/DampingTask.h
  ${PROJECT_SOURCE_DIR}/include/mc_tasks/CoPTask.h
  ${PROJECT_SOURCE_DIR}/include/mc_tasks/GazeTask.h
  ${PROJECT_SOURCE_DIR}/include/mc_tasks/PositionBasedVisServoTask.h
  ${PROJECT_SOURCE_DIR}/include/mc_tasks/PostureTask.h
  ${PROJECT_SOURCE_DIR}/include/mc_tasks/LookAtTask.h
  ${PROJECT_SOURCE_DIR}/include/mc_tasks/LookAtFrameTask.h
  ${PROJECT_SOURCE_DIR}/include/mc_tasks/LookAtSurfaceTask.h
  ${PROJECT_SOURCE_DIR}/include/mc_tasks/lipm_stabilizer/StabilizerTask.h
  ${PROJECT_SOURCE_DIR}/include/mc_tasks/lipm_stabilizer/Contact.h
  ${PROJECT_SOURCE_DIR}/include/mc_tasks/lipm_stabilizer/ZMPCC.h
  BASE_DIRS
  ${PROJECT_SOURCE_DIR}/include
)
target_link_libraries(
  mc_tasks
  PUBLIC mc_solver
         mc_rbdyn
         mc_trajectory
         mc_filter
         mc_rtc_utils
         eigen-quadprog::eigen-quadprog
         state-observation::state-observation
)
install_mc_rtc_lib(
  mc_tasks
  DEPENDS
  mc_solver
  mc_rbdyn
  mc_trajectory
  mc_filter
  mc_rtc_utils
)

add_library(mc_planning SHARED)
target_sources(mc_planning PRIVATE mc_planning/Pendulum.cpp)
jrl_target_headers(
  mc_planning PUBLIC HEADERS ${PROJECT_SOURCE_DIR}/include/mc_planning/Pendulum.h
  BASE_DIRS ${PROJECT_SOURCE_DIR}/include
)
target_link_libraries(mc_planning PUBLIC mc_rbdyn)
install_mc_rtc_lib(mc_planning DEPENDS mc_rbdyn)

# header-only
add_library(mc_filter INTERFACE)
jrl_target_headers(
  mc_filter
  PUBLIC
  HEADERS
  ${PROJECT_SOURCE_DIR}/include/mc_filter/LowPass.h
  ${PROJECT_SOURCE_DIR}/include/mc_filter/LowPassFiniteDifferences.h
  ${PROJECT_SOURCE_DIR}/include/mc_filter/ExponentialMovingAverage.h
  ${PROJECT_SOURCE_DIR}/include/mc_filter/LeakyIntegrator.h
  ${PROJECT_SOURCE_DIR}/include/mc_filter/StationaryOffset.h
  ${PROJECT_SOURCE_DIR}/include/mc_filter/utils/clamp.h
  BASE_DIRS
  ${PROJECT_SOURCE_DIR}/include
)
target_link_libraries(mc_filter INTERFACE mc_rtc_utils)
install_mc_rtc_header_lib(mc_filter DEPENDS mc_rtc_utils)

add_library(mc_control SHARED)
target_sources(
  mc_control
  PRIVATE mc_observers/ObserverLoader.cpp
          mc_observers/Observer.cpp
          mc_observers/ObserverPipeline.cpp
          mc_control/CompletionCriteria.cpp
          mc_control/ControllerServer.cpp
          mc_control/ControllerServerConfiguration.cpp
          mc_control/SimulationContactPair.cpp
          mc_control/MCController.cpp
          mc_control/mc_python_controller.cpp
          mc_control/mc_global_controller.cpp
          mc_control/mc_global_controller_configuration.cpp
          mc_control/mc_global_controller_gui.cpp
          mc_control/mc_global_controller_services.cpp
          mc_solver/QPSolver_setContacts.cpp
          mc_control/Ticker.cpp
)

if(MC_RTC_BUILD_STATIC)
  target_sources(
    mc_control PRIVATE mc_control/ControllerLoader.cpp
                       mc_control/GlobalPluginLoader.cpp
  )
endif()

jrl_target_headers(
  mc_control
  PUBLIC
  HEADERS
  ${PROJECT_SOURCE_DIR}/include/mc_control/CompletionCriteria.h
  ${PROJECT_SOURCE_DIR}/include/mc_control/Configuration.h
  ${PROJECT_SOURCE_DIR}/include/mc_control/Contact.h
  ${PROJECT_SOURCE_DIR}/include/mc_control/ControllerServer.h
  ${PROJECT_SOURCE_DIR}/include/mc_control/ControllerServerConfiguration.h
  ${PROJECT_SOURCE_DIR}/include/mc_control/GlobalPlugin.h
  ${PROJECT_SOURCE_DIR}/include/mc_control/GlobalPluginMacros.h
  ${PROJECT_SOURCE_DIR}/include/mc_control/GlobalPlugin_fwd.h
  ${PROJECT_SOURCE_DIR}/include/mc_control/MCController.h
  ${PROJECT_SOURCE_DIR}/include/mc_control/Ticker.h
  ${PROJECT_SOURCE_DIR}/include/mc_control/mc_controller.h
  ${PROJECT_SOURCE_DIR}/include/mc_control/mc_python_controller.h
  ${PROJECT_SOURCE_DIR}/include/mc_control/SimulationContactPair.h
  ${PROJECT_SOURCE_DIR}/include/mc_control/mc_global_controller.h
  BASE_DIRS
  ${PROJECT_SOURCE_DIR}/include
)
jrl_target_headers(
  mc_control
  PUBLIC
  HEADERS
  ${PROJECT_SOURCE_DIR}/include/mc_observers/ObserverLoader.h
  ${PROJECT_SOURCE_DIR}/include/mc_observers/Observer.h
  ${PROJECT_SOURCE_DIR}/include/mc_observers/ObserverPipeline.h
  ${PROJECT_SOURCE_DIR}/include/mc_observers/ObserverMacros.h
  BASE_DIRS
  ${PROJECT_SOURCE_DIR}/include
)
target_link_libraries(
  mc_control PUBLIC mc_tasks mc_solver mc_rtc_loader mc_rtc_utils mc_rtc_gui
)
if(NOT MC_RTC_DISABLE_NETWORK)
  target_link_libraries(mc_control PRIVATE nanomsg)
else()
  target_compile_definitions(mc_control PUBLIC MC_RTC_DISABLE_NETWORK)
endif()
install_mc_rtc_lib(
  mc_control
  DEPENDS
  mc_tasks
  mc_solver
  mc_rtc_loader
  mc_rtc_utils
  mc_rtc_gui
)

add_library(mc_observers ALIAS mc_control)
add_library(mc_rtc::mc_observers ALIAS mc_control)
add_subdirectory(mc_observers)

add_library(mc_control_client SHARED)
target_sources(mc_control_client PRIVATE mc_control/ControllerClient.cpp)
jrl_target_headers(
  mc_control_client PUBLIC HEADERS
  ${PROJECT_SOURCE_DIR}/include/mc_control/ControllerClient.h BASE_DIRS
  ${PROJECT_SOURCE_DIR}/include
)
target_link_libraries(mc_control_client PUBLIC mc_control)
install_mc_rtc_lib(mc_control_client DEPENDS mc_control)

add_subdirectory(mc_control)
