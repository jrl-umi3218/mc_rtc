#
# Copyright 2015-2019 CNRS-UM LIRMM, CNRS-AIST JRL
#

macro(add_robot robot_base)
  set(lib_name "mc_robots_${robot_base}")
  set(robot_SRC "${CMAKE_CURRENT_SOURCE_DIR}/${robot_base}.cpp")
  set(robot_HDR "${CMAKE_CURRENT_SOURCE_DIR}/${robot_base}.h")
  if(MC_RTC_BUILD_STATIC)
    target_sources(mc_rbdyn PRIVATE ${robot_SRC} ${robot_HDR})
    target_include_directories(mc_rbdyn PRIVATE "../../include/mc_robots")
  else()
    add_library(${lib_name} SHARED ${robot_SRC})
    # XXX(v2): we probably want to mimic the install tree here
    jrl_target_set_output_directory(
      ${lib_name} OUTPUT_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}
    )
    jrl_target_generate_config_header(
      ${lib_name} PUBLIC VERSION "${PROJECT_VERSION}" FILENAME
      "mc_robots/${robot_base}/api.h"
    )
    jrl_target_headers(
      ${lib_name} PRIVATE HEADERS ${robot_HDR} BASE_DIR ${PROJECT_DIR}/src
    )
    set_target_properties(
      ${lib_name}
      PROPERTIES FOLDER robots
                 BUILD_RPATH "$ORIGIN/../../lib"
                 SKIP_BUILD_RPATH FALSE
                 BUILD_RPATH_USE_ORIGIN TRUE
    )
    target_link_libraries(${lib_name} PUBLIC mc_rbdyn)
    target_include_directories(${lib_name} PRIVATE "../../include/mc_robots")
    install(
      TARGETS ${lib_name}
      ARCHIVE
        DESTINATION
          "${MC_ROBOTS_LIBRARY_INSTALL_PREFIX}$<$<CONFIG:debug>:${MC_RTC_LOADER_DEBUG_SUFFIX}>"
      LIBRARY
        DESTINATION
          "${MC_ROBOTS_LIBRARY_INSTALL_PREFIX}$<$<CONFIG:debug>:${MC_RTC_LOADER_DEBUG_SUFFIX}>"
      RUNTIME
        DESTINATION
          "${MC_ROBOTS_RUNTIME_INSTALL_PREFIX}$<$<CONFIG:debug>:${MC_RTC_LOADER_DEBUG_SUFFIX}>"
    )
  endif()
endmacro()

add_robot(env)
add_robot(json)

macro(append_aliases PATH VAR NAME)
  file(GLOB URDF_FILES ${PATH}/urdf/*.urdf)
  foreach(URDF ${URDF_FILES})
    get_filename_component(URDF_NAME "${URDF}" NAME_WE)
    list(APPEND ${VAR} "${NAME}/${URDF_NAME}: [${NAME}, \"${PATH}\", ${URDF_NAME}]")
  endforeach()
  string(REPLACE ";" "\n" ${VAR} "${${VAR}}")
endmacro()

macro(generate_aliases PATH ALIASES FILE_IN FILE_OUT)
  set(${ALIASES})
  set(PATH_OUT "${CMAKE_CURRENT_BINARY_DIR}/aliases/${FILE_OUT}")
  configure_file("${FILE_IN}" "${PATH_OUT}")
  if(CMAKE_CONFIGURATION_TYPES)
    file(
      GENERATE
      OUTPUT "${CMAKE_CURRENT_BINARY_DIR}/$<CONFIGURATION>/aliases/${FILE_OUT}"
      INPUT "${PATH_OUT}"
    )
  endif()
  install(FILES "${PATH_OUT}"
          DESTINATION "${MC_ROBOTS_RUNTIME_INSTALL_PREFIX}/aliases/"
  )
endmacro()

if(EXISTS "${MC_INT_OBJ_DESCRIPTION_PATH}")
  append_aliases("${MC_INT_OBJ_DESCRIPTION_PATH}" OBJECT_ALIASES object)
  generate_aliases(
    "${MC_INT_OBJ_DESCRIPTION_PATH}" ${OBJECT_ALIASES} object_aliases.in.yml
    object_aliases.yml
  )
  append_aliases("${MC_INT_OBJ_DESCRIPTION_PATH}" ENV_ALIASES env)
endif()

if(EXISTS "${MC_ENV_DESCRIPTION_PATH}")
  append_aliases("${MC_ENV_DESCRIPTION_PATH}" ENV_ALIASES env)
  generate_aliases(
    "${MC_ENV_DESCRIPTION_PATH}" ${ENV_ALIASES} env_aliases.in.yml env_aliases.yml
  )
endif()

add_robot(jvrc1)
if(TARGET jvrc1)
  set_target_properties(jvrc1 PROPERTIES COMPILE_FLAGS "-DMC_ROBOTS_EXPORTS")
else()
  set_target_properties(mc_rbdyn PROPERTIES COMPILE_FLAGS "-DMC_ROBOTS_EXPORTS")
endif()
