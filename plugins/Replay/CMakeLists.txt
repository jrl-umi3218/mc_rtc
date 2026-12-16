#
# Copyright 2015-2023 CNRS-UM LIRMM, CNRS-AIST JRL
#

set(plugin_SRC "${CMAKE_CURRENT_SOURCE_DIR}/src/Replay.cpp")
set(plugin_HDR "${CMAKE_CURRENT_SOURCE_DIR}/src/Replay.h")

set(AUTOLOAD_Replay_PLUGIN
    OFF
    CACHE INTERNAL "Automatically load Replay plugin"
)
add_plugin(Replay ${plugin_SRC} ${plugin_HDR})

# Keep the build-tree plugin directory separate from the general library
# directory. GlobalPluginPaths is scanned as a plugin directory and must not
# include core libraries or Python extension dependencies.
jrl_target_set_output_directory(
  Replay OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/plugins/Replay
)
