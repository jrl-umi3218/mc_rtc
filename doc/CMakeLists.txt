#
# Copyright 2015-2026 CNRS-UM LIRMM, CNRS-AIST JRL
#

set(MC_RTC_JEKYLL_PLUGINS_PATH "${CMAKE_INSTALL_DOCDIR}/jekyll/plugins")

if(MC_RTC_BUILD_DOXYGEN_DOCUMENTATION)
  find_package(Doxygen REQUIRED)

  set(MC_RTC_DOXYGEN_OUTPUT_DIRECTORY
      "${CMAKE_BINARY_DIR}/share/doc/mc_rtc/doxygen"
      CACHE PATH "Doxygen output directory"
  )
  set(MC_RTC_DOXYGEN_HTML_OUTPUT
      "html"
      CACHE STRING "Doxygen HTML output directory"
  )
  set(MC_RTC_DOXYGEN_GENERATE_TAGFILE
      "${MC_RTC_DOXYGEN_OUTPUT_DIRECTORY}/${MC_RTC_DOXYGEN_HTML_OUTPUT}/mc_rtc.doxytag"
      CACHE FILEPATH "mc_rtc Doxygen tagfile"
  )
  set(MC_RTC_DOXYGEN_TAGFILES
      ""
      CACHE STRING "Doxygen dependency tagfiles and link roots"
  )
  set(MC_RTC_DOXYGEN_PREDEFINED
      "PTransformd=PTransform<double> MotionVecd=MotionVec<double> ForceVecd=ForceVec<double> ImpedanceVecd=ImpedanceVec<double> AdmittanceVecd=AdmittanceVec<double> RBInertiad=RBInertia<double> ABInertiad=ABInertia<double>"
      CACHE STRING "Doxygen predefined symbols"
  )
  set(MC_RTC_DOXYGEN_EXTRA_STYLESHEET
      ""
      CACHE STRING "Additional Doxygen stylesheets"
  )
  set(MC_RTC_DOXYGEN_EXTRA_FILES
      ""
      CACHE STRING "Additional Doxygen HTML files"
  )
  set(MC_RTC_DOXYGEN_HTML_HEADER
      ""
      CACHE FILEPATH "Custom Doxygen HTML header template"
  )

  set(MC_RTC_DOXYGEN_TEMPLATE "${CMAKE_CURRENT_SOURCE_DIR}/Doxyfile.extra.in")
  set(MC_RTC_DOXYGEN_CONFIG "${CMAKE_CURRENT_BINARY_DIR}/Doxyfile")
  configure_file("${MC_RTC_DOXYGEN_TEMPLATE}" "${MC_RTC_DOXYGEN_CONFIG}" @ONLY)

  add_custom_target(
    mc_rtc-doxygen ALL
    COMMAND "${DOXYGEN_EXECUTABLE}" "${MC_RTC_DOXYGEN_CONFIG}"
    BYPRODUCTS "${MC_RTC_DOXYGEN_GENERATE_TAGFILE}"
    COMMENT "Generate mc_rtc Doxygen documentation"
    VERBATIM
  )

  install(
    DIRECTORY "${MC_RTC_DOXYGEN_OUTPUT_DIRECTORY}/${MC_RTC_DOXYGEN_HTML_OUTPUT}"
    DESTINATION "${CMAKE_INSTALL_DOCDIR}/doxygen"
    COMPONENT doc
  )
endif()

if(MC_RTC_INSTALL_JEKYLL_PLUGINS)
  install(FILES _plugins/data_page_generator.rb
          DESTINATION ${MC_RTC_JEKYLL_PLUGINS_PATH}
  )

  configure_file(
    _plugins/doxygen.in.rb "${CMAKE_CURRENT_BINARY_DIR}/_plugins/doxygen.rb"
  )
  install(FILES ${CMAKE_CURRENT_BINARY_DIR}/_plugins/doxygen.rb
          DESTINATION ${MC_RTC_JEKYLL_PLUGINS_PATH}
  )

  install(FILES _plugins/include_raw.rb _plugins/link.rb _plugins/pretty_json.rb
          DESTINATION "${MC_RTC_JEKYLL_PLUGINS_PATH}"
  )
endif()

if(MC_RTC_INSTALL_JSON_SCHEMAS)
  install(
    DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/_data/schemas/
    DESTINATION ${MC_RTC_JSON_SCHEMA_PATH}
    FILES_MATCHING
    PATTERN "*.json"
  )
endif()
