if(NOT DEFINED MC_RTC_DOCUMENTATION_TEMPLATE)
  message(FATAL_ERROR "MC_RTC_DOCUMENTATION_TEMPLATE is required")
endif()
if(NOT DEFINED MC_RTC_DOXYFILE)
  message(FATAL_ERROR "MC_RTC_DOXYFILE is required")
endif()
if(NOT DEFINED DOXYGEN_EXECUTABLE)
  find_program(DOXYGEN_EXECUTABLE doxygen REQUIRED)
endif()

configure_file("${MC_RTC_DOCUMENTATION_TEMPLATE}" "${MC_RTC_DOXYFILE}" @ONLY)

execute_process(
  COMMAND "${DOXYGEN_EXECUTABLE}" "${MC_RTC_DOXYFILE}" RESULT_VARIABLE result
)
if(NOT result EQUAL 0)
  message(FATAL_ERROR "Doxygen failed with exit code ${result}")
endif()
