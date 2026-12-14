if(NOT DEFINED BINARY OR NOT EXISTS "${BINARY}")
  message(FATAL_ERROR "A copied native build executable is required")
endif()
file(RPATH_REMOVE FILE "${BINARY}")
