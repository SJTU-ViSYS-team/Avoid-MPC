include(FindPackageHandleStandardArgs)

set(_CASADI_HINTS)
if(DEFINED ENV{CASADI_ROOT})
  list(APPEND _CASADI_HINTS "$ENV{CASADI_ROOT}")
endif()
if(DEFINED ENV{HOME})
  list(APPEND _CASADI_HINTS
    "$ENV{HOME}/local/casadi"
    "$ENV{HOME}/casadi"
  )
endif()
list(APPEND _CASADI_HINTS
  "${CMAKE_CURRENT_SOURCE_DIR}/../../../../thirdparty"
  "/usr/local"
  "/usr"
)

find_path(Casadi_INCLUDE_DIR
  NAMES casadi/casadi.hpp
  HINTS ${_CASADI_HINTS}
  PATH_SUFFIXES include
)

find_library(Casadi_LIBRARY
  NAMES casadi
  HINTS ${_CASADI_HINTS}
  PATH_SUFFIXES lib lib64 build/lib
)

find_package_handle_standard_args(Casadi
  REQUIRED_VARS Casadi_INCLUDE_DIR Casadi_LIBRARY
)

if(Casadi_FOUND)
  message(STATUS "Found CasADi:")
  message(STATUS "  Include: ${Casadi_INCLUDE_DIR}")
  message(STATUS "  Library: ${Casadi_LIBRARY}")
endif()
