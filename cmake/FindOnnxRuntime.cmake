include(FindPackageHandleStandardArgs)

set(_ONNXRUNTIME_HINTS)
if(DEFINED ENV{ONNXRUNTIME_ROOT})
  list(APPEND _ONNXRUNTIME_HINTS "$ENV{ONNXRUNTIME_ROOT}")
endif()
if(DEFINED ENV{HOME})
  list(APPEND _ONNXRUNTIME_HINTS
    "$ENV{HOME}/local/onnxruntime-linux-x64-1.25.0"
    "$ENV{HOME}/local/onnxruntime"
  )
endif()
list(APPEND _ONNXRUNTIME_HINTS
  "/opt/onnxruntime"
  "/usr/local"
  "/usr"
)

find_path(ONNXRUNTIME_INCLUDE_DIR
  NAMES onnxruntime_cxx_api.h
  HINTS ${_ONNXRUNTIME_HINTS}
  PATH_SUFFIXES include
)

find_library(ONNXRUNTIME_LIBRARY
  NAMES onnxruntime
  HINTS ${_ONNXRUNTIME_HINTS}
  PATH_SUFFIXES lib lib64
)

find_package_handle_standard_args(OnnxRuntime
  REQUIRED_VARS ONNXRUNTIME_INCLUDE_DIR ONNXRUNTIME_LIBRARY
)

if(OnnxRuntime_FOUND)
  message(STATUS "Found ONNX Runtime:")
  message(STATUS "  Include: ${ONNXRUNTIME_INCLUDE_DIR}")
  message(STATUS "  Library: ${ONNXRUNTIME_LIBRARY}")
endif()
