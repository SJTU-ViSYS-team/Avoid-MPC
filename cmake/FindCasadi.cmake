# Find casadi package
find_path(Casadi_INCLUDE_DIR casadi/casadi.hpp
    PATHS
    $ENV{CASADI_ROOT}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/../../../../thirdparty/include
    /home/zlz/local/casadi/include
    /home/zlz/casadi
    /usr/local/include
    /usr/include
    /use/include
)

find_library(Casadi_LIBRARY NAMES casadi
    PATHS
    $ENV{CASADI_ROOT}/lib
    ${CMAKE_CURRENT_SOURCE_DIR}/../../../../thirdparty/lib/
    /home/zlz/local/casadi/lib
    /home/zlz/casadi/build/lib
    /usr/local/lib
    /usr/lib
    /use/lib
)

# Check if casadi is found
if(Casadi_INCLUDE_DIR AND Casadi_LIBRARY)
    set(Casadi_FOUND TRUE)
else()
    set(Casadi_FOUND FALSE)
endif()

# Provide information about casadi
if(Casadi_FOUND)
    message(STATUS "Found casadi:")
    message(STATUS "  Include: ${Casadi_INCLUDE_DIR}")
    message(STATUS "  Library: ${Casadi_LIBRARY}")
else()
    message(FATAL_ERROR "casadi not found!")
endif()

# Set include directories
include_directories(${Casadi_INCLUDE_DIR})

# Set libraries
set(LIBS ${Casadi_LIBRARY})
