cmake_minimum_required(VERSION 3.14)
project(pyroki_cpp VERSION 0.1.0 LANGUAGES CXX)

# Set C++ standard
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Export compile commands for VSCode IntelliSense
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

# Compiler flags
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wall -Wextra")
set(CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE} -O3")
set(CMAKE_CXX_FLAGS_DEBUG "${CMAKE_CXX_FLAGS_DEBUG} -g")

# Find dependencies
find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(Ceres REQUIRED)
find_package(pinocchio REQUIRED)
find_package(proxsuite REQUIRED)

# Include directories
include_directories(
    ${PROJECT_SOURCE_DIR}/include
    ${EIGEN3_INCLUDE_DIR}
    ${CERES_INCLUDE_DIRS}
    ${pinocchio_INCLUDE_DIRS}
    ${proxsuite_INCLUDE_DIRS}
)

# Library sources
set(PYROKI_SOURCES
    src/robot.cpp
    src/solver.cpp
)

# Create library
add_library(pyroki SHARED ${PYROKI_SOURCES})

target_link_libraries(pyroki
    PUBLIC
        Eigen3::Eigen
        ${CERES_LIBRARIES}
        pinocchio::pinocchio
        proxsuite::proxsuite
)

target_include_directories(pyroki
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
)

# Examples
option(BUILD_EXAMPLES "Build example programs" ON)

if(BUILD_EXAMPLES)
    add_executable(basic_ik_example examples/basic_ik_example.cpp)
    target_link_libraries(basic_ik_example pyroki)
    
    add_executable(qp_ik_example examples/qp_ik_example.cpp)
    target_link_libraries(qp_ik_example pyroki)
    
    add_executable(ik_comparison examples/ik_comparison.cpp)
    target_link_libraries(ik_comparison pyroki)
    
    add_executable(debug_model_info examples/debug_model_info.cpp)
    target_link_libraries(debug_model_info pyroki)
endif()

# Installation
install(TARGETS pyroki
    EXPORT pyrokiTargets
    LIBRARY DESTINATION lib
    ARCHIVE DESTINATION lib
    RUNTIME DESTINATION bin
    INCLUDES DESTINATION include
)

install(DIRECTORY include/pyroki
    DESTINATION include
    FILES_MATCHING PATTERN "*.h"
)

# Print configuration summary
message(STATUS "")
message(STATUS "=== PyRoki C++ Configuration ===")
message(STATUS "Build type: ${CMAKE_BUILD_TYPE}")
message(STATUS "C++ standard: ${CMAKE_CXX_STANDARD}")
message(STATUS "Eigen3 version: ${Eigen3_VERSION}")
message(STATUS "Ceres version: ${Ceres_VERSION}")
message(STATUS "Pinocchio version: ${pinocchio_VERSION}")
message(STATUS "Build examples: ${BUILD_EXAMPLES}")
message(STATUS "================================")
message(STATUS "")
