cmake_minimum_required(VERSION 3.27)
project(fp32-ximera-fsw-algorithms)

macro(add_algorithm name)

  file(GLOB source_files
       "${PROJECT_SOURCE_DIR}/algorithms/${name}/*Algorithm.cpp"
       "${PROJECT_SOURCE_DIR}/algorithms/${name}/*Algorithm_c.cpp")
  set(target_name "${name}")

  add_library(${target_name} OBJECT ${source_files})

  target_include_directories(${target_name} PRIVATE ${PROJECT_SOURCE_DIR}/algorithms/${name})
  target_include_directories(${target_name} PRIVATE ${PROJECT_SOURCE_DIR})
  target_include_directories(${target_name} PRIVATE ${PROJECT_SOURCE_DIR}/algorithms)
  target_include_directories(${target_name} PRIVATE ${EIGEN3_DIR})

  # FswUtilities supplies the "utilities/fsw/..." include prefix (the algorithms/
  # dir) as a usage requirement, the same way the xmera module build consumes it.
  target_link_libraries(${target_name} PRIVATE FswUtilities)

  # The freestanding compile setup is specific to this standalone build path
  # (the xmera module build uses hosted Eigen), so it lives here, not on the
  # shared FswUtilities target.
  # Included via -include to ensure it's included before any other translation unit
  target_compile_options(${target_name} PRIVATE
    -include ${EIGEN3_DIR}/Eigen/src/Freestanding/all_freestanding.hpp
  )

  set_target_properties(${target_name} PROPERTIES ARCHIVE_OUTPUT_DIRECTORY ${PROJECT_BINARY_DIR}/lib)

  # EIGEN_FREESTANDING selects Eigen's freestanding code paths. It is deliberately
  # not paired with -ffreestanding here: on host presets we want those code paths
  # compiled against the host libc, so __STDC_HOSTED__ stays 1 and Eigen's
  # freestanding shims (freestanding_math.h and friends) defer to <cmath> etc.
  # Only riscv32-toolchain.cmake passes -ffreestanding, where the shims take over.
  target_compile_definitions(${target_name} PRIVATE EIGEN_FREESTANDING=1)

  message(STATUS "Added algorithms ${target_name}")
endmacro()

macro(generate_ada_spec algorithm_name ada_specs)
  set(ada_spec "${BINDINGS_DIR}/${algorithm_name}Algorithm_c.ads")

  add_custom_command(
    OUTPUT "${ada_spec}"
    WORKING_DIRECTORY "${BINDINGS_DIR}"
    COMMAND ${CMAKE_CXX_COMPILER}
            "-c"
            "-fdump-ada-spec"
            "-C" "${PROJECT_SOURCE_DIR}/algorithms/${algorithm_name}/${algorithm_name}Algorithm_c.h"
            -I${PROJECT_SOURCE_DIR}
            -I${PROJECT_SOURCE_DIR}/algorithms/${algorithm_name}
            -I${PROJECT_SOURCE_DIR}/algorithms
            -I${EIGEN3_DIR}
            "-DEIGEN_FREESTANDING=1"
    COMMENT "Generating Ada spec: ${ada_spec}"
    VERBATIM
  )

  list(APPEND ada_specs "${ada_spec}")
endmacro()

# 1) Force C++23, PIC
set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

# 2) Ensure CMAKE_BUILD_TYPE is defined (default=Release)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE "Release" CACHE STRING "Choose Debug or Release" FORCE)
endif()
string(TOUPPER "${CMAKE_BUILD_TYPE}" BUILD_TYPE_UPPER)
message(STATUS "Build type: ${BUILD_TYPE_UPPER}")

# 3) Native Linux flags (only when not cross-compiling)
if(NOT CMAKE_CROSSCOMPILING)
  # Set these absolutely rather than appending. Appending to the cache variable
  # and re-FORCE-ing it re-reads the value written by the previous configure, so
  # every reconfigure grew the flags (they had reached "-g -O0 -g -O0 -g -O0 -g").
  # Assigning the final value is idempotent and repairs caches already polluted
  # by the old behaviour. Per-target flags belong on the target, not here.
  if(BUILD_TYPE_UPPER STREQUAL "DEBUG")
    message(STATUS "Configuring native Linux Debug flags")
    set(CMAKE_C_FLAGS_DEBUG   "-O0 -g" CACHE STRING "" FORCE)
    set(CMAKE_CXX_FLAGS_DEBUG "-O0 -g" CACHE STRING "" FORCE)
  else()
    message(STATUS "Configuring native Linux Release flags")
    set(CMAKE_C_FLAGS_RELEASE   "-O3 -DNDEBUG" CACHE STRING "" FORCE)
    set(CMAKE_CXX_FLAGS_RELEASE "-O3 -DNDEBUG" CACHE STRING "" FORCE)
  endif()
endif()

# 4) Eigen include (always /home/user/eigen) and project headers
# Let user override via -DEIGEN3_DIR=... or environment
set(EIGEN3_DIR "$ENV{EIGEN3_DIR}" CACHE PATH "Path to Eigen root (directory containing 'Eigen/')")
# Fallback default if not provided
if(NOT EIGEN3_DIR)
  set(EIGEN3_DIR "/home/user/eigen" CACHE PATH "Path to Eigen root" FORCE)
endif()
# Normalize to absolute so generators don’t see it as relative
get_filename_component(EIGEN3_DIR "${EIGEN3_DIR}" ABSOLUTE)
# Sanity check
if(NOT IS_DIRECTORY "${EIGEN3_DIR}/Eigen")
  message(FATAL_ERROR "Eigen not found under ${EIGEN3_DIR}")
endif()

# Define the header-only FswUtilities target before add_algorithm() links it.
# It carries only the "utilities/fsw/..." include prefix; Eigen and the
# freestanding flags are added per-algorithm above (this build is freestanding;
# the xmera module build is not, which is why those are not on the target).
add_subdirectory(algorithms/utilities/fsw)

# "rwMotorVoltage" "stepperMotorController"
set(algorithms
    "regionsOfInterestPrune"
    "regionsOfInterestSelect"
    "cobConverter"
    "attRefCorrection"
    "attTrackingError"
    "axisToGimbalAngles"
    "averageMimuData"
    "averageRwSpeedData"
    "bodyRateMiscompare"
    "celestialTwoBodyPoint"
    "stPlatformAttitude"
    "centerOfBrightness"
    "cssComm"
    "cssWeightedLeastSquares"
    "dvAccumulation"
    "dvGuidance"
    "dvManeuver"
    "ephemeridesRecenter"
    "flybyFilter"
    "flybyPoint"
    "gimbalAnglesToMotorAngles"
    "gimbalAnglesToMotorAnglesTable"
    "hillPoint"
    "inertial3D"
    "inertialFilter"
    "inertialUKF"
    "mimuMajorityVote"
    "momentumManagement"
    "mrpFeedback"
    "mrpPD"
    "mrpRotation"
    "mrpSteering"
    "navAggregate"
    "oeStateEphem"
    "rwMotorTorque"
    "rwMotorVoltage"
    "solarArrayReference"
    "stepperMotorController"
    "sunlineEphem"
    "sunlineFilter"
    "sunAvoidance"
    "sunSearchPoint"
    "thrFiringRemainder"
    "thrFiringSchmitt"
    "thrustMapping"
    "thrustVectoring"
    "timeClosestApproach"
    "triad"
    "vectorDutyCycle"
)
foreach(algorithm_name IN LISTS algorithms)
  add_algorithm(${algorithm_name})
endforeach()

# 7) Build the static library (libgncAlgorithms.a)
set(combined_objects)
foreach(lib ${algorithms})
    list(APPEND combined_objects $<TARGET_OBJECTS:${lib}>)
endforeach()

add_library(gncAlgorithms STATIC ${combined_objects})

# Place the archive in build/lib/
set_target_properties(gncAlgorithms PROPERTIES
  ARCHIVE_OUTPUT_DIRECTORY ${PROJECT_BINARY_DIR}/lib
)

target_link_libraries(gncAlgorithms PUBLIC FswUtilities)

if(GENERATE_ADA_BINDINGS)
  # 8) Generate Ada bindings (always, for both Linux and RISC-V)
  set(BINDINGS_DIR "${PROJECT_BINARY_DIR}/bindings")
  file(MAKE_DIRECTORY "${BINDINGS_DIR}")

  set(ada_specs "")
  foreach(module_name IN LISTS algorithms)
    generate_ada_spec(${module_name} ada_specs)
  endforeach()

  add_custom_target(generate_ada_bindings ALL
    DEPENDS ${ada_specs}
  )
  add_dependencies(gncAlgorithms generate_ada_bindings)
endif()

# 9) Usage summary:
# Native Linux (Debug):
#   mkdir build_linux_debug && cd build_linux_debug
#   cmake -DCMAKE_BUILD_TYPE=Debug ..
#   make
#
# Native Linux (Release):
#   mkdir build_linux_release && cd build_linux_release
#   cmake -DCMAKE_BUILD_TYPE=Release ..
#   make
#
# RISC-V 32 (Debug, Ada bindings):
#   mkdir build_riscv_debug && cd build_riscv_debug
#   cmake -DCMAKE_BUILD_TYPE=Debug \
#         -DCMAKE_TOOLCHAIN_FILE=../riscv32-toolchain.cmake \
#         ..
#   make
#
# RISC-V 32 (Release, Ada bindings):
#   mkdir build_riscv_release && cd build_riscv_release
#   cmake -DCMAKE_BUILD_TYPE=Release \
#         -DCMAKE_TOOLCHAIN_FILE=../riscv32-toolchain.cmake \
#         ..
#   make
#
# The generated Ada specs are in <build_dir>/bindings/*.ads
# The static archive is in <build_dir>/lib/libgncAlgorithms.a
