# The curb planner and executor RammsCore's controller has, as a program: rammp-mobility's sources, from RammsCore's copy of them.
# README.md, beside this, has how.
cmake_minimum_required(VERSION 3.20)
project(CurbBench CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()
if(MSVC)
  add_compile_options(/Zc:preprocessor /bigobj /utf-8)
else()
  add_compile_options(-ffp-contract=off) # no fused multiply-adds: the same numbers on every processor
endif()
# An index past the end of a std::vector ends the program in every build, as Unreal's arrays do in the editor, rather than plan from
# whatever is there. (Visual Studio 17.14 has another name for it than those before, and refuses the old one.)
if(MSVC AND MSVC_VERSION LESS 1944)
  add_compile_definitions(_CONTAINER_DEBUG_LEVEL=1)
else()
  add_compile_definitions(_MSVC_STL_HARDENING=1 _GLIBCXX_ASSERTIONS _LIBCPP_HARDENING_MODE=_LIBCPP_HARDENING_MODE_FAST)
endif()

set(CORE ${CMAKE_CURRENT_SOURCE_DIR}/../../Source/RammsCore)
set(MOBILITY ${CORE}/Private/ThirdParty/rammp-mobility)
file(GLOB_RECURSE MOBILITY_SOURCES CONFIGURE_DEPENDS ${MOBILITY}/src/*.cpp)
add_library(mobility STATIC ${MOBILITY_SOURCES})
target_include_directories(mobility SYSTEM PUBLIC ${MOBILITY}/include ${MOBILITY}/espp)
find_package(Threads REQUIRED)
target_link_libraries(mobility PUBLIC Threads::Threads)
target_compile_definitions(mobility PUBLIC $<$<CXX_COMPILER_ID:MSVC>:_USE_MATH_DEFINES>) # M_PI, in espp's headers

# The tuning's fields by name, from its declaration, for what sets one from text (src/planner_input.cpp).
set(TUNING_IN ${MOBILITY}/include/rammp_curb/types.hpp)
file(READ ${TUNING_IN} TYPES)
string(REPLACE ";" "," TYPES "${TYPES}")
string(FIND "${TYPES}" "\nstruct Tuning {" AT)
string(SUBSTRING "${TYPES}" ${AT} -1 TYPES)
string(FIND "${TYPES}" "\n}," AT)
string(SUBSTRING "${TYPES}" 0 ${AT} TYPES)
string(REGEX MATCHALL "\n  (float|bool|Vec2d|Vec3d|Gait) [a-z0-9_]+[ ={,]" TYPES "${TYPES}")
set(FIELDS "")
foreach(F ${TYPES})
  string(REGEX REPLACE "\n  ([A-Za-z0-9]+) ([a-z0-9_]+)[ ={,]" "TUNING(\\1, \\2)\n" F "${F}")
  string(APPEND FIELDS "${F}")
endforeach()
file(WRITE ${CMAKE_BINARY_DIR}/generated/curb_tuning_fields.inc "${FIELDS}")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${TUNING_IN})

add_executable(curb_bench src/curb_bench.cpp src/planner_input.cpp)
target_include_directories(curb_bench PRIVATE ${CMAKE_BINARY_DIR}/generated)
target_link_libraries(curb_bench PRIVATE mobility)

# The bench's curbs, and its reading of the tuning's names.
add_executable(input_tests src/input_tests.cpp src/planner_input.cpp)
target_include_directories(input_tests PRIVATE ${CMAKE_BINARY_DIR}/generated)
target_link_libraries(input_tests PRIVATE mobility)

# The stand-in for Unreal that ramms-sim's robot_host builds RammsCore's components on. Nothing else here uses it.
add_executable(shim_tests src/shim_tests.cpp)
target_include_directories(shim_tests PRIVATE shim)
if(NOT MSVC)
  target_compile_options(shim_tests PRIVATE -w)
endif()

enable_testing()
add_test(NAME shim_tests COMMAND shim_tests)
add_test(NAME input_tests COMMAND input_tests)
