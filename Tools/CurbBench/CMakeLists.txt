# RammsCore's curb planner and executor without Unreal: the same source files, on a small stand-in for Unreal's Core (shim/).
# README.md, beside this, has how.
cmake_minimum_required(VERSION 3.20)
project(CurbBench CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

set(CORE ${CMAKE_CURRENT_SOURCE_DIR}/../../Source/RammsCore)

# What Unreal's header tool writes for each header with reflected types, as far as it is needed here (tools/reflect.py).
find_package(Python3 REQUIRED COMPONENTS Interpreter)
execute_process(COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tools/reflect.py ${CMAKE_BINARY_DIR}/generated ${CORE}/Public
  COMMAND_ERROR_IS_FATAL ANY)
file(GLOB REFLECTED CONFIGURE_DEPENDS ${CORE}/Public/*.h)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS tools/reflect.py ${REFLECTED})

set(PARTS Planner PlanTask Executor DryRun TerrainFit SpeedLaw RobotModel Seat Level LoadShare RunStats Safety Stick)
list(TRANSFORM PARTS PREPEND ${CORE}/Private/Curb/RammsCurb OUTPUT_VARIABLE CURB_SOURCES)
list(TRANSFORM CURB_SOURCES APPEND .cpp)
add_library(ramms_curb STATIC ${CURB_SOURCES}
  ${CORE}/Private/Ramms4BarKinematics.cpp ${CORE}/Private/Ramms5BarKinematics.cpp ${CORE}/Private/RammsMotionProfile.cpp)
# standins/ first: what the planner's files name of RammsCore's components, without the components.
target_include_directories(ramms_curb PUBLIC standins shim ${CORE}/Private ${CORE}/Public ${CMAKE_BINARY_DIR}/generated)
if(MSVC)
  target_compile_options(ramms_curb PUBLIC /Zc:preprocessor /bigobj /utf-8 /W0)
else()
  target_compile_options(ramms_curb PUBLIC -w -ffp-contract=off) # no fused multiply-adds: the same numbers on every processor
endif()

# The tuning's fields by name, from its declaration, for what sets one from text (src/planner_input.cpp).
file(READ ${CORE}/Public/RammsCurbNegotiationTypes.h TYPES)
string(REPLACE ";" "," TYPES "${TYPES}")
string(FIND "${TYPES}" "struct RAMMSCORE_API FRammsCurbTuning" AT)
string(SUBSTRING "${TYPES}" ${AT} -1 TYPES)
string(FIND "${TYPES}" "\n}," AT)
string(SUBSTRING "${TYPES}" 0 ${AT} TYPES)
string(REGEX MATCHALL "\n\t(float|bool|FVector2D|FVector|ERammsCurbGait)[ \t]+[A-Za-z0-9_]+ =" TYPES "${TYPES}")
set(FIELDS "")
foreach(F ${TYPES})
  string(REGEX REPLACE "\n\t([A-Za-z0-9_]+)[ \t]+([A-Za-z0-9_]+) =" "TUNING(\\1, \\2)\n" F "${F}")
  string(APPEND FIELDS "${F}")
endforeach()
file(WRITE ${CMAKE_BINARY_DIR}/generated/curb_tuning_fields.inc "${FIELDS}")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${CORE}/Public/RammsCurbNegotiationTypes.h)

find_package(Threads REQUIRED)
add_executable(curb_bench src/curb_bench.cpp src/planner_input.cpp)
target_link_libraries(curb_bench PRIVATE ramms_curb Threads::Threads)

# Every file of the curb's tests but those of what is not built here: the components that drive it, what is drawn, the editor's settings.
# (A new one is built, or breaks the build.)
file(GLOB TEST_SOURCES CONFIGURE_DEPENDS ${CORE}/Private/Tests/RammsCurb*.cpp)
list(FILTER TEST_SOURCES EXCLUDE REGEX "RammsCurb(Assist|DebugView|Preferences|Stick|WheelFollow)Tests\\.cpp$")
add_executable(curb_tests src/curb_tests.cpp ${TEST_SOURCES})
target_link_libraries(curb_tests PRIVATE ramms_curb)

# The stand-in itself, all of it (robot_host in ramms-sim builds on what the planner does not need), and the bench's curbs.
add_executable(shim_tests src/shim_tests.cpp)
target_link_libraries(shim_tests PRIVATE ramms_curb)
add_executable(input_tests src/input_tests.cpp src/planner_input.cpp)
target_link_libraries(input_tests PRIVATE ramms_curb)

enable_testing()
add_test(NAME shim_tests COMMAND shim_tests)
add_test(NAME input_tests COMMAND input_tests)
# In parts, for ctest -j: five minutes of work, most of it the planner's.
foreach(PART RANGE 1 8)
  add_test(NAME curb_tests_${PART} COMMAND curb_tests -p ${PART}/8)
endforeach()
