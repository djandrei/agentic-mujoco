# Copyright 2026 Andrei Dimitrief-Jianu
# SPDX-License-Identifier: Apache-2.0
#
# Agentic-MuJoCo: an MCP server and viewer on top of libmujoco. Everything the
# fork builds is defined here, so that the top-level CMakeLists.txt carries only
# an option and one add_subdirectory (see doc/agentic/upstream-merge.md).

include(FetchContent)
include(third_party_deps/lodepng)
# for the viewer; both are the versions that upstream uses
include(third_party_deps/glfw)
include(third_party_deps/dear_imgui)

find_package(Threads REQUIRED)
find_package(Boost 1.74 REQUIRED)
find_package(OpenSSL REQUIRED)
find_package(Python3 3.8 COMPONENTS Interpreter REQUIRED)  # makes the built-in manual

FetchContent_Declare(
  agentic_nlohmann_json
  URL https://github.com/nlohmann/json/releases/download/v3.12.0/json.tar.xz
  URL_HASH SHA256=42f6e95cad6ec532fd372391373363b62a14af6d771056dbfc86160e6dfff7aa
)
FetchContent_MakeAvailable(agentic_nlohmann_json)

# Version: the release version is in agentic/VERSION; the commit comes from git,
# or from agentic/COMMIT in a release tarball.
file(STRINGS ${CMAKE_CURRENT_SOURCE_DIR}/VERSION AGENTIC_VERSION LIMIT_COUNT 1)
if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/COMMIT)
  file(STRINGS ${CMAKE_CURRENT_SOURCE_DIR}/COMMIT AGENTIC_COMMIT LIMIT_COUNT 1)
else()
  execute_process(
    COMMAND git rev-parse --short=9 HEAD
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    OUTPUT_VARIABLE AGENTIC_COMMIT
    OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET
  )
endif()
if(NOT AGENTIC_COMMIT)
  set(AGENTIC_COMMIT unknown)
endif()
configure_file(BuildConfig.h.in ${CMAKE_CURRENT_BINARY_DIR}/generated/agentic/BuildConfig.h @ONLY)

# Sources are listed by pattern: every .cc file below agentic/ belongs to the
# library, except tests (*_test.cc) and the program's main file.
file(GLOB_RECURSE AGENTIC_SOURCES CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/*.cc)
set(AGENTIC_TEST_SOURCES ${AGENTIC_SOURCES})
list(FILTER AGENTIC_TEST_SOURCES INCLUDE REGEX "_test\\.cc$")
list(FILTER AGENTIC_SOURCES EXCLUDE REGEX "(_test|/app/Main)\\.cc$")

add_library(agentic_imgui_glfw STATIC ${MUJOCO_DEAR_IMGUI_SOURCE_DIR}/backends/imgui_impl_glfw.cpp)
target_link_libraries(agentic_imgui_glfw PUBLIC dear_imgui glfw)

# agentic_embed(FUNCTION FILE) builds a file into the program;
# mcp::embedded::FUNCTION(), declared in Embedded.h, returns its text.
function(agentic_embed FUNCTION FILE)
  set(SOURCE ${CMAKE_CURRENT_BINARY_DIR}/generated/embed_${FUNCTION}.cc)
  file(CONFIGURE OUTPUT ${SOURCE} @ONLY CONTENT [[
#include "agentic/Embedded.h"
__asm__(
    ".section .rodata\n"
    ".global agentic_embed_@FUNCTION@\n"
    ".global agentic_embed_@FUNCTION@_end\n"
    "agentic_embed_@FUNCTION@:\n"
    ".incbin \"@FILE@\"\n"
    "agentic_embed_@FUNCTION@_end:\n"
    ".previous\n");
extern "C" const char agentic_embed_@FUNCTION@[], agentic_embed_@FUNCTION@_end[];
std::string_view mcp::embedded::@FUNCTION@() {
  return {agentic_embed_@FUNCTION@, agentic_embed_@FUNCTION@_end};
}
]])
  # link-time optimisation may separate the assembly from its symbols
  set_source_files_properties(
    ${SOURCE} PROPERTIES OBJECT_DEPENDS ${FILE} COMPILE_OPTIONS -fno-lto
  )
  target_sources(agentic_core PRIVATE ${SOURCE})
endfunction()

add_library(agentic_core STATIC ${AGENTIC_SOURCES})
agentic_embed(hosts ${CMAKE_CURRENT_SOURCE_DIR}/hosts.json)
agentic_embed(menagerie ${CMAKE_CURRENT_SOURCE_DIR}/library/menagerie.json)

# The manual is made from MuJoCo's documentation, so that it fits the version.
set(AGENTIC_MANUAL ${CMAKE_CURRENT_BINARY_DIR}/generated/manual.json)
file(GLOB AGENTIC_MANUAL_SOURCES CONFIGURE_DEPENDS
     ${PROJECT_SOURCE_DIR}/doc/*.rst ${PROJECT_SOURCE_DIR}/doc/computation/*.rst
     ${PROJECT_SOURCE_DIR}/doc/programming/*.rst
)
add_custom_command(
  OUTPUT ${AGENTIC_MANUAL}
  COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/docs/make_manual.py
          ${PROJECT_SOURCE_DIR} ${AGENTIC_MANUAL}
  DEPENDS docs/make_manual.py ${AGENTIC_MANUAL_SOURCES} ${PROJECT_SOURCE_DIR}/src/xml/mjcf.schema
          ${PROJECT_SOURCE_DIR}/doc/generate/mjcf_schema.py
  VERBATIM
)
agentic_embed(manual ${AGENTIC_MANUAL})
agentic_embed(guideFirstRobot ${CMAKE_CURRENT_SOURCE_DIR}/docs/guides/first-robot.md)
agentic_embed(guideChoosingMotors ${CMAKE_CURRENT_SOURCE_DIR}/docs/guides/choosing-motors.md)
agentic_embed(guideFixingInstability ${CMAKE_CURRENT_SOURCE_DIR}/docs/guides/fixing-instability.md)
agentic_embed(guideCadParts ${CMAKE_CURRENT_SOURCE_DIR}/docs/guides/cad-parts.md)
agentic_embed(guideBalancing ${CMAKE_CURRENT_SOURCE_DIR}/docs/guides/balancing.md)
target_compile_features(agentic_core PUBLIC cxx_std_20)
target_include_directories(
  agentic_core PUBLIC ${PROJECT_SOURCE_DIR} ${CMAKE_CURRENT_BINARY_DIR}/generated
)
target_include_directories(agentic_core SYSTEM PUBLIC ${Boost_INCLUDE_DIRS})
target_link_libraries(
  agentic_core
  PUBLIC mujoco::mujoco
         nlohmann_json::nlohmann_json
         OpenSSL::SSL
         OpenSSL::Crypto
         Threads::Threads
         ${CMAKE_DL_LIBS}
  PRIVATE lodepng agentic_imgui_glfw dear_imgui_OpenGL3
)

add_executable(agentic_mujoco app/Main.cc)
set_target_properties(agentic_mujoco PROPERTIES OUTPUT_NAME agentic-mujoco)
target_link_libraries(agentic_mujoco PRIVATE agentic_core)
install(TARGETS agentic_mujoco RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR} COMPONENT agentic)
install(FILES hosts.json DESTINATION ${CMAKE_INSTALL_DATADIR}/agentic-mujoco COMPONENT agentic)

if(BUILD_TESTING AND MUJOCO_BUILD_TESTS)
  enable_testing()
  add_executable(agentic_tests ${AGENTIC_TEST_SOURCES})
  target_compile_definitions(
    agentic_tests PRIVATE AGENTIC_SOURCE_ROOT="${PROJECT_SOURCE_DIR}"
  )
  target_link_libraries(agentic_tests PRIVATE agentic_core tinyxml2 lodepng gmock gtest_main)
  include(GoogleTest)
  gtest_discover_tests(
    agentic_tests TEST_PREFIX agentic. DISCOVERY_TIMEOUT 60 PROPERTIES TIMEOUT 300
  )
  add_subdirectory(${PROJECT_SOURCE_DIR}/test/agentic ${CMAKE_CURRENT_BINARY_DIR}/e2e)
endif()
