# Copyright 2026 Andrei Dimitrief-Jianu
# SPDX-License-Identifier: Apache-2.0
#
# End-to-end tests: a standard-library Python client drives the built program.

find_package(Python3 3.8 COMPONENTS Interpreter REQUIRED QUIET)

# agentic_e2e(NAME SCRIPT [ARGUMENTS...])
function(agentic_e2e NAME SCRIPT)
  add_test(NAME agentic-e2e-${NAME}
           COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/${SCRIPT}
                   $<TARGET_FILE:agentic_mujoco> ${ARGN}
  )
  set_tests_properties(agentic-e2e-${NAME} PROPERTIES TIMEOUT 600)
endfunction()

agentic_e2e(launch launch_check.py)
agentic_e2e(project project_check.py)
agentic_e2e(model model_check.py)
agentic_e2e(tool-list list_tools.py ${PROJECT_SOURCE_DIR}/doc/agentic/tools.md --check)
agentic_e2e(view view_check.py)
agentic_e2e(edit edit_check.py)
agentic_e2e(sim sim_check.py)
agentic_e2e(design design_check.py)
agentic_e2e(library library_check.py)
agentic_e2e(docs docs_check.py)
agentic_e2e(hosting hosting_check.py)
agentic_e2e(viewer viewer_check.py)
