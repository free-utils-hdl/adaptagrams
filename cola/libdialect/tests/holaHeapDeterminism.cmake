if(NOT DEFINED TEST_EXE OR NOT DEFINED WORK_DIR)
    message(FATAL_ERROR "TEST_EXE and WORK_DIR must be defined")
endif()

set(HOLA_DETERMINISM_CASES
    v10e10
    v20e20
    v30e30
    v40e40
    v50e50
    chains)

foreach(case_name IN LISTS HOLA_DETERMINISM_CASES)
    execute_process(
        COMMAND ${CMAKE_COMMAND} -E env ARENA=asc "${TEST_EXE}" "${case_name}"
        WORKING_DIRECTORY "${WORK_DIR}"
        OUTPUT_VARIABLE asc_out
        ERROR_VARIABLE asc_err
        RESULT_VARIABLE asc_rc)
    if(NOT asc_rc EQUAL 0)
        message(FATAL_ERROR "case ${case_name} ARENA=asc failed (${asc_rc}):\n${asc_out}\n${asc_err}")
    endif()

    execute_process(
        COMMAND ${CMAKE_COMMAND} -E env ARENA=desc "${TEST_EXE}" "${case_name}"
        WORKING_DIRECTORY "${WORK_DIR}"
        OUTPUT_VARIABLE desc_out
        ERROR_VARIABLE desc_err
        RESULT_VARIABLE desc_rc)
    if(NOT desc_rc EQUAL 0)
        message(FATAL_ERROR "case ${case_name} ARENA=desc failed (${desc_rc}):\n${desc_out}\n${desc_err}")
    endif()

    if(NOT asc_out STREQUAL desc_out)
        message(FATAL_ERROR "heap layout changed ${case_name}:\n--- ARENA=asc ---\n${asc_out}\n--- ARENA=desc ---\n${desc_out}")
    endif()
endforeach()
