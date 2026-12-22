
# libvpsc tests

function(add_vpsc_test)

    set(options)

    set(oneValueArgs
        NAME
    )

    set(multiValueArgs
      SOURCES
    )

    cmake_parse_arguments(
        VPSC_TEST 
        "${options}" "${oneValueArgs}"
        "${multiValueArgs}" ${ARGN}
    )

    add_executable(${VPSC_TEST_NAME}
        ${VPSC_TEST_SOURCES}
    )

    adaptagrams_target_warnings(${VPSC_TEST_NAME})

    target_include_directories(${VPSC_TEST_NAME}
        PUBLIC
        ${CMAKE_SOURCE_DIR}
        ${CMAKE_CURRENT_SOURCE_DIR}
    )

    target_link_libraries(${VPSC_TEST_NAME}
        PUBLIC
        vpsc
    )

    add_test(NAME ${VPSC_TEST_NAME}
         COMMAND ${VPSC_TEST_NAME}
    )

    adaptagrams_set_test_environment(${VPSC_TEST_NAME})

    if(ADAPTAGRAMS_SANITIZE)
        set_tests_properties(${VPSC_TEST_NAME} PROPERTIES
            ENVIRONMENT "ASAN_OPTIONS=detect_leaks=0")
    endif()

endfunction()

add_vpsc_test(NAME satisfy_inc SOURCES satisfy_inc.cpp)
add_vpsc_test(NAME block SOURCES block.cpp)
add_vpsc_test(NAME rectangleoverlap SOURCES rectangleoverlap.cpp)


