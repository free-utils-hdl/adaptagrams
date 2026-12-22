# libavoid tests

function(add_avoid_test)

    set(options)

    set(oneValueArgs
        NAME
    )

    set(multiValueArgs
        SOURCES
    )

    cmake_parse_arguments(AVOID_TEST "${options}" "${oneValueArgs}"
                          "${multiValueArgs}" ${ARGN} )

    add_executable(${AVOID_TEST_NAME}
        ${AVOID_TEST_SOURCES}
    )

    adaptagrams_target_warnings(${AVOID_TEST_NAME})

    target_include_directories(${AVOID_TEST_NAME}
        PUBLIC
        ${CMAKE_SOURCE_DIR}
        ${CMAKE_CURRENT_SOURCE_DIR}
    )

    target_link_libraries(${AVOID_TEST_NAME}
        PUBLIC
        avoid
        avoid_test_scenes
    )

    target_compile_definitions(${AVOID_TEST_NAME} PRIVATE
        IMAGE_OUTPUT_PATH="${CMAKE_CURRENT_BINARY_DIR}/"
        TEST_DATA_PATH="${CMAKE_CURRENT_BINARY_DIR}/"
    )

    add_test(NAME ${AVOID_TEST_NAME}
         COMMAND ${AVOID_TEST_NAME}
    )

    adaptagrams_set_test_environment(${AVOID_TEST_NAME})

endfunction()


file(MAKE_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/output)

# Old-style tests without a test framework.
set(TEST_CASES
    2junctions
    buildOrthogonalChannelInfo1
    checkpointNudging1
    checkpointNudging2
    checkpointNudging3
    checkpoints01
    checkpoints02
    checkpoints03
    complex
    connectionpin01
    connectionpin02
    connectionpin03
    connendmove
    corneroverlap01
    endlessLoop01
    example
    finalSegmentNudging1
    finalSegmentNudging2
    finalSegmentNudging3
    forwardFlowingConnectors01
    freeFloatingDirection01
    hola01
    hyperedge01
    hyperedge02
    hyperedgeLoop1
    hyperedgeRerouting01
    improveHyperedge01
    improveHyperedge02
    improveHyperedge03
    improveHyperedge04
    improveHyperedge05
    improveHyperedge06
    infinity
    inline
    inlineOverlap01
    inlineOverlap02
    inlineOverlap03
    inlineOverlap04
    inlineOverlap05
    inlineOverlap06
    inlineOverlap07
    inlineOverlap08
    inlineOverlap09
    inlineOverlap10
    inlineOverlap11
    inlineShapes
    junction01
    junction02
    junction03
    junction04
    latesetup
    lineSegWrapperCrash1
    lineSegWrapperCrash2
    lineSegWrapperCrash3
    lineSegWrapperCrash4
    lineSegWrapperCrash5
    lineSegWrapperCrash6
    lineSegWrapperCrash7
    lineSegWrapperCrash8
    multiconnact
    node1
    nudgeCrossing01
    nudgeintobug
    nudgeold
    nudgingSkipsCheckpoint01
    nudgingSkipsCheckpoint02
    orderassertion
    orthordering01
    orthordering02
    overlappingRects
    penaltyRerouting01
    performance01
    reallyslowrouting
    removeJunctions01
    restrictedNudging
    slowrouting
    tjunct
    treeRootCrash01
    treeRootCrash02
    validPaths01
    validPaths02
    vertlineassertion
    connectionPinCost01
    connectionpinRegression
    fixedRoute01
    moveShapeToSameRect01
    nudgingNoLeftBdry
    pinChoiceOption01
    pinCrossing01
    scaling01
)

foreach(TEST_CASE IN LISTS TEST_CASES)
    add_avoid_test(NAME ${TEST_CASE} SOURCES ${TEST_CASE}.cpp)
endforeach()

if(ADAPTAGRAMS_SANITIZE)
    # Known leaks in old-style tests: hyperedge improvement leaks tree nodes
    # for cyclic hyperedges, and improveHyperedge05 never deletes its router.
    set_tests_properties(endlessLoop01 improveHyperedge05
            PROPERTIES ENVIRONMENT "ASAN_OPTIONS=detect_leaks=0")
endif()


# GoogleTest-based tests. The tests of the fork (cola/libavoid/tests/new/) are
# ported together with the source changes they exercise, so that every stage
# builds and passes on all platforms. Keep the helper library built so the
# GoogleTest integration is part of the baseline.
add_library(testHelpers new/helpers.cpp)
adaptagrams_target_warnings(testHelpers)
target_include_directories(testHelpers PUBLIC new/)
target_compile_definitions(testHelpers PRIVATE
    IMAGE_OUTPUT_PATH="${CMAKE_CURRENT_BINARY_DIR}/"
    TEST_DATA_PATH="${CMAKE_CURRENT_BINARY_DIR}/"
)
if(TARGET GTest::gmock_main)
    target_link_libraries(testHelpers GTest::gmock_main avoid)
else()
    target_link_libraries(testHelpers gmock_main avoid)
endif()

set(NEW_TEST_CASES
    attachedConnectors
    checkpointDirections
    checkpointReroute
    clusterCrossing
    clusterLifetime
    clusterReferenceContract
    connectionPinCost
    connectorChanges
    containsUpdates
    crossingPenalty
    determinism
    fixedRoute
    hasValidRoute
    hyperedgeImprovement
    hyperedgeObjectLists
    hyperedgeRerouterRegistrations
    hyperedgeRerouterRoutes
    junctionMerge
    junctionPins
    longEditSequence
    moveShapeOntoItself
    indexedAStar
    nudgeSharedPaths
    polygonConstAccess
    routingCancellation
    rubberBandEdits
    rubberBandRouting
    searchState
    shapePolygon
    splitAtSegment
    threads
    transactionsOff
    transformConnectionPins
    uniqueIds
    visibilityGraphMerges
    vpsc
    weightedAStar
    orthogonal/coincidentPins
    orthogonal/collinearFixedSegments
    orthogonal/diagonalFixedRoutes
    orthogonal/hierarchical
    orthogonal/lastStepPenalties
    orthogonal/nudging
    orthogonal/nudgingGivenRoutes
    orthogonal/nudgingRoutePairs
    orthogonal/oneSidedChannels
    orthogonal/pinChoiceCrossings
    orthogonal/shapesWithPins
    orthogonal/unsatisfiedRanges
)

foreach(TEST_CASE IN LISTS NEW_TEST_CASES)
    set(TARGET_NAME "")
    string(REPLACE "/" "_" TARGET_NAME ${TEST_CASE})
    set(FULL_TARGET_NAME avoid_${TARGET_NAME}_test)

    package_add_test(${FULL_TARGET_NAME}
                    SOURCE new/${TEST_CASE}.cpp
                    # avoid_test_scenes: the scenes of tests/scenes/, shared with the
                    # benchmarks. Tests that don't use them link none of their code.
                    LIBRARIES testHelpers avoid_test_scenes avoid
                    DEFINITIONS -DIMAGE_OUTPUT_PATH="${CMAKE_CURRENT_BINARY_DIR}/" -DTEST_DATA_PATH="${CMAKE_CURRENT_BINARY_DIR}/"
    )
endforeach()
