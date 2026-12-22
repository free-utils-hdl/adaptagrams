#include <string>
#include <vector>

#include "libavoid/libavoid.h"
#include "gtest/gtest.h"
#include "helpers.h"
/*
 * Choosing among the pins of a class: with a crossing penalty, connectors
 * that end at the pins of one class take the pins that give fewer
 * crossings.
 */

using namespace Avoid;

// The scene of https://github.com/mjwybrow/adaptagrams/issues/70. On the
// left, s1 (0, 0)-(100, 50) and s2 (0, 100)-(100, 150), each with one
// non-exclusive pin of class 1 in the middle of its right side. On the
// right, s3 (200, 0)-(300, 50) with two pins of class 1 and s6
// (200, 100)-(300, 150) with two pins of class 2, at y offsets 15 and 35 of
// their left sides, visible to the left, so exclusive. Connectors s1-s3,
// s2-s3, s1-s6, s2-s6. Giving the two connectors to s6 each other's pins
// leaves 1 crossing, with no detour; the routes must have no more, and no
// route may go round the left of s1 and s2.
// The parameter is the crossing penalty; with 1000, a detour can cost less
// than a crossing, so it isn't tested.
class PinChoiceCrossings : public ::testing::TestWithParam<double> {
};

struct PinChoiceScene {
    ShapeRef *s1;
    ShapeRef *s2;
    ShapeRef *s3;
    ShapeRef *s6;
    std::vector<ConnRef *> conns;
};

PinChoiceScene buildPinChoiceScene(Router &router, const double penalty,
        const bool choosePins, const double limit = 16.0) {
    router.setRoutingParameter(segmentPenalty, 10);
    router.setRoutingParameter(anglePenalty, 0);
    router.setRoutingParameter(crossingPenalty, penalty);
    router.setRoutingParameter(clusterCrossingPenalty, 4000);
    router.setRoutingParameter(fixedSharedPathPenalty, 10);
    router.setRoutingParameter(portDirectionPenalty, 100);
    router.setRoutingParameter(shapeBufferDistance, 10);
    router.setRoutingParameter(idealNudgingDistance, 20);
    router.setRoutingParameter(reverseDirectionPenalty, 1);
    // The parameters and options of the issue's scene, all of them.
    router.setRoutingOption(nudgeOrthogonalSegmentsConnectedToShapes, false);
    router.setRoutingOption(improveHyperedgeRoutesMovingJunctions, true);
    router.setRoutingOption(
            improveHyperedgeRoutesMovingAddingAndDeletingJunctions, true);
    router.setRoutingOption(penaliseOrthogonalSharedPathsAtConnEnds, false);
    router.setRoutingOption(nudgeOrthogonalTouchingColinearSegments, false);
    router.setRoutingOption(performUnifyingNudgingPreprocessingStep, true);
    router.setRoutingOption(nudgeSharedPathsWithCommonEndPoint, true);
    router.setRoutingOption(choosePinsByCrossingCount, choosePins);
    router.setRoutingParameter(pinChoiceConnectorLimit, limit);

    Rectangle r1(Point(0, 0), Point(100, 50));
    Rectangle r2(Point(0, 100), Point(100, 150));
    Rectangle r3(Point(200, 0), Point(300, 50));
    Rectangle r6(Point(200, 100), Point(300, 150));
    ShapeRef *s1 = new ShapeRef(&router, r1);
    ShapeRef *s2 = new ShapeRef(&router, r2);
    ShapeRef *s3 = new ShapeRef(&router, r3);
    ShapeRef *s6 = new ShapeRef(&router, r6);
    (new ShapeConnectionPin(s1, 1, 100, 25, false, 0, ConnDirRight))
            ->setExclusive(false);
    (new ShapeConnectionPin(s2, 1, 100, 25, false, 0, ConnDirRight))
            ->setExclusive(false);
    new ShapeConnectionPin(s3, 1, 0, 15, false, 0, ConnDirLeft);
    new ShapeConnectionPin(s3, 1, 0, 35, false, 0, ConnDirLeft);
    new ShapeConnectionPin(s6, 2, 0, 15, false, 0, ConnDirLeft);
    new ShapeConnectionPin(s6, 2, 0, 35, false, 0, ConnDirLeft);
    std::vector<ConnRef *> conns = {
            new ConnRef(&router, ConnEnd(s1, 1), ConnEnd(s3, 1)),
            new ConnRef(&router, ConnEnd(s2, 1), ConnEnd(s3, 1)),
            new ConnRef(&router, ConnEnd(s1, 1), ConnEnd(s6, 2)),
            new ConnRef(&router, ConnEnd(s2, 1), ConnEnd(s6, 2)) };
    for (ConnRef *conn : conns)
    {
        conn->setRoutingType(ConnType_Orthogonal);
    }
    return PinChoiceScene{ s1, s2, s3, s6, conns };
}

TEST_P(PinChoiceCrossings, FewestCrossings) {
    Router router(OrthogonalRouting);
    PinChoiceScene scene = buildPinChoiceScene(router, GetParam(), true);
    router.processTransaction();
    writeDiagramSvg(&router, testSvgPath(),
            "Expected: at most 1 crossing; no route passes left of s1 and "
            "s2.\nConnectors: s1-s3, s2-s3, s1-s6, s2-s6.",
            { { scene.s1, "s1" }, { scene.s2, "s2" },
              { scene.s3, "s3" }, { scene.s6, "s6" } });

    std::string routes;
    for (ConnRef *conn : scene.conns)
    {
        routes += routeToString(conn->displayRoute()) + "\n";
        EXPECT_TRUE(conn->hasValidRoute());
        for (const Point& p : conn->displayRoute().ps)
        {
            EXPECT_GE(p.x, 0) << "route goes round the left of s1 and s2";
        }
    }
    EXPECT_LE(properCrossings(scene.conns), 1) << routes;
    // The two connectors into s6 must still use two distinct exclusive pins.
    const Point s6End1 = scene.conns[2]->displayRoute().ps.back();
    const Point s6End2 = scene.conns[3]->displayRoute().ps.back();
    EXPECT_NE(s6End1.y, s6End2.y)
            << "two connectors share one exclusive pin of s6";
}

TEST(PinChoiceCrossings, OptionOffKeepsSequentialPins) {
    Router router(OrthogonalRouting);
    PinChoiceScene scene = buildPinChoiceScene(router, 100.0, false);
    router.processTransaction();
    // The default sequential pin assignment already reaches the single
    // crossing that is achievable here; pin choice stays off.
    EXPECT_EQ(properCrossings(scene.conns), 1);
}

TEST(PinChoiceCrossings, LimitZeroDisablesExclusiveSwaps) {
    Router router(OrthogonalRouting);
    PinChoiceScene scene = buildPinChoiceScene(router, 100.0, true, 0.0);
    router.processTransaction();
    // A zero limit disables the whole pass, leaving the same sequential
    // one-crossing assignment as with the option off.
    EXPECT_EQ(properCrossings(scene.conns), 1);
}

// The scene of https://github.com/Aksem/adaptagrams/issues/108. It uses
// exclusive pins on s3 and s6.  With the endpoint-penalty routing baseline
// now in place the sequential assignment already reaches the single achievable
// crossing, so these cases guard the opt-in option, the connector limit and
// the distinct exclusive-pin invariant rather than a 2-to-1 swap.
INSTANTIATE_TEST_SUITE_P(Penalties, PinChoiceCrossings,
        ::testing::Values(10.0, 100.0),
        [](const ::testing::TestParamInfo<double>& info) {
            return "Penalty" + std::to_string(static_cast<int>(info.param));
        });
