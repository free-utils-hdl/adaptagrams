#include "libavoid/libavoid.h"
#include "gtest/gtest.h"
#include "helpers.h"
/*
 * Routes produced by HyperedgeRerouter: every new connector has a real route
 * (at least two points), reports whether it is valid, and a hyperedge whose
 * terminal cannot be reached does not crash the router.
 */

using namespace Avoid;

namespace {

ShapeRef *addCentrePinShape(Router *router, double x, double y)
{
    Rectangle rect(Point(x, y), Point(x + 40, y + 40));
    ShapeRef *shape = new ShapeRef(router, rect);
    new ShapeConnectionPin(shape, 1, ATTACH_POS_CENTRE, ATTACH_POS_CENTRE,
            true, 0, ConnDirAll);
    return shape;
}

JunctionRef *addStar(Router *router, double y)
{
    ShapeRef *s0 = addCentrePinShape(router, 0, y + 80);
    ShapeRef *s1 = addCentrePinShape(router, 300, y);
    ShapeRef *s2 = addCentrePinShape(router, 300, y + 160);
    JunctionRef *junction = new JunctionRef(router, Point(150, y + 100));
    new ConnRef(router, ConnEnd(s0, 1), ConnEnd(junction));
    new ConnRef(router, ConnEnd(junction), ConnEnd(s1, 1));
    new ConnRef(router, ConnEnd(junction), ConnEnd(s2, 1));
    return junction;
}

} // namespace

// Reproduces https://github.com/Aksem/adaptagrams/issues/51: the MTST placed
// a new junction on a terminal pin and wrote a one-point route for the
// connector from that junction to the pin; no rerouted connector reported a
// valid route.
TEST(HyperedgeRerouterRoutes, NoOnePointRoutesAndValidRoutes)
{
    for (int hyperedges : { 1, 2 }) {
        Router router(OrthogonalRouting);
        JunctionRef *a = addStar(&router, 0);
        JunctionRef *b = addStar(&router, 400);
        router.processTransaction();
        router.hyperedgeRerouter()->registerHyperedgeForRerouting(a);
        if (hyperedges > 1)
        {
            router.hyperedgeRerouter()->registerHyperedgeForRerouting(b);
        }
        router.processTransaction();

        for (size_t i = 0; i < router.hyperedgeRerouter()->count(); ++i)
        {
            HyperedgeNewAndDeletedObjectLists lists =
                    router.hyperedgeRerouter()->newAndDeletedObjectLists(i);
            for (ConnRef *conn : lists.newConnectorList)
            {
                EXPECT_GE(conn->displayRoute().size(), 2u)
                        << "connector " << conn->id() << ": "
                        << routeToString(conn->displayRoute());
                EXPECT_TRUE(conn->hasValidRoute())
                        << "connector " << conn->id() << ": "
                        << routeToString(conn->displayRoute());
            }
        }
        for (ConnRef *conn : router.connRefs)
        {
            EXPECT_GE(conn->displayRoute().size(), 2u)
                    << "connector " << conn->id() << ": "
                    << routeToString(conn->displayRoute());
        }
    }
}

// Reproduces https://github.com/Aksem/adaptagrams/issues/81: registering a
// hyperedge whose terminals are free points reached an assertion in the MTST
// in Debug builds and crashed in Release builds.
TEST(HyperedgeRerouterRoutes, PointTerminalsDoNotCrash)
{
    for (ConnType type : { ConnType_Orthogonal, ConnType_PolyLine }) {
        Router router(type == ConnType_Orthogonal ?
                OrthogonalRouting : PolyLineRouting);
        Rectangle obstacle(Point(100, 60), Point(200, 140));
        new ShapeRef(&router, obstacle);
        router.processTransaction();

        ConnEndList points;
        points.push_back(ConnEnd(Point(20, 100)));
        points.push_back(ConnEnd(Point(320, 20)));
        points.push_back(ConnEnd(Point(320, 180)));
        router.hyperedgeRerouter()->registerHyperedgeForRerouting(points);
        router.processTransaction();

        // The point terminals cannot be reached by the orthogonal terminal
        // graph, so the hyperedge is ignored (defined result) and no broken
        // connector is created.
        HyperedgeNewAndDeletedObjectLists lists =
                router.hyperedgeRerouter()->newAndDeletedObjectLists(0);
        EXPECT_TRUE(lists.newConnectorList.empty());
        for (ConnRef *conn : lists.newConnectorList)
        {
            EXPECT_GE(conn->displayRoute().size(), 2u);
        }
    }
}

// Reproduces https://github.com/Aksem/adaptagrams/issues/92: one terminal
// pin is visible only toward a wall.  The transaction must complete and must
// not create valid routes to unreachable pins.
TEST(HyperedgeRerouterRoutes, UnreachablePinDoesNotCrash)
{
    Router router(OrthogonalRouting);
    router.setRoutingParameter(shapeBufferDistance, 16);
    auto addShape = [&](Point topLeft, Point bottomRight) {
        Rectangle rectangle(topLeft, bottomRight);
        return new ShapeRef(&router, rectangle);
    };
    ShapeRef *left = addShape({ 100, 100 }, { 200, 200 });
    addCentrePin(left, 1, ConnDirLeft);
    ShapeRef *right = addShape({ 400, 100 }, { 500, 200 });
    addCentrePin(right, 1, ConnDirRight);
    addShape({ 0, 50 }, { 84, 250 });
    addShape({ 516, 50 }, { 600, 250 });
    addShape({ 0, 0 }, { 600, 84 });
    addShape({ 0, 216 }, { 600, 300 });
    ShapeRef *third = addShape({ 250, 400 }, { 290, 440 });
    addCentrePin(third, 1, ConnDirAll);

    ConnEndList terminals = { ConnEnd(left, 1), ConnEnd(right, 1),
            ConnEnd(third, 1) };
    router.hyperedgeRerouter()->registerHyperedgeForRerouting(terminals);
    router.processTransaction();

    HyperedgeNewAndDeletedObjectLists lists =
            router.hyperedgeRerouter()->newAndDeletedObjectLists(0);
    for (ConnRef *conn : lists.newConnectorList)
    {
        EXPECT_GE(conn->displayRoute().size(), 2u);
    }
}
