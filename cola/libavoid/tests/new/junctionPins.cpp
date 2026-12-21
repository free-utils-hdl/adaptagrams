#include <cmath>
#include <vector>

#include "libavoid/libavoid.h"
#include "gtest/gtest.h"
#include "helpers.h"

/*
 * Connection pins on junctions: choosing a pin class in ConnEnd, replacing
 * or modifying the automatic centre pin, pin directions during routing and
 * nudging, and leaving directional junctions alone in hyperedge improvement
 * (Aksem #145).
 */

using namespace Avoid;

namespace {

ShapeRef *addCentrePinShape(Router *router, double x, double y)
{
    ShapeRef *shape = new ShapeRef(router,
            Rectangle(Point(x, y), Point(x + 40, y + 40)));
    new ShapeConnectionPin(shape, 1, ATTACH_POS_CENTRE, ATTACH_POS_CENTRE,
            true, 0.0, ConnDirAll);
    return shape;
}

bool sameTestPoint(const Point& a, const Point& b)
{
    return (std::fabs(a.x - b.x) <= 1e-6) &&
            (std::fabs(a.y - b.y) <= 1e-6);
}

bool routeEndsAt(const Polygon& route, const Point& point)
{
    if (route.size() < 2)
    {
        return false;
    }
    return sameTestPoint(route.ps.back(), point);
}

bool routeEndsHorizontallyAt(ConnRef *conn, const Point& point)
{
    const Polygon& route = conn->displayRoute();
    if (route.size() < 2 || !routeEndsAt(route, point))
    {
        return false;
    }
    const Point& prev = route.ps[route.size() - 2];
    const Point& end = route.ps.back();
    return (std::fabs(prev.y - end.y) <= 1e-6) &&
            (std::fabs(prev.x - end.x) > 1e-6);
}

bool routeEndsVerticallyAt(ConnRef *conn, const Point& point)
{
    const Polygon& route = conn->displayRoute();
    if (route.size() < 2 || !routeEndsAt(route, point))
    {
        return false;
    }
    const Point& prev = route.ps[route.size() - 2];
    const Point& end = route.ps.back();
    return (std::fabs(prev.x - end.x) <= 1e-6) &&
            (std::fabs(prev.y - end.y) > 1e-6);
}

} // namespace

// The reproducer from the issue: adding a restricted pin in the centre class
// replaces the junction's automatic all-directions pin, so the connector has
// to approach horizontally.
TEST(JunctionPins, CentrePinDirectionsReplaceAutomaticPin)
{
    Router router(OrthogonalRouting);
    JunctionRef *junction = new JunctionRef(&router, Point(200, 200));
    junction->setPositionFixed(true);
    ShapeConnectionPin *pin = new ShapeConnectionPin(junction,
            CONNECTIONPIN_CENTRE, ConnDirLeft | ConnDirRight);
    ConnRef *conn = new ConnRef(&router, ConnEnd(Point(0, 210)),
            ConnEnd(junction));
    router.processTransaction();

    EXPECT_EQ(junction->connectionPin(), pin);
    EXPECT_EQ(pin->directions(), (ConnDirFlags)(ConnDirLeft | ConnDirRight));
    EXPECT_TRUE(conn->hasValidRoute())
            << routeToString(conn->displayRoute());
    EXPECT_TRUE(isOrthogonalRoute(conn->displayRoute()))
            << routeToString(conn->displayRoute());
    EXPECT_TRUE(routeEndsHorizontallyAt(conn, Point(200, 200)))
            << routeToString(conn->displayRoute());
    EXPECT_EQ(conn->endpointConnEnds().second.pinClassId(),
            CONNECTIONPIN_CENTRE);
}

// A pin added in another class can be named by ConnEnd(JunctionRef *,
// classId), and several non-exclusive connectors can share its directions.
TEST(JunctionPins, CustomClassPinDirectionsAndSharing)
{
    Router router(OrthogonalRouting);
    JunctionRef *junction = new JunctionRef(&router, Point(200, 200));
    junction->setPositionFixed(true);
    ShapeConnectionPin *pin = new ShapeConnectionPin(junction, 7,
            ConnDirLeft | ConnDirRight);
    pin->setExclusive(false);
    const Point sources[] = {
        Point(0, 210), Point(400, 190), Point(190, 0), Point(210, 400)
    };
    std::vector<ConnRef *> conns;
    for (const Point& source : sources)
    {
        conns.push_back(new ConnRef(&router, ConnEnd(source),
                ConnEnd(junction, 7)));
    }
    // The automatic centre pin is still available to connectors that don't
    // name another class.
    ConnRef *centre = new ConnRef(&router, ConnEnd(Point(200, 0)),
            ConnEnd(junction));
    router.processTransaction();

    EXPECT_EQ(junction->connectionPin(7), pin);
    for (ConnRef *conn : conns)
    {
        EXPECT_TRUE(conn->hasValidRoute())
                << routeToString(conn->displayRoute());
        EXPECT_TRUE(isOrthogonalRoute(conn->displayRoute()))
                << routeToString(conn->displayRoute());
        EXPECT_TRUE(routeEndsHorizontallyAt(conn, Point(200, 200)))
                << routeToString(conn->displayRoute());
        EXPECT_EQ(conn->endpointConnEnds().second.pinClassId(), 7u);
    }
    EXPECT_TRUE(centre->hasValidRoute())
            << routeToString(centre->displayRoute());
    EXPECT_TRUE(routeEndsVerticallyAt(centre, Point(200, 200)))
            << routeToString(centre->displayRoute());
    EXPECT_EQ(centre->endpointConnEnds().second.pinClassId(),
            CONNECTIONPIN_CENTRE);
}

// The automatic centre pin's directions can be changed through
// JunctionRef::connectionPin(), and connectors are rerouted.
TEST(JunctionPins, SetDirectionsOnAutomaticPin)
{
    Router router(OrthogonalRouting);
    JunctionRef *junction = new JunctionRef(&router, Point(200, 200));
    junction->setPositionFixed(true);
    ConnRef *conn = new ConnRef(&router, ConnEnd(Point(0, 210)),
            ConnEnd(junction));
    router.processTransaction();
    EXPECT_TRUE(routeEndsVerticallyAt(conn, Point(200, 200)))
            << routeToString(conn->displayRoute());

    ShapeConnectionPin *pin = junction->connectionPin();
    ASSERT_NE(pin, nullptr);
    pin->setDirections(ConnDirLeft | ConnDirRight);
    router.processTransaction();

    EXPECT_EQ(pin->directions(), (ConnDirFlags)(ConnDirLeft | ConnDirRight));
    EXPECT_TRUE(conn->hasValidRoute())
            << routeToString(conn->displayRoute());
    EXPECT_TRUE(isOrthogonalRoute(conn->displayRoute()))
            << routeToString(conn->displayRoute());
    EXPECT_TRUE(routeEndsHorizontallyAt(conn, Point(200, 200)))
            << routeToString(conn->displayRoute());
}

// Adding an explicit centre pin after a connector has already been routed
// replaces the automatic pin and reroutes the connector.
TEST(JunctionPins, CentrePinAddedAfterRoutingReroutes)
{
    Router router(OrthogonalRouting);
    JunctionRef *junction = new JunctionRef(&router, Point(200, 200));
    junction->setPositionFixed(true);
    ConnRef *conn = new ConnRef(&router, ConnEnd(Point(0, 210)),
            ConnEnd(junction));
    router.processTransaction();
    EXPECT_TRUE(routeEndsVerticallyAt(conn, Point(200, 200)))
            << routeToString(conn->displayRoute());

    ShapeConnectionPin *pin = new ShapeConnectionPin(junction,
            CONNECTIONPIN_CENTRE, ConnDirLeft | ConnDirRight);
    router.processTransaction();

    EXPECT_EQ(junction->connectionPin(), pin);
    EXPECT_TRUE(conn->hasValidRoute())
            << routeToString(conn->displayRoute());
    EXPECT_TRUE(routeEndsHorizontallyAt(conn, Point(200, 200)))
            << routeToString(conn->displayRoute());
}

// A free junction is allowed to move, and nudging must not collapse a final
// segment into the junction from a disallowed side.
TEST(JunctionPins, FreeJunctionNudgingKeepsPinDirections)
{
    Router router(OrthogonalRouting);
    JunctionRef *junction = new JunctionRef(&router, Point(200, 200));
    ShapeConnectionPin *pin = new ShapeConnectionPin(junction, 7,
            ConnDirLeft | ConnDirRight);
    pin->setExclusive(false);
    ShapeRef *s1 = addCentrePinShape(&router, 0, 190);
    ShapeRef *s2 = addCentrePinShape(&router, 360, 190);
    ShapeRef *s3 = addCentrePinShape(&router, 180, 0);
    std::vector<ConnRef *> conns = {
        new ConnRef(&router, ConnEnd(s1, 1), ConnEnd(junction, 7)),
        new ConnRef(&router, ConnEnd(s2, 1), ConnEnd(junction, 7)),
        new ConnRef(&router, ConnEnd(s3, 1), ConnEnd(junction, 7))
    };
    router.processTransaction();

    for (ConnRef *conn : conns)
    {
        EXPECT_TRUE(conn->hasValidRoute())
                << routeToString(conn->displayRoute());
        EXPECT_TRUE(isOrthogonalRoute(conn->displayRoute()))
                << routeToString(conn->displayRoute());
        EXPECT_TRUE(routeEndsHorizontallyAt(conn, Point(200, 200)))
                << routeToString(conn->displayRoute());
    }
}

// Hyperedge improvement moves junctions and rewrites their connector routes
// without looking at pin directions, so a hyperedge containing a directional
// junction is left alone.
TEST(JunctionPins, HyperedgeImproverLeavesDirectionalJunctionInPlace)
{
    Router router(OrthogonalRouting);
    JunctionRef *junction = new JunctionRef(&router, Point(200, 200));
    ShapeConnectionPin *pin = new ShapeConnectionPin(junction, 7,
            ConnDirLeft | ConnDirRight);
    pin->setExclusive(false);
    ShapeRef *s1 = addCentrePinShape(&router, 0, 190);
    ShapeRef *s2 = addCentrePinShape(&router, 360, 190);
    ShapeRef *s3 = addCentrePinShape(&router, 180, 0);
    std::vector<ConnRef *> conns = {
        new ConnRef(&router, ConnEnd(s1, 1), ConnEnd(junction, 7)),
        new ConnRef(&router, ConnEnd(s2, 1), ConnEnd(junction, 7)),
        new ConnRef(&router, ConnEnd(s3, 1), ConnEnd(junction, 7))
    };
    router.processTransaction();

    EXPECT_EQ(junction->position(), Point(200, 200));
    for (ConnRef *conn : conns)
    {
        EXPECT_TRUE(conn->hasValidRoute())
                << routeToString(conn->displayRoute());
        EXPECT_TRUE(routeEndsHorizontallyAt(conn, Point(200, 200)))
                << routeToString(conn->displayRoute());
    }
}

// ConnEnd::createConnEndFromJunctionRef() can also choose a pin class.
TEST(JunctionPins, CreateConnEndFromJunctionRefWithClass)
{
    Router router(OrthogonalRouting);
    JunctionRef *junction = new JunctionRef(&router, Point(200, 200));
    junction->setPositionFixed(true);
    new ShapeConnectionPin(junction, 7, ConnDirLeft | ConnDirRight);
    ConnEnd end = ConnEnd::createConnEndFromJunctionRef(junction, 7);
    ConnRef *conn = new ConnRef(&router, ConnEnd(Point(0, 210)), end);
    router.processTransaction();

    EXPECT_EQ(end.pinClassId(), 7u);
    EXPECT_EQ(conn->endpointConnEnds().second.pinClassId(), 7u);
    EXPECT_TRUE(conn->hasValidRoute())
            << routeToString(conn->displayRoute());
    EXPECT_TRUE(routeEndsHorizontallyAt(conn, Point(200, 200)))
            << routeToString(conn->displayRoute());
}

// Polyline connectors can also attach to a junction pin class; as for shape
// pins, directions are a pin-selection/port-direction preference for
// polyline routing rather than a visibility graph restriction.
TEST(JunctionPins, PolylineConnectorCanUseJunctionPinClass)
{
    Router router(PolyLineRouting);
    router.setRoutingParameter(portDirectionPenalty, 100);
    JunctionRef *junction = new JunctionRef(&router, Point(200, 200));
    junction->setPositionFixed(true);
    ShapeConnectionPin *pin = new ShapeConnectionPin(junction, 7,
            ConnDirLeft | ConnDirRight);
    pin->setExclusive(false);
    ConnRef *c1 = new ConnRef(&router, ConnEnd(Point(0, 210)),
            ConnEnd(junction, 7));
    ConnRef *c2 = new ConnRef(&router, ConnEnd(Point(190, 0)),
            ConnEnd(junction, 7));
    router.processTransaction();

    EXPECT_TRUE(c1->hasValidRoute()) << routeToString(c1->displayRoute());
    EXPECT_TRUE(c2->hasValidRoute()) << routeToString(c2->displayRoute());
    EXPECT_GE(c1->displayRoute().size(), 2u);
    EXPECT_GE(c2->displayRoute().size(), 2u);
    EXPECT_EQ(c1->endpointConnEnds().second.pinClassId(), 7u);
    EXPECT_EQ(c2->endpointConnEnds().second.pinClassId(), 7u);
}
