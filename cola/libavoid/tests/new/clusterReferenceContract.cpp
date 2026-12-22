/*
 * Tests for the unified cluster point reference and geometry contract:
 * invalid/pending/special references, obstacle move/delete lifecycle,
 * degenerate clusters, and rerouting after referenced obstacles change.
 */

#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <limits>
#include <string>
#include <vector>

#include "libavoid/libavoid.h"
#include "gtest/gtest.h"
#include "helpers.h"

using namespace Avoid;

namespace {

Point fixedPoint(double x, double y)
{
    Point p(x, y);
    p.id = 0;
    p.vn = 0;
    return p;
}

Point referenceTo(const ShapeRef *shape, unsigned short vn,
        double fallbackX = 0.0, double fallbackY = 0.0)
{
    Point p(fallbackX, fallbackY);
    p.id = shape->id();
    p.vn = vn;
    return p;
}

Polygon referencingPoly(const Polygon& source, unsigned int id)
{
    Polygon p = source;
    for (size_t i = 0; i < p.size(); ++i)
    {
        p.ps[i].id = id;
        p.ps[i].vn = (unsigned short) i;
    }
    return p;
}

Polygon referencingPoly(const ShapeRef *shape)
{
    return referencingPoly(shape->polygon(), shape->id());
}

Polygon referencingPoly(JunctionRef *junction)
{
    return referencingPoly(junction->polygon(), junction->id());
}

Polygon polygonOf(std::initializer_list<Point> points)
{
    Polygon p;
    p.ps.assign(points.begin(), points.end());
    return p;
}

Box polygonBox(const Polygon& poly)
{
    Box box;
    box.min = Point(std::numeric_limits<double>::max(),
            std::numeric_limits<double>::max());
    box.max = Point(-std::numeric_limits<double>::max(),
            -std::numeric_limits<double>::max());
    for (size_t i = 0; i < poly.size(); ++i)
    {
        box.min.x = std::min(box.min.x, poly.at(i).x);
        box.min.y = std::min(box.min.y, poly.at(i).y);
        box.max.x = std::max(box.max.x, poly.at(i).x);
        box.max.y = std::max(box.max.y, poly.at(i).y);
    }
    return box;
}

void expectBoxBounds(const Box& box, double minX, double minY,
        double maxX, double maxY)
{
    EXPECT_NEAR(box.min.x, minX, 1e-9);
    EXPECT_NEAR(box.min.y, minY, 1e-9);
    EXPECT_NEAR(box.max.x, maxX, 1e-9);
    EXPECT_NEAR(box.max.y, maxY, 1e-9);
}

} // namespace


TEST(ClusterReferenceContract, InvalidAndSpecialReferencesBecomeFixed)
{
    Router router(PolyLineRouting);
    ShapeRef *shape = new ShapeRef(&router,
            Rectangle(Point(0, 0), Point(100, 100)));
    router.processTransaction();

    // A route end at a shape pin carries vn == kShapeConnectionPin (9).  It
    // is not a polygon vertex index and must be a fixed snapshot (#148).
    Point pin = fixedPoint(75.0, 25.0);
    pin.id = shape->id();
    pin.vn = kShapeConnectionPin;

    Polygon pinPoly = polygonOf({
            pin,
            fixedPoint(200, 0),
            fixedPoint(200, 100) });
    ClusterRef *pinCluster = new ClusterRef(&router, pinPoly);
    ASSERT_EQ(pinCluster->polygon().size(), 3u);
    const Point pinResolved = pinCluster->polygon().at(0);
    EXPECT_DOUBLE_EQ(pinResolved.x, 75.0);
    EXPECT_DOUBLE_EQ(pinResolved.y, 25.0);
    EXPECT_EQ(pinResolved.id, 0u);
    EXPECT_EQ(pinResolved.vn, 0u);

    // Unknown id: fixed snapshot, no assert/undefined point (#149).
    Point unknown = fixedPoint(33.0, 44.0);
    unknown.id = 999999u;
    unknown.vn = 2;
    Polygon unknownPoly = polygonOf({
            unknown,
            fixedPoint(200, 0),
            fixedPoint(200, 100) });
    ClusterRef *unknownCluster = new ClusterRef(&router, unknownPoly);
    ASSERT_EQ(unknownCluster->polygon().size(), 3u);
    EXPECT_DOUBLE_EQ(unknownCluster->polygon().at(0).x, 33.0);
    EXPECT_DOUBLE_EQ(unknownCluster->polygon().at(0).y, 44.0);
    EXPECT_EQ(unknownCluster->polygon().at(0).id, 0u);
    EXPECT_EQ(unknownCluster->polygon().at(0).vn, 0u);

    // Out-of-range vn on an active obstacle: fixed snapshot.
    Point badIndex = referenceTo(shape, 9, 11.0, 22.0);
    Polygon badIndexPoly = polygonOf({
            badIndex,
            fixedPoint(200, 0),
            fixedPoint(200, 100) });
    ClusterRef *badIndexCluster = new ClusterRef(&router, badIndexPoly);
    EXPECT_DOUBLE_EQ(badIndexCluster->polygon().at(0).x, 11.0);
    EXPECT_DOUBLE_EQ(badIndexCluster->polygon().at(0).y, 22.0);
    EXPECT_EQ(badIndexCluster->polygon().at(0).id, 0u);

    router.processTransaction();
    router.deleteCluster(pinCluster);
    router.deleteCluster(unknownCluster);
    router.deleteCluster(badIndexCluster);
}

TEST(ClusterReferenceContract, PendingShapeIsNotADynamicReference)
{
    Router router(PolyLineRouting);
    ShapeRef *pending = new ShapeRef(&router,
            Rectangle(Point(0, 0), Point(30, 30)));

    // Created before processTransaction(): not yet in the router's active
    // obstacle list, so the reference is a fixed snapshot (#149).
    Point pendingPoint = referenceTo(pending, 0, 7.0, 8.0);
    Polygon poly = polygonOf({
            pendingPoint,
            fixedPoint(100, 0),
            fixedPoint(100, 100) });
    ClusterRef *cluster = new ClusterRef(&router, poly);
    ASSERT_EQ(cluster->polygon().size(), 3u);
    EXPECT_DOUBLE_EQ(cluster->polygon().at(0).x, 7.0);
    EXPECT_DOUBLE_EQ(cluster->polygon().at(0).y, 8.0);
    EXPECT_EQ(cluster->polygon().at(0).id, 0u);

    router.processTransaction();
    // It remains a fixed snapshot after the obstacle enters the router.
    EXPECT_DOUBLE_EQ(cluster->polygon().at(0).x, 7.0);
    EXPECT_DOUBLE_EQ(cluster->polygon().at(0).y, 8.0);
    EXPECT_EQ(cluster->polygon().at(0).id, 0u);

    router.deleteCluster(cluster);
    router.deleteShape(pending);
    router.processTransaction();
}

TEST(ClusterReferenceContract, SentinelVnIsNotAVertexEvenOnLargerPolygon)
{
    Router router(PolyLineRouting);

    // A polygon with more than 9 vertices: vn == 9 must still be rejected as
    // the route-end/pin sentinel, while vn == 10 is a valid vertex index.
    Polygon shapePoly(12);
    for (size_t i = 0; i < 12; ++i)
    {
        const double angle = (2.0 * 3.14159265358979323846 * i) / 12.0;
        shapePoly.ps[i] = fixedPoint(200.0 + 100.0 * std::cos(angle),
                200.0 + 100.0 * std::sin(angle));
    }
    ShapeRef *shape = new ShapeRef(&router, shapePoly);
    router.processTransaction();

    Point sentinel = referenceTo(shape, kShapeConnectionPin, 1.0, 2.0);
    Polygon sentinelPoly = polygonOf({
            sentinel,
            fixedPoint(400, 0),
            fixedPoint(400, 400) });
    ClusterRef *sentinelCluster = new ClusterRef(&router, sentinelPoly);
    EXPECT_DOUBLE_EQ(sentinelCluster->polygon().at(0).x, 1.0);
    EXPECT_DOUBLE_EQ(sentinelCluster->polygon().at(0).y, 2.0);
    EXPECT_EQ(sentinelCluster->polygon().at(0).id, 0u);

    Point valid = referenceTo(shape, 10, 0.0, 0.0);
    Polygon validPoly = polygonOf({
            valid,
            fixedPoint(400, 0),
            fixedPoint(400, 400) });
    ClusterRef *validCluster = new ClusterRef(&router, validPoly);
    ASSERT_EQ(validCluster->polygon().size(), 3u);
    EXPECT_DOUBLE_EQ(validCluster->polygon().at(0).x,
            shape->polygon().ps[10].x);
    EXPECT_DOUBLE_EQ(validCluster->polygon().at(0).y,
            shape->polygon().ps[10].y);

    router.moveShape(shape, 5.0, 7.0);
    router.processTransaction();
    EXPECT_DOUBLE_EQ(validCluster->polygon().at(0).x,
            shape->polygon().ps[10].x);
    EXPECT_DOUBLE_EQ(validCluster->polygon().at(0).y,
            shape->polygon().ps[10].y);

    router.deleteCluster(sentinelCluster);
    router.deleteCluster(validCluster);
    router.deleteShape(shape);
    router.processTransaction();
}

TEST(ClusterReferenceContract, ShapeDeletionDropsOnlyItsPoints)
{
    Router router(OrthogonalRouting | PolyLineRouting);
    ShapeRef *s1 = new ShapeRef(&router,
            Rectangle(Point(100, 100), Point(200, 200)));
    ShapeRef *s2 = new ShapeRef(&router,
            Rectangle(Point(300, 100), Point(400, 200)));
    router.processTransaction();

    Polygon a = referencingPoly(s1);
    Polygon b = referencingPoly(s2);
    Polygon p;
    p.ps = { a.ps[3], b.ps[3], b.ps[0], b.ps[1], b.ps[2], a.ps[2] };
    ClusterRef *cluster = new ClusterRef(&router, p);
    ConnRef *orth = new ConnRef(&router);
    orth->setRoutingType(ConnType_Orthogonal);
    orth->setEndpoints(ConnEnd(Point(50, 150)), ConnEnd(Point(450, 150)));
    router.processTransaction();

    // Drop only points referencing s1, keeping the cluster and its other
    // points in order; the cluster pointer remains valid (#134).
    router.deleteShape(s1);
    router.processTransaction();
    ASSERT_EQ(cluster->polygon().size(), 4u);
    EXPECT_NEAR(cluster->polygon().at(0).x, 300.0, 1e-9);
    EXPECT_NEAR(cluster->polygon().at(0).y, 100.0, 1e-9);
    EXPECT_NEAR(cluster->polygon().at(1).x, 400.0, 1e-9);
    EXPECT_NEAR(cluster->polygon().at(1).y, 100.0, 1e-9);
    EXPECT_NEAR(cluster->polygon().at(2).x, 400.0, 1e-9);
    EXPECT_NEAR(cluster->polygon().at(2).y, 200.0, 1e-9);
    EXPECT_NEAR(cluster->polygon().at(3).x, 300.0, 1e-9);
    EXPECT_NEAR(cluster->polygon().at(3).y, 200.0, 1e-9);

    expectBoxBounds(polygonBox(cluster->rectangularPolygon()),
            300.0, 100.0, 400.0, 200.0);

    router.deleteShape(s2);
    router.processTransaction();
    EXPECT_TRUE(cluster->polygon().empty());
    EXPECT_TRUE(cluster->rectangularPolygon().empty());
    EXPECT_TRUE(orth->hasValidRoute());
    EXPECT_EQ(orth->displayRoute().size(), 2u)
            << routeToString(orth->displayRoute());

    router.deleteCluster(cluster);
}

TEST(ClusterReferenceContract, SameTransactionDeleteThenClusterCreation)
{
    Router router(PolyLineRouting);
    ShapeRef *shape = new ShapeRef(&router,
            Rectangle(Point(100, 100), Point(200, 200)));
    router.processTransaction();
    Polygon p = referencingPoly(shape);

    // The shape stays active until the transaction runs, so this is still a
    // dynamic reference now, then drops when the shape is freed.
    router.deleteShape(shape);
    ClusterRef *cluster = new ClusterRef(&router, p);
    ASSERT_EQ(cluster->polygon().size(), 4u);
    router.processTransaction();
    EXPECT_TRUE(cluster->polygon().empty());
    EXPECT_TRUE(cluster->rectangularPolygon().empty());

    ConnRef *conn = new ConnRef(&router, ConnEnd(Point(50, 50)),
            ConnEnd(Point(250, 50)));
    router.processTransaction();
    EXPECT_TRUE(conn->hasValidRoute());
    router.deleteCluster(cluster);
}

TEST(ClusterReferenceContract, JunctionDeletionDropsItsPoints)
{
    Router router(PolyLineRouting);
    JunctionRef *junction = new JunctionRef(&router, Point(300, 150));
    router.processTransaction();

    Polygon jp = referencingPoly(junction);
    Polygon p = polygonOf({
            jp.ps[0],
            jp.ps[1],
            jp.ps[2],
            jp.ps[3] });
    ClusterRef *cluster = new ClusterRef(&router, p);
    router.processTransaction();
    ASSERT_FALSE(cluster->polygon().empty());

    router.deleteJunction(junction);
    router.processTransaction();
    EXPECT_TRUE(cluster->polygon().empty());
    EXPECT_TRUE(cluster->rectangularPolygon().empty());

    router.deleteCluster(cluster);
}

TEST(ClusterReferenceContract, ShapeMoveUpdatesBoundaryAndReroutes)
{
    Router router(OrthogonalRouting | PolyLineRouting);
    ShapeRef *shape = new ShapeRef(&router,
            Rectangle(Point(100, 100), Point(200, 200)));
    router.processTransaction();

    Polygon p = referencingPoly(shape);
    ClusterRef *cluster = new ClusterRef(&router, p);
    ConnRef *orth = new ConnRef(&router);
    orth->setRoutingType(ConnType_Orthogonal);
    orth->setEndpoints(ConnEnd(Point(150, 50)), ConnEnd(Point(150, 250)));
    ConnRef *poly = new ConnRef(&router);
    poly->setRoutingType(ConnType_PolyLine);
    poly->setEndpoints(ConnEnd(Point(150, 50)), ConnEnd(Point(150, 250)));
    router.processTransaction();

    Box oldBox;
    oldBox.min = Point(100, 100);
    oldBox.max = Point(200, 200);
    EXPECT_FALSE(routeEntersBox(orth->displayRoute(), oldBox));
    EXPECT_FALSE(routeEntersBox(poly->displayRoute(), oldBox));

    router.moveShape(shape, 0.0, 300.0);
    router.processTransaction();

    Box newBox;
    newBox.min = Point(100, 400);
    newBox.max = Point(200, 500);
    expectBoxBounds(polygonBox(cluster->rectangularPolygon()),
            100.0, 400.0, 200.0, 500.0);
    expectBoxBounds(polygonBox(cluster->polygon()),
            100.0, 400.0, 200.0, 500.0);

    ASSERT_TRUE(orth->hasValidRoute());
    ASSERT_TRUE(poly->hasValidRoute());
    EXPECT_TRUE(routeEntersBox(orth->displayRoute(), oldBox))
            << routeToString(orth->displayRoute());
    EXPECT_FALSE(routeEntersBox(orth->displayRoute(), newBox))
            << routeToString(orth->displayRoute());
    EXPECT_TRUE(routeEntersBox(poly->displayRoute(), oldBox))
            << routeToString(poly->displayRoute());
    EXPECT_FALSE(routeEntersBox(poly->displayRoute(), newBox))
            << routeToString(poly->displayRoute());

    router.deleteCluster(cluster);
}

TEST(ClusterReferenceContract, DegenerateClustersAreEmptyAndIgnored)
{
    auto checkDegenerate = [](const Polygon& input)
    {
        Router router(OrthogonalRouting | PolyLineRouting);
        ClusterRef *cluster = new ClusterRef(&router, input);
        ConnRef *orth = new ConnRef(&router);
        orth->setRoutingType(ConnType_Orthogonal);
        orth->setEndpoints(ConnEnd(Point(50, 350)),
                ConnEnd(Point(350, 350)));
        ConnRef *poly = new ConnRef(&router);
        poly->setRoutingType(ConnType_PolyLine);
        poly->setEndpoints(ConnEnd(Point(50, 350)),
                ConnEnd(Point(350, 350)));
        router.processTransaction();

        EXPECT_TRUE(cluster->polygon().empty());
        EXPECT_TRUE(cluster->rectangularPolygon().empty());
        ASSERT_TRUE(orth->hasValidRoute());
        ASSERT_TRUE(poly->hasValidRoute());
        EXPECT_EQ(orth->displayRoute().size(), 2u)
                << routeToString(orth->displayRoute());
        EXPECT_EQ(poly->displayRoute().size(), 2u)
                << routeToString(poly->displayRoute());
        router.deleteCluster(cluster);
    };

    checkDegenerate(Polygon());
    checkDegenerate(polygonOf({ fixedPoint(100, 100) }));
    checkDegenerate(polygonOf({
            fixedPoint(100, 100), fixedPoint(200, 200) }));
    checkDegenerate(polygonOf({
            fixedPoint(100, 100), fixedPoint(200, 100),
            fixedPoint(300, 100) }));
    checkDegenerate(polygonOf({
            fixedPoint(100, 100), fixedPoint(100, 200),
            fixedPoint(100, 300) }));
    checkDegenerate(polygonOf({
            fixedPoint(100, 100), fixedPoint(200, 200),
            fixedPoint(300, 300) }));
    checkDegenerate(polygonOf({
            fixedPoint(100, 100), fixedPoint(200, 100),
            fixedPoint(100, 100) }));
}

TEST(ClusterReferenceContract, Issue148PinRouteEndpoint)
{
    Router router(PolyLineRouting);
    ShapeRef *shape = new ShapeRef(&router,
            Rectangle(Point(100, 100), Point(200, 200)));
    new ShapeConnectionPin(shape, 1, ATTACH_POS_CENTRE, ATTACH_POS_CENTRE,
            true, 0.0, ConnDirAll);
    ConnRef *conn = new ConnRef(&router, ConnEnd(Point(50, 300)),
            ConnEnd(shape, 1));
    router.processTransaction();
    ASSERT_TRUE(conn->hasValidRoute());

    Polygon cp;
    cp.ps.push_back(conn->displayRoute().ps.back());
    cp.ps.push_back(fixedPoint(100, 400));
    cp.ps.push_back(fixedPoint(200, 400));
    ClusterRef *cluster = new ClusterRef(&router, cp);
    EXPECT_FALSE(cluster->polygon().empty());
    // The route-end point must not be dereferenced as polygon vertex 9.
    EXPECT_DOUBLE_EQ(cluster->polygon().at(0).x,
            conn->displayRoute().ps.back().x);
    EXPECT_DOUBLE_EQ(cluster->polygon().at(0).y,
            conn->displayRoute().ps.back().y);
    EXPECT_EQ(cluster->polygon().at(0).id, 0u);
    EXPECT_EQ(cluster->polygon().at(0).vn, 0u);

    router.deleteCluster(cluster);
    router.deleteShape(shape);
    router.processTransaction();
}

TEST(ClusterReferenceContract, Issue150MoveInMultiShapeCluster)
{
    Router router(PolyLineRouting | OrthogonalRouting);
    ShapeRef *s1 = new ShapeRef(&router,
            Rectangle(Point(100, 100), Point(200, 200)));
    ShapeRef *s2 = new ShapeRef(&router,
            Rectangle(Point(300, 100), Point(400, 200)));
    router.processTransaction();

    Polygon a = referencingPoly(s1);
    Polygon b = referencingPoly(s2);
    Polygon p;
    p.ps = { a.ps[3], b.ps[3], b.ps[0], b.ps[1], b.ps[2], a.ps[2] };
    ClusterRef *cluster = new ClusterRef(&router, p);
    router.processTransaction();

    router.moveShape(s1, 0.0, 300.0);
    router.processTransaction();
    expectBoxBounds(polygonBox(cluster->polygon()),
            100.0, 100.0, 400.0, 500.0);
    expectBoxBounds(polygonBox(cluster->rectangularPolygon()),
            100.0, 100.0, 400.0, 500.0);

    for (ConnType type : { ConnType_Orthogonal, ConnType_PolyLine })
    {
        ConnRef *conn = new ConnRef(&router);
        conn->setRoutingType(type);
        conn->setEndpoints(ConnEnd(Point(150, 50)),
                ConnEnd(Point(150, 250)));
        router.processTransaction();
        ASSERT_TRUE(conn->hasValidRoute());
    }

    router.deleteCluster(cluster);
    router.deleteShape(s1);
    router.deleteShape(s2);
    router.processTransaction();
}

TEST(ClusterReferenceContract, NormalizesClosingAndDuplicatePoints)
{
    Router router(OrthogonalRouting | PolyLineRouting);
    ClusterRef *closed = new ClusterRef(&router, polygonOf({
            fixedPoint(100, 100),
            fixedPoint(200, 100),
            fixedPoint(200, 200),
            fixedPoint(100, 100) }));
    EXPECT_EQ(closed->polygon().size(), 3u);
    EXPECT_FALSE(closed->rectangularPolygon().empty());

    ClusterRef *duplicate = new ClusterRef(&router, polygonOf({
            fixedPoint(300, 100),
            fixedPoint(300, 100),
            fixedPoint(400, 100),
            fixedPoint(400, 200) }));
    EXPECT_EQ(duplicate->polygon().size(), 3u);
    EXPECT_FALSE(duplicate->rectangularPolygon().empty());

    ConnRef *orth = new ConnRef(&router);
    orth->setRoutingType(ConnType_Orthogonal);
    orth->setEndpoints(ConnEnd(Point(50, 250)), ConnEnd(Point(450, 250)));
    ConnRef *poly = new ConnRef(&router);
    poly->setRoutingType(ConnType_PolyLine);
    poly->setEndpoints(ConnEnd(Point(50, 250)), ConnEnd(Point(450, 250)));
    router.processTransaction();
    EXPECT_TRUE(orth->hasValidRoute());
    EXPECT_TRUE(poly->hasValidRoute());

    closed->setNewPoly(polygonOf({
            fixedPoint(100, 100), fixedPoint(200, 100) }));
    router.processTransaction();
    EXPECT_TRUE(closed->polygon().empty());
    EXPECT_TRUE(closed->rectangularPolygon().empty());

    router.deleteCluster(closed);
    router.deleteCluster(duplicate);
}
