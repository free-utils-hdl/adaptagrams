#include "libavoid/libavoid.h"
#include "libavoid/geometry.h"

#include "gtest/gtest.h"
#include "helpers.h"

/*
 * Test Router::contains maintenance when shapes and connector endpoints
 * change (Aksem #84).
 *
 * Orthogonal routing does not use the polyline visibility graph's contains
 * map, so it is not populated there.  Polyline routing still needs it; the
 * position and bounding-box indexes must give exactly the same relations as
 * testing every connector vertex against every active obstacle.
 */

using namespace Avoid;

namespace {

void verifyContainsAgainstBruteForce(Router &router)
{
    const VertInf *shapeBegin = router.vertices.shapesBegin();
    for (VertInf *vert = router.vertices.connsBegin();
            vert != shapeBegin; vert = vert->lstNext)
    {
        // Dummy pin helpers have no visibility and are created/updated after
        // shape containment updates, so they have no contains relations.
        if (vert->visDirections == ConnDirNone)
        {
            continue;
        }
        ShapeSet expected;
        for (ObstacleList::const_iterator it = router.m_obstacles.begin();
                it != router.m_obstacles.end(); ++it)
        {
            if (inPoly((*it)->routingPolygon(), vert->point, false))
            {
                expected.insert((*it)->id());
            }
        }
        ContainsMap::const_iterator found = router.contains.find(vert->id);
        ShapeSet actual;
        if (found != router.contains.end())
        {
            actual = found->second;
        }
        EXPECT_EQ(actual, expected)
                << "at vertex " << vert->point.x << ", " << vert->point.y;
    }
}

ShapeRef *addRectShape(Router &router, double x, double y, double w,
        double h)
{
    return new ShapeRef(&router,
            Rectangle(Point(x, y), Point(x + w, y + h)));
}

bool isContained(Router &router, VertInf *vertex, ShapeRef *shape)
{
    ContainsMap::const_iterator found = router.contains.find(vertex->id);
    return (found != router.contains.end()) &&
            (found->second.count(shape->id()) > 0);
}

size_t containedShapeCount(Router &router, VertInf *vertex)
{
    ContainsMap::const_iterator found = router.contains.find(vertex->id);
    return (found != router.contains.end()) ? found->second.size() : 0;
}

}

TEST(ContainsUpdates, OrthogonalRoutingDoesNotPopulateContains)
{
    Router router(OrthogonalRouting);
    ShapeRef *shape = addRectShape(router, 100, 100, 100, 100);
    new ConnRef(&router, ConnEnd(Point(50, 50), ConnDirAll),
            ConnEnd(Point(250, 250), ConnDirAll));
    router.processTransaction();

    EXPECT_TRUE(router.contains.empty());
    EXPECT_NE(shape, nullptr);
}

TEST(ContainsUpdates, PolylineTracksShapeAddMoveDeleteAndEndpoints)
{
    Router router(PolyLineRouting);
    ShapeRef *first = addRectShape(router, 0, 0, 100, 100);
    ShapeRef *second = addRectShape(router, 150, 0, 100, 100);
    ConnRef *conn = new ConnRef(&router,
            ConnEnd(Point(50, 50), ConnDirAll),
            ConnEnd(Point(50, 25), ConnDirAll));

    router.processTransaction();
    verifyContainsAgainstBruteForce(router);
    EXPECT_TRUE(isContained(router, conn->src(), first));
    EXPECT_TRUE(isContained(router, conn->dst(), first));

    // Move the first shape so the destination endpoint is outside it.
    router.moveShape(first, Rectangle(Point(10, 40), Point(110, 140)));
    router.processTransaction();
    verifyContainsAgainstBruteForce(router);
    EXPECT_TRUE(isContained(router, conn->src(), first));
    EXPECT_FALSE(isContained(router, conn->dst(), first));

    // Delete a shape with contained endpoints.
    router.deleteShape(first);
    router.processTransaction();
    verifyContainsAgainstBruteForce(router);
    EXPECT_EQ(containedShapeCount(router, conn->src()), 0u);

    // Moving a connector endpoint updates its containment (generateContains).
    conn->setSourceEndpoint(ConnEnd(Point(200, 50), ConnDirAll));
    router.processTransaction();
    verifyContainsAgainstBruteForce(router);
    EXPECT_TRUE(isContained(router, conn->src(), second));

    // A new shape containing an existing endpoint is recorded too.
    ShapeRef *third = addRectShape(router, 180, 20, 40, 60);
    router.processTransaction();
    verifyContainsAgainstBruteForce(router);
    EXPECT_TRUE(isContained(router, conn->src(), second));
    EXPECT_TRUE(isContained(router, conn->src(), third));
}

TEST(ContainsUpdates, PolylineTracksPinsWhenShapeMoves)
{
    Router router(PolyLineRouting);
    ShapeRef *shape = addRectShape(router, 100, 100, 100, 100);
    new ShapeConnectionPin(shape, 1, ATTACH_POS_CENTRE,
            ATTACH_POS_CENTRE, true, 0.0, ConnDirAll);
    new ShapeConnectionPin(shape, 2, ATTACH_POS_LEFT,
            ATTACH_POS_CENTRE, true, 10.0, ConnDirAll);
    new ConnRef(&router, ConnEnd(shape, 1),
            ConnEnd(Point(300, 150), ConnDirAll));

    router.processTransaction();
    verifyContainsAgainstBruteForce(router);

    router.moveShape(shape, Rectangle(Point(180, 120),
            Point(280, 220)));
    router.processTransaction();
    verifyContainsAgainstBruteForce(router);

    router.setRoutingParameter(shapeBufferDistance, 8.0);
    router.processTransaction();
    verifyContainsAgainstBruteForce(router);
}
