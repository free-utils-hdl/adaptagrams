#include <cmath>
#include <string>
#include <vector>

#include "libavoid/libavoid.h"
#include "libavoid/geometry.h"
#include "gtest/gtest.h"
#include "helpers.h"

/*
 * Orthogonal connector routes may contain diagonal segments when a fixed
 * route is given one.  Nudging splits a segment where a point of another
 * route lies on it; a diagonal segment has no nudging direction, and
 * pointOnLine() must not accept a point outside the segment's bounding box
 * because rounding made it look collinear (Aksem #73).
 */

using namespace Avoid;

namespace {

PolyLine fixedLine(const Point& a, const Point& b)
{
    PolyLine line(2);
    line.ps[0] = a;
    line.ps[1] = b;
    return line;
}

bool nearPoint(const Point& a, const Point& b)
{
    return std::fabs(a.x - b.x) < 0.001 && std::fabs(a.y - b.y) < 0.001;
}

bool sameRoute(const PolyLine& a, const PolyLine& b)
{
    if (a.size() != b.size())
    {
        return false;
    }
    for (size_t i = 0; i < a.size(); ++i)
    {
        if (!a.ps[i].equals(b.ps[i], 0.001))
        {
            return false;
        }
    }
    return true;
}

}  // namespace

TEST(DiagonalSegment, PointOnLineStaysInsideBoundingBox)
{
    const Point a(-1e6, -1e6);
    const Point b(0, 0);
    // On the diagonal, strictly inside the segment.
    EXPECT_TRUE(pointOnLine(a, b, Point(-5, -5), 0.0));
    // Collinear only because coordinates near 1e6 absorbed 1e-11; the
    // point's y is above the segment's end.
    EXPECT_FALSE(pointOnLine(a, b, Point(-1e-11, 1e-11), 0.0));
    // Off the diagonal.
    EXPECT_FALSE(pointOnLine(a, b, Point(-1, 1), 0.0));
}

TEST(DiagonalSegment, SplitPointOnDiagonalStaysUnassigned)
{
    PolyLine diagonal = fixedLine(Point(-1e6, -1e6), Point(0, 0));
    PolyLine vertical = fixedLine(Point(-5, -5), Point(-5, 10));
    // Both route points start unassigned; the vertical route's source lies
    // on the diagonal and gets inserted into it.
    splitBranchingSegments(diagonal, true, vertical, 0.0);

    ASSERT_EQ(diagonal.size(), 3u);
    bool found = false;
    for (size_t i = 0; i < diagonal.size(); ++i)
    {
        if (nearPoint(diagonal.ps[i], Point(-5, -5)))
        {
            EXPECT_EQ(diagonal.ps[i].vn,
                    static_cast<unsigned short>(kUnassignedVertexNumber));
            found = true;
        }
    }
    EXPECT_TRUE(found);
}

TEST(FixedDiagonalRoutes, ProcessWithPointOnDiagonalDoesNotAssert)
{
    // Reproduces the layout of Aksem #73: route A is a long diagonal fixed
    // route; route B starts on it and goes straight up.  Nudging must build
    // its order info without an axis-direction assertion.
    const Point points[] = { Point(-5, -5), Point(-1e-11, 1e-11),
            Point(-1, 1) };
    for (const Point& p : points)
    {
        SCOPED_TRACE("B starts at (" + std::to_string(p.x) + "," +
                std::to_string(p.y) + ")");
        Router router(OrthogonalRouting);
        PolyLine ra = fixedLine(Point(-1e6, -1e6), Point(0, 0));
        PolyLine rb = fixedLine(p, Point(p.x, 10));
        ConnRef *a = new ConnRef(&router, ConnEnd(ra.ps[0]),
                ConnEnd(ra.ps[1]));
        a->setFixedRoute(ra);
        ConnRef *b = new ConnRef(&router, ConnEnd(rb.ps[0]),
                ConnEnd(rb.ps[1]));
        b->setFixedRoute(rb);

        router.processTransaction();

        EXPECT_TRUE(sameRoute(a->displayRoute(), ra))
                << routeToString(a->displayRoute());
        EXPECT_TRUE(sameRoute(b->displayRoute(), rb))
                << routeToString(b->displayRoute());
    }
}

TEST(FixedDiagonalRoutes, CrossingFixedOrthogonalRouteIsSplit)
{
    // A horizontal fixed route crosses the diagonal at a non-vertex point;
    // the splitting for crossing detection leaves the diagonal's split point
    // without an axis direction and keeps both fixed routes intact.
    Router router(OrthogonalRouting);
    PolyLine diagonal = fixedLine(Point(-100, -100), Point(100, 100));
    PolyLine horizontal = fixedLine(Point(-50, 0), Point(50, 0));
    ConnRef *a = new ConnRef(&router, ConnEnd(diagonal.ps[0]),
            ConnEnd(diagonal.ps[1]));
    a->setFixedRoute(diagonal);
    ConnRef *b = new ConnRef(&router, ConnEnd(horizontal.ps[0]),
            ConnEnd(horizontal.ps[1]));
    b->setFixedRoute(horizontal);

    router.processTransaction();

    EXPECT_TRUE(sameRoute(a->displayRoute(), diagonal))
            << routeToString(a->displayRoute());
    EXPECT_TRUE(sameRoute(b->displayRoute(), horizontal))
            << routeToString(b->displayRoute());
}
