#include <string>
#include <vector>

#include "libavoid/libavoid.h"
#include "gtest/gtest.h"
#include "helpers.h"
/*
 * The polygon a shape is given with: a connector must keep the shape buffer
 * distance from the shape whatever the order of the polygon's points, and
 * when the polygon repeats a point.
 */

using namespace Avoid;

namespace {

struct PolygonCase
{
    std::string name;
    // The corners of the square (100, 100)-(200, 200), in order.
    std::vector<Point> points;
    ConnType routingType;
};

void PrintTo(const PolygonCase& p, std::ostream *os)
{
    *os << p.name;
}

std::string polygonCaseName(const ::testing::TestParamInfo<PolygonCase>& info)
{
    return info.param.name;
}

// Rectangle's order: (maxX, minY), (maxX, maxY), (minX, maxY), (minX, minY).
const std::vector<Point> kRectangleOrder = { Point(200, 100), Point(200, 200),
        Point(100, 200), Point(100, 100) };

std::vector<Point> repeatedFirst()
{
    std::vector<Point> p = kRectangleOrder;
    p.insert(p.begin(), p.front());
    return p;
}

std::vector<Point> repeatedLast()
{
    std::vector<Point> p = kRectangleOrder;
    p.push_back(p.front());
    return p;
}

std::vector<Point> reversed()
{
    return std::vector<Point>(kRectangleOrder.rbegin(),
            kRectangleOrder.rend());
}

}  // namespace

// A square (100, 100)-(200, 200) between the free ends (0, 150) and
// (300, 150) of one connector, shapeBufferDistance 10. No point of the route
// may lie inside the square grown by the buffer, (90, 90)-(210, 210).
// This takes such polygons as valid input; whether they are is one of the
// questions of the issue.
class ShapePolygon : public ::testing::TestWithParam<PolygonCase> {
};

TEST_P(ShapePolygon, RouteKeepsTheBuffer) {
    const PolygonCase& p = GetParam();
    Router router(OrthogonalRouting | PolyLineRouting);
    router.setRoutingParameter(shapeBufferDistance, 10);
    Polygon poly(static_cast<int>(p.points.size()));
    for (size_t i = 0; i < p.points.size(); ++i)
    {
        poly.ps[i] = p.points[i];
    }
    new ShapeRef(&router, poly);
    ConnRef *conn = new ConnRef(&router, ConnEnd(Point(0, 150)),
            ConnEnd(Point(300, 150)));
    conn->setRoutingType(p.routingType);
    router.processTransaction();
    router.outputDiagramSVG(IMAGE_OUTPUT_PATH
            "output/ShapePolygon_RouteKeepsTheBuffer_" + p.name);

    const PolyLine& route = conn->displayRoute();
    EXPECT_TRUE(conn->hasValidRoute()) << routeToString(route);
    for (size_t i = 1; i < route.size(); ++i)
    {
        EXPECT_FALSE(segmentEntersBox(route.ps[i - 1], route.ps[i],
                90, 90, 210, 210))
                << "segment " << i << " of " << routeToString(route);
    }
}

// Cases that keep the buffer: Rectangle's order, and every polygon with
// orthogonal routing.
INSTANTIATE_TEST_SUITE_P(Polygons, ShapePolygon,
        ::testing::Values(
            PolygonCase{ "RectangleOrder_PolyLine", kRectangleOrder,
                    ConnType_PolyLine },
            PolygonCase{ "RectangleOrder_Orthogonal", kRectangleOrder,
                    ConnType_Orthogonal },
            PolygonCase{ "RepeatedFirst_Orthogonal", repeatedFirst(),
                    ConnType_Orthogonal },
            PolygonCase{ "RepeatedLast_Orthogonal", repeatedLast(),
                    ConnType_Orthogonal },
            PolygonCase{ "Reversed_Orthogonal", reversed(),
                    ConnType_Orthogonal }),
        polygonCaseName);

// Polyline routing with a repeated point used to cut the buffer's corner at
// (210, 90), and with the points in the opposite order ran along the shape's
// edge.  Repeated consecutive points and either winding are normalised for
// buffering (https://github.com/Aksem/adaptagrams/issues/109).
INSTANTIATE_TEST_SUITE_P(PolyLine, ShapePolygon,
        ::testing::Values(
            PolygonCase{ "RepeatedFirst", repeatedFirst(),
                    ConnType_PolyLine },
            PolygonCase{ "RepeatedLast", repeatedLast(),
                    ConnType_PolyLine },
            PolygonCase{ "Reversed", reversed(), ConnType_PolyLine }),
        polygonCaseName);

TEST(ShapePolygon, ConcavePolygonRouteKeepsBuffer) {
    Router router(OrthogonalRouting | PolyLineRouting);
    router.setRoutingParameter(shapeBufferDistance, 10);
    // An L-shaped simple polygon: bar (100, 100)-(200, 140) with a leg
    // (100, 140)-(150, 200).
    Polygon poly(6);
    poly.ps[0] = Point(200, 100);
    poly.ps[1] = Point(200, 140);
    poly.ps[2] = Point(150, 140);
    poly.ps[3] = Point(150, 200);
    poly.ps[4] = Point(100, 200);
    poly.ps[5] = Point(100, 100);
    new ShapeRef(&router, poly);
    ConnRef *conn = new ConnRef(&router, ConnEnd(Point(0, 170)),
            ConnEnd(Point(300, 170)));
    conn->setRoutingType(ConnType_PolyLine);
    router.processTransaction();

    const PolyLine& route = conn->displayRoute();
    EXPECT_TRUE(conn->hasValidRoute()) << routeToString(route);
    const Polygon grown = poly.offsetPolygon(10);
    for (size_t i = 1; i < route.size(); ++i)
    {
        for (int k = 1; k < 20; ++k)
        {
            const double t = k / 20.0;
            const Point sample(
                    route.ps[i - 1].x +
                        (route.ps[i].x - route.ps[i - 1].x) * t,
                    route.ps[i - 1].y +
                        (route.ps[i].y - route.ps[i - 1].y) * t);
            EXPECT_FALSE(inPoly(grown, sample, false))
                    << "sample (" << sample.x << "," << sample.y << ") of "
                    << routeToString(route);
        }
    }
}

TEST(ShapePolygon, MoveShapeAppliesSamePolygonRules) {
    const std::vector<std::vector<Point> > polygons = {
        repeatedFirst(), repeatedLast(), reversed() };
    for (const std::vector<Point>& input : polygons)
    {
        Router router(OrthogonalRouting | PolyLineRouting);
        router.setRoutingParameter(shapeBufferDistance, 10);
        Polygon poly(static_cast<int>(input.size()));
        for (size_t i = 0; i < input.size(); ++i)
        {
            poly.ps[i] = input[i];
        }
        ShapeRef *shape = new ShapeRef(&router, poly);
        ConnRef *conn = new ConnRef(&router, ConnEnd(Point(0, 150)),
                ConnEnd(Point(300, 150)));
        conn->setRoutingType(ConnType_PolyLine);
        router.processTransaction();

        // The moved shape still repeats/has reversed the same points; it is
        // now at (130, 130)-(230, 230), with buffer (120, 120)-(240, 240).
        Polygon moved(static_cast<int>(input.size()));
        for (size_t i = 0; i < input.size(); ++i)
        {
            moved.ps[i] = Point(input[i].x + 30, input[i].y + 30);
        }
        router.moveShape(shape, moved);
        router.processTransaction();

        const PolyLine& route = conn->displayRoute();
        EXPECT_TRUE(conn->hasValidRoute()) << routeToString(route);
        for (size_t i = 1; i < route.size(); ++i)
        {
            EXPECT_FALSE(segmentEntersBox(route.ps[i - 1], route.ps[i],
                    120, 120, 240, 240))
                    << "segment " << i << " of " << routeToString(route);
        }
    }
}
