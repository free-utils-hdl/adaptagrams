// Tall shapes side by side with one connection pin class on every edge, and
// many connectors competing for the same pins. Routes run in parallel and
// almost every pair interacts, which is the worst case for crossing detection
// in nudging. The scene comes from tests/scaling01.cpp of
// mjwybrow/adaptagrams#90; Strip/14/6400 is the workload of issue #85.

#include <vector>

#include "bench.h"

using namespace Avoid;

namespace {

Router *makeStripScene(int strips, int edges)
{
    Router *router = new Router(OrthogonalRouting);
    router->setRoutingParameter(idealNudgingDistance, 10);
    router->setRoutingPenalty((PenaltyType)0, 20);

    const double stripWidth = 400;
    const double stripHeight = 10000;
    const double gutter = 50000.0 / (strips - 1);

    std::vector<ShapeRef *> shapes(strips);
    for (int i = 0; i < strips; ++i)
    {
        Polygon poly(4);
        poly.ps[0] = Point(i * gutter, 0);
        poly.ps[1] = Point(i * gutter + stripWidth, 0);
        poly.ps[2] = Point(i * gutter + stripWidth, stripHeight);
        poly.ps[3] = Point(i * gutter, stripHeight);
        ShapeRef *shape = new ShapeRef(router, poly, i);
        shapes[i] = shape;

        ShapeConnectionPin *up = new ShapeConnectionPin(shape, 1,
                ATTACH_POS_CENTRE, ATTACH_POS_TOP, true, 0.0, ConnDirUp);
        ShapeConnectionPin *down = new ShapeConnectionPin(shape, 1,
                ATTACH_POS_CENTRE, ATTACH_POS_BOTTOM, true, 0.0, ConnDirDown);
        ShapeConnectionPin *left = new ShapeConnectionPin(shape, 1,
                ATTACH_POS_LEFT, ATTACH_POS_CENTRE, true, 0.0, ConnDirLeft);
        ShapeConnectionPin *right = new ShapeConnectionPin(shape, 1,
                ATTACH_POS_RIGHT, ATTACH_POS_CENTRE, true, 0.0, ConnDirRight);
        up->setExclusive(false);
        down->setExclusive(false);
        left->setExclusive(false);
        right->setExclusive(false);
    }

    for (int e = 0; e < edges; ++e)
    {
        const int i = e % (strips - 1);
        ConnRef *conn = new ConnRef(router, e);
        if (e % 2)
        {
            conn->setSourceEndpoint(ConnEnd(shapes[i + 1], 1));
            conn->setDestEndpoint(ConnEnd(shapes[i], 1));
        }
        else
        {
            conn->setSourceEndpoint(ConnEnd(shapes[i], 1));
            conn->setDestEndpoint(ConnEnd(shapes[i + 1], 1));
        }
    }
    return router;
}

void Strip(benchmark::State& state)
{
    int strips = (int) state.range(0);
    int edges = (int) state.range(1);
    bench::runRouting(state,
            [=]() { return makeStripScene(strips, edges); });
}

}

BENCHMARK(Strip)->ArgNames({"strips", "edges"})->Args({14, 6400})
    ->Unit(benchmark::kMillisecond);
