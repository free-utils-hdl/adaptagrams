// The comb scene of Aksem #89: n short shapes in a row, each followed by a
// tall shape.  The tall shapes block the lines along the tops and bottoms of
// the short shapes, so each of those lines holds n disjoint visibility
// segments.  The graph grows linearly with n, but building it used to grow
// faster than linearly.
//
// Only the shapes are added here: with the connectors of the issue scene, A*
// routing and orthogonal nudging dominate the transaction, while #89 is about
// building the orthogonal visibility graph.  Without connectors
// processTransaction() measures the sweep the workload exposes.

#include "bench.h"

using namespace Avoid;

namespace {

Router *makeCombScene(int n)
{
    Router *router = new Router(OrthogonalRouting);
    for (int i = 0; i < n; ++i)
    {
        double x = i * 200;
        new ShapeRef(router, Rectangle(Point(x, 0), Point(x + 50, 50)));
        new ShapeRef(router, Rectangle(Point(x + 100, -500),
                Point(x + 150, 500)));
    }
    return router;
}

void Comb(benchmark::State& state)
{
    int n = (int) state.range(0);
    bench::runRouting(state, [=]() { return makeCombScene(n); });
}

}

BENCHMARK(Comb)->ArgNames({"shortShapes"})->Args({300})->Args({1000})
    ->Args({2000})->Unit(benchmark::kMillisecond);
