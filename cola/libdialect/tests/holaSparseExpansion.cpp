/*
 * Regression test for the sparse HOLA layout failure listed in hola-graph's
 * TODO.md (KNOWN_FAILURES: no_feasible_expansion).  Planarising a graph with
 * two nearly coincident bend nodes produced a spurious crossing node and
 * eventually an infeasible collateral tree separation.
 */

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <exception>
#include <utility>
#include <vector>

#include "libdialect/commontypes.h"
#include "libdialect/graphs.h"
#include "libdialect/hola.h"

using namespace dialect;

int main(void)
{
    Graph g;
    std::vector<Node_SP> nodes;
    const double sizes[6][2] = {
        {37.0, 35.0}, {21.0, 27.0}, {33.0, 36.0},
        {30.0, 37.0}, {22.0, 37.0}, {33.0, 32.0}
    };
    for (const auto &size : sizes)
    {
        nodes.push_back(g.addNode(size[0], size[1]));
    }

    const std::pair<size_t, size_t> edges[] = {
        {2, 4}, {0, 4}, {4, 5}, {2, 5},
        {0, 1}, {3, 5}, {0, 3}, {2, 3}
    };
    for (const auto &edge : edges)
    {
        g.addEdge(nodes[edge.first], nodes[edge.second]);
    }

    try
    {
        doHOLA(g);
    }
    catch (const std::exception &e)
    {
        std::fprintf(stderr, "FAIL: doHOLA threw: %s\n", e.what());
        return 1;
    }

    int problems = 0;
    for (size_t i = 0; i < nodes.size(); ++i)
    {
        const Avoid::Point aCentre = nodes[i]->getCentre();
        const dimensions aDims = nodes[i]->getDimensions();
        for (size_t j = i + 1; j < nodes.size(); ++j)
        {
            const Avoid::Point bCentre = nodes[j]->getCentre();
            const dimensions bDims = nodes[j]->getDimensions();
            const double dx = std::fabs(aCentre.x - bCentre.x)
                    - (aDims.first + bDims.first) / 2.0;
            const double dy = std::fabs(aCentre.y - bCentre.y)
                    - (aDims.second + bDims.second) / 2.0;
            if (std::max(dx, dy) < -1e-6)
            {
                std::fprintf(stderr,
                        "FAIL: nodes %lu and %lu overlap (dx=%g, dy=%g)\n",
                        static_cast<unsigned long>(i),
                        static_cast<unsigned long>(j), dx, dy);
                ++problems;
            }
        }
    }
    return problems == 0 ? 0 : 1;
}
