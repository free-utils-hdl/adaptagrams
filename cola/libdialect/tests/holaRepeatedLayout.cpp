/*
 * Regression test for repeated HOLA layouts (hola-graph TODO.md:
 * mixed_tree seed 5001303).  Constraints left in the Graph by the first
 * layout must not constrain the second layout and cause overlapping nodes.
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

namespace {

int checkNoOverlap(const std::vector<Node_SP> &nodes, int pass)
{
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
            if (std::max(dx, dy) < -1e-3)
            {
                std::fprintf(stderr,
                        "FAIL: pass %d nodes %lu and %lu overlap "
                        "(dx=%g, dy=%g)\n",
                        pass, static_cast<unsigned long>(i),
                        static_cast<unsigned long>(j), dx, dy);
                ++problems;
            }
        }
    }
    return problems;
}

} // namespace

int main(void)
{
    Graph g;
    std::vector<Node_SP> nodes;
    const double sizes[10][2] = {
        {24.808890719782084, 95.28179264406349},
        {12.670472779478615, 10.806813631150336},
        {10.126263682805428, 92.02577180876793},
        {13.941166154031093, 21.865152167213566},
        {25.61787484736889, 11.12606604578255},
        {20.166499973996558, 99.46334298710579},
        {15.242986737038095, 14.459595437399447},
        {12.769849461403348, 113.06036130413034},
        {24.459993487209488, 11.70130995992466},
        {25.8403905720214, 15.72086232485551}
    };
    for (const auto &size : sizes)
    {
        nodes.push_back(g.addNode(size[0], size[1]));
    }

    const std::pair<size_t, size_t> edges[] = {
        {0, 1}, {1, 2}, {2, 3}, {0, 4}, {4, 5},
        {0, 6}, {1, 7}, {6, 8}, {1, 9}, {1, 3}
    };
    for (const auto &edge : edges)
    {
        g.addEdge(nodes[edge.first], nodes[edge.second]);
    }

    int problems = 0;
    for (int pass = 1; pass <= 2; ++pass)
    {
        try
        {
            doHOLA(g);
        }
        catch (const std::exception &e)
        {
            std::fprintf(stderr, "FAIL: pass %d doHOLA threw: %s\n",
                    pass, e.what());
            return 1;
        }
        problems += checkNoOverlap(nodes, pass);
    }
    return problems == 0 ? 0 : 1;
}
