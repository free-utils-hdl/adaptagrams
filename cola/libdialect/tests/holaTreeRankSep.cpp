/*
 * Regression test for HOLA tree rank spacing: tall nodes on consecutive tree
 * ranks must not overlap, even when node separation and node padding are small.
 */

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

#include "libdialect/commontypes.h"
#include "libdialect/graphs.h"
#include "libdialect/hola.h"
#include "libdialect/opts.h"

using namespace dialect;

namespace {

int problems = 0;

void checkNoOverlap(double nodeSep, double padding)
{
    Graph g;
    std::vector<Node_SP> nodes;
    const double sizes[4][2] = {
        {20.0, 70.0}, {20.0, 100.0}, {10.0, 40.0}, {10.0, 30.0}
    };
    for (const auto &size : sizes)
    {
        nodes.push_back(g.addNode(size[0], size[1]));
    }
    g.addEdge(nodes[0], nodes[1]);
    g.addEdge(nodes[2], nodes[3]);
    g.addEdge(nodes[0], nodes[2]);

    HolaOpts opts;
    opts.treeLayoutScalar_nodeSep = nodeSep;
    opts.nodePaddingScalar = padding;
    doHOLA(g, opts);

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
                        "FAIL: nodes %lu and %lu overlap "
                        "(nodeSep=%g, padding=%g, dx=%g, dy=%g)\n",
                        static_cast<unsigned long>(i),
                        static_cast<unsigned long>(j),
                        nodeSep, padding, dx, dy);
                ++problems;
            }
        }
    }
}

} // namespace

int main(void)
{
    const double nodeSeps[] = {0.25, 1.0};
    const double paddings[] = {0.0, 0.25};
    for (double nodeSep : nodeSeps)
    {
        for (double padding : paddings)
        {
            checkNoOverlap(nodeSep, padding);
        }
    }
    return problems == 0 ? 0 : 1;
}
