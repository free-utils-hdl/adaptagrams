/*
 * Regression test for HolaOpts::singleLinePerSide: edges leaving a hub share
 * one line per side when enabled, run in parallel by default, and node
 * positions do not change between the two routing modes.
 */

#include <cmath>
#include <cstdio>
#include <set>
#include <utility>
#include <vector>

#include "libdialect/commontypes.h"
#include "libdialect/graphs.h"
#include "libdialect/hola.h"
#include "libdialect/opts.h"

using namespace dialect;

namespace {

const double TOL = 1e-3;

int problems = 0;

bool inside(const Node_SP &node, const Avoid::Point &p)
{
    const Avoid::Point c = node->getCentre();
    const dimensions d = node->getDimensions();
    return std::fabs(p.x - c.x) <= d.first / 2.0 + TOL
            && std::fabs(p.y - c.y) <= d.second / 2.0 + TOL;
}

void layoutHub(bool useACA, bool singleLine, bool cyclic,
        std::set<std::pair<int, long long>> &lines,
        std::set<int> &sides,
        std::vector<Avoid::Point> &centres)
{
    Graph g;
    Node_SP hub = g.addNode(60.0, 60.0);
    std::vector<Node_SP> leaves;
    for (int i = 0; i < 6; ++i)
    {
        leaves.push_back(g.addNode(30.0, 30.0));
    }
    for (const Node_SP &leaf : leaves)
    {
        g.addEdge(hub, leaf);
    }
    if (cyclic)
    {
        g.addEdge(leaves[0], leaves[1]);
        g.addEdge(leaves[2], leaves[3]);
    }

    HolaOpts opts;
    opts.useACAforLinks = useACA;
    opts.singleLinePerSide = singleLine;
    doHOLA(g, opts);

    const Avoid::Point hubCentre = hub->getCentre();
    const dimensions hubDims = hub->getDimensions();
    const double left = hubCentre.x - hubDims.first / 2.0;
    const double right = hubCentre.x + hubDims.first / 2.0;
    const double bottom = hubCentre.y + hubDims.second / 2.0;

    size_t hubEdges = 0;
    for (const auto &p : g.getEdgeLookup())
    {
        const Edge_SP &edge = p.second;
        if (edge->getSourceEnd()->id() != hub->id())
        {
            continue;
        }
        ++hubEdges;
        std::vector<Avoid::Point> route = edge->getRoute();
        if (route.size() < 2)
        {
            route = edge->getRoutePoints();
        }
        bool found = false;
        for (const Avoid::Point &pt : route)
        {
            if (inside(hub, pt))
            {
                continue;
            }
            int side;
            double at;
            if (pt.x > right + TOL)
            {
                side = 1;
                at = pt.y;
            }
            else if (pt.x < left - TOL)
            {
                side = 2;
                at = pt.y;
            }
            else if (pt.y > bottom + TOL)
            {
                side = 3;
                at = pt.x;
            }
            else
            {
                side = 4;
                at = pt.x;
            }
            sides.insert(side);
            lines.insert(std::make_pair(side, std::llround(at * 1000.0)));
            found = true;
            break;
        }
        if (!found)
        {
            std::fprintf(stderr, "FAIL: hub route has no point outside hub\n");
            ++problems;
        }
    }
    if (hubEdges != 6)
    {
        std::fprintf(stderr, "FAIL: expected 6 hub edges, got %lu\n",
                static_cast<unsigned long>(hubEdges));
        ++problems;
    }

    for (const auto &p : g.getNodeLookup())
    {
        centres.push_back(p.second->getCentre());
    }
}

void checkMode(bool useACA, bool cyclic)
{
    std::set<std::pair<int, long long>> parallelLines;
    std::set<int> parallelSides;
    std::vector<Avoid::Point> parallelCentres;
    layoutHub(useACA, false, cyclic, parallelLines, parallelSides,
            parallelCentres);

    std::set<std::pair<int, long long>> singleLines;
    std::set<int> singleSides;
    std::vector<Avoid::Point> singleCentres;
    layoutHub(useACA, true, cyclic, singleLines, singleSides, singleCentres);

    if (parallelLines.size() != 6)
    {
        std::fprintf(stderr,
                "FAIL: default mode expected 6 hub lines, got %lu "
                "(ACA=%d, cyclic=%d)\n",
                static_cast<unsigned long>(parallelLines.size()),
                useACA ? 1 : 0, cyclic ? 1 : 0);
        ++problems;
    }
    if (singleLines.size() != singleSides.size())
    {
        std::fprintf(stderr,
                "FAIL: single-line mode has %lu lines on %lu sides "
                "(ACA=%d, cyclic=%d)\n",
                static_cast<unsigned long>(singleLines.size()),
                static_cast<unsigned long>(singleSides.size()),
                useACA ? 1 : 0, cyclic ? 1 : 0);
        ++problems;
    }
    if (parallelCentres.size() != singleCentres.size())
    {
        std::fprintf(stderr, "FAIL: node counts differ between modes\n");
        ++problems;
        return;
    }
    for (size_t i = 0; i < parallelCentres.size(); ++i)
    {
        if (std::fabs(parallelCentres[i].x - singleCentres[i].x) > TOL
                || std::fabs(parallelCentres[i].y - singleCentres[i].y) > TOL)
        {
            std::fprintf(stderr,
                    "FAIL: node %lu moved when singleLinePerSide changed\n",
                    static_cast<unsigned long>(i));
            ++problems;
            break;
        }
    }
}

} // namespace

int main(void)
{
    HolaOpts defaults;
    if (defaults.singleLinePerSide)
    {
        std::fprintf(stderr, "FAIL: singleLinePerSide must default to false\n");
        ++problems;
    }
    for (bool useACA : {false, true})
    {
        for (bool cyclic : {false, true})
        {
            checkMode(useACA, cyclic);
        }
    }
    return problems == 0 ? 0 : 1;
}
