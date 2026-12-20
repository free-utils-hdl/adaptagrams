/*
 * Tests for dialect::doHOLAComponents(), the explicit API for laying out
 * disconnected graphs component by component.
 */

#include <cmath>
#include <cstdio>
#include <map>
#include <set>
#include <string>
#include <vector>

#include "libdialect/commontypes.h"
#include "libdialect/graphs.h"
#include "libdialect/hola.h"

using namespace dialect;

namespace {

int problems = 0;

bool near(double a, double b, double tol = 1e-3)
{
    return std::fabs(a - b) <= tol;
}

void check(bool condition, const char *message)
{
    if (!condition)
    {
        std::fprintf(stderr, "FAIL: %s\n", message);
        ++problems;
    }
}

bool checkNodeEdgeTables(const Graph &g, const char *when)
{
    bool ok = true;
    size_t degreeSum = 0;
    for (const auto &p : g.getNodeLookup())
    {
        const Node_SP &node = p.second;
        degreeSum += node->getDegree();

        std::set<id_type> incident;
        for (const auto &ep : g.getEdgeLookup())
        {
            const Edge_SP &edge = ep.second;
            if (edge->getSourceEnd()->id() == node->id() ||
                    edge->getTargetEnd()->id() == node->id())
            {
                incident.insert(edge->id());
            }
        }
        if (node->getEdgeLookup().size() != incident.size() ||
                node->getDegree() != incident.size())
        {
            std::fprintf(stderr, "FAIL: node %u edge table mismatch (%s)\n",
                    node->id(), when);
            ok = false;
        }
        for (const auto &ep : node->getEdgeLookup())
        {
            if (incident.count(ep.first) != 1)
            {
                ok = false;
            }
        }
        for (id_type id : incident)
        {
            if (node->getEdgeLookup().count(id) != 1)
            {
                ok = false;
            }
        }
    }
    if (degreeSum != 2 * g.getNumEdges())
    {
        std::fprintf(stderr, "FAIL: degree sum %zu != 2 * edges %zu (%s)\n",
                degreeSum, 2 * g.getNumEdges(), when);
        ok = false;
    }
    check(ok, "node edge tables are consistent");
    return ok;
}

std::map<id_type, Avoid::Point> centres(const Graph &g)
{
    std::map<id_type, Avoid::Point> result;
    for (const auto &p : g.getNodeLookup())
    {
        result[p.first] = p.second->getCentre();
    }
    return result;
}

bool sameCentres(const std::map<id_type, Avoid::Point> &a,
        const std::map<id_type, Avoid::Point> &b)
{
    if (a.size() != b.size())
    {
        return false;
    }
    for (const auto &p : a)
    {
        auto it = b.find(p.first);
        if (it == b.end() ||
                !near(p.second.x, it->second.x) ||
                !near(p.second.y, it->second.y))
        {
            return false;
        }
    }
    return true;
}

void testConnectedComponent(void)
{
    Graph g;
    std::vector<Node_SP> nodes;
    for (int i = 0; i < 6; ++i)
    {
        nodes.push_back(g.addNode(20.0 * i, 15.0 * (i % 2), 40.0, 30.0));
    }
    g.addEdge(nodes[0], nodes[1]);
    g.addEdge(nodes[1], nodes[2]);
    g.addEdge(nodes[2], nodes[0]);
    g.addEdge(nodes[2], nodes[3]);
    g.addEdge(nodes[3], nodes[4]);
    g.addEdge(nodes[4], nodes[5]);
    g.addEdge(nodes[5], nodes[0]);
    g.addEdge(nodes[4], nodes[2]);
    g.addEdge(nodes[2], nodes[4]);
    g.addEdge(nodes[0], nodes[1]); // parallel edge

    const size_t numNodes = g.getNumNodes();
    const size_t numEdges = g.getNumEdges();
    check(g.getConnComps().size() == 1, "connected graph has one component");
    checkNodeEdgeTables(g, "connected before");

    doHOLAComponents(g);
    check(g.getNumNodes() == numNodes && g.getNumEdges() == numEdges,
            "connected layout keeps nodes and edges");
    check(g.getConnComps().size() == 1,
            "connected graph still has one component after layout");
    checkNodeEdgeTables(g, "connected after first");
    const std::map<id_type, Avoid::Point> first = centres(g);
    for (const auto &p : first)
    {
        check(std::isfinite(p.second.x) && std::isfinite(p.second.y),
                "connected layout positions are finite");
    }

    doHOLAComponents(g);
    check(sameCentres(first, centres(g)),
            "connected component layout is repeatable");
    checkNodeEdgeTables(g, "connected after second");
}

void testTwoComponents(void)
{
    Graph g;
    std::vector<Node_SP> nodes;
    for (int i = 0; i < 5; ++i)
    {
        nodes.push_back(g.addNode(30.0 * i, 10.0 * (i % 2), 40.0, 30.0));
    }
    // Component 0: 0 - 1 - 2, with a reverse edge and a parallel edge.
    g.addEdge(nodes[0], nodes[1]);
    g.addEdge(nodes[1], nodes[0]);
    g.addEdge(nodes[1], nodes[2]);
    g.addEdge(nodes[0], nodes[1]);
    // Component 1: 3 - 4.
    g.addEdge(nodes[3], nodes[4]);

    check(g.getConnComps().size() == 2, "two components before layout");
    const double iel = g.getIEL();

    doHOLAComponents(g);
    std::vector<Graph_SP> comps = g.getConnComps();
    check(comps.size() == 2, "two components after layout");
    checkNodeEdgeTables(g, "two components after first");

    BoundingBox b0 = comps[0]->getBoundingBox();
    BoundingBox b1 = comps[1]->getBoundingBox();
    check(near(b0.x, 0.0) && near(b0.y, 0.0),
            "first component is placed at the origin");
    check(near(b1.y, 0.0), "second component top is aligned at y = 0");
    check(near(b1.x - b0.X, iel),
            "components are separated by one IEL");
    check(b0.X <= b1.x, "components do not overlap in x");
    check(near(g.getSepMatrix().getExtraBdryGap(), iel / 2.0),
            "extra boundary gap is IEL / 2");

    const std::map<id_type, Avoid::Point> first = centres(g);
    doHOLAComponents(g);
    check(sameCentres(first, centres(g)),
            "component layout is repeatable");
    checkNodeEdgeTables(g, "two components after second");
    check(near(g.getSepMatrix().getExtraBdryGap(), iel / 2.0),
            "extra boundary gap survives repeated layout");
}

void testPathAndIsolatedNode(void)
{
    Graph g;
    std::vector<Node_SP> nodes;
    for (int i = 0; i < 3; ++i)
    {
        nodes.push_back(g.addNode(25.0 * i, 0.0, 40.0, 30.0));
    }
    // Isolated node starts far away; it must be moved into the row.
    nodes.push_back(g.addNode(1000.0, 1000.0, 40.0, 30.0));
    g.addEdge(nodes[0], nodes[1]);
    g.addEdge(nodes[1], nodes[2]);

    check(g.getConnComps().size() == 2,
            "path plus isolated node has two components");
    const double iel = g.getIEL();
    doHOLAComponents(g);

    std::vector<Graph_SP> comps = g.getConnComps();
    check(comps.size() == 2, "path plus isolated node still has two components");
    BoundingBox b0 = comps[0]->getBoundingBox();
    BoundingBox b1 = comps[1]->getBoundingBox();
    check(near(b0.x, 0.0) && near(b0.y, 0.0),
            "path component is at the origin");
    check(near(b1.y, 0.0), "isolated node top is aligned at y = 0");
    check(near(b1.x - b0.X, iel),
            "isolated node is one IEL to the right of the path");
    check(near(b1.w(), 40.0) && near(b1.h(), 30.0),
            "isolated node keeps its size");
    check(nodes[3]->getDegree() == 0,
            "isolated node has no edges after layout");
    checkNodeEdgeTables(g, "path plus isolated node");
    check(near(g.getSepMatrix().getExtraBdryGap(), iel / 2.0),
            "extra boundary gap for path plus isolated node");
}

void testIsolatedNodesOnly(void)
{
    Graph g;
    Node_SP a = g.addNode(0.0, 0.0, 40.0, 30.0);
    Node_SP b = g.addNode(500.0, 500.0, 60.0, 20.0);
    check(g.getConnComps().size() == 2, "two isolated nodes");
    const double iel = g.getIEL();
    doHOLAComponents(g);
    std::vector<Graph_SP> comps = g.getConnComps();
    check(comps.size() == 2, "two isolated nodes after layout");
    BoundingBox b0 = comps[0]->getBoundingBox();
    BoundingBox b1 = comps[1]->getBoundingBox();
    check(near(b0.x, 0.0) && near(b0.y, 0.0),
            "first isolated node at the origin");
    check(near(b1.y, 0.0), "second isolated node aligned at y = 0");
    check(near(b1.x - b0.X, iel),
            "isolated nodes are separated by one IEL");
    check(a->getDegree() == 0 && b->getDegree() == 0,
            "isolated nodes have no edges");
    checkNodeEdgeTables(g, "isolated nodes");
}

void testEmptyGraph(void)
{
    Graph g;
    doHOLAComponents(g);
    check(g.getNumNodes() == 0 && g.getNumEdges() == 0,
            "empty graph layout is a no-op");
}

} // namespace

int main(void)
{
    testConnectedComponent();
    testTwoComponents();
    testPathAndIsolatedNode();
    testIsolatedNodesOnly();
    testEmptyGraph();

    if (problems == 0)
    {
        std::printf("holaComponents: all checks passed\n");
        return 0;
    }
    std::fprintf(stderr, "holaComponents: %d check(s) failed\n", problems);
    return 1;
}
