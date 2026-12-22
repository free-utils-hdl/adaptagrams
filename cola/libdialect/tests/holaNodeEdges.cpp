/*
 * vim: ts=4 sw=4 et tw=0 wm=0
 *
 * libdialect - A library for computing DiAlEcT layouts:
 *                 D = Decompose/Distribute
 *                 A = Arrange
 *                 E = Expand/Emend
 *                 T = Transform
 *
 * Copyright (C) 2018  Monash University
 *
 * This library is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Lesser General Public
 * License as published by the Free Software Foundation; either
 * version 2.1 of the License, or (at your option) any later version.
 * See the file LICENSE.LGPL distributed with the library.
 *
 * Licensees holding a valid commercial license may use this file in
 * accordance with the commercial license agreement provided with the
 * library.
 *
 * This library is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 *
 * Author(s):   Steve Kieffer   <http://skieffer.info>
*/

#include <cmath>
#include <set>
#include <vector>

#include "libvpsc/assertions.h"

#include "libdialect/commontypes.h"
#include "libdialect/graphs.h"
#include "libdialect/hola.h"

using namespace dialect;

using std::set;
using std::vector;

namespace {

// Every Node must list exactly the Edges of the Graph incident to it, and the
// sum of the degrees must be twice the number of Edges.
void checkNodeEdgeTables(const Graph &g, const char *when)
{
    size_t degreeSum = 0;
    for (const auto &p : g.getNodeLookup())
    {
        const Node_SP &node = p.second;
        degreeSum += node->getDegree();

        set<id_type> incident;
        for (const auto &ep : g.getEdgeLookup())
        {
            const Edge_SP &edge = ep.second;
            if (edge->getSourceEnd()->id() == node->id() ||
                    edge->getTargetEnd()->id() == node->id())
            {
                incident.insert(edge->id());
            }
        }

        COLA_ASSERT(node->getEdgeLookup().size() == incident.size());
        COLA_ASSERT(node->getDegree() == incident.size());
        for (const auto &ep : node->getEdgeLookup())
        {
            (void)ep;
            COLA_ASSERT(incident.count(ep.first) == 1);
        }
        for (id_type id : incident)
        {
            (void)id;
            COLA_ASSERT(node->getEdgeLookup().count(id) == 1);
        }
    }
    COLA_ASSERT(degreeSum == 2 * g.getNumEdges());
    (void) degreeSum;
    if (!g.getNodeLookup().empty())
    {
        COLA_ASSERT(g.getConnComps().size() == 1);
    }
    for (const auto &p : g.getNodeLookup())
    {
        const Avoid::Point c = p.second->getCentre();
        COLA_ASSERT(std::isfinite(c.x));
        COLA_ASSERT(std::isfinite(c.y));
        (void) c;
    }
    (void) when;
}

} // namespace

int main(void)
{
    // Connected graph with a cycle, a branch, bidirectional edges and parallel
    // edges between the same pair of Nodes.
    Graph g;
    vector<Node_SP> nodes;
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
    (void)numNodes;
    (void)numEdges;
    checkNodeEdgeTables(g, "before doHOLA");

    doHOLA(g);
    COLA_ASSERT(g.getNumNodes() == numNodes);
    COLA_ASSERT(g.getNumEdges() == numEdges);
    checkNodeEdgeTables(g, "after first doHOLA");

    doHOLA(g);
    COLA_ASSERT(g.getNumNodes() == numNodes);
    COLA_ASSERT(g.getNumEdges() == numEdges);
    checkNodeEdgeTables(g, "after second doHOLA");

    // A tree takes the early return path in doHOLA(); its Node edge tables
    // must be intact too.
    Graph tree;
    vector<Node_SP> tnodes;
    for (int i = 0; i < 5; ++i)
    {
        tnodes.push_back(tree.addNode(25.0 * i, 10.0 * (i % 3), 40.0, 30.0));
    }
    tree.addEdge(tnodes[0], tnodes[1]);
    tree.addEdge(tnodes[1], tnodes[2]);
    tree.addEdge(tnodes[2], tnodes[3]);
    tree.addEdge(tnodes[3], tnodes[4]);

    const size_t treeNodes = tree.getNumNodes();
    const size_t treeEdges = tree.getNumEdges();
    (void)treeNodes;
    (void)treeEdges;
    checkNodeEdgeTables(tree, "tree before doHOLA");
    doHOLA(tree);
    COLA_ASSERT(tree.getNumNodes() == treeNodes);
    COLA_ASSERT(tree.getNumEdges() == treeEdges);
    checkNodeEdgeTables(tree, "tree after first doHOLA");
    doHOLA(tree);
    COLA_ASSERT(tree.getNumNodes() == treeNodes);
    COLA_ASSERT(tree.getNumEdges() == treeEdges);
    checkNodeEdgeTables(tree, "tree after second doHOLA");

    return 0;
}
