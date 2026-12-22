/*
 * Tests for dialect::placeNewNode(), the local heuristic for placing a new
 * node near positioned anchors without moving existing nodes.
 */

#include <cmath>
#include <cstdio>
#include <limits>
#include <string>
#include <vector>

#include "libdialect/graphs.h"
#include "libdialect/nodeplacement.h"

using namespace dialect;

namespace {

int problems = 0;

bool near(double a, double b, double tol = 1e-6)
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

bool samePoint(const Avoid::Point &p, double x, double y)
{
    return near(p.x, x) && near(p.y, y);
}

NodePlacementRequest basicRequest(void)
{
    NodePlacementRequest req;
    req.nodeSize = dimensions(20.0, 20.0);
    req.options.gap = 10.0;
    req.anchors.push_back(NodePlacementAnchor(
            Avoid::Point(0.0, 0.0), dimensions(20.0, 20.0)));
    req.obstacles.push_back(NodePlacementBox(-10.0, 10.0, -10.0, 10.0));
    return req;
}

void testSingleAnchorDefault(void)
{
    NodePlacementResult r = placeNewNode(basicRequest());
    check(r.status == NodePlacementStatus::Placed, "single anchor placed");
    check(!r.usedFallback, "single anchor does not use fallback");
    check(samePoint(r.candidate.centre, 30.0, 0.0),
            "single anchor picks east candidate first");
    check(r.candidate.scale == 1, "single anchor uses scale 1");
    check(r.candidate.anchorIndex == 0, "single anchor records anchor index");
    check(r.candidate.direction == NodePlacementDirection::East,
            "single anchor records east direction");
    check(!r.candidate.freePlacement, "single anchor candidate is not free");
    check(r.candidate.score.overlapCount == 0, "single anchor has no overlap");
    check(near(r.candidate.score.overlapArea, 0.0),
            "single anchor has zero overlap area");
    check(near(r.candidate.score.anchorDistance, 30.0),
            "single anchor records distance");
    check(r.evaluated >= 1, "single anchor evaluated at least one candidate");
}

void testMultipleAnchorsAndObstacle(void)
{
    NodePlacementRequest req;
    req.nodeSize = dimensions(20.0, 20.0);
    req.options.gap = 10.0;
    req.anchors.push_back(NodePlacementAnchor(
            Avoid::Point(0.0, 0.0), dimensions(20.0, 20.0)));
    req.anchors.push_back(NodePlacementAnchor(
            Avoid::Point(100.0, 0.0), dimensions(20.0, 20.0)));
    req.obstacles.push_back(NodePlacementBox(-10.0, 10.0, -10.0, 10.0));
    req.obstacles.push_back(NodePlacementBox(90.0, 110.0, -10.0, 10.0));

    NodePlacementResult first = placeNewNode(req);
    check(first.status == NodePlacementStatus::Placed,
            "multiple anchors placed");
    check(samePoint(first.candidate.centre, 30.0, 0.0),
            "multiple anchors tie broken by generation order");
    check(first.candidate.anchorIndex == 0, "multiple anchors first anchor");
    check(first.candidate.direction == NodePlacementDirection::East,
            "multiple anchors east candidate");

    NodePlacementResult second = placeNewNode(req);
    check(second.status == first.status &&
            samePoint(second.candidate.centre, first.candidate.centre.x,
                    first.candidate.centre.y) &&
            second.candidate.scale == first.candidate.scale &&
            second.candidate.direction == first.candidate.direction,
            "placement result is deterministic");

    // Block the (30, 0) candidate; the next nearest (70, 0) candidate wins.
    req.obstacles.push_back(NodePlacementBox(20.0, 40.0, -10.0, 10.0));
    NodePlacementResult blocked = placeNewNode(req);
    check(blocked.status == NodePlacementStatus::Placed,
            "multiple anchors with blocker placed");
    check(samePoint(blocked.candidate.centre, 70.0, 0.0),
            "blocked candidate falls through to other anchor");
    check(blocked.candidate.score.overlapCount == 0,
            "blocked candidate chosen without overlap");
}

void testWeightedAnchors(void)
{
    NodePlacementRequest req;
    req.nodeSize = dimensions(20.0, 20.0);
    req.options.gap = 10.0;
    req.options.includeCentroid = false;
    req.anchors.push_back(NodePlacementAnchor(
            Avoid::Point(0.0, 0.0), dimensions(20.0, 20.0), 1.0));
    req.anchors.push_back(NodePlacementAnchor(
            Avoid::Point(100.0, 0.0), dimensions(20.0, 20.0), 10.0));
    req.obstacles.push_back(NodePlacementBox(-10.0, 10.0, -10.0, 10.0));
    req.obstacles.push_back(NodePlacementBox(90.0, 110.0, -10.0, 10.0));

    NodePlacementResult r = placeNewNode(req);
    check(r.status == NodePlacementStatus::Placed,
            "weighted anchor placement");
    check(samePoint(r.candidate.centre, 70.0, 0.0),
            "heavier anchor attracts placement");
    check(r.candidate.anchorIndex == 1, "weighted anchor index");
    check(r.candidate.direction == NodePlacementDirection::West,
            "weighted anchor west candidate");
}

void testScaleExpansion(void)
{
    NodePlacementRequest req;
    req.nodeSize = dimensions(20.0, 20.0);
    req.options.gap = 10.0;
    req.anchors.push_back(NodePlacementAnchor(
            Avoid::Point(0.0, 0.0), dimensions(20.0, 20.0)));
    // Anchor plus blockers covering all scale-1 cardinal candidates.
    req.obstacles.push_back(NodePlacementBox(-10.0, 10.0, -10.0, 10.0));
    req.obstacles.push_back(NodePlacementBox(20.0, 40.0, -10.0, 10.0));
    req.obstacles.push_back(NodePlacementBox(-40.0, -20.0, -10.0, 10.0));
    req.obstacles.push_back(NodePlacementBox(-10.0, 10.0, 20.0, 40.0));
    req.obstacles.push_back(NodePlacementBox(-10.0, 10.0, -40.0, -20.0));

    NodePlacementResult r = placeNewNode(req);
    check(r.status == NodePlacementStatus::Placed,
            "scale expansion placed");
    check(r.candidate.scale == 2, "scale expansion moves to scale 2");
    check(samePoint(r.candidate.centre, 60.0, 0.0),
            "scale expansion picks east at scale 2");
    check(r.candidate.score.overlapCount == 0,
            "scale expansion finds non-overlapping candidate");
}

void testBoundsFiltering(void)
{
    NodePlacementRequest req;
    req.nodeSize = dimensions(20.0, 20.0);
    req.options.gap = 10.0;
    req.options.hasBounds = true;
    req.options.bounds = NodePlacementBox(0.0, 85.0, 0.0, 100.0);
    req.anchors.push_back(NodePlacementAnchor(
            Avoid::Point(50.0, 50.0), dimensions(20.0, 20.0)));
    req.obstacles.push_back(NodePlacementBox(40.0, 60.0, 40.0, 60.0));

    NodePlacementResult r = placeNewNode(req);
    check(r.status == NodePlacementStatus::Placed,
            "bounds placement placed");
    check(samePoint(r.candidate.centre, 20.0, 50.0),
            "east rejected by bounds, west selected");
    check(r.candidate.direction == NodePlacementDirection::West,
            "bounds records west direction");

    // Make all anchor candidates invalid and refuse free fallback.
    req.options.hasBounds = true;
    req.options.bounds = NodePlacementBox(0.0, 1.0, 0.0, 1.0);
    req.options.allowFreeFallback = false;
    NodePlacementResult none = placeNewNode(req);
    check(none.status == NodePlacementStatus::NoCandidate,
            "bounds reject all candidates");
    check(!none.usedFallback, "noCandidate is not a fallback");
    check(!none.reason.empty(), "noCandidate includes a reason");
}

void testFreePlacement(void)
{
    NodePlacementRequest req;
    req.nodeSize = dimensions(10.0, 10.0);
    req.options.gap = 5.0;
    NodePlacementResult empty = placeNewNode(req);
    check(empty.status == NodePlacementStatus::Placed,
            "empty free placement placed");
    check(samePoint(empty.candidate.centre, 0.0, 0.0),
            "empty graph free placement at origin");
    check(empty.candidate.freePlacement, "free candidate marked free");
    check(!empty.usedFallback, "no-anchor free placement not fallback");

    req.obstacles.push_back(NodePlacementBox(-10.0, 10.0, -10.0, 10.0));
    req.obstacles.push_back(NodePlacementBox(40.0, 60.0, 10.0, 30.0));
    NodePlacementResult r = placeNewNode(req);
    check(r.status == NodePlacementStatus::Placed,
            "free placement with obstacles placed");
    check(samePoint(r.candidate.centre, 70.0, 10.0),
            "free placement goes right of obstacles");
    check(r.candidate.scale == 0, "free placement scale is zero");
    check(r.candidate.anchorIndex == -1, "free placement anchor index -1");
    check(r.candidate.freePlacement, "obstacle free placement marked free");
    check(r.candidate.score.overlapCount == 0,
            "free placement has no overlap");
}

void testCustomCostAndFallback(void)
{
    NodePlacementRequest req = basicRequest();
    req.nodeSize = dimensions(20.0, 20.0);
    req.options.gap = 10.0;
    req.obstacles.clear();
    req.obstacles.push_back(NodePlacementBox(-10.0, 10.0, -10.0, 10.0));
    req.options.customCost = [](const NodePlacementCandidate &c) {
        return (c.centre.x > 0.0) ? 5.0 : 1.0;
    };

    NodePlacementResult preferred = placeNewNode(req);
    check(preferred.status == NodePlacementStatus::Placed,
            "custom cost placement");
    check(samePoint(preferred.candidate.centre, -30.0, 0.0),
            "custom cost avoids expensive east side");
    check(preferred.candidate.direction == NodePlacementDirection::West,
            "custom cost records west candidate");
    check(near(preferred.candidate.score.customCost, 1.0),
            "custom cost recorded in score");

    // Reject every anchor candidate but allow the free fallback.
    req.options.customCost = [](const NodePlacementCandidate &c) {
        return c.freePlacement ? 0.0 :
                std::numeric_limits<double>::infinity();
    };
    NodePlacementResult fallback = placeNewNode(req);
    check(fallback.status == NodePlacementStatus::Placed,
            "custom rejection uses free fallback");
    check(fallback.usedFallback, "fallback flag set");
    check(fallback.candidate.freePlacement, "fallback candidate is free");
    check(samePoint(fallback.candidate.centre, 30.0, 0.0),
            "fallback placed to the right of the anchor");

    req.options.allowFreeFallback = false;
    NodePlacementResult none = placeNewNode(req);
    check(none.status == NodePlacementStatus::NoCandidate,
            "custom rejection without fallback has no candidate");
    check(!none.usedFallback, "custom rejection without fallback flag");
}

void testInvalidRequests(void)
{
    NodePlacementRequest req = basicRequest();
    req.nodeSize = dimensions(0.0, 10.0);
    NodePlacementResult r = placeNewNode(req);
    check(r.status == NodePlacementStatus::InvalidRequest,
            "zero node size is invalid");
    check(!r.reason.empty(), "invalid request has reason");

    req = basicRequest();
    req.options.gap = -1.0;
    r = placeNewNode(req);
    check(r.status == NodePlacementStatus::InvalidRequest,
            "negative gap is invalid");

    req = basicRequest();
    req.options.directions.clear();
    r = placeNewNode(req);
    check(r.status == NodePlacementStatus::InvalidRequest,
            "empty directions invalid");

    req = basicRequest();
    req.options.hasBounds = true;
    req.options.bounds = NodePlacementBox(10.0, 0.0, 0.0, 10.0);
    r = placeNewNode(req);
    check(r.status == NodePlacementStatus::InvalidRequest,
            "inverted bounds invalid");

    req = basicRequest();
    req.obstacles.push_back(NodePlacementBox(20.0, 10.0, 0.0, 10.0));
    r = placeNewNode(req);
    check(r.status == NodePlacementStatus::InvalidRequest,
            "inverted obstacle invalid");

    req = basicRequest();
    req.anchors[0].weight = 0.0;
    r = placeNewNode(req);
    check(r.status == NodePlacementStatus::InvalidRequest,
            "zero anchor weight invalid");
}

void testGraphOverload(void)
{
    Graph graph;
    Node_SP a = graph.addNode(0.0, 0.0, 30.0, 30.0);
    Node_SP blocker = graph.addNode(30.0, 0.0, 20.0, 20.0);
    const size_t countBefore = graph.getNumNodes();
    const Avoid::Point aBefore = a->getCentre();
    const Avoid::Point blockerBefore = blocker->getCentre();

    NodePlacementOptions opts;
    opts.gap = 5.0;
    opts.ignoredNodeIds.push_back(blocker->id());
    NodePlacementResult r = placeNewNode(graph, dimensions(20.0, 20.0),
            std::vector<id_type>{a->id()}, opts);
    check(r.status == NodePlacementStatus::Placed,
            "graph overload placed");
    check(samePoint(r.candidate.centre, 30.0, 0.0),
            "graph overload ignores listed node");
    check(graph.getNumNodes() == countBefore,
            "graph overload does not add nodes");
    check(samePoint(a->getCentre(), aBefore.x, aBefore.y) &&
            samePoint(blocker->getCentre(), blockerBefore.x, blockerBefore.y),
            "graph overload does not move nodes");

    std::vector<id_type> missing;
    missing.push_back(99999u);
    NodePlacementResult bad = placeNewNode(graph, dimensions(20.0, 10.0),
            missing, opts);
    check(bad.status == NodePlacementStatus::InvalidRequest,
            "missing graph anchor is invalid");
    check(!bad.reason.empty(), "missing graph anchor has reason");
}

} // namespace

int main(void)
{
    testSingleAnchorDefault();
    testMultipleAnchorsAndObstacle();
    testWeightedAnchors();
    testScaleExpansion();
    testBoundsFiltering();
    testFreePlacement();
    testCustomCostAndFallback();
    testInvalidRequests();
    testGraphOverload();

    if (problems != 0)
    {
        std::fprintf(stderr, "nodePlacement01: %d problem(s)\n", problems);
        return 1;
    }
    std::printf("nodePlacement01: local node placement tests passed\n");
    return 0;
}
