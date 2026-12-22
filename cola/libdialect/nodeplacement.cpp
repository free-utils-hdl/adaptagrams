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
 * This library is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 *
 * Author(s):   Steve Kieffer   <http://skieffer.info>
*/

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>
#include <sstream>
#include <vector>

#include "libdialect/graphs.h"
#include "libdialect/nodeplacement.h"

using namespace dialect;

namespace {

bool isFinite(double v)
{
    return std::isfinite(v);
}

bool validBox(const NodePlacementBox &b)
{
    return isFinite(b.x) && isFinite(b.X) && isFinite(b.y) && isFinite(b.Y) &&
            (b.x <= b.X) && (b.y <= b.Y);
}

bool validPositiveBox(const NodePlacementBox &b)
{
    return validBox(b) && (b.x < b.X) && (b.y < b.Y);
}

NodePlacementBox boxAt(const Avoid::Point &centre, const dimensions &size)
{
    const double hw = size.first / 2.0;
    const double hh = size.second / 2.0;
    return NodePlacementBox(centre.x - hw, centre.x + hw,
            centre.y - hh, centre.y + hh);
}

bool containedIn(const NodePlacementBox &outer,
        const NodePlacementBox &inner)
{
    return (inner.x >= outer.x) && (inner.X <= outer.X) &&
            (inner.y >= outer.y) && (inner.Y <= outer.Y);
}

bool validDirection(NodePlacementDirection d)
{
    return (d == NodePlacementDirection::East) ||
            (d == NodePlacementDirection::West) ||
            (d == NodePlacementDirection::South) ||
            (d == NodePlacementDirection::North);
}

bool scoreLess(const NodePlacementScore &a, const NodePlacementScore &b)
{
    if (a.overlapCount != b.overlapCount)
    {
        return a.overlapCount < b.overlapCount;
    }
    if (a.overlapArea != b.overlapArea)
    {
        return a.overlapArea < b.overlapArea;
    }
    if (a.customCost != b.customCost)
    {
        return a.customCost < b.customCost;
    }
    return a.anchorDistance < b.anchorDistance;
}

struct BestCandidate {
    bool valid;
    NodePlacementCandidate candidate;
    size_t order;
    BestCandidate(void) : valid(false), order(0) {}
};

bool betterCandidate(const NodePlacementCandidate &candidate, size_t order,
        const BestCandidate &best)
{
    if (!best.valid)
    {
        return true;
    }
    if (scoreLess(candidate.score, best.candidate.score))
    {
        return true;
    }
    if (scoreLess(best.candidate.score, candidate.score))
    {
        return false;
    }
    if (candidate.scale != best.candidate.scale)
    {
        return candidate.scale < best.candidate.scale;
    }
    // The centroid/free candidates and caller-supplied direction order are
    // represented by generation order; earlier generated wins ties.
    return order < best.order;
}

void considerCandidate(const NodePlacementRequest &request,
        const NodePlacementCandidate &candidate, size_t order,
        BestCandidate &best, size_t &evaluated)
{
    const NodePlacementOptions &opts = request.options;
    if (!isFinite(candidate.centre.x) || !isFinite(candidate.centre.y))
    {
        return;
    }
    const NodePlacementBox box = boxAt(candidate.centre, request.nodeSize);
    if (!isFinite(box.x) || !isFinite(box.X) ||
            !isFinite(box.y) || !isFinite(box.Y))
    {
        return;
    }
    ++evaluated;

    if (opts.hasBounds && !containedIn(opts.bounds, box))
    {
        return;
    }

    NodePlacementCandidate scored = candidate;
    scored.score = NodePlacementScore();
    for (size_t i = 0; i < request.obstacles.size(); ++i)
    {
        const NodePlacementBox &other = request.obstacles[i];
        const double overlapX =
                std::min(box.X, other.X) - std::max(box.x, other.x);
        const double overlapY =
                std::min(box.Y, other.Y) - std::max(box.y, other.y);
        if ((overlapX > 0.0) && (overlapY > 0.0))
        {
            ++scored.score.overlapCount;
            scored.score.overlapArea += overlapX * overlapY;
        }
    }

    double distance = 0.0;
    for (size_t i = 0; i < request.anchors.size(); ++i)
    {
        const NodePlacementAnchor &anchor = request.anchors[i];
        const double dx = scored.centre.x - anchor.centre.x;
        const double dy = scored.centre.y - anchor.centre.y;
        distance += anchor.weight * std::sqrt(dx * dx + dy * dy);
    }
    scored.score.anchorDistance = distance;

    if (opts.customCost)
    {
        const double extra = opts.customCost(scored);
        if (!isFinite(extra))
        {
            return;
        }
        scored.score.customCost = extra;
    }

    if (betterCandidate(scored, order, best))
    {
        best.valid = true;
        best.candidate = scored;
        best.order = order;
    }
}

bool validateRequest(const NodePlacementRequest &request, std::string &reason)
{
    const NodePlacementOptions &opts = request.options;
    if (!isFinite(request.nodeSize.first) ||
            !isFinite(request.nodeSize.second) ||
            (request.nodeSize.first <= 0.0) ||
            (request.nodeSize.second <= 0.0))
    {
        reason = "nodeSize must be positive and finite";
        return false;
    }
    if (!isFinite(opts.gap) || (opts.gap < 0.0))
    {
        reason = "gap must be non-negative and finite";
        return false;
    }
    if (opts.maxScale < 1)
    {
        reason = "maxScale must be at least 1";
        return false;
    }
    if (opts.directions.empty())
    {
        reason = "directions must not be empty";
        return false;
    }
    for (size_t i = 0; i < opts.directions.size(); ++i)
    {
        if (!validDirection(opts.directions[i]))
        {
            reason = "directions contains an invalid direction";
            return false;
        }
    }
    if (opts.hasBounds && !validPositiveBox(opts.bounds))
    {
        reason = "bounds must be a valid positive box when hasBounds is true";
        return false;
    }
    for (size_t i = 0; i < request.anchors.size(); ++i)
    {
        const NodePlacementAnchor &anchor = request.anchors[i];
        if (!isFinite(anchor.centre.x) || !isFinite(anchor.centre.y))
        {
            reason = "anchor centre must be finite";
            return false;
        }
        if (!isFinite(anchor.size.first) || !isFinite(anchor.size.second) ||
                (anchor.size.first < 0.0) || (anchor.size.second < 0.0))
        {
            reason = "anchor size must be non-negative and finite";
            return false;
        }
        if (!isFinite(anchor.weight) || (anchor.weight <= 0.0))
        {
            reason = "anchor weight must be positive and finite";
            return false;
        }
    }
    for (size_t i = 0; i < request.obstacles.size(); ++i)
    {
        if (!validBox(request.obstacles[i]))
        {
            reason = "obstacle boxes must be finite with min <= max";
            return false;
        }
    }
    return true;
}

NodePlacementCandidate freeCandidate(const NodePlacementRequest &request)
{
    NodePlacementCandidate candidate;
    candidate.scale = 0;
    candidate.anchorIndex = -1;
    candidate.direction = NodePlacementDirection::East;
    candidate.freePlacement = true;
    if (request.obstacles.empty())
    {
        candidate.centre = Avoid::Point(0.0, 0.0);
        return candidate;
    }

    double right = -std::numeric_limits<double>::infinity();
    double sumY = 0.0;
    for (size_t i = 0; i < request.obstacles.size(); ++i)
    {
        const NodePlacementBox &box = request.obstacles[i];
        right = std::max(right, box.X);
        sumY += box.centre().y;
    }
    const double centreY = sumY / static_cast<double>(request.obstacles.size());
    candidate.centre = Avoid::Point(
            right + request.options.gap + request.nodeSize.first / 2.0,
            centreY);
    return candidate;
}

Avoid::Point anchorOffset(const Avoid::Point &anchorCentre,
        const dimensions &anchorSize, const dimensions &nodeSize, double gap,
        NodePlacementDirection direction, unsigned int scale)
{
    const double dx = (anchorSize.first / 2.0 + nodeSize.first / 2.0 + gap) *
            static_cast<double>(scale);
    const double dy = (anchorSize.second / 2.0 + nodeSize.second / 2.0 + gap) *
            static_cast<double>(scale);
    switch (direction)
    {
        case NodePlacementDirection::East:
            return Avoid::Point(anchorCentre.x + dx, anchorCentre.y);
        case NodePlacementDirection::West:
            return Avoid::Point(anchorCentre.x - dx, anchorCentre.y);
        case NodePlacementDirection::South:
            return Avoid::Point(anchorCentre.x, anchorCentre.y + dy);
        case NodePlacementDirection::North:
            return Avoid::Point(anchorCentre.x, anchorCentre.y - dy);
    }
    return anchorCentre;
}

void centroidData(const NodePlacementRequest &request, Avoid::Point &centre,
        dimensions &size)
{
    double totalWeight = 0.0;
    double cx = 0.0;
    double cy = 0.0;
    double w = 0.0;
    double h = 0.0;
    for (size_t i = 0; i < request.anchors.size(); ++i)
    {
        const NodePlacementAnchor &anchor = request.anchors[i];
        totalWeight += anchor.weight;
        cx += anchor.centre.x * anchor.weight;
        cy += anchor.centre.y * anchor.weight;
        w += anchor.size.first * anchor.weight;
        h += anchor.size.second * anchor.weight;
    }
    centre = Avoid::Point(cx / totalWeight, cy / totalWeight);
    size = dimensions(w / totalWeight, h / totalWeight);
}

} // namespace

NodePlacementBox::NodePlacementBox(void)
    : x(0.0), X(0.0), y(0.0), Y(0.0)
{
}

NodePlacementBox::NodePlacementBox(double x, double X, double y, double Y)
    : x(x), X(X), y(y), Y(Y)
{
}

bool NodePlacementBox::isValid(void) const
{
    return validBox(*this);
}

Avoid::Point NodePlacementBox::centre(void) const
{
    return Avoid::Point((x + X) / 2.0, (y + Y) / 2.0);
}

NodePlacementAnchor::NodePlacementAnchor(void)
    : centre(0.0, 0.0), size(0.0, 0.0), weight(1.0)
{
}

NodePlacementAnchor::NodePlacementAnchor(const Avoid::Point &centre,
        const dimensions &size, double weight)
    : centre(centre), size(size), weight(weight)
{
}

NodePlacementScore::NodePlacementScore(void)
    : overlapCount(0), overlapArea(0.0), customCost(0.0),
      anchorDistance(0.0)
{
}

NodePlacementCandidate::NodePlacementCandidate(void)
    : centre(0.0, 0.0), scale(0), anchorIndex(-1),
      direction(NodePlacementDirection::East), freePlacement(false),
      score()
{
}

NodePlacementOptions::NodePlacementOptions(void)
    : gap(20.0), maxScale(64), directions(), includeCentroid(true),
      stopAtFirstOverlapFree(true), allowFreeFallback(true), hasBounds(false),
      bounds(), ignoredNodeIds(), customCost()
{
    directions.push_back(NodePlacementDirection::East);
    directions.push_back(NodePlacementDirection::West);
    directions.push_back(NodePlacementDirection::South);
    directions.push_back(NodePlacementDirection::North);
}

NodePlacementRequest::NodePlacementRequest(void)
    : nodeSize(0.0, 0.0), anchors(), obstacles(), options()
{
}

NodePlacementResult::NodePlacementResult(void)
    : status(NodePlacementStatus::NoCandidate), usedFallback(false),
      candidate(), evaluated(0), reason()
{
}

NodePlacementResult dialect::placeNewNode(const NodePlacementRequest &request)
{
    NodePlacementResult result;
    if (!validateRequest(request, result.reason))
    {
        result.status = NodePlacementStatus::InvalidRequest;
        return result;
    }

    const NodePlacementOptions &opts = request.options;
    size_t order = 0;
    BestCandidate best;

    if (!request.anchors.empty())
    {
        for (unsigned int scale = 1; scale <= opts.maxScale; ++scale)
        {
            for (size_t i = 0; i < request.anchors.size(); ++i)
            {
                const NodePlacementAnchor &anchor = request.anchors[i];
                for (size_t d = 0; d < opts.directions.size(); ++d)
                {
                    NodePlacementCandidate candidate;
                    candidate.centre = anchorOffset(anchor.centre,
                            anchor.size, request.nodeSize, opts.gap,
                            opts.directions[d], scale);
                    candidate.scale = scale;
                    candidate.anchorIndex = static_cast<int>(i);
                    candidate.direction = opts.directions[d];
                    candidate.freePlacement = false;
                    considerCandidate(request, candidate, order, best,
                            result.evaluated);
                    ++order;
                }
            }

            if (opts.includeCentroid && (request.anchors.size() > 1))
            {
                Avoid::Point centre;
                dimensions size;
                centroidData(request, centre, size);
                for (size_t d = 0; d < opts.directions.size(); ++d)
                {
                    NodePlacementCandidate candidate;
                    candidate.centre = anchorOffset(centre, size,
                            request.nodeSize, opts.gap, opts.directions[d],
                            scale);
                    candidate.scale = scale;
                    candidate.anchorIndex = -1;
                    candidate.direction = opts.directions[d];
                    candidate.freePlacement = false;
                    considerCandidate(request, candidate, order, best,
                            result.evaluated);
                    ++order;
                }
            }

            if (opts.stopAtFirstOverlapFree && best.valid &&
                    (best.candidate.score.overlapCount == 0))
            {
                break;
            }
        }
    }

    if (best.valid)
    {
        result.status = NodePlacementStatus::Placed;
        result.candidate = best.candidate;
        result.reason.clear();
        return result;
    }

    if (request.anchors.empty() || opts.allowFreeFallback)
    {
        NodePlacementCandidate candidate = freeCandidate(request);
        const size_t fallbackOrder = order++;
        considerCandidate(request, candidate, fallbackOrder, best,
                result.evaluated);
        if (best.valid)
        {
            result.status = NodePlacementStatus::Placed;
            result.usedFallback = !request.anchors.empty();
            result.candidate = best.candidate;
            result.reason.clear();
            return result;
        }
    }

    result.status = NodePlacementStatus::NoCandidate;
    if (request.anchors.empty())
    {
        result.reason = "free placement has no valid position";
    }
    else
    {
        result.reason = "no candidate position satisfied the constraints";
    }
    return result;
}

NodePlacementResult dialect::placeNewNode(const Graph &graph,
        const dimensions &nodeSize, const std::vector<id_type> &anchorIds,
        const NodePlacementOptions &options)
{
    NodePlacementRequest request;
    request.nodeSize = nodeSize;
    request.options = options;

    const NodesById &nodes = graph.getNodeLookup();
    for (size_t i = 0; i < anchorIds.size(); ++i)
    {
        NodesById::const_iterator it = nodes.find(anchorIds[i]);
        if (it == nodes.end())
        {
            NodePlacementResult result;
            result.status = NodePlacementStatus::InvalidRequest;
            std::ostringstream msg;
            msg << "anchor node id " << anchorIds[i] << " was not found";
            result.reason = msg.str();
            return result;
        }
        const Node_SP &node = it->second;
        request.anchors.push_back(NodePlacementAnchor(node->getCentre(),
                node->getDimensions(), 1.0));
    }

    std::set<id_type> ignored(options.ignoredNodeIds.begin(),
            options.ignoredNodeIds.end());
    for (NodesById::const_iterator it = nodes.begin(); it != nodes.end(); ++it)
    {
        if (ignored.count(it->first) != 0)
        {
            continue;
        }
        const BoundingBox box = it->second->getBoundingBox();
        request.obstacles.push_back(NodePlacementBox(
                box.x, box.X, box.y, box.Y));
    }

    return placeNewNode(request);
}
