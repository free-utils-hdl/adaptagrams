/*
 * vim: ts=4 sw=4 et tw=0 wm=0
 *
 * libavoid - Fast, Incremental, Object-avoiding Line Router
 *
 * Copyright (C) 2004-2014  Monash University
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
 * Author(s):  Michael Wybrow
*/

// Modified by Giulio Cocconi, for use in the SILICON Project, 2026

#include <algorithm>
#include <cfloat>
#include <clocale>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <map>
#include <set>
#include <vector>

#include "libavoid/shape.h"
#include "libavoid/router.h"
#include "libavoid/visibility.h"
#include "libavoid/connector.h"
#include "libavoid/junction.h"
#include "libavoid/viscluster.h"
#include "libavoid/connend.h"
#include "libavoid/debug.h"
#include "libavoid/orthogonal.h"
#include "libavoid/assertions.h"
#include "libavoid/connectionpin.h"


namespace Avoid {


// Bounding-box treap over the active obstacles, used by generateContains()
// to find the obstacles whose routing polygon can contain a point.  Rebuilt
// when the set or geometry of active obstacles changes (Aksem #84).
class ContainsShapeBoxIndex
{
    public:
        ContainsShapeBoxIndex() : _root(nullptr) {}
        ~ContainsShapeBoxIndex() { clear(); }

        void rebuild(const ObstacleList& obstacles)
        {
            clear();
            for (ObstacleList::const_iterator it = obstacles.begin();
                    it != obstacles.end(); ++it)
            {
                Obstacle *obstacle = *it;
                insert(_root, obstacle, obstacle->routingBox());
            }
        }

        void query(const Point& point, std::vector<Obstacle *>& result) const
        {
            query(_root, point, result);
        }

    private:
        struct Node
        {
            Node(Obstacle *obs, const Box& b, uint64_t prio)
                : obstacle(obs),
                  box(b),
                  priority(prio),
                  left(nullptr),
                  right(nullptr),
                  maxX(b.max.x),
                  minX(b.min.x)
            {
            }

            Obstacle *obstacle;
            Box box;
            uint64_t priority;
            Node *left;
            Node *right;
            double maxX;
            double minX;
        };

        static uint64_t hashPriority(const Obstacle *obstacle)
        {
            uint64_t x = (uint64_t)(uintptr_t)obstacle;
            x += 0x9e3779b97f4a7c15ULL;
            x = (x ^ (x >> 30)) * 0xbf58476d1ce4e5b9ULL;
            x = (x ^ (x >> 27)) * 0x94d049bb133111ebULL;
            return x ^ (x >> 31);
        }

        static bool lessKey(const Box& box, const Obstacle *obstacle,
                const Box& otherBox, const Obstacle *otherObstacle)
        {
            if (box.min.x != otherBox.min.x)
            {
                return box.min.x < otherBox.min.x;
            }
            return std::less<const Obstacle *>()(obstacle, otherObstacle);
        }

        void pull(Node *node)
        {
            node->maxX = node->box.max.x;
            node->minX = node->box.min.x;
            if (node->left)
            {
                node->maxX = std::max(node->maxX, node->left->maxX);
                node->minX = std::min(node->minX, node->left->minX);
            }
            if (node->right)
            {
                node->maxX = std::max(node->maxX, node->right->maxX);
                node->minX = std::min(node->minX, node->right->minX);
            }
        }

        void split(Node *node, Obstacle *obstacle, const Box& box,
                Node *&left, Node *&right)
        {
            if (!node)
            {
                left = right = nullptr;
                return;
            }
            if (lessKey(node->box, node->obstacle, box, obstacle))
            {
                split(node->right, obstacle, box, node->right, right);
                left = node;
                pull(left);
            }
            else
            {
                split(node->left, obstacle, box, left, node->left);
                right = node;
                pull(right);
            }
        }

        void insert(Node *&node, Obstacle *obstacle, const Box& box)
        {
            const uint64_t priority = hashPriority(obstacle);
            if (!node)
            {
                node = new Node(obstacle, box, priority);
                return;
            }
            if (priority > node->priority)
            {
                Node *left = nullptr;
                Node *right = nullptr;
                split(node, obstacle, box, left, right);
                node = new Node(obstacle, box, priority);
                node->left = left;
                node->right = right;
                pull(node);
                return;
            }
            if (lessKey(box, obstacle, node->box, node->obstacle))
            {
                insert(node->left, obstacle, box);
            }
            else
            {
                insert(node->right, obstacle, box);
            }
            pull(node);
        }

        void query(Node *node, const Point& point,
                std::vector<Obstacle *>& result) const
        {
            if (!node || (node->maxX < point.x) || (node->minX > point.x))
            {
                return;
            }
            if ((node->box.min.x <= point.x) &&
                    (point.x <= node->box.max.x) &&
                    (node->box.min.y <= point.y) &&
                    (point.y <= node->box.max.y))
            {
                result.push_back(node->obstacle);
            }
            query(node->left, point, result);
            query(node->right, point, result);
        }

        void clear(Node *node)
        {
            if (!node)
            {
                return;
            }
            clear(node->left);
            clear(node->right);
            delete node;
        }

        void clear()
        {
            clear(_root);
            _root = nullptr;
        }

        Node *_root;
};


Router::Router(const unsigned int flags)
    : visOrthogGraph(),
      PartialTime(false),
      SimpleRouting(false),
      ClusteredRouting(true),
      // Poly-line algorithm options:
      IgnoreRegions(true),
      UseLeesAlgorithm(true),
      InvisibilityGrph(true),
      // General algorithm options:
      SelectiveReroute(true),
      PartialFeedback(false),
      RubberBandRouting(false),
      // Instrumentation:
      st_checked_edges(0),
      m_largest_assigned_id(0),
      m_consolidate_actions(true),
      m_currently_calling_destructors(false),
      m_processing_transaction(false),
      m_transaction_defer_depth(0),
      m_topology_addon(new TopologyAddonInterface()),
      // Mode options:
      m_allows_polyline_routing(false),
      m_allows_orthogonal_routing(false),
      m_static_orthogonal_graph_invalidated(true),
      m_in_crossing_rerouting_stage(false),
      m_settings_changes(false),
      m_debug_handler(nullptr)
{
    // At least one of the Routing modes must be set.
    COLA_ASSERT(flags & (PolyLineRouting | OrthogonalRouting));

    if (flags & PolyLineRouting)
    {
        m_allows_polyline_routing = true;
    }
    if (flags & OrthogonalRouting)
    {
        m_allows_orthogonal_routing = true;
    }
    vertices.setConnPositionIndexEnabled(m_allows_polyline_routing);

    for (size_t p = 0; p < lastRoutingParameterMarker; ++p)
    {
        m_routing_parameters[p] = 0.0;
    }
    m_routing_parameters[segmentPenalty] = 10;
    m_routing_parameters[clusterCrossingPenalty] = 4000;
    m_routing_parameters[idealNudgingDistance] = 4.0;
    m_routing_parameters[pinChoiceConnectorLimit] = 16.0;

    m_routing_options[nudgeOrthogonalSegmentsConnectedToShapes] = false;
    m_routing_options[improveHyperedgeRoutesMovingJunctions] = true;
    m_routing_options[penaliseOrthogonalSharedPathsAtConnEnds] = false;
    m_routing_options[nudgeOrthogonalTouchingColinearSegments] = false;
    m_routing_options[performUnifyingNudgingPreprocessingStep] = true;
    m_routing_options[improveHyperedgeRoutesMovingAddingAndDeletingJunctions] =
            false;
    m_routing_options[nudgeSharedPathsWithCommonEndPoint] = true;
    m_routing_options[choosePinsByCrossingCount] = false;

    m_routing_options[useWeightedAStar] = false;

    m_hyperedge_improver.setRouter(this);
    m_hyperedge_rerouter.setRouter(this);
}


Router::~Router()
{
    m_currently_calling_destructors = true;

    // Clean up objects from pending actions that were never processed
    // (i.e., processTransaction() was never called after adding them).
    // These objects were never made active and would not be reached by
    // the normal cleanup loops below.
    // We collect them first and clear the action list before deleting,
    // since destructors may call removeObjectFromQueuedActions.
    std::list<Obstacle *> pendingObstacles;
    std::list<ConnRef *> pendingConns;
    for (ActionInfoList::iterator it = actionList.begin();
            it != actionList.end(); ++it)
    {
        if (it->type == ShapeAdd || it->type == JunctionAdd)
        {
            pendingObstacles.push_back(it->obstacle());
        }
        else if (it->type == ConnChange)
        {
            ConnRef *connector = it->conn();
            if (!connector->m_active)
            {
                pendingConns.push_back(connector);
            }
        }
        else if (it->type == ConnRemove)
        {
            // Deleted connectors not yet freed by a transaction.
            pendingConns.push_back(it->conn());
        }
    }
    actionList.clear();
    for (std::list<ConnRef *>::iterator it = pendingConns.begin();
            it != pendingConns.end(); ++it)
    {
        delete *it;
    }
    for (std::list<Obstacle *>::iterator it = pendingObstacles.begin();
            it != pendingObstacles.end(); ++it)
    {
        delete *it;
    }

    // Delete remaining connectors.
    ConnRefList::iterator conn = connRefs.begin();
    while (conn != connRefs.end())
    {
        db_printf("Deleting connector %u in ~Router()\n", (*conn)->id());
        delete *conn;
        conn = connRefs.begin();
    }

    // Delete remaining clusters.
    while (!clusterRefs.empty())
    {
        ClusterRef *cluster = clusterRefs.front();
        cluster->makeInactive();
        delete cluster;
    }

    // Remove remaining obstacles (shapes and junctions).
    ObstacleList::iterator obstacle =  m_obstacles.begin();
    while (obstacle != m_obstacles.end())
    {
        Obstacle *obstaclePtr = *obstacle;
        ShapeRef *shape = dynamic_cast<ShapeRef *> (obstaclePtr);
        db_printf("Deleting %s %u in ~Router()\n", 
                (shape) ? "shape" : "junction", obstaclePtr->id());
        if (obstaclePtr->isActive())
        {
            obstaclePtr->removeFromGraph();
            obstaclePtr->makeInactive();
        }
        delete obstaclePtr;
        obstacle = m_obstacles.begin();
    }
    m_currently_calling_destructors = false;

    // Cleanup orphaned orthogonal graph vertices.
    destroyOrthogonalVisGraph();

    COLA_ASSERT(m_obstacles.size() == 0);
    COLA_ASSERT(connRefs.size() == 0);
    COLA_ASSERT(visGraph.size() == 0);

    delete m_containsShapeBoxIndex;
    m_containsShapeBoxIndex = nullptr;
    delete m_topology_addon;
}

void Router::setDebugHandler(DebugHandler *handler)
{
    m_debug_handler = handler;
}

DebugHandler *Router::debugHandler(void) const
{
    return m_debug_handler;
}

ShapeRef *Router::shapeContainingPoint(const Point& point)
{
    // Count points on the border as being inside.
    bool countBorder = true;

    // Compute enclosing shapes.
    ObstacleList::const_iterator finish = m_obstacles.end();
    for (ObstacleList::const_iterator i = m_obstacles.begin(); i != finish; ++i)
    {
        ShapeRef *shape = dynamic_cast<ShapeRef *>(*i);
        if (shape && inPoly(shape->routingPolygon(), point, countBorder))
        {
            return shape;
        }
    }
    return nullptr;
}

void Router::modifyConnector(ConnRef *conn, const unsigned int type,
        const ConnEnd& connEnd, bool connPinMoveUpdate)
{
    ActionInfo modInfo(ConnChange, conn);
    
    ActionInfoList::iterator found = 
            find(actionList.begin(), actionList.end(), modInfo);
    if (found == actionList.end())
    {
        // Matching action not found, so add.
        modInfo.conns.push_back(std::make_pair(type, connEnd));
        actionList.push_back(modInfo);
    }
    else
    {
        // Update the found action as necessary.
        found->addConnEndUpdate(type, connEnd, connPinMoveUpdate);
    }

    processTransactionIfImmediate();
}


void Router::modifyConnector(ConnRef *conn)
{
    ActionInfo modInfo(ConnChange, conn);
    
    ActionInfoList::iterator found = 
            find(actionList.begin(), actionList.end(), modInfo);
    if (found == actionList.end())
    {
        actionList.push_back(modInfo);
    }

    processTransactionIfImmediate();
}


void Router::modifyConnectionPin(ShapeConnectionPin *pin)
{
    ActionInfo modInfo(ConnectionPinChange, pin);
    
    ActionInfoList::iterator found = 
            find(actionList.begin(), actionList.end(), modInfo);
    if (found == actionList.end())
    {
        actionList.push_back(modInfo);
    }

    processTransactionIfImmediate();
}


void Router::removeObjectFromQueuedActions(const void *object)
{
    for (ActionInfoList::iterator curr = actionList.begin();
            curr != actionList.end(); )
    {
        if (curr->objPtr == object)
        {
            curr = actionList.erase(curr);
        }
        else
        {
            ++curr;
        }
    }
}


void Router::addShape(ShapeRef *shape)
{
    // There shouldn't be remove events or move events for the same shape
    // already in the action list.
    // XXX: Possibly we could handle this by ordering them intelligently.
    COLA_ASSERT(find(actionList.begin(), actionList.end(), 
                ActionInfo(ShapeRemove, shape)) == actionList.end());
    COLA_ASSERT(find(actionList.begin(), actionList.end(), 
                ActionInfo(ShapeMove, shape)) == actionList.end());

    ActionInfo addInfo(ShapeAdd, shape);
    
    ActionInfoList::iterator found = 
            find(actionList.begin(), actionList.end(), addInfo);
    if (found == actionList.end())
    {
        actionList.push_back(addInfo);
    }

    processTransactionIfImmediate();
}


void Router::deleteShape(ShapeRef *shape)
{
    // The router frees the shape in the next processTransaction(), before
    // hyperedge rerouting would read it.
    m_hyperedge_rerouter.objectDeleted(shape);

    // There shouldn't be add events events for the same shape already 
    // in the action list.
    // XXX: Possibly we could handle this by ordering them intelligently.
    COLA_ASSERT(find(actionList.begin(), actionList.end(), 
                ActionInfo(ShapeAdd, shape)) == actionList.end());

    // Delete any ShapeMove entries for this shape in the action list.
    ActionInfoList::iterator found = find(actionList.begin(), 
            actionList.end(), ActionInfo(ShapeMove, shape));
    if (found != actionList.end())
    {
        actionList.erase(found);
    }

    // Add the ShapeRemove entry.
    ActionInfo remInfo(ShapeRemove, shape);
    found = find(actionList.begin(), actionList.end(), remInfo);
    if (found == actionList.end())
    {
        actionList.push_back(remInfo);
    }

    processTransactionIfImmediate();
}


void Router::deleteConnector(ConnRef *connector)
{
    ActionInfo remInfo(ConnRemove, connector);
    if (find(actionList.begin(), actionList.end(), remInfo) !=
            actionList.end())
    {
        // Already deleted and waiting to be freed.
        return;
    }

    std::pair<ConnEnd, ConnEnd> connector_connends =  connector->endpointConnEnds();
    unsigned int deleted_connector_src_shape_id = ~0u;
    if (connector_connends.first.shape()) {
        deleted_connector_src_shape_id = connector_connends.first.shape()->id();
    }

    unsigned int deleted_connector_dst_shape_id = ~0u;
    if (connector_connends.second.shape()) {
        deleted_connector_dst_shape_id = connector_connends.second.shape()->id();
    }

    // Remove the connector from the scene now, but free it only at the start
    // of the next transaction, so that the lists of objects deleted by
    // hyperedge improvement and rerouting stay valid until then.
    connector->detachFromRouter();
    actionList.push_back(remInfo);

    // deleting connector can have impact on all existing edges, that are
    // near the deleted one. To avoid recalculating all edges, mark only those as changed,
    // that are either from the same shape or to the same, they can have the most noticeable problems
    // after deleting of connector.
    ConnRefList::const_iterator fin = connRefs.end();
    for (ConnRefList::const_iterator i = connRefs.begin(); i != fin; ++i)
    {
        std::pair<ConnEnd, ConnEnd> i_connends = (*i)->endpointConnEnds();
        if (i_connends.first.shape()
            && (i_connends.first.shape()->id() == deleted_connector_src_shape_id || i_connends.first.shape()->id() == deleted_connector_dst_shape_id)) {
            modifyConnector((*i));
        }

        if (i_connends.second.shape()
            && (i_connends.second.shape()->id() == deleted_connector_src_shape_id || i_connends.second.shape()->id() == deleted_connector_dst_shape_id)) {
            modifyConnector((*i));
        }
    }
    processTransactionIfImmediate();
}

void Router::moveShape(ShapeRef *shape, const double xDiff, const double yDiff)
{
    ActionInfo moveInfo(ShapeMove, shape, Polygon(), false);
    ActionInfoList::iterator found =
            find(actionList.begin(), actionList.end(), moveInfo);

    Polygon newPoly;
    if (found != actionList.end())
    {
        // The shape already has a queued move, so use that shape position.
        newPoly = found->newPoly;
    }
    else
    {
        // Just use the existing position.
        newPoly = shape->polygon();
    }
    newPoly.translate(xDiff, yDiff);

    moveShape(shape, newPoly);
}


void Router::markAllObstaclesAsMoved(void)
{
    for (ObstacleList::iterator obstacleIt = m_obstacles.begin();
            obstacleIt != m_obstacles.end(); ++obstacleIt)
    {
        ShapeRef *shape = dynamic_cast<ShapeRef *> (*obstacleIt);
        JunctionRef *junction = dynamic_cast<JunctionRef *> (*obstacleIt);
        if (shape)
        {
            moveShape(shape, 0, 0);
        }
        else if (junction)
        {
            moveJunction(junction, 0, 0);
        }
    }
}

void Router::moveShape(ShapeRef *shape, const Polygon& newPoly, 
        const bool first_move)
{
    // There shouldn't be remove events or add events for the same shape
    // already in the action list.
    // XXX: Possibly we could handle this by ordering them intelligently.
    COLA_ASSERT(find(actionList.begin(), actionList.end(), 
                ActionInfo(ShapeRemove, shape)) == actionList.end());
    
    ActionInfoList::iterator found = find(actionList.begin(), 
            actionList.end(), ActionInfo(ShapeAdd, shape));
    if (found != actionList.end())
    {
        // The Add is enough, no need for the Move action too.
        // The shape will be added with it's existing polygon,
        // so set this to be the newPoly passed for the move.
        found->shape()->setNewPoly(newPoly);
        return;
    }

    ActionInfo moveInfo(ShapeMove, shape, newPoly, first_move);
    // Sanely cope with the case where the user requests moving the same
    // shape multiple times before rerouting connectors.
    found = find(actionList.begin(), actionList.end(), moveInfo);

    if (found != actionList.end())
    {
        // Just update the ActionInfo with the second polygon, but
        // leave the firstMove setting alone.
        found->newPoly = newPoly;
    }
    else 
    {
        actionList.push_back(moveInfo);
    }

    processTransactionIfImmediate();
}


void Router::setStaticGraphInvalidated(const bool invalidated)
{
    m_static_orthogonal_graph_invalidated = invalidated;
}


void Router::destroyOrthogonalVisGraph(void)
{
    // Remove orthogonal visibility graph edges.
    visOrthogGraph.clear();

    // Remove the now orphaned vertices.
    VertInf *curr = vertices.shapesBegin();
    while (curr)
    {
        if (curr->orphaned() && (curr->id == dummyOrthogID))
        {
            VertInf *following = vertices.removeVertex(curr);
            delete curr;
            curr = following;
            continue;
        }
        curr = curr->lstNext;
    }
}


void Router::regenerateStaticBuiltGraph(void)
{
    // Here we do talks involved in updating the static-built visibility 
    // graph (if necessary) before we do any routing.
    if (m_static_orthogonal_graph_invalidated)
    {
        if (m_allows_orthogonal_routing)
        {
            destroyOrthogonalVisGraph();

            TIMER_START(this, tmOrthogGraph);
            // Regenerate a new visibility graph.  Old junctions of hyperedges
            // being rerouted this transaction must not add lines to it
            // (Aksem #48).
            m_hyperedge_rerouter.hideReroutedJunctionVisibility();
            generateStaticOrthogonalVisGraph(this);
            m_hyperedge_rerouter.restoreReroutedJunctionVisibility();

            TIMER_STOP(this);
        }
        m_static_orthogonal_graph_invalidated = false;
    }
}


bool Router::transactionUse(void) const
{
    return m_consolidate_actions;
}


void Router::setTransactionUse(const bool transactions)
{
    m_consolidate_actions = transactions;
}


// Processes the action list.
void Router::processActions(void)
{
    bool notPartialTime = !(PartialFeedback && PartialTime);
    bool seenShapeMovesOrDeletes = false;

    m_transaction_start_time = clock();
    m_abort_transaction = false;

    std::list<unsigned int> deletedObstacles;
    actionList.sort();
    ActionInfoList::iterator curr;
    ActionInfoList::iterator finish = actionList.end();
    for (curr = actionList.begin(); curr != finish; ++curr)
    {
        ActionInfo& actInf = *curr;
        if (!((actInf.type == ShapeRemove) || (actInf.type == ShapeMove) ||
              (actInf.type == JunctionRemove) || (actInf.type == JunctionMove)))
        {
            // Not a move or remove action, so don't do anything.
            continue;
        }
        seenShapeMovesOrDeletes = true;

        Obstacle *obstacle = actInf.obstacle();
        ShapeRef *shape = actInf.shape();
        JunctionRef *junction = actInf.junction();
        bool isMove = (actInf.type == ShapeMove) ||
                (actInf.type == JunctionMove);;
        bool first_move = actInf.firstMove;

        unsigned int pid = obstacle->id();

        // o  Remove entries related to this shape's vertices
        obstacle->removeFromGraph();

        if (SelectiveReroute && (!isMove || notPartialTime || first_move))
        {
            markPolylineConnectorsNeedingReroutingForDeletedObstacle(obstacle);
        }

        adjustContainsWithDel(pid);

        if (isMove)
        {
            if (shape)
            {
                shape->moveAttachedConns(actInf.newPoly);
            }
            else if (junction)
            {
                junction->moveAttachedConns(actInf.newPosition);
            }
        }

        // Ignore this shape for visibility.
        // XXX: We don't really need to do this if we're not using Partial
        //      Feedback.  Without this the blocked edges still route
        //      around the shape until it leaves the connector.
        obstacle->makeInactive();

        if (!isMove)
        {
            // Free deleted obstacle.  Clusters that refer to points of its
            // polygon drop those points while it is still alive (Aksem #134).
            for (ClusterRefList::iterator cl = clusterRefs.begin();
                    cl != clusterRefs.end(); ++cl)
            {
                (*cl)->dropPointsOf(obstacle);
            }
            m_currently_calling_destructors = true;
            deletedObstacles.push_back(obstacle->id());
            delete obstacle;
            m_currently_calling_destructors = false;
        }
    }

    if (seenShapeMovesOrDeletes && m_allows_polyline_routing)
    {
        if (InvisibilityGrph)
        {
            // Check edges for obstacles that were moved or removed.
            for (curr = actionList.begin(); curr != finish; ++curr)
            {
                ActionInfo& actInf = *curr;
                if ((actInf.type == ShapeMove) || (actInf.type == JunctionMove))
                {
                    // o  Check all edges that were blocked by moved obstacle.
                    checkAllBlockedEdges(actInf.obstacle()->id());
                }
            }

            for (std::list<unsigned int>::iterator it = deletedObstacles.begin();
                     it != deletedObstacles.end(); ++it)
            {
                // o  Check all edges that were blocked by deleted obstacle.
                checkAllBlockedEdges(*it);
            }
        }
        else
        {
            // check all edges not in graph
            checkAllMissingEdges();
        }
    }

    for (curr = actionList.begin(); curr != finish; ++curr)
    {
        ActionInfo& actInf = *curr;
        if (!((actInf.type == ShapeAdd) || (actInf.type == ShapeMove) ||
              (actInf.type == JunctionAdd) || (actInf.type == JunctionMove)))
        {
            // Not a move or add action, so don't do anything.
            continue;
        }

        Obstacle *obstacle = actInf.obstacle();
        ShapeRef *shape = actInf.shape();
        JunctionRef *junction = actInf.junction();
        Polygon& newPoly = actInf.newPoly;
        bool isMove = (actInf.type == ShapeMove) ||
                (actInf.type == JunctionMove);

        unsigned int pid = obstacle->id();

        // Restore this shape for visibility.
        obstacle->makeActive();

        if (isMove)
        {
            const size_t oldPolySize = obstacle->polygon().size();
            if (shape)
            {
                shape->setNewPoly(newPoly);
            }
            else
            {
                junction->setPosition(actInf.newPosition);
            }
            const bool topologyChanged =
                    (oldPolySize != obstacle->polygon().size());
            for (ClusterRefList::iterator cl = clusterRefs.begin();
                    cl != clusterRefs.end(); ++cl)
            {
                (*cl)->obstacleGeometryChanged(obstacle, topologyChanged);
            }
        }
        const Polygon& shapePoly = obstacle->routingPolygon();

        adjustContainsWithAdd(shapePoly, pid);

        if (m_allows_polyline_routing)
        {
            // o  Check all visibility edges to see if this one shape
            //    blocks them.
            if (!isMove || notPartialTime)
            {
                newBlockingShape(shapePoly, pid);
            }

            // o  Calculate visibility for the new vertices.
            if (UseLeesAlgorithm)
            {
                obstacle->computeVisibilitySweep();
            }
            else
            {
                obstacle->computeVisibilityNaive();
            }
        }
    }

    // Update connector endpoints.
    for (curr = actionList.begin(); curr != finish; ++curr)
    {
        ActionInfo& actInf = *curr;
        if (actInf.type != ConnChange)
        {
            continue;
        }
        for (ConnUpdateList::iterator conn = actInf.conns.begin();
                conn != actInf.conns.end(); ++conn)
        {
            actInf.conn()->updateEndPoint(conn->first, conn->second);
        }
    }

    // Polyline pin visibility depends on the connector endpoint vertices, so
    // it has to be refreshed after the connector endpoints above have moved
    // (for example, a connector end that is re-routed from a shape pin now
    // starts at the shape centre again, see issue #89/#101).
    if (m_allows_polyline_routing)
    {
        for (curr = actionList.begin(); curr != finish; ++curr)
        {
            ActionInfo& actInf = *curr;
            if ((actInf.type == ShapeAdd) || (actInf.type == ShapeMove) ||
                    (actInf.type == JunctionAdd) ||
                    (actInf.type == JunctionMove))
            {
                actInf.obstacle()->updatePinPolyLineVisibility();
            }
        }
    }
    // Clear the actionList.
    actionList.clear();
}

void Router::beginTransactionDeferral(void)
{
    ++m_transaction_defer_depth;
}


void Router::endTransactionDeferral(void)
{
    COLA_ASSERT(m_transaction_defer_depth > 0);
    --m_transaction_defer_depth;
    if (m_transaction_defer_depth == 0)
    {
        processTransactionIfImmediate();
    }
}


void Router::processTransactionIfImmediate(void)
{
    if (!m_consolidate_actions && !m_processing_transaction &&
            !m_currently_calling_destructors &&
            (m_transaction_defer_depth == 0))
    {
        processTransaction();
    }
}


bool Router::processTransaction(void)
{
    // A change made while a transaction is running (by a callback or by the
    // router itself, such as hyperedge improvement) must not start a nested
    // transaction.  It is queued and, with transactions off, processed after
    // the running transaction finishes (Aksem #87).
    if (m_processing_transaction)
    {
        return false;
    }

    m_processing_transaction = true;
    bool processedAny = false;
    bool pending = false;
    do
    {
        const bool processed = processTransactionOnce();
        processedAny = processedAny || processed;
        pending = !actionList.empty() ||
                (m_hyperedge_rerouter.count() > 0) || m_settings_changes;
    } while (!m_consolidate_actions && !m_abort_transaction &&
             !SimpleRouting && pending);
    m_processing_transaction = false;
    return processedAny;
}


bool Router::processTransactionOnce(void)
{
    // Free the connectors deleted since the last transaction.  They were
    // removed from the scene when they were deleted.
    ConnRefList deletedConns;
    for (ActionInfoList::iterator curr = actionList.begin();
            curr != actionList.end(); )
    {
        if (curr->type == ConnRemove)
        {
            deletedConns.push_back(curr->conn());
            curr = actionList.erase(curr);
        }
        else
        {
            ++curr;
        }
    }
    m_currently_calling_destructors = true;
    for (ConnRefList::iterator curr = deletedConns.begin();
            curr != deletedConns.end(); ++curr)
    {
        delete *curr;
    }
    m_currently_calling_destructors = false;

    // The lists of objects created and deleted by hyperedge improvement
    // and rerouting describe the last transaction only.
    m_hyperedge_improver.clear();
    m_hyperedge_rerouter.clearNewAndDeletedObjectLists();

    // If SimpleRouting, then don't update here.
    if ((actionList.empty() && (m_hyperedge_rerouter.count() == 0) &&
         (m_settings_changes == false)) || SimpleRouting)
    {
        return false;
    }
    m_settings_changes = false;

    processActions();

    m_static_orthogonal_graph_invalidated = true;
    rerouteAndCallbackConnectors();

    return true;
}


void Router::addJunction(JunctionRef *junction)
{
    // There shouldn't be remove events or move events for the same junction
    // already in the action list.
    // XXX: Possibly we could handle this by ordering them intelligently.
    COLA_ASSERT(find(actionList.begin(), actionList.end(), 
                ActionInfo(JunctionRemove, junction)) == actionList.end());
    COLA_ASSERT(find(actionList.begin(), actionList.end(), 
                ActionInfo(JunctionMove, junction)) == actionList.end());

    ActionInfo addInfo(JunctionAdd, junction);
    
    ActionInfoList::iterator found = 
            find(actionList.begin(), actionList.end(), addInfo);
    if (found == actionList.end())
    {
        actionList.push_back(addInfo);
    }

    processTransactionIfImmediate();
}


void Router::deleteJunction(JunctionRef *junction)
{
    // As in deleteShape().
    m_hyperedge_rerouter.objectDeleted(junction);

    // There shouldn't be add events events for the same junction already 
    // in the action list.
    // XXX: Possibly we could handle this by ordering them intelligently.
    COLA_ASSERT(find(actionList.begin(), actionList.end(), 
                ActionInfo(JunctionAdd, junction)) == actionList.end());

    // Delete any ShapeMove entries for this shape in the action list.
    ActionInfoList::iterator found = find(actionList.begin(), 
            actionList.end(), ActionInfo(JunctionMove, junction));
    if (found != actionList.end())
    {
        actionList.erase(found);
    }

    // Add the ShapeRemove entry.
    ActionInfo remInfo(JunctionRemove, junction);
    found = find(actionList.begin(), actionList.end(), remInfo);
    if (found == actionList.end())
    {
        actionList.push_back(remInfo);
    }

    processTransactionIfImmediate();
}


void Router::moveJunction(JunctionRef *junction, const double xDiff, 
        const double yDiff)
{
    ActionInfo moveInfo(JunctionMove, junction, Point());
    ActionInfoList::iterator found =
            find(actionList.begin(), actionList.end(), moveInfo);

    Point newPosition;
    if (found != actionList.end())
    {
        // The junction already has a queued move, so use that position.
        newPosition = found->newPosition;
    }
    else
    {
        // Just use the existing position.
        newPosition = junction->position();
    }
    newPosition.x += xDiff;
    newPosition.y += yDiff;

    moveJunction(junction, newPosition);
}


void Router::moveJunction(JunctionRef *junction, const Point& newPosition)
{
    // There shouldn't be remove events or add events for the same junction
    // already in the action list.
    // XXX: Possibly we could handle this by ordering them intelligently.
    COLA_ASSERT(find(actionList.begin(), actionList.end(), 
                ActionInfo(JunctionRemove, junction)) == actionList.end());
    
    ActionInfoList::iterator found = find(actionList.begin(), 
            actionList.end(), ActionInfo(JunctionAdd, junction));
    if (found != actionList.end())
    {
        // The Add is enough, no need for the Move action too.
        // The junction will be added with the new position.
        found->junction()->setPosition(newPosition);
        return;
    }

    ActionInfo moveInfo(JunctionMove, junction, newPosition);
    // Sanely cope with the case where the user requests moving the same
    // shape multiple times before rerouting connectors.
    found = find(actionList.begin(), actionList.end(), moveInfo);

    if (found != actionList.end())
    {
        // Just update the ActionInfo with the second position.
        found->newPosition = newPosition;
    }
    else 
    {
        actionList.push_back(moveInfo);
    }

    processTransactionIfImmediate();
}

void Router::addCluster(ClusterRef *cluster)
{
    cluster->makeActive();

    unsigned int pid = cluster->id();
    const ReferencingPolygon& poly = cluster->polygon();
    const bool hasGeometry = !poly.empty();

    if (hasGeometry)
    {
        adjustClustersWithAdd(poly, pid);
        markAllConnectorsForRerouting();
    }
}


void Router::deleteCluster(ClusterRef *cluster)
{
    const bool hadGeometry = !cluster->polygon().empty();
    cluster->makeInactive();

    unsigned int pid = cluster->id();

    adjustClustersWithDel(pid);
    if (hadGeometry)
    {
        markAllConnectorsForRerouting();
    }

    m_currently_calling_destructors = true;
    delete cluster;
    m_currently_calling_destructors = false;
}


unsigned int Router::newObjectId(void) const
{
    return m_largest_assigned_id + 1;
}


unsigned int Router::assignId(const unsigned int suggestedId)
{
    // If the suggestedId is zero, then we assign the object the next
    // smallest unassigned ID, otherwise we trust the ID given is unique.
    unsigned int assignedId = (suggestedId == 0) ?  newObjectId() : suggestedId;
    
    // If assertions are enabled, then we check that this ID really is unique.
    COLA_ASSERT(objectIdIsUnused(assignedId));
    
    // Have the router record if this ID is larger than the largest assigned ID.
    m_largest_assigned_id = std::max(m_largest_assigned_id, assignedId);

    return assignedId;
}


    // Returns whether the given ID is unique among all objects known by the
    // router.  It is expected this is only going to be called from assertions
    // while debugging, so efficiency is not an issue and we just iterate over
    // all objects.
bool Router::objectIdIsUnused(const unsigned int id) const 
{
    // Examine shapes/junctions.
    for (ObstacleList::const_iterator i = m_obstacles.begin(); 
            i != m_obstacles.end(); ++i) 
    {
        if ((*i)->id() == id)
        {
            return false;
        }
    }

    // Examine connectors.
    for (ConnRefList::const_iterator i = connRefs.begin(); 
            i != connRefs.end(); ++i) 
    {
        if ((*i)->id() == id)
        {
            return false;
        }
    }

    // Examine clusters.
    for (ClusterRefList::const_iterator i = clusterRefs.begin(); 
            i != clusterRefs.end(); ++i) 
    {
        if ((*i)->id() == id)
        {
            return false;
        }
    }

    return true;
}


//----------------------------------------------------------------------------

    // Returns a list of connector Ids of all the connectors of type
    // 'type' attached to the shape with the ID 'shapeId'.
void Router::attachedConns(IntList &conns, const unsigned int shapeId,
        const unsigned int type)
{
    ConnRefList::const_iterator fin = connRefs.end();
    for (ConnRefList::const_iterator i = connRefs.begin(); i != fin; ++i) 
    {
        std::pair<Obstacle *, Obstacle *> anchors = (*i)->endpointAnchors();

        if ((type & runningTo) &&
                (anchors.second && (anchors.second->id() == shapeId)))
        {
            conns.push_back((*i)->id());
        }
        else if ((type & runningFrom) &&
                (anchors.first && (anchors.first->id() == shapeId)))
        {
            conns.push_back((*i)->id());
        }
    }
}


    // Returns a list of shape Ids of all the shapes attached to the
    // shape with the ID 'shapeId' with connection type 'type'.
void Router::attachedShapes(IntList &shapes, const unsigned int shapeId,
        const unsigned int type)
{
    ConnRefList::const_iterator fin = connRefs.end();
    for (ConnRefList::const_iterator i = connRefs.begin(); i != fin; ++i) 
    {
        std::pair<Obstacle *, Obstacle *> anchors = (*i)->endpointAnchors();

        if ((type & runningTo) &&
                (anchors.second && (anchors.second->id() == shapeId)))
        {
            if (anchors.first)
            {
                // Only if there is a shape attached to the other end.
                shapes.push_back(anchors.first->id());
            }
        }
        else if ((type & runningFrom) &&
            (anchors.first && (anchors.first->id() == shapeId)))
        {
            if (anchors.second)
            {
                // Only if there is a shape attached to the other end.
                shapes.push_back(anchors.second->id());
            }
        }
    }
}


    // It's intended this function is called after visibility changes 
    // resulting from shape movement have happened.  It will alert 
    // rerouted connectors (via a callback) that they need to be redrawn.
void Router::rerouteAndCallbackConnectors(void)
{
    ConnRefList reroutedConns;
    ConnRefList::const_iterator fin = connRefs.end();
    
    this->m_conn_reroute_flags.alertConns();

    // Updating the orthogonal visibility graph if necessary. 
    regenerateStaticBuiltGraph();

    // Hyperedge terminals must see all pins as available.  Remember which
    // pins the existing routes use, so pins of connectors that this
    // transaction does not reroute can be kept reserved (Aksem #96).
    std::map<ConnEnd *, ShapeConnectionPin *> savedPins;
    for (ConnRefList::const_iterator i = connRefs.begin(); i != fin; ++i)
    {
        ConnRef *conn = *i;
        if (conn->m_src_connend && conn->m_src_connend->m_active_pin)
        {
            savedPins[conn->m_src_connend] =
                    conn->m_src_connend->m_active_pin;
        }
        if (conn->m_dst_connend && conn->m_dst_connend->m_active_pin)
        {
            savedPins[conn->m_dst_connend] =
                    conn->m_dst_connend->m_active_pin;
        }
    }
    for (ConnRefList::const_iterator i = connRefs.begin(); i != fin; ++i)
    {
        (*i)->freeActivePins();
    }

    // Calculate and return connectors that are part of hyperedges and will
    // be completely rerouted by that code and thus don't need to have routes
    // generated here.
    ConnRefSet hyperedgeConns =
            m_hyperedge_rerouter.calcHyperedgeConnectors();

    // Keep the active pins of connectors whose routes stay in place, so a
    // rerouted connector cannot take an exclusive pin they still use.
    for (ConnRefList::const_iterator i = connRefs.begin(); i != fin; ++i)
    {
        ConnRef *conn = *i;
        const bool willReroute = (hyperedgeConns.count(conn) > 0) ||
                (!conn->hasFixedRoute() &&
                 (conn->m_false_path || conn->m_needs_reroute_flag));
        if (willReroute)
        {
            continue;
        }
        if (conn->m_src_connend)
        {
            std::map<ConnEnd *, ShapeConnectionPin *>::const_iterator found =
                    savedPins.find(conn->m_src_connend);
            if (found != savedPins.end())
            {
                conn->m_src_connend->usePin(found->second);
            }
        }
        if (conn->m_dst_connend)
        {
            std::map<ConnEnd *, ShapeConnectionPin *>::const_iterator found =
                    savedPins.find(conn->m_dst_connend);
            if (found != savedPins.end())
            {
                conn->m_dst_connend->usePin(found->second);
            }
        }
    }

    // TODO: It might be worth sorting connectors and routing them from 
    //       smallest to largest estimated cost.  This way we likely get 
    //       better exclusive pin assignment during initial routing.

    size_t totalConns = connRefs.size();
    size_t numOfReroutedConns = 0;
    for (ConnRefList::const_iterator i = connRefs.begin(); i != fin; ++i) 
    {
        // Progress reporting and continuation check.
        performContinuationCheck(TransactionPhaseRouteSearch, 
                numOfReroutedConns, totalConns);
        ++numOfReroutedConns;

        if (m_abort_transaction)
            break;
        ConnRef *connector = *i;
        if (hyperedgeConns.find(connector) != hyperedgeConns.end())
        {
            // This will be rerouted by the hyperedge code, so do nothing.
            continue;
        }

        if (connector->hasFixedRoute())
        {
            // We don't reroute connectors with fixed routes.
            continue;
        }

        TIMER_START(this, tmOrthogRoute);
        connector->m_needs_repaint = false;
        bool rerouted = connector->generatePath();
        if (rerouted)
        {
            reroutedConns.push_back(connector);
        }
        TIMER_STOP(this);
    }


    auto abandonCancelledTransaction = [&](bool reportCompletion) {
        // No callbacks may publish a transaction containing unfinished routes.
        for (ConnRef *connector : connRefs)
        {
            if (connector->hasFixedRoute())
                continue;
            connector->freeRoutes();
            connector->m_has_valid_route = false;
            connector->m_needs_reroute_flag = true;
        }
        // Allow processTransaction() to retry even without new scene edits.
        m_settings_changes = true;
        if (reportCompletion)
            performContinuationCheck(TransactionPhaseCompleted, 1, 1);
    };
    if (m_abort_transaction)
    {
        abandonCancelledTransaction(true);
        return;
    }

    // Perform any complete hyperedge rerouting that has been requested.
    m_hyperedge_rerouter.performRerouting();

    // Find and reroute crossing connectors if crossing penalties are set.
    improveCrossings();
    if (m_abort_transaction)
    {
        abandonCancelledTransaction(true);
        return;
    }

    // Reconsider the pins of connectors with several equal cost pins, when the
    // choosePinsByCrossingCount option asks for crossings to win over length.
    improvePinChoice();
    if (m_abort_transaction)
    {
        abandonCancelledTransaction(true);
        return;
    }

    bool withMinorImprovements = routingOption(
            improveHyperedgeRoutesMovingJunctions);
    bool withMajorImprovements = routingOption(
            improveHyperedgeRoutesMovingAddingAndDeletingJunctions);
    if (withMinorImprovements || withMajorImprovements)
    {
        m_hyperedge_improver.execute(withMajorImprovements);
    }

    // Perform centring and nudging for orthogonal routes.
    improveOrthogonalRoutes(this);

    if (m_abort_transaction)
    {
        abandonCancelledTransaction(true);
        return;
    }

    // Find a list of all the deleted connectors in hyperedges.  The
    // rerouter's deleted connectors were returned by calcHyperedgeConnectors()
    // and skipped from the routing loop above, so they cannot be in
    // reroutedConns and need not be filtered here (Aksem #45).
    HyperedgeNewAndDeletedObjectLists changedHyperedgeObjs = 
            m_hyperedge_improver.newAndDeletedObjectLists();
    ConnRefList deletedConns = changedHyperedgeObjs.deletedConnectorList;

    // Completion can still be declined. Check it before callbacks publish routes.
    performContinuationCheck(TransactionPhaseCompleted, 1, 1);
    if (m_abort_transaction)
    {
        abandonCancelledTransaction(false);
        return;
    }

    // Alert connectors that they need redrawing.
    fin = reroutedConns.end();
    for (ConnRefList::const_iterator i = reroutedConns.begin(); i != fin; ++i) 
    {
        ConnRef *conn = *i;
        
        // Skip hyperedge connectors which have been deleted.
        ConnRefList::iterator findIt = std::find(
                deletedConns.begin(), deletedConns.end(), conn);
        if (findIt != deletedConns.end())
        {
            // Connector deleted, skip.
            continue;
        }

        conn->m_needs_repaint = true;
        conn->performCallback();
    }

}

// Type holding a cost estimate and ConnRef.
typedef std::pair<double, ConnRef *> ConnCostRef;

// A comparison class used to order a set of ConnCostRefs.
class CmpConnCostRef
{
    public:
        CmpConnCostRef()
        {
        }
        bool operator() (const ConnCostRef& u, const ConnCostRef& v) const
        {
            return (u.second->id() < v.second->id());
        }
};

typedef std::set<ConnCostRef, CmpConnCostRef> ConnCostRefSet;
typedef std::list<ConnCostRefSet> ConnCostRefSetList;


static double cheapEstimatedCost(ConnRef *lineRef)
{
    // We use an estimate of overall connector length, reduced by a count 
    // of the number of segments.  In the case of equal length, This causes 
    // straight line connectors to be left alone and connectors with more 
    // complex paths to be rerouted.
    bool isPolyLine = (lineRef->routingType() == ConnType_PolyLine);
    const PolyLine& route = lineRef->displayRoute();
    double length = 0;

    for (size_t i = 1; i < route.size(); ++i)
    {
        const Point& a = route.ps[i - 1];
        const Point& b = route.ps[i];

        double segmentLength = (isPolyLine) ? 
                euclideanDist(a, b) : manhattanDist(a, b);
        length += segmentLength;
    }
    return length - (route.size() + 1);
}

// Orders connectors by their id rather than their address, so that crossing
// removal visits them in the same order whatever the heap layout.
class CmpConnRefPtrById
{
    public:
        bool operator() (const ConnRef *u, const ConnRef *v) const
        {
            return u->id() < v->id();
        }
};

// A map of connectors to the set of connectors that cross them.
typedef std::map<ConnRef *, std::set<ConnRef *, CmpConnRefPtrById>, CmpConnRefPtrById> CrossingConnectorsMap;

// A list of connector crossing maps that don't interact with each other.
typedef std::list<CrossingConnectorsMap> CrossingConnectorsMapList;

// This class maintains the list of connector crossing maps and provides 
// methods for adding crossing connector pairs and getting the minimal sets
// of connectors that can be removed from each group to prevent crossings.
class CrossingConnectorsInfo
{
    public:

        // Add information that a pair of connectors cross.
        void addCrossing(ConnRef *conn1, ConnRef *conn2)
        {
            // Find the existing or new group that this crossing 
            // should be recorded in.
            CrossingConnectorsMapList::iterator it = 
                    groupForCrossingConns(conn1, conn2);
            CrossingConnectorsMap& pairsSet = *it;

            // Record the crossing.
            pairsSet[conn1].insert(conn2);
            pairsSet[conn2].insert(conn1);
        }

        // This method builds and returns a list of non-interacting sets of
        // connectors (with crossing counts) that need to be removed so there
        // are no crossings.  These are the connectors we reroute.  Where 
        // these connectors attach to exclusive connection pins, we return
        // and thus reroute all connectors attached to the exlcusive pins.  We 
        // do this so we are no so committed to possible bad pin assignemnts.
        ConnCostRefSetList crossingSetsListToRemoveCrossingsFromGroups(void)
        {
            // A list of the minimal sets of connectors that cause crossings 
            // in all groups of crossingconnectors.
            ConnCostRefSetList crossingSetsList;

            // For each group of crossing connectors.
            for (CrossingConnectorsMapList::iterator it = pairsSetList.begin();
                 it != pairsSetList.end(); ++it)
            {
                // The minimal set of crossing-causing connectors.
                // We will build this.
                ConnCostRefSet crossingSet;

                // Set of exclusive pins that the crossing-causing connectors
                // attach to.
                std::set<ConnectionPinIds> exclusivePins;

                // The group of all crossing pairs.
                CrossingConnectorsMap& pairsSet = *it;

                // For each crossing-causing connector.
                ConnCostRef crossingCausingConnector;
                while ( (crossingCausingConnector = 
                            removeConnectorWithMostCrossings(pairsSet)).second != nullptr )
                {
                    // Add it to our crossing-causing set.
                    crossingSet.insert(crossingCausingConnector);

                    // Determine if it attaches to any exclusive pins and 
                    // record these.
                    std::pair<ConnEnd, ConnEnd> ends = 
                            crossingCausingConnector.second->endpointConnEnds();
                    // Look at one end.
                    ShapeConnectionPin *pin = ends.first.m_active_pin;
                    if (pin && pin->isExclusive())
                    {
                        exclusivePins.insert(pin->ids());
                    }
                    // Look at other end.
                    pin = ends.second.m_active_pin;
                    if (pin && pin->isExclusive())
                    {
                        exclusivePins.insert(pin->ids());
                    }
                }

                // For each of the remaining connectors which are not
                // crossing-causing, add them to our crossing set if they 
                // attach to one of the exclusive pin classes which the
                // crossing-causing connectors attached to.
                for (CrossingConnectorsMap::const_iterator it2 = 
                        pairsSet.begin(); it2 != pairsSet.end(); ++it2)
                {
                    ConnRef *conn = it2->first;
                    std::pair<ConnEnd, ConnEnd> ends = conn->endpointConnEnds();
                    // Look at one end.
                    ShapeConnectionPin *pin = ends.first.m_active_pin;
                    if (pin && pin->isExclusive())
                    {
                        if (exclusivePins.count(pin->ids()) > 0)
                        {
                            // Attaches to an exclusive pin and it matches 
                            // one attached to by the crossing-causing
                            // connectors.  So add the conn to the 
                            // crossing set and continue..
                            crossingSet.insert(std::make_pair(0, conn));
                            continue;
                        }
                    }
                    // Look at other end.
                    pin = ends.second.m_active_pin;
                    if (pin && pin->isExclusive())
                    {
                        if (exclusivePins.count(pin->ids()) > 0)
                        {
                            // Attaches to an exclusive pin and it matches 
                            // one attached to by the crossing-causing
                            // connectors.  So add the conn to the 
                            // crossing set.
                            crossingSet.insert(std::make_pair(0, conn));
                        }
                    }
                }

                if (!crossingSet.empty())
                {
                    crossingSetsList.push_back(crossingSet);
                }
            }
            return crossingSetsList;
        }

        // Returns whether this pair of connector is already known to cross.
        bool connsKnownToCross(ConnRef *conn1, ConnRef *conn2)
        {
            CrossingConnectorsMapList::iterator it1 = groupForConn(conn1);
            CrossingConnectorsMapList::iterator it2 = groupForConn(conn2);

            // The connectors cross if
            if ((it1 == it2) && (it1 != pairsSetList.end()))
            {
                // They are in the same group and conn2 is in crossing
                // connectors set of conn1.
                CrossingConnectorsMap& pairsSet = *it1;
                return ((pairsSet.count(conn1) > 0) &&
                        (pairsSet[conn1].count(conn2) > 0));
            }
            return false;
        }

    private:

        // Given a particular group (pairsSet), removes the connector with 
        // the most crossings withing the group and returns it along with its 
        // crossing count.
        ConnCostRef removeConnectorWithMostCrossings(
                CrossingConnectorsMap& pairsSet)
        {
            // Tracking of the greatest number of crossings.
            ConnRef *candidateConnector = nullptr;
            size_t candidateCrossingCount = 0;
            double candidateEstimatedCost = 0;

            // For each connector in the group...
            for (CrossingConnectorsMap::const_iterator it = pairsSet.begin();
                    it != pairsSet.end(); ++it)
            {
                // ... check if it has any crossings.
                size_t crossings = it->second.size();
                if (crossings == 0)
                {
                    // If not, skip.
                    continue;
                }

                if (it->first->hasFixedRoute())
                {
                    // A fixed route is a constraint for the others, never a
                    // candidate for rerouting: its crossings cannot be removed
                    // by moving it, only by moving the other connector.
                    continue;
                }

                // It has crossings.  Determine if it has the most crossings
                // of the connectors we've seen, or if it is tied but has
                // a greater estimated cost.  If so, it is our new candidate.
                double cost = cheapEstimatedCost(it->first);
                if ((crossings > candidateCrossingCount) || 
                    ((crossings == candidateCrossingCount) && 
                        (cost > candidateEstimatedCost)))
                {
                    // Update with new candidate.
                    candidateConnector = it->first;
                    candidateCrossingCount = crossings;
                    candidateEstimatedCost = cost;
                }
            }

            if (candidateConnector == nullptr)
            {
                // If no candidate, return nullptr connector.
                return std::make_pair(0, (ConnRef *) nullptr);
            }

            // Remove the candidate from the group.  To do this we find the
            // set of all connectors it crosses.
            std::set<ConnRef *, CmpConnRefPtrById>& connSet = pairsSet[candidateConnector];
            // For each of these
            for (std::set<ConnRef *, CmpConnRefPtrById>::const_iterator it = connSet.begin();
                    it != connSet.end(); ++it)
            {
                // we remove the candidate from their crossing lists
                pairsSet[*it].erase(candidateConnector);
            }
            // And then clear the crossing list for the candidate itself.
            connSet.clear();

            // Return the candidate connector and its original crossing count.
            return std::make_pair(static_cast<double>(candidateCrossingCount), candidateConnector);
        }

        // Returns the iterator to the group that the given conn is in,
        // if it is part of any crossing group.
        CrossingConnectorsMapList::iterator groupForConn(ConnRef *conn)
        {
            // For each group...
            for (CrossingConnectorsMapList::iterator it = pairsSetList.begin();
                 it != pairsSetList.end(); ++it)
            {
                // ... check if the connector is in it.
                if (it->count(conn) > 0)
                {
                    // If so, return it.
                    return it;
                }
            }
            // Connector was not in any existing group.
            return pairsSetList.end();
        }

        // Given a pair of crossing connectors, returns an iterator to the 
        // crossing connector group they are part of.  If neither are part 
        // of any group, one is created and returned.  If one connector is 
        // part of an exisitng group, that group is returned.  If they are 
        // part of two different groups, the groups are merged and the 
        // merged group is returned.
        CrossingConnectorsMapList::iterator groupForCrossingConns(
                ConnRef *conn1, ConnRef *conn2)
        {
            CrossingConnectorsMapList::iterator it1 = groupForConn(conn1);
            CrossingConnectorsMapList::iterator it2 = groupForConn(conn2);

            // groupIt will be the iterator to the appropriate group.
            CrossingConnectorsMapList::iterator groupIt = pairsSetList.end();

            if ((it1 == pairsSetList.end()) && (it2 == pairsSetList.end()))
            {
                // Neither are part of a group.  Create one.
                CrossingConnectorsMap newSet;
                groupIt = pairsSetList.insert(pairsSetList.end(), newSet);
            }
            else if ((it1 != pairsSetList.end()) && (it2 == pairsSetList.end()))
            {
                // it1 is the appropriate existing group.
                groupIt = it1;
            }
            else if ((it1 == pairsSetList.end()) && (it2 != pairsSetList.end()))
            {
                // it2 is the appropriate exisitng group.
                groupIt = it2;
            }
            else if (it1 != it2)
            {
                // There are two different existing groups, so merge them.
                COLA_ASSERT(it1 != pairsSetList.end());
                COLA_ASSERT(it2 != pairsSetList.end());
                it1->insert(it2->begin(), it2->end());
                pairsSetList.erase(it2);
                groupIt = it1;
            }
            else 
            {
                // These are already part of the same group.  Do nothing.
                COLA_ASSERT(it1 == it2);
                groupIt = it1;
            }
            return groupIt;
        }

        CrossingConnectorsMapList pairsSetList;
};


void Router::performContinuationCheck(unsigned int phaseNumber, 
        size_t stepNumber, size_t totalSteps)
{
    // Compute the elapsed time in msec since the beginning of the transaction.
    unsigned int elapsedMsec = (unsigned int) 
            ((clock() - m_transaction_start_time) / 
             (CLOCKS_PER_SEC / (double) 1000));

    bool shouldContinue = shouldContinueTransactionWithProgress(elapsedMsec, 
            phaseNumber, TransactionPhaseCompleted,
            totalSteps ? stepNumber / (double)totalSteps : 0.0);
    if (shouldContinue == false)
    {
        // Host program has asked us not to continue the transaction.
        m_abort_transaction = true;
    }
}


bool Router::shouldContinueTransactionWithProgress(unsigned int elapsedTime, 
        unsigned int phaseNumber, unsigned int totalPhases, 
        double proportion)
{
    COLA_UNUSED(elapsedTime);
    COLA_UNUSED(phaseNumber);
    COLA_UNUSED(totalPhases);
    COLA_UNUSED(proportion);

#if 0
    printf("Progress: %8u, phase %u of %u... %.2f%%\n", elapsedTime,
            phaseNumber, totalPhases, proportion * 100);
#endif

    // We always continue.  Subclasses can override this behaviour.
    return true;
}


class CmpOrderedConnCostRef
{
    public:
        CmpOrderedConnCostRef()
        {
        }
        bool operator() (const ConnCostRef& u, const ConnCostRef& v) const
        {
            return (u.first > v.first);
        }
};
typedef std::list<ConnCostRef> ConnCostRefList;


void Router::improveCrossings(void)
{
    const double crossing_penalty = routingParameter(crossingPenalty);
    const double shared_path_penalty = routingParameter(fixedSharedPathPenalty);
    if ((crossing_penalty == 0) && (shared_path_penalty == 0))
    {
        // No penalties, return.
        return;
    }

    // Information on crossing connector groups.
    CrossingConnectorsInfo crossingConnInfo;

    size_t numOfConns = connRefs.size();
    size_t numOfConnsChecked = 0;

    // Find crossings and reroute connectors.
    m_in_crossing_rerouting_stage = true;
    ConnRefList::iterator fin = connRefs.end();
    for (ConnRefList::iterator i = connRefs.begin(); i != fin; ++i) 
    {
        // Progress reporting and continuation check.
        ++numOfConnsChecked;
        performContinuationCheck(TransactionPhaseCrossingDetection,
                numOfConnsChecked, numOfConns);
        if (m_abort_transaction)
        {
            m_in_crossing_rerouting_stage = false;
            return;
        }
    
        Avoid::Polygon& iRoute = (*i)->routeRef();
        if (iRoute.size() == 0)
        {
            // Rerouted hyperedges will have an empty route.
            // We can't reroute these.
            continue;
        }
        ConnRefList::iterator j = i;
        for (++j; j != fin; ++j) 
        {
            if (crossingConnInfo.connsKnownToCross(*i, *j))
            {
                // We already know both these have crossings.
                continue;
            }

            // Determine if this pair cross.
            Avoid::Polygon& jRoute = (*j)->routeRef();
            ConnectorCrossings cross(iRoute, true, jRoute, *i, *j);
            for (size_t jInd = 1; jInd < jRoute.size(); ++jInd)
            {
                const bool finalSegment = ((jInd + 1) == jRoute.size());
                cross.countForSegment(jInd, finalSegment);
                
                if ((shared_path_penalty > 0) && 
                    (cross.crossingFlags & CROSSING_SHARES_PATH) && 
                    (cross.crossingFlags & CROSSING_SHARES_FIXED_SEGMENT) &&
                    (m_routing_options[penaliseOrthogonalSharedPathsAtConnEnds] || 
                     !(cross.crossingFlags & CROSSING_SHARES_PATH_AT_END))) 
                {
                    // We are penalising fixedSharedPaths and there is a
                    // fixedSharedPath.
                    crossingConnInfo.addCrossing(*i, *j);
                    break;
                }
                else if ((crossing_penalty > 0) && (cross.crossingCount > 0))
                {
                    // We are penalising crossings and this is a crossing.
                    crossingConnInfo.addCrossing(*i, *j);
                    break;
                }
            }
        }
    }

    // Find the list of connector sets that need to be removed to avoid any
    // crossings in all crossing groups.  This is our candidate set for 
    // rerouting.  Where these connectors connect to exlusive pins, all 
    // connectors attached to exclusive pins with the same IDs will also 
    // be rerouted, starting with the shortest.
    ConnCostRefSetList crossingConnsGroups = 
            crossingConnInfo.crossingSetsListToRemoveCrossingsFromGroups();

    // At this point we have a list containing crossings for rerouting.
    // We do this rerouting via two passes, for each group of interacting
    // crossing connectors:
    //  1) clear existing routes and free pin assignments, and
    //  2) compute new routes.
    unsigned int numOfConnsToReroute = 1;
    unsigned int numOfConnsRerouted = 1;
    for (ConnCostRefSetList::iterator setIt = crossingConnsGroups.begin();
         setIt != crossingConnsGroups.end(); ++setIt)
    {
        // Sort the connectors we will be rerouting from highest to
        // lowest cost, so pass 2 reroutes the most expensive connector
        // first.  It then gets its pick of the pins and channels that
        // avoid the crossing, and the cheaper connectors give way around
        // it.  With the opposite order a cheaper connector claimed the
        // free pin of the destination first and the expensive one stayed
        // on a crossing (Aksem #108: two crossings instead of one).
        ConnCostRefList orderedConnList(setIt->begin(), setIt->end());
        orderedConnList.sort(CmpOrderedConnCostRef());

        // Perform rerouting of this set of connectors.
        for (int pass = 0; pass < 2; ++pass)
        {
            for (ConnCostRefList::iterator connIt = orderedConnList.begin(); 
                    connIt != orderedConnList.end(); ++connIt)
            {
                ConnRef *conn = connIt->second;

                // A fixed route is the user's routing, not something this pass
                // may replace.  The main routing loop skips such connectors,
                // and doing the same here keeps their route intact while the
                // other connectors in the crossing group are still rerouted
                // around them.
                if (conn->hasFixedRoute())
                {
                    continue;
                }

                if (pass == 0)
                {
                    ++numOfConnsToReroute;

                    // Mark the fixed shared path as being invalid.
                    conn->makePathInvalid();
                    
                    // Free the previous path, so it is not noticed by other 
                    // connectors during rerouting.
                    conn->freeRoutes();
                    
                    // Free pin assignments.
                    conn->freeActivePins();
                }
                else if (pass == 1)
                {
                    // Progress reporting and continuation check.
                    performContinuationCheck(TransactionPhaseRerouteSearch, 
                            numOfConnsRerouted, numOfConnsToReroute);
                    if (m_abort_transaction)
                    {
                        m_in_crossing_rerouting_stage = false;
                        return;
                    }
                    ++numOfConnsRerouted;
                    
                    // Recompute this path.
                    conn->generatePath();
                }
            }
        }
    }
    m_in_crossing_rerouting_stage = false;
}


// True when the axis aligned segment (a1, a2) crosses (b1, b2) at a point
// interior to both.  Segments that are parallel, or that merely touch at an
// end point, are not crossings: they are shared paths or contacts, which the
// rest of the router handles separately.
static bool orthogonalSegmentsCross(const Point &a1, const Point &a2,
        const Point &b1, const Point &b2)
{
    const bool aHorizontal = (a1.y == a2.y);
    const bool bHorizontal = (b1.y == b2.y);
    if (aHorizontal == bHorizontal)
    {
        return false;
    }
    const Point &h1 = aHorizontal ? a1 : b1;
    const Point &h2 = aHorizontal ? a2 : b2;
    const Point &v1 = aHorizontal ? b1 : a1;
    const Point &v2 = aHorizontal ? b2 : a2;

    const double minHx = std::min(h1.x, h2.x);
    const double maxHx = std::max(h1.x, h2.x);
    const double minVy = std::min(v1.y, v2.y);
    const double maxVy = std::max(v1.y, v2.y);
    return (v1.x > minHx) && (v1.x < maxHx) &&
            (h1.y > minVy) && (h1.y < maxVy);
}


// Index of the orthogonal routes by their x extent, so that counting crossings
// for one connector only visits the routes that can overlap it.  Walking every
// other connector for every connector examined made the pin choice pass
// quadratic in the number of connectors.
struct RouteIndex
{
    std::vector<ConnRef *> conns;
    std::vector<Box> bounds;
    std::vector<std::vector<size_t> > buckets;
    double lowestX;
    double bucketWidth;
    size_t bucketCount;

    RouteIndex(void) : lowestX(0.0), bucketWidth(0.0), bucketCount(1) {}

    size_t bucketOf(const double x) const
    {
        if (bucketWidth <= 0.0)
        {
            return 0;
        }
        const size_t bucket = (size_t)((x - lowestX) / bucketWidth);
        return std::min(bucket, bucketCount - 1);
    }

    void build(void)
    {
        double highestX = 0.0;
        for (size_t i = 0; i < bounds.size(); ++i)
        {
            if (i == 0)
            {
                lowestX = bounds[i].min.x;
                highestX = bounds[i].max.x;
            }
            else
            {
                lowestX = std::min(lowestX, (double)bounds[i].min.x);
                highestX = std::max(highestX, (double)bounds[i].max.x);
            }
        }
        bucketCount = std::max<size_t>(1,
                2 * (size_t)std::sqrt(
                    (double)std::max<size_t>(conns.size(), 1)));
        bucketWidth = (bucketCount > 1) ?
                (highestX - lowestX) / (double)bucketCount : 0.0;

        buckets.assign(bucketCount, std::vector<size_t>());
        for (size_t i = 0; i < conns.size(); ++i)
        {
            const size_t first = bucketOf(bounds[i].min.x);
            const size_t last = bucketOf(bounds[i].max.x);
            for (size_t b = first; b <= last; ++b)
            {
                buckets[b].push_back(i);
            }
        }
    }

    // Candidate indices whose x extent can overlap box, in index order.
    void gather(const Box &box, std::vector<size_t> &out,
            std::vector<unsigned int> &stamps, unsigned int &stamp) const
    {
        out.clear();
        ++stamp;
        const size_t first = bucketOf(box.min.x);
        const size_t last = bucketOf(box.max.x);
        for (size_t b = first; b <= last; ++b)
        {
            for (size_t c = 0; c < buckets[b].size(); ++c)
            {
                const size_t candidate = buckets[b][c];
                if (stamps[candidate] == stamp)
                {
                    continue;
                }
                stamps[candidate] = stamp;
                out.push_back(candidate);
            }
        }
        std::sort(out.begin(), out.end());
    }

    // True when the box can overlap another indexed route, in both dimensions.
    // A connector for which this is false cannot have a crossing, and can be
    // skipped without counting anything.
    bool overlapsAnother(const Box &box, const size_t self,
            std::vector<size_t> &scratch, std::vector<unsigned int> &stamps,
            unsigned int &stamp) const
    {
        gather(box, scratch, stamps, stamp);
        for (size_t c = 0; c < scratch.size(); ++c)
        {
            const size_t other = scratch[c];
            if (other == self)
            {
                continue;
            }
            const Box &otherBox = bounds[other];
            if ((box.min.y <= otherBox.max.y) &&
                    (otherBox.min.y <= box.max.y))
            {
                return true;
            }
        }
        return false;
    }
};


// Crossings of the current route of index.conns[i] against the other indexed
// routes.  This counts geometric crossings directly rather than going through
// ConnectorCrossings, because that counts a crossing only where it falls on a
// vertex shared by both routes, and a crossing with a fixed route, or in the
// middle of a segment, would be missed.
static unsigned int countRouteCrossings(const RouteIndex &index, const size_t i,
        std::vector<size_t> &candidates, std::vector<unsigned int> &stamps,
        unsigned int &stamp)
{
    Avoid::Polygon &route = index.conns[i]->displayRoute();
    if (route.size() < 2)
    {
        return 0;
    }
    // Recomputed rather than taken from the index: the pass reroutes this
    // connector, so its recorded box can be out of date.
    const Box box = route.offsetBoundingBox(0.0);
    index.gather(box, candidates, stamps, stamp);

    unsigned int total = 0;
    for (size_t c = 0; c < candidates.size(); ++c)
    {
        const size_t j = candidates[c];
        if (j == i)
        {
            continue;
        }
        const Box &otherBox = index.bounds[j];
        if ((box.min.y > otherBox.max.y) || (otherBox.min.y > box.max.y))
        {
            continue;
        }
        Avoid::Polygon &otherRoute = index.conns[j]->displayRoute();
        if (otherRoute.size() < 2)
        {
            continue;
        }
        for (size_t p = 1; p < route.size(); ++p)
        {
            for (size_t q = 1; q < otherRoute.size(); ++q)
            {
                if (orthogonalSegmentsCross(route.ps[p - 1], route.ps[p],
                            otherRoute.ps[q - 1], otherRoute.ps[q]))
                {
                    ++total;
                }
            }
        }
    }

    return total;
}


static unsigned int countRouteCrossingsBetween(const Avoid::Polygon &a,
        const Avoid::Polygon &b)
{
    if ((a.size() < 2) || (b.size() < 2))
    {
        return 0;
    }
    unsigned int total = 0;
    for (size_t p = 1; p < a.size(); ++p)
    {
        for (size_t q = 1; q < b.size(); ++q)
        {
            if (orthogonalSegmentsCross(a.ps[p - 1], a.ps[p],
                        b.ps[q - 1], b.ps[q]))
            {
                ++total;
            }
        }
    }
    return total;
}


// Total crossings involving either of two routes at positions i and j in
// `routes`, against all other orthogonal routes plus each other.  `conns` and
// `routes` are parallel vectors for the whole router.
static unsigned int countPairCrossingsInRoutes(
        const std::vector<ConnRef *> &conns,
        const std::vector<Polygon> &routes,
        const size_t i, const size_t j)
{
    unsigned int total = countRouteCrossingsBetween(routes[i], routes[j]);
    for (size_t k = 0; k < conns.size(); ++k)
    {
        if ((k == i) || (k == j))
        {
            continue;
        }
        if (!conns[k] ||
                (conns[k]->routingType() != ConnType_Orthogonal) ||
                (routes[k].size() < 2))
        {
            continue;
        }
        total += countRouteCrossingsBetween(routes[i], routes[k]);
        total += countRouteCrossingsBetween(routes[j], routes[k]);
    }
    return total;
}


// Chooses between the pins of one connection pin class by counting crossings,
// for the choosePinsByCrossingCount routing option.
//
// Routing picks a pin before the other routes exist, so it can only weigh the
// connection cost of the pins.  improveCrossings() does re-pick pins, but it
// weighs crossings against length, so with a modest crossingPenalty a shorter
// route that crosses wins over a longer route that does not.  This pass is the
// opposite trade-off, and only runs when the option asks for it: route a few
// connectors with each of their equal cost pins and keep the pin with the
// fewest crossings, whatever the length.
void Router::improvePinChoice(void)
{
    if (!routingOption(choosePinsByCrossingCount))
    {
        return;
    }

    // Counting the crossings of one connector costs a query against the routes
    // that can overlap it, and a trial costs one reroute of that connector, so
    // bound both with pinChoiceConnectorLimit.
    const size_t limit = (size_t)routingParameter(pinChoiceConnectorLimit);
    if (limit == 0)
    {
        return;
    }

    RouteIndex index;
    for (ConnRefList::const_iterator it = connRefs.begin();
            it != connRefs.end(); ++it)
    {
        ConnRef *conn = *it;
        if (conn->routingType() != ConnType_Orthogonal)
        {
            continue;
        }
        Avoid::Polygon &route = conn->displayRoute();
        if (route.size() < 2)
        {
            continue;
        }
        index.conns.push_back(conn);
        index.bounds.push_back(route.offsetBoundingBox(0.0));
    }
    index.build();

    std::vector<unsigned int> stamps(index.conns.size(), 0);
    unsigned int stamp = 0;
    std::vector<size_t> scratch;
    std::vector<size_t> routeCandidates;

    size_t connectorsCounted = 0;
    size_t connectorsTried = 0;
    m_in_crossing_rerouting_stage = true;

    for (size_t ind = 0; ind < index.conns.size(); ++ind)
    {
        if ((connectorsCounted >= limit) || (connectorsTried >= limit))
        {
            break;
        }

        ConnRef *conn = index.conns[ind];

        performContinuationCheck(TransactionPhaseCrossingDetection,
                connectorsCounted, limit);
        if (m_abort_transaction)
        {
            m_in_crossing_rerouting_stage = false;
            return;
        }

        // Only a route that overlaps another route can have a crossing, and
        // the index answers that without counting anything.
        if (!index.overlapsAnother(index.bounds[ind], ind, scratch, stamps,
                    stamp))
        {
            continue;
        }

        ConnEnd *ends[2] = { conn->m_src_connend, conn->m_dst_connend };
        for (size_t end = 0; end < 2; ++end)
        {
            ConnEnd *connend = ends[end];
            if ((connend == nullptr) || !connend->isPinConnection() ||
                    (connend->m_anchor_obj == nullptr))
            {
                continue;
            }

            // Candidate pins: this class, and only the ones with the same
            // connection cost as the pin in use - a different cost is the
            // user's explicit preference and has to win.  The pin in use is
            // included even when it is exclusive and already holds us.
            const unsigned int classId = connend->m_connection_pin_class_id;
            double baseCost = 0.0;
            if (connend->m_active_pin)
            {
                baseCost = connend->m_active_pin->m_connection_cost;
            }
            std::vector<ShapeConnectionPin *> pinCandidates;
            ShapeConnectionPinSet &pins = connend->m_anchor_obj->m_connection_pins;
            for (ShapeConnectionPinSet::iterator pinIt = pins.begin();
                    pinIt != pins.end(); ++pinIt)
            {
                ShapeConnectionPin *pin = *pinIt;
                if (pin->m_class_id != classId)
                {
                    continue;
                }
                if ((pin != connend->m_active_pin) && pin->m_exclusive &&
                        !pin->m_connend_users.empty())
                {
                    continue;
                }
                if (pin->m_connection_cost != baseCost)
                {
                    continue;
                }
                pinCandidates.push_back(pin);
            }
            if (pinCandidates.size() < 2)
            {
                continue;
            }
            // Deterministic order: by position, then by id.
            std::sort(pinCandidates.begin(), pinCandidates.end(),
                    [](ShapeConnectionPin *a, ShapeConnectionPin *b)
                    {
                        if (a->m_vertex->point.x != b->m_vertex->point.x)
                        {
                            return a->m_vertex->point.x < b->m_vertex->point.x;
                        }
                        if (a->m_vertex->point.y != b->m_vertex->point.y)
                        {
                            return a->m_vertex->point.y < b->m_vertex->point.y;
                        }
                        return a->ids() < b->ids();
                    });

            ++connectorsCounted;
            const unsigned int baseCrossings = countRouteCrossings(index,
                    ind, routeCandidates, stamps, stamp);
            if (baseCrossings == 0)
            {
                // Nothing to gain for this connector.
                break;
            }

            ShapeConnectionPin *basePin = connend->m_active_pin;
            if (!basePin)
            {
                continue;
            }

            unsigned int bestCrossings = baseCrossings;
            ShapeConnectionPin *bestPin = basePin;

            for (size_t i = 0; i < pinCandidates.size(); ++i)
            {
                ShapeConnectionPin *pin = pinCandidates[i];
                if (pin == basePin)
                {
                    continue;
                }
                if (++connectorsTried > limit)
                {
                    break;
                }

                connend->m_forced_pin = pin;
                conn->freeActivePins();
                conn->makePathInvalid();
                conn->freeRoutes();
                conn->generatePath();
                connend->m_forced_pin = nullptr;

                if (connend->m_active_pin != pin)
                {
                    // The router could not reach that pin, so this trial says
                    // nothing about it.
                    continue;
                }
                const unsigned int crossings = countRouteCrossings(index,
                        ind, routeCandidates, stamps, stamp);
                if (crossings < bestCrossings)
                {
                    bestCrossings = crossings;
                    bestPin = pin;
                }
            }

            if (connend->m_active_pin != bestPin)
            {
                // Route with the better pin (the trials left the connector on
                // whichever pin they last used).
                connend->m_forced_pin = bestPin;
                conn->freeActivePins();
                conn->makePathInvalid();
                conn->freeRoutes();
                conn->generatePath();
                connend->m_forced_pin = nullptr;
            }
        }
    }

    // The first phase can only move a connector to a pin that is currently
    // free.  Two connectors holding different exclusive pins of the same class
    // can sometimes remove crossings only by swapping their pins (Aksem #108).
    // Try such pairwise swaps after the single-pin pass, keeping a swap only
    // when it strictly reduces the total crossings in the final nudged routes.
    //
    // Nudging can turn shared/overlapping raw routes into crossings, so the
    // comparison runs the same orthogonal nudging step the transaction will
    // run after pin choice, on a snapshot-restored state.  The normal route
    // production still runs afterwards on the accepted raw routes.
    std::vector<ConnRef *> allConns;
    std::map<ConnRef *, size_t> allPosition;
    for (ConnRefList::const_iterator it = connRefs.begin();
            it != connRefs.end(); ++it)
    {
        allPosition[*it] = allConns.size();
        allConns.push_back(*it);
    }

    std::map<unsigned int, size_t> indexById;
    for (size_t k = 0; k < index.conns.size(); ++k)
    {
        indexById[index.conns[k]->id()] = k;
    }

    struct ConnEndSnapshot
    {
        ConnEnd *end;
        ShapeConnectionPin *activePin;
        ShapeConnectionPin *forcedPin;
    };
    struct ConnSnapshot
    {
        ConnRef *conn;
        PolyLine route;
        Polygon displayRoute;
        double routeDist;
        VertInf *startVert;
        bool hasValidRoute;
        bool falsePath;
        bool needsReroute;
        bool needsRepaint;
        ConnEndSnapshot ends[2];
    };
    auto takeSnapshot = [](ConnRef *conn) -> ConnSnapshot
    {
        ConnSnapshot snap;
        snap.conn = conn;
        snap.route = conn->m_route;
        snap.displayRoute = conn->m_display_route;
        snap.routeDist = conn->m_route_dist;
        snap.startVert = conn->m_start_vert;
        snap.hasValidRoute = conn->m_has_valid_route;
        snap.falsePath = conn->m_false_path;
        snap.needsReroute = conn->m_needs_reroute_flag;
        snap.needsRepaint = conn->m_needs_repaint;
        ConnEnd *ends[2] = { conn->m_src_connend, conn->m_dst_connend };
        for (int i = 0; i < 2; ++i)
        {
            snap.ends[i].end = ends[i];
            snap.ends[i].activePin = ends[i] ? ends[i]->m_active_pin : nullptr;
            snap.ends[i].forcedPin = ends[i] ? ends[i]->m_forced_pin : nullptr;
        }
        return snap;
    };
    auto restoreSnapshot = [](const ConnSnapshot &snap)
    {
        ConnRef *conn = snap.conn;
        for (int i = 0; i < 2; ++i)
        {
            ConnEnd *end = snap.ends[i].end;
            if (end)
            {
                end->freeActivePin();
                end->m_forced_pin = nullptr;
            }
        }
        conn->m_route = snap.route;
        conn->m_display_route = snap.displayRoute;
        conn->m_route_dist = snap.routeDist;
        conn->m_start_vert = snap.startVert;
        conn->m_has_valid_route = snap.hasValidRoute;
        conn->m_false_path = snap.falsePath;
        conn->m_needs_reroute_flag = snap.needsReroute;
        conn->m_needs_repaint = snap.needsRepaint;
        for (int i = 0; i < 2; ++i)
        {
            ConnEnd *end = snap.ends[i].end;
            if (!end)
            {
                continue;
            }
            end->m_forced_pin = snap.ends[i].forcedPin;
            end->m_active_pin = snap.ends[i].activePin;
            if (snap.ends[i].activePin)
            {
                snap.ends[i].activePin->m_connend_users.insert(end);
            }
        }
    };

    auto snapshotDisplayRoutes = [&]() -> std::vector<Polygon>
    {
        std::vector<Polygon> routes;
        routes.reserve(allConns.size());
        for (size_t i = 0; i < allConns.size(); ++i)
        {
            routes.push_back(allConns[i]->displayRoute());
        }
        return routes;
    };
    auto restoreDisplayRoutes = [&](const std::vector<Polygon> &routes)
    {
        for (size_t i = 0; i < allConns.size(); ++i)
        {
            allConns[i]->m_display_route = routes[i];
        }
    };
    auto runNudgingForEvaluation = [&]()
    {
        // The trial only needs the geometric result; do not let the topology
        // addon keep a half-evaluated graph state from a rejected swap.
        TopologyAddonInterface noTopology;
        TopologyAddonInterface *savedAddon = m_topology_addon;
        m_topology_addon = &noTopology;
        improveOrthogonalRoutes(this);
        m_topology_addon = savedAddon;
    };
    std::vector<Polygon> rawRoutes;
    std::vector<Polygon> finalBaseline;
    bool haveBaseline = false;
    auto ensureBaseline = [&]()
    {
        if (haveBaseline)
        {
            return;
        }
        rawRoutes = snapshotDisplayRoutes();
        runNudgingForEvaluation();
        finalBaseline = snapshotDisplayRoutes();
        restoreDisplayRoutes(rawRoutes);
        haveBaseline = true;
    };

    std::set<std::pair<size_t, size_t> > triedSwapPairs;
    for (size_t ind = 0; ind < index.conns.size(); ++ind)
    {
        if ((connectorsCounted >= limit) || (connectorsTried >= limit))
        {
            break;
        }
        ConnRef *conn = index.conns[ind];
        if (conn->hasFixedRoute())
        {
            continue;
        }
        const size_t posConn = allPosition[conn];
        ConnEnd *ends[2] = { conn->m_src_connend, conn->m_dst_connend };
        for (size_t endInd = 0; endInd < 2; ++endInd)
        {
            if ((connectorsCounted >= limit) || (connectorsTried >= limit))
            {
                break;
            }
            ConnEnd *connend = ends[endInd];
            if (!connend || !connend->isPinConnection() ||
                    (connend->m_anchor_obj == nullptr) ||
                    (connend->m_forced_pin != nullptr))
            {
                continue;
            }
            ShapeConnectionPin *basePin = connend->m_active_pin;
            if (!basePin || !basePin->m_exclusive ||
                    (basePin->m_connend_users.size() != 1) ||
                    (basePin->m_connend_users.count(connend) == 0))
            {
                continue;
            }

            // Collect the other occupied exclusive pins of this class and
            // connection cost, in deterministic pin (creation id) order.
            std::vector<ShapeConnectionPin *> targetPins;
            ShapeConnectionPinSet &pins =
                    connend->m_anchor_obj->m_connection_pins;
            for (ShapeConnectionPinSet::iterator pinIt = pins.begin();
                    pinIt != pins.end(); ++pinIt)
            {
                ShapeConnectionPin *pin = *pinIt;
                if ((pin == basePin) ||
                        (pin->m_class_id != connend->m_connection_pin_class_id) ||
                        !pin->m_exclusive ||
                        (pin->m_connection_cost != basePin->m_connection_cost) ||
                        (pin->m_connend_users.size() != 1))
                {
                    continue;
                }
                ConnEnd *ownerEnd = *pin->m_connend_users.begin();
                if (!ownerEnd || (ownerEnd == connend) ||
                        (ownerEnd->m_active_pin != pin) ||
                        (ownerEnd->m_conn_ref == nullptr) ||
                        (ownerEnd->m_anchor_obj != connend->m_anchor_obj) ||
                        (ownerEnd->m_connection_pin_class_id !=
                            connend->m_connection_pin_class_id))
                {
                    continue;
                }
                ConnRef *ownerConn = ownerEnd->m_conn_ref;
                if ((ownerConn == conn) || ownerConn->hasFixedRoute() ||
                        (ownerConn->routingType() != ConnType_Orthogonal) ||
                        (indexById.find(ownerConn->id()) == indexById.end()))
                {
                    continue;
                }
                targetPins.push_back(pin);
            }
            if (targetPins.empty())
            {
                continue;
            }

            ++connectorsCounted;
            performContinuationCheck(TransactionPhaseCrossingDetection,
                    connectorsCounted, limit);
            if (m_abort_transaction)
            {
                m_in_crossing_rerouting_stage = false;
                return;
            }

            for (size_t t = 0; t < targetPins.size(); ++t)
            {
                if (connectorsTried + 2 > limit)
                {
                    break;
                }
                ShapeConnectionPin *targetPin = targetPins[t];
                if ((connend->m_active_pin != basePin) ||
                        (targetPin->m_connend_users.size() != 1))
                {
                    break;
                }
                ConnEnd *ownerEnd = *targetPin->m_connend_users.begin();
                if (!ownerEnd || (ownerEnd->m_active_pin != targetPin) ||
                        (ownerEnd->m_conn_ref == nullptr))
                {
                    continue;
                }
                ConnRef *ownerConn = ownerEnd->m_conn_ref;
                std::map<unsigned int, size_t>::const_iterator ownerIt =
                        indexById.find(ownerConn->id());
                if (ownerIt == indexById.end())
                {
                    continue;
                }
                const size_t posOwner = allPosition[ownerConn];
                const size_t pairFirst = std::min(posConn, posOwner);
                const size_t pairSecond = std::max(posConn, posOwner);
                if (!triedSwapPairs.insert(
                        std::make_pair(pairFirst, pairSecond)).second)
                {
                    continue;
                }

                ensureBaseline();
                if (m_abort_transaction)
                {
                    restoreDisplayRoutes(rawRoutes);
                    m_in_crossing_rerouting_stage = false;
                    return;
                }
                const unsigned int baseCrossings = countPairCrossingsInRoutes(
                        allConns, finalBaseline, posConn, posOwner);
                if (baseCrossings == 0)
                {
                    continue;
                }

                ConnSnapshot snapA = takeSnapshot(conn);
                ConnSnapshot snapB = takeSnapshot(ownerConn);

                conn->freeActivePins();
                ownerConn->freeActivePins();
                connend->m_forced_pin = targetPin;
                ownerEnd->m_forced_pin = basePin;
                conn->makePathInvalid();
                ownerConn->makePathInvalid();
                conn->freeRoutes();
                ownerConn->freeRoutes();
                conn->generatePath();
                ownerConn->generatePath();
                connend->m_forced_pin = nullptr;
                ownerEnd->m_forced_pin = nullptr;
                connectorsTried += 2;

                const bool swapped = (connend->m_active_pin == targetPin) &&
                        (ownerEnd->m_active_pin == basePin) &&
                        conn->hasValidRoute() && ownerConn->hasValidRoute() &&
                        (conn->displayRoute().size() >= 2) &&
                        (ownerConn->displayRoute().size() >= 2);
                if (!swapped)
                {
                    restoreDisplayRoutes(rawRoutes);
                    restoreSnapshot(snapA);
                    restoreSnapshot(snapB);
                    if (m_abort_transaction)
                    {
                        m_in_crossing_rerouting_stage = false;
                        return;
                    }
                    continue;
                }
                const Polygon newRawA = conn->displayRoute();
                const Polygon newRawB = ownerConn->displayRoute();

                runNudgingForEvaluation();
                if (m_abort_transaction)
                {
                    restoreDisplayRoutes(rawRoutes);
                    restoreSnapshot(snapA);
                    restoreSnapshot(snapB);
                    m_in_crossing_rerouting_stage = false;
                    return;
                }
                const std::vector<Polygon> trialFinal =
                        snapshotDisplayRoutes();
                const unsigned int newCrossings = countPairCrossingsInRoutes(
                        allConns, trialFinal, posConn, posOwner);
                if (newCrossings < baseCrossings)
                {
                    // Keep the swapped pins and raw routes; later the normal
                    // transaction nudging produces the final routes.  The
                    // trial's final routes are already the baseline for the
                    // remaining candidates.
                    restoreDisplayRoutes(rawRoutes);
                    conn->m_display_route = newRawA;
                    ownerConn->m_display_route = newRawB;
                    rawRoutes[posConn] = newRawA;
                    rawRoutes[posOwner] = newRawB;
                    finalBaseline = trialFinal;
                    break;
                }
                restoreDisplayRoutes(rawRoutes);
                restoreSnapshot(snapA);
                restoreSnapshot(snapB);
            }
        }
    }

    m_in_crossing_rerouting_stage = false;
}


void Router::newBlockingShape(const Polygon& poly, int pid)
{
    // o  Check all visibility edges to see if this one shape
    //    blocks them.
    EdgeInf *finish = visGraph.end();
    for (EdgeInf *iter = visGraph.begin(); iter != finish ; )
    {
        EdgeInf *tmp = iter;
        iter = iter->lstNext;

        if (tmp->getDist() != 0)
        {
            std::pair<VertID, VertID> ids(tmp->ids());
            VertID eID1 = ids.first;
            VertID eID2 = ids.second;
            std::pair<Point, Point> points(tmp->points());
            Point e1 = points.first;
            Point e2 = points.second;
            bool blocked = false;

            bool countBorder = false;
            bool ep_in_poly1 = (eID1.isConnPt()) ? 
                    inPoly(poly, e1, countBorder) : false;
            bool ep_in_poly2 = (eID2.isConnPt()) ? 
                    inPoly(poly, e2, countBorder) : false;
            if (ep_in_poly1 || ep_in_poly2)
            {
                // Don't check edges that have a connector endpoint
                // and are inside the shape being added.
                continue;
            }

            bool seenIntersectionAtEndpoint = false;
            for (size_t pt_i = 0; pt_i < poly.size(); ++pt_i)
            {
                size_t pt_n = (pt_i == (poly.size() - 1)) ? 0 : pt_i + 1;
                const Point& pi = poly.ps[pt_i];
                const Point& pn = poly.ps[pt_n];
                if (segmentShapeIntersect(e1, e2, pi, pn, 
                        seenIntersectionAtEndpoint))
                {
                    blocked = true;
                    break;
                }
            }
            if (blocked)
            {
                db_printf("\tRemoving newly blocked edge (by shape %3d)"
                        "... \n\t\t", pid);
                tmp->alertConns();
                tmp->db_print();
                if (InvisibilityGrph)
                {
                    tmp->addBlocker(pid);
                }
                else
                {
                    delete tmp;
                }
            }
        }
    }
}


void Router::checkAllBlockedEdges(int pid)
{
    COLA_ASSERT(InvisibilityGrph);

    for (EdgeInf *iter = invisGraph.begin(); iter != invisGraph.end() ; )
    {
        EdgeInf *tmp = iter;
        iter = iter->lstNext;

        if (tmp->blocker() == -1)
        {
            tmp->alertConns();
            tmp->checkVis();
        }
        else if (tmp->blocker() == pid)
        {
            tmp->checkVis();
        }
    }
}


void Router::checkAllMissingEdges(void)
{
    COLA_ASSERT(!InvisibilityGrph);

    VertInf *first = vertices.connsBegin();

    VertInf *pend = vertices.end();
    for (VertInf *i = first; i != pend; i = i->lstNext)
    {
        VertID iID = i->id;

        // Check remaining, earlier vertices
        for (VertInf *j = first ; j != i; j = j->lstNext)
        {
            VertID jID = j->id;
            if (iID.isConnPt() && !iID.isConnectionPin() && 
                    (iID.objID != jID.objID))
            {
                // Don't keep visibility between edges of different conns
                continue;
            }

            // See if the edge is already there?
            bool found = (EdgeInf::existingEdge(i, j) != nullptr);

            if (!found)
            {
                // Didn't already exist, check.
                bool knownNew = true;
                EdgeInf::checkEdgeVisibility(i, j, knownNew);
            }
        }
    }
}


void Router::generateContains(VertInf *pt)
{
    if (!m_allows_polyline_routing)
    {
        return;
    }

    ContainsMap::iterator existing = contains.find(pt->id);
    if (existing != contains.end())
    {
        const ShapeSet& oldShapes = existing->second;
        for (ShapeSet::const_iterator shapeIt = oldShapes.begin();
                shapeIt != oldShapes.end(); ++shapeIt)
        {
            ContainedVerticesMap::iterator shapeVertices =
                    m_containedVertices.find(*shapeIt);
            if (shapeVertices != m_containedVertices.end())
            {
                shapeVertices->second.erase(pt->id);
                if (shapeVertices->second.empty())
                {
                    m_containedVertices.erase(shapeVertices);
                }
            }
        }
    }
    contains[pt->id].clear();
    enclosingClusters[pt->id].clear();

    // Don't count points on the border as being inside.
    bool countBorder = false;

    if (m_containsShapeBoxIndexDirty)
    {
        if (!m_containsShapeBoxIndex)
        {
            m_containsShapeBoxIndex = new ContainsShapeBoxIndex();
        }
        m_containsShapeBoxIndex->rebuild(m_obstacles);
        m_containsShapeBoxIndexDirty = false;
    }
    std::vector<Obstacle *> candidates;
    m_containsShapeBoxIndex->query(pt->point, candidates);

    // Compute enclosing shapes.
    for (size_t i = 0; i < candidates.size(); ++i)
    {
        Obstacle *obstacle = candidates[i];
        if (inPoly(obstacle->routingPolygon(), pt->point, countBorder))
        {
            contains[pt->id].insert(obstacle->id());
            m_containedVertices[obstacle->id()].insert(pt->id);
        }
    }

    // Computer enclosing Clusters
    ClusterRefList::const_iterator clFinish = clusterRefs.end();
    for (ClusterRefList::const_iterator i = clusterRefs.begin(); 
            i != clFinish; ++i)
    {
        if (inPolyGen((*i)->polygon(), pt->point))
        {
            enclosingClusters[pt->id].insert((*i)->id());
        }
    }
}


void Router::adjustClustersWithAdd(const PolygonInterface& poly, 
        const int p_cluster)
{
    for (VertInf *k = vertices.connsBegin(); k != vertices.shapesBegin();
            k = k->lstNext)
    {
        if (inPolyGen(poly, k->point))
        {
            enclosingClusters[k->id].insert(p_cluster);
        }
    }
}


void Router::adjustClustersWithDel(const int p_cluster)
{
    for (ContainsMap::iterator k = enclosingClusters.begin();
            k != enclosingClusters.end(); ++k)
    {
        (*k).second.erase(p_cluster);
    }
}


void Router::markAllConnectorsForReroutingOnly(void)
{
    for (ConnRefList::iterator it = connRefs.begin(); it != connRefs.end();
            ++it)
    {
        (*it)->m_needs_reroute_flag = true;
    }
}


void Router::markAllConnectorsForRerouting(void)
{
    // A cluster changes clusterCrossingPenalty for every connector, so routes
    // computed before the change may need to be redone (Aksem #135).
    markAllConnectorsForReroutingOnly();
    registerSettingsChange();
}


void Router::adjustContainsWithAdd(const Polygon& poly, const int p_shape)
{
    if (!m_allows_polyline_routing)
    {
        return;
    }

    // Don't count points on the border as being inside.
    bool countBorder = false;

    if (poly.empty())
    {
        // Preserve the old inPoly() behaviour for an empty polygon.
        for (VertInf *k = vertices.connsBegin(); k != vertices.shapesBegin();
                k = k->lstNext)
        {
            if (inPoly(poly, k->point, countBorder))
            {
                contains[k->id].insert(p_shape);
                m_containedVertices[p_shape].insert(k->id);
            }
        }
        return;
    }

    // Only connector vertices within the polygon's bounding box can be
    // inside it.  Visit those through the position index instead of testing
    // every pin for every added shape (Aksem #84).
    const Box box = poly.offsetBoundingBox(0.0);
    std::vector<VertInf *> candidates;
    vertices.connVerticesInBox(box, candidates);
    for (size_t i = 0; i < candidates.size(); ++i)
    {
        VertInf *k = candidates[i];
        if (inPoly(poly, k->point, countBorder))
        {
            contains[k->id].insert(p_shape);
            m_containedVertices[p_shape].insert(k->id);
        }
    }
}


void Router::adjustContainsWithDel(const int p_shape)
{
    if (!m_allows_polyline_routing)
    {
        return;
    }

    ContainedVerticesMap::iterator shapeVertices =
            m_containedVertices.find(p_shape);
    if (shapeVertices == m_containedVertices.end())
    {
        return;
    }
    const std::set<VertID>& vertexIDs = shapeVertices->second;
    for (std::set<VertID>::const_iterator it = vertexIDs.begin();
            it != vertexIDs.end(); ++it)
    {
        ContainsMap::iterator entry = contains.find(*it);
        if (entry != contains.end())
        {
            entry->second.erase(p_shape);
        }
    }
    m_containedVertices.erase(shapeVertices);
}


#ifdef SELECTIVE_DEBUG
static double AngleAFromThreeSides(const double a, const double b,
        const double c)
{
    // returns angle A, the angle opposite from side a, in radians
    return acos((pow(b, 2) + pow(c, 2) - pow(a, 2)) / (2 * b * c));
}
#endif

// Given an deleted obstacle, uses a simple heauristic to determine polyline
// connectors that may now have a better path through the region occupied by
// the shape and mark them as needing to be rerouted.
// See the "Incremental Connector Routing" paper which explains this code.
//
void Router::markPolylineConnectorsNeedingReroutingForDeletedObstacle(
        Obstacle *obstacle)
{
    if (RubberBandRouting)
    {
        // When rubber-band routing, we do not reroute connectors that
        // may have a better route, only invalid connectors.
        return;
    }

    COLA_ASSERT(SelectiveReroute);

    // For each connector...
    ConnRefList::const_iterator endIt = connRefs.end();
    for (ConnRefList::const_iterator it = connRefs.begin(); it != endIt; ++it)
    {
        ConnRef *conn = (*it);

        if (conn->m_route.empty())
        {
            // Ignore uninitialised connectors.
            continue;
        }
        else if (conn->m_needs_reroute_flag)
        {
            // Already marked, so skip.
            continue;
        }
        else if (conn->routingType() != ConnType_PolyLine)
        {
            // This test only works for polyline connectors, so skip others.
            continue;
        }

        Point start = conn->m_route.ps[0];
        Point end = conn->m_route.ps[conn->m_route.size() - 1];

        double conndist = conn->m_route_dist;

        double estdist;
        double e1, e2;

        // For each vertex of the obstacle...
        VertInf *beginV = obstacle->firstVert();
        VertInf *endV = obstacle->lastVert()->lstNext;
        for (VertInf *i = beginV; i != endV; i = i->lstNext)
        {
            const Point& p1 = i->point;
            const Point& p2 = i->shNext->point;

            double offy;
            double a;
            double b;
            double c;
            double d;

            double min;
            double max;

            if (p1.y == p2.y)
            {
                // Standard case
                offy = p1.y;
                a = start.x;
                b = start.y - offy;
                c = end.x;
                d = end.y - offy;

                min = std::min(p1.x, p2.x);
                max = std::max(p1.x, p2.x);
            }
            else if (p1.x == p2.x)
            {
                // Other Standard case
                offy = p1.x;
                a = start.y;
                b = start.x - offy;
                c = end.y;
                d = end.x - offy;

                min = std::min(p1.y, p2.y);
                max = std::max(p1.y, p2.y);
            }
            else
            {
                // Need to do rotation
                Point n_p2(p2.x - p1.x, p2.y - p1.y);
                Point n_start(start.x - p1.x, start.y - p1.y);
                Point n_end(end.x - p1.x, end.y - p1.y);
                //db_printf("n_p2:    (%.1f, %.1f)\n", n_p2.x, n_p2.y);
                //db_printf("n_start: (%.1f, %.1f)\n", n_start.x, n_start.y);
                //db_printf("n_end:   (%.1f, %.1f)\n", n_end.x, n_end.y);

                double theta = 0 - atan2(n_p2.y, n_p2.x);
                //db_printf("theta = %.2f\n", theta * (180 / PI));

                Point r_p1(0, 0);
                Point r_p2 = n_p2;
                start = n_start;
                end = n_end;

                double cosv = cos(theta);
                double sinv = sin(theta);

                r_p2.x = cosv * n_p2.x - sinv * n_p2.y;
                r_p2.y = cosv * n_p2.y + sinv * n_p2.x;
                start.x = cosv * n_start.x - sinv * n_start.y;
                start.y = cosv * n_start.y + sinv * n_start.x;
                end.x = cosv * n_end.x - sinv * n_end.y;
                end.y = cosv * n_end.y + sinv * n_end.x;
                //db_printf("r_p2:    (%.1f, %.1f)\n", r_p2.x, r_p2.y);
                //db_printf("r_start: (%.1f, %.1f)\n", start.x, start.y);
                //db_printf("r_end:   (%.1f, %.1f)\n", end.x, end.y);

                // This might be slightly off.
                if (fabs(r_p2.y) > 0.0001)
                {
                    db_printf("r_p2.y: %f != 0\n", r_p2.y);
                }
                r_p2.y = 0;

                offy = r_p1.y;
                a = start.x;
                b = start.y - offy;
                c = end.x;
                d = end.y - offy;

                min = std::min(r_p1.x, r_p2.x);
                max = std::max(r_p1.x, r_p2.x);

            }

            double x;
            if ((b + d) == 0)
            {
                db_printf("WARNING: (b + d) == 0\n");
                d = d * -1;
            }

            if ((b == 0) && (d == 0))
            {
                db_printf("WARNING: b == d == 0\n");
                if (((a < min) && (c < min)) ||
                        ((a > max) && (c > max)))
                {
                    // It's going to get adjusted.
                    x = a;
                }
                else
                {
                    continue;
                }
            }
            else
            {
                x = ((b*c) + (a*d)) / (b + d);
            }

            //db_printf("%.1f, %.1f, %.1f, %.1f\n", a, b, c, d);
            //db_printf("x = %.1f\n", x);

            x = std::max(min, x);
            x = std::min(max, x);

            //db_printf("x = %.1f\n", x);

            Point xp;
            if (p1.x == p2.x)
            {
                xp.x = offy;
                xp.y = x;
            }
            else
            {
                xp.x = x;
                xp.y = offy;
            }
            //db_printf("(%.1f, %.1f)\n", xp.x, xp.y);

            e1 = euclideanDist(start, xp);
            e2 = euclideanDist(xp, end);
            estdist = e1 + e2;


            //db_printf("is %.1f < %.1f\n", estdist, conndist);
            if (estdist < conndist)
            {
#ifdef SELECTIVE_DEBUG
                //double angle = AngleAFromThreeSides(dist(start, end),
                //        e1, e2);
                db_printf("[%3d] - Possible better path found (%.1f < %.1f)\n",
                        conn->_id, estdist, conndist);
#endif
                conn->m_needs_reroute_flag = true;
                break;
            }

        }
    }
}


ConnType Router::validConnType(const ConnType select) const
{
    if (select != ConnType_None)
    {
        if ((select == ConnType_Orthogonal) && m_allows_orthogonal_routing)
        {
            return ConnType_Orthogonal;
        }
        else if ((select == ConnType_PolyLine) && m_allows_polyline_routing)
        {
            return ConnType_PolyLine;
        }
    }

    if (m_allows_polyline_routing)
    {
        return ConnType_PolyLine;
    }
    else if (m_allows_orthogonal_routing)
    {
        return ConnType_Orthogonal;
    }
    return ConnType_None;
}


void Router::setRoutingParameter(const RoutingParameter parameter,
        const double value)
{
    COLA_ASSERT(parameter < lastRoutingParameterMarker);
    if (value < 0)
    {
        // Set some sensible parameter value for the parameter being 'active'.
        switch (parameter)
        {
            case segmentPenalty:
                m_routing_parameters[parameter] = 50;
                break;
            case fixedSharedPathPenalty:
                m_routing_parameters[parameter] = 110;
                break;
            case anglePenalty:
                m_routing_parameters[parameter] = 50;
                break;
            case crossingPenalty:
                m_routing_parameters[parameter] = 200;
                break;
            case clusterCrossingPenalty:
                m_routing_parameters[parameter] = 4000;
                break;
            case idealNudgingDistance:
                m_routing_parameters[parameter] = 4.0;
                break;
            case portDirectionPenalty:
                m_routing_parameters[parameter] = 100;
                break;
            default:
                m_routing_parameters[parameter] = 50;
                break;
        }
    }
    else
    {
        m_routing_parameters[parameter] = value;
    }
    m_containsShapeBoxIndexDirty = true;
    m_settings_changes = true;
}


double Router::routingParameter(const RoutingParameter parameter) const
{
    COLA_ASSERT(parameter < lastRoutingParameterMarker);
    return m_routing_parameters[parameter];
}


void Router::setRoutingOption(const RoutingOption option, const bool value)
{
    COLA_ASSERT(option < lastRoutingOptionMarker);
    m_routing_options[option] = value;
    m_settings_changes = true;
}


bool Router::routingOption(const RoutingOption option) const
{
    COLA_ASSERT(option < lastRoutingOptionMarker);
    return m_routing_options[option];
}


void Router::setRoutingPenalty(const RoutingParameter penType,
        const double penValue)
{
    setRoutingParameter(penType, penValue);
}

void Router::registerSettingsChange(void)
{
    m_settings_changes = true;
}

HyperedgeRerouter *Router::hyperedgeRerouter(void)
{
    return &m_hyperedge_rerouter;
}


bool Router::isInCrossingPenaltyReroutingStage(void) const
{
    return m_in_crossing_rerouting_stage;
}


void Router::printInfo(void)
{
    FILE *fp = stdout;
    fprintf(fp, "\nVisibility Graph info:\n");
    fprintf(fp, "----------------------\n");

    unsigned int currshape = 0;
    int st_shapes = 0;
    int st_vertices = 0;
    int st_endpoints = 0;
    int st_valid_shape_visedges = 0;
    int st_valid_endpt_visedges = 0;
    int st_orthogonal_visedges = 0;
    int st_invalid_visedges = 0;
    VertInf *finish = vertices.end();
    for (VertInf *t = vertices.connsBegin(); t != finish; t = t->lstNext)
    {
        VertID pID = t->id;

        if (!(pID.isConnPt()) && (pID.objID != currshape))
        {
            currshape = pID.objID;
            st_shapes++;
        }
        if (!(pID.isConnPt()))
        {
            st_vertices++;
        }
        else
        {
            // The shape 0 ones are temporary and not considered.
            st_endpoints++;
        }
    }
    for (EdgeInf *t = visGraph.begin(); t != visGraph.end();
            t = t->lstNext)
    {
        std::pair<VertID, VertID> idpair = t->ids();

        if (idpair.first.isConnPt() || idpair.second.isConnPt())
        {
            st_valid_endpt_visedges++;
        }
        else
        {
            st_valid_shape_visedges++;
        }
    }
    for (EdgeInf *t = invisGraph.begin(); t != invisGraph.end();
            t = t->lstNext)
    {
        st_invalid_visedges++;
    }
    for (EdgeInf *t = visOrthogGraph.begin(); t != visOrthogGraph.end();
            t = t->lstNext)
    {
        st_orthogonal_visedges++;
    }
    fprintf(fp, "Number of shapes: %d\n", st_shapes);
    fprintf(fp, "Number of vertices: %d (%d real, %d endpoints)\n",
            st_vertices + st_endpoints, st_vertices, st_endpoints);
    fprintf(fp, "Number of orthog_vis_edges: %d\n", st_orthogonal_visedges);
    fprintf(fp, "Number of vis_edges: %d (%d valid [%d normal, %d endpt], "
            "%d invalid)\n", st_valid_shape_visedges + st_invalid_visedges +
            st_valid_endpt_visedges, st_valid_shape_visedges +
            st_valid_endpt_visedges, st_valid_shape_visedges,
            st_valid_endpt_visedges, st_invalid_visedges);
    fprintf(fp, "----------------------\n");
    fprintf(fp, "checkVisEdge tally: %d\n", st_checked_edges);
    fprintf(fp, "----------------------\n");

#ifdef AVOID_PROFILE
    timers.printAll(fp);
    timers.reset();
#endif
}


static const double LIMIT = 100000000;

static void reduceRange(double& val)
{
    val = std::min(val, LIMIT);
    val = std::max(val, -LIMIT);
}


//=============================================================================
// The following methods are for testing and debugging.


bool Router::existsOrthogonalSegmentOverlap(const bool atEnds)
{
    ConnRefList::iterator fin = connRefs.end();
    for (ConnRefList::iterator i = connRefs.begin(); i != fin; ++i) 
    {
        Avoid::Polygon iRoute = (*i)->displayRoute();
        ConnRefList::iterator j = i;
        for (++j; j != fin; ++j) 
        {
            // Determine if this pair overlap
            Avoid::Polygon jRoute = (*j)->displayRoute();
            ConnectorCrossings cross(iRoute, true, jRoute, *i, *j);
            cross.checkForBranchingSegments = true;
            for (size_t jInd = 1; jInd < jRoute.size(); ++jInd)
            {
                const bool finalSegment = ((jInd + 1) == jRoute.size());
                cross.countForSegment(jInd, finalSegment);
                
                if ((cross.crossingFlags & CROSSING_SHARES_PATH) && 
                    (atEnds || 
                     !(cross.crossingFlags & CROSSING_SHARES_PATH_AT_END))) 
                {
                    // We are looking for fixedSharedPaths and there is a
                    // fixedSharedPath.
                    return true;
                }
            }
        }
    }
    return false;
}


bool Router::existsOrthogonalFixedSegmentOverlap(const bool atEnds)
{
    ConnRefList::iterator fin = connRefs.end();
    for (ConnRefList::iterator i = connRefs.begin(); i != fin; ++i) 
    {
        Avoid::Polygon iRoute = (*i)->displayRoute();
        ConnRefList::iterator j = i;
        for (++j; j != fin; ++j) 
        {
            // Determine if this pair overlap
            Avoid::Polygon jRoute = (*j)->displayRoute();
            ConnectorCrossings cross(iRoute, true, jRoute, *i, *j);
            cross.checkForBranchingSegments = true;
            for (size_t jInd = 1; jInd < jRoute.size(); ++jInd)
            {
                const bool finalSegment = ((jInd + 1) == jRoute.size());
                cross.countForSegment(jInd, finalSegment);
                
                if ((cross.crossingFlags & CROSSING_SHARES_PATH) && 
                    (cross.crossingFlags & CROSSING_SHARES_FIXED_SEGMENT) &&
                    (atEnds || 
                     !(cross.crossingFlags & CROSSING_SHARES_PATH_AT_END))) 
                {
                    // We are looking for fixedSharedPaths and there is a
                    // fixedSharedPath.
                    return true;
                }
            }
        }
    }
    return false;
}


bool Router::existsOrthogonalTouchingPaths(void)
{
    ConnRefList::iterator fin = connRefs.end();
    for (ConnRefList::iterator i = connRefs.begin(); i != fin; ++i) 
    {
        Avoid::Polygon iRoute = (*i)->displayRoute();
        ConnRefList::iterator j = i;
        for (++j; j != fin; ++j) 
        {
            // Determine if this pair overlap
            Avoid::Polygon jRoute = (*j)->displayRoute();
            ConnectorCrossings cross(iRoute, true, jRoute, *i, *j);
            cross.checkForBranchingSegments = true;
            for (size_t jInd = 1; jInd < jRoute.size(); ++jInd)
            {
                const bool finalSegment = ((jInd + 1) == jRoute.size());
                cross.countForSegment(jInd, finalSegment);
                
                if (cross.crossingFlags & CROSSING_TOUCHES) 
                {
                    return true;
                }
            }
        }
    }
    return false;
}


// Counts the number of crossings between all connectors.
//
// If optimisedForConnectorType is set, This will only count crossings 
// between orthogonal connectors if they appear at segment endpoints. 
// Thus, it can be used on raw connectors but not on simplified orthogonal
// connectors.
//
int Router::existsCrossings(const bool optimisedForConnectorType)
{
    int count = 0;
    ConnRefList::iterator fin = connRefs.end();
    for (ConnRefList::iterator i = connRefs.begin(); i != fin; ++i) 
    {
        Avoid::Polygon iRoute = (*i)->displayRoute();
        ConnRefList::iterator j = i;
        for (++j; j != fin; ++j) 
        {
            // Determine if this pair overlap
            Avoid::Polygon jRoute = (*j)->displayRoute();
            ConnRef *iConn = (optimisedForConnectorType) ? *i : nullptr;
            ConnRef *jConn = (optimisedForConnectorType) ? *j : nullptr;
            ConnectorCrossings cross(iRoute, true, jRoute, iConn, jConn);
            cross.checkForBranchingSegments = true;
            for (size_t jInd = 1; jInd < jRoute.size(); ++jInd)
            {
                const bool finalSegment = ((jInd + 1) == jRoute.size());
                
                // Normal crossings aren't counted if we pass the pointers
                // for the connectors, so don't pass them.
                cross.countForSegment(jInd, finalSegment);
                
                count += cross.crossingCount;
            }
        }
    }
    return count;
}

// Looks for non-orthogonal segments in orthogonal connectors and 
// returns true if it finds any.
bool Router::existsInvalidOrthogonalPaths(void)
{
    // For each connector...
    ConnRefList::iterator fin = connRefs.end();
    for (ConnRefList::iterator i = connRefs.begin(); i != fin; ++i) 
    {
        // If it is an orthogonal connector...
        if ((*i)->routingType() == Avoid::ConnType_Orthogonal)
        {
            // Check each segment of the path...
            Avoid::Polygon iRoute = (*i)->displayRoute();
            for (size_t iInd = 1; iInd < iRoute.size(); ++iInd)
            {
                // And if it isn't either vertical or horizontal...
                if ( (iRoute.at(iInd - 1).x != iRoute.at(iInd).x) &&
                     (iRoute.at(iInd - 1).y != iRoute.at(iInd).y) )
                {
                    // Then we've found an invalid path.
                    return true;
                }
            }
        }
    }
    return false;
}


void Router::setTopologyAddon(TopologyAddonInterface *topologyAddon)
{
    COLA_ASSERT(m_topology_addon);
    delete m_topology_addon;
    if (topologyAddon)
    {
        m_topology_addon = topologyAddon->clone();
    }
    else
    {
        m_topology_addon = new TopologyAddonInterface();
    }
    registerSettingsChange();
}

void Router::improveOrthogonalTopology(void)
{
    COLA_ASSERT(m_topology_addon);
    m_topology_addon->improveOrthogonalTopology(this);
}

void Router::outputInstanceToSVG(std::string instanceName)
{
    // Save current locale
    char* originalLocale = setlocale(LC_NUMERIC, nullptr);
    // Set locale to "C" to enforce decimal point
    setlocale(LC_NUMERIC, "C");

    std::string filename;
    if (!instanceName.empty())
    {
        filename = instanceName;
    }
    else
    {
        filename = "libavoid-debug";
    }
    filename += ".svg";
    FILE *fp = fopen(filename.c_str(), "w");

    if (fp == nullptr)
    {
        return;
    }

    double minX = LIMIT;
    double minY = LIMIT;
    double maxX = -LIMIT;
    double maxY = -LIMIT;

    VertInf *curr = vertices.connsBegin();
    while (curr)
    {
        Point p = curr->point;

        reduceRange(p.x);
        reduceRange(p.y);
        
        if (p.x > -LIMIT)
        {
            minX = std::min(minX, p.x);
        }
        if (p.x < LIMIT)
        {
            maxX = std::max(maxX, p.x);
        }
        if (p.y > -LIMIT)
        {
            minY = std::min(minY, p.y);
        }
        if (p.y < LIMIT)
        {
            maxY = std::max(maxY, p.y);
        }
        curr = curr->lstNext;
    }
    minX -= 8;
    minY -= 8;
    maxX += 8;
    maxY += 8;

    fprintf(fp, "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n");
    fprintf(fp, "<svg xmlns:inkscape=\"http://www.inkscape.org/namespaces/inkscape\" xmlns=\"http://www.w3.org/2000/svg\" width=\"100%%\" height=\"100%%\" viewBox=\"%g %g %g %g\">\n", minX, minY, maxX - minX, maxY - minY);

    // Output source code to generate this instance of the router.
    fprintf(fp, "<!-- Source code to generate this instance:\n");
    fprintf(fp, "#include \"libavoid/libavoid.h\"\n");
    if (m_topology_addon->outputCode(nullptr))
    {
        fprintf(fp, "#include \"libcola/cola.h\"\n");
        fprintf(fp, "#include \"libtopology/orthogonal_topology.h\"\n");
        fprintf(fp, "using namespace cola;\n");
    }
    fprintf(fp, "using namespace Avoid;\n");
    fprintf(fp, "int main(void) {\n");
    fprintf(fp, "    Router *router = new Router(");
    if (m_allows_polyline_routing)
    {
        fprintf(fp, "PolyLineRouting");
    }
    if (m_allows_polyline_routing && m_allows_orthogonal_routing)
    {
        fprintf(fp, " | ");
    }
    if (m_allows_orthogonal_routing)
    {
        fprintf(fp, "OrthogonalRouting");
    }
    fprintf(fp, ");\n");
    for (size_t p = 0; p < lastRoutingParameterMarker; ++p)
    {
        fprintf(fp, "    router->setRoutingParameter((RoutingParameter)%lu, %g);\n", 
                (unsigned long)p, m_routing_parameters[p]);
    }
    for (size_t p = 0; p < lastRoutingOptionMarker; ++p)
    {
        fprintf(fp, "    router->setRoutingOption((RoutingOption)%lu, %s);\n", 
                (unsigned long)p, (m_routing_options[p]) ? "true" : "false");
    }
    fprintf(fp, "    Polygon polygon;\n");
    fprintf(fp, "    ConnRef *connRef = nullptr;\n");
    fprintf(fp, "    ConnEnd srcPt;\n");
    fprintf(fp, "    ConnEnd dstPt;\n");
    fprintf(fp, "    ConnEnd heConnPt;\n");
    fprintf(fp, "    PolyLine newRoute;\n");
    fprintf(fp, "    ShapeConnectionPin *connPin = nullptr;\n");
    fprintf(fp, "\n");
    ClusterRefList::reverse_iterator revClusterRefIt = clusterRefs.rbegin();
    while (revClusterRefIt != clusterRefs.rend())
    {
        ClusterRef *cRef = *revClusterRefIt;
        fprintf(fp, "    polygon = Polygon(%lu);\n", 
                (unsigned long)cRef->polygon().size());
        for (size_t i = 0; i <cRef->polygon().size(); ++i)
        {
            fprintf(fp, "    polygon.ps[%lu] = Point(%g, %g);\n", 
                    (unsigned long)i, cRef->polygon().at(i).x,
                    cRef->polygon().at(i).y);
        }
        fprintf(fp, "    new ClusterRef(router, polygon, %u);\n", cRef->id());
        ++revClusterRefIt;
    }
    ObstacleList::reverse_iterator revObstacleIt = m_obstacles.rbegin();
    while (revObstacleIt != m_obstacles.rend())
    {
        Obstacle *obstacle = *revObstacleIt;
        obstacle->outputCode(fp);
        ++revObstacleIt;
    }
    ConnRefList::reverse_iterator revConnRefIt = connRefs.rbegin();
    while (revConnRefIt != connRefs.rend())
    {
        ConnRef *connRef = *revConnRefIt;
        connRef->outputCode(fp);
        ++revConnRefIt;
    }

    m_topology_addon->outputCode(fp);

    fprintf(fp, "    router->processTransaction();\n");
    fprintf(fp, "    router->outputInstanceToSVG();\n");

    m_topology_addon->outputDeletionCode(fp);
    fprintf(fp, "    delete router;\n");
    fprintf(fp, "    return 0;\n");
    fprintf(fp, "};\n");
    fprintf(fp, "-->\n");

    fprintf(fp, "<g inkscape:groupmode=\"layer\" "
            "inkscape:label=\"Clusters\">\n");
    revClusterRefIt = clusterRefs.rbegin();
    while (revClusterRefIt != clusterRefs.rend())
    {
        ClusterRef *cRef = *revClusterRefIt;
        ++revClusterRefIt;
        // An empty polygon (cluster emptied when its shapes were freed, or
        // given no/degenerate points) has nothing valid to draw.
        if (!cRef->polygon().empty())
        {
            fprintf(fp, "<path id=\"cluster-%u\" style=\"stroke-width: 1px; "
                    "stroke: black; fill: green; opacity: 0.1;\" d=\"",
                    cRef->id());
            for (size_t i = 0; i < cRef->polygon().size(); ++i)
            {
                fprintf(fp, "%c %g %g ", ((i == 0) ? 'M' : 'L'),
                        cRef->polygon().at(i).x, cRef->polygon().at(i).y);
            }
            fprintf(fp, "Z\" />\n");
        }

        if (!cRef->rectangularPolygon().empty())
        {
            fprintf(fp, "<path id=\"cluster-%u-rect\" style=\"stroke-width: "
                    "1px; stroke: black; fill: green; opacity: 0.1;\" d=\"",
                    cRef->id());
            for (size_t i = 0; i < cRef->rectangularPolygon().size(); ++i)
            {
                fprintf(fp, "%c %g %g ", ((i == 0) ? 'M' : 'L'),
                        cRef->rectangularPolygon().at(i).x,
                        cRef->rectangularPolygon().at(i).y);
            }
            fprintf(fp, "Z\" />\n");
        }
    }
    fprintf(fp, "</g>\n");

    fprintf(fp, "<g inkscape:groupmode=\"layer\" "
    "style=\"display: none;\" "
            "inkscape:label=\"ShapePolygons\">\n");
    ObstacleList::iterator obstacleIt = m_obstacles.begin();
    while (obstacleIt != m_obstacles.end())
    {
        Obstacle *obstacle = *obstacleIt;
        bool isShape = (nullptr != dynamic_cast<ShapeRef *> (obstacle));

        if ( ! isShape )
        {
            // Don't output obstacles here, for now.
            ++obstacleIt;
            continue;
        }

        fprintf(fp, "<path id=\"poly-%u\" style=\"stroke-width: 1px; "
                "stroke: black; fill: %s; fill-opacity: 0.3;\" d=\"", 
                obstacle->id(), (isShape) ? "grey" : "red");
        for (size_t i = 0; i < obstacle->polygon().size(); ++i)
        {
            fprintf(fp, "%c %g %g ", ((i == 0) ? 'M' : 'L'), 
                    obstacle->polygon().at(i).x, obstacle->polygon().at(i).y);
        }
        fprintf(fp, "Z\" />\n");
        ++obstacleIt;
    }
    fprintf(fp, "</g>\n");

    fprintf(fp, "<g inkscape:groupmode=\"layer\" "
    "style=\"display: none;\" "
            "inkscape:label=\"ObstaclePolygons\">\n");
    obstacleIt = m_obstacles.begin();
    while (obstacleIt != m_obstacles.end())
    {
        Obstacle *obstacle = *obstacleIt;
        bool isShape = (nullptr != dynamic_cast<ShapeRef *> (obstacle));

        if ( ! isShape )
        {
            // Don't output obstacles here, for now.
            ++obstacleIt;
            continue;
        }

        Polygon polygon = obstacle->routingPolygon();
        fprintf(fp, "<path id=\"poly-%u\" style=\"stroke-width: 1px; "
                "stroke: black; fill: %s; fill-opacity: 0.3;\" d=\"", 
                obstacle->id(), (isShape) ? "grey" : "red");
        for (size_t i = 0; i < polygon.size(); ++i)
        {
            fprintf(fp, "%c %g %g ", ((i == 0) ? 'M' : 'L'), 
                    polygon.at(i).x, polygon.at(i).y);
        }
        fprintf(fp, "Z\" />\n");
        ++obstacleIt;
    }
    fprintf(fp, "</g>\n");

    fprintf(fp, "<g inkscape:groupmode=\"layer\" "
            "style=\"display: none;\" "
            "inkscape:label=\"IdealJunctions\">\n");
    for (ObstacleList::iterator junctionIt = m_obstacles.begin();
            junctionIt != m_obstacles.end(); ++junctionIt)
    {
        JunctionRef *junction = dynamic_cast<JunctionRef *> (*junctionIt);
        if (junction)
        {
            fprintf(fp, "<circle id=\"idealJunction-%u\" cx=\"%g\" cy=\"%g\" "
                    "r=\"8\" style=\"stroke: none; fill: %s; "
                    "fill-opacity: 0.5;\"  />\n", junction->id(), 
                    junction->recommendedPosition().x, 
                    junction->recommendedPosition().y, "green");
        }

    }
    fprintf(fp, "</g>\n");

    fprintf(fp, "<g inkscape:groupmode=\"layer\" "
            "inkscape:label=\"ObstacleRects\">\n");
    obstacleIt = m_obstacles.begin();
    while (obstacleIt != m_obstacles.end())
    {
        Obstacle *obstacle = *obstacleIt;
        bool isShape = (nullptr != dynamic_cast<ShapeRef *> (obstacle));

        if ( ! isShape )
        {
            // Don't output obstacles here, for now.
            ++obstacleIt;
            continue;
        }

        Box bBox = obstacle->routingBox();

        fprintf(fp, "<rect id=\"rect-%u\" x=\"%g\" y=\"%g\" width=\"%g\" "
                "height=\"%g\" style=\"stroke-width: 1px; stroke: black; "
                "fill: grey; stroke-opacity: 0.1; fill-opacity: 0.1;\" />\n",
                obstacle->id(), bBox.min.x, bBox.min.y, 
                bBox.max.x - bBox.min.x, bBox.max.y - bBox.min.y);
        ++obstacleIt;
    }
    fprintf(fp, "</g>\n");

    fprintf(fp, "<g inkscape:groupmode=\"layer\" "
            "inkscape:label=\"VisGraph\""
            ">\n");
    EdgeInf *finish = nullptr;
    fprintf(fp, "<g inkscape:groupmode=\"layer\" "
            "style=\"display: none;\" "
            "inkscape:label=\"VisGraph-shape\""
            ">\n");
    finish = visGraph.end();
    for (EdgeInf *t = visGraph.begin(); t != finish; t = t->lstNext)
    {
        std::pair<VertID, VertID> ids = t->ids();
        bool isConn = ids.first.isConnPt() || ids.second.isConnPt();
        if (isConn)
        {
            continue;
        }
        std::pair<Point, Point> ptpair = t->points();
        Point p1 = ptpair.first;
        Point p2 = ptpair.second;
        
        reduceRange(p1.x);
        reduceRange(p1.y);
        reduceRange(p2.x);
        reduceRange(p2.y);
        
        fprintf(fp, "<path d=\"M %g %g L %g %g\" "
                "style=\"fill: none; stroke: %s; stroke-width: 1px;\" />\n", 
                p1.x, p1.y, p2.x, p2.y,
                (ids.first.isConnPt() || ids.second.isConnPt()) ? "blue" :
                "red");
    }
    fprintf(fp, "</g>\n");
    fprintf(fp, "<g inkscape:groupmode=\"layer\" "
            "style=\"display: none;\" "
            "inkscape:label=\"VisGraph-conn\""
            ">\n");
    finish = visGraph.end();
    for (EdgeInf *t = visGraph.begin(); t != finish; t = t->lstNext)
    {
        std::pair<VertID, VertID> ids = t->ids();
        bool isConn = ids.first.isConnPt() || ids.second.isConnPt();
        if (!isConn)
        {
            continue;
        }
        std::pair<Point, Point> ptpair = t->points();
        Point p1 = ptpair.first;
        Point p2 = ptpair.second;
        
        reduceRange(p1.x);
        reduceRange(p1.y);
        reduceRange(p2.x);
        reduceRange(p2.y);
        
        fprintf(fp, "<path d=\"M %g %g L %g %g\" "
                "style=\"fill: none; stroke: %s; stroke-width: 1px;\" />\n", 
                p1.x, p1.y, p2.x, p2.y,
                (ids.first.isConnPt() || ids.second.isConnPt()) ? "blue" :
                "red");
    }
    fprintf(fp, "</g>\n");
    fprintf(fp, "</g>\n");

    fprintf(fp, "<g inkscape:groupmode=\"layer\" "
            "style=\"display: none;\" "
            "inkscape:label=\"OrthogVisGraph\">\n");
    finish = visOrthogGraph.end();
    for (EdgeInf *t = visOrthogGraph.begin(); t != finish; t = t->lstNext)
    {
        std::pair<Point, Point> ptpair = t->points();
        Point p1 = ptpair.first;
        Point p2 = ptpair.second;
        
        reduceRange(p1.x);
        reduceRange(p1.y);
        reduceRange(p2.x);
        reduceRange(p2.y);
        
        std::pair<VertID, VertID> ids = t->ids();

        fprintf(fp, "<path d=\"M %g %g L %g %g\" "
                "style=\"fill: none; stroke: %s; stroke-width: 1px;\" />\n", 
                p1.x, p1.y, p2.x, p2.y,
                (ids.first.isConnPt() || ids.second.isConnPt()) ? "green" : 
                "red");
    }
    fprintf(fp, "</g>\n");

    fprintf(fp, "<g inkscape:groupmode=\"layer\" "
            "style=\"display: none;\" "
            "inkscape:label=\"RawConnectors\""
            ">\n");
    ConnRefList::iterator connRefIt = connRefs.begin();
    while (connRefIt != connRefs.end())
    {
        ConnRef *connRef = *connRefIt;
    
        PolyLine route = connRef->route();
        if (!route.empty())
        {
            fprintf(fp, "<path id=\"raw-%u\" d=\"M %g %g ", connRef->id(),
                    route.ps[0].x, route.ps[0].y);
            for (size_t i = 1; i < route.size(); ++i)
            {
                fprintf(fp, "L %g %g ", route.ps[i].x, route.ps[i].y);
            }
            fprintf(fp, "\" ");
            if (connRef->src() && connRef->dst())
            {
                fprintf(fp, "debug=\"src: %d dst: %d\" ",
                        connRef->src()->visDirections,
                        connRef->dst()->visDirections);
            }
            fprintf(fp, "style=\"fill: none; stroke: black; "
                    "stroke-width: 1px;\" />\n");
        }

        ++connRefIt;
    }
    fprintf(fp, "</g>\n");

    fprintf(fp, "<g inkscape:groupmode=\"layer\" "
            "style=\"display: none;\" "
            "inkscape:label=\"CurvedDisplayConnectors\""
            ">\n");
    connRefIt = connRefs.begin();
    while (connRefIt != connRefs.end())
    {
        ConnRef *connRef = *connRefIt;
    
        PolyLine route = connRef->displayRoute().curvedPolyline(8);
        if (!route.empty())
        {
            fprintf(fp, "<path id=\"curved-%u\" d=\"M %g %g ", connRef->id(),
                    route.ps[0].x, route.ps[0].y);
            for (size_t i = 1; i < route.size(); ++i)
            {
                if (route.ts[i] == 'C')
                {
                    fprintf(fp, "%c %g %g %g %g %g %g", route.ts[i], 
                            route.ps[i].x, route.ps[i].y,
                            route.ps[i+1].x, route.ps[i+1].y,
                            route.ps[i+2].x, route.ps[i+2].y);
                    i += 2;
                }
                else
                {
                    fprintf(fp, "%c %g %g ", route.ts[i], 
                            route.ps[i].x, route.ps[i].y);
                }
            }
            fprintf(fp, "\" ");
            if (connRef->src() && connRef->dst())
            {
                fprintf(fp, "debug=\"src: %d dst: %d\" ",
                        connRef->src()->visDirections,
                        connRef->dst()->visDirections);
            }
            fprintf(fp, "style=\"fill: none; stroke: black; "
                    "stroke-width: 1px;\" />\n");
        }
        
        ++connRefIt;
    }
    fprintf(fp, "</g>\n");


    fprintf(fp, "<g inkscape:groupmode=\"layer\" "
            "inkscape:label=\"DisplayConnectors\""
            ">\n");
    connRefIt = connRefs.begin();
    while (connRefIt != connRefs.end())
    {
        ConnRef *connRef = *connRefIt;
    
        PolyLine route = connRef->displayRoute();
        if (!route.empty())
        {
            fprintf(fp, "<path id=\"disp-%u\" d=\"M %g %g ", connRef->id(),
                    route.ps[0].x, route.ps[0].y);
            for (size_t i = 1; i < route.size(); ++i)
            {
                fprintf(fp, "L %g %g ", route.ps[i].x, route.ps[i].y);
            }
            fprintf(fp, "\" ");
            if (connRef->src() && connRef->dst())
            {
                fprintf(fp, "debug=\"src: %d dst: %d\" ",
                        connRef->src()->visDirections,
                        connRef->dst()->visDirections);
            }
            fprintf(fp, "style=\"fill: none; stroke: black; "
                    "stroke-width: 1px;\" />\n");
        }
        
        ++connRefIt;
    }
    fprintf(fp, "</g>\n");

    fprintf(fp, "<g inkscape:groupmode=\"layer\" "
            "inkscape:label=\"ConnectorCheckpoints\""
            ">\n");
    connRefIt = connRefs.begin();
    while (connRefIt != connRefs.end())
    {
        ConnRef *connRef = *connRefIt;
    
        for (size_t i = 0; i < connRef->m_checkpoints.size(); ++i)
        {
            fprintf(fp, "<circle id=\"checkpoint-%u-%d\" cx=\"%g\" cy=\"%g\" "
                    "r=\"8\" style=\"stroke: none; fill: red; "
                    "fill-opacity: 0.25;\"  />\n", connRef->id(), (int) i,
                    connRef->m_checkpoints[i].point.x, 
                    connRef->m_checkpoints[i].point.y);
        }
        
        ++connRefIt;
    }
    fprintf(fp, "</g>\n");


    fprintf(fp, "</svg>\n");
    fclose(fp);
    //printInfo();
    // Restore locale
    setlocale(LC_NUMERIC, originalLocale);
}

void Router::outputDiagramSVG(std::string instanceName, LineReps *lineReps)
{
    std::string filename;
    if (!instanceName.empty())
    {
        filename = instanceName;
    }
    else
    {
        filename = "libavoid-diagram";
    }
    filename += ".svg";
    FILE *fp = fopen(filename.c_str(), "w");

    if (fp == nullptr)
    {
        return;
    }

    double minX = LIMIT;
    double minY = LIMIT;
    double maxX = -LIMIT;
    double maxY = -LIMIT;

    VertInf *curr = vertices.connsBegin();
    while (curr)
    {
        Point p = curr->point;

        reduceRange(p.x);
        reduceRange(p.y);
        
        if (p.x > -LIMIT)
        {
            minX = std::min(minX, p.x);
        }
        if (p.x < LIMIT)
        {
            maxX = std::max(maxX, p.x);
        }
        if (p.y > -LIMIT)
        {
            minY = std::min(minY, p.y);
        }
        if (p.y < LIMIT)
        {
            maxY = std::max(maxY, p.y);
        }
        curr = curr->lstNext;
    }
    minX -= 8;
    minY -= 8;
    maxX += 8;
    maxY += 8;

    fprintf(fp, "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n");
    fprintf(fp, "<svg xmlns:inkscape=\"http://www.inkscape.org/namespaces/inkscape\" xmlns=\"http://www.w3.org/2000/svg\" width=\"100%%\" height=\"100%%\" viewBox=\"%g %g %g %g\">\n", minX, minY, maxX - minX, maxY - minY);

    fprintf(fp, "<g inkscape:groupmode=\"layer\" "
            "inkscape:label=\"ShapesRect\">\n");
    ObstacleList::iterator obstacleIt = m_obstacles.begin();
    while (obstacleIt != m_obstacles.end())
    {
        Obstacle *obstacle = *obstacleIt;
        bool isShape = (nullptr != dynamic_cast<ShapeRef *> (obstacle));

        if ( ! isShape )
        {
            // Don't output non-shape obstacles here, for now.
            ++obstacleIt;
            continue;
        }

        Box bBox = obstacle->polygon().offsetBoundingBox(0.0);

        fprintf(fp, "<rect id=\"rect-%u\" x=\"%g\" y=\"%g\" width=\"%g\" "
                "height=\"%g\" style=\"stroke-width: 1px; stroke: black; "
                "fill: grey; stroke-opacity: 0.5; fill-opacity: 0.4;\" />\n",
                obstacle->id(), bBox.min.x, bBox.min.y,
                bBox.max.x - bBox.min.x, bBox.max.y - bBox.min.y);
        ++obstacleIt;
    }
    fprintf(fp, "</g>\n");

    fprintf(fp, "<g inkscape:groupmode=\"layer\" "
            "inkscape:label=\"DisplayConnectors\""
            ">\n");
    ConnRefList::iterator connRefIt = connRefs.begin();
    while (connRefIt != connRefs.end())
    {
        ConnRef *connRef = *connRefIt;
    
        PolyLine route = connRef->displayRoute();
        if (!route.empty())
        {
            fprintf(fp, "<path id=\"disp-%u\" d=\"M %g %g ", connRef->id(),
                    route.ps[0].x, route.ps[0].y);
            for (size_t i = 1; i < route.size(); ++i)
            {
                fprintf(fp, "L %g %g ", route.ps[i].x, route.ps[i].y);
            }
            fprintf(fp, "\" ");
            fprintf(fp, "style=\"fill: none; stroke: black; "
                    "stroke-width: 1px;\" />\n");

            /*
            for (size_t i = 1; i < route.size(); ++i)
            {
                if (route.segmentHasCheckpoint[i - 1])
                {
                    fprintf(fp, "<path d=\"M %g %g ", 
                            route.ps[i - 1].x, route.ps[i - 1].y);
                    fprintf(fp, "L %g %g\" ", route.ps[i].x, route.ps[i].y);
                    fprintf(fp, "style=\"fill: none; stroke: red; "
                            "stroke-width: 1px; stroke-opacity: 1;\" />\n");
                }
            }
            */
        }
        
        ++connRefIt;
    }
    fprintf(fp, "</g>\n");

    if (lineReps)
    {

        for (LineReps::iterator it = lineReps->begin(); it != lineReps->end();
                ++it)
        {
            fprintf(fp, "<path d=\"M %g %g ", 
                    it->begin.x, it->begin.y);
            fprintf(fp, "L %g %g\" ", it->end.x, it->end.y);
            fprintf(fp, "style=\"fill: none; stroke: red; "
                    "stroke-width: 1px; stroke-opacity: 0.7;\" />\n");
        }
    }

    fprintf(fp, "</svg>\n");
    fclose(fp);
}

void Router::outputDiagram(std::string instanceName)
{
    outputDiagramText(instanceName);
#ifdef SVG_OUTPUT
    outputInstanceToSVG(instanceName);
#endif
}

void Router::outputDiagramText(std::string instanceName)
{
    std::string filename;
    if (!instanceName.empty())
    {
        filename = instanceName;
    }
    else
    {
        filename = "libavoid-diagram";
    }
    filename += ".txt";
    FILE *fp = fopen(filename.c_str(), "w");

    if (fp == nullptr)
    {
        return;
    }

    ObstacleList::iterator obstacleIt = m_obstacles.begin();
    while (obstacleIt != m_obstacles.end())
    {
        Obstacle *obstacle = *obstacleIt;
        bool isShape = (nullptr != dynamic_cast<ShapeRef *> (obstacle));

        if ( ! isShape )
        {
            // Don't output non-shape obstacles here, for now.
            ++obstacleIt;
            continue;
        }

        Box bBox = obstacle->polygon().offsetBoundingBox(0.0);

        fprintf(fp, "rect\n");
        fprintf(fp, "id=%u\n", obstacle->id());
        fprintf(fp, "x=%g\n", bBox.min.x);
        fprintf(fp, "y=%g\n", bBox.min.y);
        fprintf(fp, "width=%g\n", bBox.max.x - bBox.min.x);
        fprintf(fp, "height=%g\n", bBox.max.y - bBox.min.y);
        fprintf(fp, "\n");

        ++obstacleIt;
    }

    ConnRefList::iterator connRefIt = connRefs.begin();
    while (connRefIt != connRefs.end())
    {
        ConnRef *connRef = *connRefIt;

        PolyLine route = connRef->displayRoute();
        if (!route.empty())
        {
            fprintf(fp, "path\n");
            fprintf(fp, "id=%u\n", connRef->id());
            for (size_t i = 0; i < route.size(); ++i)
            {
                fprintf(fp, "p%zu: %g %g ", i, route.ps[i].x, route.ps[i].y);
                fprintf(fp, "\n");
            }
            fprintf(fp, "\n");
        }

        ++connRefIt;
    }

    fprintf(fp, "\n");

    fclose(fp);
}

HyperedgeNewAndDeletedObjectLists 
        Router::newAndDeletedObjectListsFromHyperedgeImprovement(void) const
{
    return m_hyperedge_improver.newAndDeletedObjectLists();
}


ConnRerouteFlagDelegate::ConnRerouteFlagDelegate()
{
}

ConnRerouteFlagDelegate::~ConnRerouteFlagDelegate()
{
}

bool *ConnRerouteFlagDelegate::addConn(ConnRef *conn)
{
    m_mapping.push_back(std::make_pair(conn, false));
    return &(m_mapping.back().second);
}

void ConnRerouteFlagDelegate::removeConn(ConnRef *conn)
{
    std::list<std::pair<ConnRef *, bool> >::iterator it;
    for (it = m_mapping.begin(); it != m_mapping.end(); ++it)
    {
        if (it->first == conn)
        {
            it->first = nullptr;
        }
    }
}


void ConnRerouteFlagDelegate::alertConns(void)
{
    std::list<std::pair<ConnRef *, bool> >::iterator it;
    for (it = m_mapping.begin(); it != m_mapping.end(); ++it)
    {
        if ((it->first != nullptr) && (it->second == true))
        {
            it->second = false;
            it->first->m_needs_reroute_flag = true;
        }
    }
}


}

