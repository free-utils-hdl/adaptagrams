/*
 * vim: ts=4 sw=4 et tw=0 wm=0
 *
 * libavoid - Fast, Incremental, Object-avoiding Line Router
 *
 * Copyright (C) 2004-2008  Monash University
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
 * Author(s):   Michael Wybrow
*/

//! @file    viscluster.h
//! @brief   Contains the interface for the ClusterRef class.

#ifndef AVOID_CLUSTER_H
#define AVOID_CLUSTER_H

#include <list>
#include <vector>

#include "libavoid/geometry.h"
#include "libavoid/dllexport.h"

namespace Avoid {

class Router;
class VertInf;
class Obstacle;
class ClusterRef;
typedef std::list<ClusterRef *> ClusterRefList;


//! @brief   The ClusterRef class represents a cluster object.
//!
//! Cluster are boundaries around groups of shape objects.  Ideally, only
//! connectors with one endpoint inside the cluster and one endpoint outside
//! the cluster will cross the cluster boundary. Connectors that begin and 
//! end inside a cluster will not route outside it, and connectors that begin 
//! and end outside the cluster will not enter the cluster.
//! 
//! @note   While the functionality of this class works, it is currently
//!         experimental you will likely suffer a large performance hit
//!         when using it.
//!
//! @note   The cluster crossing penalty is computed for polyline routes from
//!         polygon(), and for orthogonal routes from rectangularPolygon().
//!         For polyline routes, cluster corners that are not shape corners
//!         are added to the visibility graph automatically, so the penalty
//!         can make routes go around the cluster.  For orthogonal routes the
//!         cluster corners are not added to the orthogonal visibility graph;
//!         the penalty can only affect those routes where the graph already
//!         has lines and vertices around the cluster (for example from shape
//!         corners on its boundary or from a checkpoint needing room).
//!
//! @note   Orthogonal routes are not otherwise supported by ClusterRef.
//!
class AVOID_EXPORT ClusterRef
{
    public:
        //! @brief  Cluster reference constructor.
        //!
        //! Creates a cluster object reference and places it into the router
        //! scene at once.  The router owns the cluster: remove and free it
        //! with Router::deleteCluster(), or leave it to be freed when the
        //! router is destroyed.  The cluster can effectively be moved with
        //! ClusterRef::setNewPoly().  Already-routed connectors are marked
        //! for rerouting when a cluster is created, updated or deleted, so
        //! their routes respect the cluster crossing penalty
        //! (https://github.com/Aksem/adaptagrams/issues/135).
        //!
        //! The poly argument specifies a polygon boundary.  The rectangular
        //! boundary is generated from this.  The polygon boundary could be a
        //! convex hull consisting of points from the boundaries of shapes.
        //! For polyline routing its corners need not be shape corners:
        //! corners without an existing shape vertex get visibility vertices
        //! of their own (Aksem #110).
        //!
        //! Each cluster point has one of two meanings:
        //! - Fixed point (id == 0): x/y are copied and vn is ignored and
        //!   normalized to 0.  The cluster never follows anything for it.
        //! - Obstacle-vertex reference (id != 0): the point is read from vertex
        //!   vn of the active obstacle (shape or junction) with that id.  This
        //!   applies only while the target is in the router and vn is a real
        //!   polygon vertex index.  In particular vn == kShapeConnectionPin
        //!   (the marker carried by route ends at pins and junctions) is not a
        //!   vertex index and is never treated as a vertex reference.
        //!
        //! Unknown, pending (not yet in the router), stale, kShapeConnectionPin
        //! and out-of-range references are treated as fixed snapshots of their
        //! input x/y; they never leave an unchecked pointer or uninitialized
        //! coordinates, identically in Debug and Release (Aksem #148/#149).
        //! With transactions, a new obstacle enters the router at the next
        //! Router::processTransaction(); call that first to create a dynamic
        //! reference to it.
        //!
        //! Referenced points follow obstacle moves while the obstacle's vertex
        //! count is unchanged.  When the router frees a referenced shape or
        //! junction, affected points are dropped and the other points keep
        //! their order (Aksem #134).  polygon() and rectangularPolygon() are
        //! kept consistent with the current resolved points (Aksem #150).
        //!
        //! The polygon is normalized by dropping consecutive duplicate points
        //! and an optional final point equal to the first.  A cluster with
        //! fewer than 3 points, a non-positive bounding box, or zero area is
        //! empty/inactive: both polygon() and rectangularPolygon() return
        //! empty, routing ignores it equally for orthogonal and polyline
        //! connectors, and SVG output omits it (Aksem #151).  Near-zero
        //! deviations or area remain the caller's responsibility.
        //!
        //! Cluster geometry changes caused by moving or freeing a referenced
        //! obstacle also mark already-routed connectors for rerouting, like
        //! explicit cluster add/delete/setNewPoly changes (#135).
        //!
        //! @note Regarding IDs:
        //!       You can let libavoid manually handle IDs by not specifying
        //!       them.  Alternatively, you can specify all IDs yourself, but 
        //!       you must be careful to makes sure that each object in the 
        //!       scene (shape, connector, cluster, etc) is given a unique, 
        //!       positive ID.  This uniqueness is checked if assertions are
        //!       enabled, but if not and there are clashes then strange 
        //!       things can happen.
        //!
        //! @param[in]  router  The router scene to place the cluster into.
        //! @param[in]  poly    A Polygon representing the boundary of the 
        //!                     cluster.
        //! @param[in]  id      Optionally, a positive integer ID unique
        //!                     among all objects.
        //!
        ClusterRef(Router *router, const Polygon& poly, const unsigned int id = 0);

// To prevent C++ objects from being destroyed in garbage collected languages
// when the libraries are called from SWIG, we hide the declarations of the
// destructors and prevent generation of default destructors.
#ifndef SWIG
        //! @brief  Cluster reference destructor.
        //!
        //! Do not call this yourself, instead call Router::deleteCluster().
        //! Ownership of this object belongs to the router scene.
        ~ClusterRef();
#endif
        //! @brief   Update the polygon boundary for this cluster.
        //!
        //! You should specify a polygon boundary.  The rectangular one will
        //! be generated automatically from this.  The cluster takes its
        //! points from poly using the same reference, fallback, and
        //! normalization rules as the constructor.
        //!
        //! @param[in]  poly    A Polygon representing the boundary of the
        //!                     cluster.
        void setNewPoly(const Polygon& poly);
        //! @brief   Returns the ID of this cluster.
        //! @returns The ID of the cluster.
        unsigned int id(void) const;
        //! @brief   Returns a reference to the polygon boundary of this
        //!          cluster.
        //! @returns A reference to the polygon boundary of the cluster, or an
        //!          empty polygon if the cluster is empty/inactive.
        const ReferencingPolygon& polygon(void) const;
        //! @brief   Returns a reference to the rectangular boundary of this
        //!          cluster.
        //! @returns A reference to the rectangular boundary of the cluster,
        //!          or an empty polygon if the cluster is empty/inactive.
        const Polygon& rectangularPolygon(void) const;
        //! @brief   Returns a pointer to the router scene this cluster is in.
        //! @returns A pointer to the router scene for this cluster.
        Router *router(void) const;
        
        void makeActive(void);
        void makeInactive(void);

    private:
        friend class Router;

        void addPolylineVertices(void);
        void removePolylineVertices(void);
        //! Apply the point/reference normalization and update the derived
        //! rectangular boundary (or empty both if the polygon is degenerate).
        void normalizeGeometry(void);
        //! Recompute polyline vertices and enclosing-cluster membership after
        //! the resolved polygon has changed.
        void refreshGeometryAfterChange(bool markRerouting);
        //! Drop points referring to a freed obstacle, then refresh geometry.
        void dropPointsOf(const Obstacle *obstacle);
        //! Refresh geometry when a referenced obstacle moves or reshapes.
        //! topologyChanged is true if its polygon vertex count changed.
        void obstacleGeometryChanged(const Obstacle *obstacle,
                bool topologyChanged);

        Router *m_router;
        unsigned int m_id;
        ReferencingPolygon m_polygon;
        Polygon m_rectangular_polygon;
        bool m_active;
        ClusterRefList::iterator m_clusterrefs_pos;
        std::vector<VertInf *> m_polyline_vertices;
};


}


#endif


