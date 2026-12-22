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
 * Author(s):  Michael Wybrow
*/

#include <cstdlib>

#include "libavoid/viscluster.h"
#include "libavoid/router.h"
#include "libavoid/vertices.h"
#include "libavoid/visibility.h"
#include "libavoid/assertions.h"
#include "libavoid/debug.h"


namespace Avoid {


ClusterRef::ClusterRef(Router *router, const Polygon& polygon, const unsigned int id)
    : m_router(router),
      m_polygon(polygon, router),
      m_rectangular_polygon(m_polygon.boundingRectPolygon()),
      m_active(false)
{
    COLA_ASSERT(m_router != nullptr);
    m_id = m_router->assignId(id);

    m_router->addCluster(this);
}


ClusterRef::~ClusterRef()
{
    if (m_router->m_currently_calling_destructors == false)
    {
        err_printf("ERROR: ClusterRef::~ClusterRef() shouldn't be called directly.\n");
        err_printf("       It is owned by the router.  Call Router::deleteCluster() instead.\n");
        abort();
    }
    COLA_ASSERT(m_polyline_vertices.empty());
}


void ClusterRef::addPolylineVertices(void)
{
    if (!m_router->m_allows_polyline_routing ||
            !m_polyline_vertices.empty())
    {
        return;
    }
    const size_t numPoints = m_polygon.size();
    if (numPoints == 0)
    {
        return;
    }

    // Find or create a vertex for each corner.  Corners shared with a shape
    // already have a shape vertex; other corners get a cluster vertex so
    // that the visibility graph can route around the cluster and cost() can
    // find every boundary point (Aksem #110).
    std::vector<VertInf *> chain(numPoints, nullptr);
    for (size_t i = 0; i < numPoints; ++i)
    {
        const Point p = m_polygon.at(i);
        for (VertInf *v = m_router->vertices.shapesBegin(); v;
                v = v->lstNext)
        {
            if (!v->id.isClusterVertex() && (v->point == p))
            {
                chain[i] = v;
                break;
            }
        }
        if (chain[i])
        {
            continue;
        }
        // Repeated corner within this cluster.
        for (size_t j = 0; j < i; ++j)
        {
            if (chain[j] && chain[j]->id.isClusterVertex() &&
                    (chain[j]->point == p))
            {
                chain[i] = chain[j];
                break;
            }
        }
        if (chain[i])
        {
            continue;
        }
        VertInf *vert = new VertInf(m_router,
                VertID(m_id, (unsigned short) m_polyline_vertices.size(),
                    VertID::PROP_ClusterVertex), p);
        m_polyline_vertices.push_back(vert);
        chain[i] = vert;
    }

    if (m_polyline_vertices.empty())
    {
        return;
    }

    // Give cluster vertices neighbours around the cluster polygon, like
    // shape corners have, so validateBendPoint() can check bends there.
    for (size_t i = 0; i < numPoints; ++i)
    {
        VertInf *vert = chain[i];
        if (!vert || !vert->id.isClusterVertex())
        {
            continue;
        }
        bool ownVertex = false;
        for (size_t k = 0; k < m_polyline_vertices.size(); ++k)
        {
            if (m_polyline_vertices[k] == vert)
            {
                ownVertex = true;
                break;
            }
        }
        if (!ownVertex)
        {
            continue;
        }
        vert->shPrev = chain[(i + numPoints - 1) % numPoints];
        vert->shNext = chain[(i + 1) % numPoints];
    }

    // Compute visibility for the new vertices.  Cluster vertices do not
    // occlude visibility (the crossing penalty handles them), so they just
    // act as extra routing waypoints.
    for (size_t i = 0; i < m_polyline_vertices.size(); ++i)
    {
        vertexVisibility(m_polyline_vertices[i], nullptr, true, false);
    }
}


void ClusterRef::removePolylineVertices(void)
{
    for (size_t i = 0; i < m_polyline_vertices.size(); ++i)
    {
        VertInf *vert = m_polyline_vertices[i];
        vert->removeFromGraph(false);
        m_router->vertices.removeVertex(vert);
        delete vert;
    }
    m_polyline_vertices.clear();
}


void ClusterRef::makeActive(void)
{
    COLA_ASSERT(!m_active);

    // Add to clusterRefs list.
    m_clusterrefs_pos = m_router->clusterRefs.insert(
            m_router->clusterRefs.begin(), this);

    m_active = true;
    addPolylineVertices();
}


void ClusterRef::makeInactive(void)
{
    COLA_ASSERT(m_active);

    removePolylineVertices();

    // Remove from clusterRefs list.
    m_router->clusterRefs.erase(m_clusterrefs_pos);

    m_active = false;
}


void ClusterRef::setNewPoly(const Polygon& poly)
{
    m_router->adjustClustersWithDel(m_id);
    removePolylineVertices();
    m_polygon = ReferencingPolygon(poly, m_router);
    m_rectangular_polygon = m_polygon.boundingRectPolygon();
    m_router->adjustClustersWithAdd(m_polygon, m_id);
    if (m_active)
    {
        addPolylineVertices();
    }
    m_router->markAllConnectorsForRerouting();
}


unsigned int ClusterRef::id(void) const
{
    return m_id;
}


const ReferencingPolygon& ClusterRef::polygon(void) const
{
    return m_polygon;
}


const Polygon& ClusterRef::rectangularPolygon(void) const
{
    return m_rectangular_polygon;
}


Router *ClusterRef::router(void) const
{
    return m_router;
}


}


