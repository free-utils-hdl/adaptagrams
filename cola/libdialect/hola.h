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

#ifndef DIALECT_HOLA_H
#define DIALECT_HOLA_H

#include <string>
#include <vector>

#include "libdialect/commontypes.h"
#include "libdialect/opts.h"
#include "libdialect/logging.h"

namespace dialect {

//! @brief  Apply the HOLA layout algorithm to the given Graph.
//!         See Steve Kieffer, Tim Dwyer, Kim Marriott, and Michael Wybrow.
//!         HOLA: Human-like Orthogonal Network Layout.
//!         IEEE Transactions on Visualization and Computer Graphics 22, no. 1 (2016): 349-358.
//! @param[in, out] G  The Graph to be laid out. Node positions are updated in-place. Any
//!                    existing constraints in G's SepMatrix are cleared and replaced with
//!                    constraints for the new layout.
//! @param[in] opts  Options controlling the layout.
//! @param[out] logger  Optional pointer to a Logger in which to record TGLF for various stages
//!                     of the layout process. Useful for debugging.
void doHOLA(dialect::Graph &G, const dialect::HolaOpts &holaOpts, dialect::Logger *logger = nullptr);

//! @brief  Convenience function to do HOLA layout with default options.
//! @param[in, out] G  The Graph to be laid out. Node positions are updated in-place. Any
//!                    existing constraints in G's SepMatrix are cleared and replaced with
//!                    constraints for the new layout.
void doHOLA(dialect::Graph &G);

//! @brief  Lay out the connected components of a possibly disconnected Graph.
//!
//! If G has at most one connected component this is exactly doHOLA(G, opts,
//! logger).  Otherwise G's constraints are cleared, each component with at
//! least one edge is laid out on its own with doHOLA() and its constraints are
//! copied back into G, and the components are placed left to right in the
//! order returned by Graph::getConnComps() (ascending smallest node ID), with
//! their top-left corners at y = 0 and a gap of G.getIEL() between their
//! bounding boxes.  Isolated nodes are only translated, not laid out.  The
//! extra boundary gap of G's separation matrix is set to G.getIEL() / 2.
//! This function does not change the behaviour of doHOLA().
//!
//! @param[in, out] G  The Graph to be laid out.
//! @param[in] opts  Options controlling the layout of each component.
//! @param[out] logger  Optional Logger passed to each doHOLA() call.
void doHOLAComponents(dialect::Graph &G, const dialect::HolaOpts &holaOpts,
        dialect::Logger *logger = nullptr);

//! @brief  Convenience function to lay out connected components with default options.
void doHOLAComponents(dialect::Graph &G);


} // namespace dialect

#endif // DIALECT_HOLA_H
