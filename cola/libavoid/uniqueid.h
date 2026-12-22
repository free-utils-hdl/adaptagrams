/*
 * vim: ts=4 sw=4 et tw=0 wm=0
 *
 * libavoid - Fast, Incremental, Object-avoiding Line Router
 *
 * Copyright (C) 2009-2013  Monash University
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
 * Author(s): Vladyslav Hnatiuk
*/
#ifndef AVOID_UNIQUEID_H
#define AVOID_UNIQUEID_H

#include <cstdint>
#include <limits>

// Returns the next non-zero 64-bit object creation id.  The counter is shared
// by every Router in the process and is atomic.  A 32-bit counter wrapped after
// 2^32 - 2 ids, which let live objects (pins, vertices, edges, obstacles and
// scanline nodes) share an id and be merged by the sets ordered by id; the
// 64-bit counter does not wrap in any realistic session (Aksem #88).
std::uint64_t getNewUniqueId();

// Internal hooks used to test the id counter near its 32-bit and 64-bit
// limits without allocating billions of objects.
std::uint64_t getNewUniqueIdCounterForTesting(void);
void setNewUniqueIdCounterForTesting(std::uint64_t next);

#endif //AVOID_UNIQUEID_H
