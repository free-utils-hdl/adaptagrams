/*
 * vim: ts=4 sw=4 et tw=0 wm=0
 *
 * libavoid - Fast, Incremental, Object-avoiding Line Router
 *
 * Copyright (C) 2009-2014  Monash University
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
 * Author(s):  Vladyslav Hnatiuk
*/

#include <atomic>

#include "uniqueid.h"

// Shared by every Router in the process, so it must be safe to call from
// several threads at once: a racing plain increment could hand two objects the
// same id, and a shape's pin set (ordered by id) would then silently drop a
// pin. Ids are only ever compared as creation order between objects of one
// route, so interleaving with other threads' routes does not matter.
//
// The counter is 64-bit since #88: the old 32-bit counter wrapped after
// 2^32 - 2 allocated objects (about 93,600 transactions of the performance01
// scene), after which live objects could share an id and sets ordered by id
// treated them as equal.  Ids still start at 1 and avoid 0 and the maximum
// value; wrapping after 2^64 - 2 objects is only a documented last resort,
// and the comparators keep distinct objects ordered by address even then.
static std::atomic<std::uint64_t> counter{0};

std::uint64_t getNewUniqueId() {
    std::uint64_t current = counter.load(std::memory_order_relaxed);
    std::uint64_t next;
    do {
        // Avoid handing out 0 and the maximum value.
        next = (current == std::numeric_limits<std::uint64_t>::max() - 1) ?
                1 : current + 1;
    } while (!counter.compare_exchange_weak(current, next,
                std::memory_order_relaxed));
    return next;
}

std::uint64_t getNewUniqueIdCounterForTesting(void) {
    return counter.load(std::memory_order_relaxed);
}

void setNewUniqueIdCounterForTesting(std::uint64_t next) {
    counter.store(next, std::memory_order_relaxed);
}
