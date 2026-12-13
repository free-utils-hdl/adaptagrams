# Routing performance

Notes on where a transaction spends its time, how to measure it, and what was
changed to remove the quadratic pieces (issue #39).  Numbers below are from a
release build (`-O2`) on one machine; treat them as ratios, not absolutes.

## Measuring

`cola/libavoid/tests/scaling01.cpp` builds two kinds of diagram and prints the
time of one `processTransaction()`:

    ./scaling01                       # grid 8x8, 224 edges: smoke test, ~0.04 s
    ./scaling01 grid 20 20 5          # 1900 edges,  400 shapes
    ./scaling01 grid 30 40 5          # 5800 edges, 1200 shapes
    ./scaling01 strip 14 1600         # 1600 edges, 14 tall shapes
    ./scaling01 strip 14 6400         # 6400 edges, same shapes

The two scene shapes behave very differently:

* **grid** - small shapes in a grid, connectors between horizontal neighbours,
  one connection pin class per connector.  Routes are local, so this is close
  to an ordinary diagram, and most of the cost is per-connector work.
* **strip** - tall shapes side by side with one pin class on every edge, and
  many connectors competing for the same pins.  Routes run in parallel and
  almost every pair of routes interacts, which is the worst case for the
  crossing detection in nudging.

The sizes used by `ctest` are deliberately small (the test runs in well under a
second); pass bigger sizes on the command line for real measurements.

## Profiling

The router has a built-in per-phase timer which is compiled out by default
(`cola/libavoid/timer.h` defines the macros to nothing unless `AVOID_PROFILE`
is defined).  To get a breakdown, compile the library and the benchmark with
`-DAVOID_PROFILE` and call `router.timers.printAll(stdout)` after the
transaction, as `scaling01.cpp` already does:

    for f in cola/libavoid/*.cpp; do
        g++ -std=c++11 -O2 -DAVOID_PROFILE -I cola -c "$f" -o "$(basename "$f" .cpp).o"
    done
    ar rcs libavoid_prof.a *.o
    g++ -std=c++11 -O2 -DAVOID_PROFILE -I cola \
        cola/libavoid/tests/scaling01.cpp libavoid_prof.a -o scaling01

The phases that matter here are `OrthogGraph` (visibility graph construction),
`OrthogRoute` (the A\* search, one per connector) and `OrthogNudge` (the
orthogonal nudging pass, which includes building the nudging order info).

`improveCrossings()` and `improvePinChoice()` are not inside these timers; they
only do work when `crossingPenalty` or `fixedSharedPathPenalty` is set.

## What was quadratic, and what changed

Before this work, a transaction grew much faster than the number of connectors:
14 strips with 400, 800 and 1600 connectors took 0.12 s, 0.69 s and 3.60 s,
about 5.5x per doubling.  Five changes removed the quadratic pieces, all of them
"skip work that provably cannot matter" - none of them changes routing output,
which was checked by comparing every route of these scenes byte for byte.

1. **Nudging order info, all-pairs loops** (bounding boxes).  The two loops that
   build `m_point_orders` visited every connector pair, and at 800 connectors
   only about 8% of those pairs had overlapping route bounding boxes.  Compute
   the box of each route once and skip the rest.

2. **Nudging order info, crossing tests** (per-segment boxes and stack
   buffers).  `ConnectorCrossings::countForSegment()` copied nothing but did
   allocate two small arrays per call and test every polygon segment; it now
   skips segments whose boxes do not touch the segment under test and keeps its
   arrays on the stack.  At 6400 connectors this phase went from 6.96 s to
   5.98 s for the whole transaction.

3. **A\* cleanup**.  After every search, the router walked *every vertex* to
   clear the per-vertex pending/done lists, so one search cost O(vertices)
   however little it explored.  In the 30x40 grid the searches expand about four
   nodes and call `cost()` about five times each, yet that walk was 11.7 s of a
   13.5 s transaction.  Only the vertices the search touched are cleared now:
   the grid scenes went from 0.63/3.92/13.11 s to 0.21/0.85/1.73 s.

4. **Nudging region collection**.  For a seed segment, nudging collected every
   overlapping segment by scanning the remaining list from the beginning after
   each addition.  Segments are bucketed by their extent along the other
   dimension and candidates are kept in index order, which reproduces the same
   regions in the same order; at 5800 connectors the collection went from
   0.56 s to about 0.09 s.

5. **Route pair enumeration and line segment grouping**.  Pair enumeration is
   now a bucketed query by x extent instead of a full pair walk, and the
   visibility graph's segment set is grouped by line position instead of scanned
   linearly on every insert (`overlaps()` requires equal positions anyway).
   Building the graph for 1200 shapes went from 546 ms to 69 ms, and the 30x40
   grid transaction from 1.45 s to 0.77 s.

## Where it stands

Release build, `scaling01`, one transaction each:

| scene | connectors | shapes | before | now |
|---|---|---|---|---|
| grid 20x20 | 1900 | 400 | 0.79 s | 0.12 s |
| grid 20x40 | 3800 | 800 | 4.54 s | 0.47 s |
| grid 30x40 | 5800 | 1200 | 14.52 s | 0.74 s |
| strip 14 | 1600 | 14 | 3.91 s | 0.45 s |
| strip 14 | 6400 | 14 | about 6.9 s* | 4.82 s |

\* measured part-way through the work, after the first two changes; the later
changes did not affect this scene.

For the 30x40 grid the remaining time is roughly 340 ms in nudging (mostly the
per-pair crossing geometry), 69 ms building the visibility graph and the rest
elsewhere in path assembly.

## What is left

* **Dense diagrams are dominated by genuine pairwise geometry.**  In the strip
  scene almost every pair of routes really does interact, so filtering pairs
  cannot help; the remaining cost is the segment intersection work itself.
  Going further there needs a segment-level spatial index inside
  `ConnectorCrossings`, which is a larger change.
* **A\* is no longer significant** once the per-search cleanup is bounded: the
  searches in these scenes are small because routes are short.
* **Crossing penalties are opt-in and expensive.**  Setting `crossingPenalty`
  (or `fixedSharedPathPenalty`) enables `improveCrossings()`, which reroutes
  whole connectors and is much slower than the default routing; it is also
  experimental.  If a pin seems to be chosen without regard to crossings, check
  that the penalty is set at all - it defaults to 0 - and that it is larger than
  the detour it is meant to beat (see `tests/pinCrossing01.cpp`).

## Notes on measuring

* Run-to-run variation on a busy machine is around 5%.  Compare builds on the
  same machine, in the same configuration, and prefer several runs.
* Debug builds are much slower than release builds (assertions and no
  optimisation): the test suite takes about 143 s in debug and 45 s in release,
  so do not mix debug timings with the numbers above.
* Timers are per router and are not reset between transactions; print them after
  a single transaction, as the benchmark does.
