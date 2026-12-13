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

## TODO: index the segments when counting crossings

The next layer, not done yet.  Counting crossings between a pair of routes is
still quadratic in the number of segments: for every segment of one route,
`ConnectorCrossings::countForSegment()` walks every segment of the other route.
Bounding boxes at the route level and at the segment level already remove the
pairs that cannot interact, so what is left is called from
`buildOrthogonalNudgingOrderInfo()` about once per segment pair that really does
overlap.

Where the time goes now, with the benchmark above: in the 6400 connector strip
scene the transaction takes about 5.98 s, of which the crossing loop inside
`buildOrthogonalNudgingOrderInfo()` is about 1.75 s.  Nearly all of it is spent
on route pairs whose boxes do overlap - in that scene roughly 457 connectors
share the same four pins between a pair of strips, so those pairs are genuinely
dense rather than waste.

What to do:

* index the segments of both routes instead of comparing them all: a uniform
  grid (cell size around `idealNudgingDistance`) or an interval tree over the
  segment positions, queried for the segments that overlap the one being
  counted.  That turns the inner `O(S1 x S2)` into `O(S1 log S2 + overlaps)`;
* alternatively give `ConnectorCrossings` an entry point that prepares its
  state once and walks a whole route, instead of rebuilding it per segment (see
  the API discussed but not adopted in this work - it measured as no gain while
  the per-call setup was already cheap, so only do it together with the index);
* keep the result order independent: crossing counts simply add up, but shared
  path bookkeeping fills arrays per pair, so check that reordering segments
  cannot change `CROSSING_SHARES_PATH*` flags or the point orders that nudging
  uses.

How to check it:

* `scaling01` numbers for both scenes before and after, since the two shapes of
  diagram react differently (the grid scene is mostly per-connector work, the
  strip scene is mostly pairwise geometry);
* every route must stay byte-identical: dump them as the tests do
  (`tests/routefingerprint.h`) for both scenes, and compare the diagram that
  `tests/performance01.cpp` writes (6516 lines at the time of writing).

## Notes on measuring

* Run-to-run variation on a busy machine is around 5%.  Compare builds on the
  same machine, in the same configuration, and prefer several runs.
* Debug builds are much slower than release builds (assertions and no
  optimisation): the test suite takes about 143 s in debug and 45 s in release,
  so do not mix debug timings with the numbers above.
* Timers are per router and are not reset between transactions; print them after
  a single transaction, as the benchmark does.
