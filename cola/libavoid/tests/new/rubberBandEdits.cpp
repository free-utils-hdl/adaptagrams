#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <iterator>
#include <map>
#include <string>
#include <vector>

#include "libavoid/libavoid.h"
#include "gtest/gtest.h"
#include "helpers.h"

/*
 * Rubber-band routing with ordinary edits (Aksem #96).
 *
 * A diagram editor keeps one polyline router with RubberBandRouting on and
 * applies many edits: shapes with connection pins (some exclusive) and free
 * points are added, moved and deleted; connectors are added, deleted and
 * have their destinations dragged; some transactions are aborted.  After
 * every completed transaction each route must still meet its ends, avoid all
 * shapes and not share an exclusive pin.  Stale rubber-band prefixes used to
 * leave unedited connectors routed through shapes or on the same pin.
 *
 * The edit sequences follow the long-lived router test from issue #58
 * (seeds 1 to 5).  Aborted transactions discard unpublished routes in this
 * tree, so their intermediate state is not checked; the next transaction
 * routes all connectors again.
 */

using namespace Avoid;

namespace {

struct Rng {
    uint32_t state;

    uint32_t below(uint32_t n) {
        state ^= state << 13;
        state ^= state >> 17;
        state ^= state << 5;
        return state % n;
    }
};

class EditorRouter : public Router {
public:
    explicit EditorRouter(unsigned int flags) : Router(flags) {}

    int abortAfter = 0;
    bool aborted = false;

    bool shouldContinueTransactionWithProgress(unsigned int, unsigned int,
            unsigned int, double) override {
        if (abortAfter > 0 && --abortAfter == 0) {
            aborted = true;
            return false;
        }
        return true;
    }
};

struct Bounds {
    double x, y, w, h;
};

struct End {
    unsigned int shape;
    Point point;
};

struct ShapeModel {
    ShapeRef *ref;
    Bounds box;
    bool exclusive;
};

struct ConnModel {
    ConnRef *ref;
    End src, dst;
};

bool near(const Point& a, const Point& b) {
    return std::fabs(a.x - b.x) < 0.01 && std::fabs(a.y - b.y) < 0.01;
}

Rectangle rectOf(const Bounds& box) {
    return Rectangle(Point(box.x, box.y),
            Point(box.x + box.w, box.y + box.h));
}

std::vector<Point> pinsOf(const Bounds& box) {
    return { Point(box.x + box.w / 2, box.y),
             Point(box.x + box.w / 2, box.y + box.h),
             Point(box.x, box.y + box.h / 2),
             Point(box.x + box.w, box.y + box.h / 2) };
}

// True if segment a-b passes through the interior of the box, not only along
// its boundary (same check as the other rubber-band test).
bool segmentCrossesBox(const Point& a, const Point& b, const Box& box) {
    double t0 = 0, t1 = 1;
    const double d[2] = { b.x - a.x, b.y - a.y };
    const double lo[2] = { box.min.x - a.x, box.min.y - a.y };
    const double hi[2] = { box.max.x - a.x, box.max.y - a.y };
    for (int k = 0; k < 2; ++k) {
        if (d[k] == 0) {
            if (lo[k] > 0 || hi[k] < 0) return false;
            continue;
        }
        double ta = lo[k] / d[k], tb = hi[k] / d[k];
        if (ta > tb) std::swap(ta, tb);
        t0 = std::max(t0, ta);
        t1 = std::min(t1, tb);
    }
    if (t1 <= t0) return false;
    const double t = (t0 + t1) / 2;
    const Point m(a.x + t * d[0], a.y + t * d[1]);
    return m.x > box.min.x && m.x < box.max.x && m.y > box.min.y &&
            m.y < box.max.y;
}

std::string coordKey(const Point& p) {
    char buf[64];
    snprintf(buf, sizeof(buf), "(%.2f,%.2f)", p.x, p.y);
    return buf;
}

class Scene {
public:
    Scene() : router(PolyLineRouting) {
        router.RubberBandRouting = true;
        router.setRoutingParameter(segmentPenalty, 10);
        router.setRoutingParameter(crossingPenalty, 0);
    }

    void configure(Router *target) const {
        target->RubberBandRouting = true;
        target->setRoutingParameter(segmentPenalty, 10);
        target->setRoutingParameter(crossingPenalty, 0);
    }

    unsigned int addShape(const Bounds& box, bool exclusive) {
        Rectangle rect = rectOf(box);
        ShapeRef *shape = new ShapeRef(&router, rect);
        addPins(shape, exclusive);
        shapes[shape->id()] = { shape, box, exclusive };
        return shape->id();
    }

    void moveShape(unsigned int id, const Bounds& box) {
        shapes[id].box = box;
        router.moveShape(shapes[id].ref, rectOf(box));
    }

    void deleteShape(unsigned int id) {
        for (auto it = conns.begin(); it != conns.end(); ) {
            if (it->second.src.shape == id || it->second.dst.shape == id) {
                router.deleteConnector(it->second.ref);
                it = conns.erase(it);
            } else {
                ++it;
            }
        }
        router.deleteShape(shapes[id].ref);
        shapes.erase(id);
    }

    unsigned int addConn(const End& src, const End& dst) {
        ConnRef *conn = new ConnRef(&router, connEnd(src), connEnd(dst));
        conns[conn->id()] = { conn, src, dst };
        return conn->id();
    }

    void deleteConn(unsigned int id) {
        router.deleteConnector(conns[id].ref);
        conns.erase(id);
    }

    void setDestination(unsigned int id, const End& end) {
        conns[id].dst = end;
        conns[id].ref->setDestEndpoint(connEnd(end));
    }

    void process() {
        router.processTransaction();
    }

    ConnEnd connEnd(const End& end) {
        return end.shape ? ConnEnd(shapes[end.shape].ref, 1)
                         : ConnEnd(end.point);
    }

    bool endsAt(const Point& p, const End& end) const {
        if (!end.shape) {
            return near(p, end.point);
        }
        auto found = shapes.find(end.shape);
        if (found == shapes.end()) {
            return false;
        }
        for (const Point& pin : pinsOf(found->second.box)) {
            if (near(p, pin)) {
                return true;
            }
        }
        return false;
    }

    // Returns true if every route meets its ends, avoids every shape, is
    // reported valid, and uses each exclusive pin for at most one connector.
    bool check(const std::string& when) {
        int failures = 0;
        auto fail = [&](ConnRef *conn, const std::string& what) {
            ADD_FAILURE() << when << ", connector " << conn->id() << ": "
                    << what << "\n    route: "
                    << routeToString(conn->displayRoute());
            ++failures;
        };

        for (const auto& entry : conns) {
            ConnRef *conn = entry.second.ref;
            const PolyLine& route = conn->displayRoute();
            if (route.size() < 2) {
                fail(conn, "has no route");
                continue;
            }
            if (!conn->hasValidRoute()) {
                fail(conn, "hasValidRoute() is false");
            }
            if (!endsAt(route.ps.front(), entry.second.src)) {
                fail(conn, "doesn't start at its source");
            }
            if (!endsAt(route.ps.back(), entry.second.dst)) {
                fail(conn, "doesn't end at its destination");
            }
            for (const auto& shape : shapes) {
                for (size_t i = 1; i < route.size(); ++i) {
                    if (segmentCrossesBox(route.ps[i - 1], route.ps[i],
                            rectOf(shape.second.box).offsetBoundingBox(0))) {
                        fail(conn, "enters shape " +
                                std::to_string(shape.first));
                        break;
                    }
                }
            }
        }

        std::map<std::string, int> exclusivePinUses;
        for (const auto& entry : conns) {
            ConnRef *conn = entry.second.ref;
            const PolyLine& route = conn->displayRoute();
            if (route.size() < 2) {
                continue;
            }
            const End* ends[2] = { &entry.second.src, &entry.second.dst };
            const Point* points[2] = { &route.ps.front(), &route.ps.back() };
            for (int i = 0; i < 2; ++i) {
                if (ends[i]->shape) {
                    auto shape = shapes.find(ends[i]->shape);
                    if (shape != shapes.end() && shape->second.exclusive) {
                        ++exclusivePinUses[coordKey(*points[i])];
                    }
                }
            }
        }
        for (const auto& entry : exclusivePinUses) {
            if (entry.second > 1) {
                ADD_FAILURE() << when << ": " << entry.second
                        << " connectors share the exclusive pin at "
                        << entry.first;
                ++failures;
            }
        }
        return failures == 0;
    }

    void writeSvg(const std::string& name) {
        router.outputDiagramSVG(IMAGE_OUTPUT_PATH "output/" + name);
    }

    EditorRouter router;
    std::map<unsigned int, ShapeModel> shapes;
    std::map<unsigned int, ConnModel> conns;

private:
    static void addPins(ShapeRef *shape, bool exclusive) {
        const double pos[4][2] = {
            { 0.5, 0.0 }, { 0.5, 1.0 }, { 0.0, 0.5 }, { 1.0, 0.5 } };
        const ConnDirFlags dirs[4] = {
            ConnDirUp, ConnDirDown, ConnDirLeft, ConnDirRight };
        for (int i = 0; i < 4; ++i) {
            ShapeConnectionPin *pin = new ShapeConnectionPin(shape, 1,
                    pos[i][0], pos[i][1], true, 0.0, dirs[i]);
            pin->setExclusive(exclusive);
        }
    }
};

const int kCols = 6, kRows = 5;
const double kCell = 200;
const int kInitialConns = 12;
const int kSteps = 40;
const int kSeeds = 5;
const int kFixedCells[] = { 0, kCols - 1, kCols * (kRows - 1),
        kCols * kRows - 1 };

bool isFixedCell(int cell) {
    return std::find(std::begin(kFixedCells), std::end(kFixedCells), cell) !=
            std::end(kFixedCells);
}

Bounds boundsIn(int cell, Rng& rng) {
    double x = (cell % kCols) * kCell + 30 + rng.below(8) * 10;
    double y = (cell / kCols) * kCell + 30 + rng.below(8) * 10;
    return { x, y, 70, 60 };
}

Point gapPoint(Rng& rng) {
    return Point(rng.below(kCols + 1) * kCell,
            rng.below(kRows * 4) * 50 + 7);
}

class RandomEdits {
public:
    explicit RandomEdits(uint32_t seed) : seed(seed), rng{ seed } {}

    void run() {
        build();
        scene.process();
        if (!scene.check("initial scene")) {
            scene.writeSvg("RubberBandEdits_Seed" +
                    std::to_string(seed) + "-failed");
            return;
        }
        for (int step = 1; step <= kSteps; ++step) {
            edit();
            scene.router.aborted = false;
            const int abortAfter = (rng.below(8) == 0) ?
                    1 + rng.below(30) : 0;
            scene.router.abortAfter = abortAfter;
            scene.process();
            scene.router.abortAfter = 0;
            if (scene.router.aborted) {
                // Cancellation discards unpublished routes; no route state
                // is promised until the next transaction.
                continue;
            }
            const std::string when = "step " + std::to_string(step) + " (" +
                    lastEdit + ")";
            if (!scene.check(when)) {
                scene.writeSvg("RubberBandEdits_Seed" +
                        std::to_string(seed) + "-failed");
                return;
            }
        }
        if (seed == 1) {
            scene.writeSvg("RubberBandEdits_Seed1");
        }
    }

private:
    void build() {
        for (int cell = 0; cell < kCols * kRows; ++cell) {
            if (rng.below(3) != 0 || isFixedCell(cell)) {
                addShapeIn(cell);
            }
        }
        for (int i = 0; i < kInitialConns; ++i) {
            End src = randomEnd(0);
            scene.addConn(src, otherEnd(src));
        }
    }

    void addShapeIn(int cell) {
        bool exclusive = !isFixedCell(cell) && rng.below(3) == 0;
        cells[cell] = scene.addShape(boundsIn(cell, rng), exclusive);
    }

    int usesOf(unsigned int shape) {
        int uses = 0;
        for (const auto& conn : scene.conns) {
            uses += (conn.second.src.shape == shape);
            uses += (conn.second.dst.shape == shape);
        }
        return uses;
    }

    End randomEnd(unsigned int except) {
        while (true) {
            if (rng.below(4) == 0) {
                return End{ 0, gapPoint(rng) };
            }
            auto it = cells.begin();
            std::advance(it, rng.below(static_cast<unsigned int>(cells.size())));
            unsigned int shape = it->second;
            int uses = usesOf(shape);
            if (except) {
                const ConnModel& conn = scene.conns[except];
                uses -= (conn.src.shape == shape) +
                        (conn.dst.shape == shape);
            }
            if (!scene.shapes[shape].exclusive || uses < 4) {
                return End{ shape, Point() };
            }
        }
    }

    End otherEnd(const End& other, unsigned int except = 0) {
        while (true) {
            End end = randomEnd(except);
            if (end.shape != other.shape ||
                    (!end.shape && !near(end.point, other.point))) {
                return end;
            }
        }
    }

    unsigned int randomConn() {
        auto it = scene.conns.begin();
        std::advance(it,
                    rng.below(static_cast<unsigned int>(scene.conns.size())));
        return it->first;
    }

    void edit() {
        int cell = rng.below(kCols * kRows);
        switch (rng.below(10)) {
        case 0:
        case 1:
            lastEdit = "shapes moved";
            for (int n = rng.below(3); n >= 0; --n) {
                if (cells.count(cell)) {
                    scene.moveShape(cells[cell], boundsIn(cell, rng));
                }
                cell = rng.below(kCols * kRows);
            }
            return;
        case 2:
            if (!cells.count(cell)) {
                lastEdit = "shape added";
                addShapeIn(cell);
                return;
            }
            break;
        case 3:
            if (cells.count(cell) && !isFixedCell(cell)) {
                lastEdit = "shape " + std::to_string(cells[cell]) +
                        " deleted";
                scene.deleteShape(cells[cell]);
                cells.erase(cell);
                return;
            }
            break;
        case 4: {
            End src = randomEnd(0);
            unsigned int id = scene.addConn(src, otherEnd(src));
            lastEdit = "connector " + std::to_string(id) + " added";
            return;
        }
        case 5:
            if (scene.conns.size() > 5) {
                unsigned int id = randomConn();
                lastEdit = "connector " + std::to_string(id) + " deleted";
                scene.deleteConn(id);
                return;
            }
            break;
        case 6:
            if (!scene.conns.empty()) {
                unsigned int id = randomConn();
                const ConnModel& conn = scene.conns[id];
                scene.setDestination(id, otherEnd(conn.src, id));
                lastEdit = "connector " + std::to_string(id) +
                        " destination dragged";
                return;
            }
            break;
        default:
            break;
        }
        lastEdit = "nothing changed";
    }

    Scene scene;
    const uint32_t seed;
    Rng rng;
    std::map<int, unsigned int> cells;
    std::string lastEdit;
};

}  // namespace

TEST(RubberBandEdits, RandomEditsKeepRoutesValidAndExclusivePinsUnique) {
    for (int seed = 1; seed <= kSeeds; ++seed) {
        SCOPED_TRACE("seed " + std::to_string(seed));
        RandomEdits(static_cast<uint32_t>(seed)).run();
    }
}
