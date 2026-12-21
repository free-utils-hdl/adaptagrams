#include "libavoid/libavoid.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <map>
#include <string>
#include <vector>

#include "gtest/gtest.h"
#include "helpers.h"

/*
 * Long edit sequences on one Router (Aksem #58).
 *
 * A diagram editor keeps one Router for the life of a diagram and applies
 * many mixed edits to it: moving, adding and deleting shapes, adding and
 * deleting connectors, dragging free endpoints, setting checkpoints and
 * aborting transactions.  These tests run scripted and deterministic
 * pseudo-random sequences and check after every completed transaction that
 * each route is valid, ends at its points, passes its checkpoints, enters no
 * shape and (for orthogonal routing) is axis aligned.
 *
 * Known unrelated bugs are excluded from the random scenes: no connection
 * pins (a lone shape with top/bottom pins can defeat orthogonal routing,
 * #80), no crossing penalty (it can cause checkpoints to be missed), at most
 * one checkpoint per connector (several checkpoints can currently be skipped
 * when a route turns back past its destination), no rubber-band routing
 * (#96) and no junctions.  Scripted shape moves compare the edited router's
 * route with a new router built from the same scene.
 */

using namespace Avoid;

namespace {

class EditorRouter : public Router {
public:
    explicit EditorRouter(unsigned int flags)
        : Router(flags), abortAfter(0), aborted(false) {}

    bool shouldContinueTransactionWithProgress(unsigned int, unsigned int,
            unsigned int, double) override {
        if (abortAfter > 0 && --abortAfter == 0) {
            aborted = true;
            return false;
        }
        return true;
    }

    int abortAfter;
    bool aborted;
};

struct Rng {
    uint32_t s;
    uint32_t below(uint32_t n) {
        s ^= s << 13;
        s ^= s >> 17;
        s ^= s << 5;
        return s % n;
    }
};

struct Box {
    double x, y, w, h;
};

struct ConnModel {
    Point src;
    Point dst;
    std::vector<Point> checkpoints;
};

struct Model {
    bool orthogonal = true;
    std::map<unsigned int, Box> shapes;
    std::map<unsigned int, ConnModel> conns;
};

struct Live {
    EditorRouter *router = nullptr;
    std::map<unsigned int, ShapeRef *> shapes;
    std::map<unsigned int, ConnRef *> conns;
};

Rectangle rectOf(const Box &b) {
    return Rectangle(Point(b.x, b.y), Point(b.x + b.w, b.y + b.h));
}

void configure(Router *router, const Model &model) {
    if (model.orthogonal) {
        router->setRoutingParameter(idealNudgingDistance, 4);
    }
    router->setRoutingParameter(segmentPenalty, 10);
    router->setRoutingParameter(crossingPenalty, 0);
}

void setCheckpoints(ConnRef *conn, const std::vector<Point> &points) {
    std::vector<Checkpoint> checkpoints;
    checkpoints.reserve(points.size());
    for (const Point &p : points) {
        checkpoints.push_back(Checkpoint(p));
    }
    conn->setRoutingCheckpoints(checkpoints);
}

void addShape(Live &live, unsigned int id, const Box &box) {
    live.shapes[id] = new ShapeRef(live.router, rectOf(box), id);
}

void addConn(Live &live, unsigned int id, const ConnModel &model) {
    ConnRef *conn = new ConnRef(live.router, ConnEnd(model.src),
            ConnEnd(model.dst), id);
    if (!model.checkpoints.empty()) {
        setCheckpoints(conn, model.checkpoints);
    }
    live.conns[id] = conn;
}

Live build(const Model &model, bool transactionsOff = false) {
    Live live;
    live.router = new EditorRouter(model.orthogonal ? OrthogonalRouting
            : PolyLineRouting);
    configure(live.router, model);
    if (transactionsOff) {
        live.router->setTransactionUse(false);
    }
    for (const auto &shape : model.shapes) {
        addShape(live, shape.first, shape.second);
    }
    for (const auto &conn : model.conns) {
        addConn(live, conn.first, conn.second);
    }
    live.router->processTransaction();
    return live;
}

bool near(const Point &a, const Point &b) {
    return std::fabs(a.x - b.x) < 0.01 && std::fabs(a.y - b.y) < 0.01;
}

// Whether segment a-b has a part strictly inside the box (shrunk slightly so
// running along a shape edge does not count).
bool entersBox(const Point &a, const Point &b, const Box &box) {
    double lo = 0, hi = 1;
    const double from[2] = { a.x, a.y };
    const double d[2] = { b.x - a.x, b.y - a.y };
    const double min[2] = { box.x + 0.01, box.y + 0.01 };
    const double max[2] = { box.x + box.w - 0.01, box.y + box.h - 0.01 };
    for (int i = 0; i < 2; ++i) {
        if (d[i] == 0) {
            if (from[i] <= min[i] || from[i] >= max[i]) {
                return false;
            }
            continue;
        }
        const double t1 = (min[i] - from[i]) / d[i];
        const double t2 = (max[i] - from[i]) / d[i];
        lo = std::max(lo, std::min(t1, t2));
        hi = std::min(hi, std::max(t1, t2));
    }
    return lo < hi;
}

bool onSegment(const Point &p, const Point &a, const Point &b) {
    const double len = euclideanDist(a, b);
    return std::fabs(euclideanDist(a, p) + euclideanDist(p, b) - len) < 0.01;
}

std::string describeRoute(const PolyLine &route) {
    std::string out;
    char buf[80];
    for (const Point &p : route.ps) {
        snprintf(buf, sizeof(buf), "(%.3f,%.3f) ", p.x, p.y);
        out += buf;
    }
    return out;
}

// Returns a description of the first problems found for the live scene, or
// an empty string when every route passes the model checks.
void checkRoutes(const Model &model, Live &live, int step,
        std::vector<std::string> &problems) {
    for (const auto &entry : model.conns) {
        const unsigned int id = entry.first;
        const ConnModel &expected = entry.second;
        ConnRef *conn = live.conns.at(id);
        const PolyLine &route = conn->displayRoute();
        auto problem = [&](const std::string &what) {
            if (problems.size() < 8) {
                problems.push_back("step " + std::to_string(step) +
                        ", connector " + std::to_string(id) + ": " + what +
                        " route=" + describeRoute(route));
            }
        };
        if (route.size() < 2) {
            problem("no route");
            continue;
        }
        if (!conn->hasValidRoute()) {
            problem("hasValidRoute() is false");
        }
        if (!near(route.ps.front(), expected.src)) {
            problem("wrong source endpoint");
        }
        if (!near(route.ps.back(), expected.dst)) {
            problem("wrong destination endpoint");
        }
        for (size_t i = 1; i < route.size(); ++i) {
            if (model.orthogonal &&
                    std::fabs(route.ps[i].x - route.ps[i - 1].x) > 0.01 &&
                    std::fabs(route.ps[i].y - route.ps[i - 1].y) > 0.01) {
                problem("diagonal segment in orthogonal route");
            }
            for (const auto &shape : model.shapes) {
                if (entersBox(route.ps[i - 1], route.ps[i], shape.second)) {
                    problem("enters shape " + std::to_string(shape.first));
                    break;
                }
            }
        }
        size_t segment = 1;
        for (const Point &cp : expected.checkpoints) {
            while (segment < route.size() &&
                    !onSegment(cp, route.ps[segment - 1], route.ps[segment])) {
                ++segment;
            }
            if (segment == route.size()) {
                char buf[128];
                snprintf(buf, sizeof(buf),
                        "misses checkpoint (%.1f,%.1f), src=(%.1f,%.1f) "
                        "dst=(%.1f,%.1f)", cp.x, cp.y, expected.src.x,
                        expected.src.y, expected.dst.x, expected.dst.y);
                problem(buf);
                break;
            }
        }
    }
}

bool sameRoute(const PolyLine &a, const PolyLine &b) {
    if (a.size() != b.size()) {
        return false;
    }
    for (size_t i = 0; i < a.size(); ++i) {
        if (!near(a.ps[i], b.ps[i])) {
            return false;
        }
    }
    return true;
}

void expectRoutesValid(const Model &model, Live &live, int step) {
    std::vector<std::string> problems;
    checkRoutes(model, live, step, problems);
    ASSERT_TRUE(problems.empty()) << problems.front();
}

// Scripted shape moves: one connector from left to right and one shape moved
// onto its path, off it, back, and to different heights.  After every move
// the edited router's route must equal a new router built from the model.
void checkScriptedMoves(bool orthogonal, bool checkpoint) {
    const Box positions[] = {
        { 200, 60, 60, 80 }, { 200, 400, 60, 80 }, { 200, 60, 60, 80 },
        { 200, 30, 60, 80 }, { 200, -300, 60, 80 }, { 200, 90, 60, 80 },
        { 200, 60, 60, 80 }
    };
    Model model;
    model.orthogonal = orthogonal;
    model.shapes[1] = positions[0];
    ConnModel conn;
    conn.src = Point(0, 100);
    conn.dst = Point(500, 100);
    if (checkpoint) {
        conn.checkpoints.push_back(Point(350, 160));
    }
    model.conns[100] = conn;

    Live live = build(model);
    for (int i = 0; i < 7; ++i) {
        if (i > 0) {
            model.shapes[1] = positions[i];
            live.router->moveShape(live.shapes[1], rectOf(positions[i]));
        }
        live.router->processTransaction();
        expectRoutesValid(model, live, i);

        Live fresh = build(model);
        {
            const PolyLine &edited = live.conns[100]->displayRoute();
            const PolyLine &rebuilt = fresh.conns[100]->displayRoute();
            EXPECT_TRUE(sameRoute(edited, rebuilt))
                    << "move " << i << ", orthogonal=" << orthogonal
                    << ", checkpoint=" << checkpoint
                    << "\nedited: " << describeRoute(edited)
                    << "\nfresh:  " << describeRoute(rebuilt);
        }
        delete fresh.router;
    }
    delete live.router;
}

const int kCols = 5;
const int kRows = 4;
const double kCell = 160;

Box boxIn(int cell, Rng &rng) {
    const double x = (cell % kCols) * kCell + 25 +
            rng.below(5) * 8;
    const double y = (cell / kCols) * kCell + 25 +
            rng.below(5) * 8;
    return { x, y, 50, 45 };
}

// A point on the grid of gaps between cells, where no shape can be.
Point gapPoint(Rng &rng) {
    const double x = rng.below(kCols + 1) * kCell;
    const double y = rng.below(kRows * 4) * 40 + 7;
    return Point(x, y);
}

void runRandomEdits(bool orthogonal, int steps, uint32_t seed,
        bool transactionsOff) {
    Rng rng = { seed };
    Model model;
    model.orthogonal = orthogonal;

    std::map<int, unsigned int> cells;
    unsigned int nextId = 1;
    const int fixedCells[3] = { 0, kCols - 1, kCols * kRows - 1 };
    for (int cell = 0; cell < kCols * kRows; ++cell) {
        const bool fixed = cell == fixedCells[0] ||
                cell == fixedCells[1] || cell == fixedCells[2];
        if (fixed || rng.below(3) != 0) {
            cells[cell] = nextId;
            model.shapes[nextId++] = boxIn(cell, rng);
        }
    }

    for (int i = 0; i < 12; ++i) {
        ConnModel conn;
        conn.src = gapPoint(rng);
        do {
            conn.dst = gapPoint(rng);
        } while (near(conn.src, conn.dst));
        model.conns[nextId++] = conn;
    }

    Live live = build(model, transactionsOff);
    expectRoutesValid(model, live, -1);

    auto randomConn = [&]() {
        auto it = model.conns.begin();
        std::advance(it, rng.below((uint32_t) model.conns.size()));
        return it->first;
    };

    unsigned int aborts = 0;
    for (int step = 0; step < steps; ++step) {
        const int op = rng.below(8);
        int cell = rng.below(kCols * kRows);
        if (op <= 1) {
            for (int n = rng.below(3); n >= 0; --n) {
                cell = rng.below(kCols * kRows);
                auto it = cells.find(cell);
                if (it == cells.end()) {
                    continue;
                }
                Box box = boxIn(cell, rng);
                model.shapes[it->second] = box;
                live.router->moveShape(live.shapes[it->second], rectOf(box));
            }
        } else if (op == 2 && !cells.count(cell)) {
            cells[cell] = nextId;
            model.shapes[nextId] = boxIn(cell, rng);
            addShape(live, nextId, model.shapes[nextId]);
            ++nextId;
        } else if (op == 3 && cells.count(cell) &&
                cell != fixedCells[0] && cell != fixedCells[1] &&
                cell != fixedCells[2]) {
            const unsigned int id = cells[cell];
            live.router->deleteShape(live.shapes[id]);
            live.shapes.erase(id);
            model.shapes.erase(id);
            cells.erase(cell);
        } else if (op == 4) {
            ConnModel conn;
            conn.src = gapPoint(rng);
            do {
                conn.dst = gapPoint(rng);
            } while (near(conn.src, conn.dst));
            model.conns[nextId] = conn;
            addConn(live, nextId, conn);
            ++nextId;
        } else if (op == 5 && model.conns.size() > 4) {
            const unsigned int id = randomConn();
            live.router->deleteConnector(live.conns[id]);
            live.conns.erase(id);
            model.conns.erase(id);
        } else if (op == 6 && !model.conns.empty()) {
            const unsigned int id = randomConn();
            Point p = gapPoint(rng);
            while ((rng.below(2) == 0 && near(p, model.conns[id].dst)) ||
                    near(p, model.conns[id].src)) {
                p = gapPoint(rng);
            }
            if (rng.below(2) == 0) {
                model.conns[id].src = p;
                live.conns[id]->setSourceEndpoint(ConnEnd(p));
            } else {
                model.conns[id].dst = p;
                live.conns[id]->setDestEndpoint(ConnEnd(p));
            }
        } else if (op == 7 && !model.conns.empty()) {
            const unsigned int id = randomConn();
            std::vector<Point> points;
            for (int n = rng.below(2); n > 0; --n) {
                points.push_back(gapPoint(rng));
            }
            model.conns[id].checkpoints = points;
            setCheckpoints(live.conns[id], points);
        }

        live.router->aborted = false;
        if (transactionsOff) {
            live.router->abortAfter = 0;
        } else {
            live.router->abortAfter = (step % 13 == 7) ? 1 : 0;
        }
        live.router->processTransaction();
        live.router->abortAfter = 0;
        if (live.router->aborted) {
            // The aborted transaction left queued changes for the next
            // processTransaction(); do not check incomplete routes.
            ASSERT_FALSE(transactionsOff);
            ++aborts;
            continue;
        }
        expectRoutesValid(model, live, step);

        // A second call with no new edits must have nothing to do and must
        // leave every route unchanged.
        const PolyLine before = live.conns.empty() ? PolyLine() :
                live.conns.begin()->second->displayRoute();
        EXPECT_FALSE(live.router->processTransaction());
        if (!live.conns.empty()) {
            EXPECT_TRUE(sameRoute(before,
                    live.conns.begin()->second->displayRoute()));
        }
    }

    if (!transactionsOff) {
        EXPECT_GT(aborts, 0u);
    }
    const std::string name = std::string("LongEditSequence_") +
            (orthogonal ? "Orthogonal" : "PolyLine") +
            (transactionsOff ? "_Off" : "") + "_" +
            std::to_string(steps) + "_" + std::to_string(seed);
    live.router->outputDiagramSVG((std::string(IMAGE_OUTPUT_PATH "output/") +
            name).c_str());
    delete live.router;
}

}

TEST(LongEditSequence, ScriptedMovesMatchFreshRouter) {
    for (int orthogonal = 1; orthogonal >= 0; --orthogonal) {
        for (int checkpoint = 0; checkpoint < 2; ++checkpoint) {
            SCOPED_TRACE(std::string(orthogonal ? "orthogonal" : "polyline") +
                    (checkpoint ? " with checkpoint" : " without checkpoint"));
            checkScriptedMoves(orthogonal != 0, checkpoint != 0);
        }
    }
}

TEST(LongEditSequence, RandomOrthogonalEditsKeepRoutesValid) {
    runRandomEdits(true, 120, 1, false);
}

TEST(LongEditSequence, RandomPolylineEditsKeepRoutesValid) {
    runRandomEdits(false, 120, 2, false);
}

TEST(LongEditSequence, RandomEditsWithTransactionsOffKeepRoutesValid) {
    runRandomEdits(true, 60, 3, true);
}
