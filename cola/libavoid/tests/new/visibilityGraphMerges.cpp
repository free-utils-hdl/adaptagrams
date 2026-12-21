#include "libavoid/libavoid.h"
#include "gtest/gtest.h"
#include "helpers.h"
#include "../routefingerprint.h"
/*
 * While it builds the orthogonal visibility graph, the sweep collects the
 * candidate segments of each horizontal line and merges the ones that
 * overlap (SegmentListWrapper::insert() in orthogonal.cpp).  New vertices
 * are created at the intersections of the merged segments and the vertical
 * visibility lines; like upstream, these sweep vertices use dummyOrthogID
 * rather than marking a segment's shape side (Aksem #38), so the merge no
 * longer decides vertex IDs.  These scenes pin down the routes through such
 * bridged sweep lines, so a change to the line grouping or merging
 * (mjwybrow/adaptagrams#90) can't alter them unnoticed.
 *
 * Both scenes come from shrinking random scenes.
 */

using namespace Avoid;

class VisibilityGraphMerges : public ::testing::Test {
protected:
    void SetUp() override {
        router = new Router(OrthogonalRouting);
    }

    void TearDown() override {
        delete router;
    }

    ShapeRef *addShape(Point topLeft, Point bottomRight) {
        Rectangle rectangle(topLeft, bottomRight);
        return new ShapeRef(router, rectangle);
    }

    ConnRef *addConnector(Point source, ConnDirFlags sourceDirs, Point target,
            ConnDirFlags targetDirs) {
        return new ConnRef(router, ConnEnd(source, sourceDirs),
                ConnEnd(target, targetDirs));
    }

    Router *router;
};

// On the line y = 390, a free endpoint visible only downwards gives a segment
// at (420, 390). Another free endpoint, (50, 390), then gives the segment left
// of it and the one right of it, which overlaps both. They merge into one
// bridged line, and `conn` is routed around the shape's top instead of
// through the sweep vertices along it.
TEST_F(VisibilityGraphMerges, BridgedFreeEndpointRoute) {
    addShape({ 180, 320 }, { 260, 380 });
    addConnector({ 250, 330 }, ConnDirDown, { 420, 390 }, ConnDirDown);
    addConnector({ 50, 390 }, ConnDirAll, { 280, 230 },
            ConnDirUp | ConnDirLeft | ConnDirRight);
    ConnRef *conn = addConnector({ 360, 220 }, ConnDirRight, { 210, 380 },
            ConnDirUp | ConnDirDown | ConnDirLeft);
    addConnector({ 410, 400 }, ConnDirAll, { 230, 210 },
            ConnDirLeft | ConnDirRight);

    router->processTransaction();
    router->outputDiagramSVG(IMAGE_OUTPUT_PATH
            "output/VisibilityGraphMerges_BridgedFreeEndpointKeepsLaterSegment");

    std::vector<Point> expected = { { 360, 220 }, { 406, 220 }, { 406, 270 },
            { 180, 270 }, { 180, 380 }, { 210, 380 } };
    EXPECT_THAT(conn, IsEqualToRoute(expected));
}

// The same with a pin: on the line y = 170, the pin at the middle of the
// bottom side of `inner`, visible only downwards, gives a segment there.
// Then `inner`'s bottom side gives the segment left of it and the side
// itself, which overlaps both; `conn` runs around `inner`'s left side.
TEST_F(VisibilityGraphMerges, BridgedPinRoute) {
    addShape({ 90, 100 }, { 170, 180 });
    ShapeRef *inner = addShape({ 100, 110 }, { 130, 170 });
    new ShapeConnectionPin(inner, 1, ATTACH_POS_CENTRE, ATTACH_POS_BOTTOM,
            true, 0.0, ConnDirDown);
    addConnector({ 370, 300 }, ConnDirUp | ConnDirLeft, { 380, 310 },
            ConnDirDown | ConnDirLeft | ConnDirRight);
    ConnRef *conn = addConnector({ 150, 100 },
            ConnDirDown | ConnDirLeft | ConnDirRight, { 230, 130 },
            ConnDirDown);

    router->processTransaction();
    router->outputDiagramSVG(IMAGE_OUTPUT_PATH
            "output/VisibilityGraphMerges_BridgedPinKeepsLaterSegment");

    std::vector<Point> expected = { { 150, 100 }, { 130, 100 }, { 130, 180 },
            { 230, 180 }, { 230, 130 } };
    EXPECT_THAT(conn, IsEqualToRoute(expected));
}

// The comb scene of Aksem #89: every line through the tops/bottoms of the
// short shapes holds a disjoint segment, so the old segment list scans made
// building the visibility graph grow faster than the graph.  Indexing the
// segments and scanline must keep every route unchanged.
TEST_F(VisibilityGraphMerges, CombSceneKeepsEveryRoute) {
    const int n = 30;
    for (int i = 0; i < n; ++i)
    {
        double x = i * 200;
        addShape({ x, 0 }, { x + 50, 50 });
        addShape({ x + 100, -500 }, { x + 150, 500 });
    }
    for (int i = 0; i + 1 < n; ++i)
    {
        addConnector({ double(i * 200 + 25), double(-50 - i % 7) },
                ConnDirAll, { double(i * 200 + 225), double(100 + i % 5) },
                ConnDirAll);
    }
    router->processTransaction();

    std::vector<ConnRef *> conns(router->connRefs.begin(),
            router->connRefs.end());
    conns = RouteFingerprint::sortedById(conns);
    const std::string expected[] = {
        "61|25.000,-50.000 75.000,-50.000 75.000,500.000 225.000,500.000 225.000,100.000",
        "62|225.000,-51.000 275.000,-51.000 275.000,500.000 425.000,500.000 425.000,101.000",
        "63|425.000,-52.000 475.000,-52.000 475.000,500.000 625.000,500.000 625.000,102.000",
        "64|625.000,-53.000 675.000,-53.000 675.000,500.000 825.000,500.000 825.000,103.000",
        "65|825.000,-54.000 875.000,-54.000 875.000,500.000 1025.000,500.000 1025.000,104.000",
        "66|1025.000,-55.000 1075.000,-55.000 1075.000,500.000 1225.000,500.000 1225.000,100.000",
        "67|1225.000,-56.000 1275.000,-56.000 1275.000,500.000 1425.000,500.000 1425.000,101.000",
        "68|1425.000,-50.000 1475.000,-50.000 1475.000,500.000 1625.000,500.000 1625.000,102.000",
        "69|1625.000,-51.000 1675.000,-51.000 1675.000,500.000 1825.000,500.000 1825.000,103.000",
        "70|1825.000,-52.000 1875.000,-52.000 1875.000,500.000 2025.000,500.000 2025.000,104.000",
        "71|2025.000,-53.000 2075.000,-53.000 2075.000,500.000 2225.000,500.000 2225.000,100.000",
        "72|2225.000,-54.000 2275.000,-54.000 2275.000,500.000 2425.000,500.000 2425.000,101.000",
        "73|2425.000,-55.000 2475.000,-55.000 2475.000,500.000 2625.000,500.000 2625.000,102.000",
        "74|2625.000,-56.000 2675.000,-56.000 2675.000,500.000 2825.000,500.000 2825.000,103.000",
        "75|2825.000,-50.000 2875.000,-50.000 2875.000,500.000 3025.000,500.000 3025.000,104.000",
        "76|3025.000,-51.000 3075.000,-51.000 3075.000,500.000 3225.000,500.000 3225.000,100.000",
        "77|3225.000,-52.000 3275.000,-52.000 3275.000,500.000 3425.000,500.000 3425.000,101.000",
        "78|3425.000,-53.000 3475.000,-53.000 3475.000,500.000 3625.000,500.000 3625.000,102.000",
        "79|3625.000,-54.000 3675.000,-54.000 3675.000,500.000 3825.000,500.000 3825.000,103.000",
        "80|3825.000,-55.000 3875.000,-55.000 3875.000,500.000 4025.000,500.000 4025.000,104.000",
        "81|4025.000,-56.000 4075.000,-56.000 4075.000,500.000 4225.000,500.000 4225.000,100.000",
        "82|4225.000,-50.000 4275.000,-50.000 4275.000,500.000 4425.000,500.000 4425.000,101.000",
        "83|4425.000,-51.000 4475.000,-51.000 4475.000,500.000 4625.000,500.000 4625.000,102.000",
        "84|4625.000,-52.000 4675.000,-52.000 4675.000,500.000 4825.000,500.000 4825.000,103.000",
        "85|4825.000,-53.000 4875.000,-53.000 4875.000,500.000 5025.000,500.000 5025.000,104.000",
        "86|5025.000,-54.000 5075.000,-54.000 5075.000,500.000 5225.000,500.000 5225.000,100.000",
        "87|5225.000,-55.000 5275.000,-55.000 5275.000,500.000 5425.000,500.000 5425.000,101.000",
        "88|5425.000,-56.000 5475.000,-56.000 5475.000,500.000 5625.000,500.000 5625.000,102.000",
        "89|5625.000,-50.000 5675.000,-50.000 5675.000,500.000 5825.000,500.000 5825.000,103.000",
    };
    ASSERT_EQ(conns.size(), sizeof(expected) / sizeof(expected[0]));
    for (size_t i = 0; i < conns.size(); ++i)
    {
        SCOPED_TRACE("connector " + std::to_string(conns[i]->id()));
        EXPECT_TRUE(conns[i]->hasValidRoute());
        EXPECT_EQ(RouteFingerprint::connectorKey(conns[i]),
                std::string(expected[i]));
    }
}
