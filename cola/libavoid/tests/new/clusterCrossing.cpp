#include <string>
#include <vector>

#include "libavoid/libavoid.h"
#include "gtest/gtest.h"
#include "helpers.h"
/*
 * Clusters and clusterCrossingPenalty (4000 by default): a connector whose
 * ends are outside a cluster goes around it when it can, and any cluster
 * polygon routes without failing an assertion.
 */

using namespace Avoid;

namespace {

struct ClusterCase
{
    std::string name;
    ConnType routingType;
    Point src, dst;
};

void PrintTo(const ClusterCase& c, std::ostream *os)
{
    *os << c.name;
}

std::string clusterCaseName(const ::testing::TestParamInfo<ClusterCase>& info)
{
    return info.param.name;
}

}  // namespace

// The cluster (100, 100)-(200, 200) has a small shape in each corner, so its
// corners are corners of shapes. A connector from (50, 150) to (250, 150)
// must go around the cluster: no segment of its route enters it.
class ClusterWithCornerShapes : public ::testing::TestWithParam<ConnType> {
};

TEST_P(ClusterWithCornerShapes, RouteGoesAround) {
    const ConnType type = GetParam();
    Router router(OrthogonalRouting | PolyLineRouting);
    const double corners[4][2] = {
            { 100, 100 }, { 190, 100 }, { 100, 190 }, { 190, 190 } };
    for (const auto& c : corners)
    {
        Rectangle r(Point(c[0], c[1]), Point(c[0] + 10, c[1] + 10));
        new ShapeRef(&router, r);
    }
    Rectangle rc(Point(100, 100), Point(200, 200));
    new ClusterRef(&router, rc);
    ConnRef *conn = new ConnRef(&router, ConnEnd(Point(50, 150)),
            ConnEnd(Point(250, 150)));
    conn->setRoutingType(type);
    router.processTransaction();
    const std::string name =
            (type == ConnType_Orthogonal) ? "Orthogonal" : "PolyLine";
    writeDiagramSvg(&router, IMAGE_OUTPUT_PATH
            "output/ClusterWithCornerShapes_RouteGoesAround_" + name,
            "Expected: the route goes around the cluster (dashed blue): no "
            "segment of it enters the cluster.");

    const PolyLine& route = conn->displayRoute();
    EXPECT_TRUE(conn->hasValidRoute()) << routeToString(route);
    for (size_t i = 1; i < route.size(); ++i)
    {
        EXPECT_FALSE(segmentEntersBox(route.ps[i - 1], route.ps[i],
                100, 100, 200, 200))
                << "segment " << i << " of " << routeToString(route);
    }
}

INSTANTIATE_TEST_SUITE_P(Types, ClusterWithCornerShapes,
        ::testing::Values(ConnType_PolyLine, ConnType_Orthogonal),
        [](const ::testing::TestParamInfo<ConnType>& info) {
            return std::string((info.param == ConnType_Orthogonal) ?
                    "Orthogonal" : "PolyLine");
        });

// The cluster (100, 100)-(200, 200) holds one shape in its middle, so its
// corners aren't corners of shapes. The connector must route, wherever its
// ends are. It doesn't check whether the route goes around the cluster: in
// this scene nothing outside the cluster gives the visibility graph a way
// around, and whether the router adds one is one of the questions of the
// issue.
class ClusterWithoutCornerShapes
        : public ::testing::TestWithParam<ClusterCase> {
};

TEST_P(ClusterWithoutCornerShapes, Routes) {
    const ClusterCase& c = GetParam();
    Router router(OrthogonalRouting | PolyLineRouting);
    Rectangle rs(Point(140, 140), Point(160, 160));
    new ShapeRef(&router, rs);
    Rectangle rc(Point(100, 100), Point(200, 200));
    new ClusterRef(&router, rc);
    ConnRef *conn = new ConnRef(&router, ConnEnd(c.src), ConnEnd(c.dst));
    conn->setRoutingType(c.routingType);
    router.processTransaction();
    writeDiagramSvg(&router, IMAGE_OUTPUT_PATH
            "output/ClusterWithoutCornerShapes_Routes_" + c.name,
            "Expected: a valid route between its ends. Whether it goes "
            "around the cluster (dashed blue) isn't checked.");

    EXPECT_TRUE(conn->hasValidRoute())
            << routeToString(conn->displayRoute());
    if ((c.routingType == ConnType_PolyLine) &&
            (c.name == "PolyLine_BothOutside"))
    {
        // Polyline cluster corners are added as visibility vertices, so the
        // crossing penalty can steer an outside connector around the cluster.
        EXPECT_FALSE(routeEntersBox(conn->displayRoute(), Box{
                Point(100, 100), Point(200, 200) }))
                << routeToString(conn->displayRoute());
    }
}

// Orthogonal connectors route today.
INSTANTIATE_TEST_SUITE_P(Orthogonal, ClusterWithoutCornerShapes,
        ::testing::Values(
            ClusterCase{ "Orthogonal_BothOutside", ConnType_Orthogonal,
                    Point(50, 120), Point(250, 120) },
            ClusterCase{ "Orthogonal_OneInside", ConnType_Orthogonal,
                    Point(120, 120), Point(250, 120) },
            ClusterCase{ "Orthogonal_BothInside", ConnType_Orthogonal,
                    Point(120, 120), Point(180, 180) }),
        clusterCaseName);

// Polyline connectors used to fail an assertion in cost() (makepath.cpp) in
// Debug builds, because a corner of the cluster wasn't a vertex of the
// visibility graph.  Cluster corners without a shape vertex now get
// visibility vertices of their own, so the connector routes and the crossing
// penalty can steer it around the cluster
// (https://github.com/Aksem/adaptagrams/issues/110).
INSTANTIATE_TEST_SUITE_P(PolyLine, ClusterWithoutCornerShapes,
        ::testing::Values(
            ClusterCase{ "PolyLine_BothOutside", ConnType_PolyLine,
                    Point(50, 120), Point(250, 120) },
            ClusterCase{ "PolyLine_OneInside", ConnType_PolyLine,
                    Point(120, 120), Point(250, 120) },
            ClusterCase{ "PolyLine_BothInside", ConnType_PolyLine,
                    Point(120, 120), Point(180, 180) }),
        clusterCaseName);

TEST(ClusterWithoutCornerShapes, PolyLineClusterUpdatesOnSetNewPolyAndDelete) {
    Router router(OrthogonalRouting | PolyLineRouting);
    Rectangle rs(Point(140, 140), Point(160, 160));
    new ShapeRef(&router, rs);
    ClusterRef *cluster = new ClusterRef(&router,
            Rectangle(Point(100, 100), Point(200, 200)));
    ConnRef *conn = new ConnRef(&router, ConnEnd(Point(50, 120)),
            ConnEnd(Point(250, 120)));
    conn->setRoutingType(ConnType_PolyLine);
    router.processTransaction();
    const Box oldBox = { Point(100, 100), Point(200, 200) };
    EXPECT_TRUE(conn->hasValidRoute());
    EXPECT_FALSE(routeEntersBox(conn->displayRoute(), oldBox))
            << routeToString(conn->displayRoute());

    // Moving the cluster must rebuild its visibility vertices rather than
    // leaving the old corners in the graph.
    const Box newBox = { Point(80, 110), Point(180, 210) };
    cluster->setNewPoly(Rectangle(newBox.min, newBox.max));
    router.processTransaction();
    EXPECT_TRUE(conn->hasValidRoute());
    EXPECT_FALSE(routeEntersBox(conn->displayRoute(), newBox))
            << routeToString(conn->displayRoute());

    // Deleting the cluster removes those corners, so the route may go
    // straight through the area again.
    router.deleteCluster(cluster);
    router.processTransaction();
    EXPECT_TRUE(conn->hasValidRoute());
    EXPECT_TRUE(routeEntersBox(conn->displayRoute(), newBox))
            << routeToString(conn->displayRoute());
}

// The scene of ClusterWithoutCornerShapes, with a second connector whose
// checkpoint lies on the scene's top line. When the checkpoint must be left
// upwards, the router adds a line above the scene for it
// (https://github.com/Aksem/adaptagrams/issues/75, checkpointDirections.cpp).
// Every orthogonal route is searched on the same graph, so the connector
// that crossed the cluster can now go around it on that line, which costs
// less than clusterCrossingPenalty. idealNudgingDistance 30 puts the line
// above the cluster. One router is edited over two transactions: the
// checkpoint's departure changes from ConnDirAll, which needs no room, to
// ConnDirUp.
TEST(ClusterWithoutCornerShapes, RoomBeyondACheckpointGivesAWayAround) {
    Router router(OrthogonalRouting);
    router.setRoutingParameter(idealNudgingDistance, 30);
    Rectangle rs(Point(140, 140), Point(160, 160));
    new ShapeRef(&router, rs);
    Rectangle rc(Point(100, 100), Point(200, 200));
    new ClusterRef(&router, rc);
    Box cluster;
    cluster.min = Point(100, 100);
    cluster.max = Point(200, 200);
    ConnRef *crossing = new ConnRef(&router, ConnEnd(Point(50, 120)),
            ConnEnd(Point(250, 120)));
    ConnRef *withCheckpoint = new ConnRef(&router, ConnEnd(Point(300, 120)),
            ConnEnd(Point(400, 120)));
    const Point cp(350, 120);
    withCheckpoint->setRoutingCheckpoints({ Checkpoint(cp, ConnDirAll,
            ConnDirAll) });
    router.processTransaction();
    const std::string path = IMAGE_OUTPUT_PATH
            "output/ClusterWithoutCornerShapes_RoomBeyondACheckpointGivesAWayAround";
    const std::vector<SvgLabel> labels = { { Point(50, 120), "crossing" },
            { Point(400, 120), "withCheckpoint" } };
    writeDiagramSvg(&router, path + "-1", "withCheckpoint may leave its "
            "checkpoint (red circle) in any direction.\nExpected, as the "
            "control for -2: crossing enters the cluster (dashed blue).",
            labels);

    EXPECT_TRUE(routeEntersBox(crossing->displayRoute(), cluster))
            << routeToString(crossing->displayRoute());

    withCheckpoint->setRoutingCheckpoints({ Checkpoint(cp, ConnDirAll,
            ConnDirUp) });
    router.processTransaction();
    LineReps markers;
    addCheckpointDirectionMarkers(markers, cp, ConnDirNone, ConnDirUp);
    writeDiagramSvg(&router, path + "-2", "withCheckpoint must leave its "
            "checkpoint (red circle) upwards (red arrow).\nExpected: "
            "withCheckpoint has a valid route, and crossing goes over the "
            "cluster (dashed blue) on the line y = 90 added above the scene: "
            "(50, 120) (50, 90) (250, 90) (250, 120).", labels, &markers);

    EXPECT_TRUE(withCheckpoint->hasValidRoute())
            << routeToString(withCheckpoint->displayRoute());
    EXPECT_EQ(routeToString(crossing->displayRoute()),
            "(50, 120) (50, 90) (250, 90) (250, 120)");
}

// Creating or deleting a cluster marks already-routed connectors for
// rerouting, so their routes respect the new cluster crossing penalty or stop
// making a detour around a deleted cluster (Aksem #135).
class ClusterReroutesExistingConnector
        : public ::testing::TestWithParam<ConnType> {};

TEST_P(ClusterReroutesExistingConnector, RouteFollowsAddAndDelete) {
    const ConnType type = GetParam();
    Router router(OrthogonalRouting | PolyLineRouting);
    const double corners[4][2] = {
            { 100, 100 }, { 190, 100 }, { 100, 190 }, { 190, 190 } };
    for (const auto& c : corners) {
        Rectangle r(Point(c[0], c[1]), Point(c[0] + 10, c[1] + 10));
        new ShapeRef(&router, r);
    }
    ConnRef *conn = new ConnRef(&router, ConnEnd(Point(50, 150)),
            ConnEnd(Point(250, 150)));
    conn->setRoutingType(type);
    router.processTransaction();
    Box clusterBox;
    clusterBox.min = Point(100, 100);
    clusterBox.max = Point(200, 200);
    EXPECT_TRUE(routeEntersBox(conn->displayRoute(), clusterBox))
            << routeToString(conn->displayRoute());

    Rectangle rc(Point(100, 100), Point(200, 200));
    ClusterRef *cluster = new ClusterRef(&router, rc);
    router.processTransaction();
    EXPECT_TRUE(conn->hasValidRoute());
    EXPECT_FALSE(routeEntersBox(conn->displayRoute(), clusterBox))
            << "route still crosses a newly created cluster: "
            << routeToString(conn->displayRoute());

    router.deleteCluster(cluster);
    router.processTransaction();
    EXPECT_TRUE(conn->hasValidRoute());
    EXPECT_TRUE(routeEntersBox(conn->displayRoute(), clusterBox))
            << "route keeps a detour around a deleted cluster: "
            << routeToString(conn->displayRoute());
}

INSTANTIATE_TEST_SUITE_P(Types, ClusterReroutesExistingConnector,
        ::testing::Values(ConnType_PolyLine, ConnType_Orthogonal),
        [](const ::testing::TestParamInfo<ConnType>& info) {
            return std::string((info.param == ConnType_Orthogonal) ?
                    "Orthogonal" : "PolyLine");
        });

TEST(ClusterSetNewPoly, ReroutesExistingConnector) {
    Router router(OrthogonalRouting);
    const double corners[4][2] = {
            { 100, 100 }, { 190, 100 }, { 100, 190 }, { 190, 190 } };
    for (const auto& c : corners) {
        Rectangle r(Point(c[0], c[1]), Point(c[0] + 10, c[1] + 10));
        new ShapeRef(&router, r);
    }
    ConnRef *conn = new ConnRef(&router, ConnEnd(Point(50, 150)),
            ConnEnd(Point(250, 150)));
    router.processTransaction();
    ClusterRef *cluster = new ClusterRef(&router,
            Rectangle(Point(100, 100), Point(200, 200)));
    router.processTransaction();
    Box oldBox;
    oldBox.min = Point(100, 100);
    oldBox.max = Point(200, 200);
    EXPECT_FALSE(routeEntersBox(conn->displayRoute(), oldBox));

    cluster->setNewPoly(Rectangle(Point(100, 300), Point(200, 400)));
    router.processTransaction();
    EXPECT_TRUE(routeEntersBox(conn->displayRoute(), oldBox))
            << "route keeps a detour after the cluster moved away: "
            << routeToString(conn->displayRoute());
    router.deleteCluster(cluster);
}
