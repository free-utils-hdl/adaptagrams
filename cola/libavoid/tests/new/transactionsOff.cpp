#include <string>

#include "libavoid/libavoid.h"
#include "gtest/gtest.h"
#include "helpers.h"
/*
 * Router::setTransactionUse(false): every change to the scene is processed
 * at once. Changes made while an object is being constructed, or by the
 * router itself in the middle of a transaction, must not break it
 * (Aksem #87).
 */

using namespace Avoid;

// A connector created with both ends, after transactions were turned off.
// The constructor's setEndpoints() is deferred until the connector is set up
// (including its reroute flag) and then processed at once.
TEST(TransactionsOff, ConnectorCreatedWithEndpointsIsRouted) {
    Router router(OrthogonalRouting);
    router.setTransactionUse(false);
    ConnRef *conn = new ConnRef(&router, ConnEnd(Point(0, 0)),
            ConnEnd(Point(300, 100)));
    router.outputDiagramSVG("output/TransactionsOff_ConnectorCreatedWithEndpointsIsRouted");

    const PolyLine& route = conn->displayRoute();
    ASSERT_GE(route.size(), 2u);
    EXPECT_TRUE(route.ps.front().equals(Point(0, 0))) << routeToString(route);
    EXPECT_TRUE(route.ps.back().equals(Point(300, 100))) << routeToString(route);
}

// A hyperedge with two junctions 10 apart, joined by one connector, built
// with transactions on and then processed with them off, with
// improveHyperedgeRoutesMovingAddingAndDeletingJunctions. The improver
// creates a junction during the transaction; the transaction must complete,
// and every connector must have a route.
TEST(TransactionsOff, HyperedgeImprovementCompletes) {
    Router router(OrthogonalRouting);
    router.setRoutingOption(
            improveHyperedgeRoutesMovingAddingAndDeletingJunctions, true);
    auto addShape = [&](double x, double y) {
        Rectangle rect(Point(x, y), Point(x + 40, y + 40));
        ShapeRef *shape = new ShapeRef(&router, rect);
        addCentrePin(shape, 1, ConnDirAll);
        return shape;
    };
    ShapeRef *s0 = addShape(0, 80);
    ShapeRef *s1 = addShape(300, 0);
    ShapeRef *s2 = addShape(300, 160);
    ShapeRef *s3 = addShape(300, 300);
    JunctionRef *j1 = new JunctionRef(&router, Point(150, 100));
    JunctionRef *j2 = new JunctionRef(&router, Point(160, 100));
    new ConnRef(&router, ConnEnd(s0, 1), ConnEnd(j1));
    new ConnRef(&router, ConnEnd(j1), ConnEnd(j2));
    new ConnRef(&router, ConnEnd(j2), ConnEnd(s1, 1));
    new ConnRef(&router, ConnEnd(j2), ConnEnd(s2, 1));
    new ConnRef(&router, ConnEnd(j1), ConnEnd(s3, 1));

    router.setTransactionUse(false);
    router.processTransaction();
    router.outputDiagramSVG("output/TransactionsOff_HyperedgeImprovementCompletes");

    for (ConnRef *conn : router.connRefs) {
        EXPECT_GE(conn->displayRoute().size(), 2u) << "connector "
                << conn->id() << ": " << routeToString(conn->displayRoute());
    }
}

namespace {

struct CallbackEdit {
    Router *router;
    ConnRef *conn;
    unsigned int calls;
};

void editInsideCallback(void *data)
{
    CallbackEdit *edit = static_cast<CallbackEdit *>(data);
    ++edit->calls;
    if (edit->calls == 1u) {
        // This runs inside processTransaction() while transactions are off.
        // The change must be queued and processed after the running
        // transaction finishes, without a nested transaction.
        edit->conn->setDestEndpoint(ConnEnd(Point(300, 200)));
        EXPECT_FALSE(edit->router->processTransaction());
    }
}

}

TEST(TransactionsOff, ChangesMadeByCallbackAreProcessedAfterTransaction) {
    Router router(OrthogonalRouting);
    ShapeRef *shape = new ShapeRef(&router,
            Rectangle(Point(100, 50), Point(200, 150)));
    addCentrePin(shape, 1, ConnDirAll);
    ConnRef *conn = new ConnRef(&router, ConnEnd(Point(0, 0)),
            ConnEnd(Point(300, 100)));
    CallbackEdit edit = { &router, conn, 0 };
    conn->setCallback(editInsideCallback, &edit);

    router.setTransactionUse(false);
    EXPECT_TRUE(router.processTransaction());
    router.outputDiagramSVG("output/TransactionsOff_ChangesMadeByCallbackAreProcessedAfterTransaction");

    EXPECT_EQ(edit.calls, 2u);
    const PolyLine &route = conn->displayRoute();
    ASSERT_GE(route.size(), 2u);
    EXPECT_TRUE(route.ps.front().equals(Point(0, 0))) << routeToString(route);
    EXPECT_TRUE(route.ps.back().equals(Point(300, 200))) << routeToString(route);
}

TEST(TransactionsOff, JunctionsAndPinsConstructedWhileOff)
{
    Router router(OrthogonalRouting);
    router.setTransactionUse(false);

    ShapeRef *shape = new ShapeRef(&router,
            Rectangle(Point(0, 80), Point(40, 120)));
    ShapeConnectionPin *pin = new ShapeConnectionPin(shape, 1,
            ATTACH_POS_CENTRE, ATTACH_POS_CENTRE, true, 0.0, ConnDirAll);
    pin->setExclusive(false);
    JunctionRef *junction = new JunctionRef(&router, Point(200, 100));
    ConnRef *conn = new ConnRef(&router, ConnEnd(shape, 1),
            ConnEnd(junction));
    router.outputDiagramSVG("output/TransactionsOff_JunctionsAndPinsConstructedWhileOff");

    const PolyLine &route = conn->displayRoute();
    ASSERT_GE(route.size(), 2u);
    EXPECT_TRUE(route.ps.front().equals(Point(20, 100))) << routeToString(route);
    EXPECT_TRUE(route.ps.back().equals(Point(200, 100))) << routeToString(route);
}

TEST(TransactionsOff, SetEndpointsProcessesBothEndsTogether)
{
    Router router(OrthogonalRouting);
    router.setTransactionUse(false);
    ConnRef *conn = new ConnRef(&router);
    CallbackEdit edit = { &router, conn, 0 };
    conn->setCallback(editInsideCallback, &edit);

    conn->setEndpoints(ConnEnd(Point(0, 0)), ConnEnd(Point(200, 100)));
    router.outputDiagramSVG("output/TransactionsOff_SetEndpointsProcessesBothEndsTogether");

    // One transaction routed the complete connector; the callback then
    // changed the destination once, which was processed after it.
    EXPECT_EQ(edit.calls, 2u);
    const PolyLine &route = conn->displayRoute();
    ASSERT_GE(route.size(), 2u);
    EXPECT_TRUE(route.ps.back().equals(Point(300, 200))) << routeToString(route);
}
