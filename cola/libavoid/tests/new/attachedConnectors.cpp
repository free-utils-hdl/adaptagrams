#include <string>
#include <vector>

#include "libavoid/libavoid.h"
#include "gtest/gtest.h"
#include "helpers.h"
/*
 * Obstacle::attachedConnectors() returns connectors in ascending connector id
 * order, independent of the allocator's ConnEnd addresses (Aksem #69).
 */

using namespace Avoid;

TEST(AttachedConnectors, OrderedByConnectorId) {
    Router router(OrthogonalRouting);
    ShapeRef *a = new ShapeRef(&router, Rectangle(Point(0, 0), Point(40, 40)));
    ShapeRef *b = new ShapeRef(&router,
            Rectangle(Point(200, 0), Point(240, 40)));
    for (unsigned int cls = 1; cls <= 3; ++cls) {
        new ShapeConnectionPin(a, cls, ATTACH_POS_CENTRE, ATTACH_POS_CENTRE,
                true, 0.0, ConnDirAll);
        new ShapeConnectionPin(b, cls, ATTACH_POS_CENTRE, ATTACH_POS_CENTRE,
                true, 0.0, ConnDirAll);
    }
    // Create connectors in an order unrelated to their ids.
    new ConnRef(&router, ConnEnd(a, 1), ConnEnd(b, 1), 9);
    new ConnRef(&router, ConnEnd(a, 2), ConnEnd(b, 2), 4);
    new ConnRef(&router, ConnEnd(a, 3), ConnEnd(b, 3), 7);
    router.processTransaction();

    const ConnRefList attached = a->attachedConnectors();
    ASSERT_EQ(3u, attached.size());
    std::vector<unsigned int> ids;
    for (ConnRefList::const_iterator it = attached.begin();
            it != attached.end(); ++it) {
        ids.push_back((*it)->id());
    }
    EXPECT_EQ((std::vector<unsigned int>{4, 7, 9}), ids)
            << "attached connector ids are not ordered";
    EXPECT_EQ(ids, std::vector<unsigned int>(
            {4, 7, 9}));
}

// Helper for bindings whose compiler can't overload constructors by argument
// type (libavoid-js / Emscripten); it constructs the same ConnEnd as the
// JunctionRef constructor.
TEST(ConnEndCreate, FromJunctionRef) {
    Router router(OrthogonalRouting);
    JunctionRef *junction = new JunctionRef(&router, Point(100, 100));
    ConnEnd connEnd = ConnEnd::createConnEndFromJunctionRef(junction);
    EXPECT_EQ(ConnEndJunction, connEnd.type());
    EXPECT_EQ(junction, connEnd.junction());
    EXPECT_EQ(Point(100, 100), connEnd.position());
}
