// Object creation ids must not wrap at 2^32 and make sets ordered by id merge
// different live objects (Aksem #88).

#include <cstdint>
#include <limits>
#include <set>

#include "gtest/gtest.h"
#include "libavoid/libavoid.h"
#include "libavoid/scanline.h"
#include "libavoid/uniqueid.h"

using namespace Avoid;

TEST(UniqueIds, AllocatorUses64BitsAcross32BitBoundary) {
    const std::uint64_t saved = getNewUniqueIdCounterForTesting();
    // The old 32-bit allocator wrapped from UINT_MAX - 1 back to 1 here.
    setNewUniqueIdCounterForTesting(
            std::numeric_limits<std::uint32_t>::max() - 1u);
    const std::uint64_t atBoundary = getNewUniqueId();
    const std::uint64_t beyond32 = getNewUniqueId();
    setNewUniqueIdCounterForTesting(saved);

    EXPECT_EQ(atBoundary, 0xffffffffULL);
    EXPECT_EQ(beyond32, 0x100000000ULL);
    EXPECT_GT(beyond32, atBoundary);
}

TEST(UniqueIds, AllocatorSkipsZeroAt64BitWrap) {
    const std::uint64_t saved = getNewUniqueIdCounterForTesting();
    const std::uint64_t max = std::numeric_limits<std::uint64_t>::max();
    setNewUniqueIdCounterForTesting(max - 2u);
    const std::uint64_t last = getNewUniqueId();
    const std::uint64_t afterWrap = getNewUniqueId();
    setNewUniqueIdCounterForTesting(saved);

    EXPECT_EQ(last, max - 1u);
    EXPECT_EQ(afterWrap, 1u);
    EXPECT_NE(afterWrap, 0u);
}

TEST(UniqueIds, PinSetKeepsPinsWithCollidingLow32Bits) {
    const std::uint64_t saved = getNewUniqueIdCounterForTesting();
    {
        Router router(OrthogonalRouting);
        Rectangle rect(Point(0, 0), Point(100, 100));
        ShapeRef *shape = new ShapeRef(&router, rect);

        setNewUniqueIdCounterForTesting(0);
        ShapeConnectionPin *first = new ShapeConnectionPin(
                shape, 1, 0.5, 0.5, true, 0.0, ConnDirAll);

        // The full 64-bit id is 2^32 + 1; its public unsigned int
        // uniqueId() is 1, like the first pin's.
        setNewUniqueIdCounterForTesting(0x100000000ULL);
        ShapeConnectionPin *second = new ShapeConnectionPin(
                shape, 2, 0.5, 0.5, true, 0.0, ConnDirAll);

        EXPECT_EQ(first->uniqueId(), 1u);
        EXPECT_EQ(second->uniqueId(), 1u);

        CmpConnPinPtr less;
        EXPECT_TRUE(less(first, second));
        EXPECT_FALSE(less(second, first));

        ShapeConnectionPinSet pins;
        pins.insert(first);
        pins.insert(second);
        EXPECT_EQ(pins.size(), 2u);
    }
    setNewUniqueIdCounterForTesting(saved);
}

TEST(UniqueIds, ScanlineNodesKeepShapesWithCollidingLow32Bits) {
    const std::uint64_t saved = getNewUniqueIdCounterForTesting();
    {
        Router router(OrthogonalRouting);

        setNewUniqueIdCounterForTesting(0);
        Rectangle r1(Point(0, 0), Point(10, 10));
        ShapeRef *first = new ShapeRef(&router, r1);

        // The obstacle's full id is 2^32 + 1; uniqueId() is 1 like the first.
        setNewUniqueIdCounterForTesting(0x100000000ULL);
        Rectangle r2(Point(20, 0), Point(30, 10));
        ShapeRef *second = new ShapeRef(&router, r2);

        EXPECT_EQ(first->uniqueId(), 1u);
        EXPECT_EQ(second->uniqueId(), 1u);

        Node n1(first, 5.0);
        Node n2(second, 5.0);
        CmpNodePos less;
        EXPECT_TRUE(less(&n1, &n2));
        EXPECT_FALSE(less(&n2, &n1));

        std::set<Node *, CmpNodePos> nodes;
        nodes.insert(&n1);
        nodes.insert(&n2);
        EXPECT_EQ(nodes.size(), 2u);
    }
    setNewUniqueIdCounterForTesting(saved);
}
