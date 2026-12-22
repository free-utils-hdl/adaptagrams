/*

 * vim: ts=4 sw=4 et tw=0 wm=0
 *
 * Expected route structure fingerprints for the old-style libavoid tests
 * instrumented with OldRouteChecks (see oldroutechecks.h).  Each key maps to
 * one platform-neutral FNV-1a hash of the connectors' route structure:
 * validity, endpoint attachment identities, anchor endpoints, raw route point
 * identities/orientations and simplified display route point identities/
 * orientations.  Free segment coordinates after orthogonal nudging and
 * platform-variable hyperedge junction geometry are not part of the key;
 * connectors with junction endpoints use their endpoint attachment graph and
 * are checked for finite orthogonal routes instead.  The same baseline is
 * therefore valid on every platform without platform-specific hashes.
 * To regenerate after an intentional routing change, run the instrumented
 * tests with AVOID_UPDATE_ROUTE_BASELINES=1 and replace the table below with
 * their ROUTE_CHECK lines (key, FNV-1a hash, connector count).  Keys are
 * "<test source>:<phase>#<call index>" and the hashes are checked by
 * OldRouteChecks::check() in Debug and Release builds.
 */
#ifndef ADAPTAGRAMS_LIBAVOID_TESTS_OLDROUTESBASELINE_H
#define ADAPTAGRAMS_LIBAVOID_TESTS_OLDROUTESBASELINE_H

#include <cstddef>

namespace OldRouteBaseline
{

struct Entry
{
    const char *key;
    const char *hash;
};

static const Entry entries[] = {
    { "buildOrthogonalChannelInfo1.cpp:final#0", "2fe71cbed34c5af5" }, // 3 connectors
    { "buildOrthogonalChannelInfo1.cpp:output#0", "2fe71cbed34c5af5" }, // 3 connectors
    { "checkpoints01.cpp:final#0", "ccfc581d7b41a266" }, // 6 connectors
    { "checkpoints01.cpp:output#0", "d0109345104d595b" }, // 6 connectors
    { "checkpoints01.cpp:output#1", "ccfc581d7b41a266" }, // 6 connectors
    { "complex.cpp:final#0", "14650fb0739d0383" }, // 0 connectors
    { "complex.cpp:output#0", "14650fb0739d0383" }, // 0 connectors
    { "complex.cpp:transaction#0", "78a923de33723e9f" }, // 1 connectors
    { "complex.cpp:transaction#1", "9d678f98dc819ecd" }, // 1 connectors
    { "complex.cpp:transaction#2", "6f3346ad647c722b" }, // 1 connectors
    { "complex.cpp:transaction#3", "6f3346ad647c722b" }, // 1 connectors
    { "complex.cpp:transaction#4", "84bbd1e4031f24d1" }, // 1 connectors
    { "complex.cpp:transaction#5", "6f3346ad647c722b" }, // 1 connectors
    { "complex.cpp:transaction#6", "14650fb0739d0383" }, // 0 connectors
    { "complex.cpp:transaction#7", "14650fb0739d0383" }, // 0 connectors
    { "complex.cpp:transaction#8", "14650fb0739d0383" }, // 0 connectors
    { "complex.cpp:transaction#9", "14650fb0739d0383" }, // 0 connectors
    { "connectionpin01.cpp:final#0", "252a19e721988337" }, // 1 connectors
    { "connectionpin01.cpp:output#0", "381ff5abc5e297b6" }, // 1 connectors
    { "connectionpin01.cpp:output#1", "9109347796232f40" }, // 1 connectors
    { "connectionpin01.cpp:output#2", "252a19e721988337" }, // 1 connectors
    { "connectionpin02.cpp:final#0", "050597c4c5e90a95" }, // 2 connectors
    { "connectionpin02.cpp:output#0", "a01804e6706cb130" }, // 2 connectors
    { "connectionpin02.cpp:output#1", "7f2a4fbac86a9a9a" }, // 2 connectors
    { "connectionpin02.cpp:output#2", "050597c4c5e90a95" }, // 2 connectors
    { "connectionpin02.cpp:output#3", "ac66a2e98e5280ae" }, // 2 connectors
    { "connectionpin02.cpp:output#4", "6d12836b9bf01f0d" }, // 2 connectors
    { "connectionpin02.cpp:output#5", "aa2bf5c976c76420" }, // 2 connectors
    { "connectionpin02.cpp:output#6", "7bb3e9f58b333415" }, // 2 connectors
    { "connectionpin02.cpp:output#7", "050597c4c5e90a95" }, // 2 connectors
    { "connectionpin03.cpp:final#0", "5aae3c2c9ec58914" }, // 20 connectors
    { "connectionpin03.cpp:output#0", "5aae3c2c9ec58914" }, // 20 connectors
    { "connendmove.cpp:final#0", "10cd5d250e4716f8" }, // 1 connectors
    { "connendmove.cpp:output#0", "315c67c5a42b2be2" }, // 1 connectors
    { "connendmove.cpp:output#1", "bb2c4c783ff9e15b" }, // 1 connectors
    { "connendmove.cpp:output#2", "10cd5d250e4716f8" }, // 1 connectors
    { "endlessLoop01.cpp:final#0", "14650fb0739d0383" }, // 0 connectors
    { "endlessLoop01.cpp:output#0", "d74b24f9046c7a7d" }, // 8 connectors
    { "example.cpp:final#0", "6f3346ad647c722b" }, // 1 connectors
    { "example.cpp:output#0", "6f3346ad647c722b" }, // 1 connectors
    { "example.cpp:transaction#0", "78a923de33723e9f" }, // 1 connectors
    { "example.cpp:transaction#1", "9d678f98dc819ecd" }, // 1 connectors
    { "example.cpp:transaction#2", "6f3346ad647c722b" }, // 1 connectors
    { "example.cpp:transaction#3", "6f3346ad647c722b" }, // 1 connectors
    { "freeFloatingDirection01.cpp:final#0", "5f38f7b49d51390a" }, // 250 connectors
    { "freeFloatingDirection01.cpp:output#0", "5f38f7b49d51390a" }, // 250 connectors
    { "freeFloatingDirection01.cpp:output#1", "5f38f7b49d51390a" }, // 250 connectors
    { "hola01.cpp:final#0", "c4239734e2059a0b" }, // 70 connectors
    { "hola01.cpp:output#0", "c4239734e2059a0b" }, // 70 connectors
    { "hyperedge01.cpp:final#0", "45a8ffd0eacef893" }, // 16 connectors
    { "hyperedge01.cpp:output#0", "45a8ffd0eacef893" }, // 16 connectors
    { "hyperedge01.cpp:output#1", "45a8ffd0eacef893" }, // 16 connectors
    { "hyperedge02.cpp:final#0", "2201400856302b88" }, // 9 connectors
    { "hyperedge02.cpp:output#0", "2201400856302b88" }, // 9 connectors
    { "hyperedgeLoop1.cpp:final#0", "14650fb0739d0383" }, // 0 connectors
    { "hyperedgeLoop1.cpp:output#0", "2cd13ce50e38d0fb" }, // 2 connectors
    { "hyperedgeLoop1.cpp:output#1", "ba37a2e40071cda2" }, // 3 connectors
    { "improveHyperedge05.cpp:final#0", "97a33199627a626b" }, // 5 connectors
    { "improveHyperedge05.cpp:output#0", "14650fb0739d0383" }, // 0 connectors
    { "improveHyperedge05.cpp:output#1", "8adf8e8630b5f286" }, // 4 connectors
    { "improveHyperedge05.cpp:output#2", "97a33199627a626b" }, // 5 connectors
    { "improveHyperedge05.cpp:output#3", "97a33199627a626b" }, // 5 connectors
    { "infinity.cpp:final#0", "5e0ca123e6ec9abf" }, // 3 connectors
    { "infinity.cpp:output#0", "5e0ca123e6ec9abf" }, // 3 connectors
    { "inline.cpp:final#0", "73b6c4e0d1445e9b" }, // 6 connectors
    { "inline.cpp:output#0", "73b6c4e0d1445e9b" }, // 6 connectors
    { "inlineOverlap07.cpp:final#0", "6ad19adc1aa36cf5" }, // 4 connectors
    { "inlineOverlap07.cpp:output#0", "6ad19adc1aa36cf5" }, // 4 connectors
    { "inlineShapes.cpp:final#0", "1e142d0ce665847d" }, // 6 connectors
    { "inlineShapes.cpp:output#0", "1e142d0ce665847d" }, // 6 connectors
    { "junction01.cpp:final#0", "d855472454b3ac6f" }, // 6 connectors
    { "junction01.cpp:output#0", "d855472454b3ac6f" }, // 6 connectors
    { "junction02.cpp:final#0", "ae4b0e803059fd42" }, // 6 connectors
    { "junction02.cpp:output#0", "c0e61ff730dd7057" }, // 6 connectors
    { "junction02.cpp:output#1", "ae4b0e803059fd42" }, // 6 connectors
    { "junction03.cpp:final#0", "90f2f727a083f6a9" }, // 6 connectors
    { "junction03.cpp:output#0", "1a74336b1da3b55e" }, // 6 connectors
    { "junction03.cpp:output#1", "90f2f727a083f6a9" }, // 6 connectors
    { "junction04.cpp:final#0", "99c489198c76a034" }, // 1 connectors
    { "junction04.cpp:output#0", "f3dc4579fbc44b4e" }, // 1 connectors
    { "junction04.cpp:output#1", "f8b9cb39d76c7008" }, // 2 connectors
    { "junction04.cpp:output#2", "059e16a0714ba8ca" }, // 3 connectors
    { "junction04.cpp:output#3", "f67817bdd0edea70" }, // 2 connectors
    { "junction04.cpp:output#4", "99c489198c76a034" }, // 1 connectors
    { "latesetup.cpp:final#0", "223d8bf18c92db3d" }, // 1 connectors
    { "latesetup.cpp:transaction#0", "78a923de33723e9f" }, // 1 connectors
    { "latesetup.cpp:transaction#1", "0ecb520552b40b8b" }, // 1 connectors
    { "latesetup.cpp:transaction#2", "223d8bf18c92db3d" }, // 1 connectors
    { "latesetup.cpp:transaction#3", "223d8bf18c92db3d" }, // 1 connectors
    { "lineSegWrapperCrash1.cpp:final#0", "bb2336fd14406235" }, // 120 connectors
    { "lineSegWrapperCrash1.cpp:output#0", "bb2336fd14406235" }, // 120 connectors
    { "lineSegWrapperCrash2.cpp:final#0", "bb2336fd14406235" }, // 120 connectors
    { "lineSegWrapperCrash2.cpp:output#0", "bb2336fd14406235" }, // 120 connectors
    { "lineSegWrapperCrash3.cpp:final#0", "bb2336fd14406235" }, // 120 connectors
    { "lineSegWrapperCrash3.cpp:output#0", "bb2336fd14406235" }, // 120 connectors
    { "lineSegWrapperCrash4.cpp:final#0", "bb2336fd14406235" }, // 120 connectors
    { "lineSegWrapperCrash4.cpp:output#0", "bb2336fd14406235" }, // 120 connectors
    { "lineSegWrapperCrash5.cpp:final#0", "bb2336fd14406235" }, // 120 connectors
    { "lineSegWrapperCrash5.cpp:output#0", "bb2336fd14406235" }, // 120 connectors
    { "lineSegWrapperCrash6.cpp:final#0", "bb2336fd14406235" }, // 120 connectors
    { "lineSegWrapperCrash6.cpp:output#0", "bb2336fd14406235" }, // 120 connectors
    { "lineSegWrapperCrash7.cpp:final#0", "bb2336fd14406235" }, // 120 connectors
    { "lineSegWrapperCrash7.cpp:output#0", "bb2336fd14406235" }, // 120 connectors
    { "lineSegWrapperCrash8.cpp:final#0", "bb2336fd14406235" }, // 120 connectors
    { "lineSegWrapperCrash8.cpp:output#0", "bb2336fd14406235" }, // 120 connectors
    { "multiconnact.cpp:final#0", "3839632a70e60255" }, // 2 connectors
    { "multiconnact.cpp:transaction#0", "3839632a70e60255" }, // 2 connectors
    { "multiconnact.cpp:transaction#1", "48cc9b19627126bf" }, // 2 connectors
    { "multiconnact.cpp:transaction#2", "3839632a70e60255" }, // 2 connectors
    { "node1.cpp:final#0", "f8a09cd0b8c6da05" }, // 3 connectors
    { "node1.cpp:output#0", "f8a09cd0b8c6da05" }, // 3 connectors
    { "nudgeold.cpp:final#0", "4420ff266e45fe22" }, // 7 connectors
    { "nudgeold.cpp:output#0", "4420ff266e45fe22" }, // 7 connectors
    { "orderassertion.cpp:final#0", "94d1831d30aa3863" }, // 173 connectors
    { "orderassertion.cpp:output#0", "94d1831d30aa3863" }, // 173 connectors
    { "overlappingRects.cpp:final#0", "b3e628e509e9c53b" }, // 158 connectors
    { "overlappingRects.cpp:output#0", "b3e628e509e9c53b" }, // 158 connectors
    { "performance01.cpp:final#0", "4a4511880e9c3ea7" }, // 558 connectors
    { "performance01.cpp:output#0", "4a4511880e9c3ea7" }, // 558 connectors
    { "reallyslowrouting.cpp:final#0", "4a4511880e9c3ea7" }, // 558 connectors
    { "reallyslowrouting.cpp:output#0", "4a4511880e9c3ea7" }, // 558 connectors
    { "slowrouting.cpp:final#0", "5a92949b54bc4508" }, // 140 connectors
    { "slowrouting.cpp:output#0", "5a92949b54bc4508" }, // 140 connectors
    { "tjunct.cpp:final#0", "9ccd00b88b32c99d" }, // 6 connectors
    { "tjunct.cpp:output#0", "9ccd00b88b32c99d" }, // 6 connectors
    { "treeRootCrash01.cpp:final#0", "b57f5e526b3608d6" }, // 5 connectors
    { "treeRootCrash01.cpp:output#0", "0061ce7ee7fa34f0" }, // 5 connectors
    { "treeRootCrash01.cpp:output#1", "93621aef734fd230" }, // 5 connectors
    { "treeRootCrash01.cpp:output#2", "93621aef734fd230" }, // 5 connectors
    { "treeRootCrash01.cpp:output#3", "b57f5e526b3608d6" }, // 5 connectors
    { "treeRootCrash02.cpp:final#0", "c62e91649c9fd49e" }, // 11 connectors
    { "treeRootCrash02.cpp:output#0", "ee8482652abd9071" }, // 11 connectors
    { "treeRootCrash02.cpp:output#1", "c62e91649c9fd49e" }, // 11 connectors
    { "vertlineassertion.cpp:final#0", "dbd9f39345631547" }, // 173 connectors
    { "vertlineassertion.cpp:output#0", "dbd9f39345631547" }, // 173 connectors
};




static const size_t count = sizeof(entries) / sizeof(entries[0]);

} // namespace OldRouteBaseline

#endif
