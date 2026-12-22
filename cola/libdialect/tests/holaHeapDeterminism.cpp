/*
 * Regression test for Aksem #105: libdialect's HOLA layout and
 * Graph::getChainsAndCycles() must not depend on heap layout.
 *
 * Run this executable once with ARENA=asc and once with ARENA=desc for each
 * case name (the CMake test driver holaHeapDeterminism.cmake compares the two
 * outputs).  With the arena active, global operator new returns memory either
 * from the low end (ascending addresses) or from the high end (descending
 * addresses) of a large preallocated block, so pointer-ordered containers see
 * reversed addresses.  The printed digest covers every node position and
 * dimension, keyed by the TGLF external node id rather than by pointer order.
 * Each case is a separate process, as in the original #105 reproducer, so
 * arena memory is never accumulated across multiple layouts.
 */

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <new>
#include <string>
#include <vector>

namespace arena
{
    const std::size_t kSize = std::size_t(2) * 1024 * 1024 * 1024;
    char *base = nullptr;
    std::size_t up = 0;
    std::size_t down = kSize;
    bool active = false;
    bool descending = false;

    void begin(bool desc)
    {
        if (!base)
        {
            base = static_cast<char *>(std::malloc(kSize));
        }
        if (!base)
        {
            std::fprintf(stderr, "could not allocate the test arena\n");
            std::exit(1);
        }
        up = 0;
        down = kSize;
        descending = desc;
        active = true;
    }

    void end(void)
    {
        active = false;
    }

    bool owns(void *p)
    {
        return base && (p >= base) && (p < base + kSize);
    }

    void *take(std::size_t n) noexcept
    {
        if (n == 0)
        {
            n = 1;
        }
        n = (n + 15u) & ~std::size_t(15u);
        if (n > down - up)
        {
            return nullptr;
        }
        if (descending)
        {
            down -= n;
            return base + down;
        }
        void *p = base + up;
        up += n;
        return p;
    }
}

void *operator new(std::size_t n)
{
    if (arena::active)
    {
        void *p = arena::take(n);
        if (!p)
        {
            throw std::bad_alloc();
        }
        return p;
    }
    void *p = std::malloc(n ? n : 1u);
    if (!p)
    {
        throw std::bad_alloc();
    }
    return p;
}

void *operator new[](std::size_t n)
{
    return ::operator new(n);
}

void operator delete(void *p) noexcept
{
    if (p && !arena::owns(p))
    {
        std::free(p);
    }
}

void operator delete[](void *p) noexcept
{
    ::operator delete(p);
}

void operator delete(void *p, std::size_t) noexcept
{
    ::operator delete(p);
}

void operator delete[](void *p, std::size_t) noexcept
{
    ::operator delete(p);
}

#include "libdialect/commontypes.h"
#include "libdialect/graphs.h"
#include "libdialect/hola.h"
#include "libdialect/io.h"
#include "libdialect/opts.h"

using namespace dialect;

namespace
{

struct Digest
{
    unsigned long long h;
    Digest(void) : h(14695981039346656037ULL) {}

    void byte(unsigned char b)
    {
        h ^= static_cast<unsigned long long>(b);
        h *= 1099511628211ULL;
    }

    void u64(unsigned long long v)
    {
        for (int i = 0; i < 8; ++i)
        {
            byte(static_cast<unsigned char>((v >> (8 * i)) & 0xffu));
        }
    }

    void dbl(double d)
    {
        unsigned long long bits = 0;
        static_assert(sizeof(bits) == sizeof(d), "expected 64-bit double");
        std::memcpy(&bits, &d, sizeof(bits));
        u64(bits);
    }

    void integer(long long v)
    {
        u64(static_cast<unsigned long long>(v));
    }

    void text(const std::string &s)
    {
        for (size_t i = 0; i < s.size(); ++i)
        {
            byte(static_cast<unsigned char>(s[i]));
        }
    }
};

void fail(const std::string &message)
{
    std::fprintf(stderr, "FAIL: %s\n", message.c_str());
    std::exit(1);
}

std::string layoutDigest(const std::string &path)
{
    Graph_SP graph = buildGraphFromTglfFile(path);
    HolaOpts opts;
    doHOLA(*graph, opts);

    // The issue's reproducer prints the layout as TGLF (default coordinate
    // formatting), with Node/Face/Side/creation counters starting fresh in
    // each process.  Hash the external-id TGLF so node order, positions, sizes,
    // edges and separation constraints are all covered.
    const std::string tglf = graph->writeTglf(true);
    Digest d;
    d.integer(static_cast<long long>(graph->getNumNodes()));
    d.integer(static_cast<long long>(graph->getNumEdges()));
    d.text(tglf);
    char buffer[64];
    std::snprintf(buffer, sizeof(buffer), "%016llx", d.h);
    return std::string(buffer);
}

std::string chainsDigest(const std::string &path)
{
    Graph_SP graph = buildGraphFromTglfFile(path);
    std::vector<std::deque<Node_SP> > chains;
    std::vector<std::deque<Node_SP> > cycles;
    graph->getChainsAndCycles(chains, cycles);

    Digest d;
    d.integer(static_cast<long long>(chains.size()));
    d.integer(static_cast<long long>(cycles.size()));
    for (const auto &chain : chains)
    {
        d.integer(static_cast<long long>(chain.size()));
        for (const Node_SP &node : chain)
        {
            d.integer(node->getExternalId());
        }
    }
    for (const auto &cycle : cycles)
    {
        d.integer(static_cast<long long>(cycle.size()));
        for (const Node_SP &node : cycle)
        {
            d.integer(node->getExternalId());
        }
    }
    char buffer[64];
    std::snprintf(buffer, sizeof(buffer), "%016llx", d.h);
    return std::string(buffer);
}

} // namespace

int main(int argc, char **argv)
{
    const char *arenaMode = std::getenv("ARENA");
    const bool descending = arenaMode && (std::strcmp(arenaMode, "desc") == 0);
    const char *which = (argc > 1) ? argv[1] : "v20e20";
    arena::begin(descending);

    try
    {
        std::string digest;
        if (std::strcmp(which, "chains") == 0)
        {
            digest = chainsDigest("graphs/special/chains_and_cycles.tglf");
        }
        else
        {
            const std::string path = std::string("graphs/random/") +
                    std::string(which) + ".tglf";
            digest = layoutDigest(path);
        }
        arena::end();
        std::printf("HEAP_DETERMINISM %s %s\n", which, digest.c_str());
        return 0;
    }
    catch (const std::exception &e)
    {
        std::string message = e.what();
        arena::end();
        fail(message);
    }
    return 1;
}
