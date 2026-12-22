/*

 * vim: ts=4 sw=4 et tw=0 wm=0
 *
 * Route checks for the old-style libavoid test programs.  Those programs are
 * plain C++ programs whose exit status is the only thing ctest looks at, so
 * without a check they would pass even if the routes changed completely
 * (Aksem #79).
 *
 * Instrumented tests call OldRouteChecks::check(router, __FILE__, phase)
 * after every routed scene (before each outputDiagram*() call and before the
 * router is deleted).  check() verifies that every connector has a finite
 * display route of at least two points and that any raw route points present
 * are finite.  It then compares a platform-neutral fingerprint of the route
 * structures with oldroutesbaseline.h.  A route
 * change, a lost connector or a missing connector makes the test exit nonzero
 * and prints the comparison, so ctest notices it in Debug and Release builds
 * alike.  The hasValidRoute() flags are part of the fingerprint because some
 * existing scenes contain a connector whose endpoint is currently unroutable
 * (for example the fallback path in performance01/reallyslowrouting); their
 * current state must still not change silently.
 *
 * The fingerprint is the FNV-1a hash of per-connector structural keys ordered
 * by connector id.  For ordinary connectors a key records the connector's
 * validity, its endpoint attachment types/identities, its start/end anchor
 * coordinates rounded to 0.001, the raw route's point count, ordered
 * (id, vn) vertex identities and segment orientation sequence, and the
 * simplified display route's point count, (id, vn) sequence and segment
 * orientation sequence.  Absolute coordinates of free orthogonal segments
 * after nudging are deliberately not fingerprinted: orthogonal nudging can
 * legally place a free segment at slightly different channel positions on
 * different platforms, while its topology, anchors and segment orientations
 * stay the same.
 *
 * Connectors with a junction endpoint are a special case: hyperedge
 * rerouting and junction placement can legally produce different junction
 * positions and hyperedge tree topology on different platforms (for example
 * hyperedge02 has a different junction channel and tree segment count under
 * macOS than under Windows/Linux).  For such connectors the key records the
 * connector validity and endpoint attachment graph (shape pins, free points
 * and junction ids) instead of the variable route geometry; geometry is still
 * validated below (finite route, at least two points, orthogonal segments for
 * non-fixed orthogonal connectors).  This keeps one platform-neutral baseline
 * without platform-specific hashes.
 *
 * To regenerate oldroutesbaseline.h after an intentional routing change, run
 * the instrumented tests with AVOID_UPDATE_ROUTE_BASELINES=1 and replace the
 * table with their ROUTE_CHECK lines (see oldroutesbaseline.h).
 * Set AVOID_PRINT_ROUTE_KEYS=1 to print the structural keys used for the hash.
 */
#ifndef ADAPTAGRAMS_LIBAVOID_TESTS_OLDROUTECHECKS_H
#define ADAPTAGRAMS_LIBAVOID_TESTS_OLDROUTECHECKS_H

#include "libavoid/libavoid.h"
#include "routefingerprint.h"
#include "oldroutesbaseline.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <string>
#include <vector>

namespace OldRouteChecks
{

inline std::string baseName(const char *path)
{
    const std::string file(path ? path : "");
    const std::string::size_type slash = file.find_last_of("/\\");
    return (slash == std::string::npos) ? file : file.substr(slash + 1);
}

inline std::string hexHash(const std::string &text)
{
    std::uint64_t hash = 1469598103934665603ULL;
    for (size_t i = 0; i < text.size(); ++i)
    {
        hash ^= static_cast<unsigned char>(text[i]);
        hash *= 1099511628211ULL;
    }
    char buffer[32];
    std::snprintf(buffer, sizeof(buffer), "%016llx",
            static_cast<unsigned long long>(hash));
    return std::string(buffer);
}

inline const char *lookupExpected(const std::string &key)
{
    for (size_t i = 0; i < OldRouteBaseline::count; ++i)
    {
        if (key == OldRouteBaseline::entries[i].key)
        {
            return OldRouteBaseline::entries[i].hash;
        }
    }
    return nullptr;
}

// Sorted connector routes for a router.  Router::connRefs is public; route
// keys are ordered by ConnRef::id() so allocation order cannot affect them.
inline std::vector<Avoid::ConnRef *> sortedConnectors(
        const Avoid::Router *router)
{
    std::vector<Avoid::ConnRef *> conns;
    for (Avoid::ConnRefList::const_iterator it = router->connRefs.begin();
            it != router->connRefs.end(); ++it)
    {
        conns.push_back(*it);
    }
    return RouteFingerprint::sortedById(conns);
}

inline std::string roundedCoord(double value)
{
    char buffer[64];
    std::snprintf(buffer, sizeof(buffer), "%.3f", value);
    return std::string(buffer);
}

inline std::string pointIdentity(const Avoid::Point &point)
{
    char buffer[64];
    std::snprintf(buffer, sizeof(buffer), "%u:%u", point.id, point.vn);
    return std::string(buffer);
}

// Platform-neutral identity of a connector endpoint's attachment.
inline std::string endpointAttachmentKey(const Avoid::ConnEnd &end)
{
    char buffer[128];
    switch (end.type())
    {
        case Avoid::ConnEndPoint:
        {
            const Avoid::Point p = end.position();
            std::snprintf(buffer, sizeof(buffer), "P:%.3f,%.3f", p.x, p.y);
            return std::string(buffer);
        }
        case Avoid::ConnEndShapePin:
        {
            Avoid::ShapeRef *shape = end.shape();
            std::snprintf(buffer, sizeof(buffer), "S:%u:%u",
                    shape ? shape->id() : 0u, end.pinClassId());
            return std::string(buffer);
        }
        case Avoid::ConnEndJunction:
        {
            Avoid::JunctionRef *junction = end.junction();
            std::snprintf(buffer, sizeof(buffer), "J:%u",
                    junction ? junction->id() : 0u);
            return std::string(buffer);
        }
        case Avoid::ConnEndEmpty:
        default:
            return "E";
    }
}

inline bool hasJunctionEndpoint(const Avoid::ConnRef *conn)
{
    const std::pair<Avoid::ConnEnd, Avoid::ConnEnd> ends =
            conn->endpointConnEnds();
    return (ends.first.type() == Avoid::ConnEndJunction) ||
            (ends.second.type() == Avoid::ConnEndJunction);
}

// H horizontal, V vertical, D diagonal, Z zero-length.
inline char segmentOrientation(const Avoid::Point &from,
        const Avoid::Point &to)
{
    if ((from.x == to.x) && (from.y == to.y))
    {
        return 'Z';
    }
    if (from.y == to.y)
    {
        return 'H';
    }
    if (from.x == to.x)
    {
        return 'V';
    }
    return 'D';
}

template <typename Route>
inline std::string routeStructureKey(const Route &route)
{
    std::string key;
    char buffer[64];
    std::snprintf(buffer, sizeof(buffer), "%zu:", route.size());
    key += buffer;
    for (size_t i = 0; i < route.size(); ++i)
    {
        if (i)
        {
            key += ',';
        }
        key += pointIdentity(route.ps[i]);
    }
    key += '|';
    for (size_t i = 1; i < route.size(); ++i)
    {
        key += segmentOrientation(route.ps[i - 1], route.ps[i]);
    }
    return key;
}

template <typename Route>
inline bool validateRoutePoints(const Route &route, const char *kind,
        Avoid::ConnRef *conn, std::string &error, const bool requireTwo = true)
{
    if (requireTwo && (route.size() < 2))
    {
        char buffer[160];
        std::snprintf(buffer, sizeof(buffer),
                "connector id %u has a %s route with fewer than two points",
                conn->id(), kind);
        error = buffer;
        return false;
    }
    for (size_t j = 0; j < route.size(); ++j)
    {
        const Avoid::Point &p = route.ps[j];
        if (!std::isfinite(p.x) || !std::isfinite(p.y))
        {
            char buffer[192];
            std::snprintf(buffer, sizeof(buffer),
                    "connector id %u has a non-finite %s route point %zu",
                    conn->id(), kind, j);
            error = buffer;
            return false;
        }
    }
    return true;
}

inline bool validateConnectorRoutes(Avoid::ConnRef *conn,
        std::string &error)
{
    const Avoid::PolyLine &raw = conn->route();
    const Avoid::Polygon &display = conn->displayRoute();
    // The raw route can be empty or shorter than two points for connectors
    // whose final route was produced or adjusted through hyperedge/topology
    // handling; the display route is the final route contract.
    if (!validateRoutePoints(raw, "raw", conn, error, false))
    {
        return false;
    }
    if (!validateRoutePoints(display, "display", conn, error))
    {
        return false;
    }
    if ((conn->routingType() == Avoid::ConnType_Orthogonal) &&
            !conn->hasFixedRoute())
    {
        const Avoid::Polygon simplified = display.simplify();
        for (size_t i = 1; i < simplified.size(); ++i)
        {
            if (segmentOrientation(simplified.ps[i - 1],
                        simplified.ps[i]) == 'D')
            {
                char buffer[192];
                std::snprintf(buffer, sizeof(buffer),
                        "connector id %u has a diagonal display segment",
                        conn->id());
                error = buffer;
                return false;
            }
        }
    }
    return true;
}

inline bool validateRoutes(const std::vector<Avoid::ConnRef *> &conns,
        std::string &error)
{
    for (size_t i = 0; i < conns.size(); ++i)
    {
        if (!validateConnectorRoutes(conns[i], error))
        {
            return false;
        }
    }
    return true;
}

inline std::string connectorStructureKey(Avoid::ConnRef *conn)
{
    const Avoid::PolyLine &raw = conn->route();
    const Avoid::Polygon display = conn->displayRoute().simplify();

    std::string key;
    char buffer[96];
    std::snprintf(buffer, sizeof(buffer), "%u|valid=%d|",
            conn->id(), conn->hasValidRoute() ? 1 : 0);
    key += buffer;

    const std::pair<Avoid::ConnEnd, Avoid::ConnEnd> connEnds =
            conn->endpointConnEnds();
    key += "attach=";
    key += endpointAttachmentKey(connEnds.first);
    key += "->";
    key += endpointAttachmentKey(connEnds.second);
    key += '|';

    if (hasJunctionEndpoint(conn))
    {
        // Hyperedge/junction layout can legally vary across platforms;
        // freeze the attachment graph rather than the variable tree geometry.
        key += "junction=attachments";
        return key;
    }

    // Display endpoints are the final attachment anchors; unlike nudged
    // interior segments their coordinates are platform independent.
    key += "ends=";
    key += roundedCoord(display.ps.front().x);
    key += ',';
    key += roundedCoord(display.ps.front().y);
    key += "->";
    key += roundedCoord(display.ps.back().x);
    key += ',';
    key += roundedCoord(display.ps.back().y);
    key += '|';

    key += "raw=";
    key += routeStructureKey(raw);
    key += "|display=";
    key += routeStructureKey(display);
    return key;
}

inline std::string currentStructure(
        const std::vector<Avoid::ConnRef *> &conns)
{
    std::string key;
    for (size_t i = 0; i < conns.size(); ++i)
    {
        if (i)
        {
            key += '\n';
        }
        key += connectorStructureKey(conns[i]);
    }
    return key;
}

inline std::string currentRoutes(const std::vector<Avoid::ConnRef *> &conns)
{
    return RouteFingerprint::routesKey(conns);
}

inline void check(const Avoid::Router *router, const char *sourceFile,
        const char *phase)
{
    static std::map<std::string, int> counters;
    const std::string test = baseName(sourceFile);
    const std::string counterKey = std::string(phase) + ":" + test;
    const int index = counters[counterKey]++;
    char suffix[64];
    std::snprintf(suffix, sizeof(suffix), ":%s#%d", phase, index);
    const std::string key = test + suffix;

    const std::vector<Avoid::ConnRef *> conns = sortedConnectors(router);
    std::string error;
    if (!validateRoutes(conns, error))
    {
        std::fprintf(stderr, "ERROR: old-style test route check failed (%s %s): %s\n",
                test.c_str(), suffix, error.c_str());
        std::exit(1);
    }
    const std::string structure = currentStructure(conns);
    const std::string hash = hexHash(structure);
    if (std::getenv("AVOID_PRINT_ROUTE_KEYS") != nullptr)
    {
        std::printf("ROUTE_KEYS\t%s\t%s\t%zu\n%s\nEND_ROUTE_KEYS\n",
                key.c_str(), hash.c_str(), conns.size(), structure.c_str());
        std::fflush(stdout);
    }
    const bool update = (std::getenv("AVOID_UPDATE_ROUTE_BASELINES") != nullptr);
    if (update)
    {
        std::printf("ROUTE_CHECK\t%s\t%s\t%zu\n", key.c_str(),
                hash.c_str(), conns.size());
        std::fflush(stdout);
        return;
    }

    const char *expected = lookupExpected(key);
    if (expected == nullptr)
    {
        std::fprintf(stderr, "ERROR: old-style test route check has no baseline "
                "entry for %s (routes changed or instrumented check added; "
                "regenerate oldroutesbaseline.h)\n", key.c_str());
        std::exit(1);
    }
    if (std::string(expected) != hash)
    {
        const std::string routes = currentRoutes(conns);
        std::fprintf(stderr, "ERROR: old-style test route structure changed for %s\n",
                key.c_str());
        std::fprintf(stderr, "  expected: %s\n  actual:   %s (%zu connectors)\n",
                expected, hash.c_str(), conns.size());
        std::fprintf(stderr, "  current structure:\n%s\n", structure.c_str());
        std::fprintf(stderr, "  current routes:\n%s\n", routes.c_str());
        std::exit(1);
    }
}

} // namespace OldRouteChecks

#endif
