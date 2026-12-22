// Routes the scene in scenes/reallyslowrouting.cpp, which the benchmarks also route.
#include "libavoid/libavoid.h"
#include "oldroutechecks.h"
#include "scenes/scenes.h"
using namespace Avoid;
int main(void) {
    Router *router = AvoidScenes::reallySlowRouting();
    router->processTransaction();
    OldRouteChecks::check(router, __FILE__, "output");
    router->outputDiagram(IMAGE_OUTPUT_PATH "output/reallyslowrouting");
    OldRouteChecks::check(router, __FILE__, "final");
    delete router;
    return 0;
}
