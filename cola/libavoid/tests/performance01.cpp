// Routes the scene in scenes/performance01.cpp, which the benchmarks also route.
#include "libavoid/libavoid.h"
#include "oldroutechecks.h"
#include "scenes/scenes.h"
using namespace Avoid;
int main(void) {
    Router *router = AvoidScenes::performance01();
    router->processTransaction();
    OldRouteChecks::check(router, __FILE__, "output");
    router->outputDiagram(IMAGE_OUTPUT_PATH "output/performance01");
    OldRouteChecks::check(router, __FILE__, "final");
    delete router;
    return 0;
}
