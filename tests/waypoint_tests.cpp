#include <cstdio>

#include "drone/WaypointMission.h"

static int failures = 0;
#define CHECK(c) do { if (!(c)) { std::printf("FAIL line %d: %s\n", __LINE__, #c); ++failures; } } while (0)

int main()
{
    using sim::Vec3;
    const Vec3 a{ 1.0, 0.0, 1.0 };
    const Vec3 b{ 2.0, 0.0, 1.0 };
    const double dt = 0.25;               // exact in binary

    sim::WaypointMission m({ a, b });

    for (int i = 0; i < 10; ++i) m.Update(a, dt);
    CHECK(!m.Active());
    CHECK(m.Index() == 0);                // not started: nothing happens

    m.Start();
    for (int i = 0; i < 10; ++i) m.Update({ 0.0, 0.0, 1.0 }, dt);
    CHECK(m.Index() == 0);                // too far

    for (int i = 0; i < 10; ++i) m.Update({ 1.0, 0.0, 2.0 }, dt);
    CHECK(m.Index() == 0);                // right x, y but wrong height

    for (int i = 0; i < 3; ++i) m.Update(a, dt);
    m.Update({ 0.0, 0.0, 1.0 }, dt);      // leaving resets the timer
    for (int i = 0; i < 3; ++i) m.Update(a, dt);
    CHECK(m.Index() == 0);
    m.Update(a, dt);                      // 4th step = 1 s
    CHECK(m.Index() == 1);
    CHECK(!m.Finished());

    for (int i = 0; i < 4; ++i) m.Update(b, dt);
    CHECK(m.Finished());
    CHECK(m.Active());                    // still holding the last point
    CHECK(m.Target().x == 2.0);

    m.Start();
    CHECK(m.Index() == 0);
    CHECK(!m.Finished());

    if (failures == 0) std::printf("All WaypointTests passed\n");
    return failures == 0 ? 0 : 1;
}