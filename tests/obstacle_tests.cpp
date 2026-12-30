#include <cmath>
#include <cstdio>

#include "physics/Obstacles.h"

static int failures = 0;
#define CHECK(c) do { if (!(c)) { std::printf("FAIL line %d: %s\n", __LINE__, #c); ++failures; } } while (0)

static bool Near(double a, double b) { return std::fabs(a - b) <= 1e-9; }

int main()
{
    using sim::Vec3;
    const sim::GroundParams g;

    const std::vector<sim::Box> floorBox{ { Vec3{ -1.0, -1.0, 0.0 }, Vec3{ 1.0, 1.0, 1.0 } } };
    const std::vector<sim::Box> wall{ { Vec3{ 1.0, -1.0, 0.0 }, Vec3{ 2.0, 1.0, 2.0 } } };

    {   // far away: nothing
        sim::RigidBodyState s;
        s.p_W = Vec3{ 0.0, 0.0, 3.0 };
        const auto c = sim::ComputeObstacleContact(s, floorBox, g);
        CHECK(!c.hit);
        CHECK(Near(c.input.force_B.z, 0.0));
    }
    {   // feet 1 cm into a top face: 4 * 1000 * 0.01 = 40 N up
        sim::RigidBodyState s;
        s.p_W = Vec3{ 0.0, 0.0, 1.04 };
        const auto c = sim::ComputeObstacleContact(s, floorBox, g);
        CHECK(c.hit);
        CHECK(c.onTop);
        CHECK(Near(c.input.force_B.z, 40.0));
    }

    sim::RigidBodyState s;                       // +x points 1 cm inside the wall
    s.p_W = Vec3{ 0.85, 0.0, 1.0 };

    {   // still: pushed back along -x
        const auto c = sim::ComputeObstacleContact(s, wall, g);
        CHECK(c.hit);
        CHECK(!c.onTop);
        CHECK(Near(c.input.force_B.x, -40.0));
        CHECK(Near(c.input.force_B.z, 0.0));
        CHECK(c.input.torque_B.y > 0.0);
    }
    {   // moving into the wall: damper adds force
        s.v_W = Vec3{ 1.0, 0.0, 0.0 };
        CHECK(Near(sim::ComputeObstacleContact(s, wall, g).input.force_B.x, -140.0));
    }
    {   // moving out fast: no pulling
        s.v_W = Vec3{ -1.0, 0.0, 0.0 };
        CHECK(Near(sim::ComputeObstacleContact(s, wall, g).input.force_B.x, 0.0));
    }
    {   // sliding along the wall: friction capped at 0.8 * 40 = 32 N
        s.v_W = Vec3{ 0.0, 1.0, 0.0 };
        CHECK(Near(sim::ComputeObstacleContact(s, wall, g).input.force_B.y, -32.0));
    }

    if (failures == 0) std::printf("All ObstacleTests passed\n");
    return failures == 0 ? 0 : 1;
}