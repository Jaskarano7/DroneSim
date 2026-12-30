#include <cmath>
#include <cstdio>

#include "physics/Ground.h"
#include "physics/Integrator.h"

static int failures = 0;
#define CHECK(c) do { if (!(c)) { std::printf("FAIL line %d: %s\n", __LINE__, #c); ++failures; } } while (0)

static bool Near(double a, double b, double tol = 1e-9) { return std::fabs(a - b) <= tol; }

int main()
{
    const sim::GroundParams g;
    const double mass = 1.2;
    const double weight = mass * 9.81;
    const double restZ = sim::RestHeight(g, mass);
    const double pi = std::acos(-1.0);

    sim::RigidBodyState rest;
    rest.p_W = sim::Vec3{ 0.0, 0.0, restZ };

    {   // in the air: nothing
        sim::RigidBodyState s = rest;
        s.p_W.z = 1.0;
        const auto c = sim::ComputeGroundContact(s, g);
        CHECK(!c.touching);
        CHECK(Near(c.input.force_B.z, 0.0));
    }
    {   // resting level: ground force equals weight, no torque
        const auto c = sim::ComputeGroundContact(rest, g);
        CHECK(c.touching);
        CHECK(Near(c.input.force_B.x, 0.0));
        CHECK(Near(c.input.force_B.y, 0.0));
        CHECK(Near(c.input.force_B.z, weight));
        CHECK(Near(c.input.torque_B.x, 0.0));
        CHECK(Near(c.input.torque_B.y, 0.0));
    }
    {   // moving up fast while still slightly inside: no pulling
        sim::RigidBodyState s = rest;
        s.p_W.z = g.footDepth - 0.001;
        s.v_W.z = 1.0;
        CHECK(Near(sim::ComputeGroundContact(s, g).input.force_B.z, 0.0));
    }
    {   // moving down: damper adds 4 * 25 * 1 = 100 N
        sim::RigidBodyState s = rest;
        s.v_W.z = -1.0;
        CHECK(Near(sim::ComputeGroundContact(s, g).input.force_B.z, weight + 100.0));
    }
    {   // slow slide: viscous friction
        sim::RigidBodyState s = rest;
        s.v_W.x = 0.01;
        CHECK(Near(sim::ComputeGroundContact(s, g).input.force_B.x, -1.2));
    }
    {   // fast slide: capped at mu * N, and braking pitches the nose down (+y torque)
        sim::RigidBodyState s = rest;
        s.v_W.x = 2.0;
        const auto c = sim::ComputeGroundContact(s, g);
        CHECK(Near(c.input.force_B.x, -0.8 * weight));
        CHECK(Near(c.input.torque_B.y, 0.8 * weight * g.footDepth));
    }
    {   // yaw +90 deg: sliding toward world +X, friction is along body +Y
        sim::RigidBodyState s = rest;
        s.q_WB.w = std::cos(pi / 4);
        s.q_WB.z = std::sin(pi / 4);
        s.v_W.x = 0.01;
        const auto c = sim::ComputeGroundContact(s, g);
        CHECK(Near(c.input.force_B.y, 1.2));
        CHECK(Near(c.input.force_B.x, 0.0));
    }
    {   // right side down: only right feet touch, torque rolls it back
        sim::RigidBodyState s;
        s.p_W = sim::Vec3{ 0.0, 0.0, 0.06 };
        s.q_WB.w = std::cos(0.1);
        s.q_WB.x = std::sin(0.1);
        const auto c = sim::ComputeGroundContact(s, g);
        CHECK(c.touching);
        CHECK(c.input.torque_B.x < 0.0);
    }
    {   // upside down: top points hold it; ground "up" is body -Z
        sim::RigidBodyState s;
        s.p_W = sim::Vec3{ 0.0, 0.0, 0.02 };
        s.q_WB.w = 0.0;
        s.q_WB.x = 1.0;
        CHECK(Near(sim::ComputeGroundContact(s, g).input.force_B.z, -40.0));
    }
    {   // drop it, tilted: it settles level at the rest height
        sim::RigidBodyParams params;
        params.mass = mass;
        params.inertia_B = sim::Vec3{ 0.012, 0.012, 0.022 };

        sim::RigidBodyState s;
        s.p_W = sim::Vec3{ 0.0, 0.0, 0.3 };
        s.q_WB.w = std::cos(0.1);
        s.q_WB.x = std::sin(0.1);

        for (int i = 0; i < 2000; ++i)   // 4 s
        {
            const auto c = sim::ComputeGroundContact(s, g);
            s = sim::Step(s, params, c.input, 0.002, sim::IntegratorType::RK4);
        }
        CHECK(Near(s.p_W.z, restZ, 0.001));
        CHECK(Near(s.v_W.z, 0.0, 0.01));
        CHECK(Near(s.q_WB.x, 0.0, 0.005));
        CHECK(Near(s.q_WB.y, 0.0, 0.005));
    }

    if (failures == 0) std::printf("All GroundTests passed\n");
    return failures == 0 ? 0 : 1;
}