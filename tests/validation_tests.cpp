#include <cmath>
#include <cstdio>

#include "drone/QuadMotors.h"
#include "physics/Integrator.h"
#include "physics/RigidBody.h"

static int failures = 0;
#define CHECK(c) do { if (!(c)) { std::printf("FAIL line %d: %s\n", __LINE__, #c); ++failures; } } while (0)

static bool Near(double a, double b, double tol = 1e-6) { return std::fabs(a - b) <= tol; }

int main()
{
    sim::RigidBodyParams params;
    params.mass = 1.2;
    params.inertia_B = sim::Vec3{ 0.012, 0.012, 0.022 };
    const double dt = 0.002;
    const int oneSecond = 500;

    auto run = [&](sim::RigidBodyState s, const sim::BodyInput& input)
        {
            for (int i = 0; i < oneSecond; ++i)
                s = sim::Step(s, params, input, dt, sim::IntegratorType::RK4);
            return s;
        };

    sim::RigidBodyState start;
    start.p_W = sim::Vec3{ 0.0, 0.0, 10.0 };

    {   // free fall
        const auto s = run(start, sim::BodyInput{});
        CHECK(Near(s.p_W.z, 10.0 - 4.905));
        CHECK(Near(s.v_W.z, -9.81));
    }
    {   // hover: four equal motors carry the weight, with no torque
        const sim::QuadMotorParams motor;
        const double w = std::sqrt(1.2 * 9.81 / 4.0 / motor.k_T);
        CHECK(Near(w, 542.49, 0.01));

        const auto input = sim::ComputeMotorInput({ w, w, w, w }, motor);
        CHECK(Near(input.force_B.z, 11.772));
        CHECK(Near(input.torque_B.x, 0.0));
        CHECK(Near(input.torque_B.y, 0.0));
        CHECK(Near(input.torque_B.z, 0.0));

        const auto s = run(start, input);
        CHECK(Near(s.p_W.z, 10.0));
        CHECK(Near(s.v_W.z, 0.0));
    }
    {   // constant yaw torque (weight left on, it does not affect rotation)
        sim::BodyInput input;
        input.torque_B = sim::Vec3{ 0.0, 0.0, 0.022 };
        const auto s = run(start, input);
        CHECK(Near(s.omega_B.z, 1.0));
        CHECK(Near(s.q_WB.w, std::cos(0.25)));
        CHECK(Near(s.q_WB.z, std::sin(0.25)));   // +yaw = counter-clockwise
    }

    if (failures == 0) std::printf("All ValidationTests passed\n");
    return failures == 0 ? 0 : 1;
}