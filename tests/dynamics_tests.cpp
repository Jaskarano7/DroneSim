// Tests for the rigid-body dynamics and integrators (Milestone 3, Code B).
// Expected values come from closed-form formulas or conserved quantities, never from the code under test.

#include <cmath>
#include <cstdio>

#include "math/Mat3.h"
#include "math/Quat.h"
#include "math/Vec3.h"
#include "physics/Integrator.h"
#include "physics/RigidBody.h"
#include "sim/FixedStepper.h"

using namespace sim;

static int g_failures = 0;

#define CHECK(cond)                                                              \
    do {                                                                         \
        if (!(cond)) {                                                           \
            std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond);          \
            ++g_failures;                                                        \
        }                                                                        \
    } while (0)

static constexpr double kPi = 3.14159265358979323846;
static double Deg(double d) { return d * kPi / 180.0; }

static bool Near(double a, double b, double eps = 1e-9) { return std::fabs(a - b) <= eps; }

static bool Near(const Vec3& a, const Vec3& b, double eps = 1e-9)
{
    return Near(a.x, b.x, eps) && Near(a.y, b.y, eps) && Near(a.z, b.z, eps);
}

static const Vec3 kX{ 1.0, 0.0, 0.0 };
static const Vec3 kY{ 0.0, 1.0, 0.0 };
static const Vec3 kZ{ 0.0, 0.0, 1.0 };

static RigidBodyState Simulate(RigidBodyState s,
    const RigidBodyParams& p,
    const BodyInput& in,
    double dt,
    int steps,
    IntegratorType type)
{
    for (int i = 0; i < steps; ++i)
        s = Step(s, p, in, dt, type);
    return s;
}

static const IntegratorType kAllTypes[3] = {
    IntegratorType::ExplicitEuler, IntegratorType::SemiImplicitEuler, IntegratorType::RK4 };

static double QuatLength(const Quat& q)
{
    return std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
}

// ------------------------------------------------------------------ rotation helpers

// Angular momentum in the WORLD frame: L_W = R_WB * (I * omega_B)
static Vec3 AngularMomentum_W(const RigidBodyState& s, const RigidBodyParams& p)
{
    return ToMat3(s.q_WB) * AngularMomentum_B(s, p);
}

// -------------------------------------------------------------------------- tests

// Free fall: exact answer p = p0 - 0.5*g*t^2 and v = -g*t.
// Explicit and semi-implicit Euler have known, predictable errors (the ones from the lesson).
static void TestFreeFallAgainstFormulas()
{
    RigidBodyParams p;
    BodyInput in;
    RigidBodyState s0;
    s0.p_W = Vec3{ 0.0, 0.0, 100.0 };

    const double dt = 0.01;
    const int n = 100;          // 1 second
    const double g = 9.81;

    const RigidBodyState rk = Simulate(s0, p, in, dt, n, IntegratorType::RK4);
    CHECK(Near(rk.p_W.z, 100.0 - 0.5 * g * 1.0, 1e-9));   // 95.095, exact
    CHECK(Near(rk.v_W.z, -g, 1e-9));

    // Explicit Euler: p_n = p0 - g*dt^2 * n(n-1)/2  -> 95.14405 (too HIGH by 0.049)
    const RigidBodyState ex = Simulate(s0, p, in, dt, n, IntegratorType::ExplicitEuler);
    CHECK(Near(ex.p_W.z, 100.0 - g * dt * dt * n * (n - 1) / 2.0, 1e-9));
    CHECK(Near(ex.v_W.z, -g, 1e-9));

    // Semi-implicit Euler: p_n = p0 - g*dt^2 * n(n+1)/2  -> 95.04595 (too LOW by 0.049)
    const RigidBodyState si = Simulate(s0, p, in, dt, n, IntegratorType::SemiImplicitEuler);
    CHECK(Near(si.p_W.z, 100.0 - g * dt * dt * n * (n + 1) / 2.0, 1e-9));
    CHECK(Near(si.v_W.z, -g, 1e-9));
}

// Hover: level, T = m*g -> nothing moves.
static void TestHover()
{
    RigidBodyParams p;
    p.mass = 1.5;
    BodyInput in;
    in.force_B = Vec3{ 0.0, 0.0, p.mass * 9.81 };

    RigidBodyState s0;
    s0.p_W = Vec3{ 1.0, 2.0, 5.0 };

    for (IntegratorType type : kAllTypes)
    {
        const RigidBodyState s = Simulate(s0, p, in, 0.001, 1000, type);
        CHECK(Near(s.p_W, Vec3{ 1.0, 2.0, 5.0 }, 1e-9));
        CHECK(Near(s.v_W, Vec3{ 0.0, 0.0, 0.0 }, 1e-9));
    }
}

// Tilted thrust: with omega = 0 and no torque the orientation stays fixed, so a is constant
// and p = 0.5 * a * t^2 exactly (Code A's acceleration drives the motion).
static void TestTiltedThrustTrajectory()
{
    RigidBodyParams p;
    p.mass = 1.5;
    BodyInput in;
    in.force_B = Vec3{ 0.0, 0.0, 18.0 };

    RigidBodyState s0;
    s0.q_WB = QuatFromAxisAngle(kY, Deg(10.0));

    const Vec3 a = LinearAcceleration_W(s0, p, in);
    const RigidBodyState s = Simulate(s0, p, in, 0.01, 100, IntegratorType::RK4);

    CHECK(Near(s.p_W, a * 0.5, 1e-9));     // t = 1 s
    CHECK(Near(s.v_W, a, 1e-9));
    CHECK(Near(Length(s.omega_B), 0.0, 1e-12));
}

// Constant yaw torque from rest: alpha_z = tau_z / Izz, omega_z = alpha*t, angle = 0.5*alpha*t^2.
static void TestConstantTorqueYaw()
{
    RigidBodyParams p;
    p.inertia_B = Vec3{ 0.02, 0.02, 0.04 };
    BodyInput in;
    in.torque_B = Vec3{ 0.0, 0.0, 0.04 };     // alpha_z = 1 rad/s^2

    const double dt = 0.01;
    const int n = 200;                       // 2 seconds
    // After 2 s: omega_z = 2 rad/s, yaw angle = 0.5 * 1 * 2^2 = 2 rad.
    const Vec3 expectedNose{ std::cos(2.0), std::sin(2.0), 0.0 };   // body +X axis seen in the world

    const RigidBodyState rk = Simulate(RigidBodyState{}, p, in, dt, n, IntegratorType::RK4);
    CHECK(Near(rk.omega_B, Vec3{ 0.0, 0.0, 2.0 }, 1e-9));
    CHECK(Near(ToMat3(rk.q_WB) * kX, expectedNose, 1e-6));

    // Euler variants lag or lead slightly in ANGLE (about 0.5*alpha*t*dt = 0.01 rad) but get omega exactly right.
    const RigidBodyState ex = Simulate(RigidBodyState{}, p, in, dt, n, IntegratorType::ExplicitEuler);
    CHECK(Near(ex.omega_B, Vec3{ 0.0, 0.0, 2.0 }, 1e-9));
    CHECK(Near(ToMat3(ex.q_WB) * kX, expectedNose, 0.02));

    const RigidBodyState si = Simulate(RigidBodyState{}, p, in, dt, n, IntegratorType::SemiImplicitEuler);
    CHECK(Near(si.omega_B, Vec3{ 0.0, 0.0, 2.0 }, 1e-9));
    CHECK(Near(ToMat3(si.q_WB) * kX, expectedNose, 0.02));
}

// Constant spin about one principal axis with no torque: omega stays constant (gyro term is zero),
// and the orientation turns by exactly omega * t.
static void TestConstantSpinSingleAxis()
{
    RigidBodyParams p;
    p.inertia_B = Vec3{ 0.02, 0.03, 0.05 };
    BodyInput in;

    RigidBodyState s0;
    s0.omega_B = Vec3{ 0.0, 0.0, 2.0 };

    const RigidBodyState s = Simulate(s0, p, in, 0.01, 100, IntegratorType::RK4);   // 1 s -> 2 rad
    CHECK(Near(s.omega_B, Vec3{ 0.0, 0.0, 2.0 }, 1e-12));
    CHECK(Near(ToMat3(s.q_WB) * kX, Vec3{ std::cos(2.0), std::sin(2.0), 0.0 }, 1e-6));
}

// Torque-free tumble with three different inertias: angular momentum (as a world vector) and kinetic energy
// are conserved, even though omega itself keeps changing.
static void TestTorqueFreeConservation()
{
    RigidBodyParams p;
    p.inertia_B = Vec3{ 0.02, 0.03, 0.05 };
    p.gravity_W = Vec3{ 0.0, 0.0, 0.0 };
    BodyInput in;

    RigidBodyState s0;
    s0.omega_B = Vec3{ 3.0, 0.5, 2.0 };

    const Vec3 L_W0 = AngularMomentum_W(s0, p);
    const double E0 = RotationalKineticEnergy(s0, p);
    const double Lmag0 = Length(AngularMomentum_B(s0, p));

    const RigidBodyState s = Simulate(s0, p, in, 0.002, 2500, IntegratorType::RK4);   // 5 s

    // omega really did change (the gyroscopic term did something)...
    CHECK(Length(s.omega_B - s0.omega_B) > 0.1);
    // ...but the physics invariants did not.
    CHECK(Near(Length(AngularMomentum_B(s, p)), Lmag0, 1e-7 * Lmag0));
    CHECK(Near(RotationalKineticEnergy(s, p), E0, 1e-7 * E0));
    CHECK(Near(AngularMomentum_W(s, p), L_W0, 1e-6));
}

// Energy drift of each integrator on the same torque-free tumble (dt = 0.01 s, 10 s).
static void TestEnergyDrift()
{
    RigidBodyParams p;
    p.inertia_B = Vec3{ 0.02, 0.03, 0.05 };
    p.gravity_W = Vec3{ 0.0, 0.0, 0.0 };
    BodyInput in;

    RigidBodyState s0;
    s0.omega_B = Vec3{ 3.0, 0.5, 2.0 };
    const double E0 = RotationalKineticEnergy(s0, p);

    double drift[3];
    const char* names[3] = { "explicit Euler", "semi-implicit Euler", "RK4" };
    for (int i = 0; i < 3; ++i)
    {
        const RigidBodyState s = Simulate(s0, p, in, 0.01, 1000, kAllTypes[i]);
        drift[i] = std::fabs(RotationalKineticEnergy(s, p) - E0) / E0;
        std::printf("  relative energy drift, %-20s %.3e\n", names[i], drift[i]);
    }

    CHECK(drift[0] > 0.01);      // explicit Euler gains a lot of energy
    CHECK(drift[1] > 0.01);      // here semi-implicit behaves like explicit for omega (omega_dot depends only on omega)
    CHECK(drift[2] < 1e-6);      // RK4 stays essentially constant
}

// The quaternion stays a unit quaternion.
//  - All integrators: a short, gentle run (1 s at dt = 0.001), where even Euler stays stable.
//  - RK4: a long, harsh run (50 s at dt = 0.005) with a constant torque pushing the spin higher.
// (Prints the numbers so a failure shows WHY.)
static void TestQuaternionStaysNormalised()
{
    RigidBodyParams p;
    p.inertia_B = Vec3{ 0.02, 0.03, 0.05 };
    BodyInput in;
    in.force_B = Vec3{ 0.0, 0.0, 12.0 };
    in.torque_B = Vec3{ 0.01, -0.02, 0.005 };

    RigidBodyState s0;
    s0.omega_B = Vec3{ 1.0, 2.0, 3.0 };

    const char* names[3] = { "explicit Euler", "semi-implicit Euler", "RK4" };

    std::printf("Quaternion length after 1000 steps of 0.001 s (all integrators):\n");
    for (int i = 0; i < 3; ++i)
    {
        const RigidBodyState s = Simulate(s0, p, in, 0.001, 1000, kAllTypes[i]);
        const double len = QuatLength(s.q_WB);
        std::printf("  %-20s length = %.17g   |omega| = %.6g\n", names[i], len, Length(s.omega_B));

        CHECK(std::isfinite(len));
        CHECK(std::isfinite(Length(s.omega_B)));
        CHECK(Near(len, 1.0, 1e-12));
    }

    const RigidBodyState longRun = Simulate(s0, p, in, 0.005, 10000, IntegratorType::RK4);
    const double longLen = QuatLength(longRun.q_WB);
    std::printf("RK4 after 10000 steps of 0.005 s: length = %.17g   |omega| = %.6g\n",
        longLen, Length(longRun.omega_B));
    CHECK(std::isfinite(longLen));
    CHECK(Near(longLen, 1.0, 1e-12));
}

// The accumulator: exact bookkeeping with binary-exact numbers, and frame-rate independence.
static void TestFixedStepper()
{
    // dt = 0.5, frames of 0.75 s (all exactly representable in binary).
    FixedStepper fs;
    fs.dt = 0.5;
    fs.maxFrameTime = 1.0;

    int calls = 0;
    auto count = [&](double h) { CHECK(h == 0.5); ++calls; };

    CHECK(fs.Advance(0.75, count) == 1);   // 0.75 -> one step, 0.25 left in the bank
    CHECK(fs.accumulator == 0.25);
    CHECK(fs.Alpha() == 0.5);

    CHECK(fs.Advance(0.75, count) == 2);   // 0.25 + 0.75 = 1.0 -> two steps, bank empty
    CHECK(fs.accumulator == 0.0);
    CHECK(calls == 3);

    CHECK(fs.Advance(0.25, count) == 0);   // too short for a step: nothing happens, time is banked
    CHECK(fs.accumulator == 0.25);

    // A huge frame (a debugger pause) is capped at maxFrameTime = 1.0 -> 2 steps, not 20.
    fs.accumulator = 0.0;
    CHECK(fs.Advance(10.0, count) == 2);

    // Negative frame time does nothing.
    CHECK(fs.Advance(-1.0, count) == 0);

    // Frame-rate independence: 10 s of real time at 60 fps and at 144 fps gives the same
    // number of physics steps (within one step) and therefore the same simulated time.
    const double rates[2] = { 60.0, 144.0 };
    for (double fps : rates)
    {
        FixedStepper s;
        s.dt = 0.002;
        int total = 0;
        const int frames = static_cast<int>(10.0 * fps);
        for (int i = 0; i < frames; ++i)
            total += s.Advance(1.0 / fps, [](double) {});
        CHECK(std::fabs(total * s.dt - 10.0) <= s.dt + 1e-9);
        CHECK(s.accumulator >= 0.0 && s.accumulator < s.dt);
    }
}

int main()
{
    TestFreeFallAgainstFormulas();
    TestHover();
    TestTiltedThrustTrajectory();
    TestConstantTorqueYaw();
    TestConstantSpinSingleAxis();
    TestTorqueFreeConservation();
    std::printf("Energy drift (torque-free tumble):\n");
    TestEnergyDrift();
    TestQuaternionStaysNormalised();
    TestFixedStepper();

    if (g_failures == 0)
    {
        std::printf("All dynamics tests passed\n");
        return 0;
    }
    std::printf("%d check(s) failed\n", g_failures);
    return 1;
}