#pragma once
#include <cmath>
#include <cstddef>
#include <deque>
#include <random>

namespace sensors {

    constexpr double kG = 9.81;            // m/s^2
    constexpr double kMagNorth = 0.4;      // made-up field, world +X
    constexpr double kMagDown = 0.3;       // made-up field, world -Z

    struct Triple { double x = 0, y = 0, z = 0; };

    // What is really happening. The sensors only read this.
    struct Truth {
        double roll = 0, pitch = 0, yaw = 0;  // rad, ZYX
        Triple omega_B;                       // rad/s
        Triple a_W;                           // m/s^2
        Triple p_W;                           // m
    };

    inline Triple BodyToWorld(const Triple& v, double roll, double pitch, double yaw) {
        const double cr = std::cos(roll), sr = std::sin(roll);
        const double cp = std::cos(pitch), sp = std::sin(pitch);
        const double cy = std::cos(yaw), sy = std::sin(yaw);
        const Triple a{ v.x, cr * v.y - sr * v.z, sr * v.y + cr * v.z };
        const Triple b{ cp * a.x + sp * a.z, a.y, -sp * a.x + cp * a.z };
        return { cy * b.x - sy * b.y, sy * b.x + cy * b.y, b.z };
    }

    inline Triple WorldToBody(const Triple& v, double roll, double pitch, double yaw) {
        const double cr = std::cos(roll), sr = std::sin(roll);
        const double cp = std::cos(pitch), sp = std::sin(pitch);
        const double cy = std::cos(yaw), sy = std::sin(yaw);
        const Triple a{ cy * v.x + sy * v.y, -sy * v.x + cy * v.y, v.z };
        const Triple b{ cp * a.x - sp * a.z, a.y, sp * a.x + cp * a.z };
        return { b.x, cr * b.y + sr * b.z, -sr * b.y + cr * b.z };
    }

    // One number: delay, then add bias and Gaussian noise.
    class ScalarSensor {
    public:
        ScalarSensor(double bias, double sigma, int delaySteps, int periodSteps, unsigned seed)
            : bias_(bias), sigma_(sigma), delay_(delaySteps), period_(periodSteps), rng_(seed) {}

        // Call once every simulation step.
        double Sample(double truth) {
            history_.push_back(truth);
            if (history_.size() > static_cast<std::size_t>(delay_) + 1) history_.pop_front();
            if (count_ % period_ == 0) {
                const double noise = sigma_ > 0 ? sigma_ * unit_(rng_) : 0.0;
                last_ = history_.front() + bias_ + noise;
            }
            ++count_;
            return last_;
        }

    private:
        double bias_, sigma_;
        int delay_, period_;
        std::mt19937 rng_;
        std::normal_distribution<double> unit_{ 0.0, 1.0 };
        std::deque<double> history_;
        long long count_ = 0;
        double last_ = 0;
    };

    struct Readings {
        Triple gyro;    // rad/s, body
        Triple accel;   // m/s^2, body (specific force)
        Triple mag;     // body
        double baro = 0;  // height, m
        Triple gps;     // position, m, world
    };

    // Steps are 0.002 s: period 10 = 50 Hz, period 50 = 10 Hz.
    class SensorSuite {
    public:
        explicit SensorSuite(unsigned seed = 1)
            : gx_(0.010, 0.005, 2, 1, seed + 1), gy_(-0.008, 0.005, 2, 1, seed + 2),
            gz_(0.005, 0.005, 2, 1, seed + 3), ax_(0.05, 0.10, 2, 1, seed + 4),
            ay_(-0.05, 0.10, 2, 1, seed + 5), az_(0.05, 0.10, 2, 1, seed + 6),
            mx_(0.0, 0.005, 5, 10, seed + 7), my_(0.0, 0.005, 5, 10, seed + 8),
            mz_(0.0, 0.005, 5, 10, seed + 9), baro_(0.3, 0.10, 10, 10, seed + 10),
            px_(0.0, 0.30, 50, 50, seed + 11), py_(0.0, 0.30, 50, 50, seed + 12),
            pz_(0.0, 0.60, 50, 50, seed + 13) {}

        Readings Sample(const Truth& t) {
            // Accelerometer measures acceleration minus gravity: a - (0,0,-g).
            const Triple f = WorldToBody({ t.a_W.x, t.a_W.y, t.a_W.z + kG }, t.roll, t.pitch, t.yaw);
            const Triple m = WorldToBody({ kMagNorth, 0, -kMagDown }, t.roll, t.pitch, t.yaw);
            Readings r;
            r.gyro = { gx_.Sample(t.omega_B.x), gy_.Sample(t.omega_B.y), gz_.Sample(t.omega_B.z) };
            r.accel = { ax_.Sample(f.x), ay_.Sample(f.y), az_.Sample(f.z) };
            r.mag = { mx_.Sample(m.x), my_.Sample(m.y), mz_.Sample(m.z) };
            r.baro = baro_.Sample(t.p_W.z);
            r.gps = { px_.Sample(t.p_W.x), py_.Sample(t.p_W.y), pz_.Sample(t.p_W.z) };
            return r;
        }

    private:
        ScalarSensor gx_, gy_, gz_, ax_, ay_, az_, mx_, my_, mz_, baro_, px_, py_, pz_;
    };

}  // namespace sensors