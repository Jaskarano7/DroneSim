#pragma once
#include <cmath>
#include "Sensors.h"

namespace sensors {

    inline double WrapPi(double a) { return std::atan2(std::sin(a), std::cos(a)); }

    inline double AccelRoll(const Triple& f) { return std::atan2(f.y, f.z); }
    inline double AccelPitch(const Triple& f) { return std::atan2(-f.x, std::hypot(f.y, f.z)); }

    // Remove roll and pitch from the magnetometer, then read the heading.
    inline double MagYaw(const Triple& m, double roll, double pitch) {
        const Triple h = BodyToWorld(m, roll, pitch, 0.0);
        return std::atan2(-h.y, h.x);
    }

    // Trust the gyro in the short term and the reference angle in the long term.
    inline double Complementary(double angle, double rate, double reference, double dt, double tau) {
        const double predicted = angle + rate * dt;
        const double alpha = tau / (tau + dt);
        return WrapPi(predicted + (1.0 - alpha) * WrapPi(reference - predicted));
    }

    // Position and velocity on one world axis.
    struct AxisEstimator {
        double pos = 0, vel = 0;
        void Update(double accel, double measuredPos, double dt) {
            const double error = measuredPos - pos;
            vel += (accel + 1.0 * error) * dt;
            pos += (vel + 2.0 * error) * dt;
        }
    };

    struct Estimate {
        double roll = 0, pitch = 0, yaw = 0;
        Triple omega_B, p_W, v_W;
    };

    class Estimator {
    public:
        // Start from a known pose. The sensor biases are kept.
        void Reset(const Triple& p_W = {}, double yaw = 0.0) {
            est_ = Estimate{};
            est_.yaw = yaw;
            est_.p_W = p_W;
            x_ = { p_W.x, 0 };
            y_ = { p_W.y, 0 };
            z_ = { p_W.z, 0 };
        }

        // The drone must be still: the true turn rate is zero,
        // so the average gyro reading is the bias.
        void CalibrateGyro(SensorSuite& suite, const Truth& still, int samples = 1000) {
            Triple sum;
            for (int i = 0; i < samples; ++i) {
                const Readings r = suite.Sample(still);
                sum.x += r.gyro.x;
                sum.y += r.gyro.y;
                sum.z += r.gyro.z;
            }
            gyroBias_ = { sum.x / samples, sum.y / samples, sum.z / samples };
        }

        // The drone must be still with a KNOWN tilt (level ground).
        // bias = average reading - what a perfect accelerometer would read.
        void CalibrateAccel(SensorSuite& suite, const Truth& still, int samples = 1000) {
            const Triple expected = WorldToBody({ 0, 0, kG }, still.roll, still.pitch, still.yaw);
            Triple sum;
            for (int i = 0; i < samples; ++i) {
                const Readings r = suite.Sample(still);
                sum.x += r.accel.x;
                sum.y += r.accel.y;
                sum.z += r.accel.z;
            }
            accelBias_ = { sum.x / samples - expected.x,
                           sum.y / samples - expected.y,
                           sum.z / samples - expected.z };
        }

        // The drone must be still at a known height [m].
        // bias = average reading - true height.
        void CalibrateBaro(SensorSuite& suite, const Truth& still, double knownHeight,
            int samples = 1000) {
            double sum = 0;
            for (int i = 0; i < samples; ++i) sum += suite.Sample(still).baro;
            baroBias_ = sum / samples - knownHeight;
        }

        const Triple& GyroBias() const { return gyroBias_; }
        const Triple& AccelBias() const { return accelBias_; }
        double BaroBias() const { return baroBias_; }

        const Estimate& Update(const Readings& reading, double dt) {
            const double p = reading.gyro.x - gyroBias_.x;
            const double q = reading.gyro.y - gyroBias_.y;
            const double s = reading.gyro.z - gyroBias_.z;
            const Triple f{ reading.accel.x - accelBias_.x,
                            reading.accel.y - accelBias_.y,
                            reading.accel.z - accelBias_.z };
            const double sr = std::sin(est_.roll), cr = std::cos(est_.roll);
            const double cp = std::cos(est_.pitch), tp = std::tan(est_.pitch);
            const double rollRate = p + tp * (q * sr + s * cr);
            const double pitchRate = q * cr - s * sr;
            const double yawRate = (q * sr + s * cr) / cp;

            est_.roll = Complementary(est_.roll, rollRate, AccelRoll(f), dt, 2.0);
            est_.pitch = Complementary(est_.pitch, pitchRate, AccelPitch(f), dt, 2.0);
            est_.yaw = Complementary(est_.yaw, yawRate, MagYaw(reading.mag, est_.roll, est_.pitch), dt, 2.0);
            est_.omega_B = { p, q, s };

            const Triple a = BodyToWorld(f, est_.roll, est_.pitch, est_.yaw);
            x_.Update(a.x, reading.gps.x, dt);
            y_.Update(a.y, reading.gps.y, dt);
            z_.Update(a.z - kG, reading.baro - baroBias_, dt);  // height from the barometer
            est_.p_W = { x_.pos, y_.pos, z_.pos };
            est_.v_W = { x_.vel, y_.vel, z_.vel };
            return est_;
        }

    private:
        Estimate est_;
        Triple gyroBias_;
        Triple accelBias_;
        double baroBias_ = 0;
        AxisEstimator x_, y_, z_;
    };

}  // namespace sensors