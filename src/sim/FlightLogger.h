#pragma once

// Writes truth, estimate and target to a CSV file. No DirectX.

#include <fstream>
#include <string>
#include "sim/LogPath.h"

namespace sim
{
    struct LogState
    {
        double x = 0, y = 0, z = 0;          // position, W [m]
        double vx = 0, vy = 0, vz = 0;       // velocity, W [m/s]
        double roll = 0, pitch = 0, yaw = 0; // [rad]
    };

    struct LogSample
    {
        LogState truth;
        LogState est;
        double targetX = 0, targetY = 0, targetZ = 0;
        bool flyOnEstimate = false;
        bool drag = false;
        bool hit = false;
    };

    class FlightLogger
    {
    public:
        explicit FlightLogger(int every = 10) : every_(every) {}

        bool Start(const std::string& path)
        {
            Stop();
            file_.clear();
            file_.open(path);
            if (!file_) return false;

            file_.precision(9);
            file_ << "t,"
                "true_x,true_y,true_z,true_vx,true_vy,true_vz,true_roll,true_pitch,true_yaw,"
                "est_x,est_y,est_z,est_vx,est_vy,est_vz,est_roll,est_pitch,est_yaw,"
                "tgt_x,tgt_y,tgt_z,fly_est,drag,hit\n";
            steps_ = 0;
            time_ = 0.0;
            return true;
        }

        void Stop()
        {
            if (file_.is_open()) file_.close();
        }

        bool Active() const { return file_.is_open(); }

        // Call once every physics step.
        void Log(const LogSample& s, double dt)
        {
            if (!Active()) return;

            if (steps_ % every_ == 0)
            {
                file_ << time_ << ',';
                Write(s.truth);
                Write(s.est);
                file_ << s.targetX << ',' << s.targetY << ',' << s.targetZ << ','
                    << s.flyOnEstimate << ',' << s.drag << ',' << s.hit << '\n';
            }
            ++steps_;
            time_ += dt;
        }

    private:
        void Write(const LogState& s)
        {
            file_ << s.x << ',' << s.y << ',' << s.z << ','
                << s.vx << ',' << s.vy << ',' << s.vz << ','
                << s.roll << ',' << s.pitch << ',' << s.yaw << ',';
        }

        std::ofstream file_;
        int every_;
        long long steps_ = 0;
        double time_ = 0.0;
    };

} // namespace sim