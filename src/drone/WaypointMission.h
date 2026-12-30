#pragma once

// Visits a list of points in order. It only chooses the target; controllers fly there.

#include <cmath>
#include <cstddef>
#include <utility>
#include <vector>

#include "math/Vec3.h"

namespace sim
{
    class WaypointMission
    {
    public:
        explicit WaypointMission(std::vector<Vec3> points, double radius = 0.4, double holdTime = 1.0)
            : points_(std::move(points)), radius_(radius), holdTime_(holdTime) {}

        void Start()
        {
            index_ = 0;
            timer_ = 0.0;
            finished_ = false;
            active_ = !points_.empty();
        }

        void Stop() { active_ = false; }

        // p_W: where the drone thinks it is [m]
        void Update(const Vec3& p_W, double dt)
        {
            if (!active_ || finished_) return;

            const double dx = points_[index_].x - p_W.x;
            const double dy = points_[index_].y - p_W.y;
            const double dz = points_[index_].z - p_W.z;

            if (std::sqrt(dx * dx + dy * dy + dz * dz) < radius_) timer_ += dt;
            else timer_ = 0.0;

            if (timer_ >= holdTime_)
            {
                timer_ = 0.0;
                if (index_ + 1 < points_.size()) ++index_;
                else finished_ = true;          // stay at the last point
            }
        }

        bool Active() const { return active_; }
        bool Finished() const { return finished_; }
        std::size_t Index() const { return index_; }
        const Vec3& Target() const { return points_[index_]; }   // list must not be empty
        const std::vector<Vec3>& Points() const { return points_; }

    private:
        std::vector<Vec3> points_;
        double radius_, holdTime_;
        double timer_ = 0.0;
        std::size_t index_ = 0;
        bool active_ = false;
        bool finished_ = false;
    };

} // namespace sim