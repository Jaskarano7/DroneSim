#pragma once

// Fixed-timestep driver (the "accumulator" pattern).
// Physics always advances in steps of exactly `dt`, whatever the render rate is.
// No DirectX, no physics: it only counts steps.

namespace sim
{

    struct FixedStepper
    {
        double dt = 0.002;            // physics step [s]
        double maxFrameTime = 0.25;   // longest frame time we will honour [s] (avoids a "spiral of death")
        double accumulator = 0.0;     // simulated time not yet consumed [s], always in [0, dt) after Advance()

        // Add this frame's real time and call step() once for every whole dt available.
        // Returns the number of steps taken.
        template <class StepFn>
        int Advance(double frameTime, StepFn&& step)
        {
            if (frameTime < 0.0)
                frameTime = 0.0;
            if (frameTime > maxFrameTime)
                frameTime = maxFrameTime;

            accumulator += frameTime;

            int steps = 0;
            while (accumulator >= dt)
            {
                step(dt);
                accumulator -= dt;
                ++steps;
            }
            return steps;
        }

        // How far we are between the last physics step and the next one, from 0 to 1.
        // Used later to blend two physics states for smooth drawing.
        double Alpha() const { return accumulator / dt; }
    };

} // namespace sim