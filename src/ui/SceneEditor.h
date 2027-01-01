#pragma once

#include "sim/Simulation.h"

// What the mouse is on, so the 3D view can outline it. -1 = nothing.
struct SceneSelection
{
    int box = -1;
    int waypoint = -1;
};

void DrawSceneEditor(Simulation& simulation, const char* file, SceneSelection& selection);