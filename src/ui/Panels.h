#pragma once

#include "sim/Simulation.h"
#include "graphics/Camera.h"

void DrawToolbar(Simulation& simulation, bool& followDrone, Camera& camera, bool& helpOpen, bool& followHeading, bool& showEstimate); 
void DrawStatusBar(Simulation& simulation);                    // bottom
void DrawParameters(Simulation& simulation, bool& open);       // right side panel
float TopBarHeight();
float BottomBarHeight();