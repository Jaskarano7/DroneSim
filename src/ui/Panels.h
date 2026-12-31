#pragma once

#include "sim/Simulation.h"

void DrawToolbar(Simulation& simulation, bool& followDrone);   // top
void DrawStatusBar(Simulation& simulation);                    // bottom
void DrawParameters(Simulation& simulation, bool& open);       // right side panel
float TopBarHeight();
float BottomBarHeight();