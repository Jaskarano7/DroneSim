#pragma once

#include "graphics/DebugDraw.h"
#include "graphics/DroneModel.h"
#include "graphics/MeshRenderer.h"
#include "sim/Simulation.h"
#include <DirectXMath.h>

DirectX::XMFLOAT3 ToFloat3(const sim::Vec3& v);
void DrawWorld(DebugDraw& debug, Simulation& simulation);   // grid, boxes, waypoints, target
void DrawDrones(MeshRenderer& renderer, DroneModel& model, Simulation& simulation, bool showEstimate);
void DrawSelection(DebugDraw& debug, const Scene& scene, int box, int waypoint);