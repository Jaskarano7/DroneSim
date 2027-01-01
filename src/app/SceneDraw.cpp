#include "app/SceneDraw.h"
#include "graphics/PoseToMatrix.h"

namespace
{
    void DrawCross(DebugDraw& debug, const sim::Vec3& p, float size, const DirectX::XMFLOAT4& color)
    {
        const DirectX::XMFLOAT3 c = ToFloat3(p);
        debug.Line({ c.x - size, c.y, c.z }, { c.x + size, c.y, c.z }, color);
        debug.Line({ c.x, c.y - size, c.z }, { c.x, c.y + size, c.z }, color);
        debug.Line({ c.x, c.y, c.z - size }, { c.x, c.y, c.z + size }, color);
    }

    void DrawBox(DebugDraw& debug, const sim::Box& box, const DirectX::XMFLOAT4& color)
    {
        auto corner = [&](int i)
            {
                return ToFloat3({ (i & 1) ? box.hi.x : box.lo.x,
                                  (i & 2) ? box.hi.y : box.lo.y,
                                  (i & 4) ? box.hi.z : box.lo.z });
            };
        for (int i = 0; i < 8; ++i)
            for (int bit = 1; bit <= 4; bit *= 2)
                if ((i & bit) == 0) debug.Line(corner(i), corner(i | bit), color);
    }

    void DrawMission(DebugDraw& debug, const sim::WaypointMission& mission)
    {
        const DirectX::XMFLOAT4 grey{ 0.6f, 0.6f, 0.6f, 1.0f };
        const DirectX::XMFLOAT4 yellow{ 1.0f, 0.9f, 0.2f, 1.0f };
        const auto& points = mission.Points();

        for (std::size_t i = 0; i < points.size(); ++i)
        {
            const bool current = mission.Active() && i == mission.Index();
            DrawCross(debug, points[i], 0.2f, current ? yellow : grey);
            debug.Line(ToFloat3(points[i]), ToFloat3({ points[i].x, points[i].y, 0.0 }), grey);
            if (i + 1 < points.size())
                debug.Line(ToFloat3(points[i]), ToFloat3(points[i + 1]), grey);
        }
    }

    void DrawDrone(MeshRenderer& renderer, DroneModel& model, const sim::Vec3& p_W,
        const sim::RigidBodyState& state)
    {
        sim::Pose pose;
        pose.p_W = p_W;
        pose.q_WB = state.q_WB;
        model.Draw(renderer, PoseToXMMatrix(pose));
    }
}

DirectX::XMFLOAT3 ToFloat3(const sim::Vec3& v)
{
    return { static_cast<float>(v.x), static_cast<float>(v.y), static_cast<float>(v.z) };
}

void DrawWorld(DebugDraw& debug, Simulation& simulation)
{
    debug.Grid(20, 1.0f);
    debug.Axes(1.0f);
    for (const sim::Box& box : simulation.Boxes())
        DrawBox(debug, box, { 1.0f, 0.5f, 0.2f, 1.0f });
    DrawMission(debug, simulation.Mission());
    if (simulation.PositionHold())
        DrawCross(debug, { simulation.Target().x, simulation.Target().y, simulation.HeightTarget() },
            0.1f, { 0.2f, 1.0f, 1.0f, 1.0f });
}

void DrawDrones(MeshRenderer& renderer, DroneModel& model, Simulation& simulation, bool showEstimate)
{
    DrawDrone(renderer, model, simulation.State().p_W, simulation.State());

    // The estimate is drawn 1 m in +Y so both are visible.
    if (showEstimate)
        DrawDrone(renderer, model, simulation.Estimated().p_W + sim::Vec3{ 0.0, 1.0, 0.0 },
            simulation.Estimated());
}

void DrawSelection(DebugDraw& debug, const Scene& scene, int box, int waypoint)
{
    const DirectX::XMFLOAT4 white{ 1.0f, 1.0f, 1.0f, 1.0f };
    if (box >= 0 && box < static_cast<int>(scene.boxes.size()))
        DrawBox(debug, scene.boxes[box], white);
    if (waypoint >= 0 && waypoint < static_cast<int>(scene.waypoints.size()))
        DrawCross(debug, scene.waypoints[waypoint], 0.35f, white);
}