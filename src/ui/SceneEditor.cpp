#include "ui/SceneEditor.h"
#include "ui/Widgets.h"

#include <utility>

namespace
{
    // Three numbers you can drag. Ctrl+click to type.
    bool Edit3(const char* label, double* values, bool& save)
    {
        ImGui::SetNextItemWidth(Ui(190.0f));
        const bool changed = ImGui::DragScalarN(label, ImGuiDataType_Double, values, 3,
            0.02f, nullptr, nullptr, "%.2f");
        if (ImGui::IsItemDeactivatedAfterEdit()) save = true;
        return changed;
    }
}

void DrawSceneEditor(Simulation& s, const char* file, SceneSelection& selection)
{
    static bool saveFailed = false;

    Scene scene = s.GetScene();      // edit a copy, then hand it back
    bool changed = false, save = false;

    if (s.Armed()) ImGui::TextDisabled("Land and disarm (or press R) to edit.");
    if (saveFailed) ImGui::TextUnformatted("Could not save scene.txt!");
    if (InsideAnyBox(scene, sim::Vec3{ 0.0, 0.0, 0.05 }, 0.16))
        ImGui::TextUnformatted("WARNING: a box covers the start point.");

    ImGui::BeginDisabled(s.Armed());

    if (ImGui::Button("Restore original"))
    {
        scene = DefaultScene();
        changed = save = true;
    }

    // ---- boxes ----
    if (ImGui::CollapsingHeader("Boxes", ImGuiTreeNodeFlags_DefaultOpen))
    {
        int remove = -1;
        for (int i = 0; i < static_cast<int>(scene.boxes.size()); ++i)
        {
            sim::Box& b = scene.boxes[i];
            double pos[3] = { (b.lo.x + b.hi.x) / 2.0, (b.lo.y + b.hi.y) / 2.0, b.lo.z };
            double size[3] = { b.hi.x - b.lo.x, b.hi.y - b.lo.y, b.hi.z - b.lo.z };
            bool moved = false;

            ImGui::PushID(i);
            ImGui::BeginGroup();
            ImGui::Text("Box %d", i + 1);
            ImGui::SameLine();
            if (ImGui::SmallButton("Remove")) remove = i;
            moved |= Edit3("Position [m]", pos, save);
            moved |= Edit3("Size [m]", size, save);
            ImGui::EndGroup();
            if (ImGui::IsItemHovered() || ImGui::IsItemActive()) selection.box = i;
            ImGui::PopID();

            if (moved)
            {
                b.lo = sim::Vec3{ pos[0] - size[0] / 2.0, pos[1] - size[1] / 2.0, pos[2] };
                b.hi = sim::Vec3{ pos[0] + size[0] / 2.0, pos[1] + size[1] / 2.0, pos[2] + size[2] };
                changed = true;
            }
        }
        if (remove >= 0)
        {
            scene.boxes.erase(scene.boxes.begin() + remove);
            changed = save = true;
        }
        if (ImGui::Button("Add box"))
        {
            scene.boxes.push_back({ sim::Vec3{ 1.75, -2.25, 0.0 }, sim::Vec3{ 2.25, -1.75, 1.0 } });
            changed = save = true;
        }
    }

    // ---- waypoints ----
    if (ImGui::CollapsingHeader("Waypoints", ImGuiTreeNodeFlags_DefaultOpen))
    {
        std::vector<sim::Vec3>& points = scene.waypoints;
        const int count = static_cast<int>(points.size());
        int remove = -1, swapWith = -1, swapFrom = -1;

        ImGui::PushID("waypoints");
        for (int i = 0; i < count; ++i)
        {
            double pos[3] = { points[i].x, points[i].y, points[i].z };

            ImGui::PushID(i);
            ImGui::BeginGroup();
            ImGui::Text("Point %d", i + 1);
            ImGui::SameLine();
            if (ImGui::SmallButton("Up") && i > 0) { swapFrom = i; swapWith = i - 1; }
            ImGui::SameLine();
            if (ImGui::SmallButton("Down") && i + 1 < count) { swapFrom = i; swapWith = i + 1; }
            ImGui::SameLine();
            if (ImGui::SmallButton("Remove")) remove = i;
            if (Edit3("Position [m]", pos, save))
            {
                points[i] = sim::Vec3{ pos[0], pos[1], pos[2] };
                changed = true;
            }
            ImGui::EndGroup();
            if (ImGui::IsItemHovered() || ImGui::IsItemActive()) selection.waypoint = i;
            ImGui::PopID();
        }
        if (swapFrom >= 0)
        {
            std::swap(points[swapFrom], points[swapWith]);
            changed = save = true;
        }
        if (remove >= 0)
        {
            points.erase(points.begin() + remove);
            changed = save = true;
        }
        if (ImGui::Button("Add waypoint"))
        {
            sim::Vec3 next{ 0.0, 0.0, 1.0 };
            if (!points.empty()) next = points.back();
            next.x += 1.0;
            points.push_back(next);
            changed = save = true;
        }
        ImGui::PopID();
    }

    ImGui::EndDisabled();

    if (changed) s.SetScene(scene);
    if (save) saveFailed = !SaveScene(file, s.GetScene());
}