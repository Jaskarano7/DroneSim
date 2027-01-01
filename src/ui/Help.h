#pragma once

#include <imgui.h>

// Shortcut list in the middle of the screen.
inline void DrawHelp(bool& open)
{
    if (!open) return;

    const ImVec2 centre = ImGui::GetMainViewport()->GetCenter();
    ImGui::SetNextWindowPos(centre, ImGuiCond_Appearing, ImVec2(0.5f, 0.5f));

    if (ImGui::Begin("Keyboard shortcuts [F1]", &open,
        ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoCollapse
        | ImGuiWindowFlags_NoSavedSettings))
    {
        static const char* rows[][2] = {
            { "Up / Down", "Take off and climb / descend, disarm on contact" },
            { "W A S D", "Tilt, or move the target in position hold" },
            { "Q / E", "Yaw" },
            { "H", "Hold current height" },
            { "P / M / J", "Position hold / mission / 1 m step" },
            { "F / G", "Fly on estimate / air drag" },
            { "L / R", "Logging / reset flight" },
            { "C", "Follow drone" },
            { "N", "Follow drone heading" },
            { "B", "Show / hide estimate drone" },
            { "1 2 3 4", "View: home, top, side, back" },
            { "Tab / T / V", "Parameters / telemetry / graphs" },
            { "Mouse", "Left: orbit, right: pan, wheel: zoom" },
            { "F1 / Esc", "Help / quit" } };

        if (ImGui::BeginTable("keys", 2, ImGuiTableFlags_Borders | ImGuiTableFlags_SizingFixedFit))
        {
            for (const auto& row : rows)
            {
                ImGui::TableNextRow();
                ImGui::TableNextColumn(); ImGui::TextUnformatted(row[0]);
                ImGui::TableNextColumn(); ImGui::TextUnformatted(row[1]);
            }
            ImGui::EndTable();
        }
    }
    ImGui::End();
}