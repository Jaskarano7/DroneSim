#include "ui/Panels.h"
#include "ui/Widgets.h"

#include <cfloat>

namespace
{
    const ImVec2 kButton(120.0f, 0.0f);
    const ImVec4 kGreen(0.30f, 0.90f, 0.45f, 1.0f);
    const ImVec4 kGrey(0.65f, 0.65f, 0.65f, 1.0f);
    const ImVec4 kYellow(1.00f, 0.85f, 0.20f, 1.0f);
    const ImVec4 kRed(1.00f, 0.35f, 0.35f, 1.0f);

    // A full-width bar. edge = 0 puts it at the top, 1 at the bottom.
    void BeginBar(const char* name, float edge)
    {
        const ImGuiViewport* v = ImGui::GetMainViewport();
        ImGui::SetNextWindowPos(ImVec2(v->Pos.x, v->Pos.y + v->Size.y * edge),
            ImGuiCond_Always, ImVec2(0.0f, edge));
        ImGui::SetNextWindowSizeConstraints(ImVec2(v->Size.x, 0.0f), ImVec2(v->Size.x, FLT_MAX));
        ImGui::Begin(name, nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove
            | ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_AlwaysAutoResize);
    }

    // Stay on the same row only if another button still fits.
    void NextButton()
    {
        const float right = ImGui::GetWindowPos().x + ImGui::GetWindowWidth();
        const float needed = ImGui::GetStyle().ItemSpacing.x + kButton.x;
        if (ImGui::GetItemRectMax().x + needed < right) ImGui::SameLine();
    }

    void Toggle(Simulation& s, const char* label, bool on, Action action)
    {
        ImGui::BeginDisabled(!s.CanDo(action));
        if (ToggleButton(label, on, kButton)) s.Do(action);
        ImGui::EndDisabled();
    }

    void Command(Simulation& s, const char* label, Action action)
    {
        ImGui::BeginDisabled(!s.CanDo(action));
        if (ImGui::Button(label, kButton)) s.Do(action);
        ImGui::EndDisabled();
    }

    void Item(const ImVec4& color, const char* text)
    {
        ImGui::TextColored(color, "%s", text);
        ImGui::SameLine(0.0f, 24.0f);
    }
}

void DrawToolbar(Simulation& s, bool& followDrone)
{
    BeginBar("##toolbar", 0.0f);

    Toggle(s, "Hold [P]", s.PositionHold(), Action::TogglePositionHold);       NextButton();
    Toggle(s, "Mission [M]", s.Mission().Active(), Action::ToggleMission);     NextButton();
    Command(s, "Step +1 m [J]", Action::StepTarget);                           NextButton();
    Toggle(s, "Log [L]", s.Logging(), Action::ToggleLogging);                  NextButton();
    Toggle(s, "Estimate [F]", s.FlyOnEstimate(), Action::ToggleEstimate);      NextButton();
    Toggle(s, "Drag [G]", s.DragOn(), Action::ToggleDrag);                     NextButton();
    Command(s, "Reset [R]", Action::Reset);                                    NextButton();
    if (ToggleButton("Follow [C]", followDrone, kButton)) followDrone = !followDrone;

    ImGui::End();
}

void DrawStatusBar(Simulation& s)
{
    BeginBar("##status", 1.0f);

    if (s.FlyOnEstimate() && !s.DragOn())
        ImGui::TextColored(kYellow, "WARNING: flying on the estimate needs drag ON. Press G.");
    if (s.HitObstacle())
        ImGui::TextColored(kRed, "Obstacle hit. Press R to reset.");

    Item(s.Armed() ? kGreen : kGrey, s.Armed() ? "ARMED" : "DISARMED (hold Up to take off)");
    Item(kGrey, s.Touching() ? "On ground" : "In air");
    Item(s.PositionHold() ? kGreen : kGrey, s.PositionHold() ? "Position hold" : "Manual tilt");

    if (!s.Mission().Active()) Item(kGrey, "Mission off");
    else if (s.Mission().Finished()) Item(kGreen, "Mission done");
    else
    {
        ImGui::TextColored(kGreen, "Waypoint %zu/%zu",
            s.Mission().Index() + 1, s.Mission().Points().size());
        ImGui::SameLine(0.0f, 24.0f);
    }

    Item(kGrey, s.FlyOnEstimate() ? "Flying on estimate" : "Flying on truth");
    Item(s.Logging() ? kRed : kGrey, s.Logging() ? "REC" : "Log off");
    ImGui::TextColored(kYellow, "%s", s.Saturated() ? "Motors SATURATED" : "");

    ImGui::End();
}