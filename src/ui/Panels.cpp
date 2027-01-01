#include "ui/Panels.h"
#include "ui/Widgets.h"
#include <algorithm>
#include <cstring>

#include <cfloat>

namespace
{
    ImVec2 kButton(120.0f, 0.0f);
    const ImVec4 kGreen(0.30f, 0.90f, 0.45f, 1.0f);
    const ImVec4 kGrey(0.65f, 0.65f, 0.65f, 1.0f);
    const ImVec4 kYellow(1.00f, 0.85f, 0.20f, 1.0f);
    const ImVec4 kRed(1.00f, 0.35f, 0.35f, 1.0f);
    float g_topHeight = 0.0f;      // toolbar height, set each frame
    float g_bottomHeight = 0.0f;   // status bar height, set each frame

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

void DrawToolbar(Simulation& s, bool& followDrone, Camera& camera, bool& helpOpen, bool& followHeading, bool& showEstimate) 
{
    kButton.x = Ui(120.0f);
    BeginBar("##toolbar", 0.0f);

    Toggle(s, "Hold [P]", s.PositionHold(), Action::TogglePositionHold);       NextButton();
    Toggle(s, "Mission [M]", s.Mission().Active(), Action::ToggleMission);     NextButton();
    Command(s, "Step +1 m [J]", Action::StepTarget);                           NextButton();
    Toggle(s, "Log [L]", s.Logging(), Action::ToggleLogging);                  NextButton();
    Toggle(s, "Estimate [F]", s.FlyOnEstimate(), Action::ToggleEstimate);      NextButton();
    Toggle(s, "Drag [G]", s.DragOn(), Action::ToggleDrag);                     NextButton();
    Command(s, "Reset [R]", Action::Reset);                                    NextButton();
    if (ToggleButton("Follow [C]", followDrone, kButton)) followDrone = !followDrone;

    NextButton(); if (ImGui::Button("Home [1]", kButton)) camera.SetView(CameraView::Home);
    NextButton(); if (ImGui::Button("Top [2]", kButton))  camera.SetView(CameraView::Top);
    NextButton(); if (ImGui::Button("Side [3]", kButton)) camera.SetView(CameraView::Side);
    NextButton(); if (ImGui::Button("Back [4]", kButton)) camera.SetView(CameraView::Back);
    NextButton(); if (ToggleButton("Help [F1]", helpOpen, kButton)) helpOpen = !helpOpen;

    NextButton();
    if (ToggleButton("Heading [N]", followHeading, kButton))
    {
        followHeading = !followHeading;
        if (followHeading) followDrone = true;   // heading needs follow
    }
    NextButton();
    if (ToggleButton("Drone 2 [B]", showEstimate, kButton)) showEstimate = !showEstimate;

    g_topHeight = ImGui::GetWindowHeight();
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

    g_bottomHeight = ImGui::GetWindowHeight();
    ImGui::End();
}

void DrawParameters(Simulation& s, bool& open, const char* sceneFile, SceneSelection& selection)
{
    selection = SceneSelection{};

    const ImGuiViewport* v = ImGui::GetMainViewport();
    const ImVec2 topRight(v->Pos.x + v->Size.x, v->Pos.y + g_topHeight);
    const ImGuiWindowFlags fixed = ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoMove
        | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoCollapse
        | ImGuiWindowFlags_NoSavedSettings;

    ImGui::SetNextWindowPos(topRight, ImGuiCond_Always, ImVec2(1.0f, 0.0f));

    if (!open)
    {
        ImGui::Begin("##parametersTab", nullptr, fixed | ImGuiWindowFlags_AlwaysAutoResize);
        if (ImGui::Button("<< Panel [Tab]")) open = true;
        ImGui::End();
        return;
    }

    ImGui::SetNextWindowSize(ImVec2(Ui(360.0f), v->Size.y - g_topHeight - g_bottomHeight),
        ImGuiCond_Always);
    ImGui::Begin("##parameters", nullptr, fixed);

    if (ImGui::Button("Hide >> [Tab]")) open = false;

    if (ImGui::BeginTabBar("rightTabs"))
    {
        if (ImGui::BeginTabItem("Parameters"))
        {
            SimParams& p = s.Params();
            bool changed = false;

            if (ImGui::Button("Reset to defaults"))
            {
                p = SimParams{};
                changed = true;
            }
            ImGui::TextDisabled("Applies live. Ctrl+click a slider to type.");

            const double weight = p.body.mass * 9.81;
            const double motorMax = 4.0 * p.motor.k_T * p.motor.maxSpeed * p.motor.maxSpeed;
            if (std::min(p.altitude.maxThrust, motorMax) < weight)
                ImGui::TextColored(kYellow, "WARNING: not enough thrust to hover.");

            const char* group = "";
            bool groupOpen = false;
            int id = 0;
            ForEachParam(p, [&](const char* g, const char* label, double& value,
                double lo, double hi, const char* format)
                {
                    if (std::strcmp(group, g) != 0)
                    {
                        group = g;
                        groupOpen = ImGui::CollapsingHeader(g);
                    }
                    ImGui::PushID(id++);
                    if (groupOpen)
                    {
                        ImGui::SetNextItemWidth(Ui(150.0f));
                        changed |= ImGui::SliderScalar(label, ImGuiDataType_Double, &value,
                            &lo, &hi, format, ImGuiSliderFlags_AlwaysClamp);
                    }
                    ImGui::PopID();
                });

            if (changed) s.ApplyParams();
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("Scene"))
        {
            DrawSceneEditor(s, sceneFile, selection);
            ImGui::EndTabItem();
        }
        ImGui::EndTabBar();
    }
    ImGui::End();
}

float TopBarHeight() { return g_topHeight; }
float BottomBarHeight() { return g_bottomHeight; }