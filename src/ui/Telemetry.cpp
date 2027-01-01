#include "ui/Telemetry.h"
#include "ui/Panels.h"
#include "ui/Widgets.h"

#include <imgui.h>
#include <implot.h>

#include <algorithm>
#include <cstdio>

namespace
{
    float kLeftWidth = 300.0f;
    float kRightWidth = 360.0f;    // same as the parameters panel
    float kGraphHeight = 240.0f;
    const ImGuiWindowFlags kFixed = ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoMove
        | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoCollapse
        | ImGuiWindowFlags_NoSavedSettings;

    bool BeginTable(const char* id, const char* title)
    {
        if (!ImGui::BeginTable(id, 4, ImGuiTableFlags_Borders)) return false;
        ImGui::TableSetupColumn(title);
        ImGui::TableSetupColumn("Truth");
        ImGui::TableSetupColumn("Estimate");
        ImGui::TableSetupColumn("Target");
        ImGui::TableHeadersRow();
        return true;
    }

    void Row(const char* name, double truth, double estimate, const double* target = nullptr)
    {
        ImGui::TableNextRow();
        ImGui::TableNextColumn(); ImGui::TextUnformatted(name);
        ImGui::TableNextColumn(); ImGui::Text("%.2f", truth);
        ImGui::TableNextColumn(); ImGui::Text("%.2f", estimate);
        ImGui::TableNextColumn();
        if (target) ImGui::Text("%.2f", *target);
        else ImGui::TextDisabled("-");
    }

    // One tab with truth, estimate and (optionally) target against time.
    void Plot(const History& h, const char* name, const char* unit,
        Channel truth, Channel estimate, Channel target = Channel::Count)
    {
        if (!ImGui::BeginTabItem(name)) return;

        if (ImPlot::BeginPlot("##plot", ImVec2(-1.0f, -1.0f)))
        {
            const std::vector<double>& t = h.Get(Channel::Time);
            const int n = static_cast<int>(h.Size());
            const double end = n > 0 ? t.back() : 0.0;

            ImPlot::SetupAxes("time [s]", unit, 0, ImPlotAxisFlags_AutoFit);
            ImPlot::SetupAxisLimits(ImAxis_X1, std::max(0.0, end - 30.0),
                std::max(30.0, end), ImPlotCond_Always);

            if (n > 0)
            {
                ImPlot::PlotLine("truth", t.data(), h.Get(truth).data(), n);
                ImPlot::PlotLine("estimate", t.data(), h.Get(estimate).data(), n);
                if (target != Channel::Count)
                    ImPlot::PlotLine("target", t.data(), h.Get(target).data(), n);
            }
            ImPlot::EndPlot();
        }
        ImGui::EndTabItem();
    }
}

void DrawTelemetry(Simulation& s, bool& open)
{
    kLeftWidth = Ui(300.0f);
    kRightWidth = Ui(360.0f);
    kGraphHeight = Ui(240.0f);
    const ImGuiViewport* v = ImGui::GetMainViewport();
    ImGui::SetNextWindowPos(ImVec2(v->Pos.x, v->Pos.y + TopBarHeight()), ImGuiCond_Always);

    if (!open)
    {
        ImGui::Begin("##telemetryTab", nullptr, kFixed | ImGuiWindowFlags_AlwaysAutoResize);
        if (ImGui::Button("Telemetry [T] >>")) open = true;
        ImGui::End();
        return;
    }

    ImGui::SetNextWindowSize(ImVec2(kLeftWidth,
        v->Size.y - TopBarHeight() - BottomBarHeight()), ImGuiCond_Always);
    ImGui::Begin("##telemetry", nullptr, kFixed);
    if (ImGui::Button("<< Hide [T]")) open = false;
    ImGui::SameLine();
    ImGui::Text("t = %.1f s", s.Time());

    const sim::RigidBodyState& a = s.State();
    const sim::RigidBodyState& b = s.Estimated();
    const sim::EulerZYX ea = sim::ToEulerZYX(a.q_WB);
    const sim::EulerZYX eb = sim::ToEulerZYX(b.q_WB);
    const double deg = 57.29577951308232;
    const double tx = s.Target().x, ty = s.Target().y, tz = s.HeightTarget();
    const bool hold = s.PositionHold();

    if (BeginTable("position", "Pos [m]"))
    {
        Row("x", a.p_W.x, b.p_W.x, hold ? &tx : nullptr);
        Row("y", a.p_W.y, b.p_W.y, hold ? &ty : nullptr);
        Row("z", a.p_W.z, b.p_W.z, s.Armed() ? &tz : nullptr);
        ImGui::EndTable();
    }
    if (BeginTable("velocity", "Vel [m/s]"))
    {
        Row("x", a.v_W.x, b.v_W.x);
        Row("y", a.v_W.y, b.v_W.y);
        Row("z", a.v_W.z, b.v_W.z);
        ImGui::EndTable();
    }
    if (BeginTable("attitude", "Att [deg]"))
    {
        Row("roll", ea.roll * deg, eb.roll * deg);
        Row("pitch", ea.pitch * deg, eb.pitch * deg);
        Row("yaw", ea.yaw * deg, eb.yaw * deg);
        ImGui::EndTable();
    }

    ImGui::SeparatorText("Motors [rad/s]");
    const char* names[4] = { "FL", "RL", "RR", "FR" };
    const double maxSpeed = s.Params().motor.maxSpeed;
    for (int i = 0; i < 4; ++i)
    {
        const double w = s.Motors()[i];
        char text[32];
        std::snprintf(text, sizeof(text), "%.0f", w);
        ImGui::ProgressBar(static_cast<float>(w / maxSpeed), ImVec2(Ui(200.0f), 0.0f), text);
        ImGui::SameLine();
        ImGui::TextUnformatted(names[i]);
    }
    ImGui::End();
}

void DrawGraphs(Simulation& s, bool& open, bool leftOpen, bool rightOpen)
{
    const ImGuiViewport* v = ImGui::GetMainViewport();
    const float left = leftOpen ? kLeftWidth : 0.0f;
    const float right = rightOpen ? kRightWidth : 0.0f;
    const ImVec2 bottomLeft(v->Pos.x + left, v->Pos.y + v->Size.y - BottomBarHeight());
    ImGui::SetNextWindowPos(bottomLeft, ImGuiCond_Always, ImVec2(0.0f, 1.0f));

    if (!open)
    {
        ImGui::Begin("##graphsTab", nullptr, kFixed | ImGuiWindowFlags_AlwaysAutoResize);
        if (ImGui::Button("Graphs [V]")) open = true;
        ImGui::End();
        return;
    }

    ImGui::SetNextWindowSize(ImVec2(std::max(250.0f, v->Size.x - left - right), kGraphHeight),
        ImGuiCond_Always);
    ImGui::Begin("##graphs", nullptr, kFixed);
    if (ImGui::Button("Hide [V]")) open = false;

    if (ImGui::BeginTabBar("graphTabs"))
    {
        const History& h = s.Graphs();
        Plot(h, "Height", "z [m]", Channel::Z, Channel::EstZ, Channel::TargetZ);
        Plot(h, "X", "x [m]", Channel::X, Channel::EstX, Channel::TargetX);
        Plot(h, "Y", "y [m]", Channel::Y, Channel::EstY, Channel::TargetY);
        Plot(h, "Roll", "[deg]", Channel::Roll, Channel::EstRoll);
        Plot(h, "Pitch", "[deg]", Channel::Pitch, Channel::EstPitch);
        Plot(h, "Yaw", "[deg]", Channel::Yaw, Channel::EstYaw);
        ImGui::EndTabBar();
    }
    ImGui::End();
}