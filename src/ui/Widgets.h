#pragma once

#include <imgui.h>
#include <cstdio>

// Turns a design size into pixels, following font size and screen scale.
inline float Ui(float size)
{
    return size * ImGui::GetFontSize() / 14.0f;
}

// A button that shows its state. Returns true when clicked.
inline bool ToggleButton(const char* label, bool on, const ImVec2& size = ImVec2(0.0f, 0.0f))
{
    char text[128];
    // "###" keeps the button's ID the same when ON/OFF changes.
    std::snprintf(text, sizeof(text), "%s: %s###%s", label, on ? "ON" : "OFF", label);

    if (on)
    {
        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.10f, 0.50f, 0.25f, 1.0f));
        ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.15f, 0.60f, 0.30f, 1.0f));
        ImGui::PushStyleColor(ImGuiCol_ButtonActive, ImVec4(0.08f, 0.40f, 0.20f, 1.0f));
    }
    const bool clicked = ImGui::Button(text, size);
    if (on) ImGui::PopStyleColor(3);
    return clicked;
}