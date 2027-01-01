#pragma once

#include "app/Window.h"
#include <d3d11.h>
#include <imgui.h>

// Owns Dear ImGui: setup, per-frame calls and shutdown.
class ImGuiLayer
{
public:
    ImGuiLayer(HWND hwnd, ID3D11Device* device, ID3D11DeviceContext* context);
    ~ImGuiLayer();

    ImGuiLayer(const ImGuiLayer&) = delete;
    ImGuiLayer& operator=(const ImGuiLayer&) = delete;

    void BeginFrame();   // call before building any UI
    void EndFrame();     // draws the UI; call after the 3D scene

    // Call once, BEFORE the window is created, so Windows doesn't blur it.
    static void EnableDpiAwareness();

    // Give this to Window so ImGui sees the Windows messages.
    static LRESULT MessageHook(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam);
};