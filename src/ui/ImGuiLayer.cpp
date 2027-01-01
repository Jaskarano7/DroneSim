#include "ui/ImGuiLayer.h"
#include <imgui_impl_dx11.h>
#include <imgui_impl_win32.h>
#include <implot.h>

#include <stdexcept>

// The backend header asks us to declare this ourselves.
extern IMGUI_IMPL_API LRESULT ImGui_ImplWin32_WndProcHandler(HWND, UINT, WPARAM, LPARAM);

ImGuiLayer::ImGuiLayer(HWND hwnd, ID3D11Device* device, ID3D11DeviceContext* context)
{
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImPlot::CreateContext();
    ImGui::StyleColorsDark();

    const float scale = ImGui_ImplWin32_GetDpiScaleForHwnd(hwnd);
    ImGuiStyle& style = ImGui::GetStyle();
    style.WindowRounding = 4.0f;
    style.FrameRounding = 4.0f;
    style.Colors[ImGuiCol_WindowBg].w = 0.92f;   // slightly see-through
    style.ScaleAllSizes(scale);                  // padding, spacing
    style.FontScaleDpi = scale;                  // text
    style.FontSizeBase = 16.0f;

    // Use Segoe UI if present, otherwise ImGui's own font.
    const char* font = "C:\\Windows\\Fonts\\segoeui.ttf";
    if (GetFileAttributesA(font) != INVALID_FILE_ATTRIBUTES)
        ImGui::GetIO().Fonts->AddFontFromFileTTF(font);

    if (!ImGui_ImplWin32_Init(hwnd) || !ImGui_ImplDX11_Init(device, context))
        throw std::runtime_error("ImGui initialisation failed");
}

ImGuiLayer::~ImGuiLayer()
{
    ImGui_ImplDX11_Shutdown();
    ImGui_ImplWin32_Shutdown();
    ImGui::DestroyContext();
    ImPlot::DestroyContext();
}

void ImGuiLayer::BeginFrame()
{
    ImGui_ImplDX11_NewFrame();
    ImGui_ImplWin32_NewFrame();
    ImGui::NewFrame();
}

void ImGuiLayer::EndFrame()
{
    ImGui::Render();
    ImGui_ImplDX11_RenderDrawData(ImGui::GetDrawData());
}

LRESULT ImGuiLayer::MessageHook(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam)
{
    if (ImGui::GetCurrentContext() == nullptr)
        return 0;

    const LRESULT result = ImGui_ImplWin32_WndProcHandler(hwnd, msg, wParam, lParam);

    // Esc while typing in a box must cancel the edit, not close the app.
    if (msg == WM_KEYDOWN && wParam == VK_ESCAPE && ImGui::GetIO().WantTextInput)
        return 1;

    return result;
}

void ImGuiLayer::EnableDpiAwareness()
{
    ImGui_ImplWin32_EnableDpiAwareness();
}