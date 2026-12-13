#include "app/Window.h"
#include "graphics/Renderer.h"

int WINAPI WinMain(HINSTANCE hInstance, HINSTANCE, LPSTR, int)
{
    Window window(hInstance, L"DroneSim", 1280, 720);
    Renderer renderer(window.GetHandle(), window.GetWidth(), window.GetHeight());

    const float clearColor[4] = { 0.1f, 0.15f, 0.25f, 1.0f };

    while (window.PumpMessages())
    {
        if (window.ConsumeResized())
            renderer.Resize(window.GetWidth(), window.GetHeight());

        // Later: step the simulation in fixed timesteps here.

        renderer.BeginFrame(clearColor);
        renderer.EndFrame();
    }

    return 0;
}