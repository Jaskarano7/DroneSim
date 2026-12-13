#include "app/Window.h"
#include "graphics/Renderer.h"
#include "graphics/DebugDraw.h"
#include "graphics/Camera.h"

#include <exception>

int WINAPI WinMain(HINSTANCE hInstance, HINSTANCE, LPSTR, int)
{
    try
    {
        Window    window(hInstance, L"DroneSim", 1280, 720);
        Renderer  renderer(window.GetHandle(), window.GetWidth(), window.GetHeight());
        DebugDraw debug(renderer.GetDevice(), renderer.GetContext());
        Camera    camera;

        const float clearColor[4] = { 0.08f, 0.10f, 0.14f, 1.0f };

        while (window.PumpMessages())
        {
            if (window.ConsumeResized())
                renderer.Resize(window.GetWidth(), window.GetHeight());

            // Camera controls: left-drag orbit, right-drag pan, wheel zoom.
            const Window::MouseState mouse = window.ConsumeMouse();
            if (mouse.left)  camera.Orbit(mouse.dx, mouse.dy);
            if (mouse.right) camera.Pan(mouse.dx, mouse.dy);
            if (mouse.wheel != 0.0f) camera.Zoom(mouse.wheel);

            // Later: step the simulation in fixed timesteps here.

            const float aspect = static_cast<float>(window.GetWidth()) /
                static_cast<float>(window.GetHeight());

            renderer.BeginFrame(clearColor);

            debug.Grid(20, 1.0f);   // 40 m x 40 m grid, 1 m cells
            debug.Axes(1.0f);       // 1 m axes at the origin
            debug.Flush(camera.View() * camera.Proj(aspect));

            renderer.EndFrame();
        }
    }
    catch (const std::exception& e)
    {
        MessageBoxA(nullptr, e.what(), "DroneSim error", MB_OK | MB_ICONERROR);
        return -1;
    }

    return 0;
}