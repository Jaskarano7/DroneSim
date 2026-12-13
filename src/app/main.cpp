#include "app/Window.h"
#include "graphics/Renderer.h"
#include "graphics/DebugDraw.h"
#include "graphics/Camera.h"
#include "graphics/Mesh.h"
#include "graphics/MeshRenderer.h"
#include "graphics/DroneModel.h"

#include <exception>

int WINAPI WinMain(HINSTANCE hInstance, HINSTANCE, LPSTR, int)
{
	try
	{
		Window    window(hInstance, L"DroneSim", 1280, 720);
		Renderer  renderer(window.GetHandle(), window.GetWidth(), window.GetHeight());
		DebugDraw debug(renderer.GetDevice(), renderer.GetContext());
		Camera    camera;

		MeshRenderer meshRenderer(renderer.GetDevice(), renderer.GetContext());
		DroneModel droneModel(renderer.GetDevice());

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

			DirectX::XMMATRIX view = camera.View();
			DirectX::XMMATRIX proj = camera.Proj(aspect);
			meshRenderer.BeginFrame(view * proj, { 0.4f, 0.3f, -1.0f });   // light travels mostly downward (-Z)
			
			// TEMPORARY: fake pose to check orientation. Replaced by simulation state later.
			static float testYaw = 0.0f;
			testYaw += 0.005f;   // radians per frame, throwaway
			DirectX::XMVECTOR q = DirectX::XMQuaternionRotationAxis(DirectX::XMVectorSet(0, 0, 1, 0), testYaw);
			DirectX::XMMATRIX bodyToWorld = DirectX::XMMatrixRotationQuaternion(q)
				* DirectX::XMMatrixTranslation(0.0f, 0.0f, 0.5f);
			droneModel.Draw(meshRenderer, bodyToWorld);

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