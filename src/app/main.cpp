#include "app/Window.h"
#include "app/KeyEdge.h"
#include "app/SceneDraw.h"
#include "graphics/Camera.h"
#include "graphics/Renderer.h"
#include "sim/Simulation.h"
#include "ui/ImGuiLayer.h"
#include "ui/Panels.h"
#include "ui/Telemetry.h"
#include "ui/Help.h"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <exception>

namespace
{
	struct Binding { int key; Action action; KeyEdge edge; };
}

int WINAPI WinMain(HINSTANCE hInstance, HINSTANCE, LPSTR, int)
{
	try
	{
		ImGuiLayer::EnableDpiAwareness();
		Window    window(hInstance, L"DroneSim", 1280, 720);
		Renderer  renderer(window.GetHandle(), window.GetWidth(), window.GetHeight());
		DebugDraw debug(renderer.GetDevice(), renderer.GetContext());
		Camera    camera;
		MeshRenderer meshRenderer(renderer.GetDevice(), renderer.GetContext());
		DroneModel droneModel(renderer.GetDevice());
		ImGuiLayer ui(window.GetHandle(), renderer.GetDevice(), renderer.GetContext());
		window.SetMessageHook(&ImGuiLayer::MessageHook);

		ShowWindow(window.GetHandle(), SW_MAXIMIZE);

		Simulation simulation(DRONESIM_LOG_DIR);
		Scene savedScene;
		if (LoadScene(DRONESIM_SCENE_FILE, savedScene)) simulation.SetScene(savedScene);
		SceneSelection selection;
		const float clearColor[4] = { 0.08f, 0.10f, 0.14f, 1.0f };

		// Keys only count with focus, and not while typing in a UI box.
		auto keyDown = [&](int vk)
			{
				return GetForegroundWindow() == window.GetHandle()
					&& !ImGui::GetIO().WantTextInput
					&& (GetAsyncKeyState(vk) & 0x8000) != 0;
			};

		Binding bindings[] = {
			{ 'F', Action::ToggleEstimate },
			{ 'G', Action::ToggleDrag },
			{ 'P', Action::TogglePositionHold },
			{ 'M', Action::ToggleMission },
			{ 'L', Action::ToggleLogging },
			{ 'J', Action::StepTarget } };

		KeyEdge followKey;
		bool followDrone = false;

		KeyEdge headingKey, estimateKey;
		bool followHeading = false;
		bool showEstimate = true;
		bool headingActive = false;    // was heading follow on last frame?
		float lastYaw = 0.0f;

		KeyEdge panelKey;
		bool parametersOpen = true;

		KeyEdge telemetryKey, graphsKey;
		bool telemetryOpen = true;
		bool graphsOpen = true;

		KeyEdge helpKey;
		bool helpOpen = false;

		using Clock = std::chrono::steady_clock;
		Clock::time_point lastTime = Clock::now();
		int frameCounter = 0;

		while (window.PumpMessages())
		{
			if (window.ConsumeResized())
				renderer.Resize(window.GetWidth(), window.GetHeight());

			ui.BeginFrame();

			// ---- camera ----
			const Window::MouseState mouse = window.ConsumeMouse();
			if (!ImGui::GetIO().WantCaptureMouse)
			{
				if (mouse.left) camera.Orbit(mouse.dx, mouse.dy);
				if (mouse.right && !followDrone) camera.Pan(mouse.dx, mouse.dy);
				if (mouse.wheel != 0.0f) camera.Zoom(mouse.wheel);
			}

			// ---- UI ----
			if (followKey.Pressed(keyDown('C'))) followDrone = !followDrone;

			if (helpKey.Pressed(keyDown(VK_F1))) helpOpen = !helpOpen;
			if (keyDown('1')) camera.SetView(CameraView::Home);
			if (keyDown('2')) camera.SetView(CameraView::Top);
			if (keyDown('3')) camera.SetView(CameraView::Side);
			if (keyDown('4')) camera.SetView(CameraView::Back);
			
			if (headingKey.Pressed(keyDown('N')))
			{
				followHeading = !followHeading;
				if (followHeading) followDrone = true;
			}
			if (estimateKey.Pressed(keyDown('B'))) showEstimate = !showEstimate;
			DrawToolbar(simulation, followDrone, camera, helpOpen, followHeading, showEstimate);
			if (!followDrone) followHeading = false;   // Follow off also ends heading

			DrawStatusBar(simulation);
			
			if (panelKey.Pressed(keyDown(VK_TAB))) parametersOpen = !parametersOpen;
			DrawParameters(simulation, parametersOpen, DRONESIM_SCENE_FILE, selection);

			if (telemetryKey.Pressed(keyDown('T'))) telemetryOpen = !telemetryOpen;
			if (graphsKey.Pressed(keyDown('V'))) graphsOpen = !graphsOpen;
			DrawTelemetry(simulation, telemetryOpen);
			DrawGraphs(simulation, graphsOpen, telemetryOpen, parametersOpen);
			DrawHelp(helpOpen);

			// ---- keys -> simulation ----
			for (Binding& b : bindings)
				if (b.edge.Pressed(keyDown(b.key))) simulation.Do(b.action);

			PilotInput in;
			in.up = keyDown(VK_UP);      in.down = keyDown(VK_DOWN);
			in.holdHeight = keyDown('H'); in.reset = keyDown('R');
			in.forward = keyDown('W');   in.back = keyDown('S');
			in.left = keyDown('A');      in.right = keyDown('D');
			in.yawLeft = keyDown('E');   in.yawRight = keyDown('Q');

			const Clock::time_point now = Clock::now();
			const double frameTime = std::chrono::duration<double>(now - lastTime).count();
			lastTime = now;
			simulation.Update(in, frameTime);

			// ---- draw ----
			if (followDrone) camera.Follow(ToFloat3(simulation.State().p_W));

			if (followHeading)
			{
				const float yaw = static_cast<float>(sim::ToEulerZYX(simulation.State().q_WB).yaw);
				if (!headingActive) camera.LookFromBehind(yaw);
				else camera.Turn(std::remainder(yaw - lastYaw, DirectX::XM_2PI)); // safe at +-180 deg
				lastYaw = yaw;
			}
			headingActive = followHeading;

			const float aspect = static_cast<float>(window.GetWidth()) /
				static_cast<float>(window.GetHeight());
			const DirectX::XMMATRIX viewProj = camera.View() * camera.Proj(aspect);

			renderer.BeginFrame(clearColor);
			DrawWorld(debug, simulation);
			meshRenderer.BeginFrame(viewProj, { 0.4f, 0.3f, -1.0f });
			DrawDrones(meshRenderer, droneModel, simulation, showEstimate);
			DrawSelection(debug, savedScene, selection.box, selection.waypoint);
			debug.Flush(viewProj);
			ui.EndFrame();          // draw the UI first
			renderer.EndFrame();    // then show the frame
		}
	}
	catch (const std::exception& e)
	{
		MessageBoxA(nullptr, e.what(), "DroneSim error", MB_OK | MB_ICONERROR);
		return -1;
	}

	return 0;
}