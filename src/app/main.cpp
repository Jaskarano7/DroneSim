#include "app/Window.h"
#include "app/KeyEdge.h"
#include "app/SceneDraw.h"
#include "graphics/Camera.h"
#include "graphics/Renderer.h"
#include "sim/Simulation.h"
#include "ui/ImGuiLayer.h"
#include "ui/Widgets.h"

#include <chrono>
#include <cstdio>
#include <exception>

namespace
{
	struct Binding { int key; Action action; KeyEdge edge; };

	// Telemetry in the window title (replaced by UI windows in later steps).
	void UpdateTitle(HWND hwnd, Simulation& s)
	{
		char wp[32] = "off";
		if (s.Mission().Active())
		{
			if (s.Mission().Finished()) std::snprintf(wp, sizeof(wp), "done");
			else std::snprintf(wp, sizeof(wp), "%zu/%zu",
				s.Mission().Index() + 1, s.Mission().Points().size());
		}

		char title[320];
		std::snprintf(title, sizeof(title),
			"%s%s%s%s FLY:%s drag:%s HOLD:%s WP:%s | x T %.2f E %.2f want %.2f | y T %.2f E %.2f want %.2f | z T %.2f E %.2f want %.2f%s",
			s.Logging() ? "REC " : "",
			s.Armed() ? "ARMED" : "DISARMED", s.Touching() ? " GND" : "", s.HitObstacle() ? " HIT" : "",
			s.FlyOnEstimate() ? "EST" : "TRUE", s.DragOn() ? "ON" : "OFF",
			s.PositionHold() ? "ON" : "OFF", wp,
			s.State().p_W.x, s.Estimated().p_W.x, s.Target().x,
			s.State().p_W.y, s.Estimated().p_W.y, s.Target().y,
			s.State().p_W.z, s.Estimated().p_W.z, s.HeightTarget(),
			s.Saturated() ? " | SAT" : "");
		SetWindowTextA(hwnd, title);
	}
}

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
		ImGuiLayer ui(window.GetHandle(), renderer.GetDevice(), renderer.GetContext());
		window.SetMessageHook(&ImGuiLayer::MessageHook);

		Simulation simulation(DRONESIM_LOG_DIR);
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

			ImGui::SetNextWindowPos(ImVec2(10.0f, 10.0f), ImGuiCond_FirstUseEver);
			ImGui::Begin("View", nullptr, ImGuiWindowFlags_AlwaysAutoResize);
			if (ToggleButton("Follow drone [C]", followDrone)) followDrone = !followDrone;
			ImGui::TextDisabled(followDrone ? "Drag: orbit | Wheel: zoom"
				: "Left: orbit | Right: pan | Wheel: zoom");
			ImGui::End();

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

			if (++frameCounter % 10 == 0) UpdateTitle(window.GetHandle(), simulation);

			// ---- draw ----
			if (followDrone) camera.Follow(ToFloat3(simulation.State().p_W));

			const float aspect = static_cast<float>(window.GetWidth()) /
				static_cast<float>(window.GetHeight());
			const DirectX::XMMATRIX viewProj = camera.View() * camera.Proj(aspect);

			renderer.BeginFrame(clearColor);
			DrawWorld(debug, simulation);
			meshRenderer.BeginFrame(viewProj, { 0.4f, 0.3f, -1.0f });
			DrawDrones(meshRenderer, droneModel, simulation);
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