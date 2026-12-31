#include "app/Window.h"
#include "graphics/Renderer.h"
#include "graphics/DebugDraw.h"
#include "graphics/Camera.h"
#include "graphics/Mesh.h"
#include "graphics/MeshRenderer.h"
#include "graphics/DroneModel.h"
#include "graphics/PoseToMatrix.h"
#include "ui/ImGuiLayer.h"
#include "ui/Widgets.h"

#include "drone/AltitudeController.h"
#include "drone/AttitudeController.h"
#include "drone/Mixer.h"
#include "drone/MotorLag.h"
#include "drone/PositionController.h"
#include "drone/QuadMotors.h"
#include "drone/RateController.h"
#include "drone/WaypointMission.h"
#include "math/Pose.h"
#include "physics/Ground.h"
#include "physics/Integrator.h"
#include "physics/Obstacles.h"
#include "physics/RigidBody.h"
#include "sensors/Estimator.h"
#include "sensors/StateConversion.h"
#include "sim/FixedStepper.h"
#include "sim/FlightLogger.h"

#include <windows.h>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <exception>
#include <string>
#include <vector>

namespace
{
	// Made-up, plausible numbers for a small quad. They are NOT measured.
	sim::RigidBodyParams MakeParams()
	{
		sim::RigidBodyParams p;
		p.mass = 1.2;                                   // [kg]
		p.gravity_W = sim::Vec3{ 0.0, 0.0, -9.81 };     // [m/s^2]
		p.inertia_B = sim::Vec3{ 0.012, 0.012, 0.022 }; // (Ixx, Iyy, Izz) [kg*m^2]
		return p;
	}

	// Level, at rest, standing on the ground at the origin.
	sim::RigidBodyState MakeInitialState(double restHeight)
	{
		sim::RigidBodyState s;
		s.p_W = sim::Vec3{ 0.0, 0.0, restHeight };
		return s;
	}

	// What the sensors are allowed to look at.
	sensors::Truth MakeTruth(const sim::RigidBodyState& s, const sim::Vec3& a_W)
	{
		const sim::EulerZYX e = sim::ToEulerZYX(s.q_WB);
		sensors::Truth t;
		t.roll = e.roll;
		t.pitch = e.pitch;
		t.yaw = e.yaw;
		t.omega_B = { s.omega_B.x, s.omega_B.y, s.omega_B.z };
		t.a_W = { a_W.x, a_W.y, a_W.z };
		t.p_W = { s.p_W.x, s.p_W.y, s.p_W.z };
		return t;
	}

	sim::LogState ToLogState(const sim::RigidBodyState& s)
	{
		const sim::EulerZYX e = sim::ToEulerZYX(s.q_WB);
		return { s.p_W.x, s.p_W.y, s.p_W.z, s.v_W.x, s.v_W.y, s.v_W.z, e.roll, e.pitch, e.yaw };
	}

	// Drone standing still on the ground: set the estimator and measure the biases.
	void Calibrate(sensors::Estimator& estimator, sensors::SensorSuite& suite,
		const sim::RigidBodyState& state)
	{
		const sensors::Truth still = MakeTruth(state, sim::Vec3{ 0.0, 0.0, 0.0 });
		estimator.Reset({ state.p_W.x, state.p_W.y, state.p_W.z });
		estimator.CalibrateGyro(suite, still);
		estimator.CalibrateAccel(suite, still);
		estimator.CalibrateBaro(suite, still, state.p_W.z);
	}

	DirectX::XMFLOAT3 ToFloat3(const sim::Vec3& v)
	{
		return { static_cast<float>(v.x), static_cast<float>(v.y), static_cast<float>(v.z) };
	}

	// A small 3D cross that marks a point.
	void DrawCross(DebugDraw& debug, const sim::Vec3& p, float size, const DirectX::XMFLOAT4& color)
	{
		const DirectX::XMFLOAT3 c = ToFloat3(p);
		debug.Line({ c.x - size, c.y, c.z }, { c.x + size, c.y, c.z }, color);
		debug.Line({ c.x, c.y - size, c.z }, { c.x, c.y + size, c.z }, color);
		debug.Line({ c.x, c.y, c.z - size }, { c.x, c.y, c.z + size }, color);
	}

	// The 12 edges of a box.
	void DrawBox(DebugDraw& debug, const sim::Box& box, const DirectX::XMFLOAT4& color)
	{
		auto corner = [&](int i)
			{
				return ToFloat3({ (i & 1) ? box.hi.x : box.lo.x,
								  (i & 2) ? box.hi.y : box.lo.y,
								  (i & 4) ? box.hi.z : box.lo.z });
			};
		for (int i = 0; i < 8; ++i)
			for (int bit = 1; bit <= 4; bit *= 2)
				if ((i & bit) == 0) debug.Line(corner(i), corner(i | bit), color);
	}

	void DrawMission(DebugDraw& debug, const sim::WaypointMission& mission)
	{
		const DirectX::XMFLOAT4 grey{ 0.6f, 0.6f, 0.6f, 1.0f };
		const DirectX::XMFLOAT4 yellow{ 1.0f, 0.9f, 0.2f, 1.0f };
		const auto& points = mission.Points();

		for (std::size_t i = 0; i < points.size(); ++i)
		{
			const bool current = mission.Active() && i == mission.Index();
			DrawCross(debug, points[i], 0.2f, current ? yellow : grey);

			// Line down to the ground, so the height is easy to see.
			debug.Line(ToFloat3(points[i]), ToFloat3({ points[i].x, points[i].y, 0.0 }), grey);

			if (i + 1 < points.size())
				debug.Line(ToFloat3(points[i]), ToFloat3(points[i + 1]), grey);
		}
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

		const float clearColor[4] = { 0.08f, 0.10f, 0.14f, 1.0f };

		// ---- simulation ----
		const sim::RigidBodyParams params = MakeParams();
		const sim::QuadMotorParams motorParams;
		const sim::RateControllerParams rateParams;
		const sim::AttitudeControllerParams attitudeParams;
		const sim::PositionControllerParams positionParams;
		const sim::GroundParams ground;
		const double restHeight = sim::RestHeight(ground, params.mass);
		const sim::MotorSpeeds motorsOff{ 0.0, 0.0, 0.0, 0.0 };
		sim::AltitudeController altitude;
		sim::RigidBodyState state = MakeInitialState(restHeight);
		sim::MotorLag motors(0.05);                      // lag time 0.05 s
		motors.Reset(motorsOff);
		sim::FixedStepper stepper;                       // dt = 0.002 s
		const sim::IntegratorType integrator = sim::IntegratorType::RK4;
		sim::FlightLogger logger;                        // 50 Hz

		// A 3 m square at different heights [m].
		sim::WaypointMission mission({
			{ 3.0, 0.0, 1.5 },
			{ 3.0, 3.0, 2.0 },
			{ 0.0, 3.0, 1.5 },
			{ 0.0, 0.0, 1.0 } });

		// Obstacles: { lowest corner, highest corner } [m].
		const std::vector<sim::Box> boxes{
			{ sim::Vec3{ 2.6, 1.2, 0.0 }, sim::Vec3{ 3.4, 1.8, 1.0 } },     // low block on leg 2
			{ sim::Vec3{ 1.25, 1.25, 0.0 }, sim::Vec3{ 1.75, 1.75, 2.5 } }, // pillar
			{ sim::Vec3{ 1.0, 4.2, 0.0 }, sim::Vec3{ 2.0, 4.6, 2.0 } } };   // wall

		// ---- sensors and estimation ----
		sensors::SensorSuite sensorSuite(1);
		sensors::Estimator estimator;
		Calibrate(estimator, sensorSuite, state);
		sim::RigidBodyState estimated = state;
		sim::Vec3 lastAccel_W{ 0.0, 0.0, 0.0 };          // [m/s^2]
		bool flyOnEstimate = false;
		bool dragOn = true;                              // real air has drag
		const double dragCoeff = 1.2;                    // [N per m/s], made up

		bool armed = false;                              // motors off until Up is pressed
		bool touching = true;                            // simulated switch on the legs
		bool hitObstacle = false;                        // stays on until R
		bool positionHold = false;
		sim::Vec3 target_W = state.p_W;                  // only x, y are used
		double heightDes = 1.0;                          // [m]
		const double takeoffHeight = 1.0;                // [m]
		const double climbRate = 0.5;                    // [m/s] target speed while a key is held
		const double targetSpeed = 1.0;                  // [m/s] target point speed
		const double tiltAngle = 0.35;                   // [rad] while a key is held
		const double yawRate = 1.0;                      // [rad/s] while a key is held
		bool saturated = false;

		// Keys only count while our window has the keyboard focus.
		auto keyDown = [&](int vk)
			{
				// No flying while typing in a UI box.
				return GetForegroundWindow() == window.GetHandle()
					&& !ImGui::GetIO().WantTextInput
					&& (GetAsyncKeyState(vk) & 0x8000) != 0;
			};

		bool wasF = false;
		bool wasG = false;
		bool wasP = false;
		bool wasM = false;
		bool wasL = false;
		bool wasJ = false;
		bool wasC = false;
		bool followDrone = false;

		using Clock = std::chrono::steady_clock;
		Clock::time_point lastTime = Clock::now();
		int frameCounter = 0;

		while (window.PumpMessages())
		{
			if (window.ConsumeResized())
				renderer.Resize(window.GetWidth(), window.GetHeight());

			ui.BeginFrame();

			// Camera controls: left-drag orbit, right-drag pan, wheel zoom.
			const Window::MouseState mouse = window.ConsumeMouse();
			if (!ImGui::GetIO().WantCaptureMouse)   // the UI gets the mouse first
			{
				if (mouse.left) camera.Orbit(mouse.dx, mouse.dy);
				if (mouse.right && !followDrone) camera.Pan(mouse.dx, mouse.dy);
				if (mouse.wheel != 0.0f) camera.Zoom(mouse.wheel);
			}

			// ---- real frame time [s] ----
			const Clock::time_point now = Clock::now();
			const double frameTime = std::chrono::duration<double>(now - lastTime).count();
			lastTime = now;

			// ---- switches: act once per key press ----
			const bool isF = keyDown('F');
			const bool isG = keyDown('G');
			const bool isP = keyDown('P');
			const bool isM = keyDown('M');
			const bool isL = keyDown('L');
			if (isF && !wasF)
			{
				flyOnEstimate = !flyOnEstimate;
				target_W = flyOnEstimate ? estimated.p_W : state.p_W;
			}
			if (isG && !wasG) dragOn = !dragOn;
			if (isP && !wasP)
			{
				positionHold = !positionHold;
				mission.Stop();
				target_W = flyOnEstimate ? estimated.p_W : state.p_W;
			}
			if (isM && !wasM)
			{
				if (mission.Active())
				{
					mission.Stop();                       // hold where we are now
					target_W = flyOnEstimate ? estimated.p_W : state.p_W;
				}
				else if (armed && !touching)
				{
					mission.Start();
					positionHold = true;
				}
			}
			if (isL && !wasL)
			{
				if (logger.Active()) logger.Stop();
				else logger.Start(sim::MakeLogPath(DRONESIM_LOG_DIR, std::time(nullptr)));
			}
			wasF = isF;
			wasG = isG;
			wasP = isP;
			wasM = isM;
			wasL = isL;

			const bool isC = keyDown('C');
			if (isC && !wasC) followDrone = !followDrone;
			wasC = isC;

			ImGui::SetNextWindowPos(ImVec2(10.0f, 10.0f), ImGuiCond_FirstUseEver);
			ImGui::Begin("View", nullptr, ImGuiWindowFlags_AlwaysAutoResize);
			if (ToggleButton("Follow drone [C]", followDrone)) followDrone = !followDrone;
			ImGui::TextDisabled(followDrone ? "Drag: orbit | Wheel: zoom"
				: "Left: orbit | Right: pan | Wheel: zoom");
			ImGui::End();

			// J: jump the target 1 m along world +X (step test).
			const bool isJ = keyDown('J');
			if (isJ && !wasJ && armed && !touching && positionHold && !mission.Active())
				target_W.x += 1.0;
			wasJ = isJ;

			// ---- arm / disarm ----
			if (!armed && keyDown(VK_UP))
			{
				armed = true;
				altitude.Reset();
				heightDes = takeoffHeight;
			}
			if (armed && touching && keyDown(VK_DOWN)) armed = false;
			if (!armed) mission.Stop();

			// ---- keyboard -> wanted height, angles and yaw rate ----
			if (keyDown(VK_UP))   heightDes += climbRate * frameTime;
			if (keyDown(VK_DOWN)) heightDes -= climbRate * frameTime;
			if (keyDown('H'))     heightDes = flyOnEstimate ? estimated.p_W.z : state.p_W.z;
			if (heightDes < 0.0)  heightDes = 0.0;

			if (keyDown('R'))
			{
				logger.Stop();                            // a reset would be a jump in the data
				state = MakeInitialState(restHeight);
				motors.Reset(motorsOff);
				altitude.Reset();
				armed = false;
				touching = true;
				hitObstacle = false;
				positionHold = false;
				mission.Stop();
				target_W = state.p_W;
				heightDes = takeoffHeight;
				sensorSuite = sensors::SensorSuite(1);
				Calibrate(estimator, sensorSuite, state);
				estimated = state;
				lastAccel_W = sim::Vec3{ 0.0, 0.0, 0.0 };
			}

			sim::AttitudeSetpoint setpoint;   // zero when no key is held: level, not turning

			if (keyDown('E')) setpoint.yawRate += yawRate;     // counter-clockwise
			if (keyDown('Q')) setpoint.yawRate -= yawRate;

			if (!positionHold)
			{
				if (keyDown('D')) setpoint.roll += tiltAngle;      // right side down
				if (keyDown('A')) setpoint.roll -= tiltAngle;
				if (keyDown('W')) setpoint.pitch += tiltAngle;     // nose down
				if (keyDown('S')) setpoint.pitch -= tiltAngle;
			}
			else if (!armed || touching)
			{
				target_W = flyOnEstimate ? estimated.p_W : state.p_W;
			}
			else if (!mission.Active())
			{
				// Move the target relative to the drone's heading.
				const double yaw = sim::ToEulerZYX(flyOnEstimate ? estimated.q_WB : state.q_WB).yaw;
				double forward = 0.0, left = 0.0;
				if (keyDown('W')) forward += targetSpeed * frameTime;
				if (keyDown('S')) forward -= targetSpeed * frameTime;
				if (keyDown('A')) left += targetSpeed * frameTime;
				if (keyDown('D')) left -= targetSpeed * frameTime;
				target_W.x += std::cos(yaw) * forward - std::sin(yaw) * left;
				target_W.y += std::sin(yaw) * forward + std::cos(yaw) * left;
			}

			// ---- fixed timesteps: sensors -> estimator -> controllers -> mixer -> motors -> physics ----
			stepper.Advance(frameTime, [&](double dt)
				{
					const sensors::Readings readings = sensorSuite.Sample(MakeTruth(state, lastAccel_W));
					estimated = ToState(estimator.Update(readings, dt));

					// Truth and estimate here belong to the same moment.
					if (logger.Active())
					{
						sim::LogSample sample;
						sample.truth = ToLogState(state);
						sample.est = ToLogState(estimated);
						sample.targetX = target_W.x;
						sample.targetY = target_W.y;
						sample.targetZ = heightDes;
						sample.flyOnEstimate = flyOnEstimate;
						sample.drag = dragOn;
						sample.hit = hitObstacle;
						logger.Log(sample, dt);
					}

					// The controllers see only this.
					const sim::RigidBodyState& seen = flyOnEstimate ? estimated : state;

					sim::MotorSpeeds commanded = motorsOff;
					saturated = false;

					if (armed)
					{
						// The mission chooses the target point and height.
						if (mission.Active() && !touching)
						{
							mission.Update(seen.p_W, dt);
							target_W = mission.Target();
							heightDes = mission.Target().z;
						}

						sim::AttitudeSetpoint wanted = setpoint;
						if (positionHold && !touching)
						{
							const sim::TiltSetpoint tilt = sim::ComputeTiltSetpoint(target_W,
								seen.p_W, seen.v_W, sim::ToEulerZYX(seen.q_WB).yaw, positionParams);
							wanted.roll = tilt.roll;
							wanted.pitch = tilt.pitch;
						}

						const sim::Vec3 omegaDes_B =
							sim::ComputeRateSetpoint(wanted, seen.q_WB, attitudeParams);

						sim::MixerCommand command;
						command.thrust = altitude.Update(heightDes, seen.p_W.z, seen.v_W.z,
							seen.q_WB, params.mass, dt);
						command.torque_B = sim::ComputeRateTorque(omegaDes_B, seen.omega_B, rateParams);

						const sim::MixerResult mixed = sim::Mix(command, motorParams);
						saturated = mixed.saturated;
						commanded = mixed.speeds;
					}
					else
					{
						altitude.Reset();   // no integral build-up while disarmed
					}

					const sim::MotorSpeeds& actual = motors.Update(commanded, dt, motorParams);
					sim::BodyInput input = sim::ComputeMotorInput(actual, motorParams);

					// Air drag: F_W = -c * v_W, turned into the body frame.
					if (dragOn)
					{
						const sensors::Truth t = MakeTruth(state, lastAccel_W);
						const sensors::Triple drag_B = sensors::WorldToBody(
							{ -dragCoeff * state.v_W.x, -dragCoeff * state.v_W.y, -dragCoeff * state.v_W.z },
							t.roll, t.pitch, t.yaw);
						input.force_B = input.force_B + sim::Vec3{ drag_B.x, drag_B.y, drag_B.z };
					}

					// Ground and boxes: use the TRUE state, because this is physics, not control.
					const sim::GroundContact contact = sim::ComputeGroundContact(state, ground);
					const sim::ObstacleContact bump = sim::ComputeObstacleContact(state, boxes, ground);
					input.force_B = input.force_B + contact.input.force_B + bump.input.force_B;
					input.torque_B = input.torque_B + contact.input.torque_B + bump.input.torque_B;
					touching = contact.touching || bump.onTop;   // can also land on a box
					if (bump.hit) hitObstacle = true;

					const sim::Vec3 vBefore_W = state.v_W;
					state = sim::Step(state, params, input, dt, integrator);
					lastAccel_W = (state.v_W - vBefore_W) * (1.0 / dt);
				});

			// ---- telemetry in the window title (every 10th frame) ----
			if (++frameCounter % 10 == 0)
			{
				char wp[32] = "off";
				if (mission.Finished() && mission.Active())
					std::snprintf(wp, sizeof(wp), "done");
				else if (mission.Active())
					std::snprintf(wp, sizeof(wp), "%zu/%zu", mission.Index() + 1, mission.Points().size());

				char title[320];
				std::snprintf(title, sizeof(title),
					"%s%s%s%s FLY:%s drag:%s HOLD:%s WP:%s | x T %.2f E %.2f want %.2f | y T %.2f E %.2f want %.2f | z T %.2f E %.2f want %.2f%s",
					logger.Active() ? "REC " : "",
					armed ? "ARMED" : "DISARMED", touching ? " GND" : "", hitObstacle ? " HIT" : "",
					flyOnEstimate ? "EST" : "TRUE", dragOn ? "ON" : "OFF",
					positionHold ? "ON" : "OFF", wp,
					state.p_W.x, estimated.p_W.x, target_W.x,
					state.p_W.y, estimated.p_W.y, target_W.y,
					state.p_W.z, estimated.p_W.z, heightDes,
					saturated ? " | SAT" : "");
				SetWindowTextA(window.GetHandle(), title);
			}

			if (followDrone) camera.Follow(ToFloat3(state.p_W));

			const float aspect = static_cast<float>(window.GetWidth()) /
				static_cast<float>(window.GetHeight());

			renderer.BeginFrame(clearColor);

			debug.Grid(20, 1.0f);   // 40 m x 40 m grid, 1 m cells
			debug.Axes(1.0f);       // 1 m axes at the origin
			for (const sim::Box& box : boxes)
				DrawBox(debug, box, { 1.0f, 0.5f, 0.2f, 1.0f });
			DrawMission(debug, mission);
			if (positionHold)
				DrawCross(debug, { target_W.x, target_W.y, heightDes }, 0.1f, { 0.2f, 1.0f, 1.0f, 1.0f });

			DirectX::XMMATRIX view = camera.View();
			DirectX::XMMATRIX proj = camera.Proj(aspect);
			meshRenderer.BeginFrame(view * proj, { 0.4f, 0.3f, -1.0f });

			sim::Pose pose;
			pose.p_W = state.p_W;
			pose.q_WB = state.q_WB;
			droneModel.Draw(meshRenderer, PoseToXMMatrix(pose));

			// The estimate, drawn 1 m to the left so both are visible.
			sim::Pose estimatePose;
			estimatePose.p_W = estimated.p_W + sim::Vec3{ 0.0, 1.0, 0.0 };
			estimatePose.q_WB = estimated.q_WB;
			droneModel.Draw(meshRenderer, PoseToXMMatrix(estimatePose));

			debug.Flush(camera.View() * camera.Proj(aspect));

			ui.EndFrame();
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