cmake_minimum_required(VERSION 3.20)

project(DroneSim LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# ---- Dear ImGui (pinned release) ----
include(FetchContent)
FetchContent_Declare(imgui
    GIT_REPOSITORY https://github.com/ocornut/imgui.git
    GIT_TAG        v1.93.1
    GIT_SHALLOW    TRUE
)
FetchContent_MakeAvailable(imgui)

add_library(imgui STATIC
    ${imgui_SOURCE_DIR}/imgui.cpp
    ${imgui_SOURCE_DIR}/imgui_draw.cpp
    ${imgui_SOURCE_DIR}/imgui_tables.cpp
    ${imgui_SOURCE_DIR}/imgui_widgets.cpp
    ${imgui_SOURCE_DIR}/backends/imgui_impl_win32.cpp
    ${imgui_SOURCE_DIR}/backends/imgui_impl_dx11.cpp
)
target_include_directories(imgui PUBLIC ${imgui_SOURCE_DIR} ${imgui_SOURCE_DIR}/backends)
target_compile_definitions(imgui PRIVATE UNICODE _UNICODE)
target_link_libraries(imgui PUBLIC d3d11 d3dcompiler)

# ---- ImPlot (pinned release) ----
FetchContent_Declare(implot
    GIT_REPOSITORY https://github.com/epezent/implot.git
    GIT_TAG        v1.1
    GIT_SHALLOW    TRUE
)
FetchContent_MakeAvailable(implot)

add_library(implot STATIC
    ${implot_SOURCE_DIR}/implot.cpp
    ${implot_SOURCE_DIR}/implot_items.cpp
)
target_include_directories(implot PUBLIC ${implot_SOURCE_DIR})
target_link_libraries(implot PUBLIC imgui)

add_executable(DroneSim WIN32
    src/app/main.cpp
    src/app/Window.cpp
    src/ui/ImGuiLayer.cpp
    src/graphics/Renderer.cpp
    src/graphics/DebugDraw.cpp
    src/graphics/Shader.cpp
    src/graphics/Mesh.cpp
    src/graphics/MeshRenderer.cpp
    src/graphics/DroneModel.cpp
    src/app/SceneDraw.cpp
    src/sim/Simulation.cpp
    src/ui/Panels.cpp
    src/ui/Telemetry.cpp
    src/ui/SceneEditor.cpp
)

target_compile_definitions(DroneSim PRIVATE DRONESIM_SCENE_FILE="${CMAKE_SOURCE_DIR}/scene.txt")
target_include_directories(DroneSim PRIVATE src)

# All flight logs go to DroneSim/FlightLogs.
target_compile_definitions(DroneSim PRIVATE UNICODE _UNICODE
    DRONESIM_LOG_DIR="${CMAKE_SOURCE_DIR}/FlightLogs")

target_link_libraries(DroneSim PRIVATE implot imgui d3d11 dxgi d3dcompiler)

# Copy shaders next to the executable on every build (so editing an .hlsl and pressing F5 picks it up).
add_custom_target(CopyShaders ALL
    COMMAND ${CMAKE_COMMAND} -E copy_directory
            "${CMAKE_SOURCE_DIR}/shaders"
            "$<TARGET_FILE_DIR:DroneSim>/shaders"
    COMMENT "Copying shaders"
)
add_dependencies(DroneSim CopyShaders)

# ---- Unit tests (no DirectX, no graphics) ----
enable_testing()

function(add_unit_test name source)
    add_executable(${name} ${source})
    target_include_directories(${name} PRIVATE src)
    target_compile_features(${name} PRIVATE cxx_std_20)
    add_test(NAME ${name} COMMAND ${name})
endfunction()

add_unit_test(MathTests tests/math_tests.cpp)
add_unit_test(PhysicsTests tests/physics_tests.cpp)
add_unit_test(DynamicsTests tests/dynamics_tests.cpp)
add_unit_test(MotorTests tests/motor_tests.cpp)
add_unit_test(MixerTests tests/mixer_tests.cpp)
add_unit_test(MotorLagTests tests/motor_lag_tests.cpp)
add_unit_test(RateControllerTests tests/rate_controller_tests.cpp)
add_unit_test(AttitudeControllerTests tests/attitude_controller_tests.cpp)
add_unit_test(AltitudeControllerTests tests/altitude_controller_tests.cpp)
add_unit_test(SensorTests tests/sensor_tests.cpp)
add_unit_test(GroundTests tests/ground_tests.cpp)
add_unit_test(CalibrationTests tests/calibration_tests.cpp)
add_unit_test(PositionControllerTests tests/position_controller_tests.cpp)
add_unit_test(WaypointTests tests/waypoint_tests.cpp)
add_unit_test(ObstacleTests tests/obstacle_tests.cpp)
add_unit_test(LoggerTests tests/logger_tests.cpp)
add_unit_test(ValidationTests tests/validation_tests.cpp)
add_unit_test(StateConversionTests tests/state_conversion_tests.cpp)
add_unit_test(SimulationTests tests/simulation_tests.cpp)
target_sources(SimulationTests PRIVATE src/sim/Simulation.cpp)