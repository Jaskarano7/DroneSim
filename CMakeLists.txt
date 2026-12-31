cmake_minimum_required(VERSION 3.20)

project(DroneSim LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_executable(DroneSim WIN32
    src/app/main.cpp
    src/app/Window.cpp
    src/graphics/Renderer.cpp
    src/graphics/DebugDraw.cpp
    src/graphics/Shader.cpp
    src/graphics/Mesh.cpp
    src/graphics/MeshRenderer.cpp
    src/graphics/DroneModel.cpp
)

target_include_directories(DroneSim PRIVATE src)

target_compile_definitions(DroneSim PRIVATE UNICODE _UNICODE)

target_link_libraries(DroneSim PRIVATE d3d11 dxgi d3dcompiler)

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
add_executable(MathTests tests/math_tests.cpp)
target_include_directories(MathTests PRIVATE src)
target_compile_features(MathTests PRIVATE cxx_std_20)
add_test(NAME MathTests COMMAND MathTests)

add_executable(PhysicsTests tests/physics_tests.cpp)
target_include_directories(PhysicsTests PRIVATE src)
add_test(NAME PhysicsTests COMMAND PhysicsTests)

add_executable(DynamicsTests tests/dynamics_tests.cpp)
target_include_directories(DynamicsTests PRIVATE src)
add_test(NAME DynamicsTests COMMAND DynamicsTests)

add_executable(MotorTests tests/motor_tests.cpp)
target_include_directories(MotorTests PRIVATE src)
target_compile_features(MotorTests PRIVATE cxx_std_20)
add_test(NAME MotorTests COMMAND MotorTests)

add_executable(MixerTests tests/mixer_tests.cpp)
target_include_directories(MixerTests PRIVATE src)
target_compile_features(MixerTests PRIVATE cxx_std_20)
add_test(NAME MixerTests COMMAND MixerTests)

add_executable(MotorLagTests tests/motor_lag_tests.cpp)
target_include_directories(MotorLagTests PRIVATE src)
target_compile_features(MotorLagTests PRIVATE cxx_std_20)
add_test(NAME MotorLagTests COMMAND MotorLagTests)

add_executable(RateControllerTests tests/rate_controller_tests.cpp)
target_include_directories(RateControllerTests PRIVATE src)
target_compile_features(RateControllerTests PRIVATE cxx_std_20)
add_test(NAME RateControllerTests COMMAND RateControllerTests)

add_executable(AttitudeControllerTests tests/attitude_controller_tests.cpp)
target_include_directories(AttitudeControllerTests PRIVATE src)
target_compile_features(AttitudeControllerTests PRIVATE cxx_std_20)
add_test(NAME AttitudeControllerTests COMMAND AttitudeControllerTests)

add_executable(AltitudeControllerTests tests/altitude_controller_tests.cpp)
target_include_directories(AltitudeControllerTests PRIVATE src)
target_compile_features(AltitudeControllerTests PRIVATE cxx_std_20)
add_test(NAME AltitudeControllerTests COMMAND AltitudeControllerTests)

add_executable(SensorTests tests/sensor_tests.cpp)
target_include_directories(SensorTests PRIVATE src)
target_compile_features(SensorTests PRIVATE cxx_std_20)
add_test(NAME SensorTests COMMAND SensorTests)

add_executable(GroundTests tests/ground_tests.cpp)
target_include_directories(GroundTests PRIVATE src)
target_compile_features(GroundTests PRIVATE cxx_std_20)
add_test(NAME GroundTests COMMAND GroundTests)

add_executable(CalibrationTests tests/calibration_tests.cpp)
target_include_directories(CalibrationTests PRIVATE src)
target_compile_features(CalibrationTests PRIVATE cxx_std_20)
add_test(NAME CalibrationTests COMMAND CalibrationTests)

add_executable(PositionControllerTests tests/position_controller_tests.cpp)
target_include_directories(PositionControllerTests PRIVATE src)
target_compile_features(PositionControllerTests PRIVATE cxx_std_20)
add_test(NAME PositionControllerTests COMMAND PositionControllerTests)

add_executable(WaypointTests tests/waypoint_tests.cpp)
target_include_directories(WaypointTests PRIVATE src)
target_compile_features(WaypointTests PRIVATE cxx_std_20)
add_test(NAME WaypointTests COMMAND WaypointTests)

add_executable(ObstacleTests tests/obstacle_tests.cpp)
target_include_directories(ObstacleTests PRIVATE src)
target_compile_features(ObstacleTests PRIVATE cxx_std_20)
add_test(NAME ObstacleTests COMMAND ObstacleTests)

add_executable(LoggerTests tests/logger_tests.cpp)
target_include_directories(LoggerTests PRIVATE src)
target_compile_features(LoggerTests PRIVATE cxx_std_20)
add_test(NAME LoggerTests COMMAND LoggerTests)