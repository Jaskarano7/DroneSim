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
)

target_include_directories(DroneSim PRIVATE src)

target_compile_definitions(DroneSim PRIVATE UNICODE _UNICODE)

target_link_libraries(DroneSim PRIVATE d3d11 dxgi d3dcompiler)