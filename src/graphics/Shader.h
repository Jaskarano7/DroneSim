#pragma once
#include <d3d11.h>
#include <wrl/client.h>
#include <string>

// Compiles shaders/<filename> (located next to the executable) and returns the bytecode blob.
// Throws std::runtime_error with the full compiler output on failure.
Microsoft::WRL::ComPtr<ID3DBlob> CompileShaderFromFile(
    const std::wstring& filename,   // e.g. L"debug_line.hlsl"
    const char* entryPoint,         // e.g. "VSMain"
    const char* target);            // e.g. "vs_5_0", "ps_5_0"