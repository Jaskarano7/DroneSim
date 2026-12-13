#include "graphics/Shader.h"

#include <windows.h>
#include <d3dcompiler.h>
#include <stdexcept>
#include <cstdio>

using Microsoft::WRL::ComPtr;

namespace
{
    std::wstring ExeDirectory()
    {
        wchar_t buf[MAX_PATH];
        DWORD n = GetModuleFileNameW(nullptr, buf, MAX_PATH);
        std::wstring p(buf, n);
        return p.substr(0, p.find_last_of(L"\\/") + 1);
    }

    std::string Narrow(const std::wstring& w)
    {
        if (w.empty()) return {};
        int len = WideCharToMultiByte(CP_UTF8, 0, w.c_str(), (int)w.size(), nullptr, 0, nullptr, nullptr);
        std::string s(len, '\0');
        WideCharToMultiByte(CP_UTF8, 0, w.c_str(), (int)w.size(), s.data(), len, nullptr, nullptr);
        return s;
    }
}

ComPtr<ID3DBlob> CompileShaderFromFile(const std::wstring& filename, const char* entryPoint, const char* target)
{
    const std::wstring path = ExeDirectory() + L"shaders\\" + filename;

    UINT flags = D3DCOMPILE_ENABLE_STRICTNESS;
#if defined(_DEBUG)
    flags |= D3DCOMPILE_DEBUG | D3DCOMPILE_SKIP_OPTIMIZATION;
#endif

    ComPtr<ID3DBlob> bytecode, errors;
    HRESULT hr = D3DCompileFromFile(path.c_str(), nullptr, D3D_COMPILE_STANDARD_FILE_INCLUDE,
        entryPoint, target, flags, 0, &bytecode, &errors);

    if (FAILED(hr))
    {
        std::string msg = "Shader compile failed: " + Narrow(path) +
            "  [" + entryPoint + ", " + target + "]\n\n";
        if (errors)
        {
            msg += static_cast<const char*>(errors->GetBufferPointer());
        }
        else
        {
            char hrText[32];
            std::snprintf(hrText, sizeof(hrText), "HRESULT 0x%08X (file not found?)", (unsigned)hr);
            msg += hrText;
        }
        OutputDebugStringA((msg + "\n").c_str());
        throw std::runtime_error(msg);
    }

    // Warnings only: still show them in the VS Output window.
    if (errors)
        OutputDebugStringA(static_cast<const char*>(errors->GetBufferPointer()));

    return bytecode;
}