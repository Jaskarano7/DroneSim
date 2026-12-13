#pragma once

#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <Windows.h>

#include <cstdio>
#include <stdexcept>
#include <string>

// Turns a failed HRESULT into an exception so errors are never silent.
inline void ThrowIfFailed(HRESULT hr, const char* what)
{
    if (FAILED(hr))
    {
        char buf[16];
        sprintf_s(buf, "%08X", static_cast<unsigned>(hr));
        throw std::runtime_error(std::string(what) + " failed, HRESULT = 0x" + buf);
    }
}