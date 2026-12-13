#pragma once

#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <Windows.h>

class Window
{
public:
    Window(HINSTANCE hInstance, const wchar_t* title, int clientWidth, int clientHeight);
    ~Window();

    Window(const Window&) = delete;
    Window& operator=(const Window&) = delete;

    // Handles all pending messages. Returns false once WM_QUIT was received.
    bool PumpMessages();

    HWND GetHandle() const { return m_hwnd; }
    int  GetWidth()  const { return m_width; }
    int  GetHeight() const { return m_height; }

    // True once after each resize; reading it clears the flag.
    bool ConsumeResized();

private:
    static LRESULT CALLBACK StaticWndProc(HWND, UINT, WPARAM, LPARAM);
    LRESULT HandleMessage(HWND, UINT, WPARAM, LPARAM);

    HWND m_hwnd = nullptr;
    int  m_width = 0;
    int  m_height = 0;
    bool m_resized = false;
    bool m_quit = false;
};