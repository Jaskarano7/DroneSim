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

    // Sees every message first. A non-zero return means "handled".
    using MessageHook = LRESULT(*)(HWND, UINT, WPARAM, LPARAM);
    void SetMessageHook(MessageHook hook) { m_hook = hook; }

    struct MouseState
    {
        float dx = 0.0f, dy = 0.0f;   // pixels moved since last call
        float wheel = 0.0f;           // wheel notches since last call
        bool  left = false, right = false;
    };

    // Returns accumulated movement and resets it; button state persists.
    MouseState ConsumeMouse();

private:
    static LRESULT CALLBACK StaticWndProc(HWND, UINT, WPARAM, LPARAM);
    LRESULT HandleMessage(HWND, UINT, WPARAM, LPARAM);

    HWND m_hwnd = nullptr;
    int  m_width = 0;
    int  m_height = 0;
    bool m_resized = false;
    bool m_quit = false;

    MouseState m_mouse;
    int  m_lastX = 0;
    int  m_lastY = 0;
    bool m_haveLast = false;
    MessageHook m_hook = nullptr;
};