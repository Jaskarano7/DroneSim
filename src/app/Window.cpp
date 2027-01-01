#include "Window.h"
#include <windowsx.h>   // GET_X_LPARAM, GET_Y_LPARAM

#include <stdexcept>

namespace
{
    const wchar_t* kClassName = L"DroneSimWindowClass";
}

Window::Window(HINSTANCE hInstance, const wchar_t* title, int clientWidth, int clientHeight)
    : m_width(clientWidth), m_height(clientHeight)
{
    WNDCLASSEXW wc = {};
    wc.cbSize = sizeof(wc);
    wc.style = CS_HREDRAW | CS_VREDRAW;
    wc.lpfnWndProc = StaticWndProc;
    wc.hInstance = hInstance;
    wc.hCursor = LoadCursorW(nullptr, IDC_ARROW);
    wc.lpszClassName = kClassName;
    RegisterClassExW(&wc);

    // Ask for the outer size that gives us the requested client area.
    RECT rect = { 0, 0, clientWidth, clientHeight };
    AdjustWindowRect(&rect, WS_OVERLAPPEDWINDOW, FALSE);

    // 'this' is passed as the last argument so StaticWndProc can find us.
    m_hwnd = CreateWindowExW(
        0, kClassName, title, WS_OVERLAPPEDWINDOW,
        CW_USEDEFAULT, CW_USEDEFAULT,
        rect.right - rect.left, rect.bottom - rect.top,
        nullptr, nullptr, hInstance, this);

    if (!m_hwnd)
        throw std::runtime_error("CreateWindowExW failed");

    ShowWindow(m_hwnd, SW_SHOW);
    UpdateWindow(m_hwnd);
}

Window::~Window()
{
    // HandleMessage sets m_hwnd to nullptr on WM_DESTROY,
    // so this only runs if the window is still alive.
    if (m_hwnd)
        DestroyWindow(m_hwnd);
}

bool Window::PumpMessages()
{
    MSG msg;
    while (PeekMessageW(&msg, nullptr, 0, 0, PM_REMOVE))
    {
        if (msg.message == WM_QUIT)
            m_quit = true;

        TranslateMessage(&msg);
        DispatchMessageW(&msg);
    }
    return !m_quit;
}

bool Window::ConsumeResized()
{
    const bool resized = m_resized;
    m_resized = false;
    return resized;
}

Window::MouseState Window::ConsumeMouse()
{
    MouseState result = m_mouse;
    m_mouse.dx = 0.0f;
    m_mouse.dy = 0.0f;
    m_mouse.wheel = 0.0f;
    return result;
}

LRESULT CALLBACK Window::StaticWndProc(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam)
{
    Window* self = nullptr;

    if (msg == WM_NCCREATE)
    {
        // First message of a new window: grab the 'this' we passed in
        // CreateWindowExW and store it on the window for later messages.
        auto* cs = reinterpret_cast<CREATESTRUCTW*>(lParam);
        self = static_cast<Window*>(cs->lpCreateParams);
        SetWindowLongPtrW(hwnd, GWLP_USERDATA, reinterpret_cast<LONG_PTR>(self));
        self->m_hwnd = hwnd;
    }
    else
    {
        self = reinterpret_cast<Window*>(GetWindowLongPtrW(hwnd, GWLP_USERDATA));
    }

    if (self)
        return self->HandleMessage(hwnd, msg, wParam, lParam);

    // No object attached yet: default behaviour.
    return DefWindowProcW(hwnd, msg, wParam, lParam);
}

LRESULT Window::HandleMessage(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam)
{
    if (m_hook)
    {
        if (const LRESULT result = m_hook(hwnd, msg, wParam, lParam))
            return result;
    }
    switch (msg)
    {
    case WM_SIZE:
        // Ignore minimise: the client size is 0 and we must not resize to it.
        if (wParam != SIZE_MINIMIZED)
        {
            const int w = LOWORD(lParam);
            const int h = HIWORD(lParam);
            if (w != m_width || h != m_height)
            {
                m_width = w;
                m_height = h;
                m_resized = true;
            }
        }
        return 0;

    case WM_KEYDOWN:
        if (wParam == VK_ESCAPE)
        {
            DestroyWindow(hwnd);
            return 0;
        }
        break;

    case WM_LBUTTONDOWN:
        m_mouse.left = true;
        SetCapture(hwnd);
        return 0;

    case WM_LBUTTONUP:
        m_mouse.left = false;
        if (!m_mouse.right) ReleaseCapture();
        return 0;

    case WM_RBUTTONDOWN:
        m_mouse.right = true;
        SetCapture(hwnd);
        return 0;

    case WM_RBUTTONUP:
        m_mouse.right = false;
        if (!m_mouse.left) ReleaseCapture();
        return 0;

    case WM_MOUSEMOVE:
    {
        const int x = GET_X_LPARAM(lParam);
        const int y = GET_Y_LPARAM(lParam);
        if (m_haveLast)
        {
            m_mouse.dx += static_cast<float>(x - m_lastX);
            m_mouse.dy += static_cast<float>(y - m_lastY);
        }
        m_lastX = x;
        m_lastY = y;
        m_haveLast = true;
        return 0;
    }

    case WM_MOUSEWHEEL:
        m_mouse.wheel += static_cast<float>(GET_WHEEL_DELTA_WPARAM(wParam)) / static_cast<float>(WHEEL_DELTA);
        return 0;

    case WM_DESTROY:
        m_hwnd = nullptr;
        m_quit = true;
        PostQuitMessage(0);
        return 0;
    }

    return DefWindowProcW(hwnd, msg, wParam, lParam);
}