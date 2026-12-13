#pragma once

#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <Windows.h>
#include <d3d11.h>
#include <dxgi1_2.h>
#include <wrl/client.h>

class Renderer
{
public:
    Renderer(HWND hwnd, int width, int height);
    ~Renderer() = default;

    Renderer(const Renderer&) = delete;
    Renderer& operator=(const Renderer&) = delete;

    void Resize(int width, int height);

    // Clears the back buffer and depth buffer and binds them for drawing.
    void BeginFrame(const float clearColor[4]);
    // Presents the frame to the screen.
    void EndFrame();

    ID3D11Device* GetDevice()  const { return m_device.Get(); }
    ID3D11DeviceContext* GetContext() const { return m_context.Get(); }

private:
    void CreateDeviceAndSwapChain(HWND hwnd, int width, int height);
    void CreateBackBufferViews();
    void ReleaseBackBufferViews();

    template <typename T>
    using ComPtr = Microsoft::WRL::ComPtr<T>;

    ComPtr<ID3D11Device>           m_device;
    ComPtr<ID3D11DeviceContext>    m_context;
    ComPtr<IDXGISwapChain1>        m_swapChain;
    ComPtr<ID3D11RenderTargetView> m_rtv;
    ComPtr<ID3D11Texture2D>        m_depthTexture;
    ComPtr<ID3D11DepthStencilView> m_dsv;

    int m_width = 0;
    int m_height = 0;
};