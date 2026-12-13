#include "graphics/Renderer.h"

#include <stdexcept>
#include <string>

namespace
{
    // Turns a failed HRESULT into an exception so errors are never silent.
    void ThrowIfFailed(HRESULT hr, const char* what)
    {
        if (FAILED(hr))
        {
            throw std::runtime_error(
                std::string(what) + " failed, HRESULT = 0x" + [&] {
                    char buf[16];
                    sprintf_s(buf, "%08X", static_cast<unsigned>(hr));
                    return std::string(buf);
                }());
        }
    }
}

Renderer::Renderer(HWND hwnd, int width, int height)
    : m_width(width), m_height(height)
{
    CreateDeviceAndSwapChain(hwnd, width, height);
    CreateBackBufferViews();
}

void Renderer::CreateDeviceAndSwapChain(HWND hwnd, int width, int height)
{
    // 1. Create the device and immediate context.
    UINT flags = D3D11_CREATE_DEVICE_BGRA_SUPPORT;
#ifdef _DEBUG
    flags |= D3D11_CREATE_DEVICE_DEBUG;
#endif

    const D3D_FEATURE_LEVEL levels[] = { D3D_FEATURE_LEVEL_11_0 };
    D3D_FEATURE_LEVEL achieved = {};

    HRESULT hr = D3D11CreateDevice(
        nullptr, D3D_DRIVER_TYPE_HARDWARE, nullptr, flags,
        levels, 1, D3D11_SDK_VERSION,
        &m_device, &achieved, &m_context);

#ifdef _DEBUG
    // The debug layer is an optional Windows feature. If it is not installed,
    // retry without it instead of failing.
    if (hr == DXGI_ERROR_SDK_COMPONENT_MISSING)
    {
        flags &= ~D3D11_CREATE_DEVICE_DEBUG;
        hr = D3D11CreateDevice(
            nullptr, D3D_DRIVER_TYPE_HARDWARE, nullptr, flags,
            levels, 1, D3D11_SDK_VERSION,
            &m_device, &achieved, &m_context);
    }
#endif
    ThrowIfFailed(hr, "D3D11CreateDevice");

    // 2. Walk from the device to the DXGI factory that created its adapter.
    ComPtr<IDXGIDevice> dxgiDevice;
    ThrowIfFailed(m_device.As(&dxgiDevice), "Query IDXGIDevice");

    ComPtr<IDXGIAdapter> adapter;
    ThrowIfFailed(dxgiDevice->GetAdapter(&adapter), "IDXGIDevice::GetAdapter");

    ComPtr<IDXGIFactory2> factory;
    ThrowIfFailed(adapter->GetParent(IID_PPV_ARGS(&factory)), "IDXGIAdapter::GetParent");

    // 3. Describe and create the swapchain (flip model, 2 buffers).
    DXGI_SWAP_CHAIN_DESC1 desc = {};
    desc.Width = static_cast<UINT>(width);
    desc.Height = static_cast<UINT>(height);
    desc.Format = DXGI_FORMAT_B8G8R8A8_UNORM;
    desc.SampleDesc.Count = 1;
    desc.BufferUsage = DXGI_USAGE_RENDER_TARGET_OUTPUT;
    desc.BufferCount = 2;
    desc.SwapEffect = DXGI_SWAP_EFFECT_FLIP_DISCARD;

    ThrowIfFailed(
        factory->CreateSwapChainForHwnd(
            m_device.Get(), hwnd, &desc, nullptr, nullptr, &m_swapChain),
        "CreateSwapChainForHwnd");

    // We handle the window ourselves; stop DXGI from toggling fullscreen on Alt+Enter.
    factory->MakeWindowAssociation(hwnd, DXGI_MWA_NO_ALT_ENTER);
}

void Renderer::CreateBackBufferViews()
{
    // Render target view onto the swapchain's back buffer.
    {
        ComPtr<ID3D11Texture2D> backBuffer;
        ThrowIfFailed(
            m_swapChain->GetBuffer(0, IID_PPV_ARGS(&backBuffer)),
            "IDXGISwapChain::GetBuffer");

        ThrowIfFailed(
            m_device->CreateRenderTargetView(backBuffer.Get(), nullptr, &m_rtv),
            "CreateRenderTargetView");
    }   // backBuffer is released here, which ResizeBuffers requires.

    // Depth buffer, same size as the back buffer.
    D3D11_TEXTURE2D_DESC depthDesc = {};
    depthDesc.Width = static_cast<UINT>(m_width);
    depthDesc.Height = static_cast<UINT>(m_height);
    depthDesc.MipLevels = 1;
    depthDesc.ArraySize = 1;
    depthDesc.Format = DXGI_FORMAT_D24_UNORM_S8_UINT;
    depthDesc.SampleDesc.Count = 1;
    depthDesc.Usage = D3D11_USAGE_DEFAULT;
    depthDesc.BindFlags = D3D11_BIND_DEPTH_STENCIL;

    ThrowIfFailed(
        m_device->CreateTexture2D(&depthDesc, nullptr, &m_depthTexture),
        "CreateTexture2D (depth)");

    ThrowIfFailed(
        m_device->CreateDepthStencilView(m_depthTexture.Get(), nullptr, &m_dsv),
        "CreateDepthStencilView");

    // Viewport covers the whole back buffer.
    D3D11_VIEWPORT vp = {};
    vp.TopLeftX = 0.0f;
    vp.TopLeftY = 0.0f;
    vp.Width = static_cast<float>(m_width);
    vp.Height = static_cast<float>(m_height);
    vp.MinDepth = 0.0f;
    vp.MaxDepth = 1.0f;
    m_context->RSSetViewports(1, &vp);
}

void Renderer::ReleaseBackBufferViews()
{
    m_rtv.Reset();
    m_dsv.Reset();
    m_depthTexture.Reset();
}

void Renderer::Resize(int width, int height)
{
    // A minimised window reports 0x0; a swapchain cannot be that size.
    if (width <= 0 || height <= 0)
        return;
    if (width == m_width && height == m_height)
        return;

    // Unbind and release everything that references the back buffer.
    m_context->OMSetRenderTargets(0, nullptr, nullptr);
    ReleaseBackBufferViews();

    ThrowIfFailed(
        m_swapChain->ResizeBuffers(0, static_cast<UINT>(width), static_cast<UINT>(height),
            DXGI_FORMAT_UNKNOWN, 0),
        "IDXGISwapChain::ResizeBuffers");

    m_width = width;
    m_height = height;
    CreateBackBufferViews();
}

void Renderer::BeginFrame(const float clearColor[4])
{
    // Flip-model swapchains unbind the render target on Present,
    // so we bind it again every frame.
    m_context->OMSetRenderTargets(1, m_rtv.GetAddressOf(), m_dsv.Get());
    m_context->ClearRenderTargetView(m_rtv.Get(), clearColor);
    m_context->ClearDepthStencilView(
        m_dsv.Get(), D3D11_CLEAR_DEPTH | D3D11_CLEAR_STENCIL, 1.0f, 0);
}

void Renderer::EndFrame()
{
    // 1 = wait for vertical sync, which also keeps the CPU from spinning.
    const HRESULT hr = m_swapChain->Present(1, 0);
    ThrowIfFailed(hr, "IDXGISwapChain::Present");
}