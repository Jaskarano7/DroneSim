#pragma once

#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <Windows.h>
#include <d3d11.h>
#include <DirectXMath.h>
#include <wrl/client.h>
#include <vector>

// Immediate-mode line drawing: queue lines each frame, then Flush once.
class DebugDraw
{
public:
    DebugDraw(ID3D11Device* device, ID3D11DeviceContext* context);

    void Line(const DirectX::XMFLOAT3& a, const DirectX::XMFLOAT3& b, const DirectX::XMFLOAT4& color);
    void Axes(float length);                                      // X red, Y green, Z blue
    void Grid(int halfCells, float cellSize, float z = -0.001f);  // slightly below z=0 so axes win depth test

    // Uploads queued lines, draws them, and clears the queue.
    void Flush(DirectX::FXMMATRIX viewProj);

private:
    struct Vertex
    {
        DirectX::XMFLOAT3 pos;
        DirectX::XMFLOAT4 color;
    };

    template <typename T>
    using ComPtr = Microsoft::WRL::ComPtr<T>;

    static constexpr UINT kMaxVertices = 1u << 16;

    ID3D11DeviceContext* m_context = nullptr;   // not owned
    ComPtr<ID3D11VertexShader> m_vs;
    ComPtr<ID3D11PixelShader>  m_ps;
    ComPtr<ID3D11InputLayout>  m_layout;
    ComPtr<ID3D11Buffer>       m_vertexBuffer;
    ComPtr<ID3D11Buffer>       m_constantBuffer;
    std::vector<Vertex>        m_vertices;
};