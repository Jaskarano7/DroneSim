#include "graphics/DebugDraw.h"
#include "graphics/D3DUtil.h"

#include <d3dcompiler.h>

#include <algorithm>
#include <cstring>

namespace
{
    const char* kShaderSource = R"hlsl(
cbuffer Frame : register(b0)
{
    float4x4 viewProj;
};

struct VSIn  { float3 pos : POSITION; float4 col : COLOR; };
struct VSOut { float4 pos : SV_POSITION; float4 col : COLOR; };

VSOut VSMain(VSIn i)
{
    VSOut o;
    o.pos = mul(float4(i.pos, 1.0), viewProj);
    o.col = i.col;
    return o;
}

float4 PSMain(VSOut i) : SV_Target
{
    return i.col;
}
)hlsl";

    Microsoft::WRL::ComPtr<ID3DBlob> Compile(const char* entry, const char* target)
    {
        UINT flags = D3DCOMPILE_ENABLE_STRICTNESS;
#ifdef _DEBUG
        flags |= D3DCOMPILE_DEBUG | D3DCOMPILE_SKIP_OPTIMIZATION;
#endif
        Microsoft::WRL::ComPtr<ID3DBlob> code, errors;
        HRESULT hr = D3DCompile(kShaderSource, strlen(kShaderSource), "DebugDraw",
            nullptr, nullptr, entry, target, flags, 0, &code, &errors);
        if (FAILED(hr))
        {
            std::string msg = "Shader compile failed: ";
            if (errors)
                msg += static_cast<const char*>(errors->GetBufferPointer());
            throw std::runtime_error(msg);
        }
        return code;
    }
}

DebugDraw::DebugDraw(ID3D11Device* device, ID3D11DeviceContext* context)
    : m_context(context)
{
    auto vsCode = Compile("VSMain", "vs_5_0");
    auto psCode = Compile("PSMain", "ps_5_0");

    ThrowIfFailed(device->CreateVertexShader(vsCode->GetBufferPointer(), vsCode->GetBufferSize(), nullptr, &m_vs),
        "CreateVertexShader");
    ThrowIfFailed(device->CreatePixelShader(psCode->GetBufferPointer(), psCode->GetBufferSize(), nullptr, &m_ps),
        "CreatePixelShader");

    const D3D11_INPUT_ELEMENT_DESC layout[] =
    {
        { "POSITION", 0, DXGI_FORMAT_R32G32B32_FLOAT,    0, 0,  D3D11_INPUT_PER_VERTEX_DATA, 0 },
        { "COLOR",    0, DXGI_FORMAT_R32G32B32A32_FLOAT, 0, 12, D3D11_INPUT_PER_VERTEX_DATA, 0 },
    };
    ThrowIfFailed(device->CreateInputLayout(layout, 2, vsCode->GetBufferPointer(), vsCode->GetBufferSize(), &m_layout),
        "CreateInputLayout");

    D3D11_BUFFER_DESC vbDesc = {};
    vbDesc.ByteWidth = kMaxVertices * sizeof(Vertex);
    vbDesc.Usage = D3D11_USAGE_DYNAMIC;
    vbDesc.BindFlags = D3D11_BIND_VERTEX_BUFFER;
    vbDesc.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
    ThrowIfFailed(device->CreateBuffer(&vbDesc, nullptr, &m_vertexBuffer), "CreateBuffer (vertex)");

    D3D11_BUFFER_DESC cbDesc = {};
    cbDesc.ByteWidth = sizeof(DirectX::XMFLOAT4X4);
    cbDesc.Usage = D3D11_USAGE_DYNAMIC;
    cbDesc.BindFlags = D3D11_BIND_CONSTANT_BUFFER;
    cbDesc.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
    ThrowIfFailed(device->CreateBuffer(&cbDesc, nullptr, &m_constantBuffer), "CreateBuffer (constant)");

    m_vertices.reserve(4096);
}

void DebugDraw::Line(const DirectX::XMFLOAT3& a, const DirectX::XMFLOAT3& b, const DirectX::XMFLOAT4& color)
{
    if (m_vertices.size() + 2 > kMaxVertices)
        return;   // queue full; drop extra lines
    m_vertices.push_back({ a, color });
    m_vertices.push_back({ b, color });
}

void DebugDraw::Axes(float length)
{
    Line({ 0, 0, 0 }, { length, 0, 0 }, { 1.0f, 0.2f, 0.2f, 1.0f });   // X red
    Line({ 0, 0, 0 }, { 0, length, 0 }, { 0.2f, 1.0f, 0.2f, 1.0f });   // Y green
    Line({ 0, 0, 0 }, { 0, 0, length }, { 0.3f, 0.5f, 1.0f, 1.0f });   // Z blue
}

void DebugDraw::Grid(int halfCells, float cellSize, float z)
{
    const float extent = halfCells * cellSize;
    const DirectX::XMFLOAT4 color = { 0.35f, 0.38f, 0.45f, 1.0f };

    for (int i = -halfCells; i <= halfCells; ++i)
    {
        const float p = i * cellSize;
        Line({ -extent, p, z }, { extent, p, z }, color);   // lines parallel to X
        Line({ p, -extent, z }, { p, extent, z }, color);   // lines parallel to Y
    }
}

void DebugDraw::Flush(DirectX::FXMMATRIX viewProj)
{
    if (m_vertices.empty())
        return;

    D3D11_MAPPED_SUBRESOURCE mapped = {};

    // Upload vertices.
    ThrowIfFailed(m_context->Map(m_vertexBuffer.Get(), 0, D3D11_MAP_WRITE_DISCARD, 0, &mapped), "Map vertex buffer");
    std::memcpy(mapped.pData, m_vertices.data(), m_vertices.size() * sizeof(Vertex));
    m_context->Unmap(m_vertexBuffer.Get(), 0);

    // Upload the matrix. DirectXMath is row-major; HLSL reads column-major, so transpose.
    ThrowIfFailed(m_context->Map(m_constantBuffer.Get(), 0, D3D11_MAP_WRITE_DISCARD, 0, &mapped), "Map constant buffer");
    DirectX::XMStoreFloat4x4(static_cast<DirectX::XMFLOAT4X4*>(mapped.pData),
        DirectX::XMMatrixTranspose(viewProj));
    m_context->Unmap(m_constantBuffer.Get(), 0);

    // Draw.
    const UINT stride = sizeof(Vertex);
    const UINT offset = 0;
    ID3D11Buffer* vb = m_vertexBuffer.Get();
    ID3D11Buffer* cb = m_constantBuffer.Get();

    m_context->IASetInputLayout(m_layout.Get());
    m_context->IASetVertexBuffers(0, 1, &vb, &stride, &offset);
    m_context->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_LINELIST);
    m_context->VSSetShader(m_vs.Get(), nullptr, 0);
    m_context->VSSetConstantBuffers(0, 1, &cb);
    m_context->PSSetShader(m_ps.Get(), nullptr, 0);

    m_context->Draw(static_cast<UINT>(m_vertices.size()), 0);

    m_vertices.clear();
}