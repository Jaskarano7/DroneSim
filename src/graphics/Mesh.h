#pragma once
#include <d3d11.h>
#include <DirectXMath.h>
#include <wrl/client.h>
#include <cstdint>
#include <vector>

struct MeshVertex
{
    DirectX::XMFLOAT3 position;
    DirectX::XMFLOAT3 normal;
};

struct MeshData
{
    std::vector<MeshVertex>  vertices;
    std::vector<uint32_t>    indices;
};

// Axis-aligned box centred on the origin. Half-extents in metres. Counter-clockwise winding
// when viewed from outside, for a right-handed system (pair with FrontCounterClockwise = TRUE).
MeshData MakeBoxData(float halfX, float halfY, float halfZ);

// Cylinder with its axis along Z, centred on the origin. Used for motor/propeller discs.
MeshData MakeCylinderData(float radius, float halfHeight, int segments);

class Mesh
{
public:
    Mesh() = default;
    Mesh(ID3D11Device* device, const MeshData& data);

    ID3D11Buffer* VertexBuffer() const { return m_vb.Get(); }
    ID3D11Buffer* IndexBuffer()  const { return m_ib.Get(); }
    UINT          IndexCount()   const { return m_indexCount; }

private:
    Microsoft::WRL::ComPtr<ID3D11Buffer> m_vb;
    Microsoft::WRL::ComPtr<ID3D11Buffer> m_ib;
    UINT m_indexCount = 0;
};