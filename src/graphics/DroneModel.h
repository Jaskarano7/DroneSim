#pragma once
#include "graphics/Mesh.h"
#include "graphics/MeshRenderer.h"

// Visual-only Quad-X model built from boxes and discs.
// Body frame: X forward, Y left, Z up (same as the world frame). SI units (metres).
// It knows nothing about simulation state: the caller supplies the body-to-world matrix.
class DroneModel
{
public:
    explicit DroneModel(ID3D11Device* device);

    void Draw(MeshRenderer& renderer, DirectX::FXMMATRIX bodyToWorld) const;

private:
    Mesh m_body;
    Mesh m_nose;
    Mesh m_arm;
    Mesh m_motor;
};