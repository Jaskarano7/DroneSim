#pragma once
#include "graphics/Mesh.h"
#include <d3d11.h>
#include <DirectXMath.h>
#include <wrl/client.h>

class MeshRenderer
{
public:
	MeshRenderer(ID3D11Device* device, ID3D11DeviceContext* context);

	// Call once per frame before any Draw().
	void BeginFrame(DirectX::FXMMATRIX viewProj, const DirectX::XMFLOAT3& lightDirection);

	void Draw(const Mesh& mesh, DirectX::FXMMATRIX world, const DirectX::XMFLOAT4& color);

private:
	struct PerFrameCB
	{
		DirectX::XMFLOAT4X4 viewProj;
		DirectX::XMFLOAT3   lightDir;
		float               pad = 0.0f;
	};
	struct PerObjectCB
	{
		DirectX::XMFLOAT4X4 world;
		DirectX::XMFLOAT4   color;
	};

	ID3D11DeviceContext* m_context = nullptr;

	Microsoft::WRL::ComPtr<ID3D11VertexShader>      m_vs;
	Microsoft::WRL::ComPtr<ID3D11PixelShader>       m_ps;
	Microsoft::WRL::ComPtr<ID3D11InputLayout>       m_layout;
	Microsoft::WRL::ComPtr<ID3D11Buffer>            m_perFrameCB;
	Microsoft::WRL::ComPtr<ID3D11Buffer>            m_perObjectCB;
	Microsoft::WRL::ComPtr<ID3D11RasterizerState>   m_raster;
	Microsoft::WRL::ComPtr<ID3D11DepthStencilState> m_depth;
};