#include "graphics/MeshRenderer.h"
#include "graphics/D3DUtil.h"
#include "graphics/Shader.h"

#include <cstring>

using namespace DirectX;
using Microsoft::WRL::ComPtr;

namespace
{
	ComPtr<ID3D11Buffer> MakeDynamicCB(ID3D11Device* device, UINT size)
	{
		D3D11_BUFFER_DESC d = {};
		d.ByteWidth = (size + 15u) & ~15u;   // constant buffers must be a multiple of 16 bytes
		d.Usage = D3D11_USAGE_DYNAMIC;
		d.BindFlags = D3D11_BIND_CONSTANT_BUFFER;
		d.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
		ComPtr<ID3D11Buffer> b;
		ThrowIfFailed(device->CreateBuffer(&d, nullptr, &b), "CreateBuffer (constant)");
		return b;
	}

	template <typename T>
	void UploadCB(ID3D11DeviceContext* ctx, ID3D11Buffer* buf, const T& data)
	{
		D3D11_MAPPED_SUBRESOURCE m = {};
		ThrowIfFailed(ctx->Map(buf, 0, D3D11_MAP_WRITE_DISCARD, 0, &m), "Map constant buffer");
		std::memcpy(m.pData, &data, sizeof(T));
		ctx->Unmap(buf, 0);
	}
}

MeshRenderer::MeshRenderer(ID3D11Device* device, ID3D11DeviceContext* context)
	: m_context(context)
{
	ComPtr<ID3DBlob> vsBlob = CompileShaderFromFile(L"mesh.hlsl", "VSMain", "vs_5_0");
	ComPtr<ID3DBlob> psBlob = CompileShaderFromFile(L"mesh.hlsl", "PSMain", "ps_5_0");

	ThrowIfFailed(device->CreateVertexShader(vsBlob->GetBufferPointer(), vsBlob->GetBufferSize(), nullptr, &m_vs),
		"CreateVertexShader (mesh)");
	ThrowIfFailed(device->CreatePixelShader(psBlob->GetBufferPointer(), psBlob->GetBufferSize(), nullptr, &m_ps),
		"CreatePixelShader (mesh)");

	const D3D11_INPUT_ELEMENT_DESC layout[] =
	{
		{ "POSITION", 0, DXGI_FORMAT_R32G32B32_FLOAT, 0, 0,  D3D11_INPUT_PER_VERTEX_DATA, 0 },
		{ "NORMAL",   0, DXGI_FORMAT_R32G32B32_FLOAT, 0, 12, D3D11_INPUT_PER_VERTEX_DATA, 0 },
	};
	ThrowIfFailed(device->CreateInputLayout(layout, 2, vsBlob->GetBufferPointer(), vsBlob->GetBufferSize(), &m_layout),
		"CreateInputLayout (mesh)");

	m_perFrameCB = MakeDynamicCB(device, sizeof(PerFrameCB));
	m_perObjectCB = MakeDynamicCB(device, sizeof(PerObjectCB));

	// Right-handed matrices produce counter-clockwise front faces.
	D3D11_RASTERIZER_DESC rd = {};
	rd.FillMode = D3D11_FILL_SOLID;
	rd.CullMode = D3D11_CULL_BACK;
	rd.FrontCounterClockwise = TRUE;
	rd.DepthClipEnable = TRUE;
	ThrowIfFailed(device->CreateRasterizerState(&rd, &m_raster), "CreateRasterizerState");

	D3D11_DEPTH_STENCIL_DESC dd = {};
	dd.DepthEnable = TRUE;
	dd.DepthWriteMask = D3D11_DEPTH_WRITE_MASK_ALL;
	dd.DepthFunc = D3D11_COMPARISON_LESS;
	ThrowIfFailed(device->CreateDepthStencilState(&dd, &m_depth), "CreateDepthStencilState");
}

void MeshRenderer::BeginFrame(FXMMATRIX viewProj, const XMFLOAT3& lightDirection)
{
	PerFrameCB cb;
	XMStoreFloat4x4(&cb.viewProj, XMMatrixTranspose(viewProj));
	XMStoreFloat3(&cb.lightDir, XMVector3Normalize(XMLoadFloat3(&lightDirection)));
	UploadCB(m_context, m_perFrameCB.Get(), cb);
}

void MeshRenderer::Draw(const Mesh& mesh, FXMMATRIX world, const XMFLOAT4& color)
{
	PerObjectCB cb;
	XMStoreFloat4x4(&cb.world, XMMatrixTranspose(world));
	cb.color = color;
	UploadCB(m_context, m_perObjectCB.Get(), cb);

	ID3D11Buffer* cbs[2] = { m_perFrameCB.Get(), m_perObjectCB.Get() };
	const UINT stride = sizeof(MeshVertex);
	const UINT offset = 0;
	ID3D11Buffer* vb = mesh.VertexBuffer();

	m_context->IASetInputLayout(m_layout.Get());
	m_context->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
	m_context->IASetVertexBuffers(0, 1, &vb, &stride, &offset);
	m_context->IASetIndexBuffer(mesh.IndexBuffer(), DXGI_FORMAT_R32_UINT, 0);

	m_context->VSSetShader(m_vs.Get(), nullptr, 0);
	m_context->VSSetConstantBuffers(0, 2, cbs);
	m_context->PSSetShader(m_ps.Get(), nullptr, 0);
	m_context->PSSetConstantBuffers(0, 2, cbs);

	m_context->RSSetState(m_raster.Get());
	m_context->OMSetDepthStencilState(m_depth.Get(), 0);

	m_context->DrawIndexed(mesh.IndexCount(), 0, 0);
}