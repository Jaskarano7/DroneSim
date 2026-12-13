#include "graphics/Mesh.h"
#include "graphics/D3DUtil.h"

using namespace DirectX;

MeshData MakeBoxData(float hx, float hy, float hz)
{
	MeshData m;

	// Each face: outward normal, and two in-plane axes (u, v) with u x v = normal (right-handed),
	// so the quad corners (-u-v, +u-v, +u+v, -u+v) run counter-clockwise seen from outside.
	struct Face { XMFLOAT3 n, u, v; };
	const Face faces[6] =
	{
		{ { 1, 0, 0 },{ 0, 1, 0 },{ 0, 0, 1 } },   // +X
		{ { -1, 0, 0 },{ 0, 0, 1 },{ 0, 1, 0 } },   // -X
		{ { 0, 1, 0 },{ 0, 0, 1 },{ 1, 0, 0 } },   // +Y
		{ { 0,-1, 0 },{ 1, 0, 0 },{ 0, 0, 1 } },   // -Y
		{ { 0, 0, 1 },{ 1, 0, 0 },{ 0, 1, 0 } },   // +Z
		{ { 0, 0,-1 },{ 0, 1, 0 },{ 1, 0, 0 } },   // -Z
	};
	const XMFLOAT3 h = { hx, hy, hz };

	for (const Face& f : faces)
	{
		const uint32_t base = static_cast<uint32_t>(m.vertices.size());
		const float sx[4] = { -1,  1, 1, -1 };
		const float sy[4] = { -1, -1, 1,  1 };

		for (int k = 0; k < 4; ++k)
		{
			MeshVertex v;
			v.position.x = (f.n.x + sx[k] * f.u.x + sy[k] * f.v.x) * h.x;
			v.position.y = (f.n.y + sx[k] * f.u.y + sy[k] * f.v.y) * h.y;
			v.position.z = (f.n.z + sx[k] * f.u.z + sy[k] * f.v.z) * h.z;
			v.normal = f.n;
			m.vertices.push_back(v);
		}
		const uint32_t idx[6] = { 0, 1, 2, 0, 2, 3 };
		for (uint32_t i : idx) m.indices.push_back(base + i);
	}
	return m;
}

MeshData MakeCylinderData(float radius, float halfHeight, int segments)
{
	MeshData m;

	for (int i = 0; i < segments; ++i)
	{
		const float a0 = XM_2PI * static_cast<float>(i) / segments;
		const float a1 = XM_2PI * static_cast<float>(i + 1) / segments;
		const float c0 = cosf(a0), s0 = sinf(a0);
		const float c1 = cosf(a1), s1 = sinf(a1);

		// Side quad: tangent (increasing angle) x up = outward normal, so this winds CCW from outside.
		uint32_t base = static_cast<uint32_t>(m.vertices.size());
		m.vertices.push_back({ { radius * c0, radius * s0, -halfHeight },{ c0, s0, 0 } });
		m.vertices.push_back({ { radius * c1, radius * s1, -halfHeight },{ c1, s1, 0 } });
		m.vertices.push_back({ { radius * c1, radius * s1,  halfHeight },{ c1, s1, 0 } });
		m.vertices.push_back({ { radius * c0, radius * s0,  halfHeight },{ c0, s0, 0 } });
		const uint32_t side[6] = { 0, 1, 2, 0, 2, 3 };
		for (uint32_t k : side) m.indices.push_back(base + k);

		// Top cap (+Z): CCW seen from above.
		base = static_cast<uint32_t>(m.vertices.size());
		m.vertices.push_back({ { 0, 0, halfHeight },{ 0, 0, 1 } });
		m.vertices.push_back({ { radius * c0, radius * s0, halfHeight },{ 0, 0, 1 } });
		m.vertices.push_back({ { radius * c1, radius * s1, halfHeight },{ 0, 0, 1 } });
		m.indices.insert(m.indices.end(), { base, base + 1, base + 2 });

		// Bottom cap (-Z): order reversed so it is CCW seen from below.
		base = static_cast<uint32_t>(m.vertices.size());
		m.vertices.push_back({ { 0, 0, -halfHeight },{ 0, 0, -1 } });
		m.vertices.push_back({ { radius * c0, radius * s0, -halfHeight },{ 0, 0, -1 } });
		m.vertices.push_back({ { radius * c1, radius * s1, -halfHeight },{ 0, 0, -1 } });
		m.indices.insert(m.indices.end(), { base, base + 2, base + 1 });
	}
	return m;
}

Mesh::Mesh(ID3D11Device* device, const MeshData& data)
{
	m_indexCount = static_cast<UINT>(data.indices.size());

	D3D11_BUFFER_DESC vbd = {};
	vbd.ByteWidth = static_cast<UINT>(data.vertices.size() * sizeof(MeshVertex));
	vbd.Usage = D3D11_USAGE_IMMUTABLE;
	vbd.BindFlags = D3D11_BIND_VERTEX_BUFFER;
	D3D11_SUBRESOURCE_DATA vsd = { data.vertices.data(), 0, 0 };
	ThrowIfFailed(device->CreateBuffer(&vbd, &vsd, &m_vb), "CreateBuffer (mesh vertex)");

	D3D11_BUFFER_DESC ibd = {};
	ibd.ByteWidth = static_cast<UINT>(data.indices.size() * sizeof(uint32_t));
	ibd.Usage = D3D11_USAGE_IMMUTABLE;
	ibd.BindFlags = D3D11_BIND_INDEX_BUFFER;
	D3D11_SUBRESOURCE_DATA isd = { data.indices.data(), 0, 0 };
	ThrowIfFailed(device->CreateBuffer(&ibd, &isd, &m_ib), "CreateBuffer (mesh index)");
}