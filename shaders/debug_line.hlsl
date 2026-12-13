cbuffer PerFrame : register(b0)
{
    float4x4 gViewProj;
};

struct VSIn
{
    float3 pos : POSITION;
    float4 color : COLOR;
};

struct VSOut
{
    float4 pos : SV_POSITION;
    float4 color : COLOR;
};

VSOut VSMain(VSIn i)
{
    VSOut o;
    o.pos = mul(float4(i.pos, 1.0f), gViewProj);
    o.color = i.color;
    return o;
}

float4 PSMain(VSOut i) : SV_TARGET
{
    return i.color;
}