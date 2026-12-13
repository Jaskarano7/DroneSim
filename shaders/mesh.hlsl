cbuffer PerFrame : register(b0)
{
    float4x4 gViewProj;
    float3 gLightDir; // direction the light travels (world space, normalised)
    float _pad0;
};

cbuffer PerObject : register(b1)
{
    float4x4 gWorld;
    float4 gColor;
};

struct VSIn
{
    float3 pos : POSITION;
    float3 normal : NORMAL;
};

struct VSOut
{
    float4 pos : SV_POSITION;
    float3 normalW : NORMAL;
};

VSOut VSMain(VSIn i)
{
    VSOut o;
    float4 worldPos = mul(float4(i.pos, 1.0f), gWorld);
    o.pos = mul(worldPos, gViewProj);
    // Valid for rotation + uniform scale. Non-uniform scale needs the inverse-transpose.
    o.normalW = mul(i.normal, (float3x3) gWorld);
    return o;
}

float4 PSMain(VSOut i) : SV_TARGET
{
    float3 n = normalize(i.normalW);
    float ndotl = saturate(dot(n, -gLightDir));
    float ambient = 0.25f;
    float3 lit = gColor.rgb * (ambient + (1.0f - ambient) * ndotl);
    return float4(lit, gColor.a);
}