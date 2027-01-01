// From StrandHair (see NOTICE.txt).
// Marks the space that belongs to the body and what it wears (Inside.h) in a coarse grid: how full of its points, which came along
// with the bones, each place is, and how deep inside they are. Depth() in TressFXSDFCollision.hlsl reads it.

struct StandardVertex
{
    float4 position;
    float4 normal;
};

cbuffer InsideMarks : register(b0)
{
    float3 g_Origin;
    float  g_CellSize;
    uint   g_First;   // of the points among the skinned vertices
    uint   g_Count;
    float  g_Weight;  // of one, so that together they come to 1 where all of it is inside
    float  g_Unused;
};

StructuredBuffer<StandardVertex> g_Skinned : register(t0);
StructuredBuffer<float>          g_Depths : register(t1);  // units
RWTexture3D<uint>                g_Marks : register(u0);

[numthreads(64, 1, 1)]
void MarkInside(uint3 id : SV_DispatchThreadID)
{
    if (id.x >= g_Count)
        return;
    float3 at = (g_Skinned[g_First + id.x].position.xyz - g_Origin) / g_CellSize;
    int3   low = (int3)floor(at);
    float3 part = at - low;
    float  depth = min(g_Depths[id.x], 15);
    [unroll]
    for (uint i = 0; i < 8; ++i)
    {
        uint3  corner = uint3(i & 1, i >> 1 & 1, i >> 2);
        float3 share = corner ? part : 1 - part;
        // How much of them is in the upper half, that much times how deep in the lower. Past the end nothing is written.
        float weight = share.x * share.y * share.z * g_Weight * 1024;
        InterlockedAdd(g_Marks[(uint3)(low + (int3)corner)], (uint)(weight + 0.5) << 16 | (uint)(weight * depth + 0.5));
    }
}
