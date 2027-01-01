// From StrandHair (see NOTICE.txt).
// Skins the actor's body and armor on the GPU, into the space the hair is simulated in. The result is what
// TressFXSDFCollision.hlsl turns into a signed distance field.

struct StandardVertex
{
    float4 position;
    float4 normal;
};

struct ColliderVertex
{
    float3 position;
    uint   bones;      // four indices into this mesh's bones, 8 bits each
    float3 weights;    // of the first three; all four come to 1
    uint   firstBone;  // of this mesh in g_Bones, in matrices
};

cbuffer SkinCollider : register(b0)
{
    uint  g_VertexCount;
    uint3 g_Pad;
};

StructuredBuffer<ColliderVertex>   g_Vertices : register(t0);
StructuredBuffer<float4>           g_Bones : register(t1);  // three rows per bone: skin space to simulation space
RWStructuredBuffer<StandardVertex> g_Skinned : register(u0);

[numthreads(64, 1, 1)]
void SkinCollider(uint3 id : SV_DispatchThreadID)
{
    if (id.x >= g_VertexCount)
        return;

    ColliderVertex v = g_Vertices[id.x];
    float4 weights = float4(v.weights, 1 - v.weights.x - v.weights.y - v.weights.z);
    float4 position = float4(v.position, 1);
    float3 skinned = 0;
    for (uint i = 0; i < 4; ++i)
    {
        float weight = weights[i];
        if (weight <= 1e-5)
            continue;
        uint bone = (v.firstBone + ((v.bones >> (8 * i)) & 0xFF)) * 3;
        skinned += weight * float3(dot(g_Bones[bone], position), dot(g_Bones[bone + 1], position), dot(g_Bones[bone + 2], position));
    }

    StandardVertex result;
    result.position = float4(skinned, 1);
    result.normal = 0;
    g_Skinned[id.x] = result;
}
