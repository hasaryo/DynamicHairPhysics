// Dynamic Hair Physics: moves a hair mesh with the strands that were found in it, and keeps it out of the body and armor. Strands are
// lines without a thickness; the mesh around them would still dip into what they lie on.

struct Vertex
{
    float3 rest;      // in head space
    float  fromRoot;  // units along the strand it hangs on the most
};

struct Hold  // on a strand. EACH for every vertex, the strongest first
{
    float3 offset;  // from there, as the hair rests: in head space
    float  weight;
    uint   before;  // the point before it, counted through all strands
    float  share;   // of the way to the next one
    uint   strand;
    float  at;      // in points from the root
};
#define EACH 8

struct Edge  // to a vertex beside it. BESIDE for every vertex
{
    uint  other;  // 0xffffffff: none
    float most;   // units: it should not get longer
};
#define BESIDE 8

cbuffer MeshSkin : register(b0)
{
    float4 g_HeadTurn;     // from head space to that of the simulation, whose origin is the head, too
    float3 g_Origin;       // of the field
    float  g_CellSize;     // 0: there is nothing to keep out of
    float3 g_Cells;
    float  g_Margin;       // units the mesh keeps, where it was not closer all along
    float3 g_ScalpCenter;  // in head space
    uint   g_VertexCount;
    uint   g_PointsPerStrand;
    uint   g_MovingCount;  // the vertices from there on stay with the head
    uint2  g_Pad;
};

StructuredBuffer<Vertex> g_Vertices : register(t0);
StructuredBuffer<Hold>   g_Holds : register(t1);
StructuredBuffer<float4> g_Points : register(t2);
StructuredBuffer<float4> g_Frames : register(t3);   // how the segment that leads to each point is turned from how it rests
StructuredBuffer<float>  g_Visible : register(t4);  // of each strand, in points: from there on it is tucked into armor
Texture3D<float2>        g_Field : register(t5);
StructuredBuffer<Edge>   g_Beside : register(t6);
StructuredBuffer<float4> g_Before : register(t7);
SamplerState             g_FieldSampler : register(s0);

RWStructuredBuffer<float>  g_Gaps : register(u0);
RWStructuredBuffer<float4> g_Moved : register(u1);  // as the simulation has it; w: 0..1, how much of the vertex is not tucked into armor

float3 Turn(float4 q, float3 v)
{
    float3 t = 2 * cross(q.xyz, v);
    return v + q.w * t + cross(q.xyz, t);
}

// To armor and body, below 0 inside.
float Distance(float3 at)
{
    float3 cell = (at - g_Origin) / g_CellSize;
    if (any(cell < 0) || any(cell > g_Cells - 1))
        return 1e10f;
    return g_Field.SampleLevel(g_FieldSampler, (cell + 0.5f) / g_Cells, 0).x;
}

float3 Facing(float3 at)
{
    float  h = 0.5f * g_CellSize;
    float3 slope = float3(Distance(at + float3(h, 0, 0)) - Distance(at - float3(h, 0, 0)),
                          Distance(at + float3(0, h, 0)) - Distance(at - float3(0, h, 0)),
                          Distance(at + float3(0, 0, h)) - Distance(at - float3(0, 0, h)));
    float steepness = length(slope);
    return steepness > 1e-4f && steepness < 1e6f ? slope / steepness : 0;
}

// How far each vertex keeps from the body, as strands do (MeasureRestMargins in TressFXSDFCollision.hlsl): hair that was made closer to
// the skin than the margin stays there instead of puffing out, and only the root may be under it. Away from the head the author saw no
// armor, so there it keeps all of it.
#define ROOT_LENGTH  2.5f
#define SCALP_RADIUS 9.6f
#define DEEPEST_ROOT 0.3f
[numthreads(64, 1, 1)]
void MeasureMeshGaps(uint3 id : SV_DispatchThreadID)
{
    if (id.x >= g_MovingCount)
        return;
    Vertex v = g_Vertices[id.x];
    float  now = g_CellSize > 0 ? Distance(Turn(g_HeadTurn, v.rest)) : 1e10f;
    float  lowest = lerp(-DEEPEST_ROOT, min(0.1f, g_Margin), saturate(v.fromRoot / ROOT_LENGTH));
    float  offHead = saturate((length(v.rest - g_ScalpCenter) - SCALP_RADIUS) / 2) * saturate(v.fromRoot / ROOT_LENGTH - 1);
    g_Gaps[id.x] = lerp(clamp(now, lowest, g_Margin), g_Margin, offHead);
}

[numthreads(64, 1, 1)]
void SkinMesh(uint3 id : SV_DispatchThreadID)
{
    if (id.x >= g_VertexCount)
        return;
    if (id.x >= g_MovingCount)
    {
        g_Moved[id.x] = float4(Turn(g_HeadTurn, g_Vertices[id.x].rest), 1);
        return;
    }
    float3 at = 0;
    float  shows = 0;
    [loop]
    for (uint k = 0; k < EACH; ++k)
    {
        Hold on = g_Holds[id.x * EACH + k];
        if (on.weight <= 0)
            break;
        // Frames belong to the middle of each segment. In between, the hair turns from one to the other.
        float  middle = on.share + 0.5f;
        uint   first = on.before + (uint)middle;
        float4 from = g_Frames[first];
        float4 to = g_Frames[min(first + 1, (on.strand + 1) * g_PointsPerStrand - 1)];
        float4 turn = normalize(lerp(from, dot(from, to) < 0 ? -to : to, frac(middle)));
        at += on.weight * (lerp(g_Points[on.before].xyz, g_Points[on.before + 1].xyz, on.share) + Turn(turn, on.offset));
        shows += on.weight * saturate(g_Visible[on.strand] - on.at + 1);
    }
    g_Moved[id.x] = float4(at, shows);
}

// Where strands beside each other part, the mesh between them would be drawn out like rubber.
[numthreads(64, 1, 1)]
void KeepMeshTogether(uint3 id : SV_DispatchThreadID)
{
    if (id.x >= g_VertexCount)
        return;
    float4 at = g_Before[id.x];
    if (id.x < g_MovingCount)
    {
        float3 pull = 0;
        float  count = 0;
        [loop]
        for (uint k = 0; k < BESIDE; ++k)
        {
            Edge edge = g_Beside[id.x * BESIDE + k];
            if (edge.other == 0xffffffff)
                break;
            float3 way = g_Before[edge.other].xyz - at.xyz;
            float  far = length(way);
            if (far > edge.most)
            {
                pull += way * ((1 - edge.most / far) * (edge.other < g_MovingCount ? 0.5f : 1));
                count += 1;
            }
        }
        at.xyz += pull / max(count, 1);
    }
    g_Moved[id.x] = at;
}

// Out of body and armor, and into head space. w: units from them, for whoever checks.
#define ROUNDS 2
[numthreads(64, 1, 1)]
void FinishMesh(uint3 id : SV_DispatchThreadID)
{
    if (id.x >= g_MovingCount)
        return;
    float3 at = g_Before[id.x].xyz;
    float  shows = g_Before[id.x].w;
    if (g_CellSize > 0)
    {
        [loop]
        for (uint round = 0; round < ROUNDS; ++round)
        {
            float into = g_Gaps[id.x] - Distance(at);
            if (into <= 0)
                break;
            at += Facing(at) * (min(into, 2 * g_CellSize) * shows);
        }
    }
    g_Moved[id.x] = float4(Turn(float4(-g_HeadTurn.xyz, g_HeadTurn.w), at), g_CellSize > 0 ? Distance(at) : 1e10f);
}
