
//---------------------------------------------------------------------------------------
// Shader code related to simulating hair strands in compute.
//-------------------------------------------------------------------------------------
//
// Copyright (c) 2019 Advanced Micro Devices, Inc. All rights reserved.
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.  IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.
//

//
// Copied from StrandHair 1.0.0 into Dynamic Hair Physics, which moves a mesh with these strands: without what draws strands (follow
// strands).
//
// Changed for StrandHair (Skyrim SE, AE and VR, Direct3D 11). "StrandHair:" says what was added or is done in another way, and
// why. What StrandHair does not use was left out.
//

#ifndef THREAD_GROUP_SIZE
#define THREAD_GROUP_SIZE 64
#endif

#define INITIAL_DISTANCE 1e10f
#define MARGIN g_CellSize
#define GRID_MARGIN int3(1, 1, 1)

struct StandardVertex
{
    float4 position;
    float4 normal;
};

cbuffer ConstBuffer_SDF : register(b0)
{
    //row_major float4x4 g_ModelTransformForHead;
    //row_major float4x4 g_ModelInvTransformForHead;

    float4 g_Origin;
    float g_CellSize;
    int g_NumCellsX;
    int g_NumCellsY;
    int g_NumCellsZ;
    int g_SpreadBy;     // StrandHair: cells. See SpreadSignedDistanceField()
    int g_WhichSpread;  // 1 the first, 2 the last, 0 one between them
    float g_CollisionMargin;
    int g_NumHairVerticesPerStrand;
    int g_NumTotalHairVertices;
    float g_Friction;     // StrandHair: 0 slides freely, 1 sticks (AMD's version always sticks)
    float g_DeepestRest;  // StrandHair: how far inside the body the authored hair may start
    uint g_StrandStride;  // StrandHair: a guide and its follow strands; only guides are simulated

    // StrandHair: takes a point on the body to how far it moves in a step, less what shock propagation gives the hair of that
    // by itself. Friction is against the body, which moves.
    row_major float4x4 g_BodyStep;
    // StrandHair: all of that movement, and how far the origin moved since the step before.
    row_major float4x4 g_BodyMove;
    float3 g_OriginShift;
    float g_Activity;  // 0 standing still, 1 moving about, below 0 getting out of armor before anyone sees it
    float3 g_ScalpCenter;
    uint g_DrawnPerGuide;  // StrandHair: of g_StrandStride. The others need not be right
    // StrandHair: how far g_Pressed goes to what it should be, in a frame. Not at all while the game stands still.
    float g_Pressing;
    uint  g_PlacedPerGuide;  // those that were drawn in the last frame already. The others start out where they belong
    float g_Thickness;       // StrandHair: how much farther from armor the uppermost strands stay than the lowest
    float g_MarkCell;        // StrandHair: units, of g_Marks. 0: there are none
    // StrandHair: the chest: where it is and which way it faces. See Outward()
    float4 g_ChestAt;
    float4 g_ChestRight;
    float4 g_ChestFront;
    float4 g_ChestUp;
    float3 g_HeadAt;    // StrandHair: with the turn after it, from the authored pose to where the head is
    float  g_Tied;      // StrandHair: 1 for hair that is held to the head along its whole length
    float4 g_HeadTurn;
}

// bindsets: 0 -> GenerateSDFLayout
//           1 -> ApplySDFLayout
//           2 -> 

//Actually contains floats; make sure to use asfloat() when accessing. uint is used to allow atomics.
RWStructuredBuffer<uint> g_SignedDistanceField : register(u2);
RWStructuredBuffer<float4> g_HairVertices : register(u0);
RWStructuredBuffer<float4> g_PrevHairVertices : register(u1);  // StrandHair: of guides only, one after the other

// StrandHair: the distance each vertex keeps. Hair that was authored closer to the skin than the margin stays there
// instead of puffing out.
RWStructuredBuffer<float> g_VertexMargins : register(u3);

// StrandHair: per guide, how many of its vertices show. The rest is tucked into armor.
RWStructuredBuffer<float> g_Visible : register(u4);

// StrandHair: per vertex of a guide, where it was left and how eagerly it moves. See Settle().
struct Settling
{
    float3 position;
    float  eagerness;  // 0: nothing known yet
    float3 wish;       // the way it wanted to go in the step before
    float  touching;   // 1 against something, fading after
    float3 facing;     // where the surface under it faces, smoothed
    float  unused;
};
RWStructuredBuffer<Settling> g_Settling : register(u5);

//Triangle input to SDF builder
// StrandHair: the highest bit says that the surface ends at the edge from this corner to the next, the one below it that it ends in
// this corner. See ColliderMesh::rims
#define RIM_EDGE   0x80000000
#define RIM_CORNER 0x40000000
#define INDEX_ONLY 0x3FFFFFFF
// StructuredBuffer<StandardVertex> g_TrimeshVertices;
StructuredBuffer<uint> g_TrimeshVertexIndices : register(t0);
StructuredBuffer<StandardVertex> collMeshVertexPositions : register(t1);  // StrandHair: read-only here

// StrandHair: the field once it is finished. From a texture the card reads the eight cells around a point at once and blends them; from
// AMD's buffer it took eight reads, and most of the time collision needs.
Texture3D<float> g_Field : register(t2);
SamplerState g_FieldSampler : register(s0);
// StrandHair: per guide, whether it lies under (0) or on top (1) of those around it. See Neighbours.h
StructuredBuffer<float> g_Layers : register(t3);
// StrandHair: the same (x), and with the space under hanging hair filled (y). See DrapeSignedDistanceField()
Texture3D<float2> g_Draped : register(t4);
RWTexture3D<float2> g_DrapedOut : register(u7);
static float g_Hangs = 0;  // how much of the second a strand feels
// StrandHair: how much of the space around each of its cells hair cannot get into, and how deep that is. See InsideMarks.hlsl
Texture3D<uint> g_Marks : register(t5);
StructuredBuffer<float4> g_Authored : register(t6);  // StrandHair: as it was combed, guides only
RWTexture3D<float> g_FieldOut : register(u7);

//When building the SDF we want to find the lowest distance at each SDF cell. In order to allow multiple threads to write to the same
//cells, it is necessary to use atomics. However, there is no support for atomics with 32-bit floats so we convert the float into unsigned int
//and use atomic_min() / InterlockedMin() as a workaround.
//
//When used with atomic_min, both FloatFlip2() and FloatFlip3() will store the float with the lowest magnitude.
//The difference is that FloatFlip2() will preper negative values ( InterlockedMin( FloatFlip2(1.0), FloatFlip2(-1.0) ) == -1.0 ),
//while FloatFlip3() prefers positive values (  InterlockedMin( FloatFlip3(1.0), FloatFlip3(-1.0) ) == 1.0 ).
//Using FloatFlip3() seems to result in a SDF with higher quality compared to FloatFlip2().
uint FloatFlip2(float fl)
{
    uint f = asuint(fl);
    return (f << 1) | (f >> 31 ^ 0x00000001);		//Rotate sign bit to least significant and Flip sign bit so that (0 == negative)
}
uint IFloatFlip2(uint f2)
{
    return (f2 >> 1) | (f2 << 31 ^ 0x80000000);
}
uint FloatFlip3(float fl)
{
    uint f = asuint(fl);
    return (f << 1) | (f >> 31);		//Rotate sign bit to least significant
}
uint IFloatFlip3(uint f2)
{
    return (f2 >> 1) | (f2 << 31);
}
// StrandHair: the last bit of the number itself says that no one knows yet which side this is on. Of two that are equally near,
// one that does know counts.
#define UNDECIDED 2

// Get SDF cell index coordinates (x, y and z) from a point position in world space
int3 GetSdfCoordinates(float3 positionInWorld)
{
    float3 sdfPosition = (positionInWorld - g_Origin.xyz) / g_CellSize;
    
    int3 result;
    result.x = (int)sdfPosition.x;
    result.y = (int)sdfPosition.y;
    result.z = (int)sdfPosition.z;
    
    return result;
}

float3 GetSdfCellPosition(int3 gridPosition)
{
    float3 cellCenter = float3(gridPosition.x, gridPosition.y, gridPosition.z) * g_CellSize;
    cellCenter += g_Origin.xyz;
    
    return cellCenter;
}

int GetSdfCellIndex(int3 gridPosition)
{
    int cellsPerLine = g_NumCellsX;
    int cellsPerPlane = g_NumCellsX * g_NumCellsY;

    return cellsPerPlane*gridPosition.z + cellsPerLine*gridPosition.y + gridPosition.x;
}

float DistancePointToEdge2(float3 p, float3 x0, float3 x1, out float3 pointOnEdge)
{
    float3 x10 = x1 - x0;
    
    float t = dot(x1 - p, x10) / dot(x10, x10);
    t = max( 0.0f, min(t, 1.0f) );
    
    pointOnEdge = (t*x0 + (1.0f - t)*x1);
    
    float3 a = p - pointOnEdge;
    float d = length(a);
    float3 n = a / (d + 1e-30f);

    return d;
}

float DistancePointToEdge(float3 p, float3 x0, float3 x1, out float3 n)
{
    float3 x10 = x1 - x0;

    float t = dot(x1 - p, x10) / dot(x10, x10);
    t = max(0.0f, min(t, 1.0f));

    float3 a = p - (t*x0 + (1.0f - t)*x1);
    float d = length(a);
    n = a / (d + 1e-30f);

    return d;
}

// Check if p is in the positive or negative side of triangle (x0, x1, x2)
// Positive side is where the normal vector of triangle ( (x1-x0) x (x2-x0) ) is pointing to.
// StrandHair: rims: per corner, whether the surface ends there (y) and at the edge from there to the next (x).
// undecided: past such an end. See IsInside()
float SignedDistancePointToTriangle(float3 p, float3 x0, float3 x1, float3 x2, bool3 rimEdges, bool3 rimCorners, out bool undecided)
{
    float d = 0;
    bool  rim = false;
    float3 x02 = x0 - x2;
    float l0 = length(x02) + 1e-30f;
    x02 = x02 / l0;
    float3 x12 = x1 - x2;
    float l1 = dot(x12, x02);
    x12 = x12 - l1*x02;
    float l2 = length(x12) + 1e-30f;
    x12 = x12 / l2;
    float3 px2 = p - x2;

    float b = dot(x12, px2) / l2;
    float a = (dot(x02, px2) - l1*b) / l0;
    float c = 1 - a - b;

    // normal vector of triangle. Don't need to normalize this yet.
    float3 nTri = cross((x1 - x0), (x2 - x0));
    float3 n;

    float tol = 1e-8f;

    if (a >= -tol && b >= -tol && c >= -tol)
    {
        n = p - (a*x0 + b*x1 + c*x2);
        d = length(n);

        float3 n1 = n / d;
        float3 n2 = nTri / (length(nTri) + 1e-30f);		// if d == 0

        n = (d > 0) ? n1 : n2;
    }
    else
    {
        float3 n_12;
        float3 n_02;
        d = DistancePointToEdge(p, x0, x1, n);

        float d12 = DistancePointToEdge(p, x1, x2, n_12);
        float d02 = DistancePointToEdge(p, x0, x2, n_02);

        d = min(d, d12);
        d = min(d, d02);

        n = (d == d12) ? n_12 : n;
        n = (d == d02) ? n_02 : n;

        float3 nearest = p - n * d;
        float3 corners = float3(distance(nearest, x0), distance(nearest, x1), distance(nearest, x2));
        rim = any(corners < 1e-3f && rimCorners) || (all(corners >= 1e-3f) && (d == d02 ? rimEdges.z : d == d12 ? rimEdges.y : rimEdges.x));
    }

    // StrandHair: at an edge or a corner several triangles are equally near and may disagree about which side this is. The one
    // that is seen most from the front is right. AMD's version left it to rounding, so the sign flickered from frame to frame.
    float facing = dot(p - x0, nTri);
    float seen = abs(dot(n, nTri)) / (length(nTri) + 1e-30f);
    d *= 1 + 0.002f * (1 - seen);
    // StrandHair: past a rim there is nothing to be behind of. By the triangle's plane alone, armor went on from the rim of a collar
    // straight up into the air, and hair ended there as at a wall. The seam to a neighbour that does not quite meet it is no rim.
    undecided = facing < 0.f && rim && seen < 0.985f;
    d = facing < 0.f && !undecided ? -d : d;

    return d;
}


float SignedDistancePointToTriangle2(float3 p, float3 x0, float3 x1, float3 x2,
                                    float3 vertexNormal0, float3 vertexNormal1, float3 vertexNormal2,
                                    float3 edgeNormal01, float3 edgeNormal12, float3 edgeNormal20)
{
    float d = 0;
    float3 x02 = x0 - x2;
    float l0 = length(x02) + 1e-30f;
    x02 = x02 / l0;
    float3 x12 = x1 - x2;
    float l1 = dot(x12, x02);
    x12 = x12 - l1*x02;
    float l2 = length(x12) + 1e-30f;
    x12 = x12 / l2;
    float3 px2 = p - x2;

    float b = dot(x12, px2) / l2;
    float a = ( dot(x02, px2) - l1*b ) / l0;
    float c = 1 - a - b;

    // normal vector of triangle. Don't need to normalize this yet.
    float3 nTri = cross( (x1 - x0), (x2 - x0) );
    float3 n;

    float tol = 1e-8f;

    //Check if triangle is in the Voronoi face region
    if ( a >= -tol && b >= -tol && c >= -tol )
    {
        n = p - (a*x0 + b*x1 + c*x2);
        d = length(n);

        float3 n1 = n / d;
        float3 n2 = nTri / ( length(nTri) + 1e-30f );		// if d == 0
        
        n = (d > 0) ? n1 : n2;
        d = ( dot(p - x0, nTri) < 0.f ) ? -d : d;
    }
    else
    {
        //Otherwise find the nearest edge/vertex
        float3 normals[6];
        normals[0] = vertexNormal0;
        normals[1] = vertexNormal1;
        normals[2] = vertexNormal2;
        normals[3] = edgeNormal01;
        normals[4] = edgeNormal12;
        normals[5] = edgeNormal20;
        
        float3 nearestPoint[6];
        nearestPoint[0] = x0;
        nearestPoint[1] = x1;
        nearestPoint[2] = x2;
        
        float distances[6];
        distances[0] = length(p - x0);
        distances[1] = length(p - x1);
        distances[2] = length(p - x2);
        distances[3] = DistancePointToEdge2(p, x0, x1, nearestPoint[3]);
        distances[4] = DistancePointToEdge2(p, x1, x2, nearestPoint[4]);
        distances[5] = DistancePointToEdge2(p, x0, x2, nearestPoint[5]);
        
        float minDistance = distances[0];
        for(int i = 1; i < 6; ++i) minDistance = min(minDistance, distances[i]);
        
        float3 pointOnPlane = nearestPoint[0];
        float3 normal = normals[0];
        
        for(int j = 1; j < 6; ++j)
        {
            int isMin = (minDistance == distances[j]);
            
            pointOnPlane = (isMin) ? nearestPoint[j] : pointOnPlane;
            normal = (isMin) ? normals[j] : normal;
        }
        
        d = ( dot(p - pointOnPlane, normal) < 0.f ) ? -minDistance : minDistance;
    }


    return d;
}

// One thread for each cell. 
[numthreads(THREAD_GROUP_SIZE, 1, 1)]
void InitializeSignedDistanceField(uint GIndex : SV_GroupIndex,
                    uint3 GId : SV_GroupID,
                    uint3 DTid : SV_DispatchThreadID)
{
    int numSdfCells = g_NumCellsX * g_NumCellsY * g_NumCellsZ;

    int sdfCellIndex = GId.x * THREAD_GROUP_SIZE + GIndex;
    if(sdfCellIndex >= numSdfCells) return;
    
    g_SignedDistanceField[sdfCellIndex] = FloatFlip3(INITIAL_DISTANCE);
}

int3 GetLocalCellPositionFromIndex(uint localCellIndex, int3 cellsPerDimensionLocal)
{
    uint cellsPerLine = (uint)cellsPerDimensionLocal.x;
    uint cellsPerPlane = (uint)(cellsPerDimensionLocal.x * cellsPerDimensionLocal.y);

    uint numPlanesZ = localCellIndex / cellsPerPlane;
    uint remainder = localCellIndex % cellsPerPlane;
    
    uint numLinesY = remainder / cellsPerLine;
    uint numCellsX = remainder % cellsPerLine;
    
    return int3((int)numCellsX, (int)numLinesY, (int)numPlanesZ);
}

// One thread per each triangle
[numthreads(THREAD_GROUP_SIZE, 1, 1)]
void ConstructSignedDistanceField(uint GIndex : SV_GroupIndex,
    uint3 GId : SV_GroupID,
    uint3 DTid : SV_DispatchThreadID)
{
    int triangleIndex = GId.x * THREAD_GROUP_SIZE + GIndex;

    uint numTriangleIndices, stride;
    g_TrimeshVertexIndices.GetDimensions(numTriangleIndices, stride);
    uint numTriangles = numTriangleIndices / 3;
        
    if (triangleIndex >= (int)numTriangles) 
        return;

    uint3 corners = uint3(g_TrimeshVertexIndices[triangleIndex * 3 + 0], g_TrimeshVertexIndices[triangleIndex * 3 + 1], g_TrimeshVertexIndices[triangleIndex * 3 + 2]);
    bool3 rimEdges = (corners & RIM_EDGE) != 0;
    bool3 rimCorners = (corners & RIM_CORNER) != 0;

    float3 tri0 = collMeshVertexPositions[corners.x & INDEX_ONLY].position.xyz;
    float3 tri1 = collMeshVertexPositions[corners.y & INDEX_ONLY].position.xyz;
    float3 tri2 = collMeshVertexPositions[corners.z & INDEX_ONLY].position.xyz;
        
    float3 aabbMin = min(tri0, min(tri1, tri2)) - float3(MARGIN, MARGIN, MARGIN);
    float3 aabbMax = max(tri0, max(tri1, tri2)) + float3(MARGIN, MARGIN, MARGIN);

    int3 gridMin = GetSdfCoordinates(aabbMin) - GRID_MARGIN;
    int3 gridMax = GetSdfCoordinates(aabbMax) + GRID_MARGIN;

    // StrandHair: most of the body is nowhere near the hair.
    if (any(gridMax < 0) || gridMin.x >= g_NumCellsX || gridMin.y >= g_NumCellsY || gridMin.z >= g_NumCellsZ)
        return;

    gridMin.x = max(0, min(gridMin.x, g_NumCellsX - 1));
    gridMin.y = max(0, min(gridMin.y, g_NumCellsY - 1));
    gridMin.z = max(0, min(gridMin.z, g_NumCellsZ - 1));

    gridMax.x = max(0, min(gridMax.x, g_NumCellsX - 1));
    gridMax.y = max(0, min(gridMax.y, g_NumCellsY - 1));
    gridMax.z = max(0, min(gridMax.z, g_NumCellsZ - 1));

    

    //for (int z = gridMin.z; z <= gridMax.z; ++z)
    //	for (int y = gridMin.y; y <= gridMax.y; ++y)
    //		for (int x = gridMin.x; x <= gridMax.x; ++x)
    //		{
    //			int3 gridCellCoordinate = int3(x, y, z);

    //			int gridCellIndex = GetSdfCellIndex(gridCellCoordinate);
    //			float3 cellPosition = GetSdfCellPosition(gridCellCoordinate);

    //			float distance = SignedDistancePointToTriangle(cellPosition, tri0, tri1, tri2);
    //			//distance -= MARGIN;

    //			uint distanceAsUint = FloatFlip3(distance);
    //			InterlockedMin(g_SignedDistanceField[gridCellIndex], distanceAsUint);
    //		}


    for (int z = gridMin.z; z <= gridMax.z; ++z)
        for (int y = gridMin.y; y <= gridMax.y; ++y)
            for (int x = gridMin.x; x <= gridMax.x; ++x)
            {
                int3 gridCellCoordinate = int3(x, y, z);
                int gridCellIndex = GetSdfCellIndex(gridCellCoordinate);
                float3 cellPosition = GetSdfCellPosition(gridCellCoordinate);

                bool  undecided;
                float distance = SignedDistancePointToTriangle(cellPosition, tri0, tri1, tri2, rimEdges, rimCorners, undecided);
                //distance -= MARGIN;
                uint distanceAsUint = FloatFlip3(distance) & ~UNDECIDED | (undecided ? UNDECIDED : 0);
                InterlockedMin(g_SignedDistanceField[gridCellIndex], distanceAsUint);
            }
}

#define UNKNOWN_DISTANCE 3e4f  // what no surface is that far away. Fits in a half
#define SURE 2  // cells: every triangle writes to all that are this close to it

// StrandHair: how deep a point is in the space that belongs to the body and what it wears, in units. About: half a unit more or less.
// Below 0 in the open, but no less than -0.5. See Inside.h
float Depth(float3 at)
{
    float3 cell = (at - g_Origin.xyz) / g_MarkCell;
    int3   low = (int3)floor(cell);
    float3 part = cell - low;
    float  full = 0;
    float  depth = 0;
    [unroll]
    for (int i = 0; i < 8; ++i)
    {
        int3   corner = int3(i & 1, i >> 1 & 1, i >> 2);
        float3 share = corner ? part : 1 - part;
        uint   marks = g_Marks.Load(int4(low + corner, 0));
        float  weight = share.x * share.y * share.z / 1024;
        full += weight * (marks >> 16);
        depth += weight * (marks & 0xFFFF);
    }
    return depth / max(full, 1) - 0.5f * saturate(1 - full);
}

// One thread per each cell.
[numthreads(4, 4, 4)]
void FinalizeSignedDistanceField(uint3 DTid : SV_DispatchThreadID)
{
    if (any((int3)DTid >= int3(g_NumCellsX, g_NumCellsY, g_NumCellsZ))) return;

    // StrandHair: into the texture.
    uint  nearest = g_SignedDistanceField[GetSdfCellIndex((int3)DTid)];
    float distance = asfloat(IFloatFlip3(nearest));
    // The nearest triangle does not always tell which side this is. Farther away it may not be the nearest one, but only the
    // nearest that got here, and past the end of a surface there is nothing to be behind of. The body itself is open at the neck,
    // and armor under every plate. There it counts what was found when it was put on.
    bool sure = abs(distance) <= SURE * g_CellSize;
    if (g_MarkCell > 0 && (!sure || (nearest & UNDECIDED)))
        distance = Depth(GetSdfCellPosition((int3)DTid)) > 0.5f ? -abs(distance) : abs(distance);
    else if (!sure)
        distance = 2 * UNKNOWN_DISTANCE;
    g_FieldOut[DTid] = clamp(distance, -2 * UNKNOWN_DISTANCE, 2 * UNKNOWN_DISTANCE);
}

int3 Way(int i)
{
    int3 way = 0;
    way[i / 2] = (i & 1) ? 1 : -1;
    return way;
}

// StrandHair: the triangles above only fill the cells next to them. Every run of this takes the distance on to cells g_SpreadBy
// farther away, on both sides, so hair that got deep into the body or under a plate still finds its way out.
// Where the inside ends without a surface, as it does in the opening of a collar, the first run puts one: a step there, from deep
// inside to far outside, would throw hair out again and again as it sinks in. The last one fills what is too narrow for hair, a
// slit between two plates: seen from its walls it is air, but hair that gets in is thrown from one to the other. A unit under where
// that begins, as it is not known better than that.
// It reads one texture and writes another. When it worked in place, some neighbours had changed already and some had not, as
// chance would have it: the field was a different one in each frame, even around someone who did not move.
// One thread per each cell.
[numthreads(4, 4, 4)]
void SpreadSignedDistanceField(uint3 DTid : SV_DispatchThreadID)
{
    int3 cells = int3(g_NumCellsX, g_NumCellsY, g_NumCellsZ);
    int3 at = (int3)DTid;
    if (any(at >= cells)) return;

    float here = g_Field[at];
    float far = abs(here);
    float side = here < 0 ? -1 : 1;
    [unroll]
    for (int i = 0; i < 6; ++i)
    {
        int3 next = at + Way(i) * g_SpreadBy;
        if (any(next < 0) || any(next >= cells))
            continue;
        float there = g_Field[next];
        if (g_WhichSpread == 1 && g_MarkCell > 0 && there * side < 0 && far + abs(there) > 1.01f * g_CellSize)
            far = min(far, max(g_CellSize - abs(there), 0.5f * g_CellSize));
        if (abs(there) + g_SpreadBy * g_CellSize < far)
        {
            far = abs(there) + g_SpreadBy * g_CellSize;
            side = g_MarkCell > 0 ? side : there < 0 ? -1 : 1;
        }
    }
    if (g_WhichSpread == 2 && far >= UNKNOWN_DISTANCE)
        far = (g_MarkCell > 0 ? 8 : 16) * g_CellSize;  // from everything. At least that much, see kSpreads
    float distance = side * far;
    if (g_WhichSpread == 2 && g_MarkCell > 0)
    {
        float depth = Depth(GetSdfCellPosition(at));
        distance = min(distance, depth > 0.5f ? 1 - depth : 2.5f - 4 * depth);
    }
    g_FieldOut[at] = distance;
}

float LinearInterpolate(float a, float b, float t)
{
    return a * (1.0f - t) + b * t;
}

//    bilinear interpolation
//
//         p    :  1-p
//     c------------+----d
//     |            |    |
//     |            |    |
//     |       1-q  |    |
//     |            |    |
//     |            x    |
//     |            |    |
//     |         q  |    |
//     a------------+----b
//         p    :  1-p
//
//    x = BilinearInterpolate(a, b, c, d, p, q)
//      = LinearInterpolate(LinearInterpolate(a, b, p), LinearInterpolate(c, d, p), q)
float BilinearInterpolate(float a, float b, float c, float d, float p, float q)
{
    return LinearInterpolate( LinearInterpolate(a, b, p), LinearInterpolate(c, d, p), q );
}

//    trilinear interpolation
//
//                      c        p            1-p    d
//                       ------------------+----------
//                      /|                 |        /|
//                     /                   |       / |
//                    /  |                 |1-q   /  |
//                   /                     |     /   |
//                  /    |                 |    /    |
//               g ------------------+---------- h   |
//                 |     |           |     |   |     |
//                 |                 |     +   |     |
//                 |     |           |   r/|   |     |
//                 |                 |   / |q  |     |
//                 |     |           |  x  |   |     |
//                 |   a - - - - - - | / - + - |- - -| b
//                 |    /            |/1-r     |     /
//                 |                 +         |    /
//                 |  /              |         |   /
//                 |                 |         |  /
//                 |/                |         | /
//                 ------------------+----------
//              e                            f
//
//		x = TrilinearInterpolate(a, b, c, d, e, f, g, h, p, q, r)
//		  = LinearInterpolate(BilinearInterpolate(a, b, c, d, p, q), BilinearInterpolate(e, f, g, h, p, q), r)
float TrilinearInterpolate(float a, float b, float c, float d, float e, float f, float g, float h, float p, float q, float r)
{
    return LinearInterpolate(BilinearInterpolate(a, b, c, d, p, q), BilinearInterpolate(e, f, g, h, p, q), r);
}

// StrandHair: to armor and body, and to these with the space filled that hair spans
float2 GetDistances(float3 positionInWorld)
{
    float3 cells = float3(g_NumCellsX, g_NumCellsY, g_NumCellsZ);
    float3 at = (positionInWorld - g_Origin.xyz) / g_CellSize;
    if (any(at < 0) || any(at > cells - 1))
        return INITIAL_DISTANCE;
    return g_Draped.SampleLevel(g_FieldSampler, (at + 0.5f) / cells, 0);
}

// Get signed distance at the position in world space
float GetSignedDistance(float3 positionInWorld)
{
    float2 distances = GetDistances(positionInWorld);
    return lerp(distances.x, distances.y, g_Hangs);
}

// StrandHair: hair is hidden by what is there, and not by the space it should not be in.
float ToArmor(float3 positionInWorld)
{
    return GetDistances(positionInWorld).x;
}

// StrandHair: the hair's own shape pulls it into armor and the armor pushes it out. On anything but a smooth body the two never
// agree: a point is thrown over an edge and back, step after step, and hair flickers on someone who stands still. Real hair lies
// where it is until something moves it. So a point that touches something rides along with the body, and
// - whenever it wants to go back where it just came from, goes a smaller share of the way, until it rests;
// - gets that share back while it keeps wanting to go the same way, as hair does that slips off a shoulder: at once on someone
//   who moves about, slowly on someone who only stands there (g_Activity).
#define CALMING     0.6f
#define ROUSING_REST 1.03f
#define ROUSING_MOVE 1.25f
#define CALMEST     0.01f
#define RESTING     0.25f  // the most on someone who only stands there
#define MOVING      0.6f   // the least on someone who moves about
#define TOUCH_FADES 0.97f
float3 SurfaceNormal(float3 at)
{
    float  h = 0.25f * g_CellSize;
    float3 slope = float3(GetSignedDistance(at + float3(h, 0, 0)) - GetSignedDistance(at - float3(h, 0, 0)),
                          GetSignedDistance(at + float3(0, h, 0)) - GetSignedDistance(at - float3(0, h, 0)),
                          GetSignedDistance(at + float3(0, 0, h)) - GetSignedDistance(at - float3(0, 0, h)));
    float  steepness = length(slope);
    return steepness > 1e-4f ? slope / steepness : 0;
}

#include "../Surface.hlsl"
// StrandHair: which way is out from the body here: over the back backward, beside the arms sideways. Level with the shoulders.
float3 Outward(float3 at)
{
    return AwayFromBody(at, g_ChestAt.xyz, g_ChestRight.xyz, g_ChestFront.xyz);
}

// StrandHair: hair that hangs over an edge is held between there and the head by its own weight. Single strands that are pushed
// out of the way one point at a time know nothing of that: they fall into the collar and climb out of it again over its rim, in a
// sharp bend, or not at all. So for them the space before each edge is filled too, as far up as the way that hair takes which
// leaves the back of the head and falls over the edge: a point is in it if that way leads on from there through armor. It turns
// down as it goes, and comes to the edge as steeply as it goes on from it. Where it came in flatter hair ran out over the rim
// and bent down there, all of it in one place, which looked like a shelf.
// Less and less of it from the nape around to the ears, and none over the shoulders: beside the neck hair lies on them, and in
// front it hangs clear of any collar.
#define HANGING      12.0f  // units: how far from an edge hair is held up
#define NECK_AHEAD   2.9f   // units in front of the upper back
#define HEAD_ENDS    1.0f   // units above the head bone, along the back: hair does not hang over what is higher
#define LEAVES_AWAY  5.2f   // where hair leaves the head: units from its middle, all around, and
#define LEAVES_ABOVE 3.5f   // above the head bone
#define TURNS        0.061f // radians a unit: how fast it turns down from there
#define FLATTEST     0.17f  // radians below level
#define STEEPEST     1.08f
#define LEANS        0.35f  // radians. On someone who leans less, as in a run, hair hangs from the head straight down. Whoever bends
                            // down farther takes the way it hangs along with the back, or it would fall through the collar
struct Fall
{
    float3 back;  // level, away from the face
    float3 up;
    float  falls;  // radians below level, where it begins
};

float3 Upward()
{
    float2 level = float2(length(g_ChestUp.xy), g_ChestUp.z);
    float  leans = level.x * cos(LEANS) - level.y * sin(LEANS);
    return leans > 0 ? float3(g_ChestUp.xy / level.x * leans, level.y * cos(LEANS) + level.x * sin(LEANS)) : float3(0, 0, 1);
}

float3 TurnedWithHead(float3 v)
{
    return v + 2 * cross(g_HeadTurn.xyz, cross(g_HeadTurn.xyz, v) + g_HeadTurn.w * v);
}

// How hair goes on that came here from the back of the head. False on top of the head, where it has not left yet.
bool FindFall(float3 at, out Fall way)
{
    way.up = Upward();
    way.back = -normalize(g_ChestFront.xyz - way.up * dot(g_ChestFront.xyz, way.up));
    // It leaves the head on a ring around it, which goes along when the head nods.
    float3 aside = cross(way.up, way.back);
    float3 ring = TurnedWithHead(float3(0, 0, 1));
    float3 from = at - LEAVES_ABOVE * ring;
    float  side = dot(from, aside);
    float  behind = sqrt(max(LEAVES_AWAY * LEAVES_AWAY - side * side, 0));
    float  lower = (behind * dot(way.back, ring) + clamp(side, -LEAVES_AWAY, LEAVES_AWAY) * dot(aside, ring)) / max(dot(way.up, ring), 0.3f);
    float2 gone = float2(dot(from, way.back) - behind, -dot(from, way.up) - clamp(lower, -LEAVES_AWAY, LEAVES_AWAY));
    way.falls = clamp(atan2(gone.y, gone.x) + min(length(gone), HANGING) * TURNS / 2, FLATTEST, STEEPEST);
    return any(gone >= 0);
}

// The distance some way on from a point, for one that hangs this much. What is higher than the hair hangs does not count. Where it
// hangs less it comes down to the armor by and by: every step of the way costs, until none is worth it.
float Under(float3 at, Fall way, float gone, float hangs)
{
    float  turning = min(gone, (STEEPEST - way.falls) / TURNS);
    float  end = way.falls + turning * TURNS;
    float  out_ = (sin(end) - sin(way.falls)) / TURNS + (gone - turning) * cos(end);
    float  down = (cos(way.falls) - cos(end)) / TURNS + (gone - turning) * sin(end);
    float3 there = at + way.back * out_ - way.up * down;
    float3 cells = float3(g_NumCellsX, g_NumCellsY, g_NumCellsZ);
    float3 cell = (there - g_Origin.xyz) / g_CellSize;
    if (any(cell < 0) || any(cell > cells - 1))
        return UNKNOWN_DISTANCE;
    return g_Field.SampleLevel(g_FieldSampler, (cell + 0.5f) / cells, 0) + (1 - hangs) * gone + (gone > 0 ? 2 * max(dot(there, g_ChestUp.xyz) - HEAD_ENDS, 0) : 0);
}

// One thread per each cell.
[numthreads(4, 4, 4)]
void DrapeSignedDistanceField(uint3 DTid : SV_DispatchThreadID)
{
    float3 cells = float3(g_NumCellsX, g_NumCellsY, g_NumCellsZ);
    if (any((float3)DTid >= cells)) return;

    float  here = g_Field[DTid];
    float3 at = GetSdfCellPosition((int3)DTid);
    float  back = NECK_AHEAD - dot(at - g_ChestAt.xyz, g_ChestFront.xyz);
    float  side = abs(dot(at - g_ChestAt.xyz, g_ChestRight.xyz));
    float  hangs = smoothstep(0.2f, 0.8f, back / max(length(float2(back, side)), 1e-3f)) * (1 - smoothstep(4.0f, 8.0f, side));
    Fall   way;
    if (!FindFall(at, way) || hangs <= 0)
    {
        g_DrapedOut[DTid] = here;
        return;
    }
    float  nearest = here;
    float  where = 0;
    float  gone = 0.5f;
    [loop]
    while (gone < HANGING)
    {
        float distance = Under(at, way, gone, hangs);
        if (distance < nearest)
        {
            nearest = distance;
            where = gone;
        }
        gone += max(distance * 0.5f, 0.5f);
    }
    // Closer to the very place: neighbours come to it in other steps, and the slope is made of what they miss by.
    float step = clamp(nearest * 0.5f, 0.5f, 4);
    [unroll]
    for (int i = 0; i < 2; ++i)
    {
        step *= 0.5f;
        float2 to = clamp(float2(where - step, where + step), 0, HANGING);
        float2 distances = float2(Under(at, way, to.x, hangs), Under(at, way, to.y, hangs));
        float  least = min(distances.x, distances.y);
        if (least < nearest)
        {
            nearest = least;
            where = distances.x < distances.y ? to.x : to.y;
        }
    }
    g_DrapedOut[DTid] = float2(here, nearest);
}

// StrandHair: how much a strand hangs over edges. It lies between the armor and that way as far up as it grows on the head, so hair
// from the nape is under the hair from above. It goes by nothing else: by what was below a strand at the moment, hair jumped up and
// down whenever someone looked around. Not if it is tied to the head.
#define LOWEST -6.5f  // units above the head bone. Hair that grew there would not hang at all; the nape ends at -5
float Hangs(float3 root)
{
    float grows = dot(root, TurnedWithHead(float3(0, 0, 1)));
    return (1 - g_Tied) * saturate((grows - LOWEST) / (LEAVES_ABOVE - LOWEST));
}

// StrandHair: hair that hangs side by side is pushed out of the way side by side. Every strand pushed along the armor's own
// surface slides down one side or the other of each ridge and rim, and a head of hair parts into locks with bare metal between
// them. So of a push only what goes out and up is kept, and it goes farther, to get out all the same. Not on top of a shoulder,
// which hair does slip off, nor where the surface faces sideways and there is no other way out: down along the strand is none.
// Nor on the head. That is smooth, and hair that swings around it in a bow would be held back, until it went through.
#define HEAD_RADIUS 8.0f  // around g_ScalpCenter
float3 PushStraight(float3 normal, float3 at)
{
    float3 outward = Outward(at);
    float3 straight = outward * max(dot(normal, outward), 0) + g_ChestUp.xyz * max(dot(normal, g_ChestUp.xyz), 0);
    float  left = max(length(straight), 1e-4f);
    // Over a shoulder "sideways" is to the front or the back.
    float  behind = smoothstep(0.5f, 0.8f, abs(dot(outward, g_ChestFront.xyz)));
    float  share = lerp(smoothstep(0.3f, 0.6f, left) * (1 - smoothstep(0.6f, 0.9f, dot(normal, g_ChestUp.xyz))), smoothstep(0.1f, 0.35f, left), behind);
    share *= saturate((length(at - g_ScalpCenter) - HEAD_RADIUS) / 2.0f);
    if (share <= 0)
        return normal;
    float3 way = normalize(lerp(normal, straight / left, share));
    return way / max(dot(way, normal), 0.35f);
}

// StrandHair: how far a point inside of armor has to go to be out of it. 0 if that is farther than reach.
float WayOut(float3 at, float3 outward, float margin, float reach)
{
    float way = 0;
    [loop]
    for (uint i = 0; i < 16 && way <= reach; ++i)
    {
        float gap = GetSignedDistance(at + outward * way) - margin;
        if (gap >= 0)
            return way;
        way += max(-gap, 0.1f);
    }
    return 0;
}

float3 Settle(uint index, uint vertex, float3 to, bool touches)
{
    Settling s = g_Settling[index];
    if (s.eagerness > 0 && g_Activity >= 0)
    {
        float3 left = s.position + g_OriginShift;
        float3 rest = left + mul(float4(left, 1), g_BodyMove).xyz;  // where it would be if it stuck to the body
        float3 wish = to - rest;
        s.touching = touches ? 1 : s.touching * TOUCH_FADES;
        s.eagerness = clamp(s.eagerness * (dot(wish, s.wish) < 0 ? CALMING : lerp(ROUSING_REST, ROUSING_MOVE, g_Activity)), CALMEST, 1);
        s.wish = wish;
        float  share = lerp(min(s.eagerness, RESTING), max(s.eagerness, MOVING), g_Activity);
        share = lerp(max(s.eagerness, 0.1f), share, saturate(s.touching * 2));  // hair in the air only stops buzzing
        share = lerp(share, 1, g_Tied);
        float3 still = mul(float4(rest, 1), g_BodyStep).xyz;
        float3 velocity = to - g_PrevHairVertices[index].xyz;
        to = rest + wish * share;
        g_HairVertices[vertex].xyz = to;
        g_PrevHairVertices[index].xyz = to - (still + (velocity - still) * lerp(share, 1, g_Activity));  // slowed on the move, it would stick
    }
    else
    {
        s.eagerness = 1;
        s.wish = 0;
        s.touching = 0;
    }
    // Between two surfaces it flips from one to the other. Averaged it shrinks to nothing there, and nothing is pushed.
    s.facing = lerp(s.facing, SurfaceNormal(to), g_Activity < 0 ? 0.3f : lerp(0.04f, 0.3f, g_Activity));
    s.position = to;
    g_Settling[index] = s;
    return to;
}

// StrandHair: collides whole strands instead of single vertices, from the root to the tip. A vertex under a thin plate, such
// as a pauldron, is not in anything, so on its own it would stay there with the strand running through the metal. The
// segment that leads to it does cross the plate, and that is what is pushed out here; the next segment starts from the
// corrected vertex, so the rest of the strand follows over the top.
//
// Hair that grows below the rim of a collar cannot get out without going through it. A strand that is still well inside after
// being pushed is tucked in: it is left alone from there on, and not drawn. One that comes from above the rim belongs on the
// outside, as anyone would put it there; as long as no one sees that part of it, it is taken there at once, however far it is.
//
// One thread per strand
#define SEGMENT_SAMPLES 3
#define TUCKED_DEPTH    0.35f
#define TUCKED_ROOT     0.9f   // heads differ, so a root may be further in
#define TUCKED_STAYS    0.6f   // that much still for hair that is tucked in already, and
#define LYING_OUTSIDE   2.0f   // that much for hair that is not. On someone who looks around, the nape goes up and down in a collar
#define PASSING_DEPTH   0.15f  // a segment that still goes this deep goes through something
#define SUNK            1.0f   // from there hair gets out again by being pushed, and on the side where it is
#define ACROSS          2.0f   // the deepest a segment may go on its way out, over a rim
#define HIDE_SPEED      0.3f   // vertices per step
#define SHOW_SPEED      0.12f
[numthreads(THREAD_GROUP_SIZE, 1, 1)]
void CollideStrandsWithSdf(uint3 DTid : SV_DispatchThreadID)
{
    uint verts = (uint)g_NumHairVerticesPerStrand;
    uint root = DTid.x * g_StrandStride * verts;
    if (root >= (uint)g_NumTotalHairVertices)
        return;

    float3 from = g_HairVertices[root + 1].xyz;
    float3 fromStart = from;
    float  fromMargin = g_VertexMargins[root + 1];
    float  shown = g_Activity < 0 ? 0 : g_Visible[DTid.x];  // hair that has just been put on is not drawn yet
    float  rootDepth = g_Activity < 0 ? TUCKED_ROOT : lerp(TUCKED_STAYS, LYING_OUTSIDE, saturate(shown / verts));
    bool   tucked = ToArmor(from) < -rootDepth;
    g_Hangs = Hangs(from);
    uint   visible = tucked ? 0 : verts;
    // It belongs in front of the shoulder or behind it, wherever it ends: over a collar, a cape or a breastplate, but never
    // across a pauldron.
    float  ahead = dot(g_HairVertices[root + verts - 1].xyz - g_ChestAt.xyz, g_ChestFront.xyz);
    float3 outward = ahead < 0 ? -g_ChestFront.xyz : g_ChestFront.xyz;
    float  reach = (1 - g_Tied) * 10 * smoothstep(0.5f, 2.0f, abs(ahead));
    float3 path[64];
    float  lengths[64];
    bool   detour = false;
    uint   i;
    path[1] = from;
    for (i = 2; i < verts; ++i)
    {
        float3 start = g_HairVertices[root + i].xyz;
        if (tucked)
        {
            Settle(DTid.x * verts + i, root + i, start, true);
            continue;
        }
        // StrandHair: fixed to the head, under a helmet.
        if (g_HairVertices[root + i].w <= 0)
        {
            lengths[i] = distance(start, fromStart);
            path[i] = from = fromStart = start;
            fromMargin = g_VertexMargins[root + i];
            continue;
        }
        // What is tied to the head starts from where it was combed each time. From where it is, each vertex would be pushed off the one
        // that was pushed before it, until the strand stands off the head altogether.
        float3 combed = g_Authored[DTid.x * verts + i].xyz;
        combed = g_HeadAt + combed + 2 * cross(g_HeadTurn.xyz, cross(g_HeadTurn.xyz, combed) + g_HeadTurn.w * combed);
        float3 to = lerp(start, combed, g_Tied);
        float  margin = g_VertexMargins[root + i];
        float  fromGap = min(fromMargin, GetSignedDistance(from));  // this vertex cannot help where the one before it is
        float3 normal = 0;
        if (i > 2 && shown < (float)i && GetSignedDistance(to) < -SUNK && GetSignedDistance(from) > -0.1f)
        {
            float way = WayOut(to, outward, margin, reach);
            way *= GetSignedDistance((from + to + outward * way) / 2) > -ACROSS;  // over it, not through it
            to += outward * way;
            normal = way > 0 ? outward : normal;
            detour = detour || way > 0;
        }
        [loop]
        for (uint attempt = 0; attempt < 2; ++attempt)
        {
            float  deepest = 0;
            float  where = 1;
            [unroll]
            for (uint k = 1; k <= SEGMENT_SAMPLES; ++k)
            {
                float t = k / (float)SEGMENT_SAMPLES;
                float gap = GetSignedDistance(lerp(from, to, t)) - lerp(fromGap, margin, t);
                if (gap < deepest)
                {
                    deepest = gap;
                    where = t;
                }
            }
            if (deepest >= 0)
                break;
            float3 facing = SurfaceNormal(lerp(from, to, where));
            if (!any(facing))
                break;
            // What is tied to the head makes way for an ear or another skull, but into a collar it just goes.
            float  deep = -deepest / where;
            float3 push = lerp(PushStraight(facing, to) * min(deep, 2.0f * g_CellSize), facing * (deep * (1 - smoothstep(0.4f, 1.0f, deep))), g_Tied);
            if (!any(push))
                break;
            normal = normalize(push);  // speed is lost along it, too: along the surface, what falls would turn aside
            // Just out, not past it: what bulges out here may be small.
            float  past = GetSignedDistance(lerp(from, to + push, where)) - lerp(fromGap, margin, where);
            to += push * (past > 0 ? deepest / (deepest - past) : 1);
        }
        // Never so far that the strand would have to be twice as long: next to an edge the way out can be anywhere.
        float  longest = 2 * distance(start, fromStart);
        float  far = distance(to, from);
        if (far > longest && any(to != start) && shown >= (float)i)
            to = lerp(from, to, longest / far);
        lengths[i] = distance(start, fromStart);
        fromStart = start;
        tucked = ToArmor(to) < -(i < 5 ? rootDepth : TUCKED_DEPTH);
        // Still through a plate: what is past it does not show until it has come around.
        if (visible == verts && (tucked || (i >= 5 && min(ToArmor(lerp(from, to, 0.35f)), ToArmor(lerp(from, to, 0.7f))) < -PASSING_DEPTH)))
            visible = i - 1;
        if (any(to != start))
        {
            // The speed into the surface is lost. Along it, friction takes at most its share of how hard the hair pressed.
            float3 body = mul(float4(to, 1), g_BodyStep).xyz;
            float3 velocity = start - g_PrevHairVertices[DTid.x * verts + i].xyz - body;
            float3 sliding = velocity - normal * dot(velocity, normal);
            float  speed = length(sliding);
            float  pressed = min(length(to - start), 0.25f * g_CellSize);
            sliding *= speed > 1e-6f ? max(1 - g_Friction * pressed / speed, 0) : 0;
            g_HairVertices[root + i].xyz = to;
            g_PrevHairVertices[DTid.x * verts + i].xyz = to - body - sliding;
        }
        to = Settle(DTid.x * verts + i, root + i, to, any(to != start));
        path[i] = to;
        from = to;
        fromMargin = margin;
    }
    // Out from under a collar and down over it is farther than the strand is long. It goes the same way, only not as far, like a rope
    // that is laid over a wall. Reeled in to its length instead, it would end up in a heap on the rim.
    if (detour && !tucked && g_Activity < 0)
    {
        float3 at = path[1];
        uint   next = 2;
        for (i = 2; i < verts; ++i)
        {
            float left = lengths[i];
            [loop]
            while (next < verts && distance(at, path[next]) < left)
            {
                left -= distance(at, path[next]);
                at = path[next++];
            }
            if (next < verts)
                at += (path[next] - at) * (left / max(distance(at, path[next]), 1e-4f));
            g_HairVertices[root + i].xyz = at;
            g_PrevHairVertices[DTid.x * verts + i].xyz = at - mul(float4(at, 1), g_BodyStep).xyz;
            g_Settling[DTid.x * verts + i].position = at;
        }
    }
    float change = (float)visible - shown;
    if (g_Activity < 0)
        g_Visible[DTid.x] = visible;
    else if (abs(change) > 1 || visible == verts)  // one vertex more or less is no reason to blink
        g_Visible[DTid.x] = shown + clamp(change, -HIDE_SPEED, SHOW_SPEED) * lerp(0.1f, 1, g_Activity);
}

// StrandHair: run once with the hair in its authored pose, wherever the character looks.
#define ROOT_LENGTH  2.5f
#define SCALP_RADIUS 9.6f  // around g_ScalpCenter, down to the nape
// One thread per one hair vertex
[numthreads(THREAD_GROUP_SIZE, 1, 1)]
void MeasureRestMargins(uint3 DTid : SV_DispatchThreadID)
{
    if((int)DTid.x >= g_NumTotalHairVertices)
        return;
    uint  guideRoot = DTid.x / ((uint)g_NumHairVerticesPerStrand * g_StrandStride) * ((uint)g_NumHairVerticesPerStrand * g_StrandStride);
    g_Hangs = Hangs(g_HairVertices[guideRoot + 1].xyz);
    float distance = GetSignedDistance(g_HairVertices[DTid.x].xyz);
    // Only the root may be under the skin.
    float3 position = g_HairVertices[DTid.x].xyz;
    float3 root = g_HairVertices[DTid.x / (uint)g_NumHairVerticesPerStrand * (uint)g_NumHairVerticesPerStrand].xyz;
    float  fromRoot = length(position - root);
    float  lowest = lerp(-g_DeepestRest, min(0.1f, g_CollisionMargin), saturate(fromRoot / ROOT_LENGTH));
    // Hair is as thick as it was combed when it lies on something, too: each strand keeps its place above those under it. All as
    // close to the armor as they can get, they would run over a rim in a single line.
    float  farthest = g_CollisionMargin + g_Thickness * g_Layers[DTid.x / (uint)g_NumHairVerticesPerStrand / g_StrandStride];
    // Hair combed flat on the scalp stays flat. Away from the head the author saw no armor, so it keeps the full margin.
    float  offHead = saturate((length(position - g_ScalpCenter) - SCALP_RADIUS) / 2.0f) * saturate(fromRoot / ROOT_LENGTH - 1);
    bool   fixedToHead = DTid.x % (uint)g_NumHairVerticesPerStrand < 2;  // cannot be moved, so must not ask for it
    g_VertexMargins[DTid.x] = fixedToHead ? min(distance, g_CollisionMargin) : lerp(clamp(distance, lowest, g_CollisionMargin), farthest, offHead);
}

// EndHLSL
