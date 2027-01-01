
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
// strands, bundles).
//
// Changed for StrandHair (Skyrim SE, AE and VR, Direct3D 11). "StrandHair:" says what was added or is done in another way, and
// why. What StrandHair does not use was left out.
//

// This is code decoration for our sample.  
// Remove this and the EndHLSL at the end of this file 
// to turn this into valid HLSL

// StartHLSL TressFXSimulationCS

//--------------------------------------------------------------------------------------
// File: TresFXSimulation.hlsl
//
// Physics simulation of hair using compute shaders
//--------------------------------------------------------------------------------------

#define USE_MESH_BASED_HAIR_TRANSFORM 0

// Whether bones are specified by dual quaternion.
// This option is not currently functional.
#define TRESSFX_DQ 0

// Toggle capsule collisions
#define TRESSFX_COLLISION_CAPSULES 0

// StrandHair: must match kMaxBones in HairInstance.cpp
#define AMD_TRESSFX_MAX_NUM_BONES 16

//constants that change frame to frame
cbuffer tressfxSimParameters : register(b0)
{
    float4 g_Wind;
    float4 g_Wind1;
    float4 g_Wind2;
    float4 g_Wind3;

    float4 g_Shape;                  // damping, local stiffness, global stiffness, global range.
    float4 g_GravTimeTip;            // gravity maginitude (assumed to be in negative y direction.)
    int4   g_SimInts;                // Length iterations, local iterations, collision flag. StrandHair: z: follow strands of each guide to place, w: guides per bundle
    int4   g_Counts;                 // num strands per thread group, num follow hairs per guid hair, num verts per strand.
    float4 g_VSP;                   // VSP parmeters. StrandHair: the amount, this step over 1/120 s, whether g_StrandFrames come along with the head

    float g_ResetPositions;
    float g_ClampPositionDelta;
    float g_StepRatio;   // StrandHair: this step's length over the last one's, so that a changing frame rate does not change the speed
    float g_BundleHold;  // StrandHair: how far a strand goes back to its place in its bundle in this step

    // StrandHair: gravity as a vector (Skyrim is Z up), how much of it the authored style carries, and how far the
    // simulation's origin (the head) moved since the last step.
    float4 g_Gravity;      // xyz acceleration, w = style hold (0..1)
    float4 g_OriginShift;  // xyz added to every stored position on the first step of a frame
    row_major float4x4 g_HeadStep;   // StrandHair: how the head moved in this step.
    row_major float4x4 g_Upright;    // StrandHair: turns the authored pose to hang along the back, whichever way the head nods.
    float4 g_KeepOffFace;            // StrandHair: share of a step, how far forward hair may swing first, the most that counts; w: see HoldTogether
    float4 g_Kick;                   // StrandHair: what a sudden change of the head's speed adds to a strand's own, over a step
    float4 g_Carried;                // StrandHair: a step of the head's way up or down; damping is measured against it
    float4 g_Risen;                  // StrandHair: the head's way up or down in this step that hair is taken along by, on top of shock
    float4 g_GravityBesideFace;      // StrandHair: as g_Gravity, see BesideFace() in HairInstance.cpp

#if TRESSFX_DQ
    float4 g_BoneSkinningDQ[AMD_TRESSFX_MAX_NUM_BONES * 2];
#else
    row_major float4x4 g_BoneSkinningMatrix[AMD_TRESSFX_MAX_NUM_BONES];
#endif

#if TRESSFX_COLLISION_CAPSULES
    float4 g_centerAndRadius0[TRESSFX_MAX_NUM_COLLISION_CAPSULES];
    float4 g_centerAndRadius1[TRESSFX_MAX_NUM_COLLISION_CAPSULES];
    int4 g_numCollisionCapsules;
#endif

}

#define g_NumOfStrandsPerThreadGroup      g_Counts.x
#define g_NumFollowHairsPerGuideHair      g_Counts.y
#define g_NumVerticesPerStrand            g_Counts.z

#define g_NumLocalShapeMatchingIterations g_SimInts.y
#define g_FollowStrandsToPlace            g_SimInts.z  // StrandHair
#define g_GuidesPerBundle                 g_SimInts.w  // StrandHair
#define g_StepOver120th                   g_VSP.y      // StrandHair
#define g_FramesComeAlong                 g_VSP.z      // StrandHair
#define g_HowVaried                       g_VSP.w      // Dynamic Hair Physics: 0 all strands move by the same rules
#define g_Cohesion                        g_KeepOffFace.w  // StrandHair: how far strands go back to each other in this step

#define g_GravityMagnitude                g_GravTimeTip.x
#define g_TimeStep                        g_GravTimeTip.y
#define g_TipSeparationFactor             g_GravTimeTip.z
#define g_Frizz                           g_GravTimeTip.w  // StrandHair: how far each follow strand goes its own way


// We no longer support groups (indirection).
int GetStrandType(int globalThreadIndex)
{
    return 0;
}

float GetDamping(int strandType)
{
    // strand type unused.
    // In the future, we may create an array and use indirection.
    return g_Shape.x;
}

float GetLocalStiffness(int strandType)
{
    // strand type unused.
    // In the future, we may create an array and use indirection.
    return g_Shape.y;
}

float GetGlobalStiffness(int strandType)
{
    // strand type unused.
    // In the future, we may create an array and use indirection.
    return g_Shape.z;
}

float GetGlobalRange(int strandType)
{
    // strand type unused.
    // In the future, we may create an array and use indirection.
    return g_Shape.w;
}

float GetVelocityShockPropogation()
{
    return g_VSP.x;
}

int GetLocalConstraintIterations()
{
    return (int)g_SimInts.y;
}

int GetLengthConstraintIterations()
{
    return (int)g_SimInts.x;
}

struct Transforms
{
    row_major float4x4 tfm;
    float4 quat;
};

struct HairToTriangleMapping
{
    uint meshIndex;          // index to the mesh
    uint triangleIndex;      // index to triangle in the skinned mesh that contains this hair
    float3 barycentricCoord; // barycentric coordinate of the hair within the triangle
    uint reserved;           // for future use
};

struct BoneSkinningData
{
    float4 boneIndex;  // x, y, z and w component are four bone indices per strand
    float4 boneWeight; // x, y, z and w component are four bone weights per strand
};

struct StrandLevelData
{
    float4 skinningQuat;
    float4 vspQuat;
    float4 vspTranslation;
};

// UAVs
RWStructuredBuffer<float4> g_HairVertexPositions : register(u0);
RWStructuredBuffer<float4> g_HairVertexPositionsPrev : register(u1);  // StrandHair: see OfGuide()
RWStructuredBuffer<float4> g_StrandFrames : register(u2);  // StrandHair: per vertex, for the segment that leads to it (see NextFrame). See OfGuide()
// StrandHair: g_HairVertexTangents is gone. The ribbons (ExpandStrands.hlsl) take their direction from the curve they are drawn along.
RWStructuredBuffer<StrandLevelData> g_StrandLevelData : register(u3);

// StrandHair: what a guide's vertex is drawn by and slowed by, see GatherNeighbours(). See OfGuide()
struct Pull
{
    float3 pull;
    float  unused0;
    float3 drag;
    float  unused1;
};
RWStructuredBuffer<Pull> g_Pulls : register(u4);

#if USE_MESH_BASED_HAIR_TRANSFORM == 1
RWStructuredBuffer<Transforms>  g_Transforms;
#endif

// SRVs
StructuredBuffer<float4> g_InitialHairPositions : register(t4);  // StrandHair: this and the next, see OfGuide()
StructuredBuffer<float> g_HairRestLengthSRV : register(t5);
// Dynamic Hair Physics: how each strand differs from the others, twice -1..1. Those of a lock differ less. See Own()
StructuredBuffer<float2> g_Variety : register(t6);
// StrandHair: what holds each vertex of the style up, per unit of gravity (HairModel.cpp). See OfGuide()
StructuredBuffer<float4> g_StyleSupport : register(t8);
// StrandHair: which strands lie beside each guide, NEIGHBOURS for each (Neighbours.h)
struct Neighbour
{
    uint  guide;  // NO_NEIGHBOUR: there are no more
    float scale;  // vertex i has vertex i * scale + shift of the other at its side
    float shift;
};
#define NEIGHBOURS 12
#define NO_NEIGHBOUR 0xFFFFFFFF
StructuredBuffer<Neighbour> g_Neighbours : register(t9);
StructuredBuffer<float4> g_MeshVertices : register(t10);
StructuredBuffer<float4> g_TransformedVerts : register(t11);
StructuredBuffer<BoneSkinningData> g_BoneSkinningData : register(t12);

// If you change the value below, you must change it in TressFXAsset.h as well.
#ifndef THREAD_GROUP_SIZE
#define THREAD_GROUP_SIZE 64
#endif

// StrandHair: follow strands only have positions. Everything else is kept for guides alone, one after the other, which takes a
// ninth of the memory with eight follow strands each. Where a guide's vertex is in there:
uint OfGuide(uint globalVertexIndex)
{
    uint vertsPerStrand = THREAD_GROUP_SIZE / (uint)g_NumOfStrandsPerThreadGroup;
    return globalVertexIndex / (vertsPerStrand * (uint)(g_NumFollowHairsPerGuideHair + 1)) * vertsPerStrand + globalVertexIndex % vertsPerStrand;
}

groupshared float4 sharedPos[THREAD_GROUP_SIZE];
groupshared float  sharedLength[THREAD_GROUP_SIZE];

//--------------------------------------------------------------------------------------
//
//  Helper Functions for the main simulation shaders
//
//--------------------------------------------------------------------------------------
bool IsMovable(float4 particle)
{
    if ( particle.w > 0 )
        return true;
    return false;
}

float2 ConstraintMultiplier(float4 particle0, float4 particle1)
{
    if (IsMovable(particle0))
    {
        if (IsMovable(particle1))
            return float2(0.5, 0.5);
        else
            return float2(1, 0);
    }
    else
    {
        if (IsMovable(particle1))
            return float2(0, 1);
        else
            return float2(0, 0);
    }
}

float4 MakeQuaternion(float angle_radian, float3 axis)
{
    // create quaternion using angle and rotation axis
    float4 quaternion;
    float halfAngle = 0.5f * angle_radian;
    float sinHalf = sin(halfAngle);

    quaternion.w = cos(halfAngle);
    quaternion.xyz = sinHalf * axis.xyz;

    return quaternion;
}

// Makes a quaternion from a 4x4 column major rigid transform matrix. Rigid transform means that rotational 3x3 sub matrix is orthonormal. 
// Note that this function does not check the orthonormality. 
float4 MakeQuaternion(column_major float4x4 m)
{
    float4 q;
    float trace = m[0][0] + m[1][1] + m[2][2];

    if (trace > 0.0f)
    {
        float r = sqrt(trace + 1.0f);
        q.w = 0.5 * r;
        r = 0.5 / r;
        q.x = (m[1][2] - m[2][1])*r;
        q.y = (m[2][0] - m[0][2])*r;
        q.z = (m[0][1] - m[1][0])*r;
    }
    else
    {
        int i = 0, j = 1, k = 2;

        if (m[1][1] > m[0][0])
        {
            i = 1; j = 2; k = 0;
        }
        if (m[2][2] > m[i][i])
        {
            i = 2; j = 0; k = 1;
        }

        float r = sqrt(m[i][i] - m[j][j] - m[k][k] + 1.0f);

        float qq[4];

        qq[i] = 0.5f * r;
        r = 0.5f / r;
        q.w = (m[j][k] - m[k][j])*r;
        qq[j] = (m[j][i] + m[i][j])*r;
        qq[k] = (m[k][i] + m[i][k])*r;

        q.x = qq[0]; q.y = qq[1]; q.z = qq[2];
    }

    return q;
}

float4 InverseQuaternion(float4 q)
{
    float lengthSqr = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;

    if ( lengthSqr < 0.001 )
        return float4(0, 0, 0, 1.0f);

    q.x = -q.x / lengthSqr;
    q.y = -q.y / lengthSqr;
    q.z = -q.z / lengthSqr;
    q.w = q.w / lengthSqr;

    return q;
}

float3 MultQuaternionAndVector(float4 q, float3 v)
{
    float3 uv, uuv;
    float3 qvec = float3(q.x, q.y, q.z);
    uv = cross(qvec, v);
    uuv = cross(qvec, uv);
    uv *= (2.0f * q.w);
    uuv *= 2.0f;

    return v + uv + uuv;
}

float4 MultQuaternionAndQuaternion(float4 qA, float4 qB)
{
    float4 q;

    q.w = qA.w * qB.w - qA.x * qB.x - qA.y * qB.y - qA.z * qB.z;
    q.x = qA.w * qB.x + qA.x * qB.w + qA.y * qB.z - qA.z * qB.y;
    q.y = qA.w * qB.y + qA.y * qB.w + qA.z * qB.x - qA.x * qB.z;
    q.z = qA.w * qB.z + qA.z * qB.w + qA.x * qB.y - qA.y * qB.x;

    return q;
}

float4 NormalizeQuaternion(float4 q)
{
    float4 qq = q;
    float n = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;

    if (n < 1e-10f)
    {
        qq.w = 1;
        return qq;
    }

    qq *= 1.0f / sqrt(n);
    return qq;
}

// Compute a quaternion which rotates u to v. u and v must be unit vector. 
float4 QuatFromTwoUnitVectors(float3 u, float3 v)
{
    float r = 1.f + dot(u, v);
    float3 n;

    // if u and v are parallel
    if (r < 1e-7)
    {
        r = 0.0f;
        n = abs(u.x) > abs(u.z) ? float3(-u.y, u.x, 0.f) : float3(0.f, -u.z, u.y);
    }
    else
    {
        n = cross(u, v);  
    }

    float4 q = float4(n.x, n.y, n.z, r);
    return NormalizeQuaternion(q);
}

// Make the inpute 4x4 matrix be identity
float4x4 MakeIdentity()
{
    float4x4 m;
    m._m00 = 1;   m._m01 = 0;   m._m02 = 0;   m._m03 = 0;
    m._m10 = 0;   m._m11 = 1;   m._m12 = 0;   m._m13 = 0;
    m._m20 = 0;   m._m21 = 0;   m._m22 = 1;   m._m23 = 0;
    m._m30 = 0;   m._m31 = 0;   m._m32 = 0;   m._m33 = 1;

    return m;
}

void ApplyDistanceConstraint(inout float4 pos0, inout float4 pos1, float targetDistance, float stiffness = 1.0)
{
    float3 delta = pos1.xyz - pos0.xyz;
    float distance = max(length(delta), 1e-7);
    float stretching = 1 - targetDistance / distance;
    delta = stretching * delta;
    float2 multiplier = ConstraintMultiplier(pos0, pos1);

    pos0.xyz += multiplier[0] * delta * stiffness;
    pos1.xyz -= multiplier[1] * delta * stiffness;
}

void CalcIndicesInVertexLevelTotal(uint local_id, uint group_id, inout uint globalStrandIndex, inout uint localStrandIndex, inout uint globalVertexIndex, inout uint localVertexIndex, inout uint numVerticesInTheStrand, inout uint indexForSharedMem, inout uint strandType)
{
    indexForSharedMem = local_id;
    numVerticesInTheStrand = (THREAD_GROUP_SIZE / g_NumOfStrandsPerThreadGroup);

    localStrandIndex = local_id % g_NumOfStrandsPerThreadGroup;
    globalStrandIndex = group_id * g_NumOfStrandsPerThreadGroup + localStrandIndex;
    localVertexIndex = (local_id - localStrandIndex) / g_NumOfStrandsPerThreadGroup;

    strandType = GetStrandType(globalStrandIndex);
    globalVertexIndex = globalStrandIndex * numVerticesInTheStrand + localVertexIndex;
}

void CalcIndicesInVertexLevelMaster(uint local_id, uint group_id, inout uint globalStrandIndex, inout uint localStrandIndex, inout uint globalVertexIndex, inout uint localVertexIndex, inout uint numVerticesInTheStrand, inout uint indexForSharedMem, inout uint strandType)
{
    indexForSharedMem = local_id;
    numVerticesInTheStrand = (THREAD_GROUP_SIZE / g_NumOfStrandsPerThreadGroup);

    localStrandIndex = local_id % g_NumOfStrandsPerThreadGroup;
    globalStrandIndex = group_id * g_NumOfStrandsPerThreadGroup + localStrandIndex;
    globalStrandIndex *= (g_NumFollowHairsPerGuideHair+1);
    localVertexIndex = (local_id - localStrandIndex) / g_NumOfStrandsPerThreadGroup;

    strandType = GetStrandType(globalStrandIndex);
    globalVertexIndex = globalStrandIndex * numVerticesInTheStrand + localVertexIndex;
}

void CalcIndicesInStrandLevelTotal(uint local_id, uint group_id, inout uint globalStrandIndex, inout uint numVerticesInTheStrand, inout uint globalRootVertexIndex, inout uint strandType)
{
    globalStrandIndex = THREAD_GROUP_SIZE*group_id + local_id;
    numVerticesInTheStrand = (THREAD_GROUP_SIZE / g_NumOfStrandsPerThreadGroup);
    strandType = GetStrandType(globalStrandIndex);
    globalRootVertexIndex = globalStrandIndex * numVerticesInTheStrand;
}

void CalcIndicesInStrandLevelMaster(uint local_id, uint group_id, inout uint globalStrandIndex, inout uint numVerticesInTheStrand, inout uint globalRootVertexIndex, inout uint strandType)
{
    globalStrandIndex = THREAD_GROUP_SIZE*group_id + local_id;
    globalStrandIndex *= (g_NumFollowHairsPerGuideHair+1);
    numVerticesInTheStrand = (THREAD_GROUP_SIZE / g_NumOfStrandsPerThreadGroup);
    strandType = GetStrandType(globalStrandIndex);
    globalRootVertexIndex = globalStrandIndex * numVerticesInTheStrand;
}

//--------------------------------------------------------------------------------------
//
//  Integrate
//
//  Uses Verlet integration to calculate the new position for the current time step
//
//--------------------------------------------------------------------------------------
// StrandHair: hair is kept off the face down to the chin. Below that it falls where it falls.
float BesideFace(float3 authored)
{
    return smoothstep(-6, -2, authored.z);
}

// StrandHair: gravity arrives as an acceleration that already has the style's own support taken out of it.
// StrandHair: takes hair along with the head's own motion, before anything pulls it back to its place. AMD does it afterwards
// (velocity shock propagation), which carries hair past that place in whichever way the head goes; and works the motion out
// from the first two vertices of each strand, which cannot tell when a strand turns around its own axis, so on a quick turn
// neighbours went different ways.
// Dynamic Hair Physics: own is how much of the motion that a strand has to itself this one has, see Own().
float3 CarryAlong(float3 position, float own)
{
    return lerp(position, mul(float4(position, 1), g_HeadStep).xyz, 1 - saturate((1 - GetVelocityShockPropogation()) * own)) + g_Risen.xyz * own;
}

// Dynamic Hair Physics: strands that were styled one by one all differ in length, weight and curl, so they do not swing in step, and
// hair comes apart into wisps. Those that were found in a mesh are as alike as its locks. So each swings at a pace of its own: the
// head's motion, weight and wind do more to some than to others. All three alike, or a run would splay the hair for as long as it
// lasts, some of it leaning farther back than the rest. At rest none of it is felt.
float Own(uint strand)
{
    return 1 + 0.5f * g_HowVaried * g_Variety[strand].x;
}

float3 Integrate(float3 curPosition, float3 oldPosition, float3 acceleration, float dampingCoeff, float own)
{
    float decay = exp(-dampingCoeff * g_TimeStep * 60.0f);
    return curPosition + g_Carried.xyz * own + decay * (g_StepRatio * (curPosition - oldPosition) - g_Carried.xyz * own) + acceleration * g_TimeStep * g_TimeStep;
}

// StrandHair: the authored shape is what the hair looks like at rest, so at rest something carries its weight. That
// support belongs to the head: a force that turned with the strand it holds would make it flutter. A strand in its authored
// pose feels no net force and does not sag; one that was swung away from it falls back like a pendulum. Pulling strands back
// to the rest pose instead (a high global stiffness) is what makes hair look weightless.
float3 GravityMinusStyleSupport(float4 headQuat, float3 support, float3 authored)
{
    return lerp(g_Gravity.xyz, g_GravityBesideFace.xyz, BesideFace(authored)) + g_Gravity.w * length(g_Gravity.xyz) * MultQuaternionAndVector(headQuat, support);
}

// StrandHair: hair beside the face that swings farther forward than it was combed is drawn back, so a sudden stop does not throw
// it over the eyes.
float3 KeepOffFace(float3 position, float3 before, uint vertex, uint root)
{
    float3 authored = g_InitialHairPositions[OfGuide(vertex)].xyz;
    float3 authoredRoot = g_InitialHairPositions[OfGuide(root)].xyz;
    float3 rootAt = mul(float4(authoredRoot, 1), g_BoneSkinningMatrix[0]).xyz;
    float3 home = rootAt + mul(authored - authoredRoot, (float3x3)g_Upright);
    float3 front = g_Upright[1].xyz;
    float  past = dot(position - home, front) - g_KeepOffFace.y;
    float  beside = BesideFace(authored);
    if (past <= 0 || beside <= 0)
        return position;
    float speed = max(dot(position - before, front), 0);
    return position - front * (min(past, g_KeepOffFace.z) * g_KeepOffFace.x + speed * smoothstep(0, 3, past) * 0.3) * beside;
}

// StrandHair: how the authored strand has to be turned to lie along the current one, carried from the root to the tip one
// segment at a time. Turning each segment by itself, as AMD does, has no answer for hair that points the other way than it
// was made, and lets it spin around its own axis.
float4 NextFrame(float4 frame, float3 authored, float3 current)
{
    float3 from = MultQuaternionAndVector(frame, authored);
    float  lenFrom = length(from);
    float  lenTo = length(current);
    if (lenFrom < 1e-6f || lenTo < 1e-6f)
        return frame;
    return normalize(MultQuaternionAndQuaternion(QuatFromTwoUnitVectors(from / lenFrom, current / lenTo), frame));
}

// StrandHair: hair rubs in itself as it bends to and fro, so each vertex takes on some of the speed of those next to it. Without that,
// waves and curls do not swing to a rest: they whirl, four times a second, and where a collar bends them away they never stop.
// LocalShapeConstraints draws each segment into its place next to the one before, but does not draw back at that one, and which way
// that place is turns with the strand. So it drives the strand round and round. As that comes from its stiffness, this goes with it,
// once in each of its passes. Hair that swings as a whole does not feel it. Above 0.5 at once it gets out of hand.
// (Drawing back at the segment before ends the whirling too, but then a run drapes hair over pauldrons.)
#define RUBBING_INSIDE 1.7f

struct CollisionCapsule
{
    float4 p0; // xyz = position of capsule 0, w = radius 0
    float4 p1; // xyz = position of capsule 1, w = radius 1
};

//--------------------------------------------------------------------------------------
//
//  CapsuleCollision
//
//  Moves the position based on collision with capsule
//
//--------------------------------------------------------------------------------------
bool CapsuleCollision(float4 curPosition, float4 oldPosition, inout float3 newPosition, CollisionCapsule cc, float friction = 0.4f)
{
    const float radius0 = cc.p0.w;
    const float radius1 = cc.p1.w;
    newPosition = curPosition.xyz;

    if ( !IsMovable(curPosition) )
        return false;

    float3 segment = cc.p1.xyz - cc.p0.xyz;
    float3 delta0 = curPosition.xyz - cc.p0.xyz;
    float3 delta1 = cc.p1.xyz - curPosition.xyz;

    float dist0 = dot(delta0, segment);
    float dist1 = dot(delta1, segment);

    // colliding with sphere 1
    if (dist0 < 0.f )
    {
        if ( dot(delta0, delta0) < radius0 * radius0)
        {
            float3 n = normalize(delta0);
            newPosition = radius0 * n + cc.p0.xyz;
            return true;
        }

        return false;
    }

    // colliding with sphere 2
    if (dist1 < 0.f )
    {
        if ( dot(delta1, delta1) < radius1 * radius1)
        {
            float3 n = normalize(-delta1);
            newPosition = radius1 * n + cc.p1.xyz;
            return true;
        }

        return false;
    }

    // colliding with middle cylinder
    float3 x = (dist0 * cc.p1.xyz + dist1 * cc.p0.xyz) / (dist0 + dist1);
    float3 delta = curPosition.xyz - x;

    float radius_at_x = (dist0 * radius1 + dist1 * radius0) / (dist0 + dist1);

    if ( dot(delta, delta) < radius_at_x * radius_at_x)
    {
        float3 n = normalize(delta);
        float3 vec = curPosition.xyz - oldPosition.xyz;
        float3 segN = normalize(segment);
        float3 vecTangent = dot(vec, segN) * segN;
        float3 vecNormal = vec - vecTangent;
        newPosition = oldPosition.xyz + friction * vecTangent + (vecNormal + radius_at_x * n - delta);
        return true;
    }

    return false;
}

float3 ApplyVertexBoneSkinning(float3 vertexPos, BoneSkinningData skinningData, inout float4 bone_quat)
{
    float3 newVertexPos;

#if TRESSFX_DQ
    {
        // weighted rotation part of dual quaternion
        float4 nq = g_BoneSkinningDQ[skinningData.boneIndex.x * 2] * skinningData.boneWeight.x + g_BoneSkinningDQ[skinningData.boneIndex.y * 2] * skinningData.boneWeight.y +
            g_BoneSkinningDQ[skinningData.boneIndex.z * 2] * skinningData.boneWeight.z + g_BoneSkinningDQ[skinningData.boneIndex.w * 2] * skinningData.boneWeight.w;

        // weighted tranlation part of dual quaternion
        float4 dq = g_BoneSkinningDQ[skinningData.boneIndex.x * 2 + 1] * skinningData.boneWeight.x + g_BoneSkinningDQ[skinningData.boneIndex.y * 2 + 1] * skinningData.boneWeight.y +
            g_BoneSkinningDQ[skinningData.boneIndex.z * 2 + 1] * skinningData.boneWeight.z + g_BoneSkinningDQ[skinningData.boneIndex.w * 2 + 1] * skinningData.boneWeight.w;

        float len = rsqrt(dot(nq, nq));
        nq *= len;
        dq *= len;

        bone_quat = nq;

        //convert translation part of dual quaternion to translation vector:
        float3 translation = (nq.w*dq.xyz - dq.w*nq.xyz + cross(nq.xyz, dq.xyz)) * 2;

        newVertexPos = MultQuaternionAndVector(nq, vertexPos) + translation.xyz;
    }
#else
    {
        // Interpolate world space bone matrices using weights. 
        row_major float4x4 bone_matrix = g_BoneSkinningMatrix[skinningData.boneIndex[0]] * skinningData.boneWeight[0];
        float weight_sum = skinningData.boneWeight[0];

        for (int i = 1; i < 4; i++)
        {
            if (skinningData.boneWeight[i] > 0)
            {
                bone_matrix += g_BoneSkinningMatrix[skinningData.boneIndex[i]] * skinningData.boneWeight[i];
                weight_sum += skinningData.boneWeight[i];
            }
        }

        bone_matrix /= weight_sum;
        bone_quat = MakeQuaternion(bone_matrix);

        newVertexPos = mul(float4(vertexPos, 1), bone_matrix).xyz;
    }
#endif

    return newVertexPos;
}

//--------------------------------------------------------------------------------------
//
//  UpdateFinalVertexPositions
//
//  Updates the  hair vertex positions based on the physics simulation
//
//--------------------------------------------------------------------------------------
void UpdateFinalVertexPositions(float4 oldPosition, float4 newPosition, int globalVertexIndex, int localVertexIndex, int numVerticesInTheStrand)
{
    g_HairVertexPositionsPrev[OfGuide(globalVertexIndex)] = oldPosition;
    g_HairVertexPositions[globalVertexIndex] = newPosition;
}
            

//--------------------------------------------------------------------------------------
//
//  IntegrationAndGlobalShapeConstraints
//
//  Compute shader to simulate the gravitational force with integration and to maintain the
//  global shape constraints.
//
// One thread computes one vertex.
//
//--------------------------------------------------------------------------------------
[numthreads(THREAD_GROUP_SIZE, 1, 1)]
void IntegrationAndGlobalShapeConstraints(uint GIndex : SV_GroupIndex,
                  uint3 GId : SV_GroupID,
                  uint3 DTid : SV_DispatchThreadID)
{
    uint globalStrandIndex, localStrandIndex, globalVertexIndex, localVertexIndex, numVerticesInTheStrand, indexForSharedMem, strandType;
    CalcIndicesInVertexLevelMaster(GIndex, GId.x, globalStrandIndex, localStrandIndex, globalVertexIndex, localVertexIndex, numVerticesInTheStrand, indexForSharedMem, strandType);

    // Copy data into shared memory
    uint   ofGuide = OfGuide(globalVertexIndex);
    float  own = Own(globalStrandIndex);
    float4 initialPos = g_InitialHairPositions[ofGuide]; // rest position

    // Apply bone skinning to initial position
    BoneSkinningData skinningData = g_BoneSkinningData[globalStrandIndex];
    float4 bone_quat;
    initialPos.xyz = ApplyVertexBoneSkinning(initialPos.xyz, skinningData, bone_quat);

    // position when this step starts. In other words, a position from the last step.
    // StrandHair: brought into this frame's space first.
    float4 currentPos = g_HairVertexPositions[globalVertexIndex];
    currentPos.xyz += g_OriginShift.xyz;
    if (localVertexIndex >= 2)
        currentPos.xyz = CarryAlong(currentPos.xyz, own);
    sharedPos[indexForSharedMem] = currentPos;

    GroupMemoryBarrierWithGroupSync();

    // Integrate
    float dampingCoeff = GetDamping(strandType);
    float4 oldPos;
    oldPos = g_HairVertexPositionsPrev[ofGuide];
    oldPos.xyz += g_OriginShift.xyz - g_Kick.xyz * own;
    if (localVertexIndex >= 2)
        oldPos.xyz = CarryAlong(oldPos.xyz, own);

    // reset if we got teleported
    if (g_ResetPositions != 0.0f)
    {
        currentPos = initialPos;
        oldPos = initialPos;
        g_StrandFrames[ofGuide] = bone_quat;
    }
    else if (g_FramesComeAlong != 0.0f)
        g_StrandFrames[ofGuide] = NormalizeQuaternion(MultQuaternionAndQuaternion(MakeQuaternion(g_HeadStep), g_StrandFrames[ofGuide]));

    if ( IsMovable(currentPos) )
        sharedPos[indexForSharedMem] = float4(Integrate(currentPos.xyz, oldPos.xyz, GravityMinusStyleSupport(bone_quat, g_StyleSupport[ofGuide].xyz, g_InitialHairPositions[ofGuide].xyz) * own, dampingCoeff, own), currentPos.w);
    else
        sharedPos[indexForSharedMem] = initialPos;
        
    // Global Shape Constraints
    float stiffnessForGlobalShapeMatching = GetGlobalStiffness(strandType);
    float globalShapeMatchingEffectiveRange = GetGlobalRange(strandType);

    if ( stiffnessForGlobalShapeMatching > 0 && globalShapeMatchingEffectiveRange )
    {
        if ( IsMovable(sharedPos[indexForSharedMem]) )
        {
            if ( (float)localVertexIndex < globalShapeMatchingEffectiveRange * (float)numVerticesInTheStrand )
            {
                // StrandHair: fades out along its range, so there is no kink where it ends.
                float along = (float)localVertexIndex / (globalShapeMatchingEffectiveRange * (float)numVerticesInTheStrand);
                float factor = stiffnessForGlobalShapeMatching * (1.0f - along * along);
                float3 del = factor * (initialPos - sharedPos[indexForSharedMem]).xyz;
                sharedPos[indexForSharedMem].xyz += del;
            }
        }
    }

    // StrandHair: and what the strand file says of this very point, like a root_hold of its own.
    if (initialPos.w < 1 && IsMovable(sharedPos[indexForSharedMem]))
        sharedPos[indexForSharedMem].xyz = lerp(initialPos.xyz, sharedPos[indexForSharedMem].xyz, pow(max(initialPos.w, 1e-3f), g_TimeStep * 60.0f));

    if (g_KeepOffFace.x > 0 && IsMovable(sharedPos[indexForSharedMem]))
        sharedPos[indexForSharedMem].xyz = KeepOffFace(sharedPos[indexForSharedMem].xyz, currentPos.xyz, globalVertexIndex, globalVertexIndex - localVertexIndex);

    // update global position buffers
    UpdateFinalVertexPositions(currentPos, sharedPos[indexForSharedMem], globalVertexIndex, localVertexIndex, numVerticesInTheStrand);
}

//--------------------------------------------------------------------------------------
//
//  Calculate Strand Level Data
//
//  Propagate velocity shock resulted by attached based mesh
//
// One thread computes one strand.
//
//--------------------------------------------------------------------------------------
[numthreads(THREAD_GROUP_SIZE, 1, 1)]
void CalculateStrandLevelData(uint GIndex : SV_GroupIndex,
                              uint3 GId : SV_GroupID,
                              uint3 DTid : SV_DispatchThreadID)
{
    uint local_id, group_id, globalStrandIndex, numVerticesInTheStrand, globalRootVertexIndex, strandType;
    CalcIndicesInStrandLevelMaster(GIndex, GId.x, globalStrandIndex, numVerticesInTheStrand, globalRootVertexIndex, strandType);

    // skinning

    // Copy data into shared memory
    float4 initialPos = g_InitialHairPositions[OfGuide(globalRootVertexIndex)]; // rest position

    // Apply bone skinning to initial position
    BoneSkinningData skinningData = g_BoneSkinningData[globalStrandIndex];
    float4 bone_quat;
    initialPos.xyz = ApplyVertexBoneSkinning(initialPos.xyz, skinningData, bone_quat);
    g_StrandLevelData[globalStrandIndex].skinningQuat = bone_quat;
}

//--------------------------------------------------------------------------------------
//
//  LocalShapeConstraints
//
//  Compute shader to maintain the local shape constraints.
//
// One thread computes one strand.
//
//--------------------------------------------------------------------------------------
[numthreads(THREAD_GROUP_SIZE, 1, 1)]
void LocalShapeConstraints(uint GIndex : SV_GroupIndex,
    uint3 GId : SV_GroupID,
    uint3 DTid : SV_DispatchThreadID)
{
    uint local_id, group_id, globalStrandIndex, numVerticesInTheStrand, globalRootVertexIndex, strandType;
    CalcIndicesInStrandLevelMaster(GIndex, GId.x, globalStrandIndex, numVerticesInTheStrand, globalRootVertexIndex, strandType);

    // stiffness for local shape constraints
    float stiffnessForLocalShapeMatching = GetLocalStiffness(strandType);

    //1.0 for stiffness makes things unstable sometimes.
    stiffnessForLocalShapeMatching = 0.5f*min(stiffnessForLocalShapeMatching, 0.95f);

    //--------------------------------------------
    // Local shape constraint for bending/twisting
    //--------------------------------------------
    {
        float4 frame = g_StrandLevelData[globalStrandIndex].skinningQuat;

        // vertex 1 through n-1
        for (uint localVertexIndex = 1; localVertexIndex < numVerticesInTheStrand - 1; localVertexIndex++)
        {
            uint globalVertexIndex = globalRootVertexIndex + localVertexIndex;

            float4 pos = g_HairVertexPositions[globalVertexIndex];
            float4 pos_plus_one = g_HairVertexPositions[globalVertexIndex + 1];
            float4 pos_minus_one = g_HairVertexPositions[globalVertexIndex - 1];

            float3 bindPos = g_InitialHairPositions[OfGuide(globalVertexIndex)].xyz;
            float3 bindPos_plus_one = g_InitialHairPositions[OfGuide(globalVertexIndex) + 1].xyz;
            float3 bindPos_minus_one = g_InitialHairPositions[OfGuide(globalVertexIndex) - 1].xyz;

            frame = NextFrame(frame, bindPos - bindPos_minus_one, pos.xyz - pos_minus_one.xyz);

            float3 orgPos_i_plus_1_InGlobalFrame = MultQuaternionAndVector(frame, bindPos_plus_one - bindPos) + pos.xyz;
            float3 del = stiffnessForLocalShapeMatching * (orgPos_i_plus_1_InGlobalFrame - pos_plus_one.xyz);

            if (IsMovable(pos))
                pos.xyz -= del.xyz;

            if (IsMovable(pos_plus_one))
                pos_plus_one.xyz += del.xyz;


            g_HairVertexPositions[globalVertexIndex].xyz = pos.xyz;
            g_HairVertexPositions[globalVertexIndex + 1].xyz = pos_plus_one.xyz;
        }
    }

    // StrandHair: see RUBBING_INSIDE. As strong with any number of points: between those twice as far apart a quarter evens out at once.
    float  fine = numVerticesInTheStrand / 32.0f;
    float  rubbing = min(RUBBING_INSIDE * GetLocalStiffness(strandType), 0.5f) * min(fine * fine, 1);
    uint   reach = max(numVerticesInTheStrand / 32, 1);
    uint   last = numVerticesInTheStrand - 1;
    uint   before = OfGuide(globalRootVertexIndex);
    float3 speed[64];
    uint   i;
    for (i = 2; i <= last; ++i)
        speed[i] = g_HairVertexPositions[globalRootVertexIndex + i].xyz - g_HairVertexPositionsPrev[before + i].xyz;
    for (i = 2; i <= last; ++i)
    {
        float3 theirs = (speed[max(i, 2 + reach) - reach] + speed[min(i + reach, last)]) * 0.5f;
        g_HairVertexPositionsPrev[before + i].xyz -= (theirs - speed[i]) * rubbing;
    }
}

// Resolve hair vs capsule collisions. To use this, set TRESSFX_COLLISION_CAPSULES to 1 in both hlsl and cpp sides. 
bool ResolveCapsuleCollisions(inout float4 curPosition, float4 oldPos, float friction = 0.4f)
{
    bool bAnyColDetected = false;

#if TRESSFX_COLLISION_CAPSULES
    if (g_numCollisionCapsules.x > 0)
    {        
        float3 newPos;

        for (int i = 0; i < g_numCollisionCapsules.x; i++)
        {
            float3 center0 = g_centerAndRadius0[i].xyz;
            float3 center1 = g_centerAndRadius1[i].xyz;

            CollisionCapsule cc;
            cc.p0.xyz = center0;
            cc.p0.w = g_centerAndRadius0[i].w;
            cc.p1.xyz = center1;
            cc.p1.w = g_centerAndRadius1[i].w;

            bool bColDetected = CapsuleCollision(curPosition, oldPos, newPos, cc, friction);

            if (bColDetected)
                curPosition.xyz = newPos;

            bAnyColDetected = bColDetected ? true : bAnyColDetected;
        }
    }
#endif

    return bAnyColDetected;
}

//--------------------------------------------------------------------------------------
//
//  LengthConstriantsWindAndCollision
//
//  Compute shader to move the vertex position based on wind, maintain the lenght constraints
//  and handles collisions.
//
// One thread computes one vertex.
//
//--------------------------------------------------------------------------------------
[numthreads(THREAD_GROUP_SIZE, 1, 1)]
void LengthConstriantsWindAndCollision(uint GIndex : SV_GroupIndex,
                  uint3 GId : SV_GroupID,
                  uint3 DTid : SV_DispatchThreadID)
{
    uint globalStrandIndex, localStrandIndex, globalVertexIndex, localVertexIndex, numVerticesInTheStrand, indexForSharedMem, strandType;
    CalcIndicesInVertexLevelMaster(GIndex, GId.x, globalStrandIndex, localStrandIndex, globalVertexIndex, localVertexIndex, numVerticesInTheStrand, indexForSharedMem, strandType);

    uint numOfStrandsPerThreadGroup = g_NumOfStrandsPerThreadGroup;

    //------------------------------
    // Copy data into shared memory
    //------------------------------
    sharedPos[indexForSharedMem] = g_HairVertexPositions[globalVertexIndex];
    sharedLength[indexForSharedMem] = g_HairRestLengthSRV[OfGuide(globalVertexIndex)];
    GroupMemoryBarrierWithGroupSync();

    //------------
    // Wind
    //------------
    if ( g_Wind.x != 0 || g_Wind.y != 0 || g_Wind.z != 0 )
    {
        if ( localVertexIndex >= 2 && localVertexIndex < numVerticesInTheStrand-1 )
        {
            // combining four winds.
            float a = ((float)(globalStrandIndex % 20))/20.0f;
            float3  w = Own(globalStrandIndex) * (a*g_Wind.xyz + (1.0f-a)*g_Wind1.xyz + a*g_Wind2.xyz + (1.0f-a)*g_Wind3.xyz);

            uint sharedIndex = localVertexIndex * numOfStrandsPerThreadGroup + localStrandIndex;

            // StrandHair: the next vertex as it was before the wind. AMD's version takes it from sharedPos, where its own thread may
            // or may not have moved it already, so the wind was a little different every time.
            float3 v = sharedPos[sharedIndex].xyz - g_HairVertexPositions[globalVertexIndex + 1].xyz;
            float3 force = -cross(cross(v, w), v);
            sharedPos[sharedIndex].xyz += force*g_TimeStep*g_TimeStep;
        }
    }

    GroupMemoryBarrierWithGroupSync();

    //----------------------------
    // Enforce length constraints
    //----------------------------
    uint a = floor(numVerticesInTheStrand/2.0f);
    uint b = floor((numVerticesInTheStrand-1)/2.0f);

    int nLengthContraintIterations = GetLengthConstraintIterations();

    for ( int iterationE=0; iterationE < nLengthContraintIterations; iterationE++ )
    {
        uint sharedIndex = 2*localVertexIndex * numOfStrandsPerThreadGroup + localStrandIndex;

        if( localVertexIndex < a )
            ApplyDistanceConstraint(sharedPos[sharedIndex], sharedPos[sharedIndex+numOfStrandsPerThreadGroup], sharedLength[sharedIndex].x);

        GroupMemoryBarrierWithGroupSync();

        if( localVertexIndex < b )
            ApplyDistanceConstraint(sharedPos[sharedIndex+numOfStrandsPerThreadGroup], sharedPos[sharedIndex+numOfStrandsPerThreadGroup*2], sharedLength[sharedIndex+numOfStrandsPerThreadGroup].x);

        GroupMemoryBarrierWithGroupSync();
    }

    //------------------------------------------
    // Collision handling with capsule objects
    //------------------------------------------
    float4 oldPos = g_HairVertexPositionsPrev[OfGuide(globalVertexIndex)];

    bool bAnyColDetected = ResolveCapsuleCollisions(sharedPos[indexForSharedMem], oldPos);
    GroupMemoryBarrierWithGroupSync();

    //---------------------------------------
    // clamp velocities, rewrite history
    //---------------------------------------
    float3 positionDelta = sharedPos[indexForSharedMem].xyz - oldPos;
    float speedSqr = dot(positionDelta, positionDelta);
    if (speedSqr > g_ClampPositionDelta * g_ClampPositionDelta) {
        positionDelta *= g_ClampPositionDelta * g_ClampPositionDelta / speedSqr;
        g_HairVertexPositionsPrev[OfGuide(globalVertexIndex)].xyz = sharedPos[indexForSharedMem].xyz - positionDelta;
    }

    //---------------------------------------
    // update global position buffers
    //---------------------------------------
    g_HairVertexPositions[globalVertexIndex] = sharedPos[indexForSharedMem];

    if (bAnyColDetected)
        g_HairVertexPositionsPrev[OfGuide(globalVertexIndex)] = sharedPos[indexForSharedMem];

    return;
}

//--------------------------------------------------------------------------------------
//
//  StrandHair: GatherNeighbours, HoldTogether
//
//  Strands of real hair hold on to each other. Here each one is simulated on its own, so hair that parts around a spike or a
//  ridge stays apart from there down to the tips. This draws every strand back to its place among those that lay beside it in
//  the authored shape, turned the way they are turned, and slows how fast they move against each other. Not along itself:
//  strands do slide past each other.
//
//  Two strands always draw each other alike (Neighbours.cpp), and everyone is looked up before anyone is moved.
//
// One thread computes one vertex, in both.
//
//--------------------------------------------------------------------------------------
#define RUBBING 0.5f  // how fast they lose speed against each other, for how firmly they hold together
[numthreads(THREAD_GROUP_SIZE, 1, 1)]
void GatherNeighbours(uint GIndex : SV_GroupIndex,
    uint3 GId : SV_GroupID,
    uint3 DTid : SV_DispatchThreadID)
{
    uint globalStrandIndex, localStrandIndex, globalVertexIndex, i, vertsPerStrand, indexForSharedMem, strandType;
    CalcIndicesInVertexLevelMaster(GIndex, GId.x, globalStrandIndex, localStrandIndex, globalVertexIndex, i, vertsPerStrand, indexForSharedMem, strandType);
    uint ofGuide = OfGuide(globalVertexIndex);
    float3 pull = 0;
    float3 drag = 0;
    if (i > 2)
    {
        uint stride = g_NumFollowHairsPerGuideHair + 1;
        uint list = ofGuide / vertsPerStrand * NEIGHBOURS;
        float3 here = g_HairVertexPositions[globalVertexIndex].xyz;
        float3 speed = here - g_HairVertexPositionsPrev[ofGuide].xyz;
        float3 home = g_InitialHairPositions[ofGuide].xyz;
        float4 frame = g_StrandFrames[ofGuide];
        [loop]
        for (uint k = 0; k < NEIGHBOURS; ++k)
        {
            Neighbour other = g_Neighbours[list + k];
            if (other.guide == NO_NEIGHBOUR)
                break;
            float at = i * other.scale + other.shift;
            if (at < 2 || at > (float)(vertsPerStrand - 1))
                continue;
            uint   low = min((uint)at, vertsPerStrand - 2);
            float  share = at - low;
            uint   theirs = other.guide * vertsPerStrand + low;  // see OfGuide()
            uint   vertex = other.guide * stride * vertsPerStrand + low;
            float3 there = lerp(g_HairVertexPositions[vertex].xyz, g_HairVertexPositions[vertex + 1].xyz, share);
            float3 before = lerp(g_HairVertexPositionsPrev[theirs].xyz, g_HairVertexPositionsPrev[theirs + 1].xyz, share);
            float3 theirHome = lerp(g_InitialHairPositions[theirs].xyz, g_InitialHairPositions[theirs + 1].xyz, share);
            float4 theirFrame = g_StrandFrames[theirs + (share < 0.5f ? 0 : 1)];
            float4 between = normalize(frame + (dot(frame, theirFrame) < 0 ? -theirFrame : theirFrame));
            pull += there + MultQuaternionAndVector(between, home - theirHome) - here;
            drag += there - before - speed;
        }
        float3 along = here - g_HairVertexPositions[globalVertexIndex - 1].xyz;
        float3 off = along / max(dot(along, along), 1e-6f);
        pull = (pull - along * dot(pull, off)) * (g_Cohesion / NEIGHBOURS);
        drag = (drag - along * dot(drag, off)) * (RUBBING * sqrt(g_Cohesion) / NEIGHBOURS);
    }
    g_Pulls[ofGuide].pull = pull;
    g_Pulls[ofGuide].drag = drag;
}

[numthreads(THREAD_GROUP_SIZE, 1, 1)]
void HoldTogether(uint GIndex : SV_GroupIndex,
    uint3 GId : SV_GroupID,
    uint3 DTid : SV_DispatchThreadID)
{
    uint globalStrandIndex, localStrandIndex, globalVertexIndex, localVertexIndex, numVerticesInTheStrand, indexForSharedMem, strandType;
    CalcIndicesInVertexLevelMaster(GIndex, GId.x, globalStrandIndex, localStrandIndex, globalVertexIndex, localVertexIndex, numVerticesInTheStrand, indexForSharedMem, strandType);
    uint ofGuide = OfGuide(globalVertexIndex);
    if (localVertexIndex > 2 && !IsMovable(g_HairVertexPositions[globalVertexIndex]))
        return;
    g_HairVertexPositions[globalVertexIndex].xyz += g_Pulls[ofGuide].pull;
    g_HairVertexPositionsPrev[ofGuide].xyz -= g_Pulls[ofGuide].drag;
}

//--------------------------------------------------------------------------------------
//
//  StrandHair: RemoveKinks
//
//  Hair resists a kink far more than a wide bend, but the local shape constraint treats both alike: soft enough to hang
//  naturally, it lets a strand that is pushed against a collar crumple into a zigzag. This smooths each strand and then
//  undoes the smoothing for everything but the shortest waves (Taubin's filter), measured from the authored shape so curls
//  stay.
//
// One thread computes one strand.
//
//--------------------------------------------------------------------------------------
#define KINK_SMOOTH  0.45f
#define KINK_RESTORE -0.47f
#define FRAME_FOLLOWS 0.2f  // in a step

[numthreads(THREAD_GROUP_SIZE, 1, 1)]
void RemoveKinks(uint GIndex : SV_GroupIndex,
    uint3 GId : SV_GroupID,
    uint3 DTid : SV_DispatchThreadID)
{
    uint localStrandIndex, globalStrandIndex, vertsPerStrand, rootVertex, strandType;
    CalcIndicesInStrandLevelMaster(GIndex, GId.x, globalStrandIndex, vertsPerStrand, rootVertex, strandType);

    // How far each vertex is off the middle of its neighbours in the authored shape, turned with the strand.
    float3 p[64];
    float3 authored[64];
    float4 frame = g_StrandLevelData[globalStrandIndex].skinningQuat;
    uint   rest = OfGuide(rootVertex);
    uint   i;
    for (i = 0; i < vertsPerStrand; ++i)
        p[i] = g_HairVertexPositions[rootVertex + i].xyz;
    authored[0] = 0;
    authored[vertsPerStrand - 1] = 0;
    g_StrandFrames[rest] = frame;
    for (i = 1; i < vertsPerStrand; ++i)
    {
        float3 r0 = g_InitialHairPositions[rest + i - 1].xyz;
        float3 r1 = g_InitialHairPositions[rest + i].xyz;
        float4 before = frame;
        frame = NextFrame(frame, r1 - r0, p[i] - p[i - 1]);
        // What is drawn around the strand turns with this, so it must not follow every twitch.
        float4 last = g_StrandFrames[rest + i];
        last = dot(last, frame) < 0 ? -last : last;
        g_StrandFrames[rest + i] = dot(last, last) > 0.5f ? normalize(lerp(last, frame, FRAME_FOLLOWS)) : frame;
        if (i > 1)  // turned halfway between the segments on its two sides
            authored[i - 1] = MultQuaternionAndVector(normalize(before + frame), (g_InitialHairPositions[rest + i - 2].xyz + r1) * 0.5f - r0);
    }

    [unroll]
    for (uint round = 0; round < 2; ++round)
    {
        float  amount = (round == 0 ? KINK_SMOOTH : KINK_RESTORE) * g_StepOver120th;
        float3 before = p[1];
        for (i = 2; i + 1 < vertsPerStrand; ++i)
        {
            float3 here = p[i];
            p[i] = here + amount * ((before + p[i + 1]) * 0.5f - here - authored[i]);
            before = here;
        }
    }
    for (i = 2; i + 1 < vertsPerStrand; ++i)
    {
        if (IsMovable(g_HairVertexPositions[rootVertex + i]))
            g_HairVertexPositions[rootVertex + i].xyz = p[i];
    }
}

//--------------------------------------------------------------------------------------
//
//  StrandHair: SolveStrandLength
//
//  Makes every segment its rest length, all at once. The iterations above fix one pair of vertices at a time, so a
//  heavy or fast strand still stretches after them. Here the corrections of one strand are the solution of one
//  tridiagonal system (Newton on the length constraints, equal masses), solved directly, root to tip and back.
//
// One thread computes one strand.
//
//--------------------------------------------------------------------------------------
[numthreads(THREAD_GROUP_SIZE, 1, 1)]
void SolveStrandLength(uint GIndex : SV_GroupIndex,
                       uint3 GId : SV_GroupID,
                       uint3 DTid : SV_DispatchThreadID)
{
    uint globalStrandIndex, numVerticesInTheStrand, globalRootVertexIndex, strandType;
    CalcIndicesInStrandLevelMaster(GIndex, GId.x, globalStrandIndex, numVerticesInTheStrand, globalRootVertexIndex, strandType);

    float3 p[THREAD_GROUP_SIZE];
    float3 dir[THREAD_GROUP_SIZE];     // of segment i, between vertices i and i + 1
    float  upper[THREAD_GROUP_SIZE];
    float  lambda[THREAD_GROUP_SIZE];
    float  moves[THREAD_GROUP_SIZE];   // 0 for a vertex that is fixed to the head

    const uint last = numVerticesInTheStrand - 1;
    const uint rest = OfGuide(globalRootVertexIndex);
    uint i;
    for (i = 0; i <= last; ++i)
    {
        p[i] = g_HairVertexPositions[globalRootVertexIndex + i].xyz;
        moves[i] = i > 1 && IsMovable(g_HairVertexPositions[globalRootVertexIndex + i]) ? 1 : 0;
    }

    for (uint iteration = 0; iteration < 3; ++iteration)
    {
        // Segment 0 joins the two vertices fixed to the head. Vertex 1 is fixed, so segment 1 moves only vertex 2; under a helmet more
        // are. Between two that are fixed there is nothing to correct, and in a straight piece held at both ends not every segment
        // can have its length: the last one is let go. Held at one end the pivot is never below 1.
        upper[0] = 0;
        lambda[0] = 0;
        dir[0] = float3(0, 0, 0);
        for (i = 1; i < last; ++i)
        {
            float3 d = p[i + 1] - p[i];
            float  len = max(length(d), 1e-6f);
            dir[i] = d / len;

            float error = len - g_HairRestLengthSRV[rest + i];
            float diagonal = moves[i] + moves[i + 1];
            float lower = i == 1 ? 0.0f : -dot(dir[i - 1], dir[i]) * moves[i];

            float pivot = diagonal - lower * upper[i - 1];
            bool  solved = pivot > 0.25f;
            lambda[i] = solved ? (error - lower * lambda[i - 1]) / pivot : 0;
            float3 next = i + 1 < last ? p[i + 2] - p[i + 1] : float3(0, 0, 0);
            float  nextLen = length(next);
            upper[i] = solved && nextLen > 1e-6f ? -dot(dir[i], next / nextLen) * moves[i + 1] / pivot : 0.0f;
        }
        for (i = last - 1; i > 1; --i)
            lambda[i - 1] -= upper[i - 1] * lambda[i];
        for (i = 1; i < last; ++i)
        {
            p[i] += lambda[i] * dir[i] * moves[i];
            p[i + 1] -= lambda[i] * dir[i] * moves[i + 1];
        }
    }

    for (i = 2; i <= last; ++i)
        g_HairVertexPositions[globalRootVertexIndex + i].xyz = p[i];
}
