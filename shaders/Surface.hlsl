// From StrandHair (see NOTICE.txt).
// Which way the surface of a head of hair faces at a point: away from the middle of the head, and farther down away from the body it
// hangs around, as if that were a plain torso, flatter than it is wide. In simulation space, whose origin is the head bone.

#define FLATNESS 4.0f

float3 AwayFromBody(float3 at, float3 chest, float3 right, float3 front)
{
    float3 from = at - chest;
    float3 way = right * dot(from, right) / FLATNESS + front * dot(from, front);
    float  far = length(way);
    return far > 1e-3f ? way / far : -front;
}

float3 HairFaces(float3 at, float3 head, float3 chest, float3 right, float3 front, float3 up)
{
    float3 from = at - head;
    from -= up * min(dot(from, up), 0) * 0.75f;  // below the middle of the head hair hangs: it faces sideways, not down
    return normalize(lerp(normalize(from), AwayFromBody(at, chest, right, front), smoothstep(-3.0f, -11.0f, dot(at, up))));
}
