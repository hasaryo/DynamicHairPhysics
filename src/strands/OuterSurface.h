#pragma once

#include "MeshCollider.h"

// From StrandHair (see NOTICE.txt).
namespace DynamicHairPhysics::Strands
{
	// The meshes without the triangles that cannot be seen from outside: skin under armor, the inner side of plates. To a distance
	// field the gap between two layers is as good as open air, so hair would get into it and stay. Where that leaves a surface with
	// an end, it says so (ColliderMesh::rims), and it marks what is inside (ColliderMesh::inside).
	// a_bones: skin space to one common space, for every bone of every mesh in order: the character standing upright in any natural
	// pose, the head at the origin.
	// Takes a while (0.1 to 0.2 s), so not for the thread that draws.
	[[nodiscard]] std::vector<ColliderMesh> OuterSurface(std::span<const ColliderMesh> a_meshes, std::span<const Mat4> a_bones, float a_leastSky = 0.45f);
}
