#pragma once

#include "strands/MeshCollider.h"

#include <span>
#include <vector>

// From StrandHair (see NOTICE.txt): the body and armor of a character, read out of the game for its hair to keep out of. For the
// "AMD TressFX" physics mode; this mod's own solver has its simpler colliders (ColliderRig.h).
namespace DynamicHairPhysics::TressFx
{
	// The world is given relative to an anchor near the actor: at the far ends of the map a float is only good to about
	// 0.02 units, which would show as trembling.
	[[nodiscard]] inline Strands::Vec3 Relative(const RE::NiPoint3& a_point, const RE::NiPoint3& a_anchor)
	{
		return { a_point.x - a_anchor.x, a_point.y - a_anchor.y, a_point.z - a_anchor.z };
	}
	[[nodiscard]] Strands::Mat4 ToMatrix(const RE::NiTransform& a_transform, const RE::NiPoint3& a_anchor);
	[[nodiscard]] Strands::Pose ToPose(const RE::NiTransform& a_transform, const RE::NiPoint3& a_anchor);

	// How the vertices of a mesh lie in memory.
	struct VertexLayout
	{
		static constexpr std::uint32_t kNone = 0xFFFFFFFF;

		std::uint32_t stride{ 0 };
		std::uint32_t uv{ kNone };        // two half floats
		std::uint32_t skin{ kNone };      // four weights as half floats, then four 8-bit bone numbers
		bool          positions{ true };  // three floats at the start of each. False: they are in a block of their own (BSDynamicTriShape)
	};
	[[nodiscard]] VertexLayout LayoutOf(const RE::BSGraphics::VertexDesc& a_desc);
	// The texture coordinates of a skinned mesh, one for each vertex. Nothing if they cannot be read.
	[[nodiscard]] std::vector<Strands::Vec2> ReadTexture(const RE::BSTriShape& a_mesh, std::size_t a_vertices);

	struct CharacterMesh
	{
		struct Bone
		{
			RE::NiPointer<RE::NiAVObject> object;
			Strands::Mat4                 skinToBone;
			bool                          attached{ false };  // the mesh itself hangs on it, such as a weapon, and can be taken off
		};

		std::vector<Strands::ColliderMesh> meshes;
		std::vector<Bone>                  bones;  // of every mesh, in order
	};

	// What of a character is not there for hair to keep out of: headgear, which it is fitted under, and the hair itself.
	struct LeftOut
	{
		std::vector<const RE::NiAVObject*> objects;  // may be gone with the next frame
	};
	[[nodiscard]] LeftOut FindLeftOut(const RE::BSGeometry& a_hair, std::span<const RE::NiPointer<RE::BSTriShape>> a_meshes);

	// Changes when the character puts something on or takes it off.
	[[nodiscard]] std::size_t   CharacterStamp(RE::NiAVObject& a_root, const RE::NiAVObject& a_head, const LeftOut& a_leftOut);
	[[nodiscard]] CharacterMesh CopyCharacter(RE::NiAVObject& a_root, const RE::NiAVObject& a_head, const LeftOut& a_leftOut);
}
