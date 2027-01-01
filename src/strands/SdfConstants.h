#pragma once

#include "MeshCollider.h"

// From StrandHair (see NOTICE.txt).
namespace DynamicHairPhysics::Strands
{
	struct SdfConstants  // ConstBuffer_SDF in TressFXSDFCollision.hlsl
	{
		Vec4          origin;
		float         cellSize;
		int           cells[3];
		int           spreadBy;
		int           whichSpread;
		float         margin;
		int           vertsPerStrand;
		int           totalVertices;
		float         friction;
		float         deepestRest;
		std::uint32_t strandStride;
		Mat4          bodyStep{ .m = {} };
		Mat4          bodyMove{ .m = {} };
		Vec3          originShift;
		float         activity{ 1 };
		Vec3          scalpCenter;
		std::uint32_t drawnPerGuide;
		float         pressing{ 1 };
		std::uint32_t placedPerGuide{ 0 };
		float         thickness{ 0 };
		float         markCell{ 0 };
		Vec4          chestAt, chestRight, chestFront, chestUp;
		Vec3          headAt;
		float         tied{ 0 };
		Quat          headTurn;

		void SetVolume(const MeshCollider::Volume& a_volume, const Vec3& a_moved)
		{
			const Vec3 at = a_volume.origin + a_moved;
			origin = { at.x, at.y, at.z, 0 };
			cellSize = a_volume.cellSize;
			std::copy_n(a_volume.cells, 3, cells);
		}

		void SetChest(const Vec3& a_at, const Quat& a_rotation)
		{
			const auto pad = [](const Vec3& v) { return Vec4{ v.x, v.y, v.z, 0 }; };
			chestAt = pad(a_at);
			chestRight = pad(a_rotation.Rotate({ 1, 0, 0 }));
			chestFront = pad(a_rotation.Rotate({ 0, 1, 0 }));
			chestUp = pad(a_rotation.Rotate({ 0, 0, 1 }));
		}
	};
	static_assert(sizeof(SdfConstants) == 336);
}
