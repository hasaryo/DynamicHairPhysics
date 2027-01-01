#pragma once

#include "TriangleTree.h"

#include <span>

// From StrandHair (see NOTICE.txt).
namespace DynamicHairPhysics::Strands
{
	inline constexpr float kInsideApart = 1;  // units

	// The space that belongs to a body and what it wears: the inside of both, the gap between them, the space in a collar around the
	// neck. A mesh does not tell: armor is open at the neck, at the waist and under each plate, it is in several pieces that go
	// through each other, and half of them are single sheets. So this takes the hair's view of it. Inside is where a lock of hair does
	// not get from the sides, being too thick for it. That it could drop in from above does not count: it would not come out again.
	// Nor does it come from below.
	class Inside
	{
	public:
		// A character who stands upright, with the head at the origin.
		explicit Inside(std::span<const TriangleTree::Triangle> a_triangles);

		struct Point
		{
			Vec3          at;
			float         depth;   // units to where the inside ends
			std::uint32_t corner;  // of the nearest triangles, about: three times its number, and which of its corners
		};
		// All of it, in points kInsideApart from each other along the three axes.
		[[nodiscard]] std::span<const Point> Points() const { return points_; }
		// To the nearest of them.
		[[nodiscard]] bool Contains(const Vec3& a_at) const;

	private:
		Vec3                      low_;
		int                       width_{ 0 }, depth_{ 0 }, height_{ 0 };
		std::vector<std::uint8_t> inside_;
		std::vector<Point>        points_;
	};
}
