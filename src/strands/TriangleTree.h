#pragma once

#include "VectorMath.h"

#include <cstdint>
#include <vector>

// From StrandHair (see NOTICE.txt).
namespace DynamicHairPhysics::Strands
{
	// Triangles, sorted into a tree of boxes that answers one question quickly: is anything in the way?
	class TriangleTree
	{
	public:
		struct Triangle
		{
			Vec3 a, ab, ac;  // a corner, and the ways from it to the others
		};

		// At least one.
		explicit TriangleTree(std::vector<Triangle> a_triangles);

		// a_direction: one unit long.
		[[nodiscard]] bool Blocked(const Vec3& a_from, const Vec3& a_direction, float a_length) const;

	private:
		struct Node
		{
			Vec3          low, high;
			std::uint32_t first{ 0 }, second{ 0 }, count{ 0 };  // count 0: first and second are nodes
		};
		std::uint32_t Build(std::uint32_t a_first, std::uint32_t a_count);

		std::vector<Triangle> triangles_;
		std::vector<Node>     nodes_;
	};
}
