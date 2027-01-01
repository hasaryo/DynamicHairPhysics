#include "TriangleTree.h"

#include <algorithm>
#include <array>

namespace DynamicHairPhysics::Strands
{
	TriangleTree::TriangleTree(std::vector<Triangle> a_triangles) : triangles_(std::move(a_triangles))
	{
		nodes_.reserve(triangles_.size());
		Build(0, static_cast<std::uint32_t>(triangles_.size()));
	}

	bool TriangleTree::Blocked(const Vec3& a_from, const Vec3& a_direction, float a_length) const
	{
		const auto                    inverted = [](float a_way) { return 1 / (std::abs(a_way) > 1e-9f ? a_way : 1e-9f); };
		const Vec3                    inverse{ inverted(a_direction.x), inverted(a_direction.y), inverted(a_direction.z) };
		std::array<std::uint32_t, 64> stack;
		std::size_t                   depth = 0;
		stack[depth++] = 0;
		while (depth) {
			const auto& node = nodes_[stack[--depth]];
			const Vec3  t0{ (node.low.x - a_from.x) * inverse.x, (node.low.y - a_from.y) * inverse.y, (node.low.z - a_from.z) * inverse.z };
			const Vec3  t1{ (node.high.x - a_from.x) * inverse.x, (node.high.y - a_from.y) * inverse.y, (node.high.z - a_from.z) * inverse.z };
			const Vec3  in = Min(t0, t1), out = Max(t0, t1);
			if ((std::max)({ in.x, in.y, in.z, 0.0f }) > (std::min)({ out.x, out.y, out.z, a_length })) {
				continue;
			}
			if (!node.count) {
				stack[depth++] = node.first;
				stack[depth++] = node.second;
				continue;
			}
			for (std::uint32_t i = node.first; i < node.first + node.count; ++i) {
				const auto& [a, ab, ac] = triangles_[i];
				const Vec3  p = Cross(a_direction, ac);
				const float determinant = Dot(ab, p);
				if (std::abs(determinant) < 1e-9f) {
					continue;
				}
				const Vec3  s = a_from - a, q = Cross(s, ab);
				const float u = Dot(s, p) / determinant, v = Dot(a_direction, q) / determinant, t = Dot(ac, q) / determinant;
				if (u >= 0 && v >= 0 && u + v <= 1 && t > 0 && t < a_length) {
					return true;
				}
			}
		}
		return false;
	}

	std::uint32_t TriangleTree::Build(std::uint32_t a_first, std::uint32_t a_count)
	{
		const auto index = static_cast<std::uint32_t>(nodes_.size());
		nodes_.emplace_back();
		Vec3 low{ 1e9f, 1e9f, 1e9f }, high{ -1e9f, -1e9f, -1e9f };
		for (std::uint32_t i = a_first; i < a_first + a_count; ++i) {
			const auto& [a, ab, ac] = triangles_[i];
			low = Min(low, Min(a, Min(a + ab, a + ac)));
			high = Max(high, Max(a, Max(a + ab, a + ac)));
		}
		Node node{ low, high, a_first, 0, a_count };
		if (a_count > 4) {
			const Vec3 size = high - low;
			const auto key = [&](const Triangle& t) {
				const Vec3 middle = t.a * 3 + t.ab + t.ac;
				return size.x >= size.y && size.x >= size.z ? middle.x : size.y >= size.z ? middle.y : middle.z;
			};
			const std::uint32_t half = a_count / 2;
			std::nth_element(triangles_.begin() + a_first, triangles_.begin() + a_first + half, triangles_.begin() + a_first + a_count,
				[&](const Triangle& x, const Triangle& y) { return key(x) < key(y); });
			node.count = 0;
			node.first = Build(a_first, half);
			node.second = Build(a_first + half, a_count - half);
		}
		nodes_[index] = node;
		return index;
	}
}
