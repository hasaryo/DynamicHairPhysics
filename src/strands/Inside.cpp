#include "Inside.h"

#include <algorithm>
#include <cmath>

namespace DynamicHairPhysics::Strands
{
	namespace
	{
		constexpr float         kLock = 2.236f;  // units: half as thick as the gaps hair does not get into. Between cells: √5
		constexpr float         kReach = 120;    // units around the head. No hair is longer
		constexpr std::uint32_t kNone = ~0u;
	}

	bool Inside::Contains(const Vec3& a_at) const
	{
		const Vec3 at = (a_at - low_) * (1 / kInsideApart);
		const auto x = std::lround(at.x), y = std::lround(at.y), z = std::lround(at.z);
		return x >= 0 && y >= 0 && z >= 0 && x < width_ && y < depth_ && z < height_ && inside_[x + width_ * (y + static_cast<std::size_t>(depth_) * z)];
	}

	Inside::Inside(std::span<const TriangleTree::Triangle> a_triangles)
	{
		constexpr float kCell = kInsideApart;
		constexpr int   kBall = static_cast<int>(kLock / kCell);
		Vec3            low{ kReach, kReach, kReach }, high = low * -1.0f;
		for (const auto& [a, ab, ac] : a_triangles) {
			low = Min(low, Min(a, Min(a + ab, a + ac)));
			high = Max(high, Max(a, Max(a + ab, a + ac)));
		}
		low = Max(low, Vec3{ -kReach, -kReach, -kReach });
		high = Min(high, Vec3{ kReach, kReach, kReach });
		if (!(low.x < high.x && low.y < high.y && low.z <= high.z)) {
			return;
		}
		// With room for the ball to go around everything.
		constexpr int kRoom = 2 * kBall + 2;
		low = low - Vec3{ kRoom * kCell, kRoom * kCell, kRoom * kCell };
		const auto cells = [&](float a_length) { return static_cast<int>(std::ceil(a_length / kCell)) + kRoom + 1; };
		const int  width = cells(high.x - low.x), depth = cells(high.y - low.y), height = cells(high.z - low.z);
		const int  layer = width * depth;
		const auto index = [&](int x, int y, int z) { return x + width * y + layer * z; };

		// Where there is a surface, and which corner of a triangle is there.
		std::vector<std::uint32_t> corner(static_cast<std::size_t>(layer) * height, kNone);
		std::vector<int>           surface;
		for (std::uint32_t t = 0; t < a_triangles.size(); ++t) {
			const auto& [a, ab, ac] = a_triangles[t];
			const int steps = std::clamp(static_cast<int>(std::ceil((std::max)({ Length(ab), Length(ac), Length(ac - ab) }) / (0.45f * kCell))), 1, 1000);
			for (int i = 0; i <= steps; ++i) {
				for (int k = 0; i + k <= steps; ++k) {
					const float b = static_cast<float>(i) / static_cast<float>(steps), c = static_cast<float>(k) / static_cast<float>(steps);
					const Vec3  at = (a + ab * b + ac * c - low) * (1 / kCell);
					const int   x = static_cast<int>(std::lround(at.x)), y = static_cast<int>(std::lround(at.y)), z = static_cast<int>(std::lround(at.z));
					if (x < kRoom / 2 || y < kRoom / 2 || z < kRoom / 2 || x >= width - kRoom / 2 || y >= depth - kRoom / 2 || z >= height - kRoom / 2) {
						continue;
					}
					if (auto& here = corner[index(x, y, z)]; here == kNone) {
						here = 3 * t + (b > 0.5f ? 1 : c > 0.5f ? 2 : 0);
						surface.push_back(index(x, y, z));
					}
				}
			}
		}

		// It may touch a surface, and fills all of its space then: where it does one and not the other, solid stands out over a rim.
		std::vector<int> ball, within;
		for (int z = -kBall; z <= kBall; ++z) {
			for (int y = -kBall; y <= kBall; ++y) {
				for (int x = -kBall; x <= kBall; ++x) {
					const float squared = static_cast<float>(x * x + y * y + z * z) * kCell * kCell;
					if (squared < kLock * kLock + 0.01f) {
						ball.push_back(index(x, y, z));
					}
					if (squared < kLock * kLock - 0.01f) {
						within.push_back(index(x, y, z));
					}
				}
			}
		}

		enum : std::uint8_t
		{
			kOpen,      // the middle of the ball could be here
			kTooClose,  // to a surface
			kReached
		};
		std::vector<std::uint8_t> middle(corner.size(), kOpen);
		for (const int at : surface) {
			for (const int by : within) {
				middle[at + by] = kTooClose;
			}
		}
		// Layer by layer: what the ball gets to from beside the character.
		std::vector<int> reached, way;
		for (int z = 0; z < height; ++z) {
			const auto go = [&](int a_to) {
				if (middle[a_to] == kOpen) {
					middle[a_to] = kReached;
					way.push_back(a_to);
				}
			};
			go(z * layer);
			while (!way.empty()) {
				const int at = way.back(), x = at % width, y = at % layer / width;
				way.pop_back();
				reached.push_back(at);
				if (x > 0) go(at - 1);
				if (x + 1 < width) go(at + 1);
				if (y > 0) go(at - width);
				if (y + 1 < depth) go(at + width);
			}
		}
		std::vector<std::uint8_t> inside(corner.size(), 1);
		for (const int at : reached) {
			const int  x = at % width, y = at % layer / width, z = at / layer;
			const bool edge = x < kBall || y < kBall || z < kBall || x >= width - kBall || y >= depth - kBall || z >= height - kBall;
			if (inside[at] = 0; edge) {
				continue;  // far from everything
			}
			// In the open the ones around it are reached as well.
			if (middle[at - 1] == kReached && middle[at + 1] == kReached && middle[at - width] == kReached && middle[at + width] == kReached && middle[at - layer] == kReached && middle[at + layer] == kReached) {
				continue;
			}
			for (const int by : ball) {
				inside[at + by] = 0;
			}
		}
		for (const int at : surface) {
			inside[at] = 1;
		}

		// Both of these go from cell to cell, from where it is known into the middle.
		const auto spread = [&](std::vector<int> a_next, auto&& a_take) {
			std::vector<int> now;
			while (!a_next.empty()) {
				now.swap(a_next);
				a_next.clear();
				for (const int at : now) {
					const int x = at % width, y = at % layer / width, z = at / layer;
					if (x < 1 || y < 1 || z < 1 || x + 1 >= width || y + 1 >= depth || z + 1 >= height) {
						continue;
					}
					for (const int by : { -1, 1, -width, width, -layer, layer }) {
						if (inside[at + by] && a_take(at, at + by)) {
							a_next.push_back(at + by);
						}
					}
				}
			}
		};
		// Each goes along with what is nearest.
		spread(surface, [&](int a_from, int a_to) { return corner[a_to] == kNone && (corner[a_to] = corner[a_from], true); });
		// How far it is to the nearest place in the open.
		const auto place = [&](int a_at) { return Vec3{ static_cast<float>(a_at % width), static_cast<float>(a_at % layer / width), static_cast<float>(a_at / layer) }; };
		std::vector<int> open(inside.size(), -1), ends;
		for (std::size_t i = 0; i < inside.size(); ++i) {
			const int at = static_cast<int>(i), x = at % width, y = at % layer / width;
			if (!inside[i] && x > 0 && y > 0 && at >= layer && x + 1 < width && y + 1 < depth && at < layer * (height - 1) &&
				(inside[at - 1] || inside[at + 1] || inside[at - width] || inside[at + width] || inside[at - layer] || inside[at + layer])) {
				open[at] = at;
				ends.push_back(at);
			}
		}
		spread(std::move(ends), [&](int a_from, int a_to) {
			if (open[a_to] >= 0 && Length(place(open[a_from]) - place(a_to)) >= Length(place(open[a_to]) - place(a_to)) - 1e-3f) {
				return false;
			}
			open[a_to] = open[a_from];
			return true;
		});
		for (std::size_t i = 0; i < inside.size(); ++i) {
			if (inside[i] && corner[i] != kNone && open[i] >= 0) {
				const Vec3 at = place(static_cast<int>(i));
				points_.push_back({ low + at * kCell, (Length(place(open[i]) - at) - 0.5f) * kCell, corner[i] });
			}
		}
		low_ = low;
		width_ = width, depth_ = depth, height_ = height;
		inside_ = std::move(inside);
	}
}
