#include "OuterSurface.h"

#include "Inside.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <numbers>
#include <numeric>
#include <thread>
#include <tuple>

namespace DynamicHairPhysics::Strands
{
	namespace
	{
		constexpr int   kDirections = 64;
		// Collars open upward, and hair that falls in from there does not come out again: only the view to the sides counts.
		constexpr float kHighest = 0.3f, kLowest = -0.8f;  // sines
		constexpr float kFar = 40;
		constexpr float kFolds = 0.5f;  // cosine: a neighbour that turns away by more does not carry the surface on

		// Where what is left of a mesh ends. Not where it only goes on under something else, as the neck does in a collar: what is
		// behind the last triangle there is still inside.
		void FindRims(ColliderMesh& a_mesh, std::span<const std::uint8_t> a_outside, std::span<const Vec3> a_normals)
		{
			// The same place may be several vertices, for the sake of textures.
			std::vector<std::uint32_t> order(a_mesh.vertices.size()), place(a_mesh.vertices.size());
			std::iota(order.begin(), order.end(), 0);
			const auto key = [&](std::uint32_t v) { const auto& p = a_mesh.vertices[v].position; return std::tuple(p.x, p.y, p.z); };
			std::ranges::sort(order, {}, key);
			for (std::size_t i = 0; i < order.size(); ++i) {
				place[order[i]] = i && key(order[i]) == key(order[i - 1]) ? place[order[i - 1]] : order[i];
			}

			struct Side
			{
				std::uint32_t low, high, triangle, corner;
			};
			std::vector<Side> sides;
			for (std::uint32_t i = 0; i + 2 < a_mesh.triangles.size(); i += 3) {
				for (std::uint32_t k = 0; k < 3; ++k) {
					const auto a = place[a_mesh.triangles[i + k]], b = place[a_mesh.triangles[i + (k + 1) % 3]];
					sides.push_back({ (std::min)(a, b), (std::max)(a, b), i / 3, k });
				}
			}
			const auto edge = [](const Side& a_side) { return std::pair(a_side.low, a_side.high); };
			std::ranges::sort(sides, {}, edge);

			std::vector<std::uint8_t> ends(a_mesh.vertices.size());
			a_mesh.rims.assign(a_mesh.triangles.size() / 3, 0);
			for (auto first = sides.begin(); first != sides.end();) {
				const auto last = std::ranges::find_if(first, sides.end(), [&](const Side& a_side) { return edge(a_side) != edge(*first); });
				for (auto side = first; side != last; ++side) {
					const bool goesOn = std::any_of(first, last, [&](const Side& a_other) {
						return a_other.triangle != side->triangle && (a_outside[a_other.triangle] || Dot(a_normals[a_other.triangle], a_normals[side->triangle]) > kFolds);
					});
					if (a_outside[side->triangle] && !goesOn) {
						a_mesh.rims[side->triangle] |= static_cast<std::uint8_t>(1 << side->corner);
						ends[side->low] = ends[side->high] = 1;
					}
				}
				first = last;
			}
			for (std::size_t i = 0; i < a_mesh.triangles.size(); ++i) {
				a_mesh.rims[i / 3] |= static_cast<std::uint8_t>(ends[place[a_mesh.triangles[i]]] << (3 + i % 3));
			}
		}
	}

	std::vector<ColliderMesh> OuterSurface(std::span<const ColliderMesh> a_meshes, std::span<const Mat4> a_bones, float a_leastSky)
	{
		std::vector<TriangleTree::Triangle> triangles;
		std::vector<std::vector<Mat4>>      skinTo;  // the common space, for each vertex of each mesh
		std::size_t                         firstBone = 0;
		for (const auto& mesh : a_meshes) {
			std::vector<Vec3> posed(mesh.vertices.size());
			auto&             to = skinTo.emplace_back(mesh.vertices.size(), Mat4{ .m = {} });
			for (std::size_t v = 0; v < posed.size(); ++v) {
				const auto& in = mesh.vertices[v];
				const float weights[4]{ in.weights.x, in.weights.y, in.weights.z, in.weights.w };
				float       total = 0;
				for (int k = 0; k < 4; ++k) {
					const std::size_t bone = (in.bones >> (8 * k)) & 0xFF;
					if (weights[k] > 0 && bone < mesh.boneCount && firstBone + bone < a_bones.size()) {
						for (int i = 0; i < 16; ++i) {
							to[v].m[i / 4][i % 4] += a_bones[firstBone + bone].m[i / 4][i % 4] * weights[k];
						}
						total += weights[k];
					}
				}
				for (int i = 0; i < 16; ++i) {
					to[v].m[i / 4][i % 4] = total > 0 ? to[v].m[i / 4][i % 4] / total : Mat4{}.m[i / 4][i % 4];
				}
				posed[v] = total > 0 ? to[v].Apply(in.position) : Vec3{};
			}
			for (std::size_t t = 0; t + 2 < mesh.triangles.size(); t += 3) {
				const Vec3 a = posed[mesh.triangles[t]];
				triangles.push_back({ a, posed[mesh.triangles[t + 1]] - a, posed[mesh.triangles[t + 2]] - a });
			}
			firstBone += mesh.boneCount;
		}
		if (triangles.empty()) {
			return { a_meshes.begin(), a_meshes.end() };
		}

		std::array<Vec3, kDirections> directions;
		for (int i = 0; i < kDirections; ++i) {
			const float z = kHighest - (kHighest - kLowest) * (static_cast<float>(i) + 0.5f) / kDirections;
			const float angle = std::numbers::pi_v<float> * (1 + std::sqrt(5.0f)) * (static_cast<float>(i) + 0.5f);
			const float radius = std::sqrt(1 - z * z);
			// The 1e-5 has no meaning, but without it a few plates of the Daedric armor for men come out otherwise, and a little worse.
			directions[i] = Normalize({ radius * std::cos(angle) + 1e-5f, radius * std::sin(angle) + 1e-5f, z + 1e-5f });
		}

		const Inside inside(triangles);
		// A wall that hair cannot touch, as in the gap between two plates, is not a side of anything to it.
		const auto touched = [&](const TriangleTree::Triangle& a_triangle, const Vec3& a_normal) {
			const auto& [a, ab, ac] = a_triangle;
			for (const auto& [b, c] : { std::pair{ 1.0f, 1.0f }, { 0.5f, 0.5f }, { 2.0f, 0.5f }, { 0.5f, 2.0f } }) {
				for (const float off : { 1.0f, 1.6f, 2.2f }) {
					if (!inside.Contains(a + (ab * b + ac * c) / 3 + a_normal * (off * kInsideApart))) {
						return true;
					}
				}
			}
			return false;
		};

		std::vector<ColliderMesh> out(a_meshes.begin(), a_meshes.end());
		// Each point goes along with a vertex next to it, as if it were part of the same mesh.
		const auto mark = [&] {
			std::vector<std::size_t> ends;  // of each mesh, in corners
			for (const auto& mesh : a_meshes) {
				ends.push_back((ends.empty() ? 0 : ends.back()) + mesh.triangles.size() / 3 * 3);
			}
			for (const auto& [at, depth, corner] : inside.Points()) {
				const auto  mesh = static_cast<std::size_t>(std::ranges::upper_bound(ends, corner) - ends.begin());
				const auto  vertex = a_meshes[mesh].triangles[corner - (mesh ? ends[mesh - 1] : 0)];
				const auto& like = a_meshes[mesh].vertices[vertex];
				if (const Vec3 skin = skinTo[mesh][vertex].AffineInverse().Apply(at); std::isfinite(skin.x + skin.y + skin.z)) {
					out[mesh].inside.push_back({ { skin, like.bones, like.weights }, depth });
				}
			}
		};

		const TriangleTree        tree(triangles);
		std::vector<std::uint8_t> outside(triangles.size());
		std::vector<Vec3>         normals(triangles.size());
		std::atomic<std::size_t>  next{ 0 };
		const auto                work = [&] {
			constexpr std::size_t kBatch = 128;
			for (std::size_t first; (first = next.fetch_add(kBatch)) < triangles.size();) {
				for (std::size_t i = first; i < (std::min)(first + kBatch, triangles.size()); ++i) {
					const auto& [a, ab, ac] = triangles[i];
					const Vec3 normal = normals[i] = Normalize(Cross(ab, ac));
					if (!touched(triangles[i], normal)) {
						continue;
					}
					const Vec3 from = a + (ab + ac) / 3 + normal * 0.05f;
					float      sky = 0, all = 0;
					for (const auto& direction : directions) {
						const float facing = Dot(direction, normal);
						if (facing > 0.05f) {
							all += facing;
							sky += tree.Blocked(from, direction, kFar) ? 0 : facing;
						}
					}
					outside[i] = sky >= a_leastSky * all;
				}
			}
		};
		{
			std::vector<std::jthread> helpers;
			helpers.emplace_back(mark);
			for (unsigned i = 1; i < std::clamp(std::thread::hardware_concurrency() / 2, 1u, 6u); ++i) {
				helpers.emplace_back(work);
			}
			work();
		}

		std::size_t first = 0;
		for (auto& mesh : out) {
			const std::size_t count = mesh.triangles.size() / 3;
			FindRims(mesh, std::span(outside).subspan(first, count), std::span(normals).subspan(first, count));
			std::size_t kept = 0;
			for (std::size_t t = 0; t < count; ++t) {
				if (outside[first + t]) {
					std::copy_n(mesh.triangles.begin() + static_cast<std::ptrdiff_t>(3 * t), 3, mesh.triangles.begin() + static_cast<std::ptrdiff_t>(3 * kept));
					mesh.rims[kept++] = mesh.rims[t];
				}
			}
			mesh.triangles.resize(3 * kept);
			mesh.rims.resize(kept);
			first += count;
		}
		return out;
	}
}
