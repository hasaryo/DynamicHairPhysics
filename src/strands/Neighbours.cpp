#include "Neighbours.h"

#include "Parallel.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numeric>

namespace DynamicHairPhysics::Strands
{
	namespace
	{
		constexpr float         kReach = 1.6f;                    // units: farther apart strands are not side by side
		constexpr std::array    kLook{ 0.35f, 0.6f, 0.8f, 1.0f };  // along the strand: where they are compared
		constexpr std::uint32_t kMostAsked = 1500;                // strands that can be chosen as neighbours; more are not needed
		constexpr std::size_t   kChosen = 5;                      // by each strand; with those that chose it that makes some more
		constexpr Vec3          kNeck{ 0, -1.5f, 0 };             // what hair lies around, whatever the height

		// Every vertex, by the cube of space it is in.
		class Cubes
		{
		public:
			Cubes(std::span<const Vec3> a_strands, std::uint32_t verts, std::uint32_t a_every) : points_(a_strands)
			{
				std::vector<std::uint32_t> vertices;
				for (std::uint32_t strand = 0; strand < a_strands.size() / verts; strand += a_every) {
					for (std::uint32_t v = 0; v < verts; ++v) {
						vertices.push_back(strand * verts + v);
					}
				}
				first_.assign(kBuckets + 1, 0);
				for (const auto vertex : vertices) {
					++first_[Bucket(Cube(points_[vertex])) + 1];
				}
				for (std::size_t i = 1; i < first_.size(); ++i) {
					first_[i] += first_[i - 1];
				}
				auto next = first_;
				sorted_.resize(vertices.size());
				for (const auto vertex : vertices) {
					sorted_[next[Bucket(Cube(points_[vertex]))]++] = vertex;
				}
			}

			// a_do(vertex, distance) for each one within kReach.
			template <class F>
			void Near(const Vec3& a_point, F&& a_do) const
			{
				const auto middle = Cube(a_point);
				for (int i = 0; i < 27; ++i) {
					const std::array cube{ middle[0] + i % 3 - 1, middle[1] + i / 3 % 3 - 1, middle[2] + i / 9 - 1 };
					const auto       bucket = Bucket(cube);
					for (auto at = first_[bucket]; at < first_[bucket + 1]; ++at) {
						const Vec3& point = points_[sorted_[at]];
						if (const float distance = Length(point - a_point); distance < kReach && Cube(point) == cube) {  // others may share its bucket
							a_do(sorted_[at], distance);
						}
					}
				}
			}

		private:
			static constexpr std::size_t kBuckets = 16384;

			static std::array<int, 3> Cube(const Vec3& p) { return { static_cast<int>(std::floor(p.x / kReach)), static_cast<int>(std::floor(p.y / kReach)), static_cast<int>(std::floor(p.z / kReach)) }; }
			static std::size_t        Bucket(const std::array<int, 3>& c) { return (static_cast<std::size_t>(c[0] * 73856093) ^ static_cast<std::size_t>(c[1] * 19349663) ^ static_cast<std::size_t>(c[2] * 83492791)) % kBuckets; }

			std::span<const Vec3>      points_;
			std::vector<std::uint32_t> first_, sorted_;
		};

		// Where along a strand it is closest to a point, in vertices, near the vertex that is.
		float Along(const Vec3* a_strand, std::uint32_t a_verts, std::uint32_t a_vertex, const Vec3& a_point)
		{
			float best = static_cast<float>(a_vertex), least = Length(a_strand[a_vertex] - a_point);
			for (std::uint32_t from = a_vertex ? a_vertex - 1 : 0; from <= a_vertex && from + 1 < a_verts; ++from) {
				const Vec3  way = a_strand[from + 1] - a_strand[from];
				const float share = std::clamp(Dot(a_point - a_strand[from], way) / (std::max)(Dot(way, way), 1e-9f), 0.0f, 1.0f);
				if (const float distance = Length(a_strand[from] + way * share - a_point); distance < least) {
					least = distance;
					best = static_cast<float>(from) + share;
				}
			}
			return best;
		}
	}

	Neighbours Neighbours::Find(std::span<const Vec3> a_strands, std::uint32_t a_vertsPerStrand)
	{
		constexpr float     kInfinity = std::numeric_limits<float>::infinity();
		const std::uint32_t verts = a_vertsPerStrand, count = static_cast<std::uint32_t>(a_strands.size() / verts);
		const Cubes         cubes(a_strands, verts, (std::max)(count / kMostAsked, 1u));
		const auto          around = [](const Vec3& p) { return Length({ p.x - kNeck.x, p.y - kNeck.y, 0 }); };

		struct Met  // another strand, at each place where they are compared
		{
			std::array<float, kLook.size()>         distance;
			std::array<std::uint32_t, kLook.size()> vertex;
		};
		struct Candidate
		{
			float  distance;
			Beside beside;
		};
		struct Choice
		{
			std::size_t                 count{ 0 };
			std::array<Beside, kChosen> beside;
		};
		std::vector<Choice> choices(count);

		Neighbours out;
		out.beside.resize(static_cast<std::size_t>(count) * kEach);
		out.layers.resize(count, 0.5f);
		InParallel(count, [&](Pieces& a_pieces) {
			std::vector<Met>           met(count);
			std::vector<std::uint32_t> who;
			std::vector<Candidate>     candidates;
			for (auto& one : met) {
				one.distance.fill(kInfinity);
			}
			for (std::uint32_t begin, end; a_pieces.Take(begin, end);) {
				for (std::uint32_t strand = begin; strand < end; ++strand) {
					std::array<std::uint32_t, kLook.size()> places;
					who.clear();
					for (std::size_t k = 0; k < kLook.size(); ++k) {
						places[k] = static_cast<std::uint32_t>(std::lround(kLook[k] * static_cast<float>(verts - 1)));
						cubes.Near(a_strands[strand * verts + places[k]], [&](std::uint32_t a_vertex, float a_distance) {
							const std::uint32_t other = a_vertex / verts;
							if (other == strand) {
								return;
							}
							auto& one = met[other];
							if (std::ranges::all_of(one.distance, [](float d) { return d == kInfinity; })) {
								who.push_back(other);
							}
							if (a_distance < one.distance[k]) {
								one.distance[k] = a_distance;
								one.vertex[k] = a_vertex % verts;
							}
						});
					}

					// Side by side for most of the way: strands that go to different sides of a shoulder have nothing to do with each other.
					candidates.clear();
					int under = 0, all = 0;
					for (const auto other : who) {
						auto&       one = met[other];
						std::size_t first = 0, last = kLook.size() - 1;
						while (one.distance[first] == kInfinity) {
							++first;
						}
						while (one.distance[last] == kInfinity) {
							--last;
						}
						float sum = 0;
						int   times = 0;
						for (std::size_t k = 0; k < kLook.size(); ++k) {
							if (one.distance[k] < kInfinity) {
								sum += one.distance[k];
								++times;
								under += around(a_strands[other * verts + one.vertex[k]]) < around(a_strands[strand * verts + places[k]]);
								++all;
							}
						}
						if (times + 1 >= static_cast<int>(kLook.size()) && one.vertex[last] > one.vertex[first]) {
							const auto  beside = [&](std::size_t k) { return Along(&a_strands[other * verts], verts, one.vertex[k], a_strands[strand * verts + places[k]]); };
							const float from = beside(first), scale = (beside(last) - from) / static_cast<float>(places[last] - places[first]);
							if (scale > 0.25f && scale < 4) {
								candidates.push_back({ sum / static_cast<float>(times), { other, scale, from - scale * static_cast<float>(places[first]) } });
							}
						}
						one.distance.fill(kInfinity);
					}
					out.layers[strand] = all ? static_cast<float>(under) / static_cast<float>(all) : 0.5f;

					// Some that are close and some farther off, so that a gap is felt from farther away than the next strand.
					std::ranges::sort(candidates, [](const Candidate& a, const Candidate& b) { return a.distance != b.distance ? a.distance < b.distance : a.beside.strand < b.beside.strand; });
					auto& choice = choices[strand];
					choice.count = (std::min)(candidates.size(), kChosen);
					for (std::size_t k = 0; k < choice.count; ++k) {
						choice.beside[k] = candidates[choice.count < 2 ? 0 : k * (candidates.size() - 1) / (choice.count - 1)].beside;
					}
				}
			}
		});

		// One after the other: who has room left depends on who was asked before.
		for (std::uint32_t strand = 0; strand < count; ++strand) {
			for (std::size_t k = 0; k < choices[strand].count; ++k) {
				const auto& chosen = choices[strand].beside[k];
				const auto  room = [&](std::uint32_t a_of, std::uint32_t a_for) -> Beside* {
					for (std::uint32_t i = 0; i < kEach; ++i) {
						auto& place = out.beside[static_cast<std::size_t>(a_of) * kEach + i];
						if (place.strand == a_for) {
							return nullptr;  // they have each other already
						}
						if (place.strand == kNone) {
							return &place;
						}
					}
					return nullptr;
				};
				auto* mine = room(strand, chosen.strand);
				auto* theirs = room(chosen.strand, strand);
				if (mine && theirs) {
					*mine = chosen;
					*theirs = { strand, 1 / chosen.scale, -chosen.shift / chosen.scale };
				}
			}
		}
		return out;
	}
}
