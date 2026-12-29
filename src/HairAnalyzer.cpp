#include "HairAnalyzer.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <mutex>
#include <numeric>
#include <queue>
#include <set>
#include <unordered_map>
#include <unordered_set>
#include <utility>

namespace DynamicHairPhysics::Analysis
{
	namespace
	{
		constexpr float kPi = 3.14159265358979323846f;
		constexpr float kInf = (std::numeric_limits<float>::max)();

		// Segmentation & rigging constants (ported from SMP-Hair-Auto)
		constexpr float kScalpCapHangMax = 1.5f;
		constexpr float kScalpHugMedianHead = 0.8f;
		constexpr float kOnSkullDist = 0.5f;
		constexpr float kTopContactWindow = 2.0f;
		constexpr float kEndRegionRadius = 1.0f;
		constexpr float kFoldAttachDist = 1.0f;
		constexpr float kFoldDropMin = 3.0f;
		constexpr float kFoldEndHeightMin = 0.75f;
		constexpr float kCurlTortuosityMin = 1.4f;
		constexpr float kFoldBlendDist = 2.0f;

		constexpr float kBandWidth = 1.0f;
		constexpr int   kMinCardBands = 3;
		constexpr float kWispWidth = 1.5f;
		constexpr int   kWispVerts = 60;
		constexpr float kWideCardWidth = 6.0f;
		constexpr float kMinLineLength = 3.0f;
		constexpr float kTipRelease = 0.7f;  // how far the ends of short layers leave the scalp hold
		constexpr float kParentRadius = 3.0f;
		constexpr float kWispRadius = 4.0f;

		constexpr float kBundleRootDist = 4.0f;
		constexpr float kBundleSepDist = 4.0f;
		constexpr float kBundleAngleDeg = 30.0f;
		constexpr float kBundleMaxWidth = 15.0f;

		constexpr float kLiftOffDist = 1.0f;
		constexpr float kLiftBlendDist = 3.0f;
		constexpr float kStrandReachDist = 0.6f;
		constexpr float kSkullBottomZ = 0.0f;

		// Long region & rope constants
		constexpr float kFrontY = 2.0f;
		constexpr float kMinRegionShare = 0.10f;
		constexpr float kWideBackWidth = 14.0f;
		constexpr float kFrontLockMinShare = 0.025f;
		constexpr float kFrontLockMinHang = 12.0f;
		constexpr float kRopeLengthMin = 12.0f;
		constexpr float kRopeWidthMax = 6.0f;
		constexpr float kRopeMassWidthMax = 10.0f;
		constexpr float kMinSheetAboveRope = 8.0f;
		constexpr float kMinChainLength = 6.0f;
		constexpr int   kRopeMaxGapBands = 1;
		constexpr float kRopeParentReach = 4.0f;
		constexpr float kStackReach = 2.5f;
		constexpr float kStackOverlap = 0.8f;
		constexpr float kHugDist = 1.2f;
		constexpr float kFloatingHugDist = 0.5f;
		constexpr float kHugLowestZ = -4.0f;
		constexpr float kLongRopeThreshold = 40.0f;

		float SmoothStep(float a_a, float a_b, float a_x) noexcept
		{
			if (a_b <= a_a) {
				return (a_x >= a_b) ? 1.0f : 0.0f;
			}
			const float t = std::clamp((a_x - a_a) / (a_b - a_a), 0.0f, 1.0f);
			return t * t * (3.0f - 2.0f * t);
		}

		float Distance(const Math::Vec3& a_a, const Math::Vec3& a_b) noexcept
		{
			return (a_a - a_b).Length();
		}

		float DistanceSq(const Math::Vec3& a_a, const Math::Vec3& a_b) noexcept
		{
			return (a_a - a_b).LengthSq();
		}

		Math::Vec3 Lerp(const Math::Vec3& a_a, const Math::Vec3& a_b, float a_t) noexcept
		{
			return a_a + (a_b - a_a) * a_t;
		}

		std::uint64_t PackCellKey(std::int32_t a_x, std::int32_t a_y, std::int32_t a_z) noexcept
		{
			const auto ux = static_cast<std::uint64_t>(static_cast<std::uint32_t>(a_x) & 0x1FFFFFu);
			const auto uy = static_cast<std::uint64_t>(static_cast<std::uint32_t>(a_y) & 0x1FFFFFu);
			const auto uz = static_cast<std::uint64_t>(static_cast<std::uint32_t>(a_z) & 0x1FFFFFu);
			return (ux << 42) | (uy << 21) | uz;
		}

		std::uint64_t PackCellKey2D(std::int32_t a_x, std::int32_t a_y) noexcept
		{
			const auto ux = static_cast<std::uint64_t>(static_cast<std::uint32_t>(a_x));
			const auto uy = static_cast<std::uint64_t>(static_cast<std::uint32_t>(a_y));
			return (ux << 32) | uy;
		}

		float EllipsoidSignedDist(
			const Math::Vec3& a_p,
			const Math::Vec3& a_center,
			const Math::Vec3& a_radii) noexcept
		{
			const float rx = (std::max)(a_radii.x, 1.0f);
			const float ry = (std::max)(a_radii.y, 1.0f);
			const float rz = (std::max)(a_radii.z, 1.0f);
			const Math::Vec3 d = a_p - a_center;
			const Math::Vec3 q{ d.x / rx, d.y / ry, d.z / rz };
			const float      k0 = q.Length();
			if (k0 < 1e-6f) {
				return -(std::min)({ rx, ry, rz });
			}
			const Math::Vec3 grad{ q.x / rx, q.y / ry, q.z / rz };
			const float      k1 = (std::max)(grad.Length(), 1e-5f);
			return (k0 * (k0 - 1.0f)) / k1;
		}

		class PointGrid
		{
		public:
			PointGrid(const std::vector<Math::Vec3>& a_verts, const std::vector<std::uint32_t>& a_ids, float a_cell) :
				_verts(a_verts),
				_cell((std::max)(a_cell, 0.1f))
			{
				_cells.reserve(a_ids.size());
				for (const std::uint32_t id : a_ids) {
					const auto& p = _verts[id];
					_cells[Key(p)].push_back(id);
				}
			}

			[[nodiscard]] std::int32_t NearestIndex(const Math::Vec3& a_p, int a_maxRings = 4) const
			{
				const auto [cx, cy, cz] = Coords(a_p);
				float        bestSq = kInf;
				std::int32_t bestIdx = -1;

				for (int r = 0; r <= a_maxRings; ++r) {
					for (int i = -r; i <= r; ++i) {
						for (int j = -r; j <= r; ++j) {
							for (int k = -r; k <= r; ++k) {
								if ((std::max)({ std::abs(i), std::abs(j), std::abs(k) }) != r) {
									continue;
								}
								const auto it = _cells.find(PackCellKey(cx + i, cy + j, cz + k));
								if (it == _cells.end()) {
									continue;
								}
								for (const std::uint32_t q : it->second) {
									const float dSq = DistanceSq(a_p, _verts[q]);
									if (dSq < bestSq) {
										bestSq = dSq;
										bestIdx = static_cast<std::int32_t>(q);
									}
								}
							}
						}
					}
					if (bestIdx >= 0 && std::sqrt(bestSq) <= static_cast<float>(r) * _cell) {
						break;
					}
				}
				return bestIdx;
			}

			// Distance to the nearest accepted vertex, or kInf. Only distances below a_below have to be found: a caller
			// after the minimum over many points passes its best so far, which rules out most cells.
			template <typename Pred>
			[[nodiscard]] float NearestDistance(const Math::Vec3& a_p, Pred&& a_accept, float a_below = kInf, int a_maxRings = 4) const
			{
				const auto [cx, cy, cz] = Coords(a_p);
				float bestSq = kInf;
				float limitSq = (a_below < kInf * 0.5f) ? a_below * a_below * 1.0001f : kInf;
				// Least squared distance along one axis to the cells a_offset away (a vertex may sit a rounding error outside).
				const auto axisSq = [this](float a_x, std::int32_t a_cell, int a_offset) {
					if (a_offset == 0) {
						return 0.0f;
					}
					const float edge = static_cast<float>(a_cell + a_offset + (a_offset < 0 ? 1 : 0)) * _cell;
					const float d = (std::max)(0.0f, std::abs(edge - a_x) - 1e-3f);
					return d * d;
				};
				for (int r = 0; r <= a_maxRings; ++r) {
					for (int i = -r; i <= r; ++i) {
						const float xSq = axisSq(a_p.x, cx, i);
						if (xSq > limitSq) {
							continue;
						}
						for (int j = -r; j <= r; ++j) {
							const float xySq = xSq + axisSq(a_p.y, cy, j);
							if (xySq > limitSq) {
								continue;
							}
							const bool wholeRow = std::abs(i) == r || std::abs(j) == r;
							for (int k = -r; k <= r; k += (wholeRow || r == 0) ? 1 : 2 * r) {
								if (xySq + axisSq(a_p.z, cz, k) > limitSq) {
									continue;
								}
								const auto it = _cells.find(PackCellKey(cx + i, cy + j, cz + k));
								if (it == _cells.end()) {
									continue;
								}
								for (const std::uint32_t q : it->second) {
									if (a_accept(q)) {
										const float dSq = DistanceSq(a_p, _verts[q]);
										if (dSq < bestSq) {
											bestSq = dSq;
											limitSq = (std::min)(limitSq, dSq);
										}
									}
								}
							}
						}
					}
					if (bestSq < kInf * 0.5f && bestSq <= static_cast<float>(r * r) * _cell * _cell) {
						break;
					}
				}
				return (bestSq < kInf * 0.5f) ? std::sqrt(bestSq) : kInf;
			}

		private:
			[[nodiscard]] std::array<std::int32_t, 3> Coords(const Math::Vec3& a_p) const noexcept
			{
				return {
					static_cast<std::int32_t>(std::floor(a_p.x / _cell)),
					static_cast<std::int32_t>(std::floor(a_p.y / _cell)),
					static_cast<std::int32_t>(std::floor(a_p.z / _cell))
				};
			}

			[[nodiscard]] std::uint64_t Key(const Math::Vec3& a_p) const noexcept
			{
				const auto c = Coords(a_p);
				return PackCellKey(c[0], c[1], c[2]);
			}

			const std::vector<Math::Vec3>&                              _verts;
			float                                                       _cell;
			std::unordered_map<std::uint64_t, std::vector<std::uint32_t>> _cells;
		};

		struct MeshGraph
		{
			std::uint32_t                vertCount{ 0 };
			std::vector<std::uint32_t>   rep;
			std::vector<std::uint32_t>   uniqueReps;
			std::vector<std::uint32_t>   adjOffsets;
			std::vector<std::uint32_t>   adjNeighbors;
			std::vector<float>           headDist;
			bool                         hasHeadDist{ false };
		};

		MeshGraph BuildMeshGraph(const HairMeshInput& a_input)
		{
			MeshGraph          g;
			const std::size_t  n = a_input.headVerts.size();
			g.vertCount = static_cast<std::uint32_t>(n);
			g.rep.resize(n);

			std::unordered_map<std::uint64_t, std::uint32_t> weldMap;
			weldMap.reserve(n);
			for (std::size_t i = 0; i < n; ++i) {
				const auto& p = a_input.headVerts[i];
				const auto  qx = static_cast<std::int32_t>(std::llround(p.x * 50.0f));
				const auto  qy = static_cast<std::int32_t>(std::llround(p.y * 50.0f));
				const auto  qz = static_cast<std::int32_t>(std::llround(p.z * 50.0f));
				const auto  key = PackCellKey(qx, qy, qz);
				auto [it, inserted] = weldMap.emplace(key, static_cast<std::uint32_t>(i));
				g.rep[i] = it->second;
				if (inserted) {
					g.uniqueReps.push_back(static_cast<std::uint32_t>(i));
				}
			}

			std::vector<std::vector<std::uint32_t>> tempAdj(n);
			auto                                    link = [&](std::uint32_t a_u, std::uint32_t a_v) {
                if (a_u >= n || a_v >= n) {
                    return;
                }
                const std::uint32_t ra = g.rep[a_u];
                const std::uint32_t rb = g.rep[a_v];
                if (ra == rb) {
                    return;
                }
                tempAdj[ra].push_back(rb);
                tempAdj[rb].push_back(ra);
			};

			const std::size_t triIdxCount = a_input.triIndices.size();
			for (std::size_t t = 0; t + 2 < triIdxCount; t += 3) {
				const std::uint32_t i0 = a_input.triIndices[t + 0];
				const std::uint32_t i1 = a_input.triIndices[t + 1];
				const std::uint32_t i2 = a_input.triIndices[t + 2];
				link(i0, i1);
				link(i1, i2);
				link(i2, i0);
			}

			g.adjOffsets.resize(n + 1, 0);
			for (std::size_t i = 0; i < n; ++i) {
				auto& nb = tempAdj[i];
				if (!nb.empty()) {
					std::sort(nb.begin(), nb.end());
					nb.erase(std::unique(nb.begin(), nb.end()), nb.end());
				}
				g.adjOffsets[i + 1] = g.adjOffsets[i] + static_cast<std::uint32_t>(nb.size());
			}
			g.adjNeighbors.reserve(g.adjOffsets[n]);
			for (std::size_t i = 0; i < n; ++i) {
				g.adjNeighbors.insert(g.adjNeighbors.end(), tempAdj[i].begin(), tempAdj[i].end());
			}

			if (a_input.hasHeadEllipsoid) {
				g.hasHeadDist = true;
				g.headDist.resize(n);
				for (std::size_t i = 0; i < n; ++i) {
					g.headDist[i] = std::abs(EllipsoidSignedDist(
						a_input.headVerts[i],
						a_input.headCenter,
						a_input.headRadii));
				}
			}

			return g;
		}

		std::vector<MeshEdge> ExtractUniqueMeshEdges(
			const std::vector<Math::Vec3>&    a_verts,
			const std::vector<std::uint32_t>& a_triIndices)
		{
			std::vector<MeshEdge> out;
			const std::size_t     n = a_verts.size();
			if (n == 0 || a_triIndices.size() < 3) {
				return out;
			}
			std::vector<std::uint64_t> packed;
			packed.reserve(a_triIndices.size());
			const std::size_t triCount = a_triIndices.size() / 3;
			auto              addEdge = [&](std::uint32_t a_a, std::uint32_t a_b) {
                if (a_a >= n || a_b >= n || a_a == a_b) {
                    return;
                }
                const std::uint32_t lo = (std::min)(a_a, a_b);
                const std::uint32_t hi = (std::max)(a_a, a_b);
                packed.push_back((static_cast<std::uint64_t>(lo) << 32u) | static_cast<std::uint64_t>(hi));
			};
			for (std::size_t t = 0; t < triCount; ++t) {
				const std::uint32_t i0 = a_triIndices[t * 3 + 0];
				const std::uint32_t i1 = a_triIndices[t * 3 + 1];
				const std::uint32_t i2 = a_triIndices[t * 3 + 2];
				addEdge(i0, i1);
				addEdge(i1, i2);
				addEdge(i2, i0);
			}
			std::sort(packed.begin(), packed.end());
			packed.erase(std::unique(packed.begin(), packed.end()), packed.end());
			out.reserve(packed.size());
			for (const std::uint64_t key : packed) {
				const auto u = static_cast<std::uint32_t>(key >> 32u);
				const auto v = static_cast<std::uint32_t>(key & 0xFFFFFFFFULL);
				const float len = (a_verts[v] - a_verts[u]).Length();
				if (std::isfinite(len) && len >= 0.01f) {
					out.push_back({ u, v, len });
				}
			}
			return out;
		}

		void RunDijkstraSubset(
			const MeshGraph&                  a_graph,
			const std::vector<Math::Vec3>&    a_verts,
			const std::vector<std::uint32_t>& a_sources,
			const std::vector<std::uint32_t>& a_allowedMask,
			std::uint32_t                     a_allowedVal,
			std::vector<float>&               a_dist,
			std::vector<std::uint32_t>&       a_touched)
		{
			for (const std::uint32_t idx : a_touched) {
				a_dist[idx] = kInf;
			}
			a_touched.clear();

			using Pair = std::pair<float, std::uint32_t>;
			std::priority_queue<Pair, std::vector<Pair>, std::greater<Pair>> pq;

			for (const std::uint32_t s : a_sources) {
				if (s < a_graph.vertCount && a_allowedMask[s] == a_allowedVal) {
					if (a_dist[s] >= kInf * 0.5f) {
						a_touched.push_back(s);
					}
					a_dist[s] = 0.0f;
					pq.emplace(0.0f, s);
				}
			}

			while (!pq.empty()) {
				const auto [d, u] = pq.top();
				pq.pop();
				if (d > a_dist[u]) {
					continue;
				}
				const std::uint32_t beg = a_graph.adjOffsets[u];
				const std::uint32_t end = a_graph.adjOffsets[u + 1];
				for (std::uint32_t k = beg; k < end; ++k) {
					const std::uint32_t v = a_graph.adjNeighbors[k];
					if (a_allowedMask[v] != a_allowedVal) {
						continue;
					}
					const float nd = d + Distance(a_verts[u], a_verts[v]);
					if (nd < a_dist[v]) {
						if (a_dist[v] >= kInf * 0.5f) {
							a_touched.push_back(v);
						}
						a_dist[v] = nd;
						pq.emplace(nd, v);
					}
				}
			}
		}

		struct HangResult
		{
			std::vector<float>                    hang;
			std::vector<std::uint32_t>            pieceOf;
			std::vector<std::vector<std::uint32_t>> pieceVerts;
			std::vector<bool>                     pieceHasRootSeeds;
		};

		HangResult ComputeHangDistance(
			const MeshGraph&               a_graph,
			const std::vector<Math::Vec3>& a_verts,
			float                          a_rootHeight,
			bool                           a_skullRoots)
		{
			HangResult        res;
			const std::size_t n = a_graph.vertCount;
			res.hang.assign(n, kInf);
			res.pieceOf.assign(n, 0);

			std::vector<std::int32_t> compOfRep(n, -1);
			std::vector<std::vector<std::uint32_t>> rawComps;
			std::vector<std::uint32_t>              stack;

			for (const std::uint32_t r : a_graph.uniqueReps) {
				if (compOfRep[r] >= 0) {
					continue;
				}
				const auto cid = static_cast<std::int32_t>(rawComps.size());
				rawComps.emplace_back();
				auto& members = rawComps.back();
				stack.clear();
				stack.push_back(r);
				compOfRep[r] = cid;

				while (!stack.empty()) {
					const std::uint32_t u = stack.back();
					stack.pop_back();
					members.push_back(u);
					const std::uint32_t beg = a_graph.adjOffsets[u];
					const std::uint32_t end = a_graph.adjOffsets[u + 1];
					for (std::uint32_t k = beg; k < end; ++k) {
						const std::uint32_t v = a_graph.adjNeighbors[k];
						if (compOfRep[v] < 0) {
							compOfRep[v] = cid;
							stack.push_back(v);
						}
					}
				}
			}

			// Group all vertices (not just reps) by component, sort descending by vertex count
			std::vector<std::vector<std::uint32_t>> compAllVerts(rawComps.size());
			for (std::size_t i = 0; i < n; ++i) {
				const std::int32_t c = compOfRep[a_graph.rep[i]];
				if (c >= 0) {
					compAllVerts[static_cast<std::size_t>(c)].push_back(static_cast<std::uint32_t>(i));
				}
			}

			std::vector<std::size_t> order(rawComps.size());
			std::iota(order.begin(), order.end(), 0);
			std::sort(order.begin(), order.end(), [&](std::size_t a_a, std::size_t a_b) {
				if (compAllVerts[a_a].size() != compAllVerts[a_b].size()) {
					return compAllVerts[a_a].size() > compAllVerts[a_b].size();
				}
				return rawComps[a_a].front() < rawComps[a_b].front();
			});

			res.pieceVerts.resize(order.size());
			res.pieceHasRootSeeds.resize(order.size(), false);

			using Pair = std::pair<float, std::uint32_t>;
			std::priority_queue<Pair, std::vector<Pair>, std::greater<Pair>> pq;
			std::vector<std::uint32_t> floatingTopReps;

			for (std::size_t pid = 0; pid < order.size(); ++pid) {
				const std::size_t oldCid = order[pid];
				res.pieceVerts[pid] = std::move(compAllVerts[oldCid]);
				for (const std::uint32_t v : res.pieceVerts[pid]) {
					res.pieceOf[v] = static_cast<std::uint32_t>(pid);
				}

				const auto& reps = rawComps[oldCid];
				std::vector<std::uint32_t> seeds;

				if (a_skullRoots && a_graph.hasHeadDist) {
					float zTop = -kInf;
					for (const std::uint32_t r : reps) {
						if (a_graph.headDist[r] < kOnSkullDist) {
							zTop = (std::max)(zTop, a_verts[r].z);
						}
					}
					if (zTop > -kInf * 0.5f) {
						for (const std::uint32_t r : reps) {
							if (a_graph.headDist[r] < kOnSkullDist && a_verts[r].z >= zTop - kTopContactWindow) {
								seeds.push_back(r);
							}
						}
					}
				}
				if (seeds.empty()) {
					for (const std::uint32_t r : reps) {
						if (a_verts[r].z >= a_rootHeight) {
							seeds.push_back(r);
						}
					}
				}

				if (!seeds.empty()) {
					res.pieceHasRootSeeds[pid] = true;
					for (const std::uint32_t s : seeds) {
						res.hang[s] = 0.0f;
						pq.emplace(0.0f, s);
					}
				} else {
					std::uint32_t topRep = reps.front();
					for (const std::uint32_t r : reps) {
						if (a_verts[r].z > a_verts[topRep].z) {
							topRep = r;
						}
					}
					if (a_skullRoots && a_graph.hasHeadDist) {
						floatingTopReps.push_back(topRep);
					} else {
						res.hang[topRep] = (std::max)(0.0f, a_rootHeight - a_verts[topRep].z);
						pq.emplace(res.hang[topRep], topRep);
					}
				}
			}

			auto spread = [&]() {
				while (!pq.empty()) {
					const auto [d, u] = pq.top();
					pq.pop();
					if (d > res.hang[u]) {
						continue;
					}
					const std::uint32_t beg = a_graph.adjOffsets[u];
					const std::uint32_t end = a_graph.adjOffsets[u + 1];
					for (std::uint32_t k = beg; k < end; ++k) {
						const std::uint32_t v = a_graph.adjNeighbors[k];
						const float         nd = d + Distance(a_verts[u], a_verts[v]);
						if (nd < res.hang[v]) {
							res.hang[v] = nd;
							pq.emplace(nd, v);
						}
					}
				}
			};
			spread();

			if (!floatingTopReps.empty()) {
				std::vector<std::uint32_t> rooted;
				for (const std::uint32_t r : a_graph.uniqueReps) {
					if (res.hang[r] < kInf * 0.5f) {
						rooted.push_back(r);
					}
				}
				if (!rooted.empty()) {
					PointGrid grid(a_verts, rooted, 2.0f);
					for (const std::uint32_t topRep : floatingTopReps) {
						const std::int32_t q = grid.NearestIndex(a_verts[topRep], 8);
						res.hang[topRep] = (q < 0)
						                       ? (std::max)(0.0f, a_rootHeight - a_verts[topRep].z)
						                       : (res.hang[static_cast<std::size_t>(q)] + Distance(a_verts[static_cast<std::size_t>(q)], a_verts[topRep]));
						pq.emplace(res.hang[topRep], topRep);
					}
				} else {
					for (const std::uint32_t topRep : floatingTopReps) {
						res.hang[topRep] = (std::max)(0.0f, a_rootHeight - a_verts[topRep].z);
						pq.emplace(res.hang[topRep], topRep);
					}
				}
				spread();
			}

			for (std::size_t i = 0; i < n; ++i) {
				res.hang[i] = res.hang[a_graph.rep[i]];
			}
			return res;
		}

		enum class PieceKind : std::uint8_t
		{
			kScalpCap,
			kRooted,
			kFloating
		};

		enum class PieceShape : std::uint8_t
		{
			kCap,
			kStrand,
			kCurl,
			kFold
		};

		struct PieceEnd
		{
			Math::Vec3 pos{};
			float      attach{ kInf };
			bool       scalp{ false };
		};

		struct HairPiece
		{
			std::uint32_t              id{ 0 };
			PieceKind                  kind{ PieceKind::kScalpCap };
			PieceShape                 shape{ PieceShape::kCap };
			std::vector<std::uint32_t> verts;
			float                      hangMin{ 0.0f };
			float                      hangMax{ 0.0f };
			PieceEnd                   endA{};
			PieceEnd                   endB{};
			float                      tortuosity{ 1.0f };
			std::vector<std::uint32_t> cards;
		};

		struct HairCard
		{
			std::uint32_t              id{ 0 };
			std::uint32_t              pieceId{ 0 };
			std::uint8_t               half{ 0 };  // 0 = none, 1 = A, 2 = B
			std::vector<std::uint32_t> verts;
			std::int32_t               parentCard{ -1 };
			int                        firstBand{ 0 };
			int                        lastBand{ 0 };
			float                      width{ 0.0f };
			float                      length{ 0.0f };
			float                      s0{ 0.0f };
			bool                       wisp{ false };
			bool                       wide{ false };
			std::vector<std::vector<Math::Vec3>> lines;
			std::int32_t               proposedAttach{ -1 };
		};

		struct RigLine
		{
			std::uint32_t           id{ 0 };
			std::uint32_t           card{ 0 };
			std::int32_t            piece{ -1 };
			std::vector<Math::Vec3> points;
			std::vector<float>      arc;
			float                   s0{ 0.0f };
			std::int32_t            bundle{ -1 };
			std::int32_t            parentLine{ -1 };
			float                   parentArc{ 0.0f };
			std::int32_t            mergedInto{ -1 };
			bool                    isRope{ false };
			bool                    isShortHold{ false };
			bool                    synthetic{ false };
			bool                    rigid{ false };

			std::vector<Math::Vec3> joints;
			float                   segment{ 0.0f };

			[[nodiscard]] float Length() const noexcept
			{
				return arc.empty() ? 0.0f : arc.back();
			}

			[[nodiscard]] bool Live() const noexcept
			{
				return mergedInto < 0 && !rigid;
			}

			[[nodiscard]] Math::Vec3 At(float a_a) const noexcept
			{
				if (points.empty()) {
					return {};
				}
				if (points.size() == 1 || a_a <= 0.0f) {
					return points.front();
				}
				for (std::size_t i = 1; i < points.size(); ++i) {
					if (arc[i] >= a_a) {
						const float f = (a_a - arc[i - 1]) / (std::max)(1e-5f, arc[i] - arc[i - 1]);
						return Lerp(points[i - 1], points[i], std::clamp(f, 0.0f, 1.0f));
					}
				}
				return points.back();
			}

			[[nodiscard]] std::pair<float, float> Project(const Math::Vec3& a_p) const noexcept
			{
				if (points.empty()) {
					return { 0.0f, kInf };
				}
				if (points.size() == 1) {
					return { 0.0f, Distance(a_p, points.front()) };
				}
				float bestA = 0.0f;
				float bestD = kInf;
				for (std::size_t i = 0; i + 1 < points.size(); ++i) {
					const Math::Vec3& a = points[i];
					const Math::Vec3& b = points[i + 1];
					const Math::Vec3  ab = b - a;
					const float       abSq = ab.LengthSq();
					const float       t = (abSq < 1e-6f) ? 0.0f : std::clamp((a_p - a).Dot(ab) / abSq, 0.0f, 1.0f);
					const float       d = Distance(a_p, a + ab * t);
					if (d < bestD) {
						bestD = d;
						bestA = arc[i] + t * (arc[i + 1] - arc[i]);
					}
				}
				return { bestA, bestD };
			}
		};

		std::pair<Math::Vec3, Math::Vec3> FarthestPair(const std::vector<Math::Vec3>& a_pts)
		{
			if (a_pts.empty()) {
				return {};
			}
			std::size_t idxA = 0;
			float       bestSq = -1.0f;
			for (std::size_t i = 0; i < a_pts.size(); ++i) {
				const float dSq = DistanceSq(a_pts[i], a_pts[0]);
				if (dSq > bestSq) {
					bestSq = dSq;
					idxA = i;
				}
			}
			std::size_t idxB = idxA;
			bestSq = -1.0f;
			for (std::size_t i = 0; i < a_pts.size(); ++i) {
				const float dSq = DistanceSq(a_pts[i], a_pts[idxA]);
				if (dSq > bestSq) {
					bestSq = dSq;
					idxB = i;
				}
			}
			return { a_pts[idxA], a_pts[idxB] };
		}

		float Extent(const std::vector<Math::Vec3>& a_pts)
		{
			if (a_pts.size() < 2) {
				return 0.0f;
			}
			const auto [p, q] = FarthestPair(a_pts);
			return Distance(p, q);
		}

		std::vector<Math::Vec3> SmoothPolyline(std::vector<Math::Vec3> a_pts, int a_passes = 1)
		{
			if (a_pts.size() < 3) {
				return a_pts;
			}
			for (int pass = 0; pass < a_passes; ++pass) {
				std::vector<Math::Vec3> next = a_pts;
				for (std::size_t i = 1; i + 1 < a_pts.size(); ++i) {
					next[i] = (a_pts[i - 1] + a_pts[i] + a_pts[i + 1]) / 3.0f;
				}
				a_pts = std::move(next);
			}
			return a_pts;
		}

		Math::Vec3 KeepInside(
			const Math::Vec3&                 a_p,
			const std::vector<std::uint32_t>& a_verts,
			const std::vector<Math::Vec3>&    a_allVerts,
			float                             a_limit)
		{
			if (a_verts.empty()) {
				return a_p;
			}
			std::uint32_t bestV = a_verts.front();
			float         bestSq = kInf;
			for (const std::uint32_t v : a_verts) {
				const float dSq = DistanceSq(a_allVerts[v], a_p);
				if (dSq < bestSq) {
					bestSq = dSq;
					bestV = v;
				}
			}
			const Math::Vec3& q = a_allVerts[bestV];
			const float       d = std::sqrt(bestSq);
			return (d <= a_limit || d < 1e-6f) ? a_p : (q + (a_p - q) * (a_limit / d));
		}

		const RigLine& LiveLine(const std::vector<RigLine>& a_lines, std::uint32_t a_id)
		{
			std::uint32_t cur = a_id;
			for (std::size_t hops = 0; hops < a_lines.size() && a_lines[cur].mergedInto >= 0; ++hops) {
				cur = static_cast<std::uint32_t>(a_lines[cur].mergedInto);
			}
			return a_lines[cur];
		}

		float MedianHeadDist(const HairPiece& a_p, const MeshGraph& a_graph)
		{
			if (!a_graph.hasHeadDist || a_p.verts.empty()) {
				return kInf;
			}
			std::vector<float> d;
			d.reserve(a_p.verts.size());
			for (const std::uint32_t v : a_p.verts) {
				d.push_back(a_graph.headDist[v]);
			}
			const std::size_t mid = d.size() / 2;
			std::nth_element(d.begin(), d.begin() + mid, d.end());
			return d[mid];
		}

		bool PieceHugsHead(
			const HairPiece&               a_p,
			const MeshGraph&               a_graph,
			const std::vector<Math::Vec3>& a_verts)
		{
			if (!a_graph.hasHeadDist || a_p.verts.empty()) {
				return false;
			}
			float minZ = kInf;
			for (const std::uint32_t v : a_p.verts) {
				minZ = (std::min)(minZ, a_verts[v].z);
			}
			const float thresh = (a_p.kind == PieceKind::kFloating) ? kFloatingHugDist : kHugDist;
			return minZ >= kHugLowestZ && MedianHeadDist(a_p, a_graph) < thresh;
		}

		struct Segmentation
		{
			std::vector<HairPiece>     pieces;
			std::vector<HairCard>      cards;
			std::vector<std::uint32_t> pieceOf;
			std::vector<std::int32_t>  cardOf;
			std::vector<float>         hang;
			std::vector<float>         s;
			std::vector<float>         foldCut;
			std::uint32_t              foldCount{ 0 };
			std::uint32_t              curlCount{ 0 };
			std::uint32_t              wispCount{ 0 };
		};

		struct HalfSlice
		{
			std::uint8_t               half{ 0 };
			std::vector<std::uint32_t> verts;
		};

		struct SegmentationScratch
		{
			std::vector<float>         d0;
			std::vector<float>         dA;
			std::vector<float>         dB;
			std::vector<std::uint32_t> t0;
			std::vector<std::uint32_t> tA;
			std::vector<std::uint32_t> tB;

			explicit SegmentationScratch(std::size_t a_n) :
				d0(a_n, kInf),
				dA(a_n, kInf),
				dB(a_n, kInf)
			{}
		};

		std::vector<HalfSlice> ClassifyAndSplitPiece(
			HairPiece&                        a_piece,
			const MeshGraph&                  a_graph,
			const std::vector<Math::Vec3>&    a_verts,
			const std::vector<float>&         a_hang,
			const std::vector<std::uint32_t>& a_pieceOf,
			const PointGrid&                  a_anchors,
			SegmentationScratch&              a_scratch,
			std::vector<float>&               a_outS,
			std::vector<float>&               a_foldCut,
			std::uint32_t&                    a_foldCount,
			std::uint32_t&                    a_curlCount)
		{
			std::vector<std::uint32_t> reps;
			reps.reserve(a_piece.verts.size());
			{
				std::unordered_set<std::uint32_t> seen;
				for (const std::uint32_t v : a_piece.verts) {
					const std::uint32_t r = a_graph.rep[v];
					if (seen.insert(r).second) {
						reps.push_back(r);
					}
				}
			}

			if (reps.empty()) {
				return {};
			}

			for (const std::uint32_t idx : a_scratch.tA) {
				a_scratch.dA[idx] = kInf;
			}
			a_scratch.tA.clear();

			auto& dA = a_scratch.dA;
			auto& dB = a_scratch.dB;

			if (a_piece.kind == PieceKind::kRooted) {
				std::uint32_t tipRep = reps.front();
				float         maxS = -1.0f;
				for (const std::uint32_t r : reps) {
					const float sr = (std::max)(0.0f, a_hang[r] - a_piece.hangMin);
					dA[r] = sr;
					a_scratch.tA.push_back(r);
					if (sr > maxS) {
						maxS = sr;
						tipRep = r;
					}
				}
				RunDijkstraSubset(a_graph, a_verts, { tipRep }, a_pieceOf, a_piece.id, dB, a_scratch.tB);
			} else {
				RunDijkstraSubset(a_graph, a_verts, { reps.front() }, a_pieceOf, a_piece.id, a_scratch.d0, a_scratch.t0);
				std::uint32_t e1 = reps.front();
				float         best0 = -1.0f;
				for (const std::uint32_t r : reps) {
					if (a_scratch.d0[r] < kInf * 0.5f && a_scratch.d0[r] > best0) {
						best0 = a_scratch.d0[r];
						e1 = r;
					}
				}
				RunDijkstraSubset(a_graph, a_verts, { e1 }, a_pieceOf, a_piece.id, dA, a_scratch.tA);
				std::uint32_t e2 = e1;
				float         best1 = -1.0f;
				for (const std::uint32_t r : reps) {
					if (dA[r] < kInf * 0.5f && dA[r] > best1) {
						best1 = dA[r];
						e2 = r;
					}
				}
				RunDijkstraSubset(a_graph, a_verts, { e2 }, a_pieceOf, a_piece.id, dB, a_scratch.tB);
			}

			float L = 0.0f;
			for (const std::uint32_t r : reps) {
				if (dA[r] < kInf * 0.5f) {
					L = (std::max)(L, dA[r]);
				}
			}

			auto buildEnd = [&](const std::vector<float>& a_d, bool a_scalp) -> PieceEnd {
				std::vector<std::uint32_t> region;
				for (const std::uint32_t r : reps) {
					if (a_d[r] <= kEndRegionRadius) {
						region.push_back(r);
					}
				}
				if (region.empty()) {
					std::uint32_t bestR = reps.front();
					for (const std::uint32_t r : reps) {
						if (a_d[r] < a_d[bestR]) {
							bestR = r;
						}
					}
					region.push_back(bestR);
				}
				Math::Vec3 pos{};
				float      attach = a_scalp ? 0.0f : kInf;
				for (const std::uint32_t r : region) {
					pos += a_verts[r];
					if (!a_scalp) {
						const float d = a_anchors.NearestDistance(
							a_verts[r],
							[&](std::uint32_t a_j) { return a_pieceOf[a_j] != a_piece.id; },
							attach);
						attach = (std::min)(attach, d);
					}
				}
				pos = pos * (1.0f / static_cast<float>(region.size()));
				return { pos, attach, a_scalp };
			};

			PieceEnd endA = buildEnd(dA, a_piece.kind == PieceKind::kRooted);
			PieceEnd endB = buildEnd(dB, false);

			if (a_piece.kind == PieceKind::kFloating) {
				const bool swapEnds = (std::abs(endB.pos.z - endA.pos.z) >= 2.0f)
				                          ? (endB.pos.z > endA.pos.z)
				                          : (endB.attach < endA.attach);
				if (swapEnds) {
					std::swap(dA, dB);
					std::swap(endA, endB);
				}
			}
			a_piece.endA = endA;
			a_piece.endB = endB;

			const float straight = Distance(endA.pos, endB.pos);
			a_piece.tortuosity = (straight < 1e-3f) ? 99.0f : (L / straight);

			std::int32_t loRep = -1;
			float        loZ = kInf;
			float        zTop = -kInf;
			float        zBot = kInf;
			for (const std::uint32_t r : reps) {
				zTop = (std::max)(zTop, a_verts[r].z);
				zBot = (std::min)(zBot, a_verts[r].z);
				if (dA[r] < kInf * 0.5f && dB[r] < kInf * 0.5f &&
				    dA[r] > 0.2f * L && dB[r] > 0.2f * L) {
					if (a_verts[r].z < loZ) {
						loZ = a_verts[r].z;
						loRep = static_cast<std::int32_t>(r);
					}
				}
			}

			const float minEndZ = (std::min)(endA.pos.z, endB.pos.z);
			const bool  uShape = (loRep >= 0) && (L > 6.0f) && (loZ < minEndZ - kFoldDropMin);
			const bool  bothAttached = (endA.attach <= kFoldAttachDist) && (endB.attach <= kFoldAttachDist);
			const float endHeight = (zTop - zBot < 1e-3f) ? 1.0f : ((minEndZ - zBot) / (zTop - zBot));

			if (uShape && bothAttached && endHeight >= kFoldEndHeightMin) {
				a_piece.shape = PieceShape::kFold;
				++a_foldCount;
				const float cut = dA[static_cast<std::size_t>(loRep)] - dB[static_cast<std::size_t>(loRep)];

				HalfSlice halfA{ 1, {} };
				HalfSlice halfB{ 2, {} };

				for (const std::uint32_t v : a_piece.verts) {
					const std::uint32_t r = a_graph.rep[v];
					const float         va = (dA[r] < kInf * 0.5f) ? dA[r] : 0.0f;
					const float         vb = (dB[r] < kInf * 0.5f) ? dB[r] : 0.0f;
					a_foldCut[v] = std::abs(va - vb - cut) * 0.5f;
					if (va - vb <= cut) {
						halfA.verts.push_back(v);
						a_outS[v] = va;
					} else {
						halfB.verts.push_back(v);
						a_outS[v] = vb;
					}
				}
				return { std::move(halfA), std::move(halfB) };
			}

			if (uShape || a_piece.tortuosity >= kCurlTortuosityMin) {
				a_piece.shape = PieceShape::kCurl;
				++a_curlCount;
			} else {
				a_piece.shape = PieceShape::kStrand;
			}

			HalfSlice single{ 0, a_piece.verts };
			for (const std::uint32_t v : a_piece.verts) {
				const std::uint32_t r = a_graph.rep[v];
				a_outS[v] = (dA[r] < kInf * 0.5f) ? dA[r] : 0.0f;
			}
			return { std::move(single) };
		}

		void TrackCardsInSlice(
			HairPiece&                        a_piece,
			std::uint8_t                      a_half,
			const std::vector<std::uint32_t>& a_verts,
			const std::vector<float>&         a_sOf,
			const MeshGraph&                  a_graph,
			std::vector<HairCard>&            a_cards,
			std::vector<std::int32_t>&        a_cardOf)
		{
			if (a_verts.empty()) {
				return;
			}

			std::unordered_map<std::uint32_t, int> bandOfRep;
			bandOfRep.reserve(a_verts.size());
			int maxBand = 0;
			for (const std::uint32_t v : a_verts) {
				const int b = (std::max)(0, static_cast<int>(std::floor(a_sOf[v] / kBandWidth)));
				bandOfRep[a_graph.rep[v]] = b;
				maxBand = (std::max)(maxBand, b);
			}

			std::vector<std::uint32_t> sortedReps;
			sortedReps.reserve(bandOfRep.size());
			for (const auto& [r, _] : bandOfRep) {
				sortedReps.push_back(r);
			}
			std::sort(sortedReps.begin(), sortedReps.end(), [&](std::uint32_t a_a, std::uint32_t a_b) {
				const int ba = bandOfRep[a_a];
				const int bb = bandOfRep[a_b];
				return (ba != bb) ? (ba < bb) : (a_a < a_b);
			});

			std::unordered_map<std::uint32_t, int> sectionOfRep;
			sectionOfRep.reserve(sortedReps.size());
			std::vector<int>              sectionBand;
			std::vector<int>              sectionSize;
			std::vector<std::uint32_t>    stack;

			for (const std::uint32_t r : sortedReps) {
				if (sectionOfRep.contains(r)) {
					continue;
				}
				const int sid = static_cast<int>(sectionBand.size());
				const int b = bandOfRep[r];
				int       sz = 0;
				sectionBand.push_back(b);
				sectionOfRep[r] = sid;
				stack.clear();
				stack.push_back(r);

				while (!stack.empty()) {
					const std::uint32_t u = stack.back();
					stack.pop_back();
					++sz;
					const std::uint32_t beg = a_graph.adjOffsets[u];
					const std::uint32_t end = a_graph.adjOffsets[u + 1];
					for (std::uint32_t k = beg; k < end; ++k) {
						const std::uint32_t x = a_graph.adjNeighbors[k];
						const auto          bIt = bandOfRep.find(x);
						if (bIt != bandOfRep.end() && bIt->second == b && !sectionOfRep.contains(x)) {
							sectionOfRep[x] = sid;
							stack.push_back(x);
						}
					}
				}
				sectionSize.push_back(sz);
			}

			const int numSections = static_cast<int>(sectionBand.size());
			if (numSections == 0) {
				return;
			}

			std::vector<std::vector<int>> perBand(static_cast<std::size_t>(maxBand + 1));
			for (int s = 0; s < numSections; ++s) {
				perBand[static_cast<std::size_t>(sectionBand[static_cast<std::size_t>(s)])].push_back(s);
			}

			std::vector<std::set<int>> parents(static_cast<std::size_t>(numSections));
			std::vector<std::set<int>> children(static_cast<std::size_t>(numSections));
			std::vector<std::set<int>> up(static_cast<std::size_t>(numSections));

			for (const auto& [r, s] : sectionOfRep) {
				const std::uint32_t beg = a_graph.adjOffsets[r];
				const std::uint32_t end = a_graph.adjOffsets[r + 1];
				for (std::uint32_t k = beg; k < end; ++k) {
					const std::uint32_t x = a_graph.adjNeighbors[k];
					const auto          sIt = sectionOfRep.find(x);
					if (sIt != sectionOfRep.end() && sectionBand[sIt->second] < sectionBand[s]) {
						up[s].insert(sIt->second);
					}
				}
			}

			for (int s = 0; s < numSections; ++s) {
				if (up[s].empty()) {
					continue;
				}
				int topB = -1;
				for (const int sx : up[s]) {
					topB = (std::max)(topB, sectionBand[sx]);
				}
				for (const int sx : up[s]) {
					if (sectionBand[sx] == topB) {
						parents[s].insert(sx);
						children[sx].insert(s);
					}
				}
			}

			struct LocalCard
			{
				int              parent{ -1 };
				int              first{ 0 };
				int              last{ 0 };
				std::vector<int> sections;
			};

			std::vector<int>       cardOfSection(static_cast<std::size_t>(numSections), 0);
			std::vector<LocalCard> local;

			for (const auto& bandList : perBand) {
				for (const int s : bandList) {
					int P = -1;
					if (!parents[s].empty()) {
						for (const int p : parents[s]) {
							if (P < 0 || sectionSize[p] > sectionSize[P]) {
								P = p;
							}
						}
					}
					int biggest = -1;
					if (P >= 0) {
						for (const int ch : children[P]) {
							if (biggest < 0 || sectionSize[ch] > sectionSize[biggest]) {
								biggest = ch;
							}
						}
					}

					int c = 0;
					if (P >= 0 && (s == biggest || static_cast<float>(sectionSize[s]) < 0.3f * static_cast<float>(sectionSize[biggest]))) {
						c = cardOfSection[P];
					} else {
						c = static_cast<int>(local.size());
						local.push_back({ (P < 0) ? -1 : cardOfSection[P], sectionBand[s], sectionBand[s], {} });
					}
					cardOfSection[s] = c;
					local[c].last = sectionBand[s];
					local[c].sections.push_back(s);
				}
			}

			std::vector<int> target(local.size());
			std::iota(target.begin(), target.end(), 0);
			auto findRoot = [&](int a_c) {
				while (target[a_c] != a_c) {
					target[a_c] = target[target[a_c]];
					a_c = target[a_c];
				}
				return a_c;
			};

			for (int c = 0; c < static_cast<int>(local.size()); ++c) {
				const int bands = local[c].last - local[c].first + 1;
				int       sz = 0;
				for (const int s : local[c].sections) {
					sz += sectionSize[s];
				}
				if (bands >= kMinCardBands && sz >= 6) {
					continue;
				}
				if (local[c].parent >= 0) {
					target[c] = findRoot(local[c].parent);
				} else {
					int bestChild = -1;
					int bestSz = -1;
					for (int k = 0; k < static_cast<int>(local.size()); ++k) {
						if (k != c && local[k].parent == c) {
							int ksz = 0;
							for (const int s : local[k].sections) {
								ksz += sectionSize[s];
							}
							if (ksz > bestSz) {
								bestSz = ksz;
								bestChild = k;
							}
						}
					}
					if (bestChild >= 0) {
						target[c] = bestChild;
						local[bestChild].parent = -1;
						local[bestChild].first = local[c].first;
					}
				}
			}

			std::unordered_map<int, std::vector<int>> sectionsOf;
			for (int c = 0; c < static_cast<int>(local.size()); ++c) {
				const int f = findRoot(c);
				auto&     dst = sectionsOf[f];
				dst.insert(dst.end(), local[c].sections.begin(), local[c].sections.end());
			}

			std::vector<std::vector<std::uint32_t>> repsOfSection(static_cast<std::size_t>(numSections));
			for (const auto& [r, sx] : sectionOfRep) {
				repsOfSection[static_cast<std::size_t>(sx)].push_back(r);
			}

			std::vector<int> sectionRoot(static_cast<std::size_t>(numSections), 0);
			for (int pass = 0; pass < 4; ++pass) {
				for (const auto& [f, ss] : sectionsOf) {
					for (const int x : ss) {
						sectionRoot[x] = f;
					}
				}
				bool                     changed = false;
				std::vector<int>         keys;
				keys.reserve(sectionsOf.size());
				for (const auto& [f, _] : sectionsOf) {
					keys.push_back(f);
				}
				std::sort(keys.begin(), keys.end());

				for (const int f : keys) {
					if (findRoot(f) != f || sectionsOf.size() <= 1) {
						continue;
					}
					const auto& ss = sectionsOf[f];
					int         bMin = (std::numeric_limits<int>::max)();
					int         bMax = std::numeric_limits<int>::lowest();
					int         totSz = 0;
					for (const int x : ss) {
						bMin = (std::min)(bMin, sectionBand[x]);
						bMax = (std::max)(bMax, sectionBand[x]);
						totSz += sectionSize[x];
					}
					if ((bMax - bMin + 1) >= kMinCardBands && totSz >= 6) {
						continue;
					}

					std::unordered_set<int>      secSet(ss.begin(), ss.end());
					std::unordered_map<int, int> votes;
					for (const int sx : ss) {
						for (const std::uint32_t r : repsOfSection[static_cast<std::size_t>(sx)]) {
							const std::uint32_t beg = a_graph.adjOffsets[r];
							const std::uint32_t end = a_graph.adjOffsets[r + 1];
							for (std::uint32_t k = beg; k < end; ++k) {
								const auto syIt = sectionOfRep.find(a_graph.adjNeighbors[k]);
								if (syIt != sectionOfRep.end() && !secSet.contains(syIt->second)) {
									const int o = findRoot(sectionRoot[syIt->second]);
									if (o != f) {
										++votes[o];
									}
								}
							}
						}
					}
					if (votes.empty()) {
						continue;
					}
					int to = -1;
					int bestVotes = -1;
					for (const auto& [o, cnt] : votes) {
						if (cnt > bestVotes || (cnt == bestVotes && o < to)) {
							bestVotes = cnt;
							to = o;
						}
					}
					target[f] = to;
					auto& dst = sectionsOf[to];
					dst.insert(dst.end(), ss.begin(), ss.end());
					sectionsOf.erase(f);
					changed = true;
				}
				if (!changed) {
					break;
				}
			}

			std::vector<int> liveLocalIds;
			{
				std::unordered_set<int> seen;
				for (int c = 0; c < static_cast<int>(local.size()); ++c) {
					const int r = findRoot(c);
					if (seen.insert(r).second) {
						liveLocalIds.push_back(r);
					}
				}
			}
			std::sort(liveLocalIds.begin(), liveLocalIds.end(), [&](int a_a, int a_b) {
				return (local[a_a].first != local[a_b].first) ? (local[a_a].first < local[a_b].first) : (a_a < a_b);
			});

			std::unordered_map<int, std::uint32_t> idOf;
			for (const int c : liveLocalIds) {
				HairCard card;
				card.id = static_cast<std::uint32_t>(a_cards.size());
				card.pieceId = a_piece.id;
				card.half = a_half;
				card.firstBand = local[c].first;
				card.lastBand = local[c].last;
				idOf[c] = card.id;
				a_piece.cards.push_back(card.id);
				a_cards.push_back(std::move(card));
			}

			for (const int c : liveLocalIds) {
				int par = local[c].parent;
				while (par >= 0 && findRoot(par) == c) {
					par = local[par].parent;
				}
				if (par >= 0) {
					const int parRoot = findRoot(par);
					if (const auto it = idOf.find(parRoot); it != idOf.end()) {
						a_cards[idOf[c]].parentCard = static_cast<std::int32_t>(it->second);
					}
				}
			}

			for (const std::uint32_t v : a_verts) {
				const int           sec = sectionOfRep[a_graph.rep[v]];
				const std::uint32_t cid = idOf[findRoot(cardOfSection[sec])];
				a_cards[cid].verts.push_back(v);
				a_cardOf[v] = static_cast<std::int32_t>(cid);
			}

			for (const int c : liveLocalIds) {
				auto& card = a_cards[idOf[c]];
				if (card.verts.empty()) {
					continue;
				}
				int bMin = (std::numeric_limits<int>::max)();
				int bMax = std::numeric_limits<int>::lowest();
				for (const std::uint32_t v : card.verts) {
					const int b = (std::max)(0, static_cast<int>(std::floor(a_sOf[v] / kBandWidth)));
					bMin = (std::min)(bMin, b);
					bMax = (std::max)(bMax, b);
				}
				card.firstBand = bMin;
				card.lastBand = bMax;
			}
		}

		void DescribeCard(
			HairCard&                      a_card,
			const std::vector<Math::Vec3>& a_verts,
			const std::vector<float>&      a_sOf)
		{
			if (a_card.verts.empty()) {
				return;
			}

			std::map<int, std::vector<std::uint32_t>> bands;
			float                                     sMin = kInf;
			float                                     sMax = -kInf;
			for (const std::uint32_t v : a_card.verts) {
				const float sv = a_sOf[v];
				sMin = (std::min)(sMin, sv);
				sMax = (std::max)(sMax, sv);
				const int b = (std::max)(0, static_cast<int>(std::floor(sv / kBandWidth)));
				bands[b].push_back(v);
			}

			std::vector<float> widths;
			widths.reserve(bands.size());
			std::vector<Math::Vec3> centerRaw;
			centerRaw.reserve(bands.size());

			for (const auto& [_, bVerts] : bands) {
				std::vector<Math::Vec3> pts;
				pts.reserve(bVerts.size());
				Math::Vec3 sum{};
				for (const std::uint32_t v : bVerts) {
					pts.push_back(a_verts[v]);
					sum += a_verts[v];
				}
				widths.push_back(Extent(pts));
				centerRaw.push_back(sum * (1.0f / static_cast<float>(bVerts.size())));
			}

			if (!widths.empty()) {
				std::sort(widths.begin(), widths.end());
				a_card.width = widths[widths.size() / 2];
			}
			a_card.s0 = sMin;
			a_card.length = (std::max)(0.0f, sMax - sMin);
			a_card.wisp = (a_card.width < kWispWidth) || (static_cast<int>(a_card.verts.size()) < kWispVerts);
			a_card.wide = (a_card.width >= kWideCardWidth);

			auto center = SmoothPolyline(std::move(centerRaw), 1);
			if (!a_card.wide) {
				a_card.lines.push_back(std::move(center));
				return;
			}

			std::array<std::vector<Math::Vec3>, 3> thirds;
			bool                                   hasPrevAxis = false;
			Math::Vec3                             prevAxis{};

			for (const auto& [_, bVerts] : bands) {
				std::vector<Math::Vec3> pts;
				pts.reserve(bVerts.size());
				Math::Vec3 mean{};
				for (const std::uint32_t v : bVerts) {
					pts.push_back(a_verts[v]);
					mean += a_verts[v];
				}
				mean = mean * (1.0f / static_cast<float>(pts.size()));
				auto [p, q] = FarthestPair(pts);
				if (hasPrevAxis && (q - p).Dot(prevAxis) < 0.0f) {
					std::swap(p, q);
				}
				const Math::Vec3 axis = q - p;
				prevAxis = axis;
				hasPrevAxis = true;
				const float len2 = axis.LengthSq();
				if (len2 < 1e-6f) {
					for (auto& t : thirds) {
						t.push_back(mean);
					}
					continue;
				}
				std::array<Math::Vec3, 3> sums{};
				std::array<int, 3>        cnts{};
				for (const auto& x : pts) {
					const int k = std::clamp(static_cast<int>((x - p).Dot(axis) / len2 * 3.0f), 0, 2);
					sums[k] += x;
					++cnts[k];
				}
				for (int k = 0; k < 3; ++k) {
					if (cnts[k] > 0) {
						thirds[k].push_back(sums[k] * (1.0f / static_cast<float>(cnts[k])));
					}
				}
			}

			for (auto& t : thirds) {
				if (t.size() >= 2) {
					a_card.lines.push_back(SmoothPolyline(std::move(t), 1));
				}
			}
			if (a_card.lines.empty()) {
				a_card.lines.push_back(std::move(center));
			}
		}

		Segmentation RunSegmentation(
			const MeshGraph&               a_graph,
			const std::vector<Math::Vec3>& a_verts,
			float                          a_rootHeight,
			bool                           a_skullRoots)
		{
			Segmentation seg;
			auto         hr = ComputeHangDistance(a_graph, a_verts, a_rootHeight, a_skullRoots);
			seg.hang = std::move(hr.hang);
			seg.pieceOf = std::move(hr.pieceOf);
			seg.cardOf.assign(a_graph.vertCount, -1);
			seg.s.assign(a_graph.vertCount, 0.0f);
			seg.foldCut.assign(a_graph.vertCount, std::numeric_limits<float>::quiet_NaN());

			std::vector<std::uint32_t> anchorVerts;
			for (std::size_t pid = 0; pid < hr.pieceVerts.size(); ++pid) {
				if (hr.pieceVerts[pid].size() >= 30) {
					anchorVerts.insert(anchorVerts.end(), hr.pieceVerts[pid].begin(), hr.pieceVerts[pid].end());
				}
			}
			PointGrid anchors(a_verts, anchorVerts, 2.0f);
			SegmentationScratch scratch(a_graph.vertCount);

			for (std::size_t pid = 0; pid < hr.pieceVerts.size(); ++pid) {
				const auto& verts = hr.pieceVerts[pid];
				if (verts.empty()) {
					continue;
				}
				float h0 = kInf;
				float h1 = -kInf;
				bool  anyAboveRoot = false;
				for (const std::uint32_t v : verts) {
					h0 = (std::min)(h0, seg.hang[v]);
					h1 = (std::max)(h1, seg.hang[v]);
					if (a_verts[v].z >= a_rootHeight) {
						anyAboveRoot = true;
					}
				}

				HairPiece piece;
				piece.id = static_cast<std::uint32_t>(pid);
				piece.verts = verts;
				piece.hangMin = h0;
				piece.hangMax = h1;

				const bool hugsScalp = a_graph.hasHeadDist &&
				                       (MedianHeadDist(piece, a_graph) < kScalpHugMedianHead) &&
				                       [&]() {
					                       float minZ = kInf;
					                       for (const std::uint32_t v : verts) {
						                       minZ = (std::min)(minZ, a_verts[v].z);
					                       }
					                       return minZ >= kHugLowestZ;
				                       }();

				if (h1 < kScalpCapHangMax || hugsScalp) {
					piece.kind = PieceKind::kScalpCap;
					piece.shape = PieceShape::kCap;
					HairCard cap;
					cap.id = static_cast<std::uint32_t>(seg.cards.size());
					cap.pieceId = piece.id;
					cap.verts = verts;
					std::vector<Math::Vec3> pts;
					pts.reserve(verts.size());
					for (const std::uint32_t v : verts) {
						pts.push_back(a_verts[v]);
						seg.cardOf[v] = static_cast<std::int32_t>(cap.id);
						seg.s[v] = seg.hang[v] - h0;
					}
					cap.width = Extent(pts);
					cap.length = h1 - h0;
					piece.cards.push_back(cap.id);
					seg.cards.push_back(std::move(cap));
					seg.pieces.push_back(std::move(piece));
					continue;
				}

				piece.kind = (hr.pieceHasRootSeeds[pid] || anyAboveRoot) ? PieceKind::kRooted : PieceKind::kFloating;
				seg.pieces.push_back(std::move(piece));
				auto& pieceRef = seg.pieces.back();

				auto halves = ClassifyAndSplitPiece(
					pieceRef,
					a_graph,
					a_verts,
					seg.hang,
					seg.pieceOf,
					anchors,
					scratch,
					seg.s,
					seg.foldCut,
					seg.foldCount,
					seg.curlCount);

				for (const auto& sl : halves) {
					TrackCardsInSlice(pieceRef, sl.half, sl.verts, seg.s, a_graph, seg.cards, seg.cardOf);
				}
			}

			for (auto& c : seg.cards) {
				if (seg.pieces[c.pieceId].kind == PieceKind::kScalpCap) {
					continue;
				}
				DescribeCard(c, a_verts, seg.s);
				if (c.wisp) {
					++seg.wispCount;
				}
			}

			return seg;
		}

		// --- Rope & Long Region Helpers ---
		std::uint64_t Cell2D(const Math::Vec3& a_p) noexcept
		{
			return PackCellKey2D(
				static_cast<std::int32_t>(std::floor(a_p.x / 1.5f)),
				static_cast<std::int32_t>(std::floor(a_p.y / 1.5f)));
		}

		std::uint64_t Voxel1(const Math::Vec3& a_p) noexcept
		{
			return PackCellKey(
				static_cast<std::int32_t>(std::floor(a_p.x)),
				static_cast<std::int32_t>(std::floor(a_p.y)),
				static_cast<std::int32_t>(std::floor(a_p.z)));
		}

		float WidthXY(const std::vector<std::uint32_t>& a_vs, const std::vector<Math::Vec3>& a_verts) noexcept
		{
			if (a_vs.empty()) {
				return 0.0f;
			}
			float minX = kInf, maxX = -kInf, minY = kInf, maxY = -kInf;
			for (const std::uint32_t v : a_vs) {
				minX = (std::min)(minX, a_verts[v].x);
				maxX = (std::max)(maxX, a_verts[v].x);
				minY = (std::min)(minY, a_verts[v].y);
				maxY = (std::max)(maxY, a_verts[v].y);
			}
			return (std::max)(maxX - minX, maxY - minY);
		}

		float RopeBundleWidth(const std::vector<std::uint32_t>& a_band, const std::vector<Math::Vec3>& a_verts)
		{
			const float w = WidthXY(a_band, a_verts);
			if (w > kRopeMassWidthMax) {
				return kInf;
			}
			std::unordered_map<std::uint64_t, int> counts;
			for (const std::uint32_t v : a_band) {
				++counts[Cell2D(a_verts[v])];
			}
			std::unordered_set<std::uint64_t> seen;
			int                               best = 0;
			for (const auto& [cellKey, _] : counts) {
				if (!seen.insert(cellKey).second) {
					continue;
				}
				int                          n = 0;
				std::vector<std::uint64_t>   st{ cellKey };
				while (!st.empty()) {
					const std::uint64_t cur = st.back();
					st.pop_back();
					n += counts[cur];
					const auto cx = static_cast<std::int32_t>(static_cast<std::uint32_t>(cur >> 32));
					const auto cy = static_cast<std::int32_t>(static_cast<std::uint32_t>(cur & 0xFFFFFFFFu));
					for (int dx = -1; dx <= 1; ++dx) {
						for (int dy = -1; dy <= 1; ++dy) {
							const std::uint64_t nb = PackCellKey2D(cx + dx, cy + dy);
							if (counts.contains(nb) && seen.insert(nb).second) {
								st.push_back(nb);
							}
						}
					}
				}
				best = (std::max)(best, n);
			}
			return (static_cast<float>(best) >= 0.85f * static_cast<float>(a_band.size())) ? w : kInf;
		}

		float DetectRopeStart(
			const std::vector<std::uint32_t>& a_verts,
			const std::vector<Math::Vec3>&    a_vertsAll,
			const std::vector<float>&         a_depth)
		{
			if (a_verts.empty()) {
				return -1.0f;
			}
			float bottom = 0.0f;
			std::unordered_map<int, std::vector<std::uint32_t>> bands;
			for (const std::uint32_t v : a_verts) {
				bottom = (std::max)(bottom, a_depth[v]);
				bands[static_cast<int>(a_depth[v] / 2.0f)].push_back(v);
			}

			const int           last = static_cast<int>(bottom / 2.0f);
			int                 start = -1;
			std::map<int, float> widths;
			for (int b = last; b >= 1; --b) {
				const auto it = bands.find(b);
				if (it == bands.end() || it->second.size() < 5) {
					if (start >= 0 && (start - b) > kRopeMaxGapBands) {
						break;
					}
					continue;
				}
				const float w = RopeBundleWidth(it->second, a_vertsAll);
				if (w > kRopeMassWidthMax) {
					break;
				}
				widths[b] = w;
				start = b;
			}
			if (start < 1) {
				return -1.0f;
			}
			const float at = static_cast<float>(start) * 2.0f;
			if ((bottom - at) < kRopeLengthMin) {
				return -1.0f;
			}

			std::vector<float> lower;
			for (const auto& [b, w] : widths) {
				if (static_cast<float>(b) * 2.0f >= at + (bottom - at) * 0.5f) {
					lower.push_back(w);
				}
			}
			if (lower.empty()) {
				return -1.0f;
			}
			std::sort(lower.begin(), lower.end());
			return (lower[lower.size() / 2] <= kRopeWidthMax) ? at : -1.0f;
		}

		std::vector<std::vector<std::uint32_t>> BandComponents2D(
			const std::vector<std::uint32_t>& a_band,
			const std::vector<Math::Vec3>&    a_verts)
		{
			std::map<std::pair<std::int32_t, std::int32_t>, std::vector<std::uint32_t>> byCell;
			for (const std::uint32_t v : a_band) {
				byCell[{
					static_cast<std::int32_t>(std::floor(a_verts[v].x / 1.5f)),
					static_cast<std::int32_t>(std::floor(a_verts[v].y / 1.5f))
				}].push_back(v);
			}
			std::set<std::pair<std::int32_t, std::int32_t>> seen;
			std::vector<std::vector<std::uint32_t>>        res;
			for (const auto& [c0, _] : byCell) {
				if (!seen.insert(c0).second) {
					continue;
				}
				std::vector<std::uint32_t>                        comp;
				std::vector<std::pair<std::int32_t, std::int32_t>> st{ c0 };
				while (!st.empty()) {
					const auto [x, y] = st.back();
					st.pop_back();
					const auto& vs = byCell[{ x, y }];
					comp.insert(comp.end(), vs.begin(), vs.end());
					for (int dx = -1; dx <= 1; ++dx) {
						for (int dy = -1; dy <= 1; ++dy) {
							const std::pair<std::int32_t, std::int32_t> nb{ x + dx, y + dy };
							if (byCell.contains(nb) && seen.insert(nb).second) {
								st.push_back(nb);
							}
						}
					}
				}
				std::sort(comp.begin(), comp.end());
				res.push_back(std::move(comp));
			}
			return res;
		}

		bool CellsTouch2D(const std::unordered_set<std::uint64_t>& a_a, const std::unordered_set<std::uint64_t>& a_b)
		{
			for (const std::uint64_t k : a_a) {
				const auto cx = static_cast<std::int32_t>(static_cast<std::uint32_t>(k >> 32));
				const auto cy = static_cast<std::int32_t>(static_cast<std::uint32_t>(k & 0xFFFFFFFFu));
				for (int dx = -1; dx <= 1; ++dx) {
					for (int dy = -1; dy <= 1; ++dy) {
						if (a_b.contains(PackCellKey2D(cx + dx, cy + dy))) {
							return true;
						}
					}
				}
			}
			return false;
		}

		bool VoxelTouches(std::uint64_t a_c, const std::unordered_set<std::uint64_t>& a_set)
		{
			const auto unpack = [](std::uint32_t u) -> std::int32_t {
				return (u & 0x100000u) ? static_cast<std::int32_t>(u | ~0x1FFFFFu) : static_cast<std::int32_t>(u);
			};
			const auto cx = unpack(static_cast<std::uint32_t>((a_c >> 42) & 0x1FFFFFu));
			const auto cy = unpack(static_cast<std::uint32_t>((a_c >> 21) & 0x1FFFFFu));
			const auto cz = unpack(static_cast<std::uint32_t>(a_c & 0x1FFFFFu));
			for (int dx = -1; dx <= 1; ++dx) {
				for (int dy = -1; dy <= 1; ++dy) {
					for (int dz = -1; dz <= 1; ++dz) {
						if (a_set.contains(PackCellKey(cx + dx, cy + dy, cz + dz))) {
							return true;
						}
					}
				}
			}
			return false;
		}

		void ResampleToGuideChain(
			RigLine&             a_line,
			const AnalyzerConfig& a_cfg,
			bool                 a_isRope,
			bool                 a_isShortHold,
			std::uint32_t        a_minNodes,
			std::uint32_t        a_maxNodes,
			std::uint16_t        a_chainId,
			const std::string&   a_label,
			GuideChain&          a_out)
		{
			const float len = (std::max)(a_line.Length(), 1e-3f);
			const auto  nb = std::clamp(
                static_cast<std::uint32_t>(std::ceil(len / a_cfg.nodeSpacing)) + 1u,
                (std::max)(2u, a_minNodes),
                (std::max)(2u, a_maxNodes));
			const std::uint32_t segCount = nb - 1u;
			a_line.segment = len / static_cast<float>(segCount);
			a_line.joints.resize(nb);
			for (std::uint32_t j = 0; j < nb; ++j) {
				a_line.joints[j] = a_line.At(static_cast<float>(j) * a_line.segment);
			}

			a_out.id = a_chainId;
			a_out.label = a_label;
			a_out.isRope = a_isRope;
			a_out.isShortShapeHold = a_isShortHold;
			a_out.isCurled = false;
			a_out.parentChain = a_line.parentLine;
			a_out.bundleId = a_line.bundle;
			a_out.s0 = a_line.s0;
			a_out.length = len;
			a_out.restNodes = a_line.joints;
			a_out.nodeArc.resize(nb);
			a_out.segmentLengths.resize(segCount);
			a_out.nodeStiffness.resize(nb);
			a_out.nodeRadius.resize(nb);

			if (nb >= 3) {
				float pathLen = 0.0f;
				float minDot = 1.0f;
				for (std::uint32_t j = 0; j < segCount; ++j) {
					const Math::Vec3 d0 = a_out.restNodes[j + 1] - a_out.restNodes[j];
					pathLen += d0.Length();
					if (j + 1 < segCount) {
						const Math::Vec3 d1 = a_out.restNodes[j + 2] - a_out.restNodes[j + 1];
						const Math::Vec3 u0 = d0.Normalized();
						const Math::Vec3 u1 = d1.Normalized();
						if (u0.LengthSq() > 1e-6f && u1.LengthSq() > 1e-6f) {
							minDot = (std::min)(minDot, u0.Dot(u1));
						}
					}
				}
				const float straight = (std::max)(1e-3f, Distance(a_out.restNodes.front(), a_out.restNodes.back()));
				if (minDot < 0.707f || (pathLen / straight) > 1.25f) {
					a_out.isCurled = true;
					std::vector<Math::Vec3> smoothed = a_out.restNodes;
					for (std::uint32_t j = 1; j + 1 < nb; ++j) {
						smoothed[j] = a_out.restNodes[j - 1] * 0.2f +
						              a_out.restNodes[j] * 0.6f +
						              a_out.restNodes[j + 1] * 0.2f;
					}
					a_out.restNodes = std::move(smoothed);
				}
			}

			for (std::uint32_t j = 0; j < nb; ++j) {
				a_out.nodeArc[j] = static_cast<float>(j) * a_line.segment;
				const float frac = static_cast<float>(j) / static_cast<float>(nb - 1u);
				a_out.nodeStiffness[j] = a_isShortHold ? (0.95f - 0.35f * frac) : (0.85f - 0.45f * frac);
				a_out.nodeRadius[j] = a_isRope ? 1.2f : 1.5f;
			}
			for (std::uint32_t j = 0; j < segCount; ++j) {
				a_out.segmentLengths[j] = (std::max)(0.05f, Distance(a_out.restNodes[j], a_out.restNodes[j + 1]));
			}
		}

		void FinalizeSeamSmoothingAndCoherence(
			const Segmentation&            a_seg,
			const MeshGraph&               a_graph,
			const AnalyzerConfig&          a_cfg,
			const std::vector<GuideChain>& a_chains,
			std::vector<VertexBinding>&    a_bindings,
			std::vector<std::uint32_t>&    a_activeVerts,
			std::uint32_t&                 a_outTornEdges,
			float&                         a_outMaxJump)
		{
			const std::size_t n = a_graph.vertCount;
			if (n == 0 || a_chains.empty()) {
				return;
			}

			// Encode (chainIdx, segIdx) as uint32_t key
			auto packKey = [](std::uint16_t a_c, std::uint8_t a_s) -> std::uint32_t {
				return (static_cast<std::uint32_t>(a_c) << 8) | a_s;
			};

			struct SmallWeights
			{
				std::array<std::uint32_t, 8> keys{};
				std::array<float, 8>         vals{};
				std::uint8_t                 count{ 0 };

				void Clear() noexcept { count = 0; }

				void Add(std::uint32_t a_key, float a_w) noexcept
				{
					if (a_w <= 1e-6f) {
						return;
					}
					for (std::uint8_t i = 0; i < count; ++i) {
						if (keys[i] == a_key) {
							vals[i] += a_w;
							return;
						}
					}
					if (count < 8) {
						keys[count] = a_key;
						vals[count] = a_w;
						++count;
						return;
					}
					std::uint8_t minIdx = 0;
					for (std::uint8_t i = 1; i < 8; ++i) {
						if (vals[i] < vals[minIdx]) {
							minIdx = i;
						}
					}
					if (a_w > vals[minIdx]) {
						keys[minIdx] = a_key;
						vals[minIdx] = a_w;
					}
				}
			};

			std::vector<std::uint32_t> nonCapReps;
			std::vector<bool>          isNonCapRep(n, false);
			for (const std::uint32_t r : a_graph.uniqueReps) {
				const auto pid = a_seg.pieceOf[r];
				if (pid < a_seg.pieces.size() && a_seg.pieces[pid].kind != PieceKind::kScalpCap) {
					isNonCapRep[r] = true;
					nonCapReps.push_back(r);
				}
			}

			std::vector<SmallWeights> curW(n);
			std::vector<SmallWeights> nextW(n);
			std::vector<float>        curPin(n, 1.0f);
			std::vector<float>        nextPin(n, 1.0f);

			for (const std::uint32_t r : nonCapReps) {
				curPin[r] = a_bindings[r].pinWeight;
				for (std::uint8_t k = 0; k < a_bindings[r].influenceCount; ++k) {
					if (a_bindings[r].weight[k] > 1e-5f) {
						curW[r].Add(packKey(a_bindings[r].chainIdx[k], a_bindings[r].segIdx[k]), a_bindings[r].weight[k]);
					}
				}
			}

			for (std::uint32_t pass = 0; pass < a_cfg.smoothPasses; ++pass) {
				for (const std::uint32_t r : nonCapReps) {
					const std::uint32_t beg = a_graph.adjOffsets[r];
					const std::uint32_t end = a_graph.adjOffsets[r + 1];
					std::uint32_t       nbCount = 0;
					for (std::uint32_t k = beg; k < end; ++k) {
						if (isNonCapRep[a_graph.adjNeighbors[k]]) {
							++nbCount;
						}
					}
					if (nbCount == 0) {
						nextW[r] = curW[r];
						nextPin[r] = curPin[r];
						continue;
					}

					nextW[r].Clear();
					float pinAcc = 0.5f * curPin[r];
					for (std::uint8_t i = 0; i < curW[r].count; ++i) {
						nextW[r].Add(curW[r].keys[i], 0.5f * curW[r].vals[i]);
					}
					const float invNb = 0.5f / static_cast<float>(nbCount);
					for (std::uint32_t k = beg; k < end; ++k) {
						const std::uint32_t q = a_graph.adjNeighbors[k];
						if (!isNonCapRep[q]) {
							continue;
						}
						pinAcc += invNb * curPin[q];
						for (std::uint8_t i = 0; i < curW[q].count; ++i) {
							nextW[r].Add(curW[q].keys[i], invNb * curW[q].vals[i]);
						}
					}
					nextPin[r] = std::clamp(pinAcc, 0.0f, 1.0f);
				}

				curW.swap(nextW);
				curPin.swap(nextPin);
			}

			for (const std::uint32_t r : nonCapReps) {
				auto& b = a_bindings[r];
				b.pinWeight = curPin[r];

				std::array<std::pair<std::uint32_t, float>, 8> items{};
				std::size_t                                    itemCount = 0;
				for (std::uint8_t i = 0; i < curW[r].count; ++i) {
					if (curW[r].vals[i] > 1e-4f) {
						items[itemCount++] = { curW[r].keys[i], curW[r].vals[i] };
					}
				}
				std::sort(items.begin(), items.begin() + static_cast<std::ptrdiff_t>(itemCount), [](const auto& a_a, const auto& a_b) {
					return a_a.second > a_b.second;
				});
				if (itemCount > 4) {
					itemCount = 4;
				}
				float sum = 0.0f;
				for (std::size_t k = 0; k < itemCount; ++k) {
					sum += items[k].second;
				}
				b.influenceCount = static_cast<std::uint8_t>(itemCount);
				for (std::size_t k = 0; k < 4; ++k) {
					if (k < itemCount && sum > 1e-6f) {
						b.chainIdx[k] = static_cast<std::uint16_t>(items[k].first >> 8);
						b.segIdx[k] = static_cast<std::uint8_t>(items[k].first & 0xFFu);
						b.weight[k] = items[k].second / sum;
					} else {
						b.chainIdx[k] = 0xFFFFu;
						b.segIdx[k] = 0;
						b.weight[k] = 0.0f;
					}
				}
				if (b.influenceCount == 0) {
					b.pinWeight = 1.0f;
				}
			}

			// Propagate representative bindings to coincident vertices
			a_activeVerts.clear();
			for (std::size_t i = 0; i < n; ++i) {
				const std::uint32_t r = a_graph.rep[i];
				if (i != r) {
					const float standOff = a_bindings[i].skullStandOff;
					a_bindings[i] = a_bindings[r];
					a_bindings[i].skullStandOff = standOff;
				}
				if (a_bindings[i].pinWeight < 0.999f && a_bindings[i].influenceCount > 0) {
					a_activeVerts.push_back(static_cast<std::uint32_t>(i));
				}
			}

			// Measure weight coherence across welded edges (per chain)
			a_outTornEdges = 0;
			a_outMaxJump = 0.0f;
			for (const std::uint32_t a : nonCapReps) {
				const std::uint32_t beg = a_graph.adjOffsets[a];
				const std::uint32_t end = a_graph.adjOffsets[a + 1];
				for (std::uint32_t k = beg; k < end; ++k) {
					const std::uint32_t b = a_graph.adjNeighbors[k];
					if (b <= a || !isNonCapRep[b]) {
						continue;
					}
					const auto& ba = a_bindings[a];
					const auto& bb = a_bindings[b];
					const float ma = 1.0f - ba.pinWeight;
					const float mb = 1.0f - bb.pinWeight;
					if (ma < 0.05f && mb < 0.05f) {
						continue;
					}

					// Half-L1 distance over chain weights scaled by mobility (pinWeight included)
					std::array<std::uint16_t, 4> cA{};
					std::array<float, 4>         wA{};
					std::uint8_t                 nA = 0;
					for (std::uint8_t j = 0; j < ba.influenceCount; ++j) {
						const std::uint16_t cid = ba.chainIdx[j];
						const float         wv = ba.weight[j] * ma;
						bool                merged = false;
						for (std::uint8_t m = 0; m < nA; ++m) {
							if (cA[m] == cid) {
								wA[m] += wv;
								merged = true;
								break;
							}
						}
						if (!merged && nA < 4) {
							cA[nA] = cid;
							wA[nA] = wv;
							++nA;
						}
					}

					std::array<std::uint16_t, 4> cB{};
					std::array<float, 4>         wB{};
					std::uint8_t                 nB = 0;
					for (std::uint8_t j = 0; j < bb.influenceCount; ++j) {
						const std::uint16_t cid = bb.chainIdx[j];
						const float         wv = bb.weight[j] * mb;
						bool                merged = false;
						for (std::uint8_t m = 0; m < nB; ++m) {
							if (cB[m] == cid) {
								wB[m] += wv;
								merged = true;
								break;
							}
						}
						if (!merged && nB < 4) {
							cB[nB] = cid;
							wB[nB] = wv;
							++nB;
						}
					}

					float l1 = std::abs(ba.pinWeight - bb.pinWeight);
					for (std::uint8_t m = 0; m < nA; ++m) {
						float wb = 0.0f;
						for (std::uint8_t k2 = 0; k2 < nB; ++k2) {
							if (cB[k2] == cA[m]) {
								wb = wB[k2];
								wB[k2] = 0.0f;
								break;
							}
						}
						l1 += std::abs(wA[m] - wb);
					}
					for (std::uint8_t k2 = 0; k2 < nB; ++k2) {
						l1 += wB[k2];
					}
					const float jump = l1 * 0.5f;
					a_outMaxJump = (std::max)(a_outMaxJump, jump);
					if (jump > 0.5f) {
						++a_outTornEdges;
					}
				}
			}
		}

		// Populate VertexBinding from a RigLine at arc length a_arc
		void BindVertexToLine(
			const std::vector<RigLine>&    a_lines,
			const std::vector<GuideChain>& a_chains,
			const std::unordered_map<std::uint32_t, std::uint16_t>& a_lineToChain,
			std::uint32_t                  a_lineId,
			float                          a_arc,
			float                          a_pinWeight,
			VertexBinding&                 a_outBinding)
		{
			const auto& live = LiveLine(a_lines, a_lineId);
			const auto  cIt = a_lineToChain.find(live.id);
			if (cIt == a_lineToChain.end()) {
				a_outBinding.pinWeight = 1.0f;
				a_outBinding.influenceCount = 0;
				return;
			}
			const std::uint16_t cid = cIt->second;
			const auto&         chain = a_chains[cid];
			const std::uint32_t segCount = static_cast<std::uint32_t>(chain.segmentLengths.size());
			if (segCount == 0) {
				a_outBinding.pinWeight = 1.0f;
				a_outBinding.influenceCount = 0;
				return;
			}

			const float u = std::clamp(a_arc / (std::max)(1e-4f, live.segment), 0.0f, static_cast<float>(segCount));
			const float uBlend = (segCount > 1u)
			                         ? std::clamp(u - 0.5f, 0.0f, static_cast<float>(segCount - 1u))
			                         : 0.0f;
			const auto  s0 = (std::min)(static_cast<std::uint32_t>(std::floor(uBlend)), segCount - 1u);
			const float f = std::clamp(uBlend - static_cast<float>(s0), 0.0f, 1.0f);

			a_outBinding.pinWeight = std::clamp(a_pinWeight, 0.0f, 1.0f);
			if (s0 + 1u < segCount && f > 1e-4f && f < 0.9999f) {
				a_outBinding.influenceCount = 2;
				a_outBinding.chainIdx[0] = cid;
				a_outBinding.segIdx[0] = static_cast<std::uint8_t>(s0);
				a_outBinding.weight[0] = 1.0f - f;
				a_outBinding.chainIdx[1] = cid;
				a_outBinding.segIdx[1] = static_cast<std::uint8_t>(s0 + 1u);
				a_outBinding.weight[1] = f;
			} else {
				const std::uint8_t chosen = (f >= 0.9999f && s0 + 1u < segCount)
				                                ? static_cast<std::uint8_t>(s0 + 1u)
				                                : static_cast<std::uint8_t>(s0);
				a_outBinding.influenceCount = 1;
				a_outBinding.chainIdx[0] = cid;
				a_outBinding.segIdx[0] = chosen;
				a_outBinding.weight[0] = 1.0f;
			}
		}

		// --- Long Region + Rope Regime ---
		bool TryPlanLongRegionRegime(
			const Segmentation&            a_seg,
			const MeshGraph&               a_graph,
			const std::vector<Math::Vec3>& a_verts,
			const AnalyzerConfig&          a_cfg,
			AnalyzedHairAsset&             a_out)
		{
			const std::size_t  n = a_verts.size();
			std::vector<float> depth(n, 0.0f);
			std::vector<float> rawDepth(n, 0.0f);
			float              maxDepth = 0.0f;

			std::vector<std::uint32_t> movingPieces;
			std::size_t                totalMovingVerts = 0;

			for (std::size_t i = 0; i < n; ++i) {
				rawDepth[i] = a_cfg.rootHeight - a_verts[i].z;
				depth[i] = (std::max)(0.0f, rawDepth[i]);
			}
			for (const auto& p : a_seg.pieces) {
				if (p.kind == PieceKind::kScalpCap) {
					continue;
				}
				movingPieces.push_back(p.id);
				totalMovingVerts += p.verts.size();
				for (const std::uint32_t v : p.verts) {
					maxDepth = (std::max)(maxDepth, depth[v]);
				}
			}
			if (movingPieces.empty() || maxDepth < a_cfg.shortHairThreshold) {
				return false;
			}

			enum class Region : int
			{
				kBack = 0,
				kFrontLeft = 1,
				kFrontRight = 2
			};

			std::unordered_map<std::uint32_t, Region>     regionOf;
			std::unordered_map<std::uint32_t, Math::Vec3> lowCenter;
			for (const std::uint32_t pid : movingPieces) {
				const auto& p = a_seg.pieces[pid];
				float       dmax = 0.0f;
				for (const std::uint32_t v : p.verts) {
					dmax = (std::max)(dmax, depth[v]);
				}
				Math::Vec3 sum{};
				int        cnt = 0;
				for (const std::uint32_t v : p.verts) {
					if (depth[v] >= 0.5f * dmax) {
						sum += a_verts[v];
						++cnt;
					}
				}
				const Math::Vec3 c = (cnt > 0) ? (sum * (1.0f / static_cast<float>(cnt))) : a_verts[p.verts.front()];
				lowCenter[pid] = c;
				regionOf[pid] = (c.y > kFrontY) ? ((c.x > 0.0f) ? Region::kFrontLeft : Region::kFrontRight) : Region::kBack;
			}

			std::array<Region, 3> merged{ Region::kBack, Region::kFrontLeft, Region::kFrontRight };
			for (const std::uint32_t pid : movingPieces) {
				const auto& p = a_seg.pieces[pid];
				if (p.verts.size() < 100) {
					continue;
				}
				std::size_t front = 0;
				std::size_t back = 0;
				for (const std::uint32_t v : p.verts) {
					if (a_verts[v].z < -2.0f) {
						if (a_verts[v].y > kFrontY) {
							++front;
						} else if (a_verts[v].y < -kFrontY) {
							++back;
						}
					}
				}
				if (front >= p.verts.size() / 10 && back >= p.verts.size() / 10) {
					const Region fr = (lowCenter[pid].x > 0.0f) ? Region::kFrontLeft : Region::kFrontRight;
					merged[static_cast<std::size_t>(fr)] = Region::kBack;
				}
			}

			auto finalReg = [&](Region a_r) -> Region {
				return merged[static_cast<std::size_t>(a_r)];
			};

			for (const Region r : { Region::kFrontLeft, Region::kFrontRight }) {
				std::vector<std::uint32_t> rv;
				for (const std::uint32_t pid : movingPieces) {
					if (finalReg(regionOf[pid]) == r) {
						const auto& pv = a_seg.pieces[pid].verts;
						rv.insert(rv.end(), pv.begin(), pv.end());
					}
				}
				if (!rv.empty() && static_cast<float>(rv.size()) < kMinRegionShare * static_cast<float>(totalMovingVerts)) {
					if (DetectRopeStart(rv, a_verts, depth) < 0.0f) {
						merged[static_cast<std::size_t>(r)] = Region::kBack;
					}
				}
			}

			struct RopeGroup
			{
				std::vector<std::uint32_t> pieces;
				std::string                name;
				std::int32_t               bundleId{ 0 };
				std::vector<std::uint32_t> allVerts;
				float                      tie{ -1.0f };
				std::vector<std::uint32_t> ropeVerts;
				bool                       hasRope{ false };
				bool                       crossed{ false };
				bool                       stacked{ false };
				std::int32_t               sheetLineId{ -1 };
			};

			std::vector<RopeGroup> gs;
			std::int32_t           nextBundleId = 0;

			for (int rIdx = 0; rIdx < 3; ++rIdx) {
				const Region               reg = static_cast<Region>(rIdx);
				std::vector<std::uint32_t> rPieces;
				for (const std::uint32_t pid : movingPieces) {
					if (finalReg(regionOf[pid]) == reg) {
						rPieces.push_back(pid);
					}
				}
				if (rPieces.empty()) {
					continue;
				}
				const bool wrap = (reg == Region::kBack) &&
				                  (merged[1] == Region::kBack || merged[2] == Region::kBack) &&
				                  std::any_of(rPieces.begin(), rPieces.end(), [&](std::uint32_t pid) {
					                  return regionOf[pid] != Region::kBack;
				                  });
				float minX = kInf, maxX = -kInf;
				for (const std::uint32_t pid : rPieces) {
					minX = (std::min)(minX, lowCenter[pid].x);
					maxX = (std::max)(maxX, lowCenter[pid].x);
				}
				const int k = (reg == Region::kBack && !wrap && (maxX - minX) > kWideBackWidth) ? 2 : 1;

				std::vector<std::vector<std::uint32_t>> groups;
				if (k == 1) {
					groups.push_back(std::move(rPieces));
				} else {
					std::vector<std::uint32_t> leftP, rightP;
					for (const std::uint32_t pid : rPieces) {
						if (lowCenter[pid].x > 0.0f) {
							leftP.push_back(pid);
						} else {
							rightP.push_back(pid);
						}
					}
					if (!leftP.empty()) groups.push_back(std::move(leftP));
					if (!rightP.empty()) groups.push_back(std::move(rightP));
				}

				const std::int32_t bundleId = nextBundleId++;
				const char*        regName = (reg == Region::kBack) ? "Back" : (reg == Region::kFrontLeft ? "FrontL" : "FrontR");
				for (std::size_t gi = 0; gi < groups.size(); ++gi) {
					RopeGroup g;
					g.pieces = std::move(groups[gi]);
					g.name = (groups.size() == 1) ? regName : (std::string(regName) + (gi == 0 ? "L" : "R"));
					g.bundleId = bundleId;
					for (const std::uint32_t pid : g.pieces) {
						const auto& pv = a_seg.pieces[pid].verts;
						g.allVerts.insert(g.allVerts.end(), pv.begin(), pv.end());
					}
					if (groups.size() == 1) {
						g.tie = DetectRopeStart(g.allVerts, a_verts, depth);
						if (g.tie >= 0.0f) {
							g.hasRope = true;
							for (const std::uint32_t v : g.allVerts) {
								if (depth[v] >= g.tie) {
									g.ropeVerts.push_back(v);
								}
							}
						}
					}
					gs.push_back(std::move(g));
				}
			}

			// ByCard whole-piece membership for ropes
			auto byCardFilter = [&](RopeGroup& a_g) {
				if (!a_g.hasRope) {
					return;
				}
				std::unordered_set<std::uint32_t> ropeSet(a_g.ropeVerts.begin(), a_g.ropeVerts.end());
				std::unordered_set<std::uint32_t> pids;
				for (const std::uint32_t v : a_g.ropeVerts) {
					pids.insert(a_seg.pieceOf[v]);
				}
				for (const std::uint32_t pid : pids) {
					const auto& p = a_seg.pieces[pid];
					if (p.verts.size() >= a_g.allVerts.size() / 4) {
						continue;
					}
					std::size_t inside = 0;
					for (const std::uint32_t v : p.verts) {
						if (ropeSet.contains(v)) {
							++inside;
						}
					}
					if (inside * 2 >= p.verts.size() && !PieceHugsHead(p, a_graph, a_verts)) {
						for (const std::uint32_t v : p.verts) {
							ropeSet.insert(v);
						}
					} else {
						for (const std::uint32_t v : p.verts) {
							ropeSet.erase(v);
						}
					}
				}
				float maxD = 0.0f;
				for (const std::uint32_t v : ropeSet) {
					maxD = (std::max)(maxD, depth[v]);
				}
				if (ropeSet.empty() || (maxD - a_g.tie) < kRopeLengthMin) {
					a_g.hasRope = false;
					a_g.tie = -1.0f;
					a_g.ropeVerts.clear();
					return;
				}
				a_g.ropeVerts.assign(ropeSet.begin(), ropeSet.end());
				std::sort(a_g.ropeVerts.begin(), a_g.ropeVerts.end());
			};

			for (auto& g : gs) {
				byCardFilter(g);
			}

			std::vector<bool> inRope(n, false);
			for (const auto& g : gs) {
				if (g.hasRope) {
					for (const std::uint32_t v : g.ropeVerts) {
						inRope[v] = true;
					}
				}
			}

			// Climb cross-region braids
			for (auto& g : gs) {
				if (!g.hasRope) {
					continue;
				}
				float maxNonRopeD = 0.0f;
				for (const std::uint32_t v : g.allVerts) {
					if (!inRope[v]) {
						maxNonRopeD = (std::max)(maxNonRopeD, depth[v]);
					}
				}
				if (maxNonRopeD >= kMinSheetAboveRope) {
					continue;
				}
				std::unordered_set<std::uint32_t> ownSet(g.allVerts.begin(), g.allVerts.end());
				std::unordered_map<int, std::vector<std::uint32_t>> candByBand;
				for (const std::uint32_t pid : movingPieces) {
					for (const std::uint32_t v : a_seg.pieces[pid].verts) {
						if (!inRope[v] && !ownSet.contains(v)) {
							candByBand[static_cast<int>(depth[v] / 2.0f)].push_back(v);
						}
					}
				}
				std::map<int, std::vector<std::uint32_t>> ropeByBand;
				for (const std::uint32_t v : g.ropeVerts) {
					ropeByBand[static_cast<int>(depth[v] / 2.0f)].push_back(v);
				}

				const int                  topBand = static_cast<int>(g.tie / 2.0f);
				std::vector<std::uint32_t> added;
				for (auto& [b, rv] : ropeByBand) {
					const auto cIt = candByBand.find(b);
					if (cIt == candByBand.end()) {
						continue;
					}
					std::unordered_set<std::uint64_t> rc;
					for (const std::uint32_t v : rv) {
						rc.insert(Cell2D(a_verts[v]));
					}
					std::vector<std::uint32_t> touching;
					for (const auto& comp : BandComponents2D(cIt->second, a_verts)) {
						std::unordered_set<std::uint64_t> cc;
						for (const std::uint32_t v : comp) {
							cc.insert(Cell2D(a_verts[v]));
						}
						if (CellsTouch2D(cc, rc)) {
							touching.insert(touching.end(), comp.begin(), comp.end());
						}
					}
					if (!touching.empty()) {
						std::vector<std::uint32_t> combined = rv;
						combined.insert(combined.end(), touching.begin(), touching.end());
						if (WidthXY(combined, a_verts) <= kRopeMassWidthMax) {
							added.insert(added.end(), touching.begin(), touching.end());
							if (b == topBand) {
								rv.insert(rv.end(), touching.begin(), touching.end());
							}
						}
					}
				}

				std::unordered_set<std::uint64_t> cells;
				if (const auto tIt = ropeByBand.find(topBand); tIt != ropeByBand.end()) {
					for (const std::uint32_t v : tIt->second) {
						cells.insert(Cell2D(a_verts[v]));
					}
				}
				for (int b = topBand - 1; b >= 1 && !cells.empty(); --b) {
					const auto cIt = candByBand.find(b);
					if (cIt == candByBand.end()) {
						break;
					}
					std::vector<std::uint32_t> touching;
					for (const auto& comp : BandComponents2D(cIt->second, a_verts)) {
						std::unordered_set<std::uint64_t> cc;
						for (const std::uint32_t v : comp) {
							cc.insert(Cell2D(a_verts[v]));
						}
						if (CellsTouch2D(cc, cells)) {
							touching.insert(touching.end(), comp.begin(), comp.end());
						}
					}
					if (touching.size() < 5 || WidthXY(touching, a_verts) > kRopeMassWidthMax) {
						break;
					}
					added.insert(added.end(), touching.begin(), touching.end());
					cells.clear();
					for (const std::uint32_t v : touching) {
						cells.insert(Cell2D(a_verts[v]));
					}
					g.tie = static_cast<float>(b) * 2.0f;
				}

				if (!added.empty()) {
					g.crossed = true;
					g.ropeVerts.insert(g.ropeVerts.end(), added.begin(), added.end());
					for (const std::uint32_t v : added) {
						inRope[v] = true;
					}
					byCardFilter(g);
					std::fill(inRope.begin(), inRope.end(), false);
					for (const auto& gg : gs) {
						if (gg.hasRope) {
							for (const std::uint32_t v : gg.ropeVerts) {
								inRope[v] = true;
							}
						}
					}
				}
			}

			// Stack upright cards above crown ponytail/braid ties
			for (auto& g : gs) {
				if (!g.hasRope || g.ropeVerts.empty()) {
					continue;
				}
				if (g.crossed && !a_graph.hasHeadDist) {
					continue;
				}
				std::unordered_set<std::uint32_t> taken;
				for (const std::uint32_t v : g.ropeVerts) {
					taken.insert(a_seg.pieceOf[v]);
				}
				std::vector<std::uint32_t> cur = g.ropeVerts;
				std::vector<std::uint32_t> added;

				for (int guard = 0; guard < 64; ++guard) {
					float top = -kInf;
					for (const std::uint32_t v : cur) {
						top = (std::max)(top, a_verts[v].z);
					}
					std::vector<std::uint32_t>        nearVerts;
					Math::Vec3                        c{};
					std::unordered_set<std::uint64_t> foot;
					std::unordered_set<std::uint64_t> vox;
					for (const std::uint32_t v : cur) {
						if (a_verts[v].z >= top - 3.0f) {
							nearVerts.push_back(v);
							c += a_verts[v];
							foot.insert(Cell2D(a_verts[v]));
							vox.insert(Voxel1(a_verts[v]));
						}
					}
					if (nearVerts.empty()) {
						break;
					}
					c = c * (1.0f / static_cast<float>(nearVerts.size()));

					std::vector<std::uint32_t> nextPieces;
					for (const auto& p : a_seg.pieces) {
						if (taken.contains(p.id) || p.verts.empty()) {
							continue;
						}
						bool anyIn = false;
						float minZ = kInf, maxZ = -kInf;
						Math::Vec3 pc{};
						for (const std::uint32_t v : p.verts) {
							if (inRope[v]) {
								anyIn = true;
								break;
							}
							minZ = (std::min)(minZ, a_verts[v].z);
							maxZ = (std::max)(maxZ, a_verts[v].z);
							pc += a_verts[v];
						}
						if (anyIn || minZ > top + 1.0f || maxZ < top + 0.5f) {
							continue;
						}
						const float wide = WidthXY(p.verts, a_verts);
						if (g.crossed && a_graph.hasHeadDist) {
							if (wide <= kRopeWidthMax && MedianHeadDist(p, a_graph) >= 1.5f) {
								bool touches = false;
								for (const std::uint32_t v : p.verts) {
									if (VoxelTouches(Voxel1(a_verts[v]), vox)) {
										touches = true;
										break;
									}
								}
								if (touches) {
									nextPieces.push_back(p.id);
								}
							}
							continue;
						}
						if (wide > kRopeWidthMax || (maxZ - minZ) < 0.95f * wide) {
							continue;
						}
						std::size_t inFoot = 0;
						for (const std::uint32_t v : p.verts) {
							if (foot.contains(Cell2D(a_verts[v]))) {
								++inFoot;
							}
						}
						if (static_cast<float>(inFoot) < kStackOverlap * static_cast<float>(p.verts.size())) {
							continue;
						}
						pc = pc * (1.0f / static_cast<float>(p.verts.size()));
						const float dxy = std::sqrt((pc.x - c.x) * (pc.x - c.x) + (pc.y - c.y) * (pc.y - c.y));
						if (dxy <= kStackReach) {
							nextPieces.push_back(p.id);
						}
					}
					if (nextPieces.empty()) {
						break;
					}
					for (const std::uint32_t pid : nextPieces) {
						taken.insert(pid);
						const auto& pv = a_seg.pieces[pid].verts;
						added.insert(added.end(), pv.begin(), pv.end());
						cur.insert(cur.end(), pv.begin(), pv.end());
					}
				}

				if (!added.empty()) {
					g.stacked = true;
					g.ropeVerts.insert(g.ropeVerts.end(), added.begin(), added.end());
					for (const std::uint32_t v : added) {
						inRope[v] = true;
					}
					float top = -kInf;
					for (const std::uint32_t v : g.ropeVerts) {
						top = (std::max)(top, a_verts[v].z);
					}
					g.tie = a_cfg.rootHeight - top;
				}
			}

			// Build sheet chains and rope chains
			std::vector<RigLine>               lines;
			std::vector<std::int32_t>          lineOfVert(n, -1);
			std::vector<std::int32_t>          lineOfVertB(n, -1);
			std::vector<float>                 lineBlendB(n, 0.0f);
			std::unordered_set<std::uint32_t>  ropeLineIds;
			std::unordered_set<std::uint32_t>  huggingPieces;
			const bool                         anyRope = std::any_of(gs.begin(), gs.end(), [](const RopeGroup& a_g) { return a_g.hasRope; });
			if (anyRope && a_graph.hasHeadDist) {
				for (const auto& p : a_seg.pieces) {
					if (PieceHugsHead(p, a_graph, a_verts)) {
						huggingPieces.insert(p.id);
					}
				}
			}

			auto buildChainFromBands = [&](
										   const std::vector<std::uint32_t>& a_vs,
										   const std::vector<float>&         a_distMetric,
										   float                             a_s0,
										   std::int32_t                      a_bundleId,
										   bool                              a_isRope) -> std::int32_t {
				if (a_vs.empty()) {
					return -1;
				}
				std::map<int, std::vector<std::uint32_t>> bands;
				for (const std::uint32_t v : a_vs) {
					// For long sheet chains, anchor Node 0 on the back/side root rim (z <= rootHeight + 1)
					// rather than averaging rigid upper-crown scalp vertices (which pulls Node 0 inside the skull).
					if (!a_isRope && rawDepth[v] < -1.0f) {
						continue;
					}
					bands[static_cast<int>(a_distMetric[v] - a_s0)].push_back(v);
				}
				if (bands.size() < 2) {
					bands.clear();
					for (const std::uint32_t v : a_vs) {
						bands[static_cast<int>(a_distMetric[v] - a_s0)].push_back(v);
					}
				}
				std::vector<Math::Vec3> pts;
				std::vector<float>      arc;
				pts.reserve(bands.size());
				arc.reserve(bands.size());
				for (const auto& [_, bVerts] : bands) {
					Math::Vec3 sum{};
					float      aSum = 0.0f;
					for (const std::uint32_t v : bVerts) {
						sum += a_verts[v];
						aSum += (a_distMetric[v] - a_s0);
					}
					pts.push_back(sum * (1.0f / static_cast<float>(bVerts.size())));
					arc.push_back(aSum / static_cast<float>(bVerts.size()));
				}
				if (pts.size() < 2) {
					return -1;
				}
				arc[0] = 0.0f;
				for (std::size_t i = 1; i < arc.size(); ++i) {
					arc[i] = (std::max)(arc[i], arc[i - 1] + 1e-3f);
				}
				pts = SmoothPolyline(std::move(pts), 3);

				RigLine l;
				l.id = static_cast<std::uint32_t>(lines.size());
				l.points = std::move(pts);
				l.arc = std::move(arc);
				l.s0 = a_s0;
				l.bundle = a_bundleId;
				l.isRope = a_isRope;
				lines.push_back(std::move(l));
				return static_cast<std::int32_t>(lines.size() - 1);
			};

			for (auto& g : gs) {
				std::vector<std::uint32_t> sheetVerts;
				for (const std::uint32_t v : g.allVerts) {
					if (!inRope[v] && !huggingPieces.contains(a_seg.pieceOf[v])) {
						sheetVerts.push_back(v);
					}
				}
				float len = 0.0f;
				for (const std::uint32_t v : sheetVerts) {
					len = (std::max)(len, depth[v]);
				}
				if (len < kMinSheetAboveRope && (g.hasRope || len < kMinChainLength)) {
					continue;
				}

				if (g.hasRope) {
					g.sheetLineId = buildChainFromBands(sheetVerts, depth, 0.0f, g.bundleId, false);
					if (g.sheetLineId >= 0) {
						for (const std::uint32_t v : sheetVerts) {
							lineOfVert[v] = g.sheetLineId;
						}
					}
					continue;
				}

				std::vector<std::uint32_t> hangVerts;
				hangVerts.reserve(sheetVerts.size());
				for (const std::uint32_t v : sheetVerts) {
					if (depth[v] >= 6.0f) {
						hangVerts.push_back(v);
					}
				}
				if (hangVerts.size() < 40) {
					hangVerts = sheetVerts;
				}

				const bool isBackGroup = (g.name.rfind("Back", 0) == 0);
				std::vector<std::uint32_t> frontLHang, frontRHang, backHangAll;
				for (const std::uint32_t v : hangVerts) {
					const auto& p = a_verts[v];
					if (isBackGroup && p.y > kFrontY) {
						if (p.x > 0.0f) {
							frontLHang.push_back(v);
						} else {
							frontRHang.push_back(v);
						}
					} else {
						backHangAll.push_back(v);
					}
				}

				auto maxDepthOf = [&](const std::vector<std::uint32_t>& a_vs) {
					float md = 0.0f;
					for (const std::uint32_t v : a_vs) {
						md = (std::max)(md, depth[v]);
					}
					return md;
				};

				const std::size_t minSectorVerts = (std::max<std::size_t>)(40, hangVerts.size() / 10);
				// A lock draped over one shoulder onto the chest can hold only a few percent of a dense back
				// curtain's verts (KS "Kyne": 986 of 20,524). Left on the back chain it swings with the back,
				// through the shoulder, so a long front lock gets its own chain even below the 10% share.
				const std::size_t minFrontLockVerts = (std::max<std::size_t>)(40, static_cast<std::size_t>(kFrontLockMinShare * static_cast<float>(hangVerts.size())));
				auto              frontSectorSplits = [&](const std::vector<std::uint32_t>& a_vs) {
					if (!isBackGroup) {
						return false;
					}
					const float md = maxDepthOf(a_vs);
					return (a_vs.size() >= minSectorVerts && md >= kMinChainLength) ||
					       (a_vs.size() >= minFrontLockVerts && md >= kFrontLockMinHang);
				};
				const bool splitFrontL = frontSectorSplits(frontLHang);
				const bool splitFrontR = frontSectorSplits(frontRHang);

				if (!splitFrontL) {
					backHangAll.insert(backHangAll.end(), frontLHang.begin(), frontLHang.end());
				}
				if (!splitFrontR) {
					backHangAll.insert(backHangAll.end(), frontRHang.begin(), frontRHang.end());
				}

				float backXSpan = 0.0f;
				if (backHangAll.size() >= 20) {
					std::vector<float> xs;
					xs.reserve(backHangAll.size());
					for (const std::uint32_t v : backHangAll) {
						xs.push_back(a_verts[v].x);
					}
					const std::size_t idx05 = xs.size() / 20;
					const std::size_t idx95 = (xs.size() * 19) / 20;
					std::nth_element(xs.begin(), xs.begin() + static_cast<std::ptrdiff_t>(idx05), xs.end());
					const float x05 = xs[idx05];
					std::nth_element(xs.begin(), xs.begin() + static_cast<std::ptrdiff_t>(idx95), xs.end());
					const float x95 = xs[idx95];
					backXSpan = x95 - x05;
				}

				std::vector<std::uint32_t> backLHang, backRHang;
				double                     sumXL = 0.0;
				double                     sumXR = 0.0;
				for (const std::uint32_t v : backHangAll) {
					if (a_verts[v].x > 0.0f) {
						backLHang.push_back(v);
						sumXL += a_verts[v].x;
					} else {
						backRHang.push_back(v);
						sumXR += a_verts[v].x;
					}
				}
				// Card hair often piles its layers into a few dense columns and thins toward tapered edges, so
				// the 5th-95th percentile under-reads the curtain's width (KS "Kyne": 12.5, while it is 15-17
				// edge to edge). The gap between the two halves' centroids is where BackL/BackR would sit, and
				// is half the width of an evenly filled sheet, so it reads such curtains at their real width.
				const float halfCentroidGap = (!backLHang.empty() && !backRHang.empty())
				                                  ? static_cast<float>(sumXL / static_cast<double>(backLHang.size()) -
				                                                       sumXR / static_cast<double>(backRHang.size()))
				                                  : 0.0f;
				const bool        wideBack = backXSpan > kWideBackWidth || halfCentroidGap > 0.5f * kWideBackWidth;
				const std::size_t minBackHalf = (std::max<std::size_t>)(40, (backHangAll.size() * 15) / 100);
				const bool        splitBackLR = wideBack &&
				                         backLHang.size() >= minBackHalf && backRHang.size() >= minBackHalf &&
				                         maxDepthOf(backLHang) >= kMinChainLength && maxDepthOf(backRHang) >= kMinChainLength;

				if (!splitFrontL && !splitFrontR && !splitBackLR) {
					g.sheetLineId = buildChainFromBands(sheetVerts, depth, 0.0f, g.bundleId, false);
					if (g.sheetLineId >= 0) {
						for (const std::uint32_t v : sheetVerts) {
							lineOfVert[v] = g.sheetLineId;
						}
					}
					continue;
				}

				// Partition all sheetVerts into active sectors; BackL/BackR share g.bundleId while FrontL/FrontR are independent (-1)
				std::vector<std::uint32_t> secFrontL, secFrontR, secBackL, secBackR, secBack;
				for (const std::uint32_t v : sheetVerts) {
					const auto& p = a_verts[v];
					if (splitFrontL && p.y > kFrontY && p.x > 0.0f) {
						secFrontL.push_back(v);
					} else if (splitFrontR && p.y > kFrontY && p.x <= 0.0f) {
						secFrontR.push_back(v);
					} else if (splitBackLR) {
						if (p.x > 0.0f) {
							secBackL.push_back(v);
						} else {
							secBackR.push_back(v);
						}
					} else {
						secBack.push_back(v);
					}
				}

				const std::int32_t lidFrontL = splitFrontL ? buildChainFromBands(secFrontL, depth, 0.0f, -1, false) : -1;
				const std::int32_t lidFrontR = splitFrontR ? buildChainFromBands(secFrontR, depth, 0.0f, -1, false) : -1;
				const std::int32_t lidBackL = splitBackLR ? buildChainFromBands(secBackL, depth, 0.0f, g.bundleId, false) : -1;
				const std::int32_t lidBackR = splitBackLR ? buildChainFromBands(secBackR, depth, 0.0f, g.bundleId, false) : -1;
				const std::int32_t lidBack = (!splitBackLR && !secBack.empty()) ? buildChainFromBands(secBack, depth, 0.0f, g.bundleId, false) : -1;

				g.sheetLineId = (lidBack >= 0) ? lidBack : ((lidBackL >= 0) ? lidBackL : ((lidBackR >= 0) ? lidBackR : ((lidFrontL >= 0) ? lidFrontL : lidFrontR)));

				for (const std::uint32_t v : sheetVerts) {
					const auto&  p = a_verts[v];
					std::int32_t backLid = lidBack;
					std::int32_t otherBackLid = -1;
					float        otherBackW = 0.0f;

					if (splitBackLR) {
						if (p.x > 0.0f) {
							backLid = (lidBackL >= 0) ? lidBackL : lidBackR;
							if (lidBackL >= 0 && lidBackR >= 0 && p.x < 2.0f) {
								otherBackLid = lidBackR;
								otherBackW = 1.0f - SmoothStep(-2.0f, 2.0f, p.x);
							}
						} else {
							backLid = (lidBackR >= 0) ? lidBackR : lidBackL;
							if (lidBackL >= 0 && lidBackR >= 0 && p.x > -2.0f) {
								otherBackLid = lidBackL;
								otherBackW = SmoothStep(-2.0f, 2.0f, p.x);
							}
						}
					}

					const std::int32_t frontLid = (p.x > 0.0f) ? lidFrontL : lidFrontR;
					if (frontLid >= 0 && p.y > kFrontY) {
						lineOfVert[v] = frontLid;
						if (backLid >= 0 && p.y < kFrontY + 2.0f) {
							lineOfVertB[v] = backLid;
							lineBlendB[v] = 1.0f - SmoothStep(kFrontY - 2.0f, kFrontY + 2.0f, p.y);
						}
					} else if (backLid >= 0) {
						lineOfVert[v] = backLid;
						if (frontLid >= 0 && p.y > kFrontY - 2.0f) {
							lineOfVertB[v] = frontLid;
							lineBlendB[v] = SmoothStep(kFrontY - 2.0f, kFrontY + 2.0f, p.y);
						} else if (otherBackLid >= 0 && otherBackW > 1e-4f) {
							lineOfVertB[v] = otherBackLid;
							lineBlendB[v] = otherBackW;
						}
					} else if (frontLid >= 0) {
						lineOfVert[v] = frontLid;
					}
				}
			}

			auto addRopeLine = [&](RopeGroup& a_g) {
				if (!a_g.hasRope || a_g.ropeVerts.empty()) {
					return;
				}
				const std::int32_t lid = buildChainFromBands(a_g.ropeVerts, rawDepth, a_g.tie, -1, true);
				if (lid < 0) {
					return;
				}
				auto& ropeLine = lines[static_cast<std::size_t>(lid)];
				ropeLineIds.insert(ropeLine.id);

				std::int32_t parentLid = -1;
				if (!a_g.stacked) {
					if (!a_g.crossed) {
						parentLid = a_g.sheetLineId;
					} else {
						// ParentNear: sheet line holding most vertices around tie
						Math::Vec3 tc{};
						int        tcnt = 0;
						for (const std::uint32_t v : a_g.ropeVerts) {
							if (rawDepth[v] < a_g.tie + 2.0f) {
								tc += a_verts[v];
								++tcnt;
							}
						}
						if (tcnt > 0) {
							tc = tc * (1.0f / static_cast<float>(tcnt));
							std::unordered_map<std::int32_t, int> sheetHits;
							for (std::size_t v = 0; v < n; ++v) {
								const std::int32_t sl = lineOfVert[v];
								if (sl >= 0 && !ropeLineIds.contains(static_cast<std::uint32_t>(sl)) &&
								    depth[v] >= a_g.tie - 3.0f && depth[v] <= a_g.tie &&
								    Distance(a_verts[v], tc) <= kRopeParentReach) {
									++sheetHits[sl];
								}
							}
							int bestHits = 4;
							for (const auto& [sl, cnt] : sheetHits) {
								if (cnt > bestHits) {
									bestHits = cnt;
									parentLid = sl;
								}
							}
						}
					}
				}
				if (parentLid >= 0) {
					ropeLine.parentLine = parentLid;
					ropeLine.parentArc = (std::min)(a_g.tie, lines[static_cast<std::size_t>(parentLid)].Length());
				}
				for (const std::uint32_t v : a_g.ropeVerts) {
					lineOfVert[v] = lid;
				}
				++a_out.ropeCount;
			};

			for (auto& g : gs) {
				if (g.hasRope && !g.crossed) {
					addRopeLine(g);
				}
			}
			for (auto& g : gs) {
				if (g.hasRope && g.crossed) {
					addRopeLine(g);
				}
			}

			if (lines.empty()) {
				return false;
			}

			// Convert RigLines into GuideChains
			std::unordered_map<std::uint32_t, std::uint16_t> lineToChain;
			a_out.chains.reserve(lines.size());
			for (auto& l : lines) {
				const std::uint16_t cid = static_cast<std::uint16_t>(a_out.chains.size());
				lineToChain[l.id] = cid;
				GuideChain gc;
				const std::uint32_t minN = l.isRope ? 5u : 4u;
				const std::uint32_t maxN = (l.isRope && l.Length() > kLongRopeThreshold) ? 7u : 5u;
				ResampleToGuideChain(
					l,
					a_cfg,
					l.isRope,
					false,
					minN,
					maxN,
					cid,
					l.isRope ? ("Rope_" + std::to_string(cid)) : ("Region_" + std::to_string(cid)),
					gc);
				a_out.chains.push_back(std::move(gc));
			}

			for (std::size_t li = 0; li < lines.size(); ++li) {
				if (lines[li].parentLine >= 0) {
					const auto pIt = lineToChain.find(static_cast<std::uint32_t>(lines[li].parentLine));
					if (pIt != lineToChain.end()) {
						auto&       gc = a_out.chains[lineToChain[lines[li].id]];
						const auto& pc = a_out.chains[pIt->second];
						gc.parentChain = static_cast<std::int32_t>(pIt->second);
						const float seg = (pc.segmentLengths.empty()) ? 1.0f : pc.segmentLengths.front();
						gc.parentNodeIndex = static_cast<std::uint16_t>(std::clamp(
							static_cast<int>(lines[li].parentArc / (std::max)(1e-4f, seg)),
							0,
							static_cast<int>(pc.restNodes.size()) - 1));
					}
				}
			}

			std::vector<float> chainMeanY(a_out.chains.size(), 0.0f);
			for (std::size_t c = 0; c < a_out.chains.size(); ++c) {
				const auto& rn = a_out.chains[c].restNodes;
				if (rn.size() > 1) {
					float sumY = 0.0f;
					for (std::size_t j = 1; j < rn.size(); ++j) {
						sumY += rn[j].y;
					}
					chainMeanY[c] = sumY / static_cast<float>(rn.size() - 1);
				} else if (!rn.empty()) {
					chainMeanY[c] = rn[0].y;
				}
			}

			// Bundle links for split back sheets sharing the same bundleId (never link front chains across the head)
			for (std::size_t a = 0; a < a_out.chains.size(); ++a) {
				for (std::size_t b = a + 1; b < a_out.chains.size(); ++b) {
					if (a_out.chains[a].bundleId >= 0 && a_out.chains[a].bundleId == a_out.chains[b].bundleId) {
						if (chainMeanY[a] > kFrontY || chainMeanY[b] > kFrontY) {
							continue;
						}
						const std::size_t minN = (std::min)(a_out.chains[a].restNodes.size(), a_out.chains[b].restNodes.size());
						if (minN > 1 && Distance(a_out.chains[a].restNodes[1], a_out.chains[b].restNodes[1]) > 18.0f) {
							continue;
						}
						for (std::size_t j = 1; j < minN; ++j) {
							BundleLink bl;
							bl.chainA = static_cast<std::uint16_t>(a);
							bl.nodeA = static_cast<std::uint16_t>(j);
							bl.chainB = static_cast<std::uint16_t>(b);
							bl.nodeB = static_cast<std::uint16_t>(j);
							bl.restDist = Distance(a_out.chains[a].restNodes[j], a_out.chains[b].restNodes[j]);
							a_out.bundleLinks.push_back(bl);
						}
					}
				}
			}

			// Bind vertices
			a_out.bindings.resize(n);
			for (std::size_t v = 0; v < n; ++v) {
				const auto pid = a_seg.pieceOf[v];
				if (a_graph.hasHeadDist) {
					a_out.bindings[v].skullStandOff = a_graph.headDist[v];
				}
				if (a_seg.pieces[pid].kind == PieceKind::kScalpCap || lineOfVert[v] < 0) {
					a_out.bindings[v].pinWeight = 1.0f;
					continue;
				}
				const auto  lid = static_cast<std::uint32_t>(lineOfVert[v]);
				const bool  isRopeVert = ropeLineIds.contains(lid);
				const float localArc = isRopeVert ? (std::max)(0.0f, rawDepth[v] - lines[lid].s0) : depth[v];
				float       pin = isRopeVert
				                      ? (1.0f - SmoothStep(0.0f, a_cfg.blendHang, localArc))
				                      : (1.0f - SmoothStep(a_cfg.rigidHang, a_cfg.rigidHang + a_cfg.blendHang, depth[v]));
				if (a_graph.hasHeadDist && a_verts[v].z > 0.0f) {
					const float crownHug = (1.0f - SmoothStep(0.35f, 1.35f, a_graph.headDist[v])) *
					                       SmoothStep(0.0f, 3.5f, a_verts[v].z);
					pin = (std::max)(pin, crownHug);
				}
				if (!isRopeVert && a_verts[v].y > kFrontY && a_verts[v].z > -3.5f) {
					const auto cidIt = lineToChain.find(LiveLine(lines, lid).id);
					if (cidIt != lineToChain.end() && cidIt->second < chainMeanY.size() && chainMeanY[cidIt->second] <= kFrontY) {
						const float frontBangGuard = SmoothStep(kFrontY, kFrontY + 4.0f, a_verts[v].y) *
						                             SmoothStep(-3.5f, 0.5f, a_verts[v].z);
						pin = (std::max)(pin, frontBangGuard);
					}
				}
				BindVertexToLine(lines, a_out.chains, lineToChain, lid, localArc, pin, a_out.bindings[v]);

				if (!isRopeVert && lineOfVertB[v] >= 0 && lineBlendB[v] > 1e-4f) {
					VertexBinding b2;
					BindVertexToLine(lines, a_out.chains, lineToChain, static_cast<std::uint32_t>(lineOfVertB[v]), depth[v], pin, b2);
					if (b2.influenceCount > 0) {
						auto&       dst = a_out.bindings[v];
						const float wA = 1.0f - lineBlendB[v];
						const float wB = lineBlendB[v];
						std::array<std::pair<std::uint32_t, float>, 4> mergedInfs{};
						std::size_t                                    mCnt = 0;
						auto addInf = [&](std::uint16_t a_c, std::uint8_t a_s, float a_w) {
							if (a_w <= 1e-5f) return;
							const std::uint32_t k = (static_cast<std::uint32_t>(a_c) << 8) | a_s;
							for (std::size_t i = 0; i < mCnt; ++i) {
								if (mergedInfs[i].first == k) {
									mergedInfs[i].second += a_w;
									return;
								}
							}
							if (mCnt < 4) {
								mergedInfs[mCnt++] = { k, a_w };
							}
						};
						for (std::uint8_t i = 0; i < dst.influenceCount; ++i) {
							addInf(dst.chainIdx[i], dst.segIdx[i], dst.weight[i] * wA);
						}
						for (std::uint8_t i = 0; i < b2.influenceCount; ++i) {
							addInf(b2.chainIdx[i], b2.segIdx[i], b2.weight[i] * wB);
						}
						float wSum = 0.0f;
						for (std::size_t i = 0; i < mCnt; ++i) {
							wSum += mergedInfs[i].second;
						}
						dst.influenceCount = static_cast<std::uint8_t>(mCnt);
						for (std::size_t i = 0; i < 4; ++i) {
							if (i < mCnt && wSum > 1e-6f) {
								dst.chainIdx[i] = static_cast<std::uint16_t>(mergedInfs[i].first >> 8);
								dst.segIdx[i] = static_cast<std::uint8_t>(mergedInfs[i].first & 0xFFu);
								dst.weight[i] = mergedInfs[i].second / wSum;
							} else {
								dst.chainIdx[i] = 0xFFFFu;
								dst.segIdx[i] = 0;
								dst.weight[i] = 0.0f;
							}
						}
					}
				}
			}

			a_out.regime = HairRegime::kLongRegion;
			a_out.maxHangDepth = maxDepth;
			a_out.summaryReason = "long region/rope rig";
			return true;
		}

		// Guide through the middle of strands that are all too thin to carry a guide of their own.
		bool MakeCenterGuide(
			const std::vector<std::uint32_t>& a_strands,
			const std::vector<Math::Vec3>&    a_verts,
			RigLine&                          a_out)
		{
			float topZ = -kInf;
			for (const std::uint32_t v : a_strands) {
				topZ = (std::max)(topZ, a_verts[v].z);
			}
			std::map<int, std::vector<std::uint32_t>> zBands;
			for (const std::uint32_t v : a_strands) {
				zBands[static_cast<int>(topZ - a_verts[v].z)].push_back(v);
			}
			std::vector<Math::Vec3> pts;
			for (const auto& [_, bvs] : zBands) {
				Math::Vec3 sum{};
				for (const std::uint32_t v : bvs) {
					sum += a_verts[v];
				}
				pts.push_back(sum * (1.0f / static_cast<float>(bvs.size())));
			}
			if (pts.size() < 2) {
				return false;
			}
			std::vector<float> arc(pts.size(), 0.0f);
			for (std::size_t i = 1; i < pts.size(); ++i) {
				arc[i] = arc[i - 1] + Distance(pts[i - 1], pts[i]);
			}
			if (arc.back() < kMinLineLength) {
				return false;
			}
			a_out.piece = -1;
			a_out.points = std::move(pts);
			a_out.arc = std::move(arc);
			a_out.synthetic = true;
			a_out.isShortHold = true;
			return true;
		}

		// --- Short / Medium Strand Regime ---
		void PlanShortStrandRegime(
			const Segmentation&               a_seg,
			const MeshGraph&                  a_graph,
			const std::vector<Math::Vec3>&    a_verts,
			const std::vector<std::uint32_t>& a_partStarts,
			const AnalyzerConfig&             a_cfg,
			AnalyzedHairAsset&                a_out)
		{
			const std::size_t n = a_verts.size();
			std::vector<RigLine> lines;
			std::unordered_map<std::uint32_t, std::vector<std::uint32_t>> linesOfCard;

			for (const auto& c : a_seg.cards) {
				const auto& p = a_seg.pieces[c.pieceId];
				if (p.kind == PieceKind::kScalpCap || p.shape == PieceShape::kFold || c.wisp || c.lines.empty() || c.length < kMinLineLength) {
					continue;
				}
				const float inside = 0.9f * (std::max)(1.0f, 0.3f * c.width);
				for (const auto& rawLine : c.lines) {
					std::vector<Math::Vec3> pts;
					pts.reserve(rawLine.size());
					for (const auto& q : rawLine) {
						pts.push_back(KeepInside(q, c.verts, a_verts, inside));
					}
					if (pts.size() < 2) {
						continue;
					}
					std::vector<float> arc(pts.size(), 0.0f);
					for (std::size_t i = 1; i < pts.size(); ++i) {
						arc[i] = arc[i - 1] + Distance(pts[i - 1], pts[i]);
					}
					if (arc.back() < kMinLineLength) {
						continue;
					}
					RigLine l;
					l.id = static_cast<std::uint32_t>(lines.size());
					l.card = c.id;
					l.piece = static_cast<std::int32_t>(c.pieceId);
					l.points = std::move(pts);
					l.arc = std::move(arc);
					l.s0 = c.s0;
					l.isShortHold = true;
					linesOfCard[c.id].push_back(l.id);
					lines.push_back(std::move(l));
				}
			}

			// Fallback synthetic centerline if many small pieces yielded 0 lines
			if (lines.empty()) {
				std::vector<std::uint32_t> moving;
				RigLine                    l;
				std::size_t                biggestSize = 0;
				for (const auto& c : a_seg.cards) {
					if (a_seg.pieces[c.pieceId].kind == PieceKind::kScalpCap) {
						continue;
					}
					if (c.verts.size() > biggestSize) {
						biggestSize = c.verts.size();
						l.card = c.id;
					}
					moving.insert(moving.end(), c.verts.begin(), c.verts.end());
				}
				if (MakeCenterGuide(moving, a_verts, l)) {
					lines.push_back(std::move(l));
				}
			}

			// Same fallback for one mesh of a larger hair: when most of its loose hair is out of reach of every
			// guide found so far it would stay stiff, so it gets the center guide it would have had by itself.
			std::unordered_map<std::uint32_t, std::uint32_t> centerGuideOf;  // card -> line
			if (a_partStarts.size() > 1 && !lines.empty()) {
				const std::size_t guideCount = lines.size();
				for (std::size_t part = 0; part < a_partStarts.size(); ++part) {
					const std::size_t beg = a_partStarts[part];
					const std::size_t end = (part + 1 < a_partStarts.size()) ? a_partStarts[part + 1] : n;

					std::vector<std::uint32_t>           moving;
					std::vector<std::uint32_t>           loose;
					std::map<std::uint32_t, std::size_t> cardSize;
					float                                maxHang = 0.0f;
					for (std::size_t v = beg; v < end; ++v) {
						const std::int32_t c = a_seg.cardOf[v];
						if (c < 0 || a_seg.pieces[a_seg.cards[static_cast<std::size_t>(c)].pieceId].kind == PieceKind::kScalpCap) {
							continue;
						}
						moving.push_back(static_cast<std::uint32_t>(v));
						++cardSize[static_cast<std::uint32_t>(c)];
						if (a_seg.hang[v] < kInf * 0.5f) {
							maxHang = (std::max)(maxHang, a_seg.hang[v]);
						}
						if (a_seg.hang[v] > a_cfg.rigidHang + 0.5f) {
							loose.push_back(static_cast<std::uint32_t>(v));
						}
					}
					if (maxHang < a_cfg.minHangLength || loose.size() < (std::max<std::size_t>)(20, (end - beg) / 100)) {
						continue;
					}

					const std::size_t step = (std::max<std::size_t>)(1, loose.size() / 500);
					std::size_t       sampled = 0;
					std::size_t       outOfReach = 0;
					for (std::size_t i = 0; i < loose.size(); i += step, ++sampled) {
						outOfReach += std::none_of(lines.begin(), lines.begin() + static_cast<std::ptrdiff_t>(guideCount), [&](const RigLine& a_l) {
							return a_l.Project(a_verts[loose[i]]).second <= kWispRadius;
						});
					}
					RigLine l;
					if (outOfReach * 2 <= sampled || !MakeCenterGuide(moving, a_verts, l)) {
						continue;
					}
					l.id = static_cast<std::uint32_t>(lines.size());
					l.card = std::ranges::max_element(cardSize, {}, [](const auto& a_c) { return a_c.second; })->first;
					for (const auto& [c, _] : cardSize) {
						centerGuideOf.emplace(c, l.id);
					}
					lines.push_back(std::move(l));
				}
			}

			if (lines.empty()) {
				a_out.regime = HairRegime::kRigidSkip;
				a_out.summaryReason = "no strand long enough for a guide chain";
				a_out.bindings.resize(n);
				return;
			}

			// Parent lines
			for (auto& l : lines) {
				if (l.synthetic) {
					continue;
				}
				const auto& c = a_seg.cards[l.card];
				const auto& p = a_seg.pieces[static_cast<std::size_t>(l.piece)];
				if (c.parentCard >= 0) {
					if (const auto pIt = linesOfCard.find(static_cast<std::uint32_t>(c.parentCard)); pIt != linesOfCard.end()) {
						float        bestD = kInf;
						std::int32_t bestId = -1;
						float        bestA = 0.0f;
						for (const std::uint32_t plid : pIt->second) {
							const auto [arc, dist] = lines[plid].Project(l.points.front());
							if (dist < bestD) {
								bestD = dist;
								bestId = static_cast<std::int32_t>(plid);
								bestA = arc;
							}
						}
						l.parentLine = bestId;
						l.parentArc = bestA;
					}
				} else if (p.kind == PieceKind::kFloating) {
					float        bestD = kInf;
					std::int32_t bestId = -1;
					float        bestA = 0.0f;
					for (const auto& o : lines) {
						if (o.piece == l.piece) {
							continue;
						}
						const auto [arc, dist] = o.Project(l.points.front());
						if (dist < bestD) {
							bestD = dist;
							bestId = static_cast<std::int32_t>(o.id);
							bestA = arc;
						}
					}
					if (bestId >= 0 && bestD <= kParentRadius) {
						l.parentLine = bestId;
						l.parentArc = bestA;
					}
				}
			}

			auto breakParentLoops = [&]() {
				for (auto& l : lines) {
					std::unordered_set<std::int32_t> seen{ static_cast<std::int32_t>(l.id) };
					for (std::int32_t q = l.parentLine; q >= 0; q = lines[static_cast<std::size_t>(q)].parentLine) {
						if (!seen.insert(q).second) {
							l.parentLine = -1;
							break;
						}
					}
				}
			};
			breakParentLoops();

			// Bundle parallel lines
			{
				std::vector<int>              uf(lines.size());
				std::iota(uf.begin(), uf.end(), 0);
				std::unordered_map<int, std::vector<std::size_t>> members;
				for (std::size_t i = 0; i < lines.size(); ++i) {
					members[static_cast<int>(i)] = { i };
				}
				auto findUF = [&](int x) {
					while (uf[x] != x) {
						uf[x] = uf[uf[x]];
						x = uf[x];
					}
					return x;
				};

				struct PairSep
				{
					std::size_t a;
					std::size_t b;
					float       sep;
				};
				std::vector<PairSep> pairs;
				const float          cosLim = std::cos(kBundleAngleDeg * kPi / 180.0f);

				for (std::size_t a = 0; a < lines.size(); ++a) {
					for (std::size_t b = a + 1; b < lines.size(); ++b) {
						const auto& la = lines[a];
						const auto& lb = lines[b];
						if (Distance(la.points.front(), lb.points.front()) > kBundleRootDist) {
							continue;
						}
						const float half = (std::min)(la.Length(), lb.Length()) * 0.5f;
						float       sep = 0.0f;
						int         k = 0;
						for (float t = 0.0f; t <= half; t += 1.0f, ++k) {
							sep += Distance(la.At(t), lb.At(t));
						}
						sep /= static_cast<float>((std::max)(1, k));
						if (sep > kBundleSepDist) {
							continue;
						}
						const Math::Vec3 da = (la.At(la.Length() * 0.5f) - la.points.front()).Normalized();
						const Math::Vec3 db = (lb.At(lb.Length() * 0.5f) - lb.points.front()).Normalized();
						if (da.Dot(db) >= cosLim) {
							pairs.push_back({ a, b, sep });
						}
					}
				}
				std::sort(pairs.begin(), pairs.end(), [](const PairSep& a_x, const PairSep& a_y) {
					return a_x.sep < a_y.sep;
				});

				for (const auto& [a, b, _] : pairs) {
					const int ra = findUF(static_cast<int>(a));
					const int rb = findUF(static_cast<int>(b));
					if (ra == rb) {
						continue;
					}
					// Each bundle is within the limit by itself, so only the distances between the two can exceed it.
					auto&       into = members[ra];
					const auto& from = members[rb];
					const bool  fits = std::ranges::all_of(into, [&](std::size_t a_x) {
                        return std::ranges::all_of(from, [&](std::size_t a_y) {
                            return Distance(lines[a_x].points.front(), lines[a_y].points.front()) <= kBundleMaxWidth;
                        });
                    });
					if (fits) {
						uf[rb] = ra;
						into.insert(into.end(), from.begin(), from.end());
						members.erase(rb);
					}
				}

				std::vector<int> roots;
				for (const auto& [r, _] : members) {
					roots.push_back(r);
				}
				std::sort(roots.begin(), roots.end());
				for (std::size_t bi = 0; bi < roots.size(); ++bi) {
					for (const std::size_t li : members[roots[bi]]) {
						lines[li].bundle = static_cast<std::int32_t>(bi);
					}
				}
			}

			// Merge radially-stacked / overlapping layered cards into their covering outer chain BEFORE budget
			// merging so hidden inner layers ride in lockstep with the outer visible hair and never poke through
			// while walking. Side-by-side strands (>= 2.3u apart) remain distinct bundled chains.
			{
				auto isRootedLine = [&](const RigLine& a_l) noexcept -> bool {
					return a_l.piece >= 0 &&
					       static_cast<std::size_t>(a_l.piece) < a_seg.pieces.size() &&
					       a_seg.pieces[static_cast<std::size_t>(a_l.piece)].kind == PieceKind::kRooted;
				};
				auto outerRadiusOf = [&](const RigLine& a_l) noexcept -> float {
					const Math::Vec3 m = a_l.At(a_l.Length() * 0.5f);
					return std::hypot(m.x, m.y - 2.0f);
				};
				auto preferKeep = [&](std::size_t a_k, std::size_t a_d) noexcept -> bool {
					const auto& lk = lines[a_k];
					const auto& ld = lines[a_d];
					const bool  rk = isRootedLine(lk);
					const bool  rd = isRootedLine(ld);
					const float zk = lk.points.front().z;
					const float zd = ld.points.front().z;
					const float lenK = lk.Length();
					const float lenD = ld.Length();
					if (rk != rd) {
						if (rk && zk >= zd - 1.5f && lenK >= lenD * 0.70f) {
							return true;
						}
						if (rd && zd >= zk - 1.5f && lenD >= lenK * 0.70f) {
							return false;
						}
					}
					if (zk > zd + 2.0f && lenK >= lenD * 0.80f) {
						return true;
					}
					if (zd > zk + 2.0f && lenD >= lenK * 0.80f) {
						return false;
					}
					if (std::abs(lenK - lenD) <= 2.5f) {
						const float ok = outerRadiusOf(lk);
						const float od = outerRadiusOf(ld);
						if (std::abs(ok - od) > 0.15f) {
							return ok > od;
						}
					}
					if (std::abs(lenK - lenD) > 1e-3f) {
						return lenK > lenD;
					}
					return a_k < a_d;
				};

				struct OverlapPair
				{
					std::size_t drop;
					std::size_t keep;
					float       meanDist;
				};
				std::vector<OverlapPair> ovPairs;
				for (std::size_t d = 0; d < lines.size(); ++d) {
					const auto& ld = lines[d];
					const float lenD = ld.Length();
					if (lenD < 1e-3f) {
						continue;
					}
					const Math::Vec3 dirD = (ld.points.back() - ld.points.front()).Normalized();
					for (std::size_t k = 0; k < lines.size(); ++k) {
						if (d == k || !preferKeep(k, d)) {
							continue;
						}
						const auto& lk = lines[k];
						const auto [arcStart, rootDist] = lk.Project(ld.points.front());
						const bool  isNestedLower = (!isRootedLine(ld)) || (ld.points.front().z < lk.points.front().z - 2.0f);
						const float maxRoot = isNestedLower ? 3.2f : 2.6f;
						if (rootDist > maxRoot) {
							continue;
						}
						float sumDist = 0.0f;
						float peakDist = 0.0f;
						int   cnt = 0;
						float arcEnd = arcStart;
						for (float t = 0.0f; t <= lenD; t += 2.0f, ++cnt) {
							const auto [ak, dist] = lk.Project(ld.At(t));
							sumDist += dist;
							peakDist = (std::max)(peakDist, dist);
							arcEnd = ak;
						}
						{
							const auto [ak, dist] = lk.Project(ld.points.back());
							sumDist += dist;
							peakDist = (std::max)(peakDist, dist);
							arcEnd = ak;
							++cnt;
						}
						const float meanDist = sumDist / static_cast<float>((std::max)(1, cnt));
						const float maxMean = isNestedLower ? 2.8f : 2.3f;
						const float maxPeak = isNestedLower ? 4.2f : 3.4f;
						if (meanDist > maxMean || peakDist > maxPeak) {
							continue;
						}
						const Math::Vec3 spanK = (std::abs(arcEnd - arcStart) > 1.0f)
						                             ? (lk.At(arcEnd) - lk.At(arcStart))
						                             : (lk.points.back() - lk.points.front());
						const Math::Vec3 dirK = spanK.Normalized();
						float            alignDot = dirD.Dot(dirK);
						// Also check upper-trunk alignment (first 60% of the card) so layered curled cards whose
						// tips hook sideways/upward still merge into the outer covering lock above them.
						if (alignDot < 0.72f && lenD > 4.0f) {
							const Math::Vec3 trunkPt = ld.At(lenD * 0.60f);
							const Math::Vec3 trunkD = (trunkPt - ld.points.front()).Normalized();
							const float      arcMid = lk.Project(trunkPt).first;
							const Math::Vec3 trunkK = (std::abs(arcMid - arcStart) > 1.0f)
							                              ? (lk.At(arcMid) - lk.At(arcStart)).Normalized()
							                              : dirK;
							alignDot = (std::max)(alignDot, trunkD.Dot(trunkK));
						}
						if (alignDot < 0.68f) {
							continue;
						}
						ovPairs.push_back({ d, k, meanDist });
					}
				}
				std::sort(ovPairs.begin(), ovPairs.end(), [](const OverlapPair& a_x, const OverlapPair& a_y) {
					return (a_x.meanDist != a_y.meanDist) ? (a_x.meanDist < a_y.meanDist) : (a_x.drop < a_y.drop);
				});
				for (const auto& op : ovPairs) {
					if (!lines[op.drop].Live() || !lines[op.keep].Live()) {
						continue;
					}
					lines[op.drop].mergedInto = static_cast<std::int32_t>(op.keep);
				}
			}

			// Enforce chain & node budget via MergeNearest
			auto countLiveChains = [&]() -> std::uint32_t {
				std::uint32_t cnt = 0;
				for (const auto& l : lines) {
					if (l.Live()) {
						++cnt;
					}
				}
				return cnt;
			};
			auto estimateNodes = [&](std::uint32_t a_maxNodes) -> std::uint32_t {
				std::uint32_t tot = 0;
				for (const auto& l : lines) {
					if (!l.Live()) {
						continue;
					}
					tot += std::clamp(
						static_cast<std::uint32_t>(std::ceil(l.Length() / a_cfg.nodeSpacing)) + 1u,
						a_cfg.minChainNodes,
						a_maxNodes);
				}
				return tot;
			};

			std::uint32_t maxNodesPerChain = a_cfg.maxChainNodes;
			while (estimateNodes(maxNodesPerChain) > a_cfg.maxTotalNodes && maxNodesPerChain > a_cfg.minChainNodes) {
				--maxNodesPerChain;
			}

			if (countLiveChains() > a_cfg.maxTotalChains || estimateNodes(maxNodesPerChain) > a_cfg.maxTotalNodes) {
				struct MergePair
				{
					std::size_t drop;
					std::size_t keep;
					float       d;
				};
				std::vector<MergePair> mpairs;
				for (std::size_t d = 0; d < lines.size(); ++d) {
					for (std::size_t k = 0; k < lines.size(); ++k) {
						if (d == k || lines[k].Length() < lines[d].Length() ||
						    (lines[k].Length() == lines[d].Length() && k > d)) {
							continue;
						}
						float sum = 0.0f;
						int   cnt = 0;
						for (float t = 0.0f; t <= lines[d].Length(); t += 2.0f, ++cnt) {
							sum += lines[k].Project(lines[d].At(t)).second;
						}
						const float pen = (lines[d].piece == lines[k].piece) ? 0.0f : 3.0f;
						mpairs.push_back({ d, k, sum / static_cast<float>((std::max)(1, cnt)) + pen });
					}
				}
				std::sort(mpairs.begin(), mpairs.end(), [](const MergePair& a_x, const MergePair& a_y) {
					return (a_x.d != a_y.d) ? (a_x.d < a_y.d) : (a_x.drop < a_y.drop);
				});
				for (const auto& mp : mpairs) {
					if (countLiveChains() <= a_cfg.maxTotalChains && estimateNodes(maxNodesPerChain) <= a_cfg.maxTotalNodes) {
						break;
					}
					if (!lines[mp.drop].Live() || !lines[mp.keep].Live()) {
						continue;
					}
					lines[mp.drop].mergedInto = static_cast<std::int32_t>(mp.keep);
				}
			}

			// Reattach parentLine through merged targets
			for (auto& l : lines) {
				if (l.parentLine < 0) {
					continue;
				}
				const auto& p = LiveLine(lines, static_cast<std::uint32_t>(l.parentLine));
				const auto [arc, dist] = p.Project(l.points.front());
				if (p.id == l.id || !p.Live() || dist > 2.0f * kParentRadius) {
					l.parentLine = -1;
				} else {
					l.parentLine = static_cast<std::int32_t>(p.id);
					l.parentArc = arc;
				}
			}
			breakParentLoops();

			// Piece-level fallback for wisps and line-less pieces (including folds)
			std::unordered_map<std::uint32_t, std::int32_t> pieceFollow;
			for (const auto& p : a_seg.pieces) {
				if (p.kind == PieceKind::kScalpCap) {
					continue;
				}
				bool hasOwnLive = false;
				for (const auto& l : lines) {
					if (l.piece == static_cast<std::int32_t>(p.id) && l.Live()) {
						hasOwnLive = true;
						break;
					}
				}
				if (hasOwnLive) {
					continue;
				}
				float        bestD = kInf;
				std::int32_t bestL = -1;
				for (const auto& l : lines) {
					if (!l.Live()) {
						continue;
					}
					float d = l.Project(p.endA.pos).second;
					if (p.shape == PieceShape::kFold) {
						d = 0.5f * (d + l.Project(p.endB.pos).second);
					}
					if (d < bestD) {
						bestD = d;
						bestL = static_cast<std::int32_t>(l.id);
					}
				}
				if (bestL >= 0 && bestD <= kWispRadius) {
					pieceFollow[p.id] = bestL;
				}
			}

			std::unordered_map<std::uint32_t, std::int32_t> wispFollows;
			for (const auto& c : a_seg.cards) {
				const auto& p = a_seg.pieces[c.pieceId];
				if (!c.wisp || p.kind == PieceKind::kScalpCap || p.shape == PieceShape::kFold || c.lines.empty()) {
					continue;
				}
				const Math::Vec3& root = c.lines.front().front();
				std::int32_t      bestL = -1;
				float             bestD = kInf;

				auto tryCand = [&](const RigLine& l) {
					const auto& live = LiveLine(lines, l.id);
					if (!live.Live()) {
						return;
					}
					const float d = live.Project(root).second;
					if (d < bestD) {
						bestD = d;
						bestL = static_cast<std::int32_t>(live.id);
					}
				};

				if (const auto it = centerGuideOf.find(c.id); it != centerGuideOf.end()) {
					tryCand(lines[it->second]);
					if (bestD > kWispRadius) {
						bestL = -1;
						bestD = kInf;
					}
				}
				if (bestL < 0 && c.parentCard >= 0) {
					if (const auto it = linesOfCard.find(static_cast<std::uint32_t>(c.parentCard)); it != linesOfCard.end()) {
						for (const std::uint32_t lid : it->second) {
							tryCand(lines[lid]);
						}
					}
				}
				if (bestL < 0) {
					for (const auto& l : lines) {
						if (l.piece == static_cast<std::int32_t>(c.pieceId)) {
							tryCand(l);
						}
					}
				}
				if (bestL < 0) {
					if (const auto pfIt = pieceFollow.find(c.pieceId); pfIt != pieceFollow.end()) {
						bestL = pfIt->second;
						bestD = 0.0f;
					}
				}
				if (bestL < 0) {
					for (const auto& l : lines) {
						tryCand(l);
					}
					if (bestD > kWispRadius) {
						bestL = -1;
					}
				}
				if (bestL >= 0) {
					wispFollows[c.id] = bestL;
				}
			}

			// Build final GuideChains from live RigLines
			std::unordered_map<std::uint32_t, std::uint16_t> lineToChain;
			for (auto& l : lines) {
				if (!l.Live()) {
					continue;
				}
				const std::uint16_t cid = static_cast<std::uint16_t>(a_out.chains.size());
				lineToChain[l.id] = cid;
				GuideChain gc;
				ResampleToGuideChain(
					l,
					a_cfg,
					false,
					true,
					a_cfg.minChainNodes,
					maxNodesPerChain,
					cid,
					"Strand_" + std::to_string(cid),
					gc);
				a_out.chains.push_back(std::move(gc));
			}

			for (const auto& l : lines) {
				if (!l.Live() || l.parentLine < 0) {
					continue;
				}
				const auto cIt = lineToChain.find(l.id);
				const auto pIt = lineToChain.find(static_cast<std::uint32_t>(l.parentLine));
				if (cIt != lineToChain.end() && pIt != lineToChain.end()) {
					auto&       gc = a_out.chains[cIt->second];
					const auto& pc = a_out.chains[pIt->second];
					gc.parentChain = static_cast<std::int32_t>(pIt->second);
					const float seg = (pc.segmentLengths.empty()) ? 1.0f : pc.segmentLengths.front();
					gc.parentNodeIndex = static_cast<std::uint16_t>(std::clamp(
						static_cast<int>(std::lround(l.parentArc / (std::max)(1e-4f, seg))),
						0,
						static_cast<int>(pc.restNodes.size()) - 1));
				}
			}

			// Bundle links between adjacent live lines in each bundle + cross-height spatial proximity links
			// between nearby parallel ShortStrand chains on the same side of the head (prevents overlapping
			// layered locks from swinging out of phase during walking).
			std::unordered_set<std::uint64_t> linkedPairs;
			auto addBundleLink = [&](std::uint16_t a_cA, std::uint16_t a_nA, std::uint16_t a_cB, std::uint16_t a_nB, float a_d) {
				if (a_cA == a_cB || a_nA == 0 || a_nB == 0 || a_d < 0.25f) {
					return;
				}
				std::uint16_t c0 = a_cA, n0 = a_nA, c1 = a_cB, n1 = a_nB;
				if (c0 > c1) {
					std::swap(c0, c1);
					std::swap(n0, n1);
				}
				const std::uint64_t key = (static_cast<std::uint64_t>(c0) << 40) |
				                          (static_cast<std::uint64_t>(n0) << 28) |
				                          (static_cast<std::uint64_t>(c1) << 12) |
				                          static_cast<std::uint64_t>(n1);
				if (!linkedPairs.insert(key).second) {
					return;
				}
				BundleLink bl;
				bl.chainA = c0;
				bl.nodeA = n0;
				bl.chainB = c1;
				bl.nodeB = n1;
				bl.restDist = a_d;
				a_out.bundleLinks.push_back(bl);
			};

			std::unordered_map<std::int32_t, std::vector<std::uint16_t>> bundleChains;
			for (const auto& l : lines) {
				if (l.Live() && l.bundle >= 0 && l.parentLine < 0) {
					bundleChains[l.bundle].push_back(lineToChain[l.id]);
				}
			}
			for (auto& [_, cids] : bundleChains) {
				if (cids.size() < 2) {
					continue;
				}
				std::sort(cids.begin(), cids.end(), [&](std::uint16_t a_a, std::uint16_t a_b) {
					const auto& pa = a_out.chains[a_a].restNodes.front();
					const auto& pb = a_out.chains[a_b].restNodes.front();
					return std::atan2(pa.x, -pa.y) < std::atan2(pb.x, -pb.y);
				});
				for (std::size_t i = 0; i + 1 < cids.size(); ++i) {
					const auto& ca = a_out.chains[cids[i]];
					const auto& cb = a_out.chains[cids[i + 1]];
					const std::size_t minN = (std::min)(ca.restNodes.size(), cb.restNodes.size());
					for (std::size_t j = 1; j < minN; ++j) {
						const float d = Distance(ca.restNodes[j], cb.restNodes[j]);
						if (d < 0.25f || d > 8.0f) {
							continue;
						}
						addBundleLink(ca.id, static_cast<std::uint16_t>(j), cb.id, static_cast<std::uint16_t>(j), d);
					}
				}
			}

			// Cross-height & child-to-neighbor proximity links (same coronal side, parallel direction)
			const std::size_t numChains = a_out.chains.size();
			std::vector<Math::Vec3> chainDir(numChains);
			std::vector<Math::Vec3> chainMid(numChains);
			for (std::size_t c = 0; c < numChains; ++c) {
				const auto& rn = a_out.chains[c].restNodes;
				if (rn.size() >= 2) {
					chainDir[c] = (rn.back() - rn.front()).Normalized();
					chainMid[c] = rn[rn.size() / 2];
				}
			}
			for (std::size_t a = 0; a < numChains; ++a) {
				const auto& ca = a_out.chains[a];
				if (ca.restNodes.size() < 2) {
					continue;
				}
				const bool aFront = (chainMid[a].y > kFrontY);
				for (std::size_t b = a + 1; b < numChains; ++b) {
					const auto& cb = a_out.chains[b];
					if (cb.restNodes.size() < 2) {
						continue;
					}
					const bool bFront = (chainMid[b].y > kFrontY);
					if (aFront != bFront) {
						continue;
					}
					if (aFront && (chainMid[a].x * chainMid[b].x < -1.0f)) {
						continue;  // never link left & right front bangs across the face
					}
					if (chainDir[a].Dot(chainDir[b]) < 0.70f) {
						continue;
					}
					struct Match { std::uint16_t na; std::uint16_t nb; float d; };
					std::vector<Match> matches;
					for (std::size_t j = 1; j < ca.restNodes.size(); ++j) {
						float         bestD = 4.5f;
						std::uint16_t bestK = 0;
						for (std::size_t k = 1; k < cb.restNodes.size(); ++k) {
							if (std::abs(ca.restNodes[j].z - cb.restNodes[k].z) > 3.5f) {
								continue;
							}
							const float d = Distance(ca.restNodes[j], cb.restNodes[k]);
							if (d >= 0.25f && d < bestD) {
								bestD = d;
								bestK = static_cast<std::uint16_t>(k);
							}
						}
						if (bestK > 0) {
							matches.push_back({ static_cast<std::uint16_t>(j), bestK, bestD });
						}
					}
					if (matches.size() >= 2) {
						for (const auto& m : matches) {
							addBundleLink(ca.id, m.na, cb.id, m.nb, m.d);
						}
					}
				}
			}

			// Compute OffHeadShare (when head ellipsoid is available)
			std::vector<float> offHeadShare(n, 1.0f);
			if (a_graph.hasHeadDist) {
				struct ReachVertex
				{
					Math::Vec3    pos;
					std::uint32_t id;
				};
				struct ReachCell
				{
					std::vector<ReachVertex>   open;    // vertices whose distance may still shrink
					std::vector<std::uint32_t> around;  // this cell and its neighbors, looked up once
				};
				std::vector<ReachCell>                           cells;
				std::unordered_map<std::uint64_t, std::uint32_t> cellAt;
				std::vector<std::uint32_t>                       cellOf(n, 0);
				auto cellKey = [](const Math::Vec3& a_p, int a_dx = 0, int a_dy = 0, int a_dz = 0) {
					return PackCellKey(
						static_cast<std::int32_t>(std::floor(a_p.x / kStrandReachDist)) + a_dx,
						static_cast<std::int32_t>(std::floor(a_p.y / kStrandReachDist)) + a_dy,
						static_cast<std::int32_t>(std::floor(a_p.z / kStrandReachDist)) + a_dz);
				};

				std::vector<float> dist(n, kInf);
				using Pair = std::pair<float, std::uint32_t>;
				std::priority_queue<Pair, std::vector<Pair>, std::greater<Pair>> pq;
				for (const std::uint32_t r : a_graph.uniqueReps) {
					const auto [it, fresh] = cellAt.try_emplace(cellKey(a_verts[r]), static_cast<std::uint32_t>(cells.size()));
					if (fresh) {
						cells.emplace_back();
					}
					cellOf[r] = it->second;
					if (a_graph.headDist[r] < kLiftOffDist && a_verts[r].z >= kSkullBottomZ) {
						dist[r] = 0.0f;
						pq.emplace(0.0f, r);
					} else {
						cells[it->second].open.push_back({ a_verts[r], r });
					}
				}
				while (!pq.empty()) {
					const auto [d, u] = pq.top();
					if (d >= kLiftBlendDist) {
						break;  // the share is 1 from here on, however far the rest is
					}
					pq.pop();
					if (d > dist[u]) {
						continue;
					}
					auto relax = [&](std::uint32_t a_b, float a_stepSq) {
						const float nd = d + std::sqrt(a_stepSq);
						if (nd < dist[a_b]) {
							dist[a_b] = nd;
							pq.emplace(nd, a_b);
						}
					};
					const std::uint32_t beg = a_graph.adjOffsets[u];
					const std::uint32_t end = a_graph.adjOffsets[u + 1];
					for (std::uint32_t k = beg; k < end; ++k) {
						const std::uint32_t b = a_graph.adjNeighbors[k];
						relax(b, DistanceSq(a_verts[u], a_verts[b]));
					}
					auto& around = cells[cellOf[u]].around;
					if (around.empty()) {
						for (int dx = -1; dx <= 1; ++dx) {
							for (int dy = -1; dy <= 1; ++dy) {
								for (int dz = -1; dz <= 1; ++dz) {
									if (const auto it = cellAt.find(cellKey(a_verts[u], dx, dy, dz)); it != cellAt.end()) {
										around.push_back(it->second);
									}
								}
							}
						}
					}
					for (const std::uint32_t c : around) {
						auto& open = cells[c].open;
						for (std::size_t k = 0; k < open.size();) {
							if (open[k].id == u) {
								// Its distance is final now. Dropping it keeps dense hair fast.
								open[k] = open.back();
								open.pop_back();
								continue;
							}
							const float stepSq = DistanceSq(a_verts[u], open[k].pos);
							if (stepSq <= kStrandReachDist * kStrandReachDist) {
								relax(open[k].id, stepSq);
							}
							++k;
						}
					}
				}
				for (std::size_t v = 0; v < n; ++v) {
					const float dv = dist[a_graph.rep[v]];
					offHeadShare[v] = (dv >= kInf * 0.5f) ? 1.0f : SmoothStep(0.0f, kLiftBlendDist, dv);
				}
			}

			// Cumulative parent arc offset for child chains so floating/layered child roots do not get
			// artificially nailed pin=1.0 to the static skull partway down a moving hair mass.
			std::vector<float> lineParentArcSum(lines.size(), 0.0f);
			for (std::size_t li = 0; li < lines.size(); ++li) {
				float        acc = 0.0f;
				std::int32_t node = static_cast<std::int32_t>(li);
				for (int guard = 0; guard < 16 && lines[static_cast<std::size_t>(node)].parentLine >= 0; ++guard) {
					acc += lines[static_cast<std::size_t>(node)].parentArc;
					node = lines[static_cast<std::size_t>(node)].parentLine;
				}
				lineParentArcSum[li] = acc;
			}

			// Compute per-vertex bindings
			float maxChainLen = 0.0f;
			for (const auto& gc : a_out.chains) {
				maxChainLen = (std::max)(maxChainLen, gc.length);
			}
			const float baseCap = std::clamp((maxChainLen - 10.0f) / 25.0f, 0.35f, 1.0f);

			a_out.bindings.resize(n);
			std::vector<float> crownPinOf(n, 0.0f);
			std::vector<float> tipReleaseOf(n, 0.0f);
			for (std::size_t v = 0; v < n; ++v) {
				if (a_graph.hasHeadDist) {
					a_out.bindings[v].skullStandOff = a_graph.headDist[v];
				}
				const std::int32_t ci = a_seg.cardOf[v];
				if (ci < 0) {
					a_out.bindings[v].pinWeight = 1.0f;
					continue;
				}
				const auto& c = a_seg.cards[static_cast<std::size_t>(ci)];
				const auto& p = a_seg.pieces[c.pieceId];
				if (p.kind == PieceKind::kScalpCap) {
					a_out.bindings[v].pinWeight = 1.0f;
					continue;
				}

				std::uint32_t chosenLine = 0;
				float         localArc = 0.0f;
				bool          foundLine = false;
				bool          rigidRoot = false;

				if (const auto lcIt = linesOfCard.find(c.id); lcIt != linesOfCard.end() && !lcIt->second.empty()) {
					float bestD = kInf;
					for (const std::uint32_t lid : lcIt->second) {
						const float d = lines[lid].Project(a_verts[v]).second;
						if (d < bestD) {
							bestD = d;
							chosenLine = lid;
						}
					}
					const auto& srcLine = lines[chosenLine];
					const auto& live = LiveLine(lines, chosenLine);
					if (live.piece == static_cast<std::int32_t>(c.pieceId)) {
						localArc = (std::max)(0.0f, a_seg.s[v] - live.s0);
					} else {
						const float arcStart = live.Project(srcLine.points.front()).first;
						const float arcEnd = live.Project(srcLine.points.back()).first;
						const float span = arcEnd - arcStart;
						const float scale = (span > 1.0f && srcLine.Length() > 1e-3f)
						                        ? std::clamp(span / srcLine.Length(), 0.50f, 1.50f)
						                        : 1.0f;
						localArc = arcStart + (std::max)(0.0f, a_seg.s[v] - srcLine.s0) * scale;
					}
					rigidRoot = (p.kind == PieceKind::kRooted && c.parentCard < 0 && live.piece == static_cast<std::int32_t>(c.pieceId)) ||
					            (p.shape == PieceShape::kFold);
					foundLine = true;
				} else if (const auto wfIt = wispFollows.find(c.id); wfIt != wispFollows.end() && wfIt->second >= 0) {
					chosenLine = static_cast<std::uint32_t>(wfIt->second);
					const auto& live = LiveLine(lines, chosenLine);
					const float attach = live.Project(c.lines.front().front()).first;
					const float endArc = live.Project(c.lines.front().back()).first;
					const float span = endArc - attach;
					const float scale = (span > 1.0f && c.length > 1e-3f)
					                        ? std::clamp(span / c.length, 0.50f, 1.50f)
					                        : 1.0f;
					localArc = attach + (std::max)(0.0f, a_seg.s[v] - c.s0) * scale;
					foundLine = true;
				} else if (const auto pfIt = pieceFollow.find(c.pieceId); pfIt != pieceFollow.end() && pfIt->second >= 0) {
					chosenLine = static_cast<std::uint32_t>(pfIt->second);
					const auto& live = LiveLine(lines, chosenLine);
					localArc = live.Project(a_verts[v]).first;
					rigidRoot = (p.shape == PieceShape::kFold);
					foundLine = true;
				}

				if (!foundLine) {
					a_out.bindings[v].pinWeight = 1.0f;
					continue;
				}

				const auto& live = LiveLine(lines, chosenLine);
				const float effRootArc = localArc + lineParentArcSum[live.id];
				float       rootRamp = 0.0f;
				if (p.shape == PieceShape::kFold) {
					const float endDist = (std::min)(Distance(a_verts[v], p.endA.pos), Distance(a_verts[v], p.endB.pos));
					rootRamp = SmoothStep(a_cfg.rigidHang, a_cfg.rigidHang + kFoldBlendDist, endDist);
				} else {
					rootRamp = rigidRoot
					               ? SmoothStep(a_cfg.rigidHang, a_cfg.rigidHang + a_cfg.blendHang, effRootArc)
					               : SmoothStep(0.0f, a_cfg.blendHang, effRootArc);
				}
				const float capV = a_graph.hasHeadDist
				                       ? offHeadShare[v]
				                       : (baseCap + (1.0f - baseCap) * SmoothStep(0.6f, 1.0f, std::clamp(localArc / (std::max)(1e-4f, live.Length()), 0.0f, 1.0f)));
				const float mobility = std::clamp(rootRamp * capV, 0.0f, 1.0f);

				// Anchor scalp/crown-covering hair above ear/nape level so adjacent cards cannot part
				// open on the back of the skull at walk start and expose a bald scalp.
				// Uses 6.0..9.0u skull clearance because volumetric crown hair sits 2..5.5u outside
				// the trimmed 0.92x head ellipsoid while protruding twin-tails/ribbons sit farther out.
				float       crownPin = 0.0f;
				const float crownZ = a_cfg.rootHeight - a_cfg.rigidHang;           // +2.5
				const float crownLowZ = crownZ - (a_cfg.blendHang + 0.5f);         // -0.5
				if (a_verts[v].z > crownLowZ) {
					const float zRamp = SmoothStep(crownLowZ, crownZ, a_verts[v].z);
					if (a_graph.hasHeadDist) {
						const float skullNear = 1.0f - SmoothStep(6.0f, 9.0f, a_graph.headDist[v]);
						crownPin = zRamp * skullNear;
					} else {
						crownPin = zRamp;
					}
				}
				// The ends of short layers stand off the head on top of the hair that covers the scalp, so they can
				// move without baring it.
				if (a_graph.hasHeadDist && crownPin > 0.0f && c.length > 1e-3f) {
					const float along = (a_seg.s[v] - c.s0) / c.length;
					tipReleaseOf[v] = SmoothStep(0.45f, 0.95f, along) * SmoothStep(1.0f, 2.5f, a_graph.headDist[v]) * SmoothStep(3.0f, 5.0f, c.length);
					crownPin *= 1.0f - kTipRelease * tipReleaseOf[v];
				}
				crownPinOf[v] = crownPin;
				const float finalPin = (std::max)(1.0f - mobility, crownPin);
				BindVertexToLine(lines, a_out.chains, lineToChain, chosenLine, localArc, finalPin, a_out.bindings[v]);
			}

			// O(N) spatial cross-card coherence pass over a 2.0u trilinear voxel grid (partitioned by coronal side):
			// when disconnected layered cards overlap within 2.0u, smoothly blend their (chain, seg) weights and
			// pinWeight toward the local outer-weighted consensus field so inner/floating card edges cannot shear
			// or poke through covering outer cards during walking or Spine2 lean. Isolated strands stay untouched.
			{
				struct VoxelAccum
				{
					std::array<std::uint32_t, 8> keys{};
					std::array<float, 8>         vals{};
					std::uint8_t                 count{ 0 };
					float                        pinSum{ 0.0f };
					float                        wSum{ 0.0f };
					std::uint32_t                firstPiece{ 0xFFFFFFFFu };
					bool                         multiPiece{ false };

					void AddKey(std::uint32_t a_key, float a_w) noexcept
					{
						if (a_w <= 1e-6f) {
							return;
						}
						for (std::uint8_t i = 0; i < count; ++i) {
							if (keys[i] == a_key) {
								vals[i] += a_w;
								return;
							}
						}
						if (count < 8) {
							keys[count] = a_key;
							vals[count] = a_w;
							++count;
							return;
						}
						std::uint8_t minI = 0;
						for (std::uint8_t i = 1; i < 8; ++i) {
							if (vals[i] < vals[minI]) {
								minI = i;
							}
						}
						if (a_w > vals[minI]) {
							keys[minI] = a_key;
							vals[minI] = a_w;
						}
					}
				};

				constexpr float kCohCell = 2.0f;
				auto sideBucketOf = [](const Math::Vec3& a_p) noexcept -> std::int32_t {
					if (a_p.y > kFrontY) {
						return (a_p.x > 0.0f) ? 1 : 2;
					}
					return 0;
				};
				auto voxKey = [](std::int32_t a_bucket, std::int32_t a_x, std::int32_t a_y, std::int32_t a_z) noexcept -> std::uint64_t {
					return PackCellKey(a_x + a_bucket * 4096, a_y, a_z);
				};

				std::unordered_map<std::uint64_t, VoxelAccum> voxels;
				voxels.reserve(a_graph.uniqueReps.size() / 4 + 64);

				for (const std::uint32_t r : a_graph.uniqueReps) {
					const auto& b = a_out.bindings[r];
					if (b.influenceCount == 0) {
						continue;
					}
					const std::uint32_t pid = a_seg.pieceOf[r];
					const auto&         p = a_seg.pieces[pid];
					if (p.kind == PieceKind::kScalpCap || p.shape == PieceShape::kFold) {
						continue;
					}
					const auto&        pos = a_verts[r];
					const std::int32_t bucket = sideBucketOf(pos);
					const auto         cx = static_cast<std::int32_t>(std::floor(pos.x / kCohCell));
					const auto         cy = static_cast<std::int32_t>(std::floor(pos.y / kCohCell));
					const auto         cz = static_cast<std::int32_t>(std::floor(pos.z / kCohCell));
					auto&              cell = voxels[voxKey(bucket, cx, cy, cz)];
					if (cell.firstPiece == 0xFFFFFFFFu) {
						cell.firstPiece = pid;
					} else if (cell.firstPiece != pid) {
						cell.multiPiece = true;
					}
					const float outerBoost = a_graph.hasHeadDist
					                             ? (1.0f + 0.45f * std::clamp(a_graph.headDist[r] / 4.0f, 0.0f, 1.0f))
					                             : 1.0f;
					const float pw = ((p.kind == PieceKind::kRooted) ? 1.5f : 0.6f) * outerBoost;
					cell.pinSum += b.pinWeight * pw;
					cell.wSum += pw;
					for (std::uint8_t k = 0; k < b.influenceCount; ++k) {
						const std::uint32_t ik = (static_cast<std::uint32_t>(b.chainIdx[k]) << 8) | b.segIdx[k];
						cell.AddKey(ik, b.weight[k] * pw);
					}
				}

				std::vector<VertexBinding> blended = a_out.bindings;
				for (const std::uint32_t r : a_graph.uniqueReps) {
					const auto& b = a_out.bindings[r];
					if (b.influenceCount == 0) {
						continue;
					}
					const std::uint32_t pid = a_seg.pieceOf[r];
					const auto&         p = a_seg.pieces[pid];
					if (p.kind == PieceKind::kScalpCap || p.shape == PieceShape::kFold) {
						continue;
					}
					const auto&        pos = a_verts[r];
					const std::int32_t bucket = sideBucketOf(pos);
					// Trilinear interpolation over the 2x2x2 voxel centers around pos
					const float gx = pos.x / kCohCell - 0.5f;
					const float gy = pos.y / kCohCell - 0.5f;
					const float gz = pos.z / kCohCell - 0.5f;
					const auto  ix = static_cast<std::int32_t>(std::floor(gx));
					const auto  iy = static_cast<std::int32_t>(std::floor(gy));
					const auto  iz = static_cast<std::int32_t>(std::floor(gz));
					const float fx = gx - static_cast<float>(ix);
					const float fy = gy - static_cast<float>(iy);
					const float fz = gz - static_cast<float>(iz);

					bool       hasOtherPiece = false;
					float      triW = 0.0f;
					float      triPin = 0.0f;
					VoxelAccum fieldAcc{};

					for (int dx = 0; dx <= 1; ++dx) {
						const float wx = dx ? fx : (1.0f - fx);
						for (int dy = 0; dy <= 1; ++dy) {
							const float wy = dy ? fy : (1.0f - fy);
							for (int dz = 0; dz <= 1; ++dz) {
								const float wz = dz ? fz : (1.0f - fz);
								const float cw = wx * wy * wz;
								if (cw <= 1e-5f) {
									continue;
								}
								const auto it = voxels.find(voxKey(bucket, ix + dx, iy + dy, iz + dz));
								if (it == voxels.end() || it->second.wSum <= 1e-5f) {
									continue;
								}
								const auto& c = it->second;
								if (c.multiPiece || c.firstPiece != pid) {
									hasOtherPiece = true;
								}
								const float invC = 1.0f / c.wSum;
								triW += cw;
								triPin += (c.pinSum * invC) * cw;
								for (std::uint8_t k = 0; k < c.count; ++k) {
									fieldAcc.AddKey(c.keys[k], (c.vals[k] * invC) * cw);
								}
							}
						}
					}

					if (!hasOtherPiece || triW <= 1e-5f) {
						continue;
					}

					const float alpha = (p.kind == PieceKind::kFloating) ? 0.80f : 0.50f;
					const float invTri = 1.0f / triW;

					VoxelAccum merged{};
					for (std::uint8_t k = 0; k < b.influenceCount; ++k) {
						const std::uint32_t ik = (static_cast<std::uint32_t>(b.chainIdx[k]) << 8) | b.segIdx[k];
						merged.AddKey(ik, b.weight[k] * (1.0f - alpha));
					}
					for (std::uint8_t k = 0; k < fieldAcc.count; ++k) {
						merged.AddKey(fieldAcc.keys[k], (fieldAcc.vals[k] * invTri) * alpha);
					}

					std::array<std::pair<std::uint32_t, float>, 8> items{};
					std::size_t                                    itemCount = 0;
					for (std::uint8_t k = 0; k < merged.count; ++k) {
						if (merged.vals[k] > 1e-4f) {
							items[itemCount++] = { merged.keys[k], merged.vals[k] };
						}
					}
					std::sort(items.begin(), items.begin() + static_cast<std::ptrdiff_t>(itemCount), [](const auto& a_a, const auto& a_b) {
						return a_a.second > a_b.second;
					});
					if (itemCount > 4) {
						itemCount = 4;
					}
					float wSum = 0.0f;
					for (std::size_t k = 0; k < itemCount; ++k) {
						wSum += items[k].second;
					}
					if (itemCount == 0 || wSum <= 1e-6f) {
						continue;
					}

					auto& dst = blended[r];
					dst.pinWeight = (std::max)(b.pinWeight * (1.0f - alpha) + (triPin * invTri) * alpha, crownPinOf[r]);
					dst.influenceCount = static_cast<std::uint8_t>(itemCount);
					for (std::size_t k = 0; k < 4; ++k) {
						if (k < itemCount) {
							dst.chainIdx[k] = static_cast<std::uint16_t>(items[k].first >> 8);
							dst.segIdx[k] = static_cast<std::uint8_t>(items[k].first & 0xFFu);
							dst.weight[k] = items[k].second / wSum;
						} else {
							dst.chainIdx[k] = 0xFFFFu;
							dst.segIdx[k] = 0;
							dst.weight[k] = 0.0f;
						}
					}
				}
				a_out.bindings.swap(blended);
			}

			// The guides let go where the hair they carry does.
			{
				std::vector<std::vector<std::pair<float, float>>> carried(a_out.chains.size());
				for (std::size_t i = 0; i < a_out.chains.size(); ++i) {
					carried[i].resize(a_out.chains[i].restNodes.size(), { 0.0f, 0.0f });
				}
				for (const std::uint32_t r : a_graph.uniqueReps) {
					const auto& b = a_out.bindings[r];
					for (std::uint8_t k = 0; k < b.influenceCount; ++k) {
						auto& [sum, weight] = carried[b.chainIdx[k]][static_cast<std::size_t>(b.segIdx[k]) + 1];
						sum += b.weight[k] * tipReleaseOf[r];
						weight += b.weight[k];
					}
				}
				for (std::size_t i = 0; i < a_out.chains.size(); ++i) {
					auto& release = a_out.chains[i].nodeScalpRelease;
					release.clear();
					for (const auto& [sum, weight] : carried[i]) {
						release.push_back(weight > 1e-4f ? SmoothStep(0.0f, 0.6f, sum / weight) : 0.0f);
					}
				}
			}

			a_out.regime = HairRegime::kShortStrand;
			a_out.summaryReason = "short/medium strand rig";
		}

		// --- Bangs ---
		// Hair that hangs from the front hairline over the face. The strand rigs measure hair by height and hold
		// everything above the ears on the scalp, which is right for the back of the head (moving it would bare the
		// scalp) but freezes bangs: there is no scalp below the front hairline, only the face. This stage gives them
		// guides of their own, hung from the hairline.
		//
		// Guides stand in fixed directions around the face and vertices blend between neighbors, so the motion is a
		// smooth function of position. Bangs come as sheets, layered strips and locks made of dozens of small knots,
		// and none of those can come apart.
		constexpr int   kBangGuides = 8;
		constexpr float kBangGuideStep = 18.75f;  // degrees between guides; none in the middle, where curtain bangs part
		constexpr float kBangFirstGuide = -0.5f * kBangGuideStep * static_cast<float>(kBangGuides - 1);
		constexpr float kBangMinLength = 1.5f;
		constexpr float kBangNodeSpacing = 2.6f;
		constexpr float kBangStripWidth = 5.0f;
		constexpr float kBangMinSlope = 0.35f;

		// Where the front hairline runs on this head.
		class FrontHairline
		{
		public:
			explicit FrontHairline(const HairMeshInput& a_input) noexcept
			{
				if (a_input.hasHeadEllipsoid) {
					_center = a_input.headCenter;
					_radii = a_input.headRadii;
				}
				_axisY = _center.y - 0.27f * _radii.y;
			}

			// Direction around the head in degrees: 0 = front, +90 = left ear.
			[[nodiscard]] float Azimuth(const Math::Vec3& a_p) const noexcept
			{
				return std::atan2(a_p.x - _center.x, a_p.y - _axisY) * (180.0f / kPi);
			}

			// Height of the hairline: the top of the forehead in front, the temples at the sides.
			[[nodiscard]] float Height(float a_azimuth) const noexcept
			{
				const float front = _center.z + 0.53f * _radii.z;
				const float side = _center.z + 0.10f * _radii.z;
				return front + (side - front) * SmoothStep(35.0f, 75.0f, std::abs(a_azimuth));
			}

			// 1 in front of the face, 0 from the ears on.
			[[nodiscard]] static float Frontness(float a_azimuth) noexcept
			{
				return 1.0f - SmoothStep(60.0f, 82.0f, std::abs(a_azimuth));
			}

			// Off the skin of the forehead, which the ellipsoid follows (below the brow the face stands out of it).
			[[nodiscard]] float OffForehead(const Math::Vec3& a_p) const noexcept
			{
				return EllipsoidSignedDist(a_p, _center, _radii);
			}

			[[nodiscard]] float BrowZ() const noexcept { return _center.z - 0.35f * _radii.z; }

		private:
			Math::Vec3 _center{ 0.0f, 2.47f, 5.18f };
			Math::Vec3 _radii{ 6.31f, 7.51f, 6.17f };
			float      _axisY{ 0.44f };
		};

		// How much a strand ending at a_tip counts as bangs: it ends in front of the ears (not tied back) and no
		// lower than the neck (longer front locks swing with the strands of the long hair).
		float BangShare(const Math::Vec3& a_tip) noexcept
		{
			return SmoothStep(1.0f, 3.5f, a_tip.y) * SmoothStep(-12.0f, -8.5f, a_tip.z);
		}

		// Per vertex, 0..1: how much it belongs to a strand of bangs. Empty when the hair has none.
		std::vector<float> FindBangs(
			const Segmentation&            a_seg,
			const MeshGraph&               a_graph,
			const std::vector<Math::Vec3>& a_verts,
			const FrontHairline&           a_line)
		{
			std::vector<float>       share(a_verts.size(), 0.0f);
			bool                     any = false;
			std::vector<float>       offSkin;
			std::vector<float>       widths;
			std::map<int, Math::AABB> bands;
			for (const auto& p : a_seg.pieces) {
				Math::AABB    box;
				std::uint32_t lowest = p.verts.front();
				bool          overFace = false;
				offSkin.clear();
				bands.clear();
				for (const std::uint32_t v : p.verts) {
					const auto& pos = a_verts[v];
					box.Expand(pos);
					if (pos.z < a_verts[lowest].z) {
						lowest = v;
					}
					const float azimuth = a_line.Azimuth(pos);
					if (FrontHairline::Frontness(azimuth) > 0.0f && pos.z < a_line.Height(azimuth)) {
						overFace = true;
						if (pos.z > a_line.BrowZ()) {
							offSkin.push_back(a_line.OffForehead(pos));
						}
					}
					bands[static_cast<int>(std::floor(pos.z))].Expand(pos);
				}
				if (!overFace) {
					continue;
				}
				// A painted hairline lies on the forehead itself.
				if (!offSkin.empty()) {
					const auto mid = offSkin.begin() + static_cast<std::ptrdiff_t>(offSkin.size() / 2);
					std::nth_element(offSkin.begin(), mid, offSkin.end());
					if (*mid < 0.1f) {
						continue;
					}
				}
				// Goggles, a headband, a circlet: across the face, not down it, and tied to nothing above the hairline.
				const Math::Vec3 size = box.Size();
				if (size.x > 7.0f && size.z < 0.6f * size.x && box.max.z < a_line.Height(0.0f) + 0.5f) {
					continue;
				}

				widths.clear();
				for (const auto& [_, band] : bands) {
					const Math::Vec3 s = band.Size();
					widths.push_back((std::max)(s.x, s.y));
				}
				const auto midWidth = widths.begin() + static_cast<std::ptrdiff_t>(widths.size() / 2);
				std::nth_element(widths.begin(), midWidth, widths.end());
				if (*midWidth <= kBangStripWidth) {
					// One strip or lock: it ends where its lowest vertex is.
					const float s = BangShare(a_verts[lowest]);
					for (const std::uint32_t v : p.verts) {
						share[v] = s;
					}
					any = any || s > 0.0f;
					continue;
				}
				// A wide sheet is many strands: follow each vertex down to the hem below it. The hem itself runs
				// sideways, so only steep steps count.
				std::vector<std::uint32_t> reps;
				for (const std::uint32_t v : p.verts) {
					if (a_graph.rep[v] == v) {
						reps.push_back(v);
					}
				}
				std::ranges::sort(reps, {}, [&](std::uint32_t a_v) { return a_verts[a_v].z; });
				for (const std::uint32_t r : reps) {
					float        steepest = kBangMinSlope;
					std::int64_t below = -1;
					for (std::uint32_t k = a_graph.adjOffsets[r]; k < a_graph.adjOffsets[r + 1]; ++k) {
						const std::uint32_t q = a_graph.adjNeighbors[k];
						const float         slope = (a_verts[r].z - a_verts[q].z) / (std::max)(1e-4f, Distance(a_verts[r], a_verts[q]));
						if (slope > steepest) {
							steepest = slope;
							below = q;
						}
					}
					share[r] = below < 0 ? BangShare(a_verts[r]) : share[static_cast<std::size_t>(below)];
					any = any || share[r] > 0.0f;
				}
				for (const std::uint32_t v : p.verts) {
					share[v] = share[a_graph.rep[v]];
				}
			}
			if (!any) {
				share.clear();
			}
			return share;
		}

		constexpr float kHaircutHang = 1.0f;

		// Whether a mesh too short for the strand rigs is a haircut at all, and not horns, a headband or a wreath:
		// it hangs at least a little and covers half the top of the head, or it covers nearly all of it.
		bool IsHaircut(const HairMeshInput& a_input, float a_maxHang) noexcept
		{
			if (!a_input.hasHeadEllipsoid) {
				return false;
			}
			constexpr int                       kRings = 3;
			constexpr int                       kSectors = 12;
			std::array<bool, kRings * kSectors> covered{};
			for (const auto& v : a_input.headVerts) {
				const Math::Vec3 d = v - a_input.headCenter;
				const Math::Vec3 dir = Math::Vec3{ d.x / a_input.headRadii.x, d.y / a_input.headRadii.y, d.z / a_input.headRadii.z }.Normalized();
				if (dir.z > 0.4f) {
					const int ring = std::clamp(static_cast<int>((dir.z - 0.4f) * 5.0f), 0, kRings - 1);
					const int sector = std::clamp(static_cast<int>((std::atan2(dir.x, dir.y) + kPi) / (2.0f * kPi) * kSectors), 0, kSectors - 1);
					covered[static_cast<std::size_t>(ring * kSectors + sector)] = true;
				}
			}
			const auto share = static_cast<float>(std::ranges::count(covered, true)) / static_cast<float>(covered.size());
			return share >= (a_maxHang >= kHaircutHang ? 0.45f : 0.80f);
		}

		struct BangGuide
		{
			std::int32_t  chain{ -1 };
			float         strength{ 0.0f };  // fades out for hair that barely passes the hairline
			float         ramp{ 1.0f };      // drop below the hairline over which hair comes loose
			std::uint32_t tied{ 0 };
		};

		// Adds the bang guides and binds the bangs to them. False when the hair has none.
		bool RigBangs(
			Segmentation&        a_seg,
			const MeshGraph&     a_graph,
			const HairMeshInput& a_input,
			AnalyzedHairAsset&   a_out)
		{
			const auto&              verts = a_input.headVerts;
			const FrontHairline      line(a_input);
			const std::vector<float> share = FindBangs(a_seg, a_graph, verts, line);
			if (share.empty()) {
				return false;
			}

			// The two guides around a direction and the weight of the second one.
			const auto guidesAround = [](float a_azimuth) {
				const float t = std::clamp((a_azimuth - kBangFirstGuide) / kBangGuideStep, 0.0f, static_cast<float>(kBangGuides - 1));
				const int   first = (std::min)(static_cast<int>(t), kBangGuides - 2);
				return std::pair{ first, t - static_cast<float>(first) };
			};

			struct Member
			{
				std::uint32_t v{ 0 };
				float         weight{ 0.0f };
			};
			std::array<std::vector<Member>, kBangGuides> members;
			for (const std::uint32_t r : a_graph.uniqueReps) {
				const float azimuth = line.Azimuth(verts[r]);
				const float s = share[r] * FrontHairline::Frontness(azimuth);
				if (s < 0.05f || verts[r].z > line.Height(azimuth) + 1.5f) {
					continue;
				}
				const auto [first, t] = guidesAround(azimuth);
				if (t < 0.95f) {
					members[static_cast<std::size_t>(first)].push_back({ r, s * (1.0f - t) });
				}
				if (t > 0.05f) {
					members[static_cast<std::size_t>(first) + 1].push_back({ r, s * t });
				}
			}

			std::array<BangGuide, kBangGuides> guides{};
			std::vector<std::vector<float>>    nodeZ(kBangGuides);
			for (int g = 0; g < kBangGuides; ++g) {
				auto& own = members[static_cast<std::size_t>(g)];
				if (own.size() < 4) {
					continue;
				}
				// The guide ends with the longest strands around it, a few stray vertices aside.
				std::ranges::sort(own, {}, [&](const Member& a_m) { return verts[a_m.v].z; });
				float total = 0.0f;
				for (const auto& m : own) {
					total += m.weight;
				}
				float endZ = verts[own.front().v].z;
				float seen = 0.0f;
				for (const auto& m : own) {
					endZ = verts[m.v].z;
					seen += m.weight;
					if (seen >= 0.02f * total) {
						break;
					}
				}
				const float topZ = line.Height(kBangFirstGuide + kBangGuideStep * static_cast<float>(g));
				const float length = topZ - endZ;
				if (length < kBangMinLength) {
					continue;
				}

				const auto count = static_cast<std::size_t>(std::clamp(static_cast<int>(std::ceil(length / kBangNodeSpacing)) + 1, 3, 6));
				std::vector<Math::Vec3> nodes(count);
				std::vector<bool>       found(count, false);
				const float             step = length / static_cast<float>(count - 1);
				for (std::size_t j = 0; j < count; ++j) {
					const float z = topZ - step * static_cast<float>(j);
					Math::Vec3  sum{};
					float       w = 0.0f;
					for (const auto& m : own) {
						if (std::abs(verts[m.v].z - z) <= (std::max)(0.6f, 0.5f * step)) {
							sum += verts[m.v] * m.weight;
							w += m.weight;
						}
					}
					if (w > 1e-4f) {
						nodes[j] = sum * (1.0f / w);
						found[j] = true;
					}
					nodes[j].z = z;
				}
				// A gap (a lock that starts lower, a break between knots) takes the line of the nodes around it.
				for (std::size_t j = 0; j < count; ++j) {
					if (found[j]) {
						continue;
					}
					std::size_t a = j;
					std::size_t b = j;
					while (a > 0 && !found[a]) {
						--a;
					}
					while (b + 1 < count && !found[b]) {
						++b;
					}
					const std::size_t from = found[a] ? a : b;
					const std::size_t to = found[b] ? b : a;
					const float       t = (from == to) ? 0.0f : static_cast<float>(j - from) / static_cast<float>(to - from);
					nodes[j].x = nodes[from].x + (nodes[to].x - nodes[from].x) * t;
					nodes[j].y = nodes[from].y + (nodes[to].y - nodes[from].y) * t;
				}

				GuideChain gc;
				gc.id = static_cast<std::uint16_t>(a_out.chains.size());
				gc.label = "Bangs_" + std::to_string(g);
				gc.isShortShapeHold = true;
				gc.isBangs = true;
				gc.restNodes = std::move(nodes);
				gc.nodeArc.push_back(0.0f);
				for (std::size_t j = 0; j < count; ++j) {
					nodeZ[static_cast<std::size_t>(g)].push_back(gc.restNodes[j].z);
					gc.nodeStiffness.push_back(0.95f - 0.35f * static_cast<float>(j) / static_cast<float>(count - 1));
					gc.nodeRadius.push_back(0.4f);
					if (j > 0) {
						gc.segmentLengths.push_back((std::max)(0.05f, Distance(gc.restNodes[j - 1], gc.restNodes[j])));
						gc.nodeArc.push_back(gc.nodeArc.back() + gc.segmentLengths.back());
					}
				}
				gc.length = gc.nodeArc.back();
				auto& guide = guides[static_cast<std::size_t>(g)];
				guide.chain = gc.id;
				guide.strength = SmoothStep(kBangMinLength, 3.0f, length);
				guide.ramp = std::clamp(0.6f * length, 1.8f, 4.5f);
				a_out.chains.push_back(std::move(gc));
			}

			// Bind: a vertex leaves the guides it had as it passes the hairline and takes the bang guides beside it.
			std::vector<std::uint8_t> pieceMoves(a_seg.pieces.size(), 0);
			for (std::size_t v = 0; v < verts.size(); ++v) {
				const float azimuth = line.Azimuth(verts[v]);
				const float s = share[v] * FrontHairline::Frontness(azimuth);
				const float drop = line.Height(azimuth) - verts[v].z;
				if (s <= 1e-3f || drop <= 0.0f) {
					continue;
				}
				const auto [first, t] = guidesAround(azimuth);
				std::array<std::pair<const BangGuide*, float>, 2> beside{ {
					{ &guides[static_cast<std::size_t>(first)], 1.0f - t },
					{ &guides[static_cast<std::size_t>(first) + 1], t },
				} };
				float held = 0.0f;
				for (auto& [guide, w] : beside) {
					w = guide->chain >= 0 ? w : 0.0f;
					held += w;
				}
				if (held <= 1e-3f) {
					continue;
				}
				float strength = 0.0f;
				float ramp = 0.0f;
				for (auto& [guide, w] : beside) {
					w /= held;
					strength += w * guide->strength;
					ramp += w * guide->ramp;
				}

				auto&       bind = a_out.bindings[v];
				const float keep = (bind.influenceCount > 0 ? 1.0f - bind.pinWeight : 0.0f) * (1.0f - s * strength * SmoothStep(0.0f, 1.0f, drop));
				const float loose = s * strength * SmoothStep(0.0f, ramp, drop);
				const float mobility = keep + loose;
				if (loose <= 1e-3f) {
					continue;
				}

				std::array<std::pair<std::uint32_t, float>, 8> items{};
				std::size_t                                    itemCount = 0;
				const auto addItem = [&](std::uint32_t a_chain, std::uint32_t a_segment, float a_w) {
					if (a_w > 1e-4f && itemCount < items.size()) {
						items[itemCount++] = { (a_chain << 8) | a_segment, a_w };
					}
				};
				for (std::uint8_t k = 0; k < bind.influenceCount; ++k) {
					addItem(bind.chainIdx[k], bind.segIdx[k], keep * bind.weight[k]);
				}
				for (const auto& [guide, w] : beside) {
					if (w <= 0.0f) {
						continue;
					}
					const auto&       zs = nodeZ[static_cast<std::size_t>(guide - guides.data())];
					const std::size_t segments = zs.size() - 1;
					const float       u = std::clamp(
                        (zs.front() - verts[v].z) / (std::max)(1e-3f, zs[0] - zs[1]) - 0.5f,
                        0.0f,
                        static_cast<float>(segments - 1));
					const auto  seg0 = (std::min)(static_cast<std::uint32_t>(u), static_cast<std::uint32_t>(segments - 1));
					const float f = u - static_cast<float>(seg0);
					addItem(static_cast<std::uint32_t>(guide->chain), seg0, loose * w * (1.0f - f));
					if (seg0 + 1 < segments) {
						addItem(static_cast<std::uint32_t>(guide->chain), seg0 + 1, loose * w * f);
					}
				}
				std::ranges::sort(items.begin(), items.begin() + static_cast<std::ptrdiff_t>(itemCount), std::greater{}, [](const auto& a_i) { return a_i.second; });
				itemCount = (std::min)(itemCount, bind.weight.size());
				float sum = 0.0f;
				for (std::size_t k = 0; k < itemCount; ++k) {
					sum += items[k].second;
				}
				const float standOff = bind.skullStandOff;
				bind = {};
				bind.skullStandOff = standOff;
				bind.pinWeight = std::clamp(1.0f - mobility, 0.0f, 1.0f);
				bind.influenceCount = static_cast<std::uint8_t>(itemCount);
				for (std::size_t k = 0; k < itemCount; ++k) {
					bind.chainIdx[k] = static_cast<std::uint16_t>(items[k].first >> 8);
					bind.segIdx[k] = static_cast<std::uint8_t>(items[k].first & 0xFFu);
					bind.weight[k] = items[k].second / sum;
				}
				pieceMoves[a_seg.pieceOf[v]] = 1;
				for (auto& [guide, w] : beside) {
					guides[static_cast<std::size_t>(guide - guides.data())].tied += (w * loose > 0.05f) ? 1 : 0;
				}
			}

			// Strips that end above the ears count as scalp cover for the other rigs. The ones that move now have to
			// be smoothed like any strand.
			for (auto& p : a_seg.pieces) {
				if (pieceMoves[p.id] && p.kind == PieceKind::kScalpCap) {
					p.kind = PieceKind::kRooted;
				}
			}

			// Neighbors on the same side of the face swing together; the two sides stay independent.
			for (int g = 0; g + 1 < kBangGuides; ++g) {
				const auto& a = guides[static_cast<std::size_t>(g)];
				const auto& b = guides[static_cast<std::size_t>(g) + 1];
				if (g == kBangGuides / 2 - 1 || a.chain < 0 || b.chain < 0) {
					continue;
				}
				const auto&       na = a_out.chains[static_cast<std::size_t>(a.chain)].restNodes;
				const auto&       nb = a_out.chains[static_cast<std::size_t>(b.chain)].restNodes;
				const std::size_t shared = (std::min)(na.size(), nb.size());
				for (std::size_t j = 1; j < shared; ++j) {
					const float d = Distance(na[j], nb[j]);
					if (d >= 0.25f && d <= 8.0f) {
						a_out.bundleLinks.push_back({
							static_cast<std::uint16_t>(a.chain),
							static_cast<std::uint16_t>(j),
							static_cast<std::uint16_t>(b.chain),
							static_cast<std::uint16_t>(j),
							d });
					}
				}
			}
			return std::ranges::any_of(guides, [](const BangGuide& a_g) { return a_g.tied >= 4; });
		}

		// Guides run through the middle of the hair they carry. Resting back hair on the body needs the distance from
		// the guide to the layer closest to it. The nine tenths mark leaves out single stray strands.
		void MeasureBodyReach(const std::vector<Math::Vec3>& a_verts, AnalyzedHairAsset& a_out)
		{
			std::vector<std::vector<std::vector<float>>> ahead(a_out.chains.size());
			for (std::size_t c = 0; c < a_out.chains.size(); ++c) {
				ahead[c].resize(a_out.chains[c].restNodes.size());
			}
			for (const std::uint32_t v : a_out.activeVertexIndices) {
				const auto& b = a_out.bindings[v];
				if (b.pinWeight > 0.5f) {
					continue;
				}
				for (std::uint8_t k = 0; k < b.influenceCount; ++k) {
					const auto& nodes = a_out.chains[b.chainIdx[k]].restNodes;
					const std::size_t s = b.segIdx[k];
					if (b.weight[k] < 0.25f || s + 1 >= nodes.size()) {
						continue;
					}
					const Math::Vec3 seg = nodes[s + 1] - nodes[s];
					const float      t = std::clamp((a_verts[v] - nodes[s]).Dot(seg) / (std::max)(seg.LengthSq(), 1e-6f), 0.0f, 1.0f);
					ahead[b.chainIdx[k]][t < 0.5f ? s : s + 1].push_back(a_verts[v].y - (nodes[s].y + seg.y * t));
				}
			}
			for (std::size_t c = 0; c < a_out.chains.size(); ++c) {
				auto& reach = a_out.chains[c].nodeBodyReach;
				reach.assign(ahead[c].size(), 0.0f);
				for (std::size_t j = 0; j < ahead[c].size(); ++j) {
					auto& d = ahead[c][j];
					if (!d.empty()) {
						const auto mark = d.begin() + static_cast<std::ptrdiff_t>((d.size() - 1) * 9 / 10);
						std::nth_element(d.begin(), mark, d.end());
						reach[j] = (std::max)(*mark, 0.0f);
					}
				}
			}
		}
	}

	const char* RegimeToString(HairRegime a_regime) noexcept
	{
		switch (a_regime) {
		case HairRegime::kRigidSkip:
			return "RigidSkip";
		case HairRegime::kShortStrand:
			return "ShortStrand";
		case HairRegime::kLongRegion:
			return "LongRegion";
		case HairRegime::kCompanionInherited:
			return "CompanionInherited";
		default:
			return "Unknown";
		}
	}

	std::uint64_t ComputeMeshKey(
		const HairMeshInput&  a_input,
		const AnalyzerConfig& a_cfg) noexcept
	{
		std::uint64_t h = 0xcbf29ce484222325ULL;
		auto          mix = [&](std::uint64_t a_val) {
            h ^= a_val;
            h *= 0x100000001b3ULL;
		};

		mix(a_input.headVerts.size());
		mix(a_input.triIndices.size());
		mix(static_cast<std::uint64_t>(a_input.hasHeadEllipsoid));
		mix(static_cast<std::uint64_t>(a_cfg.enableShortHair));
		mix(static_cast<std::uint64_t>(a_cfg.enableBangs));
		mix(static_cast<std::uint64_t>(std::llround(a_cfg.minHangLength * 100.0f)));
		mix(static_cast<std::uint64_t>(std::llround(a_cfg.shortHairThreshold * 100.0f)));

		const std::size_t vStep = (std::max<std::size_t>)(1, a_input.headVerts.size() / 64);
		for (std::size_t i = 0; i < a_input.headVerts.size(); i += vStep) {
			const auto& p = a_input.headVerts[i];
			mix(static_cast<std::uint64_t>(std::llround(p.x * 100.0f)));
			mix(static_cast<std::uint64_t>(std::llround(p.y * 100.0f)));
			mix(static_cast<std::uint64_t>(std::llround(p.z * 100.0f)));
		}

		const std::size_t tStep = (std::max<std::size_t>)(1, a_input.triIndices.size() / 64);
		for (std::size_t i = 0; i < a_input.triIndices.size(); i += tStep) {
			mix(a_input.triIndices[i]);
		}

		return h;
	}

	std::shared_ptr<const AnalyzedHairAsset> AnalyzeHair(
		const HairMeshInput&  a_input,
		const AnalyzerConfig& a_cfg)
	{
		const auto t0 = std::chrono::steady_clock::now();
		auto       asset = std::make_shared<AnalyzedHairAsset>();
		asset->cacheKey = ComputeMeshKey(a_input, a_cfg);

		if (a_input.headVerts.empty() || a_input.triIndices.size() < 3) {
			asset->regime = HairRegime::kRigidSkip;
			asset->summaryReason = "empty vertices or triangles";
			asset->bindings.resize(a_input.headVerts.size());
			return asset;
		}

		const MeshGraph graph = BuildMeshGraph(a_input);
		Segmentation    seg = RunSegmentation(graph, a_input.headVerts, a_cfg.rootHeight, false);

		float       maxGeoHang = 0.0f;
		float       maxDepth = 0.0f;
		std::size_t movingCount = 0;
		for (std::size_t i = 0; i < a_input.headVerts.size(); ++i) {
			const auto pid = seg.pieceOf[i];
			if (pid < seg.pieces.size() && seg.pieces[pid].kind != PieceKind::kScalpCap) {
				if (seg.hang[i] < kInf * 0.5f) {
					maxGeoHang = (std::max)(maxGeoHang, seg.hang[i]);
				}
				maxDepth = (std::max)(maxDepth, (std::max)(0.0f, a_cfg.rootHeight - a_input.headVerts[i].z));
				if (seg.hang[i] > a_cfg.rigidHang + 0.5f) {
					++movingCount;
				}
			}
		}

		asset->maxGeodesicHang = maxGeoHang;
		asset->maxHangDepth = maxDepth;
		asset->pieceCount = static_cast<std::uint32_t>(seg.pieces.size());
		asset->cardCount = static_cast<std::uint32_t>(seg.cards.size());
		asset->foldCount = seg.foldCount;
		asset->curlCount = seg.curlCount;
		asset->wispCount = seg.wispCount;

		const std::size_t minMovingVerts = (std::max<std::size_t>)(20, a_input.headVerts.size() / 100);
		const bool        tooShort = maxGeoHang < a_cfg.minHangLength || movingCount < minMovingVerts;
		const bool        shortCut = tooShort && a_cfg.enableShortHair && a_cfg.enableBangs && IsHaircut(a_input, maxGeoHang);
		if (tooShort && !(shortCut && maxGeoHang >= kHaircutHang)) {
			asset->regime = HairRegime::kRigidSkip;
			asset->summaryReason = "too short for physics (below minHangLength)";
			asset->bindings.resize(a_input.headVerts.size());
		} else if (tooShort || !TryPlanLongRegionRegime(seg, graph, a_input.headVerts, a_cfg, *asset)) {
			if (!a_cfg.enableShortHair) {
				asset->regime = HairRegime::kRigidSkip;
				asset->summaryReason = "short/medium hair disabled by settings";
				asset->bindings.resize(a_input.headVerts.size());
				asset->analysisTimeMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
				return asset;
			}
			if (graph.hasHeadDist) {
				seg = RunSegmentation(graph, a_input.headVerts, a_cfg.rootHeight, true);
				asset->pieceCount = static_cast<std::uint32_t>(seg.pieces.size());
				asset->cardCount = static_cast<std::uint32_t>(seg.cards.size());
				asset->foldCount = seg.foldCount;
				asset->curlCount = seg.curlCount;
				asset->wispCount = seg.wispCount;
			}
			PlanShortStrandRegime(seg, graph, a_input.headVerts, a_input.partStarts, a_cfg, *asset);
		}

		// Hair with no strand long enough for a guide can still have bangs worth moving.
		const bool still = asset->regime == HairRegime::kRigidSkip;
		if (a_cfg.enableBangs && (!still || shortCut)) {
			if (RigBangs(seg, graph, a_input, *asset)) {
				asset->regime = still ? HairRegime::kShortStrand : asset->regime;
				asset->summaryReason = still ? "only the bangs move" : (asset->summaryReason + " + bangs");
			} else if (still) {
				asset->chains.clear();
				asset->bundleLinks.clear();
				asset->bindings.assign(a_input.headVerts.size(), {});
			}
		}

		if (asset->regime != HairRegime::kRigidSkip && !asset->chains.empty()) {
			FinalizeSeamSmoothingAndCoherence(
				seg,
				graph,
				a_cfg,
				asset->chains,
				asset->bindings,
				asset->activeVertexIndices,
				asset->tornEdgeCount,
				asset->maxEdgeWeightJump);
			MeasureBodyReach(a_input.headVerts, *asset);
			asset->referenceHeadVerts = a_input.headVerts;
			asset->meshEdges = ExtractUniqueMeshEdges(a_input.headVerts, a_input.triIndices);
		}

		asset->analysisTimeMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
		return asset;
	}

	namespace
	{
		std::uint64_t ComputeHairstyleKey(const std::vector<const HairMeshInput*>& a_meshes, const AnalyzerConfig& a_cfg) noexcept
		{
			std::uint64_t h = 0xcbf29ce484222325ULL ^ static_cast<std::uint64_t>(a_cfg.hasSmpStrands);
			for (const auto* mesh : a_meshes) {
				h = (h ^ ComputeMeshKey(*mesh, a_cfg)) * 0x100000001b3ULL;
				h = (h ^ static_cast<std::uint64_t>(mesh->isHairline)) * 0x100000001b3ULL;
			}
			return h;
		}

		// True when both meshes are the same hair, vertex for vertex (a second layer, a hairline copy).
		bool IsVertexCopy(
			const std::vector<Math::Vec3>& a_mesh,
			const std::vector<Math::Vec3>& a_other,
			const AnalyzerConfig&          a_cfg) noexcept
		{
			const std::size_t n = a_mesh.size();
			if (n == 0 || a_other.size() != n) {
				return false;
			}
			double      distSum = 0.0;
			std::size_t withinHalf = 0;
			for (std::size_t i = 0; i < n; ++i) {
				const float d = Distance(a_mesh[i], a_other[i]);
				distSum += d;
				if (d <= 0.50f) {
					++withinHalf;
				}
			}
			return distSum / static_cast<double>(n) <= static_cast<double>(a_cfg.duplicatePartMaxDist) &&
			       static_cast<double>(withinHalf) >= 0.98 * static_cast<double>(n);
		}

		// The vertices of a strand mesh, as something a hairline can lie on.
		class StrandSurface
		{
		public:
			explicit StrandSurface(const std::vector<Math::Vec3>& a_verts) :
				_verts(a_verts),
				_grid(a_verts, AllIndices(a_verts.size()), 1.5f)
			{}

			// The nearest vertex and its distance. a_hint, the same index in a near copy of the mesh, wins a tie.
			[[nodiscard]] std::pair<std::size_t, float> Nearest(const Math::Vec3& a_p, std::size_t a_hint) const
			{
				if (a_hint < _verts.size()) {
					const float hintSq = DistanceSq(a_p, _verts[a_hint]);
					if (hintSq <= 1e-4f) {
						return { a_hint, std::sqrt(hintSq) };
					}
				}
				std::int32_t idx = _grid.NearestIndex(a_p, 4);
				float        bestSq = (idx >= 0) ? DistanceSq(a_p, _verts[static_cast<std::size_t>(idx)]) : kInf;
				if (idx < 0) {
					for (std::size_t i = 0; i < _verts.size(); ++i) {
						const float dSq = DistanceSq(a_p, _verts[i]);
						if (dSq < bestSq) {
							bestSq = dSq;
							idx = static_cast<std::int32_t>(i);
						}
					}
				}
				const float tol = std::sqrt(bestSq) + 1e-3f;
				if (a_hint < _verts.size() && DistanceSq(a_p, _verts[a_hint]) <= tol * tol) {
					return { a_hint, Distance(a_p, _verts[a_hint]) };
				}
				return { static_cast<std::size_t>(idx), std::sqrt(bestSq) };
			}

			// True when the mesh lies on this one: its vertices are, on average, as close as those of a duplicate.
			[[nodiscard]] bool Carries(const std::vector<Math::Vec3>& a_mesh, const AnalyzerConfig& a_cfg) const
			{
				if (_verts.empty() || a_mesh.empty()) {
					return false;
				}
				const std::size_t step = (std::max<std::size_t>)(1, a_mesh.size() / 400);
				double            distSum = 0.0;
				std::size_t       count = 0;
				for (std::size_t i = 0; i < a_mesh.size(); i += step) {
					distSum += Nearest(a_mesh[i], i).second;
					++count;
				}
				return distSum / static_cast<double>(count) <= static_cast<double>(a_cfg.duplicatePartMaxDist);
			}

		private:
			static std::vector<std::uint32_t> AllIndices(std::size_t a_count)
			{
				std::vector<std::uint32_t> ids(a_count);
				std::iota(ids.begin(), ids.end(), 0);
				return ids;
			}

			const std::vector<Math::Vec3>& _verts;
			PointGrid                      _grid;
		};

		// A hairline lies on the scalp. One with over a quarter of its vertices below the shortest hair that gets
		// physics hangs like strands do.
		bool HangsLikeStrands(const HairMeshInput& a_mesh, const AnalyzerConfig& a_cfg)
		{
			const float z = a_cfg.rootHeight - a_cfg.minHangLength;
			const auto  low = std::ranges::count_if(a_mesh.headVerts, [z](const Math::Vec3& a_p) { return a_p.z < z; });
			return static_cast<std::size_t>(low) * 4 > a_mesh.headVerts.size();
		}

		// Joins the meshes, analyzes them as one hair and splits the result up again, one asset per mesh.
		std::vector<std::shared_ptr<const AnalyzedHairAsset>> AnalyzeJoined(
			const std::vector<const HairMeshInput*>& a_meshes,
			const AnalyzerConfig&                    a_cfg)
		{
			std::vector<std::shared_ptr<const AnalyzedHairAsset>> out;
			if (a_meshes.size() == 1) {
				out.push_back(AnalyzeHair(*a_meshes.front(), a_cfg));
			}
			if (a_meshes.size() < 2) {
				return out;
			}

			HairMeshInput hair;
			hair.hasHeadEllipsoid = a_meshes.front()->hasHeadEllipsoid;
			hair.headCenter = a_meshes.front()->headCenter;
			hair.headRadii = a_meshes.front()->headRadii;
			for (const auto* mesh : a_meshes) {
				const auto first = static_cast<std::uint32_t>(hair.headVerts.size());
				const auto count = static_cast<std::uint32_t>(mesh->headVerts.size());
				hair.partStarts.push_back(first);
				hair.headVerts.insert(hair.headVerts.end(), mesh->headVerts.begin(), mesh->headVerts.end());
				for (std::size_t t = 0; t + 2 < mesh->triIndices.size(); t += 3) {
					const std::uint32_t* tri = &mesh->triIndices[t];
					if (tri[0] < count && tri[1] < count && tri[2] < count) {
						hair.triIndices.insert(hair.triIndices.end(), { first + tri[0], first + tri[1], first + tri[2] });
					}
				}
			}

			// Nobody else has this asset yet: take the per-vertex data out, the rest is the same for every mesh.
			const auto whole = std::const_pointer_cast<AnalyzedHairAsset>(AnalyzeHair(hair, a_cfg));
			const auto bindings = std::exchange(whole->bindings, {});
			const auto active = std::exchange(whole->activeVertexIndices, {});
			const auto edges = std::exchange(whole->meshEdges, {});
			whole->referenceHeadVerts.clear();

			const std::uint64_t key = ComputeHairstyleKey(a_meshes, a_cfg);
			auto                nextActive = active.begin();
			auto                nextEdge = edges.begin();
			for (std::size_t i = 0; i < a_meshes.size(); ++i) {
				const std::uint32_t first = hair.partStarts[i];
				const std::uint32_t last = first + static_cast<std::uint32_t>(a_meshes[i]->headVerts.size());

				auto part = std::make_shared<AnalyzedHairAsset>(*whole);
				part->cacheKey = key ^ ((i + 1) * 0x9e3779b97f4a7c15ULL);
				part->bindings.assign(bindings.begin() + first, bindings.begin() + last);
				for (; nextActive != active.end() && *nextActive < last; ++nextActive) {
					part->activeVertexIndices.push_back(*nextActive - first);
				}
				for (; nextEdge != edges.end() && nextEdge->u < last; ++nextEdge) {
					part->meshEdges.push_back({ nextEdge->u - first, nextEdge->v - first, nextEdge->restLen });
				}
				if (!part->activeVertexIndices.empty()) {
					part->referenceHeadVerts = a_meshes[i]->headVerts;
				} else {
					if (part->regime != HairRegime::kRigidSkip) {
						part->regime = HairRegime::kRigidSkip;
						part->summaryReason = "no loose hair in this mesh";
					}
					part->chains.clear();
					part->bundleLinks.clear();
					part->meshEdges.clear();
				}
				part->summaryReason += " (one hair of " + std::to_string(a_meshes.size()) + " meshes)";
				if (i > 0) {
					part->analysisTimeMs = 0.0;  // counted once, on the first mesh
				}
				out.push_back(std::move(part));
			}
			return out;
		}
	}

	std::shared_ptr<const AnalyzedHairAsset> TryBindCompanionHairline(
		const HairMeshInput&     a_companion,
		const AnalyzedHairAsset& a_mainAsset,
		const AnalyzerConfig&    a_cfg)
	{
		if (a_companion.headVerts.empty() ||
		    a_mainAsset.referenceHeadVerts.empty() ||
		    a_mainAsset.regime == HairRegime::kRigidSkip ||
		    a_mainAsset.chains.empty()) {
			return nullptr;
		}

		const auto  t0 = std::chrono::steady_clock::now();
		const auto& refVerts = a_mainAsset.referenceHeadVerts;

		// Fast exact 1:1 indexed correspondence check (prevents cross-card swaps on overlapping curly *HL layers)
		if (a_mainAsset.bindings.size() == refVerts.size() &&
		    IsVertexCopy(a_companion.headVerts, refVerts, a_cfg)) {
			auto asset = std::make_shared<AnalyzedHairAsset>();
			asset->cacheKey = ComputeMeshKey(a_companion, a_cfg) ^ (a_mainAsset.cacheKey * 0x9e3779b97f4a7c15ULL);
			asset->regime = HairRegime::kCompanionInherited;
			asset->summaryReason = "duplicate companion hairline (1:1 index)";
			asset->indexDuplicate = true;
			asset->maxHangDepth = a_mainAsset.maxHangDepth;
			asset->maxGeodesicHang = a_mainAsset.maxGeodesicHang;
			asset->chains = a_mainAsset.chains;
			asset->bundleLinks = a_mainAsset.bundleLinks;
			asset->bindings = a_mainAsset.bindings;
			asset->activeVertexIndices = a_mainAsset.activeVertexIndices;
			asset->meshEdges = a_mainAsset.meshEdges;
			asset->analysisTimeMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
			return asset;
		}

		const StrandSurface strands(refVerts);
		if (!strands.Carries(a_companion.headVerts, a_cfg)) {
			return nullptr;
		}

		auto asset = std::make_shared<AnalyzedHairAsset>();
		asset->cacheKey = ComputeMeshKey(a_companion, a_cfg) ^ (a_mainAsset.cacheKey * 0x9e3779b97f4a7c15ULL);
		asset->regime = HairRegime::kCompanionInherited;
		asset->summaryReason = "duplicate companion hairline";
		asset->maxHangDepth = a_mainAsset.maxHangDepth;
		asset->maxGeodesicHang = a_mainAsset.maxGeodesicHang;
		asset->chains = a_mainAsset.chains;
		asset->bundleLinks = a_mainAsset.bundleLinks;
		asset->bindings.resize(a_companion.headVerts.size());

		for (std::size_t i = 0; i < a_companion.headVerts.size(); ++i) {
			const auto [j, _] = strands.Nearest(a_companion.headVerts[i], i);
			asset->bindings[i] = a_mainAsset.bindings[j];
			if (asset->bindings[i].pinWeight < 0.999f && asset->bindings[i].influenceCount > 0) {
				asset->activeVertexIndices.push_back(static_cast<std::uint32_t>(i));
			}
		}

		asset->meshEdges = ExtractUniqueMeshEdges(a_companion.headVerts, a_companion.triIndices);
		asset->analysisTimeMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
		return asset;
	}

	std::vector<HairPart> AnalyzeHairstyle(
		const std::vector<HairMeshInput>& a_meshes,
		const AnalyzerConfig&             a_cfg)
	{
		std::vector<HairPart>             out(a_meshes.size());
		std::vector<std::size_t>          strands;
		std::vector<const HairMeshInput*> strandMeshes;
		const auto addStrands = [&](std::size_t a_i) {
			strands.push_back(a_i);
			strandMeshes.push_back(&a_meshes[a_i]);
		};
		const auto repeatsStrands = [&](std::size_t a_i) {
			const auto it = std::ranges::find_if(strands, [&](std::size_t a_s) {
				return IsVertexCopy(a_meshes[a_i].headVerts, a_meshes[a_s].headVerts, a_cfg);
			});
			if (it != strands.end()) {
				out[a_i].copyOf = static_cast<std::int32_t>(*it);
			}
			return it != strands.end();
		};
		for (std::size_t i = 0; i < a_meshes.size(); ++i) {
			if (!a_meshes[i].isHairline && !repeatsStrands(i)) {
				addStrands(i);
			}
		}
		// A hairline that lies on strands follows them exactly. One that hangs beside them has nothing to follow: it is
		// a layer of strands, whatever its name says (HG Hairdos' Eowyn).
		const bool mayHaveLayers = !strands.empty() && !a_cfg.hasSmpStrands;
		const auto liesOnStrands = [&](std::size_t a_i) {
			return std::ranges::any_of(strandMeshes, [&](const HairMeshInput* a_s) {
				return StrandSurface(a_s->headVerts).Carries(a_meshes[a_i].headVerts, a_cfg);
			});
		};
		for (std::size_t i = 0; i < a_meshes.size(); ++i) {
			if (a_meshes[i].isHairline && !repeatsStrands(i) && mayHaveLayers && HangsLikeStrands(a_meshes[i], a_cfg) && !liesOnStrands(i)) {
				addStrands(i);
			}
		}

		const auto assets = AnalyzeJoined(strandMeshes, a_cfg);
		bool       anyMoves = false;
		for (std::size_t k = 0; k < strands.size(); ++k) {
			out[strands[k]].asset = assets[k];
			anyMoves = anyMoves || assets[k]->regime != HairRegime::kRigidSkip;
		}

		// A copy follows the mesh it repeats, any other hairline the first strand mesh it lies on.
		for (std::size_t i = 0; i < a_meshes.size(); ++i) {
			auto& part = out[i];
			if (part.asset) {
				continue;
			}
			if (part.copyOf >= 0) {
				part.asset = TryBindCompanionHairline(a_meshes[i], *out[static_cast<std::size_t>(part.copyOf)].asset, a_cfg);
			} else {
				for (std::size_t k = 0; k < strands.size() && !part.asset; ++k) {
					part.asset = TryBindCompanionHairline(a_meshes[i], *assets[k], a_cfg);
				}
			}
			if (part.asset) {
				continue;
			}
			auto still = std::make_shared<AnalyzedHairAsset>();
			still->bindings.resize(a_meshes[i].headVerts.size());
			if (part.copyOf >= 0) {
				still->summaryReason = "copy of a mesh that stays still";
			} else if (a_cfg.hasSmpStrands) {
				still->summaryReason = "companion hairline skipped (primary hair uses native SMP)";
			} else if (anyMoves) {
				still->summaryReason = "scalp/non-matching hairline (kept rigid on head)";
			} else {
				still->summaryReason = "orphan companion hairline (no active primary hair)";
			}
			part.asset = std::move(still);
			part.copyOf = -1;
		}
		return out;
	}

	std::vector<HairPart> HairAnalysisCache::GetOrAnalyze(
		const std::vector<HairMeshInput>& a_meshes,
		const AnalyzerConfig&             a_cfg,
		bool*                             a_outCacheHit)
	{
		std::vector<const HairMeshInput*> meshes;
		for (const auto& mesh : a_meshes) {
			meshes.push_back(&mesh);
		}
		const std::uint64_t key = ComputeHairstyleKey(meshes, a_cfg);
		{
			std::shared_lock lock(_mutex);
			if (const auto it = _map.find(key); it != _map.end()) {
				_hits.fetch_add(1, std::memory_order_relaxed);
				if (a_outCacheHit) {
					*a_outCacheHit = true;
				}
				return it->second;
			}
		}

		auto built = AnalyzeHairstyle(a_meshes, a_cfg);

		std::unique_lock lock(_mutex);
		const auto [it, added] = _map.try_emplace(key, std::move(built));
		++(added ? _misses : _hits);
		if (a_outCacheHit) {
			*a_outCacheHit = !added;
		}
		return it->second;
	}

	void HairAnalysisCache::Clear()
	{
		std::unique_lock lock(_mutex);
		_map.clear();
		_hits = 0;
		_misses = 0;
	}

	HairAnalysisCache::Stats HairAnalysisCache::GetStats() const
	{
		std::shared_lock lock(_mutex);
		return {
			_map.size(),
			_hits.load(std::memory_order_relaxed),
			_misses.load(std::memory_order_relaxed)
		};
	}
}
