#include "MeshUpdater.h"
#include "DhhCompatCore.h"
#include "REMathBridge.h"
#include "Settings.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstring>
#include <execution>
#include <memory>
#include <mutex>
#include <numeric>
#include <shared_mutex>
#include <unordered_map>
#include <unordered_set>

namespace DynamicHairPhysics::MeshUpdater
{
	namespace
	{
		struct ActorMeshState
		{
			RE::BSFaceGenNiNode*                                                faceNode{ nullptr };
			std::uint64_t                                                       lastVisibleFrame{ 0 };
			std::uint64_t                                                       lastRenderedFrame{ ~0ULL };
			std::unordered_map<const RE::BSTriShape*, DynamicHairBackup>        backups;
		};

		// Companion-mode flags, kept apart from ActorMeshState so ClearAllBackups / CleanupActor do not reset them.
		struct ActorSignals
		{
			std::atomic<bool>          companionMode{ false };
			std::atomic<bool>          writeSuspended{ false };
			std::atomic<bool>          foreignPending{ false };
			std::atomic<bool>          foreignTolerated{ false };  // writes that are not DHH's are overwritten
			std::atomic<std::uint32_t> dhhReapplies{ 0 };
		};

		std::shared_mutex                                          g_meshMutex;
		// Never destroyed: static hair must not reach for the GPU when the process ends.
		auto&                                                      g_actorStates = *new std::unordered_map<RE::FormID, ActorMeshState>();
		std::unordered_map<const RE::BSFaceGenNiNode*, RE::FormID> g_faceNodeToActor;
		std::unordered_map<RE::FormID, std::shared_ptr<ActorSignals>> g_actorSignals;  // guarded by g_meshMutex
		std::atomic<std::uint64_t>                                 g_totalVisibleCallbacks{ 0 };
		std::atomic<std::uint64_t>                                 g_totalOverwriteGuards{ 0 };
		std::uint32_t                                              g_lastFitSerial{ 0 };  // guarded by g_meshMutex

		const char* SafeStr(const char* a_str)
		{
			return (a_str && a_str[0] != '\0') ? a_str : "<unnamed>";
		}

		ActorSignals* FindSignalsLocked(RE::FormID a_actorID)
		{
			const auto it = g_actorSignals.find(a_actorID);
			return it != g_actorSignals.end() ? it->second.get() : nullptr;
		}

		ActorSignals& GetSignalsLocked(RE::FormID a_actorID)
		{
			auto& ptr = g_actorSignals[a_actorID];
			if (!ptr) {
				ptr = std::make_shared<ActorSignals>();
			}
			return *ptr;
		}

		// The positions the hair is drawn with: the shape's own block, or what static hair has in its GPU buffers.
		StaticHair::Mesh::Data& PositionDataOf(RE::BSTriShape* a_shape, const DynamicHairBackup& a_backup)
		{
			return a_backup.staticMesh ? a_backup.staticMesh->Live() :
			                             static_cast<RE::BSDynamicTriShape*>(a_shape)->GetDynamicTrishapeRuntimeData();
		}

		bool HasLiveData(RE::BSTriShape* a_shape, const DynamicHairBackup& a_backup)
		{
			// A static shape's own vertex count is 0; its skin partition's was checked when its mesh was opened.
			if (!a_shape || (!a_backup.staticMesh && a_shape->GetTrishapeRuntimeData().vertexCount != a_backup.vertexCount)) {
				return false;
			}
			const auto& dynData = PositionDataOf(a_shape, a_backup);
			return dynData.dynamicData &&
			       dynData.dynamicData == a_backup.dynamicDataPtr &&
			       dynData.dataSize >= static_cast<std::uint32_t>(a_backup.vertexCount) * 16u;
		}

		// Caller holds the shape's spinlock and has checked HasLiveData.
		void CopyDataToBaselineLocked(const void* a_data, DynamicHairBackup& a_backup)
		{
			a_backup.baselineVec4.resize(a_backup.vertexCount);
			std::memcpy(a_backup.baselineVec4.data(), a_data, static_cast<std::size_t>(a_backup.vertexCount) * 16u);
		}

		// Positions only, like HashPositions and DataMatchesFittedLocked: a change to .w alone is not a rewrite.
		[[nodiscard]] bool DataMatchesBaselineXyzLocked(const float* a_floats, const DynamicHairBackup& a_backup)
		{
			if (a_backup.baselineVec4.size() != a_backup.vertexCount) {
				return false;
			}
			constexpr float kTol = 1e-4f;
			for (std::uint32_t i = 0; i < a_backup.vertexCount; ++i) {
				const auto& b = a_backup.baselineVec4[i];
				if (std::abs(a_floats[i * 4 + 0] - b[0]) > kTol ||
				    std::abs(a_floats[i * 4 + 1] - b[1]) > kTol ||
				    std::abs(a_floats[i * 4 + 2] - b[2]) > kTol) {
					return false;
				}
			}
			return true;
		}

		// True when the buffer holds the hair's own rest pose: the game re-sets it during its update on some setups
		// (every frame), and DHH re-fits at render. Not a new DHH fit, so DHP keeps writing.
		[[nodiscard]] bool DataMatchesPristineLocked(const float* a_floats, const DynamicHairBackup& a_backup)
		{
			if (!a_backup.pristineTrusted || a_backup.originalPositions.size() != a_backup.vertexCount) {
				return false;
			}
			constexpr float kTol = 0.02f;
			for (std::uint32_t i = 0; i < a_backup.vertexCount; ++i) {
				const auto& o = a_backup.originalPositions[i];
				if (std::abs(a_floats[i * 4 + 0] - o.x) > kTol ||
				    std::abs(a_floats[i * 4 + 1] - o.y) > kTol ||
				    std::abs(a_floats[i * 4 + 2] - o.z) > kTol) {
					return false;
				}
			}
			return true;
		}

		// True when the buffer holds the fitted pose DHP adopted from DHH (DHH re-applied the same fit).
		[[nodiscard]] bool DataMatchesFittedLocked(const float* a_floats, const DynamicHairBackup& a_backup)
		{
			if (!a_backup.interopActive) {
				return false;
			}
			const auto& fitted = (a_backup.rawDhhFittedSkinPositions.size() == a_backup.vertexCount)
			                         ? a_backup.rawDhhFittedSkinPositions
			                         : a_backup.fittedSkinPositions;
			if (fitted.size() != a_backup.vertexCount) {
				return false;
			}
			constexpr float kTol = 1e-4f;
			for (std::uint32_t i = 0; i < a_backup.vertexCount; ++i) {
				const auto& f = fitted[i];
				if (std::abs(a_floats[i * 4 + 0] - f.x) > kTol ||
				    std::abs(a_floats[i * 4 + 1] - f.y) > kTol ||
				    std::abs(a_floats[i * 4 + 2] - f.z) > kTol) {
					return false;
				}
			}
			return true;
		}

		// Companion mode, static hair: true when DHH put a fit on, changed it or took it off since DHP last took the
		// hair over, and DHP has to hand over. The game itself never writes to a static mesh.
		[[nodiscard]] bool DhhChangedStaticHairLocked(RE::BSTriShape* a_shape, DynamicHairBackup& a_backup, ActorSignals& a_signals)
		{
			const std::uint32_t swaps = a_backup.staticMesh->SwapCount();
			if (swaps == a_backup.adoptedSwaps) {
				return false;
			}
			const auto* floats = static_cast<const float*>(PositionDataOf(a_shape, a_backup).dynamicData);
			const bool  asAdopted = a_backup.interopActive ? DataMatchesFittedLocked(floats, a_backup) : DataMatchesPristineLocked(floats, a_backup);
			if (!asAdopted && !a_signals.foreignTolerated.load(std::memory_order_acquire)) {
				a_signals.foreignPending.store(true, std::memory_order_release);
				return true;
			}
			a_backup.adoptedSwaps = swaps;
			return false;
		}

		// Stock DHH only writes hair it holds a fit on (fit, re-apply); its restores come with a head-slot change,
		// which hands over on its own. Without an adopted fit a rewrite is not DHH's, so it is overwritten.
		[[nodiscard]] bool RewrittenByOthersLocked(RE::BSTriShape* a_shape, const DynamicHairBackup& a_backup, ActorSignals& a_signals, ApplyResult& a_res)
		{
			if (a_backup.staticMesh || !a_backup.interopActive || a_backup.baselineVec4.size() != a_backup.vertexCount) {
				return false;
			}
			auto& dynData = PositionDataOf(a_shape, a_backup);
			RE::BSSpinLockGuard locker(dynData.lock);
			const auto*         floats = static_cast<const float*>(dynData.dynamicData);
			if (HasLiveData(a_shape, a_backup) && !DataMatchesBaselineXyzLocked(floats, a_backup)) {
				if (DataMatchesPristineLocked(floats, a_backup)) {
					// The game put the hair's own pose back; DHH re-fits it at render. Keep writing.
				} else if (DataMatchesFittedLocked(floats, a_backup)) {
					// DHH re-applied the fit DHP adopted: harmless, but counted so the pins can be tightened.
					a_res.dhhReapplied = true;
					a_signals.dhhReapplies.fetch_add(1, std::memory_order_acq_rel);
				} else if (!a_signals.foreignTolerated.load(std::memory_order_acquire)) {
					// Someone (normally DHH re-fitting) rewrote the hair: never overwrite that, hand over instead.
					static std::atomic<std::uint32_t> s_logged{ 0 };
					if (s_logged.fetch_add(1, std::memory_order_relaxed) < 6) {
						std::uint32_t moved = 0;
						float         maxDelta = 0.0f;
						for (std::uint32_t i = 0; i < a_backup.vertexCount; ++i) {
							const auto& b = a_backup.baselineVec4[i];
							const float dx = floats[i * 4 + 0] - b[0];
							const float dy = floats[i * 4 + 1] - b[1];
							const float dz = floats[i * 4 + 2] - b[2];
							const float d = std::sqrt(dx * dx + dy * dy + dz * dz);
							if (d > 1e-4f) {
								++moved;
								maxDelta = (std::max)(maxDelta, d);
							}
						}
						logs::info(
							"[MeshUpdater] '{}' was rewritten by another writer: {}/{} verts moved (max {:.3f})",
							a_backup.shapeName,
							moved,
							a_backup.vertexCount,
							maxDelta);
					}
					a_res.foreignWrite = true;
					a_signals.foreignPending.store(true, std::memory_order_release);
					return true;
				}
			}
			return false;
		}

		// Both meshes are the same hair, vertex for vertex. DHH fits them alike as well unless they lie a little apart.
		[[nodiscard]] bool FittedAlikeLocked(const DynamicHairBackup& a_source, DynamicHairBackup& a_backup)
		{
			auto& known = a_backup.sameFit;
			if (known.source == &a_source && known.sourceFit == a_source.fitSerial && known.fit == a_backup.fitSerial) {
				return known.same;
			}
			known = { &a_source, a_source.fitSerial, a_backup.fitSerial, false };
			const std::size_t n = a_backup.vertexCount;
			if (a_source.fittedSkinPositions.size() != n || a_backup.fittedSkinPositions.size() != n ||
			    a_source.headgearPinWeights.size() != n || a_backup.headgearPinWeights.size() != n) {
				return false;
			}
			constexpr float kTol = 0.05f;
			for (std::size_t v = 0; v < n; ++v) {
				const Math::Vec3 theirs = a_source.fittedSkinPositions[v] - a_source.originalPositions[v];
				const Math::Vec3 ours = a_backup.fittedSkinPositions[v] - a_backup.originalPositions[v];
				if (!((ours - theirs).LengthSq() <= kTol * kTol) || !(std::abs(a_backup.headgearPinWeights[v] - a_source.headgearPinWeights[v]) <= kTol)) {
					return false;
				}
			}
			known.same = true;
			return true;
		}

		// What the hair holds now is what DHP takes over: the next foreign write is measured against it.
		void AdoptCurrentDataLocked(RE::BSTriShape* a_shape, DynamicHairBackup& a_backup)
		{
			if (a_backup.staticMesh) {
				a_backup.staticMesh->Sync(true);
				a_backup.adoptedSwaps = a_backup.staticMesh->SwapCount();
				return;
			}
			auto&               dynData = PositionDataOf(a_shape, a_backup);
			RE::BSSpinLockGuard locker(dynData.lock);
			if (HasLiveData(a_shape, a_backup)) {
				CopyDataToBaselineLocked(dynData.dynamicData, a_backup);
			}
		}

		// The next upload starts from the rest pose: the simulation only rewrites the vertices it moves.
		void ResetLatestToOriginalLocked(DynamicHairBackup& a_backup)
		{
			if (a_backup.latestVec4.size() != a_backup.vertexCount || a_backup.originalPositions.size() != a_backup.vertexCount ||
			    a_backup.originalW.size() != a_backup.vertexCount) {
				return;
			}
			for (std::uint32_t i = 0; i < a_backup.vertexCount; ++i) {
				const auto& o = a_backup.originalPositions[i];
				a_backup.latestVec4[i] = { o.x, o.y, o.z, a_backup.originalW[i] };
			}
		}

		void RefreshFaceNodeIndexLocked()
		{
			g_faceNodeToActor.clear();
			for (const auto& [actorID, state] : g_actorStates) {
				if (state.faceNode && !state.backups.empty()) {
					g_faceNodeToActor.emplace(state.faceNode, actorID);
				}
			}
		}

		void EnsureSkullDistancesLocked(
			DynamicHairBackup&          a_backup,
			const Physics::ColliderSet& a_colliders)
		{
			const auto& a_headCollider = a_colliders.head;
			if (!a_headCollider.valid) {
				return;
			}
			const bool sameHead =
				a_backup.hasSkullCache &&
				(a_backup.cachedHeadCenter - a_headCollider.center).LengthSq() < 1e-4f &&
				(a_backup.cachedHeadRadii - a_headCollider.radii).LengthSq() < 1e-4f &&
				a_backup.restSkullSignedDist.size() == a_backup.vertexCount;
			const bool sameFace = sameHead && a_backup.cachedFace == a_colliders.face;

			if (!sameHead) {
				a_backup.cachedHeadCenter = a_headCollider.center;
				a_backup.cachedHeadRadii = a_headCollider.radii;
				a_backup.restSkullSignedDist.resize(a_backup.vertexCount);
				Math::Vec3 dummyN{};
				for (std::uint32_t v = 0; v < a_backup.vertexCount; ++v) {
					Physics::EvalEllipsoidSignedDist(a_backup.restHeadPositions[v], a_headCollider, a_backup.restSkullSignedDist[v], dummyN);
				}
				a_backup.hasSkullCache = true;
			}
			if (!sameFace) {
				a_backup.cachedFace = a_colliders.face;
				a_backup.restFaceFloor.clear();
				if (a_colliders.face) {
					a_backup.restFaceFloor.reserve(a_backup.vertexCount);
					for (const auto& p : a_backup.restHeadPositions) {
						a_backup.restFaceFloor.push_back(Physics::FaceFloor(p, *a_colliders.face, 0.15f));
					}
				}
			}

			if (a_backup.interopActive &&
			    a_backup.fittedHeadPositions.size() == a_backup.vertexCount &&
			    a_backup.fittedSkullSignedDist.size() != a_backup.vertexCount) {
				a_backup.fittedSkullSignedDist.resize(a_backup.vertexCount);
				Math::Vec3 dummyN{};
				for (std::uint32_t v = 0; v < a_backup.vertexCount; ++v) {
					Physics::EvalEllipsoidSignedDist(a_backup.fittedHeadPositions[v], a_headCollider, a_backup.fittedSkullSignedDist[v], dummyN);
				}
			}
		}

		void RefreshRigidBodyZoneLocked(DynamicHairBackup& a_backup, const Analysis::AnalyzedHairAsset& a_asset)
		{
			if (a_backup.rigidZoneAsset == &a_asset && a_backup.rigidZoneActiveCount == a_asset.activeVertexIndices.size()) {
				return;
			}
			a_backup.rigidZoneAsset = &a_asset;
			a_backup.rigidZoneActiveCount = a_asset.activeVertexIndices.size();
			a_backup.rigidZoneVerts.clear();
			std::vector<std::uint8_t> active(a_backup.vertexCount, 0);
			if (a_backup.strandWrite == DynamicHairBackup::StrandWrite::kOnly) {
				active = a_backup.onStrands;
			} else {
				for (const std::uint32_t v : a_asset.activeVertexIndices) {
					if (v < a_backup.vertexCount) {
						active[v] = 1;
					}
				}
			}
			for (std::uint32_t v = 0; v < a_backup.vertexCount && v < a_backup.restHeadPositions.size(); ++v) {
				// Below the jaw (the Neck sits at z=-7.3; collar lift reaches z_t=+4 plus the 1.5 fade).
				if (!active[v] && a_backup.restHeadPositions[v].z < -1.5f) {
					a_backup.rigidZoneVerts.push_back(v);
				}
			}
		}

		// Before every write: the vertices that strands move are not the ones the guides move, so when one takes over from the other,
		// everything goes back to where it is without physics first.
		void PrepareStrandsLocked(DynamicHairBackup& a_backup, const PlacedVertices* a_placed, bool a_only, bool a_fitted)
		{
			using Write = DynamicHairBackup::StrandWrite;
			const auto before = std::exchange(a_backup.strandWrite, !a_placed ? Write::kNone : a_only ? Write::kOnly : Write::kPartly);
			if (a_backup.strandWrite == Write::kNone && before == Write::kNone) {
				return;
			}
			const auto& rest = a_fitted ? a_backup.fittedSkinPositions : a_backup.originalPositions;
			const auto  putBack = [&](std::uint32_t a_v) {
				auto& latest = a_backup.latestVec4[a_v];
				latest[0] = rest[a_v].x;
				latest[1] = rest[a_v].y;
				latest[2] = rest[a_v].z;
			};
			auto& marks = a_backup.workOnStrands;
			marks.assign(a_placed ? a_backup.vertexCount : 0, 0);
			if (a_placed) {
				for (const auto& moved : a_placed->vertices) {
					marks[moved.vertex] = 1;
				}
			}
			const bool others = marks != a_backup.onStrands;
			a_backup.onStrands.swap(marks);
			if (others || a_backup.strandWrite != before) {
				for (std::uint32_t v = 0; v < a_backup.vertexCount; ++v) {
					putBack(v);
				}
				a_backup.rigidZoneAsset = nullptr;
				a_backup.rigidZoneWritten = false;
			} else if (a_backup.strandWrite == Write::kPartly) {
				for (const auto& moved : a_placed->vertices) {
					putBack(moved.vertex);
				}
			}
		}

		void CalibrateBodyDistancesLocked(
			DynamicHairBackup&          a_backup,
			const Physics::ColliderSet& a_restColliders)
		{
			if (a_backup.vertexCount == 0 || a_backup.restHeadPositions.size() != a_backup.vertexCount) {
				return;
			}
			const Math::Vec3 restTorsoOrigin = a_restColliders.torsoValid
			                                       ? a_restColliders.torsoOrigin
			                                       : (a_restColliders.capsules[0].valid
			                                              ? ((a_restColliders.capsules[0].a + a_restColliders.capsules[0].b) * 0.5f)
			                                              : Math::Vec3{ 0.0f, -1.1f, -7.3f });
			const Math::Vec3 restTorsoFwd = a_restColliders.torsoValid
			                                    ? a_restColliders.torsoFwd
			                                    : Math::Vec3{ 0.0f, 1.0f, 0.0f };

			auto smoothRamp = [](float a_edge0, float a_edge1, float a_x) noexcept {
				const float t = std::clamp((a_x - a_edge0) / (a_edge1 - a_edge0), 0.0f, 1.0f);
				return t * t * (3.0f - 2.0f * t);
			};

			a_backup.restBodySDCenti.resize(a_backup.vertexCount);
			a_backup.restVertSideStrength.resize(a_backup.vertexCount);
			a_backup.restVertTorsoFwd.resize(a_backup.vertexCount);
			a_backup.restTorsoSurfSD.assign(a_backup.vertexCount, 0.0f);

			Math::Vec3 dummyN{};
			for (std::uint32_t v = 0; v < a_backup.vertexCount; ++v) {
				const Math::Vec3& p = a_backup.restHeadPositions[v];
				const float       frontW = smoothRamp(1.5f, 4.5f, p.y);
				const float       backW = smoothRamp(-1.0f, -4.0f, p.y);
				a_backup.restVertSideStrength[v] = frontW - backW;
				a_backup.restVertTorsoFwd[v] = (p - restTorsoOrigin).Dot(restTorsoFwd);

				if (a_restColliders.torsoSurface.valid && a_restColliders.torsoValid) {
					float tsd = 0.0f;
					if (Physics::EvalTorsoSurfaceSignedDist(p, a_restColliders, tsd, dummyN)) {
						a_backup.restTorsoSurfSD[v] = tsd;
					}
				}

				auto& row = a_backup.restBodySDCenti[v];
				for (std::size_t c = 0; c < Physics::ColliderSet::kMaxCapsules; ++c) {
					if (a_restColliders.capsules[c].valid) {
						float sd = 100.0f;
						Physics::EvalCapsuleSignedDist(p, a_restColliders.capsules[c], sd, dummyN);
						const auto centi = std::clamp(std::llround(sd * 100.0f), -32000LL, 32000LL);
						row[c] = static_cast<std::int16_t>(centi);
					} else {
						row[c] = 32000;
					}
				}
			}
			a_backup.hasBodyCache = true;
			a_backup.sideSmoothAsset = nullptr;
		}

		// Smooths restVertSideStrength along mesh edges in/near the body zone once per asset so connected
		// hair cards never split across a hard front/back side threshold.
		void EnsureSmoothedSideStrengthLocked(
			DynamicHairBackup&                 a_backup,
			const Analysis::AnalyzedHairAsset& a_asset)
		{
			if (!a_backup.hasBodyCache || a_backup.sideSmoothAsset == &a_asset ||
			    a_asset.meshEdges.empty() || a_backup.restVertSideStrength.size() != a_backup.vertexCount ||
			    a_backup.restHeadPositions.size() != a_backup.vertexCount) {
				return;
			}
			a_backup.sideSmoothAsset = &a_asset;
			const std::size_t         n = a_backup.vertexCount;
			std::vector<float>        sum(n, 0.0f);
			std::vector<float>        wSum(n, 0.0f);
			constexpr int             kPasses = 8;
			for (int pass = 0; pass < kPasses; ++pass) {
				for (std::size_t i = 0; i < n; ++i) {
					sum[i] = a_backup.restVertSideStrength[i] * 2.0f;
					wSum[i] = 2.0f;
				}
				for (const auto& e : a_asset.meshEdges) {
					if (e.u >= n || e.v >= n) {
						continue;
					}
					const float su = a_backup.restVertSideStrength[e.u];
					const float sv = a_backup.restVertSideStrength[e.v];
					sum[e.u] += sv;
					wSum[e.u] += 1.0f;
					sum[e.v] += su;
					wSum[e.v] += 1.0f;
				}
				for (std::size_t i = 0; i < n; ++i) {
					if (a_backup.restHeadPositions[i].z < 4.0f && wSum[i] > 0.0f) {
						a_backup.restVertSideStrength[i] = std::clamp(sum[i] / wSum[i], -1.0f, 1.0f);
					}
				}
			}
		}

		void RestoreBoundsLocked(RE::BSTriShape* a_shape, DynamicHairBackup& a_backup)
		{
			if (!a_shape || !a_backup.boundPadded) {
				return;
			}
			a_shape->GetModelData().modelBound.radius = a_backup.originalBoundRadius;
			if (a_backup.hasOriginalVRBound) {
				if (auto* vrBox = a_shape->GetVRModelBoundBox()) {
					vrBox->halfExtents = a_backup.originalVRHalfExtents;
				}
			}
			a_backup.boundPadded = false;
		}

		void PadBoundsIfNeededLocked(
			RE::BSTriShape*        a_shape,
			DynamicHairBackup&     a_backup,
			Analysis::HairRegime   a_regime)
		{
			if (!a_shape || a_backup.boundPadded) {
				return;
			}
			const float pad = (a_regime == Analysis::HairRegime::kLongRegion ||
			                   a_regime == Analysis::HairRegime::kCompanionInherited)
			                      ? 28.0f
			                      : 14.0f;
			a_shape->GetModelData().modelBound.radius = a_backup.originalBoundRadius + pad;
			if (a_backup.hasOriginalVRBound) {
				if (auto* vrBox = a_shape->GetVRModelBoundBox()) {
					vrBox->halfExtents.x = a_backup.originalVRHalfExtents.x + pad;
					vrBox->halfExtents.y = a_backup.originalVRHalfExtents.y + pad;
					vrBox->halfExtents.z = a_backup.originalVRHalfExtents.z + pad;
				}
			}
			a_backup.boundPadded = true;
		}

		void RestoreActorShapesLocked(ActorMeshState& a_state)
		{
			for (auto& [shapePtr, backup] : a_state.backups) {
				if (!backup.shapeRef || backup.shapeRef.get() != shapePtr) {
					continue;
				}
				auto* shape = const_cast<RE::BSTriShape*>(shapePtr);
				RestoreBoundsLocked(shape, backup);

				if (backup.staticMesh) {
					// Back to what is under DHP's pose: the authored mesh, or DHH's fit while that is on.
					backup.staticMesh->Restore();
					ResetLatestToOriginalLocked(backup);
					backup.isModified = false;
					backup.hasActiveSimulation = false;
					continue;
				}

				if (!backup.isModified) {
					backup.hasActiveSimulation = false;
					continue;
				}

				const auto vertCount = shape->GetTrishapeRuntimeData().vertexCount;
				auto&      dynData = PositionDataOf(shape, backup);
				if (vertCount != backup.vertexCount) {
					continue;
				}

				if (!backup.pristineTrusted) {
					// Companion mode: the captured "original" may be a DHH fit. Never write it back; DHH restores
					// its own originals and DHP re-reads the hair once it settles. Keep baselineVec4 intact so
					// ResolvePristineAfterYield still sees restores that already landed before yield began.
					RE::BSSpinLockGuard locker(dynData.lock);
					if (HasLiveData(shape, backup)) {
						const auto* floats = static_cast<const float*>(dynData.dynamicData);
						for (std::uint32_t i = 0; i < vertCount && i < backup.latestVec4.size(); ++i) {
							backup.latestVec4[i] = { floats[i * 4 + 0], floats[i * 4 + 1], floats[i * 4 + 2], floats[i * 4 + 3] };
						}
						backup.strandWrite = DynamicHairBackup::StrandWrite::kNone;
					}
					backup.isModified = false;
					backup.hasActiveSimulation = false;
					continue;
				}

				RE::BSSpinLockGuard locker(dynData.lock);
				if (dynData.dynamicData &&
				    dynData.dynamicData == backup.dynamicDataPtr &&
				    dynData.dataSize >= static_cast<std::uint32_t>(vertCount) * 16u) {
					auto* floats = static_cast<float*>(dynData.dynamicData);
					for (std::uint32_t i = 0; i < vertCount; ++i) {
						floats[i * 4 + 0] = backup.originalPositions[i].x;
						floats[i * 4 + 1] = backup.originalPositions[i].y;
						floats[i * 4 + 2] = backup.originalPositions[i].z;
						// Strictly preserve floats[i * 4 + 3] (.w)
						if (i < backup.latestVec4.size()) {
							backup.latestVec4[i][0] = backup.originalPositions[i].x;
							backup.latestVec4[i][1] = backup.originalPositions[i].y;
							backup.latestVec4[i][2] = backup.originalPositions[i].z;
							backup.latestVec4[i][3] = backup.originalW[i];
						}
					}
					dynData.frameCount = 0;
					backup.isModified = false;
					backup.hasActiveSimulation = false;
					CopyDataToBaselineLocked(dynData.dynamicData, backup);
				}
			}
		}

		// Reads bone names: only for a shape that discovery just accepted in this call, so every bone is a live node
		// of the actor (see LiveNodeSet.h).
		void ExtractSkinWeights(RE::BSTriShape* a_shape, DynamicHairBackup& a_backup)
		{
			a_backup.skinWeights.clear();
			a_backup.boneSkinToBone.clear();
			a_backup.headBoneIndex = 0;
			a_backup.hasMultiBoneWeights = false;

			const auto* skinInst = a_shape ? a_shape->GetGeometryRuntimeData().skinInstance.get() : nullptr;
			const auto* skinData = skinInst ? skinInst->skinData.get() : nullptr;
			if (!skinInst || !skinData || !skinInst->bones) {
				return;
			}

			const std::uint32_t boneCount = (std::min)(skinData->GetBoneCount(), 1024u);
			if (boneCount == 0) {
				return;
			}

			a_backup.boneSkinToBone.resize(boneCount);
			for (std::uint32_t b = 0; b < boneCount; ++b) {
				a_backup.boneSkinToBone[b] = skinData->GetBoneDataSkinToBone(b);
				const auto* bone = skinInst->bones[b];
				if (bone && bone->name == "NPC Head [Head]") {
					a_backup.headBoneIndex = b;
				}
			}

			const std::uint32_t n = a_backup.vertexCount;
			a_backup.skinWeights.resize(n);

			auto addWeight = [&](std::uint32_t a_v, std::uint16_t a_boneIdx, float a_w) {
				if (a_v >= n || a_boneIdx >= boneCount || a_w <= 1e-4f) {
					return;
				}
				auto& sw = a_backup.skinWeights[a_v];
				for (std::uint8_t k = 0; k < sw.count; ++k) {
					if (sw.boneIdx[k] == a_boneIdx) {
						sw.weight[k] += a_w;
						return;
					}
				}
				if (sw.count < 4) {
					sw.boneIdx[sw.count] = a_boneIdx;
					sw.weight[sw.count] = a_w;
					++sw.count;
					return;
				}
				std::uint8_t minK = 0;
				for (std::uint8_t k = 1; k < 4; ++k) {
					if (sw.weight[k] < sw.weight[minK]) {
						minK = k;
					}
				}
				if (a_w > sw.weight[minK]) {
					sw.boneIdx[minK] = a_boneIdx;
					sw.weight[minK] = a_w;
				}
			};

			bool anyExtracted = false;
			for (std::uint32_t b = 0; b < boneCount; ++b) {
				const auto*         vd = skinData->GetBoneDataBoneVertData(b);
				const std::uint16_t bv = skinData->GetBoneDataVerts(b);
				if (!vd || bv == 0) {
					continue;
				}
				anyExtracted = true;
				for (std::uint16_t k = 0; k < bv; ++k) {
					addWeight(vd[k].vert, static_cast<std::uint16_t>(b), vd[k].weight);
				}
			}

			if (!anyExtracted) {
				const auto* skinPart = skinInst->skinPartition.get();
				if (skinPart && skinPart->partitions.data() && skinPart->numPartitions > 0) {
					const auto*         parts = skinPart->partitions.data();
					const std::uint32_t numParts = (std::min)(skinPart->numPartitions, 256u);
					for (std::uint32_t p = 0; p < numParts; ++p) {
						const auto& part = parts[p];
						if (!part.weights || !part.bones || part.bonesPerVertex == 0 || part.vertices == 0) {
							continue;
						}
						const std::uint16_t bpp = part.bonesPerVertex;
						for (std::uint16_t pv = 0; pv < part.vertices; ++pv) {
							const std::uint32_t vIdx = part.vertexMap ? part.vertexMap[pv] : pv;
							if (vIdx >= n) {
								continue;
							}
							for (std::uint16_t k = 0; k < bpp; ++k) {
								const std::size_t   off = static_cast<std::size_t>(pv) * bpp + k;
								const float         w = part.weights[off];
								const std::uint16_t b = part.bones[off];
								if (w > 1e-4f && b < boneCount) {
									addWeight(vIdx, b, w);
									anyExtracted = true;
								}
							}
						}
					}
				}
			}

			if (StaticHair::Source source; !anyExtracted && a_backup.staticMesh && !StaticHair::ReadSource(*a_shape, source)) {
				// Some static meshes carry their weights in the vertices only.
				std::vector<StaticHair::VertexWeights> weights;
				if (source.layout.vertexCount == n &&
				    StaticHair::ReadVertexWeights(source.layout, source.vertices, source.skinOffset, boneCount, weights)) {
					for (std::uint32_t v = 0; v < n; ++v) {
						for (std::size_t k = 0; k < 4; ++k) {
							addWeight(v, weights[v].bone[k], weights[v].weight[k]);
						}
					}
				}
			}

			for (std::uint32_t v = 0; v < n; ++v) {
				auto& sw = a_backup.skinWeights[v];
				float sum = 0.0f;
				for (std::uint8_t k = 0; k < sw.count; ++k) {
					sum += sw.weight[k];
					if (sw.boneIdx[k] != a_backup.headBoneIndex) {
						sw.hasNonHead = true;
						a_backup.hasMultiBoneWeights = true;
					}
				}
				if (sum > 1e-5f) {
					const float inv = 1.0f / sum;
					for (std::uint8_t k = 0; k < sw.count; ++k) {
						sw.weight[k] *= inv;
					}
				} else {
					sw.count = 1;
					sw.boneIdx[0] = static_cast<std::uint16_t>(a_backup.headBoneIndex);
					sw.weight[0] = 1.0f;
					sw.hasNonHead = false;
				}
			}
		}

		// Per-vertex loop results, merged across worker chunks.
		struct VertexLoopResult
		{
			float         maxDispSq{ 0.0f };
			std::uint32_t maxIdx{ 0 };
			std::uint32_t pinned{ 0 };
			std::uint32_t simulated{ 0 };
			bool          anyBodyHit{ false };

			void Track(float a_dSq, std::uint32_t a_v) noexcept
			{
				if (a_dSq > maxDispSq) {
					maxDispSq = a_dSq;
					maxIdx = a_v;
				}
			}
		};

		// Runs a_fn(i, result) for i in [0, a_count). Hair with a thousand or more vertices to place is split into
		// chunks across cores (each vertex is independent and only writes its own slots); below that, dispatch
		// costs about as much as it saves, so small hair stays on the calling thread.
		template <class Fn>
		VertexLoopResult ParallelVertexLoop(std::size_t a_count, Fn&& a_fn)
		{
			constexpr std::size_t kSerialBelow = 1024;
			constexpr std::size_t kChunk = 256;
			VertexLoopResult      total;
			if (a_count < kSerialBelow) {
				for (std::size_t i = 0; i < a_count; ++i) {
					a_fn(i, total);
				}
				return total;
			}
			const std::size_t             chunks = (a_count + kChunk - 1) / kChunk;
			std::vector<VertexLoopResult> parts(chunks);
			std::vector<std::size_t>      ids(chunks);
			std::iota(ids.begin(), ids.end(), std::size_t{ 0 });
			std::for_each(std::execution::par, ids.begin(), ids.end(), [&](std::size_t a_c) {
				auto&             r = parts[a_c];
				const std::size_t end = (std::min)(a_count, (a_c + 1) * kChunk);
				for (std::size_t i = a_c * kChunk; i < end; ++i) {
					a_fn(i, r);
				}
			});
			for (const auto& r : parts) {
				total.Track(r.maxDispSq, r.maxIdx);
				total.pinned += r.pinned;
				total.simulated += r.simulated;
				total.anyBodyHit = total.anyBodyHit || r.anyBodyHit;
			}
			return total;
		}

		[[nodiscard]] bool SameTransform(const Math::Transform& a_a, const Math::Transform& a_b) noexcept
		{
			if (std::abs(a_a.scale - a_b.scale) > 1e-4f || (a_a.pos - a_b.pos).LengthSq() > 1e-6f) {
				return false;
			}
			for (int r = 0; r < 3; ++r) {
				for (int c = 0; c < 3; ++c) {
					if (std::abs(a_a.rot.m[r][c] - a_b.rot.m[r][c]) > 1e-4f) {
						return false;
					}
				}
			}
			return true;
		}

		[[nodiscard]] Math::Vec3 EvalGuideSkinning(
			const Math::Vec3&                             a_restHead,
			const Analysis::VertexBinding&                a_b,
			const std::vector<Physics::SegmentTransform>& a_segTransforms,
			const std::vector<std::uint32_t>&             a_chainSegOffsets) noexcept
		{
			if (a_b.influenceCount == 0) {
				return a_restHead;
			}
			Math::Vec3 accum{};
			float      wSum = 0.0f;
			for (std::uint8_t k = 0; k < a_b.influenceCount; ++k) {
				const std::uint16_t cid = a_b.chainIdx[k];
				const float         w = a_b.weight[k];
				if (cid >= a_chainSegOffsets.size() || w <= 1e-5f) {
					continue;
				}
				const std::uint32_t tIdx = a_chainSegOffsets[cid] + a_b.segIdx[k];
				if (tIdx >= a_segTransforms.size()) {
					continue;
				}
				accum += a_segTransforms[tIdx].TransformPoint(a_restHead) * w;
				wSum += w;
			}
			return (wSum > 1e-5f) ? (accum * (1.0f / wSum)) : a_restHead;
		}
	}

	bool CaptureBackup(
		RE::FormID             a_actorID,
		RE::BSFaceGenNiNode*   a_faceNode,
		RE::BSTriShape*        a_shape,
		const RE::NiTransform& a_skinToHeadBone,
		bool                   a_trustAsPristine,
		bool*                  a_outCreated)
	{
		if (a_outCreated) {
			*a_outCreated = false;
		}
		if (a_actorID == 0 || !a_shape) {
			return false;
		}

		const bool        isStatic = !a_shape->AsDynamicTriShape();
		const std::string name = SafeStr(a_shape->name.c_str());

		std::unique_lock lock(g_meshMutex);
		auto&            state = g_actorStates[a_actorID];
		state.faceNode = a_faceNode;

		if (auto it = state.backups.find(a_shape); it != state.backups.end()) {
			RE::BSSpinLockGuard locker(PositionDataOf(a_shape, it->second).lock);
			if (HasLiveData(a_shape, it->second) && it->second.shapeName == name) {
				it->second.shapeRef.reset(a_shape);
				it->second.skinToHeadBone = a_skinToHeadBone;
				it->second.skinToHead = Math::FromNi(a_skinToHeadBone);
				it->second.headToSkin = it->second.skinToHead.Inverse();
				RefreshFaceNodeIndexLocked();
				return true;
			}
		}

		DynamicHairBackup backup;
		if (isStatic) {
			backup.staticMesh = StaticHair::Mesh::Open(*a_shape);
			if (!backup.staticMesh) {
				return false;
			}
		}
		auto&      dynData = PositionDataOf(a_shape, backup);
		const auto vertCount = isStatic ? dynData.dataSize / 16u : static_cast<std::uint32_t>(a_shape->GetTrishapeRuntimeData().vertexCount);
		if (vertCount == 0) {
			return false;
		}
		backup.shapeName = name;
		backup.shapeRef.reset(a_shape);
		backup.vertexCount = vertCount;
		backup.skinToHeadBone = a_skinToHeadBone;
		backup.skinToHead = Math::FromNi(a_skinToHeadBone);
		backup.headToSkin = backup.skinToHead.Inverse();
		backup.originalBoundRadius = a_shape->GetModelData().modelBound.radius;
		if (const auto* vrBox = a_shape->GetVRModelBoundBox()) {
			backup.hasOriginalVRBound = true;
			backup.originalVRHalfExtents = vrBox->halfExtents;
		}

		bool captured = false;
		{
			RE::BSSpinLockGuard locker(dynData.lock);
			if (dynData.dynamicData &&
			    dynData.dataSize >= vertCount * 16u &&
			    (dynData.dataSize / vertCount) == 16u) {
				backup.dynamicDataPtr = dynData.dynamicData;
				backup.originalPositions.resize(vertCount);
				backup.restHeadPositions.resize(vertCount);
				backup.originalW.resize(vertCount);
				backup.latestVec4.resize(vertCount);
				const auto* floats = static_cast<const float*>(dynData.dynamicData);
				for (std::uint32_t i = 0; i < vertCount; ++i) {
					const float x = floats[i * 4 + 0];
					const float y = floats[i * 4 + 1];
					const float z = floats[i * 4 + 2];
					const float w = floats[i * 4 + 3];
					backup.originalPositions[i] = { x, y, z };
					backup.restHeadPositions[i] = backup.skinToHead.ApplyPoint({ x, y, z });
					backup.originalW[i] = w;
					backup.latestVec4[i] = { x, y, z, w };
				}
				CopyDataToBaselineLocked(dynData.dynamicData, backup);
				captured = true;
			}
		}

		if (!captured) {
			return false;
		}

		// A static mesh is read as the game loaded it from its file, which DHH never changes.
		backup.pristineTrusted = a_trustAsPristine || isStatic;
		backup.everWritten = false;
		if (!backup.pristineTrusted) {
			logs::info(
				"[MeshUpdater] Actor 0x{:08X} '{}': captured while Dynamic Helmet Hair fits it; rest pose marked unconfirmed",
				a_actorID,
				name);
		}

		ExtractSkinWeights(a_shape, backup);
		state.backups.insert_or_assign(a_shape, std::move(backup));
		RefreshFaceNodeIndexLocked();
		if (a_outCreated) {
			*a_outCreated = true;
		}
		return true;
	}

	bool TryGetOriginalPositions(
		RE::FormID                   a_actorID,
		const RE::BSTriShape*        a_shape,
		const void*                  a_expectedDynamicDataPtr,
		std::vector<Math::Vec3>&     a_outPositions)
	{
		if (a_actorID == 0 || !a_shape) {
			return false;
		}
		std::shared_lock lock(g_meshMutex);
		const auto       aIt = g_actorStates.find(a_actorID);
		if (aIt == g_actorStates.end()) {
			return false;
		}
		const auto bIt = aIt->second.backups.find(a_shape);
		if (bIt == aIt->second.backups.end() || bIt->second.originalPositions.empty()) {
			return false;
		}
		if (a_expectedDynamicDataPtr && bIt->second.dynamicDataPtr != a_expectedDynamicDataPtr) {
			return false;
		}
		a_outPositions = bIt->second.originalPositions;
		return true;
	}

	bool TryGetRestHeadPositions(
		RE::FormID                   a_actorID,
		const RE::BSTriShape*        a_shape,
		std::vector<Math::Vec3>&     a_outHeadPositions)
	{
		if (a_actorID == 0 || !a_shape) {
			return false;
		}
		std::shared_lock lock(g_meshMutex);
		const auto       aIt = g_actorStates.find(a_actorID);
		if (aIt == g_actorStates.end()) {
			return false;
		}
		const auto bIt = aIt->second.backups.find(a_shape);
		if (bIt == aIt->second.backups.end() || bIt->second.restHeadPositions.empty()) {
			return false;
		}
		a_outHeadPositions = bIt->second.restHeadPositions;
		return true;
	}

	bool SetInteropOverride(
		RE::FormID                     a_actorID,
		const RE::BSTriShape*          a_shape,
		const std::vector<Math::Vec3>& a_fittedHeadPositions,
		const std::vector<Math::Vec3>& a_fittedSkinPositions,
		const std::vector<float>&      a_headgearPinWeights,
		bool                           a_isHoodMode,
		const std::vector<Math::Vec3>* a_rawDhhSkinPositions,
		DhhCompat::Core::HelmetWall    a_helmet)
	{
		if (a_actorID == 0 || !a_shape) {
			return false;
		}
		std::unique_lock lock(g_meshMutex);
		const auto       aIt = g_actorStates.find(a_actorID);
		if (aIt == g_actorStates.end()) {
			return false;
		}
		const auto bIt = aIt->second.backups.find(a_shape);
		if (bIt == aIt->second.backups.end()) {
			return false;
		}
		auto& backup = bIt->second;
		if (a_fittedHeadPositions.size() != backup.vertexCount ||
		    a_headgearPinWeights.size() != backup.vertexCount) {
			return false;
		}

		backup.interopActive = true;
		backup.interopIsHoodMode = a_isHoodMode;
		backup.fitSerial = ++g_lastFitSerial;
		backup.fittedHeadPositions = a_fittedHeadPositions;
		if (a_fittedSkinPositions.size() == backup.vertexCount) {
			backup.fittedSkinPositions = a_fittedSkinPositions;
		} else {
			backup.fittedSkinPositions.resize(backup.vertexCount);
			for (std::uint32_t v = 0; v < backup.vertexCount; ++v) {
				backup.fittedSkinPositions[v] = backup.headToSkin.ApplyPoint(a_fittedHeadPositions[v]);
			}
		}
		if (a_rawDhhSkinPositions && a_rawDhhSkinPositions->size() == backup.vertexCount) {
			backup.rawDhhFittedSkinPositions = *a_rawDhhSkinPositions;
		} else {
			backup.rawDhhFittedSkinPositions = backup.fittedSkinPositions;
		}
		backup.headgearPinWeights = a_headgearPinWeights;
		backup.helmetWall = std::move(a_helmet);
		backup.helmetRoom.assign(backup.vertexCount, -1.0f);
		if (backup.helmetWall.helmet) {
			(void)ParallelVertexLoop(backup.vertexCount, [&](std::size_t a_v, VertexLoopResult&) {
				if (a_headgearPinWeights[a_v] < 0.999f) {
					backup.helmetRoom[a_v] = backup.helmetWall.Room(a_fittedHeadPositions[a_v]);
				}
			});
		}
		backup.fittedSkullSignedDist.clear();
		backup.strandWrite = DynamicHairBackup::StrandWrite::kNone;  // what no strand moves goes to the new fit with the next write
		return true;
	}

	bool TryGetFit(
		RE::FormID                   a_actorID,
		const RE::BSTriShape*        a_shape,
		std::vector<Math::Vec3>&     a_outHeadPositions,
		std::vector<float>&          a_outPinWeights)
	{
		std::shared_lock lock(g_meshMutex);
		const auto       aIt = g_actorStates.find(a_actorID);
		if (aIt == g_actorStates.end()) {
			return false;
		}
		const auto bIt = aIt->second.backups.find(a_shape);
		if (bIt == aIt->second.backups.end() || !bIt->second.interopActive) {
			return false;
		}
		a_outHeadPositions = bIt->second.fittedHeadPositions;
		a_outPinWeights = bIt->second.headgearPinWeights;
		return true;
	}

	void ClearInteropOverride(RE::FormID a_actorID)
	{
		if (a_actorID == 0) {
			return;
		}
		std::unique_lock lock(g_meshMutex);
		const auto       aIt = g_actorStates.find(a_actorID);
		if (aIt == g_actorStates.end()) {
			return;
		}
		for (auto& [_, backup] : aIt->second.backups) {
			if (backup.interopActive) {
				ResetLatestToOriginalLocked(backup);  // drops the fitted pose
			}
			backup.interopActive = false;
			backup.interopIsHoodMode = false;
			backup.fittedHeadPositions.clear();
			backup.fittedSkinPositions.clear();
			backup.rawDhhFittedSkinPositions.clear();
			backup.headgearPinWeights.clear();
			backup.helmetWall = {};
			backup.helmetRoom.clear();
			backup.fittedSkullSignedDist.clear();
			backup.interopPinnedVerts = 0;
			backup.interopSimulatedVerts = 0;
		}
	}

	void CalibrateActorBodyRest(
		RE::FormID                  a_actorID,
		const Physics::ColliderSet& a_neutralRestColliders,
		bool                        a_forceRecalibrate)
	{
		if (a_actorID == 0) {
			return;
		}
		std::unique_lock lock(g_meshMutex);
		const auto       aIt = g_actorStates.find(a_actorID);
		if (aIt == g_actorStates.end()) {
			return;
		}
		for (auto& [_, backup] : aIt->second.backups) {
			if (a_forceRecalibrate || !backup.hasBodyCache || backup.restBodySDCenti.size() != backup.vertexCount) {
				CalibrateBodyDistancesLocked(backup, a_neutralRestColliders);
			}
		}
	}

	ApplyResult ApplySimulatedPose(
		RE::FormID                                    a_actorID,
		RE::BSTriShape*                               a_shape,
		const Analysis::AnalyzedHairAsset&            a_asset,
		const std::vector<Physics::SegmentTransform>& a_segTransforms,
		const std::vector<std::uint32_t>&             a_chainSegOffsets,
		const RE::NiTransform&                        a_invHeadWorld,
		const Physics::ColliderSet&                   a_colliders,
		bool                                          a_enableCollisions,
		bool                                          a_enableMultiBoneComp,
		float                                         a_collisionMargin,
		const PlacedVertices*                         a_placed)
	{
		ApplyResult res;
		if (a_actorID == 0 || !a_shape || a_asset.bindings.empty()) {
			return res;
		}

		std::unique_lock lock(g_meshMutex);
		const auto       aIt = g_actorStates.find(a_actorID);
		if (aIt == g_actorStates.end()) {
			res.missingBackup = true;
			return res;
		}
		const auto bIt = aIt->second.backups.find(a_shape);
		if (bIt == aIt->second.backups.end()) {
			res.missingBackup = true;
			return res;
		}
		auto& backup = bIt->second;
		if (a_placed && a_placed->of != backup.vertexCount) {
			return res;
		}
		using PhaseClock = std::chrono::steady_clock;
		const auto phaseMs = [](PhaseClock::time_point a_from) noexcept {
			return std::chrono::duration<float, std::milli>(PhaseClock::now() - a_from).count();
		};
		if (backup.vertexCount == 0 ||
		    backup.vertexCount != a_asset.bindings.size() ||
		    backup.latestVec4.size() != backup.vertexCount) {
			return res;
		}

		auto& dynData = PositionDataOf(a_shape, backup);
		if (!dynData.dynamicData || dynData.dynamicData != backup.dynamicDataPtr) {
			res.pointerMismatch = true;
			return res;
		}

		ActorSignals* signals = FindSignalsLocked(a_actorID);
		if (signals && signals->writeSuspended.load(std::memory_order_acquire)) {
			res.suspended = true;
			return res;
		}
		const bool companionMode = signals && signals->companionMode.load(std::memory_order_acquire);
		if (backup.staticMesh) {
			if (!backup.staticMesh->Sync(false)) {
				res.suspended = true;
				return res;
			}
			if (companionMode && DhhChangedStaticHairLocked(a_shape, backup, *signals)) {
				res.foreignWrite = true;
				return res;
			}
		}
		if (companionMode && RewrittenByOthersLocked(a_shape, backup, *signals, res)) {
			return res;
		}

		EnsureSkullDistancesLocked(backup, a_colliders);
		if (a_enableCollisions && (!backup.hasBodyCache || backup.restBodySDCenti.size() != backup.vertexCount)) {
			CalibrateBodyDistancesLocked(backup, a_colliders);
		}

		const float vertSurfMargin = std::clamp(a_collisionMargin * 1.00f + 0.05f, 0.32f, 0.95f);
		// Walking moves the body under the hair from one frame to the next: back hair gets that much more room,
		// rising at once and easing off over ~0.3 s, so standing still adds nothing.
		{
			const Physics::TorsoFrame torsoNow = Physics::TorsoFrameOf(a_colliders);
			backup.walkMargin = (std::max)(Physics::TorsoBackMotion(backup.prevTorsoFrame, torsoNow), backup.walkMargin * 0.85f);
			backup.prevTorsoFrame = torsoNow;
		}
		const float vertFittedCapMargin = std::clamp(a_collisionMargin * 0.50f, 0.16f, 0.55f);
		const float vertParamMargin = std::clamp(a_collisionMargin, 0.25f, 0.95f);
		const bool  hasTorsoSurface = a_enableCollisions && a_colliders.torsoValid && a_colliders.torsoSurface.valid;

		struct CapsuleBounds
		{
			bool       active{ false };
			float      minX{ 0.0f }, maxX{ 0.0f };
			float      minY{ 0.0f }, maxY{ 0.0f };
			float      minZ{ 0.0f }, maxZ{ 0.0f };
			Math::Vec3 a{};
			Math::Vec3 ab{};
			float      invLenSq{ 0.0f };
			float      reachSq{ 0.0f };  // no push from this capsule reaches a point farther than this from its axis
		};
		std::array<CapsuleBounds, Physics::ColliderSet::kMaxCapsules> capBounds{};
		std::array<std::uint8_t, Physics::ColliderSet::kMaxCapsules>  capList{};
		std::size_t                                                   capCount = 0;
		CapsuleBounds                                                 capUnion{};
		bool                                                          anyBodyCapsule = false;
		if (a_enableCollisions) {
			for (std::size_t c = 0; c < Physics::ColliderSet::kMaxCapsules; ++c) {
				const auto& cap = a_colliders.capsules[c];
				if (!cap.valid) {
					continue;
				}
				const float pad = cap.radius + (cap.isFitted ? vertFittedCapMargin : vertParamMargin) + 0.15f;
				// The largest floor the loop below can hand this capsule (fitted: up to the fitted margin; parametric
				// next to the exact torso: at most 0; parametric alone: up to the parametric margin).
				const float      maxFloor = cap.isFitted ? vertFittedCapMargin : (hasTorsoSurface ? 0.0f : vertParamMargin);
				const float      reach = cap.radius + (std::max)(maxFloor, 0.0f) + 0.01f;
				const Math::Vec3 ab = cap.b - cap.a;
				const float      abSq = ab.LengthSq();
				capBounds[c] = {
					true,
					(std::min)(cap.a.x, cap.b.x) - pad, (std::max)(cap.a.x, cap.b.x) + pad,
					(std::min)(cap.a.y, cap.b.y) - pad, (std::max)(cap.a.y, cap.b.y) + pad,
					(std::min)(cap.a.z, cap.b.z) - pad, (std::max)(cap.a.z, cap.b.z) + pad,
					cap.a,
					ab,
					(abSq < 1e-8f) ? 0.0f : (1.0f / abSq),
					reach * reach
				};
				const auto& cb = capBounds[c];
				if (!anyBodyCapsule) {
					capUnion = cb;
				} else {
					capUnion.minX = (std::min)(capUnion.minX, cb.minX);
					capUnion.maxX = (std::max)(capUnion.maxX, cb.maxX);
					capUnion.minY = (std::min)(capUnion.minY, cb.minY);
					capUnion.maxY = (std::max)(capUnion.maxY, cb.maxY);
					capUnion.minZ = (std::min)(capUnion.minZ, cb.minZ);
					capUnion.maxZ = (std::max)(capUnion.maxZ, cb.maxZ);
				}
				capList[capCount++] = static_cast<std::uint8_t>(c);
				anyBodyCapsule = true;
			}
		}

		const bool hasTorsoFrame = a_colliders.torsoValid || a_colliders.capsules[0].valid || a_colliders.capsules[1].valid;
		const Math::Vec3 liveTorsoOrigin = a_colliders.torsoValid
		                                       ? a_colliders.torsoOrigin
		                                       : (a_colliders.capsules[0].valid
		                                              ? ((a_colliders.capsules[0].a + a_colliders.capsules[0].b) * 0.5f)
		                                              : Math::Vec3{ 0.0f, -1.1f, -7.3f });
		const Math::Vec3 liveTorsoFwd = a_colliders.torsoValid
		                                    ? a_colliders.torsoFwd
		                                    : Math::Vec3{ 0.0f, 1.0f, 0.0f };
		const Math::Vec3 liveTorsoRight = a_colliders.torsoValid
		                                      ? a_colliders.torsoRight
		                                      : Math::Vec3{ 1.0f, 0.0f, 0.0f };
		const Math::Vec3 liveTorsoUp = a_colliders.torsoValid
		                                   ? a_colliders.torsoUp
		                                   : Math::Vec3{ 0.0f, 0.0f, 1.0f };

		if (backup.hasBodyCache) {
			EnsureSmoothedSideStrengthLocked(backup, a_asset);
		}

		// Compute per-bone live head-space 3x4 affine transforms for multi-bone compensation
		std::vector<Math::Mat3> boneLin;
		std::vector<Math::Vec3> boneTrans;
		bool                    useMultiBone = false;

		if (a_enableMultiBoneComp && backup.hasMultiBoneWeights && !backup.boneSkinToBone.empty()) {
			const auto* skinInst = a_shape->GetGeometryRuntimeData().skinInstance.get();
			if (skinInst && skinInst->bones) {
				const std::size_t bc = backup.boneSkinToBone.size();
				boneLin.resize(bc, backup.skinToHead.rot * backup.skinToHead.scale);
				boneTrans.resize(bc, backup.skinToHead.pos);

				for (std::size_t b = 0; b < bc; ++b) {
					const auto* bone = skinInst->bones[b];
					if (!bone) {
						continue;
					}
					const RE::NiTransform liveSkinToHead = a_invHeadWorld * (bone->world * backup.boneSkinToBone[b]);
					const Math::Transform t = Math::FromNi(liveSkinToHead);
					boneLin[b] = t.rot * t.scale;
					boneTrans[b] = t.pos;
					if (b != backup.headBoneIndex &&
					    (t.pos - backup.skinToHead.pos).LengthSq() > 1e-4f) {
						useMultiBone = true;
					}
				}
			}
		}

		res.usedMultiBoneComp = useMultiBone;

		float         maxDispSq = 0.0f;
		std::uint32_t maxIdx = 0;

		auto computeZoneMask = [&](std::uint32_t a_v, const Math::Vec3& a_headPos) noexcept -> float {
			const float       sideStr = (a_v < backup.restVertSideStrength.size()) ? backup.restVertSideStrength[a_v] : 0.0f;
			const std::int8_t side = (sideStr > 0.35f) ? 1 : ((sideStr < -0.35f) ? -1 : 0);
			const float       ztVert = hasTorsoFrame
			                               ? (a_headPos - liveTorsoOrigin).Dot(liveTorsoUp)
			                               : (a_headPos.z + 7.3f);
			const float       collarLift = Physics::CollarMaskLift(a_colliders.torsoSurface, side);
			const float       tBodyZ = std::clamp((ztVert - collarLift - (-1.5f)) / 3.0f, 0.0f, 1.0f);
			return 1.0f - tBodyZ * tBodyZ * (3.0f - 2.0f * tBodyZ);
		};

		auto computeEffMob = [&](std::uint32_t a_v, float a_pin, bool a_torsoIgnoresPin) noexcept -> float {
			const float clampedPin = std::clamp(a_pin, 0.0f, 1.0f);
			if (!a_torsoIgnoresPin) {
				return 1.0f - clampedPin;
			}
			// Below the jaw/nape (z_head <= -4.5), even pinned/rigid Spine2 hair must never sink into body/armor
			// (stiffWeight = 1.0). Above z_head = -1.5 (crown/occiput, matching RefreshRigidBodyZoneLocked's cutoff),
			// respect pinWeight smoothly so the seam to immobile crown vertices (pin = 1.0) is C1-continuous.
			const float zRest = backup.restHeadPositions[a_v].z;
			const float tStiff = std::clamp((-1.5f - zRest) / 3.0f, 0.0f, 1.0f);
			const float stiffWeight = tStiff * tStiff * (3.0f - 2.0f * tStiff);
			return 1.0f - clampedPin * (1.0f - stiffWeight);
		};

		const auto clampBodyAndSkullTarget = [&](std::uint32_t a_v, Math::Vec3& a_headTarget, float a_pin, const std::vector<float>& a_restSkullSD, bool a_torsoIgnoresPin, bool a_applyCoronal = true) -> bool {
			bool hitBody = false;
			if (a_enableCollisions && (anyBodyCapsule || hasTorsoSurface) && backup.hasBodyCache && a_v < backup.restBodySDCenti.size()) {
				const auto&       sdRow = backup.restBodySDCenti[a_v];
				const float       sideStr = backup.restVertSideStrength[a_v];
				const std::int8_t side = (sideStr > 0.35f) ? 1 : ((sideStr < -0.35f) ? -1 : 0);
				const bool        inBodyZone = hasTorsoFrame && ((backup.restHeadPositions[a_v] - liveTorsoOrigin).Dot(liveTorsoUp) < 1.5f);
				const float       zoneMask = computeZoneMask(a_v, a_headTarget);
				const float       bodyMask = zoneMask * (1.0f - std::clamp(a_pin, 0.0f, 1.0f));
				const float       effMob = computeEffMob(a_v, a_pin, a_torsoIgnoresPin);
				// Below the nape (z <= -4.5) the torso and fitted limb/armor colliders apply even to rigid/pinned
				// Spine2 cards, while smoothly fading with pinWeight above z = -1.5 so crown/nape seams never cliff.
				const float       torsoMask = zoneMask * effMob;

				// Keep hair on its authored coronal side of the torso BEFORE torso/capsule projection so
				// coronal clamping never shoves vertices back inside shoulder/pauldron capsules. Fade laterally
				// past the torso width so it never fights outer arm/pauldron draping.
				const float absStr = std::abs(sideStr);
				if (a_applyCoronal && inBodyZone && absStr > 1e-3f && torsoMask > 1e-3f) {
					const float latDist = std::abs((a_headTarget - liveTorsoOrigin).Dot(liveTorsoRight));
					const float latFade = 1.0f - std::clamp((latDist - 8.0f) / 4.5f, 0.0f, 1.0f);
					const float corWeight = absStr * torsoMask * latFade;
					if (corWeight > 1e-3f) {
						const std::int8_t corSide = (sideStr > 0.0f) ? 1 : -1;
						Math::Vec3        clamped = a_headTarget;
						if (Physics::ProjectPointToTorsoCoronalSide(
								clamped,
								corSide,
								backup.restVertTorsoFwd[a_v],
								5.5f,
								liveTorsoOrigin,
								liveTorsoFwd)) {
							a_headTarget += (clamped - a_headTarget) * corWeight;
						}
					}
				}

				for (int pass = 0; pass < 2; ++pass) {
					bool hitPass = false;

					if (hasTorsoSurface && torsoMask > 1e-3f) {
						const float baseMargin = vertSurfMargin + Physics::BackHairExtraMargin(sideStr, backup.walkMargin);
						// Preserve radial layer ordering when the backplate compresses overlapping hair cards during
						// walking: strictly <= restTorsoSurfSD when restTorsoSurfSD > baseMargin so it never triggers
						// new hits at rest, yet keeps outer cards cleanly outside inner cards under compression.
						const float backFadeT = std::clamp((0.35f - sideStr) / 0.70f, 0.0f, 1.0f);
						const float backFade = backFadeT * backFadeT * (3.0f - 2.0f * backFadeT);
						const float layerPreserve = (backFade > 1e-3f && a_v < backup.restTorsoSurfSD.size())
						                                ? (std::clamp((backup.restTorsoSurfSD[a_v] - baseMargin) * 0.18f, 0.0f, 0.45f) * backFade)
						                                : 0.0f;
						Math::Vec3 surfProj = a_headTarget;
						if (Physics::ProjectPointOutsideTorsoSurfaceDirectional(
								surfProj,
								a_colliders,
								baseMargin + layerPreserve,
								side,
								inBodyZone)) {
							const Math::Vec3 delta = (surfProj - a_headTarget) * torsoMask;
							if (delta.LengthSq() > 1e-6f) {
								a_headTarget += delta;
								hitPass = true;
								hitBody = true;
							}
						}
					}

					// Capsules only when the point is inside one's box and within its reach of the axis: a capsule
					// it is farther from cannot push it, so skipping it changes nothing.
					const bool nearAnyCapsule = anyBodyCapsule &&
					                            a_headTarget.z >= capUnion.minZ && a_headTarget.z <= capUnion.maxZ &&
					                            a_headTarget.x >= capUnion.minX && a_headTarget.x <= capUnion.maxX &&
					                            a_headTarget.y >= capUnion.minY && a_headTarget.y <= capUnion.maxY;
					for (std::size_t k = 0; nearAnyCapsule && k < capCount; ++k) {
						const std::size_t c = capList[k];
						const auto&       cb = capBounds[c];
						if (a_headTarget.z < cb.minZ || a_headTarget.z > cb.maxZ ||
						    a_headTarget.x < cb.minX || a_headTarget.x > cb.maxX ||
						    a_headTarget.y < cb.minY || a_headTarget.y > cb.maxY) {
							continue;
						}
						const Math::Vec3 ap = a_headTarget - cb.a;
						const float      s = std::clamp(ap.Dot(cb.ab) * cb.invLenSq, 0.0f, 1.0f);
						if ((ap - cb.ab * s).LengthSq() >= cb.reachSq) {
							continue;
						}
						const auto& cap = a_colliders.capsules[c];
						const float capWeight = (cap.isFitted && c != 0) ? torsoMask : effMob;
						if (capWeight <= 1e-3f) {
							continue;
						}
						const float rsd = static_cast<float>(sdRow[c]) * 0.01f;
						float       safeFloor = 0.0f;
						if (cap.isFitted) {
							const float capMask = (a_torsoIgnoresPin && c != 0) ? torsoMask : bodyMask;
							const float baseFloor = (rsd >= 0.0f)
							                            ? std::clamp(rsd - 0.02f, 0.0f, vertFittedCapMargin)
							                            : (rsd - 0.02f);
							safeFloor = baseFloor + (vertFittedCapMargin - baseFloor) * capMask;
						} else if (hasTorsoSurface) {
							// Inner safety core only when exact torso surface is active
							safeFloor = (rsd >= 0.0f) ? (std::min)(rsd - 0.02f, 0.0f) : (rsd - 0.02f);
						} else {
							safeFloor = (rsd >= 0.0f)
							                ? std::clamp(rsd - 0.02f, 0.0f, vertParamMargin)
							                : (rsd - 0.02f);
						}
						Math::Vec3 capProj = a_headTarget;
						if (Physics::ProjectPointOutsideCapsuleSmooth(
								capProj,
								cap,
								safeFloor,
								sideStr,
								inBodyZone,
								liveTorsoFwd,
								liveTorsoRight,
								liveTorsoOrigin)) {
							const Math::Vec3 delta = (capProj - a_headTarget) * capWeight;
							if (delta.LengthSq() > 1e-6f) {
								a_headTarget += delta;
								hitPass = true;
								hitBody = true;
							}
						}
					}
					if (!hitPass) {
						break;
					}
				}
			}

			if (!a_colliders.head.valid || a_v >= a_restSkullSD.size()) {
				return hitBody;
			}
			float      sd = 0.0f;
			Math::Vec3 nrm{};
			Physics::EvalEllipsoidSignedDist(a_headTarget, a_colliders.head, sd, nrm);
			const float safeFloor = (std::min)(0.20f, a_restSkullSD[a_v] - 0.02f);
			if (sd < safeFloor) {
				a_headTarget += nrm * (safeFloor - sd);
			}
			if (a_colliders.face && !backup.interopActive && a_v < backup.restFaceFloor.size()) {
				Physics::KeepOutOfFace(a_headTarget, *a_colliders.face, backup.restFaceFloor[a_v]);
			}
			return hitBody;
		};

		auto headTargetToSkin = [&](std::uint32_t a_v, const Math::Vec3& a_headTarget) noexcept -> Math::Vec3 {
			if (useMultiBone && a_v < backup.skinWeights.size() && backup.skinWeights[a_v].hasNonHead) {
				const auto& sw = backup.skinWeights[a_v];
				Math::Mat3  L = Math::Mat3::Zero();
				Math::Vec3  t{};
				for (std::uint8_t k = 0; k < sw.count; ++k) {
					const std::uint16_t b = sw.boneIdx[k];
					const float         w = sw.weight[k];
					L += boneLin[b] * w;
					t += boneTrans[b] * w;
				}
				Math::Mat3 invL{};
				if (L.TryInvert(invL, 0.05f)) {
					return invL.MulVec(a_headTarget - t);
				}
			}
			return backup.headToSkin.ApplyPoint(a_headTarget);
		};

		const bool fitted = backup.interopActive &&
		                    backup.fittedHeadPositions.size() == backup.vertexCount &&
		                    backup.fittedSkinPositions.size() == backup.vertexCount &&
		                    backup.headgearPinWeights.size() == backup.vertexCount;
		// After everything else that moves a vertex: what is under the helmet does not show, what comes through it does.
		const auto keepInHelmet = [&](std::uint32_t a_v, Math::Vec3& a_headTarget) noexcept {
			if (a_v < backup.helmetRoom.size() && backup.helmetRoom[a_v] >= 0.0f) {
				backup.helmetWall.Keep(a_headTarget);
			}
		};
		// Nothing but strands moves this hair, once they have taken over from the guides.
		const bool strandsOnly = a_placed && a_placed->share >= 1.0f;
		PrepareStrandsLocked(backup, a_placed, strandsOnly, fitted);
		// Where a vertex on a strand goes, in skin space. The headgear holds it as far as it holds hair on the guides.
		const auto strandTarget = [&](const Strands::TracedHair::Moved& a_moved) noexcept -> Math::Vec3 {
			const auto& at = a_placed->places[a_moved.place];
			Math::Vec3  target{ at.x, at.y, at.z };
			if (!fitted) {
				return headTargetToSkin(a_moved.vertex, target);
			}
			keepInHelmet(a_moved.vertex, target);
			const Math::Vec3 pDyn = headTargetToSkin(a_moved.vertex, target);
			const float      pin = std::clamp(backup.headgearPinWeights[a_moved.vertex], 0.0f, 1.0f);
			const Math::Vec3 held = backup.fittedSkinPositions[a_moved.vertex];
			return pin >= 0.999f ? held : pDyn + (held - pDyn) * pin;
		};

		PhaseClock::time_point tRelax0{};
		const bool canRelax =
			!strandsOnly && a_enableCollisions && (anyBodyCapsule || hasTorsoSurface) && backup.hasBodyCache && !a_asset.meshEdges.empty();
		bool anyBodyHit = false;
		if (canRelax) {
			backup.workMob.assign(backup.vertexCount, 0.0f);
			backup.workTouched.assign(backup.vertexCount, 0);
		}

		// Rigid vertices below the jaw ride their authored skinning; nothing else moves them, so push the ones
		// the body or armor swallowed back out (and give the rest their own pose back). Dense hair has
		// thousands of them: they are independent, like the moving vertices, and run across cores too.
		const auto keepRigidOut = [&] {
			if (a_enableCollisions && (anyBodyCapsule || hasTorsoSurface) && backup.hasBodyCache) {
				RefreshRigidBodyZoneLocked(backup, a_asset);
				const auto             tRigid0 = PhaseClock::now();
				const auto&            rigidVerts = backup.rigidZoneVerts;
				const VertexLoopResult rigidPart = ParallelVertexLoop(rigidVerts.size(), [&](std::size_t a_i, VertexLoopResult& a_r) {
					const std::uint32_t v = rigidVerts[a_i];
					Math::Vec3 pDyn = backup.originalPositions[v];
					if (useMultiBone && v < backup.skinWeights.size() && backup.skinWeights[v].hasNonHead) {
						const auto& sw = backup.skinWeights[v];
						Math::Mat3  L = Math::Mat3::Zero();
						Math::Vec3  t{};
						for (std::uint8_t k = 0; k < sw.count; ++k) {
							L += boneLin[sw.boneIdx[k]] * sw.weight[k];
							t += boneTrans[sw.boneIdx[k]] * sw.weight[k];
						}
						const Math::Vec3 pBase = L.MulVec(backup.originalPositions[v]) + t;
						Math::Vec3       pTarget = pBase;
						const bool       hitBody = clampBodyAndSkullTarget(v, pTarget, 1.0f, backup.restSkullSignedDist, true);
						if (canRelax) {
							backup.workHeadPos[v] = pTarget;
							backup.workMob[v] = computeZoneMask(v, pTarget) * computeEffMob(v, 1.0f, true);
							if (hitBody) {
								backup.workTouched[v] = 1;
								a_r.anyBodyHit = true;
							}
						}
						if ((pTarget - pBase).LengthSq() > 1e-8f) {
							Math::Mat3 invL{};
							pDyn = L.TryInvert(invL, 0.05f) ? invL.MulVec(pTarget - t) : backup.headToSkin.ApplyPoint(pTarget);
						}
					} else {
						Math::Vec3 pTarget = backup.restHeadPositions[v];
						const bool hitBody = clampBodyAndSkullTarget(v, pTarget, 1.0f, backup.restSkullSignedDist, true);
						if (canRelax) {
							backup.workHeadPos[v] = pTarget;
							backup.workMob[v] = computeZoneMask(v, pTarget) * computeEffMob(v, 1.0f, true);
							if (hitBody) {
								backup.workTouched[v] = 1;
								a_r.anyBodyHit = true;
							}
						}
						if ((pTarget - backup.restHeadPositions[v]).LengthSq() > 1e-8f) {
							pDyn = backup.headToSkin.ApplyPoint(pTarget);
						}
					}
					if (!pDyn.IsFinite()) {
						pDyn = backup.originalPositions[v];
					}
					backup.latestVec4[v][0] = pDyn.x;
					backup.latestVec4[v][1] = pDyn.y;
					backup.latestVec4[v][2] = pDyn.z;

					a_r.Track((pDyn - backup.originalPositions[v]).LengthSq(), v);
				});
				anyBodyHit = anyBodyHit || rigidPart.anyBodyHit;
				if (rigidPart.maxDispSq > maxDispSq) {
					maxDispSq = rigidPart.maxDispSq;
					maxIdx = rigidPart.maxIdx;
				}
				res.rigidVerts = static_cast<std::uint32_t>(rigidVerts.size());
				res.rigidMs = phaseMs(tRigid0);
				backup.rigidZoneWritten = true;
			} else if (backup.rigidZoneWritten) {
				// Collisions went away: hand the rigid vertices their authored pose back.
				for (const std::uint32_t v : backup.rigidZoneVerts) {
					if (v < backup.latestVec4.size() && v < backup.originalPositions.size()) {
						backup.latestVec4[v][0] = backup.originalPositions[v].x;
						backup.latestVec4[v][1] = backup.originalPositions[v].y;
						backup.latestVec4[v][2] = backup.originalPositions[v].z;
					}
				}
				backup.rigidZoneWritten = false;
			}
		};

		if (strandsOnly) {
			const auto             tActive0 = PhaseClock::now();
			const VertexLoopResult part = ParallelVertexLoop(a_placed->vertices.size(), [&](std::size_t a_i, VertexLoopResult& a_r) {
				const auto&      moved = a_placed->vertices[a_i];
				const Math::Vec3 pDyn = strandTarget(moved);
				if (!pDyn.IsFinite()) {
					return;
				}
				++(fitted && backup.headgearPinWeights[moved.vertex] >= 0.999f ? a_r.pinned : a_r.simulated);
				auto& latest = backup.latestVec4[moved.vertex];
				latest[0] = pDyn.x;
				latest[1] = pDyn.y;
				latest[2] = pDyn.z;
				a_r.Track((pDyn - backup.originalPositions[moved.vertex]).LengthSq(), moved.vertex);
			});
			maxDispSq = part.maxDispSq;
			maxIdx = part.maxIdx;
			res.activeVertsWritten = part.simulated;
			res.activeMs = phaseMs(tActive0);
			if (fitted) {
				backup.interopPinnedVerts = backup.vertexCount - part.simulated;
				backup.interopSimulatedVerts = part.simulated;
				res.interopPinnedVerts = backup.interopPinnedVerts;
				res.interopSimulatedVerts = part.simulated;
			} else {
				keepRigidOut();
			}
		} else if (fitted) {
			if (canRelax) {
				backup.workHeadPos = backup.fittedHeadPositions;
			}
			const auto             tActive0 = PhaseClock::now();
			const VertexLoopResult interopPart = ParallelVertexLoop(backup.vertexCount, [&](std::size_t a_i, VertexLoopResult& a_r) {
				const auto  v = static_cast<std::uint32_t>(a_i);
				const auto& bind = a_asset.bindings[v];
				const float effectivePin = (std::max)(
					std::clamp(bind.pinWeight, 0.0f, 1.0f),
					std::clamp(backup.headgearPinWeights[v], 0.0f, 1.0f));

				Math::Vec3 pDyn = backup.fittedSkinPositions[v];
				if (effectivePin >= 0.999f || bind.influenceCount == 0) {
					++a_r.pinned;
				} else {
					++a_r.simulated;
					const Math::Vec3& pRestHead = backup.fittedHeadPositions[v];
					const Math::Vec3  pSim = EvalGuideSkinning(pRestHead, bind, a_segTransforms, a_chainSegOffsets);
					Math::Vec3        pHeadTarget{};

					if (useMultiBone && v < backup.skinWeights.size() && backup.skinWeights[v].hasNonHead) {
						const auto& sw = backup.skinWeights[v];
						Math::Mat3  L = Math::Mat3::Zero();
						Math::Vec3  t{};
						for (std::uint8_t k = 0; k < sw.count; ++k) {
							const std::uint16_t b = sw.boneIdx[k];
							const float         w = sw.weight[k];
							L += boneLin[b] * w;
							t += boneTrans[b] * w;
						}
						const Math::Vec3 pHeadBase = L.MulVec(backup.fittedSkinPositions[v]) + t;
						pHeadTarget = pHeadBase * effectivePin + pSim * (1.0f - effectivePin);
						const bool hitBody = clampBodyAndSkullTarget(v, pHeadTarget, effectivePin, backup.fittedSkullSignedDist, false);
						keepInHelmet(v, pHeadTarget);
						if (canRelax) {
							backup.workHeadPos[v] = pHeadTarget;
							backup.workMob[v] = computeZoneMask(v, pHeadTarget) * (1.0f - effectivePin);
							if (hitBody) {
								backup.workTouched[v] = 1;
								a_r.anyBodyHit = true;
							}
						}

						Math::Mat3 invL{};
						if (L.TryInvert(invL, 0.05f)) {
							pDyn = invL.MulVec(pHeadTarget - t);
						} else {
							pDyn = backup.headToSkin.ApplyPoint(pHeadTarget);
						}
					} else {
						pHeadTarget = pRestHead * effectivePin + pSim * (1.0f - effectivePin);
						const bool hitBody = clampBodyAndSkullTarget(v, pHeadTarget, effectivePin, backup.fittedSkullSignedDist, false);
						keepInHelmet(v, pHeadTarget);
						if (canRelax) {
							backup.workHeadPos[v] = pHeadTarget;
							backup.workMob[v] = computeZoneMask(v, pHeadTarget) * (1.0f - effectivePin);
							if (hitBody) {
								backup.workTouched[v] = 1;
								a_r.anyBodyHit = true;
							}
						}
						pDyn = backup.headToSkin.ApplyPoint(pHeadTarget);
					}
				}

				if (!pDyn.IsFinite()) {
					return;
				}

				backup.latestVec4[v][0] = pDyn.x;
				backup.latestVec4[v][1] = pDyn.y;
				backup.latestVec4[v][2] = pDyn.z;
				a_r.Track((pDyn - backup.originalPositions[v]).LengthSq(), v);
			});
			res.activeMs = phaseMs(tActive0);
			const std::uint32_t pinnedCount = interopPart.pinned;
			const std::uint32_t simCount = interopPart.simulated;
			anyBodyHit = anyBodyHit || interopPart.anyBodyHit;
			if (interopPart.maxDispSq > maxDispSq) {
				maxDispSq = interopPart.maxDispSq;
				maxIdx = interopPart.maxIdx;
			}

			tRelax0 = PhaseClock::now();
			if (canRelax && anyBodyHit) {
				struct ReprojCtx
				{
					decltype(clampBodyAndSkullTarget)* clampFn;
					const Analysis::AnalyzedHairAsset* asset;
					const DynamicHairBackup*           backup;
					decltype(keepInHelmet)*            keepFn;
				};
				ReprojCtx ctx{ &clampBodyAndSkullTarget, &a_asset, &backup, &keepInHelmet };
				auto      reprojThunk = [](void* a_raw, std::uint32_t a_v, Math::Vec3& a_ioPos) {
                    const auto* c = static_cast<const ReprojCtx*>(a_raw);
                    const float effPin = (std::max)(
                        std::clamp(c->asset->bindings[a_v].pinWeight, 0.0f, 1.0f),
                        std::clamp(c->backup->headgearPinWeights[a_v], 0.0f, 1.0f));
                    (*c->clampFn)(a_v, a_ioPos, effPin, c->backup->fittedSkullSignedDist, false, false);
                    (*c->keepFn)(a_v, a_ioPos);
                };
				if (Physics::RelaxCollisionEdgeStretch(
						backup.workHeadPos,
						backup.fittedHeadPositions,
						backup.workMob,
						backup.restVertSideStrength,
						a_asset.meshEdges,
						backup.workTouched,
						liveTorsoOrigin,
						liveTorsoFwd,
						liveTorsoRight,
						liveTorsoUp,
						reprojThunk,
						&ctx,
						backup.workRelaxScratch)) {
					res.relaxRan = true;
					for (const std::uint32_t v : backup.workRelaxScratch.movedVerts) {
						const Math::Vec3 pDyn = headTargetToSkin(v, backup.workHeadPos[v]);
						if (!pDyn.IsFinite()) {
							continue;
						}
						backup.latestVec4[v][0] = pDyn.x;
						backup.latestVec4[v][1] = pDyn.y;
						backup.latestVec4[v][2] = pDyn.z;
						const float dSq = (pDyn - backup.originalPositions[v]).LengthSq();
						if (dSq > maxDispSq) {
							maxDispSq = dSq;
							maxIdx = v;
						}
					}
				}
			}

			backup.interopPinnedVerts = pinnedCount;
			backup.interopSimulatedVerts = simCount;
			res.interopPinnedVerts = pinnedCount;
			res.interopSimulatedVerts = simCount;
			res.activeVertsWritten = simCount;
		} else {
			if (canRelax) {
				backup.workHeadPos = backup.restHeadPositions;
			}
			const auto&            activeVerts = a_asset.activeVertexIndices;
			const auto             tActive0 = PhaseClock::now();
			const VertexLoopResult activePart = ParallelVertexLoop(activeVerts.size(), [&](std::size_t a_i, VertexLoopResult& a_r) {
				const std::uint32_t v = activeVerts[a_i];
				if (v >= backup.vertexCount) {
					return;
				}
				const auto&      bind = a_asset.bindings[v];
				const Math::Vec3 pSim = EvalGuideSkinning(backup.restHeadPositions[v], bind, a_segTransforms, a_chainSegOffsets);
				const float      pin = std::clamp(bind.pinWeight, 0.0f, 1.0f);

				Math::Vec3 pDyn = backup.originalPositions[v];
				if (useMultiBone && v < backup.skinWeights.size() && backup.skinWeights[v].hasNonHead) {
					const auto& sw = backup.skinWeights[v];
					Math::Mat3  L = Math::Mat3::Zero();
					Math::Vec3  t{};
					for (std::uint8_t k = 0; k < sw.count; ++k) {
						const std::uint16_t b = sw.boneIdx[k];
						const float         w = sw.weight[k];
						L += boneLin[b] * w;
						t += boneTrans[b] * w;
					}
					const Math::Vec3 pHeadBase = L.MulVec(backup.originalPositions[v]) + t;
					Math::Vec3       pHeadTarget = pHeadBase * pin + pSim * (1.0f - pin);
					const bool       hitBody = clampBodyAndSkullTarget(v, pHeadTarget, pin, backup.restSkullSignedDist, true);
					if (canRelax) {
						backup.workHeadPos[v] = pHeadTarget;
						backup.workMob[v] = computeZoneMask(v, pHeadTarget) * computeEffMob(v, pin, true);
						if (hitBody) {
							backup.workTouched[v] = 1;
							a_r.anyBodyHit = true;
						}
					}

					Math::Mat3 invL{};
					if (L.TryInvert(invL, 0.05f)) {
						pDyn = invL.MulVec(pHeadTarget - t);
					} else {
						pDyn = backup.headToSkin.ApplyPoint(pHeadTarget);
					}
				} else {
					Math::Vec3 pHeadTarget = backup.restHeadPositions[v] * pin + pSim * (1.0f - pin);
					const bool hitBody = clampBodyAndSkullTarget(v, pHeadTarget, pin, backup.restSkullSignedDist, true);
					if (canRelax) {
						backup.workHeadPos[v] = pHeadTarget;
						backup.workMob[v] = computeZoneMask(v, pHeadTarget) * computeEffMob(v, pin, true);
						if (hitBody) {
							backup.workTouched[v] = 1;
							a_r.anyBodyHit = true;
						}
					}
					pDyn = backup.headToSkin.ApplyPoint(pHeadTarget);
				}

				if (!pDyn.IsFinite()) {
					return;
				}

				backup.latestVec4[v][0] = pDyn.x;
				backup.latestVec4[v][1] = pDyn.y;
				backup.latestVec4[v][2] = pDyn.z;
				a_r.Track((pDyn - backup.originalPositions[v]).LengthSq(), v);
			});
			anyBodyHit = anyBodyHit || activePart.anyBodyHit;
			if (activePart.maxDispSq > maxDispSq) {
				maxDispSq = activePart.maxDispSq;
				maxIdx = activePart.maxIdx;
			}
			res.activeVertsWritten = static_cast<std::uint32_t>(a_asset.activeVertexIndices.size());
			res.activeMs = phaseMs(tActive0);

			keepRigidOut();

			tRelax0 = PhaseClock::now();
			if (canRelax && anyBodyHit) {
				struct ReprojCtx
				{
					decltype(clampBodyAndSkullTarget)* clampFn;
					const Analysis::AnalyzedHairAsset* asset;
					const DynamicHairBackup*           backup;
				};
				ReprojCtx ctx{ &clampBodyAndSkullTarget, &a_asset, &backup };
				auto      reprojThunk = [](void* a_raw, std::uint32_t a_v, Math::Vec3& a_ioPos) {
                    const auto* c = static_cast<const ReprojCtx*>(a_raw);
                    const float pin = std::clamp(c->asset->bindings[a_v].pinWeight, 0.0f, 1.0f);
                    (*c->clampFn)(a_v, a_ioPos, pin, c->backup->restSkullSignedDist, true, false);
                };
				if (Physics::RelaxCollisionEdgeStretch(
						backup.workHeadPos,
						backup.restHeadPositions,
						backup.workMob,
						backup.restVertSideStrength,
						a_asset.meshEdges,
						backup.workTouched,
						liveTorsoOrigin,
						liveTorsoFwd,
						liveTorsoRight,
						liveTorsoUp,
						reprojThunk,
						&ctx,
						backup.workRelaxScratch)) {
					res.relaxRan = true;
					for (const std::uint32_t v : backup.workRelaxScratch.movedVerts) {
						const Math::Vec3 pDyn = headTargetToSkin(v, backup.workHeadPos[v]);
						if (!pDyn.IsFinite()) {
							continue;
						}
						backup.latestVec4[v][0] = pDyn.x;
						backup.latestVec4[v][1] = pDyn.y;
						backup.latestVec4[v][2] = pDyn.z;
						const float dSq = (pDyn - backup.originalPositions[v]).LengthSq();
						if (dSq > maxDispSq) {
							maxDispSq = dSq;
							maxIdx = v;
						}
					}
				}
			}
		}

		if (tRelax0 != PhaseClock::time_point{}) {
			res.relaxMs = phaseMs(tRelax0);
		}
		if (a_placed && !strandsOnly) {
			const VertexLoopResult part = ParallelVertexLoop(a_placed->vertices.size(), [&](std::size_t a_i, VertexLoopResult& a_r) {
				const auto&      moved = a_placed->vertices[a_i];
				auto&            latest = backup.latestVec4[moved.vertex];
				const Math::Vec3 from{ latest[0], latest[1], latest[2] };
				const Math::Vec3 pDyn = from + (strandTarget(moved) - from) * a_placed->share;
				if (!pDyn.IsFinite()) {
					return;
				}
				latest[0] = pDyn.x;
				latest[1] = pDyn.y;
				latest[2] = pDyn.z;
				a_r.Track((pDyn - backup.originalPositions[moved.vertex]).LengthSq(), moved.vertex);
			});
			if (part.maxDispSq > maxDispSq) {
				maxDispSq = part.maxDispSq;
				maxIdx = part.maxIdx;
			}
		}
		const auto tUpload0 = PhaseClock::now();
		PadBoundsIfNeededLocked(a_shape, backup, a_asset.regime);

		if (backup.staticMesh) {
			if (!backup.staticMesh->Write(backup.latestVec4.data(), backup.interopActive)) {
				return res;
			}
		} else {
			RE::BSSpinLockGuard locker(dynData.lock);
			if (!dynData.dynamicData ||
			    dynData.dynamicData != backup.dynamicDataPtr ||
			    dynData.dataSize < static_cast<std::uint32_t>(backup.vertexCount) * 16u) {
				res.pointerMismatch = true;
				return res;
			}
			std::memcpy(
				dynData.dynamicData,
				backup.latestVec4.data(),
				static_cast<std::size_t>(backup.vertexCount) * 16u);
			dynData.frameCount = 0;
			if (companionMode) {
				CopyDataToBaselineLocked(dynData.dynamicData, backup);
			}
		}

		res.uploadMs = phaseMs(tUpload0);
		backup.sentinelIndex = maxIdx;
		backup.isModified = true;
		backup.everWritten = true;
		backup.hasActiveSimulation = (maxDispSq > 1e-4f);

		res.wrote = true;
		res.maxVertexDisp = std::sqrt(maxDispSq);
		return res;
	}

	ApplyResult MirrorSimulatedPose(
		RE::FormID                         a_actorID,
		const RE::BSTriShape*              a_source,
		RE::BSTriShape*                    a_shape,
		const Analysis::AnalyzedHairAsset& a_asset)
	{
		ApplyResult res;
		res.mirrorUnsupported = true;
		if (a_actorID == 0 || !a_source || !a_shape || a_source == a_shape || !a_asset.indexDuplicate) {
			return res;
		}

		std::unique_lock lock(g_meshMutex);
		const auto       aIt = g_actorStates.find(a_actorID);
		if (aIt == g_actorStates.end()) {
			return res;
		}
		const auto srcIt = aIt->second.backups.find(a_source);
		const auto dstIt = aIt->second.backups.find(a_shape);
		if (srcIt == aIt->second.backups.end() || dstIt == aIt->second.backups.end()) {
			return res;
		}
		const auto&         src = srcIt->second;
		auto&               dst = dstIt->second;
		const std::uint32_t n = dst.vertexCount;
		const char*         refusal = nullptr;
		if (n == 0 || src.vertexCount != n || a_asset.bindings.size() != n ||
		    src.latestVec4.size() != n || dst.latestVec4.size() != n ||
		    src.originalPositions.size() != n || dst.originalPositions.size() != n) {
			refusal = "vertex counts differ";
		} else if (src.hasMultiBoneWeights != dst.hasMultiBoneWeights) {
			refusal = "different bone weights";
		} else if (!SameTransform(src.skinToHead, dst.skinToHead)) {
			refusal = "different skin transform";
		} else if (!src.isModified || src.interopActive != dst.interopActive) {
			return res;  // transient (first frame): no note
		} else if (src.interopActive && !FittedAlikeLocked(src, dst)) {
			refusal = "fitted differently under headgear";
		}
		if (refusal) {
			// Once per shape: whether a dense hairline copies its primary or costs a full second solve.
			static std::unordered_set<std::string> s_noted;
			if (s_noted.insert(dst.shapeName).second) {
				logs::info(
					"[MeshUpdater] '{}' cannot copy '{}' ({}); it is skinned on its own ({} verts)",
					dst.shapeName,
					src.shapeName,
					refusal,
					n);
			}
			return res;
		}
		res.mirrorUnsupported = false;

		auto& dynData = PositionDataOf(a_shape, dst);
		if (!dynData.dynamicData || dynData.dynamicData != dst.dynamicDataPtr) {
			res.pointerMismatch = true;
			return res;
		}
		ActorSignals* signals = FindSignalsLocked(a_actorID);
		if (signals && signals->writeSuspended.load(std::memory_order_acquire)) {
			res.suspended = true;
			return res;
		}
		const bool companionMode = signals && signals->companionMode.load(std::memory_order_acquire);
		if (dst.staticMesh) {
			if (!dst.staticMesh->Sync(false)) {
				res.suspended = true;
				return res;
			}
			if (companionMode && DhhChangedStaticHairLocked(a_shape, dst, *signals)) {
				res.foreignWrite = true;
				return res;
			}
		}

		if (companionMode && RewrittenByOthersLocked(a_shape, dst, *signals, res)) {
			return res;
		}

		const bool             fitted = dst.interopActive;
		const auto&            from = fitted ? src.fittedSkinPositions : src.originalPositions;
		const auto&            to = fitted ? dst.fittedSkinPositions : dst.originalPositions;
		const VertexLoopResult part = ParallelVertexLoop(n, [&](std::size_t a_i, VertexLoopResult& a_r) {
			const auto& s = src.latestVec4[a_i];
			const auto& so = from[a_i];
			const auto& o = to[a_i];
			const bool  held = fitted && dst.headgearPinWeights[a_i] >= 0.999f;
			const float dx = held ? 0.0f : s[0] - so.x;
			const float dy = held ? 0.0f : s[1] - so.y;
			const float dz = held ? 0.0f : s[2] - so.z;
			auto&       d = dst.latestVec4[a_i];
			d[0] = o.x + dx;
			d[1] = o.y + dy;
			d[2] = o.z + dz;
			a_r.Track((Math::Vec3{ d[0], d[1], d[2] } - dst.originalPositions[a_i]).LengthSq(), static_cast<std::uint32_t>(a_i));
		});

		PadBoundsIfNeededLocked(a_shape, dst, a_asset.regime);

		if (dst.staticMesh) {
			if (!dst.staticMesh->Write(dst.latestVec4.data(), dst.interopActive)) {
				return res;
			}
		} else {
			RE::BSSpinLockGuard locker(dynData.lock);
			if (!dynData.dynamicData ||
			    dynData.dynamicData != dst.dynamicDataPtr ||
			    dynData.dataSize < n * 16u) {
				res.pointerMismatch = true;
				return res;
			}
			std::memcpy(dynData.dynamicData, dst.latestVec4.data(), static_cast<std::size_t>(n) * 16u);
			dynData.frameCount = 0;
			if (companionMode) {
				CopyDataToBaselineLocked(dynData.dynamicData, dst);
			}
		}

		dst.strandWrite = DynamicHairBackup::StrandWrite::kNone;
		dst.sentinelIndex = part.maxIdx;
		dst.isModified = true;
		dst.everWritten = true;
		dst.hasActiveSimulation = (part.maxDispSq > 1e-4f);

		res.wrote = true;
		res.mirrored = true;
		dst.interopPinnedVerts = res.interopPinnedVerts = fitted ? src.interopPinnedVerts : 0;
		dst.interopSimulatedVerts = res.interopSimulatedVerts = fitted ? src.interopSimulatedVerts : 0;
		res.activeVertsWritten = fitted ? src.interopSimulatedVerts : static_cast<std::uint32_t>(a_asset.activeVertexIndices.size());
		res.maxVertexDisp = std::sqrt(part.maxDispSq);
		return res;
	}

	void OnMainThreadFrame()
	{
		std::unique_lock lock(g_meshMutex);
		StaticHair::RunPendingRestores();
	}

	void PruneActorShapes(
		RE::FormID                                 a_actorID,
		const std::vector<RE::BSTriShape*>&        a_liveShapes)
	{
		std::unordered_set<const RE::BSTriShape*> liveSet(a_liveShapes.begin(), a_liveShapes.end());
		std::unique_lock                                 lock(g_meshMutex);
		auto                                             it = g_actorStates.find(a_actorID);
		if (it == g_actorStates.end()) {
			return;
		}
		bool pruned = false;
		for (auto bIt = it->second.backups.begin(); bIt != it->second.backups.end();) {
			if (!liveSet.contains(bIt->first)) {
				bIt = it->second.backups.erase(bIt);
				pruned = true;
			} else {
				++bIt;
			}
		}
		if (pruned) {
			RefreshFaceNodeIndexLocked();
		}
	}

	void RestoreActorHair(RE::FormID a_actorID)
	{
		if (a_actorID == 0) {
			return;
		}
		std::unique_lock lock(g_meshMutex);
		if (auto it = g_actorStates.find(a_actorID); it != g_actorStates.end()) {
			RestoreActorShapesLocked(it->second);
		}
	}

	bool HasUnconfirmedCaptures(RE::FormID a_actorID)
	{
		if (a_actorID == 0) {
			return false;
		}
		std::shared_lock lock(g_meshMutex);
		const auto       it = g_actorStates.find(a_actorID);
		if (it == g_actorStates.end()) {
			return false;
		}
		for (const auto& [shapePtr, backup] : it->second.backups) {
			if (backup.shapeRef && backup.shapeRef.get() == shapePtr && !backup.pristineTrusted) {
				return true;
			}
		}
		return false;
	}

	std::size_t DropUnconfirmedCaptures(RE::FormID a_actorID)
	{
		if (a_actorID == 0) {
			return 0;
		}
		std::unique_lock lock(g_meshMutex);
		const auto       it = g_actorStates.find(a_actorID);
		if (it == g_actorStates.end()) {
			return 0;
		}
		std::size_t dropped = 0;
		for (auto bIt = it->second.backups.begin(); bIt != it->second.backups.end();) {
			if (!bIt->second.pristineTrusted) {
				bIt = it->second.backups.erase(bIt);
				++dropped;
			} else {
				++bIt;
			}
		}
		if (dropped > 0) {
			RefreshFaceNodeIndexLocked();
		}
		return dropped;
	}

	void CleanupActor(RE::FormID a_actorID)
	{
		if (a_actorID == 0) {
			return;
		}
		std::unique_lock lock(g_meshMutex);
		if (auto it = g_actorStates.find(a_actorID); it != g_actorStates.end()) {
			RestoreActorShapesLocked(it->second);
			g_actorStates.erase(it);
			RefreshFaceNodeIndexLocked();
		}
	}

	void CleanupAllNPCs(RE::FormID a_playerFormID)
	{
		std::unique_lock lock(g_meshMutex);
		bool             changed = false;
		for (auto it = g_actorStates.begin(); it != g_actorStates.end();) {
			if (it->first != a_playerFormID) {
				RestoreActorShapesLocked(it->second);
				it = g_actorStates.erase(it);
				changed = true;
			} else {
				++it;
			}
		}
		if (changed) {
			RefreshFaceNodeIndexLocked();
		}
	}

	void ClearAllBackups()
	{
		std::unique_lock lock(g_meshMutex);
		for (auto& [_, state] : g_actorStates) {
			RestoreActorShapesLocked(state);
		}
		g_actorStates.clear();
		g_faceNodeToActor.clear();
	}

	ActorVisibility GetActorVisibility(RE::FormID a_actorID, std::uint64_t a_frame, std::uint64_t a_window)
	{
		std::shared_lock lock(g_meshMutex);
		const auto       it = g_actorStates.find(a_actorID);
		if (it == g_actorStates.end() || it->second.backups.empty()) {
			return ActorVisibility::kNoMeshState;
		}
		const std::uint64_t seen = it->second.lastVisibleFrame;
		if (seen == 0) {
			// The face-node hook never reported this actor: step it rather than freeze its hair.
			return ActorVisibility::kVisible;
		}
		return (seen >= a_frame || (a_frame - seen) <= a_window) ? ActorVisibility::kVisible : ActorVisibility::kHidden;
	}

	void OnFaceNodeVisible(const RE::BSFaceGenNiNode* a_faceNode, std::uint64_t a_frame)
	{
		if (!a_faceNode) {
			return;
		}
		std::shared_lock lock(g_meshMutex);
		const auto       faceIt = g_faceNodeToActor.find(a_faceNode);
		if (faceIt == g_faceNodeToActor.end()) {
			return;
		}
		const auto actorIt = g_actorStates.find(faceIt->second);
		if (actorIt == g_actorStates.end()) {
			return;
		}
		const_cast<ActorMeshState&>(actorIt->second).lastVisibleFrame = a_frame;
		g_totalVisibleCallbacks.fetch_add(1, std::memory_order_relaxed);

		ActorSignals* signals = FindSignalsLocked(faceIt->second);
		if (signals && signals->writeSuspended.load(std::memory_order_acquire)) {
			return;
		}
		const bool companionMode = signals && signals->companionMode.load(std::memory_order_acquire);

		for (const auto& [shapePtr, backup] : actorIt->second.backups) {
			if (backup.staticMesh ||  // the game never rewrites a static mesh
			    !backup.hasActiveSimulation ||
			    !backup.isModified ||
			    !backup.shapeRef ||
			    backup.shapeRef.get() != shapePtr ||
			    backup.latestVec4.size() != backup.vertexCount ||
			    backup.sentinelIndex >= backup.vertexCount) {
				continue;
			}

			auto* shape = const_cast<RE::BSTriShape*>(shapePtr);
			if (shape->GetTrishapeRuntimeData().vertexCount != backup.vertexCount) {
				continue;
			}

			auto&               dynData = PositionDataOf(shape, backup);
			RE::BSSpinLockGuard locker(dynData.lock);
			if (dynData.dynamicData &&
			    dynData.dynamicData == backup.dynamicDataPtr &&
			    dynData.dataSize >= static_cast<std::uint32_t>(backup.vertexCount) * 16u) {
				const auto*         floats = static_cast<const float*>(dynData.dynamicData);
				const std::uint32_t si = backup.sentinelIndex;
				const auto&         exp = backup.latestVec4[si];
				const float         dx = floats[si * 4 + 0] - exp[0];
				const float         dy = floats[si * 4 + 1] - exp[1];
				const float         dz = floats[si * 4 + 2] - exp[2];
				if ((dx * dx + dy * dy + dz * dz) > 0.001f) {
					if (companionMode && backup.interopActive && !signals->foreignTolerated.load(std::memory_order_acquire)) {
						if (DataMatchesPristineLocked(floats, backup)) {
							// The game put the hair's own pose back; overwrite guard restores DHP's pose.
						} else if (DataMatchesFittedLocked(floats, backup)) {
							signals->dhhReapplies.fetch_add(1, std::memory_order_acq_rel);
						} else {
							// Unknown content (normally a new DHH fit): leave it and let the update loop hand over.
							signals->foreignPending.store(true, std::memory_order_release);
							continue;
						}
					}
					std::memcpy(
						dynData.dynamicData,
						backup.latestVec4.data(),
						static_cast<std::size_t>(backup.vertexCount) * 16u);
					dynData.frameCount = 0;
					g_totalOverwriteGuards.fetch_add(1, std::memory_order_relaxed);
				}
			}
		}
	}

	void OnFaceNodeRendered(const RE::BSFaceGenNiNode* a_faceNode, std::uint64_t a_frame)
	{
		if (!a_faceNode) {
			return;
		}
		RE::FormID actorID = 0;
		{
			std::shared_lock lock(g_meshMutex);
			const auto       faceIt = g_faceNodeToActor.find(a_faceNode);
			if (faceIt == g_faceNodeToActor.end()) {
				return;
			}
			const ActorSignals* signals = FindSignalsLocked(faceIt->second);
			if (!signals ||
			    !signals->companionMode.load(std::memory_order_acquire) ||
			    !signals->writeSuspended.load(std::memory_order_acquire)) {
				return;
			}
			const auto actorIt = g_actorStates.find(faceIt->second);
			if (actorIt == g_actorStates.end() || actorIt->second.lastRenderedFrame == a_frame) {
				return;
			}
			actorID = faceIt->second;
		}

		std::unique_lock lock(g_meshMutex);
		const auto       actorIt = g_actorStates.find(actorID);
		if (actorIt == g_actorStates.end() || actorIt->second.lastRenderedFrame == a_frame) {
			return;
		}
		actorIt->second.lastRenderedFrame = a_frame;
		for (auto& [shapePtr, backup] : actorIt->second.backups) {
			if (backup.staticMesh || !backup.shapeRef || backup.shapeRef.get() != shapePtr) {
				continue;
			}
			auto*               shape = const_cast<RE::BSTriShape*>(shapePtr);
			auto&               dynData = PositionDataOf(shape, backup);
			RE::BSSpinLockGuard locker(dynData.lock);
			if (!HasLiveData(shape, backup)) {
				continue;
			}
			backup.renderedVec4.resize(backup.vertexCount);
			std::memcpy(backup.renderedVec4.data(), dynData.dynamicData, static_cast<std::size_t>(backup.vertexCount) * 16u);
			backup.renderedValid = true;
		}
	}

	FaceNodeStats GetTrackedFaceNodeStats()
	{
		FaceNodeStats    stats;
		std::shared_lock lock(g_meshMutex);
		stats.trackedActors = g_actorStates.size();
		for (const auto& [_, state] : g_actorStates) {
			stats.trackedShapes += state.backups.size();
		}
		stats.totalVisibleCallbacks = g_totalVisibleCallbacks.load(std::memory_order_relaxed);
		stats.totalOverwriteGuards = g_totalOverwriteGuards.load(std::memory_order_relaxed);
		return stats;
	}

	void SetCompanionMode(RE::FormID a_actorID, bool a_enabled)
	{
		if (a_actorID == 0) {
			return;
		}
		std::unique_lock lock(g_meshMutex);
		auto&            signals = GetSignalsLocked(a_actorID);
		const bool       was = signals.companionMode.exchange(a_enabled, std::memory_order_acq_rel);
		if (was != a_enabled) {
			signals.foreignTolerated.store(false, std::memory_order_release);
		}
		if (!a_enabled) {
			signals.writeSuspended.store(false, std::memory_order_release);
			signals.foreignPending.store(false, std::memory_order_release);
			signals.dhhReapplies.store(0, std::memory_order_release);
		}
		if (a_enabled && !was) {
			// Start from what the hair holds now so the first comparison is meaningful.
			if (auto it = g_actorStates.find(a_actorID); it != g_actorStates.end()) {
				for (auto& [shapePtr, backup] : it->second.backups) {
					auto* shape = const_cast<RE::BSTriShape*>(shapePtr);
					if (!backup.shapeRef || backup.shapeRef.get() != shapePtr) {
						continue;
					}
					AdoptCurrentDataLocked(shape, backup);
				}
			}
		}
	}

	void SetWriteSuspended(RE::FormID a_actorID, bool a_suspended)
	{
		if (a_actorID == 0) {
			return;
		}
		std::unique_lock lock(g_meshMutex);
		const bool       was = GetSignalsLocked(a_actorID).writeSuspended.exchange(a_suspended, std::memory_order_acq_rel);
		if (was != a_suspended) {
			// A new wait starts from a fresh render copy; resumed writes make the old one stale.
			if (auto it = g_actorStates.find(a_actorID); it != g_actorStates.end()) {
				it->second.lastRenderedFrame = ~0ULL;
				for (auto& [_, backup] : it->second.backups) {
					backup.renderedValid = false;
					if (a_suspended && backup.staticMesh) {
						backup.staticMesh->Restore();  // so that what is read while waiting is DHH's, not DHP's last frame
					}
				}
			}
		}
	}

	void SetForeignWritesTolerated(RE::FormID a_actorID, bool a_tolerated)
	{
		if (a_actorID == 0) {
			return;
		}
		std::unique_lock lock(g_meshMutex);
		GetSignalsLocked(a_actorID).foreignTolerated.store(a_tolerated, std::memory_order_release);
	}

	bool ConsumeForeignWrite(RE::FormID a_actorID)
	{
		std::shared_lock lock(g_meshMutex);
		auto*            signals = FindSignalsLocked(a_actorID);
		return signals && signals->foreignPending.exchange(false, std::memory_order_acq_rel);
	}

	std::uint32_t ConsumeDhhReapplies(RE::FormID a_actorID)
	{
		std::shared_lock lock(g_meshMutex);
		auto*            signals = FindSignalsLocked(a_actorID);
		return signals ? signals->dhhReapplies.exchange(0, std::memory_order_acq_rel) : 0u;
	}

	std::uint64_t HashActorShapes(RE::FormID a_actorID)
	{
		std::uint64_t    hash = 0xcbf29ce484222325ULL;
		std::unique_lock lock(g_meshMutex);
		const auto       it = g_actorStates.find(a_actorID);
		if (it == g_actorStates.end()) {
			return hash;
		}
		for (const auto& [shapePtr, backup] : it->second.backups) {
			if (!backup.shapeRef || backup.shapeRef.get() != shapePtr) {
				continue;
			}
			auto*               shape = const_cast<RE::BSTriShape*>(shapePtr);
			auto&               dynData = PositionDataOf(shape, backup);
			std::uint64_t       shapeHash = 0;
			bool                live = false;
			if (backup.staticMesh) {
				// A swap shows at once, the swapped-in positions a few frames later.
				(void)backup.staticMesh->Sync(false);
				hash = (hash ^ backup.staticMesh->SwapCount()) * 0x100000001b3ULL;
			}
			if (backup.renderedValid && backup.renderedVec4.size() == backup.vertexCount) {
				shapeHash = DhhCompat::Core::HashPositions(backup.renderedVec4.front().data(), backup.vertexCount);
				live = true;
			} else {
				RE::BSSpinLockGuard locker(dynData.lock);
				if (HasLiveData(shape, backup)) {
					shapeHash = DhhCompat::Core::HashPositions(static_cast<const float*>(dynData.dynamicData), backup.vertexCount);
					live = true;
				}
			}
			hash ^= live ? shapeHash : static_cast<std::uint64_t>(reinterpret_cast<std::uintptr_t>(shapePtr));
			hash *= 0x100000001b3ULL;
		}
		return hash;
	}

	CompanionResolveStats ResolvePristineAfterYield(RE::FormID a_actorID, bool a_dhhFitted)
	{
		CompanionResolveStats stats;
		std::unique_lock      lock(g_meshMutex);
		const auto            it = g_actorStates.find(a_actorID);
		if (it == g_actorStates.end()) {
			return stats;
		}
		for (auto& [shapePtr, backup] : it->second.backups) {
			if (!backup.shapeRef || backup.shapeRef.get() != shapePtr) {
				continue;
			}
			++stats.shapes;
			if (backup.staticMesh) {
				continue;  // its rest pose is the authored mesh, never in doubt
			}
			auto* shape = const_cast<RE::BSTriShape*>(shapePtr);
			auto& dynData = PositionDataOf(shape, backup);

			RE::BSSpinLockGuard locker(dynData.lock);
			if (!HasLiveData(shape, backup)) {
				continue;
			}
			const auto*  floats = static_cast<const float*>(dynData.dynamicData);
			const bool   hasRendered = backup.vertexCount > 0 && backup.renderedValid && backup.renderedVec4.size() == backup.vertexCount;
			const float* renderedFloats = hasRendered ? backup.renderedVec4.front().data() : floats;

			const bool updateChangedFromBaseline = !DataMatchesBaselineXyzLocked(floats, backup);
			const bool renderedChangedFromBaseline =
				hasRendered ? !DataMatchesBaselineXyzLocked(renderedFloats, backup) : updateChangedFromBaseline;
			const bool updateDiffersFromRendered =
				hasRendered && (DhhCompat::Core::MaxPositionDelta(floats, renderedFloats, backup.vertexCount) > 1e-4f);

			if (!backup.pristineTrusted) {
				bool updateMatchesOriginal = false;
				bool updateToRenderedIsInward = false;
				if (a_dhhFitted && hasRendered && updateDiffersFromRendered) {
					updateMatchesOriginal = (backup.originalPositions.size() == backup.vertexCount);
					std::vector<Math::Vec3> updateHead(backup.vertexCount);
					std::vector<Math::Vec3> renderedHead(backup.vertexCount);
					constexpr float         kTol = 1e-4f;
					for (std::uint32_t i = 0; i < backup.vertexCount; ++i) {
						const Math::Vec3 u{ floats[i * 4 + 0], floats[i * 4 + 1], floats[i * 4 + 2] };
						const auto&      rv = backup.renderedVec4[i];
						const Math::Vec3 r{ rv[0], rv[1], rv[2] };
						if (updateMatchesOriginal) {
							const auto& o = backup.originalPositions[i];
							if (std::abs(u.x - o.x) > kTol || std::abs(u.y - o.y) > kTol || std::abs(u.z - o.z) > kTol) {
								updateMatchesOriginal = false;
							}
						}
						updateHead[i] = backup.skinToHead.ApplyPoint(u);
						renderedHead[i] = backup.skinToHead.ApplyPoint(r);
					}
					const Math::Vec3 skullOrigin = backup.hasSkullCache
					                                   ? backup.cachedHeadCenter
					                                   : Math::Vec3{ 0.0f, 1.5f, 3.0f };
					updateToRenderedIsInward = DhhCompat::Core::IsInwardDeformation(updateHead, renderedHead, skullOrigin);
				}

				const auto action = DhhCompat::Core::DecidePristineAfterYield(
					a_dhhFitted,
					backup.everWritten,
					hasRendered,
					renderedChangedFromBaseline,
					updateChangedFromBaseline,
					updateDiffersFromRendered,
					updateMatchesOriginal,
					updateToRenderedIsInward);

				if (action == DhhCompat::Core::PristineResolveAction::kConfirmExisting) {
					backup.pristineTrusted = true;
					++stats.upgraded;
				} else if (action == DhhCompat::Core::PristineResolveAction::kRecaptureFromUpdate) {
					bool allFinite = true;
					for (std::uint32_t i = 0; i < backup.vertexCount; ++i) {
						if (!std::isfinite(floats[i * 4 + 0]) ||
						    !std::isfinite(floats[i * 4 + 1]) ||
						    !std::isfinite(floats[i * 4 + 2])) {
							allFinite = false;
							break;
						}
					}
					if (allFinite) {
						// Recapture the pristine rest pose from Update while preserving renderedVec4 so
						// CompanionApplyFit immediately diffs pristine vs DHH's rendered fit.
						for (std::uint32_t i = 0; i < backup.vertexCount; ++i) {
							const float x = floats[i * 4 + 0];
							const float y = floats[i * 4 + 1];
							const float z = floats[i * 4 + 2];
							const float w = floats[i * 4 + 3];
							backup.originalPositions[i] = { x, y, z };
							backup.restHeadPositions[i] = backup.skinToHead.ApplyPoint({ x, y, z });
							backup.originalW[i] = w;
							backup.latestVec4[i] = { x, y, z, w };
						}
						backup.hasSkullCache = false;
						backup.restSkullSignedDist.clear();
						backup.restFaceFloor.clear();
						backup.cachedFace = nullptr;
						backup.hasBodyCache = false;
						backup.sideSmoothAsset = nullptr;
						backup.rigidZoneAsset = nullptr;
						backup.rigidZoneVerts.clear();
						backup.rigidZoneWritten = false;
						backup.isModified = false;
						backup.hasActiveSimulation = false;
						backup.pristineTrusted = true;
						++stats.recaptured;
					}
				}
			}
			if (!backup.pristineTrusted) {
				++stats.untrusted;
			}
			CopyDataToBaselineLocked(dynData.dynamicData, backup);
		}
		return stats;
	}

	void ResetBaselines(RE::FormID a_actorID)
	{
		std::unique_lock lock(g_meshMutex);
		const auto       it = g_actorStates.find(a_actorID);
		if (it == g_actorStates.end()) {
			return;
		}
		for (auto& [shapePtr, backup] : it->second.backups) {
			if (!backup.shapeRef || backup.shapeRef.get() != shapePtr) {
				continue;
			}
			auto* shape = const_cast<RE::BSTriShape*>(shapePtr);
			AdoptCurrentDataLocked(shape, backup);
			auto&               dynData = PositionDataOf(shape, backup);
			RE::BSSpinLockGuard locker(dynData.lock);
			if (HasLiveData(shape, backup)) {
				// What is on the hair now is the starting point of the next upload.
				const auto* floats = static_cast<const float*>(dynData.dynamicData);
				for (std::uint32_t i = 0; i < backup.vertexCount && i < backup.latestVec4.size(); ++i) {
					backup.latestVec4[i][3] = floats[i * 4 + 3];
				}
			}
		}
	}

	bool GetCompanionShapeData(
		RE::FormID                   a_actorID,
		const RE::BSTriShape*        a_shape,
		bool                         a_preferStoredFit,
		CompanionShapeData&          a_out)
	{
		a_out = {};
		if (a_actorID == 0 || !a_shape) {
			return false;
		}
		std::unique_lock lock(g_meshMutex);
		const auto       aIt = g_actorStates.find(a_actorID);
		if (aIt == g_actorStates.end()) {
			return false;
		}
		const auto bIt = aIt->second.backups.find(a_shape);
		if (bIt == aIt->second.backups.end()) {
			return false;
		}
		const auto& backup = bIt->second;
		if (backup.vertexCount == 0 || backup.restHeadPositions.size() != backup.vertexCount) {
			return false;
		}

		a_out.vertexCount = backup.vertexCount;
		a_out.pristineHead = backup.restHeadPositions;
		a_out.headToSkin = backup.headToSkin;
		a_out.pristineTrusted = backup.pristineTrusted;
		a_out.everWritten = backup.everWritten;

		const auto& storedFit = (backup.rawDhhFittedSkinPositions.size() == backup.vertexCount)
		                            ? backup.rawDhhFittedSkinPositions
		                            : backup.fittedSkinPositions;
		if (a_preferStoredFit && backup.interopActive && storedFit.size() == backup.vertexCount) {
			a_out.fittedSkin = storedFit;
			a_out.fromStoredFit = true;
		} else if (backup.renderedValid && backup.renderedVec4.size() == backup.vertexCount) {
			a_out.fittedSkin.resize(backup.vertexCount);
			for (std::uint32_t i = 0; i < backup.vertexCount; ++i) {
				const auto& r = backup.renderedVec4[i];
				a_out.fittedSkin[i] = { r[0], r[1], r[2] };
			}
		} else {
			if (backup.staticMesh && !backup.staticMesh->Sync(true)) {
				return false;
			}
			auto*               shape = const_cast<RE::BSTriShape*>(a_shape);
			auto&               dynData = PositionDataOf(shape, backup);
			RE::BSSpinLockGuard locker(dynData.lock);
			if (!HasLiveData(shape, backup)) {
				return false;
			}
			const auto* floats = static_cast<const float*>(dynData.dynamicData);
			a_out.fittedSkin.resize(backup.vertexCount);
			for (std::uint32_t i = 0; i < backup.vertexCount; ++i) {
				a_out.fittedSkin[i] = { floats[i * 4 + 0], floats[i * 4 + 1], floats[i * 4 + 2] };
			}
		}

		a_out.fittedHead.resize(backup.vertexCount);
		for (std::uint32_t i = 0; i < backup.vertexCount; ++i) {
			a_out.fittedHead[i] = backup.skinToHead.ApplyPoint(a_out.fittedSkin[i]);
		}
		return true;
	}
}
